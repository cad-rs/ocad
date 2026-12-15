//! Shared helpers for the external corpus snapshot tools: pinned read-only
//! checkouts, file hashing, and file walking.

use std::fs;
use std::io::Read as _;
use std::path::{Path, PathBuf};
use std::process::Command;

use sha2::{Digest, Sha256};

pub fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .to_path_buf()
}

pub fn short(rev: &str) -> &str {
    &rev[..rev.len().min(12)]
}

pub fn git(dir: &Path, args: &[&str]) -> Result<String, String> {
    let output = Command::new("git")
        .arg("-C")
        .arg(dir)
        .args(args)
        .output()
        .map_err(|e| format!("failed to run git: {e}"))?;
    if output.status.success() {
        Ok(String::from_utf8_lossy(&output.stdout).trim().to_string())
    } else {
        Err(format!(
            "git {} in {} failed: {}",
            args.join(" "),
            dir.display(),
            String::from_utf8_lossy(&output.stderr).trim()
        ))
    }
}

fn same_origin(origin: &str, expected: &str) -> bool {
    let clean = |s: &str| {
        s.trim()
            .trim_end_matches('/')
            .trim_end_matches(".git")
            .to_ascii_lowercase()
    };
    clean(origin) == clean(expected)
}

/// Fetch `rev` into `dest` as a sparse, blobless read-only checkout with the
/// given gitignore-style patterns. Returns the resolved commit.
pub fn ensure_checkout(
    dest: &Path,
    url: &str,
    rev: &str,
    sparse_patterns: &[String],
) -> Result<String, String> {
    if dest.join(".git").is_dir() {
        let origin = git(dest, &["remote", "get-url", "origin"])?;
        if !same_origin(&origin, url) {
            return Err(format!(
                "{} has origin {origin:?}, expected {url:?}; remove it and re-run",
                dest.display()
            ));
        }
        if git(dest, &["rev-parse", "HEAD"]).is_ok() {
            let status = git(dest, &["status", "--porcelain", "--untracked-files=all"])?;
            if !status.is_empty() {
                return Err(format!(
                    "{} has local changes; remove it and re-run",
                    dest.display()
                ));
            }
        }
    } else {
        if dest.exists() {
            return Err(format!(
                "{} exists and is not a git checkout; remove it and re-run",
                dest.display()
            ));
        }
        if let Some(parent) = dest.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        let output = Command::new("git")
            .args(["init", "--quiet"])
            .arg(dest)
            .output()
            .map_err(|e| format!("failed to run git init: {e}"))?;
        if !output.status.success() {
            return Err(format!(
                "git init failed: {}",
                String::from_utf8_lossy(&output.stderr).trim()
            ));
        }
        git(dest, &["remote", "add", "origin", url])?;
    }
    git(dest, &["config", "core.sparseCheckout", "true"])?;
    git(dest, &["config", "core.sparseCheckoutCone", "false"])?;
    let info_dir = dest.join(".git").join("info");
    fs::create_dir_all(&info_dir)
        .map_err(|e| format!("cannot create {}: {e}", info_dir.display()))?;
    fs::write(
        info_dir.join("sparse-checkout"),
        format!("{}\n", sparse_patterns.join("\n")),
    )
    .map_err(|e| format!("cannot write sparse-checkout: {e}"))?;
    git(
        dest,
        &[
            "fetch",
            "--quiet",
            "--depth",
            "1",
            "--filter=blob:none",
            "origin",
            rev,
        ],
    )?;
    let commit = git(dest, &["rev-parse", "FETCH_HEAD"])?;
    git(
        dest,
        &[
            "-c",
            "advice.detachedHead=false",
            "checkout",
            "--quiet",
            "--detach",
            "--force",
            "FETCH_HEAD",
        ],
    )?;
    let head = git(dest, &["rev-parse", "HEAD"])?;
    if head != commit {
        return Err(format!(
            "checkout mismatch in {}: HEAD is {head}, expected {commit}",
            dest.display()
        ));
    }
    Ok(commit)
}

pub fn verify_head(dest: &Path, expected: &str) -> Result<(), String> {
    let head = git(dest, &["rev-parse", "HEAD"]).map_err(|e| {
        format!(
            "{} is not a fetched snapshot ({e}); run the fetch command first",
            dest.display()
        )
    })?;
    if head != expected {
        return Err(format!(
            "snapshot mismatch in {}: HEAD is {head}, metadata says {expected}; re-fetch",
            dest.display()
        ));
    }
    Ok(())
}

pub fn file_sha256(path: &Path) -> Result<String, String> {
    let mut file =
        fs::File::open(path).map_err(|e| format!("cannot open {}: {e}", path.display()))?;
    let mut hasher = Sha256::new();
    let mut buf = [0u8; 64 * 1024];
    loop {
        let n = file
            .read(&mut buf)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        if n == 0 {
            break;
        }
        hasher.update(&buf[..n]);
    }
    Ok(format!("{:x}", hasher.finalize()))
}

pub fn walk_files(dir: &Path, out: &mut Vec<PathBuf>) -> Result<(), String> {
    if !dir.is_dir() {
        return Ok(());
    }
    let rd = fs::read_dir(dir).map_err(|e| format!("cannot read {}: {e}", dir.display()))?;
    for entry in rd {
        let entry = entry.map_err(|e| e.to_string())?;
        let path = entry.path();
        if path.is_dir() {
            walk_files(&path, out)?;
        } else {
            out.push(path);
        }
    }
    Ok(())
}

pub fn rel_path(root: &Path, path: &Path) -> String {
    path.strip_prefix(root)
        .unwrap_or(path)
        .to_string_lossy()
        .replace('\\', "/")
}

/// Fetch `rev` as a metadata-only (trees, no blobs) partial clone. No files
/// are checked out; use `git ls-tree`/`git show` against the returned commit.
pub fn ensure_metadata_checkout(dest: &Path, url: &str, rev: &str) -> Result<String, String> {
    if dest.join(".git").is_dir() {
        let origin = git(dest, &["remote", "get-url", "origin"])?;
        if !same_origin(&origin, url) {
            return Err(format!(
                "{} has origin {origin:?}, expected {url:?}; remove it and re-run",
                dest.display()
            ));
        }
    } else {
        if dest.exists() {
            return Err(format!(
                "{} exists and is not a git checkout; remove it and re-run",
                dest.display()
            ));
        }
        if let Some(parent) = dest.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        let output = Command::new("git")
            .args(["init", "--quiet"])
            .arg(dest)
            .output()
            .map_err(|e| format!("failed to run git init: {e}"))?;
        if !output.status.success() {
            return Err(format!(
                "git init failed: {}",
                String::from_utf8_lossy(&output.stderr).trim()
            ));
        }
        git(dest, &["remote", "add", "origin", url])?;
    }
    git(
        dest,
        &[
            "fetch",
            "--quiet",
            "--depth",
            "1",
            "--filter=blob:none",
            "origin",
            rev,
        ],
    )?;
    git(dest, &["rev-parse", "FETCH_HEAD"])
}
