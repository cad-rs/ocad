//! Mesh fixture corpus driver: fetches a pinned read-only snapshot of the
//! Manifold test fixture directories, catalogs the geometry files and
//! compares two snapshots.
//!
//! Invocation:
//!   cargo xtask mesh-corpus fetch [--dir DIR] [--rev REV]
//!   cargo xtask mesh-corpus report [--dir DIR] [--out DIR]
//!   cargo xtask mesh-corpus diff --old DIR --new DIR [--out FILE]

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use serde::Serialize;

use crate::corpus_common::{
    RepoSnapshot, ensure_checkout, file_sha256, read_repo_snapshot, rel_path, repo_root, short,
    take_value, verify_head, walk_files, write_json, write_repo_snapshot,
};

const DEFAULT_DIR: &str = "temp/corpus/mesh";
const REPO_URL: &str = "https://github.com/elalish/manifold.git";
const REPO_PIN: &str = "b34605c60a00466626e3f547a775a36eb8067eb3";
const REPO_PATHS: &[&str] = &[
    "/test/",
    "/bindings/wasm/manifold-cad/test/fixtures/",
    "/bindings/wasm/examples/",
    "/extras/ember_tests/testfiles/",
    "/LICENSE",
    "/README.md",
];
const GEOMETRY_EXT: &[&str] = &["stl", "obj", "glb", "ply", "off", "3mf"];

pub fn run(args: &[String]) -> Result<(), String> {
    let Some(command) = args.first().map(String::as_str) else {
        return Err(usage());
    };
    match command {
        "fetch" => cmd_fetch(&args[1..]),
        "report" => cmd_report(&args[1..]),
        "diff" => cmd_diff(&args[1..]),
        other => Err(format!("unknown mesh-corpus command {other}; {}", usage())),
    }
}

fn usage() -> String {
    "usage: cargo xtask mesh-corpus <fetch|report|diff> [...]\
     \n  fetch  [--dir DIR] [--rev REV]\
     \n  report [--dir DIR] [--out DIR]\
     \n  diff   --old DIR --new DIR [--out FILE]"
        .into()
}

fn default_dir() -> PathBuf {
    repo_root().join(DEFAULT_DIR)
}

fn cmd_fetch(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut rev = REPO_PIN.to_string();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--rev" => rev = take_value(args, &mut i, "--rev")?,
            other => return Err(format!("unknown fetch argument {other}")),
        }
        i += 1;
    }
    let patterns: Vec<String> = REPO_PATHS.iter().map(|p| (*p).to_string()).collect();
    let commit = ensure_checkout(&dir.join("repo"), REPO_URL, &rev, &patterns)?;
    write_repo_snapshot(&dir, REPO_URL, &commit)?;
    println!(
        "mesh-corpus fetched: repo {} in {}",
        short(&commit),
        dir.display()
    );
    Ok(())
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
struct Fixture {
    path: String,
    group: String,
    ext: String,
    bytes: u64,
    sha256: String,
}

#[derive(Serialize)]
struct Summary {
    repo_rev: String,
    files: usize,
    total_bytes: u64,
    by_ext: BTreeMap<String, usize>,
    by_group: BTreeMap<String, usize>,
}

struct Scanned {
    snapshot: RepoSnapshot,
    summary: Summary,
    fixtures: Vec<Fixture>,
}

fn read_snapshot(dir: &Path) -> Result<RepoSnapshot, String> {
    let snapshot = read_repo_snapshot(
        dir,
        &format!(
            "run `cargo xtask mesh-corpus fetch --dir {}` first",
            dir.display()
        ),
    )?;
    verify_head(&dir.join("repo"), &snapshot.repo_rev)?;
    Ok(snapshot)
}

fn scan(dir: &Path) -> Result<Scanned, String> {
    let snapshot = read_snapshot(dir)?;
    let root = dir.join("repo");
    let mut paths = Vec::new();
    walk_files(&root, &mut paths)?;
    paths.sort();
    let mut fixtures = Vec::new();
    let mut by_ext = BTreeMap::new();
    let mut by_group = BTreeMap::new();
    for path in paths {
        let rel = rel_path(&root, &path);
        if rel.starts_with(".git/") {
            continue;
        }
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        if !GEOMETRY_EXT.contains(&ext.as_str()) {
            continue;
        }
        let group = if rel.starts_with("test/") {
            "test"
        } else if rel.starts_with("bindings/wasm/manifold-cad/test/fixtures/") {
            "wasm-cad-fixtures"
        } else if rel.starts_with("bindings/wasm/examples/") {
            "wasm-examples"
        } else if rel.starts_with("extras/ember_tests/testfiles/") {
            "ember-testfiles"
        } else {
            "other"
        }
        .to_string();
        let bytes = fs::metadata(&path)
            .map_err(|e| format!("cannot stat {}: {e}", path.display()))?
            .len();
        let sha256 = file_sha256(&path)?;
        *by_ext.entry(ext.clone()).or_default() += 1;
        *by_group.entry(group.clone()).or_default() += 1;
        fixtures.push(Fixture {
            path: rel,
            group,
            ext,
            bytes,
            sha256,
        });
    }
    let summary = Summary {
        repo_rev: snapshot.repo_rev.clone(),
        files: fixtures.len(),
        total_bytes: fixtures.iter().map(|f| f.bytes).sum(),
        by_ext,
        by_group,
    };
    Ok(Scanned {
        snapshot,
        summary,
        fixtures,
    })
}

fn cmd_report(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            other => return Err(format!("unknown report argument {other}")),
        }
        i += 1;
    }
    let out_dir = out.unwrap_or_else(|| dir.join("report"));
    let scanned = scan(&dir)?;
    let summary_path = out_dir.join("summary.json");
    write_json(&summary_path, &scanned.summary)?;
    write_fixtures_tsv(&out_dir.join("mesh_fixtures.tsv"), &scanned.fixtures)?;
    let s = &scanned.summary;
    println!(
        "mesh-corpus snapshot: repo {}",
        short(&scanned.snapshot.repo_rev)
    );
    println!(
        "fixtures: files={} bytes={} ext={} groups={}",
        s.files,
        s.total_bytes,
        s.by_ext
            .iter()
            .map(|(k, v)| format!("{k}={v}"))
            .collect::<Vec<_>>()
            .join(" "),
        s.by_group
            .iter()
            .map(|(k, v)| format!("{k}={v}"))
            .collect::<Vec<_>>()
            .join(" ")
    );
    println!("wrote {}", summary_path.display());
    Ok(())
}

fn write_fixtures_tsv(path: &Path, fixtures: &[Fixture]) -> Result<(), String> {
    let mut out = String::from("path\tgroup\text\tbytes\tsha256\n");
    for f in fixtures {
        let _ = writeln!(
            out,
            "{}\t{}\t{}\t{}\t{}",
            f.path, f.group, f.ext, f.bytes, f.sha256
        );
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

fn cmd_diff(args: &[String]) -> Result<(), String> {
    let mut old_dir: Option<PathBuf> = None;
    let mut new_dir: Option<PathBuf> = None;
    let mut out: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--old" => old_dir = Some(PathBuf::from(take_value(args, &mut i, "--old")?)),
            "--new" => new_dir = Some(PathBuf::from(take_value(args, &mut i, "--new")?)),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            other => return Err(format!("unknown diff argument {other}")),
        }
        i += 1;
    }
    let old_dir = old_dir.ok_or("diff needs --old DIR")?;
    let new_dir = new_dir.ok_or("diff needs --new DIR")?;
    let old = scan(&old_dir)?;
    let new = scan(&new_dir)?;
    let old_map: BTreeMap<&str, &Fixture> =
        old.fixtures.iter().map(|f| (f.path.as_str(), f)).collect();
    let new_map: BTreeMap<&str, &Fixture> =
        new.fixtures.iter().map(|f| (f.path.as_str(), f)).collect();
    let mut added = Vec::new();
    let mut removed = Vec::new();
    let mut changed = Vec::new();
    for (path, a) in &old_map {
        match new_map.get(path) {
            None => removed.push((*path).to_string()),
            Some(b) if a.sha256 != b.sha256 => changed.push((*path).to_string()),
            _ => {}
        }
    }
    for path in new_map.keys() {
        if !old_map.contains_key(path) {
            added.push((*path).to_string());
        }
    }
    added.sort();
    removed.sort();
    changed.sort();
    println!(
        "mesh-corpus diff: repo {} -> {}, fixtures {} -> {}",
        short(&old.snapshot.repo_rev),
        short(&new.snapshot.repo_rev),
        old.summary.files,
        new.summary.files
    );
    for (label, list) in [
        ("added", &added),
        ("removed", &removed),
        ("changed", &changed),
    ] {
        if !list.is_empty() {
            println!("{label} ({}): {}", list.len(), list.join(", "));
        }
    }
    if let Some(out) = out {
        if let Some(parent) = out.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        let json = serde_json::json!({
            "old_rev": old.snapshot.repo_rev,
            "new_rev": new.snapshot.repo_rev,
            "added": added,
            "removed": removed,
            "changed": changed,
        });
        write_json(&out, &json)?;
        println!("wrote {}", out.display());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geometry_extensions_are_known() {
        for ext in ["stl", "obj", "glb", "ply", "off", "3mf"] {
            assert!(GEOMETRY_EXT.contains(&ext));
        }
    }
}
