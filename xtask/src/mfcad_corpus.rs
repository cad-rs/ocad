//! MFCAD label-corpus metadata driver: fetches only the git tree of a pinned
//! snapshot (no geometry blobs), catalogs the STEP and face-label files, can
//! extract a selected subset, and compares two trees.
//!
//! Invocation:
//!   cargo xtask mfcad-corpus fetch [--dir DIR]
//!   cargo xtask mfcad-corpus report [--dir DIR] [--out DIR]
//!   cargo xtask mfcad-corpus diff --old DIR --new DIR [--out FILE]
//!   cargo xtask mfcad-corpus extract [--dir DIR] [--filter TEXT] [--limit N] [--out DIR]

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use serde::{Deserialize, Serialize};

use crate::corpus_common::{ensure_metadata_checkout, file_sha256, git, repo_root, short};

const DEFAULT_DIR: &str = "temp/corpus/mfcad";
const REPO_URL: &str = "https://github.com/hducg/MFCAD.git";
const REPO_PIN: &str = "ef6d58a40164d5192666821ce98d0cc90e379fac";

pub fn run(args: &[String]) -> Result<(), String> {
    let Some(command) = args.first().map(String::as_str) else {
        return Err(usage());
    };
    match command {
        "fetch" => cmd_fetch(&args[1..]),
        "report" => cmd_report(&args[1..]),
        "diff" => cmd_diff(&args[1..]),
        "extract" => cmd_extract(&args[1..]),
        other => Err(format!("unknown mfcad-corpus command {other}; {}", usage())),
    }
}

fn usage() -> String {
    "usage: cargo xtask mfcad-corpus <fetch|report|diff|extract> [...]\
     \n  fetch   [--dir DIR]\
     \n  report  [--dir DIR] [--out DIR]\
     \n  diff    --old DIR --new DIR [--out FILE]\
     \n  extract [--dir DIR] [--filter TEXT] [--limit N] [--out DIR]"
        .into()
}

fn default_dir() -> PathBuf {
    repo_root().join(DEFAULT_DIR)
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
struct Snapshot {
    schema: u32,
    repo_url: String,
    repo_rev: String,
}

fn cmd_fetch(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => {
                i += 1;
                dir = PathBuf::from(args.get(i).ok_or("--dir needs a value")?);
            }
            other => return Err(format!("unknown fetch argument {other}")),
        }
        i += 1;
    }
    fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    let commit = ensure_metadata_checkout(&dir.join("repo"), REPO_URL, REPO_PIN)?;
    let snapshot = Snapshot {
        schema: 1,
        repo_url: REPO_URL.to_string(),
        repo_rev: commit.clone(),
    };
    let path = dir.join("snapshot.json");
    fs::write(
        &path,
        serde_json::to_string_pretty(&snapshot).map_err(|e| e.to_string())? + "\n",
    )
    .map_err(|e| format!("cannot write {}: {e}", path.display()))?;
    println!(
        "mfcad-corpus fetched: tree {} in {}",
        short(&commit),
        dir.display()
    );
    Ok(())
}

#[derive(Clone, Debug)]
struct TreeEntry {
    path: String,
    blob: String,
}

fn read_snapshot(dir: &Path) -> Result<Snapshot, String> {
    let path = dir.join("snapshot.json");
    let text = fs::read_to_string(&path).map_err(|e| {
        format!(
            "cannot read {}: {e}; run `cargo xtask mfcad-corpus fetch --dir {}` first",
            path.display(),
            dir.display()
        )
    })?;
    let snapshot: Snapshot =
        serde_json::from_str(&text).map_err(|e| format!("bad {}: {e}", path.display()))?;
    if snapshot.schema != 1 {
        return Err(format!("unsupported snapshot schema in {}", path.display()));
    }
    let fetch_head = git(&dir.join("repo"), &["rev-parse", "FETCH_HEAD"])?;
    if fetch_head != snapshot.repo_rev {
        return Err(format!(
            "snapshot mismatch: FETCH_HEAD is {fetch_head}, metadata says {}; re-fetch",
            snapshot.repo_rev
        ));
    }
    Ok(snapshot)
}

fn tree_entries(dir: &Path, rev: &str) -> Result<Vec<TreeEntry>, String> {
    let out = git(&dir.join("repo"), &["ls-tree", "-r", "--full-tree", rev])?;
    let mut entries = Vec::new();
    for line in out.lines() {
        let Some((meta, path)) = line.split_once('\t') else {
            continue;
        };
        let parts: Vec<&str> = meta.split_whitespace().collect();
        if parts.len() < 3 {
            continue;
        }
        entries.push(TreeEntry {
            path: path.to_string(),
            blob: parts[2].to_string(),
        });
    }
    entries.sort_by(|a, b| a.path.cmp(&b.path));
    Ok(entries)
}

#[derive(Serialize)]
struct Summary {
    schema: u32,
    repo_rev: String,
    files_total: usize,
    step_files: usize,
    face_truth_files: usize,
    other_files: usize,
    step_by_group: BTreeMap<String, usize>,
}

struct Scanned {
    snapshot: Snapshot,
    summary: Summary,
    entries: Vec<TreeEntry>,
}

fn scan(dir: &Path) -> Result<Scanned, String> {
    let snapshot = read_snapshot(dir)?;
    let entries = tree_entries(dir, &snapshot.repo_rev)?;
    let step_files = entries
        .iter()
        .filter(|e| e.path.to_ascii_lowercase().ends_with(".step"))
        .count();
    let face_truth_files = entries
        .iter()
        .filter(|e| e.path.to_ascii_lowercase().ends_with(".face_truth"))
        .count();
    let mut step_by_group = BTreeMap::new();
    for e in &entries {
        if e.path.starts_with("dataset/step/") && e.path.to_ascii_lowercase().ends_with(".step") {
            let group = e.path.split('/').take(2).collect::<Vec<_>>().join("/");
            *step_by_group.entry(group).or_default() += 1;
        }
    }
    let summary = Summary {
        schema: 1,
        repo_rev: snapshot.repo_rev.clone(),
        files_total: entries.len(),
        step_files,
        face_truth_files,
        other_files: entries.len() - step_files - face_truth_files,
        step_by_group,
    };
    Ok(Scanned {
        snapshot,
        summary,
        entries,
    })
}

fn cmd_report(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => {
                i += 1;
                dir = PathBuf::from(args.get(i).ok_or("--dir needs a value")?);
            }
            "--out" => {
                i += 1;
                out = Some(PathBuf::from(args.get(i).ok_or("--out needs a value")?));
            }
            other => return Err(format!("unknown report argument {other}")),
        }
        i += 1;
    }
    let out_dir = out.unwrap_or_else(|| dir.join("report"));
    let scanned = scan(&dir)?;
    fs::create_dir_all(&out_dir)
        .map_err(|e| format!("cannot create {}: {e}", out_dir.display()))?;
    let summary_path = out_dir.join("summary.json");
    fs::write(
        &summary_path,
        serde_json::to_string_pretty(&scanned.summary).map_err(|e| e.to_string())? + "\n",
    )
    .map_err(|e| format!("cannot write {}: {e}", summary_path.display()))?;
    write_files_tsv(&out_dir.join("files.tsv"), &scanned.entries)?;
    println!(
        "mfcad-corpus snapshot: tree {}",
        short(&scanned.snapshot.repo_rev)
    );
    println!(
        "files={} step={} face_truth={} other={}",
        scanned.summary.files_total,
        scanned.summary.step_files,
        scanned.summary.face_truth_files,
        scanned.summary.other_files
    );
    println!("wrote {}", summary_path.display());
    Ok(())
}

fn write_files_tsv(path: &Path, entries: &[TreeEntry]) -> Result<(), String> {
    let mut out = String::from("path\tblob\n");
    for e in entries {
        let _ = writeln!(out, "{}\t{}", e.path, e.blob);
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
            "--old" => {
                i += 1;
                old_dir = Some(PathBuf::from(args.get(i).ok_or("--old needs a value")?));
            }
            "--new" => {
                i += 1;
                new_dir = Some(PathBuf::from(args.get(i).ok_or("--new needs a value")?));
            }
            "--out" => {
                i += 1;
                out = Some(PathBuf::from(args.get(i).ok_or("--out needs a value")?));
            }
            other => return Err(format!("unknown diff argument {other}")),
        }
        i += 1;
    }
    let old_dir = old_dir.ok_or("diff needs --old DIR")?;
    let new_dir = new_dir.ok_or("diff needs --new DIR")?;
    let old = scan(&old_dir)?;
    let new = scan(&new_dir)?;
    let old_map: BTreeMap<&str, &str> = old
        .entries
        .iter()
        .map(|e| (e.path.as_str(), e.blob.as_str()))
        .collect();
    let new_map: BTreeMap<&str, &str> = new
        .entries
        .iter()
        .map(|e| (e.path.as_str(), e.blob.as_str()))
        .collect();
    let mut added = Vec::new();
    let mut removed = Vec::new();
    let mut changed = Vec::new();
    for (path, blob) in &old_map {
        match new_map.get(path) {
            None => removed.push((*path).to_string()),
            Some(b) if b != blob => changed.push((*path).to_string()),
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
        "mfcad-corpus diff: tree {} -> {}",
        short(&old.snapshot.repo_rev),
        short(&new.snapshot.repo_rev)
    );
    println!(
        "files {} -> {} (step {} -> {})",
        old.summary.files_total,
        new.summary.files_total,
        old.summary.step_files,
        new.summary.step_files
    );
    println!(
        "added={} removed={} changed={}",
        added.len(),
        removed.len(),
        changed.len()
    );
    for (label, list) in [
        ("added", &added),
        ("removed", &removed),
        ("changed", &changed),
    ] {
        for item in list.iter().take(30) {
            println!("  {label}: {item}");
        }
        if list.len() > 30 {
            println!("  {label}: ... {} total", list.len());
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
        fs::write(
            &out,
            serde_json::to_string_pretty(&json).map_err(|e| e.to_string())? + "\n",
        )
        .map_err(|e| format!("cannot write {}: {e}", out.display()))?;
        println!("wrote {}", out.display());
    }
    Ok(())
}

fn cmd_extract(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut limit: usize = 10;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => {
                i += 1;
                dir = PathBuf::from(args.get(i).ok_or("--dir needs a value")?);
            }
            "--filter" => {
                i += 1;
                filter = Some(args.get(i).ok_or("--filter needs a value")?.clone());
            }
            "--limit" => {
                i += 1;
                limit = args
                    .get(i)
                    .ok_or("--limit needs a value")?
                    .parse()
                    .map_err(|_| "--limit needs a number")?;
            }
            "--out" => {
                i += 1;
                out = Some(PathBuf::from(args.get(i).ok_or("--out needs a value")?));
            }
            other => return Err(format!("unknown extract argument {other}")),
        }
        i += 1;
    }
    let out_dir = out.unwrap_or_else(|| dir.join("subset"));
    let scanned = scan(&dir)?;
    let rev = &scanned.snapshot.repo_rev;
    let repo = dir.join("repo");
    let all_paths: BTreeSet<&str> = scanned.entries.iter().map(|e| e.path.as_str()).collect();
    let mut selected: Vec<&TreeEntry> = scanned
        .entries
        .iter()
        .filter(|e| e.path.to_ascii_lowercase().ends_with(".step"))
        .filter(|e| filter.as_ref().is_none_or(|f| e.path.contains(f.as_str())))
        .collect();
    selected.truncate(limit);
    let mut index = String::from("path\tbytes\tsha256\thas_face_truth\n");
    for entry in &selected {
        let bytes = git_show(&repo, rev, &entry.path)?;
        let dest = out_dir.join(&entry.path);
        if let Some(parent) = dest.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        fs::write(&dest, &bytes).map_err(|e| format!("cannot write {}: {e}", dest.display()))?;
        let sha = file_sha256(&dest)?;
        let truth_path = entry.path.replace(".step", ".face_truth");
        let has_truth = all_paths.contains(truth_path.as_str())
            || all_paths.contains(&entry.path.replace(".step", ".face_truth").as_str());
        if has_truth {
            let truth_dest = out_dir.join(&truth_path);
            if let Ok(tbytes) = git_show(&repo, rev, &truth_path) {
                if let Some(parent) = truth_dest.parent() {
                    fs::create_dir_all(parent)
                        .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
                }
                let _ = fs::write(&truth_dest, &tbytes);
            }
        }
        let _ = writeln!(
            index,
            "{}\t{}\t{}\t{}",
            entry.path,
            bytes.len(),
            sha,
            has_truth
        );
    }
    fs::create_dir_all(&out_dir)
        .map_err(|e| format!("cannot create {}: {e}", out_dir.display()))?;
    let index_path = out_dir.join("extract_index.tsv");
    fs::write(&index_path, index)
        .map_err(|e| format!("cannot write {}: {e}", index_path.display()))?;
    println!(
        "mfcad-corpus extract: selected={} written to {}",
        selected.len(),
        out_dir.display()
    );
    Ok(())
}

fn git_show(repo: &Path, rev: &str, path: &str) -> Result<Vec<u8>, String> {
    let output = Command::new("git")
        .arg("-C")
        .arg(repo)
        .args(["show", &format!("{rev}:{path}")])
        .output()
        .map_err(|e| format!("failed to run git show: {e}"))?;
    if !output.status.success() {
        return Err(format!(
            "git show {rev}:{path} failed: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        ));
    }
    Ok(output.stdout)
}
