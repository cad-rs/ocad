//! Boolean benchmark corpus driver: fetches a pinned read-only snapshot of the
//! shared boolean benchmark (its dataset manifest, baseline and case sources),
//! reports their counts and changes, and downloads selected dataset files with
//! SHA-256 verification.
//!
//! Invocation:
//!   cargo xtask bool-bench fetch [--dir DIR] [--rev REV]
//!   cargo xtask bool-bench report [--dir DIR] [--out DIR]
//!   cargo xtask bool-bench diff --old DIR --new DIR [--out FILE]
//!   cargo xtask bool-bench fetch-data [--dir DIR] [--set SET]... [--out DIR]

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use serde::{Deserialize, Serialize};

use crate::corpus_common::{ensure_checkout, file_sha256, repo_root, short, verify_head};

const DEFAULT_DIR: &str = "temp/corpus/boolbench";
const REPO_URL: &str = "https://github.com/geop-cad/Workpiece.git";
const REPO_PIN: &str = "50d6dd01f3382ec3c794f80d285311369a7e6e35";
const REPO_PATHS: &[&str] = &["/bench/boolean/", "/LICENSE-APACHE", "/LICENSE-MIT"];

pub fn run(args: &[String]) -> Result<(), String> {
    let Some(command) = args.first().map(String::as_str) else {
        return Err(usage());
    };
    match command {
        "fetch" => cmd_fetch(&args[1..]),
        "report" => cmd_report(&args[1..]),
        "diff" => cmd_diff(&args[1..]),
        "fetch-data" => cmd_fetch_data(&args[1..]),
        other => Err(format!("unknown bool-bench command {other}; {}", usage())),
    }
}

fn usage() -> String {
    "usage: cargo xtask bool-bench <fetch|report|diff|fetch-data> [...]\
     \n  fetch      [--dir DIR] [--rev REV]\
     \n  report     [--dir DIR] [--out DIR]\
     \n  diff       --old DIR --new DIR [--out FILE]\
     \n  fetch-data [--dir DIR] [--set SET]... [--out DIR]"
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
    let mut rev = REPO_PIN.to_string();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => {
                i += 1;
                dir = PathBuf::from(args.get(i).ok_or("--dir needs a value")?);
            }
            "--rev" => {
                i += 1;
                rev = args.get(i).ok_or("--rev needs a value")?.clone();
            }
            other => return Err(format!("unknown fetch argument {other}")),
        }
        i += 1;
    }
    fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    let patterns: Vec<String> = REPO_PATHS.iter().map(|p| (*p).to_string()).collect();
    let commit = ensure_checkout(&dir.join("repo"), REPO_URL, &rev, &patterns)?;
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
        "bool-bench fetched: repo {} in {}",
        short(&commit),
        dir.display()
    );
    Ok(())
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
struct DatasetEntry {
    set: String,
    file: String,
    sha256: String,
    url: String,
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
struct BaselineEntry {
    case: String,
    grade: String,
}

#[derive(Serialize)]
struct Summary {
    schema: u32,
    repo_rev: String,
    dataset_entries: usize,
    dataset_sets: BTreeMap<String, usize>,
    dataset_hosts: BTreeMap<String, usize>,
    dataset_bad_sha: Vec<String>,
    baseline_cases: usize,
    baseline_grades: BTreeMap<String, usize>,
    baseline_groups: BTreeMap<String, usize>,
}

struct Scanned {
    snapshot: Snapshot,
    summary: Summary,
    datasets: Vec<DatasetEntry>,
    baseline: Vec<BaselineEntry>,
}

fn read_snapshot(dir: &Path) -> Result<Snapshot, String> {
    let path = dir.join("snapshot.json");
    let text = fs::read_to_string(&path).map_err(|e| {
        format!(
            "cannot read {}: {e}; run `cargo xtask bool-bench fetch --dir {}` first",
            path.display(),
            dir.display()
        )
    })?;
    let snapshot: Snapshot =
        serde_json::from_str(&text).map_err(|e| format!("bad {}: {e}", path.display()))?;
    if snapshot.schema != 1 {
        return Err(format!("unsupported snapshot schema in {}", path.display()));
    }
    verify_head(&dir.join("repo"), &snapshot.repo_rev)?;
    Ok(snapshot)
}

fn read_manifest(path: &Path) -> Result<Vec<DatasetEntry>, String> {
    let text =
        fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    let mut out = Vec::new();
    for (lineno, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let cols: Vec<&str> = line.split('\t').collect();
        if cols.len() < 4 {
            return Err(format!(
                "{}:{}: expected 4 columns",
                path.display(),
                lineno + 1
            ));
        }
        out.push(DatasetEntry {
            set: cols[0].to_string(),
            file: cols[1].to_string(),
            sha256: cols[2].to_string(),
            url: cols[3].to_string(),
        });
    }
    Ok(out)
}

fn read_baseline(path: &Path) -> Result<Vec<BaselineEntry>, String> {
    let text =
        fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    let mut out = Vec::new();
    for (lineno, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let cols: Vec<&str> = line.split('\t').collect();
        if cols.len() < 2 {
            return Err(format!(
                "{}:{}: expected 2 columns",
                path.display(),
                lineno + 1
            ));
        }
        out.push(BaselineEntry {
            case: cols[0].to_string(),
            grade: cols[1].to_string(),
        });
    }
    Ok(out)
}

fn scan(dir: &Path) -> Result<Scanned, String> {
    let snapshot = read_snapshot(dir)?;
    let root = dir.join("repo").join("bench").join("boolean");
    let datasets = read_manifest(&root.join("datasets.tsv"))?;
    let baseline = read_baseline(&root.join("baseline.tsv"))?;
    let mut dataset_sets = BTreeMap::new();
    let mut dataset_hosts = BTreeMap::new();
    let mut dataset_bad_sha = Vec::new();
    for d in &datasets {
        *dataset_sets.entry(d.set.clone()).or_default() += 1;
        let host = d.url.split('/').nth(2).unwrap_or("").to_string();
        *dataset_hosts.entry(host).or_default() += 1;
        if d.sha256.len() != 64 || !d.sha256.chars().all(|c| c.is_ascii_hexdigit()) {
            dataset_bad_sha.push(format!("{}/{}", d.set, d.file));
        }
    }
    let mut baseline_grades = BTreeMap::new();
    let mut baseline_groups = BTreeMap::new();
    for b in &baseline {
        *baseline_grades.entry(b.grade.clone()).or_default() += 1;
        let group = b.case.split('/').next().unwrap_or("").to_string();
        *baseline_groups.entry(group).or_default() += 1;
    }
    let summary = Summary {
        schema: 1,
        repo_rev: snapshot.repo_rev.clone(),
        dataset_entries: datasets.len(),
        dataset_sets,
        dataset_hosts,
        dataset_bad_sha,
        baseline_cases: baseline.len(),
        baseline_grades,
        baseline_groups,
    };
    Ok(Scanned {
        snapshot,
        summary,
        datasets,
        baseline,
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
    write_datasets_tsv(&out_dir.join("datasets.tsv"), &scanned.datasets)?;
    write_baseline_tsv(&out_dir.join("baseline_cases.tsv"), &scanned.baseline)?;
    let s = &scanned.summary;
    println!(
        "bool-bench snapshot: repo {}",
        short(&scanned.snapshot.repo_rev)
    );
    println!(
        "datasets: entries={} sets={} bad_sha={}",
        s.dataset_entries,
        s.dataset_sets
            .iter()
            .map(|(k, v)| format!("{k}={v}"))
            .collect::<Vec<_>>()
            .join(" "),
        s.dataset_bad_sha.len()
    );
    println!(
        "baseline: cases={} grades={} groups={}",
        s.baseline_cases,
        s.baseline_grades
            .iter()
            .map(|(k, v)| format!("{k}={v}"))
            .collect::<Vec<_>>()
            .join(" "),
        s.baseline_groups.len()
    );
    println!("wrote {}", summary_path.display());
    Ok(())
}

fn write_datasets_tsv(path: &Path, entries: &[DatasetEntry]) -> Result<(), String> {
    let mut out = String::from("set\tfile\tsha256\turl\n");
    for e in entries {
        let _ = writeln!(out, "{}\t{}\t{}\t{}", e.set, e.file, e.sha256, e.url);
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

fn write_baseline_tsv(path: &Path, entries: &[BaselineEntry]) -> Result<(), String> {
    let mut out = String::from("case\tgrade\n");
    for e in entries {
        let _ = writeln!(out, "{}\t{}", e.case, e.grade);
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
    let old_ds: BTreeMap<String, &DatasetEntry> = old
        .datasets
        .iter()
        .map(|d| (format!("{}/{}", d.set, d.file), d))
        .collect();
    let new_ds: BTreeMap<String, &DatasetEntry> = new
        .datasets
        .iter()
        .map(|d| (format!("{}/{}", d.set, d.file), d))
        .collect();
    let mut ds_added = Vec::new();
    let mut ds_removed = Vec::new();
    let mut ds_changed = Vec::new();
    for (key, a) in &old_ds {
        match new_ds.get(key) {
            None => ds_removed.push(key.clone()),
            Some(b) => {
                let mut fields = Vec::new();
                if a.sha256 != b.sha256 {
                    fields.push("sha256");
                }
                if a.url != b.url {
                    fields.push("url");
                }
                if !fields.is_empty() {
                    ds_changed.push(format!("{key}: {}", fields.join(",")));
                }
            }
        }
    }
    for key in new_ds.keys() {
        if !old_ds.contains_key(key) {
            ds_added.push(key.clone());
        }
    }
    let old_bl: BTreeMap<&str, &str> = old
        .baseline
        .iter()
        .map(|b| (b.case.as_str(), b.grade.as_str()))
        .collect();
    let new_bl: BTreeMap<&str, &str> = new
        .baseline
        .iter()
        .map(|b| (b.case.as_str(), b.grade.as_str()))
        .collect();
    let mut bl_added = Vec::new();
    let mut bl_removed = Vec::new();
    let mut bl_changed = Vec::new();
    for (case, grade) in &old_bl {
        match new_bl.get(case) {
            None => bl_removed.push((*case).to_string()),
            Some(new_grade) if new_grade != grade => {
                bl_changed.push(format!("{case}: {grade} -> {new_grade}"));
            }
            _ => {}
        }
    }
    for case in new_bl.keys() {
        if !old_bl.contains_key(case) {
            bl_added.push((*case).to_string());
        }
    }
    for list in [
        &mut ds_added,
        &mut ds_removed,
        &mut ds_changed,
        &mut bl_added,
        &mut bl_removed,
        &mut bl_changed,
    ] {
        list.sort();
    }
    println!(
        "bool-bench diff: repo {} -> {}",
        short(&old.snapshot.repo_rev),
        short(&new.snapshot.repo_rev)
    );
    println!(
        "datasets: {} -> {}; baseline: {} -> {}",
        old.summary.dataset_entries,
        new.summary.dataset_entries,
        old.summary.baseline_cases,
        new.summary.baseline_cases
    );
    for (label, list) in [
        ("dataset added", &ds_added),
        ("dataset removed", &ds_removed),
        ("dataset changed", &ds_changed),
        ("baseline added", &bl_added),
        ("baseline removed", &bl_removed),
        ("baseline changed", &bl_changed),
    ] {
        if !list.is_empty() {
            println!("{label} ({}):", list.len());
            for line in list {
                println!("  {line}");
            }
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
            "dataset_added": ds_added,
            "dataset_removed": ds_removed,
            "dataset_changed": ds_changed,
            "baseline_added": bl_added,
            "baseline_removed": bl_removed,
            "baseline_changed": bl_changed,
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

fn cmd_fetch_data(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut sets: BTreeSet<String> = BTreeSet::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => {
                i += 1;
                dir = PathBuf::from(args.get(i).ok_or("--dir needs a value")?);
            }
            "--set" => {
                i += 1;
                sets.insert(args.get(i).ok_or("--set needs a value")?.clone());
            }
            "--out" => {
                i += 1;
                out = Some(PathBuf::from(args.get(i).ok_or("--out needs a value")?));
            }
            other => return Err(format!("unknown fetch-data argument {other}")),
        }
        i += 1;
    }
    let data_dir = out.unwrap_or_else(|| dir.join("data"));
    let scanned = scan(&dir)?;
    let selected: Vec<&DatasetEntry> = scanned
        .datasets
        .iter()
        .filter(|d| sets.is_empty() || sets.contains(&d.set))
        .collect();
    let mut fetched = 0usize;
    let mut verified = 0usize;
    let mut failed = Vec::new();
    for entry in &selected {
        let dest_dir = data_dir.join(&entry.set);
        fs::create_dir_all(&dest_dir)
            .map_err(|e| format!("cannot create {}: {e}", dest_dir.display()))?;
        let dest = dest_dir.join(&entry.file);
        let ok = if dest.is_file() {
            file_sha256(&dest).ok().as_deref() == Some(entry.sha256.as_str())
        } else {
            false
        };
        if ok {
            verified += 1;
        } else {
            let status = Command::new("curl")
                .args(["-fsSL", "--retry", "3", "-o"])
                .arg(&dest)
                .arg(&entry.url)
                .status();
            match status {
                Ok(s) if s.success() => match file_sha256(&dest) {
                    Ok(sha) if sha == entry.sha256 => {
                        fetched += 1;
                    }
                    Ok(sha) => {
                        let _ = fs::remove_file(&dest);
                        failed.push(format!(
                            "{}/{}: sha256 {sha}, expected {}",
                            entry.set, entry.file, entry.sha256
                        ));
                        continue;
                    }
                    Err(e) => {
                        failed.push(format!("{}/{}: {e}", entry.set, entry.file));
                        continue;
                    }
                },
                Ok(s) => {
                    failed.push(format!("{}/{}: curl exited {s}", entry.set, entry.file));
                    continue;
                }
                Err(e) => return Err(format!("failed to run curl: {e}")),
            }
        }
        if entry.file.ends_with(".zip") {
            let status = Command::new("unzip")
                .args(["-oq"])
                .arg(&dest)
                .arg("-d")
                .arg(&dest_dir)
                .status()
                .map_err(|e| format!("failed to run unzip: {e}"))?;
            if !status.success() {
                failed.push(format!("{}/{}: unzip failed", entry.set, entry.file));
            }
        }
    }
    println!(
        "bool-bench data: selected={} fetched={} verified={} failed={} in {}",
        selected.len(),
        fetched,
        verified,
        failed.len(),
        data_dir.display()
    );
    for f in &failed {
        eprintln!("  {f}");
    }
    if failed.is_empty() {
        Ok(())
    } else {
        Err(format!("{} dataset files failed", failed.len()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_dataset_manifest_lines() {
        let dir = std::env::temp_dir().join(format!("ocad-bool-bench-test-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join("datasets.tsv");
        fs::write(
            &path,
            "# set\tfile\tsha256\turl\nnist\ta.zip\t8fa78429e6d8d9b0d7681d223b6aa9ec98c3772185c55b1a0e3679b21c181911\thttps://example.com/a.zip\n",
        )
        .unwrap();
        let rows = read_manifest(&path).unwrap();
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].set, "nist");
        assert_eq!(rows[0].file, "a.zip");
        let _ = fs::remove_dir_all(dir);
    }
}
