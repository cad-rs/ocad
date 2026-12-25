//! SolidCore goldens fixture corpus driver: fetches a pinned read-only sparse
//! snapshot of selected micro-unit fixture directories, catalogs their files
//! and case counts, and diffs two snapshots.
//!
//! These fixtures are inputs for unit invariants; solidcore's own recorded
//! outputs are not treated as expected values.
//!
//! Invocation:
//!   cargo xtask goldens-corpus fetch [--dir DIR] [--rev REV] [--unit UNIT]...
//!   cargo xtask goldens-corpus report [--dir DIR] [--out DIR]
//!   cargo xtask goldens-corpus diff --old DIR --new DIR [--out FILE]

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::corpus_common::{
    diff_maps, ensure_checkout, file_sha256, read_json, rel_path, repo_root, short, take_value,
    verify_head, walk_files, write_json,
};

const DEFAULT_DIR: &str = "temp/corpus/goldens";
const REPO_URL: &str = "https://github.com/tangency-labs/solidcore.git";
const REPO_PIN: &str = "7fd9f5195cc26b99419ffbbd25e5996f546baf10";
const DEFAULT_UNITS: &[&str] = &[
    "nlib.knots",
    "nlib.basis_basic",
    "nlib.basis_adv",
    "curve.conic",
    "curve.line",
    "surface.plane_p1",
    "surface.sphere",
    "surface.torus",
    "surface.cone_p2",
];

pub fn run(args: &[String]) -> Result<(), String> {
    let Some(command) = args.first().map(String::as_str) else {
        return Err(usage());
    };
    match command {
        "fetch" => cmd_fetch(&args[1..]),
        "report" => cmd_report(&args[1..]),
        "diff" => cmd_diff(&args[1..]),
        other => Err(format!(
            "unknown goldens-corpus command {other}; {}",
            usage()
        )),
    }
}

fn usage() -> String {
    "usage: cargo xtask goldens-corpus <fetch|report|diff> [...]\
     \n  fetch  [--dir DIR] [--rev REV] [--unit UNIT]...\
     \n  report [--dir DIR] [--out DIR]\
     \n  diff   --old DIR --new DIR [--out FILE]"
        .into()
}

fn default_dir() -> PathBuf {
    repo_root().join(DEFAULT_DIR)
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
struct Snapshot {
    repo_rev: String,
    units: Vec<String>,
}

fn valid_unit(unit: &str) -> bool {
    !unit.is_empty()
        && unit != "."
        && unit != ".."
        && unit
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '.' | '_' | '-'))
}

fn cmd_fetch(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut rev = REPO_PIN.to_string();
    let mut units = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--rev" => rev = take_value(args, &mut i, "--rev")?,
            "--unit" => units.push(take_value(args, &mut i, "--unit")?),
            other => return Err(format!("unknown fetch argument {other}")),
        }
        i += 1;
    }
    if units.is_empty() {
        units = DEFAULT_UNITS
            .iter()
            .map(|unit| (*unit).to_string())
            .collect();
    }
    units.sort();
    units.dedup();
    for unit in &units {
        if !valid_unit(unit) {
            return Err(format!("invalid fixture unit name {unit:?}"));
        }
    }
    let mut patterns = vec![
        "/LICENSE".to_string(),
        "/crates/goldens/README.md".to_string(),
    ];
    for unit in &units {
        patterns.push(format!("/fixtures/{unit}/"));
    }
    let commit = ensure_checkout(&dir.join("repo"), REPO_URL, &rev, &patterns)?;
    write_json(
        &dir.join("snapshot.json"),
        &Snapshot {
            repo_rev: commit.clone(),
            units: units.clone(),
        },
    )?;
    println!(
        "goldens-corpus fetched: repo {} units={} in {}",
        short(&commit),
        units.len(),
        dir.display()
    );
    Ok(())
}

fn read_snapshot(dir: &Path) -> Result<Snapshot, String> {
    let snapshot: Snapshot = read_json(
        &dir.join("snapshot.json"),
        &format!(
            "run `cargo xtask goldens-corpus fetch --dir {}` first",
            dir.display()
        ),
    )?;
    verify_head(&dir.join("repo"), &snapshot.repo_rev)?;
    Ok(snapshot)
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
struct FixtureFile {
    unit: String,
    path: String,
    bytes: u64,
    sha256: String,
    cases: Option<usize>,
}

#[derive(Clone, Debug, Serialize)]
struct UnitSummary {
    unit: String,
    files: usize,
    bytes: u64,
    cases: usize,
    unknown_files: usize,
}

#[derive(Serialize)]
struct Summary {
    repo_rev: String,
    units: Vec<UnitSummary>,
    total_files: usize,
    total_bytes: u64,
    total_cases: usize,
    unknown_files: usize,
}

struct Scanned {
    snapshot: Snapshot,
    summary: Summary,
    files: Vec<FixtureFile>,
}

fn parse_case_count(text: &str) -> Option<usize> {
    let value: Value = serde_json::from_str(text).ok()?;
    if let Some(array) = value.as_array() {
        return Some(array.len());
    }
    if let Some(object) = value.as_object() {
        if let Some(Value::Array(cases)) = object.get("cases") {
            return Some(cases.len());
        }
    }
    None
}

fn scan(dir: &Path) -> Result<Scanned, String> {
    let snapshot = read_snapshot(dir)?;
    let repo = dir.join("repo");
    let mut files = Vec::new();
    let mut units = Vec::new();
    for unit in &snapshot.units {
        let root = repo.join("fixtures").join(unit);
        let mut paths = Vec::new();
        walk_files(&root, &mut paths)?;
        paths.sort();
        let mut unit_files = 0usize;
        let mut unit_bytes = 0u64;
        let mut unit_cases = 0usize;
        let mut unknown_files = 0usize;
        for path in paths {
            if path
                .extension()
                .and_then(|ext| ext.to_str())
                .is_none_or(|ext| !ext.eq_ignore_ascii_case("json"))
            {
                continue;
            }
            let rel = rel_path(&repo, &path);
            let bytes = fs::metadata(&path)
                .map_err(|e| format!("cannot stat {}: {e}", path.display()))?
                .len();
            let text = fs::read_to_string(&path)
                .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
            let cases = parse_case_count(&text);
            unit_files += 1;
            unit_bytes += bytes;
            if let Some(count) = cases {
                unit_cases += count;
            } else {
                unknown_files += 1;
            }
            files.push(FixtureFile {
                unit: unit.clone(),
                path: rel,
                bytes,
                sha256: file_sha256(&path)?,
                cases,
            });
        }
        units.push(UnitSummary {
            unit: unit.clone(),
            files: unit_files,
            bytes: unit_bytes,
            cases: unit_cases,
            unknown_files,
        });
    }
    files.sort_by(|a, b| a.path.cmp(&b.path));
    let total_files = files.len();
    let total_bytes = files.iter().map(|file| file.bytes).sum();
    let total_cases = units.iter().map(|unit| unit.cases).sum();
    let unknown_files = units.iter().map(|unit| unit.unknown_files).sum();
    let summary = Summary {
        repo_rev: snapshot.repo_rev.clone(),
        units,
        total_files,
        total_bytes,
        total_cases,
        unknown_files,
    };
    Ok(Scanned {
        snapshot,
        summary,
        files,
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
    fs::create_dir_all(&out_dir)
        .map_err(|e| format!("cannot create {}: {e}", out_dir.display()))?;
    let scanned = scan(&dir)?;
    let summary_path = out_dir.join("summary.json");
    write_json(&summary_path, &scanned.summary)?;
    let mut tsv = String::from("unit\tpath\tbytes\tsha256\tcases\n");
    for file in &scanned.files {
        let _ = writeln!(
            tsv,
            "{}\t{}\t{}\t{}\t{}",
            file.unit,
            file.path,
            file.bytes,
            file.sha256,
            file.cases.map(|n| n.to_string()).unwrap_or_default()
        );
    }
    let fixtures_path = out_dir.join("fixtures.tsv");
    fs::write(&fixtures_path, tsv)
        .map_err(|e| format!("cannot write {}: {e}", fixtures_path.display()))?;
    let s = &scanned.summary;
    println!(
        "goldens-corpus snapshot: repo {} units={} files={} cases={} bytes={} unknown={}",
        short(&s.repo_rev),
        s.units.len(),
        s.total_files,
        s.total_cases,
        s.total_bytes,
        s.unknown_files
    );
    for unit in &s.units {
        println!(
            "  {}: files={} cases={} bytes={} unknown={}",
            unit.unit, unit.files, unit.cases, unit.bytes, unit.unknown_files
        );
    }
    println!("wrote {}", summary_path.display());
    Ok(())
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
    let old_files: BTreeMap<String, String> = old
        .files
        .iter()
        .map(|file| (file.path.clone(), file.sha256.clone()))
        .collect();
    let new_files: BTreeMap<String, String> = new
        .files
        .iter()
        .map(|file| (file.path.clone(), file.sha256.clone()))
        .collect();
    let files = diff_maps(&old_files, &new_files);
    println!(
        "goldens-corpus diff: repo {} -> {} files {} -> {} cases {} -> {}",
        short(&old.snapshot.repo_rev),
        short(&new.snapshot.repo_rev),
        old.summary.total_files,
        new.summary.total_files,
        old.summary.total_cases,
        new.summary.total_cases
    );
    for (label, list) in [
        ("files added", &files.added),
        ("files removed", &files.removed),
        ("files changed", &files.changed),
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
            "old_units": old.snapshot.units,
            "new_units": new.snapshot.units,
            "old_files": old.summary.total_files,
            "new_files": new.summary.total_files,
            "old_cases": old.summary.total_cases,
            "new_cases": new.summary.total_cases,
            "files_added": files.added,
            "files_removed": files.removed,
            "files_changed": files.changed,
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
    fn counts_cases_in_fixture_json() {
        assert_eq!(
            parse_case_count(r#"{"cases":[{"name":"a"},{"name":"b"}]}"#),
            Some(2)
        );
        assert_eq!(parse_case_count(r#"[{"name":"a"}]"#), Some(1));
        assert_eq!(parse_case_count(r#"{"other":1}"#), None);
        assert_eq!(parse_case_count("not json"), None);
    }

    #[test]
    fn validates_unit_names() {
        assert!(valid_unit("nlib.knots"));
        assert!(valid_unit("surface.cone_p2"));
        assert!(!valid_unit(""));
        assert!(!valid_unit(".."));
        assert!(!valid_unit("a/b"));
    }
}
