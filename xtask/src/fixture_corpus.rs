//! Small fixture corpus driver: fetches pinned read-only snapshots of the
//! NVIDIA usd-brep BRep corner-case files, the expected-value table from the
//! cadrs test suite, and the springrep STEP fixtures, then catalogs and diffs
//! them.
//!
//! Invocation:
//!   cargo xtask fixture-corpus fetch [--dir DIR]
//!   cargo xtask fixture-corpus report [--dir DIR] [--out DIR]
//!   cargo xtask fixture-corpus diff --old DIR --new DIR [--out FILE]

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::corpus_common::{
    ensure_checkout, file_sha256, rel_path, repo_root, short, verify_head, walk_files,
};

const DEFAULT_DIR: &str = "temp/corpus/fixtures";
const USD_URL: &str = "https://github.com/NVIDIA-Omniverse/usd-brep.git";
const USD_PIN: &str = "9701dd0cf4b8f4fe379290b3032e9407deb220df";
const USD_PATHS: &[&str] = &["/TestFiles/occt_breps/", "/LICENSE", "/README.md"];
const SPRING_URL: &str = "https://github.com/springcraft-ai/springrep.git";
const SPRING_PIN: &str = "16aac7251446a51c894843c6cf060cf399cde1c0";
const SPRING_PATHS: &[&str] = &["/tests/fixtures/", "/LICENSE-APACHE", "/LICENSE-MIT"];
const CADRS_URL: &str = "https://github.com/netrondev/cadrs.git";
const CADRS_PIN: &str = "ab8ddd640ee37b10dc2685bfc239caee9fea5825";
const CADRS_PATHS: &[&str] = &[
    "/crates/cadrs_kernel/tests/",
    "/fixtures/",
    "/scenarios/",
    "/LICENSE-APACHE",
    "/LICENSE-MIT",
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
            "unknown fixture-corpus command {other}; {}",
            usage()
        )),
    }
}

fn usage() -> String {
    "usage: cargo xtask fixture-corpus <fetch|report|diff> [...]\
     \n  fetch  [--dir DIR]\
     \n  report [--dir DIR] [--out DIR]\
     \n  diff   --old DIR --new DIR [--out FILE]"
        .into()
}

fn default_dir() -> PathBuf {
    repo_root().join(DEFAULT_DIR)
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
struct Snapshot {
    schema: u32,
    usd_rev: String,
    spring_rev: String,
    cadrs_rev: String,
}

fn pins() -> (String, String, String) {
    (
        USD_PIN.to_string(),
        SPRING_PIN.to_string(),
        CADRS_PIN.to_string(),
    )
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
    let (usd_rev, spring_rev, cadrs_rev) = pins();
    fetch_repo(&dir.join("usd"), USD_URL, &usd_rev, USD_PATHS)?;
    fetch_repo(
        &dir.join("springrep"),
        SPRING_URL,
        &spring_rev,
        SPRING_PATHS,
    )?;
    fetch_repo(&dir.join("cadrs"), CADRS_URL, &cadrs_rev, CADRS_PATHS)?;
    let snapshot = Snapshot {
        schema: 1,
        usd_rev: usd_rev.clone(),
        spring_rev: spring_rev.clone(),
        cadrs_rev: cadrs_rev.clone(),
    };
    let path = dir.join("snapshot.json");
    fs::write(
        &path,
        serde_json::to_string_pretty(&snapshot).map_err(|e| e.to_string())? + "\n",
    )
    .map_err(|e| format!("cannot write {}: {e}", path.display()))?;
    println!(
        "fixture-corpus fetched: usd {} springrep {} cadrs {} in {}",
        short(&usd_rev),
        short(&spring_rev),
        short(&cadrs_rev),
        dir.display()
    );
    Ok(())
}

fn fetch_repo(dest: &Path, url: &str, rev: &str, paths: &[&str]) -> Result<String, String> {
    let patterns: Vec<String> = paths.iter().map(|p| (*p).to_string()).collect();
    ensure_checkout(dest, url, rev, &patterns)
}

#[derive(Clone, Debug, Serialize, PartialEq)]
struct FileInfo {
    path: String,
    bytes: u64,
    sha256: String,
}

#[derive(Clone, Debug, Serialize, PartialEq)]
struct ExpectedEntry {
    name: String,
    faces: usize,
    solids: usize,
    volume: f64,
    area: f64,
}

#[derive(Serialize)]
struct Summary {
    schema: u32,
    usd_rev: String,
    spring_rev: String,
    cadrs_rev: String,
    usd_files: Vec<FileInfo>,
    expected_entries: Vec<ExpectedEntry>,
    expected_missing_files: Vec<String>,
    files_without_expected: Vec<String>,
    spring_files: Vec<FileInfo>,
    spring_step_count: usize,
    spring_notice_count: usize,
    cadrs_files: Vec<FileInfo>,
    cadrs_groups: BTreeMap<String, usize>,
}

struct Scanned {
    snapshot: Snapshot,
    summary: Summary,
}

fn read_snapshot(dir: &Path) -> Result<Snapshot, String> {
    let path = dir.join("snapshot.json");
    let text = fs::read_to_string(&path).map_err(|e| {
        format!(
            "cannot read {}: {e}; run `cargo xtask fixture-corpus fetch --dir {}` first",
            path.display(),
            dir.display()
        )
    })?;
    let snapshot: Snapshot =
        serde_json::from_str(&text).map_err(|e| format!("bad {}: {e}", path.display()))?;
    if snapshot.schema != 1 {
        return Err(format!("unsupported snapshot schema in {}", path.display()));
    }
    verify_head(&dir.join("usd"), &snapshot.usd_rev)?;
    verify_head(&dir.join("springrep"), &snapshot.spring_rev)?;
    verify_head(&dir.join("cadrs"), &snapshot.cadrs_rev)?;
    Ok(snapshot)
}

fn scan(dir: &Path) -> Result<Scanned, String> {
    let snapshot = read_snapshot(dir)?;
    let usd_root = dir.join("usd").join("TestFiles").join("occt_breps");
    let usd_files = file_infos(&usd_root, Some("brep"))?;
    let cadrs_file = dir
        .join("cadrs")
        .join("crates")
        .join("cadrs_kernel")
        .join("tests")
        .join("usd_brep_files.rs");
    let cadrs_text = fs::read_to_string(&cadrs_file)
        .map_err(|e| format!("cannot read {}: {e}", cadrs_file.display()))?;
    let expected_entries = parse_expected(&cadrs_text);
    let usd_names: BTreeSet<String> = usd_files
        .iter()
        .filter_map(|f| {
            Path::new(&f.path)
                .file_stem()
                .and_then(|s| s.to_str())
                .map(str::to_owned)
        })
        .collect();
    let expected_names: BTreeSet<String> =
        expected_entries.iter().map(|e| e.name.clone()).collect();
    let mut expected_missing_files: Vec<String> = expected_names
        .iter()
        .filter(|n| !usd_names.contains(*n))
        .cloned()
        .collect();
    let mut files_without_expected: Vec<String> = usd_names
        .iter()
        .filter(|n| !expected_names.contains(*n))
        .cloned()
        .collect();
    expected_missing_files.sort();
    files_without_expected.sort();
    let spring_root = dir.join("springrep").join("tests").join("fixtures");
    let spring_files = file_infos(&spring_root, None)?;
    let spring_step_count = spring_files
        .iter()
        .filter(|f| f.path.to_ascii_lowercase().ends_with(".step"))
        .count();
    let spring_notice_count = spring_files
        .iter()
        .filter(|f| f.path.to_ascii_lowercase().contains("notice"))
        .count();
    let mut cadrs_files = Vec::new();
    for (prefix, sub) in [
        (
            "tests",
            dir.join("cadrs")
                .join("crates")
                .join("cadrs_kernel")
                .join("tests"),
        ),
        ("fixtures", dir.join("cadrs").join("fixtures")),
        ("scenarios", dir.join("cadrs").join("scenarios")),
    ] {
        let mut files = file_infos(&sub, None)?;
        for f in &mut files {
            f.path = format!("{prefix}/{}", f.path);
        }
        cadrs_files.extend(files);
    }
    cadrs_files.sort_by(|a, b| a.path.cmp(&b.path));
    let mut cadrs_groups = BTreeMap::new();
    for f in &cadrs_files {
        let group = f.path.split('/').next().unwrap_or("").to_string();
        *cadrs_groups.entry(group).or_default() += 1;
    }
    let summary = Summary {
        schema: 1,
        usd_rev: snapshot.usd_rev.clone(),
        spring_rev: snapshot.spring_rev.clone(),
        cadrs_rev: snapshot.cadrs_rev.clone(),
        usd_files,
        expected_entries,
        expected_missing_files,
        files_without_expected,
        spring_files,
        spring_step_count,
        spring_notice_count,
        cadrs_files,
        cadrs_groups,
    };
    Ok(Scanned { snapshot, summary })
}

fn file_infos(root: &Path, ext: Option<&str>) -> Result<Vec<FileInfo>, String> {
    let mut paths = Vec::new();
    walk_files(root, &mut paths)?;
    paths.sort();
    let mut out = Vec::new();
    for path in paths {
        let rel = rel_path(root, &path);
        if let Some(ext) = ext {
            if path
                .extension()
                .and_then(|e| e.to_str())
                .is_none_or(|e| !e.eq_ignore_ascii_case(ext))
            {
                continue;
            }
        }
        let bytes = fs::metadata(&path)
            .map_err(|e| format!("cannot stat {}: {e}", path.display()))?
            .len();
        out.push(FileInfo {
            path: rel,
            bytes,
            sha256: file_sha256(&path)?,
        });
    }
    Ok(out)
}

fn parse_expected(text: &str) -> Vec<ExpectedEntry> {
    let marker = "let cases: &[(&str, usize, usize, f64, f64)] = &[";
    let Some(start) = text.find(marker) else {
        return Vec::new();
    };
    let rest = &text[start + marker.len()..];
    let mut out = Vec::new();
    for line in rest.lines() {
        let line = line.trim();
        if line.starts_with("];") {
            break;
        }
        let line = line.split("//").next().unwrap_or(line).trim();
        if !line.starts_with('(') {
            continue;
        }
        let inner = line.trim_start_matches('(');
        let Some(q1) = inner.find('"') else {
            continue;
        };
        let after = &inner[q1 + 1..];
        let Some(q2) = after.find('"') else {
            continue;
        };
        let name = after[..q2].to_string();
        let rest = after[q2 + 1..].trim_start_matches(',');
        let rest = rest.trim_end().trim_end_matches("),").trim_end_matches(')');
        let fields: Vec<&str> = rest
            .split(',')
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .collect();
        if fields.len() < 4 {
            continue;
        }
        let (Some(faces), Some(solids), Some(volume), Some(area)) = (
            fields[0].parse::<usize>().ok(),
            fields[1].parse::<usize>().ok(),
            parse_number(fields[2]),
            parse_number(fields[3]),
        ) else {
            continue;
        };
        out.push(ExpectedEntry {
            name,
            faces,
            solids,
            volume,
            area,
        });
    }
    out.sort_by(|a, b| a.name.cmp(&b.name));
    out
}

fn parse_number(text: &str) -> Option<f64> {
    let text = text.trim();
    text.parse::<f64>().ok().or_else(|| {
        if text.ends_with("TAU") {
            Some(std::f64::consts::TAU)
        } else if text.ends_with("PI") {
            Some(std::f64::consts::PI)
        } else {
            None
        }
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
    write_usd_tsv(&out_dir.join("usd_breps.tsv"), &scanned.summary)?;
    write_spring_tsv(&out_dir.join("springrep_fixtures.tsv"), &scanned.summary)?;
    write_cadrs_tsv(&out_dir.join("cadrs_fixtures.tsv"), &scanned.summary)?;
    let s = &scanned.summary;
    println!(
        "fixture-corpus snapshot: usd {} springrep {} cadrs {}",
        short(&s.usd_rev),
        short(&s.spring_rev),
        short(&s.cadrs_rev)
    );
    println!(
        "usd breps: files={} expected={} missing_files={} files_without_expected={}",
        s.usd_files.len(),
        s.expected_entries.len(),
        s.expected_missing_files.len(),
        s.files_without_expected.len()
    );
    if !s.files_without_expected.is_empty() {
        println!(
            "  files_without_expected: {}",
            s.files_without_expected.join(", ")
        );
    }
    println!(
        "springrep fixtures: files={} step={} notice={}",
        s.spring_files.len(),
        s.spring_step_count,
        s.spring_notice_count
    );
    println!(
        "cadrs fixtures: files={} groups={}",
        s.cadrs_files.len(),
        s.cadrs_groups
            .iter()
            .map(|(k, v)| format!("{k}={v}"))
            .collect::<Vec<_>>()
            .join(" ")
    );
    println!("wrote {}", summary_path.display());
    Ok(())
}

fn write_usd_tsv(path: &Path, s: &Summary) -> Result<(), String> {
    let mut expected: BTreeMap<&str, &ExpectedEntry> = BTreeMap::new();
    for e in &s.expected_entries {
        expected.insert(e.name.as_str(), e);
    }
    let mut out =
        String::from("file\tpath\tbytes\tsha256\tfaces\tsolids\tvolume\tarea\texpected\n");
    for f in &s.usd_files {
        let name = Path::new(&f.path)
            .file_stem()
            .and_then(|n| n.to_str())
            .unwrap_or("");
        let exp = expected.get(name);
        let _ = writeln!(
            out,
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
            name,
            f.path,
            f.bytes,
            f.sha256,
            exp.map(|e| e.faces.to_string()).unwrap_or_default(),
            exp.map(|e| e.solids.to_string()).unwrap_or_default(),
            exp.map(|e| format!("{:?}", e.volume)).unwrap_or_default(),
            exp.map(|e| format!("{:?}", e.area)).unwrap_or_default(),
            exp.is_some()
        );
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

fn write_cadrs_tsv(path: &Path, s: &Summary) -> Result<(), String> {
    let mut out = String::from("path\tbytes\tsha256\n");
    for f in &s.cadrs_files {
        let _ = writeln!(out, "{}\t{}\t{}", f.path, f.bytes, f.sha256);
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

fn write_spring_tsv(path: &Path, s: &Summary) -> Result<(), String> {
    let mut out = String::from("path\tbytes\tsha256\tkind\n");
    for f in &s.spring_files {
        let lower = f.path.to_ascii_lowercase();
        let kind = if lower.ends_with(".step") {
            "step"
        } else if lower.contains("notice") {
            "notice"
        } else if lower.ends_with(".txt") {
            "text"
        } else {
            "other"
        };
        let _ = writeln!(out, "{}\t{}\t{}\t{}", f.path, f.bytes, f.sha256, kind);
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
    let mut usd_added = Vec::new();
    let mut usd_removed = Vec::new();
    let mut usd_changed = Vec::new();
    let old_usd: BTreeMap<&str, &FileInfo> = old
        .summary
        .usd_files
        .iter()
        .map(|f| (f.path.as_str(), f))
        .collect();
    let new_usd: BTreeMap<&str, &FileInfo> = new
        .summary
        .usd_files
        .iter()
        .map(|f| (f.path.as_str(), f))
        .collect();
    for (path, a) in &old_usd {
        match new_usd.get(path) {
            None => usd_removed.push((*path).to_string()),
            Some(b) if a.sha256 != b.sha256 => usd_changed.push((*path).to_string()),
            _ => {}
        }
    }
    for path in new_usd.keys() {
        if !old_usd.contains_key(path) {
            usd_added.push((*path).to_string());
        }
    }
    let mut exp_added = Vec::new();
    let mut exp_removed = Vec::new();
    let mut exp_changed = Vec::new();
    let old_exp: BTreeMap<&str, &ExpectedEntry> = old
        .summary
        .expected_entries
        .iter()
        .map(|e| (e.name.as_str(), e))
        .collect();
    let new_exp: BTreeMap<&str, &ExpectedEntry> = new
        .summary
        .expected_entries
        .iter()
        .map(|e| (e.name.as_str(), e))
        .collect();
    for (name, a) in &old_exp {
        match new_exp.get(name) {
            None => exp_removed.push((*name).to_string()),
            Some(b) if *a != *b => exp_changed.push((*name).to_string()),
            _ => {}
        }
    }
    for name in new_exp.keys() {
        if !old_exp.contains_key(name) {
            exp_added.push((*name).to_string());
        }
    }
    let mut sp_added = Vec::new();
    let mut sp_removed = Vec::new();
    let mut sp_changed = Vec::new();
    let old_sp: BTreeMap<&str, &FileInfo> = old
        .summary
        .spring_files
        .iter()
        .map(|f| (f.path.as_str(), f))
        .collect();
    let new_sp: BTreeMap<&str, &FileInfo> = new
        .summary
        .spring_files
        .iter()
        .map(|f| (f.path.as_str(), f))
        .collect();
    for (path, a) in &old_sp {
        match new_sp.get(path) {
            None => sp_removed.push((*path).to_string()),
            Some(b) if a.sha256 != b.sha256 => sp_changed.push((*path).to_string()),
            _ => {}
        }
    }
    for path in new_sp.keys() {
        if !old_sp.contains_key(path) {
            sp_added.push((*path).to_string());
        }
    }
    let mut cadrs_added = Vec::new();
    let mut cadrs_removed = Vec::new();
    let mut cadrs_changed = Vec::new();
    let old_cadrs: BTreeMap<&str, &FileInfo> = old
        .summary
        .cadrs_files
        .iter()
        .map(|f| (f.path.as_str(), f))
        .collect();
    let new_cadrs: BTreeMap<&str, &FileInfo> = new
        .summary
        .cadrs_files
        .iter()
        .map(|f| (f.path.as_str(), f))
        .collect();
    for (path, a) in &old_cadrs {
        match new_cadrs.get(path) {
            None => cadrs_removed.push((*path).to_string()),
            Some(b) if a.sha256 != b.sha256 => cadrs_changed.push((*path).to_string()),
            _ => {}
        }
    }
    for path in new_cadrs.keys() {
        if !old_cadrs.contains_key(path) {
            cadrs_added.push((*path).to_string());
        }
    }
    for list in [
        &mut usd_added,
        &mut usd_removed,
        &mut usd_changed,
        &mut exp_added,
        &mut exp_removed,
        &mut exp_changed,
        &mut sp_added,
        &mut sp_removed,
        &mut sp_changed,
        &mut cadrs_added,
        &mut cadrs_removed,
        &mut cadrs_changed,
    ] {
        list.sort();
    }
    println!(
        "fixture-corpus diff: usd {} -> {}, springrep {} -> {}, cadrs {} -> {}",
        short(&old.snapshot.usd_rev),
        short(&new.snapshot.usd_rev),
        short(&old.snapshot.spring_rev),
        short(&new.snapshot.spring_rev),
        short(&old.snapshot.cadrs_rev),
        short(&new.snapshot.cadrs_rev)
    );
    for (label, list) in [
        ("usd added", &usd_added),
        ("usd removed", &usd_removed),
        ("usd changed", &usd_changed),
        ("expected added", &exp_added),
        ("expected removed", &exp_removed),
        ("expected changed", &exp_changed),
        ("springrep added", &sp_added),
        ("springrep removed", &sp_removed),
        ("springrep changed", &sp_changed),
        ("cadrs added", &cadrs_added),
        ("cadrs removed", &cadrs_removed),
        ("cadrs changed", &cadrs_changed),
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
            "old_usd_rev": old.snapshot.usd_rev,
            "new_usd_rev": new.snapshot.usd_rev,
            "old_spring_rev": old.snapshot.spring_rev,
            "new_spring_rev": new.snapshot.spring_rev,
            "old_cadrs_rev": old.snapshot.cadrs_rev,
            "new_cadrs_rev": new.snapshot.cadrs_rev,
            "usd_added": usd_added,
            "usd_removed": usd_removed,
            "usd_changed": usd_changed,
            "expected_added": exp_added,
            "expected_removed": exp_removed,
            "expected_changed": exp_changed,
            "springrep_added": sp_added,
            "springrep_removed": sp_removed,
            "springrep_changed": sp_changed,
            "cadrs_added": cadrs_added,
            "cadrs_removed": cadrs_removed,
            "cadrs_changed": cadrs_changed,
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_expected_entries() {
        let text = "let cases: &[(&str, usize, usize, f64, f64)] = &[\n    (\"box\", 6, 1, 24.000000, 52.000000), // (2x3x4)\n    (\"sphere_u_seam\", 1, 0, 0.000000, std::f64::consts::TAU),\n];\n";
        let entries = parse_expected(text);
        assert_eq!(entries.len(), 2);
        assert_eq!(entries[0].name, "box");
        assert_eq!(entries[0].faces, 6);
        assert_eq!(entries[0].solids, 1);
        assert_eq!(entries[0].volume, 24.0);
        assert_eq!(entries[0].area, 52.0);
        assert_eq!(entries[1].name, "sphere_u_seam");
        assert!((entries[1].area - std::f64::consts::TAU).abs() < 1e-12);
    }
}
