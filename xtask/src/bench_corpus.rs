//! Shared benchmark corpus tracking driver: fetches a pinned read-only
//! snapshot of the brep-bench repository, parses every case header into a
//! catalog, and compares two snapshots.
//!
//! Invocation:
//!   cargo xtask bench-corpus fetch [--dir DIR] [--rev REV]
//!   cargo xtask bench-corpus report [--dir DIR] [--out DIR]
//!   cargo xtask bench-corpus diff --old DIR --new DIR [--out FILE]

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::corpus_common::{
    ensure_checkout, file_sha256, rel_path, repo_root, short, verify_head, walk_files,
};

const DEFAULT_DIR: &str = "temp/corpus/bench";
const REPO_URL: &str = "https://github.com/bmander/brep-bench.git";
const REPO_PIN: &str = "9ea876141a21d450d3aa15a82e8f1dbaf7657fb8";
const REPO_PATHS: &[&str] = &[
    "/cases/",
    "/docs/",
    "/SPEC.md",
    "/README.md",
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
        other => Err(format!("unknown bench-corpus command {other}; {}", usage())),
    }
}

fn usage() -> String {
    "usage: cargo xtask bench-corpus <fetch|report|diff> [...]\
     \n  fetch  [--dir DIR] [--rev REV]\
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
        "bench-corpus fetched: repo {} in {}",
        short(&commit),
        dir.display()
    );
    Ok(())
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
struct Case {
    id: String,
    category: String,
    path: String,
    title: String,
    tags: Vec<String>,
    origin: Option<String>,
    settled: bool,
    volume: Option<String>,
    volume_exact: Option<String>,
    area: Option<String>,
    area_exact: Option<String>,
    has_centroid: bool,
    has_inertia: bool,
    tolerance: Option<String>,
    bytes: u64,
    sha256: String,
}

#[derive(Serialize)]
struct Summary {
    schema: u32,
    repo_rev: String,
    spec_version: Option<String>,
    cases_total: usize,
    settled_true: usize,
    settled_false: usize,
    with_volume: usize,
    with_area: usize,
    with_centroid: usize,
    with_inertia: usize,
    total_bytes: u64,
    categories: BTreeMap<String, usize>,
    tags: BTreeMap<String, usize>,
}

struct Scanned {
    snapshot: Snapshot,
    summary: Summary,
    cases: Vec<Case>,
}

fn read_snapshot(dir: &Path) -> Result<Snapshot, String> {
    let path = dir.join("snapshot.json");
    let text = fs::read_to_string(&path).map_err(|e| {
        format!(
            "cannot read {}: {e}; run `cargo xtask bench-corpus fetch --dir {}` first",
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

fn scan(dir: &Path) -> Result<Scanned, String> {
    let snapshot = read_snapshot(dir)?;
    let repo = dir.join("repo");
    let cases_root = repo.join("cases");
    let mut files = Vec::new();
    walk_files(&cases_root, &mut files)?;
    files.sort();
    let mut cases = Vec::new();
    for path in files {
        if path.extension().and_then(|e| e.to_str()) != Some("md") {
            continue;
        }
        let rel = rel_path(&cases_root, &path);
        let id = rel.trim_end_matches(".md").replace('\\', "/");
        let category = id.split('/').next().unwrap_or("").to_string();
        let text = fs::read_to_string(&path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let mut case = parse_case(&text, &id, &category, &rel);
        case.bytes = fs::metadata(&path)
            .map_err(|e| format!("cannot stat {}: {e}", path.display()))?
            .len();
        case.sha256 = file_sha256(&path)?;
        cases.push(case);
    }
    let spec_version = fs::read_to_string(repo.join("SPEC.md")).ok().and_then(|t| {
        t.lines()
            .next()
            .and_then(|l| l.split("version").nth(1))
            .map(|v| v.trim().trim_end_matches('.').to_string())
    });
    let mut categories = BTreeMap::new();
    let mut tags = BTreeMap::new();
    for c in &cases {
        *categories.entry(c.category.clone()).or_default() += 1;
        for tag in &c.tags {
            *tags.entry(tag.clone()).or_default() += 1;
        }
    }
    let settled_true = cases.iter().filter(|c| c.settled).count();
    let settled_false = cases.len() - settled_true;
    let summary = Summary {
        schema: 1,
        repo_rev: snapshot.repo_rev.clone(),
        spec_version,
        cases_total: cases.len(),
        settled_true,
        settled_false,
        with_volume: cases.iter().filter(|c| c.volume.is_some()).count(),
        with_area: cases.iter().filter(|c| c.area.is_some()).count(),
        with_centroid: cases.iter().filter(|c| c.has_centroid).count(),
        with_inertia: cases.iter().filter(|c| c.has_inertia).count(),
        total_bytes: cases.iter().map(|c| c.bytes).sum(),
        categories,
        tags,
    };
    Ok(Scanned {
        snapshot,
        summary,
        cases,
    })
}

fn parse_case(text: &str, id: &str, category: &str, path: &str) -> Case {
    let mut case = Case {
        id: id.to_string(),
        category: category.to_string(),
        path: path.to_string(),
        title: String::new(),
        tags: Vec::new(),
        origin: None,
        settled: true,
        volume: None,
        volume_exact: None,
        area: None,
        area_exact: None,
        has_centroid: false,
        has_inertia: false,
        tolerance: None,
        bytes: 0,
        sha256: String::new(),
    };
    let mut lines = text.lines();
    if lines.next().map(str::trim) != Some("+++") {
        return case;
    }
    let mut header = Vec::new();
    for line in lines {
        if line.trim() == "+++" {
            break;
        }
        header.push(line);
    }
    let mut section = String::new();
    for line in header {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        if trimmed.starts_with('[') && trimmed.ends_with(']') {
            section = trimmed[1..trimmed.len() - 1].trim().to_string();
            match section.as_str() {
                "centroid" => case.has_centroid = true,
                "inertia" => case.has_inertia = true,
                _ => {}
            }
            continue;
        }
        let Some((key, value)) = trimmed.split_once('=') else {
            continue;
        };
        let key = key.trim();
        let value = value.trim();
        match (section.as_str(), key) {
            ("", "title") => case.title = parse_string(value).unwrap_or_default(),
            ("", "tags") => case.tags = parse_array(value),
            ("", "origin") => case.origin = parse_string(value),
            ("", "settled") => case.settled = value != "false",
            ("", "tolerance") => case.tolerance = Some(value.to_string()),
            ("volume", "value") => case.volume = parse_string(value),
            ("volume", "exact") => case.volume_exact = parse_string(value),
            ("area", "value") => case.area = parse_string(value),
            ("area", "exact") => case.area_exact = parse_string(value),
            _ => {}
        }
    }
    case.tags.sort();
    case.tags.dedup();
    case
}

fn parse_string(value: &str) -> Option<String> {
    let value = value.trim();
    if let Some(rest) = value.strip_prefix('"') {
        let end = rest.rfind('"')?;
        Some(rest[..end].replace("\\\"", "\"").replace("\\\\", "\\"))
    } else if let Some(rest) = value.strip_prefix('\'') {
        let end = rest.rfind('\'')?;
        Some(rest[..end].to_string())
    } else {
        Some(value.trim_end_matches(',').trim().to_string())
    }
}

fn parse_array(value: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut chars = value.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '"' || c == '\'' {
            let quote = c;
            let mut s = String::new();
            while let Some(ch) = chars.next() {
                if ch == quote {
                    break;
                }
                if ch == '\\' && quote == '"' {
                    if let Some(next) = chars.next() {
                        s.push(next);
                    }
                } else {
                    s.push(ch);
                }
            }
            out.push(s);
        }
    }
    out.sort();
    out.dedup();
    out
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
    write_cases_tsv(&out_dir.join("cases.tsv"), &scanned.cases)?;
    let s = &scanned.summary;
    println!(
        "bench-corpus snapshot: repo {}",
        short(&scanned.snapshot.repo_rev)
    );
    println!(
        "cases: total={} settled={} unsettled={} volume={} area={} centroid={} inertia={} bytes={}",
        s.cases_total,
        s.settled_true,
        s.settled_false,
        s.with_volume,
        s.with_area,
        s.with_centroid,
        s.with_inertia,
        s.total_bytes
    );
    println!(
        "categories: {}",
        s.categories
            .iter()
            .map(|(k, v)| format!("{k}={v}"))
            .collect::<Vec<_>>()
            .join(" ")
    );
    println!("wrote {}", summary_path.display());
    Ok(())
}

fn write_cases_tsv(path: &Path, cases: &[Case]) -> Result<(), String> {
    let mut out = String::from(
        "id\tcategory\tsettled\ttags\tvolume\tvolume_exact\tarea\tarea_exact\tcentroid\tinertia\ttolerance\torigin\ttitle\tbytes\tsha256\n",
    );
    for c in cases {
        let _ = writeln!(
            out,
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
            c.id,
            c.category,
            c.settled,
            esc(&c.tags.join(",")),
            c.volume.as_deref().unwrap_or(""),
            esc(c.volume_exact.as_deref().unwrap_or("")),
            c.area.as_deref().unwrap_or(""),
            esc(c.area_exact.as_deref().unwrap_or("")),
            c.has_centroid,
            c.has_inertia,
            esc(c.tolerance.as_deref().unwrap_or("")),
            esc(c.origin.as_deref().unwrap_or("")),
            esc(&c.title),
            c.bytes,
            c.sha256
        );
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

fn esc(s: &str) -> String {
    s.replace(['\t', '\n', '\r'], " ")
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
    let old_cases: BTreeMap<&str, &Case> = old.cases.iter().map(|c| (c.id.as_str(), c)).collect();
    let new_cases: BTreeMap<&str, &Case> = new.cases.iter().map(|c| (c.id.as_str(), c)).collect();
    let mut added = Vec::new();
    let mut removed = Vec::new();
    let mut changed = Vec::new();
    for (id, old_c) in &old_cases {
        match new_cases.get(id) {
            None => removed.push((*id).to_string()),
            Some(new_c) => {
                let mut fields = Vec::new();
                for (label, a, b) in [
                    (
                        "settled",
                        old_c.settled.to_string(),
                        new_c.settled.to_string(),
                    ),
                    (
                        "volume",
                        old_c.volume.clone().unwrap_or_default(),
                        new_c.volume.clone().unwrap_or_default(),
                    ),
                    (
                        "area",
                        old_c.area.clone().unwrap_or_default(),
                        new_c.area.clone().unwrap_or_default(),
                    ),
                    (
                        "volume_exact",
                        old_c.volume_exact.clone().unwrap_or_default(),
                        new_c.volume_exact.clone().unwrap_or_default(),
                    ),
                    (
                        "area_exact",
                        old_c.area_exact.clone().unwrap_or_default(),
                        new_c.area_exact.clone().unwrap_or_default(),
                    ),
                    ("tags", old_c.tags.join(","), new_c.tags.join(",")),
                    (
                        "origin",
                        old_c.origin.clone().unwrap_or_default(),
                        new_c.origin.clone().unwrap_or_default(),
                    ),
                    (
                        "tolerance",
                        old_c.tolerance.clone().unwrap_or_default(),
                        new_c.tolerance.clone().unwrap_or_default(),
                    ),
                    ("title", old_c.title.clone(), new_c.title.clone()),
                ] {
                    if a != b {
                        fields.push(label);
                    }
                }
                if old_c.sha256 != new_c.sha256 && fields.is_empty() {
                    fields.push("sha256");
                }
                if !fields.is_empty() {
                    changed.push(format!("{id}: {}", fields.join(",")));
                }
            }
        }
    }
    for id in new_cases.keys() {
        if !old_cases.contains_key(id) {
            added.push((*id).to_string());
        }
    }
    added.sort();
    removed.sort();
    changed.sort();
    println!(
        "bench-corpus diff: repo {} -> {}",
        short(&old.snapshot.repo_rev),
        short(&new.snapshot.repo_rev)
    );
    println!(
        "cases: {} -> {} (settled {} -> {}, volume {} -> {})",
        old.summary.cases_total,
        new.summary.cases_total,
        old.summary.settled_true,
        new.summary.settled_true,
        old.summary.with_volume,
        new.summary.with_volume
    );
    for (label, list) in [
        ("added", &added),
        ("removed", &removed),
        ("changed", &changed),
    ] {
        if !list.is_empty() {
            println!("{label} ({}):", list.len());
            for line in list {
                println!("  {line}");
            }
        }
    }
    if old.summary.categories != new.summary.categories {
        let cats: BTreeSet<&String> = old
            .summary
            .categories
            .keys()
            .chain(new.summary.categories.keys())
            .collect();
        for cat in cats {
            let a = old.summary.categories.get(cat).copied().unwrap_or(0);
            let b = new.summary.categories.get(cat).copied().unwrap_or(0);
            if a != b {
                println!("category {cat}: {a} -> {b}");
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
            "old_cases": old.summary.cases_total,
            "new_cases": new.summary.cases_total,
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_case_header() {
        let text = "+++\n\
title = \"A cube drilled through\"\n\
tags = [\"boolean\", \"cut\"]\n\
origin = \"geomsolver\"\n\
\n\
[volume]\n\
value = 717.2566611769187\n\
exact = \"10^3 - pi*9*10\"\n\
\n\
[area]\n\
value = 731.9468914507713\n\
exact = '600 - 18*pi + 60*pi'\n\
+++\n\
description\n";
        let c = parse_case(text, "boolean/box", "boolean", "boolean/box.md");
        assert_eq!(c.title, "A cube drilled through");
        assert_eq!(c.tags, vec!["boolean", "cut"]);
        assert_eq!(c.origin.as_deref(), Some("geomsolver"));
        assert_eq!(c.volume.as_deref(), Some("717.2566611769187"));
        assert_eq!(c.volume_exact.as_deref(), Some("10^3 - pi*9*10"));
        assert_eq!(c.area.as_deref(), Some("731.9468914507713"));
        assert_eq!(c.area_exact.as_deref(), Some("600 - 18*pi + 60*pi"));
        assert!(c.settled);
    }

    #[test]
    fn parses_unsettled_case() {
        let text = "+++\ntitle = \"x\"\nsettled = false\n+++\n";
        let c = parse_case(text, "a/b", "a", "a/b.md");
        assert!(!c.settled);
        assert!(c.volume.is_none());
    }
}
