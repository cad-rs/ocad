//! STEP corpus tracking driver: fetches pinned read-only snapshots of the
//! step-conformance parts and (optionally) the NIST PMI STEP archive, builds a
//! normalized catalog, and compares two snapshots.
//!
//! Invocation:
//!   cargo xtask step-corpus fetch [--dir DIR] [--rev REV] [--nist]
//!   cargo xtask step-corpus report [--dir DIR] [--out DIR]
//!   cargo xtask step-corpus diff --old DIR --new DIR [--out FILE]
//!   cargo xtask step-corpus import [--dir DIR] [--out FILE] [--filter TEXT]

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use ocad_math::Tolerances;
use ocad_step::{Driver, GeometryMapper, MappedFile};
use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::corpus_common::{
    ensure_checkout, file_sha256, rel_path, repo_root, short, verify_head, walk_files,
};

const DEFAULT_DIR: &str = "temp/corpus/step";
const REPO_URL: &str = "https://github.com/dan335/step-conformance.git";
const REPO_PIN: &str = "3f6d18bc32aa636210e1fd6b1081dfe1ebe3e869";
const REPO_PATHS: &[&str] = &[
    "/corpus/",
    "/results/",
    "/generate/",
    "/adapters/",
    "/run.sh",
    "/README.md",
    "/LICENSE-APACHE",
    "/LICENSE-MIT",
];
const NIST_SHA256: &str = "8fa78429e6d8d9b0d7681d223b6aa9ec98c3772185c55b1a0e3679b21c181911";
const NIST_FILE_COUNT: usize = 33;
const NIST_SOURCES: &[&str] = &[
    "https://cdn.springcraft.ai/brep-conformance/nist/NIST-PMI-STEP-Files-8fa78429e6d8.zip",
    "https://www.nist.gov/system/files/documents/noindex/2024/06/19/NIST-PMI-STEP-Files.zip",
];

pub fn run(args: &[String]) -> Result<(), String> {
    let Some(command) = args.first().map(String::as_str) else {
        return Err(usage());
    };
    match command {
        "fetch" => cmd_fetch(&args[1..]),
        "report" => cmd_report(&args[1..]),
        "diff" => cmd_diff(&args[1..]),
        "import" => cmd_import(&args[1..]),
        other => Err(format!("unknown step-corpus command {other}; {}", usage())),
    }
}

fn usage() -> String {
    "usage: cargo xtask step-corpus <fetch|report|diff> [...]\
     \n  fetch  [--dir DIR] [--rev REV] [--nist]\
     \n  report [--dir DIR] [--out DIR]\
     \n  diff   --old DIR --new DIR [--out FILE]\
     \n  import [--dir DIR] [--out FILE] [--filter TEXT]"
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
    nist_archive_sha256: Option<String>,
}

fn cmd_fetch(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut rev = REPO_PIN.to_string();
    let mut with_nist = false;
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
            "--nist" => with_nist = true,
            other => return Err(format!("unknown fetch argument {other}")),
        }
        i += 1;
    }
    fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    let patterns: Vec<String> = REPO_PATHS.iter().map(|p| (*p).to_string()).collect();
    let commit = ensure_checkout(&dir.join("repo"), REPO_URL, &rev, &patterns)?;
    let nist_sha = if with_nist {
        Some(fetch_nist(&dir.join("nist"))?)
    } else {
        let marker = dir.join("nist").join(".archive-sha256");
        fs::read_to_string(marker)
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty())
    };
    let snapshot = Snapshot {
        schema: 1,
        repo_url: REPO_URL.to_string(),
        repo_rev: commit.clone(),
        nist_archive_sha256: nist_sha,
    };
    let path = dir.join("snapshot.json");
    fs::write(
        &path,
        serde_json::to_string_pretty(&snapshot).map_err(|e| e.to_string())? + "\n",
    )
    .map_err(|e| format!("cannot write {}: {e}", path.display()))?;
    println!(
        "step-corpus fetched: repo {} in {}",
        short(&commit),
        dir.display()
    );
    Ok(())
}

fn fetch_nist(dir: &Path) -> Result<String, String> {
    fs::create_dir_all(dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    let marker = dir.join(".archive-sha256");
    if marker.is_file() {
        if let Ok(found) = fs::read_to_string(&marker) {
            if found.trim() == NIST_SHA256 && count_nist_files(dir)? == NIST_FILE_COUNT {
                println!("nist archive already extracted in {}", dir.display());
                return Ok(NIST_SHA256.to_string());
            }
        }
    }
    let archive = dir.join("NIST-PMI-STEP-Files.zip");
    let have = if archive.is_file() {
        file_sha256(&archive).ok()
    } else {
        None
    };
    if have.as_deref() != Some(NIST_SHA256) {
        let mut last_err = String::new();
        for source in NIST_SOURCES {
            let status = Command::new("curl")
                .args(["-fsSL", "--retry", "3", "-o"])
                .arg(&archive)
                .arg(source)
                .status();
            match status {
                Ok(s) if s.success() => {}
                Ok(s) => {
                    last_err = format!("curl exited {s} for {source}");
                    continue;
                }
                Err(e) => return Err(format!("failed to run curl: {e}")),
            }
            match file_sha256(&archive) {
                Ok(sha) if sha == NIST_SHA256 => break,
                Ok(sha) => last_err = format!("sha256 {sha}, expected {NIST_SHA256} for {source}"),
                Err(e) => last_err = e,
            }
        }
        if file_sha256(&archive).ok().as_deref() != Some(NIST_SHA256) {
            return Err(format!("could not fetch NIST archive: {last_err}"));
        }
    }
    let status = Command::new("unzip")
        .args(["-q", "-o"])
        .arg(&archive)
        .arg("-d")
        .arg(dir)
        .status()
        .map_err(|e| format!("failed to run unzip: {e}"))?;
    if !status.success() {
        return Err(format!("unzip failed for {}", archive.display()));
    }
    let count = count_nist_files(dir)?;
    if count != NIST_FILE_COUNT {
        return Err(format!(
            "NIST archive extracted {count} STEP files, expected {NIST_FILE_COUNT}"
        ));
    }
    fs::write(&marker, format!("{NIST_SHA256}\n"))
        .map_err(|e| format!("cannot write {}: {e}", marker.display()))?;
    println!(
        "nist archive extracted: {count} STEP files in {}",
        dir.display()
    );
    Ok(NIST_SHA256.to_string())
}

fn count_nist_files(dir: &Path) -> Result<usize, String> {
    let mut files = Vec::new();
    walk_files(dir, &mut files)?;
    Ok(files.iter().filter(|p| is_step(p)).count())
}

fn is_step(path: &Path) -> bool {
    let Some(ext) = path.extension().and_then(|e| e.to_str()) else {
        return false;
    };
    ext.eq_ignore_ascii_case("step") || ext.eq_ignore_ascii_case("stp")
}

#[derive(Clone, Debug, Serialize)]
struct Part {
    path: String,
    kind: String,
    bytes: u64,
    sha256: String,
    has_truth: bool,
    truth_path: Option<String>,
    truth_sha256: Option<String>,
    truth_keys: Vec<String>,
    truth_solids: Option<usize>,
}

#[derive(Serialize)]
struct Summary {
    schema: u32,
    repo_rev: String,
    nist_archive_sha256: Option<String>,
    parts_total: usize,
    generated: usize,
    freeform: usize,
    shop: usize,
    with_truth: usize,
    total_bytes: u64,
    readers: Vec<String>,
    results_present: bool,
    nist_files: Vec<String>,
    parts: Vec<Part>,
}

struct Scanned {
    snapshot: Snapshot,
    summary: Summary,
}

fn read_snapshot(dir: &Path) -> Result<Snapshot, String> {
    let path = dir.join("snapshot.json");
    let text = fs::read_to_string(&path).map_err(|e| {
        format!(
            "cannot read {}: {e}; run `cargo xtask step-corpus fetch --dir {}` first",
            path.display(),
            dir.display()
        )
    })?;
    let mut snapshot: Snapshot =
        serde_json::from_str(&text).map_err(|e| format!("bad {}: {e}", path.display()))?;
    if snapshot.schema != 1 {
        return Err(format!("unsupported snapshot schema in {}", path.display()));
    }
    verify_head(&dir.join("repo"), &snapshot.repo_rev)?;
    if snapshot.nist_archive_sha256.is_none() {
        let marker = dir.join("nist").join(".archive-sha256");
        if let Ok(sha) = fs::read_to_string(&marker) {
            let sha = sha.trim();
            if !sha.is_empty() {
                snapshot.nist_archive_sha256 = Some(sha.to_string());
            }
        }
    }
    Ok(snapshot)
}

fn scan(dir: &Path) -> Result<Scanned, String> {
    let snapshot = read_snapshot(dir)?;
    let corpus = dir.join("repo").join("corpus");
    let mut files = Vec::new();
    walk_files(&corpus, &mut files)?;
    files.sort();
    let mut parts = Vec::new();
    for path in files {
        if !is_step(&path) {
            continue;
        }
        let rel = rel_path(&corpus, &path);
        let kind = if rel.starts_with("generated/") {
            "generated"
        } else if path.file_name().and_then(|n| n.to_str()) == Some("freeform_panel.step") {
            "freeform"
        } else {
            "shop"
        };
        let bytes = fs::metadata(&path)
            .map_err(|e| format!("cannot stat {}: {e}", path.display()))?
            .len();
        let sha256 = file_sha256(&path)?;
        let truth = path.with_extension("truth.json");
        let (truth_path, truth_sha256, truth_keys, truth_solids) = if truth.is_file() {
            let truth_rel = rel_path(&corpus, &truth);
            let truth_sha = file_sha256(&truth)?;
            let text = fs::read_to_string(&truth)
                .map_err(|e| format!("cannot read {}: {e}", truth.display()))?;
            let value: Value = serde_json::from_str(&text)
                .map_err(|e| format!("bad truth JSON {}: {e}", truth.display()))?;
            let keys: Vec<String> = value
                .as_object()
                .map(|m| m.keys().cloned().collect())
                .unwrap_or_default();
            let solids = value
                .get("solids")
                .and_then(Value::as_array)
                .map(|a| a.len());
            (Some(truth_rel), Some(truth_sha), keys, solids)
        } else {
            (None, None, Vec::new(), None)
        };
        parts.push(Part {
            path: rel,
            kind: kind.to_string(),
            bytes,
            sha256,
            has_truth: truth_path.is_some(),
            truth_path,
            truth_sha256,
            truth_keys,
            truth_solids,
        });
    }
    let results = dir.join("repo").join("results").join("RESULTS.md");
    let (readers, results_present) = if results.is_file() {
        let text = fs::read_to_string(&results)
            .map_err(|e| format!("cannot read {}: {e}", results.display()))?;
        let mut readers = Vec::new();
        for line in text.lines() {
            if line.starts_with("|") {
                break;
            }
            if let Some(rest) = line.strip_prefix("- ") {
                if let Some((name, _)) = rest.split_once(':') {
                    readers.push(name.trim().to_string());
                }
            }
        }
        readers.sort();
        readers.dedup();
        (readers, true)
    } else {
        (Vec::new(), false)
    };
    let (nist_files, nist_archive_sha256) = scan_nist(&dir.join("nist"), &snapshot)?;
    let generated = parts.iter().filter(|p| p.kind == "generated").count();
    let freeform = parts.iter().filter(|p| p.kind == "freeform").count();
    let shop = parts.iter().filter(|p| p.kind == "shop").count();
    let with_truth = parts.iter().filter(|p| p.has_truth).count();
    let total_bytes = parts.iter().map(|p| p.bytes).sum();
    let summary = Summary {
        schema: 1,
        repo_rev: snapshot.repo_rev.clone(),
        nist_archive_sha256,
        parts_total: parts.len(),
        generated,
        freeform,
        shop,
        with_truth,
        total_bytes,
        readers,
        results_present,
        nist_files,
        parts,
    };
    Ok(Scanned { snapshot, summary })
}

fn scan_nist(dir: &Path, snapshot: &Snapshot) -> Result<(Vec<String>, Option<String>), String> {
    let mut files = Vec::new();
    walk_files(dir, &mut files)?;
    let mut list: Vec<String> = files
        .iter()
        .filter(|p| is_step(p))
        .map(|p| rel_path(dir, p))
        .collect();
    list.sort();
    let sha = if list.is_empty() {
        snapshot.nist_archive_sha256.clone()
    } else {
        let marker = dir.join(".archive-sha256");
        fs::read_to_string(marker)
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty())
            .or_else(|| snapshot.nist_archive_sha256.clone())
    };
    Ok((list, sha))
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
    write_parts_tsv(&out_dir.join("parts.tsv"), &scanned.summary.parts)?;
    write_nist_tsv(&out_dir.join("nist_files.tsv"), &scanned.summary.nist_files)?;
    let s = &scanned.summary;
    println!(
        "step-corpus snapshot: repo {}",
        short(&scanned.snapshot.repo_rev)
    );
    println!(
        "parts: total={} generated={} freeform={} shop={} with_truth={} bytes={}",
        s.parts_total, s.generated, s.freeform, s.shop, s.with_truth, s.total_bytes
    );
    println!(
        "results: present={} readers={}",
        s.results_present,
        s.readers.join(", ")
    );
    println!(
        "nist: files={} archive_sha={}",
        s.nist_files.len(),
        s.nist_archive_sha256.as_deref().unwrap_or("<none>")
    );
    println!("wrote {}", summary_path.display());
    Ok(())
}

fn write_parts_tsv(path: &Path, parts: &[Part]) -> Result<(), String> {
    let mut out = String::from(
        "part\tkind\tbytes\tsha256\thas_truth\ttruth_path\ttruth_sha256\ttruth_solids\ttruth_keys\n",
    );
    for p in parts {
        let keys = p.truth_keys.join(",");
        let _ = writeln!(
            out,
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
            p.path,
            p.kind,
            p.bytes,
            p.sha256,
            p.has_truth,
            p.truth_path.as_deref().unwrap_or(""),
            p.truth_sha256.as_deref().unwrap_or(""),
            p.truth_solids.map(|n| n.to_string()).unwrap_or_default(),
            keys
        );
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

fn write_nist_tsv(path: &Path, files: &[String]) -> Result<(), String> {
    let mut out = String::from("file\n");
    for f in files {
        let _ = writeln!(out, "{f}");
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
    let report = diff_scanned(&old, &new);
    println!(
        "step-corpus diff: repo {} -> {}",
        short(&old.snapshot.repo_rev),
        short(&new.snapshot.repo_rev)
    );
    println!(
        "parts: {} -> {}; nist files: {} -> {}",
        old.summary.parts_total,
        new.summary.parts_total,
        old.summary.nist_files.len(),
        new.summary.nist_files.len()
    );
    for (label, list) in [
        ("added parts", &report.added_parts),
        ("removed parts", &report.removed_parts),
        ("changed parts", &report.changed_parts),
        ("added nist files", &report.added_nist),
        ("removed nist files", &report.removed_nist),
        ("reader changes", &report.reader_changes),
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
            "old_nist_sha": old.snapshot.nist_archive_sha256,
            "new_nist_sha": new.snapshot.nist_archive_sha256,
            "added_parts": report.added_parts,
            "removed_parts": report.removed_parts,
            "changed_parts": report.changed_parts,
            "added_nist": report.added_nist,
            "removed_nist": report.removed_nist,
            "reader_changes": report.reader_changes,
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

#[derive(Default)]
struct PartDiff {
    added_parts: Vec<String>,
    removed_parts: Vec<String>,
    changed_parts: Vec<String>,
    added_nist: Vec<String>,
    removed_nist: Vec<String>,
    reader_changes: Vec<String>,
}

fn diff_scanned(old: &Scanned, new: &Scanned) -> PartDiff {
    let old_parts: BTreeMap<&str, &Part> = old
        .summary
        .parts
        .iter()
        .map(|p| (p.path.as_str(), p))
        .collect();
    let new_parts: BTreeMap<&str, &Part> = new
        .summary
        .parts
        .iter()
        .map(|p| (p.path.as_str(), p))
        .collect();
    let mut d = PartDiff::default();
    for (path, old_p) in &old_parts {
        match new_parts.get(path) {
            None => d.removed_parts.push((*path).to_string()),
            Some(new_p) => {
                let mut fields = Vec::new();
                if old_p.sha256 != new_p.sha256 {
                    fields.push("sha256");
                }
                if old_p.truth_sha256 != new_p.truth_sha256 {
                    fields.push("truth_sha256");
                }
                if old_p.kind != new_p.kind {
                    fields.push("kind");
                }
                if old_p.truth_keys != new_p.truth_keys {
                    fields.push("truth_keys");
                }
                if old_p.truth_solids != new_p.truth_solids {
                    fields.push("truth_solids");
                }
                if !fields.is_empty() {
                    d.changed_parts
                        .push(format!("{path}: {}", fields.join(",")));
                }
            }
        }
    }
    for path in new_parts.keys() {
        if !old_parts.contains_key(path) {
            d.added_parts.push((*path).to_string());
        }
    }
    let old_nist: BTreeSet<&str> = old.summary.nist_files.iter().map(String::as_str).collect();
    let new_nist: BTreeSet<&str> = new.summary.nist_files.iter().map(String::as_str).collect();
    d.added_nist = new_nist
        .difference(&old_nist)
        .map(|s| (*s).to_string())
        .collect();
    d.removed_nist = old_nist
        .difference(&new_nist)
        .map(|s| (*s).to_string())
        .collect();
    let old_readers: BTreeSet<&str> = old.summary.readers.iter().map(String::as_str).collect();
    let new_readers: BTreeSet<&str> = new.summary.readers.iter().map(String::as_str).collect();
    d.reader_changes = vec![
        old_readers
            .difference(&new_readers)
            .map(|s| format!("- {s}"))
            .collect::<Vec<_>>()
            .join("; "),
        new_readers
            .difference(&old_readers)
            .map(|s| format!("+ {s}"))
            .collect::<Vec<_>>()
            .join("; "),
    ]
    .into_iter()
    .filter(|s| !s.is_empty())
    .collect();
    if old.snapshot.nist_archive_sha256 != new.snapshot.nist_archive_sha256 {
        d.reader_changes.push(format!(
            "nist archive: {:?} -> {:?}",
            old.snapshot.nist_archive_sha256, new.snapshot.nist_archive_sha256
        ));
    }
    d.added_parts.sort();
    d.removed_parts.sort();
    d.changed_parts.sort();
    d.added_nist.sort();
    d.removed_nist.sort();
    d.reader_changes.sort();
    d
}

fn cmd_import(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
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
            "--filter" => {
                i += 1;
                filter = Some(args.get(i).ok_or("--filter needs a value")?.clone());
            }
            other => return Err(format!("unknown import argument {other}")),
        }
        i += 1;
    }
    let out_path = out.unwrap_or_else(|| dir.join("report").join("import.tsv"));
    let scanned = scan(&dir)?;
    let corpus = dir.join("repo").join("corpus");
    let mut rows = Vec::new();
    let mut imported = 0usize;
    let mut mapped = 0usize;
    let mut bodies_built = 0usize;
    let mut body_failed = 0usize;
    for part in &scanned.summary.parts {
        if let Some(filter) = &filter {
            if !part.path.contains(filter.as_str()) {
                continue;
            }
        }
        let path = corpus.join(&part.path);
        let (parsed, mapped_flag, counts, body_ok, body_count, body_faces, errors) =
            import_part(&path);
        if parsed {
            imported += 1;
        }
        if mapped_flag {
            mapped += 1;
        }
        bodies_built += body_ok;
        body_failed += body_count - body_ok;
        rows.push(ImportRow {
            part: part.path.clone(),
            kind: part.kind.clone(),
            parsed,
            mapped: mapped_flag,
            faces: counts.faces,
            edges: counts.edges,
            vertices: counts.vertices,
            solids: counts.solids,
            shells: counts.shells,
            entities: counts.entities,
            unsupported: counts.unsupported,
            bodies_built: body_ok,
            body_faces,
            error: errors,
        });
    }
    fs::create_dir_all(out_path.parent().unwrap_or_else(|| Path::new(".")))
        .map_err(|e| format!("cannot create report directory: {e}"))?;
    write_import_tsv(&out_path, &rows)?;
    println!(
        "step-corpus import: parts={} parsed={} mapped={} bodies_built={} body_failed={}",
        rows.len(),
        imported,
        mapped,
        bodies_built,
        body_failed
    );
    for row in rows.iter().filter(|r| r.error.is_some()) {
        if let Some(err) = &row.error {
            println!("  {}: {}", row.part, err);
        }
    }
    println!("wrote {}", out_path.display());
    Ok(())
}

#[derive(Default)]
struct ImportCounts {
    faces: usize,
    edges: usize,
    vertices: usize,
    solids: usize,
    shells: usize,
    entities: u64,
    unsupported: u64,
}

struct ImportRow {
    part: String,
    kind: String,
    parsed: bool,
    mapped: bool,
    faces: usize,
    edges: usize,
    vertices: usize,
    solids: usize,
    shells: usize,
    entities: u64,
    unsupported: u64,
    bodies_built: usize,
    body_faces: usize,
    error: Option<String>,
}

fn import_part(
    path: &Path,
) -> (
    bool,
    bool,
    ImportCounts,
    usize,
    usize,
    usize,
    Option<String>,
) {
    let mut counts = ImportCounts::default();
    let bytes = match fs::read(path) {
        Ok(b) => b,
        Err(e) => return (false, false, counts, 0, 0, 0, Some(format!("read: {e}"))),
    };
    let mut driver = Driver::new();
    let mut mapper = GeometryMapper::new();
    let mut parse_err = None;
    for chunk in bytes.chunks(64 * 1024) {
        if let Err(e) = driver.feed(chunk, &mut mapper) {
            parse_err = Some(format!("parse: {e}"));
            break;
        }
    }
    if parse_err.is_none() {
        if let Err(e) = driver.finish(&mut mapper) {
            parse_err = Some(format!("parse: {e}"));
        }
    }
    if let Some(err) = parse_err {
        return (false, false, counts, 0, 0, 0, Some(err));
    }
    let file: MappedFile = match mapper.finalize() {
        Ok(f) => f,
        Err(e) => return (true, false, counts, 0, 0, 0, Some(format!("map: {e}"))),
    };
    counts.faces = file.faces.len();
    counts.edges = file.edge_curves.len();
    counts.vertices = file.vertex_points.len();
    counts.solids = file.solids.len();
    counts.shells = file.shells.len();
    counts.entities = file.total();
    counts.unsupported = file.unsupported.values().sum();
    let tol = Tolerances::spike();
    let mut bodies_built = 0usize;
    let mut body_faces = 0usize;
    let mut body_errors = Vec::new();
    for solid in &file.solids {
        match ocad_step::solid_body(&file, solid.id, &tol) {
            Ok(body) => {
                bodies_built += 1;
                body_faces += body.topo().len_faces();
            }
            Err(e) => body_errors.push(format!("solid {}: {e}", solid.id)),
        }
    }
    let error = if body_errors.is_empty() {
        None
    } else {
        Some(body_errors.join("; "))
    };
    (
        true,
        true,
        counts,
        bodies_built,
        file.solids.len(),
        body_faces,
        error,
    )
}

fn write_import_tsv(path: &Path, rows: &[ImportRow]) -> Result<(), String> {
    let mut out = String::from(
        "part\tkind\tparsed\tmapped\tentities\tfaces\tedges\tvertices\tsolids\tshells\tunsupported\tbodies_built\tbody_faces\terror\n",
    );
    for r in rows {
        let error = r
            .error
            .as_deref()
            .unwrap_or("")
            .replace(['\t', '\n', '\r'], " ");
        let _ = writeln!(
            out,
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
            r.part,
            r.kind,
            r.parsed,
            r.mapped,
            r.entities,
            r.faces,
            r.edges,
            r.vertices,
            r.solids,
            r.shells,
            r.unsupported,
            r.bodies_built,
            r.body_faces,
            error
        );
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recognizes_step_extensions() {
        assert!(is_step(Path::new("a.step")));
        assert!(is_step(Path::new("a.STP")));
        assert!(!is_step(Path::new("a.truth.json")));
    }
}
