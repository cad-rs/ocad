//! STEP corpus tracking driver: fetches pinned read-only snapshots of the
//! step-conformance parts and (optionally) the NIST PMI STEP archive, builds a
//! normalized catalog, and compares two snapshots. The run commands can
//! also point straight at a local OCCT test-dataset directory (`--occt`)
//! without copying anything into the corpus tree.
//!
//! Invocation:
//!   cargo xtask step-corpus fetch [--dir DIR] [--rev REV] [--nist]
//!   cargo xtask step-corpus report [--dir DIR] [--out DIR]
//!   cargo xtask step-corpus diff --old DIR --new DIR [--out FILE]
//!   cargo xtask step-corpus import [--dir DIR] [--out FILE] [--filter TEXT] [--nist] [--occt] [--occt-dir DIR]
//!   cargo xtask step-corpus semantic-roundtrip [--dir DIR] [--out FILE] [--filter TEXT] [--nist] [--occt] [--occt-dir DIR] [--mapped]

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use ocad_math::Tolerances;
use ocad_step::{DocumentDomain, Driver, GeometryMapper, MappedFile, Param};
use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::corpus_common::{
    ensure_checkout, file_sha256, read_json, rel_path, repo_root, short, take_value, verify_head,
    walk_files, write_json,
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
/// The local OCCT test-dataset checkout the run commands point at with
/// `--occt` (the same database the probe drivers use); files are read in
/// place, never copied into the corpus tree.
const OCCT_DATASET_STEP_DIR: &str = "/Users/alex/works/opencascade-dataset-7.9.0/step";

pub fn run(args: &[String]) -> Result<(), String> {
    let Some(command) = args.first().map(String::as_str) else {
        return Err(usage());
    };
    match command {
        "fetch" => cmd_fetch(&args[1..]),
        "report" => cmd_report(&args[1..]),
        "diff" => cmd_diff(&args[1..]),
        "import" => cmd_import(&args[1..]),
        "pmi" => cmd_pmi(&args[1..]),
        "annotation" => cmd_annotation(&args[1..]),
        "mapping" => cmd_mapping(&args[1..]),
        "geometry" => cmd_geometry(&args[1..]),
        "feature" => cmd_feature(&args[1..]),
        "fea" => cmd_fea(&args[1..]),
        "kinematics" => cmd_kinematics(&args[1..]),
        "write-roundtrip" => cmd_write_roundtrip(&args[1..]),
        "document-roundtrip" => cmd_document_roundtrip(&args[1..]),
        "semantic-roundtrip" => cmd_semantic_roundtrip(&args[1..]),
        "mesh" => crate::step_mesh::run(&args[1..]),
        "coverage" => crate::step_coverage::run(&args[1..]),
        other => Err(format!("unknown step-corpus command {other}; {}", usage())),
    }
}

fn usage() -> String {
    "usage: cargo xtask step-corpus <fetch|report|diff|import|pmi|annotation|mapping|geometry|feature|fea|kinematics|write-roundtrip|document-roundtrip|semantic-roundtrip|mesh|coverage> [...]\
     \n  fetch  [--dir DIR] [--rev REV] [--nist]\
     \n  report [--dir DIR] [--out DIR]\
     \n  diff   --old DIR --new DIR [--out FILE]\
     \n  import [--dir DIR] [--out FILE] [--filter TEXT] [--nist] [--occt] [--occt-dir DIR]\
     \n  pmi    [--dir DIR] [--out FILE] [--filter TEXT] [--nist] [--occt] [--occt-dir DIR]\
     \n  annotation [--dir DIR] [--out FILE] [--filter TEXT] [--nist] [--occt] [--occt-dir DIR]\
     \n  mapping [--dir DIR] [--out FILE] [--filter TEXT] [--nist] [--occt] [--occt-dir DIR]\
     \n  feature [--dir DIR] [--out FILE] [--filter TEXT] [--nist] [--occt] [--occt-dir DIR]\
     \n  fea    [--dir DIR] [--out FILE] [--filter TEXT] [--nist] [--occt] [--occt-dir DIR]\
     \n  kinematics [--dir DIR] [--out FILE] [--filter TEXT] [--nist] [--occt] [--occt-dir DIR]\
     \n  write-roundtrip [--dir DIR] [--out FILE] [--filter TEXT] [--nist] [--occt] [--occt-dir DIR] [--assembly] [--dump DIR]\
     \n  document-roundtrip [--dir DIR] [--out FILE] [--filter TEXT] [--nist] [--occt] [--occt-dir DIR]\
     \n  semantic-roundtrip [--dir DIR] [--out FILE] [--filter TEXT] [--nist] [--occt] [--occt-dir DIR] [--mapped]\
     \n  mesh   [--dir DIR] [--out FILE] [--filter TEXT] [--tolerance T] [--tolerances a,b,c] [--nist] [--write-meshes DIR]\n         [--reference-tolerance T] [--ref-dir DIR] [--occt-root DIR] [--refresh-reference] [--no-reference]"
        .into()
}

fn default_dir() -> PathBuf {
    repo_root().join(DEFAULT_DIR)
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
struct Snapshot {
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
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--rev" => rev = take_value(args, &mut i, "--rev")?,
            "--nist" => with_nist = true,
            other => return Err(format!("unknown fetch argument {other}")),
        }
        i += 1;
    }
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
        repo_rev: commit.clone(),
        nist_archive_sha256: nist_sha,
    };
    write_json(&dir.join("snapshot.json"), &snapshot)?;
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
    let mut snapshot: Snapshot = read_json(
        &dir.join("snapshot.json"),
        &format!(
            "run `cargo xtask step-corpus fetch --dir {}` first",
            dir.display()
        ),
    )?;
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
        write_json(&out, &json)?;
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

/// Which file set a run command enumerates.
pub(crate) enum CorpusSource {
    /// The step-conformance repo parts under `<dir>/repo/corpus`.
    Repo,
    /// The NIST PMI archive files under `<dir>/nist`.
    Nist,
    /// The local OCCT test dataset, read in place from its own root.
    Occt(PathBuf),
}

/// One STEP file selected for a corpus run, with its truth file when present.
pub(crate) struct CorpusPart {
    /// Corpus-relative path (or NIST-relative path).
    pub rel: String,
    /// `generated`, `freeform`, `shop`, or `nist`.
    pub kind: String,
    /// Absolute file path.
    pub path: PathBuf,
    /// Truth JSON next to a generated part, when present.
    pub truth: Option<PathBuf>,
}

/// Candidate STEP files of a corpus directory, in sorted order.
pub(crate) fn corpus_parts(dir: &Path, source: &CorpusSource) -> Result<Vec<CorpusPart>, String> {
    let mut out = Vec::new();
    match source {
        CorpusSource::Occt(root) => {
            let mut files = Vec::new();
            walk_files(root, &mut files)?;
            for path in files {
                let is_step = path.extension().is_some_and(|ext| {
                    let ext = ext.to_ascii_lowercase();
                    ext == "step" || ext == "stp"
                });
                if !is_step {
                    continue;
                }
                let rel = path
                    .strip_prefix(root)
                    .map_err(|_| format!("{} is outside {}", path.display(), root.display()))?
                    .to_string_lossy()
                    .to_string();
                out.push(CorpusPart {
                    rel,
                    kind: "occt".to_string(),
                    path,
                    truth: None,
                });
            }
        }
        CorpusSource::Nist => {
            let scanned = scan(dir)?;
            let nist_root = dir.join("nist");
            for rel in &scanned.summary.nist_files {
                out.push(CorpusPart {
                    rel: rel.clone(),
                    kind: "nist".to_string(),
                    path: nist_root.join(rel),
                    truth: None,
                });
            }
        }
        CorpusSource::Repo => {
            let scanned = scan(dir)?;
            let corpus = dir.join("repo").join("corpus");
            for part in &scanned.summary.parts {
                let path = corpus.join(&part.path);
                let truth = path.with_extension("truth.json");
                out.push(CorpusPart {
                    rel: part.path.clone(),
                    kind: part.kind.clone(),
                    path,
                    truth: truth.is_file().then_some(truth),
                });
            }
        }
    }
    out.sort_by(|a, b| a.rel.cmp(&b.rel));
    Ok(out)
}

/// Resolves the run source from the `--nist` / `--occt` / `--occt-dir`
/// flags; the two non-default sources are mutually exclusive.
pub(crate) fn corpus_source(
    with_nist: bool,
    with_occt: bool,
    occt_dir: Option<PathBuf>,
) -> Result<CorpusSource, String> {
    if with_nist && with_occt {
        return Err("--nist and --occt pick different sources; pass one".to_string());
    }
    if with_occt {
        let root = occt_dir.unwrap_or_else(|| PathBuf::from(OCCT_DATASET_STEP_DIR));
        if !root.is_dir() {
            return Err(format!(
                "OCCT dataset step dir not found at {}; download the opencascade test database or pass --occt-dir DIR",
                root.display()
            ));
        }
        return Ok(CorpusSource::Occt(root));
    }
    if with_nist {
        return Ok(CorpusSource::Nist);
    }
    Ok(CorpusSource::Repo)
}

/// Checks the preserved raw STEP document path over a corpus: every part is
/// parsed, written through `write_document`, parsed again, and its header and
/// complete raw entity table must match.
fn cmd_document_roundtrip(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut with_nist = false;
    let mut with_occt = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            "--nist" => with_nist = true,
            "--occt" => with_occt = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            other => return Err(format!("unknown document-roundtrip argument {other}")),
        }
        i += 1;
    }
    let source = corpus_source(with_nist, with_occt, occt_dir)?;
    let out_path = out.unwrap_or_else(|| {
        dir.join("report").join(match &source {
            CorpusSource::Nist => "document_roundtrip_nist.tsv",
            CorpusSource::Occt(_) => "document_roundtrip_occt.tsv",
            CorpusSource::Repo => "document_roundtrip.tsv",
        })
    });
    let parts = corpus_parts(&dir, &source)?;
    let mut rows = Vec::new();
    let mut clean = 0usize;
    let mut failed = 0usize;
    let mut total_entities = 0usize;
    let mut total_bytes = 0usize;
    for part in &parts {
        if let Some(filter) = &filter {
            if !part.rel.contains(filter.as_str()) {
                continue;
            }
        }
        let outcome = document_roundtrip_part(&part.path);
        match outcome {
            Ok((entities, bytes)) => {
                clean += 1;
                total_entities += entities;
                total_bytes += bytes;
                rows.push(format!(
                    "{}\t{}\t{}\t{}\t",
                    part.rel, part.kind, entities, bytes
                ));
            }
            Err(error) => {
                failed += 1;
                rows.push(format!(
                    "{}\t{}\t0\t0\t{}",
                    part.rel,
                    part.kind,
                    error.replace(['\t', '\n'], " ")
                ));
            }
        }
    }
    fs::create_dir_all(out_path.parent().unwrap_or_else(|| Path::new(".")))
        .map_err(|e| format!("cannot create report directory: {e}"))?;
    let mut text = String::from("part\tkind\tentities\tbytes\terror\n");
    for row in rows {
        text.push_str(&row);
        text.push('\n');
    }
    fs::write(&out_path, text).map_err(|e| format!("cannot write {}: {e}", out_path.display()))?;
    println!(
        "step-corpus document-roundtrip: files={} clean={} failed={} entities={} bytes={}",
        clean + failed,
        clean,
        failed,
        total_entities,
        total_bytes
    );
    println!("wrote {}", out_path.display());
    Ok(())
}

fn document_roundtrip_part(path: &Path) -> Result<(usize, usize), String> {
    let bytes = fs::read(path).map_err(|e| format!("read: {e}"))?;
    let first = crate::step_parse::parse_mapped(&bytes)?;
    let written = ocad_step::write_document(&first, &ocad_step::StepWriteOptions::default())
        .map_err(|e| format!("write: {e}"))?;
    let second = crate::step_parse::parse_mapped(written.as_bytes())?;
    if first.header != second.header {
        return Err("header changed through document round trip".to_string());
    }
    if first.entities != second.entities {
        return Err("raw entity table changed through document round trip".to_string());
    }
    Ok((first.entities.len(), written.len()))
}

fn domain_label(domain: DocumentDomain) -> &'static str {
    match domain {
        DocumentDomain::Pmi => "pmi",
        DocumentDomain::Annotation => "annotation",
        DocumentDomain::Feature => "feature",
        DocumentDomain::Fea => "fea",
        DocumentDomain::Kinematics => "kinematics",
        DocumentDomain::Mapping => "mapping",
        DocumentDomain::Validation => "validation",
        DocumentDomain::Tessellated => "tessellated",
        DocumentDomain::Csg => "csg",
        DocumentDomain::Style => "style",
        DocumentDomain::Groups => "groups",
    }
}

struct SemanticRoundtripOutcome {
    domains: Vec<DocumentDomain>,
    entities_in: usize,
    entities_out: usize,
    bytes: usize,
    mapped: &'static str,
}

fn collect_param_references(params: &[Param], out: &mut Vec<u64>) {
    for param in params {
        match param {
            Param::Reference(id) => out.push(*id),
            Param::List(items) => collect_param_references(items, out),
            Param::Typed(_, inner) => {
                collect_param_references(std::slice::from_ref(inner.as_ref()), out)
            }
            _ => {}
        }
    }
}

macro_rules! count_fields {
    ($model:expr, $($field:ident),+ $(,)?) => {
        vec![$( (stringify!($field), $model.$field.len()) ),+]
    };
}

fn domain_counts(domain: DocumentDomain, file: &MappedFile) -> Vec<(&'static str, usize)> {
    match domain {
        DocumentDomain::Pmi => count_fields!(
            file.pmi,
            dimensions,
            geometric_tolerances,
            datums,
            annotation_planes,
            limits_and_fits,
            measure_qualifications,
            value_ranges,
            shape_aspects,
            shape_aspect_relationships,
            geometric_tolerance_relationships,
            item_usages,
            characterized_items,
        ),
        DocumentDomain::Annotation => count_fields!(
            file.annotations,
            models,
            views,
            cameras,
            view_volumes,
            planar_boxes,
            fill_areas,
            fill_area_occurrences,
            callouts,
            callout_relationships,
            occurrences,
            texts,
            composite_texts,
            tessellated_curve_sets,
            tessellated_geometric_sets,
            complex_triangulated_surface_sets,
            symbols,
            symbol_targets,
            symbol_colours,
            symbol_styles,
            leaders,
            associations,
            fonts,
            drawing_definitions,
            drawing_revisions,
            drawing_sheet_revisions,
            drawing_sheet_revision_usages,
            draughting_titles,
        ),
        DocumentDomain::Feature => count_fields!(
            file.features,
            constructive_geometry_representations,
            constructive_geometry_relationships,
            feature_component_definitions,
            feature_relations,
            feature_shape_aspects,
            operation_sequences,
            imported_reference_elements,
            functional_history_models,
            parametric_extrusions,
            edge_blends,
            make_from_usage_options,
            product_formation_relationships,
            apll_points,
        ),
        DocumentDomain::Fea => count_fields!(
            file.fea,
            models,
            model_definitions,
            data_environments,
            controls,
            control_steps,
            load_processes,
            control_result_relationships,
            states,
            output_request_states,
            state_relationships,
            results,
            result_sub_steps,
            structural_response_properties,
            structural_response_representations,
            nodes,
            node_sets,
            node_groups,
            coordinate_systems,
            arbitrary_coordinate_systems,
            parametric_points,
            elements,
            element_descriptors,
            element_groups,
            element_materials,
            material_properties,
            material_property_representations,
            element_geometric_relationships,
            analysis_items,
            volume_element_locations,
            volume_values_and_locations,
            volume_variable_values,
            boundary_variable_values,
            field_variable_values,
            freedoms_lists,
            freedom_coefficients,
            nodal_freedom_values,
            nodal_freedom_actions,
            constraints,
            constraint_values,
            mass_measures,
            element_coordinate_systems,
            curve_element_properties,
            curve_element_locations,
            curve_element_intervals,
            curve_element_end_offsets,
            curve_element_end_releases,
            section_relationships,
            groups,
            node_definitions,
            auxiliaries,
        ),
        DocumentDomain::Kinematics => count_fields!(
            file.kinematics,
            links,
            joints,
            oriented_joints,
            link_representations,
            link_associations,
            context_dependent_links,
            mechanism_representations,
            mechanism_states,
            topology_structures,
            properties,
            property_representations,
            property_mechanisms,
            pairs,
            pair_values,
            pair_relationships,
            rotations,
        ),
        DocumentDomain::Mapping => count_fields!(file.mappings, representation_maps, mapped_items,),
        DocumentDomain::Validation => count_fields!(file.validation, properties),
        DocumentDomain::Tessellated => count_fields!(
            file,
            coordinates_lists,
            tessellated_faces,
            tessellated_edges,
            tessellated_vertices,
            tessellated_wires,
            tessellated_point_sets,
            triangulated_surface_sets,
            tessellated_accuracy_representations,
            tessellated_shapes,
        ),
        DocumentDomain::Csg => count_fields!(file, csg_primitives, boolean_results),
        DocumentDomain::Style | DocumentDomain::Groups => count_fields!(
            file.metadata,
            item_names,
            colours,
            style_colours,
            style_assignments,
            surface_styles,
            curve_styles,
            point_styles,
            text_styles,
            styled_items,
            item_colours,
            plain_item_colours,
            item_curve_colours,
            plain_curve_colours,
            contextual_curve_colours,
            hidden_items,
            contextual_hidden_faces,
            contextual_face_colours,
            layers,
            curve_style_fonts,
            curve_style_font_patterns,
            externally_defined_text_fonts,
            presented_items,
            applied_presented_items,
            presentation_views,
            surface_texture_representations,
            presentation_representations,
            pre_defined_items,
            context_dependent_invisibilities,
            contextual_hidden_items,
            area_in_sets,
            presentation_relationships,
            groups,
            group_assignments,
            group_relationships,
        ),
    }
}

fn check_domain_model(
    domain: DocumentDomain,
    first: &MappedFile,
    second: &MappedFile,
) -> Result<(), String> {
    let before = domain_counts(domain, first);
    let after = domain_counts(domain, second);
    if before != after {
        let changes = before
            .iter()
            .zip(&after)
            .filter(|(left, right)| left.1 != right.1)
            .map(|((name, left), (_, right))| format!("{name} {left}->{right}"))
            .collect::<Vec<_>>()
            .join(", ");
        return Err(format!(
            "{} model changed after document rewrite ({changes})",
            domain_label(domain)
        ));
    }
    Ok(())
}

fn check_preserved_reference_closure(
    input: &MappedFile,
    output: &MappedFile,
) -> Result<(), String> {
    let input_ids: BTreeSet<u64> = input.entities.keys().copied().collect();
    let output_ids: BTreeSet<u64> = output.entities.keys().copied().collect();
    let mut references = Vec::new();
    for (id, entity) in &output.entities {
        references.clear();
        collect_param_references(&entity.params, &mut references);
        for &referenced in &references {
            if output_ids.contains(&referenced) {
                continue;
            }
            if input_ids.contains(&referenced) {
                return Err(format!("entity #{id} lost referenced entity #{referenced}"));
            }
            if input.entities.get(id) != Some(entity) {
                return Err(format!(
                    "rewritten entity #{id} references unknown entity #{referenced}"
                ));
            }
        }
    }
    Ok(())
}

fn missing_reference_targets(file: &MappedFile) -> BTreeSet<u64> {
    let ids: BTreeSet<u64> = file.entities.keys().copied().collect();
    let mut missing = BTreeSet::new();
    let mut references = Vec::new();
    for entity in file.entities.values() {
        references.clear();
        collect_param_references(&entity.params, &mut references);
        for &referenced in &references {
            if !ids.contains(&referenced) {
                missing.insert(referenced);
            }
        }
    }
    missing
}

fn semantic_roundtrip_part(
    path: &Path,
    check_mapped: bool,
) -> Result<SemanticRoundtripOutcome, String> {
    let bytes = fs::read(path).map_err(|e| format!("read: {e}"))?;
    let first = crate::step_parse::parse_mapped(&bytes)?;
    let domains: Vec<DocumentDomain> = DocumentDomain::ALL
        .into_iter()
        .filter(|domain| domain.is_present(&first))
        .collect();
    let written = ocad_step::write_document_with_domains(
        &first,
        &domains,
        &ocad_step::StepWriteOptions::default(),
    )
    .map_err(|e| format!("write: {e}"))?;
    let second = crate::step_parse::parse_mapped(written.as_bytes())?;
    for &domain in &domains {
        check_domain_model(domain, &first, &second)?;
    }
    check_preserved_reference_closure(&first, &second)?;
    let mapped = if check_mapped {
        let input_missing = missing_reference_targets(&first);
        match ocad_step::write_mapped_document_step(
            &first,
            &Tolerances::spike(),
            &ocad_step::StepWriteOptions::default(),
        ) {
            Ok(document) => {
                let third = crate::step_parse::parse_mapped(document.as_bytes())?;
                let output_missing = missing_reference_targets(&third);
                if let Some(&missing) = output_missing
                    .iter()
                    .find(|referenced| !input_missing.contains(referenced))
                {
                    return Err(format!(
                        "mapped document references missing entity #{missing}"
                    ));
                }
                for &domain in &domains {
                    if matches!(domain, DocumentDomain::Tessellated | DocumentDomain::Csg) {
                        continue;
                    }
                    if !domain.is_present(&third) {
                        return Err(format!(
                            "mapped document lost {} records",
                            domain_label(domain)
                        ));
                    }
                }
                "ok"
            }
            Err(ocad_step::WriteError::NoBodies) => "no_brep",
            Err(error) => return Err(format!("mapped-write: {error}")),
        }
    } else {
        ""
    };
    Ok(SemanticRoundtripOutcome {
        domains,
        entities_in: first.entities.len(),
        entities_out: second.entities.len(),
        bytes: written.len(),
        mapped,
    })
}

fn cmd_semantic_roundtrip(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut with_nist = false;
    let mut with_occt = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut check_mapped = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            "--nist" => with_nist = true,
            "--occt" => with_occt = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            "--mapped" => check_mapped = true,
            other => return Err(format!("unknown semantic-roundtrip argument {other}")),
        }
        i += 1;
    }
    let source = corpus_source(with_nist, with_occt, occt_dir)?;
    let out_path = out.unwrap_or_else(|| {
        dir.join("report").join(match &source {
            CorpusSource::Nist => "semantic_roundtrip_nist.tsv",
            CorpusSource::Occt(_) => "semantic_roundtrip_occt.tsv",
            CorpusSource::Repo => "semantic_roundtrip.tsv",
        })
    });
    let parts = corpus_parts(&dir, &source)?;
    let mut rows = Vec::new();
    let mut clean = 0usize;
    let mut failed = 0usize;
    let mut mapped_ok = 0usize;
    let mut mapped_no_brep = 0usize;
    let mut domain_files: BTreeMap<&'static str, usize> = DocumentDomain::ALL
        .iter()
        .map(|d| (domain_label(*d), 0))
        .collect();
    for part in &parts {
        if let Some(filter) = &filter {
            if !part.rel.contains(filter.as_str()) {
                continue;
            }
        }
        match semantic_roundtrip_part(&part.path, check_mapped) {
            Ok(outcome) => {
                clean += 1;
                for domain in &outcome.domains {
                    *domain_files.entry(domain_label(*domain)).or_insert(0) += 1;
                }
                match outcome.mapped {
                    "ok" => mapped_ok += 1,
                    "no_brep" => mapped_no_brep += 1,
                    _ => {}
                }
                let names = outcome
                    .domains
                    .iter()
                    .map(|&domain| domain_label(domain))
                    .collect::<Vec<_>>()
                    .join(",");
                rows.push(format!(
                    "{}\t{}\t{}\t{}\t{}\t{}\t{}\t",
                    part.rel,
                    part.kind,
                    names,
                    outcome.entities_in,
                    outcome.entities_out,
                    outcome.bytes,
                    outcome.mapped
                ));
            }
            Err(error) => {
                failed += 1;
                rows.push(format!(
                    "{}\t{}\t0\t0\t0\t0\t\t{}",
                    part.rel,
                    part.kind,
                    error.replace(['\t', '\n'], " ")
                ));
            }
        }
    }
    fs::create_dir_all(out_path.parent().unwrap_or_else(|| Path::new(".")))
        .map_err(|e| format!("cannot create report directory: {e}"))?;
    let mut text =
        String::from("part\tkind\tdomains\tentities_in\tentities_out\tbytes\tmapped\terror\n");
    for row in rows {
        text.push_str(&row);
        text.push('\n');
    }
    fs::write(&out_path, text).map_err(|e| format!("cannot write {}: {e}", out_path.display()))?;
    println!(
        "step-corpus semantic-roundtrip: files={} clean={} failed={} mapped_ok={} mapped_no_brep={}",
        clean + failed,
        clean,
        failed,
        mapped_ok,
        mapped_no_brep
    );
    let counts = DocumentDomain::ALL
        .iter()
        .map(|&domain| {
            let label = domain_label(domain);
            format!("{label}={}", domain_files.get(label).copied().unwrap_or(0))
        })
        .collect::<Vec<_>>()
        .join(" ");
    println!("  domains: {counts}");
    println!("wrote {}", out_path.display());
    Ok(())
}

fn cmd_import(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut with_nist = false;
    let mut with_occt = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            "--nist" => with_nist = true,
            "--occt" => with_occt = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            other => return Err(format!("unknown import argument {other}")),
        }
        i += 1;
    }
    let source = corpus_source(with_nist, with_occt, occt_dir)?;
    let out_path = out.unwrap_or_else(|| {
        dir.join("report").join(match &source {
            CorpusSource::Nist => "import_nist.tsv",
            CorpusSource::Occt(_) => "import_occt.tsv",
            CorpusSource::Repo => "import.tsv",
        })
    });
    let candidates: Vec<(String, String, PathBuf)> = corpus_parts(&dir, &source)?
        .into_iter()
        .map(|part| (part.rel, part.kind, part.path))
        .collect();
    let mut rows = Vec::new();
    let mut imported = 0usize;
    let mut mapped = 0usize;
    let mut bodies_built = 0usize;
    let mut body_failed = 0usize;
    let mut sheets_built = 0usize;
    let mut sheet_failed = 0usize;
    for (part, kind, path) in &candidates {
        if let Some(filter) = &filter {
            if !part.contains(filter.as_str()) {
                continue;
            }
        }
        let outcome = import_part(path);
        if outcome.parsed {
            imported += 1;
        }
        if outcome.mapped {
            mapped += 1;
        }
        bodies_built += outcome.bodies_built;
        body_failed += outcome.body_count - outcome.bodies_built;
        sheets_built += outcome.sheets_built;
        sheet_failed += outcome.sheet_count - outcome.sheets_built;
        rows.push(ImportRow {
            part: part.clone(),
            kind: kind.clone(),
            parsed: outcome.parsed,
            mapped: outcome.mapped,
            faces: outcome.counts.faces,
            edges: outcome.counts.edges,
            vertices: outcome.counts.vertices,
            solids: outcome.counts.solids,
            shells: outcome.counts.shells,
            shell_models: outcome.counts.shell_models,
            entities: outcome.counts.entities,
            unsupported: outcome.counts.unsupported,
            bodies_built: outcome.bodies_built,
            body_faces: outcome.body_faces,
            sheets_built: outcome.sheets_built,
            sheet_faces: outcome.sheet_faces,
            sheet_error: outcome.sheet_error,
            error: outcome.error,
        });
    }
    fs::create_dir_all(out_path.parent().unwrap_or_else(|| Path::new(".")))
        .map_err(|e| format!("cannot create report directory: {e}"))?;
    write_import_tsv(&out_path, &rows)?;
    println!(
        "step-corpus import: parts={} parsed={} mapped={} bodies_built={} body_failed={} \
sheets_built={} sheet_failed={}",
        rows.len(),
        imported,
        mapped,
        bodies_built,
        body_failed,
        sheets_built,
        sheet_failed
    );
    for row in rows.iter().filter(|r| r.error.is_some()) {
        if let Some(err) = &row.error {
            println!("  {}: {}", row.part, err);
        }
    }
    for row in rows.iter().filter(|r| r.sheet_error.is_some()) {
        if let Some(err) = &row.sheet_error {
            println!("  {} (sheet): {}", row.part, err);
        }
    }
    println!("wrote {}", out_path.display());
    Ok(())
}

/// Summarizes semantic PMI records extracted from each corpus file:
/// dimensions, geometric tolerances, datums (with target datums),
/// annotation-plane associations and the residual GD&T link/aspect records.
fn cmd_pmi(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut with_nist = false;
    let mut with_occt = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            "--nist" => with_nist = true,
            "--occt" => with_occt = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            other => return Err(format!("unknown pmi argument {other}")),
        }
        i += 1;
    }
    let source = corpus_source(with_nist, with_occt, occt_dir)?;
    let out_path = out.unwrap_or_else(|| {
        dir.join("report").join(match &source {
            CorpusSource::Nist => "pmi_nist.tsv",
            CorpusSource::Occt(_) => "pmi_occt.tsv",
            CorpusSource::Repo => "pmi.tsv",
        })
    });
    let candidates: Vec<(String, String, PathBuf)> = corpus_parts(&dir, &source)?
        .into_iter()
        .map(|part| (part.rel, part.kind, part.path))
        .collect();
    let mut rows = Vec::new();
    let mut dimensions = 0usize;
    let mut tolerances = 0usize;
    let mut datums = 0usize;
    let mut targets = 0usize;
    let mut planes = 0usize;
    let mut shape_aspects = 0usize;
    let mut shape_aspect_relationships = 0usize;
    let mut limits_and_fits = 0usize;
    let mut measure_qualifications = 0usize;
    let mut value_ranges = 0usize;
    let mut tolerance_relationships = 0usize;
    let mut item_usages = 0usize;
    let mut characterized_items = 0usize;
    let mut errors = 0usize;
    for (part, kind, path) in &candidates {
        if let Some(filter) = &filter {
            if !part.contains(filter.as_str()) {
                continue;
            }
        }
        let bytes = fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let row = match crate::step_parse::parse_mapped(&bytes) {
            Ok(file) => {
                let pmi = file.pmi();
                let target_count = pmi.datums.iter().map(|d| d.targets.len()).sum::<usize>();
                dimensions += pmi.dimensions.len();
                tolerances += pmi.geometric_tolerances.len();
                datums += pmi.datums.len();
                targets += target_count;
                planes += pmi.annotation_planes.len();
                shape_aspects += pmi.shape_aspects.len();
                shape_aspect_relationships += pmi.shape_aspect_relationships.len();
                limits_and_fits += pmi.limits_and_fits.len();
                measure_qualifications += pmi.measure_qualifications.len();
                value_ranges += pmi.value_ranges.len();
                tolerance_relationships += pmi.geometric_tolerance_relationships.len();
                item_usages += pmi.item_usages.len();
                characterized_items += pmi.characterized_items.len();
                PmiRow {
                    part: part.clone(),
                    kind: kind.clone(),
                    dimensions: pmi.dimensions.len(),
                    tolerances: pmi.geometric_tolerances.len(),
                    datums: pmi.datums.len(),
                    targets: target_count,
                    annotation_planes: pmi.annotation_planes.len(),
                    shape_aspects: pmi.shape_aspects.len(),
                    shape_aspect_relationships: pmi.shape_aspect_relationships.len(),
                    limits_and_fits: pmi.limits_and_fits.len(),
                    measure_qualifications: pmi.measure_qualifications.len(),
                    value_ranges: pmi.value_ranges.len(),
                    tolerance_relationships: pmi.geometric_tolerance_relationships.len(),
                    item_usages: pmi.item_usages.len(),
                    characterized_items: pmi.characterized_items.len(),
                    error: None,
                }
            }
            Err(e) => {
                errors += 1;
                PmiRow {
                    part: part.clone(),
                    kind: kind.clone(),
                    dimensions: 0,
                    tolerances: 0,
                    datums: 0,
                    targets: 0,
                    annotation_planes: 0,
                    shape_aspects: 0,
                    shape_aspect_relationships: 0,
                    limits_and_fits: 0,
                    measure_qualifications: 0,
                    value_ranges: 0,
                    tolerance_relationships: 0,
                    item_usages: 0,
                    characterized_items: 0,
                    error: Some(e),
                }
            }
        };
        rows.push(row);
    }
    fs::create_dir_all(out_path.parent().unwrap_or_else(|| Path::new(".")))
        .map_err(|e| format!("cannot create report directory: {e}"))?;
    let mut text = String::from(
        "part\tkind\tdimensions\ttolerances\tdatums\ttarget_datums\tannotation_planes\tshape_aspects\tshape_aspect_relationships\tlimits_and_fits\tmeasure_qualifications\tvalue_ranges\ttolerance_relationships\titem_usages\tcharacterized_items\terror\n",
    );
    for row in &rows {
        let error = row
            .error
            .as_deref()
            .unwrap_or("")
            .replace(['\t', '\n', '\r'], " ");
        let _ = writeln!(
            text,
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
            row.part,
            row.kind,
            row.dimensions,
            row.tolerances,
            row.datums,
            row.targets,
            row.annotation_planes,
            row.shape_aspects,
            row.shape_aspect_relationships,
            row.limits_and_fits,
            row.measure_qualifications,
            row.value_ranges,
            row.tolerance_relationships,
            row.item_usages,
            row.characterized_items,
            error
        );
    }
    fs::write(&out_path, text).map_err(|e| format!("cannot write {}: {e}", out_path.display()))?;
    println!(
        "step-corpus pmi: parts={} dimensions={} tolerances={} datums={} target_datums={} annotation_planes={} shape_aspects={} shape_aspect_relationships={} limits_and_fits={} measure_qualifications={} value_ranges={} tolerance_relationships={} item_usages={} characterized_items={} errors={}",
        rows.len(),
        dimensions,
        tolerances,
        datums,
        targets,
        planes,
        shape_aspects,
        shape_aspect_relationships,
        limits_and_fits,
        measure_qualifications,
        value_ranges,
        tolerance_relationships,
        item_usages,
        characterized_items,
        errors
    );
    for row in &rows {
        if let Some(error) = &row.error {
            println!("  {}: {error}", row.part);
        }
    }
    println!("wrote {}", out_path.display());
    Ok(())
}

struct PmiRow {
    part: String,
    kind: String,
    dimensions: usize,
    tolerances: usize,
    datums: usize,
    targets: usize,
    annotation_planes: usize,
    shape_aspects: usize,
    shape_aspect_relationships: usize,
    limits_and_fits: usize,
    measure_qualifications: usize,
    value_ranges: usize,
    tolerance_relationships: usize,
    item_usages: usize,
    characterized_items: usize,
    error: Option<String>,
}

/// Summarizes kinematics records extracted from each corpus file.
fn cmd_kinematics(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut with_nist = false;
    let mut with_occt = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            "--nist" => with_nist = true,
            "--occt" => with_occt = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            other => return Err(format!("unknown kinematics argument {other}")),
        }
        i += 1;
    }
    let source = corpus_source(with_nist, with_occt, occt_dir)?;
    let out_path = out.unwrap_or_else(|| {
        dir.join("report").join(match &source {
            CorpusSource::Nist => "kinematics_nist.tsv",
            CorpusSource::Occt(_) => "kinematics_occt.tsv",
            CorpusSource::Repo => "kinematics.tsv",
        })
    });
    let candidates: Vec<(String, String, PathBuf)> = corpus_parts(&dir, &source)?
        .into_iter()
        .map(|part| (part.rel, part.kind, part.path))
        .collect();
    let mut text = String::from(
        "part\tkind\tlinks\tjoints\toriented_joints\tlink_representations\tlink_associations\tcontext_dependent_links\tmechanism_representations\tmechanism_states\ttopology_structures\tproperties\tproperty_representations\tproperty_mechanisms\tpairs\tpair_values\tpair_relationships\trotations\terrors\n",
    );
    let mut totals = [0usize; 15];
    let mut rotation_total = 0usize;
    let mut errors = 0usize;
    let mut parts = 0usize;
    for (part, kind, path) in &candidates {
        if let Some(filter) = &filter {
            if !part.contains(filter.as_str()) {
                continue;
            }
        }
        parts += 1;
        let bytes = fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        match crate::step_parse::parse_mapped(&bytes) {
            Ok(file) => {
                let kinematics = file.kinematics();
                let values = [
                    kinematics.links.len(),
                    kinematics.joints.len(),
                    kinematics.oriented_joints.len(),
                    kinematics.link_representations.len(),
                    kinematics.link_associations.len(),
                    kinematics.context_dependent_links.len(),
                    kinematics.mechanism_representations.len(),
                    kinematics.mechanism_states.len(),
                    kinematics.topology_structures.len(),
                    kinematics.properties.len(),
                    kinematics.property_representations.len(),
                    kinematics.property_mechanisms.len(),
                    kinematics.pairs.len(),
                    kinematics.pair_values.len(),
                    kinematics.pair_relationships.len(),
                ];
                let rotations = kinematics.rotations.len();
                rotation_total += rotations;
                for (total, value) in totals.iter_mut().zip(values) {
                    *total += value;
                }
                let _ = write!(text, "{part}\t{kind}");
                for value in values {
                    let _ = write!(text, "\t{value}");
                }
                let _ = writeln!(text, "\t{rotations}\t");
            }
            Err(error) => {
                errors += 1;
                let error = error.replace(['\t', '\n', '\r'], " ");
                let zeros = "\t0".repeat(54);
                let _ = writeln!(text, "{part}\t{kind}{zeros}\t{error}");
            }
        }
    }
    fs::create_dir_all(out_path.parent().unwrap_or_else(|| Path::new(".")))
        .map_err(|e| format!("cannot create report directory: {e}"))?;
    fs::write(&out_path, text).map_err(|e| format!("cannot write {}: {e}", out_path.display()))?;
    let total: usize = totals.iter().sum::<usize>() + rotation_total;
    println!(
        "step-corpus kinematics: parts={} records={} errors={}",
        parts, total, errors
    );
    println!("wrote {}", out_path.display());
    Ok(())
}

/// Summarizes finite-element analysis records extracted from each corpus
/// file.
fn cmd_fea(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut with_nist = false;
    let mut with_occt = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            "--nist" => with_nist = true,
            "--occt" => with_occt = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            other => return Err(format!("unknown fea argument {other}")),
        }
        i += 1;
    }
    let source = corpus_source(with_nist, with_occt, occt_dir)?;
    let out_path = out.unwrap_or_else(|| {
        dir.join("report").join(match &source {
            CorpusSource::Nist => "fea_nist.tsv",
            CorpusSource::Occt(_) => "fea_occt.tsv",
            CorpusSource::Repo => "fea.tsv",
        })
    });
    let candidates: Vec<(String, String, PathBuf)> = corpus_parts(&dir, &source)?
        .into_iter()
        .map(|part| (part.rel, part.kind, part.path))
        .collect();
    let mut text = String::from(
        "part\tkind\tmodels\tmodel_definitions\tdata_environments\tcontrols\tcontrol_steps\tload_processes\tcontrol_result_relationships\tstates\toutput_request_states\tstate_relationships\tresults\tresult_sub_steps\tstructural_response_properties\tstructural_response_representations\tnodes\tnode_sets\tnode_groups\tcoordinate_systems\tarbitrary_coordinate_systems\tparametric_points\telements\telement_descriptors\telement_groups\telement_materials\tmaterial_properties\tmaterial_property_representations\telement_geometric_relationships\tanalysis_items\tvolume_element_locations\tvolume_values_and_locations\tvolume_variable_values\tboundary_variable_values\tfield_variable_values\tfreedoms_lists\tfreedom_coefficients\tnodal_freedom_values\tnodal_freedom_actions\tconstraints\tconstraint_values\tmass_measures\tmesh_models\tmesh_nodes\tmesh_elements\tmesh_triangles\tmesh_issues\tresult_evaluations\tresult_nodal_values\tresult_volume_fields\tresult_volume_points\tresult_boundary_values\tresult_field_values\tresult_nodal_actions\tresult_constraint_values\tresult_issues\terrors\n",
    );
    let mut totals = [0usize; 54];
    let mut errors = 0usize;
    let mut parts = 0usize;
    for (part, kind, path) in &candidates {
        if let Some(filter) = &filter {
            if !part.contains(filter.as_str()) {
                continue;
            }
        }
        parts += 1;
        let bytes = fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        match crate::step_parse::parse_mapped(&bytes) {
            Ok(file) => {
                let features = file.fea();
                let meshes = file.fea_meshes();
                let mesh_models = meshes.len();
                let mesh_nodes = meshes.iter().map(|mesh| mesh.nodes.len()).sum::<usize>();
                let mesh_elements = meshes.iter().map(|mesh| mesh.elements.len()).sum::<usize>();
                let mesh_triangles = meshes
                    .iter()
                    .map(|mesh| mesh.boundary_triangles.len())
                    .sum::<usize>();
                let mesh_issues = meshes.iter().map(|mesh| mesh.issues.len()).sum::<usize>();
                let evaluations = file.fea_result_evaluations();
                let result_evaluations = evaluations.len();
                let result_nodal_values = evaluations
                    .iter()
                    .map(|evaluation| evaluation.nodal_values.len())
                    .sum::<usize>();
                let result_volume_fields = evaluations
                    .iter()
                    .map(|evaluation| evaluation.volume_fields.len())
                    .sum::<usize>();
                let result_volume_points = evaluations
                    .iter()
                    .flat_map(|evaluation| &evaluation.volume_fields)
                    .map(|field| field.values.len())
                    .sum::<usize>();
                let result_boundary_values = evaluations
                    .iter()
                    .map(|evaluation| evaluation.boundary_values.len())
                    .sum::<usize>();
                let result_field_values = evaluations
                    .iter()
                    .map(|evaluation| evaluation.field_variable_values.len())
                    .sum::<usize>();
                let result_nodal_actions = evaluations
                    .iter()
                    .map(|evaluation| evaluation.nodal_actions.len())
                    .sum::<usize>();
                let result_constraint_values = evaluations
                    .iter()
                    .map(|evaluation| evaluation.constraint_values.len())
                    .sum::<usize>();
                let result_issues = evaluations
                    .iter()
                    .map(|evaluation| evaluation.issues.len())
                    .sum::<usize>();
                let values = [
                    features.models.len(),
                    features.model_definitions.len(),
                    features.data_environments.len(),
                    features.controls.len(),
                    features.control_steps.len(),
                    features.load_processes.len(),
                    features.control_result_relationships.len(),
                    features.states.len(),
                    features.output_request_states.len(),
                    features.state_relationships.len(),
                    features.results.len(),
                    features.result_sub_steps.len(),
                    features.structural_response_properties.len(),
                    features.structural_response_representations.len(),
                    features.nodes.len(),
                    features.node_sets.len(),
                    features.node_groups.len(),
                    features.coordinate_systems.len(),
                    features.arbitrary_coordinate_systems.len(),
                    features.parametric_points.len(),
                    features.elements.len(),
                    features.element_descriptors.len(),
                    features.element_groups.len(),
                    features.element_materials.len(),
                    features.material_properties.len(),
                    features.material_property_representations.len(),
                    features.element_geometric_relationships.len(),
                    features.analysis_items.len(),
                    features.volume_element_locations.len(),
                    features.volume_values_and_locations.len(),
                    features.volume_variable_values.len(),
                    features.boundary_variable_values.len(),
                    features.field_variable_values.len(),
                    features.freedoms_lists.len(),
                    features.freedom_coefficients.len(),
                    features.nodal_freedom_values.len(),
                    features.nodal_freedom_actions.len(),
                    features.constraints.len(),
                    features.constraint_values.len(),
                    features.mass_measures.len(),
                    mesh_models,
                    mesh_nodes,
                    mesh_elements,
                    mesh_triangles,
                    mesh_issues,
                    result_evaluations,
                    result_nodal_values,
                    result_volume_fields,
                    result_volume_points,
                    result_boundary_values,
                    result_field_values,
                    result_nodal_actions,
                    result_constraint_values,
                    result_issues,
                ];
                for (total, value) in totals.iter_mut().zip(values) {
                    *total += value;
                }
                let _ = write!(text, "{part}\t{kind}");
                for value in values {
                    let _ = write!(text, "\t{value}");
                }
                text.push_str("\t\n");
            }
            Err(error) => {
                errors += 1;
                let error = error.replace(['\t', '\n', '\r'], " ");
                let _ = writeln!(
                    text,
                    "{part}\t{kind}\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t{error}"
                );
            }
        }
    }
    fs::create_dir_all(out_path.parent().unwrap_or_else(|| Path::new(".")))
        .map_err(|e| format!("cannot create report directory: {e}"))?;
    fs::write(&out_path, text).map_err(|e| format!("cannot write {}: {e}", out_path.display()))?;
    let total: usize = totals.iter().sum();
    println!(
        "step-corpus fea: parts={} records={} errors={}",
        parts, total, errors
    );
    println!("wrote {}", out_path.display());
    Ok(())
}

/// Summarizes feature and construction-history records extracted from each
/// corpus file.
fn cmd_feature(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut with_nist = false;
    let mut with_occt = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            "--nist" => with_nist = true,
            "--occt" => with_occt = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            other => return Err(format!("unknown feature argument {other}")),
        }
        i += 1;
    }
    let source = corpus_source(with_nist, with_occt, occt_dir)?;
    let out_path = out.unwrap_or_else(|| {
        dir.join("report").join(match &source {
            CorpusSource::Nist => "feature_nist.tsv",
            CorpusSource::Occt(_) => "feature_occt.tsv",
            CorpusSource::Repo => "feature.tsv",
        })
    });
    let candidates: Vec<(String, String, PathBuf)> = corpus_parts(&dir, &source)?
        .into_iter()
        .map(|part| (part.rel, part.kind, part.path))
        .collect();
    let mut text = String::from(
        "part\tkind\tconstructive_geometry_representations\tconstructive_geometry_relationships\tfeature_component_definitions\tfeature_relations\tfeature_shape_aspects\toperation_sequences\timported_reference_elements\tfunctional_history_models\tparametric_extrusions\tedge_blends\tmake_from_usage_options\tproduct_formation_relationships\tapll_points\terrors\n",
    );
    let mut totals = [0usize; 13];
    let mut errors = 0usize;
    let mut parts = 0usize;
    for (part, kind, path) in &candidates {
        if let Some(filter) = &filter {
            if !part.contains(filter.as_str()) {
                continue;
            }
        }
        parts += 1;
        let bytes = fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        match crate::step_parse::parse_mapped(&bytes) {
            Ok(file) => {
                let features = file.features();
                let values = [
                    features.constructive_geometry_representations.len(),
                    features.constructive_geometry_relationships.len(),
                    features.feature_component_definitions.len(),
                    features.feature_relations.len(),
                    features.feature_shape_aspects.len(),
                    features.operation_sequences.len(),
                    features.imported_reference_elements.len(),
                    features.functional_history_models.len(),
                    features.parametric_extrusions.len(),
                    features.edge_blends.len(),
                    features.make_from_usage_options.len(),
                    features.product_formation_relationships.len(),
                    features.apll_points.len(),
                ];
                for (total, value) in totals.iter_mut().zip(values) {
                    *total += value;
                }
                let _ = write!(text, "{part}\t{kind}");
                for value in values {
                    let _ = write!(text, "\t{value}");
                }
                text.push_str("\t\n");
            }
            Err(error) => {
                errors += 1;
                let error = error.replace(['\t', '\n', '\r'], " ");
                let _ = writeln!(
                    text,
                    "{part}\t{kind}\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t{error}"
                );
            }
        }
    }
    fs::create_dir_all(out_path.parent().unwrap_or_else(|| Path::new(".")))
        .map_err(|e| format!("cannot create report directory: {e}"))?;
    fs::write(&out_path, text).map_err(|e| format!("cannot write {}: {e}", out_path.display()))?;
    println!(
        "step-corpus feature: parts={} constructive_geometry_representations={} constructive_geometry_relationships={} feature_component_definitions={} feature_relations={} feature_shape_aspects={} operation_sequences={} imported_reference_elements={} functional_history_models={} parametric_extrusions={} edge_blends={} make_from_usage_options={} product_formation_relationships={} apll_points={} errors={}",
        parts,
        totals[0],
        totals[1],
        totals[2],
        totals[3],
        totals[4],
        totals[5],
        totals[6],
        totals[7],
        totals[8],
        totals[9],
        totals[10],
        totals[11],
        totals[12],
        errors
    );
    println!("wrote {}", out_path.display());
    Ok(())
}

/// Summarizes CSG, wireframe and profile records extracted from each corpus
/// file.
fn cmd_geometry(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut with_nist = false;
    let mut with_occt = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            "--nist" => with_nist = true,
            "--occt" => with_occt = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            other => return Err(format!("unknown geometry argument {other}")),
        }
        i += 1;
    }
    let source = corpus_source(with_nist, with_occt, occt_dir)?;
    let out_path = out.unwrap_or_else(|| {
        dir.join("report").join(match &source {
            CorpusSource::Nist => "geometry_nist.tsv",
            CorpusSource::Occt(_) => "geometry_occt.tsv",
            CorpusSource::Repo => "geometry.tsv",
        })
    });
    let candidates: Vec<(String, String, PathBuf)> = corpus_parts(&dir, &source)?
        .into_iter()
        .map(|part| (part.rel, part.kind, part.path))
        .collect();
    let mut text = String::from(
        "part\tkind\tcsg_primitives\tboolean_results\tcircular_closed_profiles\tconnected_edge_sets\tedge_based_wireframe_models\twireframe_representations\twireframe_2d_points\twireframe_2d_curves\terrors\n",
    );
    let mut totals = [0usize; 8];
    let mut errors = 0usize;
    let mut parts = 0usize;
    for (part, kind, path) in &candidates {
        if let Some(filter) = &filter {
            if !part.contains(filter.as_str()) {
                continue;
            }
        }
        parts += 1;
        let bytes = fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        match crate::step_parse::parse_mapped(&bytes) {
            Ok(file) => {
                let wireframe_2d = file.wireframe_2d_geometries();
                let values = [
                    file.csg_primitives.len(),
                    file.boolean_results.len(),
                    file.circular_closed_profiles.len(),
                    file.connected_edge_sets.len(),
                    file.edge_based_wireframe_models.len(),
                    file.wireframe_representations.len(),
                    wireframe_2d
                        .iter()
                        .map(|geometry| geometry.points.len())
                        .sum(),
                    wireframe_2d
                        .iter()
                        .map(|geometry| geometry.curves.len())
                        .sum(),
                ];
                for (total, value) in totals.iter_mut().zip(values) {
                    *total += value;
                }
                let _ = write!(text, "{part}\t{kind}");
                for value in values {
                    let _ = write!(text, "\t{value}");
                }
                text.push_str("\t\n");
            }
            Err(error) => {
                errors += 1;
                let error = error.replace(['\t', '\n', '\r'], " ");
                let _ = writeln!(text, "{part}\t{kind}\t0\t0\t0\t0\t0\t0\t0\t0\t{error}");
            }
        }
    }
    fs::create_dir_all(out_path.parent().unwrap_or_else(|| Path::new(".")))
        .map_err(|e| format!("cannot create report directory: {e}"))?;
    fs::write(&out_path, text).map_err(|e| format!("cannot write {}: {e}", out_path.display()))?;
    println!(
        "step-corpus geometry: parts={} csg_primitives={} boolean_results={} circular_closed_profiles={} connected_edge_sets={} edge_based_wireframe_models={} wireframe_representations={} wireframe_2d_points={} wireframe_2d_curves={} errors={}",
        parts,
        totals[0],
        totals[1],
        totals[2],
        totals[3],
        totals[4],
        totals[5],
        totals[6],
        totals[7],
        errors
    );
    println!("wrote {}", out_path.display());
    Ok(())
}

/// Summarizes annotation presentation records extracted from each corpus
/// file: callouts, occurrences, text, symbols, leaders, views and models.
fn cmd_annotation(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut with_nist = false;
    let mut with_occt = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            "--nist" => with_nist = true,
            "--occt" => with_occt = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            other => return Err(format!("unknown annotation argument {other}")),
        }
        i += 1;
    }
    let source = corpus_source(with_nist, with_occt, occt_dir)?;
    let out_path = out.unwrap_or_else(|| {
        dir.join("report").join(match &source {
            CorpusSource::Nist => "annotation_nist.tsv",
            CorpusSource::Occt(_) => "annotation_occt.tsv",
            CorpusSource::Repo => "annotation.tsv",
        })
    });
    let candidates: Vec<(String, String, PathBuf)> = corpus_parts(&dir, &source)?
        .into_iter()
        .map(|part| (part.rel, part.kind, part.path))
        .collect();
    let mut text = String::from(
        "part\tkind\tmodels\tviews\tcameras\tcallouts\toccurrences\ttexts\tcomposite_texts\tsymbols\tleaders\tassociations\tdrawings\ttessellated_curve_sets\ttessellated_geometric_sets\tcomplex_triangulated_surface_sets\tgeometry_occurrences\tgeometry_curves\tgeometry_triangles\tpresentation_occurrences\tpresentation_leaders\tpresentation_texts\tpresentation_symbols\terrors\n",
    );
    let mut totals = [0usize; 21];
    let mut errors = 0usize;
    let mut parts = 0usize;
    for (part, kind, path) in &candidates {
        if let Some(filter) = &filter {
            if !part.contains(filter.as_str()) {
                continue;
            }
        }
        parts += 1;
        let bytes = fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        match crate::step_parse::parse_mapped(&bytes) {
            Ok(file) => {
                let annotation = file.annotations();
                let geometries = file.tessellated_annotation_geometries();
                let presentations = file.annotation_geometries();
                let values = [
                    annotation.models.len(),
                    annotation.views.len(),
                    annotation.cameras.len(),
                    annotation.callouts.len(),
                    annotation.occurrences.len(),
                    annotation.texts.len(),
                    annotation.composite_texts.len(),
                    annotation.symbols.len(),
                    annotation.leaders.len(),
                    annotation.associations.len(),
                    annotation.drawing_definitions.len()
                        + annotation.drawing_revisions.len()
                        + annotation.drawing_sheet_revisions.len()
                        + annotation.drawing_sheet_revision_usages.len()
                        + annotation.draughting_titles.len(),
                    annotation.tessellated_curve_sets.len(),
                    annotation.tessellated_geometric_sets.len(),
                    annotation.complex_triangulated_surface_sets.len(),
                    geometries.len(),
                    geometries
                        .iter()
                        .map(|geometry| geometry.curves.len())
                        .sum::<usize>(),
                    geometries
                        .iter()
                        .map(|geometry| geometry.triangles.len())
                        .sum::<usize>(),
                    presentations.len(),
                    presentations
                        .iter()
                        .map(|geometry| geometry.leaders.len())
                        .sum::<usize>(),
                    presentations
                        .iter()
                        .map(|geometry| geometry.texts.len())
                        .sum::<usize>(),
                    presentations
                        .iter()
                        .map(|geometry| geometry.symbols.len())
                        .sum::<usize>(),
                ];
                for (total, value) in totals.iter_mut().zip(values) {
                    *total += value;
                }
                let _ = write!(text, "{part}\t{kind}");
                for value in values {
                    let _ = write!(text, "\t{value}");
                }
                text.push_str("\t\n");
            }
            Err(error) => {
                errors += 1;
                let error = error.replace(['\t', '\n', '\r'], " ");
                let _ = writeln!(
                    text,
                    "{part}\t{kind}\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t{error}"
                );
            }
        }
    }
    fs::create_dir_all(out_path.parent().unwrap_or_else(|| Path::new(".")))
        .map_err(|e| format!("cannot create report directory: {e}"))?;
    fs::write(&out_path, text).map_err(|e| format!("cannot write {}: {e}", out_path.display()))?;
    println!(
        "step-corpus annotation: parts={} models={} views={} cameras={} callouts={} occurrences={} texts={} composite_texts={} symbols={} leaders={} associations={} drawings={} tessellated_curve_sets={} tessellated_geometric_sets={} complex_triangulated_surface_sets={} geometry_occurrences={} geometry_curves={} geometry_triangles={} presentation_occurrences={} presentation_leaders={} presentation_texts={} presentation_symbols={} errors={}",
        parts,
        totals[0],
        totals[1],
        totals[2],
        totals[3],
        totals[4],
        totals[5],
        totals[6],
        totals[7],
        totals[8],
        totals[9],
        totals[10],
        totals[11],
        totals[12],
        totals[13],
        totals[14],
        totals[15],
        totals[16],
        totals[17],
        totals[18],
        totals[19],
        totals[20],
        errors
    );
    println!("wrote {}", out_path.display());
    Ok(())
}

/// Summarizes representation-mapping records extracted from each corpus
/// file: representation maps, mapped items, camera images and resolved
/// transforms.
fn cmd_mapping(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut with_nist = false;
    let mut with_occt = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            "--nist" => with_nist = true,
            "--occt" => with_occt = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            other => return Err(format!("unknown mapping argument {other}")),
        }
        i += 1;
    }
    let source = corpus_source(with_nist, with_occt, occt_dir)?;
    let out_path = out.unwrap_or_else(|| {
        dir.join("report").join(match &source {
            CorpusSource::Nist => "mapping_nist.tsv",
            CorpusSource::Occt(_) => "mapping_occt.tsv",
            CorpusSource::Repo => "mapping.tsv",
        })
    });
    let candidates: Vec<(String, String, PathBuf)> = corpus_parts(&dir, &source)?
        .into_iter()
        .map(|part| (part.rel, part.kind, part.path))
        .collect();
    let mut text = String::from(
        "part\tkind\tresolution_maps\tmapped_items\tcamera_images\tresolved_transforms\terrors\n",
    );
    let mut totals = [0usize; 4];
    let mut errors = 0usize;
    let mut parts = 0usize;
    for (part, kind, path) in &candidates {
        if let Some(filter) = &filter {
            if !part.contains(filter.as_str()) {
                continue;
            }
        }
        parts += 1;
        let bytes = fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        match crate::step_parse::parse_mapped(&bytes) {
            Ok(file) => {
                let mappings = file.mappings();
                let camera_images = mappings
                    .mapped_items
                    .iter()
                    .filter(|item| item.camera_image)
                    .count();
                let resolved = mappings
                    .mapped_items
                    .iter()
                    .filter(|item| item.transform.is_some())
                    .count();
                let values = [
                    mappings.representation_maps.len(),
                    mappings.mapped_items.len(),
                    camera_images,
                    resolved,
                ];
                for (total, value) in totals.iter_mut().zip(values) {
                    *total += value;
                }
                let _ = write!(text, "{part}\t{kind}");
                for value in values {
                    let _ = write!(text, "\t{value}");
                }
                text.push_str("\t\n");
            }
            Err(error) => {
                errors += 1;
                let error = error.replace(['\t', '\n', '\r'], " ");
                let _ = writeln!(text, "{part}\t{kind}\t0\t0\t0\t0\t{error}");
            }
        }
    }
    fs::create_dir_all(out_path.parent().unwrap_or_else(|| Path::new(".")))
        .map_err(|e| format!("cannot create report directory: {e}"))?;
    fs::write(&out_path, text).map_err(|e| format!("cannot write {}: {e}", out_path.display()))?;
    println!(
        "step-corpus mapping: parts={} representation_maps={} mapped_items={} camera_images={} resolved_transforms={} errors={}",
        parts, totals[0], totals[1], totals[2], totals[3], errors
    );
    println!("wrote {}", out_path.display());
    Ok(())
}

/// Writes every imported body back to STEP and reads it again, asserting
/// that counts, bounds, volumes, pcurves and face windows survive.
///
/// The generated corpus, the 27 main parts and the 33 NIST files all run
/// through this path; a file whose geometry the writer refuses is reported
/// with its typed reason rather than aborting the run.
fn cmd_write_roundtrip(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut with_nist = false;
    let mut with_occt = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut assembly_mode = false;
    let mut dump: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            "--nist" => with_nist = true,
            "--occt" => with_occt = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            "--assembly" => assembly_mode = true,
            "--dump" => dump = Some(PathBuf::from(take_value(args, &mut i, "--dump")?)),
            other => return Err(format!("unknown write-roundtrip argument {other}")),
        }
        i += 1;
    }
    let source = corpus_source(with_nist, with_occt, occt_dir)?;
    let out_path = out.unwrap_or_else(|| {
        dir.join("report").join(match (&source, assembly_mode) {
            (CorpusSource::Nist, true) => "write_roundtrip_nist_assembly.tsv",
            (CorpusSource::Nist, false) => "write_roundtrip_nist.tsv",
            (CorpusSource::Occt(_), true) => "write_roundtrip_occt_assembly.tsv",
            (CorpusSource::Occt(_), false) => "write_roundtrip_occt.tsv",
            (_, true) => "write_roundtrip_assembly.tsv",
            (_, false) => "write_roundtrip.tsv",
        })
    });
    let candidates: Vec<(String, String, PathBuf)> = corpus_parts(&dir, &source)?
        .into_iter()
        .map(|part| (part.rel, part.kind, part.path))
        .collect();
    let mut rows = Vec::new();
    for (part, kind, path) in &candidates {
        if let Some(filter) = &filter {
            if !part.contains(filter.as_str()) {
                continue;
            }
        }
        rows.push(write_roundtrip_part(
            path,
            part,
            kind,
            assembly_mode,
            dump.as_deref(),
        ));
    }
    fs::create_dir_all(out_path.parent().unwrap_or_else(|| Path::new(".")))
        .map_err(|e| format!("cannot create report directory: {e}"))?;
    write_roundtrip_tsv(&out_path, &rows)?;
    let clean = rows
        .iter()
        .filter(|r| r.error.is_none() && !r.no_brep)
        .count();
    let no_brep = rows.iter().filter(|r| r.no_brep).count();
    let failed = rows.len() - clean - no_brep;
    let pcurves = rows.iter().map(|r| r.pcurves_out).sum::<usize>();
    let windows = rows.iter().map(|r| r.windows_out).sum::<usize>();
    println!(
        "step-corpus write-roundtrip: parts={} clean={} no_brep={} failed={} pcurves_out={} windows_out={}",
        rows.len(),
        clean,
        no_brep,
        failed,
        pcurves,
        windows
    );
    for row in rows.iter().filter(|r| r.no_brep) {
        println!("  no_brep: {}", row.part);
    }
    for row in rows.iter().filter(|r| r.error.is_some()) {
        if let Some(err) = &row.error {
            println!("  {}: {}", row.part, err);
        }
    }
    println!("wrote {}", out_path.display());
    Ok(())
}

pub(crate) struct RoundtripRow {
    pub(crate) part: String,
    pub(crate) kind: String,
    pub(crate) mode: String,
    pub(crate) bodies_in: usize,
    pub(crate) bodies_out: usize,
    pub(crate) vertices_in: usize,
    pub(crate) vertices_out: usize,
    pub(crate) edges_in: usize,
    pub(crate) edges_out: usize,
    pub(crate) faces_in: usize,
    pub(crate) faces_out: usize,
    pub(crate) solids_in: usize,
    pub(crate) solids_out: usize,
    pub(crate) pcurves_in: usize,
    pub(crate) pcurves_out: usize,
    pub(crate) windows_in: usize,
    pub(crate) windows_out: usize,
    pub(crate) bbox_deviation: f64,
    pub(crate) volume_deviation: f64,
    pub(crate) no_brep: bool,
    pub(crate) occurrences_in: usize,
    pub(crate) occurrences_out: usize,
    pub(crate) names_ok: bool,
    pub(crate) transforms_ok: bool,
    pub(crate) instances_ok: bool,
    pub(crate) error: Option<String>,
}

fn body_stats(bodies: &[ocad_brep::Body]) -> (usize, usize, usize, usize, usize, usize) {
    let mut vertices = 0;
    let mut edges = 0;
    let mut faces = 0;
    let mut solids = 0;
    let mut pcurves = 0;
    let mut windows = 0;
    for body in bodies {
        let topo = body.topo();
        vertices += topo.len_vertices();
        edges += topo.len_edges();
        faces += topo.len_faces();
        solids += topo.len_solids();
        for index in 0..topo.len_faces() {
            if let Ok(face) = body.face(ocad_topo::FaceId(index as u32)) {
                pcurves += face.pcurves.len();
                windows += usize::from(face.window.is_some());
            }
        }
    }
    (vertices, edges, faces, solids, pcurves, windows)
}

fn body_bounds(
    bodies: &[ocad_brep::Body],
) -> Option<(nalgebra::Point3<f64>, nalgebra::Point3<f64>)> {
    let mut min = nalgebra::Point3::from(nalgebra::Vector3::repeat(f64::INFINITY));
    let mut max = nalgebra::Point3::from(nalgebra::Vector3::repeat(f64::NEG_INFINITY));
    let mut any = false;
    for body in bodies {
        for index in 0..body.topo().len_vertices() {
            let Ok(point) = body.point(ocad_topo::VertexId(index as u32)) else {
                continue;
            };
            any = true;
            min = min.inf(&point);
            max = max.sup(&point);
        }
    }
    any.then_some((min, max))
}

fn body_volume_deviation(left: &[ocad_brep::Body], right: &[ocad_brep::Body]) -> f64 {
    let tolerances = Tolerances::spike();
    let mut worst = 0.0f64;
    for (a, b) in left.iter().zip(right) {
        for index in 0..a.topo().len_solids() {
            let solid = ocad_topo::SolidId(index as u32);
            let (Ok(va), Ok(vb)) = (
                ocad_topoalgo::solid_volume(a, solid, &tolerances),
                ocad_topoalgo::solid_volume(b, solid, &tolerances),
            ) else {
                continue;
            };
            let scale = va.abs().max(vb.abs()).max(1.0);
            worst = worst.max((va - vb).abs() / scale);
        }
    }
    worst
}

pub(crate) fn write_roundtrip_part(
    path: &Path,
    part: &str,
    kind: &str,
    assembly_mode: bool,
    dump: Option<&Path>,
) -> RoundtripRow {
    let mut row = RoundtripRow {
        part: part.to_string(),
        kind: kind.to_string(),
        mode: "flat".to_string(),
        bodies_in: 0,
        bodies_out: 0,
        vertices_in: 0,
        vertices_out: 0,
        edges_in: 0,
        edges_out: 0,
        faces_in: 0,
        faces_out: 0,
        solids_in: 0,
        solids_out: 0,
        pcurves_in: 0,
        pcurves_out: 0,
        windows_in: 0,
        windows_out: 0,
        bbox_deviation: 0.0,
        volume_deviation: 0.0,
        no_brep: false,
        occurrences_in: 0,
        occurrences_out: 0,
        names_ok: true,
        transforms_ok: true,
        instances_ok: true,
        error: None,
    };
    let bytes = match fs::read(path) {
        Ok(bytes) => bytes,
        Err(e) => {
            row.error = Some(format!("read: {e}"));
            return row;
        }
    };
    let file = match crate::step_parse::parse_mapped(&bytes) {
        Ok(file) => file,
        Err(e) => {
            row.error = Some(e);
            return row;
        }
    };
    if file.solids.is_empty()
        && file.solid_replicas.is_empty()
        && file.extruded_area_solids.is_empty()
        && file.extruded_face_solids.is_empty()
        && file.revolved_area_solids.is_empty()
        && file.revolved_face_solids.is_empty()
        && file.surface_curve_swept_area_solids.is_empty()
        && file.surface_curve_swept_face_solids.is_empty()
        && file.swept_disk_solids.is_empty()
        && file.shell_models.is_empty()
        && file.face_based_surface_models.is_empty()
        && file.geometric_sets.is_empty()
        && file.geometric_set_replicas.is_empty()
        && file.tessellated_shapes.is_empty()
        && file.tessellated_faces.is_empty()
    {
        row.no_brep = true;
        return row;
    }
    let tolerances = Tolerances::spike();
    let bodies = match file.instantiated_bodies(&tolerances) {
        Ok(bodies) if !bodies.is_empty() => bodies,
        // Geometric sets may hold only unbounded elements (for example a
        // lone line), so an empty body list is still no_brep when no solid
        // or sheet carrier was present.
        Ok(_)
            if file.solids.is_empty()
                && file.solid_replicas.is_empty()
                && file.extruded_area_solids.is_empty()
                && file.extruded_face_solids.is_empty()
                && file.revolved_area_solids.is_empty()
                && file.revolved_face_solids.is_empty()
                && file.surface_curve_swept_area_solids.is_empty()
                && file.surface_curve_swept_face_solids.is_empty()
                && file.swept_disk_solids.is_empty()
                && file.shell_models.is_empty()
                && file.face_based_surface_models.is_empty() =>
        {
            row.no_brep = true;
            return row;
        }
        Ok(_) => {
            row.error = Some("no brep bodies".to_string());
            return row;
        }
        Err(e) => {
            row.error = Some(format!("instantiate: {e}"));
            return row;
        }
    };
    row.bodies_in = bodies.len();
    let (v, e, f, s, p, w) = body_stats(&bodies);
    row.vertices_in = v;
    row.edges_in = e;
    row.faces_in = f;
    row.solids_in = s;
    row.pcurves_in = p;
    row.windows_in = w;
    // The assembly path keeps the product tree: occurrences carry the
    // placement records, shared definitions stay shared through equal share
    // keys. Flat files (and files without a unique root) write flat.
    let assembly_tree = if assembly_mode && !file.assembly().occurrences.is_empty() {
        match ocad_step::assembly_product_tree(&file, &tolerances) {
            Ok(Some(tree)) => Some(tree),
            Ok(None) => None,
            Err(e) => {
                row.error = Some(format!("assembly tree: {e}"));
                return row;
            }
        }
    } else {
        None
    };
    let original_facts: Vec<OccurrenceFact>;
    let original_counts: BTreeMap<String, usize>;
    let text = match &assembly_tree {
        Some(tree) => {
            row.mode = "assembly".to_string();
            row.occurrences_in = file.assembly().occurrences.len();
            original_facts = occurrence_facts(&file, file.assembly_root().unwrap_or(0));
            original_counts = definition_body_counts(&file, &tolerances);
            match ocad_step::write_assembly(tree, &ocad_step::StepWriteOptions::default()) {
                Ok(text) => text,
                Err(e) => {
                    row.error = Some(format!("write assembly: {e}"));
                    return row;
                }
            }
        }
        None => {
            original_facts = Vec::new();
            original_counts = BTreeMap::new();
            let parts: Vec<ocad_step::StepPart> = bodies
                .iter()
                .map(|body| ocad_step::StepPart {
                    body: body.clone(),
                    name: String::new(),
                    colour: None,
                    transparency: None,
                    labels: Default::default(),
                    groups: Default::default(),
                    source: None,
                    face_colours: BTreeMap::new(),
                    hidden_faces: BTreeSet::new(),
                    edge_colours: BTreeMap::new(),
                    hidden_edges: BTreeSet::new(),
                    hidden: false,
                })
                .collect();
            match ocad_step::write_parts(&parts, &ocad_step::StepWriteOptions::default()) {
                Ok(text) => text,
                Err(e) => {
                    row.error = Some(format!("write: {e}"));
                    return row;
                }
            }
        }
    };
    if let Some(dump) = dump {
        let stem = path
            .file_stem()
            .map(|s| s.to_string_lossy().to_string())
            .unwrap_or_else(|| "part".to_string());
        let dump_path = dump.join(format!("{stem}.step"));
        if let Err(e) = fs::create_dir_all(dump) {
            row.error = Some(format!("dump dir: {e}"));
            return row;
        }
        if let Err(e) = fs::write(&dump_path, &text) {
            row.error = Some(format!("dump: {e}"));
            return row;
        }
    }
    let back = match crate::step_parse::parse_mapped(text.as_bytes()) {
        Ok(back) => back,
        Err(e) => {
            row.error = Some(format!("reparse: {e}"));
            return row;
        }
    };
    let bodies_back = match back.instantiated_bodies(&tolerances) {
        Ok(bodies) if !bodies.is_empty() => bodies,
        Ok(_) => {
            row.error = Some("no bodies after write".to_string());
            return row;
        }
        Err(e) => {
            row.error = Some(format!("re-instantiate: {e}"));
            return row;
        }
    };
    row.bodies_out = bodies_back.len();
    let (v, e, f, s, p, w) = body_stats(&bodies_back);
    row.vertices_out = v;
    row.edges_out = e;
    row.faces_out = f;
    row.solids_out = s;
    row.pcurves_out = p;
    row.windows_out = w;
    if let (Some((amin, amax)), Some((bmin, bmax))) =
        (body_bounds(&bodies), body_bounds(&bodies_back))
    {
        row.bbox_deviation = (amin - bmin)
            .norm()
            .max((amax - bmax).norm())
            .max((amin - bmin).norm());
    }
    row.volume_deviation = body_volume_deviation(&bodies, &bodies_back);
    let mut problems: Vec<String> = Vec::new();
    if row.bodies_in != row.bodies_out
        || row.vertices_in != row.vertices_out
        || row.edges_in != row.edges_out
        || row.faces_in != row.faces_out
        || row.solids_in != row.solids_out
    {
        problems.push(format!(
            "bodies {}/{} vertices {}/{} edges {}/{} faces {}/{} solids {}/{}",
            row.bodies_in,
            row.bodies_out,
            row.vertices_in,
            row.vertices_out,
            row.edges_in,
            row.edges_out,
            row.faces_in,
            row.faces_out,
            row.solids_in,
            row.solids_out
        ));
    }
    if row.bbox_deviation > 1e-6 {
        problems.push(format!("bbox {:.3e}", row.bbox_deviation));
    }
    if row.volume_deviation > 1e-9 {
        problems.push(format!("volume {:.3e}", row.volume_deviation));
    }
    if assembly_tree.is_some() {
        row.occurrences_out = back.assembly().occurrences.len();
        let back_facts = occurrence_facts(&back, back.assembly_root().unwrap_or(0));
        let back_counts = definition_body_counts(&back, &tolerances);
        if row.occurrences_in != row.occurrences_out {
            problems.push(format!(
                "occurrences {}/{}",
                row.occurrences_in, row.occurrences_out
            ));
        }
        let mut names_in: BTreeMap<&str, usize> = BTreeMap::new();
        for fact in &original_facts {
            *names_in.entry(fact.name.as_str()).or_insert(0) += 1;
        }
        let mut names_back: BTreeMap<&str, usize> = BTreeMap::new();
        for fact in &back_facts {
            *names_back.entry(fact.name.as_str()).or_insert(0) += 1;
        }
        row.names_ok = names_in == names_back;
        if !row.names_ok {
            problems.push(format!("names {names_in:?} vs {names_back:?}"));
        }
        row.transforms_ok = match_occurrence_facts(&original_facts, &back_facts, 1e-6).is_none();
        if !row.transforms_ok {
            problems.push("transforms mismatch".to_string());
        }
        row.instances_ok = row.transforms_ok && original_counts == back_counts;
        if original_counts != back_counts {
            problems.push(format!(
                "definition bodies {original_counts:?} vs {back_counts:?}"
            ));
        }
    }
    if !problems.is_empty() {
        row.error = Some(format!("round-trip mismatch: {}", problems.join("; ")));
    }
    row
}

/// One placed child subtree: occurrence label, parent-frame transform, and
/// the transformed conservative bounds of the whole child subtree.
struct OccurrenceFact {
    name: String,
    transform: ocad_step::Similarity3,
    bounds: Option<(nalgebra::Point3<f64>, nalgebra::Point3<f64>)>,
}

/// Flattens the occurrence tree below `definition` in walk order.
fn occurrence_facts(file: &MappedFile, definition: u64) -> Vec<OccurrenceFact> {
    let mut out = Vec::new();
    let mut stack = Vec::new();
    collect_facts(file, definition, &mut out, &mut stack);
    out
}

fn collect_facts(
    file: &MappedFile,
    definition: u64,
    out: &mut Vec<OccurrenceFact>,
    stack: &mut Vec<u64>,
) {
    for occurrence in file.occurrences_of(definition) {
        if stack.contains(&occurrence.child_definition) {
            continue;
        }
        let transform = file
            .occurrence_transform(occurrence)
            .unwrap_or_else(ocad_step::Similarity3::identity);
        let bounds = file
            .definition_bounds(occurrence.child_definition)
            .map(|(min, max)| {
                let assembly_transform = ocad_step::Rigid3 {
                    rotation: transform.rotation,
                    translation: transform.translation,
                };
                assembly_transform.transform_scaled_bounds(&min, &max, transform.scale)
            });
        out.push(OccurrenceFact {
            name: occurrence.name.clone(),
            transform,
            bounds,
        });
        stack.push(occurrence.child_definition);
        collect_facts(file, occurrence.child_definition, out, stack);
        stack.pop();
    }
}

/// Greedily pairs each original occurrence fact with the closest written
/// fact (equal label, transform distance, bounds distance); `None` when
/// every original fact found a unique partner within tolerance.
fn match_occurrence_facts(
    original: &[OccurrenceFact],
    written: &[OccurrenceFact],
    tolerance: f64,
) -> Option<String> {
    if original.len() != written.len() {
        return Some(format!("fact count {}/{}", original.len(), written.len()));
    }
    let mut used = vec![false; written.len()];
    for fact in original {
        let mut best: Option<(usize, f64)> = None;
        for (index, candidate) in written.iter().enumerate() {
            if used[index] || candidate.name != fact.name {
                continue;
            }
            let dr = candidate.transform.rotation - fact.transform.rotation;
            let dt = candidate.transform.translation - fact.transform.translation;
            let ds = (candidate.transform.scale - fact.transform.scale).abs();
            let mut distance = dr.norm() + dt.norm() + ds;
            match (fact.bounds, candidate.bounds) {
                (Some((amin, amax)), Some((bmin, bmax))) => {
                    distance = distance.max((amin - bmin).norm()).max((amax - bmax).norm());
                }
                (None, None) => {}
                _ => distance += f64::INFINITY,
            }
            if distance <= tolerance && best.is_none_or(|(_, d)| distance < d) {
                best = Some((index, distance));
            }
        }
        match best {
            Some((index, _)) => used[index] = true,
            None => {
                return Some(format!(
                    "no partner for occurrence '{}' within {tolerance}",
                    fact.name
                ));
            }
        }
    }
    None
}

/// Local body count per product name (definitions are keyed by label because
/// the written file allocates fresh entity ids).
fn definition_body_counts(file: &MappedFile, tolerances: &Tolerances) -> BTreeMap<String, usize> {
    let mut counts = BTreeMap::new();
    for product in &file.assembly().products {
        let bodies = file
            .definition_bodies(product.definition, tolerances)
            .unwrap_or_default()
            .len();
        *counts.entry(product.name.clone()).or_insert(0) += bodies;
    }
    counts
}

pub(crate) fn write_roundtrip_tsv(path: &Path, rows: &[RoundtripRow]) -> Result<(), String> {
    let mut out = String::from(
        "part\tkind\tmode\tbodies_in\tbodies_out\tvertices_in\tvertices_out\tedges_in\tedges_out\t\
faces_in\tfaces_out\tsolids_in\tsolids_out\tpcurves_in\tpcurves_out\twindows_in\twindows_out\t\
bbox_deviation\tvolume_deviation\tno_brep\toccurrences_in\toccurrences_out\tnames_ok\t\
transforms_ok\tinstances_ok\terror\n",
    );
    for row in rows {
        let error = row
            .error
            .as_deref()
            .unwrap_or("")
            .replace(['\t', '\n', '\r'], " ");
        let _ = writeln!(
            out,
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{:.6e}\t{:.6e}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
            row.part,
            row.kind,
            row.mode,
            row.bodies_in,
            row.bodies_out,
            row.vertices_in,
            row.vertices_out,
            row.edges_in,
            row.edges_out,
            row.faces_in,
            row.faces_out,
            row.solids_in,
            row.solids_out,
            row.pcurves_in,
            row.pcurves_out,
            row.windows_in,
            row.windows_out,
            row.bbox_deviation,
            row.volume_deviation,
            row.no_brep,
            row.occurrences_in,
            row.occurrences_out,
            row.names_ok,
            row.transforms_ok,
            row.instances_ok,
            error
        );
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

#[derive(Default)]
struct ImportCounts {
    faces: usize,
    edges: usize,
    vertices: usize,
    solids: usize,
    shells: usize,
    shell_models: usize,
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
    shell_models: usize,
    entities: u64,
    unsupported: u64,
    bodies_built: usize,
    body_faces: usize,
    sheets_built: usize,
    sheet_faces: usize,
    sheet_error: Option<String>,
    error: Option<String>,
}

#[derive(Default)]
struct ImportOutcome {
    parsed: bool,
    mapped: bool,
    counts: ImportCounts,
    bodies_built: usize,
    body_count: usize,
    body_faces: usize,
    sheets_built: usize,
    sheet_count: usize,
    sheet_faces: usize,
    sheet_error: Option<String>,
    error: Option<String>,
}

fn import_part(path: &Path) -> ImportOutcome {
    let mut outcome = ImportOutcome::default();
    let bytes = match fs::read(path) {
        Ok(b) => b,
        Err(e) => {
            outcome.error = Some(format!("read: {e}"));
            return outcome;
        }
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
        outcome.error = Some(err);
        return outcome;
    }
    outcome.parsed = true;
    let file: MappedFile = match mapper.finalize() {
        Ok(f) => f,
        Err(e) => {
            outcome.error = Some(format!("map: {e}"));
            return outcome;
        }
    };
    outcome.mapped = true;
    let counts = &mut outcome.counts;
    counts.faces = file.faces.len();
    counts.edges = file.edge_curves.len();
    counts.vertices = file.vertex_points.len();
    counts.solids = file.solids.len();
    counts.shells = file.shells.len();
    counts.shell_models = file.shell_models.len();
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
    let mut sheets_built = 0usize;
    let mut sheet_faces = 0usize;
    let mut sheet_errors = Vec::new();
    for model in &file.shell_models {
        match ocad_step::shell_model_body(&file, model.id, &tol) {
            Ok(body) => {
                sheets_built += 1;
                sheet_faces += body.topo().len_faces();
            }
            Err(e) => sheet_errors.push(format!("shell model {}: {e}", model.id)),
        }
    }
    outcome.bodies_built = bodies_built;
    outcome.body_count = file.solids.len();
    outcome.body_faces = body_faces;
    outcome.error = if body_errors.is_empty() {
        None
    } else {
        Some(body_errors.join("; "))
    };
    outcome.sheets_built = sheets_built;
    outcome.sheet_count = file.shell_models.len();
    outcome.sheet_faces = sheet_faces;
    outcome.sheet_error = if sheet_errors.is_empty() {
        None
    } else {
        Some(sheet_errors.join("; "))
    };
    outcome
}

fn write_import_tsv(path: &Path, rows: &[ImportRow]) -> Result<(), String> {
    let mut out = String::from(
        "part\tkind\tparsed\tmapped\tentities\tfaces\tedges\tvertices\tsolids\tshells\tshell_models\tunsupported\tbodies_built\tbody_faces\tsheets_built\tsheet_faces\tsheet_error\terror\n",
    );
    for r in rows {
        let error = r
            .error
            .as_deref()
            .unwrap_or("")
            .replace(['\t', '\n', '\r'], " ");
        let sheet_error = r
            .sheet_error
            .as_deref()
            .unwrap_or("")
            .replace(['\t', '\n', '\r'], " ");
        let _ = writeln!(
            out,
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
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
            r.shell_models,
            r.unsupported,
            r.bodies_built,
            r.body_faces,
            r.sheets_built,
            r.sheet_faces,
            sheet_error,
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

    #[test]
    fn curve_set_with_unbounded_line_is_no_brep() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=VECTOR('',#2,1.);\n\
#4=LINE('',#1,#3);\n\
#5=GEOMETRIC_CURVE_SET('',(#4));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let path = std::env::temp_dir().join(format!("ocad-curve-set-{}.stp", std::process::id()));
        std::fs::write(&path, text).unwrap();
        let row = write_roundtrip_part(&path, "curve_set.stp", "occt", false, None);
        let _ = std::fs::remove_file(&path);
        assert!(
            row.no_brep,
            "unbounded curve set should be classified no_brep"
        );
        assert!(row.error.is_none(), "{:?}", row.error);
    }

    #[test]
    fn semantic_roundtrip_preserves_merged_domains_and_reference_closure() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=COLOUR_RGB('red',1.,0.,0.);\n\
#3=PRE_DEFINED_POINT_MARKER_SYMBOL('x');\n\
#4=POINT_STYLE('marker',#3,POSITIVE_LENGTH_MEASURE(1.),#2);\n\
#5=PRESENTATION_STYLE_ASSIGNMENT((#4));\n\
#6=STYLED_ITEM('paint',(#5),#1);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let path = std::env::temp_dir().join(format!("ocad-semantic-{}.stp", std::process::id()));
        std::fs::write(&path, text).unwrap();
        let outcome = semantic_roundtrip_part(&path, false);
        let _ = std::fs::remove_file(&path);
        let outcome = outcome.unwrap();
        assert_eq!(
            outcome.domains,
            vec![DocumentDomain::Annotation, DocumentDomain::Style]
        );
        assert_eq!(outcome.entities_in, 6);
        assert!(outcome.entities_out >= outcome.entities_in);
        assert!(outcome.bytes > 0);
    }
}
