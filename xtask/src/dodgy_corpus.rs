//! Negative STEP-defect corpus driver: fetches a pinned read-only snapshot of
//! the dodgy STEP defect corpus, catalogs its defect entries and fixture files,
//! diffs two snapshots, and parses the STEP fixtures with the ocad STEP reader.
//!
//! Invocation:
//!   cargo xtask dodgy-corpus fetch [--dir DIR] [--rev REV]
//!   cargo xtask dodgy-corpus report [--dir DIR] [--out DIR]
//!   cargo xtask dodgy-corpus diff --old DIR --new DIR [--out FILE]
//!   cargo xtask dodgy-corpus parse [--dir DIR] [--out FILE] [--filter TEXT]

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use serde::Serialize;
use serde_json::Value;

use crate::corpus_common::{
    RepoSnapshot, diff_maps, ensure_checkout, file_sha256, read_repo_snapshot, rel_path, repo_root,
    short, take_value, verify_head, walk_files, write_json, write_repo_snapshot,
};

const DEFAULT_DIR: &str = "temp/corpus/dodgy";
const REPO_URL: &str = "https://github.com/zellyn/dodgy-step-files.git";
const REPO_PIN: &str = "2a27aed219fbf930218aac5f24b07c131411b3de";
const REPO_PATHS: &[&str] = &[
    "/STEP_PROBLEM_CATALOG.json",
    "/LICENSE",
    "/README.md",
    "/schema/catalog.schema.json",
    "/step-examples/",
    "/step-controls/",
    "/mesh-examples/",
    "/import-examples/",
];
const FIXTURE_DIRS: &[&str] = &[
    "step-examples",
    "step-controls",
    "mesh-examples",
    "import-examples",
];

pub fn run(args: &[String]) -> Result<(), String> {
    let Some(command) = args.first().map(String::as_str) else {
        return Err(usage());
    };
    match command {
        "fetch" => cmd_fetch(&args[1..]),
        "report" => cmd_report(&args[1..]),
        "diff" => cmd_diff(&args[1..]),
        "parse" => cmd_parse(&args[1..]),
        other => Err(format!("unknown dodgy-corpus command {other}; {}", usage())),
    }
}

fn usage() -> String {
    "usage: cargo xtask dodgy-corpus <fetch|report|diff|parse> [...]\
     \n  fetch  [--dir DIR] [--rev REV]\
     \n  report [--dir DIR] [--out DIR]\
     \n  diff   --old DIR --new DIR [--out FILE]\
     \n  parse  [--dir DIR] [--out FILE] [--filter TEXT]"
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
        "dodgy-corpus fetched: repo {} in {}",
        short(&commit),
        dir.display()
    );
    Ok(())
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
struct CatalogEntry {
    id: String,
    section: String,
    section_dir: String,
    fixture_path: String,
    title: String,
    category: String,
    taxonomy: Vec<String>,
    expected_validation: String,
    expected_kernel_behavior: String,
    provenance_tier: String,
    fixture_kind: String,
    severity: String,
}

fn parse_catalog(text: &str) -> Result<Vec<CatalogEntry>, String> {
    let value: Value =
        serde_json::from_str(text).map_err(|e| format!("bad dodgy catalog JSON: {e}"))?;
    let array = value
        .as_array()
        .ok_or_else(|| "dodgy catalog is not a JSON array".to_string())?;
    let mut entries = Vec::with_capacity(array.len());
    for (index, item) in array.iter().enumerate() {
        let object = item
            .as_object()
            .ok_or_else(|| format!("dodgy catalog entry {index} is not an object"))?;
        let id = field_string(object, "id");
        if id.is_empty() {
            return Err(format!("dodgy catalog entry {index} has no id"));
        }
        let mut taxonomy = field_strings(object, "taxonomy");
        taxonomy.sort();
        taxonomy.dedup();
        entries.push(CatalogEntry {
            id,
            section: field_string(object, "section"),
            section_dir: field_string(object, "section_dir"),
            fixture_path: field_string(object, "fixture_path"),
            title: field_string(object, "title"),
            category: field_string(object, "category"),
            taxonomy,
            expected_validation: field_string(object, "expected_validation"),
            expected_kernel_behavior: field_string(object, "expected_kernel_behavior"),
            provenance_tier: field_string(object, "provenance_tier"),
            fixture_kind: field_string(object, "fixture_kind"),
            severity: field_string(object, "severity"),
        });
    }
    entries.sort_by(|a, b| a.id.cmp(&b.id));
    if entries.windows(2).any(|pair| pair[0].id == pair[1].id) {
        return Err("dodgy catalog has duplicate ids".into());
    }
    Ok(entries)
}

fn field_string(object: &serde_json::Map<String, Value>, key: &str) -> String {
    match object.get(key) {
        Some(Value::String(text)) => text.clone(),
        Some(Value::Array(items)) => items
            .iter()
            .filter_map(Value::as_str)
            .collect::<Vec<_>>()
            .join(","),
        Some(Value::Null) | None => String::new(),
        Some(other) => other.to_string(),
    }
}

fn field_strings(object: &serde_json::Map<String, Value>, key: &str) -> Vec<String> {
    match object.get(key) {
        Some(Value::Array(items)) => items
            .iter()
            .filter_map(Value::as_str)
            .map(str::to_string)
            .collect(),
        _ => Vec::new(),
    }
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
struct FileInfo {
    path: String,
    kind: String,
    bytes: u64,
    sha256: String,
}

#[derive(Serialize)]
struct Summary {
    repo_rev: String,
    catalog_entries: usize,
    by_section: BTreeMap<String, usize>,
    by_taxonomy: BTreeMap<String, usize>,
    fixture_files: usize,
    fixture_bytes: u64,
    files_by_kind: BTreeMap<String, usize>,
    catalog_fixtures_present: usize,
    catalog_fixtures_missing: usize,
    missing_ids: Vec<String>,
}

struct Scanned {
    snapshot: RepoSnapshot,
    summary: Summary,
    entries: Vec<CatalogEntry>,
    files: Vec<FileInfo>,
    catalog_by_fixture: BTreeMap<String, Vec<String>>,
}

fn read_snapshot(dir: &Path) -> Result<RepoSnapshot, String> {
    let snapshot = read_repo_snapshot(
        dir,
        &format!(
            "run `cargo xtask dodgy-corpus fetch --dir {}` first",
            dir.display()
        ),
    )?;
    verify_head(&dir.join("repo"), &snapshot.repo_rev)?;
    Ok(snapshot)
}

fn kind_of(path: &str) -> &'static str {
    let lower = path.to_ascii_lowercase();
    if lower.starts_with("mesh-examples/") {
        "mesh"
    } else if lower.starts_with("import-examples/") {
        "import"
    } else if lower.ends_with(".stp") || lower.ends_with(".step") {
        "step"
    } else {
        "other"
    }
}

fn scan(dir: &Path) -> Result<Scanned, String> {
    let snapshot = read_snapshot(dir)?;
    let repo = dir.join("repo");
    let catalog_path = repo.join("STEP_PROBLEM_CATALOG.json");
    let catalog_text = fs::read_to_string(&catalog_path)
        .map_err(|e| format!("cannot read {}: {e}", catalog_path.display()))?;
    let entries = parse_catalog(&catalog_text)?;
    let mut files = Vec::new();
    for top in FIXTURE_DIRS {
        let root = repo.join(top);
        let mut paths = Vec::new();
        walk_files(&root, &mut paths)?;
        paths.sort();
        for path in paths {
            let rel = rel_path(&repo, &path);
            let bytes = fs::metadata(&path)
                .map_err(|e| format!("cannot stat {}: {e}", path.display()))?
                .len();
            files.push(FileInfo {
                path: rel.clone(),
                kind: kind_of(&rel).to_string(),
                bytes,
                sha256: file_sha256(&path)?,
            });
        }
    }
    files.sort_by(|a, b| a.path.cmp(&b.path));
    let present: BTreeMap<&str, &FileInfo> = files
        .iter()
        .map(|file| (file.path.as_str(), file))
        .collect();
    let mut by_section = BTreeMap::new();
    let mut by_taxonomy = BTreeMap::new();
    let mut files_by_kind = BTreeMap::new();
    for file in &files {
        *files_by_kind.entry(file.kind.clone()).or_default() += 1;
    }
    let mut catalog_by_fixture: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mut missing_ids = Vec::new();
    let mut present_count = 0usize;
    for entry in &entries {
        *by_section.entry(entry.section.clone()).or_default() += 1;
        for tag in &entry.taxonomy {
            *by_taxonomy.entry(tag.clone()).or_default() += 1;
        }
        if !entry.fixture_path.is_empty() {
            catalog_by_fixture
                .entry(entry.fixture_path.clone())
                .or_default()
                .push(entry.id.clone());
        }
        if entry.fixture_path.is_empty() || !present.contains_key(entry.fixture_path.as_str()) {
            missing_ids.push(entry.id.clone());
        } else {
            present_count += 1;
        }
    }
    for ids in catalog_by_fixture.values_mut() {
        ids.sort();
    }
    let fixture_bytes = files.iter().map(|file| file.bytes).sum();
    let summary = Summary {
        repo_rev: snapshot.repo_rev.clone(),
        catalog_entries: entries.len(),
        by_section,
        by_taxonomy,
        fixture_files: files.len(),
        fixture_bytes,
        files_by_kind,
        catalog_fixtures_present: present_count,
        catalog_fixtures_missing: missing_ids.len(),
        missing_ids,
    };
    Ok(Scanned {
        snapshot,
        summary,
        entries,
        files,
        catalog_by_fixture,
    })
}

fn esc(text: &str) -> String {
    text.replace(['\t', '\n', '\r'], " ")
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
    let catalog_path = out_dir.join("catalog.tsv");
    let mut catalog = String::from(
        "id\tsection\tsection_dir\tfixture_path\tfixture_present\ttaxonomy\tprovenance_tier\texpected_validation\ttitle\n",
    );
    let present: BTreeMap<&str, &FileInfo> = scanned
        .files
        .iter()
        .map(|file| (file.path.as_str(), file))
        .collect();
    for entry in &scanned.entries {
        let has_fixture = present.contains_key(entry.fixture_path.as_str());
        let _ = writeln!(
            catalog,
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
            esc(&entry.id),
            esc(&entry.section),
            esc(&entry.section_dir),
            esc(&entry.fixture_path),
            has_fixture,
            esc(&entry.taxonomy.join(",")),
            esc(&entry.provenance_tier),
            esc(&entry.expected_validation),
            esc(&entry.title),
        );
    }
    fs::write(&catalog_path, catalog)
        .map_err(|e| format!("cannot write {}: {e}", catalog_path.display()))?;
    let fixtures_path = out_dir.join("fixtures.tsv");
    let mut fixtures = String::from("path\tkind\tbytes\tsha256\tcatalog_ids\n");
    for file in &scanned.files {
        let ids = scanned
            .catalog_by_fixture
            .get(&file.path)
            .map(|ids| ids.join(","))
            .unwrap_or_default();
        let _ = writeln!(
            fixtures,
            "{}\t{}\t{}\t{}\t{}",
            esc(&file.path),
            file.kind,
            file.bytes,
            file.sha256,
            esc(&ids)
        );
    }
    fs::write(&fixtures_path, fixtures)
        .map_err(|e| format!("cannot write {}: {e}", fixtures_path.display()))?;
    let s = &scanned.summary;
    println!(
        "dodgy-corpus snapshot: repo {} catalog={} fixtures={} present={} missing={} bytes={}",
        short(&s.repo_rev),
        s.catalog_entries,
        s.fixture_files,
        s.catalog_fixtures_present,
        s.catalog_fixtures_missing,
        s.fixture_bytes
    );
    println!(
        "sections: {}",
        s.by_section
            .iter()
            .map(|(key, count)| format!("{key}={count}"))
            .collect::<Vec<_>>()
            .join(" ")
    );
    println!(
        "taxonomy: {}",
        s.by_taxonomy
            .iter()
            .map(|(key, count)| format!("{key}={count}"))
            .collect::<Vec<_>>()
            .join(" ")
    );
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
    let old_entries: BTreeMap<&str, &CatalogEntry> = old
        .entries
        .iter()
        .map(|entry| (entry.id.as_str(), entry))
        .collect();
    let new_entries: BTreeMap<&str, &CatalogEntry> = new
        .entries
        .iter()
        .map(|entry| (entry.id.as_str(), entry))
        .collect();
    let catalog_diff = diff_maps(
        &old_entries
            .iter()
            .map(|(id, entry)| ((*id).to_string(), (*entry).clone()))
            .collect(),
        &new_entries
            .iter()
            .map(|(id, entry)| ((*id).to_string(), (*entry).clone()))
            .collect(),
    );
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
    let file_diff = diff_maps(&old_files, &new_files);
    println!(
        "dodgy-corpus diff: repo {} -> {} catalog {} -> {} fixtures {} -> {}",
        short(&old.snapshot.repo_rev),
        short(&new.snapshot.repo_rev),
        old.summary.catalog_entries,
        new.summary.catalog_entries,
        old.summary.fixture_files,
        new.summary.fixture_files
    );
    for (label, list) in [
        ("catalog added", &catalog_diff.added),
        ("catalog removed", &catalog_diff.removed),
        ("catalog changed", &catalog_diff.changed),
        ("files added", &file_diff.added),
        ("files removed", &file_diff.removed),
        ("files changed", &file_diff.changed),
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
            "old_catalog_entries": old.summary.catalog_entries,
            "new_catalog_entries": new.summary.catalog_entries,
            "catalog_added": catalog_diff.added,
            "catalog_removed": catalog_diff.removed,
            "catalog_changed": catalog_diff.changed,
            "files_added": file_diff.added,
            "files_removed": file_diff.removed,
            "files_changed": file_diff.changed,
        });
        write_json(&out, &json)?;
        println!("wrote {}", out.display());
    }
    Ok(())
}

#[derive(Clone, Debug, Serialize)]
struct ParseRow {
    path: String,
    bytes: usize,
    status: String,
    entities: Option<u64>,
    message: String,
}

fn parse_step_syntax(bytes: &[u8]) -> Result<u64, String> {
    let mut driver = ocad_step::Driver::new();
    let mut sink = ocad_step::CountingSink::new();
    for chunk in bytes.chunks(64 * 1024) {
        driver
            .feed(chunk, &mut sink)
            .map_err(|error| error.to_string())?;
    }
    driver
        .finish(&mut sink)
        .map_err(|error| error.to_string())?;
    Ok(sink.total())
}

fn cmd_parse(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            other => return Err(format!("unknown parse argument {other}")),
        }
        i += 1;
    }
    let _ = read_snapshot(&dir)?;
    let repo = dir.join("repo");
    let mut paths = Vec::new();
    for top in ["step-examples", "step-controls"] {
        let root = repo.join(top);
        let mut found = Vec::new();
        walk_files(&root, &mut found)?;
        paths.extend(found);
    }
    paths.sort();
    let mut rows = Vec::new();
    let previous = std::panic::take_hook();
    std::panic::set_hook(Box::new(|_| {}));
    for path in paths {
        if path
            .extension()
            .and_then(|ext| ext.to_str())
            .is_none_or(|ext| !ext.eq_ignore_ascii_case("stp") && !ext.eq_ignore_ascii_case("step"))
        {
            continue;
        }
        let rel = rel_path(&repo, &path);
        if let Some(filter) = &filter {
            if !rel.contains(filter.as_str()) {
                continue;
            }
        }
        let bytes = match fs::read(&path) {
            Ok(bytes) => bytes,
            Err(error) => {
                rows.push(ParseRow {
                    path: rel,
                    bytes: 0,
                    status: "error".into(),
                    entities: None,
                    message: format!("read: {error}"),
                });
                continue;
            }
        };
        let size = bytes.len();
        let outcome =
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| parse_step_syntax(&bytes)));
        let row = match outcome {
            Ok(Ok(entities)) => ParseRow {
                path: rel,
                bytes: size,
                status: "ok".into(),
                entities: Some(entities),
                message: String::new(),
            },
            Ok(Err(message)) => ParseRow {
                path: rel,
                bytes: size,
                status: "error".into(),
                entities: None,
                message,
            },
            Err(_) => ParseRow {
                path: rel,
                bytes: size,
                status: "panic".into(),
                entities: None,
                message: "parser panicked".into(),
            },
        };
        rows.push(row);
    }
    std::panic::set_hook(previous);
    let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
    for row in &rows {
        *counts.entry(row.status.as_str()).or_default() += 1;
    }
    println!(
        "dodgy-corpus parse: files={} ok={} error={} panic={}",
        rows.len(),
        counts.get("ok").copied().unwrap_or(0),
        counts.get("error").copied().unwrap_or(0),
        counts.get("panic").copied().unwrap_or(0)
    );
    if let Some(out) = out {
        if let Some(parent) = out.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        let mut text = String::from("path\tbytes\tstatus\tentities\tmessage\n");
        for row in &rows {
            let _ = writeln!(
                text,
                "{}\t{}\t{}\t{}\t{}",
                esc(&row.path),
                row.bytes,
                row.status,
                row.entities.map(|n| n.to_string()).unwrap_or_default(),
                esc(&row.message)
            );
        }
        fs::write(&out, text).map_err(|e| format!("cannot write {}: {e}", out.display()))?;
        println!("wrote {}", out.display());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_catalog_entries() -> Result<(), String> {
        let text = r#"[
            {
                "id": "Pf001",
                "title": "large assembly",
                "category": "perf",
                "section": "12.10",
                "section_dir": "12-10-perf",
                "fixture_path": "step-examples/12-10-perf/Pf001.stp",
                "expected_validation": "occt=shape",
                "expected_kernel_behavior": "stream",
                "provenance_tier": "runtime-only",
                "taxonomy": ["performance", "assembly"],
                "fixture_kind": null,
                "severity": null,
                "reproducer": "r",
                "notes": "n",
                "sender": "s",
                "sources": [],
                "byte_assertions": [],
                "tier3_assertions": [],
                "structural_assertions": [],
                "see_also": [],
                "occ_behavior_note": null,
                "cross_oracle_note": null,
                "closure_intent": null,
                "closure_defect": null,
                "pair_with": null
            }
        ]"#;
        let entries = parse_catalog(text)?;
        assert_eq!(entries.len(), 1);
        assert_eq!(entries[0].id, "Pf001");
        assert_eq!(entries[0].section, "12.10");
        assert_eq!(
            entries[0].fixture_path,
            "step-examples/12-10-perf/Pf001.stp"
        );
        assert_eq!(entries[0].taxonomy, vec!["assembly", "performance"]);
        assert_eq!(entries[0].fixture_kind, "");
        Ok(())
    }

    #[test]
    fn rejects_duplicate_catalog_ids() {
        let text = r#"[{"id":"A1"},{"id":"A1"}]"#;
        assert!(parse_catalog(text).is_err());
    }
}
