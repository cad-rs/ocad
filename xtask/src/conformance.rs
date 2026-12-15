//! Conformance suite tracking driver: fetches a pinned read-only snapshot of
//! the kernel-neutral conformance suite, extracts its versions, registered
//! kernels, family catalog and NIST file list, and compares two snapshots.
//!
//! Invocation:
//!   cargo xtask conformance fetch [--dir DIR] [--rev REV]
//!   cargo xtask conformance report [--dir DIR] [--out DIR]
//!   cargo xtask conformance diff --old DIR --new DIR [--out FILE]

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::corpus_common::{ensure_checkout, repo_root, short, verify_head};

const DEFAULT_DIR: &str = "temp/corpus/conformance";
const REPO_URL: &str = "https://github.com/springcraft-ai/brep-conformance.git";
const REPO_PIN: &str = "0c56dd4ee6cf23b417f9788f2c275a0fb65a8067";
const REPO_PATHS: &[&str] = &[
    "/Cargo.toml",
    "/README.md",
    "/kernels.json",
    "/LICENSE-MIT",
    "/LICENSE-APACHE",
    "/protocol/Cargo.toml",
    "/protocol/src/",
    "/suite/Cargo.toml",
    "/suite/src/",
    "/suite/fixtures/step/",
    "/doc/",
    "/nist/validation.json",
    "/nist/NOTICE",
    "/nist/fetch.py",
];

pub fn run(args: &[String]) -> Result<(), String> {
    let Some(command) = args.first().map(String::as_str) else {
        return Err(usage());
    };
    match command {
        "fetch" => cmd_fetch(&args[1..]),
        "report" => cmd_report(&args[1..]),
        "diff" => cmd_diff(&args[1..]),
        other => Err(format!("unknown conformance command {other}; {}", usage())),
    }
}

fn usage() -> String {
    "usage: cargo xtask conformance <fetch|report|diff> [...]\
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
        "conformance fetched: repo {} in {}",
        short(&commit),
        dir.display()
    );
    Ok(())
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
struct KernelEntry {
    kernel: String,
    version: String,
    license: String,
    source: String,
    maintained_by_suite: bool,
    adapter_repo: String,
    adapter_commit: String,
    adapter_license: String,
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
struct FamilyInfo {
    name: String,
    version: u64,
    count: u64,
    kind: String,
}

#[derive(Serialize)]
struct Summary {
    schema: u32,
    repo_rev: String,
    suite_version: String,
    contract_version: String,
    protocol_version: String,
    results_format: u64,
    family_blocks: usize,
    family_cases: u64,
    extra_cases: u64,
    base_cases: u64,
    nist_cases: usize,
    cases_with_nist: u64,
    kernel_count: usize,
    kernels: Vec<KernelEntry>,
    families: Vec<FamilyInfo>,
    nist_files: Vec<String>,
    nist_with_volume: usize,
}

struct Scanned {
    snapshot: Snapshot,
    summary: Summary,
}

fn read_snapshot(dir: &Path) -> Result<Snapshot, String> {
    let path = dir.join("snapshot.json");
    let text = fs::read_to_string(&path).map_err(|e| {
        format!(
            "cannot read {}: {e}; run `cargo xtask conformance fetch --dir {}` first",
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
    let suite_version = package_version(&repo.join("suite").join("Cargo.toml"))?;
    let protocol_version = package_version(&repo.join("protocol").join("Cargo.toml"))?;
    let run_rs = read_text(&repo.join("suite").join("src").join("run.rs"))?;
    let contract_version = extract_quoted_const(&run_rs, "CONTRACT_VERSION").unwrap_or_default();
    let results_format = extract_num_const(&run_rs, "RESULTS_FORMAT").unwrap_or_default();
    let kernels = parse_kernels(&repo.join("kernels.json"))?;
    let generate = read_text(&repo.join("suite").join("src").join("generate.rs"))?;
    let families = parse_families(&generate);
    let transforms = extract_num_const(&generate, "TRANSFORMS").unwrap_or(0);
    let stretches = extract_num_const(&generate, "STRETCHES").unwrap_or(0);
    let limits_path = repo
        .join("suite")
        .join("src")
        .join("generate")
        .join("limits.rs");
    let transform_limits = read_text(&limits_path)
        .ok()
        .and_then(|t| extract_num_const(&t, "TRANSFORM_LIMITS"))
        .unwrap_or(0);
    let family_cases: u64 = families.iter().map(|f| f.count).sum();
    let extra_cases = transforms + stretches + transform_limits;
    let base_cases = family_cases + extra_cases;
    let (nist_files, nist_with_volume) = parse_nist(&repo.join("nist").join("validation.json"))?;
    let nist_cases = nist_files.len();
    let summary = Summary {
        schema: 1,
        repo_rev: snapshot.repo_rev.clone(),
        suite_version,
        contract_version,
        protocol_version,
        results_format,
        family_blocks: families.len(),
        family_cases,
        extra_cases,
        base_cases,
        nist_cases,
        cases_with_nist: base_cases + nist_cases as u64,
        kernel_count: kernels.len(),
        kernels,
        families,
        nist_files,
        nist_with_volume,
    };
    Ok(Scanned { snapshot, summary })
}

fn read_text(path: &Path) -> Result<String, String> {
    fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))
}

fn package_version(path: &Path) -> Result<String, String> {
    let text = read_text(path)?;
    let mut in_package = false;
    for line in text.lines() {
        let trimmed = line.trim();
        if trimmed.starts_with('[') {
            in_package = trimmed == "[package]";
            continue;
        }
        if in_package {
            if let Some(rest) = trimmed.strip_prefix("version") {
                if let Some((_, value)) = rest.split_once('=') {
                    return Ok(value.trim().trim_matches('"').to_string());
                }
            }
        }
    }
    Err(format!("no [package] version in {}", path.display()))
}

fn extract_quoted_const(text: &str, name: &str) -> Option<String> {
    for line in text.lines() {
        let trimmed = line.trim();
        if trimmed.starts_with("pub const") && trimmed.contains(name) {
            if let Some(start) = trimmed.find('"') {
                if let Some(end) = trimmed[start + 1..].find('"') {
                    return Some(trimmed[start + 1..start + 1 + end].to_string());
                }
            }
        }
    }
    None
}

fn extract_num_const(text: &str, name: &str) -> Option<u64> {
    for line in text.lines() {
        let trimmed = line.trim();
        if trimmed.starts_with("pub const") && trimmed.contains(name) {
            if let Some((_, rest)) = trimmed.split_once('=') {
                let digits: String = rest
                    .trim_start()
                    .chars()
                    .take_while(|c| c.is_ascii_digit())
                    .collect();
                if let Ok(v) = digits.parse() {
                    return Some(v);
                }
            }
        }
    }
    None
}

fn parse_kernels(path: &Path) -> Result<Vec<KernelEntry>, String> {
    let text = read_text(path)?;
    let value: Value =
        serde_json::from_str(&text).map_err(|e| format!("bad {}: {e}", path.display()))?;
    let list = value
        .get("kernels")
        .and_then(Value::as_array)
        .ok_or_else(|| format!("{} has no kernels array", path.display()))?;
    let mut out = Vec::new();
    for k in list {
        let get = |v: &Value, key: &str| {
            v.get(key)
                .and_then(Value::as_str)
                .unwrap_or_default()
                .to_string()
        };
        let adapter = k.get("adapter").cloned().unwrap_or(Value::Null);
        out.push(KernelEntry {
            kernel: get(k, "kernel"),
            version: get(k, "version"),
            license: get(k, "license"),
            source: get(k, "source"),
            maintained_by_suite: k
                .get("maintained_by_suite")
                .and_then(Value::as_bool)
                .unwrap_or(false),
            adapter_repo: get(&adapter, "repo"),
            adapter_commit: get(&adapter, "commit"),
            adapter_license: get(&adapter, "license"),
        });
    }
    out.sort_by(|a, b| a.kernel.cmp(&b.kernel));
    Ok(out)
}

fn parse_families(text: &str) -> Vec<FamilyInfo> {
    let lines: Vec<&str> = text.lines().collect();
    let mut out = Vec::new();
    let mut i = 0;
    while i < lines.len() {
        let trimmed = lines[i].trim();
        let kind = if trimmed.starts_with("Family {") {
            Some("family")
        } else if trimmed.starts_with("FeatureFamily {") {
            Some("feature")
        } else if trimmed.starts_with("NumberedFamily {") {
            Some("numbered")
        } else {
            None
        };
        let Some(kind) = kind else {
            i += 1;
            continue;
        };
        let mut depth = 0i32;
        let mut block = String::new();
        let mut j = i;
        loop {
            let line = lines[j];
            for ch in line.chars() {
                if ch == '{' {
                    depth += 1;
                } else if ch == '}' {
                    depth -= 1;
                }
            }
            block.push_str(line);
            block.push('\n');
            if depth <= 0 || j + 1 >= lines.len() {
                break;
            }
            j += 1;
        }
        if let (Some(name), Some(version), Some(count)) = (
            block_string_field(&block, "name"),
            block_num_field(&block, "version"),
            block_num_field(&block, "count"),
        ) {
            out.push(FamilyInfo {
                name,
                version,
                count,
                kind: kind.to_string(),
            });
        }
        i = j + 1;
    }
    out.sort_by(|a, b| a.name.cmp(&b.name));
    out
}

fn block_string_field(block: &str, field: &str) -> Option<String> {
    let needle = format!("{field}:");
    let start = block.find(&needle)?;
    let rest = &block[start + needle.len()..];
    let quote = rest.find('"')?;
    let after = &rest[quote + 1..];
    let end = after.find('"')?;
    Some(after[..end].to_string())
}

fn block_num_field(block: &str, field: &str) -> Option<u64> {
    let needle = format!("{field}:");
    let start = block.find(&needle)?;
    let rest = block[start + needle.len()..].trim_start();
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    digits.parse().ok()
}

fn parse_nist(path: &Path) -> Result<(Vec<String>, usize), String> {
    if !path.is_file() {
        return Ok((Vec::new(), 0));
    }
    let text = read_text(path)?;
    let value: Value =
        serde_json::from_str(&text).map_err(|e| format!("bad {}: {e}", path.display()))?;
    let Some(map) = value.as_object() else {
        return Err(format!("{} is not an object", path.display()));
    };
    let mut files: Vec<String> = map.keys().cloned().collect();
    files.sort();
    let with_volume = map
        .values()
        .filter(|v| v.get("volume").and_then(Value::as_f64).is_some())
        .count();
    Ok((files, with_volume))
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
    write_kernels_tsv(&out_dir.join("kernels.tsv"), &scanned.summary.kernels)?;
    write_families_tsv(&out_dir.join("families.tsv"), &scanned.summary.families)?;
    let s = &scanned.summary;
    println!(
        "conformance snapshot: repo {}",
        short(&scanned.snapshot.repo_rev)
    );
    println!(
        "versions: suite={} contract={} protocol={} results_format={}",
        s.suite_version, s.contract_version, s.protocol_version, s.results_format
    );
    println!(
        "families: blocks={} cases={} extra={} base={} nist={} total_with_nist={}",
        s.family_blocks,
        s.family_cases,
        s.extra_cases,
        s.base_cases,
        s.nist_cases,
        s.cases_with_nist
    );
    println!(
        "kernels ({}) and nist files ({}, with_volume={})",
        s.kernel_count, s.nist_cases, s.nist_with_volume
    );
    println!("wrote {}", summary_path.display());
    Ok(())
}

fn write_kernels_tsv(path: &Path, kernels: &[KernelEntry]) -> Result<(), String> {
    let mut out = String::from(
        "kernel\tversion\tlicense\tsource\tmaintained_by_suite\tadapter_repo\tadapter_commit\tadapter_license\n",
    );
    for k in kernels {
        let _ = writeln!(
            out,
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
            k.kernel,
            k.version,
            k.license,
            k.source,
            k.maintained_by_suite,
            k.adapter_repo,
            k.adapter_commit,
            k.adapter_license
        );
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

fn write_families_tsv(path: &Path, families: &[FamilyInfo]) -> Result<(), String> {
    let mut out = String::from("family\tkind\tversion\tcount\n");
    for f in families {
        let _ = writeln!(out, "{}\t{}\t{}\t{}", f.name, f.kind, f.version, f.count);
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
    let mut version_changes = Vec::new();
    for (label, a, b) in [
        (
            "suite",
            &old.summary.suite_version,
            &new.summary.suite_version,
        ),
        (
            "contract",
            &old.summary.contract_version,
            &new.summary.contract_version,
        ),
        (
            "protocol",
            &old.summary.protocol_version,
            &new.summary.protocol_version,
        ),
    ] {
        if a != b {
            version_changes.push(format!("{label}: {a} -> {b}"));
        }
    }
    if old.summary.results_format != new.summary.results_format {
        version_changes.push(format!(
            "results_format: {} -> {}",
            old.summary.results_format, new.summary.results_format
        ));
    }
    let old_kernels: BTreeMap<&str, &KernelEntry> = old
        .summary
        .kernels
        .iter()
        .map(|k| (k.kernel.as_str(), k))
        .collect();
    let new_kernels: BTreeMap<&str, &KernelEntry> = new
        .summary
        .kernels
        .iter()
        .map(|k| (k.kernel.as_str(), k))
        .collect();
    let mut kernel_changes = Vec::new();
    for name in old_kernels
        .keys()
        .chain(new_kernels.keys())
        .collect::<BTreeSet<_>>()
    {
        match (old_kernels.get(*name), new_kernels.get(*name)) {
            (None, Some(k)) => {
                kernel_changes.push(format!("+ {name} {} ({})", k.version, k.license))
            }
            (Some(k), None) => {
                kernel_changes.push(format!("- {name} {} ({})", k.version, k.license))
            }
            (Some(a), Some(b)) if a != b => kernel_changes.push(format!(
                "~ {name}: {} / {} -> {} / {}",
                a.version, a.adapter_commit, b.version, b.adapter_commit
            )),
            _ => {}
        }
    }
    let old_fam: BTreeMap<&str, &FamilyInfo> = old
        .summary
        .families
        .iter()
        .map(|f| (f.name.as_str(), f))
        .collect();
    let new_fam: BTreeMap<&str, &FamilyInfo> = new
        .summary
        .families
        .iter()
        .map(|f| (f.name.as_str(), f))
        .collect();
    let mut family_changes = Vec::new();
    for name in old_fam
        .keys()
        .chain(new_fam.keys())
        .collect::<BTreeSet<_>>()
    {
        match (old_fam.get(*name), new_fam.get(*name)) {
            (None, Some(f)) => {
                family_changes.push(format!("+ {name} count={} v{}", f.count, f.version))
            }
            (Some(f), None) => {
                family_changes.push(format!("- {name} count={} v{}", f.count, f.version))
            }
            (Some(a), Some(b)) if a != b => family_changes.push(format!(
                "~ {name}: v{} count={} -> v{} count={}",
                a.version, a.count, b.version, b.count
            )),
            _ => {}
        }
    }
    let old_nist: BTreeSet<&str> = old.summary.nist_files.iter().map(String::as_str).collect();
    let new_nist: BTreeSet<&str> = new.summary.nist_files.iter().map(String::as_str).collect();
    let nist_added: Vec<String> = new_nist
        .difference(&old_nist)
        .map(|s| (*s).to_string())
        .collect();
    let nist_removed: Vec<String> = old_nist
        .difference(&new_nist)
        .map(|s| (*s).to_string())
        .collect();
    println!(
        "conformance diff: repo {} -> {}",
        short(&old.snapshot.repo_rev),
        short(&new.snapshot.repo_rev)
    );
    println!(
        "cases: base {} -> {}, with_nist {} -> {} (families {} -> {}, nist {} -> {})",
        old.summary.base_cases,
        new.summary.base_cases,
        old.summary.cases_with_nist,
        new.summary.cases_with_nist,
        old.summary.family_blocks,
        new.summary.family_blocks,
        old.summary.nist_cases,
        new.summary.nist_cases
    );
    println!(
        "kernels: {} -> {}",
        old.summary.kernel_count, new.summary.kernel_count
    );
    for (label, list) in [
        ("version changes", &version_changes),
        ("kernel changes", &kernel_changes),
        ("family changes", &family_changes),
    ] {
        if !list.is_empty() {
            println!("{label} ({}):", list.len());
            for line in list {
                println!("  {line}");
            }
        }
    }
    if !nist_added.is_empty() {
        println!(
            "nist added ({}): {}",
            nist_added.len(),
            nist_added.join(", ")
        );
    }
    if !nist_removed.is_empty() {
        println!(
            "nist removed ({}): {}",
            nist_removed.len(),
            nist_removed.join(", ")
        );
    }
    if let Some(out) = out {
        if let Some(parent) = out.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        let json = serde_json::json!({
            "old_rev": old.snapshot.repo_rev,
            "new_rev": new.snapshot.repo_rev,
            "old_base_cases": old.summary.base_cases,
            "new_base_cases": new.summary.base_cases,
            "old_cases_with_nist": old.summary.cases_with_nist,
            "new_cases_with_nist": new.summary.cases_with_nist,
            "version_changes": version_changes,
            "kernel_changes": kernel_changes,
            "family_changes": family_changes,
            "nist_added": nist_added,
            "nist_removed": nist_removed,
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
    fn parses_family_blocks() {
        let src = "\
pub const FAMILIES: &[Family] = &[\n\
    Family {\n\
        name: \"box-box\",\n\
        version: 1,\n\
        count: 60,\n\
        draw: |r| pair(box_box(r)),\n\
    },\n\
];\n\
pub const FEATURE_FAMILIES: &[FeatureFamily] = &[\n\
    FeatureFamily {\n\
        name: \"shell-inside\",\n\
        version: 2,\n\
        count: 8,\n\
        draw: |r| pair(x),\n\
    },\n\
];\n";
        let fams = parse_families(src);
        assert_eq!(fams.len(), 2);
        let a = fams.iter().find(|f| f.name == "box-box").unwrap();
        assert_eq!((a.version, a.count, a.kind.as_str()), (1, 60, "family"));
        let b = fams.iter().find(|f| f.name == "shell-inside").unwrap();
        assert_eq!((b.version, b.count, b.kind.as_str()), (2, 8, "feature"));
    }

    #[test]
    fn extracts_versions_and_numbers() {
        let text =
            "pub const SUITE_VERSION: &str = \"3.0.2\";\npub const RESULTS_FORMAT: u32 = 1;\n";
        assert_eq!(
            extract_quoted_const(text, "SUITE_VERSION").as_deref(),
            Some("3.0.2")
        );
        assert_eq!(extract_num_const(text, "RESULTS_FORMAT"), Some(1));
    }
}
