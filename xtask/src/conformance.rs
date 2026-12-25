//! Conformance suite tracking driver: fetches a pinned read-only snapshot of
//! the kernel-neutral conformance suite, extracts its versions, registered
//! kernels, family catalog and NIST file list, and compares two snapshots.
//!
//! Invocation:
//!   cargo xtask conformance fetch [--dir DIR] [--rev REV]
//!   cargo xtask conformance report [--dir DIR] [--out DIR]
//!   cargo xtask conformance diff --old DIR --new DIR [--out FILE]
//!   cargo xtask conformance step [--dir DIR] [--out FILE] [--filter TEXT]
//!   cargo xtask conformance summary --results FILE [--previous FILE] [--out FILE]
//!   cargo xtask conformance serve (JSON-line STEP adapter on stdin/stdout)

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;
use std::io::{BufRead, BufReader, Write as IoWrite};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command as ProcessCommand, Stdio};
use std::time::Instant;

use nalgebra::{Matrix3, Rotation3, Unit, Vector3};
use serde::Serialize;
use serde_json::{Value, json};

use crate::conformance_adapter::{PROTOCOL_VERSION, RefusalKind};
use crate::corpus_common::{
    RepoSnapshot, ensure_checkout, read_json, read_repo_snapshot, repo_root, short, take_value,
    verify_head, write_json, write_repo_snapshot,
};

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
    "/protocol/README.md",
    "/protocol/src/",
    "/suite/Cargo.toml",
    "/suite/src/",
    "/suite/assets/",
    "/CHANGELOG.md",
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
        "step" => crate::conformance_step::cmd_step(&args[1..]),
        "summary" => crate::conformance_results::run(&args[1..]),
        "serve" => crate::conformance_adapter::run(&args[1..]),
        "adapter" => crate::conformance_adapter::run(&args[1..]),
        "run" => cmd_run(&args[1..]),
        other => Err(format!("unknown conformance command {other}; {}", usage())),
    }
}

fn usage() -> String {
    "usage: cargo xtask conformance <fetch|report|diff|step|summary|serve|adapter|run> [...]\
     \n  fetch   [--dir DIR] [--rev REV]\
     \n  report  [--dir DIR] [--out DIR]\
     \n  diff    --old DIR --new DIR [--out FILE]\
     \n  step    [--dir DIR] [--out FILE] [--filter TEXT]\
     \n  summary --results FILE [--previous FILE] [--out FILE]\
     \n  serve   (JSON-line adapter on stdin/stdout; alias: adapter)\
     \n  run     [--family box-box] [--seed N] [--count N] [--adapter CMD] [--out FILE]"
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
    snapshot: RepoSnapshot,
    summary: Summary,
}

fn read_snapshot(dir: &Path) -> Result<RepoSnapshot, String> {
    let snapshot = read_repo_snapshot(
        dir,
        &format!(
            "run `cargo xtask conformance fetch --dir {}` first",
            dir.display()
        ),
    )?;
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
    let value: Value = read_json(path, "expected a kernels JSON file")?;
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
    let value: Value = read_json(path, "expected a validation JSON file")?;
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
        write_json(&out, &json)?;
        println!("wrote {}", out.display());
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Local conformance runner: the `box-box` family over the JSON-line adapter
// ---------------------------------------------------------------------------

struct Client {
    child: Child,
    stdin: Option<ChildStdin>,
    stdout: BufReader<std::process::ChildStdout>,
}

impl Client {
    fn spawn(program: &str, args: &[String]) -> Result<Client, String> {
        let mut command = ProcessCommand::new(program);
        command
            .args(args)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit());
        let mut child = command
            .spawn()
            .map_err(|error| format!("cannot start adapter `{program}`: {error}"))?;
        let stdin = child
            .stdin
            .take()
            .ok_or_else(|| "adapter stdin unavailable".to_string())?;
        let stdout = child
            .stdout
            .take()
            .ok_or_else(|| "adapter stdout unavailable".to_string())?;
        Ok(Client {
            child,
            stdin: Some(stdin),
            stdout: BufReader::new(stdout),
        })
    }

    fn request(&mut self, request: &Value) -> Result<Value, String> {
        let line = serde_json::to_string(request).map_err(|error| format!("encode: {error}"))?;
        let stdin = self
            .stdin
            .as_mut()
            .ok_or_else(|| "adapter stdin closed".to_string())?;
        writeln!(stdin, "{line}").map_err(|error| format!("adapter write: {error}"))?;
        stdin
            .flush()
            .map_err(|error| format!("adapter flush: {error}"))?;
        let mut reply = String::new();
        let read = self
            .stdout
            .read_line(&mut reply)
            .map_err(|error| format!("adapter read: {error}"))?;
        if read == 0 {
            return Err("adapter closed stdout".to_string());
        }
        serde_json::from_str(&reply)
            .map_err(|error| format!("adapter reply is not JSON: {error}: {}", reply.trim()))
    }

    fn shutdown(mut self) -> Result<(), String> {
        self.stdin = None;
        let status = self
            .child
            .wait()
            .map_err(|error| format!("adapter wait: {error}"))?;
        if !status.success() {
            return Err(format!("adapter exited with {status}"));
        }
        Ok(())
    }
}

#[derive(Clone, Debug)]
struct ApiError {
    kind: String,
    reason: String,
}

impl ApiError {
    fn protocol(reason: impl Into<String>) -> ApiError {
        ApiError {
            kind: "failed".to_string(),
            reason: reason.into(),
        }
    }

    fn outcome_word(&self) -> &'static str {
        match self.kind.as_str() {
            "unsupported" => "unsupported",
            "crash" => "crash",
            "timeout" => "timeout",
            _ => "refused",
        }
    }
}

fn ask(client: &mut Client, request: Value) -> Result<Value, ApiError> {
    let reply = client.request(&request).map_err(|reason| ApiError {
        kind: "crash".to_string(),
        reason,
    })?;
    if let Some(value) = reply.get("ok") {
        return Ok(value.clone());
    }
    if let Some(reason) = reply.get("err").and_then(Value::as_str) {
        let kind = RefusalKind::from_word(reply.get("kind").and_then(Value::as_str));
        return Err(ApiError {
            kind: kind.word().to_string(),
            reason: reason.to_string(),
        });
    }
    if let Some(message) = reply.get("crash").and_then(Value::as_str) {
        return Err(ApiError {
            kind: "crash".to_string(),
            reason: message.to_string(),
        });
    }
    Err(ApiError::protocol(format!("malformed reply {reply}")))
}

fn number_reply(value: &Value, what: &str) -> Result<f64, ApiError> {
    value
        .as_f64()
        .filter(|number| number.is_finite())
        .ok_or_else(|| ApiError::protocol(format!("{what} reply is not a finite number: {value}")))
}

fn handle_reply(value: &Value, what: &str) -> Result<u64, ApiError> {
    value
        .as_u64()
        .ok_or_else(|| ApiError::protocol(format!("{what} reply is not a handle: {value}")))
}

fn issues_reply(value: &Value) -> Result<Vec<String>, ApiError> {
    let items = value
        .as_array()
        .ok_or_else(|| ApiError::protocol(format!("check reply is not a list: {value}")))?;
    items
        .iter()
        .map(|item| {
            item.as_str()
                .map(str::to_string)
                .ok_or_else(|| ApiError::protocol("check issue is not a string"))
        })
        .collect()
}

struct Measure {
    volume: f64,
    area: f64,
    issues: Vec<String>,
}

struct CaseBuilder<'a> {
    client: &'a mut Client,
    ops: Vec<Value>,
    checks: Vec<Value>,
}

impl<'a> CaseBuilder<'a> {
    fn call(&mut self, label: &str, request: Value) -> Result<Value, ApiError> {
        let started = Instant::now();
        let outcome = ask(self.client, request);
        let mut op = json!({"op": label, "ms": started.elapsed().as_secs_f64() * 1e3});
        match &outcome {
            Ok(_) => op["outcome"] = json!("done"),
            Err(error) => {
                op["outcome"] = json!(error.kind);
                op["error"] = json!(error.reason);
            }
        }
        self.ops.push(op);
        outcome
    }

    fn check(&mut self, clause: &str, ok: bool, detail: impl Into<String>) {
        self.checks
            .push(json!({"clause": clause, "ok": ok, "detail": detail.into()}));
    }

    fn measure(&mut self, handle: u64) -> Result<Measure, ApiError> {
        let volume = ask(self.client, json!({"cmd": "volume", "s": handle}))?;
        let volume = number_reply(&volume, "volume")?;
        let area = ask(self.client, json!({"cmd": "area", "s": handle}))?;
        let area = number_reply(&area, "area")?;
        let issues = ask(self.client, json!({"cmd": "check", "s": handle}))?;
        let issues = issues_reply(&issues)?;
        Ok(Measure {
            volume,
            area,
            issues,
        })
    }
}

#[derive(Clone, Copy, Debug)]
struct BoxSpec {
    lo: [f64; 3],
    size: [f64; 3],
}

impl BoxSpec {
    fn hi(&self) -> [f64; 3] {
        [
            self.lo[0] + self.size[0],
            self.lo[1] + self.size[1],
            self.lo[2] + self.size[2],
        ]
    }

    fn volume(&self) -> f64 {
        self.size[0] * self.size[1] * self.size[2]
    }

    fn area(&self) -> f64 {
        2.0 * (self.size[0] * self.size[1]
            + self.size[1] * self.size[2]
            + self.size[2] * self.size[0])
    }

    fn frame(&self) -> Value {
        json!({
            "origin": self.lo,
            "x": [1.0, 0.0, 0.0],
            "y": [0.0, 1.0, 0.0],
            "z": [0.0, 0.0, 1.0],
        })
    }

    fn request(&self) -> Value {
        json!({"cmd": "box", "frame": self.frame(), "size": self.size})
    }

    fn contains(&self, p: [f64; 3]) -> bool {
        let hi = self.hi();
        (0..3).all(|axis| p[axis] > self.lo[axis] && p[axis] < hi[axis])
    }

    fn near_boundary(&self, p: [f64; 3], margin: f64) -> bool {
        let hi = self.hi();
        (0..3).any(|axis| {
            (p[axis] - self.lo[axis]).abs() <= margin || (p[axis] - hi[axis]).abs() <= margin
        })
    }
}

#[derive(Clone, Copy, Debug)]
struct BoxPair {
    a: BoxSpec,
    b: BoxSpec,
}

fn intersection_of(a: &BoxSpec, b: &BoxSpec) -> Option<BoxSpec> {
    let (a_hi, b_hi) = (a.hi(), b.hi());
    let mut lo = [0.0; 3];
    let mut size = [0.0; 3];
    for axis in 0..3 {
        let low = a.lo[axis].max(b.lo[axis]);
        let high = a_hi[axis].min(b_hi[axis]);
        if high <= low {
            return None;
        }
        lo[axis] = low;
        size[axis] = high - low;
    }
    Some(BoxSpec { lo, size })
}

struct Rng {
    state: u64,
}

impl Rng {
    fn new(seed: u64) -> Rng {
        Rng {
            state: seed ^ 0x9e37_79b9_7f4a_7c15,
        }
    }

    fn next(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    fn index(&mut self, count: usize) -> usize {
        (self.next() % count as u64) as usize
    }
}

fn random_box(rng: &mut Rng) -> BoxSpec {
    let mut lo = [0.0; 3];
    let mut size = [0.0; 3];
    for axis in 0..3 {
        lo[axis] = 0.5 * rng.index(21) as f64;
        size[axis] = 1.0 + 0.5 * rng.index(19) as f64;
    }
    BoxSpec { lo, size }
}

fn generate_box_box(seed: u64, count: usize) -> Vec<BoxPair> {
    let mut rng = Rng::new(seed);
    let mut pairs = Vec::with_capacity(count);
    for _ in 0..count {
        let a = random_box(&mut rng);
        let b = random_box(&mut rng);
        pairs.push(BoxPair { a, b });
    }
    pairs
}

fn box_pair_id(pair: &BoxPair) -> String {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let feed = |hash: &mut u64, value: f64| {
        for byte in value.to_bits().to_le_bytes() {
            *hash ^= byte as u64;
            *hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    for value in pair
        .a
        .lo
        .iter()
        .chain(pair.a.size.iter())
        .chain(pair.b.lo.iter())
        .chain(pair.b.size.iter())
    {
        feed(&mut hash, *value);
    }
    format!("box-box-{hash:016x}")
}

fn volume_bound(area_a: f64, area_b: f64, volume_a: f64, volume_b: f64) -> f64 {
    10.0 * 1.0e-7 * (area_a + area_b) + 1.0e-9 * (volume_a.abs() + volume_b.abs())
}

fn area_bound(area: f64) -> f64 {
    1.0e-6 * area.abs() + 1.0e-9
}

fn radical_inverse(mut index: u64, base: u64) -> f64 {
    let mut result = 0.0;
    let mut factor = 1.0 / base as f64;
    while index > 0 {
        result += factor * (index % base) as f64;
        index /= base;
        factor /= base as f64;
    }
    result
}

fn moved_box_request(spec: &BoxSpec, rotation: &Matrix3<f64>, translation: &Vector3<f64>) -> Value {
    let lo = Vector3::new(spec.lo[0], spec.lo[1], spec.lo[2]);
    let origin = rotation * lo + translation;
    let x = rotation * Vector3::new(1.0, 0.0, 0.0);
    let y = rotation * Vector3::new(0.0, 1.0, 0.0);
    let z = rotation * Vector3::new(0.0, 0.0, 1.0);
    json!({
        "cmd": "box",
        "frame": {
            "origin": [origin[0], origin[1], origin[2]],
            "x": [x[0], x[1], x[2]],
            "y": [y[0], y[1], y[2]],
            "z": [z[0], z[1], z[2]],
        },
        "size": spec.size,
    })
}

fn classify_checks(
    builder: &mut CaseBuilder,
    pair: &BoxPair,
    union: u64,
    common: u64,
    diff_ab: u64,
) -> Result<(), ApiError> {
    let a_hi = pair.a.hi();
    let b_hi = pair.b.hi();
    let mut lo = [0.0; 3];
    let mut hi = [0.0; 3];
    for axis in 0..3 {
        lo[axis] = pair.a.lo[axis].min(pair.b.lo[axis]) - 1.0;
        hi[axis] = a_hi[axis].max(b_hi[axis]) + 1.0;
    }
    let mut points: Vec<[f64; 3]> = Vec::new();
    let mut expected_union = Vec::new();
    let mut expected_common = Vec::new();
    let mut expected_diff = Vec::new();
    let mut index = 1u64;
    while points.len() < 96 && index < 512 {
        let point = [
            lo[0] + (hi[0] - lo[0]) * radical_inverse(index, 2),
            lo[1] + (hi[1] - lo[1]) * radical_inverse(index, 3),
            lo[2] + (hi[2] - lo[2]) * radical_inverse(index, 5),
        ];
        index += 1;
        if pair.a.near_boundary(point, 1.0e-5) || pair.b.near_boundary(point, 1.0e-5) {
            continue;
        }
        let in_a = pair.a.contains(point);
        let in_b = pair.b.contains(point);
        points.push(point);
        expected_union.push(in_a || in_b);
        expected_common.push(in_a && in_b);
        expected_diff.push(in_a && !in_b);
    }
    if points.is_empty() {
        builder.check("B9", true, "no sample points");
        return Ok(());
    }
    let point_values = json!(points);
    for (label, handle, expected) in [
        ("union", union, &expected_union),
        ("intersection", common, &expected_common),
        ("difference", diff_ab, &expected_diff),
    ] {
        let reply = ask(
            builder.client,
            json!({"cmd": "classify", "s": handle, "points": point_values.clone()}),
        )?;
        let words = reply
            .as_array()
            .ok_or_else(|| ApiError::protocol(format!("classify reply is not a list: {reply}")))?;
        let mut mismatches = 0usize;
        for (index, word) in words.iter().enumerate() {
            let got = match word.as_str() {
                Some("in") => true,
                Some("out") => false,
                _ => {
                    mismatches += 1;
                    continue;
                }
            };
            if index >= expected.len() || got != expected[index] {
                mismatches += 1;
            }
        }
        builder.check(
            "B9",
            mismatches <= 1,
            format!(
                "{label}: {mismatches} of {} points placed differently",
                expected.len()
            ),
        );
    }
    Ok(())
}

fn step_roundtrip_check(builder: &mut CaseBuilder, union: u64, union_measure: &Measure, vb: f64) {
    let text = match builder.call(
        "a ∪ b through STEP",
        json!({"cmd": "write_step", "s": union}),
    ) {
        Ok(value) => match value.as_str() {
            Some(text) => text.to_string(),
            None => {
                builder.check("B17", false, "write_step returned no string");
                return;
            }
        },
        Err(error) => {
            builder.check("B17", false, format!("write_step: {}", error.reason));
            return;
        }
    };
    let handle = match builder.call(
        "read a ∪ b from STEP",
        json!({"cmd": "read_step", "text": text}),
    ) {
        Ok(value) => match handle_reply(&value, "read_step") {
            Ok(handle) => handle,
            Err(error) => {
                builder.check("B17", false, error.reason);
                return;
            }
        },
        Err(error) => {
            builder.check("B17", false, format!("read_step: {}", error.reason));
            return;
        }
    };
    let round = match builder.measure(handle) {
        Ok(measure) => measure,
        Err(error) => {
            builder.check("B17", false, error.reason);
            return;
        }
    };
    builder.check(
        "B17",
        round.issues.is_empty(),
        format!("round trip valid: {}", round.issues.join("; ")),
    );
    builder.check(
        "B17",
        (round.volume - union_measure.volume).abs() <= vb,
        format!(
            "round trip volume {:.9} against {:.9} (bound {vb:.3e})",
            round.volume, union_measure.volume
        ),
    );
    builder.check(
        "B17",
        (round.area - union_measure.area).abs() <= area_bound(union_measure.area),
        format!(
            "round trip area {:.9} against {:.9} (bound {:.3e})",
            round.area,
            union_measure.area,
            area_bound(union_measure.area)
        ),
    );
}

fn evaluate_box_pair(builder: &mut CaseBuilder, pair: &BoxPair) -> Result<(), ApiError> {
    let a_reply = builder.call("make a", pair.a.request())?;
    let a = handle_reply(&a_reply, "box a")?;
    let b_reply = builder.call("make b", pair.b.request())?;
    let b = handle_reply(&b_reply, "box b")?;
    let a_measure = builder.measure(a)?;
    let b_measure = builder.measure(b)?;
    let vb = volume_bound(
        a_measure.area,
        b_measure.area,
        a_measure.volume,
        b_measure.volume,
    );
    for (name, measure, spec) in [("a", &a_measure, &pair.a), ("b", &b_measure, &pair.b)] {
        let want_volume = spec.volume();
        builder.check(
            "B0",
            (measure.volume - want_volume).abs() <= vb,
            format!(
                "{name} volume {:.9} against {want_volume:.9} (bound {vb:.3e})",
                measure.volume
            ),
        );
        let want_area = spec.area();
        builder.check(
            "B0",
            (measure.area - want_area).abs() <= area_bound(want_area),
            format!(
                "{name} area {:.9} against {want_area:.9} (bound {:.3e})",
                measure.area,
                area_bound(want_area)
            ),
        );
    }

    let union_reply = builder.call("a ∪ b", json!({"cmd": "union", "a": a, "b": b}))?;
    let union = handle_reply(&union_reply, "union")?;
    let union_measure = builder.measure(union)?;
    let common_reply = builder.call("a ∩ b", json!({"cmd": "intersection", "a": a, "b": b}))?;
    let common = handle_reply(&common_reply, "intersection")?;
    let common_measure = builder.measure(common)?;
    let common_ba_reply = builder.call("b ∩ a", json!({"cmd": "intersection", "a": b, "b": a}))?;
    let common_ba = handle_reply(&common_ba_reply, "intersection b a")?;
    let common_ba_measure = builder.measure(common_ba)?;
    let diff_ab_reply = builder.call("a ∖ b", json!({"cmd": "difference", "a": a, "b": b}))?;
    let diff_ab = handle_reply(&diff_ab_reply, "difference a b")?;
    let diff_ab_measure = builder.measure(diff_ab)?;
    let diff_ba_reply = builder.call("b ∖ a", json!({"cmd": "difference", "a": b, "b": a}))?;
    let diff_ba = handle_reply(&diff_ba_reply, "difference b a")?;
    let diff_ba_measure = builder.measure(diff_ba)?;

    for (name, measure) in [
        ("a", &a_measure),
        ("b", &b_measure),
        ("a ∪ b", &union_measure),
        ("a ∩ b", &common_measure),
        ("b ∩ a", &common_ba_measure),
        ("a ∖ b", &diff_ab_measure),
        ("b ∖ a", &diff_ba_measure),
    ] {
        builder.check(
            "B1",
            measure.issues.is_empty(),
            format!("{name}: {}", measure.issues.join("; ")),
        );
    }

    let (want_intersection_volume, want_intersection_area) =
        intersection_of(&pair.a, &pair.b).map_or((0.0, 0.0), |spec| (spec.volume(), spec.area()));
    builder.check(
        "B2",
        (common_measure.volume - want_intersection_volume).abs() <= vb,
        format!(
            "a ∩ b volume {:.9} against {want_intersection_volume:.9} (bound {vb:.3e})",
            common_measure.volume
        ),
    );
    builder.check(
        "B2",
        (common_measure.area - want_intersection_area).abs() <= area_bound(want_intersection_area),
        format!(
            "a ∩ b area {:.9} against {want_intersection_area:.9} (bound {:.3e})",
            common_measure.area,
            area_bound(want_intersection_area)
        ),
    );

    let d3 = union_measure.volume + common_measure.volume - a_measure.volume - b_measure.volume;
    builder.check(
        "B3",
        d3.abs() <= vb,
        format!("|a∪b| + |a∩b| - |a| - |b| = {d3:.3e} (bound {vb:.3e})"),
    );
    let d4a = diff_ab_measure.volume + common_measure.volume - a_measure.volume;
    let d4b = diff_ba_measure.volume + common_measure.volume - b_measure.volume;
    builder.check(
        "B4",
        d4a.abs() <= vb,
        format!("|a∖b| + |a∩b| - |a| = {d4a:.3e} (bound {vb:.3e})"),
    );
    builder.check(
        "B4",
        d4b.abs() <= vb,
        format!("|b∖a| + |a∩b| - |b| = {d4b:.3e} (bound {vb:.3e})"),
    );
    let d5 = common_ba_measure.volume - common_measure.volume;
    builder.check(
        "B5",
        d5.abs() <= vb,
        format!("|b∩a| - |a∩b| = {d5:.3e} (bound {vb:.3e})"),
    );

    let rotation =
        *Rotation3::from_axis_angle(&Unit::new_normalize(Vector3::new(0.0, 0.0, 1.0)), 0.5)
            .matrix();
    let translation = Vector3::new(7.0, -3.0, 2.0);
    let moved_a_reply = builder.call(
        "moved a",
        moved_box_request(&pair.a, &rotation, &translation),
    )?;
    let moved_a = handle_reply(&moved_a_reply, "moved a")?;
    let moved_b_reply = builder.call(
        "moved b",
        moved_box_request(&pair.b, &rotation, &translation),
    )?;
    let moved_b = handle_reply(&moved_b_reply, "moved b")?;
    let moved_common_reply = builder.call(
        "moved a ∩ moved b",
        json!({"cmd": "intersection", "a": moved_a, "b": moved_b}),
    )?;
    let moved_common = handle_reply(&moved_common_reply, "moved intersection")?;
    let moved_common_measure = builder.measure(moved_common)?;
    let d6 = moved_common_measure.volume - common_measure.volume;
    builder.check(
        "B6",
        d6.abs() <= vb,
        format!("moved intersection volume difference {d6:.3e} (bound {vb:.3e})"),
    );

    let a_after = builder.measure(a)?;
    let b_after = builder.measure(b)?;
    builder.check(
        "B7",
        a_after.volume == a_measure.volume
            && a_after.area == a_measure.area
            && a_after.issues == a_measure.issues,
        format!(
            "a volume {:.9} -> {:.9}, area {:.9} -> {:.9}",
            a_measure.volume, a_after.volume, a_measure.area, a_after.area
        ),
    );
    builder.check(
        "B7",
        b_after.volume == b_measure.volume
            && b_after.area == b_measure.area
            && b_after.issues == b_measure.issues,
        format!(
            "b volume {:.9} -> {:.9}, area {:.9} -> {:.9}",
            b_measure.volume, b_after.volume, b_measure.area, b_after.area
        ),
    );

    classify_checks(builder, pair, union, common, diff_ab)?;
    step_roundtrip_check(builder, union, &union_measure, vb);

    let again_reply = builder.call(
        "a ∩ b again",
        json!({"cmd": "intersection", "a": a, "b": b}),
    )?;
    let again = handle_reply(&again_reply, "intersection again")?;
    let again_measure = builder.measure(again)?;
    builder.check(
        "B20",
        again_measure.volume == common_measure.volume && again_measure.area == common_measure.area,
        format!(
            "intersection volume {:.9} -> {:.9}, area {:.9} -> {:.9}",
            common_measure.volume, again_measure.volume, common_measure.area, again_measure.area
        ),
    );
    Ok(())
}

fn run_box_pair(client: &mut Client, pair: &BoxPair, id: &str) -> Value {
    let mut builder = CaseBuilder {
        client,
        ops: Vec::new(),
        checks: Vec::new(),
    };
    let result = evaluate_box_pair(&mut builder, pair);
    let (outcome, result_word, why) = match result {
        Ok(()) => {
            if let Some(failed) = builder
                .checks
                .iter()
                .find(|check| check["ok"] == json!(false))
            {
                (
                    "fail",
                    "fail",
                    Some(format!(
                        "{}: {}",
                        failed["clause"].as_str().unwrap_or(""),
                        failed["detail"].as_str().unwrap_or("")
                    )),
                )
            } else {
                ("pass", "1e-7", None)
            }
        }
        Err(error) => {
            let word = error.outcome_word();
            (
                word,
                word,
                Some(format!("{}: {}", error.kind, error.reason)),
            )
        }
    };
    let mut value = json!({
        "id": id,
        "test": "booleans/boxes",
        "family": "box-box",
        "kind": "exact",
        "outcome": outcome,
        "result": result_word,
        "checks": builder.checks,
        "ops": builder.ops,
    });
    if let Some(why) = why {
        value["why"] = json!(why);
    }
    value
}

fn speaks(ours: &str, theirs: &str) -> bool {
    let major = |version: &str| {
        version
            .split('.')
            .next()
            .and_then(|part| part.parse::<u64>().ok())
    };
    major(ours).is_some() && major(ours) == major(theirs)
}

fn summarize_report(cases: &[Value]) -> Value {
    let mut pass = 0usize;
    let mut fail = 0usize;
    let mut refused = 0usize;
    let mut unsupported = 0usize;
    let mut crash = 0usize;
    let mut failed_checks: BTreeMap<String, usize> = BTreeMap::new();
    for case in cases {
        match case["outcome"].as_str().unwrap_or("") {
            "pass" => pass += 1,
            "fail" => fail += 1,
            "refused" => refused += 1,
            "unsupported" => unsupported += 1,
            "crash" => crash += 1,
            _ => {}
        }
        if let Some(checks) = case["checks"].as_array() {
            for check in checks {
                if check["ok"] == json!(false) {
                    let clause = check["clause"].as_str().unwrap_or("?").to_string();
                    *failed_checks.entry(clause).or_default() += 1;
                }
            }
        }
    }
    json!({
        "cases": cases.len(),
        "pass": pass,
        "fail": fail,
        "refused": refused,
        "unsupported": unsupported,
        "crash": crash,
        "pass_1e7": pass,
        "failed_checks": failed_checks,
    })
}

fn cmd_run(args: &[String]) -> Result<(), String> {
    let mut family = "box-box".to_string();
    let mut seed = 1u64;
    let mut count = 60usize;
    let mut adapter_command: Option<String> = None;
    let mut out: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--family" => family = take_value(args, &mut i, "--family")?,
            "--seed" => {
                seed = take_value(args, &mut i, "--seed")?
                    .parse()
                    .map_err(|_| "--seed is not an integer".to_string())?;
            }
            "--count" => {
                count = take_value(args, &mut i, "--count")?
                    .parse()
                    .map_err(|_| "--count is not an integer".to_string())?;
            }
            "--adapter" => adapter_command = Some(take_value(args, &mut i, "--adapter")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            other => return Err(format!("unknown run argument {other}")),
        }
        i += 1;
    }
    if family != "box-box" {
        return Err(format!(
            "unsupported family {family}; this runner offers box-box"
        ));
    }
    let (program, program_args) = match adapter_command {
        Some(command) => {
            let mut parts = command.split_whitespace();
            let program = parts
                .next()
                .ok_or_else(|| "--adapter is empty".to_string())?
                .to_string();
            let args = parts.map(str::to_string).collect();
            (program, args)
        }
        None => {
            let exe = std::env::current_exe()
                .map_err(|error| format!("cannot locate xtask executable: {error}"))?;
            (
                exe.to_string_lossy().to_string(),
                vec!["conformance".to_string(), "adapter".to_string()],
            )
        }
    };
    let mut client = Client::spawn(&program, &program_args)?;
    let hello = ask(&mut client, json!({"cmd": "hello"}))
        .map_err(|error| format!("adapter hello: {} ({})", error.reason, error.kind))?;
    let protocol = hello
        .get("protocol")
        .and_then(Value::as_str)
        .unwrap_or_default();
    if !speaks(PROTOCOL_VERSION, protocol) {
        return Err(format!(
            "adapter speaks protocol {protocol}, runner speaks {PROTOCOL_VERSION}"
        ));
    }
    let supports: Vec<String> = hello
        .get("supports")
        .and_then(Value::as_array)
        .map(|items| {
            items
                .iter()
                .filter_map(Value::as_str)
                .map(str::to_string)
                .collect()
        })
        .unwrap_or_default();
    let pairs = generate_box_box(seed, count);
    let mut cases = Vec::with_capacity(pairs.len());
    for pair in &pairs {
        ask(&mut client, json!({"cmd": "reset"}))
            .map_err(|error| format!("adapter reset: {} ({})", error.reason, error.kind))?;
        let id = box_pair_id(pair);
        cases.push(run_box_pair(&mut client, pair, &id));
    }
    client.shutdown()?;
    let summary = summarize_report(&cases);
    let report = json!({
        "report": "local-box-box/1",
        "protocol": PROTOCOL_VERSION,
        "family": family,
        "seed": seed,
        "adapter": {
            "name": hello.get("name"),
            "version": hello.get("version"),
            "tolerance": hello.get("tolerance"),
            "configuration": hello.get("configuration"),
            "supports": supports,
        },
        "summary": summary,
        "cases": cases,
    });
    println!(
        "conformance run: family={} seed={} cases={} pass={} fail={} refused={} unsupported={} crash={}",
        family,
        seed,
        summary["cases"],
        summary["pass"],
        summary["fail"],
        summary["refused"],
        summary["unsupported"],
        summary["crash"]
    );
    if let Some(out) = out {
        if let Some(parent) = out.parent() {
            fs::create_dir_all(parent)
                .map_err(|error| format!("cannot create {}: {error}", parent.display()))?;
        }
        let text =
            serde_json::to_string_pretty(&report).map_err(|error| format!("encode: {error}"))?;
        fs::write(&out, text)
            .map_err(|error| format!("cannot write {}: {error}", out.display()))?;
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

    #[test]
    fn box_generator_is_deterministic_and_on_the_grid() {
        let first = generate_box_box(1, 4);
        let second = generate_box_box(1, 4);
        assert_eq!(first.len(), 4);
        for (a, b) in first.iter().zip(&second) {
            assert_eq!(a.a.lo, b.a.lo);
            assert_eq!(a.a.size, b.a.size);
            assert_eq!(a.b.lo, b.b.lo);
            assert_eq!(a.b.size, b.b.size);
            assert_eq!(box_pair_id(a), box_pair_id(b));
        }
        assert_ne!(box_pair_id(&first[0]), box_pair_id(&first[1]));
        for pair in &first {
            for spec in [pair.a, pair.b] {
                for axis in 0..3 {
                    assert!(spec.lo[axis] >= 0.0 && spec.lo[axis] <= 10.0);
                    assert!(spec.size[axis] >= 1.0 && spec.size[axis] <= 10.0);
                    assert_eq!((spec.lo[axis] * 2.0).fract(), 0.0);
                    assert_eq!((spec.size[axis] * 2.0).fract(), 0.0);
                }
            }
        }
    }

    #[test]
    fn box_intersection_and_bounds_are_closed_forms() {
        let a = BoxSpec {
            lo: [0.0, 0.0, 0.0],
            size: [4.0, 2.0, 2.0],
        };
        let b = BoxSpec {
            lo: [1.0, 0.5, 1.0],
            size: [2.0, 2.0, 2.0],
        };
        let common = intersection_of(&a, &b).expect("overlapping boxes");
        assert_eq!(common.lo, [1.0, 0.5, 1.0]);
        assert_eq!(common.size, [2.0, 1.5, 1.0]);
        assert!((common.volume() - 3.0).abs() < 1e-12);
        assert!((common.area() - 13.0).abs() < 1e-12);
        let far = BoxSpec {
            lo: [5.0, 5.0, 5.0],
            size: [1.0, 1.0, 1.0],
        };
        assert!(intersection_of(&a, &far).is_none());
        let touching = BoxSpec {
            lo: [4.0, 0.0, 0.0],
            size: [1.0, 1.0, 1.0],
        };
        assert!(intersection_of(&a, &touching).is_none());
        assert_eq!(radical_inverse(1, 2), 0.5);
        assert!((radical_inverse(2, 2) - 0.25).abs() < 1e-12);
        assert!(speaks("1.1.0", "1.0.0"));
        assert!(!speaks("1.1.0", "2.0.1"));
    }
}
