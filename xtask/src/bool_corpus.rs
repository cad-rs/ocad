//! Boolean corpus tracking driver: fetches pinned read-only snapshots of the
//! external Boolean case corpus and its recorded outcome tables, builds a
//! normalized catalog, and compares two snapshots.
//!
//! Invocation:
//!   cargo xtask bool-corpus fetch [--dir DIR] [--cases-rev REV] [--tracking-rev REV]
//!   cargo xtask bool-corpus report [--dir DIR] [--out DIR]
//!   cargo xtask bool-corpus diff --old DIR --new DIR [--out FILE]

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fmt::Write as _;
use std::fs;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::Command;

use flate2::read::GzDecoder;
use serde::{Deserialize, Serialize};
use serde_json::Value;

const DEFAULT_DIR: &str = "temp/corpus/bool";
const CASES_URL: &str = "https://github.com/tangency-labs/solidcore.git";
const TRACKING_URL: &str = "https://github.com/tangency-labs/scx.git";
const CASES_PIN: &str = "5ed0ecae96d65343c277fe0fd3de33af4f5d2150";
const TRACKING_PIN: &str = "67d602008febcdb14f71fe1e6f1295b5f6020685";
const CASES_SUBDIR: &str = "crates/solidcore/tests/kernel_cases";
const PIN_TESTS_SUBDIR: &str = "crates/scx-difftest/tests/data/pin-cases/pin_tests/booleans";
const TRACKING_PATHS: &[&str] = &[
    "/crates/scx-difftest/tests/diff/booleans_count.txt",
    "/crates/scx-difftest/tests/diff/booleans_pin.txt",
    "/crates/scx-difftest/tests/diff/booleans_pin_tests_count.txt",
    "/crates/scx-difftest/tests/diff/booleans_pin_tests_pin.txt",
    "/crates/scx-difftest/tests/diff/t_booleans.rs",
    "/corpus/brep-bench.tsv",
    "/crates/scx-difftest/tests/data/corrected-volumes/",
    "/crates/scx-difftest/tests/data/pin-cases/pin_tests/booleans/",
];
const ANALYTIC_SURFACES: &[&str] = &["plane", "cylinder", "cone", "sphere", "torus"];

pub fn run(args: &[String]) -> Result<(), String> {
    let Some(command) = args.first().map(String::as_str) else {
        return Err(usage());
    };
    match command {
        "fetch" => cmd_fetch(&args[1..]),
        "report" => cmd_report(&args[1..]),
        "diff" => cmd_diff(&args[1..]),
        other => Err(format!("unknown bool-corpus command {other}; {}", usage())),
    }
}

fn usage() -> String {
    "usage: cargo xtask bool-corpus <fetch|report|diff> [...]\
     \n  fetch  [--dir DIR] [--cases-rev REV] [--tracking-rev REV]\
     \n  report [--dir DIR] [--out DIR]\
     \n  diff   --old DIR --new DIR [--out FILE]"
        .into()
}

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .to_path_buf()
}

fn default_dir() -> PathBuf {
    repo_root().join(DEFAULT_DIR)
}

// ---------------------------------------------------------------------------
// Snapshot fetch
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
struct Snapshot {
    schema: u32,
    cases_url: String,
    cases_rev: String,
    tracking_url: String,
    tracking_rev: String,
}

fn cmd_fetch(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut cases_rev = CASES_PIN.to_string();
    let mut tracking_rev = TRACKING_PIN.to_string();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => {
                i += 1;
                dir = PathBuf::from(args.get(i).ok_or("--dir needs a value")?);
            }
            "--cases-rev" => {
                i += 1;
                cases_rev = args.get(i).ok_or("--cases-rev needs a value")?.clone();
            }
            "--tracking-rev" => {
                i += 1;
                tracking_rev = args.get(i).ok_or("--tracking-rev needs a value")?.clone();
            }
            other => return Err(format!("unknown fetch argument {other}")),
        }
        i += 1;
    }
    fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    let cases_commit = ensure_checkout(
        &dir.join("cases"),
        CASES_URL,
        &cases_rev,
        &[format!("/{CASES_SUBDIR}/")],
    )?;
    let tracking_patterns: Vec<String> = TRACKING_PATHS.iter().map(|p| (*p).to_string()).collect();
    let tracking_commit = ensure_checkout(
        &dir.join("tracking"),
        TRACKING_URL,
        &tracking_rev,
        &tracking_patterns,
    )?;
    let snapshot = Snapshot {
        schema: 1,
        cases_url: CASES_URL.to_string(),
        cases_rev: cases_commit.clone(),
        tracking_url: TRACKING_URL.to_string(),
        tracking_rev: tracking_commit.clone(),
    };
    let snapshot_path = dir.join("snapshot.json");
    fs::write(
        &snapshot_path,
        serde_json::to_string_pretty(&snapshot).map_err(|e| e.to_string())? + "\n",
    )
    .map_err(|e| format!("cannot write {}: {e}", snapshot_path.display()))?;
    println!(
        "bool-corpus fetched: cases {} tracking {} in {}",
        short(&cases_commit),
        short(&tracking_commit),
        dir.display()
    );
    Ok(())
}

fn short(rev: &str) -> &str {
    &rev[..rev.len().min(12)]
}

fn ensure_checkout(
    dest: &Path,
    url: &str,
    rev: &str,
    sparse_patterns: &[String],
) -> Result<String, String> {
    if dest.join(".git").is_dir() {
        let origin = git(dest, &["remote", "get-url", "origin"])?;
        if !same_origin(&origin, url) {
            return Err(format!(
                "{} has origin {origin:?}, expected {url:?}; remove it and re-run",
                dest.display()
            ));
        }
        if git(dest, &["rev-parse", "HEAD"]).is_ok() {
            let status = git(dest, &["status", "--porcelain", "--untracked-files=all"])?;
            if !status.is_empty() {
                return Err(format!(
                    "{} has local changes; remove it and re-run",
                    dest.display()
                ));
            }
        }
    } else {
        if dest.exists() {
            return Err(format!(
                "{} exists and is not a git checkout; remove it and re-run",
                dest.display()
            ));
        }
        if let Some(parent) = dest.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        let output = Command::new("git")
            .args(["init", "--quiet"])
            .arg(dest)
            .output()
            .map_err(|e| format!("failed to run git init: {e}"))?;
        if !output.status.success() {
            return Err(format!(
                "git init failed: {}",
                String::from_utf8_lossy(&output.stderr).trim()
            ));
        }
        git(dest, &["remote", "add", "origin", url])?;
    }
    git(dest, &["config", "core.sparseCheckout", "true"])?;
    git(dest, &["config", "core.sparseCheckoutCone", "false"])?;
    let info_dir = dest.join(".git").join("info");
    fs::create_dir_all(&info_dir)
        .map_err(|e| format!("cannot create {}: {e}", info_dir.display()))?;
    fs::write(
        info_dir.join("sparse-checkout"),
        format!("{}\n", sparse_patterns.join("\n")),
    )
    .map_err(|e| format!("cannot write sparse-checkout: {e}"))?;
    git(
        dest,
        &[
            "fetch",
            "--quiet",
            "--depth",
            "1",
            "--filter=blob:none",
            "origin",
            rev,
        ],
    )?;
    let commit = git(dest, &["rev-parse", "FETCH_HEAD"])?;
    git(
        dest,
        &[
            "-c",
            "advice.detachedHead=false",
            "checkout",
            "--quiet",
            "--detach",
            "--force",
            "FETCH_HEAD",
        ],
    )?;
    let head = git(dest, &["rev-parse", "HEAD"])?;
    if head != commit {
        return Err(format!(
            "checkout mismatch in {}: HEAD is {head}, expected {commit}",
            dest.display()
        ));
    }
    Ok(commit)
}

fn git(dir: &Path, args: &[&str]) -> Result<String, String> {
    let output = Command::new("git")
        .arg("-C")
        .arg(dir)
        .args(args)
        .output()
        .map_err(|e| format!("failed to run git: {e}"))?;
    if output.status.success() {
        Ok(String::from_utf8_lossy(&output.stdout).trim().to_string())
    } else {
        Err(format!(
            "git {} in {} failed: {}",
            args.join(" "),
            dir.display(),
            String::from_utf8_lossy(&output.stderr).trim()
        ))
    }
}

fn same_origin(origin: &str, expected: &str) -> bool {
    let clean = |s: &str| {
        s.trim()
            .trim_end_matches('/')
            .trim_end_matches(".git")
            .to_ascii_lowercase()
    };
    clean(origin) == clean(expected)
}

// ---------------------------------------------------------------------------
// Corpus scan
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq, Eq)]
struct Outcome {
    outcome: String,
    detail: String,
    pin: String,
    raw: String,
}

#[derive(Clone, Debug)]
struct PinLine {
    outcome: String,
}

#[derive(Clone, Debug)]
struct Call {
    corpus: &'static str,
    key: String,
    area: String,
    case_id: String,
    rel_path: String,
    step: usize,
    op: String,
    tracked: bool,
    kind: String,
    inputs: Vec<String>,
    inputs_all_recorded: bool,
    analytic: bool,
    surface_kinds: BTreeSet<String>,
    truth_volume: Option<f64>,
    truth_tolerance: Option<String>,
    expected_outcome: Option<String>,
    from_test: Vec<String>,
    outcome: Option<Outcome>,
    pin_file: Option<PinLine>,
}

#[derive(Clone, Debug)]
struct CaseRow {
    corpus: &'static str,
    area: String,
    case_id: String,
    rel_path: String,
    boolean_calls: usize,
    analytic_calls: usize,
    truth_calls: usize,
}

#[derive(Clone, Debug)]
struct Corpus {
    cases_total: usize,
    cases: Vec<CaseRow>,
    calls: Vec<Call>,
}

#[derive(Serialize)]
struct CorpusSummary {
    cases_total: usize,
    cases_with_boolean: usize,
    calls: usize,
    tracked_calls: usize,
    untracked_calls: usize,
    by_area: BTreeMap<String, usize>,
    by_op: BTreeMap<String, usize>,
    by_kind: BTreeMap<String, usize>,
    inputs_all_recorded: usize,
    analytic_only: usize,
    nonanalytic: usize,
    unrecorded_inputs: usize,
    calls_with_truth: usize,
    analytic_with_truth: usize,
    tracked_analytic_with_truth: usize,
    surface_kinds: BTreeMap<String, usize>,
    outcomes: BTreeMap<String, usize>,
    outcome_categories: BTreeMap<String, usize>,
    pin_outcomes: BTreeMap<String, usize>,
    pin_table_outcomes: BTreeMap<String, usize>,
}

#[derive(Serialize, Default)]
struct Drift {
    rig_missing_in_outcomes: Vec<String>,
    rig_extra_in_outcomes: Vec<String>,
    rig_missing_in_pin_table: Vec<String>,
    rig_extra_in_pin_table: Vec<String>,
    pin_tests_missing_in_outcomes: Vec<String>,
    pin_tests_extra_in_outcomes: Vec<String>,
    pin_tests_missing_in_pin_table: Vec<String>,
    pin_tests_extra_in_pin_table: Vec<String>,
}

#[derive(Clone, Debug)]
struct BenchRow {
    id: String,
    url: String,
    sha256: String,
    settled: String,
    volume: Option<f64>,
    area: Option<f64>,
    licence: String,
}

#[derive(Serialize)]
struct BenchSummary {
    rows: usize,
    boolean_rows: usize,
    boolean_with_volume: usize,
    boolean_settled: usize,
    boolean_sha256_unique: usize,
}

struct Scanned {
    snapshot: Snapshot,
    rig: Corpus,
    pin_tests: Corpus,
    bench: Vec<BenchRow>,
    drift: Drift,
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
    let scanned = scan_snapshot(&dir)?;
    let rig_summary = summarize(&scanned.rig);
    let pin_tests_summary = summarize(&scanned.pin_tests);
    let bench_summary = summarize_bench(&scanned.bench);
    let report = ReportOut {
        schema: 1,
        snapshot: scanned.snapshot.clone(),
        rig: rig_summary,
        pin_tests: pin_tests_summary,
        bench: bench_summary,
        drift: scanned.drift,
    };
    fs::create_dir_all(&out_dir)
        .map_err(|e| format!("cannot create {}: {e}", out_dir.display()))?;
    let report_json = out_dir.join("summary.json");
    fs::write(
        &report_json,
        serde_json::to_string_pretty(&report).map_err(|e| e.to_string())? + "\n",
    )
    .map_err(|e| format!("cannot write {}: {e}", report_json.display()))?;
    write_cases_tsv(&out_dir.join("rig_cases.tsv"), &scanned.rig.cases)?;
    write_calls_tsv(&out_dir.join("rig_calls.tsv"), &scanned.rig.calls)?;
    write_calls_tsv(
        &out_dir.join("pin_tests_calls.tsv"),
        &scanned.pin_tests.calls,
    )?;
    write_bench_tsv(&out_dir.join("bench_boolean.tsv"), &scanned.bench)?;

    print_snapshot(&scanned.snapshot);
    print_corpus("rig", &report.rig, &report.drift, true);
    print_corpus("pin_tests", &report.pin_tests, &report.drift, false);
    println!(
        "bench boolean rows: {}/{} with_volume={} settled={}",
        report.bench.boolean_rows,
        report.bench.rows,
        report.bench.boolean_with_volume,
        report.bench.boolean_settled
    );
    println!("wrote {}", report_json.display());
    Ok(())
}

#[derive(Serialize)]
struct ReportOut {
    schema: u32,
    snapshot: Snapshot,
    rig: CorpusSummary,
    pin_tests: CorpusSummary,
    bench: BenchSummary,
    drift: Drift,
}

fn print_snapshot(snapshot: &Snapshot) {
    println!(
        "snapshot: cases {} tracking {}",
        short(&snapshot.cases_rev),
        short(&snapshot.tracking_rev)
    );
}

fn print_corpus(name: &str, summary: &CorpusSummary, drift: &Drift, is_rig: bool) {
    println!(
        "{name}: cases={} with_boolean={} calls={} tracked={} untracked={} analytic_only={} nonanalytic={} unrecorded_inputs={} with_truth={} analytic_truth={} tracked_analytic_truth={}",
        summary.cases_total,
        summary.cases_with_boolean,
        summary.calls,
        summary.tracked_calls,
        summary.untracked_calls,
        summary.analytic_only,
        summary.nonanalytic,
        summary.unrecorded_inputs,
        summary.calls_with_truth,
        summary.analytic_with_truth,
        summary.tracked_analytic_with_truth
    );
    if !summary.by_kind.is_empty() {
        println!("  kinds: {}", join_counts(&summary.by_kind));
    }
    if !summary.outcomes.is_empty() {
        println!("  outcomes: {}", join_counts(&summary.outcomes));
    }
    if !summary.pin_outcomes.is_empty() {
        println!("  pin outcomes: {}", join_counts(&summary.pin_outcomes));
    }
    if !summary.surface_kinds.is_empty() {
        println!("  surface kinds: {}", join_counts(&summary.surface_kinds));
    }
    let (miss_o, extra_o, miss_p, extra_p) = if is_rig {
        (
            &drift.rig_missing_in_outcomes,
            &drift.rig_extra_in_outcomes,
            &drift.rig_missing_in_pin_table,
            &drift.rig_extra_in_pin_table,
        )
    } else {
        (
            &drift.pin_tests_missing_in_outcomes,
            &drift.pin_tests_extra_in_outcomes,
            &drift.pin_tests_missing_in_pin_table,
            &drift.pin_tests_extra_in_pin_table,
        )
    };
    println!(
        "  drift: missing_in_outcomes={} extra_in_outcomes={} missing_in_pin_table={} extra_in_pin_table={}",
        miss_o.len(),
        extra_o.len(),
        miss_p.len(),
        extra_p.len()
    );
    for (label, list) in [
        ("missing_in_outcomes", miss_o),
        ("extra_in_outcomes", extra_o),
        ("missing_in_pin_table", miss_p),
        ("extra_in_pin_table", extra_p),
    ] {
        if let Some(first) = list.first() {
            println!("    {label}: {} (first: {first})", list.len());
        }
    }
}

fn join_counts(map: &BTreeMap<String, usize>) -> String {
    map.iter()
        .map(|(k, v)| format!("{k}={v}"))
        .collect::<Vec<_>>()
        .join(" ")
}

fn summarize(corpus: &Corpus) -> CorpusSummary {
    let mut by_area = BTreeMap::new();
    let mut by_op = BTreeMap::new();
    let mut by_kind = BTreeMap::new();
    let mut surface_kinds = BTreeMap::new();
    let mut outcomes = BTreeMap::new();
    let mut outcome_categories = BTreeMap::new();
    let mut pin_outcomes = BTreeMap::new();
    let mut pin_table_outcomes = BTreeMap::new();
    let mut inputs_all_recorded = 0;
    let mut analytic_only = 0;
    let mut nonanalytic = 0;
    let mut unrecorded_inputs = 0;
    let mut calls_with_truth = 0;
    let mut analytic_with_truth = 0;
    let mut tracked_analytic_with_truth = 0;
    let mut tracked_calls = 0;
    let mut untracked_calls = 0;
    for call in &corpus.calls {
        *by_area.entry(call.area.clone()).or_default() += 1;
        *by_op.entry(call.op.clone()).or_default() += 1;
        *by_kind.entry(call.kind.clone()).or_default() += 1;
        if call.tracked {
            tracked_calls += 1;
        } else {
            untracked_calls += 1;
        }
        if call.inputs_all_recorded {
            inputs_all_recorded += 1;
        } else {
            unrecorded_inputs += 1;
        }
        if call.analytic {
            analytic_only += 1;
        }
        if call
            .surface_kinds
            .iter()
            .any(|k| !ANALYTIC_SURFACES.contains(&k.as_str()))
        {
            nonanalytic += 1;
        }
        for kind in &call.surface_kinds {
            *surface_kinds.entry(kind.clone()).or_default() += 1;
        }
        if call.truth_volume.is_some() {
            calls_with_truth += 1;
            if call.analytic {
                analytic_with_truth += 1;
                if call.tracked {
                    tracked_analytic_with_truth += 1;
                }
            }
        }
        if let Some(outcome) = &call.outcome {
            let phrase = if outcome.detail.is_empty() {
                outcome.outcome.clone()
            } else {
                format!("{} {}", outcome.outcome, outcome.detail)
            };
            *outcomes.entry(phrase).or_default() += 1;
            *outcome_categories
                .entry(outcome.outcome.clone())
                .or_default() += 1;
            *pin_outcomes.entry(outcome.pin.clone()).or_default() += 1;
        }
        if let Some(pin) = &call.pin_file {
            *pin_table_outcomes.entry(pin.outcome.clone()).or_default() += 1;
        }
    }
    CorpusSummary {
        cases_total: corpus.cases_total,
        cases_with_boolean: corpus.cases.len(),
        calls: corpus.calls.len(),
        tracked_calls,
        untracked_calls,
        by_area,
        by_op,
        by_kind,
        inputs_all_recorded,
        analytic_only,
        nonanalytic,
        unrecorded_inputs,
        calls_with_truth,
        analytic_with_truth,
        tracked_analytic_with_truth,
        surface_kinds,
        outcomes,
        outcome_categories,
        pin_outcomes,
        pin_table_outcomes,
    }
}

fn summarize_bench(rows: &[BenchRow]) -> BenchSummary {
    let boolean: Vec<&BenchRow> = rows
        .iter()
        .filter(|r| r.id.starts_with("boolean/"))
        .collect();
    let sha: BTreeSet<&str> = boolean.iter().map(|r| r.sha256.as_str()).collect();
    BenchSummary {
        rows: rows.len(),
        boolean_rows: boolean.len(),
        boolean_with_volume: boolean.iter().filter(|r| r.volume.is_some()).count(),
        boolean_settled: boolean.iter().filter(|r| r.settled == "true").count(),
        boolean_sha256_unique: sha.len(),
    }
}

fn write_cases_tsv(path: &Path, cases: &[CaseRow]) -> Result<(), String> {
    let mut out = String::from(
        "corpus\tarea\tcase\tboolean_calls\tanalytic_calls\ttruth_calls\tsource_file\n",
    );
    for c in cases {
        let _ = writeln!(
            out,
            "{}\t{}\t{}\t{}\t{}\t{}\t{}",
            c.corpus,
            esc(&c.area),
            esc(&c.case_id),
            c.boolean_calls,
            c.analytic_calls,
            c.truth_calls,
            esc(&c.rel_path)
        );
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

fn write_bench_tsv(path: &Path, rows: &[BenchRow]) -> Result<(), String> {
    let mut out = String::from("id\tsha256\tvolume\tarea\tsettled\tlicence\turl\n");
    for row in rows.iter().filter(|r| r.id.starts_with("boolean/")) {
        let _ = writeln!(
            out,
            "{}\t{}\t{}\t{}\t{}\t{}\t{}",
            esc(&row.id),
            esc(&row.sha256),
            row.volume.map(|v| format!("{v:?}")).unwrap_or_default(),
            row.area.map(|v| format!("{v:?}")).unwrap_or_default(),
            esc(&row.settled),
            esc(&row.licence),
            esc(&row.url)
        );
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

fn write_calls_tsv(path: &Path, calls: &[Call]) -> Result<(), String> {
    let mut out = String::from(
        "corpus\tkey\tarea\tcase\tstep\top\ttracked\tkind\tinputs\tinputs_all_recorded\tanalytic\tsurface_kinds\ttruth_volume\ttruth_tolerance\tcase_expected_outcome\tscx_outcome\tscx_detail\tscx_pin\tpin_file_outcome\tsource_file\tfrom_test\n",
    );
    for c in calls {
        let (outcome, detail, pin) = match &c.outcome {
            Some(o) => (o.outcome.clone(), o.detail.clone(), o.pin.clone()),
            None => (String::new(), String::new(), String::new()),
        };
        let pin_file = c
            .pin_file
            .as_ref()
            .map(|p| p.outcome.clone())
            .unwrap_or_default();
        let _ = writeln!(
            out,
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
            c.corpus,
            esc(&c.key),
            esc(&c.area),
            esc(&c.case_id),
            c.step,
            esc(&c.op),
            c.tracked,
            esc(&c.kind),
            esc(&c.inputs.join(",")),
            c.inputs_all_recorded,
            c.analytic,
            esc(&c
                .surface_kinds
                .iter()
                .cloned()
                .collect::<Vec<_>>()
                .join(",")),
            c.truth_volume.map(|v| format!("{v:?}")).unwrap_or_default(),
            esc(c.truth_tolerance.as_deref().unwrap_or("")),
            esc(c.expected_outcome.as_deref().unwrap_or("")),
            esc(&outcome),
            esc(&detail),
            esc(&pin),
            esc(&pin_file),
            esc(&c.rel_path),
            esc(&c.from_test.join(";")),
        );
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

fn esc(s: &str) -> String {
    s.replace(['\t', '\n', '\r'], " ")
}

fn scan_snapshot(dir: &Path) -> Result<Scanned, String> {
    let snapshot_path = dir.join("snapshot.json");
    let text = fs::read_to_string(&snapshot_path).map_err(|e| {
        format!(
            "cannot read {}: {e}; run `cargo xtask bool-corpus fetch --dir {}` first",
            snapshot_path.display(),
            dir.display()
        )
    })?;
    let snapshot: Snapshot =
        serde_json::from_str(&text).map_err(|e| format!("bad {}: {e}", snapshot_path.display()))?;
    verify_head(&dir.join("cases"), &snapshot.cases_rev)?;
    verify_head(&dir.join("tracking"), &snapshot.tracking_rev)?;
    let mut cache = HashMap::new();
    let cases_root = dir.join("cases").join(CASES_SUBDIR);
    let pin_tests_root = dir.join("tracking").join(PIN_TESTS_SUBDIR);
    let mut rig = scan_dir("rig", &cases_root, &mut cache)?;
    let mut pin_tests = scan_dir("pin_tests", &pin_tests_root, &mut cache)?;
    let tracking = dir.join("tracking");
    let outcome_path = tracking.join("crates/scx-difftest/tests/diff/booleans_count.txt");
    let pin_path = tracking.join("crates/scx-difftest/tests/diff/booleans_pin.txt");
    let pt_outcome_path =
        tracking.join("crates/scx-difftest/tests/diff/booleans_pin_tests_count.txt");
    let pt_pin_path = tracking.join("crates/scx-difftest/tests/diff/booleans_pin_tests_pin.txt");
    let outcomes = parse_outcome_lines(&outcome_path)?;
    let pin_lines = parse_pin_lines(&pin_path)?;
    let pt_outcomes = parse_outcome_lines(&pt_outcome_path)?;
    let pt_pin_lines = parse_pin_lines(&pt_pin_path)?;
    let drift = Drift {
        rig_missing_in_outcomes: missing_keys(&rig, &outcomes),
        rig_extra_in_outcomes: extra_keys(&rig, &outcomes),
        rig_missing_in_pin_table: missing_keys(&rig, &pin_lines),
        rig_extra_in_pin_table: extra_keys(&rig, &pin_lines),
        pin_tests_missing_in_outcomes: missing_keys(&pin_tests, &pt_outcomes),
        pin_tests_extra_in_outcomes: extra_keys(&pin_tests, &pt_outcomes),
        pin_tests_missing_in_pin_table: missing_keys(&pin_tests, &pt_pin_lines),
        pin_tests_extra_in_pin_table: extra_keys(&pin_tests, &pt_pin_lines),
    };
    attach_outcomes(&mut rig.calls, &outcomes, &pin_lines);
    attach_outcomes(&mut pin_tests.calls, &pt_outcomes, &pt_pin_lines);
    let bench_path = tracking.join("corpus/brep-bench.tsv");
    let bench = if bench_path.is_file() {
        parse_bench_tsv(&bench_path)?
    } else {
        Vec::new()
    };
    Ok(Scanned {
        snapshot,
        rig,
        pin_tests,
        bench,
        drift,
    })
}

fn verify_head(dest: &Path, expected: &str) -> Result<(), String> {
    let head = git(dest, &["rev-parse", "HEAD"]).map_err(|e| {
        format!(
            "{} is not a fetched snapshot ({e}); run `cargo xtask bool-corpus fetch`",
            dest.display()
        )
    })?;
    if head != expected {
        return Err(format!(
            "snapshot mismatch in {}: HEAD is {head}, snapshot.json says {expected}; re-run `cargo xtask bool-corpus fetch`",
            dest.display()
        ));
    }
    Ok(())
}

fn attach_outcomes(
    calls: &mut [Call],
    outcomes: &BTreeMap<String, Outcome>,
    pin_lines: &BTreeMap<String, PinLine>,
) {
    for call in calls {
        call.outcome = outcomes.get(&call.key).cloned();
        call.pin_file = pin_lines.get(&call.key).cloned();
    }
}

fn missing_keys<T>(corpus: &Corpus, table: &BTreeMap<String, T>) -> Vec<String> {
    let mut keys: Vec<String> = corpus
        .calls
        .iter()
        .filter(|c| c.tracked && !table.contains_key(&c.key))
        .map(|c| c.key.clone())
        .collect();
    keys.sort();
    keys
}

fn extra_keys<T>(corpus: &Corpus, table: &BTreeMap<String, T>) -> Vec<String> {
    let have: BTreeSet<&str> = corpus
        .calls
        .iter()
        .filter(|c| c.tracked)
        .map(|c| c.key.as_str())
        .collect();
    let mut keys: Vec<String> = table
        .keys()
        .filter(|k| !have.contains(k.as_str()))
        .cloned()
        .collect();
    keys.sort();
    keys
}

fn parse_outcome_lines(path: &Path) -> Result<BTreeMap<String, Outcome>, String> {
    let text =
        fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    let mut table = BTreeMap::new();
    for (lineno, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let toks: Vec<&str> = line.split_whitespace().collect();
        if toks.len() < 2 {
            return Err(format!(
                "{}:{}: malformed outcome line",
                path.display(),
                lineno + 1
            ));
        }
        let key = toks[0].to_string();
        let mut outcome = String::new();
        let mut detail: Vec<&str> = Vec::new();
        let mut pin = String::new();
        for tok in &toks[1..] {
            if let Some(rest) = tok.strip_prefix("pin=") {
                pin = rest.to_string();
            } else if outcome.is_empty() {
                outcome = (*tok).to_string();
            } else {
                detail.push(tok);
            }
        }
        let detail = detail.join(" ");
        table.insert(
            key,
            Outcome {
                outcome,
                detail: if detail == "-" { String::new() } else { detail },
                pin,
                raw: line.to_string(),
            },
        );
    }
    Ok(table)
}

fn parse_pin_lines(path: &Path) -> Result<BTreeMap<String, PinLine>, String> {
    let text =
        fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    let mut table = BTreeMap::new();
    for (lineno, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let toks: Vec<&str> = line.split_whitespace().collect();
        if toks.len() < 3 {
            return Err(format!(
                "{}:{}: malformed pin line",
                path.display(),
                lineno + 1
            ));
        }
        let key = percent_decode(toks[0]);
        let outcome = percent_decode(toks[2]);
        table.insert(key, PinLine { outcome });
    }
    Ok(table)
}

fn percent_decode(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            let hi = (bytes[i + 1] as char).to_digit(16);
            let lo = (bytes[i + 2] as char).to_digit(16);
            if let (Some(hi), Some(lo)) = (hi, lo) {
                out.push((hi * 16 + lo) as u8);
                i += 3;
                continue;
            }
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn parse_bench_tsv(path: &Path) -> Result<Vec<BenchRow>, String> {
    let text =
        fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    let mut header: Option<Vec<&str>> = None;
    let mut rows = Vec::new();
    for line in text.lines() {
        if line.trim().is_empty() || line.starts_with('#') {
            continue;
        }
        let cols: Vec<&str> = line.split('\t').collect();
        let Some(h) = header.as_ref() else {
            header = Some(cols);
            continue;
        };
        let get = |name: &str| -> Option<&str> {
            h.iter()
                .position(|c| *c == name)
                .and_then(|i| cols.get(i).copied())
        };
        let Some(id) = get("id") else { continue };
        rows.push(BenchRow {
            id: id.to_string(),
            url: get("url").unwrap_or("").to_string(),
            sha256: get("sha256").unwrap_or("").to_string(),
            settled: get("settled").unwrap_or("").to_string(),
            volume: get("volume").and_then(|s| s.parse().ok()),
            area: get("area").and_then(|s| s.parse().ok()),
            licence: get("licence").unwrap_or("").to_string(),
        });
    }
    Ok(rows)
}

fn scan_dir(
    label: &'static str,
    root: &Path,
    cache: &mut HashMap<PathBuf, BTreeMap<String, BTreeSet<String>>>,
) -> Result<Corpus, String> {
    if !root.is_dir() {
        return Err(format!(
            "corpus directory {} is missing; run `cargo xtask bool-corpus fetch`",
            root.display()
        ));
    }
    let mut files = Vec::new();
    walk_json(root, &mut files)?;
    files.sort();
    let mut corpus = Corpus {
        cases_total: 0,
        cases: Vec::new(),
        calls: Vec::new(),
    };
    for path in files {
        let text = fs::read_to_string(&path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let Ok(case) = serde_json::from_str::<Value>(&text) else {
            continue;
        };
        let Some(steps) = case.get("calls").and_then(Value::as_array) else {
            continue;
        };
        let Some(area) = case.get("area").and_then(Value::as_str) else {
            continue;
        };
        let Some(case_id) = case.get("case").and_then(Value::as_str) else {
            continue;
        };
        corpus.cases_total += 1;
        let recs = match case.get("records").and_then(Value::as_str) {
            Some(name) if !name.is_empty() => load_record_kinds(&path.with_file_name(name), cache)?,
            _ => BTreeMap::new(),
        };
        let mut source: BTreeMap<String, BTreeSet<String>> = recs
            .keys()
            .map(|k| (k.clone(), BTreeSet::from([k.clone()])))
            .collect();
        let expected = case.get("expected").cloned().unwrap_or(Value::Null);
        let expected_volume = expected.get("volume_mm3").and_then(Value::as_f64);
        let expected_tolerance = expected.get("tolerance").map(tol_string);
        let expected_outcome = expected
            .get("outcome")
            .and_then(Value::as_str)
            .map(str::to_owned);
        let single_result = case.get("result").and_then(Value::as_array).and_then(|rs| {
            let made: Vec<&str> = rs
                .iter()
                .filter_map(|r| r.get("made").and_then(Value::as_str))
                .collect();
            if made.len() == 1 {
                Some(made[0].to_string())
            } else {
                None
            }
        });
        let from_test: Vec<String> = case
            .get("from_pin_test")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
            .map(str::to_owned)
            .collect();
        let rel_path = path
            .strip_prefix(root)
            .map(|p| p.to_string_lossy().replace('\\', "/"))
            .unwrap_or_default();
        let mut case_boolean = 0usize;
        let mut case_analytic = 0usize;
        let mut case_truth = 0usize;
        for (step_index, step) in steps.iter().enumerate() {
            let op = step.get("op").and_then(Value::as_str).unwrap_or("");
            let inputs: Vec<String> = str_array(step.get("inputs"));
            let outputs: Vec<String> = str_array(step.get("outputs"));
            if matches!(op, "boolean" | "union_all" | "boolean_tagged") {
                let tracked = op == "boolean" || op == "union_all";
                let ancestor_sources: BTreeSet<String> = inputs
                    .iter()
                    .filter_map(|i| source.get(i))
                    .flatten()
                    .cloned()
                    .collect();
                let inputs_all_recorded = !inputs.is_empty()
                    && inputs
                        .iter()
                        .all(|i| source.get(i).is_some_and(|s| !s.is_empty()));
                let mut kinds = BTreeSet::new();
                for body in &ancestor_sources {
                    if let Some(ks) = recs.get(body) {
                        kinds.extend(ks.iter().cloned());
                    }
                }
                let analytic = inputs_all_recorded
                    && kinds
                        .iter()
                        .all(|k| ANALYTIC_SURFACES.contains(&k.as_str()));
                let kind = match (op, step.pointer("/params/op").and_then(Value::as_str)) {
                    ("union_all", _) | (_, Some("union")) => "union",
                    (_, Some("subtract")) => "subtract",
                    (_, Some("intersect")) => "intersect",
                    _ => "invalid",
                };
                let truth = match &single_result {
                    Some(result) if outputs.iter().any(|o| o == result) => expected_volume,
                    _ => None,
                };
                let truth_tolerance = truth.map(|_| {
                    expected_tolerance
                        .clone()
                        .unwrap_or_else(|| "default:rel=1e-3".to_string())
                });
                let call = Call {
                    corpus: label,
                    key: format!("{area}/{case_id}#{step_index}"),
                    area: area.to_string(),
                    case_id: case_id.to_string(),
                    rel_path: rel_path.clone(),
                    step: step_index,
                    op: op.to_string(),
                    tracked,
                    kind: kind.to_string(),
                    inputs: inputs.clone(),
                    inputs_all_recorded,
                    analytic,
                    surface_kinds: kinds,
                    truth_volume: truth,
                    truth_tolerance,
                    expected_outcome: expected_outcome.clone(),
                    from_test: from_test.clone(),
                    outcome: None,
                    pin_file: None,
                };
                case_boolean += 1;
                if call.analytic {
                    case_analytic += 1;
                }
                if call.truth_volume.is_some() {
                    case_truth += 1;
                }
                corpus.calls.push(call);
                for out in &outputs {
                    if ancestor_sources.is_empty() {
                        source.remove(out);
                    } else {
                        source.insert(out.clone(), ancestor_sources.clone());
                    }
                }
            } else if op == "copy" || op == "tagged" {
                let ancestors: BTreeSet<String> = inputs
                    .iter()
                    .filter_map(|i| source.get(i))
                    .flatten()
                    .cloned()
                    .collect();
                for out in &outputs {
                    if ancestors.is_empty() {
                        source.remove(out);
                    } else {
                        source.insert(out.clone(), ancestors.clone());
                    }
                }
            } else {
                for out in &outputs {
                    source.remove(out);
                }
            }
        }
        if case_boolean > 0 {
            corpus.cases.push(CaseRow {
                corpus: label,
                area: area.to_string(),
                case_id: case_id.to_string(),
                rel_path,
                boolean_calls: case_boolean,
                analytic_calls: case_analytic,
                truth_calls: case_truth,
            });
        }
    }
    Ok(corpus)
}

fn str_array(value: Option<&Value>) -> Vec<String> {
    value
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_str)
        .map(str::to_owned)
        .collect()
}

fn tol_string(value: &Value) -> String {
    match value {
        Value::Number(n) => format!("raw:{n}"),
        Value::Object(map) => {
            if let Some(abs) = map.get("abs_mm") {
                format!("abs_mm:{abs}")
            } else if let Some(rel) = map.get("rel") {
                format!("rel:{rel}")
            } else {
                value.to_string()
            }
        }
        Value::Null => String::new(),
        other => other.to_string(),
    }
}

fn walk_json(dir: &Path, out: &mut Vec<PathBuf>) -> Result<(), String> {
    let rd = fs::read_dir(dir).map_err(|e| format!("cannot read {}: {e}", dir.display()))?;
    for entry in rd {
        let entry = entry.map_err(|e| e.to_string())?;
        let path = entry.path();
        if path.is_dir() {
            walk_json(&path, out)?;
        } else {
            let name = path
                .file_name()
                .and_then(|n| n.to_str())
                .unwrap_or_default();
            if name == "manifest.json" || !name.ends_with(".json") || name.ends_with(".bodies.json")
            {
                continue;
            }
            out.push(path);
        }
    }
    Ok(())
}

fn load_record_kinds(
    path: &Path,
    cache: &mut HashMap<PathBuf, BTreeMap<String, BTreeSet<String>>>,
) -> Result<BTreeMap<String, BTreeSet<String>>, String> {
    if let Some(hit) = cache.get(path) {
        return Ok(hit.clone());
    }
    let file = fs::File::open(path)
        .map_err(|e| format!("cannot open record file {}: {e}", path.display()))?;
    let mut text = String::new();
    let mut decoder = GzDecoder::new(file);
    decoder
        .read_to_string(&mut text)
        .map_err(|e| format!("cannot decode record file {}: {e}", path.display()))?;
    let value: Value = serde_json::from_str(&text)
        .map_err(|e| format!("bad record JSON {}: {e}", path.display()))?;
    let mut bodies = BTreeMap::new();
    if let Some(map) = value.as_object() {
        for (body_id, body) in map {
            let mut kinds = BTreeSet::new();
            if let Some(faces) = body.get("faces").and_then(Value::as_array) {
                for face in faces {
                    if let Some(kind) = face
                        .get("surface")
                        .and_then(|s| s.get("kind"))
                        .and_then(Value::as_str)
                    {
                        kinds.insert(kind.to_string());
                    }
                }
            }
            bodies.insert(body_id.clone(), kinds);
        }
    }
    cache.insert(path.to_path_buf(), bodies.clone());
    Ok(bodies)
}

// ---------------------------------------------------------------------------
// Snapshot diff
// ---------------------------------------------------------------------------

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
    let old = scan_snapshot(&old_dir)?;
    let new = scan_snapshot(&new_dir)?;
    let rig = diff_corpus(&old.rig, &new.rig);
    let pin_tests = diff_corpus(&old.pin_tests, &new.pin_tests);
    let bench = diff_bench(&old.bench, &new.bench);
    println!(
        "bool-corpus diff: cases {} -> {}, tracking {} -> {}",
        short(&old.snapshot.cases_rev),
        short(&new.snapshot.cases_rev),
        short(&old.snapshot.tracking_rev),
        short(&new.snapshot.tracking_rev)
    );
    print_corpus_diff("rig", &rig);
    print_corpus_diff("pin_tests", &pin_tests);
    println!(
        "bench boolean: rows {} -> {}, added={} removed={} changed={}",
        bench.old_rows,
        bench.new_rows,
        bench.added.len(),
        bench.removed.len(),
        bench.changed.len()
    );
    for line in &bench.added {
        println!("  + {line}");
    }
    for line in &bench.removed {
        println!("  - {line}");
    }
    for line in &bench.changed {
        println!("  ~ {line}");
    }
    if let Some(out) = out {
        let report = DiffOut {
            schema: 1,
            old_snapshot: old.snapshot,
            new_snapshot: new.snapshot,
            rig,
            pin_tests,
            bench,
        };
        if let Some(parent) = out.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        fs::write(
            &out,
            serde_json::to_string_pretty(&report).map_err(|e| e.to_string())? + "\n",
        )
        .map_err(|e| format!("cannot write {}: {e}", out.display()))?;
        println!("wrote {}", out.display());
    }
    Ok(())
}

#[derive(Serialize)]
struct DiffOut {
    schema: u32,
    old_snapshot: Snapshot,
    new_snapshot: Snapshot,
    rig: CorpusDiff,
    pin_tests: CorpusDiff,
    bench: BenchDiff,
}

#[derive(Serialize, Default)]
struct CorpusDiff {
    old_calls: usize,
    new_calls: usize,
    old_tracked: usize,
    new_tracked: usize,
    old_cases: usize,
    new_cases: usize,
    old_analytic: usize,
    new_analytic: usize,
    old_outcomes: BTreeMap<String, usize>,
    new_outcomes: BTreeMap<String, usize>,
    added_cases: Vec<String>,
    removed_cases: Vec<String>,
    added_calls: Vec<String>,
    removed_calls: Vec<String>,
    changed_calls: Vec<String>,
    outcome_changes: Vec<String>,
}

#[derive(Serialize, Default)]
struct BenchDiff {
    old_rows: usize,
    new_rows: usize,
    added: Vec<String>,
    removed: Vec<String>,
    changed: Vec<String>,
}

fn diff_corpus(old: &Corpus, new: &Corpus) -> CorpusDiff {
    let old_calls: BTreeMap<&str, &Call> = old.calls.iter().map(|c| (c.key.as_str(), c)).collect();
    let new_calls: BTreeMap<&str, &Call> = new.calls.iter().map(|c| (c.key.as_str(), c)).collect();
    let old_cases: BTreeSet<String> = old
        .cases
        .iter()
        .map(|c| format!("{}/{}", c.area, c.case_id))
        .collect();
    let new_cases: BTreeSet<String> = new
        .cases
        .iter()
        .map(|c| format!("{}/{}", c.area, c.case_id))
        .collect();
    let mut added_cases: Vec<String> = new_cases.difference(&old_cases).cloned().collect();
    let mut removed_cases: Vec<String> = old_cases.difference(&new_cases).cloned().collect();
    added_cases.sort();
    removed_cases.sort();
    let mut added_calls: Vec<String> = new_calls
        .keys()
        .filter(|k| !old_calls.contains_key(*k))
        .map(|k| (*k).to_string())
        .collect();
    let mut removed_calls: Vec<String> = old_calls
        .keys()
        .filter(|k| !new_calls.contains_key(*k))
        .map(|k| (*k).to_string())
        .collect();
    added_calls.sort();
    removed_calls.sort();
    let mut changed_calls = Vec::new();
    let mut outcome_changes = Vec::new();
    for (key, old_call) in &old_calls {
        let Some(new_call) = new_calls.get(key) else {
            continue;
        };
        let fields: [(&str, String, String); 9] = [
            ("op", old_call.op.clone(), new_call.op.clone()),
            ("kind", old_call.kind.clone(), new_call.kind.clone()),
            (
                "inputs",
                old_call.inputs.join(","),
                new_call.inputs.join(","),
            ),
            (
                "inputs_all_recorded",
                old_call.inputs_all_recorded.to_string(),
                new_call.inputs_all_recorded.to_string(),
            ),
            (
                "analytic",
                old_call.analytic.to_string(),
                new_call.analytic.to_string(),
            ),
            (
                "surface_kinds",
                old_call
                    .surface_kinds
                    .iter()
                    .cloned()
                    .collect::<Vec<_>>()
                    .join(","),
                new_call
                    .surface_kinds
                    .iter()
                    .cloned()
                    .collect::<Vec<_>>()
                    .join(","),
            ),
            (
                "truth_volume",
                old_call
                    .truth_volume
                    .map(|v| format!("{v:?}"))
                    .unwrap_or_default(),
                new_call
                    .truth_volume
                    .map(|v| format!("{v:?}"))
                    .unwrap_or_default(),
            ),
            (
                "truth_tolerance",
                old_call.truth_tolerance.clone().unwrap_or_default(),
                new_call.truth_tolerance.clone().unwrap_or_default(),
            ),
            (
                "expected_outcome",
                old_call.expected_outcome.clone().unwrap_or_default(),
                new_call.expected_outcome.clone().unwrap_or_default(),
            ),
        ];
        for (field, before, after) in fields {
            if before != after {
                changed_calls.push(format!("{key}: {field}: {before} -> {after}"));
            }
        }
        let old_outcome = old_call
            .outcome
            .as_ref()
            .map(|o| o.raw.clone())
            .unwrap_or_default();
        let new_outcome = new_call
            .outcome
            .as_ref()
            .map(|o| o.raw.clone())
            .unwrap_or_default();
        if old_outcome != new_outcome {
            outcome_changes.push(format!(
                "{key}: {} -> {}",
                if old_outcome.is_empty() {
                    "<none>"
                } else {
                    &old_outcome
                },
                if new_outcome.is_empty() {
                    "<none>"
                } else {
                    &new_outcome
                }
            ));
        }
    }
    let old_summary = summarize(old);
    let new_summary = summarize(new);
    CorpusDiff {
        old_calls: old.calls.len(),
        new_calls: new.calls.len(),
        old_tracked: old_summary.tracked_calls,
        new_tracked: new_summary.tracked_calls,
        old_cases: old.cases.len(),
        new_cases: new.cases.len(),
        old_analytic: old_summary.analytic_only,
        new_analytic: new_summary.analytic_only,
        old_outcomes: old_summary.outcomes,
        new_outcomes: new_summary.outcomes,
        added_cases,
        removed_cases,
        added_calls,
        removed_calls,
        changed_calls,
        outcome_changes,
    }
}

fn print_corpus_diff(name: &str, diff: &CorpusDiff) {
    println!(
        "{name}: calls {} -> {} (tracked {} -> {}), cases {} -> {}, analytic {} -> {}",
        diff.old_calls,
        diff.new_calls,
        diff.old_tracked,
        diff.new_tracked,
        diff.old_cases,
        diff.new_cases,
        diff.old_analytic,
        diff.new_analytic
    );
    println!(
        "  added_cases={} removed_cases={} added_calls={} removed_calls={} changed_calls={} outcome_changes={}",
        diff.added_cases.len(),
        diff.removed_cases.len(),
        diff.added_calls.len(),
        diff.removed_calls.len(),
        diff.changed_calls.len(),
        diff.outcome_changes.len()
    );
    for label in [
        "added_cases",
        "removed_cases",
        "added_calls",
        "removed_calls",
    ] {
        let list = match label {
            "added_cases" => &diff.added_cases,
            "removed_cases" => &diff.removed_cases,
            "added_calls" => &diff.added_calls,
            _ => &diff.removed_calls,
        };
        if !list.is_empty() {
            if list.len() <= 20 {
                for item in list {
                    println!("  {label}: {item}");
                }
            } else {
                println!("  {label}: {} items", list.len());
            }
        }
    }
    if !diff.changed_calls.is_empty() {
        if diff.changed_calls.len() <= 20 {
            for line in &diff.changed_calls {
                println!("  changed: {line}");
            }
        } else {
            println!("  changed: {} items", diff.changed_calls.len());
        }
    }
    if !diff.outcome_changes.is_empty() {
        if diff.outcome_changes.len() <= 20 {
            for line in &diff.outcome_changes {
                println!("  outcome: {line}");
            }
        } else {
            println!("  outcome: {} items", diff.outcome_changes.len());
        }
    }
    if diff.old_outcomes != diff.new_outcomes {
        println!("  outcomes old: {}", join_counts(&diff.old_outcomes));
        println!("  outcomes new: {}", join_counts(&diff.new_outcomes));
    }
}

fn diff_bench(old: &[BenchRow], new: &[BenchRow]) -> BenchDiff {
    let old_rows: BTreeMap<&str, &BenchRow> = old
        .iter()
        .filter(|r| r.id.starts_with("boolean/"))
        .map(|r| (r.id.as_str(), r))
        .collect();
    let new_rows: BTreeMap<&str, &BenchRow> = new
        .iter()
        .filter(|r| r.id.starts_with("boolean/"))
        .map(|r| (r.id.as_str(), r))
        .collect();
    let mut added: Vec<String> = new_rows
        .keys()
        .filter(|k| !old_rows.contains_key(*k))
        .map(|k| (*k).to_string())
        .collect();
    let mut removed: Vec<String> = old_rows
        .keys()
        .filter(|k| !new_rows.contains_key(*k))
        .map(|k| (*k).to_string())
        .collect();
    added.sort();
    removed.sort();
    let mut changed = Vec::new();
    for (id, old_row) in &old_rows {
        let Some(new_row) = new_rows.get(id) else {
            continue;
        };
        for (field, before, after) in [
            ("sha256", old_row.sha256.clone(), new_row.sha256.clone()),
            ("settled", old_row.settled.clone(), new_row.settled.clone()),
            (
                "volume",
                old_row.volume.map(|v| format!("{v:?}")).unwrap_or_default(),
                new_row.volume.map(|v| format!("{v:?}")).unwrap_or_default(),
            ),
            (
                "area",
                old_row.area.map(|v| format!("{v:?}")).unwrap_or_default(),
                new_row.area.map(|v| format!("{v:?}")).unwrap_or_default(),
            ),
            ("licence", old_row.licence.clone(), new_row.licence.clone()),
        ] {
            if before != after {
                changed.push(format!("{id}: {field}: {before} -> {after}"));
            }
        }
    }
    changed.sort();
    BenchDiff {
        old_rows: old_rows.len(),
        new_rows: new_rows.len(),
        added,
        removed,
        changed,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn percent_decode_handles_keys_and_spaces() {
        assert_eq!(
            percent_decode("booleans%2f1107-join%2330"),
            "booleans/1107-join#30"
        );
        assert_eq!(
            percent_decode("operand%20made%20by%20revolve"),
            "operand made by revolve"
        );
    }

    #[test]
    fn tolerance_format_is_stable() {
        let rel: Value = serde_json::json!({"rel": 1e-6});
        let abs: Value = serde_json::json!({"abs_mm": 1e-5});
        assert_eq!(tol_string(&rel), "rel:1e-6");
        assert_eq!(tol_string(&abs), "abs_mm:0.00001");
    }

    #[test]
    fn outcome_line_parser_accepts_both_orders() {
        let text = "\
booleans/a#0 built truth+pin pin=built
pin_tests/pt-a#0 built pin=built -
pin_tests/pt-b#0 refused pin=built shorter_than_resolution
";
        let dir =
            std::env::temp_dir().join(format!("ocad-bool-corpus-test-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join("counts.txt");
        fs::write(&path, text).unwrap();
        let table = parse_outcome_lines(&path).unwrap();
        assert_eq!(table["booleans/a#0"].outcome, "built");
        assert_eq!(table["booleans/a#0"].detail, "truth+pin");
        assert_eq!(table["booleans/a#0"].pin, "built");
        assert_eq!(table["pin_tests/pt-a#0"].detail, "");
        assert_eq!(table["pin_tests/pt-b#0"].pin, "built");
        assert_eq!(table["pin_tests/pt-b#0"].detail, "shorter_than_resolution");
        let _ = fs::remove_dir_all(dir);
    }
}
