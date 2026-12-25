//! Shared reference corpus suite machinery: case enumeration, log
//! classification, correction override manifests and report aggregation.
//!
//! The corpus tests in `tests/corpus_case.rs` and the `draw-corpus` tool
//! both build on this module so a case is classified identically whether it
//! runs under `cargo test` or the batched runner. Original reference scripts
//! stay untouched; an override manifest only adds expectations and an
//! optional epilogue to the runner's existing wrapper.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use regex::Regex;
use serde::{Deserialize, Serialize};

use crate::corpus::{SkipKind, run_corpus_case_epilogued, run_corpus_cases_epilogued, skip_kind};
use crate::runner::RunReport;

/// One case address (`<group>/<grid>/<case>`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CaseId {
    pub group: String,
    pub grid: String,
    pub case: String,
}

impl CaseId {
    /// Parses a full `group/grid/case` identifier.
    pub fn parse(text: &str) -> Result<Self, String> {
        let parts: Vec<&str> = text.split('/').collect();
        if parts.len() != 3 || parts.iter().any(|part| part.is_empty()) {
            return Err(format!(
                "case id must have the form group/grid/case, got {text:?}"
            ));
        }
        Ok(Self {
            group: parts[0].to_string(),
            grid: parts[1].to_string(),
            case: parts[2].to_string(),
        })
    }

    /// The stable `group/grid/case` spelling.
    pub fn label(&self) -> String {
        format!("{}/{}/{}", self.group, self.grid, self.case)
    }
}

/// A group/grid/case-prefix selection.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CaseFilter {
    pub group: String,
    pub grid: Option<String>,
    pub case_prefix: Option<String>,
}

impl CaseFilter {
    /// Parses `<group>`, `<group>/<grid>` or `<group>/<grid>/<case-prefix>`.
    pub fn parse(text: &str) -> Result<Self, String> {
        let parts: Vec<&str> = text.split('/').collect();
        if parts.is_empty() || parts.len() > 3 || parts.iter().any(|part| part.is_empty()) {
            return Err(format!(
                "filter must be <group>, <group>/<grid> or <group>/<grid>/<case-prefix>, got {text:?}"
            ));
        }
        Ok(Self {
            group: parts[0].to_string(),
            grid: parts.get(1).map(|part| (*part).to_string()),
            case_prefix: parts.get(2).map(|part| (*part).to_string()),
        })
    }

    /// Whether `grid` is selected.
    pub fn matches_grid(&self, grid: &str) -> bool {
        self.grid.as_deref().is_none_or(|selected| selected == grid)
    }

    /// Whether `case` is selected within `grid`.
    pub fn matches_case(&self, grid: &str, case: &str) -> bool {
        self.matches_grid(grid)
            && self
                .case_prefix
                .as_deref()
                .is_none_or(|prefix| case.contains(prefix))
    }
}

/// Lists the groups under a reference tests root, sorted.
pub fn list_groups(root: &Path) -> Vec<String> {
    let Ok(entries) = std::fs::read_dir(root) else {
        return Vec::new();
    };
    let mut groups: Vec<String> = entries
        .flatten()
        .filter(|entry| entry.path().is_dir())
        .map(|entry| entry.file_name().to_string_lossy().into_owned())
        .collect();
    groups.sort();
    groups
}

/// Lists the grids under `group`, sorted.
pub fn list_grids(root: &Path, group: &str) -> Vec<String> {
    let Ok(entries) = std::fs::read_dir(root.join(group)) else {
        return Vec::new();
    };
    let mut grids: Vec<String> = entries
        .flatten()
        .filter(|entry| entry.path().is_dir())
        .map(|entry| entry.file_name().to_string_lossy().into_owned())
        .collect();
    grids.sort();
    grids
}

/// Enumerates the cases under `group/grid`, skipping the `begin`/`end`
/// scaffolding and non-case files. A grid with a `cases.list` redirects its
/// case directory to the first non-empty line.
pub fn list_cases(root: &Path, group: &str, grid: &str) -> Vec<String> {
    let dir = root.join(group).join(grid);
    let mut base = dir.clone();
    let mut prefix = String::new();
    if let Ok(text) = std::fs::read_to_string(dir.join("cases.list")) {
        if let Some(line) = text.lines().map(str::trim).find(|line| !line.is_empty()) {
            base = dir.join(line);
            prefix = format!("{line}/");
        }
    }
    let Ok(entries) = std::fs::read_dir(&base) else {
        return Vec::new();
    };
    let mut cases: Vec<String> = entries
        .flatten()
        .filter(|entry| entry.path().is_file())
        .map(|entry| entry.file_name().to_string_lossy().into_owned())
        .filter(|name| {
            name != "parse.rules"
                && name != "grids.list"
                && name != "begin"
                && name != "end"
                && name != "cases.list"
        })
        .map(|name| format!("{prefix}{name}"))
        .collect();
    cases.sort();
    cases
}

/// One `STATUS /regexp/ comment` line of a `parse.rules` file.
#[derive(Clone, Debug)]
struct Rule {
    status: String,
    regexp: Regex,
}

/// The ordered `parse.rules` layers of one grid: grid file, group file,
/// common file. The first matching rule in this order decides the status.
#[derive(Clone, Debug, Default)]
pub struct RuleSet {
    rules: Vec<Rule>,
}

impl RuleSet {
    /// Loads the three rule layers for `group/grid`.
    pub fn load(root: &Path, group: &str, grid: &str) -> Self {
        let mut rules = Vec::new();
        for path in [
            root.join(group).join(grid).join("parse.rules"),
            root.join(group).join("parse.rules"),
            root.join("parse.rules"),
        ] {
            let Ok(text) = std::fs::read_to_string(&path) else {
                continue;
            };
            for line in text.lines() {
                if line.trim_start().starts_with('#') || line.trim().is_empty() {
                    continue;
                }
                let mut parts = line.splitn(3, '/');
                let Some(status) = parts.next() else {
                    continue;
                };
                let Some(pattern) = parts.next() else {
                    continue;
                };
                let Ok(regexp) = Regex::new(pattern) else {
                    continue;
                };
                rules.push(Rule {
                    status: status.trim().to_string(),
                    regexp,
                });
            }
        }
        Self { rules }
    }

    fn find(&self, line: &str) -> Option<&Rule> {
        self.rules.iter().find(|rule| rule.regexp.is_match(line))
    }
}

/// Verdict produced by the reference log checker rules.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Verdict {
    Ok,
    Skipped,
    Failed,
}

impl Verdict {
    /// Stable report label.
    pub fn label(self) -> &'static str {
        match self {
            Self::Ok => "ok",
            Self::Skipped => "skipped",
            Self::Failed => "failed",
        }
    }
}

/// The untranslated command that stopped a case.
pub fn blocking_command(report: &RunReport) -> Option<String> {
    report
        .stdout
        .lines()
        .chain(report.stderr.lines())
        .find_map(|line| {
            line.split_once("invalid command name \"")
                .and_then(|(_, rest)| rest.split('"').next().map(str::to_string))
        })
}

/// Mirrors the reference log checker: TODO / REQUIRED markers, then the
/// per-grid bad-word rules, then completion and required-pattern checks.
/// Statuses other than FAILED/SKIPPED (OK, known problems, improvement)
/// count as acceptance.
pub fn classify(report: &RunReport, rules: &RuleSet) -> Verdict {
    if skip_kind(report).is_some() {
        return Verdict::Skipped;
    }

    let log: Vec<&str> = report.stdout.lines().chain(report.stderr.lines()).collect();

    let todo_re = Regex::new(r"(?i)^\s*TODO\s+([^:]*):(.*)$").ok();
    let required_re = Regex::new(r"(?i)^\s*REQUIRED\s+([^:]*):\s*(.*)$").ok();
    let current_platform = if cfg!(target_os = "windows") {
        "Windows"
    } else if cfg!(target_os = "macos") {
        "MacOS"
    } else {
        "Linux"
    };
    let platform_re = Regex::new(&format!(r"(?i)\b(?:all|{})\b", current_platform)).ok();
    let applies = |platforms: &str| {
        platform_re
            .as_ref()
            .is_some_and(|re| re.is_match(platforms))
    };
    let mut todos: Vec<Regex> = Vec::new();
    let mut todos_unstable: Vec<bool> = Vec::new();
    let mut todo_incomplete: Option<usize> = None;
    let mut requs: Vec<Regex> = Vec::new();
    let mut marker_lines: Vec<bool> = vec![false; log.len()];
    for (index, line) in log.iter().enumerate() {
        if let Some(captures) = todo_re.as_ref().and_then(|re| re.captures(line)) {
            let platforms = captures.get(1).map(|m| m.as_str()).unwrap_or("");
            marker_lines[index] = true;
            if !applies(platforms) {
                continue;
            }
            let pattern = captures
                .get(2)
                .map(|m| m.as_str())
                .unwrap_or("")
                .trim()
                .to_string();
            if let Ok(regexp) = Regex::new(&pattern) {
                todos_unstable.push(platforms.contains('?'));
                if pattern == "TEST INCOMPLETE" {
                    todo_incomplete = Some(todos.len());
                }
                todos.push(regexp);
            }
        } else if let Some(captures) = required_re.as_ref().and_then(|re| re.captures(line)) {
            let platforms = captures.get(1).map(|m| m.as_str()).unwrap_or("");
            marker_lines[index] = true;
            if !applies(platforms) {
                continue;
            }
            let pattern = captures.get(2).map(|m| m.as_str()).unwrap_or("").trim();
            if let Ok(regexp) = Regex::new(pattern) {
                requs.push(regexp);
            }
        }
    }

    let mut status = String::new();
    let mut todo_hits: Vec<usize> = vec![0; todos.len()];
    let mut requ_hits: Vec<usize> = vec![0; requs.len()];
    for (index, line) in log.iter().enumerate() {
        if marker_lines[index] {
            continue;
        }
        if requs.iter().enumerate().any(|(k, re)| {
            if re.is_match(line) {
                requ_hits[k] += 1;
                true
            } else {
                false
            }
        }) {
            continue;
        }
        if let Some(rule) = rules.find(line) {
            let known = todos.iter().enumerate().any(|(k, re)| {
                if re.is_match(line) {
                    todo_hits[k] += 1;
                    true
                } else {
                    false
                }
            });
            if !known && status.is_empty() {
                status = rule.status.clone();
            }
        }
    }

    if status.is_empty() && !log.iter().any(|line| line.contains("TEST COMPLETED")) {
        if let Some(k) = todo_incomplete {
            todo_hits[k] += 1;
        } else {
            status = "FAILED (no final message is found)".to_string();
        }
    }
    if status.is_empty() {
        for (k, _) in requs.iter().enumerate() {
            if requ_hits[k] == 0 {
                status = format!("FAILED (REQUIRED statement no. {} is not found)", k + 1);
                break;
            }
        }
    }
    if status.is_empty() {
        for (k, unstable) in todos_unstable.iter().enumerate() {
            if !unstable && todo_hits[k] == 0 {
                status = format!(
                    "IMPROVEMENT (expected problem TODO no. {} is not detected)",
                    k + 1
                );
                break;
            }
        }
    }
    if status.is_empty() && todo_hits.iter().any(|&n| n > 0) {
        status = "BAD (known problem)".to_string();
    }

    if status.starts_with("FAILED") || report.code != 0 {
        Verdict::Failed
    } else if status.starts_with("SKIPPED") {
        Verdict::Skipped
    } else {
        Verdict::Ok
    }
}

/// Which expectations a run uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Profile {
    Official,
    Corrected,
}

impl Profile {
    /// Parses `official` or `corrected`.
    pub fn parse(text: &str) -> Result<Self, String> {
        match text {
            "official" => Ok(Self::Official),
            "corrected" => Ok(Self::Corrected),
            other => Err(format!(
                "profile must be official or corrected, got {other:?}"
            )),
        }
    }

    /// Stable report label.
    pub fn label(self) -> &'static str {
        match self {
            Self::Official => "official",
            Self::Corrected => "corrected",
        }
    }
}

/// How an override changes the verdict of a reference case.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum OverrideMode {
    /// The stock expectation encoded in the original script is a known
    /// stock-bug expectation; checks (when present) supply the independent
    /// acceptance oracle.
    StockDivergence,
    /// A reference expectation differs from the corrected behavior and an
    /// epilogue check is required to accept the corrected result.
    CorrectedExpectation,
}

/// One numeric check parsed from an `OCAD_CHECK <name> <value>` line.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct OverrideCheck {
    pub name: String,
    pub expected: f64,
    #[serde(default)]
    pub tolerance: f64,
}

/// One case override entry.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CaseOverride {
    pub case: String,
    pub mode: OverrideMode,
    #[serde(default)]
    pub reference: String,
    #[serde(default)]
    pub note: String,
    #[serde(default)]
    pub epilogue: Option<String>,
    #[serde(default)]
    pub checks: Vec<OverrideCheck>,
}

/// A correction override manifest.
#[derive(Clone, Debug, Deserialize)]
pub struct SuiteManifest {
    #[serde(default = "default_manifest_schema")]
    pub schema: u32,
    #[serde(default)]
    pub description: String,
    #[serde(default)]
    pub overrides: Vec<CaseOverride>,
}

fn default_manifest_schema() -> u32 {
    1
}

/// A loaded manifest together with its file path (for resolving epilogues).
#[derive(Clone, Debug)]
pub struct OverrideSet {
    pub path: PathBuf,
    pub manifest: SuiteManifest,
}

impl OverrideSet {
    /// Loads and validates a JSON manifest.
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path)
            .map_err(|error| format!("cannot read {}: {error}", path.display()))?;
        let manifest: SuiteManifest = serde_json::from_str(&text)
            .map_err(|error| format!("cannot parse {}: {error}", path.display()))?;
        if manifest.schema != 1 {
            return Err(format!(
                "unsupported override manifest schema {} in {}",
                manifest.schema,
                path.display()
            ));
        }
        let mut seen = std::collections::BTreeSet::new();
        for entry in &manifest.overrides {
            let id = CaseId::parse(&entry.case)?;
            if !seen.insert(id.label()) {
                return Err(format!("duplicate override for {}", entry.case));
            }
            if entry.mode == OverrideMode::CorrectedExpectation && entry.checks.is_empty() {
                return Err(format!(
                    "corrected-expectation override for {} needs at least one check",
                    entry.case
                ));
            }
            for check in &entry.checks {
                if check.name.is_empty()
                    || !check.expected.is_finite()
                    || !check.tolerance.is_finite()
                    || check.tolerance < 0.0
                {
                    return Err(format!(
                        "invalid check {:?} in override {}",
                        check.name, entry.case
                    ));
                }
            }
            if let Some(relative) = &entry.epilogue {
                let epilogue = path
                    .parent()
                    .unwrap_or_else(|| Path::new("."))
                    .join(relative);
                if !epilogue.is_file() {
                    return Err(format!(
                        "epilogue {} for {} does not exist",
                        epilogue.display(),
                        entry.case
                    ));
                }
            }
        }
        Ok(Self {
            path: path.to_path_buf(),
            manifest,
        })
    }

    /// Finds an override for the given `group/grid/case` id.
    pub fn lookup(&self, case_id: &str) -> Option<&CaseOverride> {
        self.manifest
            .overrides
            .iter()
            .find(|entry| entry.case == case_id)
    }

    /// Reads the epilogue source selected by an override, if any.
    pub fn epilogue(&self, entry: &CaseOverride) -> Result<String, String> {
        let Some(relative) = &entry.epilogue else {
            return Ok(String::new());
        };
        let path = self
            .path
            .parent()
            .unwrap_or_else(|| Path::new("."))
            .join(relative);
        let text = std::fs::read_to_string(&path)
            .map_err(|error| format!("cannot read epilogue {}: {error}", path.display()))?;
        if text.ends_with('\n') {
            Ok(text)
        } else {
            Ok(format!("{text}\n"))
        }
    }
}

/// The checked-in default correction manifest.
pub fn default_manifest_path() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("mitcad_overrides.json")
}

/// Parses one numeric check result reported by an epilogue.
#[derive(Clone, Debug, PartialEq)]
pub struct ReportedCheck {
    pub name: String,
    pub value: f64,
}

/// Extracts `OCAD_CHECK <name> <value>` lines from a run report.
pub fn reported_checks(report: &RunReport) -> Vec<ReportedCheck> {
    let mut out = Vec::new();
    for line in report.stdout.lines().chain(report.stderr.lines()) {
        let rest = line.trim_start();
        let Some(rest) = rest.strip_prefix("OCAD_CHECK ") else {
            continue;
        };
        let mut parts = rest.split_whitespace();
        let Some(name) = parts.next() else {
            continue;
        };
        let Some(value) = parts.next() else {
            continue;
        };
        if let Ok(value) = value.parse::<f64>() {
            if value.is_finite() {
                out.push(ReportedCheck {
                    name: name.to_string(),
                    value,
                });
            }
        }
    }
    out
}

/// Result of one declared override check.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CheckResult {
    pub name: String,
    pub expected: f64,
    pub tolerance: f64,
    pub observed: Option<f64>,
    pub passed: bool,
}

/// Evaluates the manifest checks against the epilogue markers in `report`.
pub fn evaluate_checks(report: &RunReport, checks: &[OverrideCheck]) -> Vec<CheckResult> {
    let reported = reported_checks(report);
    checks
        .iter()
        .map(|check| {
            let observed = reported
                .iter()
                .rev()
                .find(|item| item.name == check.name)
                .map(|item| item.value);
            let passed =
                observed.is_some_and(|value| (value - check.expected).abs() <= check.tolerance);
            CheckResult {
                name: check.name.clone(),
                expected: check.expected,
                tolerance: check.tolerance,
                observed,
                passed,
            }
        })
        .collect()
}

/// Suite verdict class, including correction-overlay outcomes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum CaseOutcome {
    Ok,
    Failed,
    Skipped,
    CorrectedPass,
    StockDivergence,
}

impl CaseOutcome {
    /// Stable report label.
    pub fn label(self) -> &'static str {
        match self {
            Self::Ok => "ok",
            Self::Failed => "failed",
            Self::Skipped => "skipped",
            Self::CorrectedPass => "corrected-pass",
            Self::StockDivergence => "stock-divergence",
        }
    }
}

/// One case result stored in a suite report.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CaseRecord {
    pub group: String,
    pub grid: String,
    pub case: String,
    pub case_id: String,
    pub raw: Verdict,
    pub outcome: CaseOutcome,
    pub skip_kind: Option<String>,
    pub blocking_command: Option<String>,
    pub override_mode: Option<OverrideMode>,
    pub reference: Option<String>,
    pub checks: Vec<CheckResult>,
    pub detail: Option<String>,
}

fn outcome_excerpt(report: &RunReport) -> String {
    let lines: Vec<&str> = report
        .stdout
        .lines()
        .chain(report.stderr.lines())
        .filter(|line| !line.trim().is_empty())
        .collect();
    let start = lines.len().saturating_sub(12);
    let mut text = lines[start..].join("\n");
    if text.len() > 1600 {
        text = text[text.len() - 1600..].to_string();
    }
    text
}

fn resolve_outcome(
    raw: Verdict,
    skip: Option<SkipKind>,
    entry: Option<&CaseOverride>,
    checks: &[CheckResult],
) -> CaseOutcome {
    if skip.is_some() || raw == Verdict::Skipped {
        return CaseOutcome::Skipped;
    }
    let Some(entry) = entry else {
        return match raw {
            Verdict::Ok => CaseOutcome::Ok,
            Verdict::Skipped => CaseOutcome::Skipped,
            Verdict::Failed => CaseOutcome::Failed,
        };
    };
    if !checks.is_empty() {
        return if checks.iter().all(|check| check.passed) {
            CaseOutcome::CorrectedPass
        } else {
            CaseOutcome::Failed
        };
    }
    match entry.mode {
        OverrideMode::StockDivergence => {
            if raw == Verdict::Ok {
                CaseOutcome::Ok
            } else {
                CaseOutcome::StockDivergence
            }
        }
        OverrideMode::CorrectedExpectation => {
            if raw == Verdict::Ok {
                CaseOutcome::Ok
            } else {
                CaseOutcome::Failed
            }
        }
    }
}

/// Runs one reference corpus case unchanged, applying an override epilogue
/// and classifies it for the selected profile.
pub fn run_suite_case(
    root: &Path,
    group: &str,
    grid: &str,
    case: &str,
    rules: &RuleSet,
    profile: Profile,
    overrides: Option<&OverrideSet>,
) -> Result<CaseRecord, String> {
    let case_id = CaseId {
        group: group.to_string(),
        grid: grid.to_string(),
        case: case.to_string(),
    }
    .label();
    let entry = if profile == Profile::Corrected {
        overrides.and_then(|set| set.lookup(&case_id))
    } else {
        None
    };
    let epilogue = match (entry, overrides) {
        (Some(entry), Some(set)) => set.epilogue(entry)?,
        _ => String::new(),
    };
    let (wrapper, report) = run_corpus_case_epilogued(root, group, grid, case, &epilogue);
    let _ = std::fs::remove_file(&wrapper);
    Ok(build_case_record(
        group, grid, case, case_id, entry, &report, rules,
    ))
}

/// Runs a batch of cases of one grid through the shared interpreter path,
/// preserving per-case classification and ordering.
pub fn run_suite_cases(
    root: &Path,
    group: &str,
    grid: &str,
    cases: &[String],
    rules: &RuleSet,
    profile: Profile,
    overrides: Option<&OverrideSet>,
) -> Vec<Result<CaseRecord, String>> {
    struct Prepared<'a> {
        index: usize,
        case: String,
        case_id: String,
        entry: Option<&'a CaseOverride>,
        epilogue: String,
    }
    let mut prepared = Vec::with_capacity(cases.len());
    let mut results: Vec<Option<Result<CaseRecord, String>>> =
        (0..cases.len()).map(|_| None).collect();
    for (index, case) in cases.iter().enumerate() {
        let case_id = CaseId {
            group: group.to_string(),
            grid: grid.to_string(),
            case: case.clone(),
        }
        .label();
        let entry = if profile == Profile::Corrected {
            overrides.and_then(|set| set.lookup(&case_id))
        } else {
            None
        };
        let epilogue = match (entry, overrides) {
            (Some(entry), Some(set)) => match set.epilogue(entry) {
                Ok(epilogue) => epilogue,
                Err(error) => {
                    results[index] = Some(Err(error));
                    continue;
                }
            },
            _ => String::new(),
        };
        prepared.push(Prepared {
            index,
            case: case.clone(),
            case_id,
            entry,
            epilogue,
        });
    }
    let names: Vec<String> = prepared.iter().map(|item| item.case.clone()).collect();
    let epilogues: Vec<String> = prepared.iter().map(|item| item.epilogue.clone()).collect();
    let reports = run_corpus_cases_epilogued(root, group, grid, &names, &epilogues);
    for (item, report) in prepared.into_iter().zip(reports) {
        let record = build_case_record(
            group,
            grid,
            &item.case,
            item.case_id,
            item.entry,
            &report,
            rules,
        );
        results[item.index] = Some(Ok(record));
    }
    results
        .into_iter()
        .map(|result| result.expect("every case has a result"))
        .collect()
}

fn build_case_record(
    group: &str,
    grid: &str,
    case: &str,
    case_id: String,
    entry: Option<&CaseOverride>,
    report: &RunReport,
    rules: &RuleSet,
) -> CaseRecord {
    let raw = classify(report, rules);
    let skip = skip_kind(report);
    let blocking = if skip == Some(SkipKind::Command) {
        blocking_command(report)
    } else {
        None
    };
    let checks = match entry {
        Some(entry) if skip.is_none() && !entry.checks.is_empty() => {
            evaluate_checks(report, &entry.checks)
        }
        _ => Vec::new(),
    };
    let outcome = resolve_outcome(raw, skip, entry, &checks);
    let detail = if outcome == CaseOutcome::Failed {
        Some(outcome_excerpt(report))
    } else {
        None
    };
    CaseRecord {
        group: group.to_string(),
        grid: grid.to_string(),
        case: case.to_string(),
        case_id,
        raw,
        outcome,
        skip_kind: skip.map(|kind| kind.label().to_string()),
        blocking_command: blocking,
        override_mode: entry.map(|entry| entry.mode),
        reference: entry
            .and_then(|entry| (!entry.reference.is_empty()).then(|| entry.reference.clone())),
        checks,
        detail,
    }
}

/// Aggregate counts of one suite report.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct SuiteSummary {
    pub total: usize,
    pub ok: usize,
    pub failed: usize,
    pub skipped: usize,
    pub skip_command: usize,
    pub skip_data: usize,
    pub skip_viewer: usize,
    pub corrected_pass: usize,
    pub stock_divergence: usize,
    pub blocking_commands: BTreeMap<String, usize>,
}

impl SuiteSummary {
    /// Summarises a case list deterministically.
    pub fn from_cases(cases: &[CaseRecord]) -> Self {
        let mut summary = Self {
            total: cases.len(),
            ..Self::default()
        };
        for case in cases {
            match case.outcome {
                CaseOutcome::Ok => summary.ok += 1,
                CaseOutcome::Failed => summary.failed += 1,
                CaseOutcome::CorrectedPass => summary.corrected_pass += 1,
                CaseOutcome::StockDivergence => summary.stock_divergence += 1,
                CaseOutcome::Skipped => {
                    summary.skipped += 1;
                    match case.skip_kind.as_deref() {
                        Some("command") => {
                            summary.skip_command += 1;
                            if let Some(command) = &case.blocking_command {
                                *summary
                                    .blocking_commands
                                    .entry(command.clone())
                                    .or_default() += 1;
                            }
                        }
                        Some("data") => summary.skip_data += 1,
                        Some("viewer") => summary.skip_viewer += 1,
                        _ => {}
                    }
                }
            }
        }
        summary
    }
}

/// A complete draw-corpus run report.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SuiteReport {
    pub profile: Profile,
    pub filter: Option<String>,
    pub cases: Vec<CaseRecord>,
    pub summary: SuiteSummary,
}

impl SuiteReport {
    /// Builds a report with its summary.
    pub fn new(profile: Profile, filter: Option<String>, cases: Vec<CaseRecord>) -> Self {
        let summary = SuiteSummary::from_cases(&cases);
        Self {
            profile,
            filter,
            cases,
            summary,
        }
    }

    /// Reads a JSON report.
    pub fn read_json(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path)
            .map_err(|error| format!("cannot read {}: {error}", path.display()))?;
        serde_json::from_str(&text)
            .map_err(|error| format!("cannot parse {}: {error}", path.display()))
    }

    /// Writes a pretty JSON report, creating its parent directory.
    pub fn write_json(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent)
                    .map_err(|error| format!("cannot create {}: {error}", parent.display()))?;
            }
        }
        let text = serde_json::to_string_pretty(self)
            .map_err(|error| format!("cannot encode report: {error}"))?;
        std::fs::write(path, format!("{text}\n"))
            .map_err(|error| format!("cannot write {}: {error}", path.display()))
    }

    /// One-line human summary.
    pub fn summary_line(&self) -> String {
        let filter = self.filter.as_deref().unwrap_or("*");
        format!(
            "DRAW-CORPUS profile={} filter={} total={} ok={} failed={} skipped={} (command={} data={} viewer={}) corrected_pass={} stock_divergence={}",
            self.profile.label(),
            filter,
            self.summary.total,
            self.summary.ok,
            self.summary.failed,
            self.summary.skipped,
            self.summary.skip_command,
            self.summary.skip_data,
            self.summary.skip_viewer,
            self.summary.corrected_pass,
            self.summary.stock_divergence
        )
    }
}

/// One changed case between two suite reports.
#[derive(Clone, Debug)]
pub struct ReportDelta {
    pub case_id: String,
    pub before: Option<CaseOutcome>,
    pub after: Option<CaseOutcome>,
    pub before_raw: Option<Verdict>,
    pub after_raw: Option<Verdict>,
}

/// Compares two reports by case id, returning only changed cases.
pub fn diff_reports(before: &SuiteReport, after: &SuiteReport) -> Vec<ReportDelta> {
    let before_map: BTreeMap<&str, &CaseRecord> = before
        .cases
        .iter()
        .map(|case| (case.case_id.as_str(), case))
        .collect();
    let after_map: BTreeMap<&str, &CaseRecord> = after
        .cases
        .iter()
        .map(|case| (case.case_id.as_str(), case))
        .collect();
    let mut keys: std::collections::BTreeSet<&str> = std::collections::BTreeSet::new();
    keys.extend(before_map.keys().copied());
    keys.extend(after_map.keys().copied());
    let mut deltas = Vec::new();
    for key in keys {
        let old = before_map.get(key).copied();
        let new = after_map.get(key).copied();
        let old_outcome = old.map(|case| case.outcome);
        let new_outcome = new.map(|case| case.outcome);
        let old_raw = old.map(|case| case.raw);
        let new_raw = new.map(|case| case.raw);
        if old_outcome != new_outcome || old_raw != new_raw {
            deltas.push(ReportDelta {
                case_id: key.to_string(),
                before: old_outcome,
                after: new_outcome,
                before_raw: old_raw,
                after_raw: new_raw,
            });
        }
    }
    deltas
}

#[cfg(test)]
mod tests {
    use super::*;

    fn report(code: i32, stdout: &str) -> RunReport {
        RunReport {
            code,
            stdout: stdout.to_string(),
            stderr: String::new(),
        }
    }

    fn temp_dir(name: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("ocad_suite_test_{}_{}", name, std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn case_filter_parses_three_forms() {
        let group = CaseFilter::parse("blend").unwrap();
        assert_eq!(group.group, "blend");
        assert!(group.matches_grid("simple"));
        let grid = CaseFilter::parse("blend/simple").unwrap();
        assert!(grid.matches_case("simple", "C8"));
        assert!(!grid.matches_case("complex", "C8"));
        let prefix = CaseFilter::parse("blend/simple/C").unwrap();
        assert!(prefix.matches_case("simple", "C8"));
        assert!(!prefix.matches_case("simple", "D1"));
        assert!(CaseFilter::parse("blend/simple/C/extra").is_err());
    }

    #[test]
    fn case_listing_honours_case_redirects_and_filters_scaffolding() {
        let dir = temp_dir("listing");
        let grid = dir.join("group").join("grid");
        std::fs::create_dir_all(grid.join("cases")).unwrap();
        std::fs::write(grid.join("cases.list"), "cases\n").unwrap();
        std::fs::write(grid.join("parse.rules"), "FAILED /bad/\n").unwrap();
        std::fs::write(grid.join("begin"), "").unwrap();
        std::fs::write(grid.join("cases").join("B"), "").unwrap();
        std::fs::write(grid.join("cases").join("A"), "").unwrap();
        assert_eq!(
            list_cases(&dir, "group", "grid"),
            vec!["cases/A", "cases/B"]
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn rules_classify_failures_known_problems_and_incomplete_runs() {
        let rules = RuleSet {
            rules: vec![Rule {
                status: "FAILED".to_string(),
                regexp: Regex::new(r"\bFaulty\b").unwrap(),
            }],
        };
        assert_eq!(
            classify(&report(0, "TEST COMPLETED\nall good"), &rules),
            Verdict::Ok
        );
        assert_eq!(
            classify(&report(0, "Faulty shapes\nTEST COMPLETED"), &rules),
            Verdict::Failed
        );
        assert_eq!(classify(&report(0, "all good\n"), &rules), Verdict::Failed);
        assert_eq!(
            classify(&report(1, "TEST COMPLETED"), &rules),
            Verdict::Failed
        );
        assert_eq!(
            classify(&report(0, "invalid command name \"blend\"\n"), &rules),
            Verdict::Skipped
        );
    }

    #[test]
    fn check_lines_parse_and_evaluate_with_tolerance() {
        let report = report(
            0,
            "noise\nOCAD_CHECK area 12.5\nOCAD_CHECK round 0.4\nOCAD_CHECK broken nan\n",
        );
        let checks = vec![
            OverrideCheck {
                name: "area".to_string(),
                expected: 12.0,
                tolerance: 0.5,
            },
            OverrideCheck {
                name: "round".to_string(),
                expected: 1.0,
                tolerance: 0.1,
            },
            OverrideCheck {
                name: "missing".to_string(),
                expected: 0.0,
                tolerance: 0.1,
            },
        ];
        let results = evaluate_checks(&report, &checks);
        assert!(results[0].passed);
        assert_eq!(results[0].observed, Some(12.5));
        assert!(!results[1].passed);
        assert!(!results[2].passed);
        assert_eq!(results[2].observed, None);
    }

    #[test]
    fn overrides_resolve_corrected_and_stock_divergence_outcomes() {
        let stock = CaseOverride {
            case: "blend/simple/C8".to_string(),
            mode: OverrideMode::StockDivergence,
            reference: "mitcad:0075".to_string(),
            note: String::new(),
            epilogue: None,
            checks: Vec::new(),
        };
        assert_eq!(
            resolve_outcome(Verdict::Failed, None, Some(&stock), &[]),
            CaseOutcome::StockDivergence
        );
        assert_eq!(
            resolve_outcome(Verdict::Ok, None, Some(&stock), &[]),
            CaseOutcome::Ok
        );
        let passing = CheckResult {
            name: "area".to_string(),
            expected: 1.0,
            tolerance: 0.1,
            observed: Some(1.0),
            passed: true,
        };
        let failing = CheckResult {
            passed: false,
            ..passing.clone()
        };
        let corrected = CaseOverride {
            mode: OverrideMode::CorrectedExpectation,
            ..stock.clone()
        };
        assert_eq!(
            resolve_outcome(
                Verdict::Failed,
                None,
                Some(&corrected),
                std::slice::from_ref(&passing),
            ),
            CaseOutcome::CorrectedPass
        );
        assert_eq!(
            resolve_outcome(Verdict::Failed, None, Some(&corrected), &[failing]),
            CaseOutcome::Failed
        );
        assert_eq!(
            resolve_outcome(
                Verdict::Skipped,
                Some(SkipKind::Data),
                Some(&corrected),
                &[passing]
            ),
            CaseOutcome::Skipped
        );
        assert_eq!(
            resolve_outcome(Verdict::Failed, None, None, &[]),
            CaseOutcome::Failed
        );
    }

    #[test]
    fn manifest_loads_validates_and_resolves_epilogues() {
        let dir = temp_dir("manifest");
        std::fs::write(dir.join("probe.tcl"), "puts \"OCAD_CHECK area 2.0\"\n").unwrap();
        let path = dir.join("overrides.json");
        std::fs::write(
            &path,
            r#"{
                "schema": 1,
                "overrides": [{
                    "case": "blend/simple/C8",
                    "mode": "corrected-expectation",
                    "reference": "mitcad:0075",
                    "epilogue": "probe.tcl",
                    "checks": [{"name": "area", "expected": 2.0, "tolerance": 0.01}]
                }]
            }"#,
        )
        .unwrap();
        let set = OverrideSet::load(&path).unwrap();
        let entry = set.lookup("blend/simple/C8").unwrap();
        assert!(set.epilogue(entry).unwrap().contains("OCAD_CHECK area 2.0"));
        assert!(set.lookup("blend/simple/D1").is_none());

        std::fs::write(
            &path,
            r#"{"schema": 1, "overrides": [
                {"case": "blend/simple/C8", "mode": "corrected-expectation", "checks": []}
            ]}"#,
        )
        .unwrap();
        assert!(OverrideSet::load(&path).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn default_manifest_is_valid_and_lists_known_rolling_ball_cases() {
        let set = OverrideSet::load(&default_manifest_path()).unwrap();
        assert!(set.lookup("blend/simple/C8").is_some());
        assert!(set.lookup("blend/simple/D1").is_some());
    }

    #[test]
    fn reports_summarize_and_diff() {
        let cases = vec![
            CaseRecord {
                group: "blend".to_string(),
                grid: "simple".to_string(),
                case: "C8".to_string(),
                case_id: "blend/simple/C8".to_string(),
                raw: Verdict::Failed,
                outcome: CaseOutcome::StockDivergence,
                skip_kind: None,
                blocking_command: None,
                override_mode: Some(OverrideMode::StockDivergence),
                reference: Some("mitcad:0075".to_string()),
                checks: Vec::new(),
                detail: None,
            },
            CaseRecord {
                group: "blend".to_string(),
                grid: "simple".to_string(),
                case: "A1".to_string(),
                case_id: "blend/simple/A1".to_string(),
                raw: Verdict::Skipped,
                outcome: CaseOutcome::Skipped,
                skip_kind: Some("command".to_string()),
                blocking_command: Some("blend".to_string()),
                override_mode: None,
                reference: None,
                checks: Vec::new(),
                detail: None,
            },
        ];
        let before = SuiteReport::new(
            Profile::Official,
            Some("blend/simple".to_string()),
            cases.clone(),
        );
        assert_eq!(before.summary.stock_divergence, 1);
        assert_eq!(before.summary.skip_command, 1);
        assert_eq!(
            before.summary.blocking_commands.get("blend").copied(),
            Some(1)
        );
        let mut after_cases = cases;
        after_cases[0].outcome = CaseOutcome::Ok;
        let after = SuiteReport::new(
            Profile::Official,
            Some("blend/simple".to_string()),
            after_cases,
        );
        let deltas = diff_reports(&before, &after);
        assert_eq!(deltas.len(), 1);
        assert_eq!(deltas[0].case_id, "blend/simple/C8");
        assert_eq!(deltas[0].before, Some(CaseOutcome::StockDivergence));
        assert_eq!(deltas[0].after, Some(CaseOutcome::Ok));
    }
}
