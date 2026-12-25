//! Summaries of brep-conformance results files (requirements BC-03): the
//! outcome counts per test group, the failing clauses, the refusal reasons,
//! and, against an earlier run, the change in passes per test.
//!
//! Invocation:
//!   cargo xtask conformance summary --results FILE [--previous FILE] [--out FILE]

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::PathBuf;

use serde_json::Value;

use crate::corpus_common::take_value;

const OUTCOMES: [&str; 5] = ["pass", "fail", "refused", "unsupported", "crash"];

/// One run's cases, reduced to what the summary reads.
struct Run {
    suite: String,
    kernel: String,
    cases: Vec<Case>,
}

struct Case {
    test: String,
    outcome: String,
    why: String,
}

fn load(path: &PathBuf) -> Result<Run, String> {
    let text = fs::read_to_string(path).map_err(|e| format!("reading {}: {e}", path.display()))?;
    let value: Value =
        serde_json::from_str(&text).map_err(|e| format!("parsing {}: {e}", path.display()))?;
    let cases = value["cases"]
        .as_array()
        .ok_or_else(|| format!("{} has no cases", path.display()))?
        .iter()
        .map(|case| Case {
            test: case["test"]
                .as_str()
                .or_else(|| case["family"].as_str())
                .unwrap_or("?")
                .to_string(),
            outcome: case["outcome"].as_str().unwrap_or("other").to_string(),
            why: case["why"].as_str().unwrap_or("").to_string(),
        })
        .collect();
    Ok(Run {
        suite: value["suite"].as_str().unwrap_or("?").to_string(),
        kernel: format!(
            "{} {}",
            value["kernel"]["name"].as_str().unwrap_or("?"),
            value["kernel"]["version"].as_str().unwrap_or("?")
        ),
        cases,
    })
}

/// Outcome counts keyed by a grouping of the test path.
fn tally(run: &Run, key: impl Fn(&str) -> String) -> BTreeMap<String, BTreeMap<String, usize>> {
    let mut out: BTreeMap<String, BTreeMap<String, usize>> = BTreeMap::new();
    for case in &run.cases {
        *out.entry(key(&case.test))
            .or_default()
            .entry(case.outcome.clone())
            .or_insert(0) += 1;
    }
    out
}

fn count(counts: &BTreeMap<String, usize>, outcome: &str) -> usize {
    counts.get(outcome).copied().unwrap_or(0)
}

/// The clause a failure names first, as `B13` in `B13: distance ...`.
fn clause(why: &str) -> String {
    let head: String = why
        .chars()
        .take_while(|c| c.is_ascii_alphanumeric())
        .collect();
    let numbered = head.len() > 1
        && head.starts_with(['B', 'Q'])
        && head[1..].chars().all(|c| c.is_ascii_digit());
    if numbered { head } else { "?".to_string() }
}

/// A reason with its numbers masked, so refusals of one kind group.
fn reason(why: &str) -> String {
    let mut out = String::new();
    let mut in_number = false;
    for c in why.chars() {
        let digit = c.is_ascii_digit();
        if digit && !in_number {
            out.push('#');
        }
        if !digit {
            out.push(c);
        }
        in_number = digit;
    }
    let out: String = out.chars().take(100).collect();
    if out.is_empty() {
        "(no reason given)".to_string()
    } else {
        out
    }
}

fn summary(run: &Run, previous: Option<&Run>) -> String {
    let mut md = String::new();
    let total: usize = run.cases.len();
    let groups = tally(run, |test| {
        test.split('/').next().unwrap_or(test).to_string()
    });
    let mut overall: BTreeMap<String, usize> = BTreeMap::new();
    for counts in groups.values() {
        for (outcome, n) in counts {
            *overall.entry(outcome.clone()).or_insert(0) += n;
        }
    }
    let pass = count(&overall, "pass");
    let decided = total - count(&overall, "unsupported");
    let _ = writeln!(
        md,
        "# brep-conformance results ({}, suite {})\n",
        run.kernel, run.suite
    );
    let _ = writeln!(
        md,
        "- Cases {total}: {}. Pass rate {:.1}% of all cases, {:.1}% of the cases not unsupported.\n",
        OUTCOMES
            .iter()
            .map(|o| format!("{o} {}", count(&overall, o)))
            .collect::<Vec<_>>()
            .join(", "),
        100.0 * pass as f64 / total.max(1) as f64,
        100.0 * pass as f64 / decided.max(1) as f64,
    );
    let _ = writeln!(
        md,
        "| group | cases | pass | fail | refused | unsupported | crash |"
    );
    let _ = writeln!(md, "|---|---|---|---|---|---|---|");
    for (group, counts) in &groups {
        let n: usize = counts.values().sum();
        let cells: Vec<String> = OUTCOMES
            .iter()
            .map(|o| count(counts, o).to_string())
            .collect();
        let _ = writeln!(md, "| {group} | {n} | {} |", cells.join(" | "));
    }
    let mut clauses: BTreeMap<String, usize> = BTreeMap::new();
    let mut reasons: BTreeMap<String, usize> = BTreeMap::new();
    for case in &run.cases {
        match case.outcome.as_str() {
            "fail" => *clauses.entry(clause(&case.why)).or_insert(0) += 1,
            "refused" | "crash" => *reasons.entry(reason(&case.why)).or_insert(0) += 1,
            _ => {}
        }
    }
    let mut clauses: Vec<(String, usize)> = clauses.into_iter().collect();
    clauses.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    let _ = writeln!(md, "\nFailures by the first clause they miss:\n");
    let _ = writeln!(md, "| clause | cases |\n|---|---|");
    for (name, n) in clauses {
        let _ = writeln!(md, "| {name} | {n} |");
    }
    let mut reasons: Vec<(String, usize)> = reasons.into_iter().collect();
    reasons.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    let _ = writeln!(
        md,
        "\nRefusals and crashes by reason (numbers masked, top 15):\n"
    );
    for (why, n) in reasons.into_iter().take(15) {
        let _ = writeln!(md, "- {n} x `{why}`");
    }
    if let Some(previous) = previous {
        let now = tally(run, str::to_string);
        let before = tally(previous, str::to_string);
        let before_pass: usize = before.values().map(|c| count(c, "pass")).sum();
        let _ = writeln!(
            md,
            "\nAgainst the previous run: pass {before_pass} -> {pass} ({:+}).\n",
            pass as i64 - before_pass as i64
        );
        let _ = writeln!(
            md,
            "| test | pass before | pass now | change |\n|---|---|---|---|"
        );
        let mut tests: Vec<&String> = now.keys().chain(before.keys()).collect();
        tests.sort();
        tests.dedup();
        for test in tests {
            let old = before.get(test).map_or(0, |c| count(c, "pass"));
            let new = now.get(test).map_or(0, |c| count(c, "pass"));
            if old != new {
                let _ = writeln!(
                    md,
                    "| {test} | {old} | {new} | {:+} |",
                    new as i64 - old as i64
                );
            }
        }
    }
    md
}

/// The `conformance summary` entry point.
pub fn run(args: &[String]) -> Result<(), String> {
    let mut results: Option<PathBuf> = None;
    let mut previous: Option<PathBuf> = None;
    let mut out: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--results" => results = Some(PathBuf::from(take_value(args, &mut i, "--results")?)),
            "--previous" => previous = Some(PathBuf::from(take_value(args, &mut i, "--previous")?)),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            other => return Err(format!("unknown summary argument {other}")),
        }
        i += 1;
    }
    let results = results.ok_or(
        "usage: cargo xtask conformance summary --results FILE [--previous FILE] [--out FILE]",
    )?;
    let run = load(&results)?;
    let previous = previous.map(|path| load(&path)).transpose()?;
    let md = summary(&run, previous.as_ref());
    match out {
        Some(path) => fs::write(&path, md).map_err(|e| format!("writing {}: {e}", path.display())),
        None => {
            #[allow(clippy::print_stdout)]
            {
                print!("{md}");
            }
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clauses_and_reasons_read_the_failure_text() {
        assert_eq!(clause("B13: distance off by 1e-3"), "B13");
        assert_eq!(clause("Q2: the result is invalid"), "Q2");
        assert_eq!(clause("making an operand: failed"), "?");
        assert_eq!(
            reason("face FaceId(12): limit 3"),
            "face FaceId(#): limit #"
        );
        assert_eq!(reason(""), "(no reason given)");
    }
}
