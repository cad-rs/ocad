//! Batched runner and report tooling for the reference DRAW corpus.
//!
//! Original corpus scripts are executed unchanged; `list` enumerates cases,
//! `run` selects a group/grid/case-prefix, applies profile-specific
//! override expectations and writes a JSON report, `report` summarizes an
//! existing report, and `diff` compares two reports by case outcome.
//!
//! Invocation:
//! `cargo xtask draw-corpus list [--filter <group[/grid[/case-prefix]]>] [--json] [--stats]`
//! `cargo xtask draw-corpus run --filter <group[/grid[/case-prefix]]> [--profile official|corrected] [--manifest <path>] [--out <report.json>] [--jobs N] [--verbose]`
//! `cargo xtask draw-corpus report --input <report.json> [--cases]`
//! `cargo xtask draw-corpus diff --before <report.json> --after <report.json>`

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use ocad_draw::corpus::tests_root;
use ocad_draw::suite::{
    CaseFilter, CaseOutcome, CaseRecord, OverrideSet, Profile, RuleSet, SuiteReport, Verdict,
    default_manifest_path, diff_reports, list_cases, list_grids, list_groups, run_suite_cases,
};
use rayon::prelude::*;

const USAGE: &str = "usage: cargo xtask draw-corpus <list|run|report|diff> [options]\n  list [--filter <group[/grid[/case-prefix]]>] [--json] [--stats] [--tests-root <dir>]\n  run --filter <group[/grid[/case-prefix]]> [--profile official|corrected] [--manifest <path>] [--out <report.json>] [--jobs N] [--tests-root <dir>] [--verbose]\n  report --input <report.json> [--cases]\n  diff --before <report.json> --after <report.json>";

fn take_value(args: &[String], index: &mut usize, flag: &str) -> Result<String, String> {
    *index += 1;
    args.get(*index)
        .cloned()
        .ok_or_else(|| format!("{flag} needs a value"))
}

fn corpus_root(explicit: Option<&str>) -> Result<PathBuf, String> {
    if let Some(path) = explicit {
        let root = PathBuf::from(path);
        if root.is_dir() {
            return Ok(root);
        }
        return Err(format!(
            "draw-corpus: tests root {} does not exist",
            root.display()
        ));
    }
    tests_root().ok_or_else(|| {
        "draw-corpus: no reference test corpus; set OCCT_SRC_ROOT to the source root or pass --tests-root".to_string()
    })
}

fn selected_cases(
    root: &Path,
    filter: &CaseFilter,
) -> Result<Vec<(String, String, String)>, String> {
    let grids = match &filter.grid {
        Some(grid) => vec![grid.clone()],
        None => list_grids(root, &filter.group),
    };
    if grids.is_empty() {
        return Err(format!(
            "draw-corpus: no grids under group {:?}",
            filter.group
        ));
    }
    let mut cases = Vec::new();
    for grid in grids {
        if !filter.matches_grid(&grid) {
            continue;
        }
        for case in list_cases(root, &filter.group, &grid) {
            if filter.matches_case(&grid, &case) {
                cases.push((filter.group.clone(), grid.clone(), case));
            }
        }
    }
    Ok(cases)
}

fn all_groups(
    root: &Path,
    filter: Option<CaseFilter>,
) -> Result<Vec<(String, String, String)>, String> {
    let filters: Vec<CaseFilter> = match filter {
        Some(filter) => vec![filter],
        None => list_groups(root)
            .into_iter()
            .map(|group| CaseFilter {
                group,
                grid: None,
                case_prefix: None,
            })
            .collect(),
    };
    let mut cases = Vec::new();
    for filter in filters {
        cases.extend(selected_cases(root, &filter)?);
    }
    Ok(cases)
}

fn cmd_list(args: &[String]) -> Result<(), String> {
    let mut filter: Option<CaseFilter> = None;
    let mut json = false;
    let mut stats = false;
    let mut tests_root_arg: Option<String> = None;
    let mut index = 0;
    while index < args.len() {
        match args[index].as_str() {
            "--filter" => {
                let value = take_value(args, &mut index, "--filter")?;
                filter = Some(CaseFilter::parse(&value)?);
            }
            "--json" => json = true,
            "--stats" => stats = true,
            "--tests-root" => {
                tests_root_arg = Some(take_value(args, &mut index, "--tests-root")?);
            }
            other => return Err(format!("draw-corpus list: unknown argument {other:?}")),
        }
        index += 1;
    }
    let root = corpus_root(tests_root_arg.as_deref())?;
    let cases = all_groups(&root, filter)?;
    let mut counts: BTreeMap<String, usize> = BTreeMap::new();
    for (group, grid, _) in &cases {
        *counts.entry(format!("{group}/{grid}")).or_default() += 1;
    }
    if json {
        if stats {
            let grids: Vec<serde_json::Value> = counts
                .iter()
                .map(|(grid, count)| serde_json::json!({"grid": grid, "cases": count}))
                .collect();
            let value = serde_json::json!({"total": cases.len(), "grids": grids});
            println!(
                "{}",
                serde_json::to_string_pretty(&value)
                    .map_err(|error| format!("draw-corpus list: {error}"))?
            );
        } else {
            let listed: Vec<serde_json::Value> = cases
                .iter()
                .map(|(group, grid, case)| {
                    serde_json::json!({"group": group, "grid": grid, "case": case})
                })
                .collect();
            println!(
                "{}",
                serde_json::to_string_pretty(&listed)
                    .map_err(|error| format!("draw-corpus list: {error}"))?
            );
        }
    } else if stats {
        for (grid, count) in &counts {
            println!("STATS {grid} {count}");
        }
        println!("STATS total {}", cases.len());
    } else {
        for (group, grid, case) in &cases {
            println!("{group}/{grid}/{case}");
        }
    }
    Ok(())
}

fn cmd_run(args: &[String]) -> Result<(), String> {
    let mut filter_text: Option<String> = None;
    let mut profile = Profile::Official;
    let mut manifest: Option<PathBuf> = None;
    let mut out: Option<PathBuf> = None;
    let mut jobs = 1usize;
    let mut tests_root_arg: Option<String> = None;
    let mut verbose = false;
    let mut index = 0;
    while index < args.len() {
        match args[index].as_str() {
            "--filter" => {
                filter_text = Some(take_value(args, &mut index, "--filter")?);
            }
            "--profile" => {
                let value = take_value(args, &mut index, "--profile")?;
                profile = Profile::parse(&value)?;
            }
            "--manifest" => {
                manifest = Some(PathBuf::from(take_value(args, &mut index, "--manifest")?));
            }
            "--out" => {
                out = Some(PathBuf::from(take_value(args, &mut index, "--out")?));
            }
            "--jobs" => {
                let value = take_value(args, &mut index, "--jobs")?;
                jobs = value
                    .parse::<usize>()
                    .map_err(|_| format!("draw-corpus run: invalid --jobs value {value:?}"))?;
                if jobs == 0 {
                    return Err("draw-corpus run: --jobs must be at least 1".to_string());
                }
            }
            "--tests-root" => {
                tests_root_arg = Some(take_value(args, &mut index, "--tests-root")?);
            }
            "--verbose" => verbose = true,
            other => return Err(format!("draw-corpus run: unknown argument {other:?}")),
        }
        index += 1;
    }
    let filter_text =
        filter_text.ok_or_else(|| "draw-corpus run: --filter is required".to_string())?;
    let filter = CaseFilter::parse(&filter_text)?;
    let root = corpus_root(tests_root_arg.as_deref())?;
    let overrides = if profile == Profile::Corrected {
        let path = manifest.unwrap_or_else(default_manifest_path);
        Some(OverrideSet::load(&path)?)
    } else {
        if manifest.is_some() {
            return Err(
                "draw-corpus run: --manifest is only used with --profile corrected".to_string(),
            );
        }
        None
    };
    let tasks = selected_cases(&root, &filter)?;
    if tasks.is_empty() {
        return Err(format!(
            "draw-corpus run: filter {filter_text:?} matched no cases"
        ));
    }
    let mut rules_by_grid: BTreeMap<String, RuleSet> = BTreeMap::new();
    for (group, grid, _) in &tasks {
        let key = format!("{group}/{grid}");
        rules_by_grid
            .entry(key)
            .or_insert_with(|| RuleSet::load(&root, group, grid));
    }
    let mut runs: Vec<(String, String, Vec<String>)> = Vec::new();
    for (group, grid, case) in &tasks {
        if let Some(last) = runs.last_mut()
            && last.0 == *group
            && last.1 == *grid
        {
            last.2.push(case.clone());
        } else {
            runs.push((group.clone(), grid.clone(), vec![case.clone()]));
        }
    }
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(jobs)
        .build()
        .map_err(|error| format!("draw-corpus run: cannot create worker pool: {error}"))?;
    let per_run = pool.install(|| {
        runs.par_iter()
            .map(|(group, grid, cases)| {
                let key = format!("{group}/{grid}");
                let rules = rules_by_grid
                    .get(&key)
                    .ok_or_else(|| format!("draw-corpus run: missing rules for {key}"))?;
                Ok(run_suite_cases(
                    &root,
                    group,
                    grid,
                    cases,
                    rules,
                    profile,
                    overrides.as_ref(),
                ))
            })
            .collect::<Result<Vec<_>, String>>()
    })?;
    let records = per_run
        .into_iter()
        .flatten()
        .collect::<Result<Vec<_>, String>>()?;
    for record in &records {
        let mut notes = Vec::new();
        if let Some(skip) = &record.skip_kind {
            notes.push(format!("skip={skip}"));
        }
        if let Some(command) = &record.blocking_command {
            notes.push(format!("command={command}"));
        }
        if let Some(reference) = &record.reference {
            notes.push(format!("ref={reference}"));
        }
        if !record.checks.is_empty() {
            let passed = record.checks.iter().filter(|check| check.passed).count();
            notes.push(format!("checks={passed}/{}", record.checks.len()));
        }
        if let Some(raw) = raw_note(record) {
            notes.push(raw);
        }
        println!(
            "{:<16} {}{}",
            record.outcome.label(),
            record.case_id,
            if notes.is_empty() {
                String::new()
            } else {
                format!(" ({})", notes.join(", "))
            }
        );
        if verbose {
            if let Some(detail) = &record.detail {
                for line in detail.lines() {
                    println!("    {line}");
                }
            }
            for check in &record.checks {
                println!(
                    "    check {} observed={:?} expected={} tol={} passed={}",
                    check.name, check.observed, check.expected, check.tolerance, check.passed
                );
            }
        }
    }
    let report = SuiteReport::new(profile, Some(filter_text), records);
    if let Some(path) = &out {
        report.write_json(path)?;
    }
    println!("{}", report.summary_line());
    for (command, count) in &report.summary.blocking_commands {
        println!("BLOCKING {command} {count}");
    }
    if report.summary.failed > 0 {
        return Err(format!(
            "draw-corpus run: {} case(s) failed",
            report.summary.failed
        ));
    }
    Ok(())
}

fn raw_note(record: &CaseRecord) -> Option<String> {
    let expected = match record.outcome {
        CaseOutcome::Ok => Some(Verdict::Ok),
        CaseOutcome::Failed => Some(Verdict::Failed),
        CaseOutcome::Skipped => Some(Verdict::Skipped),
        CaseOutcome::CorrectedPass | CaseOutcome::StockDivergence => None,
    };
    if expected == Some(record.raw) {
        None
    } else {
        Some(format!("raw={}", record.raw.label()))
    }
}

fn format_outcome(outcome: Option<CaseOutcome>) -> String {
    outcome
        .map(|outcome| outcome.label().to_string())
        .unwrap_or_else(|| "absent".to_string())
}

fn cmd_report(args: &[String]) -> Result<(), String> {
    let mut input: Option<PathBuf> = None;
    let mut show_cases = false;
    let mut index = 0;
    while index < args.len() {
        match args[index].as_str() {
            "--input" => {
                input = Some(PathBuf::from(take_value(args, &mut index, "--input")?));
            }
            "--cases" => show_cases = true,
            other => return Err(format!("draw-corpus report: unknown argument {other:?}")),
        }
        index += 1;
    }
    let input = input.ok_or_else(|| "draw-corpus report: --input is required".to_string())?;
    let report = SuiteReport::read_json(&input)?;
    println!("{}", report.summary_line());
    for (command, count) in &report.summary.blocking_commands {
        println!("BLOCKING {command} {count}");
    }
    if show_cases {
        for case in &report.cases {
            println!("{:<16} {}", case.outcome.label(), case.case_id);
        }
    }
    Ok(())
}

fn cmd_diff(args: &[String]) -> Result<(), String> {
    let mut before: Option<PathBuf> = None;
    let mut after: Option<PathBuf> = None;
    let mut index = 0;
    while index < args.len() {
        match args[index].as_str() {
            "--before" => {
                before = Some(PathBuf::from(take_value(args, &mut index, "--before")?));
            }
            "--after" => {
                after = Some(PathBuf::from(take_value(args, &mut index, "--after")?));
            }
            other => return Err(format!("draw-corpus diff: unknown argument {other:?}")),
        }
        index += 1;
    }
    let before = before.ok_or_else(|| "draw-corpus diff: --before is required".to_string())?;
    let after = after.ok_or_else(|| "draw-corpus diff: --after is required".to_string())?;
    let old = SuiteReport::read_json(&before)?;
    let new = SuiteReport::read_json(&after)?;
    let deltas = diff_reports(&old, &new);
    println!("DIFF changed={}", deltas.len());
    for delta in &deltas {
        let raw_change = if delta.before_raw != delta.after_raw {
            format!(
                " raw={}->{}",
                delta.before_raw.map(|v| v.label()).unwrap_or("absent"),
                delta.after_raw.map(|v| v.label()).unwrap_or("absent")
            )
        } else {
            String::new()
        };
        println!(
            "{}: {} -> {}{raw_change}",
            delta.case_id,
            format_outcome(delta.before),
            format_outcome(delta.after)
        );
    }
    Ok(())
}

pub fn run(args: &[String]) -> Result<(), String> {
    let Some(command) = args.first() else {
        return Err(USAGE.to_string());
    };
    match command.as_str() {
        "list" => cmd_list(&args[1..]),
        "run" => cmd_run(&args[1..]),
        "report" => cmd_report(&args[1..]),
        "diff" => cmd_diff(&args[1..]),
        "-h" | "--help" | "help" => {
            println!("{USAGE}");
            Ok(())
        }
        other => Err(format!(
            "draw-corpus: unknown subcommand {other:?}\n{USAGE}"
        )),
    }
}
