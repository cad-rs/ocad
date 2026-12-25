//! Corpus cases carried by `cargo test`: original reference corpus files,
//! run unchanged through a real tclsh plus the reference check library,
//! judged by the same bad-word rules the reference log checker applies.
//!
//! Env:
//!
//! - `OCCT_SRC_ROOT` (or `CASROOT`) — locates `<root>/tests` and DrawResources
//! - `OCAD_CORPUS_FILTER` — sweep mode: `<group>`, `<group>/<grid>` or
//!   `<group>/<grid>/<case-prefix>`; unset runs only the pinned slice.
//! - `OCAD_CORPUS_PROFILE` — `official` (default) or `corrected`.
//! - `OCAD_CORPUS_MANIFEST` — override manifest for the corrected profile.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use ocad_draw::corpus::{missing_prerequisite, run_corpus_case_asserted, tests_root};
use ocad_draw::suite::{
    CaseFilter, CaseOutcome, OverrideSet, Profile, RuleSet, Verdict, classify,
    default_manifest_path, list_cases, list_grids, run_suite_cases,
};

fn run_case(root: &Path, group: &str, grid: &str, case: &str) -> (PathBuf, ocad_draw::RunReport) {
    run_corpus_case_asserted(root, group, grid, case)
}

#[test]
fn box_slice_cases_run_clean() {
    if let Some(reason) = missing_prerequisite() {
        eprintln!("SKIP: {reason}");
        return;
    }
    let root = tests_root().expect("checked above");
    let pins: [(&str, &str, &str); 2] = [
        ("boolean", "bfuse_simple", "E2"),
        ("boolean", "bcut_simple", "G7"),
    ];
    for (group, grid, case) in pins {
        let rules = RuleSet::load(&root, group, grid);
        let (_wrapper, report) = run_case(&root, group, grid, case);
        assert_eq!(
            classify(&report, &rules),
            Verdict::Ok,
            "{group}/{grid}/{case}: code={} stdout:\n{}\nstderr:\n{}",
            report.code,
            report.stdout,
            report.stderr
        );
    }
}

#[test]
fn offset_slice_cases_run_clean() {
    if let Some(reason) = missing_prerequisite() {
        eprintln!("SKIP: {reason}");
        return;
    }
    let root = tests_root().expect("checked above");
    let pins: [(&str, &str, &str); 4] = [
        ("offset", "shape_type_i", "E1"),
        ("offset", "shape_type_i", "E2"),
        ("offset", "shape_type_i", "E3"),
        ("offset", "shape_type_i", "E4"),
    ];
    for (group, grid, case) in pins {
        let rules = RuleSet::load(&root, group, grid);
        let (_wrapper, report) = run_case(&root, group, grid, case);
        assert_eq!(
            classify(&report, &rules),
            Verdict::Ok,
            "{group}/{grid}/{case}: code={} stdout:\n{}\nstderr:\n{}",
            report.code,
            report.stdout,
            report.stderr
        );
    }
}

#[test]
fn fillet_and_chamfer_slice_cases_run_clean() {
    if let Some(reason) = missing_prerequisite() {
        eprintln!("SKIP: {reason}");
        return;
    }
    let root = tests_root().expect("checked above");
    let pins: [(&str, &str, &str); 6] = [
        ("blend", "simple", "A1"),
        ("blend", "simple", "A3"),
        ("chamfer", "equal_dist", "../data/simple/A3"),
        ("chamfer", "equal_dist", "../data/simple/F3"),
        ("fillet2d", "fillet2d", "A1"),
        ("fillet2d", "chamfer2d", "A1"),
    ];
    for (group, grid, case) in pins {
        let rules = RuleSet::load(&root, group, grid);
        let (_wrapper, report) = run_case(&root, group, grid, case);
        assert_eq!(
            classify(&report, &rules),
            Verdict::Ok,
            "{group}/{grid}/{case}: code={} stdout:\n{}\nstderr:\n{}",
            report.code,
            report.stdout,
            report.stderr
        );
    }
}

/// Sweeps one group/grid when `OCAD_CORPUS_FILTER` names it; a no-op by
/// default so the suite stays fast. Run e.g.
/// `OCAD_CORPUS_FILTER=boolean/bfuse_simple cargo test -p ocad-draw --test corpus_case`.
#[test]
fn corpus_grid_sweep() {
    let Some(filter_text) = std::env::var_os("OCAD_CORPUS_FILTER") else {
        eprintln!("SKIP: OCAD_CORPUS_FILTER is not set (pinned slice only)");
        return;
    };
    if missing_prerequisite().is_some() {
        eprintln!("SKIP: no reference test corpus (set OCCT_SRC_ROOT)");
        return;
    }
    let filter_text = filter_text.to_string_lossy().into_owned();
    let filter = match CaseFilter::parse(&filter_text) {
        Ok(filter) => filter,
        Err(error) => panic!("{error}"),
    };
    let profile = match std::env::var("OCAD_CORPUS_PROFILE") {
        Ok(value) => match Profile::parse(&value) {
            Ok(profile) => profile,
            Err(error) => panic!("{error}"),
        },
        Err(_) => Profile::Official,
    };
    let overrides = if profile == Profile::Corrected {
        let manifest = std::env::var_os("OCAD_CORPUS_MANIFEST")
            .map(PathBuf::from)
            .unwrap_or_else(default_manifest_path);
        Some(match OverrideSet::load(&manifest) {
            Ok(set) => set,
            Err(error) => panic!("{error}"),
        })
    } else {
        None
    };
    let root = tests_root().expect("checked above");
    let grids: Vec<String> = match &filter.grid {
        Some(grid) => vec![grid.clone()],
        None => list_grids(&root, &filter.group),
    };

    let mut failures = Vec::new();
    let mut passed = 0usize;
    let mut corrected_pass = 0usize;
    let mut stock_divergence = 0usize;
    let mut skipped = 0usize;
    let mut skip_command = 0usize;
    let mut skip_data = 0usize;
    let mut skip_viewer = 0usize;
    let mut tally: BTreeMap<String, usize> = BTreeMap::new();
    for grid in &grids {
        let rules = RuleSet::load(&root, &filter.group, grid);
        let selected: Vec<String> = list_cases(&root, &filter.group, grid)
            .into_iter()
            .filter(|case| filter.matches_case(grid, case))
            .collect();
        let records = run_suite_cases(
            &root,
            &filter.group,
            grid,
            &selected,
            &rules,
            profile,
            overrides.as_ref(),
        );
        for (case, result) in selected.into_iter().zip(records) {
            let record = match result {
                Ok(record) => record,
                Err(error) => {
                    failures.push(format!("{}/{grid}/{case}: {error}", filter.group));
                    continue;
                }
            };
            match record.outcome {
                CaseOutcome::Ok => passed += 1,
                CaseOutcome::CorrectedPass => corrected_pass += 1,
                CaseOutcome::StockDivergence => stock_divergence += 1,
                CaseOutcome::Skipped => {
                    skipped += 1;
                    match record.skip_kind.as_deref() {
                        Some("command") => {
                            skip_command += 1;
                            if let Some(command) = &record.blocking_command {
                                *tally.entry(command.clone()).or_default() += 1;
                            }
                        }
                        Some("data") => skip_data += 1,
                        Some("viewer") => skip_viewer += 1,
                        _ => {}
                    }
                }
                CaseOutcome::Failed => failures.push(format!(
                    "{}/{grid}/{case}: raw={} outcome={} checks={:?} detail:\n{}",
                    filter.group,
                    record.raw.label(),
                    record.outcome.label(),
                    record.checks,
                    record.detail.unwrap_or_default()
                )),
            }
        }
    }
    // The tally prints before the verdict so a group with known failures
    // still reports which command blocks its skipped cases.
    println!(
        "CORPUS {filter_text} ({}): {passed} passed, {} failed, {skipped} skipped (command={skip_command}, data={skip_data}, viewer={skip_viewer})",
        profile.label(),
        failures.len(),
    );
    if profile == Profile::Corrected || corrected_pass > 0 || stock_divergence > 0 {
        println!("OVERRIDES corrected_pass={corrected_pass}, stock_divergence={stock_divergence}");
    }
    if std::env::var_os("OCAD_CORPUS_CENSUS").is_some() {
        for (command, count) in tally.iter().rev() {
            println!("CENSUS {command} {count}");
        }
    }
    assert!(
        failures.is_empty(),
        "{} case(s) failed, {passed} passed, {skipped} skipped (command={skip_command}, data={skip_data}, viewer={skip_viewer}):\n{}",
        failures.len(),
        failures.join("\n")
    );
}
