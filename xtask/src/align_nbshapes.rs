//! The topology alignment report (docs/tech-selection.md 24, level 1):
//! run each corpus case through the ocad runtime with an `nbshapes
//! result` epilogue and compare the per-kind counts against the
//! reference tree captured by `cargo xtask gen-ref-topology`.
//!
//! This is a measuring tool, not a gate: the report drives the
//! partition-alignment work (level 2), so mismatches are listed, not
//! asserted. The comparison covers the six structural kinds (VERTEX,
//! EDGE, WIRE, FACE, SHELL, SOLID); COMPOUND/COMPSOLID are packaging
//! the reference wraps results in and never gate.

use std::path::{Path, PathBuf};

use ocad_draw::corpus::{run_corpus_case_epilogued, skip_kind, tests_root};

use crate::ref_topology::EXCLUDED_GRIDS;

/// The structural kinds the alignment gates on, in output order.
const KINDS: [&str; 6] = ["VERTEX", "EDGE", "WIRE", "FACE", "SHELL", "SOLID"];

/// One ` VERTEX    : 4` row of the nbshapes contract output.
fn parse_counts(stdout: &str) -> Option<std::collections::BTreeMap<&'static str, u64>> {
    let mut counts = std::collections::BTreeMap::new();
    for line in stdout.lines() {
        let trimmed = line.trim_start();
        for kind in KINDS {
            let Some(rest) = trimmed.strip_prefix(kind) else {
                continue;
            };
            let rest = rest.trim().trim_start_matches(':').trim();
            if let Ok(value) = rest.parse::<u64>() {
                counts.entry(kind).or_insert(value);
            }
        }
    }
    (counts.len() == KINDS.len()).then_some(counts)
}

fn list_cases(root: &Path, grid: &str) -> Vec<String> {
    let dir = root.join("boolean").join(grid);
    let Ok(entries) = std::fs::read_dir(&dir) else {
        return Vec::new();
    };
    let mut out: Vec<String> = entries
        .flatten()
        .filter(|e| e.path().is_file())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|c| c.chars().next().is_some_and(|c| c.is_uppercase()))
        .collect();
    out.sort();
    out
}

struct GridStats {
    run: usize,
    skipped: usize,
    aligned: usize,
    mismatch: usize,
    missing: usize,
    mismatches: Vec<String>,
}

fn align_grid(root: &Path, refs_dir: &Path, grid: &str) -> GridStats {
    let mut stats = GridStats {
        run: 0,
        skipped: 0,
        aligned: 0,
        mismatch: 0,
        missing: 0,
        mismatches: Vec::new(),
    };
    for case in list_cases(root, grid) {
        let ref_path = refs_dir
            .join("boolean")
            .join(grid)
            .join(format!("{case}.json"));
        let Ok(ref_text) = std::fs::read_to_string(&ref_path) else {
            stats.missing += 1;
            continue;
        };
        let Ok(reference) = serde_json::from_str::<serde_json::Value>(&ref_text) else {
            stats.missing += 1;
            continue;
        };
        if reference.get("VERTEX").is_none() {
            // The generator's error record for this case: nothing to
            // align against.
            stats.missing += 1;
            continue;
        }
        // The epilogue puts the multi-line contract output; command
        // results never reach stdout on their own (the same channel the
        // property aligner's markers use). `catch` keeps a case whose
        // result holds no shape from aborting the run.
        let (wrapper, report) = run_corpus_case_epilogued(
            root,
            "boolean",
            grid,
            &case,
            "catch {puts [nbshapes result]}\n",
        );
        let _ = std::fs::remove_file(wrapper);
        if skip_kind(&report).is_some() {
            stats.skipped += 1;
            continue;
        }
        stats.run += 1;
        let Some(ours) = parse_counts(&report.stdout) else {
            stats.missing += 1;
            stats.mismatches.push(format!(
                "boolean/{grid}/{case}: no nbshapes counts in ocad output (code {})",
                report.code
            ));
            continue;
        };
        let diffs: Vec<String> = KINDS
            .iter()
            .filter_map(|kind| {
                let expected = reference.get(*kind).and_then(|v| v.as_u64()).unwrap_or(0);
                let got = ours.get(*kind).copied().unwrap_or(0);
                (expected != got).then(|| format!("{kind} {expected}!={got}"))
            })
            .collect();
        if diffs.is_empty() {
            stats.aligned += 1;
        } else {
            stats.mismatch += 1;
            stats
                .mismatches
                .push(format!("boolean/{grid}/{case}: {}", diffs.join(" ")));
        }
    }
    stats
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut grids: Vec<String> = Vec::new();
    let mut out: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--grid" => {
                i += 1;
                grids.push(args.get(i).cloned().ok_or("--grid needs a value")?);
            }
            "--refs" => {
                i += 1;
                out = Some(PathBuf::from(
                    args.get(i).cloned().ok_or("--refs needs a value")?,
                ));
            }
            other => return Err(format!("unknown argument {other:?}")),
        }
        i += 1;
    }
    let Some(root) = tests_root() else {
        return Err("no OCCT test corpus; set OCCT_SRC_ROOT to the OCCT source root".into());
    };
    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("xtask lives at the repo root")
        .to_path_buf();
    let refs_dir = out.unwrap_or_else(|| repo_root.join("crates/ocad-draw/tests/nbshapes_ref"));
    if !refs_dir.is_dir() {
        return Err(format!(
            "no reference tree at {} (run cargo xtask gen-ref-topology first)",
            refs_dir.display()
        ));
    }

    let grid_names: Vec<String> = if grids.is_empty() {
        let group_dir = root.join("boolean");
        let mut all: Vec<String> = std::fs::read_dir(&group_dir)
            .map_err(|e| format!("read {}: {e}", group_dir.display()))?
            .filter_map(|e| e.ok())
            .filter(|e| e.path().is_dir())
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .filter(|g| !EXCLUDED_GRIDS.contains(&g.as_str()))
            .filter(|g| refs_dir.join("boolean").join(g).is_dir())
            .collect();
        all.sort();
        all
    } else {
        grids
    };

    let (mut aligned, mut mismatch, mut missing) = (0usize, 0usize, 0usize);
    let mut mismatches: Vec<String> = Vec::new();
    for grid in &grid_names {
        let stats = align_grid(&root, &refs_dir, grid);
        println!(
            "boolean/{grid}: run {} skipped {} aligned {} mismatch {} no-ref {}",
            stats.run, stats.skipped, stats.aligned, stats.mismatch, stats.missing,
        );
        aligned += stats.aligned;
        mismatch += stats.mismatch;
        missing += stats.missing;
        mismatches.extend(stats.mismatches);
    }
    for line in &mismatches {
        println!("  MISMATCH {line}");
    }
    println!(
        "topology alignment: {aligned} aligned, {mismatch} mismatch, {missing} without reference"
    );
    Ok(())
}
