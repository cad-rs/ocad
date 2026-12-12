//! The corpus digit-alignment driver: for every corpus case whose script
//! carries literal numeric expectations (`checkprops -s/-l/-v <const>`,
//! `checklength -l <const>`), run the case unchanged through the ocad
//! runtime, re-measure the produced shapes, and compare our printed values
//! with the script constants character for character.
//!
//! The comparison is a measurement, not a gate. OCCT's own corpus judges
//! these lines with a 1% relative tolerance (`CheckCommands.tcl`,
//! `depsilon`), and the trailing digits of the 17-significant-digit
//! `checklength` constants follow the quadrature of whoever integrates
//! them (OCCT's `GCPnts_AbscissaPoint` vs the ocad carriers' exact
//! analytic / per-span Simpson). The report splits mismatches so
//! kernel-side rounding bugs surface separately from inherent
//! trailing-digit divergence.

use std::path::Path;

use ocad_draw::corpus::{run_corpus_case_epilogued, skip_kind, tests_root};
use ocad_draw::props::{occt_double, occt_double_17};

/// One literal numeric expectation parsed from a case script.
enum Expectation {
    /// `checkprops <shape> -<kind> <const>` — measured by
    /// `sprops|lprops|vprops`, printed through the 6-digit `Mass :` line.
    Props {
        shape: String,
        kind: char,
        constant: String,
    },
    /// `checklength <shape> -l <const>` — measured by `length`, printed
    /// through the 17-digit `The length <shape> is` line.
    Length { shape: String, constant: String },
}

impl Expectation {
    /// The constant normalized through the printer its consumer reads.
    fn normalized(&self) -> String {
        match self {
            Expectation::Props { constant, .. } => normalized_6(constant),
            Expectation::Length { constant, .. } => normalized_17(constant),
        }
    }

    fn label(&self) -> &'static str {
        match self {
            Expectation::Props { .. } => "props",
            Expectation::Length { .. } => "length",
        }
    }

    /// The epilogue measurement this expectation re-runs after the case.
    /// The `catch` keeps an errored measurement from aborting the run; a
    /// failed measurement simply leaves no marker and the expectation
    /// reports unmet.
    fn epilogue_line(&self) -> String {
        match self {
            Expectation::Props { shape, kind, .. } => format!(
                "catch {{puts \"@ALIGNPROPS {} {} [{} {} 1.0e-4]\"}}\n",
                shape,
                kind,
                match kind {
                    'l' => "lprops",
                    'v' => "vprops",
                    _ => "sprops",
                },
                shape
            ),
            Expectation::Length { shape, .. } => {
                format!(
                    "catch {{puts \"@ALIGNLEN {} [length {} 1.0e-4]\"}}\n",
                    shape, shape
                )
            }
        }
    }
}

/// Parses the literal `-<letter> <number>` out of a checkprops invocation's
/// argument list. Variable/expr forms (`$x`, `[...]`, `-equal`, `-deps`)
/// never match, and that is correct: they carry no literal constant.
fn parse_props_line(shape: &str, rest: &str) -> Option<Expectation> {
    if rest.contains("-equal") || rest.contains('$') || rest.contains('[') {
        return None;
    }
    let bytes = rest.as_bytes();
    for i in 0..bytes.len().saturating_sub(2) {
        if bytes[i] == b'-' && matches!(bytes[i + 1], b's' | b'l' | b'v') && bytes[i + 2] == b' ' {
            let token = rest[i + 2..].split_whitespace().next()?;
            if token.parse::<f64>().is_ok() {
                return Some(Expectation::Props {
                    shape: shape.to_string(),
                    kind: bytes[i + 1] as char,
                    constant: token.to_string(),
                });
            }
        }
    }
    None
}

/// The literal numeric expectations of one case script, in file order.
fn expectations(text: &str) -> Vec<Expectation> {
    let mut out = Vec::new();
    for line in text.lines() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("checkprops ") {
            let Some(shape) = rest.split_whitespace().next() else {
                continue;
            };
            if let Some(expectation) = parse_props_line(shape, &rest[shape.len()..]) {
                out.push(expectation);
            }
        } else if let Some(rest) = trimmed.strip_prefix("checklength ") {
            if rest.contains('$') || rest.contains('[') || rest.contains("-equal") {
                continue;
            }
            let mut parts = rest.split_whitespace();
            let shape = parts.next().unwrap_or("");
            while let Some(token) = parts.next() {
                if token == "-l" {
                    if let Some(constant) = parts.next() {
                        if constant.parse::<f64>().is_ok() {
                            out.push(Expectation::Length {
                                shape: shape.to_string(),
                                constant: constant.to_string(),
                            });
                        }
                    }
                    break;
                }
            }
        }
    }
    out
}

/// A script constant normalized through the printer its consumer reads:
/// `checkprops` reads the 6-digit stream, `checklength` the 17-digit one.
fn normalized_6(constant: &str) -> String {
    constant
        .parse::<f64>()
        .map(occt_double)
        .unwrap_or_else(|_| constant.to_string())
}

fn normalized_17(constant: &str) -> String {
    constant
        .parse::<f64>()
        .map(occt_double_17)
        .unwrap_or_else(|_| constant.to_string())
}

/// One comparison outcome.
struct Outcome {
    expected: String,
    ours: String,
    rel_diff: f64,
    common_prefix: usize,
}

fn compare(expectation: &Expectation, ours: &str) -> Outcome {
    let expected = expectation.normalized();
    let expected_value = expected.parse::<f64>().unwrap_or(f64::NAN);
    let ours_value = ours.parse::<f64>().unwrap_or(f64::NAN);
    let rel_diff = if expected_value != 0.0 && ours_value.is_finite() {
        ((ours_value - expected_value) / expected_value).abs()
    } else {
        f64::NAN
    };
    let common_prefix = expected
        .bytes()
        .zip(ours.bytes())
        .take_while(|(a, b)| a == b)
        .count();
    Outcome {
        expected,
        ours: ours.to_string(),
        rel_diff,
        common_prefix,
    }
}

/// Lists one grid's cases the way the corpus sweep does (scaffolding and
/// control files out).
fn list_cases(root: &Path, group: &str, grid: &str) -> Vec<String> {
    let dir = root.join(group).join(grid);
    let Ok(entries) = std::fs::read_dir(&dir) else {
        return Vec::new();
    };
    entries
        .flatten()
        .filter(|e| e.path().is_file())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|n| {
            n != "parse.rules"
                && n != "grids.list"
                && n != "begin"
                && n != "end"
                && n != "cases.list"
        })
        .collect()
}

/// The alignment ledger over one grid.
struct GridStats {
    run: usize,
    skipped: [usize; 3],
    aligned: usize,
    mismatch: usize,
    unmet: usize,
    mismatches: Vec<String>,
}

/// The marker values the epilogue printed, keyed `shape kind` / `shape`.
fn marker_values(lines: &[&str]) -> (Vec<String>, Vec<String>) {
    let mut props: Vec<String> = Vec::new();
    let mut lengths: Vec<String> = Vec::new();
    let mut i = 0;
    while i < lines.len() {
        if let Some(rest) = lines[i].strip_prefix("@ALIGNPROPS ") {
            // The props report is multi-line; the Mass line follows inside
            // the same marker block, before the next marker.
            let mut block = String::new();
            i += 1;
            while i < lines.len() && !lines[i].starts_with("@ALIGN") {
                block.push_str(lines[i]);
                block.push('\n');
                i += 1;
            }
            let value = block
                .lines()
                .find_map(|l| l.split_once("Mass"))
                .and_then(|(_, rest)| rest.split_once(':'))
                .and_then(|(_, rest)| rest.split_whitespace().next());
            let _ = rest;
            props.push(value.unwrap_or_default().to_string());
        } else if let Some(rest) = lines[i].strip_prefix("@ALIGNLEN ") {
            // The `length` result prints the whole "The length <s> is <v>"
            // line; the value is what checklength's regexp reads.
            let value = rest
                .split_once(" is ")
                .map(|(_, value)| value.trim().to_string())
                .unwrap_or_default();
            lengths.push(value);
            i += 1;
        } else {
            i += 1;
        }
    }
    (props, lengths)
}

fn align_grid(root: &Path, group: &str, grid: &str) -> GridStats {
    let mut stats = GridStats {
        run: 0,
        skipped: [0; 3],
        aligned: 0,
        mismatch: 0,
        unmet: 0,
        mismatches: Vec::new(),
    };
    for case in list_cases(root, group, grid) {
        let case_path = root.join(group).join(grid).join(&case);
        let Ok(text) = std::fs::read_to_string(&case_path) else {
            continue;
        };
        let expectations = expectations(&text);
        if expectations.is_empty() {
            continue;
        }
        let epilogue: String = expectations.iter().map(|e| e.epilogue_line()).collect();
        let (wrapper, report) = run_corpus_case_epilogued(root, group, grid, &case, &epilogue);
        let _ = std::fs::remove_file(wrapper);
        let stdout = report.stdout.clone();
        if let Some(kind) = skip_kind(&report) {
            let slot = match kind.label() {
                "command" => 0,
                "data" => 1,
                _ => 2,
            };
            stats.skipped[slot] += 1;
            continue;
        }
        stats.run += 1;
        let (props_values, length_values) = marker_values(&stdout.lines().collect::<Vec<_>>());
        let mut props_cursor = 0usize;
        let mut length_cursor = 0usize;
        for expectation in &expectations {
            let ours = match expectation {
                Expectation::Props { .. } => {
                    let value = props_values.get(props_cursor).cloned();
                    props_cursor += 1;
                    value.filter(|value| !value.is_empty())
                }
                Expectation::Length { .. } => {
                    let value = length_values.get(length_cursor).cloned();
                    length_cursor += 1;
                    value.filter(|value| !value.is_empty())
                }
            };
            let Some(ours) = ours else {
                stats.unmet += 1;
                continue;
            };
            let outcome = compare(expectation, &ours);
            if outcome.expected == outcome.ours {
                stats.aligned += 1;
            } else {
                stats.mismatch += 1;
                stats.mismatches.push(format!(
                    "{group}/{grid}/{case} {} expected {} ours {} rel {:.1e} prefix {}",
                    expectation.label(),
                    outcome.expected,
                    outcome.ours,
                    outcome.rel_diff,
                    outcome.common_prefix
                ));
            }
        }
    }
    stats
}

pub fn cmd_align_props(rest: &[String]) -> Result<(), String> {
    let Some(root) = tests_root() else {
        return Err("no OCCT test corpus; set OCCT_SRC_ROOT to the OCCT source root".into());
    };
    let groups: Vec<String> = match rest.first().map(String::as_str) {
        Some(group) => vec![group.to_string()],
        None => vec!["geometry".to_string(), "boolean".to_string()],
    };
    let only_grid = rest.get(1);

    let mut totals = GridStats {
        run: 0,
        skipped: [0; 3],
        aligned: 0,
        mismatch: 0,
        unmet: 0,
        mismatches: Vec::new(),
    };
    for group in &groups {
        let group_dir = root.join(group);
        let grids: Vec<String> = match only_grid {
            Some(grid) => vec![grid.clone()],
            None => {
                let Ok(entries) = std::fs::read_dir(&group_dir) else {
                    return Err(format!("no such group {group:?}"));
                };
                let mut grids: Vec<String> = entries
                    .flatten()
                    .filter(|e| e.path().is_dir())
                    .map(|e| e.file_name().to_string_lossy().into_owned())
                    .collect();
                grids.sort();
                grids
            }
        };
        for grid in &grids {
            let stats = align_grid(&root, group, grid);
            println!(
                "{group}/{grid}: run {} skipped {} (c={} d={} v={}) expectations aligned {} mismatch {} unmet {}",
                stats.run,
                stats.skipped.iter().sum::<usize>(),
                stats.skipped[0],
                stats.skipped[1],
                stats.skipped[2],
                stats.aligned,
                stats.mismatch,
                stats.unmet,
            );
            totals.run += stats.run;
            for slot in 0..3 {
                totals.skipped[slot] += stats.skipped[slot];
            }
            totals.aligned += stats.aligned;
            totals.mismatch += stats.mismatch;
            totals.unmet += stats.unmet;
            totals.mismatches.extend(stats.mismatches);
        }
    }
    let expectations = totals.aligned + totals.mismatch + totals.unmet;
    println!(
        "== summary ==\ncases: run {} skipped {} (command={} data={} viewer={})\nexpectations: {} aligned {} ({:.1}%) mismatch {} unmet {}",
        totals.run,
        totals.skipped.iter().sum::<usize>(),
        totals.skipped[0],
        totals.skipped[1],
        totals.skipped[2],
        expectations,
        totals.aligned,
        if expectations > 0 {
            100.0 * totals.aligned as f64 / expectations as f64
        } else {
            0.0
        },
        totals.mismatch,
        totals.unmet,
    );
    let cap = 100.min(totals.mismatches.len());
    if cap > 0 {
        println!(
            "== mismatches (showing {cap} of {}) ==",
            totals.mismatches.len()
        );
        for line in totals.mismatches.iter().take(cap) {
            println!("{line}");
        }
    }
    Ok(())
}
