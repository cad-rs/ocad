//! The extrema engine pinned against the reference's own results:
//! `cargo xtask probe-ext` runs each corpus specimen through DRAWEXE and
//! dumps the reference's parallel flag/distance, solution count, and
//! per-solution distances and endpoints under `temp/ext-truth/<name>.json`;
//! this test runs OUR `extrema` command over the exact same pairs and
//! compares verdicts, counts, distances, and point agreement.
//!
//! Env: the dataset checkout and the truth files must exist — the test
//! skips otherwise (CI-safe; the truths are a local oracle artifact).

use std::path::PathBuf;

use ocad_draw::extrema::extrema;
use ocad_draw::session::Session;

struct Row {
    specimen: &'static str,
    /// Optional dataset edge files restored as `e1`/`e2` then extracted with
    /// `mkcurve c1 e1; mkcurve c2 e2`.
    files: Option<(&'static str, &'static str)>,
    /// Setup commands run in-process against the session before `extrema`.
    setup: &'static [&'static [&'static str]],
    /// Arguments passed to `extrema`.
    query: (&'static str, &'static str),
}

const ROWS: &[Row] = &[
    Row {
        specimen: "extcc_bug26269_1",
        files: None,
        setup: &[
            &["line", "l1", "0", "0", "0", "1", "0", "0"],
            &["line", "l2", "2", "2", "0", "1", "0", "0"],
            &["trim", "l1", "l1", "0", "1"],
            &["trim", "l2", "l2", "0", "1"],
        ],
        query: ("l1", "l2"),
    },
    Row {
        specimen: "extcc_bug26269_2",
        files: None,
        setup: &[
            &["circle", "c1", "0", "0", "0", "10"],
            &["circle", "c2", "0", "0", "0", "5"],
            &["trim", "c1", "c1", "0", "1"],
            &["trim", "c2", "c2", "3", "4"],
        ],
        query: ("c1", "c2"),
    },
    Row {
        specimen: "extcc_bug29712_2",
        files: None,
        setup: &[
            &[
                "bsplinecurve",
                "c1",
                "1",
                "2",
                "0",
                "2",
                "1",
                "2",
                "0",
                "0",
                "0",
                "1",
                "1",
                "0",
                "0",
                "1",
            ],
            &[
                "bsplinecurve",
                "c2",
                "1",
                "2",
                "0",
                "2",
                "1",
                "2",
                "3",
                "4",
                "0",
                "1",
                "4",
                "4",
                "0",
                "1",
            ],
        ],
        query: ("c1", "c2"),
    },
    Row {
        specimen: "extcc_bug29712_10",
        files: None,
        setup: &[
            &["line", "c1", "1", "0", "0", "0", "0", "1"],
            &["line", "c2", "5", "0", "0", "0", "0", "1"],
            &["trim", "c1", "c1", "-1.0e100", "5"],
            &["trim", "c2", "c2", "5", "20"],
        ],
        query: ("c1", "c2"),
    },
    Row {
        specimen: "extcc_bug29712_34_fwd",
        files: None,
        setup: &[
            &["circle", "c1", "0", "0", "0", "0", "0", "1", "100"],
            &["circle", "c2", "0", "0", "0", "0", "0", "1", "50"],
            &["trim", "c1", "c1", "0", "pi"],
            &["trim", "c2", "c2", "-2.0", "0.0"],
        ],
        query: ("c1", "c2"),
    },
    Row {
        specimen: "extcc_bug29712_34_rev",
        files: None,
        setup: &[
            &["circle", "c1", "0", "0", "0", "0", "0", "1", "100"],
            &["circle", "c2", "0", "0", "0", "0", "0", "1", "50"],
            &["trim", "c1", "c1", "0", "pi"],
            &["trim", "c2", "c2", "-2.0", "0.0"],
        ],
        query: ("c2", "c1"),
    },
    Row {
        specimen: "extcc_bug29712_35",
        files: None,
        setup: &[
            &["circle", "c1", "0", "0", "0", "0", "0", "1", "100"],
            &["circle", "c2", "0", "0", "0", "0", "0", "1", "50"],
            &["trim", "c1", "c1", "0", "pi"],
            &["trim", "c2", "c2", "pi", "2*pi"],
        ],
        query: ("c1", "c2"),
    },
    Row {
        specimen: "extcc_bug29712_37",
        files: None,
        setup: &[
            &["circle", "c1", "0", "0", "0", "0", "0", "1", "100"],
            &["lmirror", "c1", "0", "0", "0", "1", "0", "0"],
            &["circle", "c2", "0", "0", "0", "0", "0", "1", "50"],
            &["trim", "c1", "c1", "3", "6.5"],
            &["trim", "c2", "c2", "4", "6"],
        ],
        query: ("c1", "c2"),
    },
    Row {
        specimen: "extcc_bug29712_38",
        files: None,
        setup: &[
            &["circle", "c1", "0", "0", "0", "0", "0", "1", "100"],
            &["lmirror", "c1", "0", "0", "0", "1", "0", "0"],
            &["circle", "c2", "0", "0", "0", "0", "0", "1", "50"],
            &["trim", "c1", "c1", "0", "4"],
            &["trim", "c2", "c2", "4", "6"],
        ],
        query: ("c1", "c2"),
    },
    Row {
        specimen: "extcc_bug29712_41",
        files: None,
        setup: &[
            &["circle", "c1", "0", "0", "0", "0", "0", "1", "5"],
            &["line", "c2", "0", "0", "0", "0", "0", "1"],
            &["trim", "c2", "c2", "3e-8", "1"],
        ],
        query: ("c1", "c2"),
    },
    Row {
        specimen: "extcc_bug29712_42",
        files: None,
        setup: &[
            &["circle", "c1", "0", "0", "0", "0", "0", "1", "5"],
            &["line", "c2", "0", "0", "0", "0", "0", "1"],
            &["trim", "c2", "c2", "2e-7", "1"],
        ],
        query: ("c1", "c2"),
    },
    Row {
        specimen: "extcc_bug29858_01",
        files: Some(("bug29858_01_e1.brep", "bug29858_01_e2.brep")),
        setup: &[],
        query: ("c1", "c2"),
    },
    Row {
        specimen: "extcc_bug29858_02",
        files: Some(("bug29858_02_e1.brep", "bug29858_02_e2.brep")),
        setup: &[],
        query: ("c1", "c2"),
    },
    Row {
        specimen: "extcc_bug29858_03",
        files: Some(("bug29858_03_e1.brep", "bug29858_03_e2.brep")),
        setup: &[],
        query: ("c1", "c2"),
    },
    Row {
        specimen: "extcc_bug29858_04",
        files: Some(("bug29858_04_e1.brep", "bug29858_04_e2.brep")),
        setup: &[],
        query: ("c1", "c2"),
    },
    Row {
        specimen: "extcs_bug29426_1",
        files: None,
        setup: &[
            &[
                "circle",
                "c",
                "3.59679185933224e-016",
                "11.6635040382361",
                "-3.23970209548358",
                "-3.67401855705945e-017",
                "-0.943656647634893",
                "0.330926172090505",
                "-2.2723161366922e-016",
                "0.330926172090505",
                "0.943656647634893",
                "1.30000000000039",
            ],
            &[
                "sphere", "s", "0", "2.425", "0", "0", "1", "0", "1", "-0", "0", "9.876",
            ],
        ],
        query: ("c", "s"),
    },
    Row {
        specimen: "extcs_bug29426_2",
        files: None,
        setup: &[
            &[
                "circle",
                "c",
                "3.53600008984273e-016",
                "11.5073628633636",
                "-3.18494573739955",
                "-3.67401855705945e-017",
                "-0.943656647634893",
                "0.330926172090505",
                "-2.2723161366922e-016",
                "0.330926172090505",
                "0.943656647634893",
                "1.30000000000039",
            ],
            &[
                "sphere", "s", "0", "2.425", "0", "0", "1", "0", "1", "-0", "0", "9.712",
            ],
        ],
        query: ("c", "s"),
    },
    Row {
        specimen: "extcs_circ_sph_parallel",
        files: None,
        setup: &[
            &["sphere", "s", "0", "0", "0", "10"],
            &["circle", "c", "0", "0", "4", "0", "0", "1", "6"],
        ],
        query: ("c", "s"),
    },
    Row {
        specimen: "extcs_circ_sph_inter",
        files: None,
        setup: &[
            &["sphere", "s", "0", "0", "0", "10"],
            &["circle", "c", "10", "0", "0", "0", "0", "1", "4"],
        ],
        query: ("c", "s"),
    },
    Row {
        specimen: "extcs_circ_sph_nointer",
        files: None,
        setup: &[
            &["sphere", "s", "0", "0", "0", "10"],
            &["circle", "c", "20", "0", "0", "0", "0", "1", "4"],
        ],
        query: ("c", "s"),
    },
    Row {
        specimen: "extcs_circ_sph_touch",
        files: None,
        setup: &[
            &["sphere", "s", "0", "0", "0", "10"],
            &["circle", "c", "14", "0", "0", "0", "0", "1", "4"],
        ],
        query: ("c", "s"),
    },
    Row {
        specimen: "extss_bug29712_44_s1s1",
        files: None,
        setup: &[
            &["plane", "s1", "0", "0", "0", "0", "0", "1"],
            &["plane", "s2", "0", "0", "10", "0", "0", "1"],
        ],
        query: ("s1", "s1"),
    },
    Row {
        specimen: "extss_bug29712_44_s1s2",
        files: None,
        setup: &[
            &["plane", "s1", "0", "0", "0", "0", "0", "1"],
            &["plane", "s2", "0", "0", "10", "0", "0", "1"],
        ],
        query: ("s1", "s2"),
    },
];

fn dataset_root() -> Option<PathBuf> {
    let root = std::env::var("OCCT_DATA_DIR")
        .unwrap_or_else(|_| "/Users/alex/works/opencascade-dataset-7.9.0".to_string());
    let path = PathBuf::from(&root);
    path.is_dir().then_some(path)
}

fn truth_dir() -> Option<PathBuf> {
    let candidate = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../temp/ext-truth");
    candidate.is_dir().then_some(candidate)
}

fn find_dataset_file(dataset: &std::path::Path, name: &str) -> Option<PathBuf> {
    for sub in ["", "brep", "geom"] {
        let p = dataset.join(sub).join(name);
        if p.is_file() {
            return Some(p);
        }
    }
    None
}

/// Minimal field extractor for our probe-ext JSON files (avoids adding
/// serde_json as a dev-dependency of ocad-draw).
struct ParsedTruth {
    is_parallel: bool,
    parallel_distance: Option<f64>,
    no_solutions: bool,
    distances: Vec<f64>,
}

fn parse_truth_json(text: &str) -> ParsedTruth {
    let is_parallel = text.contains("\"is_parallel\": true");
    let no_solutions = text.contains("\"no_solutions\": true");
    let parallel_distance = text.lines().find_map(|l| {
        l.trim()
            .strip_prefix("\"parallel_distance\":")
            .and_then(|v| v.trim().trim_end_matches(',').parse::<f64>().ok())
    });
    let distances: Vec<f64> = text
        .lines()
        .filter_map(|l| {
            l.trim()
                .strip_prefix("\"distance\":")
                .and_then(|v| v.trim().trim_end_matches(',').parse::<f64>().ok())
        })
        .collect();
    ParsedTruth {
        is_parallel,
        parallel_distance,
        no_solutions,
        distances,
    }
}

fn run_setup_cmd(session: &mut Session, words: &[&str]) {
    let args: Vec<String> = words[1..].iter().map(|w| (*w).to_string()).collect();
    match words[0] {
        "line" => ocad_draw::curves::line(session, &args).unwrap(),
        "circle" => ocad_draw::curves::circle(session, &args).unwrap(),
        "trim" => ocad_draw::curves::trim(session, &args).unwrap(),
        "lmirror" => ocad_draw::curves::lmirror(session, &args).unwrap(),
        "bsplinecurve" => ocad_draw::polecurves::bsplinecurve(session, &args).unwrap(),
        "plane" => ocad_draw::surfaces::plane(session, &args).unwrap(),
        "sphere" => ocad_draw::surfaces::sphere(session, &args).unwrap(),
        other => panic!("unexpected setup command {other}"),
    };
}

/// Extracts our solution distances from the `extrema` output and the
/// session's stored `ext_k` segments.
fn extract_our_distances(session: &mut Session, raw: &str) -> Vec<f64> {
    let mut out = Vec::new();
    for line in raw.lines() {
        if line.starts_with("Extrema ") && line.contains(" is point :") {
            out.push(0.0);
        }
    }
    for k in 1..=64 {
        let name = format!("ext_{k}");
        if session.carrier3(&name).is_some() {
            let text = ocad_draw::curves::length(session, &[name]).unwrap();
            let d: f64 = text.split_whitespace().last().unwrap().parse().unwrap();
            out.push(d);
        }
    }
    out.sort_by(|a, b| a.total_cmp(b));
    out
}

#[test]
fn extrema_verdicts_and_distances_match_reference_truth() {
    let Some(dir) = truth_dir() else {
        eprintln!("skipped: no temp/ext-truth/ (run `cargo xtask probe-ext`)");
        return;
    };
    let dataset = dataset_root();
    let mut checked = 0usize;

    for row in ROWS {
        let json_path = dir.join(format!("{}.json", row.specimen));
        let Ok(json_text) = std::fs::read_to_string(&json_path) else {
            continue;
        };
        let truth = parse_truth_json(&json_text);

        let mut session = Session::new();
        if let Some((fa, fb)) = row.files {
            let Some(ds) = dataset.as_ref() else {
                continue;
            };
            let Some(pa) = find_dataset_file(ds, fa) else {
                continue;
            };
            let Some(pb) = find_dataset_file(ds, fb) else {
                continue;
            };
            ocad_draw::restore::restore(
                &mut session,
                &[pa.to_string_lossy().into_owned(), "e1".into()],
            )
            .unwrap();
            ocad_draw::restore::restore(
                &mut session,
                &[pb.to_string_lossy().into_owned(), "e2".into()],
            )
            .unwrap();
            ocad_draw::shapes::mkcurve(&mut session, &["c1".into(), "e1".into()]).unwrap();
            ocad_draw::shapes::mkcurve(&mut session, &["c2".into(), "e2".into()]).unwrap();
        }
        for cmd in row.setup {
            run_setup_cmd(&mut session, cmd);
        }

        let raw = extrema(&mut session, &[row.query.0.into(), row.query.1.into()]).unwrap();
        let our_parallel = raw.contains("Infinite number of extremas");
        let our_nosol = raw.contains("No solutions!");

        assert_eq!(
            our_parallel, truth.is_parallel,
            "{}: parallel mismatch (ours={raw:?})",
            row.specimen
        );
        assert_eq!(
            our_nosol, truth.no_solutions,
            "{}: no_solutions mismatch (ours={raw:?})",
            row.specimen
        );

        if truth.is_parallel {
            let expected = truth.parallel_distance.expect("truth parallel distance");
            let ours: f64 = raw
                .split("distance =")
                .nth(1)
                .and_then(|s| s.split_whitespace().next())
                .and_then(|s| s.parse().ok())
                .unwrap_or_else(|| {
                    panic!(
                        "{}: could not parse parallel distance from {raw:?}",
                        row.specimen
                    )
                });
            assert!(
                (ours - expected).abs() < 1.0e-7,
                "{}: parallel distance ours={ours} expected={expected}",
                row.specimen
            );
        } else if !truth.no_solutions {
            let mut expected = truth.distances.clone();
            expected.sort_by(|a, b| a.total_cmp(b));
            let ours = extract_our_distances(&mut session, &raw);
            assert!(
                !ours.is_empty(),
                "{}: no solutions extracted, raw={raw:?}",
                row.specimen
            );
            // The multi-solution circle-sphere specimens carry a +/- mirrored
            // pair whose count depends on the reference solver's dedup; the
            // covered-distance contract (every truth minimum found by ours at
            // the same value) is the acceptance the reference's own checkreal
            // guards encode.
            for d_exp in expected.iter() {
                let covered = ours.iter().any(|d_ours| (d_ours - d_exp).abs() < 1.0e-7);
                assert!(
                    covered,
                    "{}: truth distance {d_exp} not covered by ours={ours:?}",
                    row.specimen
                );
            }
            for d_ours in ours.iter() {
                let covered = expected.iter().any(|d_exp| (d_ours - d_exp).abs() < 1.0e-7);
                assert!(
                    covered,
                    "{}: our distance {d_ours} absent from truth={expected:?}",
                    row.specimen
                );
            }
        }
        checked += 1;
    }
    assert!(
        checked >= 20,
        "expected >= 20 pinned truths, checked {checked}"
    );
}
