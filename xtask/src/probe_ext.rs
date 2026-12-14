//! Extrema truth probe (the DRAWEXE oracle, mirroring `probe-intss`):
//! runs representative extcc, extcs, and extss specimens through DRAWEXE,
//! extracts the reference return message, parallel flag/distance, solution
//! count, per-solution segment lengths and endpoints via `puts` markers,
//! and writes JSON files under `temp/ext-truth/`.
//!
//! Invocation: `cargo xtask probe-ext [--occt-root <path>] [--only <name>] [--timeout <secs>]`

use std::path::{Path, PathBuf};

use crate::probe_intss::{dataset_root, run_drawexe};

struct Specimen {
    name: &'static str,
    /// Optional dataset files restored as `e1`, `e2` (then `mkcurve c1 e1; mkcurve c2 e2`).
    files: Option<(&'static str, &'static str)>,
    /// Inline DRAW setup commands executed before the query.
    setup: &'static str,
    /// Arguments passed to `extrema <a1> <a2>`.
    query: (&'static str, &'static str),
}

const SPECIMENS: &[Specimen] = &[
    Specimen {
        name: "extcc_bug26269_1",
        files: None,
        setup: "line l1 0 0 0 1 0 0\nline l2 2 2 0 1 0 0\ntrim l1 l1 0 1\ntrim l2 l2 0 1\n",
        query: ("l1", "l2"),
    },
    Specimen {
        name: "extcc_bug26269_2",
        files: None,
        setup: "circle c1 0 0 0 10\ncircle c2 0 0 0 5\ntrim c1 c1 0 1\ntrim c2 c2 3 4\n",
        query: ("c1", "c2"),
    },
    Specimen {
        name: "extcc_bug29712_2",
        files: None,
        setup: "bsplinecurve c1 1 2 0 2 1 2 0 0 0 1 1 0 0 1\nbsplinecurve c2 1 2 0 2 1 2 3 4 0 1 4 4 0 1\n",
        query: ("c1", "c2"),
    },
    Specimen {
        name: "extcc_bug29712_10",
        files: None,
        setup: "line c1 1 0 0 0 0 1\nline c2 5 0 0 0 0 1\ntrim c1 c1 -1.0e100 5\ntrim c2 c2 5 20\n",
        query: ("c1", "c2"),
    },
    Specimen {
        name: "extcc_bug29712_34_fwd",
        files: None,
        setup: "circle c1 0 0 0 0 0 1 100\ncircle c2 0 0 0 0 0 1 50\ntrim c1 c1 0 pi\ntrim c2 c2 -2.0 0.0\n",
        query: ("c1", "c2"),
    },
    Specimen {
        name: "extcc_bug29712_34_rev",
        files: None,
        setup: "circle c1 0 0 0 0 0 1 100\ncircle c2 0 0 0 0 0 1 50\ntrim c1 c1 0 pi\ntrim c2 c2 -2.0 0.0\n",
        query: ("c2", "c1"),
    },
    Specimen {
        name: "extcc_bug29712_35",
        files: None,
        setup: "circle c1 0 0 0 0 0 1 100\ncircle c2 0 0 0 0 0 1 50\ntrim c1 c1 0 pi\ntrim c2 c2 pi 2*pi\n",
        query: ("c1", "c2"),
    },
    Specimen {
        name: "extcc_bug29712_37",
        files: None,
        setup: "circle c1 0 0 0 0 0 1 100\nlmirror c1 0 0 0 1 0 0\ncircle c2 0 0 0 0 0 1 50\ntrim c1 c1 3 6.5\ntrim c2 c2 4 6\n",
        query: ("c1", "c2"),
    },
    Specimen {
        name: "extcc_bug29712_38",
        files: None,
        setup: "circle c1 0 0 0 0 0 1 100\nlmirror c1 0 0 0 1 0 0\ncircle c2 0 0 0 0 0 1 50\ntrim c1 c1 0 4\ntrim c2 c2 4 6\n",
        query: ("c1", "c2"),
    },
    Specimen {
        name: "extcc_bug29712_41",
        files: None,
        setup: "circle c1 0 0 0 0 0 1 5\nline c2 0 0 0 0 0 1\ntrim c2 c2 3e-8 1\n",
        query: ("c1", "c2"),
    },
    Specimen {
        name: "extcc_bug29712_42",
        files: None,
        setup: "circle c1 0 0 0 0 0 1 5\nline c2 0 0 0 0 0 1\ntrim c2 c2 2e-7 1\n",
        query: ("c1", "c2"),
    },
    Specimen {
        name: "extcc_bug29858_01",
        files: Some(("bug29858_01_e1.brep", "bug29858_01_e2.brep")),
        setup: "",
        query: ("c1", "c2"),
    },
    Specimen {
        name: "extcc_bug29858_02",
        files: Some(("bug29858_02_e1.brep", "bug29858_02_e2.brep")),
        setup: "",
        query: ("c1", "c2"),
    },
    Specimen {
        name: "extcc_bug29858_03",
        files: Some(("bug29858_03_e1.brep", "bug29858_03_e2.brep")),
        setup: "",
        query: ("c1", "c2"),
    },
    Specimen {
        name: "extcc_bug29858_04",
        files: Some(("bug29858_04_e1.brep", "bug29858_04_e2.brep")),
        setup: "",
        query: ("c1", "c2"),
    },
    Specimen {
        name: "extcs_bug29426_1",
        files: None,
        setup: "circle c 3.59679185933224e-016 11.6635040382361 -3.23970209548358 -3.67401855705945e-017 -0.943656647634893 0.330926172090505 -2.2723161366922e-016 0.330926172090505 0.943656647634893 1.30000000000039\nsphere s 0 2.425 0 0 1 0 1 -0 0 9.876\n",
        query: ("c", "s"),
    },
    Specimen {
        name: "extcs_bug29426_2",
        files: None,
        setup: "circle c 3.53600008984273e-016 11.5073628633636 -3.18494573739955 -3.67401855705945e-017 -0.943656647634893 0.330926172090505 -2.2723161366922e-016 0.330926172090505 0.943656647634893 1.30000000000039\nsphere s 0 2.425 0 0 1 0 1 -0 0 9.712\n",
        query: ("c", "s"),
    },
    Specimen {
        name: "extcs_circ_sph_parallel",
        files: None,
        setup: "sphere s 0 0 0 10\ncircle c 0 0 4 0 0 1 6\n",
        query: ("c", "s"),
    },
    Specimen {
        name: "extcs_circ_sph_inter",
        files: None,
        setup: "sphere s 0 0 0 10\ncircle c 10 0 0 0 0 1 4\n",
        query: ("c", "s"),
    },
    Specimen {
        name: "extcs_circ_sph_nointer",
        files: None,
        setup: "sphere s 0 0 0 10\ncircle c 20 0 0 0 0 1 4\n",
        query: ("c", "s"),
    },
    Specimen {
        name: "extcs_circ_sph_touch",
        files: None,
        setup: "sphere s 0 0 0 10\ncircle c 14 0 0 0 0 1 4\n",
        query: ("c", "s"),
    },
    Specimen {
        name: "extss_bug29712_44_s1s1",
        files: None,
        setup: "plane s1 0 0 0 0 0 1\nplane s2 0 0 10 0 0 1\n",
        query: ("s1", "s1"),
    },
    Specimen {
        name: "extss_bug29712_44_s1s2",
        files: None,
        setup: "plane s1 0 0 0 0 0 1\nplane s2 0 0 10 0 0 1\n",
        query: ("s1", "s2"),
    },
];

#[derive(serde::Serialize)]
struct Truth {
    specimen: &'static str,
    raw: String,
    is_parallel: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    parallel_distance: Option<f64>,
    no_solutions: bool,
    solutions: Vec<SolutionTruth>,
}

#[derive(serde::Serialize)]
struct SolutionTruth {
    index: usize,
    distance: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    p1: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    p2: Option<[f64; 3]>,
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut occt_root = std::env::var("OCCT_SRC_ROOT").unwrap_or_default();
    let mut only: Option<String> = None;
    let mut timeout_secs: u64 = 30;
    let mut rest = args.iter();
    while let Some(arg) = rest.next() {
        if arg == "--occt-root" {
            occt_root = rest.next().cloned().unwrap_or_default();
        } else if arg == "--only" {
            only = rest.next().cloned();
        } else if arg == "--timeout" {
            timeout_secs = rest
                .next()
                .and_then(|v| v.parse::<u64>().ok())
                .unwrap_or(30);
        }
    }
    if occt_root.is_empty() {
        return Err("probe-ext: set OCCT_SRC_ROOT or pass --occt-root".to_string());
    }
    let Some(drawexe) = crate::audit_step::find_drawexe(Path::new(&occt_root)) else {
        return Err("probe-ext: no DRAWEXE under the OCCT root".to_string());
    };
    let dataset = dataset_root();
    let dir = PathBuf::from("temp/ext-truth");
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;

    for spec in SPECIMENS {
        if let Some(want) = &only {
            if !spec.name.contains(want.as_str()) {
                continue;
            }
        }
        let mut script = String::from("pload ALL\n");
        if let Some((fa, fb)) = spec.files {
            let find = |name: &str| -> Option<PathBuf> {
                for sub in ["", "brep", "geom"] {
                    let cand = dataset.join(sub).join(name);
                    if cand.is_file() {
                        return Some(cand);
                    }
                }
                None
            };
            let pa = find(fa).ok_or_else(|| format!("probe-ext: {fa} not in dataset"))?;
            let pb = find(fb).ok_or_else(|| format!("probe-ext: {fb} not in dataset"))?;
            script.push_str(&format!(
                "restore [file join {}] e1\nrestore [file join {}] e2\nmkcurve c1 e1\nmkcurve c2 e2\n",
                pa.display(),
                pb.display()
            ));
        }
        script.push_str(spec.setup);
        script.push_str(&format!(
            "set _res [extrema {} {}]\n",
            spec.query.0, spec.query.1
        ));
        script.push_str("puts \"RAWBEGIN\"\nputs $_res\nputs \"RAWEND\"\n");
        script.push_str(
            "for {set _i 1} {$_i <= 64} {incr _i} {\n  set _n \"ext_${_i}\"\n  if {[isdraw $_n]} {\n    set _len [lindex [length $_n] end]\n    bounds $_n _u1 _u2\n    cvalue $_n [dval _u1] _x1 _y1 _z1\n    cvalue $_n [dval _u2] _x2 _y2 _z2\n    puts \"SEG:$_i:$_len:[dval _x1] [dval _y1] [dval _z1]:[dval _x2] [dval _y2] [dval _z2]\"\n  }\n}\nputs \"EXTEND\"\n",
        );

        let out = match run_drawexe(
            &drawexe,
            Path::new(&occt_root),
            &script,
            std::time::Duration::from_secs(timeout_secs),
        ) {
            Ok(out) => out,
            Err(e) => {
                println!("probe-ext: {} SKIPPED ({e})", spec.name);
                continue;
            }
        };

        let truth = parse_output(spec.name, &out);
        println!(
            "probe-ext: {} parallel={}({:?}) nosol={} sols={} raw={:?}",
            spec.name,
            truth.is_parallel,
            truth.parallel_distance,
            truth.no_solutions,
            truth.solutions.len(),
            truth.raw.trim()
        );
        let path = dir.join(format!("{}.json", spec.name));
        std::fs::write(
            &path,
            serde_json::to_string_pretty(&truth).map_err(|e| e.to_string())?,
        )
        .map_err(|e| e.to_string())?;
    }
    println!("probe-ext: specimen file(s) under temp/ext-truth/");
    Ok(())
}

fn parse_output(name: &'static str, out: &str) -> Truth {
    let mut raw = String::new();
    let mut in_raw = false;
    let mut solutions = Vec::new();
    for line in out.lines() {
        if line == "RAWBEGIN" {
            in_raw = true;
            continue;
        }
        if line == "RAWEND" {
            in_raw = false;
            continue;
        }
        if in_raw {
            if !raw.is_empty() {
                raw.push('\n');
            }
            raw.push_str(line);
            continue;
        }
        if let Some(rest) = line.strip_prefix("SEG:") {
            let parts: Vec<&str> = rest.split(':').collect();
            if parts.len() == 4 {
                if let (Ok(idx), Ok(dist)) = (parts[0].parse::<usize>(), parts[1].parse::<f64>()) {
                    let p1 = parse_triple(parts[2]);
                    let p2 = parse_triple(parts[3]);
                    solutions.push(SolutionTruth {
                        index: idx,
                        distance: dist,
                        p1,
                        p2,
                    });
                }
            }
        }
    }
    // Also capture zero-distance point solutions ("Extrema k is point : x y z").
    for line in raw.lines() {
        if let Some(rest) = line.strip_prefix("Extrema ") {
            if let Some((idx_s, coords)) = rest.split_once(" is point :") {
                if let Ok(idx) = idx_s.trim().parse::<usize>() {
                    if !solutions.iter().any(|s| s.index == idx) {
                        let p = parse_triple(coords.trim());
                        solutions.push(SolutionTruth {
                            index: idx,
                            distance: 0.0,
                            p1: p,
                            p2: p,
                        });
                    }
                }
            }
        }
    }
    solutions.sort_by_key(|s| s.index);

    let is_parallel = raw.contains("Infinite number of extremas");
    let parallel_distance = raw
        .split("distance =")
        .nth(1)
        .and_then(|s| s.split_whitespace().next())
        .and_then(|s| s.parse::<f64>().ok());
    let no_solutions = raw.contains("No solutions!");

    Truth {
        specimen: name,
        raw,
        is_parallel,
        parallel_distance,
        no_solutions,
        solutions,
    }
}

fn parse_triple(s: &str) -> Option<[f64; 3]> {
    let nums: Vec<f64> = s
        .split_whitespace()
        .filter_map(|w| w.parse::<f64>().ok())
        .collect();
    if nums.len() == 3 {
        Some([nums[0], nums[1], nums[2]])
    } else {
        None
    }
}
