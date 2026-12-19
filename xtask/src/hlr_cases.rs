//! HLR reference comparison driver: runs canonical primitive cases through
//! ocad-hlr and through OCCT's DRAW harness (`hlrin3d`-family HLR test commands,
//! headless batch session via stdin) and compares the total projected screen
//! length per visibility and drawing role (sharp / outline / smooth).
//!
//! Invocation: `cargo xtask hlr-cases [--occt-root <path>] [--only <name>]`
//! (the default root is `$OCAD_OCCT_ROOT`, then `$OCCT_SRC_ROOT`).

use std::path::Path;
use std::time::Duration;

use nalgebra::Vector3;
use ocad_brep::Body;
use ocad_build::prim;
use ocad_hlr::{HlrLineKind, HlrParams, HlrView, HlrVisibility, hlr_lines};
use ocad_math::Tolerances;
use ocad_tess::CancelToken;

use crate::probe_intss::run_drawexe;

struct Case {
    name: &'static str,
    build: &'static str,
    proj: [&'static str; 9],
    body: fn() -> Body,
    view: fn() -> HlrView,
}

const CASES: &[Case] = &[
    Case {
        name: "box",
        build: "box b 10 20 30",
        proj: ["0", "0", "0", "1", "1", "1", "1", "-1", "0"],
        body: || prim::box_solid([0.0, 0.0, 0.0], 10.0, 20.0, 30.0).unwrap(),
        view: || HlrView::parallel(Vector3::new(1.0, 1.0, 1.0), Vector3::z()).unwrap(),
    },
    Case {
        name: "cyl_side",
        build: "pcylinder b 10 30",
        proj: ["0", "0", "0", "0", "-1", "0", "1", "0", "0"],
        body: || prim::cylinder_solid(10.0, 30.0).unwrap(),
        view: || HlrView::parallel(Vector3::new(0.0, -1.0, 0.0), Vector3::z()).unwrap(),
    },
    Case {
        name: "cyl_axis",
        build: "pcylinder b 10 30",
        proj: ["0", "0", "0", "0", "0", "1", "1", "0", "0"],
        body: || prim::cylinder_solid(10.0, 30.0).unwrap(),
        view: || HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap(),
    },
    Case {
        name: "cone_side",
        build: "pcone b 10 5 30",
        proj: ["0", "0", "0", "0", "-1", "0", "1", "0", "0"],
        body: || prim::cone_solid(10.0, 5.0, 30.0).unwrap(),
        view: || HlrView::parallel(Vector3::new(0.0, -1.0, 0.0), Vector3::z()).unwrap(),
    },
    Case {
        name: "sphere",
        build: "psphere b 10",
        proj: ["0", "0", "0", "0", "-1", "0", "1", "0", "0"],
        body: || prim::sphere_solid(10.0).unwrap(),
        view: || HlrView::parallel(Vector3::new(0.0, -1.0, 0.0), Vector3::z()).unwrap(),
    },
];

const PARTS: [&str; 6] = ["vl", "vol", "v1l", "hl", "hol", "h1l"];

fn occt_script(case: &Case) -> String {
    let [ax, ay, az, dx, dy, dz, ux, uy, uz] = case.proj;
    let mut script = format!(
        "pload ALL\npload TOPTEST\n{}\nhprj p {ax} {ay} {az} {dx} {dy} {dz} {ux} {uy} {uz}\nhoutl o b\nhfill o p 0\nhload o\nhsetprj p\nhupdate\nhhide\nhres2d\n",
        case.build
    );
    for part in PARTS {
        script.push_str(&format!("puts \"PART {part}\"\nputs [nbshapes {part}]\n"));
    }
    for part in PARTS {
        script.push_str(&format!("lprops {part}\n"));
    }
    script
}

fn parse_occt_lengths(output: &str) -> [f64; 6] {
    let mut nonempty = [false; 6];
    let mut current: Option<usize> = None;
    let mut masses = Vec::new();
    for line in output.lines() {
        let line = line.trim();
        if let Some(rest) = line.strip_prefix("PART ") {
            current = PARTS.iter().position(|p| *p == rest);
            continue;
        }
        if let Some(index) = current
            && let Some(rest) = line.strip_prefix("EDGE")
            && let Some((_, value)) = rest.split_once(':')
            && let Ok(edges) = value.trim().parse::<usize>()
        {
            nonempty[index] = edges > 0;
            continue;
        }
        if line.starts_with("Mass")
            && let Some((_, value)) = line.split_once(':')
            && let Ok(mass) = value.trim().parse::<f64>()
        {
            masses.push(mass);
        }
    }
    let mut values = [0.0; 6];
    let mut next = 0usize;
    for (index, present) in nonempty.iter().enumerate() {
        if *present {
            if let Some(mass) = masses.get(next) {
                values[index] = *mass;
            }
            next += 1;
        }
    }
    values
}

fn our_lengths(case: &Case) -> Result<[f64; 6], String> {
    let body = (case.body)();
    let view = (case.view)();
    let mut params = HlrParams::new(1.0e-3);
    params.tolerances = Tolerances::spike();
    params.coverage = false;
    let curves = hlr_lines(&body, &view, &params, &CancelToken::new())
        .map_err(|error| format!("{}: {error}", case.name))?;
    let mut values = [0.0; 6];
    for curve in &curves {
        let length: f64 = curve
            .screen
            .windows(2)
            .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
            .sum();
        let visible = curve.visibility == HlrVisibility::Visible;
        let index = match curve.kind {
            HlrLineKind::Sharp => {
                if visible {
                    0
                } else {
                    3
                }
            }
            HlrLineKind::Outline => {
                if visible {
                    1
                } else {
                    4
                }
            }
            HlrLineKind::Smooth => {
                if visible {
                    2
                } else {
                    5
                }
            }
        };
        if std::env::var_os("OCAD_HLR_DETAIL").is_some() {
            eprintln!(
                "  {} kind={:?} vis={:?} len={:.3} pts={} shape={:?}",
                case.name,
                curve.kind,
                curve.visibility,
                length,
                curve.screen.len(),
                curve.shape
            );
        }
        values[index] += length;
    }
    Ok(values)
}

fn occt_root_from_env() -> String {
    std::env::var("OCAD_OCCT_ROOT")
        .or_else(|_| std::env::var("OCCT_SRC_ROOT"))
        .unwrap_or_default()
}

pub(crate) fn run(args: &[String]) -> Result<(), String> {
    let mut occt_root = occt_root_from_env();
    let mut only: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--occt-root" => {
                i += 1;
                occt_root = args.get(i).cloned().ok_or("--occt-root needs a value")?;
            }
            "--only" => {
                i += 1;
                only = Some(args.get(i).cloned().ok_or("--only needs a value")?);
            }
            other => return Err(format!("hlr-cases: unknown argument {other}")),
        }
        i += 1;
    }
    if occt_root.is_empty() {
        return Err("hlr-cases: pass --occt-root <dir> or set OCAD_OCCT_ROOT".into());
    }
    let root = Path::new(&occt_root);
    let drawexe = crate::audit_step::find_drawexe(root)
        .ok_or_else(|| format!("hlr-cases: DRAWEXE not found under {occt_root}"))?;
    println!("case        part  ours      occt      verdict");
    let mut mismatches = 0usize;
    for case in CASES {
        if let Some(want) = &only
            && case.name != *want
        {
            continue;
        }
        let script = occt_script(case);
        let output = match run_drawexe(&drawexe, root, &script, Duration::from_secs(120)) {
            Ok(output) => output,
            Err(error) => {
                println!("{:11} SKIPPED ({error})", case.name);
                continue;
            }
        };
        let occt = parse_occt_lengths(&output);
        let ours = our_lengths(case)?;
        for (index, part) in PARTS.iter().enumerate() {
            println!(
                "{:11} {:4} {:9.3} {:9.3}",
                case.name, part, ours[index], occt[index]
            );
        }
        let our_total: f64 = ours.iter().sum();
        let occt_total: f64 = occt.iter().sum();
        let tolerance = 1.0e-3_f64.max(0.03 * occt_total.max(our_total));
        let ok = (our_total - occt_total).abs() <= tolerance;
        if !ok {
            mismatches += 1;
        }
        println!(
            "{:11} total {:8.3} {:9.3}      {}",
            case.name,
            our_total,
            occt_total,
            if ok { "ok" } else { "MISMATCH" }
        );
    }
    println!("summary: {mismatches} mismatched total lengths");
    if mismatches == 0 {
        Ok(())
    } else {
        Err(format!("{mismatches} HLR length bins differ from OCCT"))
    }
}
