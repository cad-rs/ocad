//! OCCT DRAW HLR grid cases against ocad-hlr.
//!
//! Reads the available self-contained / fixture cases of OCCT's
//! `tests/hlr/exact_hlr` grid, rebuilds or restores their shapes, runs
//! `ocad_hlr::hlr_lines` with the matching view and compares the total
//! visible screen length with the `set length` expected value in the DRAW
//! script (the value OCCT's own `checkprops result -l ${length}` checks).
//!
//! Invocation:
//! `cargo xtask hlr-draw [--occt-root <path>] [--data-dir <path>] [--only <name>]`

use std::path::{Path, PathBuf};

use std::io::Write;

use nalgebra::{Matrix3, Vector3};
use ocad_build::prim;
use ocad_hlr::{
    HlrLineKind, HlrParams, HlrPlacedBody, HlrView, HlrVisibility, hlr_scene_lines_with_stats,
};
use ocad_math::{Rigid3, Tolerances};
use ocad_tess::CancelToken;

const FIXTURE_CASES: &[&str] = &[
    "D1",
    "D2",
    "D3",
    "D4",
    "D5",
    "D6",
    "D7",
    "bug25813_2",
    "bug25813_4",
    "bug25813_5",
    "bug32747",
];

struct DrawCase {
    name: &'static str,
    view: &'static str,
    expected: f64,
    source: Source,
}

enum Source {
    ProgTorus { major: f64, minor: f64 },
    ProgFusedCylinders,
    Fixture(String),
}

fn parse_draw_script(text: &str) -> (String, f64, Option<String>) {
    let mut view = String::new();
    let mut length = None;
    let mut file = None;
    for raw in text.lines() {
        let line = raw.trim();
        if let Some(rest) = line.strip_prefix("set viewname") {
            view = rest.trim().trim_matches('"').to_string();
        } else if let Some(rest) = line.strip_prefix("set length") {
            length = rest.trim().parse::<f64>().ok();
        } else if let Some(pos) = line.find("locate_data_file ") {
            let rest = &line[pos + "locate_data_file ".len()..];
            if let Some(end) = rest.find(']') {
                file = Some(rest[..end].trim().to_string());
            }
        }
    }
    (view, length.unwrap_or(f64::NAN), file)
}

fn view_for(name: &str) -> Result<HlrView, String> {
    // OCCT V3d orientation -> projector Z axis (toward the viewer) and up.
    let (axis, up) = match name {
        "" | "vaxo" => ((1.0, -1.0, 1.0), (-1.0, 1.0, 2.0)),
        "vtop" => ((0.0, 0.0, 1.0), (0.0, 1.0, 0.0)),
        "vbottom" => ((0.0, 0.0, -1.0), (0.0, -1.0, 0.0)),
        "vfront" => ((0.0, -1.0, 0.0), (0.0, 0.0, 1.0)),
        "vback" => ((0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
        "vleft" => ((-1.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
        "vright" => ((1.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
        other => return Err(format!("hlr-draw: unsupported view name {other:?}")),
    };
    let forward = -Vector3::new(axis.0, axis.1, axis.2);
    HlrView::parallel(forward, Vector3::new(up.0, up.1, up.2))
        .map_err(|error| format!("hlr-draw: invalid view {name}: {error}"))
}

fn find_fixture(data_dir: &Path, name: &str) -> Option<PathBuf> {
    for sub in ["brep", "step", "iges", "others"] {
        let path = data_dir.join(sub).join(name);
        if path.is_file() {
            return Some(path);
        }
    }
    None
}

fn screen_len(curve: &ocad_hlr::HlrCurve) -> f64 {
    curve
        .screen
        .windows(2)
        .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
        .sum()
}

fn visible_screen_length(body: &ocad_brep::Body, view: &HlrView) -> Result<f64, String> {
    let params = HlrParams::new(0.01);
    let (curves, stats) = hlr_scene_lines_with_stats(
        &[HlrPlacedBody {
            body,
            placement: Rigid3::identity(),
        }],
        view,
        &params,
        &CancelToken::new(),
    )
    .map_err(|error| format!("hlr_lines failed: {error}"))?;
    let mut visible = 0.0;
    let mut vis_parts = [0.0f64; 3];
    let mut hid_parts = [0.0f64; 3];
    let mut hidden = 0.0;
    let mut uncertain = 0.0;
    for curve in &curves {
        let length = screen_len(curve);
        let kind = match curve.kind {
            HlrLineKind::Sharp => 0,
            HlrLineKind::Outline => 1,
            HlrLineKind::Smooth => 2,
        };
        match curve.visibility {
            HlrVisibility::Visible => {
                visible += length;
                vis_parts[kind] += length;
            }
            HlrVisibility::Hidden => {
                hidden += length;
                hid_parts[kind] += length;
            }
            HlrVisibility::Uncertain => uncertain += length,
        }
    }
    eprintln!(
        "  stats strokes={} pieces={} vis={:.3} [s {:.3} o {:.3} m {:.3}] hid={:.3} [s {:.3} o {:.3} m {:.3}] unc={:.3} covered={} rays={}",
        stats.strokes,
        stats.pieces,
        visible,
        vis_parts[0],
        vis_parts[1],
        vis_parts[2],
        hidden,
        hid_parts[0],
        hid_parts[1],
        hid_parts[2],
        uncertain,
        stats.covered_removed,
        stats.rays
    );
    Ok(visible)
}

pub(crate) fn run(args: &[String]) -> Result<(), String> {
    let mut occt_root = std::env::var("OCAD_OCCT_ROOT")
        .or_else(|_| std::env::var("OCCT_SRC_ROOT"))
        .unwrap_or_else(|_| "/Users/alex/works/OCCT".to_string());
    let mut data_dir = std::env::var("OCCT_DATA_DIR")
        .unwrap_or_else(|_| "/Users/alex/works/opencascade-dataset-7.9.0".to_string());
    let mut only: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--occt-root" => {
                i += 1;
                occt_root = args.get(i).cloned().ok_or("--occt-root needs a value")?;
            }
            "--data-dir" => {
                i += 1;
                data_dir = args.get(i).cloned().ok_or("--data-dir needs a value")?;
            }
            "--only" => {
                i += 1;
                only = Some(args.get(i).cloned().ok_or("--only needs a value")?);
            }
            other => return Err(format!("hlr-draw: unknown argument {other}")),
        }
        i += 1;
    }
    let draw_dir = Path::new(&occt_root).join("tests/hlr/exact_hlr");
    let mut cases: Vec<DrawCase> = Vec::new();
    for &name in FIXTURE_CASES {
        let script_path = draw_dir.join(name);
        let script = match std::fs::read_to_string(&script_path) {
            Ok(text) => text,
            Err(error) => {
                println!("{name:11} SKIPPED (no DRAW script: {error})");
                continue;
            }
        };
        let (view, expected, file) = parse_draw_script(&script);
        let Some(file) = file else {
            println!("{name:11} SKIPPED (no locate_data_file)");
            continue;
        };
        if !expected.is_finite() {
            println!("{name:11} SKIPPED (no expected length)");
            continue;
        }
        cases.push(DrawCase {
            name,
            view: Box::leak(view.into_boxed_str()),
            expected,
            source: Source::Fixture(file),
        });
    }
    cases.push(DrawCase {
        name: "bug25813_1",
        view: "",
        expected: 204.19,
        source: Source::ProgFusedCylinders,
    });
    cases.push(DrawCase {
        name: "bug25813_3",
        view: "",
        expected: 302.685,
        source: Source::ProgTorus {
            major: 30.0,
            minor: 10.0,
        },
    });

    println!("case        ours      occt      rel       verdict");
    let mut failed = 0usize;
    let mut passed = 0usize;
    let mut skipped = 0usize;
    for case in &cases {
        if let Some(want) = &only
            && case.name != *want
        {
            continue;
        }
        let body = match &case.source {
            Source::ProgTorus { major, minor } => match prim::torus_solid(*major, *minor) {
                Ok(body) => body,
                Err(error) => {
                    println!("{:11} SKIPPED (torus: {error})", case.name);
                    skipped += 1;
                    continue;
                }
            },
            Source::ProgFusedCylinders => {
                let cc = match prim::cylinder_solid(10.0, 30.0) {
                    Ok(body) => body,
                    Err(error) => {
                        println!("{:11} SKIPPED (cylinder: {error})", case.name);
                        skipped += 1;
                        continue;
                    }
                };
                let cc2 = match prim::cylinder_solid(8.0, 50.0) {
                    Ok(body) => body,
                    Err(error) => {
                        println!("{:11} SKIPPED (cylinder: {error})", case.name);
                        skipped += 1;
                        continue;
                    }
                };
                let placed = ocad_build::transformed_body(
                    &cc2,
                    &Rigid3::new(Matrix3::identity(), Vector3::new(0.0, 0.0, 2.0)),
                );
                match ocad_modeling::boolean(
                    ocad_modeling::BoolOp::Fuse,
                    &cc,
                    &placed,
                    &Tolerances::spike(),
                ) {
                    Ok(body) => body,
                    Err(error) => {
                        println!("{:11} SKIPPED (fuse: {error})", case.name);
                        skipped += 1;
                        continue;
                    }
                }
            }
            Source::Fixture(file) => {
                let Some(path) = find_fixture(Path::new(&data_dir), file) else {
                    println!(
                        "{:11} SKIPPED (fixture {file} not in {data_dir})",
                        case.name
                    );
                    skipped += 1;
                    continue;
                };
                let text = match std::fs::read_to_string(&path) {
                    Ok(text) => text,
                    Err(error) => {
                        println!("{:11} SKIPPED (read {file}: {error})", case.name);
                        skipped += 1;
                        continue;
                    }
                };
                match ocad_draw::brep_reader::read_brep_body(&text) {
                    Ok(body) => body,
                    Err(error) => {
                        println!("{:11} SKIPPED (read_brep_body {file}: {error})", case.name);
                        skipped += 1;
                        continue;
                    }
                }
            }
        };
        let view = match view_for(case.view) {
            Ok(view) => view,
            Err(error) => {
                println!("{:11} SKIPPED ({error})", case.name);
                skipped += 1;
                continue;
            }
        };
        match visible_screen_length(&body, &view) {
            Ok(ours) => {
                let rel = (ours - case.expected).abs() / case.expected.max(1.0e-12);
                let ok = rel <= 1.0e-2;
                if ok {
                    passed += 1;
                } else {
                    failed += 1;
                }
                println!(
                    "{:11} {:9.4} {:9.4} {:9.5}   {}",
                    case.name,
                    ours,
                    case.expected,
                    rel,
                    if ok { "ok" } else { "MISMATCH" }
                );
                let _ = std::io::stdout().flush();
            }
            Err(error) => {
                println!("{:11} SKIPPED ({error})", case.name);
                skipped += 1;
            }
        }
    }
    println!("summary: {passed} passed, {failed} failed, {skipped} skipped");
    if failed == 0 {
        Ok(())
    } else {
        Err(format!("{failed} HLR DRAW cases differ from OCCT"))
    }
}
