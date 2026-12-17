//! The two-primitive boolean truth table (WP0.5), after OCCT's
//! `tests/boolean/{bcut,bfuse,bcommon}_simple` pacing and rcad-draw's
//! batch0-minimal/batch1-primitives order: (box, cyl) combinations across
//! cut/fuse/common with controlled placements, each case closed by an exact
//! analytic volume identity. Moved here verbatim from the old xtask draw
//! driver (`cargo xtask draw`) when the tool became a standalone binary.
//!
//! Usage: `ocad-draw boolean [--filter NAME]`. Exits non-zero when any case
//! fails (the grid is red until the known pipeline defects land); set
//! `OCAD_TRACE=solid` to attribute a volume mismatch to its faces.

use ocad_brep::{Body, Surface};
use ocad_topo::SolidId;

use crate::bodies::{box_body, cylinder_body, t};

type Case = (
    &'static str,
    ocad_modeling::BoolOp,
    fn() -> Body,
    fn() -> Body,
    f64,
);

fn box4() -> Body {
    box_body([0.0, 0.0, 0.0], [4.0, 2.0, 2.0])
}

fn tool_through() -> Body {
    box_body([1.0, 0.5, 1.0], [3.0, 2.5, 3.0])
}

fn drill() -> Body {
    cylinder_body(2.0, 1.0, 0.5, -1.0, 3.0)
}

fn slab_drill() -> Body {
    cylinder_body(2.0, 1.0, 0.5, 1.0, 3.0)
}

fn rod() -> Body {
    cylinder_body(0.0, 0.0, 1.0, 0.0, 2.0)
}

fn slicer() -> Body {
    box_body([0.5, -3.0, -1.0], [3.0, 3.0, 3.0])
}

fn far_rod() -> Body {
    cylinder_body(0.0, 0.0, 1.0, 3.0, 5.0)
}

fn box4x4() -> Body {
    box_body([0.0, 0.0, 0.0], [4.0, 4.0, 4.0])
}

/// (name, op, a, b, exact result volume)
fn cases() -> Vec<Case> {
    use ocad_modeling::BoolOp::*;
    let seg = |d: f64| d.acos() - d * (1.0 - d * d).sqrt();
    vec![
        (
            "box_cut_box",
            Cut,
            box4 as fn() -> Body,
            tool_through as fn() -> Body,
            16.0 - 3.0,
        ),
        ("box_fuse_box", Fuse, box4, tool_through, 16.0 + 8.0 - 3.0),
        ("box_common_box", Common, box4, tool_through, 3.0),
        (
            "box_cut_cyl_through",
            Cut,
            box4,
            drill,
            16.0 - std::f64::consts::PI * 0.25 * 2.0,
        ),
        (
            "box_common_cyl_through",
            Common,
            box4,
            drill,
            std::f64::consts::PI * 0.25 * 2.0,
        ),
        (
            "box_fuse_cyl_through",
            Fuse,
            box4,
            drill,
            16.0 + std::f64::consts::PI - std::f64::consts::PI * 0.25 * 2.0,
        ),
        (
            "cyl_cut_box_segment",
            Cut,
            rod,
            slicer,
            std::f64::consts::PI * 2.0 - seg(0.5) * 2.0,
        ),
        (
            "box_common_cyl_inside",
            Common,
            box4x4 as fn() -> Body,
            slab_drill,
            std::f64::consts::PI * 0.25 * 2.0,
        ),
        (
            "box_fuse_cyl_inside",
            Fuse,
            box4x4 as fn() -> Body,
            slab_drill,
            64.0,
        ),
        (
            "box_cut_cyl_inside",
            Cut,
            box4x4 as fn() -> Body,
            slab_drill,
            64.0 - std::f64::consts::PI * 0.25 * 2.0,
        ),
        (
            "cyl_fuse_cyl_disjoint",
            Fuse,
            rod,
            far_rod,
            std::f64::consts::PI * 2.0 + std::f64::consts::PI * 2.0,
        ),
        (
            "cyl_cut_cyl_disjoint",
            Cut,
            rod,
            far_rod,
            std::f64::consts::PI * 2.0,
        ),
    ]
}

pub fn run(filter: Option<&str>) -> Result<(), String> {
    // The suite runs from the CLI entry without the interactive runner's
    // trace sink; install it so OCAD_TRACE channels attribute failures.
    crate::runner::install_trace_sink();
    let filter = filter.map(str::to_string);
    let t = t();
    let mut pass = 0usize;
    let mut failed = 0usize;
    println!(
        "{:<24} {:>7} {:>14} {:>14} {:>10}  status",
        "case", "op", "expected", "actual", "rel err"
    );
    for (name, op, a, b, expected) in cases() {
        if let Some(f) = &filter {
            if !name.contains(f.as_str()) {
                continue;
            }
        }
        let (a, b) = (a(), b());
        let op_name = match op {
            ocad_modeling::BoolOp::Fuse => "fuse",
            ocad_modeling::BoolOp::Cut => "cut",
            ocad_modeling::BoolOp::Common => "common",
        };
        match ocad_modeling::boolean_with_builder(op, &a, &b, &t) {
            Ok(result) => {
                let actual =
                    ocad_topoalgo::solid_volume(&result, SolidId(0), &t).unwrap_or(f64::NAN);
                let err = (actual - expected).abs() / expected.abs().max(1.0);
                let analytic = (0..result.topo().len_faces()).all(|i| {
                    matches!(
                        result
                            .face(ocad_topo::FaceId(i as u32))
                            .expect("face")
                            .surface,
                        Surface::Plane(_) | Surface::Cylinder(_)
                    )
                });
                let ok = err < 1e-6 && analytic;
                if ok {
                    pass += 1;
                } else {
                    failed += 1;
                }
                println!(
                    "{name:<24} {op_name:>7} {expected:>14.6} {actual:>14.6} {err:>10.2e}  {}{}",
                    if ok { "PASS" } else { "FAIL" },
                    if analytic { "" } else { " (non-analytic face)" }
                );
            }
            Err(e) => {
                failed += 1;
                println!(
                    "{name:<24} {op_name:>7} {expected:>14.6} {:>14} {:>10}  FAIL ({e})",
                    "-", "-"
                );
            }
        }
    }
    println!("{pass} passed, {failed} failed");
    if failed == 0 {
        Ok(())
    } else {
        Err(format!("{failed} boolean cases failed"))
    }
}
