//! The command-layer semantics pinned short: the reference result text,
//! the stored segment lengths, the extended parameter slots, and the
//! projection report.

use super::{distmini, extrema, proj, xdistcs};
use crate::curves::{circle, line, trim};
use crate::session::CarrierSurface;
use crate::session::Session;
use ocad_brep::{Curve3, Surface};

fn line_cmd(s: &mut Session, name: &str, ox: f64, oy: f64, dx: f64, dy: f64) {
    line(
        s,
        &[
            name.into(),
            ox.to_string(),
            oy.to_string(),
            "0".into(),
            dx.to_string(),
            dy.to_string(),
            "0".into(),
        ],
    )
    .unwrap();
}

fn trim_cmd(s: &mut Session, name: &str, u1: f64, u2: f64) {
    trim(
        s,
        &[name.into(), name.into(), u1.to_string(), u2.to_string()],
    )
    .unwrap();
}

/// Two staggered parallel trimmed lines: one solution, the stored segment
/// carries the distance, and the result echoes its name.
#[test]
fn extrema_staggered_parallel_lines_report_one_segment() {
    let mut s = Session::new();
    line_cmd(&mut s, "l1", 0.0, 0.0, 1.0, 0.0);
    line_cmd(&mut s, "l2", 2.0, 2.0, 1.0, 0.0);
    trim_cmd(&mut s, "l1", 0.0, 1.0);
    trim_cmd(&mut s, "l2", 0.0, 1.0);
    let text = extrema(&mut s, &["l1".into(), "l2".into()]).unwrap();
    assert_eq!(text, "ext_1 ");
    let length = crate::curves::length(&mut s, &["ext_1".into()]).unwrap();
    let value: f64 = length.split_whitespace().last().unwrap().parse().unwrap();
    assert!((value - 5.0f64.sqrt()).abs() < 1e-9);
}

/// Overlapping unbounded parallels print the infinite verdict with the
/// offset distance (the corpus's exact text contract).
#[test]
fn extrema_overlapping_parallels_print_the_infinite_verdict() {
    let mut s = Session::new();
    line_cmd(&mut s, "l1", 1.0, 2.0, 0.0, 1.0);
    line_cmd(&mut s, "l2", 10.0, 9.0, 0.0, 1.0);
    let text = extrema(&mut s, &["l1".into(), "l2".into()]).unwrap();
    // The offset (9, 7, 0) against the y direction: the perpendicular
    // distance is 9.
    assert_eq!(text, "Infinite number of extremas, distance = 9\n");
}

/// A pair with no solution prints the reference's no-solution text.
#[test]
fn extrema_without_solutions_prints_the_reference_text() {
    let mut s = Session::new();
    crate::curves::circle(
        &mut s,
        &["c".into(), "0".into(), "0".into(), "0".into(), "5".into()],
    )
    .unwrap();
    line_cmd(&mut s, "l", 0.0, 0.0, 0.0, 1.0);
    trim_cmd(&mut s, "l", 2.0e-7, 1.0);
    let text = extrema(&mut s, &["c".into(), "l".into()]).unwrap();
    assert_eq!(text, "No solutions!\n");
}

/// Planes at z=0 and z=10: the parallel verdicts at 0 (same plane) and 10
/// (the offset pair), the corpus's surface-surface contract.
#[test]
fn extrema_parallel_planes_report_their_offsets() {
    let mut s = Session::new();
    crate::surfaces::plane(
        &mut s,
        &[
            "s1".into(),
            "0".into(),
            "0".into(),
            "0".into(),
            "0".into(),
            "0".into(),
            "1".into(),
        ],
    )
    .unwrap();
    crate::surfaces::plane(
        &mut s,
        &[
            "s2".into(),
            "0".into(),
            "0".into(),
            "10".into(),
            "0".into(),
            "0".into(),
            "1".into(),
        ],
    )
    .unwrap();
    let text = extrema(&mut s, &["s1".into(), "s2".into()]).unwrap();
    assert!(
        text.starts_with("Infinite number of extremas, distance = 10"),
        "{text}"
    );
    let text = extrema(&mut s, &["s1".into(), "s1".into()]).unwrap();
    assert!(
        text.starts_with("Infinite number of extremas, distance = 0"),
        "{text}"
    );
}

/// The extended form stores the feet points and the parameter slots
/// (slot 1 and slot 3 for a curve pair).
#[test]
fn extrema_extended_output_stores_points_and_parameters() {
    let mut s = Session::new();
    line_cmd(&mut s, "l1", 0.0, 0.0, 1.0, 0.0);
    line_cmd(&mut s, "l2", 2.0, 2.0, 1.0, 0.0);
    trim_cmd(&mut s, "l1", 0.0, 1.0);
    trim_cmd(&mut s, "l2", 0.0, 1.0);
    let text = extrema(&mut s, &["l1".into(), "l2".into(), "1".into()]).unwrap();
    assert_eq!(text, "ext_1 ext_1_2 ext_1_3 prm_1_1 prm_3_1 ");
    assert!(crate::commands::isdraw(&mut s, &["ext_1_2".to_string()]).unwrap() == "1");
    let t1 = s.num("prm_1_1").unwrap();
    let t2 = s.num("prm_3_1").unwrap();
    assert!((t1 - 1.0).abs() < 1e-9);
    assert!((t2 - 0.0).abs() < 1e-9);
}

/// The projection report: a point on the circle prints the point-on-curve
/// text; a point off it stores the segment.
#[test]
fn proj_reports_the_feet() {
    let mut s = Session::new();
    circle(
        &mut s,
        &["c".into(), "0".into(), "0".into(), "0".into(), "5".into()],
    )
    .unwrap();
    // On the circle.
    let text = proj(&mut s, &["c".into(), "5".into(), "0".into(), "0".into()]).unwrap();
    assert!(text.contains("Point on curve"), "{text}");
    assert!(text.contains("parameter 1 = 0"), "{text}");
    // Off the circle: the near foot is a stored segment of length 5.
    let text = proj(&mut s, &["c".into(), "10".into(), "0".into(), "0".into()]).unwrap();
    assert!(!text.contains("Point on curve"), "{text}");
    let length = crate::curves::length(&mut s, &["ext_1".into()]).unwrap();
    let value: f64 = length.split_whitespace().last().unwrap().parse().unwrap();
    assert!((value - 5.0).abs() < 1e-9);
}

/// The reference projection-check contract: per-sample ` T=<t>\tD=<d>`
/// lines, the max report, and the two threshold prefixes. The plane at
/// z=2 under the x-axis line gives the constant distance 2.
#[test]
fn xdistcs_reports_the_reference_contract() {
    let mut s = Session::new();
    s.set_curve(
        "c",
        Curve3::Line(
            ocad_geom::Line3::try_new(
                nalgebra::Point3::new(0.0, 0.0, 0.0),
                nalgebra::Vector3::new(1.0, 0.0, 0.0),
            )
            .unwrap(),
        ),
    );
    s.set_surface(
        "pl",
        CarrierSurface {
            surface: Surface::Plane(
                ocad_geom::Plane::try_new(
                    nalgebra::Point3::new(0.0, 0.0, 2.0),
                    nalgebra::Vector3::new(1.0, 0.0, 0.0),
                    nalgebra::Vector3::new(0.0, 1.0, 0.0),
                )
                .unwrap(),
            ),
            window: None,
            face_window: false,
        },
    );
    let out = xdistcs(
        &mut s,
        &[
            "c".into(),
            "pl".into(),
            "0".into(),
            "4".into(),
            "3".into(),
            "1.0".into(),
            "0.5".into(),
        ],
    )
    .unwrap();
    let lines: Vec<&str> = out.lines().collect();
    assert_eq!(lines.len(), 5, "{out}");
    // Every sample sits at distance 2, past the error threshold 1: each
    // line carries the error prefix, and the running max keeps the FIRST
    // sample (the strict improvement rule).
    for line in &lines[..3] {
        assert!(line.starts_with("Error in c: T="), "{out}");
        assert!(line.ends_with("\tD=2"), "{out}");
    }
    assert!(lines[3].starts_with("Max distance = 2"), "{out}");
    assert!(lines[4].starts_with("Param = 0"), "{out}");
}

#[test]
fn distmini_stores_the_value_and_tolerates_null_operands() {
    let mut s = Session::new();
    crate::commands::box_cmd(
        &mut s,
        &[
            "b".into(),
            "0".into(),
            "0".into(),
            "0".into(),
            "10".into(),
            "10".into(),
            "10".into(),
        ],
    )
    .unwrap();
    crate::topology::vertex(&mut s, &["ver".into(), "20".into(), "0".into(), "0".into()]).unwrap();
    let out = distmini(&mut s, &["dd".into(), "ver".into(), "b".into()]).unwrap();
    assert!(out.contains("Output is complete"), "{out}");
    assert_eq!(s.num("dd_val"), Some(10.0));
    // The solution body joins the two feet with an edge.
    let solution = s.shape("dd").unwrap();
    assert_eq!(solution.topo().len_edges(), 1);
    // A null operand prints the no-distance note and succeeds.
    let out = distmini(&mut s, &["dx".into(), "nosuch".into(), "b".into()]).unwrap();
    assert!(out.is_empty(), "{out}");
    assert!(s.out.contains("problem: no distance is found"));
    assert!(s.shape("dx").is_none());
}
