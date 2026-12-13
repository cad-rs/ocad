//! The conversion-twin gate of the spline-conversion line: a converted
//! body (every analytic payload replaced by its exact clamped rational
//! B-spline) must behave identically to its analytic twin at the
//! stations the engine has landed, because the conversion preserves the
//! geometry and the representation is invisible below the phase
//! computations. Any divergence here is an engine arm consuming the
//! representation instead of the geometry (tech-selection §28).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use ocad_build::{nurbs_convert_body, prim};
use ocad_math::Tolerances;
use ocad_topoalgo::{Phase, SplitEngine, SplitTolerance};

const TOL: SplitTolerance = SplitTolerance {
    vertex: 1.0e-7,
    fuzzy: 0.0,
};

/// Touching boxes: the vertex/vertex station records the shared-corner
/// contact on both twins identically.
#[test]
fn converted_touching_boxes_match_their_twin_through_vv() {
    let a = prim::box_solid([-0.5, -0.5, -0.5], 0.5, 0.5, 0.5).unwrap();
    let b = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
    assert_twin_matches(&a, &b);
}

/// Overlapping cylinders: the analytic twin exercises plane caps and a
/// full-turn wall; the converted twin carries bilinear patches, a
/// rational wall and rational cap rectangles.
#[test]
fn converted_overlapping_cylinders_match_their_twin_through_vv() {
    let a = prim::cylinder_solid(1.0, 2.0).unwrap();
    let b = translate(&prim::cylinder_solid(1.0, 2.0).unwrap(), [0.2, 0.0, 1.0]);
    assert_twin_matches(&a, &b);
}

/// Sphere twin: degenerated pole edges must survive the conversion and
/// register identically.
#[test]
fn converted_spheres_match_their_twin_through_vv() {
    let a = prim::sphere_solid(1.5).unwrap();
    let b = translate(&prim::sphere_solid(1.5).unwrap(), [0.5, 0.0, 0.5]);
    assert_twin_matches(&a, &b);
}

/// The gate: at Init, Prepare and Vv the two engines' summaries are
/// equal bit for bit.
fn assert_twin_matches(a: &ocad_brep::Body, b: &ocad_brep::Body) {
    let a_spline = nurbs_convert_body(a, &Tolerances::spike()).unwrap();
    let b_spline = nurbs_convert_body(b, &Tolerances::spike()).unwrap();
    for phase in [Phase::Init, Phase::Prepare, Phase::Vv] {
        let mut analytic = SplitEngine::load(a, b, TOL).unwrap();
        analytic.stop_after = Some(phase);
        let analytic_report = analytic.run().unwrap();

        let mut converted = SplitEngine::load(&a_spline, &b_spline, TOL).unwrap();
        converted.stop_after = Some(phase);
        let converted_report = converted.run().unwrap();

        let (pa, pc) = (
            analytic_report.summaries.last().unwrap(),
            converted_report.summaries.last().unwrap(),
        );
        assert_eq!(pa.0, pc.0);
        assert_eq!(
            pa.1, pc.1,
            "twin summaries diverge at {phase:?}: conversion leaked into the computations"
        );
    }
}

/// Translates a body by `delta` (the pf fixture transform form).
fn translate(body: &ocad_brep::Body, delta: [f64; 3]) -> ocad_brep::Body {
    let t = ocad_math::Rigid3::new(
        nalgebra::Matrix3::identity(),
        nalgebra::Vector3::from(delta),
    );
    ocad_build::transformed_body(body, &t)
}
