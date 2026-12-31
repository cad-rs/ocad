//! Blends of a solid with a void or a hole near the edge: one in what the
//! blend takes off goes with it, one clear of it stays, one half in it is cut
//! open.
#![allow(clippy::unwrap_used)]

use std::f64::consts::FRAC_PI_4;

use nalgebra::Point3;
use ocad_brep::Body;
use ocad_build::prim::box_solid;
use ocad_healing::{HealingOptions, analyze};
use ocad_math::Tolerances;
use ocad_modeling::{BoolOp, ChamferSpec, boolean_with_builder, chamfer, fillet};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::{edge_at, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

const EDGE: Point3<f64> = Point3::new(4.0, 0.0, 6.0);

/// A 10 × 8 × 6 bar less a box.
fn bar_without(at: [f64; 3], size: [f64; 3]) -> (Body, EdgeId) {
    let bar = box_solid([0.0; 3], 10.0, 8.0, 6.0).unwrap();
    let gone = box_solid(at, size[0], size[1], size[2]).unwrap();
    let body = boolean_with_builder(BoolOp::Cut, &bar, &gone, &T).unwrap();
    let edge = edge_at(&body, EDGE, 1.0e-6).unwrap().unwrap();
    (body, edge)
}

fn check(made: &Body, shells: usize, volume: f64) {
    let report = analyze(made, &HealingOptions::new(T));
    assert!(report.defects.is_empty(), "{:?}", report.defects);
    assert_eq!(made.topo().len_shells(), shells);
    let got = solid_volume(made, SolidId(0), &T).unwrap();
    assert!((got - volume).abs() < 1.0e-6, "{got} {volume}");
}

#[test]
fn a_void_in_the_wedge_goes_with_it() {
    let (body, edge) = bar_without([3.0, 0.2, 5.3], [1.0, 0.5, 0.5]);
    let made = fillet(&body, &[edge], 4.0, &T).unwrap();
    check(&made, 1, 480.0 - 160.0 * (1.0 - FRAC_PI_4));
    let made = chamfer(&body, &[edge], ChamferSpec::Symmetric(3.0), &T).unwrap();
    check(&made, 1, 480.0 - 45.0);
}

#[test]
fn a_void_clear_of_the_blend_stays() {
    let (body, edge) = bar_without([4.0, 5.0, 2.0], [1.0, 1.0, 1.0]);
    let made = fillet(&body, &[edge], 2.0, &T).unwrap();
    check(&made, 2, 479.0 - 40.0 * (1.0 - FRAC_PI_4));
}

#[test]
fn a_void_half_in_the_wedge_is_cut_open() {
    let (body, edge) = bar_without([4.5, 1.0, 4.0], [1.0, 1.0, 1.0]);
    let made = chamfer(&body, &[edge], ChamferSpec::Symmetric(3.0), &T).unwrap();
    check(&made, 1, 480.0 - 45.0 - 0.5);
}

#[test]
fn a_hole_in_the_wedge_goes_with_it() {
    let (body, edge) = bar_without([-1.0, 0.2, 5.3], [12.0, 0.5, 0.5]);
    let made = fillet(&body, &[edge], 4.0, &T).unwrap();
    check(&made, 1, 480.0 - 160.0 * (1.0 - FRAC_PI_4));
}
