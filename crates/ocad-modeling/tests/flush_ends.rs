//! Rounds that end at an outer corner of the face they run on: the strip goes
//! on to the plane of the next wall and stops flush with it.
#![allow(clippy::unwrap_used)]

use std::f64::consts::FRAC_PI_4;

use nalgebra::Point3;
use ocad_brep::Body;
use ocad_build::prim::box_solid;
use ocad_healing::{HealingOptions, analyze};
use ocad_math::Tolerances;
use ocad_modeling::{BoolOp, ChamferSpec, boolean_with_builder, chamfer, fillet};
use ocad_topo::SolidId;
use ocad_topoalgo::{edge_at, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    solid_volume(body, SolidId(0), &T).unwrap()
}

/// `body` with the edge through `at` rounded, and what that adds.
fn rounded(body: &Body, at: [f64; 3], radius: f64) -> f64 {
    let edge = edge_at(body, Point3::from(at), 1.0e-6).unwrap().unwrap();
    let made = fillet(body, &[edge], radius, &T).unwrap();
    let report = analyze(&made, &HealingOptions::new(T));
    assert!(report.defects.is_empty(), "{:?}", report.defects);
    volume(&made) - volume(body)
}

fn with(op: BoolOp, height: [f64; 2]) -> Body {
    let slab = box_solid([0.0; 3], 20.0, 20.0, 10.0).unwrap();
    let block = box_solid([5.0, 6.0, height[0]], 10.0, 9.0, height[1]).unwrap();
    boolean_with_builder(op, &slab, &block, &T).unwrap()
}

#[test]
fn one_foot_edge_of_a_boss_is_filled_flush_with_its_sides() {
    let got = rounded(&with(BoolOp::Fuse, [10.0, 4.0]), [10.0, 6.0, 10.0], 1.5);
    let want = (1.0 - FRAC_PI_4) * 2.25 * 10.0;
    assert!((got - want).abs() < 1.0e-6, "{got} {want}");
}

#[test]
fn one_rim_edge_of_a_pocket_is_cut_flush_with_its_sides() {
    let got = rounded(&with(BoolOp::Cut, [6.0, 7.0]), [15.0, 10.0, 10.0], 1.5);
    let want = -(1.0 - FRAC_PI_4) * 2.25 * 9.0;
    assert!((got - want).abs() < 1.0e-6, "{got} {want}");
}

/// Past a chamfer narrower than the round, the end wall takes the rest.
#[test]
fn a_floor_round_runs_on_past_a_narrow_corner_chamfer() {
    const R: f64 = 1.5;
    const LEG: f64 = 0.6;
    let slab = box_solid([0.0; 3], 30.0, 20.0, 10.0).unwrap();
    let pocket = box_solid([5.0, 5.0, 4.0], 20.0, 10.0, 7.0).unwrap();
    let uprights = [[5.0, 5.0], [25.0, 5.0], [25.0, 15.0], [5.0, 15.0]];
    let uprights = uprights.map(|[x, y]| {
        edge_at(&pocket, Point3::new(x, y, 7.0), 1.0e-6)
            .unwrap()
            .unwrap()
    });
    let pocket = chamfer(&pocket, &uprights, ChamferSpec::Symmetric(LEG), &T).unwrap();
    let body = boolean_with_builder(BoolOp::Cut, &slab, &pocket, &T).unwrap();
    let got = rounded(&body, [15.0, 5.0, 4.0], R);
    // Slices by their depth from the side wall, the substitution there for
    // the root at nothing.
    let steps = 200_000_u32;
    let slice = |k: usize| {
        let s = (k as f64 + 0.5) / f64::from(steps);
        let depth = R * s * s;
        let height = R - (2.0 * R * depth - depth * depth).sqrt();
        height * (20.0 - 2.0 * LEG + 2.0 * depth.min(LEG)) * 2.0 * R * s / f64::from(steps)
    };
    let want: f64 = (0..steps as usize).map(slice).sum();
    assert!((got - want).abs() < 1.0e-6, "{got} {want}");
}
