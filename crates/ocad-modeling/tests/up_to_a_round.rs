//! Rounds and chamfers that end on an earlier round along the edge next to
//! theirs: the two meet its face in one tangent.
#![allow(clippy::unwrap_used)]

use std::f64::consts::FRAC_PI_2;

use nalgebra::{Point2, Point3, Vector3};
use ocad_brep::Body;
use ocad_build::prim::box_solid;
use ocad_geom::{Curve2, Line2, Plane, TrimmedCurve2};
use ocad_healing::{HealingOptions, analyze};
use ocad_math::Tolerances;
use ocad_modeling::{
    BoolOp, ChamferSpec, ExtrudeOptions, Profile, boolean_with_builder, chamfer, extrude, fillet,
};
use ocad_topo::SolidId;
use ocad_topoalgo::{edge_at, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    solid_volume(body, SolidId(0), &T).unwrap()
}

fn rounded(body: &Body, at: &[[f64; 3]], radius: f64) -> Body {
    let edges: Vec<_> = at
        .iter()
        .map(|&p| edge_at(body, Point3::from(p), 1.0e-6).unwrap().unwrap())
        .collect();
    let made = fillet(body, &edges, radius, &T).unwrap();
    let report = analyze(&made, &HealingOptions::new(T));
    assert!(report.defects.is_empty(), "{:?}", report.defects);
    made
}

/// What a foot round of `radius` along a side of 9 adds that runs on under the
/// corner to the cylinder of a round of `first` along the next side.
fn up_to_the_round(first: f64, radius: f64) -> f64 {
    const PARTS: usize = 2000;
    let slice = |k: usize| {
        let turn = FRAC_PI_2 * k as f64 / PARTS as f64;
        let height = radius * (1.0 - turn.cos());
        let width = radius * (1.0 - turn.sin());
        let short = (height * (2.0 * first - height)).max(0.0).sqrt();
        width * (9.0 + first - short) * radius * turn.sin()
    };
    let sum: f64 = (0..=PARTS)
        .map(|k| match k {
            0 | PARTS => slice(k),
            k if k % 2 == 1 => 4.0 * slice(k),
            k => 2.0 * slice(k),
        })
        .sum();
    sum * FRAC_PI_2 / PARTS as f64 / 3.0
}

#[test]
fn a_foot_round_runs_on_to_the_one_along_the_next_side() {
    let slab = box_solid([0.0; 3], 20.0, 20.0, 10.0).unwrap();
    let boss = box_solid([5.0, 6.0, 10.0], 10.0, 9.0, 4.0).unwrap();
    let body = boolean_with_builder(BoolOp::Fuse, &slab, &boss, &T).unwrap();
    let one = rounded(&body, &[[10.0, 6.0, 10.0]], 1.5);
    for radius in [0.7, 1.0, 1.4] {
        let two = rounded(&one, &[[15.0, 11.0, 10.0]], radius);
        let (got, want) = (volume(&two) - volume(&one), up_to_the_round(1.5, radius));
        assert!((got - want).abs() < 1.0e-6, "{radius}: {got} {want}");
    }
}

/// As much by a chamfer of `size`.
fn chamfered_up_to_the_round(first: f64, size: f64) -> f64 {
    const PARTS: usize = 2000;
    let slice = |k: usize| {
        let s = k as f64 / PARTS as f64;
        let height = size * s * s;
        let short = (height * (2.0 * first - height)).max(0.0).sqrt();
        (size - height) * (9.0 + first - short) * 2.0 * size * s
    };
    let inner: f64 = (1..PARTS)
        .map(|k| slice(k) * (2 + 2 * (k % 2)) as f64)
        .sum();
    (slice(0) + inner + slice(PARTS)) / (3 * PARTS) as f64
}

#[test]
fn a_chamfer_runs_on_to_the_round_along_the_next_side() {
    let slab = box_solid([0.0; 3], 20.0, 20.0, 10.0).unwrap();
    let boss = box_solid([5.0, 6.0, 10.0], 10.0, 9.0, 4.0).unwrap();
    let pocket = box_solid([5.0, 6.0, 5.0], 10.0, 9.0, 7.0).unwrap();
    for (op, tool, sign) in [(BoolOp::Fuse, boss, 1.0), (BoolOp::Cut, pocket, -1.0)] {
        let body = boolean_with_builder(op, &slab, &tool, &T).unwrap();
        let one = rounded(&body, &[[10.0, 6.0, 10.0]], 1.5);
        for size in [0.7, 1.0, 1.4] {
            let edge = edge_at(&one, Point3::new(15.0, 11.0, 10.0), 1.0e-6);
            let edge = edge.unwrap().unwrap();
            let two = chamfer(&one, &[edge], ChamferSpec::Symmetric(size), &T).unwrap();
            let report = analyze(&two, &HealingOptions::new(T));
            assert!(report.defects.is_empty(), "{:?}", report.defects);
            let got = sign * (volume(&two) - volume(&one));
            let want = chamfered_up_to_the_round(1.5, size);
            assert!((got - want).abs() < 1.0e-6, "{size}: {got} {want}");
        }
    }
}

/// A pocket with one wall leaning out by `lean`, open on its far sides.
fn leaning_pocket(lean: f64) -> Body {
    let block = box_solid([-4.0; 3], 24.0, 14.0, 24.0).unwrap();
    let out = |y: f64| Point2::new(y * lean.tan(), y);
    let points = [
        out(0.0),
        Point2::new(24.0, 0.0),
        Point2::new(24.0, 14.0),
        out(14.0),
    ];
    let side = |k: usize| {
        let (a, b) = (points[k], points[(k + 1) % 4]);
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Line(Line2::try_new(a, b - a).unwrap()),
            u1: 0.0,
            u2: (b - a).norm(),
            sense: true,
        }))
    };
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let profile = Profile::new(plane, vec![(0..4).map(side).collect()]);
    let options = ExtrudeOptions::default();
    let room = extrude(&profile, Vector3::z(), 24.0, &options, &T).unwrap();
    boolean_with_builder(BoolOp::Cut, &block, &room, &T).unwrap()
}

#[test]
fn a_crease_with_a_leaning_wall_is_rounded_down_to_the_floor() {
    for (lean, radius) in [(6.0_f64, 1.0), (-6.0, 1.5)] {
        let body = leaning_pocket(lean.to_radians());
        let feet = rounded(&body, &[[0.0, 0.0, 10.0], [10.0, 0.0, 0.0]], 2.0);
        let crease = [5.0 * lean.to_radians().tan(), 5.0, 0.0];
        let made = rounded(&feet, &[crease], radius);
        let added = volume(&made) - volume(&feet);
        // The filled corner of the section, square to the crease, by its length.
        let corner = radius * radius * (1.0 - 0.5 * FRAC_PI_2);
        let length = 10.0 / lean.to_radians().cos();
        let most = corner * length * 1.02;
        assert!(
            added > 0.75 * most && added < most,
            "{lean} {radius}: {added} {most}"
        );
    }
}
