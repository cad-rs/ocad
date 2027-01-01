//! Blends at the very limit of their edge: a foot round that ends right at a
//! disc's rim, and a chamfer as wide as the tightest turn of an ellipse.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::f64::consts::{FRAC_PI_4, PI, TAU};

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_build::{prim, transformed_body};
use ocad_geom::convert_curve::ellipse_arc_to_bspline;
use ocad_geom::{Curve2, Ellipse3, Plane};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{
    BlendError, BoolOp, ChamferSpec, ExtrudeOptions, Profile, boolean_with_builder, chamfer,
    extrude, fillet,
};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::{edge_at, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    assert_eq!(body.topo().len_solids(), 1);
    solid_volume(body, SolidId(0), &T).unwrap()
}

fn at(body: &Body, p: [f64; 3]) -> EdgeId {
    let edge = edge_at(body, Point3::from(p), 1.0e-6).unwrap();
    edge.expect("an edge there")
}

#[test]
fn a_foot_round_ends_right_at_the_rim() {
    let (disc, round) = (10.0, 2.0);
    let boss = disc - round;
    let mut up = Rigid3::identity();
    up.translation = Vector3::new(0.0, 0.0, 4.0);
    let base = prim::cylinder_solid(disc, 4.0).unwrap();
    let post = transformed_body(&prim::cylinder_solid(boss, 6.0).unwrap(), &up);
    let whole = boolean_with_builder(BoolOp::Fuse, &base, &post, &T).unwrap();
    let edge = at(&whole, [boss * 0.6, boss * 0.8, 4.0]);
    let blended = fillet(&whole, &[edge], round, &T).unwrap();

    // Pappus: the corner's section and how far its middle is from the wall.
    let section = round * round * (1.0 - FRAC_PI_4);
    let middle = round * (10.0 - 3.0 * PI) / (3.0 * (4.0 - PI));
    let added = TAU * (boss + middle) * section;
    let want = PI * (disc * disc * 4.0 + boss * boss * 6.0) + added;
    let found = volume(&blended);
    assert!((found - want).abs() < 1.0e-6, "{found} against {want}");
}

#[test]
fn a_chamfer_past_the_tightest_turn_is_refused() {
    let (wide, narrow, tall) = (9.0, 4.5, 7.0);
    let (x, y) = (Vector3::x(), Vector3::y());
    let whole = Ellipse3::try_new(Point3::origin(), x, y, wide, narrow).unwrap();
    let arcs = [0.0, 0.25, 0.5, 0.75].map(|from| {
        Curve2::Spline(ellipse_arc_to_bspline(&whole, from * TAU, (from + 0.25) * TAU).unwrap())
    });
    let plane = Plane::try_new(Point3::origin(), x, y).unwrap();
    let profile = Profile::new(plane, vec![arcs.to_vec()]);
    let rod = extrude(&profile, Vector3::z(), tall, &ExtrudeOptions::default(), &T).unwrap();
    let edge = at(&rod, [wide * 0.6, narrow * 0.8, tall]);
    let tightest = narrow * narrow / wide;
    let cut = |size: f64| chamfer(&rod, &[edge], ChamferSpec::Symmetric(size), &T);

    for over in [2.0e-5, 1.0e-3, 0.05, 0.5] {
        let refused = matches!(cut(tightest + over), Err(BlendError::InvalidInput(_)));
        assert!(refused, "past by {over}");
    }
    // Steiner: what an inset of `s` takes from the outline's area is
    // `length * s - pi * s²`.
    let size = tightest - 1.0e-4;
    let steps = 4096;
    let length = (0..steps).fold(0.0, |sum, k| {
        let angle = TAU * f64::from(k) / f64::from(steps);
        sum + (wide * angle.sin()).hypot(narrow * angle.cos())
    }) * TAU
        / f64::from(steps);
    let taken = length * size * size / 2.0 - PI * size.powi(3) / 3.0;
    let want = PI * wide * narrow * tall - taken;
    let found = volume(&cut(size).unwrap());
    assert!((found - want).abs() < 1.0e-5, "{found} against {want}");
}
