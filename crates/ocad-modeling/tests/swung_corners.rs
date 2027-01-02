//! A pocket and a boss with one curved wall and a flat one that meet in sharp
//! uprights, rounded round the pocket's rim or the boss's foot. At an upright
//! the ball swings round it, always touching the one point of it, so the round
//! takes away, or fills in, its section along the outline's length and once
//! round an upright, whatever the walls are.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{PI, TAU};

use nalgebra::{Matrix3, Point3, Vector3, Vector4};
use ocad_brep::Body;
use ocad_build::{prim, transformed_body};
use ocad_geom::{BSplineCurve, Curve2, Plane};
use ocad_healing::{HealingOptions, analyze};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, ExtrudeOptions, Profile, boolean_with_builder, extrude, fillet};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    let defects = analyze(body, &HealingOptions::new(T)).defects;
    assert!(defects.is_empty(), "{defects:?}");
    solid_volume(body, SolidId(0), &T).unwrap()
}

/// What is left of an upright curved prism, 4 high from the height `low`,
/// beyond a flat wall.
fn half_pebble(low: f64) -> Body {
    let begin = Vector3::new(0.0, -3.5, 0.0);
    let corners = [
        Vector3::new(4.0, -3.0, 0.0),
        Vector3::new(4.5, 2.5, 0.0),
        Vector3::new(-1.0, 4.5, 0.0),
        Vector3::new(-4.5, 1.0, 0.0),
        Vector3::new(-4.0, -4.0, 0.0),
    ];
    let poles = std::iter::once(begin)
        .chain(corners)
        .chain([begin])
        .map(|p| Vector4::new(p.x, p.y, 0.0, 1.0))
        .collect();
    let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0, 4.0, 4.0];
    let outline = BSplineCurve::try_new(3, knots, poles).unwrap();
    let plane = Plane::try_new(Point3::new(0.0, 0.0, low), Vector3::x(), Vector3::y()).unwrap();
    let profile = Profile::new(plane, vec![vec![Curve2::Spline(outline)]]);
    let whole = extrude(&profile, Vector3::z(), 4.0, &ExtrudeOptions::default(), &T).unwrap();
    let half = prim::box_solid([0.5, -8.0, low - 1.0], 8.0, 16.0, 6.0).unwrap();
    boolean_with_builder(BoolOp::Common, &whole, &half, &T).unwrap()
}

/// The edges at height zero off the block's sides, and their length.
fn outline(body: &Body) -> (Vec<EdgeId>, f64) {
    const PARTS: u32 = 4000;
    let mut found = Vec::new();
    let mut length = 0.0;
    for edge in (0..body.topo().len_edges() as u32).map(EdgeId) {
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        let (from, to) = geometry.range;
        let at = |k: u32| {
            let s = f64::from(k) / f64::from(PARTS);
            geometry.curve.point(from + (to - from) * s).unwrap()
        };
        let level = (0..=4).all(|k| {
            let p = at(k * PARTS / 4);
            p.z.abs() < 1.0e-9 && p.x.abs().max(p.y.abs()) < 7.0
        });
        if level && !geometry.degenerated {
            found.push(edge);
            length += (0..PARTS).map(|k| (at(k + 1) - at(k)).norm()).sum::<f64>();
        }
    }
    (found, length)
}

#[test]
fn the_ball_swings_round_sharp_uprights_of_curved_walls() {
    let block = prim::box_solid([-8.0, -8.0, -8.0], 16.0, 16.0, 8.0).unwrap();
    for (op, low) in [(BoolOp::Cut, -4.0), (BoolOp::Fuse, 0.0)] {
        let body = boolean_with_builder(op, &block, &half_pebble(low), &T).unwrap();
        let turned = Rigid3::new(
            Matrix3::new(0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0),
            Vector3::zeros(),
        );
        for body in [&body, &transformed_body(&body, &turned)] {
            let (edges, length) = outline(body);
            for r in [0.4_f64, 0.9] {
                let section = r * r * (1.0 - PI / 4.0);
                let moment = r.powi(3) * (5.0 / 6.0 - PI / 4.0);
                let moved = length * section + TAU * moment;
                let sign = if op == BoolOp::Cut { -1.0 } else { 1.0 };
                let want = volume(body) + sign * moved;
                let found = volume(&fillet(body, &edges, r, &T).unwrap());
                assert!(
                    (found - want).abs() < 2.0e-5,
                    "{op:?}, {r}: {found} for {want}"
                );
            }
        }
    }
}
