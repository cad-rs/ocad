//! Dimples a ball leaves in a wall, rounded where they meet it. Some are about
//! as wide as the ball, so that the round runs close by any poles it has. The
//! rolling ball's centre stands its radius off the wall and the sum of the
//! radii from the dimple's centre, which gives the round all the way along.
#![allow(clippy::unwrap_used)]

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::Body;
use ocad_healing::{HealingOptions, analyze};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder, fillet};
use ocad_topo::SolidId;
use ocad_topoalgo::{PointClass, classify_point, edge_at};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
const WALL: f64 = 24.0;
const HALF: f64 = 10.0;
const DIMPLE: f64 = 4.0;
const RAISED: f64 = 0.16;
const BALL: f64 = 0.733;

fn placed(body: &Body, at: Vector3<f64>) -> Body {
    ocad_build::transformed_body(body, &Rigid3::new(Matrix3::identity(), at))
}

/// Where `miss` changes sign between `low` and `high`.
fn zero(miss: impl Fn(f64) -> f64, low: f64, high: f64) -> Option<f64> {
    let (mut low, mut high) = (low, high);
    let sign = miss(low) > 0.0;
    if sign == (miss(high) > 0.0) {
        return None;
    }
    for _ in 0..80 {
        let middle = 0.5 * (low + high);
        if (miss(middle) > 0.0) == sign {
            low = middle;
        } else {
            high = middle;
        }
    }
    Some(low)
}

/// Rounds the dimple about a point `out` from the axis of a wall that narrows
/// by `slope`, and looks for the round on either side of its middle.
fn rounded(slope: f64, out: f64) {
    let wall = if slope > 0.0 {
        let (bottom, top) = (WALL + HALF * slope, WALL - HALF * slope);
        ocad_build::prim::cone_solid(bottom, top, 2.0 * HALF).unwrap()
    } else {
        ocad_build::prim::cylinder_solid(WALL, 2.0 * HALF).unwrap()
    };
    let wall = placed(&wall, Vector3::z() * -HALF);
    let center = Point3::new(out, 0.0, RAISED);
    let hollow = placed(
        &ocad_build::prim::sphere_solid(DIMPLE).unwrap(),
        center.coords,
    );
    let body = boolean_with_builder(BoolOp::Cut, &wall, &hollow, &T).unwrap();

    let on_wall = |turn: f64, z: f64, depth: f64| {
        let wide = WALL - slope * z - depth * slope.hypot(1.0);
        Point3::new(wide * turn.cos(), wide * turn.sin(), z)
    };
    let edge = |z: f64| (on_wall(0.1, z, 0.0) - center).norm() - DIMPLE;
    let foot = on_wall(0.1, zero(edge, RAISED, HALF).unwrap(), 0.0);
    let edge = edge_at(&body, foot, 1.0e-6).unwrap().unwrap();
    let made = fillet(&body, &[edge], BALL, &T).unwrap();
    assert!(analyze(&made, &HealingOptions::new(T)).is_valid());

    let mut found = 0;
    for turn in (-20..=20).map(|k| 0.01 * f64::from(k)) {
        let apart = |z: f64| (on_wall(turn, z, BALL) - center).norm() - DIMPLE - BALL;
        for end in [-HALF, HALF] {
            let Some(z) = zero(apart, RAISED, end) else {
                continue;
            };
            let ball = on_wall(turn, z, BALL);
            let to_wall = Vector3::new(turn.cos(), turn.sin(), slope).normalize();
            let way = (to_wall + (center - ball).normalize()).normalize();
            for off in [-1.0e-3, 1.0e-3] {
                let p = ball + way * (BALL + off);
                let class = classify_point(&made, SolidId(0), p, &T).unwrap();
                assert_eq!(class == PointClass::Inside, off < 0.0, "{slope} {out} {p}");
            }
            found += 1;
        }
    }
    assert!(found > 60, "{found}");
}

#[test]
fn a_round_about_a_dimple_keeps_to_one_ball() {
    for out in [22.9, 22.95, 23.0] {
        rounded(0.0, out);
        rounded(0.01, out);
        rounded(0.03, out);
    }
}

#[test]
fn a_round_takes_in_the_poles_of_a_dimple() {
    for out in [22.9, 22.95, 23.0] {
        rounded(0.1, out);
    }
}
