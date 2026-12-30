//! Centres of mass of solids whose faces reach a pole of their carrier.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::f64::consts::PI;

use nalgebra::{Matrix3, Point3, Rotation3, Vector3};
use ocad_brep::Body;
use ocad_build::prim;
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean};
use ocad_topo::SolidId;

const TOL: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

const RADIUS: f64 = 5.0;

/// The material beyond `offset` along the axis `turn` carries z to.
fn half_space(turn: &Rotation3<f64>, offset: f64) -> Body {
    let slab = prim::box_solid([-20.0, -20.0, 0.0], 40.0, 40.0, 40.0).unwrap();
    let shift = turn * Vector3::z() * offset;
    ocad_build::transformed_body(&slab, &Rigid3::new(turn.into_inner(), shift))
}

fn center(body: &Body) -> Point3<f64> {
    ocad_topoalgo::centroid(body, &TOL).unwrap().unwrap()
}

/// The cut passes beside the ball's pole, through it and far from it; the cap
/// left has a closed form either way.
#[test]
fn a_cap_has_its_center_wherever_the_pole_lies() {
    let ball = prim::sphere_solid(RADIUS).unwrap();
    for offset in [-2.0, 0.0, 1.5] {
        let to_pole = (offset / RADIUS).acos();
        for tilt in [
            0.0,
            0.7,
            to_pole - 1.0e-3,
            to_pole - 1.0e-6,
            to_pole,
            to_pole + 1.0e-3,
        ] {
            let turn = Rotation3::from_axis_angle(&Vector3::y_axis(), tilt);
            let cap = boolean(BoolOp::Common, &ball, &half_space(&turn, offset), &TOL).unwrap();
            let height = RADIUS - offset;
            let volume = PI * height * height * (3.0 * RADIUS - height) / 3.0;
            let got = ocad_topoalgo::solid_volume(&cap, SolidId(0), &TOL).unwrap();
            assert!((got - volume).abs() <= 1.0e-6 * volume, "{got} {volume}");
            let along = 3.0 * (2.0 * RADIUS - height).powi(2) / (4.0 * (3.0 * RADIUS - height));
            let want = Point3::from(turn * Vector3::z() * along);
            let off = (center(&cap) - want).norm();
            assert!(off <= 1.0e-6, "offset {offset} tilt {tilt}: {off:e}");
        }
    }
}

/// A ball no outline bounds but its own seam is the whole ball.
#[test]
fn a_whole_ball_has_its_center() {
    let ball = prim::sphere_solid(RADIUS).unwrap();
    let shift = Vector3::new(1.0, -2.0, 3.0);
    let moved = ocad_build::transformed_body(&ball, &Rigid3::new(Matrix3::identity(), shift));
    assert!((center(&moved).coords - shift).norm() <= 1.0e-9);
}
