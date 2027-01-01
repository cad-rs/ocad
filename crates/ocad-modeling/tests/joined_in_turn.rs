//! Solids put together one after another, where a later one meets a face that
//! an earlier step left.
#![allow(clippy::unwrap_used)]

use std::f64::consts::PI;

use nalgebra::{Point3, Rotation3, Vector3};
use ocad_brep::Body;
use ocad_build::prim;
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder};
use ocad_topo::SolidId;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn ball(radius: f64, center: Point3<f64>) -> Body {
    let shift = Rigid3::new(nalgebra::Matrix3::identity(), center.coords);
    ocad_build::transformed_body(&prim::sphere_solid(radius).unwrap(), &shift)
}

fn volume(body: &Body) -> f64 {
    assert_eq!(body.topo().len_solids(), 1);
    ocad_topoalgo::solid_volume(body, SolidId(0), &T).unwrap()
}

fn ball_volume(radius: f64) -> f64 {
    4.0 / 3.0 * PI * radius.powi(3)
}

/// What two balls have in common, their centres `apart`.
fn lens(a: f64, b: f64, apart: f64) -> f64 {
    let deep = a + b - apart;
    PI * deep * deep * (apart * apart + 2.0 * apart * (a + b) - 3.0 * (a - b).powi(2))
        / (12.0 * apart)
}

/// The circle the third ball leaves on the first runs round beside its pole
/// and clear of the circle the second left.
#[test]
fn a_third_ball_meets_the_first_beside_its_pole() {
    let first = 4.0;
    let (second, beyond) = (4.1, Point3::new(5.0, 1.5, 4.9));
    let pair = boolean_with_builder(
        BoolOp::Fuse,
        &ball(first, Point3::origin()),
        &ball(second, beyond),
        &T,
    )
    .unwrap();
    let joined = volume(&pair);
    let apart = beyond.coords.norm();
    let want = ball_volume(first) + ball_volume(second) - lens(first, second, apart);
    assert!((joined - want).abs() < 1.0e-7, "{joined}, not {want}");

    for radius in [2.5, 3.0, 3.3] {
        for at in [
            Point3::new(-2.0, -1.5, 1.7),
            Point3::new(-2.0, -1.5, 2.0),
            Point3::new(-2.2, -1.2, -1.8),
        ] {
            let third = ball(radius, at);
            let common = lens(first, radius, at.coords.norm());
            let all = boolean_with_builder(BoolOp::Fuse, &pair, &third, &T).unwrap();
            let (found, want) = (volume(&all), joined + ball_volume(radius) - common);
            assert!(
                (found - want).abs() < 1.0e-7,
                "{radius} at {at}: {found}, not {want}"
            );
        }
    }
}

/// A second torus bites a ring and a box cuts off most of the bite: what is
/// left of it has two edges between the same two corners. A ball on the far
/// side of the ring meets none of this.
#[test]
fn a_ball_meets_a_ring_bitten_and_cut() {
    let ring = prim::torus_solid(3.0, 1.1).unwrap();
    let biter = prim::torus_solid(2.6, 0.8).unwrap();
    let block = prim::box_solid([-3.0, -3.0, -6.0], 6.0, 6.0, 6.0).unwrap();
    let ball = ball(1.0, Point3::new(-4.0, 0.0, 0.3));
    for (k, deep) in [
        (1.0_f64, -0.3),
        (2.0, 0.6),
        (6.0, 0.3),
        (10.0, 0.6),
        (11.0, 0.3),
    ] {
        let turn = Rotation3::from_euler_angles(1.2 + 0.2 * (1.3 * k).sin(), 0.3 * k, 0.4);
        let place = Rigid3::new(*turn.matrix(), Vector3::new(4.2, 0.3, 0.1 * k.sin()));
        let biter = ocad_build::transformed_body(&biter, &place);
        let bitten = boolean_with_builder(BoolOp::Cut, &ring, &biter, &T).unwrap();
        let turn = Rotation3::from_euler_angles(0.1, 0.2 * k.cos(), 0.3);
        let place = Rigid3::new(*turn.matrix(), Vector3::new(3.5, 0.0, deep));
        let block = ocad_build::transformed_body(&block, &place);
        let left = boolean_with_builder(BoolOp::Cut, &bitten, &block, &T).unwrap();
        let whole = volume(&left);
        let [all, common, rest] = [BoolOp::Fuse, BoolOp::Common, BoolOp::Cut]
            .map(|op| volume(&boolean_with_builder(op, &left, &ball, &T).unwrap()));
        let balance = all + common - whole - ball_volume(1.0);
        assert!(
            balance.abs() < 1.0e-6,
            "{k} {deep}: joined off by {balance}"
        );
        let balance = rest + common - whole;
        assert!(balance.abs() < 1.0e-6, "{k} {deep}: cut off by {balance}");
    }
}
