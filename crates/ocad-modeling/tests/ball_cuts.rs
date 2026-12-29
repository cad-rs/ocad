//! A rod cut to a ball, then cut by another ball, however the rod's seam is
//! turned: the volume is held against a sum over the rod's section.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::f64::consts::{PI, TAU};

use nalgebra::{Rotation3, Vector3};
use ocad_brep::Body;
use ocad_build::prim;
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder};
use ocad_topo::SolidId;

/// The rod has radius 1 and stands on the plane `z = -4`, 8 high.
const ROD: [f64; 2] = [0.6, 0.2];
/// The first ball lies about the origin.
const BALL: f64 = 2.0;

fn moved(body: &Body, turn: f64, to: [f64; 3]) -> Body {
    let turned = Rotation3::from_axis_angle(&Vector3::z_axis(), turn);
    ocad_build::transformed_body(body, &Rigid3::new(*turned.matrix(), Vector3::from(to)))
}

fn volume(body: &Body, t: &Tolerances) -> f64 {
    (0..body.topo().len_solids() as u32)
        .map(|k| ocad_topoalgo::solid_volume(body, SolidId(k), t).unwrap())
        .sum()
}

/// What the second ball leaves, by rings of equal area over the section.
fn truth(at: [f64; 3], radius: f64) -> f64 {
    const N: usize = 600;
    let half = |r: f64, x: f64, y: f64| (r * r - x * x - y * y).max(0.0).sqrt();
    let mut sum = 0.0;
    for ring in 0..N {
        let r = ((ring as f64 + 0.5) / N as f64).sqrt();
        for k in 0..N {
            let (sin, cos) = (TAU * (k as f64 + 0.5) / N as f64).sin_cos();
            let (x, y) = (ROD[0] + r * cos, ROD[1] + r * sin);
            let (a, b) = (half(BALL, x, y), half(radius, x - at[0], y - at[1]));
            let shared = a.min(at[2] + b) - (-a).max(at[2] - b);
            sum += 2.0 * a - shared.max(0.0);
        }
    }
    sum * PI / (N * N) as f64
}

fn cut_at_every_turn(at: [f64; 3], radius: f64, turns: &[usize]) {
    let t = Tolerances {
        linear: 1.0e-9,
        angular: 1.0e-9,
    };
    let expected = truth(at, radius);
    let rod = prim::cylinder_solid(1.0, 8.0).unwrap();
    let ball = prim::sphere_solid(BALL).unwrap();
    let other = moved(&prim::sphere_solid(radius).unwrap(), 0.0, at);
    for &turn in turns {
        let rod = moved(&rod, TAU * turn as f64 / 48.0, [ROD[0], ROD[1], -4.0]);
        let round = boolean_with_builder(BoolOp::Common, &rod, &ball, &t).unwrap();
        let left = boolean_with_builder(BoolOp::Cut, &round, &other, &t).unwrap();
        let got = volume(&left, &t);
        assert!(
            (got - expected).abs() < 1.0e-4,
            "turn {turn}: {got} for {expected}"
        );
    }
}

#[test]
fn a_ball_over_the_rim_cuts_at_every_turn() {
    cut_at_every_turn([1.3, 0.5, 1.3], 0.9, &[0, 11, 20, 31, 39]);
}

#[test]
fn a_ball_that_parts_the_rod_cuts_at_every_turn() {
    cut_at_every_turn([0.3, -0.4, 1.0], 1.7, &[0, 10, 29, 34]);
}
