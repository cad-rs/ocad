//! Blends where a post stands on a ball, wherever the ball's own pole and
//! seam lie.
#![allow(clippy::unwrap_used)]

use std::f64::consts::PI;

use nalgebra::Point3;
use ocad_brep::Body;
use ocad_build::prim::{box_solid, sphere_solid};
use ocad_healing::{HealingOptions, analyze};
use ocad_math::Tolerances;
use ocad_modeling::{BoolOp, ChamferSpec, boolean_with_builder, chamfer, fillet, fillet_conic};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
const BALL: f64 = 6.3;
const SIDE: f64 = 2.05;
const SIZE: f64 = 0.3;

fn volume(body: &Body) -> f64 {
    solid_volume(body, SolidId(0), &T).unwrap()
}

/// A square post from inside the ball to above it, its low corner at `x`, `y`.
fn post(x: f64, y: f64) -> Body {
    let post = box_solid([x, y, 2.0], SIDE, SIDE, 6.0).unwrap();
    boolean_with_builder(BoolOp::Fuse, &sphere_solid(BALL).unwrap(), &post, &T).unwrap()
}

/// The edge where the wall at `x` meets the ball.
fn foot(body: &Body, x: f64, y: f64) -> EdgeId {
    let mid = y + 0.4 * SIDE;
    let point = Point3::new(x, mid, (BALL * BALL - x * x - mid * mid).sqrt());
    ocad_topoalgo::edge_at(body, point, 1.0e-6)
        .unwrap()
        .unwrap()
}

/// Integrates over [a, b] by Simpson's rule.
fn integral(f: impl Fn(f64) -> f64, a: f64, b: f64) -> f64 {
    const N: usize = 400;
    let step = (b - a) / N as f64;
    let weight = |k: usize| match k {
        0 | N => 1.0,
        k if k % 2 == 1 => 4.0,
        _ => 2.0,
    };
    (0..=N)
        .map(|k| weight(k) * f(a + step * k as f64))
        .sum::<f64>()
        * step
        / 3.0
}

/// What a rolling ball fills at the wall `x`: ball and wall both turn into
/// themselves about the x axis, so one plane section, turned, is all of it.
fn filled(x: f64, y: f64) -> f64 {
    let hub = x - SIZE;
    let rise = ((BALL + SIZE).powi(2) - hub * hub).sqrt();
    let from = -(hub / (BALL + SIZE)).asin();
    let turned = |s: f64| s * ((y / s).acos() - ((y + SIDE) / s).acos());
    let strip = |a: f64| {
        let at = hub + SIZE * a.sin();
        let (low, high) = ((BALL * BALL - at * at).sqrt(), rise - SIZE * a.cos());
        SIZE * a.cos() * integral(turned, low, high)
    };
    integral(strip, from, 0.5 * PI)
}

#[test]
fn a_foot_is_rounded_wherever_the_pole_lies() {
    // Beside its wall by a hair, and in the open with the seam across the edge.
    for (x, y) in [(0.01, -1.0), (0.8, -1.0)] {
        let base = post(x, y);
        let round = fillet(&base, &[foot(&base, x, y)], SIZE, &T).unwrap();
        let gained = volume(&round) - volume(&base);
        let expected = filled(x, y);
        assert!(
            (gained - expected).abs() < 1.0e-6,
            "{x} {y}: {gained} {expected}"
        );
        assert!(analyze(&round, &HealingOptions::new(T)).defects.is_empty());
    }
}

#[test]
fn a_foot_beside_the_pole_takes_other_sections() {
    let base = post(0.01, -1.0);
    let edge = [foot(&base, 0.01, -1.0)];
    let bevel = chamfer(&base, &edge, ChamferSpec::Symmetric(SIZE), &T).unwrap();
    let conic = fillet_conic(&base, &edge, SIZE, 0.5, &T).unwrap();
    // The chord lies outside every arc between the same contacts.
    let (bevel, conic) = (
        volume(&bevel) - volume(&base),
        volume(&conic) - volume(&base),
    );
    assert!(bevel > conic && conic > 0.0, "{bevel} {conic}");
}
