//! Rounds along an edge whose two faces become tangent at its end: the ball
//! closes on that point.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_PI_2, PI};

use nalgebra::{Point3, Rotation3, Vector3};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, cylinder_solid};
use ocad_build::transformed_body;
use ocad_healing::{HealingOptions, analyze};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder, fillet, fillet_variable};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
/// The radius of both cylinders.
const A: f64 = 5.0;

fn volume(body: &Body) -> f64 {
    solid_volume(body, SolidId(0), &T).unwrap()
}

/// What two cylinders, square to each other and tangent to x = 0 at the
/// origin, leave of a block that ends at `far`, on the side y < 0 < z.
fn crossed(far: f64) -> Body {
    let fuse = |a: &Body, b: &Body| boolean_with_builder(BoolOp::Fuse, a, b, &T).unwrap();
    let rod = cylinder_solid(A, 20.0).unwrap();
    let laid = Rotation3::from_axis_angle(&Vector3::x_axis(), -FRAC_PI_2);
    let placed = |turn: Rotation3<f64>, to| {
        transformed_body(&rod, &Rigid3::new(turn.into_inner(), Vector3::from(to)))
    };
    let upright = placed(Rotation3::identity(), [A, 0.0, -7.0]);
    let level = placed(laid, [A, -13.0, 0.0]);
    let beside = box_solid([0.0, 0.0, -7.0], 2.0 * A, 7.0, 20.0).unwrap();
    let below = box_solid([0.0, -13.0, -7.0], 2.0 * A, 20.0, 7.0).unwrap();
    let cutter = fuse(&fuse(&upright, &beside), &fuse(&level, &below));
    let block = box_solid([-6.0, -12.0, -6.0], far + 6.0, 18.0, 18.0).unwrap();
    boolean_with_builder(BoolOp::Cut, &block, &cutter, &T).unwrap()
}

/// The edge the cylinders cross in, by its point at `angle` round them.
fn edge(body: &Body, angle: f64) -> EdgeId {
    let (s, c) = angle.sin_cos();
    let point = Point3::new(A + A * c, A * s, -A * s);
    ocad_topoalgo::edge_at(body, point, 1.0e-6)
        .unwrap()
        .unwrap()
}

/// Integrates over [a, b] by Simpson's rule.
fn integral(f: impl Fn(f64) -> f64, a: f64, b: f64) -> f64 {
    const N: usize = 200;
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

/// What a ball of radius `r` takes off along the edge up to `to`: its centre
/// runs on an ellipse, and square to that the part taken lies between the ball
/// and the cylinders. A section's area counts by how far its centroid moves.
fn taken(r: f64, to: f64) -> f64 {
    let slice = |angle: f64| {
        let (s, c) = angle.sin_cos();
        let wide = A + r;
        let hub = Vector3::new(wide * c, wide * s, -wide * s);
        let (speed, bend) = (
            Vector3::new(-wide * s, wide * c, -wide * c),
            Vector3::new(-wide * c, -wide * s, wide * s),
        );
        let first = -Vector3::new(hub.x, hub.y, 0.0) / wide;
        let last = -Vector3::new(hub.x, 0.0, hub.z) / wide;
        let open = first.angle(&last);
        if open < 1.0e-9 {
            return 0.0;
        }
        let across = (last - first * open.cos()) / open.sin();
        // Half the section, up to the first cylinder; the other mirrors it.
        let half = |mirrored: bool| {
            let part = |turn: f64| {
                let way = first * turn.cos() + across * turn.sin();
                let (a, b) = (way.x * way.x + way.y * way.y, hub.x * way.x + hub.y * way.y);
                let far = (-b - (b * b - a * (wide * wide - A * A)).max(0.0).sqrt()) / a;
                let way = if mirrored {
                    Vector3::new(way.x, -way.z, -way.y)
                } else {
                    way
                };
                let area = (far * far - r * r) / 2.0;
                let moment = (far.powi(3) - r.powi(3)) / 3.0 * way.dot(&bend);
                area * speed.norm() - moment / speed.norm()
            };
            integral(part, 0.0, open / 2.0)
        };
        half(false) + half(true)
    };
    integral(slice, PI, to)
}

#[test]
fn a_round_dies_out_at_one_end_or_at_both() {
    for (far, to) in [(A, 1.5 * PI), (16.0, 2.0 * PI)] {
        let base = crossed(far);
        let round = fillet(&base, &[edge(&base, PI + 0.4 * (to - PI))], 2.0, &T).unwrap();
        let (lost, expected) = (volume(&base) - volume(&round), taken(2.0, to));
        assert!((lost - expected).abs() < 1.0e-5, "{far}: {lost} {expected}");
        assert!(analyze(&round, &HealingOptions::new(T)).defects.is_empty());
    }
}

#[test]
fn a_growing_round_dies_out_too() {
    let base = crossed(A);
    let edge = edge(&base, 1.2 * PI);
    let round = fillet_variable(&base, edge, Point3::origin(), 1.0, 2.5, &T).unwrap();
    let lost = volume(&base) - volume(&round);
    assert!(
        lost > taken(1.0, 1.5 * PI) && lost < taken(2.5, 1.5 * PI),
        "{lost}"
    );
    assert!(analyze(&round, &HealingOptions::new(T)).defects.is_empty());
}
