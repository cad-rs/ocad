//! Rounds whose ball runs on from face to face: into the corner of a notch,
//! down the crease two earlier rounds meet in, across a slope and over a
//! tangent edge in the wall it goes round.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

use nalgebra::{Point2, Point3, Rotation3, Vector2, Vector3};
use ocad_brep::{Body, Surface};
use ocad_build::prim::{box_solid, cylinder_solid};
use ocad_build::transformed_body;
use ocad_geom::{Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_healing::{HealingOptions, analyze};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, ExtrudeOptions, Profile, boolean_with_builder, extrude, fillet};
use ocad_topo::{EdgeId, FaceId, SolidId};
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
/// What a round of radius one leaves of a square corner.
const SPANDREL: f64 = 1.0 - FRAC_PI_4;

fn volume(body: &Body) -> f64 {
    solid_volume(body, SolidId(0), &T).unwrap()
}

fn sound(body: &Body) {
    let report = analyze(body, &HealingOptions::new(T));
    assert!(report.defects.is_empty(), "{:?}", report.defects);
}

fn edges(body: &Body, points: &[[f64; 3]]) -> Vec<EdgeId> {
    let at = |&p: &[f64; 3]| ocad_topoalgo::edge_at(body, Point3::from(p), 1.0e-6);
    points.iter().map(|p| at(p).unwrap().unwrap()).collect()
}

fn line(a: [f64; 2], b: [f64; 2]) -> Curve2 {
    let (a, b) = (Point2::from(a), Point2::from(b));
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Line(Line2::try_new(a, b - a).unwrap()),
        u1: 0.0,
        u2: (b - a).norm(),
        sense: true,
    }))
}

fn half_turn(center: [f64; 2], radius: f64, from: f64) -> Curve2 {
    let circle = Circle2::try_new(Point2::from(center), Vector2::x(), None, radius).unwrap();
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Circle(circle),
        u1: from,
        u2: from + PI,
        sense: true,
    }))
}

/// An upright slot of half width 3, its straight walls from x = -4 to 4.
fn slot(from: f64, height: f64) -> Body {
    let floor = Point3::new(0.0, 0.0, from);
    let profile = Profile {
        plane: Plane::try_new(floor, Vector3::x(), Vector3::y()).unwrap(),
        loops: vec![vec![
            line([-4.0, -3.0], [4.0, -3.0]),
            half_turn([4.0, 0.0], 3.0, -FRAC_PI_2),
            line([4.0, 3.0], [-4.0, 3.0]),
            half_turn([-4.0, 0.0], 3.0, FRAC_PI_2),
        ]],
    };
    extrude(
        &profile,
        Vector3::z(),
        height,
        &ExtrudeOptions::default(),
        &T,
    )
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
    let sum: f64 = (0..=N).map(|k| weight(k) * f(a + step * k as f64)).sum();
    sum * step / 3.0
}

#[test]
fn a_ball_rests_in_the_inside_corner_of_a_notch() {
    let block = box_solid([0.0; 3], 20.0, 20.0, 20.0).unwrap();
    let notch = box_solid([10.0; 3], 11.0, 11.0, 11.0).unwrap();
    let base = boolean_with_builder(BoolOp::Cut, &block, &notch, &T).unwrap();
    let three = edges(
        &base,
        &[[15.0, 10.0, 10.0], [10.0, 15.0, 10.0], [10.0, 10.0, 15.0]],
    );
    let round = fillet(&base, &three, 2.0, &T).unwrap();
    let filled = 3.0 * SPANDREL * 4.0 * 8.0 + 8.0 * (1.0 - PI / 6.0);
    assert!((volume(&round) - volume(&base) - filled).abs() < 1.0e-6);
    sound(&round);
}

/// What a ball of radius one takes along the crease of two rounds of radius
/// two that cross square, until it touches both in one point. Its centre
/// runs on an ellipse; a section's area counts by how far its centroid moves.
fn taken_down_the_crease() -> f64 {
    let slice = |angle: f64| {
        let (s, c) = angle.sin_cos();
        let (speed, bend) = (Vector3::new(s, s, c), Vector3::new(c, c, -s));
        let (first, last) = (Vector3::new(-c, 0.0, s), Vector3::new(0.0, -c, s));
        let open = first.angle(&last);
        if open < 1.0e-9 {
            return 0.0;
        }
        let across = (last - first * open.cos()) / open.sin();
        // Half the section, up to the first round; the other mirrors it.
        let part = |turn: f64| {
            let way = first * turn.cos() + across * turn.sin();
            let (a, b) = (way.x * way.x + way.z * way.z, s * way.z - c * way.x);
            let far = ((b * b + 3.0 * a).sqrt() - b) / a;
            let (area, moment) = ((far * far - 1.0) / 2.0, (far.powi(3) - 1.0) / 3.0);
            area * speed.norm() - moment * way.dot(&bend) / speed.norm()
        };
        2.0 * integral(part, 0.0, open / 2.0)
    };
    integral(slice, 0.0, FRAC_PI_2)
}

#[test]
fn a_ball_runs_down_the_crease_of_two_earlier_rounds() {
    let block = box_solid([0.0; 3], 20.0, 20.0, 10.0).unwrap();
    let two = edges(&block, &[[13.0, 0.0, 10.0], [0.0, 13.0, 10.0]]);
    let base = fillet(&block, &two, 2.0, &T).unwrap();
    // At their own radius it stays where all three meet.
    let resting = 8.0 * (1.0 - PI / 6.0) + SPANDREL * 4.0 * (8.0 + 2.0 * 18.0);
    let lost = [
        (1.0, SPANDREL * 8.0 + taken_down_the_crease()),
        (2.0, resting - (4000.0 - volume(&base))),
    ];
    for (radius, want) in lost {
        let upright = edges(&base, &[[0.0, 0.0, 3.0]]);
        let round = fillet(&base, &upright, radius, &T).unwrap();
        let got = volume(&base) - volume(&round);
        assert!((got - want).abs() < 1.0e-5, "{radius}: {got} {want}");
        sound(&round);
    }
}

#[test]
fn a_round_goes_round_a_slot_on_a_slope() {
    let profile = Profile {
        plane: Plane::try_new(Point3::new(0.0, 9.0, 0.0), Vector3::x(), Vector3::z()).unwrap(),
        loops: vec![vec![
            line([-13.0, 0.0], [13.0, 0.0]),
            line([13.0, 0.0], [13.0, 4.25]),
            line([13.0, 4.25], [-13.0, 10.75]),
            line([-13.0, 10.75], [-13.0, 0.0]),
        ]],
    };
    let options = ExtrudeOptions::default();
    let block = extrude(&profile, -Vector3::y(), 18.0, &options, &T).unwrap();
    let base = boolean_with_builder(BoolOp::Fuse, &block, &slot(0.0, 16.0), &T).unwrap();
    let round = fillet(&base, &edges(&base, &[[0.0, -3.0, 7.5]]), 1.0, &T).unwrap();
    // On the flat it would be the spandrel carried round by its centroid.
    let middle = (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
    let flat = SPANDREL * (16.0 + 2.0 * PI * (3.0 + middle));
    let filled = volume(&round) - volume(&base);
    assert!((filled / flat - 1.0).abs() < 0.1, "{filled} {flat}");
    sound(&round);
}

#[test]
fn the_rim_of_a_bore_crosses_a_tangent_edge() {
    let laid = Rotation3::from_axis_angle(&Vector3::x_axis(), -FRAC_PI_2).into_inner();
    let to = Rigid3::new(laid, Vector3::new(4.0, -5.0, 4.0));
    let bore = transformed_body(&cylinder_solid(0.2, 10.0).unwrap(), &to);
    let base = boolean_with_builder(BoolOp::Cut, &slot(0.0, 8.0), &bore, &T).unwrap();
    let round = fillet(&base, &edges(&base, &[[3.8, -3.0, 4.0]]), 0.05, &T).unwrap();
    // On a flat wall it would be the spandrel carried round by its centroid.
    let middle = (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
    let flat = SPANDREL * 0.0025 * 2.0 * PI * (0.2 + 0.05 * middle);
    let lost = volume(&base) - volume(&round);
    assert!((lost / flat - 1.0).abs() < 0.1, "{lost} {flat}");
    sound(&round);
}

#[test]
fn a_chain_round_a_flat_keeps_exact_faces() {
    let cap = box_solid([-8.0, -6.0, 8.0], 16.0, 12.0, 2.0).unwrap();
    let base = boolean_with_builder(BoolOp::Fuse, &slot(0.0, 8.0), &cap, &T).unwrap();
    let round = fillet(&base, &edges(&base, &[[0.0, -3.0, 8.0]]), 0.5, &T).unwrap();
    let middle = 0.5 * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
    let filled = SPANDREL * 0.25 * (16.0 + 2.0 * PI * (3.0 + middle));
    assert!((volume(&round) - volume(&base) - filled).abs() < 1.0e-6);
    let faces = (0..round.topo().len_faces() as u32).map(FaceId);
    for face in faces {
        let surface = &round.face(face).unwrap().surface;
        assert!(!matches!(surface, Surface::Spline(_)), "{surface:?}");
    }
}
