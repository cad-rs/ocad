//! Rounds whose ball reaches past a face beside the edge: onto a rim, or
//! onto a round made earlier.
#![allow(clippy::unwrap_used)]

use std::f64::consts::TAU;

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, cylinder_solid};
use ocad_build::transformed_body;
use ocad_healing::{HealingOptions, analyze};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder, fillet};
use ocad_topo::SolidId;
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    solid_volume(body, SolidId(0), &T).unwrap()
}

fn fuse(a: &Body, b: &Body) -> Body {
    boolean_with_builder(BoolOp::Fuse, a, b, &T).unwrap()
}

/// Rounds the edge through `at`, and checks the solid that comes out.
fn round(body: &Body, at: [f64; 3], radius: f64) -> Body {
    let edge = ocad_topoalgo::edge_at(body, Point3::from(at), 1.0e-6);
    let made = fillet(body, &[edge.unwrap().unwrap()], radius, &T).unwrap();
    let defects = analyze(&made, &HealingOptions::new(T)).defects;
    assert!(defects.is_empty(), "{defects:?}");
    made
}

/// Integrates over [a, b], stepping finer toward both ends, where an arc may
/// stand upright.
fn integral(f: impl Fn(f64) -> f64, a: f64, b: f64) -> f64 {
    const N: usize = 4000;
    let step = std::f64::consts::PI / N as f64;
    let part = |k: usize| {
        let angle = (k as f64 + 0.5) * step;
        f(a + (b - a) * 0.5 * (1.0 - angle.cos())) * angle.sin()
    };
    (0..N).map(part).sum::<f64>() * step * 0.5 * (b - a)
}

/// How high the round stands `x` out from a wall on a ledge `ledge` wide
/// that the ball reaches past.
fn ridden(x: f64, ledge: f64, radius: f64) -> f64 {
    let rise = (radius * radius - (radius - ledge).powi(2)).sqrt();
    rise - (radius * radius - (radius - x).powi(2)).max(0.0).sqrt()
}

#[test]
fn a_ball_rides_the_rim_of_a_narrow_ledge() {
    let (ledge, radius) = (1.0, 2.0);
    let base = box_solid([0.0; 3], 10.0, 30.0, 4.0).unwrap();
    let wall = box_solid([ledge, 5.0, 4.0], 4.0, 20.0, 6.0).unwrap();
    let part = fuse(&base, &wall);
    let made = round(&part, [ledge, 12.0, 4.0], radius);
    let gained = 20.0 * integral(|x| ridden(x, ledge, radius), 0.0, ledge);
    let error = volume(&made) - volume(&part) - gained;
    assert!(error.abs() < 1.0e-5, "{error}");
}

#[test]
fn a_ball_rides_a_concave_edge_from_inside() {
    let (tall, radius) = (1.0, 2.0);
    let slab = box_solid([0.0; 3], 12.0, 30.0, 6.0).unwrap();
    let step = box_solid([0.0, 5.0, 6.0], 8.0, 20.0, tall).unwrap();
    let part = fuse(&slab, &step);
    let made = round(&part, [8.0, 12.0, 6.0 + tall], radius);
    let lost = 20.0 * integral(|x| ridden(x, tall, radius), 0.0, tall);
    let error = volume(&part) - volume(&made) - lost;
    assert!(error.abs() < 1.0e-5, "{error}");
}

#[test]
fn a_ball_rides_round_a_disc() {
    let (ledge, radius) = (1.2, 2.0);
    let disc = cylinder_solid(10.0, 4.0).unwrap();
    let boss = cylinder_solid(10.0 - ledge, 6.0).unwrap();
    let up = Rigid3::new(nalgebra::Matrix3::identity(), Vector3::new(0.0, 0.0, 4.0));
    let part = fuse(&disc, &transformed_body(&boss, &up));
    let made = round(&part, [10.0 - ledge, 0.0, 4.0], radius);
    let ring = |x: f64| TAU * (10.0 - ledge + x) * ridden(x, ledge, radius);
    let error = volume(&made) - volume(&part) - integral(ring, 0.0, ledge);
    assert!(error.abs() < 1.0e-5, "{error}");
}

#[test]
fn a_ball_rolls_onto_a_round_that_turns_the_other_way() {
    // A step 1.5 high: its foot takes the first round, its top the second.
    let (step, foot, top) = (1.5, 1.0_f64, 1.0_f64);
    let low = box_solid([-8.0, 0.0, -3.0], 16.0, 5.0, 3.0).unwrap();
    let high = box_solid([0.0, 0.0, 0.0], 8.0, 5.0, step).unwrap();
    let part = fuse(&low, &high);
    let once = round(&part, [0.0, 2.0, 0.0], foot);
    let made = round(&once, [0.0, 2.0, step], top);
    let reach = foot + top;
    let hub = -foot + (reach * reach - (step - top - foot).powi(2)).sqrt();
    let meet = -foot + (hub + foot) * foot / reach;
    let rise = |x: f64| foot - (foot * foot - (x + foot).powi(2)).max(0.0).sqrt();
    let fall = |x: f64| step - top + (top * top - (x - hub).powi(2)).max(0.0).sqrt();
    let section = integral(rise, -foot, meet) + integral(fall, meet, hub) + step * (8.0 - hub);
    let error = volume(&made) - 5.0 * (16.0 * 3.0 + section);
    assert!(error.abs() < 1.0e-5, "{error}");
}

#[test]
fn rounds_that_turn_the_same_way_meet_in_a_crease() {
    let (wide, first, second) = (2.0, 1.4_f64, 1.0_f64);
    let part = box_solid([0.0; 3], wide, 6.0, 5.0).unwrap();
    let once = round(&part, [0.0, 0.0, 2.0], first);
    let made = round(&once, [wide, 0.0, 2.0], second);
    let depth = |x: f64, r: f64| {
        let left = (r - x).max(0.0);
        r - (r * r - left * left).max(0.0).sqrt()
    };
    // The two arcs cross once between their corners.
    let (mut low, mut high) = (wide - second, first);
    for _ in 0..60 {
        let middle = 0.5 * (low + high);
        if depth(middle, first) > depth(wide - middle, second) {
            low = middle;
        } else {
            high = middle;
        }
    }
    let lost =
        integral(|x| depth(x, first), 0.0, low) + integral(|x| depth(wide - x, second), low, wide);
    let error = volume(&part) - volume(&made) - 5.0 * lost;
    assert!(error.abs() < 1.0e-5, "{error}");
}
