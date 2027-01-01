//! Rounds at the foot of a square post on a ball, which run round its sharp
//! upright edges.

#![allow(clippy::unwrap_used, clippy::expect_used)]

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_math::Tolerances;
use ocad_modeling::{BoolOp, boolean_with_builder, fillet, fillet_radii};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::{PointClass, classify_point, edge_at, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

const BALL: f64 = 6.0;
const X: [f64; 2] = [0.0, 2.2];
const Y: [f64; 2] = [-0.4, 1.7];

/// The post's foot has the ball's pole on one of its edges.
fn post(t: &Tolerances) -> Body {
    let ball = ocad_build::prim::sphere_solid(BALL).unwrap();
    let corner = [X[0], Y[0], 2.0];
    let post = ocad_build::prim::box_solid(corner, X[1] - X[0], Y[1] - Y[0], 7.0).unwrap();
    boolean_with_builder(BoolOp::Fuse, &ball, &post, t).unwrap()
}

/// The foot's edges on the walls facing -x, -y, +x and +y.
fn feet(body: &Body) -> [EdgeId; 4] {
    let (x, y) = (0.5 * (X[0] + X[1]), 0.5 * (Y[0] + Y[1]));
    [[X[0], y], [x, Y[0]], [X[1], y], [x, Y[1]]].map(|[x, y]| {
        let high = (BALL * BALL - x * x - y * y).sqrt();
        let foot = edge_at(body, Point3::new(x, y, high), 1.0e-6);
        foot.unwrap().expect("a foot edge")
    })
}

/// Just past the middle of the ball's arc is material, and just short of it
/// is none. The ball touches the post at `at`, off to the side of `out`.
fn rolls_by(body: &Body, at: [f64; 2], out: Vector3<f64>, r: f64, t: &Tolerances) {
    const OFF: f64 = 1.0e-5;
    let (x, y) = (at[0] + r * out.x, at[1] + r * out.y);
    let high = ((BALL + r).powi(2) - x * x - y * y).sqrt();
    let center = Point3::new(x, y, high);
    let way = (-out - center.coords.normalize()).normalize();
    for (reach, class) in [
        (r + OFF, PointClass::Inside),
        (r - OFF, PointClass::Outside),
    ] {
        let found = classify_point(body, SolidId(0), center + way * reach, t).unwrap();
        assert_eq!(found, class, "{reach} from {center:?}");
    }
}

/// Round the upright at a corner whose walls face `a` and `b`.
fn rolls_round(
    body: &Body,
    at: [f64; 2],
    a: Vector3<f64>,
    b: Vector3<f64>,
    r: f64,
    t: &Tolerances,
) {
    for k in 0..=6 {
        let angle = std::f64::consts::FRAC_PI_2 * (0.02 + 0.16 * f64::from(k));
        rolls_by(body, at, a * angle.cos() + b * angle.sin(), r, t);
    }
}

#[test]
fn the_ball_rolls_round_every_upright_edge_of_a_post() {
    let t = T;
    let body = post(&t);
    let r = 0.3;
    let made = fillet(&body, &feet(&body), r, &t).unwrap();
    let (e, n) = (Vector3::x(), Vector3::y());
    for (at, a, b) in [
        ([X[0], Y[0]], -e, -n),
        ([X[1], Y[0]], -n, e),
        ([X[1], Y[1]], e, n),
        ([X[0], Y[1]], n, -e),
    ] {
        rolls_round(&made, at, a, b, r, &t);
    }
    rolls_by(&made, [X[0], 0.5], -e, r, &t);
    rolls_by(&made, [1.0, Y[1]], n, r, &t);
}

/// The round ends in the planes of the walls it does not run along, past the
/// foot they had.
#[test]
fn a_round_of_two_feet_ends_past_the_next_corners() {
    let t = T;
    let body = post(&t);
    let r = 0.3;
    let [west, south, ..] = feet(&body);
    let made = fillet(&body, &[west, south], r, &t).unwrap();
    let (e, n) = (Vector3::x(), Vector3::y());
    rolls_round(&made, [X[0], Y[0]], -e, -n, r, &t);
    rolls_by(&made, [X[0], Y[1] - 1.0e-3], -e, r, &t);
    rolls_by(&made, [X[1] - 1.0e-3, Y[0]], -n, r, &t);
    let beyond = Point3::new(X[0] - 0.02, Y[1] + 1.0e-3, 5.79);
    assert_eq!(
        classify_point(&made, SolidId(0), beyond, &t).unwrap(),
        PointClass::Outside
    );
}

/// What a corner between unequal rounds takes is between what both would.
#[test]
fn unequal_feet_meet_round_the_upright() {
    let t = T;
    let body = post(&t);
    let [west, south, ..] = feet(&body);
    let (small, large) = (0.2, 0.3);
    let volume = |body: &Body| solid_volume(body, SolidId(0), &t).unwrap();
    let made = fillet_radii(&body, &[west, south], &[small, large], &t).unwrap();
    let both = [small, large].map(|r| volume(&fillet(&body, &[west, south], r, &t).unwrap()));
    let found = volume(&made);
    assert!(both[0] < found && found < both[1], "{found} in {both:?}");
    let (e, n) = (Vector3::x(), Vector3::y());
    rolls_by(&made, [X[0], 0.6], -e, small, &t);
    rolls_by(&made, [1.0, Y[0]], -n, large, &t);
}
