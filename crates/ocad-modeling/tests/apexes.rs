//! Solids that meet at a cone's apex, and solids that only touch.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use nalgebra::{Matrix3, Point2, Point3, Rotation3, Vector2, Vector3};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, cone_solid, sphere_solid};
use ocad_build::transformed_body;
use ocad_geom::{Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, Profile, boolean_with_builder, revolve};
use ocad_topo::SolidId;
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    (0..body.topo().len_solids())
        .map(|i| solid_volume(body, SolidId(i as u32), &T).unwrap())
        .sum()
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1.0e-6, "{actual} {expected}");
}

fn joined(op: BoolOp, a: &Body, b: &Body) -> f64 {
    volume(&boolean_with_builder(op, a, b, &T).unwrap())
}

/// `body` turned about y by `turn`, then moved.
fn placed(body: &Body, turn: f64, to: [f64; 3]) -> Body {
    let turn = Rotation3::from_axis_angle(&Vector3::y_axis(), turn);
    transformed_body(body, &Rigid3::new(*turn.matrix(), Vector3::from(to)))
}

/// The part of a cone of height 8 and radius 6, cut at height `h`, before a
/// plane through its apex whose normal rises by `tilt`.
fn before_plane(h: f64, tilt: f64) -> f64 {
    let reach = tilt / (1.0 - tilt * tilt).sqrt() / 0.75;
    let part = PI - reach.acos() + reach * (1.0 - reach * reach).sqrt();
    0.75 * 0.75 * part * (512.0 - (8.0 - h).powi(3)) / 3.0
}

#[test]
fn a_plane_through_the_apex_halves_a_cone() {
    // Off the axis and off the origin: neither may matter.
    let at = [3.0, -2.0, 5.0];
    for (top, height) in [(0.0, 8.0), (3.0, 4.0)] {
        for tilt in [0.0, 0.35] {
            let cone = placed(&cone_solid(6.0, top, height).unwrap(), 0.0, at);
            let half = box_solid([-15.0, -11.0, -40.0], 40.0, 36.0, 40.0).unwrap();
            let apex = [at[0], at[1], at[2] + 8.0];
            let half = placed(&half, f64::acos(tilt), apex);
            let expected = before_plane(height, tilt);
            close(joined(BoolOp::Common, &cone, &half), expected);
            close(joined(BoolOp::Cut, &cone, &half), volume(&cone) - expected);
        }
    }
}

#[test]
fn solids_that_touch_an_apex_stay_whole() {
    let cone = cone_solid(2.0, 0.0, 3.0).unwrap();
    let others = [
        placed(&cone_solid(1.5, 0.0, 2.0).unwrap(), PI, [0.0, 0.0, 5.0]),
        placed(&sphere_solid(1.5).unwrap(), 0.0, [0.0, 0.0, 4.5]),
        box_solid([-1.0, -1.5, 3.0], 3.0, 3.0, 3.0).unwrap(),
    ];
    for other in others {
        let both = volume(&cone) + volume(&other);
        close(joined(BoolOp::Fuse, &cone, &other), both);
        close(joined(BoolOp::Common, &cone, &other), 0.0);
        close(joined(BoolOp::Cut, &cone, &other), volume(&cone));
    }
}

/// The part of the ball of radius 5 within `half` of the z axis.
fn sector(half: f64) -> Body {
    let (apex, top) = (Point2::origin(), Point2::new(0.0, 5.0));
    let rim = Point2::new(5.0 * half.sin(), 5.0 * half.cos());
    let trimmed = |basis: Curve2, u1: f64, u2: f64| {
        let sense = true;
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis,
            u1,
            u2,
            sense,
        }))
    };
    let line = |a: Point2<f64>, b: Point2<f64>| {
        trimmed(Curve2::Line(Line2::try_new(a, b - a).unwrap()), 0.0, 5.0)
    };
    let circle = Circle2::try_new(apex, Vector2::x(), None, 5.0).unwrap();
    let arc = trimmed(Curve2::Circle(circle), FRAC_PI_2 - half, FRAC_PI_2);
    let ring = vec![line(apex, rim), arc, line(top, apex)];
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
    let profile = Profile::new(plane, vec![ring]);
    revolve(&profile, Point3::origin(), Vector3::z(), TAU, &T).unwrap()
}

#[test]
fn sectors_from_one_apex_share_their_solid_angle() {
    let (half, turn) = (0.5_f64, 0.3_f64);
    let (a, b) = (sector(half), placed(&sector(half), turn, [0.0; 3]));
    // Two like caps of a unit sphere, less than their sum by their lens.
    let edge = (turn / 2.0).tan() / half.tan();
    let corner = (turn / 2.0).sin() / half.sin();
    let lens = 4.0 * (corner.acos() - half.cos() * edge.acos());
    close(joined(BoolOp::Common, &a, &b), lens * 125.0 / 3.0);
}

#[test]
fn a_ball_inscribed_in_a_cone_leaves_its_skin_whole() {
    for (radius, height, middle) in [(17.073, 13.18, 5.56), (3.0, 4.0, 2.2)] {
        let cone = placed(&cone_solid(radius, 0.0, height).unwrap(), PI, [0.0; 3]);
        let slope: f64 = radius / height;
        let ball = sphere_solid(middle * slope.atan().sin()).unwrap();
        let ball = transformed_body(
            &ball,
            &Rigid3::new(Matrix3::identity(), Vector3::new(0.0, 0.0, middle - height)),
        );
        let ball = placed(&ball, 0.0, [0.0; 3]);
        close(joined(BoolOp::Common, &cone, &ball), volume(&ball));
        close(
            joined(BoolOp::Cut, &cone, &ball),
            volume(&cone) - volume(&ball),
        );
    }
}

#[test]
fn a_ball_inscribed_in_a_turned_box_leaves_its_skin_whole() {
    // Rounding makes the ball cross a side in a tiny ring, which then bounds
    // both a scrap of the side and a scrap of the ball.
    let axis = nalgebra::Unit::new_normalize(Vector3::new(1.0, 2.0, 3.0));
    for radius in [3.1847105731328913, 2.637, 3.716] {
        let block = box_solid([-radius; 3], 2.0 * radius, 2.0 * radius, 2.0 * radius).unwrap();
        let ball = sphere_solid(radius).unwrap();
        for step in 0..12 {
            let turn = Rotation3::from_axis_angle(&axis, 0.37 * f64::from(step));
            let by = Rigid3::new(*turn.matrix(), Vector3::new(17.0, -29.0, 41.0));
            let (block, ball) = (transformed_body(&block, &by), transformed_body(&ball, &by));
            close(joined(BoolOp::Common, &block, &ball), volume(&ball));
        }
    }
}
