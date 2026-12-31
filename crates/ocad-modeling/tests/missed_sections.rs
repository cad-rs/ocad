//! Pairs whose section was once missed or lost on the way, so that the solids
//! were found to overlap but to share nothing.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use nalgebra::{Matrix3, Point2, Point3, Vector2, Vector3, Vector4};
use ocad_brep::Body;
use ocad_build::prim::{cylinder_solid, sphere_solid};
use ocad_build::transformed_body;
use ocad_geom::{BSplineCurve, Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, Profile, boolean_with_builder, revolve};
use ocad_topo::SolidId;
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    (0..body.topo().len_solids() as u32)
        .map(|s| solid_volume(body, SolidId(s), &T).unwrap())
        .sum()
}

fn line(a: [f64; 2], b: [f64; 2]) -> Curve2 {
    let (a, b) = (Point2::from(a), Point2::from(b));
    trimmed(
        Curve2::Line(Line2::try_new(a, b - a).unwrap()),
        0.0,
        (b - a).norm(),
    )
}

fn arc(center: [f64; 2], radius: f64, from: f64) -> Curve2 {
    let circle = Circle2::try_new(Point2::from(center), Vector2::x(), None, radius).unwrap();
    trimmed(Curve2::Circle(circle), from, from + PI)
}

fn trimmed(basis: Curve2, u1: f64, u2: f64) -> Curve2 {
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis,
        u1,
        u2,
        sense: true,
    }))
}

fn turned(meridian: Vec<Curve2>) -> Body {
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
    let profile = Profile::new(plane, vec![meridian]);
    revolve(&profile, Point3::origin(), Vector3::z(), TAU, &T).unwrap()
}

/// The union, the common part and both differences account for the operands.
fn assert_shares(a: &Body, b: &Body, close: f64) {
    let of = |op, a, b| volume(&boolean_with_builder(op, a, b, &T).unwrap());
    let (whole, tool) = (volume(a), volume(b));
    let common = of(BoolOp::Common, a, b);
    assert!(common > 1.0e-3 * tool, "common {common}");
    let allowed = close * (whole + tool);
    let union = of(BoolOp::Fuse, a, b) - (whole + tool - common);
    let left = of(BoolOp::Cut, a, b) - (whole - common);
    let right = of(BoolOp::Cut, b, a) - (tool - common);
    for off in [union, left, right] {
        assert!(
            off.abs() <= allowed,
            "union {union} left {left} right {right}"
        );
    }
}

/// The ball sits on the seam of the turned wall, which closes there without
/// being periodic: the section goes on from the seam's other side.
#[test]
fn a_ball_on_the_seam_of_a_turned_spline() {
    let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let bulge = [[19.8, -14.0], [27.1, 0.0], [19.8, 14.0]];
    let poles = bulge.map(|[x, y]| Vector4::new(x, y, 0.0, 1.0)).to_vec();
    let barrel = turned(vec![
        Curve2::Spline(BSplineCurve::try_new(2, knots, poles).unwrap()),
        line([19.8, 14.0], [10.5, 14.0]),
        line([10.5, 14.0], [10.5, -14.0]),
        line([10.5, -14.0], [19.8, -14.0]),
    ]);
    let ball = transformed_body(
        &sphere_solid(4.0).unwrap(),
        &Rigid3::new(Matrix3::identity(), Vector3::new(22.9, 0.0, 0.16)),
    );
    assert_shares(&barrel, &ball, 1.0e-7);
}

/// A section fitted no better than its size asks for lies off walls this wide.
#[test]
fn cylinders_tens_of_metres_wide_cross() {
    let upright = transformed_body(
        &cylinder_solid(37253.323420088316, 300000.0).unwrap(),
        &Rigid3::new(Matrix3::identity(), Vector3::new(0.0, 0.0, -150000.0)),
    );
    let turn = Matrix3::from_columns(&[
        Vector3::new(
            0.9995050933018736,
            -0.013721887957452873,
            0.028306858788925474,
        ),
        Vector3::new(0.0, 0.8998471701140762, 0.43620530766794785),
        Vector3::new(
            -0.03145740713429918,
            -0.4359894267394246,
            0.8994018297222965,
        ),
    ]);
    let leaning = transformed_body(
        &cylinder_solid(57207.837125356986, 300000.0).unwrap(),
        &Rigid3::new(
            turn,
            Vector3::new(-6000.611336369575, 70984.31305247253, -151229.54279604476),
        ),
    );
    assert_shares(&upright, &leaning, 1.0e-7);
}

/// Where the rod leaves the ring its walls bend away from the edge at once, and
/// samples beside the edge order the faces wrongly.
#[test]
fn a_rod_through_a_ring_of_slot_section() {
    let r = 0.9247802813652745;
    let ring = turned(vec![
        line(
            [3.108755665014406, -0.8621979449940881],
            [11.730735114955287, 2.4819502641917404],
        ),
        arc(
            [11.396320294036704, 3.3441482091858283],
            r,
            0.37 - FRAC_PI_2,
        ),
        line(
            [11.061905473118122, 4.206346154179917],
            [2.439926023177241, 0.8621979449940881],
        ),
        arc([2.7743408440958235, 0.0], r, 0.37 + FRAC_PI_2),
    ]);
    let turn = Matrix3::from_columns(&[
        Vector3::new(0.44496906126972974, -0.524838188492797, -0.7256358662665007),
        Vector3::new(0.0, 0.810272072161096, -0.5860538960503238),
        Vector3::new(0.8955459421563673, 0.26077585197898034, 0.36054600332260156),
    ]);
    let rod = transformed_body(
        &cylinder_solid(0.9204131137647078, 11.097363376383294).unwrap(),
        &Rigid3::new(
            turn,
            Vector3::new(2.116231198888892, -1.4469621945983437, -0.32848090179388967),
        ),
    );
    assert_shares(&ring, &rod, 1.0e-6);
}

/// The centers are a rounding too far apart for the balls to touch exactly.
#[test]
fn a_ball_touching_another_from_inside() {
    let at = |r: f64, c: [f64; 3]| {
        transformed_body(
            &sphere_solid(r).unwrap(),
            &Rigid3::new(Matrix3::identity(), Vector3::from(c)),
        )
    };
    let small = at(
        4.581584988953848,
        [-20.29675698880603, 12.001431643557801, 32.498088250897496],
    );
    let large = at(
        7.241821113416315,
        [-18.481726734980974, 13.496131625240235, 33.74243280943158],
    );
    let common = boolean_with_builder(BoolOp::Common, &small, &large, &T).unwrap();
    assert!((volume(&common) - volume(&small)).abs() < 1.0e-6);
}
