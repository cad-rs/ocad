//! Faces taken out of a solid, against the solid without the feature.
#![allow(clippy::unwrap_used)]

use nalgebra::{Point2, Point3, Vector2, Vector3};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, cylinder_solid};
use ocad_geom::convert_curve::ellipse_arc_to_bspline;
use ocad_geom::{Circle2, Curve2, Ellipse3, Line2, Plane, TrimmedCurve2};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{
    BoolOp, ExtrudeOptions, OperationError, Profile, boolean_with_builder, delete_faces, extrude,
    revolve,
};
use ocad_topo::{FaceId, SolidId};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

const T: Tolerances = Tolerances {
    linear: 1.0e-9,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    assert_eq!(body.topo().len_solids(), 1);
    ocad_topoalgo::solid_volume(body, SolidId(0), &T).unwrap()
}

fn at(body: &Body, point: [f64; 3]) -> FaceId {
    ocad_topoalgo::face_at(body, Point3::from(point), 1.0e-6, &T)
        .unwrap()
        .unwrap()
}

fn without(body: &Body, points: &[[f64; 3]]) -> Result<Body, OperationError> {
    let faces: Vec<FaceId> = points.iter().map(|&p| at(body, p)).collect();
    delete_faces(body, &faces, &T)
}

fn moved(body: &Body, x: f64, y: f64, z: f64) -> Body {
    let mut by = Rigid3::identity();
    by.translation = Vector3::new(x, y, z);
    ocad_build::transformed_body(body, &by)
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

fn arc(center: [f64; 2], radius: f64, from: f64, to: f64) -> Curve2 {
    let circle = Circle2::try_new(Point2::from(center), Vector2::x(), None, radius).unwrap();
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Circle(circle),
        u1: from,
        u2: to,
        sense: true,
    }))
}

fn ellipse_arc(radii: [f64; 2], from: f64, to: f64) -> Curve2 {
    let (x, y) = (Vector3::x(), Vector3::y());
    let whole = Ellipse3::try_new(Point3::origin(), x, y, radii[0], radii[1]).unwrap();
    Curve2::Spline(ellipse_arc_to_bspline(&whole, from, to).unwrap())
}

#[test]
fn an_elliptic_rod_runs_on_over_its_flat() {
    let from = 0.8_f64.acos();
    let outline = vec![
        line([4.0, -1.8], [4.0, 1.8]),
        ellipse_arc([5.0, 3.0], from, TAU - from),
    ];
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let profile = Profile::new(plane, vec![outline]);
    let rod = extrude(&profile, Vector3::z(), 6.0, &ExtrudeOptions::default(), &T).unwrap();
    let whole = without(&rod, &[[4.0, 0.5, 3.0]]).unwrap();
    let want = PI * 15.0 * 6.0;
    assert!((volume(&whole) - want).abs() < 1.0e-6, "{}", volume(&whole));
}

#[test]
fn half_a_spheroid_runs_on_over_its_equator() {
    for [out, up] in [[6.0, 3.0], [3.0, 6.0]] {
        let half = turned(vec![
            ellipse_arc([out, up], -FRAC_PI_2, 0.0),
            line([out, 0.0], [0.0, 0.0]),
            line([0.0, 0.0], [0.0, -up]),
        ]);
        let whole = without(&half, &[[0.4 * out, 0.3, 0.0]]).unwrap();
        let want = 4.0 / 3.0 * PI * out * out * up;
        assert!((volume(&whole) - want).abs() < 1.0e-6, "{}", volume(&whole));
    }
}

fn turned(meridian: Vec<Curve2>) -> Body {
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
    let profile = Profile::new(plane, vec![meridian]);
    revolve(&profile, Point3::origin(), Vector3::z(), TAU, &T).unwrap()
}

fn cut(a: &Body, b: &Body) -> Body {
    boolean_with_builder(BoolOp::Cut, a, b, &T).unwrap()
}

#[test]
fn a_hole_a_notch_and_a_boss_go() {
    let block = box_solid([0.0; 3], 8.0, 6.0, 2.0).unwrap();
    let post = moved(&cylinder_solid(1.0, 4.0).unwrap(), 4.0, 3.0, -1.0);
    let drilled = cut(&block, &post);
    let whole = without(&drilled, &[[5.0, 3.0, 1.0]]).unwrap();
    assert!((volume(&whole) - 96.0).abs() < 1.0e-9);

    let notched = cut(&block, &box_solid([3.0, 4.0, -1.0], 2.0, 3.0, 4.0).unwrap());
    let notch = [[3.0, 5.0, 1.0], [5.0, 5.0, 1.0], [4.0, 4.0, 1.0]];
    let whole = without(&notched, &notch).unwrap();
    assert!((volume(&whole) - 96.0).abs() < 1.0e-9);

    let bossed = boolean_with_builder(BoolOp::Fuse, &block, &post, &T).unwrap();
    let bossed = cut(
        &bossed,
        &box_solid([0.0, 0.0, -2.0], 8.0, 6.0, 2.0).unwrap(),
    );
    let whole = without(&bossed, &[[5.0, 3.0, 2.5], [4.0, 3.0, 3.0]]).unwrap();
    assert!((volume(&whole) - 96.0).abs() < 1.0e-9);
}

#[test]
fn a_round_touching_its_neighbours_goes() {
    // The round is tangent to both faces beside it, wherever the part lies.
    let part = turned(vec![
        line([0.0, 0.0], [3.0, 0.0]),
        line([3.0, 0.0], [3.0, 2.0]),
        arc([2.0, 2.0], 1.0, 0.0, FRAC_PI_2),
        line([2.0, 3.0], [0.0, 3.0]),
        line([0.0, 3.0], [0.0, 0.0]),
    ]);
    let on = Vector3::new(2.0 + 0.5_f64.sqrt(), 0.0, 2.0 + 0.5_f64.sqrt());
    let axis = nalgebra::Unit::new_normalize(Vector3::new(0.3, -0.7, 0.5));
    for (turn, shift) in [(0.0, 0.0), (1.1, 17.0), (2.4, -23.0)] {
        let rotation = *nalgebra::Rotation3::from_axis_angle(&axis, turn).matrix();
        let by = Rigid3::new(rotation, Vector3::new(shift, 0.7 * shift, -shift));
        let p = by.apply_point(Point3::from(on));
        let posed = ocad_build::transformed_body(&part, &by);
        let whole = without(&posed, &[[p.x, p.y, p.z]]).unwrap();
        assert!((volume(&whole) - 27.0 * PI).abs() < 1.0e-7);
    }
}

#[test]
fn a_bevel_beside_a_cone_goes() {
    // The frustum from radius 4 to 2 over 4, its top edge cut off.
    let part = turned(vec![
        line([0.0, 0.0], [4.0, 0.0]),
        line([4.0, 0.0], [2.5, 3.0]),
        line([2.5, 3.0], [1.5, 4.0]),
        line([1.5, 4.0], [0.0, 4.0]),
        line([0.0, 4.0], [0.0, 0.0]),
    ]);
    let whole = without(&part, &[[2.0, 0.0, 3.5]]).unwrap();
    let frustum = PI * 4.0 / 3.0 * (16.0 + 8.0 + 4.0);
    assert!((volume(&whole) - frustum).abs() < 1.0e-9);
}

#[test]
fn faces_that_cannot_close_the_gap_are_refused() {
    // Without its top a block's sides run on for ever.
    let block = box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
    let refused = without(&block, &[[0.5, 0.5, 1.0]]);
    assert!(matches!(
        refused,
        Err(OperationError::UnsupportedGeometry { .. })
    ));
    assert!(matches!(
        delete_faces(&block, &[], &T),
        Err(OperationError::InvalidInput { .. })
    ));
}
