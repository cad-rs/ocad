//! Booleans of solids that only touch along a line.
#![allow(clippy::unwrap_used, clippy::expect_used, missing_docs)]

use std::f64::consts::PI;

use nalgebra::{Matrix3, Point2, Point3, Vector2, Vector3, Vector4};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, cylinder_solid};
use ocad_geom::{BSplineCurve, Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, ExtrudeOptions, Profile, boolean_with_builder, extrude, revolve};
use ocad_topo::{FaceId, SolidId};
use ocad_topoalgo::{betti, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

/// A rod along x from `x`, its axis at `y`, `z`.
fn rod(radius: f64, length: f64, [x, y, z]: [f64; 3]) -> Body {
    let turn = Matrix3::new(0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0);
    let solid = cylinder_solid(radius, length).unwrap();
    ocad_build::transformed_body(&solid, &Rigid3::new(turn, Vector3::new(x, y, z)))
}

fn volume(body: &Body) -> f64 {
    (0..body.topo().len_solids() as u32)
        .map(|solid| solid_volume(body, SolidId(solid), &T).unwrap())
        .sum()
}

fn uses_every_edge(body: &Body) -> bool {
    let mut used = std::collections::BTreeSet::new();
    for face in 0..body.topo().len_faces() as u32 {
        for loop_ in body.topo().face_loops(FaceId(face)).unwrap() {
            used.extend(loop_.uses.iter().map(|use_| use_.edge));
        }
    }
    used.len() == body.topo().len_edges()
}

#[test]
fn a_rod_lying_on_a_block_leaves_no_bare_edge() {
    let block = box_solid([0.0; 3], 10.0, 9.0, 4.0).unwrap();
    let lying = rod(1.5, 8.0, [1.0, 4.0, 5.5]);
    let both = 360.0 + PI * 1.5 * 1.5 * 8.0;
    for (op, want) in [(BoolOp::Fuse, both), (BoolOp::Cut, 360.0)] {
        let made = boolean_with_builder(op, &block, &lying, &T).unwrap();
        assert!((volume(&made) - want).abs() < 1.0e-6, "{op:?}");
        assert!(uses_every_edge(&made), "{op:?}");
    }
}

#[test]
fn a_rod_flush_with_a_face_leaves_no_tunnel() {
    let block = box_solid([0.0; 3], 10.0, 9.0, 6.0).unwrap();
    let through = rod(1.5, 14.0, [-2.0, 4.0, 4.5]);
    let filled = boolean_with_builder(BoolOp::Fuse, &block, &through, &T).unwrap();
    assert_eq!(betti(&filled, &T).unwrap(), [1, 0, 0]);
}

/// A hole drawn into an outline that it touches from inside: the bottom,
/// which the box does not reach, keeps it.
#[test]
fn a_bore_that_touches_the_side_wall_is_kept() {
    let side = |a: [f64; 2], b: [f64; 2]| {
        let (a, b) = (Point2::from(a), Point2::from(b));
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Line(Line2::try_new(a, b - a).unwrap()),
            u1: 0.0,
            u2: (b - a).norm(),
            sense: true,
        }))
    };
    let at = [[0.0, 0.0], [8.0, 0.0], [8.0, 8.0], [0.0, 8.0]];
    let square = (0..4).map(|k| side(at[k], at[(k + 1) % 4])).collect();
    let bore = Circle2::try_new(Point2::new(2.0, 4.0), Vector2::x(), None, 2.0).unwrap();
    let profile = Profile {
        plane: Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap(),
        loops: vec![square, vec![Curve2::Circle(bore)]],
    };
    let options = ExtrudeOptions::default();
    let base = extrude(&profile, Vector3::z(), 7.0, &options, &T).unwrap();
    let whole = 7.0 * (64.0 - 4.0 * PI);
    assert!((volume(&base) - whole).abs() < 1.0e-9);
    let block = box_solid([1.0, 1.0, 3.0], 5.0, 6.0, 9.0).unwrap();
    let cut = |op| volume(&boolean_with_builder(op, &base, &block, &T).unwrap());
    let (left, common) = (cut(BoolOp::Cut), cut(BoolOp::Common));
    assert!((left + common - whole).abs() < 1.0e-6, "{left} {common}");
    assert!((cut(BoolOp::Fuse) - left - 270.0).abs() < 1.0e-6);
}

/// Part of a turn of a ring whose tube reaches its own axis, taken whole out
/// of a block that holds it.
#[test]
fn part_of_a_ring_that_closes_on_its_axis_keeps_its_faces() {
    let radius = 1.5;
    let disc = Circle2::try_new(Point2::new(radius, 0.0), Vector2::x(), None, radius).unwrap();
    let profile = Profile {
        plane: Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap(),
        loops: vec![vec![Curve2::Circle(disc)]],
    };
    let block = box_solid([-5.0, -5.0, -5.0], 10.0, 10.0, 10.0).unwrap();
    let area = |body: &Body| ocad_topoalgo::solid_area(body, SolidId(0), &T).unwrap();
    for turn in [0.5 * PI, PI, 1.5 * PI] {
        let ring = revolve(&profile, Point3::origin(), Vector3::z(), turn, &T).unwrap();
        let made = boolean_with_builder(BoolOp::Common, &ring, &block, &T).unwrap();
        let want = 2.0 * PI * radius * radius * (turn + 1.0);
        assert!((area(&ring) - want).abs() < 1.0e-6, "{}", area(&ring));
        assert!((area(&made) - want).abs() < 1.0e-6, "{}", area(&made));
    }
}

/// Half a turn of a spline outline that comes to the axis along it, where a
/// face has no angle yet.
#[test]
fn an_outline_that_leaves_its_axis_along_it_meshes() {
    let arch = |poles: [[f64; 2]; 4]| {
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let poles = poles.map(|[x, y]| Vector4::new(x, y, 0.0, 1.0));
        Curve2::Spline(BSplineCurve::try_new(3, knots, poles.to_vec()).unwrap())
    };
    let above = arch([[4.0, 0.0], [4.0, 2.0], [0.0, 2.0], [0.0, 0.0]]);
    let below = arch([[0.0, 0.0], [0.0, -2.0], [4.0, -2.0], [4.0, 0.0]]);
    let profile = Profile {
        plane: Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap(),
        loops: vec![vec![above, below]],
    };
    let made = revolve(&profile, Point3::origin(), Vector3::z(), PI, &T).unwrap();
    // An area of 9.6 whose middle lies 2 from the axis.
    let got = volume(&made);
    assert!((got - 19.2 * PI).abs() < 1.0e-6, "{got}");
    let params = ocad_tess::TessellationParams::new(0.01, 0.5);
    assert!(ocad_tess::tessellate_body(&made, &params).is_ok());
}
