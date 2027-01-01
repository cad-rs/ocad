//! Faces offset past where some of them close, holes widened by moving their
//! walls, and plane sections cut straight from the surfaces. Volumes and areas
//! are closed forms.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::collections::BTreeMap;
use std::f64::consts::PI;

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::prim;
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, OffsetJoin, OffsetOptions, boolean_with_builder, plane_section};
use ocad_topo::{EdgeId, FaceId, SolidId};

const TOL: Tolerances = Tolerances {
    linear: 1.0e-9,
    angular: 1.0e-9,
};

fn at(body: &Body, by: [f64; 3]) -> Body {
    ocad_build::transformed_body(body, &Rigid3::new(Matrix3::identity(), Vector3::from(by)))
}

fn offset(body: &Body, by: f64, goes: impl Fn(&Surface) -> bool) -> f64 {
    let moves: BTreeMap<FaceId, f64> = (0..body.topo().len_faces() as u32)
        .map(FaceId)
        .filter(|&face| goes(&body.face(face).unwrap().surface))
        .map(|face| (face, by))
        .collect();
    let options = OffsetOptions {
        join: OffsetJoin::Sharp,
        certify: false,
    };
    let made = ocad_modeling::offset_per_face(body, &moves, &options, &TOL).unwrap();
    ocad_topoalgo::solid_volume(&made, SolidId(0), &TOL).unwrap()
}

fn close(got: f64, want: f64) {
    assert!((got - want).abs() <= 1.0e-8 * want, "{got} {want}");
}

fn drilled() -> Body {
    let plate = prim::box_solid([0.0; 3], 20.0, 20.0, 10.0).unwrap();
    let hole = at(
        &prim::cylinder_solid(3.0, 12.0).unwrap(),
        [10.0, 10.0, -1.0],
    );
    boolean_with_builder(BoolOp::Cut, &plate, &hole, &TOL).unwrap()
}

#[test]
fn rounds_that_close_leave_sharp_corners() {
    let plate = prim::box_solid([0.0; 3], 9.0, 7.0, 5.0).unwrap();
    let upright: Vec<EdgeId> = (0..plate.topo().len_edges() as u32)
        .map(EdgeId)
        .filter(|&e| {
            matches!(&plate.edge(e).unwrap().curve, Curve3::Line(l)
                if l.derivative().cross(&Vector3::z()).norm() < 1.0e-9)
        })
        .collect();
    let rounded = ocad_modeling::fillet(&plate, &upright, 1.0, &TOL).unwrap();
    close(offset(&rounded, -1.0, |_| true), 7.0 * 5.0 * 3.0);
}

/// A stem on a foot with a round at its root, grown by more than the round.
#[test]
fn a_root_round_closes_as_its_stem_grows() {
    let (foot, stem, round, by) = (7.0, 2.5, 1.5, 2.0);
    let low = prim::cylinder_solid(foot, 3.0).unwrap();
    let high = prim::cylinder_solid(stem, 9.0).unwrap();
    let plain = boolean_with_builder(BoolOp::Fuse, &low, &high, &TOL).unwrap();
    let root = Point3::new(0.0, stem, 3.0);
    let root = ocad_topoalgo::edge_at(&plain, root, 1.0e-6)
        .unwrap()
        .unwrap();
    let rounded = ocad_modeling::fillet(&plain, &[root], round, &TOL).unwrap();
    let (foot, stem) = (foot + by, stem + by);
    let want = PI * (foot * foot * (3.0 + 2.0 * by) + stem * stem * 6.0);
    close(offset(&rounded, by, |_| true), want);
}

/// A hole's wall faces its axis: moved inward it widens, even by its own
/// radius or more.
#[test]
fn a_hole_widens_past_its_own_radius() {
    for (by, radius) in [(1.0, 2.0), (-1.0, 4.0), (-3.0, 6.0), (-4.0, 7.0)] {
        let got = offset(&drilled(), by, |s| matches!(s, Surface::Cylinder(_)));
        close(got, 4000.0 - 10.0 * PI * radius * radius);
    }
}

#[test]
fn a_plane_cuts_a_section_with_its_holes() {
    let cut =
        |z: f64| plane_section(&drilled(), Point3::new(0.0, 0.0, z), Vector3::z(), &TOL).unwrap();
    close(cut(4.0).unwrap().area, 400.0 - 9.0 * PI);
    // The plane of a face has no one section.
    assert!(cut(10.0).is_none());
}

#[test]
fn a_plane_cuts_a_ball_near_its_pole() {
    let ball = prim::sphere_solid(5.0).unwrap();
    for z in [0.0, 3.0, 4.999] {
        let normal = Vector3::new(0.3, -0.5, 1.0).normalize();
        let cut = plane_section(&ball, Point3::from(normal * z), normal, &TOL).unwrap();
        close(cut.unwrap().area, PI * (25.0 - z * z));
    }
}
