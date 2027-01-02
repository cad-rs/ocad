//! A solid combined with itself: every face lies on one of the other's.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_1_SQRT_2, PI, TAU};

use nalgebra::{Point3, Rotation3, Vector3, Vector4};
use ocad_brep::Body;
use ocad_build::{prim, transformed_body};
use ocad_geom::{BSplineCurve, Curve2, Plane};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, Profile, boolean_with_builder, revolve};
use ocad_topo::SolidId;
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

/// A spheroid turned from two quarters of an ellipse, its outline in the plane
/// at `turn` about a leaning axis.
fn spheroid(wide: f64, tall: f64, turn: f64) -> Body {
    let quarter = |from: [f64; 2], apex: [f64; 2], to: [f64; 2]| {
        let w = FRAC_1_SQRT_2;
        let poles = vec![
            Vector4::new(from[0], from[1], 0.0, 1.0),
            Vector4::new(apex[0], apex[1], 0.0, w),
            Vector4::new(to[0], to[1], 0.0, 1.0),
        ];
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        Curve2::Spline(BSplineCurve::try_new(2, knots, poles).unwrap())
    };
    let lean = Rotation3::from_euler_angles(0.4, -0.7, 0.2);
    let way = lean * Vector3::new(turn.cos(), turn.sin(), 0.0);
    let (origin, up) = (Point3::new(1.0, -2.0, 0.5), lean * Vector3::z());
    let plane = Plane::try_new(origin, way, up).unwrap();
    let axis = vec![
        Vector4::new(0.0, tall, 0.0, 1.0),
        Vector4::new(0.0, -tall, 0.0, 1.0),
    ];
    let axis = BSplineCurve::try_new(1, vec![0.0, 0.0, 1.0, 1.0], axis).unwrap();
    let outline = vec![
        quarter([0.0, -tall], [wide, -tall], [wide, 0.0]),
        quarter([wide, 0.0], [wide, tall], [0.0, tall]),
        Curve2::Spline(axis),
    ];
    revolve(&Profile::new(plane, vec![outline]), origin, up, TAU, &T).unwrap()
}

fn volumes(a: &Body, b: &Body) -> [f64; 3] {
    [BoolOp::Fuse, BoolOp::Common, BoolOp::Cut].map(|op| {
        let made = boolean_with_builder(op, a, b, &T).unwrap();
        let solids = 0..made.topo().len_solids() as u32;
        solids
            .map(|solid| solid_volume(&made, SolidId(solid), &T).unwrap())
            .sum()
    })
}

#[test]
fn a_spheroid_meets_itself_turned_about_its_axis() {
    for (wide, tall) in [(5.0, 2.0), (2.0, 5.0)] {
        let want = 4.0 / 3.0 * PI * wide * wide * tall;
        let one = spheroid(wide, tall, 0.3);
        for turn in [0.3, 1.7, 4.0] {
            let found = volumes(&one, &spheroid(wide, tall, turn));
            for (found, want) in found.into_iter().zip([want, want, 0.0]) {
                assert!((found - want).abs() < 1.0e-6, "{turn}: {found} {want}");
            }
        }
    }
}

#[test]
fn a_solid_with_the_same_edges_and_another_wall_is_not_the_same() {
    let ball = prim::sphere_solid(3.0).unwrap();
    let box_ = prim::box_solid([0.0; 3], 4.0, 4.0, 10.0).unwrap();
    let low = Rigid3::new(nalgebra::Matrix3::identity(), Vector3::new(-2.0, -2.0, 0.0));
    let box_ = transformed_body(&box_, &low);
    // The cap above the box's foot, and the block it leaves: one rim each.
    let cap = boolean_with_builder(BoolOp::Common, &ball, &box_, &T).unwrap();
    let same = volumes(&cap, &cap);
    assert!((same[0] - same[1]).abs() < 1.0e-9 && same[2] == 0.0);
    let left = boolean_with_builder(BoolOp::Cut, &ball, &box_, &T).unwrap();
    let whole = 4.0 / 3.0 * PI * 27.0;
    let [fused, common, cut] = volumes(&cap, &left);
    assert!((fused - whole).abs() < 1.0e-6, "{fused} {whole}");
    assert!(common.abs() < 1.0e-9 && (cut - same[0]).abs() < 1.0e-6);
}
