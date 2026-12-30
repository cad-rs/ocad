//! Balls that touch or nearly touch what is round them.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::Body;
use ocad_build::prim;
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder};
use ocad_topo::SolidId;

const TOL: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn ball(radius: f64, center: [f64; 3]) -> Body {
    let ball = prim::sphere_solid(radius).unwrap();
    let shift = Rigid3::new(Matrix3::identity(), Vector3::from(center));
    ocad_build::transformed_body(&ball, &shift)
}

fn volume(body: &Body) -> f64 {
    ocad_topoalgo::solid_volume(body, SolidId(0), &TOL).unwrap()
}

/// A ball that fills a cylinder's bore touches it along a circle and shares
/// all of itself with it.
#[test]
fn a_ball_as_wide_as_the_bore_lies_inside() {
    for (radius, height, at) in [
        (4.697929924728902, 17.231369335569607, 11.500096953837161),
        (3.4289705490069418, 10.327324880443907, 6.25498094613429),
    ] {
        let rod = prim::cylinder_solid(radius, height).unwrap();
        let ball = ball(radius, [0.0, 0.0, at]);
        let whole = volume(&rod);
        let union = boolean_with_builder(BoolOp::Fuse, &rod, &ball, &TOL).unwrap();
        assert!((volume(&union) - whole).abs() <= 1.0e-9 * whole);
        let common = boolean_with_builder(BoolOp::Common, &rod, &ball, &TOL).unwrap();
        let inside = volume(&ball);
        assert!((volume(&common) - inside).abs() <= 1.0e-9 * inside);
    }
}

/// The gap between a ball and a box edge or corner, far smaller than the ball.
#[test]
fn a_ball_a_hair_off_an_edge_has_its_distance() {
    let side = 5.0;
    let block = prim::box_solid([0.0; 3], side, side, side).unwrap();
    for (gap, radius) in [(5.0e-4, 3.2), (1.0e-2, 3.2), (5.0e-4, 40.0)] {
        for towards in [
            Vector3::new(0.4, 0.0, 0.9),
            Vector3::new(0.3, 0.8, 0.5),
            Vector3::new(0.0, 0.0, 1.0),
        ] {
            let corner = Point3::new(
                if towards.x > 0.0 { side } else { 2.1 },
                if towards.y > 0.0 { side } else { 3.4 },
                side,
            );
            let center = corner + towards.normalize() * (radius + gap);
            let ball = ball(radius, center.into());
            let got = ocad_topoalgo::distance(&block, &ball, &TOL).unwrap();
            assert!((got - gap).abs() <= 1.0e-9, "{gap} {radius}: {got}");
        }
    }
}
