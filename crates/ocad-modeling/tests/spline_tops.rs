//! Solids standing on a spline face: joined flush with its edge, and blended
//! down to it. The top is a spline whose shape is the plane
//! `z = 5 + x/10 + y/20`, so the volumes are closed forms.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::f64::consts::PI;

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_build::prim;
use ocad_geom::Plane;
use ocad_math::Tolerances;
use ocad_modeling::{BlendError, BoolOp, ChamferSpec, boolean_with_builder};
use ocad_topo::{EdgeId, SolidId};

const TOL: Tolerances = Tolerances {
    linear: 1.0e-9,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    assert_eq!(body.topo().len_solids(), 1);
    ocad_topoalgo::solid_volume(body, SolidId(0), &TOL).unwrap()
}

fn close(got: f64, want: f64) {
    assert!((got - want).abs() <= 1.0e-9 * (1.0 + want), "{got} {want}");
}

/// The edge that has both points on it.
fn edge_with(body: &Body, points: [[f64; 3]; 2]) -> EdgeId {
    (0..body.topo().len_edges() as u32)
        .map(EdgeId)
        .find(|&edge| {
            let geometry = body.edge(edge).unwrap();
            points.iter().all(|&p| {
                ocad_geom::project::curve_closest_point(
                    &geometry.curve,
                    geometry.range,
                    Point3::from(p),
                )
                .is_ok_and(|(_, d)| d < 1.0e-6)
            })
        })
        .expect("an edge through the points")
}

fn top(x: f64, y: f64) -> f64 {
    5.0 + x / 10.0 + y / 20.0
}

fn slab() -> Body {
    let base = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let third = 20.0 / 3.0;
    let heights: Vec<Vec<f64>> = (0..4)
        .map(|i| {
            (0..4)
                .map(|j| top(f64::from(i) * third, f64::from(j) * third))
                .collect()
        })
        .collect();
    ocad_modeling::height_field_block(&base, [20.0, 20.0], [&knots, &knots], &heights, &TOL)
        .unwrap()
}

/// The post's front side lies in the slab's, so its upright edges end on the
/// top's edge and not inside a face.
#[test]
fn a_flush_post_joins_a_spline_top_and_is_blended_down_to_it() {
    let slab = slab();
    let post = prim::box_solid([8.0, 0.0, 1.0], 4.0, 4.0, 14.0).unwrap();
    let shared = 16.0 * (top(10.0, 2.0) - 1.0);
    let whole = 400.0 * top(10.0, 10.0);
    let joined = boolean_with_builder(BoolOp::Fuse, &slab, &post, &TOL).unwrap();
    close(volume(&joined), whole + 224.0 - shared);
    let common = boolean_with_builder(BoolOp::Common, &slab, &post, &TOL).unwrap();
    close(volume(&common), shared);
    let rest = boolean_with_builder(BoolOp::Cut, &slab, &post, &TOL).unwrap();
    close(volume(&rest), whole - shared);

    let options = ocad_healing::HealingOptions::new(TOL);
    let joined = ocad_healing::unify_planar_faces(&joined, &options)
        .unwrap()
        .body;
    // Both blends run down to the sloping top, not to a level stop.
    let edge = edge_with(&joined, [[12.0, 0.0, 8.0], [12.0, 0.0, 14.0]]);
    let cut = ocad_modeling::chamfer(&joined, &[edge], ChamferSpec::Symmetric(1.0), &TOL).unwrap();
    let above = 15.0 - top(12.0 - 1.0 / 3.0, 1.0 / 3.0);
    close(volume(&cut), volume(&joined) - 0.5 * above);
    let round = ocad_modeling::fillet(&joined, &[edge], 1.0, &TOL).unwrap();
    // The corner's centroid, from either side it is cut from.
    let area = 1.0 - PI / 4.0;
    let inward = (0.5 - (PI / 4.0) * (1.0 - 4.0 / (3.0 * PI))) / area;
    let above = 15.0 - top(12.0 - inward, inward);
    close(volume(&round), volume(&joined) - area * above);
}

/// A ball that cannot sit between the faces is refused as such, and not as a
/// shape no construction knows.
#[test]
fn a_ball_too_wide_for_its_faces_is_an_invalid_input() {
    let refused = |made: Result<Body, BlendError>| {
        assert!(
            matches!(made, Err(BlendError::InvalidInput(_))),
            "{:?}",
            made.err()
        );
    };
    // Growing past the narrower face.
    let block = prim::box_solid([0.0; 3], 5.0, 4.0, 7.0).unwrap();
    let edge = edge_with(&block, [[5.0, 4.0, 1.0], [5.0, 4.0, 6.0]]);
    let from = Point3::new(5.0, 4.0, 0.0);
    refused(ocad_modeling::fillet_variable(
        &block, edge, from, 0.8, 4.4, &TOL,
    ));
    ocad_modeling::fillet_variable(&block, edge, from, 0.8, 3.0, &TOL).unwrap();
    // Half a rod: no ball wider than half its radius touches flat and round.
    let rod = prim::cylinder_solid(4.0, 10.0).unwrap();
    let half = prim::box_solid([-9.0, 0.0, -1.0], 18.0, 9.0, 12.0).unwrap();
    let half = boolean_with_builder(BoolOp::Common, &rod, &half, &TOL).unwrap();
    let every: Vec<EdgeId> = (0..half.topo().len_edges() as u32).map(EdgeId).collect();
    refused(ocad_modeling::fillet(&half, &every, 2.001, &TOL));
    // The rim of a deep slot in a ball: its round never leaves the slot.
    let ball = prim::sphere_solid(8.0).unwrap();
    let slot = prim::box_solid([1.5, -3.0, 0.0], 1.5, 6.0, 10.0).unwrap();
    let slotted = boolean_with_builder(BoolOp::Cut, &ball, &slot, &TOL).unwrap();
    let rim = |y: f64| [3.0, y, (64.0 - 9.0 - y * y).sqrt()];
    let edge = edge_with(&slotted, [rim(1.0), rim(2.0)]);
    refused(ocad_modeling::fillet(&slotted, &[edge], 2.4, &TOL));
    ocad_modeling::fillet(&slotted, &[edge], 0.5, &TOL).unwrap();
}
