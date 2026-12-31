//! Results that touch themselves along a whole edge: each wedge of material
//! there has the edge to itself, and what only touches is a solid of its own.
#![allow(clippy::unwrap_used)]

use std::f64::consts::PI;

use nalgebra::{Rotation3, Vector3};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, cone_solid, cylinder_solid, sphere_solid, torus_solid};
use ocad_build::transformed_body;
use ocad_healing::{HealingOptions, analyze};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder};
use ocad_topo::SolidId;
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volumes(body: &Body) -> Vec<f64> {
    let mut all: Vec<f64> = (0..body.topo().len_solids() as u32)
        .map(|solid| solid_volume(body, SolidId(solid), &T).unwrap())
        .collect();
    all.sort_by(f64::total_cmp);
    all
}

fn sound(body: &Body) {
    let report = analyze(body, &HealingOptions::new(T));
    assert!(report.defects.is_empty(), "{:?}", report.defects);
}

fn moved(body: &Body, to: [f64; 3]) -> Body {
    transformed_body(
        body,
        &Rigid3::new(Rotation3::identity().into_inner(), Vector3::from(to)),
    )
}

#[test]
fn a_bore_up_to_a_cones_side_leaves_a_ring_and_its_tip() {
    let cone = cone_solid(6.0, 0.0, 4.0).unwrap();
    let bore = cylinder_solid(1.5, 3.0).unwrap();
    let made = boolean_with_builder(BoolOp::Cut, &cone, &bore, &T).unwrap();
    let (tip, bored) = (0.75 * PI, 6.75 * PI);
    let got = volumes(&made);
    assert_eq!(got.len(), 2);
    assert!((got[0] - tip).abs() < 1.0e-6, "{got:?}");
    assert!(
        (got[1] - (48.0 * PI - tip - bored)).abs() < 1.0e-6,
        "{got:?}"
    );
    sound(&made);
}

#[test]
fn a_ball_in_the_hole_of_a_ring_stays_a_solid_of_its_own() {
    // They touch round a circle above the ring's middle plane.
    let (major, minor, up) = (4.0_f64, 1.0_f64, 1.5);
    let radius = major.hypot(up) - minor;
    let ring = torus_solid(major, minor).unwrap();
    let ball = moved(&sphere_solid(radius).unwrap(), [0.0, 0.0, up]);
    let made = boolean_with_builder(BoolOp::Fuse, &ring, &ball, &T).unwrap();
    let mut want = [
        2.0 * PI * PI * major * minor * minor,
        4.0 / 3.0 * PI * radius.powi(3),
    ];
    want.sort_by(f64::total_cmp);
    let got = volumes(&made);
    assert_eq!(got.len(), 2);
    assert!(got.iter().zip(want).all(|(a, b)| (a - b).abs() < 1.0e-6));
    sound(&made);
}

#[test]
fn a_ring_tube_filled_across_by_a_ball_keeps_two_sharp_ends() {
    let ring = torus_solid(6.0, 2.0).unwrap();
    let ball = moved(&sphere_solid(2.0).unwrap(), [0.0, 6.0, 0.0]);
    let made = boolean_with_builder(BoolOp::Cut, &ring, &ball, &T).unwrap();
    let want = 48.0 * PI * PI - 32.0 / 3.0 * PI;
    let got = volumes(&made);
    assert!(
        got.len() == 1 && (got[0] - want).abs() < 1.0e-6,
        "{got:?} {want}"
    );
    sound(&made);
}

/// Blocks that touch along an edge are two solids with a vertex each at its
/// ends; another Boolean brings the edge together and parts it again.
#[test]
fn blocks_touching_along_an_edge_come_through_a_further_union() {
    let block = |at: [f64; 3], x, y, z| moved(&box_solid([0.0; 3], x, y, z).unwrap(), at);
    let fuse = |a: &Body, b: &Body| boolean_with_builder(BoolOp::Fuse, a, b, &T).unwrap();
    let pair = fuse(
        &block([0.0, 3.0, 2.0], 5.0, 2.0, 1.0),
        &block([0.0, 1.0, 3.0], 3.0, 2.0, 1.0),
    );
    assert_eq!(volumes(&pair).len(), 2);
    sound(&pair);
    let more = fuse(&pair, &block([4.0, 2.0, 4.0], 2.0, 3.0, 2.0));
    let got = volumes(&more);
    assert_eq!(got.len(), 3);
    let want = [6.0, 10.0, 12.0];
    assert!(got.iter().zip(want).all(|(a, b)| (a - b).abs() < 1.0e-9));
    sound(&more);
}
