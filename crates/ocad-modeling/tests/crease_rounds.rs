//! An upright edge rounded after the two edges it runs into, by more than
//! they were: the chain goes on down the crease of the two, where its ball
//! does not fit.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::f64::consts::{FRAC_PI_4, SQRT_2};

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::Body;
use ocad_build::{prim, transformed_body};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder, fillet};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::{edge_at, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
const WIDE: f64 = 16.0;
const TALL: f64 = 9.0;
const EARLIER: f64 = 1.5;

fn at(body: &Body, p: [f64; 3]) -> EdgeId {
    edge_at(body, Point3::from(p), 1.0e-6)
        .unwrap()
        .expect("an edge there")
}

fn volume(body: &Body) -> f64 {
    let solids = 0..body.topo().len_solids() as u32;
    let volumes = solids.map(|k| solid_volume(body, SolidId(k), &T).unwrap());
    volumes.sum()
}

/// A block with two top edges rounded, and then the upright at their corner.
fn rounded(radius: f64) -> Body {
    let block = prim::box_solid([0.0; 3], WIDE, WIDE, TALL).unwrap();
    let top = [at(&block, [7.0, 0.0, TALL]), at(&block, [0.0, 7.0, TALL])];
    let first = fillet(&block, &top, EARLIER, &T).unwrap();
    fillet(&first, &[at(&first, [0.0, 0.0, 4.0])], radius, &T).unwrap()
}

/// What the balls of the widest radius leave at least, and the block after
/// the first rounds less the upright's round below them at most.
#[test]
fn a_wider_round_dies_out_on_the_crease() {
    for radius in [EARLIER + 2.0e-6, 1.8] {
        let spandrel = |r: f64| r * r * (1.0 - FRAC_PI_4);
        let sides = 2.0 * (WIDE - radius) * spandrel(EARLIER);
        let block = WIDE * WIDE * TALL;
        // The last ball leaves an octant of itself in the corner's cube.
        let octant = std::f64::consts::PI * radius.powi(3) / 6.0;
        let corner = radius.powi(3) - octant;
        let upright = (TALL - radius) * spandrel(radius);
        let least = block - sides - upright - corner;
        let most = block - sides - upright;
        let found = volume(&rounded(radius));
        assert!(
            least - 1.0e-6 < found && found < most,
            "{found} at {radius}"
        );
    }
}

/// The ball's seam passes the short edge between the rounds within 2e-6 of
/// its end.
#[test]
fn a_cut_with_its_seam_by_a_vertex_keeps_both_parts() {
    let radius = EARLIER + 2.0e-6;
    let body = rounded(radius);
    let center = Vector3::new(radius, radius, TALL - radius);
    let ball = prim::sphere_solid(radius * (1.0 + SQRT_2)).unwrap();
    let ball = transformed_body(&ball, &Rigid3::new(Matrix3::identity(), center));
    let part = |op| volume(&boolean_with_builder(op, &body, &ball, &T).unwrap());
    let (cut, common) = (part(BoolOp::Cut), part(BoolOp::Common));
    assert!(common > 1.0);
    assert!(
        (cut + common - volume(&body)).abs() < 1.0e-5,
        "{cut} {common}"
    );
}
