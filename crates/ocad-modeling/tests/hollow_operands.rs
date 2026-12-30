//! Booleans of empty operands and of solids with cavities.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::f64::consts::PI;

use nalgebra::{Rotation3, Vector3};
use ocad_brep::Body;
use ocad_build::prim;
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder};
use ocad_topo::SolidId;

const TOL: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    (0..body.topo().len_solids() as u32)
        .map(|solid| ocad_topoalgo::solid_volume(body, SolidId(solid), &TOL).unwrap())
        .sum()
}

fn close(got: f64, want: f64) {
    assert!((got - want).abs() <= 1.0e-6 * (1.0 + want), "{got} {want}");
}

/// A block with two cavities no face of the other operand reaches: one falls
/// to the common part, one to the rest, each once.
#[test]
fn a_cavity_is_taken_out_once() {
    let block = prim::box_solid([0.0; 3], 20.0, 20.0, 20.0).unwrap();
    let shift = Rigid3::new(
        Rotation3::identity().into_inner(),
        Vector3::new(5.0, 10.0, 10.0),
    );
    let ball = ocad_build::transformed_body(&prim::sphere_solid(2.0).unwrap(), &shift);
    let hole = prim::box_solid([14.0, 9.0, 9.0], 2.0, 3.0, 1.0).unwrap();
    let mut hollow = block;
    for tool in [&ball, &hole] {
        hollow = boolean_with_builder(BoolOp::Cut, &hollow, tool, &TOL).unwrap();
    }
    let turn = Rotation3::from_euler_angles(0.3, 0.2, 0.1);
    let tool = ocad_build::transformed_body(
        &prim::box_solid([-60.0, -40.0, -40.0], 60.0, 80.0, 80.0).unwrap(),
        &Rigid3::new(turn.into_inner(), Vector3::new(10.0, 10.0, 10.0)),
    );
    let whole = 8000.0 - 4.0 / 3.0 * PI * 8.0 - 6.0;
    close(volume(&hollow), whole);
    let common = boolean_with_builder(BoolOp::Common, &hollow, &tool, &TOL).unwrap();
    let rest = boolean_with_builder(BoolOp::Cut, &hollow, &tool, &TOL).unwrap();
    // The plane passes the block's centre, which halves the block.
    close(volume(&common), 4000.0 - 4.0 / 3.0 * PI * 8.0);
    close(volume(&rest), 4000.0 - 6.0);
}

#[test]
fn an_empty_operand_leaves_the_other_as_it_is() {
    let block = prim::box_solid([0.0; 3], 1.0, 2.0, 3.0).unwrap();
    let nothing = Body::new();
    for (op, a, b, want) in [
        (BoolOp::Fuse, &nothing, &block, 6.0),
        (BoolOp::Fuse, &block, &nothing, 6.0),
        (BoolOp::Cut, &block, &nothing, 6.0),
        (BoolOp::Cut, &nothing, &block, 0.0),
        (BoolOp::Common, &block, &nothing, 0.0),
        (BoolOp::Common, &nothing, &nothing, 0.0),
    ] {
        let made = boolean_with_builder(op, a, b, &TOL).unwrap();
        close(volume(&made), want);
    }
}
