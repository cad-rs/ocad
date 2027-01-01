//! A box and a copy of it all but in the same place: the volumes of their
//! union, intersection and difference must still add up.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use nalgebra::{Rotation3, Unit, Vector3};
use ocad_brep::Body;
use ocad_build::{prim, transformed_body};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder};
use ocad_topo::SolidId;
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
const SIZE: [f64; 3] = [6.0, 3.0, 7.0];

fn volume(body: &Body) -> f64 {
    let solids = 0..body.topo().len_solids() as u32;
    let volumes = solids.map(|k| solid_volume(body, SolidId(k), &T).unwrap());
    volumes.sum()
}

fn adds_up(a: &Body, b: &Body, what: &str) {
    let of = |op| volume(&boolean_with_builder(op, a, b, &T).unwrap());
    let [fuse, common, cut] = [BoolOp::Fuse, BoolOp::Common, BoolOp::Cut].map(of);
    let (one, other) = (volume(a), volume(b));
    let near = |x: f64, y: f64| (x - y).abs() < 1.0e-4;
    assert!(
        near(fuse + common, one + other),
        "{what}: {fuse} and {common}"
    );
    assert!(near(cut + common, one), "{what}: {cut} and {common}");
    assert!(common > 0.999 * one, "{what}: {common}");
}

/// About the box's middle.
fn turned(body: &Body, axis: Vector3<f64>, angle: f64) -> Body {
    let middle = Vector3::from(SIZE) * 0.5;
    let turn = Rotation3::from_axis_angle(&Unit::new_normalize(axis), angle);
    let about = Rigid3::new(*turn.matrix(), middle - turn * middle);
    transformed_body(body, &about)
}

#[test]
fn a_copy_turned_a_hair() {
    let block = prim::box_solid([0.0; 3], SIZE[0], SIZE[1], SIZE[2]).unwrap();
    for axis in [Vector3::new(1.0, 2.0, 3.0), Vector3::new(-3.0, 1.0, 0.5)] {
        for angle in [5.0e-5, 1.0e-4, 3.0e-4, 1.0e-3] {
            let copy = turned(&block, axis, angle);
            adds_up(&block, &copy, &format!("{axis:?} by {angle}"));
        }
    }
}

/// One face moved by ten times the tolerance, give or take the rounding.
#[test]
fn a_copy_with_one_face_moved() {
    let [x, y, z] = SIZE;
    let block = prim::box_solid([0.0; 3], x, y, z).unwrap();
    let pose = |body: &Body| turned(body, Vector3::new(0.3, -0.8, 0.5), 1.1);
    for off in [5.0e-7, 1.0e-6, 2.0e-6] {
        for size in [[x + off, y, z], [x, y + off, z], [x, y, z + off]] {
            let copy = prim::box_solid([0.0; 3], size[0], size[1], size[2]).unwrap();
            adds_up(&pose(&block), &pose(&copy), &format!("{size:?}"));
        }
    }
}
