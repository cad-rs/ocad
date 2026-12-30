//! Booleans of solids that only touch along a line.
#![allow(clippy::unwrap_used, clippy::expect_used, missing_docs)]

use std::f64::consts::PI;

use nalgebra::{Matrix3, Vector3};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, cylinder_solid};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder};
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
