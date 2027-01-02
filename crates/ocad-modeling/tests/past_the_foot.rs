//! A pocket that widens downwards in the side of a cylinder, its rim rounded.
//! Small rounds end on the wall. Wider ones run past the wall's foot on two
//! sides, which must not be answered with a wall whose edges cross.
#![allow(clippy::unwrap_used)]

use nalgebra::{Matrix3, Vector3};
use ocad_build::{prim, transformed_body};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder, fillet};
use ocad_tess::{TessellationParams, tessellate_body};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

#[test]
fn a_round_past_the_foot_of_its_wall_is_whole_or_refused() {
    let lying = Matrix3::new(0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0);
    let bar = prim::cylinder_solid(8.0, 30.0).unwrap();
    let bar = transformed_body(&bar, &Rigid3::new(lying, Vector3::new(-15.0, 0.0, 0.0)));
    let cone = prim::cone_solid(4.0, 2.0, 6.0).unwrap();
    let raised = Rigid3::new(Matrix3::identity(), Vector3::new(0.0, 0.0, 6.0));
    let cone = transformed_body(&cone, &raised);
    let body = boolean_with_builder(BoolOp::Cut, &bar, &cone, &T).unwrap();
    // The rim is the one edge whose every place is on the bar and the cone.
    let rim: Vec<EdgeId> = (0..body.topo().len_edges() as u32)
        .map(EdgeId)
        .filter(|&edge| {
            let geometry = body.edge(edge).unwrap();
            let (from, to) = geometry.range;
            (0..=8).all(|k| {
                let p = geometry
                    .curve
                    .point(from + (to - from) * f64::from(k) / 8.0);
                let p = p.unwrap();
                let wall = 4.0 - (p.z - 6.0) / 3.0;
                (p.y.hypot(p.z) - 8.0).abs() < 1.0e-5 && (p.x.hypot(p.y) - wall).abs() < 1.0e-5
            })
        })
        .collect();
    let before = solid_volume(&body, SolidId(0), &T).unwrap();
    let mut answered = 0;
    for r in [0.2, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0] {
        let Ok(round) = fillet(&body, &rim, r, &T) else {
            continue;
        };
        answered += 1;
        let mesh = tessellate_body(&round, &TessellationParams::new(0.01, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{r}: {:?}", mesh.errors);
        assert!(solid_volume(&round, SolidId(0), &T).unwrap() < before);
    }
    assert!(answered >= 2, "the small rounds are refused too");
}
