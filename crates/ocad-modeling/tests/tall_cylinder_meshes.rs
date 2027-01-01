//! Meshing cylinders far larger than the deflection asked of them: the
//! surface is straight along its axis, so its triangles may be as long there
//! as they like.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::collections::BTreeMap;

use nalgebra::{Point3, Rotation3, Vector3, center};
use ocad_build::prim;
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder};
use ocad_tess::{TessellationParams, tessellate_body};

const TOL: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

#[test]
#[ignore = "slow: a mesh of over a million triangles; run with cargo xtask ci --full"]
fn slanting_cylinders_mesh_finely_with_few_triangles() {
    const DEFLECTION: f64 = 4.0e-6;
    const RADII: [f64; 2] = [1.0, 0.86];
    let turned = |turn: f64, by: Vector3<f64>| {
        Rigid3::new(
            Rotation3::from_axis_angle(&Vector3::x_axis(), turn).into_inner(),
            by,
        )
    };
    let middle = |radius: f64, turn: f64| {
        let down = Vector3::new(0.0, 0.0, -6.0);
        let tall = prim::cylinder_solid(radius, 12.0).unwrap();
        let place = turned(turn, Vector3::zeros()).compose(&turned(0.0, down));
        ocad_build::transformed_body(&tall, &place)
    };
    let (a, b) = (middle(RADII[0], 0.0), middle(RADII[1], 0.45));
    let common = boolean_with_builder(BoolOp::Common, &a, &b, &TOL).unwrap();

    let mesh = tessellate_body(&common, &TessellationParams::new(DEFLECTION, 0.1)).unwrap();
    assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
    assert!(mesh.triangles.len() < 2_000_000, "{}", mesh.triangles.len());

    let back = turned(-0.45, Vector3::zeros());
    let out = |p: Point3<f64>| {
        let q = back.apply_point(p);
        (p.x.hypot(p.y) - RADII[0]).max(q.x.hypot(q.y) - RADII[1])
    };
    let mut sides: BTreeMap<[u32; 2], usize> = BTreeMap::new();
    let mut worst = 0.0_f64;
    for triangle in &mesh.triangles {
        for k in 0..3 {
            let ends = [triangle[k], triangle[(k + 1) % 3]];
            let [p, q] = ends.map(|v| mesh.vertices[v as usize].into());
            worst = worst.max(out(center(&p, &q)).abs());
            *sides
                .entry([ends[0].min(ends[1]), ends[0].max(ends[1])])
                .or_default() += 1;
        }
    }
    assert!(worst <= 1.01 * DEFLECTION, "{worst:e} off");
    assert!(sides.values().all(|&uses| uses == 2), "not closed");
}
