//! A rod that stands out of a torus, or a hole drilled into it, just above the
//! point where both seams of the torus cross, so that a blend between them
//! takes that point in. Across the tube the round's section is an arc of a
//! ball between a circle and a line, and turning the rod about the torus's
//! axis, off the seams' crossing, changes no volume.
#![allow(clippy::unwrap_used)]

use nalgebra::{Matrix3, Point3, Vector2, Vector3};
use ocad_brep::Body;
use ocad_healing::{HealingOptions, analyze};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, ChamferSpec, boolean_with_builder, chamfer, fillet};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::{PointClass, classify_point, edge_at, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
const MAJOR: f64 = 3.0;
const ROD: f64 = 0.3;
/// How far above the torus's middle plane the rod's axis runs.
const RAISED: f64 = 0.35;
const BALL: f64 = 0.15;

/// The torus with a radial rod joined to it or cut from it, turned by `turn`,
/// and the edge between them.
fn drilled(op: BoolOp, turn: f64) -> (Body, EdgeId) {
    let (s, c) = turn.sin_cos();
    let out = Vector3::new(c, s, 0.0);
    let along = Matrix3::from_columns(&[Vector3::new(-s, c, 0.0), Vector3::z(), out]);
    let rod = ocad_build::prim::cylinder_solid(ROD, 3.5).unwrap();
    let rod =
        ocad_build::transformed_body(&rod, &Rigid3::new(along, out * 2.5 + Vector3::z() * RAISED));
    let torus = ocad_build::prim::torus_solid(MAJOR, 1.0).unwrap();
    let made = boolean_with_builder(op, &torus, &rod, &T).unwrap();
    let (y, z) = (ROD * 0.3_f64.cos(), RAISED + ROD * 0.3_f64.sin());
    let reach = MAJOR + (1.0 - z * z).sqrt();
    let x = (reach * reach - y * y).sqrt();
    let foot = Point3::new(c * x - s * y, s * x + c * y, z);
    let edge = edge_at(&made, foot, 1.0e-6).unwrap().unwrap();
    (made, edge)
}

fn volume(body: &Body) -> f64 {
    solid_volume(body, SolidId(0), &T).unwrap()
}

/// The middle of the round's arc across the tube, above the rod or below it,
/// in `x` and `z`, and the way out of the ball there.
fn arc_middle(above: bool, outside: bool) -> (Vector2<f64>, Vector2<f64>) {
    let side = if above { 1.0 } else { -1.0 };
    let height = RAISED + side * (ROD + BALL);
    let far = if outside { 1.0 + BALL } else { 1.0 - BALL };
    let ball = Vector2::new(MAJOR + (far * far - height * height).sqrt(), height);
    let to_tube = (Vector2::new(MAJOR, 0.0) - ball).normalize();
    let to_tube = if outside { to_tube } else { -to_tube };
    let way = (to_tube - Vector2::y() * side).normalize();
    (ball + way * BALL, way)
}

#[test]
fn a_round_over_the_crossing_of_a_toruss_seams_is_the_balls() {
    for (op, outside) in [(BoolOp::Fuse, true), (BoolOp::Cut, false)] {
        let (body, edge) = drilled(op, 0.0);
        let made = fillet(&body, &[edge], BALL, &T).unwrap();
        assert!(analyze(&made, &HealingOptions::new(T)).is_valid());
        for above in [true, false] {
            let (middle, way) = arc_middle(above, outside);
            for off in [-1.0e-3, 1.0e-3] {
                let p = middle + way * off;
                let p = Point3::new(p.x, 0.0, p.y);
                let class = classify_point(&made, SolidId(0), p, &T).unwrap();
                let solid = (off > 0.0) == outside;
                assert_eq!(class == PointClass::Inside, solid, "{p} {class:?}");
            }
        }
        let (body, edge) = drilled(op, 1.0);
        let turned = fillet(&body, &[edge], BALL, &T).unwrap();
        let (a, b) = (volume(&made), volume(&turned));
        assert!((a - b).abs() < 1.0e-6, "{a} {b}");
    }
}

#[test]
fn a_chamfer_over_the_crossing_is_the_one_beside_it() {
    let spec = ChamferSpec::Symmetric(0.15);
    for op in [BoolOp::Fuse, BoolOp::Cut] {
        let volumes = [0.0, 1.0].map(|turn| {
            let (body, edge) = drilled(op, turn);
            let made = chamfer(&body, &[edge], spec, &T).unwrap();
            assert!(analyze(&made, &HealingOptions::new(T)).is_valid());
            volume(&made) - volume(&body)
        });
        let [a, b] = volumes;
        assert!((a - b).abs() < 1.0e-6, "{a} {b}");
        assert_eq!(a > 0.0, matches!(op, BoolOp::Fuse));
    }
}
