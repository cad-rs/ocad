//! A round along an edge that turns from convex to concave, and a smooth
//! round against a curved face.
#![allow(clippy::unwrap_used)]

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Surface};
use ocad_build::prim;
use ocad_geom::Plane;
use ocad_healing::{HealingOptions, analyze, unify_planar_faces};
use ocad_math::Tolerances;
use ocad_modeling::{BoolOp, boolean_with_builder, fillet, fillet_g2};
use ocad_topo::{EdgeId, FaceId, SolidId};
use ocad_topoalgo::{edge_at, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn edge(body: &Body, at: [f64; 3]) -> EdgeId {
    edge_at(body, Point3::from(at), 1.0e-6).unwrap().unwrap()
}

fn sound(body: &Body) {
    let report = analyze(body, &HealingOptions::new(T));
    assert!(report.defects.is_empty(), "{:?}", report.defects);
}

fn volume(body: &Body) -> f64 {
    solid_volume(body, SolidId(0), &T).unwrap()
}

/// A block level at `z = 10` beside one whose top is `z = 10 + x y / 50`.
fn level_beside_a_saddle() -> Body {
    let base = Plane::try_new(Point3::new(0.0, -10.0, 0.0), Vector3::x(), Vector3::y()).unwrap();
    let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let third = |k: u8, size: f64| f64::from(k) * size / 3.0;
    let height = |i, j| 10.0 + third(i, 10.0) * (third(j, 20.0) - 10.0) / 50.0;
    let heights: Vec<Vec<f64>> = (0..4)
        .map(|i| (0..4).map(|j| height(i, j)).collect())
        .collect();
    let saddle =
        ocad_modeling::height_field_block(&base, [10.0, 20.0], [&knots, &knots], &heights, &T)
            .unwrap();
    let level = prim::box_solid([-10.0, -10.0, 0.0], 10.0, 20.0, 10.0).unwrap();
    let body = boolean_with_builder(BoolOp::Fuse, &level, &saddle, &T).unwrap();
    unify_planar_faces(&body, &HealingOptions::new(T))
        .unwrap()
        .body
}

/// Half a turn about the x axis at `z = 10` swaps the solid with the air, so
/// the round adds at one end what it takes off at the other.
#[test]
#[ignore = "slow: a round along an edge that turns over; run with cargo xtask ci --full"]
fn a_round_turns_over_where_its_faces_touch() {
    let body = level_beside_a_saddle();
    let made = fillet(&body, &[edge(&body, [0.0, 3.0, 10.0])], 1.0, &T).unwrap();
    sound(&made);
    assert_eq!(made.topo().len_faces(), body.topo().len_faces() + 2);
    let got = volume(&made);
    assert!((got - 4000.0).abs() < 1.0e-6, "{got}");
}

#[test]
fn a_smooth_round_takes_up_a_balls_curvature() {
    const R: f64 = 6.0;
    let ball = prim::sphere_solid(R).unwrap();
    let post = prim::box_solid([-1.0, -1.5, 1.0], 3.0, 3.0, 9.0).unwrap();
    let body = boolean_with_builder(BoolOp::Fuse, &ball, &post, &T).unwrap();
    let foot = edge(&body, [-1.0, 0.0, (R * R - 1.0).sqrt()]);
    let made = fillet_g2(&body, &[foot], 0.3, 0.35, &T).unwrap();
    sound(&made);
    assert!(volume(&made) > volume(&body));

    let round = (0..made.topo().len_faces() as u32)
        .find_map(|face| match &made.face(FaceId(face)).unwrap().surface {
            Surface::Spline(round) => Some(round.clone()),
            _ => None,
        })
        .unwrap();
    let ((u0, u1), (v0, v1)) = round.domain();
    let u = 0.5 * (u0 + u1);
    let bends = [(v0, 1.0), (v1, -1.0)].map(|(from, way)| {
        let step = way * 1.0e-3 * (v1 - v0);
        let at = |k: f64| {
            let place = round.point_and_derivatives(u, from + k * step);
            place.unwrap().0.coords
        };
        let first = at(1.0) * 4.0 - at(0.0) * 3.0 - at(2.0);
        let second = at(0.0) * 2.0 - at(1.0) * 5.0 + at(2.0) * 4.0 - at(3.0);
        let bend = 4.0 * first.cross(&second).norm() / first.norm().powi(3);
        let on_the_ball = (at(0.0).norm() - R).abs() < 1.0e-6;
        (on_the_ball, bend)
    });
    assert_eq!(bends.iter().filter(|(on, _)| *on).count(), 1);
    for (on_the_ball, bend) in bends {
        let want = if on_the_ball { 1.0 / R } else { 0.0 };
        assert!((bend - want).abs() < 1.0e-3, "{bend} {want}");
    }
}
