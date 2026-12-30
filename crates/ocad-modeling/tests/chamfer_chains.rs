//! Chamfers that run on along the smooth chain of the edge they name.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{PI, TAU};

use nalgebra::Point3;
use ocad_brep::Body;
use ocad_build::prim::{box_solid, cylinder_solid, sphere_solid};
use ocad_healing::{HealingOptions, analyze};
use ocad_math::Tolerances;
use ocad_modeling::{
    BoolOp, ChamferRequest, ChamferSpec, boolean_with_builder, chamfer, chamfer_edges, fillet,
};
use ocad_topo::{EdgeId, FaceId, SolidId};
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
const WIDE: f64 = 12.0;
const DEEP: f64 = 8.0;
const TALL: f64 = 5.0;
const CORNER: f64 = 2.0;

fn volume(body: &Body) -> f64 {
    solid_volume(body, SolidId(0), &T).unwrap()
}

fn edge(body: &Body, at: [f64; 3]) -> EdgeId {
    let found = ocad_topoalgo::edge_at(body, Point3::from(at), 1.0e-6);
    found.unwrap().unwrap()
}

fn is_sound(body: &Body) {
    let defects = analyze(body, &HealingOptions::new(T)).defects;
    assert!(defects.is_empty(), "{defects:?}");
}

/// A block with its four upright edges rounded.
fn rounded_block() -> Body {
    let block = box_solid([0.0; 3], WIDE, DEEP, TALL).unwrap();
    let corners = [[0.0, 0.0], [WIDE, 0.0], [WIDE, DEEP], [0.0, DEEP]];
    let uprights = corners.map(|[x, y]| edge(&block, [x, y, 2.0]));
    fillet(&block, &uprights, CORNER, &T).unwrap()
}

/// What a chamfer `out` across the top and `down` the walls takes off the
/// top loop: the triangle along the straight runs, and turned at the corners.
fn taken(out: f64, down: f64) -> f64 {
    let straight = 2.0 * (WIDE + DEEP - 4.0 * CORNER);
    out * down / 2.0 * (straight + TAU * (CORNER - out / 3.0))
}

#[test]
fn a_chamfer_runs_round_the_top_of_a_rounded_block() {
    let block = rounded_block();
    // Named by a straight edge, or by one of the corners.
    let slant = CORNER * (1.0 - 0.5_f64.sqrt());
    for at in [[5.0, 0.0, TALL], [slant, slant, TALL]] {
        let named = edge(&block, at);
        let made = chamfer(&block, &[named], ChamferSpec::Symmetric(0.8), &T).unwrap();
        let error = volume(&block) - volume(&made) - taken(0.8, 0.8);
        assert!(error.abs() < 1.0e-6, "{error}");
        is_sound(&made);
    }
}

#[test]
fn two_distances_keep_to_their_faces_round_a_chain() {
    let block = rounded_block();
    let named = edge(&block, [5.0, 0.0, TALL]);
    let faces = (0..block.topo().len_faces() as u32).map(FaceId);
    let beside = faces.filter(|&face| {
        let mut uses = block.topo().iter_face_edge_uses(face);
        uses.any(|use_| use_.edge == named)
    });
    for face in beside {
        let at = Point3::new(5.0, 0.0, TALL);
        let normal = ocad_topoalgo::face_normal_at(&block, face, at).unwrap();
        let (out, down) = if normal.z > 0.5 {
            (1.2, 0.6)
        } else {
            (0.6, 1.2)
        };
        let request = ChamferRequest {
            edge: named,
            spec: ChamferSpec::TwoDistances(1.2, 0.6),
            face: Some(face),
        };
        let made = chamfer_edges(&block, &[request], &T).unwrap();
        let error = volume(&block) - volume(&made) - taken(out, down);
        assert!(error.abs() < 1.0e-6, "{error}");
        is_sound(&made);
    }
}

#[test]
fn a_bore_through_a_ball_is_chamfered_by_straight_distances() {
    let (ball, bore, size) = (5.0_f64, 2.0_f64, 0.5_f64);
    let rod = cylinder_solid(bore, 12.0).unwrap();
    let down = nalgebra::Vector3::new(0.0, 0.0, -6.0);
    let place = ocad_math::Rigid3::new(nalgebra::Matrix3::identity(), down);
    let rod = ocad_build::transformed_body(&rod, &place);
    let part = sphere_solid(ball).unwrap();
    let part = boolean_with_builder(BoolOp::Cut, &part, &rod, &T).unwrap();
    let rim = (ball * ball - bore * bore).sqrt();
    let named = edge(&part, [bore, 0.0, rim]);
    let made = chamfer(&part, &[named], ChamferSpec::Symmetric(size), &T).unwrap();
    // The contact on the ball is a chord of `size` further round.
    let angle = (bore / ball).asin() + 2.0 * (size / (2.0 * ball)).asin();
    let (far, low) = (ball * angle.sin(), ball * angle.cos());
    let (x, z) = ([bore, far, bore], [rim, low, rim - size]);
    // Turned: the triangle between the three points, and the ball's sliver
    // over its long side.
    let area = 0.5 * ((x[1] - x[0]) * (z[2] - z[0]) - (x[2] - x[0]) * (z[1] - z[0])).abs();
    let triangle = TAU * area * (x[0] + x[1] + x[2]) / 3.0;
    let cap = |z: f64| ball * ball * z - z.powi(3) / 3.0;
    let slope = (far - bore) / (low - rim);
    let steps = 2000;
    let cone: f64 = (0..steps)
        .map(|k| {
            let z = low + (rim - low) * (f64::from(k) + 0.5) / f64::from(steps);
            (bore + slope * (z - rim)).powi(2) * (rim - low) / f64::from(steps)
        })
        .sum();
    let sliver = PI * (cap(rim) - cap(low) - cone);
    let error = volume(&part) - volume(&made) - triangle - sliver;
    assert!(error.abs() < 1.0e-5, "{error}");
    is_sound(&made);
}
