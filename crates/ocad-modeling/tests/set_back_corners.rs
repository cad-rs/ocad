//! Corners closed by a patch where three rounds stop short of them.
#![allow(clippy::unwrap_used, clippy::expect_used, missing_docs)]

use std::f64::consts::{FRAC_PI_4, SQRT_2};

use nalgebra::Point3;
use ocad_brep::Body;
use ocad_build::prim::box_solid;
use ocad_math::Tolerances;
use ocad_modeling::{
    BlendError, BoolOp, boolean_with_builder, fillet, fillet_setback, fillet_setback_g2,
};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::{ClassifyCache, PointClass, classify_point_in_body, edge_at, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

const SIZE: [f64; 3] = [14.0, 15.0, 16.0];

fn block() -> Body {
    box_solid([0.0; 3], SIZE[0], SIZE[1], SIZE[2]).unwrap()
}

/// The edges along `axes` that meet at the block's far corner.
fn meeting(body: &Body, axes: &[usize]) -> Vec<EdgeId> {
    let along = |&axis: &usize| {
        let mut p = SIZE;
        p[axis] *= 0.5;
        edge_at(body, Point3::from(p), 1.0e-6).unwrap().unwrap()
    };
    axes.iter().map(along).collect()
}

fn volume(body: &Body) -> f64 {
    solid_volume(body, SolidId(0), &T).unwrap()
}

/// What lies at the distances `u` in from the far corner's planes.
fn class(body: &Body, u: [f64; 3]) -> PointClass {
    let p = Point3::new(SIZE[0] - u[0], SIZE[1] - u[1], SIZE[2] - u[2]);
    classify_point_in_body(body, p, &T, &mut ClassifyCache::new()).unwrap()
}

/// Whether some ball of radius `r` with its centre where the patch lets it
/// go holds the point `u` of the corner's cube.
fn swept(u: [f64; 3], r: f64, s: f64) -> bool {
    let c = u.map(|x| s - x);
    let (high, reach) = (s - r, SQRT_2 * (s - r));
    let length = c.iter().map(|x| x * x).sum::<f64>().sqrt();
    // The centres: a ball of `reach` cut off `high` from its middle.
    if c.iter().all(|x| x * reach <= high * length) {
        return length <= reach + r;
    }
    let k = (0..3).max_by(|&a, &b| c[a].total_cmp(&c[b])).unwrap();
    let out = c[(k + 1) % 3].hypot(c[(k + 2) % 3]);
    (out - high).max(0.0).hypot(c[k] - high) <= r || c[k] <= high
}

#[test]
fn balls_and_rings_close_a_set_back_corner() {
    let body = block();
    for (r, s) in [(1.0, 3.0), (1.5, 4.0)] {
        let made = fillet_setback(&body, &meeting(&body, &[0, 1, 2]), r, s, &T).unwrap();
        // Six planes, three rounds, three rings and a ball.
        assert_eq!(made.topo().len_faces(), 13);
        let sliver = (1.0 - FRAC_PI_4) * r * r;
        let rounds: f64 = SIZE.iter().map(|x| sliver * (x - s)).sum();
        let outside = SIZE.iter().product::<f64>() - rounds - s.powi(3);
        let n = 100;
        let step = s / f64::from(n);
        let mid = |i: i32| (f64::from(i) + 0.5) * step;
        let cells =
            (0..n * n * n).filter(|i| swept([i % n, i / n % n, i / (n * n)].map(mid), r, s));
        let expected = outside + cells.count() as f64 * step.powi(3);
        assert!((volume(&made) - expected).abs() < 0.02, "{r} {s}");
        // The round touches its planes beyond the setback; where the rounds'
        // contacts would have crossed, the plane is gone.
        assert_eq!(class(&made, [1.2 * s, r, 0.0]), PointClass::OnBoundary);
        assert_eq!(class(&made, [r, r, 1.0e-5]), PointClass::Outside);
        // Cut across the rounds, whose ends are two arcs each.
        let side = 1.5 * s;
        let zone = box_solid(SIZE.map(|x| x - side), side + 1.0, side + 1.0, side + 1.0).unwrap();
        let rest = volume(&boolean_with_builder(BoolOp::Cut, &made, &zone, &T).unwrap());
        let rounds: f64 = SIZE.iter().map(|x| sliver * (x - side)).sum();
        let expected = SIZE.iter().product::<f64>() - rounds - side.powi(3);
        assert!((rest - expected).abs() < 1.0e-6, "{rest} {expected}");
    }
}

#[test]
fn a_smooth_patch_closes_a_set_back_corner() {
    let body = block();
    let (r, s) = (1.0, 3.0);
    let made = fillet_setback_g2(&body, &meeting(&body, &[0, 1, 2]), r, s, &T).unwrap();
    // Six planes, three rounds and the patch's nine faces.
    assert_eq!(made.topo().len_faces(), 18);
    let sliver = (1.0 - FRAC_PI_4) * r * r;
    let rounds: f64 = SIZE.iter().map(|x| sliver * (x - s)).sum();
    let most = SIZE.iter().product::<f64>() - rounds;
    let whole = volume(&made);
    assert!(whole < most && whole > most - s.powi(3), "{whole}");
    assert_eq!(class(&made, [1.2 * s, r, 0.0]), PointClass::OnBoundary);
    assert_eq!(class(&made, [r, r, 1.0e-5]), PointClass::Outside);
}

#[test]
fn an_edge_that_meets_no_others_takes_a_plain_round() {
    let body = block();
    let edge = meeting(&body, &[0]);
    let set_back = fillet_setback(&body, &edge, 1.0, 3.0, &T).unwrap();
    let plain = fillet(&body, &edge, 1.0, &T).unwrap();
    assert!((volume(&set_back) - volume(&plain)).abs() < 1.0e-9);
}

#[test]
fn a_setback_must_clear_the_rounds_and_fit_the_edges() {
    let body = block();
    let all = meeting(&body, &[0, 1, 2]);
    for (radius, setback) in [(2.0, 1.5), (1.0, 14.5)] {
        assert!(matches!(
            fillet_setback(&body, &all, radius, setback, &T),
            Err(BlendError::InvalidInput(_))
        ));
    }
}
