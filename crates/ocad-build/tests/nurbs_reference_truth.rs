//! Ground-truth pins extracted from the pinned local reference build
//! via `cargo xtask probe-nurbs` (specimens nurbsconverted and dumped;
//! constants copied from temp/nurbs-truth/data/*.json, provenance in
//! tech-selection §28). The tests watch our conversion semantics
//! against the reference's own converted storage.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use ocad_build::{nurbs_convert_body, prim};
use ocad_math::Tolerances;

const BOX_TRUTH_POLES: &[[f64; 3]] = &[
    // The six converted bilinear faces, four corner poles each.
    [0.0, 2.0, 0.0],
    [0.0, 0.0, 0.0],
    [0.0, 2.0, 3.0],
    [0.0, 0.0, 3.0],
    [0.0, 0.0, 0.0],
    [1.0, 0.0, 0.0],
    [0.0, 0.0, 3.0],
    [1.0, 0.0, 3.0],
    [0.0, 0.0, 3.0],
    [0.0, 2.0, 3.0],
    [1.0, 0.0, 3.0],
    [1.0, 2.0, 3.0],
    [0.0, 2.0, 0.0],
    [1.0, 2.0, 0.0],
    [0.0, 2.0, 3.0],
    [1.0, 2.0, 3.0],
    [0.0, 0.0, 0.0],
    [0.0, 2.0, 0.0],
    [1.0, 0.0, 0.0],
    [1.0, 2.0, 0.0],
    [1.0, 2.0, 0.0],
    [1.0, 0.0, 0.0],
    [1.0, 2.0, 3.0],
    [1.0, 0.0, 3.0],
];

/// The converted box's world pole multiset equals the reference's
/// extracted one exactly: the bilinear patches cover the same corner
/// points (our plane frame may orient u/v differently; the point SET
/// is the frame-free fact).
#[test]
fn box_pole_multiset_matches_the_reference() {
    let box_ = prim::box_solid([0.0, 0.0, 0.0], 1.0, 2.0, 3.0).unwrap();
    let converted = nurbs_convert_body(&box_, &Tolerances::spike()).unwrap();
    let mut ours: Vec<[f64; 3]> = Vec::new();
    for i in 0..converted.topo().len_faces() {
        let face = converted.face(ocad_topo::FaceId(i as u32)).unwrap();
        let ocad_brep::Surface::Spline(spline) = &face.surface else {
            panic!("face {i} stayed analytic");
        };
        for p in spline.controls() {
            ours.push([p.x, p.y, p.z]);
        }
    }
    let mut theirs: Vec<[f64; 3]> = BOX_TRUTH_POLES.to_vec();
    let sort = |v: &mut Vec<[f64; 3]>| v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    sort(&mut ours);
    sort(&mut theirs);
    assert_eq!(ours.len(), theirs.len());
    for (o, t) in ours.iter().zip(theirs.iter()) {
        for k in 0..3 {
            assert!(
                (o[k] - t[k]).abs() < 1.0e-12,
                "pole {o:?} vs reference {t:?}"
            );
        }
    }
}

/// The converted box edges are degree-one splines over the arc-length
/// trim parameters — the reference's own 3d curves carry knots at the
/// edge lengths ({0,3}, {0,2}, ...) with multiplicity two.
#[test]
fn box_edges_match_the_reference_line_form() {
    let box_ = prim::box_solid([0.0, 0.0, 0.0], 1.0, 2.0, 3.0).unwrap();
    let converted = nurbs_convert_body(&box_, &Tolerances::spike()).unwrap();
    for i in 0..converted.topo().len_edges() {
        let edge = ocad_topo::EdgeId(i as u32);
        let geometry = converted.edge(edge).unwrap();
        let ocad_brep::Curve3::Spline(spline) = &geometry.curve else {
            panic!("edge {i} stayed analytic");
        };
        assert_eq!(spline.degree(), 1, "edge {i}");
        assert_eq!(spline.controls().len(), 2, "edge {i}");
        let (lo, hi) = spline.domain();
        let want = box_.edge(edge).unwrap().range;
        assert_eq!((lo, hi), want, "edge {i} lost its trim domain");
        // The two poles sit on the analytic endpoints.
        for (t, expect) in [(lo, 0usize), (hi, 1usize)] {
            let p = spline.point(t).unwrap();
            let analytic = box_
                .edge(edge)
                .unwrap()
                .curve
                .point(want.1 * expect as f64)
                .unwrap();
            assert!((p - analytic).norm() < 1.0e-12, "edge {i} pole off");
        }
    }
}

// Knots exactly as extracted (the seam value is the reference's own
// 17-digit form, kept verbatim rather than rewritten as a constant).
#[allow(clippy::approx_constant)]
const CYL_WALL_KNOTS_U: [f64; 4] = [0.0, 2.0943951023932, 4.18879020478639, 6.28318530717959];
/// The reference's wall weights, u-major (six pole columns of two rows).
const CYL_WALL_WEIGHTS: &[f64] = &[1.0, 1.0, 0.5, 0.5, 1.0, 1.0, 0.5, 0.5, 1.0, 1.0, 0.5, 0.5];
/// The reference's periodic bottom-circle curve: rational, six poles,
/// weights alternating {1, 0.5}.
const CYL_CIRCLE_POLES: &[[f64; 3]] = &[
    [2.0, 0.0, 5.0],
    [2.0, 3.46410161513775, 5.0],
    [-1.0, 1.73205080756888, 5.0],
    [-4.0, 4.89858719658941e-16, 5.0],
    [-1.0, -1.73205080756888, 5.0],
    [2.0, -3.46410161513776, 5.0],
];
const CYL_CIRCLE_WEIGHTS: &[f64] = &[1.0, 0.5, 1.0, 0.5, 1.0, 0.5];

fn converted_cylinder_wall() -> ocad_geom::BSplineSurface {
    let cylinder = prim::cylinder_solid(2.0, 5.0).unwrap();
    let converted = nurbs_convert_body(&cylinder, &Tolerances::spike()).unwrap();
    let mut found = None;
    for i in 0..converted.topo().len_faces() {
        let face = converted.face(ocad_topo::FaceId(i as u32)).unwrap();
        if let ocad_brep::Surface::Spline(spline) = &face.surface {
            if spline.controls().iter().any(|p| p.w != 1.0) {
                found = Some(spline.clone());
            }
        }
    }
    found.expect("converted wall not found")
}

/// The knot structure the reference stores (periodic {2,2,2,2}) and the
/// clamped form ours carries ({3,2,2,3}) share their distinct values;
/// the weights alternate {1, 0.5} in both.
#[test]
fn cylinder_wall_knots_and_weights_match_the_reference() {
    let wall = converted_cylinder_wall();
    let knots_u = wall.knots_u();
    assert_eq!(knots_u.len(), 10, "clamped: 3 + 2 + 2 + 3 over four knots");
    for (i, k) in knots_u.iter().enumerate() {
        let want = CYL_WALL_KNOTS_U[match i {
            0..=2 => 0,
            3..=4 => 1,
            5..=6 => 2,
            _ => 3,
        }];
        assert!((k - want).abs() < 1.0e-12, "u knot {i}: {k} vs {want}");
    }
    // The weights walk the same {1, 0.5} alternation per u column.
    // The pinned table is u-major over the reference's six periodic
    // columns; our clamped grid repeats the seam column, so column i
    // maps to reference column i % 6.
    let n_u = wall.n_u();
    for (idx, c) in wall.controls().iter().enumerate() {
        let j = idx / n_u;
        let i = idx % n_u;
        let want = CYL_WALL_WEIGHTS[(i % 6) * 2 + j];
        assert!((c.w - want).abs() < 1.0e-12, "pole ({i},{j}) weight");
    }
    let (_, v) = wall.domain();
    assert_eq!(v, (0.0, 5.0), "the height domain must survive");
}

/// Evaluates the reference's periodic storage directly (piecewise
/// Bézier: interior knot multiplicity equals the degree, so each span
/// is its own rational Bézier over poles [s*degree .. s*degree+degree],
/// wrapping at the seam) — the evaluator mirrors the probe's.
fn eval_reference_circle(lambda: f64) -> [f64; 3] {
    let degree = 2usize;
    let poles = CYL_CIRCLE_POLES;
    // Span [0, 2π/3]; wrap the parameter into it.
    let span_hi = CYL_WALL_KNOTS_U[1];
    let period = CYL_WALL_KNOTS_U[3];
    let t = lambda.rem_euclid(period);
    let s_index = ((t / span_hi) as usize).min(2);
    let lam = (t - s_index as f64 * span_hi) / span_hi;
    let window: Vec<[f64; 4]> = (0..=degree)
        .map(|k| {
            let idx = (s_index * degree + k) % poles.len();
            let p = poles[idx];
            [p[0], p[1], p[2], CYL_CIRCLE_WEIGHTS[idx]]
        })
        .collect();
    let (mut num, mut den) = ([0.0; 3], 0.0);
    let basis = [
        (1.0 - lam) * (1.0 - lam),
        2.0 * lam * (1.0 - lam),
        lam * lam,
    ];
    for (k, b) in basis.iter().enumerate() {
        let c = window[k];
        num[0] += b * c[3] * c[0];
        num[1] += b * c[3] * c[1];
        num[2] += b * c[3] * c[2];
        den += b * c[3];
    }
    [num[0] / den, num[1] / den, num[2] / den]
}

/// Our converted wall, evaluated along the bottom rim, must sit exactly
/// where the reference's periodic storage does (the clamped divergence
/// is evaluation-neutral — pinned here against the extracted poles).
#[test]
fn cylinder_wall_agrees_with_the_reference_storage() {
    let wall = converted_cylinder_wall();
    // The pinned circle rides the top rim (z = 5).
    for k in 0..=48 {
        let u = 2.0 * std::f64::consts::PI * k as f64 / 48.0;
        let ours = wall.point(u, 5.0).unwrap();
        let theirs = eval_reference_circle(u);
        for l in 0..3 {
            let a = [ours.x, ours.y, ours.z][l];
            assert!(
                (a - theirs[l]).abs() < 1.0e-9,
                "u={u} axis {l}: ours {a} vs reference {}",
                theirs[l]
            );
        }
    }
}
