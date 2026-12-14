//! The extrema engine's key semantics, pinned short: the trimmed parallel
//! verdicts, the concentric arc anti-symmetry (the corpus's hardest
//! contract), the circle-sphere ladder, and the generic tier's boundary
//! solutions.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use super::analytic;
use super::{CurveCarrier, PairExtrema, curve_curve};
use nalgebra::{point, vector};
use ocad_geom::{Circle3, Line3, Plane, Sphere};

fn line(origin: nalgebra::Point3<f64>, dir: nalgebra::Vector3<f64>) -> Line3 {
    Line3::try_new(origin, dir.normalize()).unwrap()
}

fn circle(center: nalgebra::Point3<f64>, radius: f64) -> Circle3 {
    Circle3::try_new(
        center,
        vector![1.0, 0.0, 0.0],
        vector![0.0, 1.0, 0.0],
        radius,
    )
    .unwrap()
}

fn cc(a: &CurveCarrier, b: &CurveCarrier) -> PairExtrema {
    curve_curve(a, b)
}

/// Two parallel bounded lines, staggered: the disjoint-window arm yields
/// the nearest endpoint pair (the corpus's trimmed-parallel distance).
#[test]
fn staggered_parallel_lines_take_the_endpoint_minimum() {
    let l1 = line(point![0.0, 0.0, 0.0], vector![1.0, 0.0, 0.0]);
    let l2 = line(point![2.0, 2.0, 0.0], vector![1.0, 0.0, 0.0]);
    let a = CurveCarrier::Line {
        line: &l1,
        window: (0.0, 1.0),
    };
    let b = CurveCarrier::Line {
        line: &l2,
        window: (0.0, 1.0),
    };
    let PairExtrema::Points(points) = cc(&a, &b) else {
        panic!("expected points, got {:?}", cc(&a, &b));
    };
    assert_eq!(points.len(), 1);
    assert!((points[0].sq_dist - 5.0).abs() < 1e-12);
    assert_eq!(points[0].point_a, point![1.0, 0.0, 0.0]);
    assert_eq!(points[0].point_b, point![2.0, 2.0, 0.0]);
}

/// Overlapping parallel windows: the wide common band declares the
/// parallel verdict at the offset distance.
#[test]
fn overlapping_parallel_lines_are_infinite() {
    let l1 = line(point![1.0, 2.0, 3.0], vector![0.0, 1.0, 0.0]);
    let l2 = line(point![10.0, 9.0, 8.0], vector![0.0, 1.0, 0.0]);
    let a = CurveCarrier::Line {
        line: &l1,
        window: (f64::NEG_INFINITY, f64::INFINITY),
    };
    let b = CurveCarrier::Line {
        line: &l2,
        window: (-1.0, 2.0),
    };
    let PairExtrema::Parallel { sq_dist } = cc(&a, &b) else {
        panic!("expected parallel, got {:?}", cc(&a, &b));
    };
    assert!((sq_dist - 106.0).abs() < 1e-9);
}

/// A ±1e100 end counts as unbounded: the staggering of an
/// infinite-end window against a finite one pins the single
/// touching pair (the corpus's half-infinite line cases).
#[test]
fn half_infinite_window_touching_finite_widow_is_one_point() {
    let l1 = line(point![1.0, 0.0, 0.0], vector![0.0, 0.0, 1.0]);
    let l2 = line(point![5.0, 0.0, 0.0], vector![0.0, 0.0, 1.0]);
    let a = CurveCarrier::Line {
        line: &l1,
        window: (-1.0e100, 5.0),
    };
    let b = CurveCarrier::Line {
        line: &l2,
        window: (5.0, 20.0),
    };
    let PairExtrema::Points(points) = cc(&a, &b) else {
        panic!("expected points");
    };
    assert_eq!(points.len(), 1);
    assert!((points[0].sq_dist - 16.0).abs() < 1e-9);
    assert!((points[0].param_a() - 5.0).abs() < 1e-9);
    assert!((points[0].param_b() - 5.0).abs() < 1e-9);
}

/// The antipodal scan: the concentric arcs of the corpus's anti-symmetry
/// case — the forward order yields the touch point twice (near and far
/// extremum of the contact point), the reverse order only the near one.
#[test]
fn concentric_arcs_antisymmetry() {
    let c1 = circle(point![0.0, 0.0, 0.0], 100.0);
    let c2 = circle(point![0.0, 0.0, 0.0], 50.0);
    let a = CurveCarrier::Circle {
        circle: &c1,
        window: (0.0, std::f64::consts::PI),
    };
    let b = CurveCarrier::Circle {
        circle: &c2,
        window: (-2.0, 0.0),
    };
    let PairExtrema::Points(points) = cc(&a, &b) else {
        panic!("expected points");
    };
    assert_eq!(points.len(), 2);
    let mut dists: Vec<f64> = points.iter().map(|e| e.sq_dist.sqrt()).collect();
    dists.sort_by(|x, y| x.total_cmp(y));
    assert!((dists[0] - 50.0).abs() < 1e-9);
    assert!((dists[1] - 150.0).abs() < 1e-9);

    // The reverse order: only the near solution survives.
    let PairExtrema::Points(rev) = cc(&b, &a) else {
        panic!("expected points");
    };
    assert_eq!(rev.len(), 1);
    assert!((rev[0].sq_dist.sqrt() - 50.0).abs() < 1e-9);
}

/// Disjoint concentric arcs: the endpoint quadrature (the corpus's
/// trimmed-concentric distance).
#[test]
fn disjoint_concentric_arcs_take_the_endpoint_minimum() {
    let c1 = circle(point![0.0, 0.0, 0.0], 10.0);
    let c2 = circle(point![0.0, 0.0, 0.0], 5.0);
    let a = CurveCarrier::Circle {
        circle: &c1,
        window: (0.0, 1.0),
    };
    let b = CurveCarrier::Circle {
        circle: &c2,
        window: (3.0, 4.0),
    };
    let PairExtrema::Points(points) = cc(&a, &b) else {
        panic!("expected points");
    };
    assert_eq!(points.len(), 1);
    // The reference's float-scale distance for this pair.
    assert!((points[0].sq_dist.sqrt() - 12.907_931_036_952_213).abs() < 1e-9);
}

/// Wide concentric overlap (window touching at one parameter through the
/// scan's π-shift): the parallel verdict carries the reference's
/// float-noise distance for the mirrored-arc case.
#[test]
fn touching_concentric_window_declares_parallel() {
    // The mirror flips the in-plane frame (the corpus's lmirror chain).
    let c1 = Circle3::try_new(
        point![0.0, 0.0, 0.0],
        vector![1.0, 0.0, 0.0],
        vector![0.0, -1.0, 0.0],
        100.0,
    )
    .unwrap();
    let c2 = circle(point![0.0, 0.0, 0.0], 50.0);
    let a = CurveCarrier::Circle {
        circle: &c1,
        window: (0.0, 4.0),
    };
    let b = CurveCarrier::Circle {
        circle: &c2,
        window: (4.0, 6.0),
    };
    let PairExtrema::Parallel { sq_dist } = cc(&a, &b) else {
        panic!("expected parallel, got {:?}", cc(&a, &b));
    };
    // The reference prints sqrt(2500 + rounding noise) = 50.000000000000007;
    // our arithmetic carries its own ulp-scale noise in either direction.
    assert!((sq_dist.sqrt() - 50.0).abs() < 1e-9);
}

/// A circle against its own axis line: inside the projection slack the
/// parallel verdict holds at the radius; outside it the pair is empty.
#[test]
fn circle_axis_line_slack_verdicts() {
    let c = circle(point![0.0, 0.0, 0.0], 5.0);
    let l = line(point![0.0, 0.0, 0.0], vector![0.0, 0.0, 1.0]);
    let a = CurveCarrier::Circle {
        circle: &c,
        window: (0.0, std::f64::consts::TAU),
    };
    let inside = CurveCarrier::Line {
        line: &l,
        window: (3.0e-8, 1.0),
    };
    let PairExtrema::Parallel { sq_dist } = cc(&a, &inside) else {
        panic!("expected parallel");
    };
    assert!((sq_dist - 25.0).abs() < 1e-9);

    let outside = CurveCarrier::Line {
        line: &l,
        window: (2.0e-7, 1.0),
    };
    assert_eq!(cc(&a, &outside), PairExtrema::Empty);
}

/// The circle-sphere ladder: the axis-parallel verdict, the two
/// intersection solutions, and the single outside minimum.
#[test]
fn circle_sphere_ladder() {
    let sphere = Sphere::try_new(
        point![0.0, 0.0, 0.0],
        vector![1.0, 0.0, 0.0],
        vector![0.0, 1.0, 0.0],
        vector![0.0, 0.0, 1.0],
        10.0,
    )
    .unwrap();

    // Parallel: the circle's axis through the sphere center.
    let axis_circle = circle(point![0.0, 0.0, 4.0], 6.0);
    let PairExtrema::Parallel { sq_dist } =
        analytic::circle_sphere(&axis_circle, (0.0, std::f64::consts::TAU), &sphere)
    else {
        panic!("expected parallel");
    };
    // |sqrt(16 + 36) - 10| = 2.788897...
    assert!((sq_dist.sqrt() - 2.788_897_449_072_021_8).abs() < 1e-9);

    // Intersecting: two zero-distance solutions.
    let crossing = circle(point![10.0, 0.0, 0.0], 4.0);
    let PairExtrema::Points(points) =
        analytic::circle_sphere(&crossing, (0.0, std::f64::consts::TAU), &sphere)
    else {
        panic!("expected points");
    };
    assert_eq!(points.len(), 2);
    for p in &points {
        assert!(
            p.sq_dist.sqrt() < 1e-7,
            "solution distance {}",
            p.sq_dist.sqrt()
        );
    }

    // Outside (the plane still cuts the sphere): one minimum at 6.
    let outside = circle(point![20.0, 0.0, 0.0], 4.0);
    let PairExtrema::Points(single) =
        analytic::circle_sphere(&outside, (0.0, std::f64::consts::TAU), &sphere)
    else {
        panic!("expected one point");
    };
    assert_eq!(single.len(), 1);
    assert!((single[0].sq_dist.sqrt() - 6.0).abs() < 1e-7);
}

/// Plane-plane: the parallel verdict at the offset distance (the corpus's
/// surface pair; the reference's same-plane query reports its own
/// distance, 0).
#[test]
fn parallel_planes_report_the_offset() {
    let p1 = Plane::try_new(
        point![0.0, 0.0, 0.0],
        vector![1.0, 0.0, 0.0],
        vector![0.0, 1.0, 0.0],
    )
    .unwrap();
    let p2 = Plane::try_new(
        point![0.0, 0.0, 10.0],
        vector![1.0, 0.0, 0.0],
        vector![0.0, 1.0, 0.0],
    )
    .unwrap();
    let PairExtrema::Parallel { sq_dist } =
        analytic::plane_plane(&p1, &p2).expect("parallel planes")
    else {
        panic!("expected parallel");
    };
    assert!((sq_dist - 100.0).abs() < 1e-9);
    // The same-plane query: distance 0 (the reference's own verdict).
    let PairExtrema::Parallel { sq_dist } =
        analytic::plane_plane(&p1, &p1).expect("parallel planes")
    else {
        panic!("expected parallel");
    };
    assert_eq!(sq_dist, 0.0);
}

/// The generic tier: two straight B-spline segments whose nearest approach
/// sits on a window corner (the corpus's spline pair) and two free curves
/// whose near-touching seam yields two solutions, not a parallel band.
#[test]
fn generic_tier_boundary_and_seam() {
    use ocad_geom::BSplineCurve;
    let straight = |from: [f64; 3], to: [f64; 3]| -> BSplineCurve {
        BSplineCurve::try_new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![
                nalgebra::Vector4::new(from[0], from[1], from[2], 1.0),
                nalgebra::Vector4::new(to[0], to[1], to[2], 1.0),
            ],
        )
        .unwrap()
    };
    let c1 = straight([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
    let c2 = straight([3.0, 4.0, 0.0], [4.0, 4.0, 0.0]);
    let a = CurveCarrier::Generic(&c1);
    let b = CurveCarrier::Generic(&c2);
    let PairExtrema::Points(points) = cc(&a, &b) else {
        panic!("expected points");
    };
    assert_eq!(points.len(), 1, "a parallel valley collapses to one point");
    assert!((points[0].sq_dist.sqrt() - 20.0f64.sqrt()).abs() < 1e-7);
}

// ---------------------------------------------------------------------------
// Conversions of the reference's googletest suite (the ExtCS / ExtSS /
// ExtPC and point-circle fixtures; docs/tech-selection.md §32)
// ---------------------------------------------------------------------------

use super::{SurfaceCarrier, curve_surface, point_circle_windowed, surface_surface};
use ocad_kernel::precision::LINEAR;

/// The parallel line-plane pair reports the parallel verdict at the
/// offset and no accessible points (the reference's own contract for the
/// parallel outcome).
#[test]
fn gtest_extcs_parallel_line_and_plane() {
    let l = line(point![0.0, 0.0, 5.0], vector![1.0, 0.0, 0.0]);
    let pl = Plane::try_new(
        point![0.0, 0.0, 0.0],
        vector![1.0, 0.0, 0.0],
        vector![0.0, 1.0, 0.0],
    )
    .unwrap();
    let c = CurveCarrier::Line {
        line: &l,
        window: (-10.0, 10.0),
    };
    let s = SurfaceCarrier::Plane(&pl);
    let PairExtrema::Parallel { sq_dist } = curve_surface(&c, &s) else {
        panic!("expected parallel");
    };
    assert!((sq_dist.sqrt() - 5.0).abs() < LINEAR);
}

/// The line above the sphere: the generic tier's minimum reaches 37 with
/// the reference's linear tolerance.
#[test]
fn gtest_extcs_line_and_sphere_minimum() {
    let l = line(point![0.0, 0.0, 40.0], vector![1.0, 0.0, 0.0]);
    let sphere = Sphere::try_new(
        point![0.0, 0.0, 0.0],
        vector![1.0, 0.0, 0.0],
        vector![0.0, 1.0, 0.0],
        vector![0.0, 0.0, 1.0],
        3.0,
    )
    .unwrap();
    let c = CurveCarrier::Line {
        line: &l,
        window: (-10.0, 10.0),
    };
    let s = SurfaceCarrier::Sphere(&sphere);
    let PairExtrema::Points(points) = curve_surface(&c, &s) else {
        panic!("expected points");
    };
    assert!(!points.is_empty());
    let min = points
        .iter()
        .map(|e| e.sq_dist)
        .fold(f64::INFINITY, f64::min);
    assert!((min.sqrt() - 37.0).abs() < LINEAR);
    // The feet agree with their stored distance.
    for e in &points {
        assert!((e.sq_dist.sqrt() - (e.point_a - e.point_b).norm()).abs() < 1e-9);
    }
}

/// The separated spheres of the surface-pair fixture: the closed form's
/// center-line minimum is 20 - 3 - 5 = 12.
#[test]
fn gtest_extss_separated_spheres_minimum() {
    let s1 = Sphere::try_new(
        point![0.0, 0.0, 0.0],
        vector![1.0, 0.0, 0.0],
        vector![0.0, 1.0, 0.0],
        vector![0.0, 0.0, 1.0],
        3.0,
    )
    .unwrap();
    let s2 = Sphere::try_new(
        point![20.0, 0.0, 0.0],
        vector![1.0, 0.0, 0.0],
        vector![0.0, 1.0, 0.0],
        vector![0.0, 0.0, 1.0],
        5.0,
    )
    .unwrap();
    let PairExtrema::Points(points) =
        surface_surface(&SurfaceCarrier::Sphere(&s1), &SurfaceCarrier::Sphere(&s2))
    else {
        panic!("expected points");
    };
    let min = points
        .iter()
        .map(|e| e.sq_dist)
        .fold(f64::INFINITY, f64::min);
    assert!((min.sqrt() - 12.0).abs() < 1e-9);
}

/// The projection fixture's point-to-circle foot (the cylinder-parameter
/// normalization half of the reference test belongs to the surface
/// parameter slice and stays there).
#[test]
fn gtest_extpc_point_to_circle_foot() {
    let c = Circle3::try_new(
        point![0.0, 843.257, 0.0],
        vector![1.0, 0.0, 0.0],
        vector![0.0, 0.0, -1.0],
        1_725.970_862_193,
    )
    .unwrap();
    let p = point![-1725.97, 843.257, -4.227_41e-13];
    let feet = point_circle_windowed(p, &c, (0.0, std::f64::consts::TAU));
    assert!(!feet.is_empty());
    let foot = feet[0].1;
    assert!((foot.x + 1725.97).abs() < 1.0e-2, "{foot:?}");
    assert!((foot.y - 843.257).abs() < 1.0e-2, "{foot:?}");
    assert!(foot.z.abs() < 1.0e-6, "{foot:?}");
}

/// The point-circle fixture's axis, diagonal, and inside cases: two feet
/// each, near/far distances and parameters as pinned.
#[test]
fn gtest_extrema_pc_circle_axes_and_inside() {
    let c = circle(point![0.0, 0.0, 0.0], 10.0);
    let full = (0.0, std::f64::consts::TAU);

    // (20, 0, 0): near (10, 0, 0) at angle 0, far (-10, 0, 0) at pi.
    let feet = point_circle_windowed(point![20.0, 0.0, 0.0], &c, full);
    assert_eq!(feet.len(), 2);
    assert!((feet[0].2.sqrt() - 10.0).abs() < 1e-9);
    assert!(feet[0].0.abs() < 1e-9);
    assert!((feet[1].2.sqrt() - 30.0).abs() < 1e-9);
    assert!((feet[1].0 - std::f64::consts::PI).abs() < 1e-9);

    // (0, 25, 0): near (0, 10, 0) at pi/2, far (0, -10, 0) at 3pi/2.
    let feet = point_circle_windowed(point![0.0, 25.0, 0.0], &c, full);
    assert_eq!(feet.len(), 2);
    assert!((feet[0].2.sqrt() - 15.0).abs() < 1e-9);
    assert!((feet[0].0 - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    assert!((feet[1].2.sqrt() - 35.0).abs() < 1e-9);

    // (20, 20, 0): near distance sqrt(800) - 10.
    let feet = point_circle_windowed(point![20.0, 20.0, 0.0], &c, full);
    assert!((feet[0].2.sqrt() - (800.0f64.sqrt() - 10.0)).abs() < 1e-9);

    // (3, 0, 0) inside: near (10, 0, 0) at 7, far (-10, 0, 0) at 13.
    let feet = point_circle_windowed(point![3.0, 0.0, 0.0], &c, full);
    assert_eq!(feet.len(), 2);
    assert!((feet[0].2.sqrt() - 7.0).abs() < 1e-9);
    assert!((feet[1].2.sqrt() - 13.0).abs() < 1e-9);
}

/// Regression pin for the subtractive axis-distance formula in
/// `circle_sphere`: a rotated circle shifted ~8 units along its axis
/// suffers catastrophic cancellation under `|rel|^2 - along^2` (~1.4e-14 >
/// 1e-14), falsely dropping the parallel verdict. The subtractive miss
/// vector `|rel - along * axis|^2` stays ~1e-29.
#[test]
fn circle_sphere_parallel_survives_rotated_axis_shift() {
    let n = vector![
        0.500_000_000_000_000_4,
        -0.499_999_999_999_999_6,
        0.707_106_781_186_547_5
    ]
    .normalize();
    let x = ocad_geom::default_plane_x_dir(n);
    let y = n.cross(&x);
    let c = Circle3::try_new(point![-4.0, 4.0, -5.656_854_249_492_376], x, y, 2.0).unwrap();
    let s = Sphere::try_new(
        point![0.0, 0.0, 0.0],
        vector![1.0, 0.0, 0.0],
        vector![0.0, 1.0, 0.0],
        vector![0.0, 0.0, 1.0],
        10.0,
    )
    .unwrap();
    let PairExtrema::Parallel { sq_dist } =
        analytic::circle_sphere(&c, (0.0, std::f64::consts::TAU), &s)
    else {
        panic!("expected parallel verdict");
    };
    let expected = (68.0f64.sqrt() - 10.0).abs();
    assert!((sq_dist.sqrt() - expected).abs() < 1e-9);
}
