//! A bound on how far a curve stretch strays from its chord.
//!
//! [`sag_bound`] returns, for the stretch from `t0` to `t1`, an upper bound
//! on the distance from any point of the stretch to the segment between its
//! ends. A line's bound is nothing. A conic arc shorter than half a turn
//! carries its sagitta. A (rational) B-spline span holds in the convex hull
//! of the control points of its own stretch (Piegl and Tiller, The NURBS
//! Book, 2nd ed., sections 2.2 and 5.2: the stretch's points by knot
//! insertion, the hull for positive weights). Carriers without a usable
//! closed bound report infinity, which only costs a few extra subdivisions
//! before the chord-endpoint guard stops them.
//!
//! The bound quarters under chord halving for a smooth curve, so a crossing
//! chord is halved only as often as that takes to come within tolerance, and
//! the subdivision work is bounded by the boundary's own sag.

use nalgebra::Point3;
use ocad_brep::Curve3;
use ocad_geom::BSplineCurve;
use ocad_geom::bspl_ops::{KnotInsertion, insert_knots};

use crate::predicates::point_segment_distance;

/// Upper bound on the stretch's distance from its chord, or infinity.
pub(crate) fn sag_bound(curve: &Curve3, t0: f64, t1: f64) -> f64 {
    match curve {
        Curve3::Line(_) => 0.0,
        Curve3::Circle(c) => conic(c.radius(), t0, t1),
        Curve3::Ellipse(e) => conic(e.major_radius().max(e.minor_radius()), t0, t1),
        Curve3::Spline(s) => spline_hull(s, t0, t1),
        // A trimmed carrier keeps its basis parameters, so its stretch is
        // the basis's own.
        Curve3::Trimmed(t) => sag_bound(&t.basis, t0, t1),
        Curve3::Parabola(_) | Curve3::Hyperbola(_) | Curve3::Offset(_) => f64::INFINITY,
    }
}

fn conic(radius: f64, t0: f64, t1: f64) -> f64 {
    let half = 0.5 * (t1 - t0).abs();
    if half < 0.5 * std::f64::consts::PI {
        radius * (1.0 - half.cos())
    } else {
        f64::INFINITY
    }
}

fn spline_hull(spline: &BSplineCurve, t0: f64, t1: f64) -> f64 {
    let (lo, hi) = spline.domain();
    let (a, b) = (t0.min(t1), t0.max(t1));
    if !(a >= lo && b <= hi && a < b) {
        return f64::INFINITY;
    }
    let controls = spline.controls();
    if controls.iter().any(|c| c.w <= 0.0) {
        return f64::INFINITY;
    }
    let degree = spline.degree();
    let (knots, mults) = spline.knots_mults();
    let (poles, refined_knots, refined_mults) = insert_knots(
        degree,
        controls,
        &knots,
        &mults,
        &[
            KnotInsertion::new(a, degree as i32),
            KnotInsertion::new(b, degree as i32),
        ],
    );
    let flat: Vec<f64> = refined_knots
        .iter()
        .zip(refined_mults)
        .flat_map(|(&k, m)| std::iter::repeat_n(k, m.max(0) as usize))
        .collect();
    let pa = match spline.point(a) {
        Ok(p) => p,
        Err(_) => return f64::INFINITY,
    };
    let pb = match spline.point(b) {
        Ok(p) => p,
        Err(_) => return f64::INFINITY,
    };
    let mut worst = 0.0f64;
    for (j, pole) in poles.iter().enumerate() {
        // The pole's support is [flat[j], flat[j + degree + 1]); it holds the
        // stretch only where that meets the open span.
        let Some(&support_start) = flat.get(j) else {
            continue;
        };
        let Some(&support_end) = flat.get(j + degree + 1) else {
            continue;
        };
        if support_end > a && support_start < b {
            let p = Point3::new(pole.x / pole.w, pole.y / pole.w, pole.z / pole.w);
            worst = worst.max(point_segment_distance(p, pa, pb));
        }
    }
    worst
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Point3, Vector3};

    fn line() -> Curve3 {
        Curve3::Line(ocad_geom::Line3::try_new(Point3::origin(), Vector3::x()).unwrap())
    }

    fn quarter_true_deviation(radius: f64) -> f64 {
        // Furthest sampled point of the quarter arc from its chord.
        let (pa, pb) = (Point3::new(radius, 0.0, 0.0), Point3::new(0.0, radius, 0.0));
        (0..=64)
            .map(|k| {
                let theta = 0.5 * std::f64::consts::FRAC_PI_2 * k as f64 / 64.0;
                let p = Point3::new(radius * theta.cos(), radius * theta.sin(), 0.0);
                point_segment_distance(p, pa, pb)
            })
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_line_never_strays_from_its_chord() {
        assert_eq!(sag_bound(&line(), 0.0, 5.0), 0.0);
    }

    #[test]
    fn a_quarter_circle_carries_its_sagitta() {
        let radius = 2.0;
        let circle = Curve3::Circle(
            ocad_geom::Circle3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), radius)
                .unwrap(),
        );
        let bound = sag_bound(&circle, 0.0, std::f64::consts::FRAC_PI_2);
        let sagitta = radius * (1.0 - std::f64::consts::FRAC_1_SQRT_2);
        assert!((bound - sagitta).abs() < 1e-12, "bound {bound}");
        assert!(
            bound + 1e-9 >= quarter_true_deviation(radius),
            "bound {bound} under sampled deviation"
        );
    }

    #[test]
    fn a_half_turn_or_more_of_a_conic_carries_no_bound() {
        let circle = Curve3::Circle(
            ocad_geom::Circle3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), 1.0).unwrap(),
        );
        let half = std::f64::consts::PI;
        assert_eq!(sag_bound(&circle, 0.0, half), f64::INFINITY);
        let more = 0.75 * std::f64::consts::TAU;
        assert_eq!(sag_bound(&circle, 0.0, more), f64::INFINITY);
    }

    #[test]
    fn an_ellipse_is_bounded_through_its_major_circle() {
        let ellipse = Curve3::Ellipse(
            ocad_geom::Ellipse3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), 4.0, 1.0)
                .unwrap(),
        );
        let bound = sag_bound(&ellipse, 0.0, std::f64::consts::FRAC_PI_2);
        let sagitta = 4.0 * (1.0 - std::f64::consts::FRAC_1_SQRT_2);
        assert!((bound - sagitta).abs() < 1e-12, "bound {bound}");
    }

    #[test]
    fn a_spline_span_holds_in_its_control_hull() {
        // One quadratic span: the hull bound is the middle control point's
        // distance to the chord, at least twice the true deviation.
        let curve = Curve3::Spline(
            ocad_geom::BSplineCurve::try_new(
                2,
                vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                vec![
                    nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                    nalgebra::Vector4::new(0.0, 1.0, 0.0, 1.0),
                    nalgebra::Vector4::new(1.0, 1.0, 0.0, 1.0),
                ],
            )
            .unwrap(),
        );
        let bound = sag_bound(&curve, 0.0, 1.0);
        let expected = std::f64::consts::FRAC_1_SQRT_2;
        assert!((bound - expected).abs() < 1e-12, "bound {bound}");
        let true_deviation = 0.5 * expected;
        assert!(bound >= true_deviation);
    }

    #[test]
    fn a_spline_bound_covers_a_span_across_a_knot() {
        // Two quadratic spans joined at 1; the queried stretch crosses the
        // knot, so knot insertion must isolate its own control points.
        let curve = Curve3::Spline(
            ocad_geom::BSplineCurve::try_new(
                2,
                vec![0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0],
                vec![
                    nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                    nalgebra::Vector4::new(1.0, 2.0, 0.0, 1.0),
                    nalgebra::Vector4::new(3.0, -2.0, 0.0, 1.0),
                    nalgebra::Vector4::new(4.0, 0.0, 0.0, 1.0),
                ],
            )
            .unwrap(),
        );
        let bound = sag_bound(&curve, 0.5, 1.5);
        assert!(bound.is_finite() && bound > 0.0, "bound {bound}");
        // Sampled deviation of the stretch must stay under the bound.
        let (pa, pb) = (curve.point(0.5).unwrap(), curve.point(1.5).unwrap());
        for k in 0..=128 {
            let t = 0.5 + k as f64 / 128.0;
            let p = curve.point(t).unwrap();
            assert!(
                point_segment_distance(p, pa, pb) <= bound * (1.0 + 1e-9),
                "sample {t} over bound {bound}"
            );
        }
    }

    #[test]
    fn a_span_outside_the_domain_carries_no_bound() {
        let curve = Curve3::Spline(
            ocad_geom::BSplineCurve::try_new(
                2,
                vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                vec![
                    nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                    nalgebra::Vector4::new(0.0, 1.0, 0.0, 1.0),
                    nalgebra::Vector4::new(1.0, 1.0, 0.0, 1.0),
                ],
            )
            .unwrap(),
        );
        assert_eq!(sag_bound(&curve, 0.5, 2.0), f64::INFINITY);
        assert_eq!(sag_bound(&curve, -1.0, 0.5), f64::INFINITY);
        assert_eq!(sag_bound(&curve, 0.5, 0.5), f64::INFINITY);
    }

    #[test]
    fn a_trimmed_carrier_is_bounded_by_its_basis_and_carriers_without_one_are_not() {
        let basis = Curve3::Circle(
            ocad_geom::Circle3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), 2.0).unwrap(),
        );
        let trimmed = Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
            basis,
            u1: 0.0,
            u2: std::f64::consts::FRAC_PI_2,
            sense: true,
        }));
        let sagitta = 2.0 * (1.0 - std::f64::consts::FRAC_1_SQRT_2);
        assert!((sag_bound(&trimmed, 0.0, std::f64::consts::FRAC_PI_2) - sagitta).abs() < 1e-12);
        let parabola = Curve3::Parabola(
            ocad_geom::Parabola3::try_new(Point3::origin(), Vector3::z(), 1.0).unwrap(),
        );
        assert_eq!(sag_bound(&parabola, 0.0, 1.0), f64::INFINITY);
    }
}
