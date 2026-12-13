//! Curve projection primitives: the bounded closest point of a spatial
//! point on any curve carrier (the spline-conversion slice's
//! vertex/edge arm; provenance in tech-selection §28).
//!
//! Straight carriers take the exact linear projection; every other
//! carrier starts from the best of a uniform sweep and refines with a
//! bracketed Newton on the tangent-distance product, using a finite
//! difference for its slope so carriers without second derivatives
//! work. The result is deterministic: plain arithmetic only.

use nalgebra::{Point3, Vector3};

use crate::{CurveKind, GeomError, ParamCurve3};

/// The bounded closest point of `point` on `curve` over `domain`:
/// `(parameter, distance)`.
pub fn curve_closest_point(
    curve: &dyn ParamCurve3,
    domain: (f64, f64),
    point: Point3<f64>,
) -> Result<(f64, f64), GeomError> {
    if curve.kind() == CurveKind::Line {
        let p0 = curve.value(domain.0)?;
        let d = curve.d1(domain.0)?;
        let dd = d.dot(&d);
        let t = if dd > 0.0 {
            domain.0 + (point - p0).dot(&d) / dd
        } else {
            domain.0
        };
        let t = t.clamp(domain.0, domain.1);
        let dist = (curve.value(t)? - point).norm();
        return Ok((t, dist));
    }
    let (lo, hi) = domain;
    // Sample initialization: the closest of a uniform sweep.
    const STEPS: usize = 64;
    let mut best_t = lo;
    let mut best_dist = f64::INFINITY;
    for i in 0..=STEPS {
        let t = lo + (hi - lo) * i as f64 / STEPS as f64;
        let dist = (curve.value(t)? - point).norm();
        if dist < best_dist {
            best_dist = dist;
            best_t = t;
        }
    }
    // Newton refinement on g(t) = (P(t) - X) · P'(t): t decreases by
    // g / g' with g' = P'·P' + (P - X)·P'' (the exact carrier second
    // derivative keeps the convergence quadratic). The best candidate
    // wins - a wayward step can never lose the sweep's start.
    let mut t = best_t;
    for _ in 0..24 {
        let p = curve.value(t)?;
        let d1 = curve.d1(t)?;
        let d2 = curve.d2(t)?;
        let g = (p - point).dot(&d1);
        let slope = d1.dot(&d1) + (p - point).dot(&d2);
        if slope.abs() < 1.0e-30 {
            break;
        }
        let dt = (g / slope).clamp(-(hi - lo), hi - lo);
        t -= dt;
        if t < lo {
            t = lo;
        }
        if t > hi {
            t = hi;
        }
        let dist = (curve.value(t)? - point).norm();
        // `<=` breaks ties toward the latest iterate: at a flat minimum
        // the distance cannot see sub-ulp improvements, and the last
        // Newton step is the converged root.
        if dist <= best_dist {
            best_dist = dist;
            best_t = t;
        }
        if dt.abs() < 1.0e-14 * (hi - lo) {
            break;
        }
    }
    // Interior candidates compete with the window ends (a projection
    // can clamp onto an endpoint).
    let mut best = (best_t, best_dist);
    for cand in [lo, hi] {
        let dist = (curve.value(cand)? - point).norm();
        if dist < best.1 {
            best = (cand, dist);
        }
    }
    Ok(best)
}

/// The projection foot: `(parameter, point, distance)`.
pub fn curve_projection_foot(
    curve: &dyn ParamCurve3,
    domain: (f64, f64),
    point: Point3<f64>,
) -> Result<(f64, Point3<f64>, f64), GeomError> {
    let (t, _) = curve_closest_point(curve, domain, point)?;
    let foot = curve.value(t)?;
    let dist = (foot - point).norm();
    Ok((t, foot, dist))
}

/// Distance from a point to a vector of three components.
#[allow(dead_code)]
fn dist3(a: &Vector3<f64>) -> f64 {
    a.norm()
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::{Circle3, Line3, convert_curve};
    use nalgebra::Vector3;
    use ocad_math::deterministic::{cos, sin};

    fn line() -> Line3 {
        Line3::try_new(Point3::new(1.0, 2.0, 3.0), Vector3::new(1.0, 0.0, 0.0)).unwrap()
    }

    fn unit_circle() -> Circle3 {
        Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap()
    }

    #[test]
    fn line_projection_is_the_exact_linear_solution() {
        let line = line();
        let p = Point3::new(2.5, 5.0, 3.0);
        let (t, dist) = curve_closest_point(&line, (0.0, 4.0), p).unwrap();
        assert!((t - 1.5).abs() < 1.0e-15, "t={t}");
        assert!((dist - 3.0).abs() < 1.0e-12);
        // Outside the window the projection clamps onto the ends.
        let p_far = Point3::new(99.0, 2.0, 3.0);
        let (t, dist) = curve_closest_point(&line, (0.0, 4.0), p_far).unwrap();
        assert_eq!(t, 4.0);
        assert!((dist - 94.0).abs() < 1.0e-12);
    }

    #[test]
    fn converted_circle_projection_lands_on_the_circle() {
        let circle = unit_circle();
        let spline = convert_curve::circle_to_bspline(&circle).unwrap();
        for k in 0..=16 {
            // Target points sit at radius 3 around various angles: the
            // closest rim point is the radial foot. The converted
            // carrier's parameter is the reference's rational map, not
            // the angle - the foot POSITION is the frame-free fact.
            let theta = 2.0 * std::f64::consts::PI * k as f64 / 16.0 + 0.1;
            let target = Point3::new(3.0 * cos(theta), 3.0 * sin(theta), 0.5);
            let (_, dist) = curve_closest_point(&spline, spline.domain(), target).unwrap();
            // The distance equals the radial gap: foot radius 1, target
            // radius 3, same azimuth.
            let want = ((3.0f64 - 1.0).powi(2) + 0.5f64.powi(2)).sqrt();
            assert!(
                (dist - want).abs() < 1.0e-12,
                "theta={theta}: dist {dist} vs {want}"
            );
        }
    }

    #[test]
    fn converted_arc_far_side_clamps_to_an_endpoint() {
        let circle = unit_circle();
        let spline =
            convert_curve::circle_arc_to_bspline(&circle, 0.0, std::f64::consts::FRAC_PI_2)
                .unwrap();
        // A target beyond the arc's far end: the projection clamps to
        // the quarter arc's end at theta = pi/2.
        let target = Point3::new(-3.0, 0.0, 0.0);
        let (t, dist) = curve_closest_point(&spline, spline.domain(), target).unwrap();
        assert!((t - std::f64::consts::FRAC_PI_2).abs() < 1.0e-12, "t={t}");
        assert!((dist - math_hypot(3.0, 1.0)).abs() < 1.0e-12);
    }

    fn math_hypot(a: f64, b: f64) -> f64 {
        (a * a + b * b).sqrt()
    }

    #[test]
    fn interior_targets_converge_off_grid() {
        let circle = unit_circle();
        let spline = convert_curve::circle_to_bspline(&circle).unwrap();
        // A target whose foot falls between sweep nodes: the Newton
        // must move off the initial grid.
        let theta = 0.37;
        let target = Point3::new(cos(theta) * 4.0, sin(theta) * 4.0, 0.0);
        let (t, _) = curve_closest_point(&spline, spline.domain(), target).unwrap();
        // The foot sits at the target's azimuth even though the spline
        // parameter at that spot is NOT the angle (the rational map).
        let foot = spline.point(t).unwrap();
        let want_foot = Point3::new(cos(theta), sin(theta), 0.0);
        assert!(
            (foot - want_foot).norm() < 1.0e-12,
            "foot {foot} vs {want_foot}"
        );
    }

    #[test]
    fn center_target_distance_is_the_radius() {
        let circle = unit_circle();
        let spline = convert_curve::circle_arc_to_bspline(&circle, 1.0, 2.0).unwrap();
        // At the center every rim point ties (the g product vanishes
        // identically); only the distance is well-defined.
        let (_, dist) = curve_closest_point(&spline, spline.domain(), Point3::origin()).unwrap();
        assert!((dist - 1.0).abs() < 1.0e-12);
    }

    #[test]
    fn foot_helper_returns_point_and_distance() {
        let line = line();
        let (t, foot, dist) =
            curve_projection_foot(&line, (0.0, 4.0), Point3::new(2.0, 9.0, 3.0)).unwrap();
        assert_eq!(t, 1.0);
        assert_eq!(foot, Point3::new(2.0, 2.0, 3.0));
        assert!((dist - 7.0).abs() < 1.0e-12);
    }
}
