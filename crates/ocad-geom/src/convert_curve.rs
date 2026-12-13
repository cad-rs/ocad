//! Closed-form conversion of analytic curves to clamped rational
//! B-splines (the spline-conversion slice; the per-type semantics follow
//! the reference converter, provenance recorded in tech-selection).
//!
//! The knot values carry the original angle (or arc-length) parameters,
//! so the converted curve keeps its input domain. Within each span the
//! parameterization is the rational map of the reference form — exact
//! angle-linear reparameterization is impossible for a rational curve,
//! and is not what the reference produces either.
//!
//! A full turn lands as the clamped three-span form (end multiplicity
//! degree + 1, seam pole repeated). The reference stores the periodic
//! six-pole variant of the same pieces; evaluation on the shared domain
//! is identical, only the storage differs (recorded divergence — the
//! clamped representation is all our spline model carries).

use nalgebra::{Point3, Vector3, Vector4};
use ocad_math::deterministic::{cos, sin};

use crate::{BSplineCurve, Circle3, Ellipse3, GeomError, Line3};

/// Number of spans for an arc of angle `delta`: at most 150 degrees per
/// span (the reference's density rule), and never zero.
fn span_count(delta: f64) -> usize {
    (1.2 * delta / std::f64::consts::PI).trunc() as usize + 1
}

/// Expands the distinct knots of a clamped arc: the span boundaries carry
/// multiplicity degree + 1 at the ends and degree inside.
fn arc_knots(first: f64, step: f64, spans: usize) -> Vec<f64> {
    let mut knots = Vec::with_capacity(2 * spans + 4);
    for (k, value) in (0..=spans).map(|k| first + k as f64 * step).enumerate() {
        let mult = if k == 0 || k == spans { 3 } else { 2 };
        for _ in 0..mult {
            knots.push(value);
        }
    }
    knots
}

/// The line over `[first, last]`: degree one, poles at the endpoints,
/// knots at the trim parameters (the arc-length domain is preserved
/// exactly — a linear reparameterization is its own rational map).
pub fn line_to_bspline(curve: &Line3, first: f64, last: f64) -> Result<BSplineCurve, GeomError> {
    if !first.is_finite() || !last.is_finite() || last <= first {
        return Err(GeomError::DegenerateDomain);
    }
    let a = curve.point(first);
    let b = curve.point(last);
    BSplineCurve::try_new(
        1,
        vec![first, first, last, last],
        vec![
            Vector4::new(a.x, a.y, a.z, 1.0),
            Vector4::new(b.x, b.y, b.z, 1.0),
        ],
    )
}

/// The circle arc over `[first, last]` (a full turn included) as a
/// clamped rational quadratic: even poles ride the circle with weight
/// one, odd poles sit at the neighbor-tangent intersection with weight
/// cos(alpha).
pub fn circle_arc_to_bspline(
    curve: &Circle3,
    first: f64,
    last: f64,
) -> Result<BSplineCurve, GeomError> {
    let center = curve.center();
    let radius = curve.radius();
    let x = curve.x_dir();
    let y = curve.y_dir();
    conic_arc_to_bspline(first, last, center, radius, radius, x, y)
}

/// The whole circle starting at the seam (parameter zero of the local
/// frame).
pub fn circle_to_bspline(curve: &Circle3) -> Result<BSplineCurve, GeomError> {
    circle_arc_to_bspline(curve, 0.0, 2.0 * std::f64::consts::PI)
}

/// The ellipse arc over eccentric angles `[first, last]`, same span
/// structure as the circle.
pub fn ellipse_arc_to_bspline(
    curve: &Ellipse3,
    first: f64,
    last: f64,
) -> Result<BSplineCurve, GeomError> {
    conic_arc_to_bspline(
        first,
        last,
        curve.center(),
        curve.major_radius(),
        curve.minor_radius(),
        curve.x_dir(),
        curve.y_dir(),
    )
}

/// The whole ellipse starting at the major axis.
pub fn ellipse_to_bspline(curve: &Ellipse3) -> Result<BSplineCurve, GeomError> {
    ellipse_arc_to_bspline(curve, 0.0, 2.0 * std::f64::consts::PI)
}

/// The shared conic-arc constructor: poles march the eccentric angle in
/// steps of alpha, knots march it in steps of 2 alpha (one per span).
fn conic_arc_to_bspline(
    first: f64,
    last: f64,
    center: Point3<f64>,
    major: f64,
    minor: f64,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
) -> Result<BSplineCurve, GeomError> {
    if !first.is_finite()
        || !last.is_finite()
        || last <= first
        || last - first > 2.0 * std::f64::consts::PI + 1.0e-9
    {
        return Err(GeomError::DegenerateDomain);
    }
    let delta = last - first;
    let spans = span_count(delta);
    let alpha = delta / (2.0 * spans as f64);
    let cos_alpha = cos(alpha);
    let mut controls = Vec::with_capacity(2 * spans + 1);
    for i in 0..=2 * spans {
        let theta = first + i as f64 * alpha;
        let (cx, cy) = (major * cos(theta), minor * sin(theta));
        // Odd poles leave the curve: they sit where the tangents of the
        // neighboring even poles meet, a factor 1/cos(alpha) out along
        // the frame ray, and carry weight cos(alpha).
        let scale = if i.is_multiple_of(2) {
            1.0
        } else {
            1.0 / cos_alpha
        };
        let weight = if i.is_multiple_of(2) { 1.0 } else { cos_alpha };
        let p = center + x_dir * (cx * scale) + y_dir * (cy * scale);
        controls.push(Vector4::new(p.x, p.y, p.z, weight));
    }
    BSplineCurve::try_new(2, arc_knots(first, 2.0 * alpha, spans), controls)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Point3, Vector3};

    const PI: f64 = std::f64::consts::PI;

    fn unit_circle() -> Circle3 {
        Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap()
    }

    fn unit_ellipse() -> Ellipse3 {
        Ellipse3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
            1.0,
        )
        .unwrap()
    }

    fn expanded_knots(curve: &BSplineCurve) -> Vec<f64> {
        curve.knots().to_vec()
    }

    #[test]
    fn line_keeps_the_trim_domain() {
        let line = Line3::try_new(Point3::new(1.0, 2.0, 3.0), Vector3::new(1.0, 0.0, 0.0)).unwrap();
        let spline = line_to_bspline(&line, 0.5, 2.5).unwrap();
        assert_eq!(spline.degree(), 1);
        assert_eq!(expanded_knots(&spline), vec![0.5, 0.5, 2.5, 2.5]);
        assert_eq!(spline.domain(), (0.5, 2.5));
        // A degree-one rational map is the identity on parameters: every
        // parameter point must match the line exactly.
        for k in 0..=8 {
            let t = 0.5 + 2.0 * k as f64 / 8.0;
            let p = spline.point(t).unwrap();
            let want = line.point(t);
            assert!((p - want).norm() < 1.0e-15, "t={t} got {p} want {want}");
        }
    }

    #[test]
    fn full_circle_is_three_clamped_spans() {
        let spline = circle_to_bspline(&unit_circle()).unwrap();
        assert_eq!(spline.degree(), 2);
        let knots = expanded_knots(&spline);
        assert_eq!(knots.len(), 10, "3 + 2 + 2 + 3 over four distinct knots");
        let step = 2.0 * PI / 3.0;
        for (i, k) in knots.iter().enumerate() {
            let want = step
                * (match i {
                    0..=2 => 0.0,
                    3..=4 => 1.0,
                    5..=6 => 2.0,
                    _ => 3.0,
                });
            assert!((k - want).abs() < 1.0e-15, "knot {i}: {k} vs {want}");
        }
        assert_eq!(spline.controls().len(), 7);
        // Odd poles carry cos(alpha) with alpha = pi/3; even poles ride
        // the circle with weight one.
        for (i, c) in spline.controls().iter().enumerate() {
            let want = if i.is_multiple_of(2) { 1.0 } else { 0.5 };
            assert!((c.w - want).abs() < 1.0e-15);
        }
    }

    #[test]
    fn circle_stays_on_the_circle_everywhere() {
        for (first, last) in [
            (0.0, 2.0 * PI),
            (0.5, 1.25),
            (PI, 2.0 * PI),
            (1.0, 0.25 + PI),
        ] {
            let spline = circle_arc_to_bspline(&unit_circle(), first, last).unwrap();
            let (lo, hi) = spline.domain();
            assert_eq!(lo, first);
            assert_eq!(hi, last);
            for k in 0..=64 {
                let t = lo + (hi - lo) * k as f64 / 64.0;
                let p = spline.point(t).unwrap();
                assert!(
                    (p.coords.norm() - 1.0).abs() < 1.0e-13,
                    "arc {first}..{last} t={t}: {p} drifted off the circle"
                );
            }
        }
    }

    #[test]
    fn circle_matches_the_analytic_curve_at_knots_and_span_middles() {
        let first = 0.5;
        let last = 1.5;
        let spline = circle_arc_to_bspline(&unit_circle(), first, last).unwrap();
        let spans = span_count(last - first);
        let alpha = (last - first) / (2.0 * spans as f64);
        for k in 0..=2 * spans {
            let t = first + k as f64 * alpha;
            let p = spline.point(t).unwrap();
            let want = unit_circle().point(t);
            assert!((p - want).norm() < 1.0e-14, "pole angle {t}: {p} vs {want}");
        }
    }

    #[test]
    fn ellipse_stays_on_the_ellipse_everywhere() {
        for (first, last) in [(0.0, 2.0 * PI), (0.25, PI), (PI, 2.0 * PI)] {
            let spline = ellipse_arc_to_bspline(&unit_ellipse(), first, last).unwrap();
            let (lo, hi) = spline.domain();
            for k in 0..=64 {
                let t = lo + (hi - lo) * k as f64 / 64.0;
                let p = spline.point(t).unwrap();
                let (x, y) = (p.x / 2.0, p.y / 1.0);
                let quad = x * x + y * y;
                assert!(
                    (quad - 1.0).abs() < 1.0e-13,
                    "arc {first}..{last} t={t}: quadratic form {quad}"
                );
                assert!(p.z.abs() < 1.0e-15);
            }
        }
    }

    #[test]
    fn arc_span_counts_follow_the_density_rule() {
        assert_eq!(span_count(PI / 2.0), 1, "a quarter turn is one span");
        assert_eq!(span_count(PI), 2);
        assert_eq!(span_count(2.0 * PI), 3);
        let tiny = circle_arc_to_bspline(&unit_circle(), 0.0, 0.01).unwrap();
        assert_eq!(tiny.controls().len(), 3, "one span, three poles");
    }

    #[test]
    fn degenerate_and_out_of_turn_ranges_are_rejected() {
        let circle = unit_circle();
        assert!(circle_arc_to_bspline(&circle, 1.0, 1.0).is_err());
        assert!(circle_arc_to_bspline(&circle, 2.0, 1.0).is_err());
        assert!(circle_arc_to_bspline(&circle, 0.0, 2.0 * PI + 0.1).is_err());
    }
}
