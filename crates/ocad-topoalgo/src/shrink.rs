//! The shrunk range of an edge segment (tech-selection §27.4): the
//! parameter window of a segment pulled in from both ends to the nearest
//! parameters where the curve escapes the endpoint vertices' tolerance
//! spheres, plus the window's box and splittability verdict.
//!
//! Divergences (recorded in §27): the reference computes the segment
//! length with the abscissa layer; on ocad's analytic carriers the length
//! has a closed form (arc-length lines, `radius * angle` circles), with a
//! sampled fallback for later carriers. The window threshold is the
//! reference's parametric confusion (1e-9), not the 2e-7 written in the
//! slice-0 draft (transcription error, corrected against the source).
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

use nalgebra::Point3;
use ocad_brep::Curve3;

use crate::ledger::{Bounds, curve_extent_box};

/// The real-space confusion floor the reference's decisions ride on.
pub(crate) const CONFUSION: f64 = 1.0e-7;
/// The parametric confusion floor (the reference's parametric precision).
pub(crate) const P_CONFUSION: f64 = 1.0e-9;

/// The computed shrunk data of one segment.
#[derive(Debug, Clone)]
pub struct ShrunkRange {
    /// Shrunk window start.
    pub ts1: f64,
    /// Shrunk window end.
    pub ts2: f64,
    /// The window's box; `None` when the computation failed (the segment
    /// keeps its full window for intersections, §27.4 analyze).
    pub bounds: Option<Bounds>,
    /// Whether the segment is long enough to split.
    pub splittable: bool,
}

impl ShrunkRange {
    /// Whether the computation succeeded.
    pub fn done(&self) -> bool {
        self.bounds.is_some()
    }
}

/// The parametric step that moves a curve point by `tol`: arc-length
/// lines move one unit per parameter; circles move `radius` per radian;
/// the sampled fallback uses the chord estimate.
pub(crate) fn curve_resolution(curve: &Curve3, tol: f64) -> f64 {
    match curve {
        Curve3::Line(_) => tol,
        Curve3::Circle(c) => {
            let r = c.radius();
            if r > tol / 2.0 {
                2.0 * (tol / (2.0 * r)).asin()
            } else {
                std::f64::consts::TAU
            }
        }
        Curve3::Ellipse(c) => tol / c.major_radius(),
        _ => {
            // The converted carriers carry their edge range as the knot
            // domain, so the mid-domain derivative is the honest local
            // speed (the analytic arms above stay closed-form).
            let (lo, hi) = curve.domain();
            let df = curve
                .derivative((lo + hi) * 0.5)
                .map(|d| d.norm())
                .unwrap_or(1.0);
            if df > 1e-12 { tol / df } else { tol }
        }
    }
}

/// The arc length over the window: closed form on the analytic carriers,
/// sampled chord sum otherwise.
pub(crate) fn curve_length(curve: &Curve3, t1: f64, t2: f64) -> f64 {
    match curve {
        Curve3::Line(_) => (t2 - t1).abs(),
        Curve3::Circle(c) => c.radius() * (t2 - t1).abs(),
        _ => {
            const STEPS: usize = 32;
            let mut length = 0.0;
            let mut prev = curve.point(t1).unwrap_or_else(|_| Point3::origin());
            for i in 1..=STEPS {
                let t = t1 + (t2 - t1) * (i as f64) / STEPS as f64;
                let p = curve.point(t).unwrap_or_else(|_| Point3::origin());
                length += (p - prev).norm();
                prev = p;
            }
            length
        }
    }
}

/// One window end: the vertex cut's parameter, position, and tolerance.
#[derive(Debug, Clone, Copy)]
pub struct End {
    /// The curve parameter of the cut.
    pub parameter: f64,
    /// The vertex position.
    pub point: Point3<f64>,
    /// The vertex tolerance.
    pub tolerance: f64,
}

/// One ULP above `v` in magnitude (the reference's epsilon helper: the
/// distance to the nearest value of the same sign, away from zero).
fn ulp_above(v: f64) -> f64 {
    if v == 0.0 {
        return f64::MIN_POSITIVE;
    }
    if v > 0.0 {
        f64::from_bits(v.to_bits() + 1) - v
    } else {
        v - f64::from_bits(v.to_bits() + 1)
    }
}

/// Walks inward from one end of the window to the nearest parameter whose
/// curve point escapes the vertex sphere (center `end.point`, radius
/// `end.tolerance`): the reference's step-and-bisect search on the
/// analytic carriers reduces to the same crossing the stepping finds.
fn find_nearest_valid_point(
    curve: &Curve3,
    window: (f64, f64),
    from_start: bool,
    end: &End,
    eps: f64,
) -> Option<f64> {
    let (first, last) = window;
    let (start, stop, dir) = if from_start {
        (first, last, 1.0)
    } else {
        (last, first, -1.0)
    };
    let sq_tol = end.tolerance * end.tolerance;
    let vertex_pnt = end.point;
    // 1. The vertex must cover this end of the window.
    let p = curve.point(start).ok()?;
    if (p - vertex_pnt).norm_squared() > sq_tol {
        return None;
    }
    // 2. Already outside: the start parameter itself is valid. The
    // reference first steps outward and only then bisects; with the start
    // outside the sphere the search cannot begin (its step-1 check fails),
    // so the callers never ask for this case — mirror that contract.
    // 3. Step along the curve until outside the sphere.
    let res = curve_resolution(curve, end.tolerance);
    let mut step = res * 1.01;
    if step < eps {
        step = eps;
    }
    let mut u_in = start;
    let mut u_out = start;
    let mut is_out = false;
    while !is_out {
        u_in = u_out;
        u_out += dir * step;
        if (from_start && u_out > stop) || (!from_start && u_out < stop) {
            let p = curve.point(stop).ok()?;
            if (p - vertex_pnt).norm_squared() <= sq_tol {
                return None; // whole window inside the sphere
            }
            u_out = stop;
            break;
        }
        let p = curve.point(u_out).ok()?;
        is_out = (p - vertex_pnt).norm_squared() > sq_tol;
    }
    // 4. Bisect between the last inside and first outside parameter.
    while (u_out - u_in).abs() > eps {
        let mid = 0.5 * (u_in + u_out);
        let p = curve.point(mid).ok()?;
        if (p - vertex_pnt).norm_squared() > sq_tol {
            u_out = mid;
        } else {
            u_in = mid;
        }
    }
    Some(0.5 * (u_in + u_out))
}

/// The valid parameter window between the two endpoint spheres: `None`
/// when a vertex fails to cover its end, the windows invade each other,
/// or the curve escape points cross.
pub(crate) fn find_valid_range(
    curve: &Curve3,
    tol_e: f64,
    first: &End,
    last: &End,
) -> Option<(f64, f64)> {
    let (t1, t2) = (first.parameter, last.parameter);
    if t2 - t1 < P_CONFUSION {
        return None;
    }
    let max_par = t1.abs().max(t2.abs());
    let eps = (curve_resolution(curve, tol_e) * 0.1)
        .max(ulp_above(max_par))
        .max(P_CONFUSION);
    let ts1 = find_nearest_valid_point(curve, (t1, t2), true, first, eps)?;
    if t2 - ts1 < eps {
        return None;
    }
    let ts2 = find_nearest_valid_point(curve, (t1, t2), false, last, eps)?;
    if ts2 - t1 < eps {
        return None;
    }
    if ts1 > ts2 {
        return None;
    }
    Some((ts1, ts2))
}

/// Computes the shrunk data of one segment window: the reference's
/// sequence — window check, tolerance clamps, valid range, window and
/// length floors, splittability, box (§27.4).
pub fn perform(curve: &Curve3, tol_e: f64, first: &End, last: &End) -> ShrunkRange {
    let fail = ShrunkRange {
        ts1: 0.0,
        ts2: 0.0,
        bounds: None,
        splittable: false,
    };
    let (t1, t2) = (first.parameter, last.parameter);
    if t2 - t1 < P_CONFUSION {
        return fail;
    }
    // The clamps ride on copies: the tolerance floor lifts each end.
    let first = End {
        tolerance: first.tolerance.max(tol_e) + CONFUSION,
        ..*first
    };
    let last = End {
        tolerance: last.tolerance.max(tol_e) + CONFUSION,
        ..*last
    };
    let Some((ts1, ts2)) = find_valid_range(curve, tol_e, &first, &last) else {
        return fail;
    };
    if ts2 - ts1 < P_CONFUSION {
        return fail;
    }
    let length = curve_length(curve, ts1, ts2);
    if length < CONFUSION {
        return fail;
    }
    let splittable = length > 2.0 * tol_e + 2.0 * CONFUSION;
    let mut bounds = curve_extent_box(curve, (ts1, ts2)).unwrap_or(Bounds::void());
    bounds.set_gap(tol_e + CONFUSION);
    ShrunkRange {
        ts1,
        ts2,
        bounds: Some(bounds),
        splittable,
    }
}

/// Whether stored shrunk data still matches its vertices: the curve point
/// at each window end must clear the vertex sphere minus the edge's
/// relative margin.
pub(crate) fn is_valid_shrunk_data(
    curve: &Curve3,
    first: &End,
    last: &End,
    ts1: f64,
    ts2: f64,
    tol_e: f64,
) -> bool {
    let eps = tol_e * 0.01;
    for (end, t) in [(first, ts1), (last, ts2)] {
        let Ok(point) = curve.point(t) else {
            return false;
        };
        let slack = end.tolerance + CONFUSION - (point - end.point).norm();
        if slack > eps {
            return false;
        }
    }
    true
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::approx_constant
)]
mod tests {
    use super::*;
    use nalgebra::Vector3;
    use ocad_geom::{Circle3, Line3};

    const ORIGIN: Point3<f64> = Point3::new(0.0, 0.0, 0.0);

    fn unit_line() -> Curve3 {
        Curve3::Line(Line3::try_new(ORIGIN, Vector3::new(1.0, 0.0, 0.0)).unwrap())
    }

    fn end(parameter: f64, point: Point3<f64>, tolerance: f64) -> End {
        End {
            parameter,
            point,
            tolerance,
        }
    }

    #[test]
    fn line_window_shrinks_by_the_vertex_spheres() {
        let curve = unit_line();
        let first = end(0.0, ORIGIN, 1.0e-9);
        let last = end(10.0, Point3::new(10.0, 0.0, 0.0), 1.0e-9);
        let r = perform(&curve, 1.0e-9, &first, &last);
        // tolV clamped to max(tolV, tolE) + confusion = 1e-7 + 1e-7.
        assert!(r.done());
        let slack = 1.0e-9f64.max(1.0e-9) + CONFUSION;
        assert!((r.ts1 - slack).abs() < 1e-6, "ts1 = {}", r.ts1);
        assert!((r.ts2 - (10.0 - slack)).abs() < 1e-6, "ts2 = {}", r.ts2);
        assert!(r.splittable, "10-unit window is splittable");
    }

    #[test]
    fn window_fails_when_a_sphere_covers_both_ends() {
        let curve = unit_line();
        // The vertex at the start carries a sphere wider than the window.
        let first = end(0.0, ORIGIN, 1.0);
        let last = end(1.0e-8, Point3::new(1.0e-8, 0.0, 0.0), 1.0e-9);
        let r = perform(&curve, 1.0e-9, &first, &last);
        assert!(!r.done());
        assert!(!r.splittable);
    }

    #[test]
    fn circle_window_length_uses_radius_times_angle() {
        let curve = Curve3::Circle(
            Circle3::try_new(
                ORIGIN,
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                2.0,
            )
            .unwrap(),
        );
        // Vertex spheres shrink the quarter arc [0, pi/2] by their radii.
        let first = end(0.0, curve.point(0.0).unwrap(), 1.0e-9);
        let last = end(
            std::f64::consts::FRAC_PI_2,
            curve.point(std::f64::consts::FRAC_PI_2).unwrap(),
            1.0e-9,
        );
        let r = perform(&curve, 1.0e-9, &first, &last);
        assert!(r.done());
        // Each sphere (radius tolE-clamped + confusion ~ 1.01e-7) eats
        // ~1.01e-7 of arc, i.e. ~5.05e-8 of angle on a radius-2 circle.
        let eat = (1.0e-9 + CONFUSION) / 2.0;
        let expect = 2.0 * (std::f64::consts::FRAC_PI_2 - 2.0 * eat);
        assert!(
            (curve_length(&curve, r.ts1, r.ts2) - expect).abs() < 1e-4,
            "length {}",
            curve_length(&curve, r.ts1, r.ts2)
        );
    }

    #[test]
    fn valid_shrunk_data_rejects_stale_windows() {
        let curve = unit_line();
        let first = end(0.0, ORIGIN, 1.0e-7);
        let last = end(10.0, Point3::new(10.0, 0.0, 0.0), 1.0e-7);
        assert!(is_valid_shrunk_data(
            &curve, &first, &last, 0.5, 9.5, 1.0e-9
        ));
        // A window end inside its vertex sphere is stale.
        assert!(!is_valid_shrunk_data(
            &curve, &first, &last, 1.0e-9, 9.5, 1.0e-9
        ));
    }
}
