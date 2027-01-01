//! Curve projection primitives: the bounded closest point of a spatial
//! point on any curve carrier (the spline-conversion slice's
//! vertex/edge arm; provenance in tech-selection §28).
//!
//! Straight carriers take the exact linear projection; every other
//! carrier starts from the best of a uniform sweep and refines with a
//! bracketed Newton on the tangent-distance product, using a finite
//! difference for its slope so carriers without second derivatives
//! work. The result is deterministic: plain arithmetic only.

use nalgebra::Point3;
use ocad_kernel::fast_path::{self, PathId};

use crate::{CurveArc, CurveKind, GeomError, ParamCurve3};

/// A curve of more arcs than this is searched arc by arc: a uniform sweep
/// would step over whole turns of it.
const MANY_ARCS: usize = 24;

/// The bounded closest point of `point` on `curve` over `domain`:
/// `(parameter, distance)`.
pub fn curve_closest_point(
    curve: &dyn ParamCurve3,
    domain: (f64, f64),
    point: Point3<f64>,
) -> Result<(f64, f64), GeomError> {
    let line_foot = || -> Result<Option<(f64, f64)>, GeomError> {
        if curve.kind() != CurveKind::Line {
            return Ok(None);
        }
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
        Ok(Some((t, dist)))
    };
    if let Some(foot) = fast_path::attempt_result(PathId::LineClosestPoint, line_foot)? {
        return Ok(foot);
    }
    let (lo, hi) = domain;
    let arcs = curve.arcs(domain);
    if arcs.len() > MANY_ARCS {
        return closest_of_arcs(curve, &arcs, point);
    }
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
    let mut starts = vec![best_t];
    // The foot can lie on either side of a closed curve's seam.
    if (best_t == lo || best_t == hi) && (curve.value(lo)? - curve.value(hi)?).norm() <= 1.0e-7 {
        starts.push(if best_t == lo { hi } else { lo });
    }
    for mut t in starts {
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

    /// Of 32 turns a few even samples fall on the wrong one, or miss a
    /// crossing.
    #[test]
    fn every_turn_of_a_long_coil_is_found() {
        const TURNS: usize = 32;
        const STEPS: usize = 24;
        let count = TURNS * STEPS;
        let at = |turn: f64| {
            let angle = std::f64::consts::TAU * turn;
            Point3::new(3.0 * cos(angle), 3.0 * sin(angle), 1.25 * turn)
        };
        let places: Vec<_> = (0..=count)
            .map(|k| {
                let p = at(k as f64 / STEPS as f64);
                nalgebra::Vector4::new(p.x, p.y, p.z, 1.0)
            })
            .collect();
        let coil = crate::interpolate::interpolate_curve(&places, (0.0, TURNS as f64)).unwrap();
        for k in 0..57 {
            let turn = 0.3 + 0.55 * f64::from(k);
            let on = coil.point(turn).unwrap();
            let out = Vector3::new(on.x, on.y, 0.0).normalize();
            let (found, off) = curve_closest_point(&coil, coil.domain(), on + 0.1 * out).unwrap();
            assert!((found - turn).abs() < 1.0e-4, "{found} against {turn}");
            assert!((off - 0.1).abs() < 1.0e-5, "{off}");
        }
        // Up one side: once a turn.
        let up = Line3::try_new(at(0.25) - Vector3::z(), Vector3::z()).unwrap();
        let met = curves_crossings(&coil, coil.domain(), &up, (0.0, 50.0), 1.0e-6);
        assert_eq!(met.len(), TURNS);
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
    fn a_foot_by_the_seam_is_found_from_either_end() {
        let circle = unit_circle();
        for start in 0..200 {
            let lo = start as f64 * 0.05;
            let hi = lo + 2.0 * std::f64::consts::PI;
            for foot in [lo + 0.007, hi - 0.007] {
                let p = Point3::new(cos(foot), sin(foot), 0.0);
                let (t, dist) = curve_closest_point(&circle, (lo, hi), p).unwrap();
                assert!(dist < 1.0e-12, "{foot} from {lo}: {t}, {dist}");
            }
        }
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

/// [`curve_closest_point`] on a curve of many arcs: nearest boxes first, until
/// none is nearer than what has been found.
fn closest_of_arcs(
    curve: &dyn ParamCurve3,
    arcs: &[CurveArc],
    point: Point3<f64>,
) -> Result<(f64, f64), GeomError> {
    const STEPS: usize = 4;
    let mut queue: Vec<(f64, (f64, f64))> = arcs
        .iter()
        .map(|arc| {
            let off = |k: usize| (arc.low[k] - point[k]).max(point[k] - arc.high[k]).max(0.0);
            (off(0).hypot(off(1)).hypot(off(2)), arc.range)
        })
        .collect();
    queue.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.0.total_cmp(&b.1.0)));
    let mut best = (arcs[0].range.0, f64::INFINITY);
    for (bound, (lo, hi)) in queue {
        if bound > best.1 {
            break;
        }
        let mut near = (lo, f64::INFINITY);
        for step in 0..=STEPS {
            let t = if step == STEPS {
                hi
            } else {
                lo + (hi - lo) * step as f64 / STEPS as f64
            };
            let distance = (curve.value(t)? - point).norm();
            if distance < near.1 {
                near = (t, distance);
            }
        }
        // Nearest at an end, and going away from it, it has no foot inside.
        let leaving =
            |t: f64| -> Result<f64, GeomError> { Ok((curve.value(t)? - point).dot(&curve.d1(t)?)) };
        let at_an_end =
            (near.0 == lo && leaving(lo)? >= 0.0) || (near.0 == hi && leaving(hi)? <= 0.0);
        let mut t = near.0;
        for _ in 0..if at_an_end { 0 } else { 24 } {
            let offset = curve.value(t)? - point;
            let along = curve.d1(t)?;
            let slope = along.dot(&along) + offset.dot(&curve.d2(t)?);
            if slope.abs() < 1.0e-30 {
                break;
            }
            let next = (t - offset.dot(&along) / slope).clamp(lo, hi);
            let step = (next - t).abs();
            t = next;
            let distance = (curve.value(t)? - point).norm();
            if distance <= near.1 {
                near = (t, distance);
            }
            if step < 1.0e-14 * (hi - lo) {
                break;
            }
        }
        if near.1 < best.1 {
            best = near;
        }
    }
    Ok(best)
}

/// The transversal crossing parameters of two curve carriers over their
/// domains: `(a_parameter, b_parameter)` pairs where the carriers meet
/// within `tol`. Endpoint touches come from closest-point projections;
/// interior crossings from sweep seeds refined by a two-parameter
/// Newton on the distance stationarity (exact carrier second
/// derivatives through the port). Tangent/overlap riding of rational
/// carriers is out of scope here (the linear arms handle straight
/// overlaps exactly).
pub fn curves_crossings(
    a: &dyn ParamCurve3,
    da: (f64, f64),
    b: &dyn ParamCurve3,
    db: (f64, f64),
    tol: f64,
) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    let keep = |out: &mut Vec<(f64, f64)>, pair: (f64, f64)| {
        let near = out
            .iter()
            .any(|&(u, v)| (u - pair.0).abs() < 1.0e-9 && (v - pair.1).abs() < 1.0e-9);
        if !near {
            out.push(pair);
        }
    };
    // Endpoint arms: each carrier's ends projected onto the other.
    for &ta in &[da.0, da.1] {
        let pa = match a.value(ta) {
            Ok(p) => p,
            Err(_) => continue,
        };
        if let Ok((tb, d)) = curve_closest_point(b, db, pa) {
            if d <= tol {
                keep(&mut out, (ta, tb));
            }
        }
    }
    for &tb in &[db.0, db.1] {
        let pb = match b.value(tb) {
            Ok(p) => p,
            Err(_) => continue,
        };
        if let Ok((ta, d)) = curve_closest_point(a, da, pb) {
            if d <= tol {
                keep(&mut out, (ta, tb));
            }
        }
    }
    let arcs = [a.arcs(da), b.arcs(db)];
    if arcs.iter().any(|arcs| arcs.len() > MANY_ARCS) {
        let ([arcs_a, arcs_b], swapped) = if arcs[0].len() > MANY_ARCS {
            (arcs, false)
        } else {
            let [arcs_a, arcs_b] = arcs;
            ([arcs_b, arcs_a], true)
        };
        let (along, other) = if swapped {
            ((b, db, arcs_a), (a, da, arcs_b))
        } else {
            ((a, da, arcs_a), (b, db, arcs_b))
        };
        for (u, v) in crossings_of_arcs(along, other, tol) {
            let pair = if swapped { (v, u) } else { (u, v) };
            let close = |p: Result<Point3<f64>, GeomError>, q: Result<Point3<f64>, GeomError>| {
                p.and_then(|p| Ok((p - q?).norm() <= tol)).unwrap_or(false)
            };
            let known = out.iter().any(|&(x, y)| {
                close(a.value(x), a.value(pair.0)) && close(b.value(y), b.value(pair.1))
            });
            if !known {
                out.push(pair);
            }
        }
        out.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
        return out;
    }
    // Interior crossings: sweep a's parameter, project onto b, and
    // refine every near basin with the two-parameter Newton.
    const SWEEPS: usize = 48;
    let mut seeds: Vec<(f64, f64)> = Vec::new();
    let mut prev: Option<(f64, f64, f64)> = None; // (u, v, distance)
    for k in 0..=SWEEPS {
        let ua = da.0 + (da.1 - da.0) * k as f64 / SWEEPS as f64;
        let pa = match a.value(ua) {
            Ok(p) => p,
            Err(_) => continue,
        };
        let Ok((vb, d)) = curve_closest_point(b, db, pa) else {
            continue;
        };
        // A local minimum of the sweep distance seeds a Newton: the
        // crossing itself may sit a whole node away (the distance is
        // flat there only to second order, so the acceptance belongs
        // to the refinement, not the seed).
        if let Some((pu, pv, pd)) = prev {
            if pd < d
                && !seeds
                    .iter()
                    .any(|&(u, v)| (u - pu).abs() < 1.0e-9 && (v - pv).abs() < 1.0e-9)
            {
                seeds.push((pu, pv));
            }
        }
        prev = Some((ua, vb, d));
    }
    for (u0, v0) in seeds {
        if let Some(pair) = refine_crossing(a, da, b, db, u0, v0, tol) {
            keep(&mut out, pair);
        }
    }
    out.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
    out
}

/// A curve, its range and the arcs it is searched by.
type Arced<'a> = (&'a dyn ParamCurve3, (f64, f64), Vec<CurveArc>);

/// The crossings of two curves, the first of many arcs: the distance to the
/// second is sampled over each arc whose box comes near a box of the second,
/// and each least of it refined. A least beside a sample within the tolerance
/// lies inside a stretch where the two run together, which has ends and no
/// crossing.
fn crossings_of_arcs(
    (a, da, arcs_a): Arced<'_>,
    (b, db, arcs_b): Arced<'_>,
    tol: f64,
) -> Vec<(f64, f64)> {
    const STEPS: usize = 8;
    let arcs_b = if arcs_b.is_empty() {
        swept_arcs(b, db, 64)
    } else {
        arcs_b
    };
    let near = |p: &CurveArc| {
        arcs_b
            .iter()
            .any(|q| (0..3).all(|k| p.low[k] <= q.high[k] + tol && q.low[k] <= p.high[k] + tol))
    };
    let count = arcs_a.len() * STEPS;
    let at = |k: usize| {
        let (lo, hi) = arcs_a[(k / STEPS).min(arcs_a.len() - 1)].range;
        if k == count {
            hi
        } else {
            lo + (hi - lo) * (k % STEPS) as f64 / STEPS as f64
        }
    };
    let mut wanted = vec![false; count + 1];
    for (k, arc) in arcs_a.iter().enumerate() {
        if near(arc) {
            wanted[k * STEPS..=(k + 1) * STEPS].fill(true);
        }
    }
    let mut samples: Vec<Option<(f64, f64)>> = vec![None; count + 1];
    let mut sample = |k: usize| -> (f64, f64) {
        *samples[k].get_or_insert_with(|| {
            a.value(at(k))
                .and_then(|p| closest_of_arcs(b, &arcs_b, p))
                .unwrap_or((db.0, f64::INFINITY))
        })
    };
    let mut found = Vec::new();
    for k in (0..=count).filter(|&k| wanted[k]) {
        let (v, off) = sample(k);
        let beside = [k.checked_sub(1), (k < count).then_some(k + 1)];
        let beside = beside.map(|k| k.map(|k| sample(k).1));
        if beside.iter().flatten().all(|&d| off <= d && d > tol) {
            found.extend(refine_crossing(a, da, b, db, at(k), v, tol));
        }
    }
    found
}

/// A curve over `range` in `count` arcs, each boxed by its ends and middle
/// and by as much again as the middle stands off the chord.
fn swept_arcs(curve: &dyn ParamCurve3, range: (f64, f64), count: usize) -> Vec<CurveArc> {
    let (lo, hi) = range;
    let at = |k: usize| {
        if k == count {
            hi
        } else {
            lo + (hi - lo) * k as f64 / count as f64
        }
    };
    (0..count)
        .filter_map(|k| {
            let (from, to) = (at(k), at(k + 1));
            let [p, m, q] = [from, 0.5 * (from + to), to].map(|t| curve.value(t).ok());
            let (p, m, q) = (p?, m?, q?);
            let bow = (m - nalgebra::center(&p, &q)).norm();
            let edge = |pick: fn(f64, f64) -> f64, grow: f64| {
                Point3::from([0, 1, 2].map(|k| pick(pick(p[k], m[k]), q[k]) + grow))
            };
            Some(CurveArc {
                range: (from, to),
                low: edge(f64::min, -bow),
                high: edge(f64::max, bow),
            })
        })
        .collect()
}

/// Gauss-Newton minimization of the carrier-pair distance: three
/// residual components `r = A(u) - B(v)` over two parameters (the
/// normal equations use the constant gramian `[[A'·A', -A'·B'], ...
/// [B'·B']]`), which stays stable far from the solution where a
/// stationarity Newton would walk away. Accepted only when the final
/// distance stays within `tol`.
fn refine_crossing(
    a: &dyn ParamCurve3,
    da: (f64, f64),
    b: &dyn ParamCurve3,
    db: (f64, f64),
    u0: f64,
    v0: f64,
    tol: f64,
) -> Option<(f64, f64)> {
    let (mut u, mut v) = (u0.clamp(da.0, da.1), v0.clamp(db.0, db.1));
    for _ in 0..24 {
        let pa = a.value(u).ok()?;
        let pb = b.value(v).ok()?;
        let a1 = a.d1(u).ok()?;
        let b1 = b.d1(v).ok()?;
        let w = pa - pb;
        let juu = a1.dot(&a1);
        let juv = -a1.dot(&b1);
        let jvv = b1.dot(&b1);
        let det = juu * jvv - juv * juv;
        if det.abs() < 1.0e-30 {
            break;
        }
        let ru = w.dot(&a1);
        let rv = -w.dot(&b1);
        // The solve yields the step itself (already descent-signed).
        let du = -(jvv * ru - juv * rv) / det;
        let dv = -(-juv * ru + juu * rv) / det;
        let du = du.clamp(-(da.1 - da.0), da.1 - da.0);
        let dv = dv.clamp(-(db.1 - db.0), db.1 - db.0);
        u = (u + du).clamp(da.0, da.1);
        v = (v + dv).clamp(db.0, db.1);
        if du.abs() < 1.0e-14 * (da.1 - da.0) && dv.abs() < 1.0e-14 * (db.1 - db.0) {
            break;
        }
    }
    let pa = a.value(u).ok()?;
    let pb = b.value(v).ok()?;
    let dist = (pa - pb).norm();
    if dist <= tol { Some((u, v)) } else { None }
}

#[cfg(test)]
mod crossing_tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

    use super::*;
    use crate::{Circle3, convert_curve};
    use nalgebra::Vector3;
    use ocad_math::deterministic::{cos, sin};

    fn rim_circle(center: Point3<f64>) -> Circle3 {
        Circle3::try_new(
            center,
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap()
    }

    /// Two coplanar unit rims centered 1.2 apart cross at two spots;
    /// the converted rational storages must reproduce both.
    #[test]
    fn converted_crossing_rims_meet_twice() {
        let a = convert_curve::circle_to_bspline(&rim_circle(Point3::origin())).unwrap();
        let b = convert_curve::circle_to_bspline(&rim_circle(Point3::new(1.2, 0.0, 0.0))).unwrap();
        let crossings = curves_crossings(&a, a.domain(), &b, b.domain(), 1.0e-6);
        assert_eq!(crossings.len(), 2, "two rim crossings");
        for &(ua, ub) in &crossings {
            let pa = a.value(ua).unwrap();
            let pb = b.value(ub).unwrap();
            assert!((pa - pb).norm() < 1.0e-9, "crossing pair apart");
            // The crossing azimuths sit at x = 1.2/2 = 0.6.
            assert!((pa.x - 0.6).abs() < 1.0e-6, "x {pa:?}");
        }
    }

    /// Skew rims (one lifted) never touch: empty output.
    #[test]
    fn lifted_rims_do_not_cross() {
        let a = convert_curve::circle_to_bspline(&rim_circle(Point3::origin())).unwrap();
        let b = convert_curve::circle_to_bspline(&rim_circle(Point3::new(0.0, 0.0, 0.5))).unwrap();
        let crossings = curves_crossings(&a, a.domain(), &b, b.domain(), 1.0e-6);
        assert!(crossings.is_empty());
    }

    /// A rim's endpoint touching the other rim's side records one pair.
    #[test]
    fn endpoint_touch_is_recorded() {
        // Arc [0, pi] of one rim; its start (1,0,0) touches the second
        // rim's side at azimuth pi (point (-1,0,0))... place the second
        // rim centered at (2,0,0): its point (-1,0,0) = the arc start.
        let a = convert_curve::circle_arc_to_bspline(
            &rim_circle(Point3::origin()),
            0.0,
            std::f64::consts::PI,
        )
        .unwrap();
        let b = convert_curve::circle_to_bspline(&rim_circle(Point3::new(2.0, 0.0, 0.0))).unwrap();
        let crossings = curves_crossings(&a, a.domain(), &b, b.domain(), 1.0e-6);
        assert!(!crossings.is_empty(), "the shared point must surface");
        for &(ua, ub) in &crossings {
            let pa = a.value(ua).unwrap();
            let pb = b.value(ub).unwrap();
            assert!((pa - pb).norm() < 1.0e-6);
        }
        let _ = (cos(0.0), sin(0.0));
    }
}
