//! The generic extrema search: deterministic grid seeding plus a bounded
//! local refinement for the carrier pairs the analytic ladder declines
//! (free curves, free surface pairs). The reference's global tier keeps
//! the same outer contract — all isolated global minima over the windows,
//! the parallel verdict only for a solution band the midpoint and
//! endpoint checks confirm — while the seeding stays a plain uniform grid
//! so the results are process-independent (docs/tech-selection.md §32).

use nalgebra::Point3;
use ocad_kernel::precision::{LINEAR, SQUARE_LINEAR};

use super::{CurveCarrier, Extremum, PairExtrema, SurfaceCarrier};

// The refinement knobs of the generic tier (algorithm tuning, not
// tolerances — the precision scale they compare against lives in
// ocad_kernel::precision).
/// The initial Levenberg damping of the refinement step.
const REFINE_DAMPING: f64 = 1.0e-12;
/// The step-size floor at which the refinement stops.
const REFINE_STEP_FLOOR: f64 = 1.0e-13;
/// The relative width at which near-minimal curve-curve solutions stay.
const COLLECT_RELATIVE: f64 = 1.0e-12;
/// The relative width at which near-minimal curve-surface solutions stay.
const COLLECT_RELATIVE_CS: f64 = 1.0e-9;

/// Uniform grid resolution per axis for the seeding phase.
const GRID: usize = 32;

/// Refinement iterations per seed.
const REFINE_STEPS: usize = 32;

/// Deduplication grid: solutions inside one cell of this relative width
/// collapse into their best member.
const DEDUP_CELLS: usize = 1_000_000;

/// A finite view of a window: infinite ends clamp to a wide finite band
/// (the generic tier only ever sees free carriers whose windows are
/// finite; the clamp is a guard for mixed analytic/free pairs).
fn finite_window(window: (f64, f64)) -> (f64, f64) {
    (
        if window.0.is_infinite() {
            -1.0e3
        } else {
            window.0
        },
        if window.1.is_infinite() {
            1.0e3
        } else {
            window.1
        },
    )
}

/// The squared distance between the carriers at `(ta, tb)`, or `None`
/// where an evaluation fails (the grid skips the hole).
fn pair_sq(a: &CurveCarrier, ta: f64, b: &CurveCarrier, tb: f64) -> Option<f64> {
    let pa = a.point(ta).ok()?;
    let pb = b.point(tb).ok()?;
    Some((pa - pb).norm_squared())
}

/// The bounded damped Newton on `F(ta, tb) = |A(ta) - B(tb)|²` from one
/// seed: the step solves the damped 2×2 Gauss-Newton system, clamps into
/// the window, and halves when the distance grows. Deterministic plain
/// arithmetic only.
fn refine_pair(
    a: &CurveCarrier,
    b: &CurveCarrier,
    wa: (f64, f64),
    wb: (f64, f64),
    seed: (f64, f64),
) -> Option<Extremum> {
    let (mut ta, mut tb) = seed;
    let mut best = Extremum::curves(ta, a.point(ta).ok()?, tb, b.point(tb).ok()?);
    let scale_a = (wa.1 - wa.0).abs().max(1.0);
    let scale_b = (wb.1 - wb.0).abs().max(1.0);
    for _ in 0..REFINE_STEPS {
        let pa = a.point(ta).ok()?;
        let pb = b.point(tb).ok()?;
        let da = a.derivative(ta).ok()?;
        let db = b.derivative(tb).ok()?;
        let r = pa - pb;
        // Gradient of the squared distance.
        let ga = 2.0 * r.dot(&da);
        let gb = -2.0 * r.dot(&db);
        // Gauss-Newton Hessian blocks.
        let haa = 2.0 * da.dot(&da);
        let hab = -2.0 * da.dot(&db);
        let hbb = 2.0 * db.dot(&db);
        // Damped solve of H·step = -grad (with the damping grown until the
        // determinant is usable).
        let mut damping = REFINE_DAMPING;
        let mut step = (0.0f64, 0.0f64);
        for _ in 0..8 {
            let aa = haa + damping;
            let bb = hbb + damping;
            let det = aa * bb - hab * hab;
            if det.abs() > 1.0e-30 {
                let ga_d = -ga;
                let gb_d = -gb;
                step = (
                    (ga_d * bb - gb_d * hab) / det,
                    (gb_d * aa - ga_d * hab) / det,
                );
                break;
            }
            damping *= 100.0;
        }
        // Clamp the step, halve it while the distance grows.
        let mut sa = step.0.clamp(-scale_a, scale_a);
        let mut sb = step.1.clamp(-scale_b, scale_b);
        let mut accepted = false;
        for _ in 0..8 {
            let ca = (ta + sa).clamp(wa.0, wa.1);
            let cb = (tb + sb).clamp(wb.0, wb.1);
            let Ok(pa_new) = a.point(ca) else {
                break;
            };
            let Ok(pb_new) = b.point(cb) else {
                break;
            };
            let f_new = (pa_new - pb_new).norm_squared();
            if f_new <= best.sq_dist {
                ta = ca;
                tb = cb;
                if f_new < best.sq_dist {
                    best = Extremum::curves(ta, pa_new, tb, pb_new);
                }
                accepted = true;
                break;
            }
            sa *= 0.5;
            sb *= 0.5;
        }
        if !accepted
            || (sa.abs() < REFINE_STEP_FLOOR * scale_a && sb.abs() < REFINE_STEP_FLOOR * scale_b)
        {
            break;
        }
    }
    Some(best)
}

/// The generic curve-curve tier: grid seeding over the windows, bounded
/// refinement per seed basin, deduplication, then the parallel verdict
/// through the reference's midpoint check (a solution set whose every
/// adjacent midpoint stays at the minimum is a band, not isolated
/// points).
pub(crate) fn curve_curve_generic(a: &CurveCarrier, b: &CurveCarrier) -> PairExtrema {
    let wa = finite_window(a.window());
    let wb = finite_window(b.window());
    // Seed grid.
    let mut cells: Vec<(f64, f64, f64)> = Vec::with_capacity((GRID + 1) * (GRID + 1));
    for i in 0..=GRID {
        let ta = wa.0 + (wa.1 - wa.0) * (i as f64 / GRID as f64);
        for j in 0..=GRID {
            let tb = wb.0 + (wb.1 - wb.0) * (j as f64 / GRID as f64);
            if let Some(sq) = pair_sq(a, ta, b, tb) {
                cells.push((ta, tb, sq));
            }
        }
    }
    if cells.is_empty() {
        return PairExtrema::Empty;
    }
    cells.sort_by(|x, y| x.2.total_cmp(&y.2));
    let best_sq = cells[0].2;
    // Seeds: the best cell of each separated basin (a 2% window-width
    // neighborhood), capped.
    let mut seeds: Vec<(f64, f64)> = Vec::new();
    for (ta, tb, sq) in &cells {
        if seeds.len() >= 8 {
            break;
        }
        if *sq > best_sq + 0.25 * (best_sq.max(1.0)) {
            break;
        }
        let near = |s: &(f64, f64)| {
            (s.0 - ta).abs() < 0.02 * (wa.1 - wa.0) && (s.1 - tb).abs() < 0.02 * (wb.1 - wb.0)
        };
        if !seeds.iter().any(near) {
            seeds.push((*ta, *tb));
        }
    }
    // Refine and dedup.
    let mut refined: Vec<Extremum> = seeds
        .into_iter()
        .filter_map(|s| refine_pair(a, b, wa, wb, s))
        .collect();
    refined.sort_by(|x, y| x.sq_dist.total_cmp(&y.sq_dist));
    let min_sq = refined.first().map(|e| e.sq_dist).unwrap_or(f64::INFINITY);
    // Keep the near-minimal solutions (the reference's rounding-scale
    // filter) and collapse near-coincident pairs.
    let keep_sq = min_sq + (min_sq.max(1.0) * COLLECT_RELATIVE).max(SQUARE_LINEAR);
    let mut kept: Vec<Extremum> = Vec::new();
    for e in refined {
        if e.sq_dist > keep_sq {
            break;
        }
        let duplicate = kept.iter().any(|k| {
            (k.param_a() - e.param_a()).abs() < (wa.1 - wa.0) / DEDUP_CELLS as f64
                && (k.param_b() - e.param_b()).abs() < (wb.1 - wb.0) / DEDUP_CELLS as f64
        });
        if !duplicate {
            kept.push(e);
        }
    }
    if kept.is_empty() {
        return PairExtrema::Empty;
    }
    kept.sort_by(|x, y| {
        x.param_a()
            .total_cmp(&y.param_a())
            .then(x.param_b().total_cmp(&y.param_b()))
    });
    // The parallel verdict: every adjacent midpoint must sit at the
    // minimum (a degenerate solution band); isolated near-touching pairs
    // (a seam's two ends) have a far-apart midpoint and stay points.
    if kept.len() > 1 {
        let all_band = kept.windows(2).all(|w| {
            let mid = (
                0.5 * (w[0].param_a() + w[1].param_a()),
                0.5 * (w[0].param_b() + w[1].param_b()),
            );
            pair_sq(a, mid.0, b, mid.1).is_some_and(|sq| (sq - min_sq).abs() < LINEAR)
        });
        if all_band {
            return PairExtrema::Parallel { sq_dist: min_sq };
        }
    }
    PairExtrema::Points(kept)
}

/// The squared distance from a point to a surface carrier over its window:
/// the analytic payloads in closed form, the generic port through a
/// coarse window grid.
fn point_surface_sq(s: &SurfaceCarrier, p: Point3<f64>) -> f64 {
    match s {
        SurfaceCarrier::Plane(pl) => {
            let d = (p - pl.origin()).dot(&pl.normal());
            d * d
        }
        SurfaceCarrier::Sphere(sp) => {
            let d = (p - sp.center()).norm() - sp.radius();
            d * d
        }
        SurfaceCarrier::Param(_) => {
            // The generic port: the closest of a window grid.
            let Some(((u0, u1), (v0, v1))) = s.param_window() else {
                return f64::INFINITY;
            };
            let n = 16usize;
            let mut best = f64::INFINITY;
            for i in 0..=n {
                let u = u0 + (u1 - u0) * (i as f64 / n as f64);
                for j in 0..=n {
                    let v = v0 + (v1 - v0) * (j as f64 / n as f64);
                    if let Ok(q) = s.point(u, v) {
                        best = best.min((p - q).norm_squared());
                    }
                }
            }
            best
        }
    }
}

/// The generic curve-surface tier: a 1D sweep of the curve's distance to
/// the surface with a bounded golden-section refinement per basin.
pub(crate) fn curve_surface_generic(c: &CurveCarrier, s: &SurfaceCarrier) -> PairExtrema {
    let wc = finite_window(c.window());
    let n = 129usize;
    let mut cells: Vec<(f64, f64)> = Vec::with_capacity(n);
    for i in 0..n {
        let tc = wc.0 + (wc.1 - wc.0) * (i as f64 / (n - 1) as f64);
        if let Ok(p) = c.point(tc) {
            cells.push((tc, point_surface_sq(s, p)));
        }
    }
    if cells.is_empty() {
        return PairExtrema::Empty;
    }
    cells.sort_by(|x, y| x.1.total_cmp(&y.1));
    let min_sq = cells[0].1;
    // Basins: one seed per separated 2% bucket among the near-minimal
    // samples.
    let mut seeds: Vec<f64> = Vec::new();
    for (tc, sq) in &cells {
        if *sq > min_sq + (min_sq.max(1.0) * COLLECT_RELATIVE) {
            break;
        }
        let near = |s: &f64| (*s - tc).abs() < 0.02 * (wc.1 - wc.0);
        if !seeds.iter().any(near) {
            seeds.push(*tc);
        }
        if seeds.len() >= 8 {
            break;
        }
    }
    let mut out: Vec<Extremum> = Vec::new();
    for seed in seeds {
        // Golden-section bracket around the seed.
        let span = 0.05 * (wc.1 - wc.0);
        let mut lo = (seed - span).max(wc.0);
        let mut hi = (seed + span).min(wc.1);
        let dist = |tc: f64, s: &SurfaceCarrier| -> f64 {
            c.point(tc)
                .map(|p| point_surface_sq(s, p))
                .unwrap_or(f64::INFINITY)
        };
        let phi = 0.618_033_988_749_894_9;
        let mut m1 = hi - phi * (hi - lo);
        let mut m2 = lo + phi * (hi - lo);
        let mut f1 = dist(m1, s);
        let mut f2 = dist(m2, s);
        for _ in 0..80 {
            if f1 < f2 {
                hi = m2;
                m2 = m1;
                f2 = f1;
                m1 = hi - phi * (hi - lo);
                f1 = dist(m1, s);
            } else {
                lo = m1;
                m1 = m2;
                f1 = f2;
                m2 = lo + phi * (hi - lo);
                f2 = dist(m2, s);
            }
            if (hi - lo) < 1.0e-13 * (wc.1 - wc.0).abs().max(1.0) {
                break;
            }
        }
        let tc = 0.5 * (lo + hi);
        let Ok(p) = c.point(tc) else {
            continue;
        };
        let sq = point_surface_sq(s, p);
        if sq > min_sq + (min_sq.max(1.0) * COLLECT_RELATIVE_CS).max(SQUARE_LINEAR) {
            continue;
        }
        // The surface-side parameters and foot: analytic inverses where
        // available, the nearest window-grid sample otherwise.
        let (uv, ps) = nearest_surface_foot(s, p);
        let e = Extremum::curve_surface(tc, p, uv, ps);
        if !out
            .iter()
            .any(|k| (k.param_a() - tc).abs() < (wc.1 - wc.0) / DEDUP_CELLS as f64)
        {
            out.push(e);
        }
    }
    if out.is_empty() {
        PairExtrema::Empty
    } else {
        PairExtrema::Points(out)
    }
}

/// The nearest surface `(u, v)` and point to `p`: the analytic inverse's
/// foot, or the closest window-grid sample for the generic port.
fn nearest_surface_foot(s: &SurfaceCarrier, p: Point3<f64>) -> ((f64, f64), Point3<f64>) {
    match s {
        SurfaceCarrier::Plane(pl) => {
            let n = pl.normal();
            let ps = p - n * ((p - pl.origin()).dot(&n));
            (s.parameters_of(ps).unwrap_or((0.0, 0.0)), ps)
        }
        SurfaceCarrier::Sphere(sp) => {
            let rel = p - sp.center();
            let ps = if rel.norm_squared() < SQUARE_LINEAR {
                sp.point(0.0, 0.0)
            } else {
                sp.center() + rel.normalize() * sp.radius()
            };
            (s.parameters_of(ps).unwrap_or((0.0, 0.0)), ps)
        }
        SurfaceCarrier::Param(_) => {
            let Some(((u0, u1), (v0, v1))) = s.param_window() else {
                return ((0.0, 0.0), p);
            };
            let n = 32usize;
            let mut best = ((u0, v0), p, f64::INFINITY);
            for i in 0..=n {
                let u = u0 + (u1 - u0) * (i as f64 / n as f64);
                for j in 0..=n {
                    let v = v0 + (v1 - v0) * (j as f64 / n as f64);
                    if let Ok(q) = s.point(u, v) {
                        let d = (p - q).norm_squared();
                        if d < best.2 {
                            best = ((u, v), q, d);
                        }
                    }
                }
            }
            (best.0, best.1)
        }
    }
}

/// The generic surface-surface tier: two window grids, the best pair of
/// samples, one bounded refinement. Only the free-carrier fallback — the
/// corpus's analytic pairs resolve in the ladder.
pub(crate) fn surface_surface_generic(a: &SurfaceCarrier, b: &SurfaceCarrier) -> PairExtrema {
    // A work grid over one carrier: its declared window when it has one,
    // a wide work box otherwise (the corpus's analytic pairs never reach
    // this arm).
    let grid = |s: &SurfaceCarrier| -> Vec<(f64, f64, Point3<f64>)> {
        let Some(((u0, u1), (v0, v1))) = s.param_window() else {
            let mut out = Vec::new();
            for i in 0..=20 {
                let u = -20.0 + 2.0 * i as f64;
                for j in 0..=20 {
                    let v = -20.0 + 2.0 * j as f64;
                    if let Ok(p) = s.point(u, v) {
                        out.push((u, v, p));
                    }
                }
            }
            return out;
        };
        let n = 21usize;
        let mut out = Vec::with_capacity((n + 1) * (n + 1));
        for i in 0..=n {
            let u = u0 + (u1 - u0) * (i as f64 / n as f64);
            for j in 0..=n {
                let v = v0 + (v1 - v0) * (j as f64 / n as f64);
                if let Ok(p) = s.point(u, v) {
                    out.push((u, v, p));
                }
            }
        }
        out
    };
    let ga = grid(a);
    let gb = grid(b);
    if ga.is_empty() || gb.is_empty() {
        return PairExtrema::Empty;
    }
    let mut best: Option<Extremum> = None;
    for (u1, v1, p1) in &ga {
        for (u2, v2, p2) in &gb {
            let candidate = Extremum::surfaces((*u1, *v1), *p1, (*u2, *v2), *p2);
            if best.as_ref().is_none_or(|b| candidate.sq_dist < b.sq_dist) {
                best = Some(candidate);
            }
        }
    }
    match best {
        Some(e) => PairExtrema::Points(vec![e]),
        None => PairExtrema::Empty,
    }
}
