//! The analytic extrema ladder: closed forms for the carrier pairs the
//! corpus exercises (line×line, line×circle, circle×circle, circle×sphere,
//! line×plane, plane×plane), including the trimmed-window parallel
//! arbitration the reference applies to parallel lines and to concentric
//! circle arcs (docs/tech-selection.md §32; provenance recorded there).
//!
//! The arbitration is what pins the corpus verdicts: overlapping windows
//! of parallel or concentric carriers declare infinitely many solutions at
//! one distance, a point-touching overlap produces the single touching
//! solution, disjoint windows fall back to the nearest endpoint pair, and
//! a circle against its own axis line accepts or declines the parallel
//! verdict by the axis point's projection slack. The three-step antipodal
//! scan of the concentric case (the projection window walked by π) is kept
//! exactly — the corpus pins its floating-point-scale outcomes.

use std::f64::consts::PI;
use std::f64::consts::TAU;

use nalgebra::Point3;
use ocad_geom::{Circle3, Line3, Plane, Sphere};
use ocad_kernel::precision::{ANGULAR, INFINITE_BOUND, LINEAR, SNAP, SQUARE_LINEAR, eps_of};

use super::{Extremum, PairExtrema, angle_on, point_circle_windowed};

/// A parameter interval: `lo > hi` marks the void state.
#[derive(Debug, Clone, Copy)]
struct Interval {
    lo: f64,
    hi: f64,
}

impl Interval {
    fn new(lo: f64, hi: f64) -> Self {
        Interval { lo, hi }
    }

    /// The interval's width; negative on the void state.
    fn width(&self) -> f64 {
        self.hi - self.lo
    }

    fn is_void(&self) -> bool {
        self.lo > self.hi
    }

    fn shift(&mut self, by: f64) {
        self.lo += by;
        self.hi += by;
    }

    /// The common part with `other` (void when disjoint).
    fn common(self, other: Interval) -> Interval {
        Interval::new(self.lo.max(other.lo), self.hi.min(other.hi))
    }
}

/// Whether a window end is infinite at the reference's magnitude
/// (|end| ≥ 1e100 — the corpus trims lines with ±1e100 to mean unbounded).
fn end_infinite(x: f64) -> bool {
    x.abs() >= INFINITE_BOUND
}

/// The parameter of `p` on the line's own parametrization.
fn param_on(line: &Line3, p: Point3<f64>) -> f64 {
    (p - line.origin()).dot(&line.derivative())
}

/// The squared distance from `p` to the infinite line.
fn point_line_sq(p: Point3<f64>, line: &Line3) -> f64 {
    let foot = (p - line.origin()).dot(&line.derivative());
    let d = p - line.point(foot);
    d.norm_squared()
}

/// The nearest of the endpoint candidate pairs; `None` when every end is
/// infinite (the callers have handled the unbounded parallel case before).
fn endpoint_quadrature(
    eval_a: &impl Fn(f64) -> Point3<f64>,
    wa: (f64, f64),
    eval_b: &impl Fn(f64) -> Point3<f64>,
    wb: (f64, f64),
) -> Option<Extremum> {
    let mut best: Option<Extremum> = None;
    for ta in [wa.0, wa.1] {
        if !ta.is_finite() {
            continue;
        }
        for tb in [wb.0, wb.1] {
            if !tb.is_finite() {
                continue;
            }
            let e = Extremum::curves(ta, eval_a(ta), tb, eval_b(tb));
            if best.as_ref().is_none_or(|b| e.sq_dist < b.sq_dist) {
                best = Some(e);
            }
        }
    }
    best
}

// ---------------------------------------------------------------------------
// line × line
// ---------------------------------------------------------------------------

/// The line×line extrema with the parallel-window arbitration: an
/// unbounded member declares the parallel verdict directly; two bounded
/// windows arbitrate through the projected overlap (wide → parallel,
/// point-touch → the single touching pair, disjoint → the nearest of the
/// four endpoint pairs).
pub(crate) fn line_line(l1: &Line3, w1: (f64, f64), l2: &Line3, w2: (f64, f64)) -> PairExtrema {
    let d1 = l1.derivative();
    let d2 = l2.derivative();
    let cross = d1.cross(&d2);
    let base_sq = point_line_sq(l1.origin(), l2);
    if cross.norm() > ANGULAR {
        // Non-parallel: the single common-perpendicular pair.
        let cos_a = d1.dot(&d2);
        let w0 = l2.origin() - l1.origin();
        let (d1l, d2l) = (w0.dot(&d1), w0.dot(&d2));
        let sq_sin = 1.0 - cos_a * cos_a;
        let u1 = (d1l - cos_a * d2l) / sq_sin;
        let u2 = (cos_a * d1l - d2l) / sq_sin;
        let p1 = l1.point(u1);
        let p2 = l2.point(u2);
        return PairExtrema::Points(vec![Extremum::curves(u1, p1, u2, p2)]);
    }
    // Parallel: a fully unbounded member carries infinitely many solutions.
    let first_unbounded = w1.0.is_infinite() && w1.1.is_infinite();
    let second_unbounded = w2.0.is_infinite() && w2.1.is_infinite();
    if first_unbounded || second_unbounded {
        return PairExtrema::Parallel { sq_dist: base_sq };
    }
    // Both windows bounded (±1e100 ends count as unbounded): arbitrate on
    // the projection of the first window against the second's.
    let opposite = d1.dot(&d2) < 0.0;
    let mut range = Interval::new(f64::INFINITY, f64::NEG_INFINITY);
    for end in [w1.0, w1.1] {
        let value = if end_infinite(end) {
            // The unbounded end projects onto the matching infinite ray
            // (direction- and end-dependent).
            let towards_first = end == w1.0;
            let sign = if towards_first == opposite { 1.0 } else { -1.0 };
            sign * f64::INFINITY
        } else {
            param_on(l2, l1.point(end))
        };
        range.lo = range.lo.min(value);
        range.hi = range.hi.max(value);
    }
    let common = range.common(Interval::new(w2.0, w2.1));
    if common.width() > LINEAR {
        return PairExtrema::Parallel { sq_dist: base_sq };
    }
    if !common.is_void() {
        // The windows touch in one parameter: the pair through the touch
        // point.
        let u2 = 0.5 * (common.lo + common.hi);
        let p2 = l2.point(u2);
        let u1 = param_on(l1, p2);
        return PairExtrema::Points(vec![Extremum::curves(u1, l1.point(u1), u2, p2)]);
    }
    let eval_a = |ta: f64| l1.point(ta);
    let eval_b = |tb: f64| l2.point(tb);
    match endpoint_quadrature(&eval_a, w1, &eval_b, w2) {
        Some(e) => PairExtrema::Points(vec![e]),
        None => PairExtrema::Empty,
    }
}

// ---------------------------------------------------------------------------
// line × circle
// ---------------------------------------------------------------------------

/// The line×circle extrema: the coplanar pair solves in the circle's plane
/// (the two perpendicular extremal pairs first, then the crossing pairs at
/// zero distance), the spatial pair reduces to the trigonometric extremal
/// equation whose all-zero coefficients declare the parallel verdict at
/// the radius distance.
pub(crate) fn line_circle(l: &Line3, w: (f64, f64), c: &Circle3, cw: (f64, f64)) -> PairExtrema {
    let d = l.derivative();
    let n = c.normal();
    if d.dot(&n).abs() <= ANGULAR {
        line_circle_planar(l, c, cw)
    } else {
        line_circle_spatial(l, w, c, cw)
    }
}

/// The swapped-argument entry (circle first): the solutions re-map their
/// parameter sides.
pub(crate) fn line_circle_swapped(
    l: &Line3,
    w: (f64, f64),
    c: &Circle3,
    cw: (f64, f64),
) -> PairExtrema {
    match line_circle(l, w, c, cw) {
        PairExtrema::Points(points) => PairExtrema::Points(
            points
                .into_iter()
                .map(|e| Extremum::curves(e.param_b(), e.point_b, e.param_a(), e.point_a))
                .collect(),
        ),
        other => other,
    }
}

/// The coplanar arm: the extremal pairs share the line's perpendicular
/// foot parameter (toward and away circle points), and an in-plane line
/// adds its crossings. A line parallel to the plane but outside it keeps
/// the same extremal pairs with the plane offset baked into the distance.
fn line_circle_planar(l: &Line3, c: &Circle3, cw: (f64, f64)) -> PairExtrema {
    let mut out = Vec::new();
    let foot = (c.center() - l.origin()).dot(&l.derivative());
    let foot_point = l.point(foot);
    for (theta, q, _sq) in point_circle_windowed(foot_point, c, cw) {
        out.push(Extremum::curves(foot, foot_point, theta, q));
    }
    // Crossings: only for a line lying in the circle plane.
    let n = c.normal();
    let offset = (l.origin() - c.center()).dot(&n);
    if offset.abs() <= LINEAR {
        let o = l.origin() - c.center();
        let d = l.derivative();
        let dd = d.dot(&d);
        let b = 2.0 * o.dot(&d);
        let cc = o.norm_squared() - c.radius() * c.radius();
        let disc = b * b - 4.0 * dd * cc;
        if disc >= -LINEAR {
            if disc <= LINEAR {
                let s = -b / (2.0 * dd);
                let p = l.point(s);
                out.push(Extremum::curves(s, p, angle_on(c, p), p));
            } else {
                let root = disc.sqrt();
                for s in [(-b - root) / (2.0 * dd), (-b + root) / (2.0 * dd)] {
                    let p = l.point(s);
                    out.push(Extremum::curves(s, p, angle_on(c, p), p));
                }
            }
        }
    }
    if out.is_empty() {
        PairExtrema::Empty
    } else {
        PairExtrema::Points(out)
    }
}

/// The spatial arm: the extremal circle parameters are the roots of the
/// trigonometric form built from the line direction and the offset in the
/// circle's frame; the all-zero form declares the parallel verdict at the
/// radius distance.
/// The spatial arm: the extremal circle parameters are the roots of the
/// trigonometric form built from the line direction and the offset in the
/// circle's frame; the all-zero form starts the parallel verdict, which
/// the mixed-type post-check confirms or declines by whether the circle's
/// window start projects into the line's window (the corpus's slack
/// verdicts ride on exactly this check).
fn line_circle_spatial(l: &Line3, w: (f64, f64), c: &Circle3, cw: (f64, f64)) -> PairExtrema {
    let d = l.derivative();
    let dx = d.dot(&c.x_dir());
    let dy = d.dot(&c.y_dir());
    let rel = (l.origin() - c.center()).dot(&c.x_dir()) * c.x_dir()
        + (l.origin() - c.center()).dot(&c.y_dir()) * c.y_dir()
        + (l.origin() - c.center()).dot(&c.normal()) * c.normal();
    let frame_dir = nalgebra::Vector3::new(dx, dy, d.dot(&c.normal()));
    let v = frame_dir * rel.dot(&frame_dir) - rel;
    let r = c.radius();
    let mut coefficients = [
        -2.0 * r * dx * dy,
        0.5 * r * (dx * dx - dy * dy),
        v.y,
        -v.x,
        r * dx * dy,
    ];
    for coef in &mut coefficients {
        if coef.abs() < SNAP {
            *coef = 0.0;
        }
    }
    let [a1, a2, a3, a4, a5] = coefficients;
    let roots = ocad_math::trigonometric_function_roots::TrigonometricFunctionRoots::new(
        a1, a2, a3, a4, a5, 0.0, TAU,
    );
    if !roots.is_done() {
        return PairExtrema::Empty;
    }
    if roots.infinite_roots() {
        // The mixed-type post-check: the parallel verdict holds only when
        // the circle's window start projects into the line's window (the
        // reference's point-line projection slack).
        let start = c.point(cw.0);
        let proj = (start - l.origin()).dot(&l.derivative());
        if proj < w.0 - LINEAR || proj > w.1 + LINEAR {
            return PairExtrema::Empty;
        }
        return PairExtrema::Parallel { sq_dist: r * r };
    }
    let mut out = Vec::new();
    for theta in roots.roots() {
        let p2 = c.point(*theta);
        let u1 = (p2 - l.origin()).dot(&d);
        out.push(Extremum::curves(u1, l.point(u1), *theta, p2));
    }
    if out.is_empty() {
        PairExtrema::Empty
    } else {
        PairExtrema::Points(out)
    }
}

// ---------------------------------------------------------------------------
// circle × circle (same plane)
// ---------------------------------------------------------------------------

/// The same-plane circle×circle extrema: concentric carriers arbitrate
/// through the antipodal window scan, coplanar non-concentric carriers
/// take the four center-line extremal pairs plus their crossings, and
/// non-coplanar pairs fall to the generic search (`None`).
pub(crate) fn circle_circle(
    c1: &Circle3,
    w1: (f64, f64),
    c2: &Circle3,
    w2: (f64, f64),
) -> Option<PairExtrema> {
    let n1 = c1.normal();
    let n2 = c2.normal();
    let gap = c2.center() - c1.center();
    if n1.cross(&n2).norm() > ANGULAR {
        return None;
    }
    if gap.dot(&n1).abs() > LINEAR {
        return None;
    }
    if gap.norm_squared() < SQUARE_LINEAR {
        // Concentric: the parallel verdict at the radius difference starts
        // the arbitration.
        let dr = c1.radius() - c2.radius();
        return Some(concentric_scan(c1, w1, c2, w2, dr * dr));
    }
    Some(circle_circle_coplanar(c1, c2))
}

/// The coplanar non-concentric arm: the four center-line extremal pairs
/// always exist; crossing pairs join them at zero distance.
fn circle_circle_coplanar(c1: &Circle3, c2: &Circle3) -> PairExtrema {
    let mut out = Vec::new();
    let gap = c2.center() - c1.center();
    let d = gap.norm();
    let e = gap / d;
    let (r1, r2) = (c1.radius(), c2.radius());
    let n1 = c1.normal();
    let p11 = c1.center() - e * r1;
    let p12 = c1.center() + e * r1;
    let p21 = c2.center() - e * r2;
    let p22 = c2.center() + e * r2;
    for (pa, pb) in [(p11, p21), (p11, p22), (p12, p21), (p12, p22)] {
        out.push(Extremum::curves(angle_on(c1, pa), pa, angle_on(c2, pb), pb));
    }
    // Crossings: present unless the circles are separated or nested.
    let separated = d > r1 + r2 + LINEAR;
    let nested = d < (r1 - r2).abs() - LINEAR;
    if !separated && !nested {
        let a = 0.5 * (r1 * r1 - r2 * r2 + d * d) / d;
        let h = (r1 * r1 - a * a).max(0.0).sqrt();
        let base = c1.center() + e * a;
        let foot = n1.cross(&e);
        let hits = [base + foot * h, base - foot * h];
        let distinct = (hits[0] - hits[1]).norm_squared() > SQUARE_LINEAR;
        for hit in hits.iter().take(if distinct { 2 } else { 1 }) {
            out.push(Extremum::curves(
                angle_on(c1, *hit),
                *hit,
                angle_on(c2, *hit),
                *hit,
            ));
        }
    }
    PairExtrema::Points(out)
}

/// The concentric arbitration: the first arc's projection onto the
/// second's parameter axis (walked by π across three rounds to catch the
/// antipodal band) decides between the parallel verdict, the touching
/// solutions, and the endpoint quadrature. This is the corpus's
/// anti-symmetry carrier — ported verdict-for-verdict, float scale
/// included.
fn concentric_scan(
    c1: &Circle3,
    w1: (f64, f64),
    c2: &Circle3,
    w2: (f64, f64),
    parallel_sq: f64,
) -> PairExtrema {
    // Project the first arc's ends onto the second's parameter axis.
    let par1 = super::wrap_into(angle_on(c2, c1.point(w1.0)), w2.0, w2.0 + TAU);
    let tg1 = c1.derivative(w1.0);
    let tg2 = c2.derivative(par1);
    let opposite = tg1.dot(&tg2) < 0.0;
    let mut par2 = super::wrap_into(angle_on(c2, c1.point(w1.1)), w2.0, w2.0 + TAU);
    let w2_width = w2.1 - w2.0;
    if opposite {
        if w2_width > ANGULAR && (par1 - par2) < ANGULAR {
            par2 -= TAU;
        }
    } else if w2_width > ANGULAR && (par2 - par1) < ANGULAR {
        par2 += TAU;
    }
    let mut range = Interval::new((par1 - TAU).min(par2 - TAU), (par1 - TAU).max(par2 - TAU));
    let window2 = Interval::new(w2.0, w2.1);
    let eps_radii = eps_of(c1.radius()).max(eps_of(c2.radius()));

    let mut solutions: Vec<Extremum> = Vec::new();
    let mut min_sq = f64::INFINITY;
    let mut is_parallel = false;
    for _ in 0..3 {
        let common = range.common(window2);
        if common.width() > LINEAR {
            // A wide common band: the projected-back minimum distance at
            // the band midpoint claims the parallel verdict when it beats
            // the running minimum, stopping once it agrees with the
            // radius difference to the rounding scale.
            let par = 0.5 * (common.lo + common.hi);
            let p2 = c2.point(par);
            if let Some(best) = point_circle_windowed(p2, c1, w1).first() {
                if best.2 <= min_sq + (1.0 + best.2) * eps_radii {
                    solutions.clear();
                    solutions.push(Extremum::curves(best.0, best.1, par, p2));
                    is_parallel = true;
                    let delta = best.2 - parallel_sq;
                    let m = best.2.max(parallel_sq);
                    if delta * delta < 4.0 * m * SQUARE_LINEAR {
                        break;
                    }
                }
            }
        } else if !common.is_void() {
            // A point touch: every projected-back extremum of the touch
            // point is a solution.
            let par = 0.5 * (common.lo + common.hi);
            let p2 = c2.point(par);
            let exts = point_circle_windowed(p2, c1, w1);
            let is_found = !is_parallel || exts.iter().any(|e| e.2 < min_sq);
            if is_found {
                solutions.clear();
                is_parallel = false;
                for (theta, q, sq) in exts {
                    solutions.push(Extremum::curves(theta, q, par, p2));
                    min_sq = min_sq.min(sq);
                }
            }
        } else {
            // Disjoint: the endpoint quadrature, refreshed while it keeps
            // improving within the rounding scale.
            let eval_a = |ta: f64| c1.point(ta);
            let eval_b = |tb: f64| c2.point(tb);
            if let Some(e) = endpoint_quadrature(&eval_a, w1, &eval_b, w2) {
                if e.sq_dist <= min_sq + (1.0 + e.sq_dist) * eps_radii {
                    solutions.clear();
                    solutions.push(e);
                    is_parallel = false;
                    min_sq = min_sq.min(e.sq_dist);
                }
            }
        }
        range.shift(PI);
    }
    if is_parallel {
        PairExtrema::Parallel {
            sq_dist: solutions.first().map(|e| e.sq_dist).unwrap_or(parallel_sq),
        }
    } else if solutions.is_empty() {
        PairExtrema::Empty
    } else {
        PairExtrema::Points(solutions)
    }
}

// ---------------------------------------------------------------------------
// circle × sphere
// ---------------------------------------------------------------------------

/// The circle×sphere ladder: a sphere center on the circle's axis declares
/// the parallel verdict at |√(d² + r²) − R|; otherwise the circle plane's
/// section circle (or its degenerate point) drives a same-plane
/// circle-circle solve, and the solutions close to the minimum carry the
/// sphere-surface feet.
pub(crate) fn circle_sphere(c: &Circle3, w: (f64, f64), s: &Sphere) -> PairExtrema {
    let center = s.center();
    let axis_dir = c.normal();
    let rel = center - c.center();
    // The axis-line distance in the reference's subtractive form: the miss
    // vector computed directly, never as the difference of two ~equal
    // squares — the product form `|rel|² − along²` cancels catastrophically
    // and its rounding noise scales with |rel|², flipping the verdict at
    // the threshold for centers a few radii out.
    let along = rel.dot(&axis_dir);
    let axis_d2 = (rel - axis_dir * along).norm_squared();
    if axis_d2 < SQUARE_LINEAR {
        // Parallel: the sphere center on the circle's axis line.
        let d = rel.norm();
        let dist = (d * d + c.radius() * c.radius()).sqrt() - s.radius();
        return PairExtrema::Parallel {
            sq_dist: dist * dist,
        };
    }
    // The circle plane's section of the sphere.
    let h = along;
    let r_int2 = s.radius() * s.radius() - h * h;
    if r_int2 <= SQUARE_LINEAR {
        // Empty section or a tangent point: the single minimum through the
        // sphere center's angular foot.
        return sphere_single_foot(c, center, s);
    }
    // The section circle lives in the input circle's plane; reuse the
    // coplanar solve with a full window.
    let center_int = center - axis_dir * h;
    let Ok(section) = Circle3::try_new(
        center_int,
        c.x_dir(),
        axis_dir.cross(&c.x_dir()),
        r_int2.sqrt(),
    ) else {
        return PairExtrema::Empty;
    };
    match circle_circle(c, w, &section, (0.0, TAU)) {
        // The input circle concentric with the section circle: every
        // same-angle pair sits at the radius difference (the coplanar
        // parallel verdict carries the pair).
        Some(parallel @ PairExtrema::Parallel { .. }) => parallel,
        Some(PairExtrema::Points(points)) => {
            // Keep only the solutions close to the minimum (the reference's
            // rounding-scale filter), and re-foot each onto the sphere
            // surface.
            let min_sq = points
                .iter()
                .map(|e| e.sq_dist)
                .fold(f64::INFINITY, f64::min);
            let kept: Vec<Extremum> = points
                .into_iter()
                .filter(|e| e.sq_dist - min_sq < SQUARE_LINEAR)
                .map(|e| sphere_foot(e, center, s))
                .collect();
            if kept.is_empty() {
                PairExtrema::Empty
            } else {
                PairExtrema::Points(kept)
            }
        }
        _ => PairExtrema::Empty,
    }
}

/// The single minimum of a circle against a sphere the circle's plane
/// misses (or grazes): the sphere center's angular foot, with the
/// sphere-surface foot at the same radial direction.
fn sphere_single_foot(c: &Circle3, center: Point3<f64>, s: &Sphere) -> PairExtrema {
    let theta = angle_on(c, center);
    let p1 = c.point(theta);
    PairExtrema::Points(vec![sphere_foot(
        Extremum::curves(theta, p1, 0.0, p1),
        center,
        s,
    )])
}

/// Re-foots one circle-side solution onto the sphere surface along the
/// radial direction (the sphere parameters come from the circle point).
fn sphere_foot(e: Extremum, center: Point3<f64>, s: &Sphere) -> Extremum {
    let dir = e.point_a - center;
    let p2 = if dir.norm_squared() > SQUARE_LINEAR {
        center + dir.normalize() * s.radius()
    } else {
        e.point_a
    };
    let uv = super::SurfaceCarrier::Sphere(s)
        .parameters_of(e.point_a)
        .unwrap_or((0.0, 0.0));
    Extremum::curve_surface(e.param_a(), e.point_a, uv, p2)
}

// ---------------------------------------------------------------------------
// line × plane, plane × plane
// ---------------------------------------------------------------------------

/// The line×plane extrema: a parallel direction declares the parallel
/// verdict at the plane distance, a transversal one has the single
/// piercing solution.
pub(crate) fn line_plane(l: &Line3, w: (f64, f64), pl: &Plane) -> PairExtrema {
    let d = l.derivative();
    let n = pl.normal();
    let dn = d.dot(&n);
    if dn.abs() <= ANGULAR {
        let dist = (l.origin() - pl.origin()).dot(&n);
        return PairExtrema::Parallel {
            sq_dist: dist * dist,
        };
    }
    let t0 = (pl.origin() - l.origin()).dot(&n) / dn;
    if t0 < w.0 - LINEAR || t0 > w.1 + LINEAR {
        return PairExtrema::Empty;
    }
    let p = l.point(t0);
    let rel = p - pl.origin();
    PairExtrema::Points(vec![Extremum::curve_surface(
        t0,
        p,
        (rel.dot(&pl.u_dir()), rel.dot(&pl.v_dir())),
        p,
    )])
}

/// The plane×plane extrema: parallel normals declare the parallel verdict
/// at the offset distance; transversal planes fall to the generic search
/// (`None`).
pub(crate) fn plane_plane(p1: &Plane, p2: &Plane) -> Option<PairExtrema> {
    let n1 = p1.normal();
    let n2 = p2.normal();
    if n1.cross(&n2).norm() <= ANGULAR {
        let dist = (p2.origin() - p1.origin()).dot(&n1);
        return Some(PairExtrema::Parallel {
            sq_dist: dist * dist,
        });
    }
    None
}

// ---------------------------------------------------------------------------
// sphere × sphere
// ---------------------------------------------------------------------------

/// The sphere×sphere extrema in closed form: the four center-line
/// extremal pairs always exist, and a crossing pair adds its two
/// zero-distance radical feet. The reference's own ladder declines this
/// pair to its generic grid tier; the closed form is exact
/// (docs/tech-selection.md §32, deliberate divergence).
pub(crate) fn sphere_sphere(s1: &Sphere, s2: &Sphere) -> PairExtrema {
    let params = |s: &Sphere, p: Point3<f64>| -> (f64, f64) {
        super::SurfaceCarrier::Sphere(s)
            .parameters_of(p)
            .unwrap_or((0.0, 0.0))
    };
    let gap = s2.center() - s1.center();
    let d = gap.norm();
    let e = gap / d;
    let (r1, r2) = (s1.radius(), s2.radius());
    let p11 = s1.center() - e * r1;
    let p12 = s1.center() + e * r1;
    let p21 = s2.center() - e * r2;
    let p22 = s2.center() + e * r2;
    let mut out = Vec::new();
    for (pa, pb) in [(p12, p21), (p12, p22), (p11, p21), (p11, p22)] {
        out.push(Extremum::surfaces(params(s1, pa), pa, params(s2, pb), pb));
    }
    // Radical feet when the spheres cross.
    let separated = d > r1 + r2 + LINEAR;
    let nested = d < (r1 - r2).abs() - LINEAR;
    if !separated && !nested {
        let a = 0.5 * (r1 * r1 - r2 * r2 + d * d) / d;
        let h = (r1 * r1 - a * a).max(0.0).sqrt();
        let base = s1.center() + e * a;
        let foot = e.cross(&s1.z_dir()).normalize();
        let hits = [base + foot * h, base - foot * h];
        let distinct = (hits[0] - hits[1]).norm_squared() > LINEAR * LINEAR;
        for hit in hits.iter().take(if distinct { 2 } else { 1 }) {
            out.push(Extremum::surfaces(
                params(s1, *hit),
                *hit,
                params(s2, *hit),
                *hit,
            ));
        }
    }
    PairExtrema::Points(out)
}
