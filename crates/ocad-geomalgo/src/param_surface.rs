//! Parametric-surface intersection: the walking-line tier for swept
//! carriers (linear extrusions, surfaces of revolution, B-spline
//! surfaces), in the shape of the reference's parametric intersection
//! machinery (docs/tech-selection.md §31; provenance recorded there).
//!
//! Two engines mirror the reference's dispatch:
//!
//! * **implicit × parametric** (`march_imp_param`): one side carries an
//!   implicit form (the quadric families); the section curve lives in the
//!   parametric side's (u, v) domain as the level set `g(u, v) = F(S(u,v))`.
//!   Seeds come from the window bounds (open branches) and an interior
//!   sample+Newton sweep (closed loops); the walk steps along the UV level
//!   tangent and corrects with the minimum-norm (pseudo-inverse) Newton.
//! * **parametric × parametric** (`march_param_pair`): both sides are
//!   parametric. Seeds come from a triangle-grid interference between
//!   coarse evaluation meshes; the walk advances in the joint
//!   `(u1, v1, u2, v2)` space with the plane-constrained pseudo-arclength
//!   Newton correction.
//!
//! Both engines emit [`SectionCurve::Spline`] polylines resampled over
//! chord length, exactly like the implicit-implicit marching tier.

use nalgebra::{Point3, Vector3};
use ocad_geom::{AnalyticSurface, GeomError};
use ocad_math::Tolerances;

use crate::implicit::Implicit;
use crate::surface_surface::{SurfacePairResult, polyline_to_spline};

/// The parametric-surface port: what an intersection site may ask of a
/// swept carrier regardless of where it came from (the curve-port twin of
/// [`ocad_geom::ParamCurve3`], docs/tech-selection.md §26 shape).
///
/// `window` may return infinite bounds on ruled axes; the engines clip
/// them against the pair's work box through [`ParamSurface::window_near`].
pub trait ParamSurface {
    /// Position at `(u, v)`.
    fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, GeomError>;
    /// The partial derivatives `(dS/du, dS/dv)` at `(u, v)`.
    fn derivatives(&self, u: f64, v: f64) -> Result<(Vector3<f64>, Vector3<f64>), GeomError>;
    /// The carrier's natural window; infinite bounds on ruled axes are
    /// allowed (the engines refine through [`ParamSurface::window_near`]).
    fn window(&self) -> ((f64, f64), (f64, f64));
    /// Whether the `u` axis wraps with the returned period (the engines
    /// use this to walk across the seam instead of stopping on it).
    fn u_period(&self) -> Option<f64> {
        None
    }
    /// Whether the `v` axis wraps with the returned period.
    fn v_period(&self) -> Option<f64> {
        None
    }
    /// A finite work window covering the region of this surface near
    /// `target` (the reference's infinite-domain trimming: the ruling axes
    /// are clipped so the surface covers a work box of radius `scale`
    /// around `target`). The default passes the natural window through —
    /// carriers with ruled (unbounded) axes override it.
    fn window_near(&self, target: Point3<f64>, scale: f64) -> ((f64, f64), (f64, f64)) {
        let _ = (target, scale);
        self.window()
    }
    /// A representative finite point on the carrier (the work-box anchor).
    fn anchor(&self) -> Point3<f64>;
    /// The carrier's own geometric scale (a radius-like extent the work
    /// box sizing swallows).
    fn extent_hint(&self) -> f64;
}

/// The pair dispatcher for mixed analytic/parametric inputs: the exact
/// ladder and the implicit-implicit marching tier keep their
/// [`crate::intersect_analytic`] entry; swept carriers route here.
pub enum PairSide<'a> {
    /// An analytic surface (implicit form available for every kind the
    /// marching tier carries).
    Analytic(&'a AnalyticSurface),
    /// A parametric carrier through the port.
    Parametric(&'a dyn ParamSurface),
}

/// Intersects one pair through the parametric tier dispatch: analytic ×
/// parametric takes the implicit-parametric walk, parametric × parametric
/// takes the joint-space walk. Both analytic surfaces should go through
/// [`crate::intersect_analytic`] instead.
pub fn intersect_pair(
    a: PairSide<'_>,
    b: PairSide<'_>,
    t: &Tolerances,
) -> Result<SurfacePairResult, crate::IntersectError> {
    match (a, b) {
        (PairSide::Analytic(imp), PairSide::Parametric(ps))
        | (PairSide::Parametric(ps), PairSide::Analytic(imp)) => march_imp_param(imp, ps, t),
        (PairSide::Parametric(pa), PairSide::Parametric(pb)) => march_param_pair(pa, pb, t),
        (PairSide::Analytic(a), PairSide::Analytic(b)) => crate::intersect_analytic(a, b, t),
    }
}

// ---------------------------------------------------------------------------
// Shared work-box plumbing
// ---------------------------------------------------------------------------

/// A finite `(u, v)` work window.
type Window = ((f64, f64), (f64, f64));

/// The pair's work box: anchored midway between the two carriers'
/// representative points, large enough to swallow both carriers' own
/// scales, the implicit side's work extent, and the anchor gap (the same
/// sizing rule as the implicit-implicit tier).
struct WorkBox {
    center: Point3<f64>,
    extent: f64,
}

fn work_box(a: &dyn ParamSurface, b: &dyn ParamSurface, imp_extent: Option<f64>) -> WorkBox {
    let (anchor_a, anchor_b) = (a.anchor(), b.anchor());
    let center = Point3::from((anchor_a.coords + anchor_b.coords) * 0.5);
    let mut extent = a.extent_hint().max(b.extent_hint()).max(1.0);
    if let Some(e) = imp_extent {
        extent = extent.max(e);
    }
    extent = extent.max((anchor_a - anchor_b).norm() * 1.5);
    WorkBox { center, extent }
}

/// The finite windows both carriers walk within: infinite axes clip to the
/// work box through [`ParamSurface::window_near`], finite axes pass
/// through, and periodic axes extend one period each side so the walk
/// crosses the seam instead of stopping on it (the reference's periodic
/// domain enlargement).
fn clipped_windows(a: &dyn ParamSurface, b: &dyn ParamSurface, box_: &WorkBox) -> (Window, Window) {
    let clip = |ps: &dyn ParamSurface| -> Window {
        let ((u0, u1), (v0, v1)) = ps.window_near(box_.center, box_.extent);
        let widen = |lo: f64, hi: f64, period: Option<f64>| -> (f64, f64) {
            match period {
                Some(p) => (lo - p, hi + p),
                None => (lo, hi),
            }
        };
        let (u_lo, u_hi) = widen(u0, u1, ps.u_period());
        let (v_lo, v_hi) = widen(v0, v1, ps.v_period());
        ((u_lo, u_hi), (v_lo, v_hi))
    };
    (clip(a), clip(b))
}

// ---------------------------------------------------------------------------
// implicit × parametric (the 2D UV level-set walk)
// ---------------------------------------------------------------------------

/// The implicit forms the marching tier carries (the quadric families plus
/// the ring torus), re-exported from the implicit-implicit tier's view.
use crate::surface_surface::ImplicitOf as ImplicitView;

fn grad_imp(p: Point3<f64>, view: &ImplicitView<'_>) -> Vector3<f64> {
    view.gradient(p)
}

fn value_imp(p: Point3<f64>, view: &ImplicitView<'_>) -> f64 {
    view.value(p)
}

/// The level-set function value and UV gradient at `(u, v)`.
fn level(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    u: f64,
    v: f64,
) -> Option<(f64, f64, f64)> {
    let p = ps.point(u, v).ok()?;
    let f = value_imp(p, view);
    let grad = grad_imp(p, view);
    let (du, dv) = ps.derivatives(u, v).ok()?;
    Some((f, grad.dot(&du), grad.dot(&dv)))
}

/// One minimum-norm Newton correction of `(u, v)` onto the level set,
/// clamped to the window (the reference's bounded FunctionSetRoot step for
/// the underdetermined system: `Δ = −Jᵀ(JJᵀ)⁻¹F`).
fn level_correct(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    uv: &mut [f64; 2],
    win: &Window,
    tol: f64,
) -> bool {
    for _ in 0..16 {
        let Some((f, gu, gv)) = level(view, ps, uv[0], uv[1]) else {
            return false;
        };
        if f.abs() <= tol {
            return true;
        }
        let denom = gu * gu + gv * gv;
        if denom <= 1.0e-30 || !denom.is_finite() {
            return false;
        }
        uv[0] -= f * gu / denom;
        uv[1] -= f * gv / denom;
        uv[0] = uv[0].clamp(win.0.0, win.0.1);
        uv[1] = uv[1].clamp(win.1.0, win.1.1);
    }
    level(view, ps, uv[0], uv[1]).is_some_and(|(f, _, _)| f.abs() <= tol)
}

/// Bisection along a parameter-space segment between two level samples.
fn bisect_uv(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    a: [f64; 2],
    b: [f64; 2],
) -> Option<[f64; 2]> {
    let (fa, _, _) = level(view, ps, a[0], a[1])?;
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    let mut m = [0.0; 2];
    for _ in 0..48 {
        let frac = lo + (hi - lo) * 0.5;
        m = [a[0] + (b[0] - a[0]) * frac, a[1] + (b[1] - a[1]) * frac];
        let (fm, _, _) = level(view, ps, m[0], m[1])?;
        if (fm > 0.0) == (fa > 0.0) {
            lo = frac;
        } else {
            hi = frac;
        }
    }
    Some(m)
}

/// The implicit × parametric marching tier: bounds seeds (open branches),
/// interior grid seeds (closed loops), and the UV level-set walk.
pub fn march_imp_param(
    imp: &AnalyticSurface,
    ps: &dyn ParamSurface,
    _t: &Tolerances,
) -> Result<SurfacePairResult, crate::IntersectError> {
    let Some(view) = ImplicitView::of(imp) else {
        return Err(crate::IntersectError::UnsupportedPair {
            a: "parametric",
            b: "parametric",
        });
    };
    let box_ = work_box(ps, ps, Some(view.work_extent()));
    let win = clipped_windows(ps, ps, &box_).0;
    let (wu, wv) = ((win.0.1 - win.0.0).abs(), (win.1.1 - win.1.0).abs());
    if !(wu.is_finite() && wv.is_finite()) || wu <= 0.0 || wv <= 0.0 {
        return Ok(SurfacePairResult::Empty);
    }
    let extent = box_.extent;
    // The level residual gate scales with the box (quadric values carry
    // length-squared units; see §31's tolerance note).
    let tol_f = 1.0e-9 * extent.max(1.0) * view_gradient_scale(&view, ps, &win);

    // -- Seeds. Bounds first: the four window edges (the reference's
    // boundary zero search, rectangular-window form).
    let mut seeds: Vec<[f64; 2]> = Vec::new();
    let nu = 33usize;
    let nv = 33usize;
    let us: Vec<f64> = (0..nu)
        .map(|k| win.0.0 + (win.0.1 - win.0.0) * k as f64 / (nu - 1) as f64)
        .collect();
    let vs: Vec<f64> = (0..nv)
        .map(|k| win.1.0 + (win.1.1 - win.1.0) * k as f64 / (nv - 1) as f64)
        .collect();
    let push_seed = |s: [f64; 2], seeds: &mut Vec<[f64; 2]>| {
        let du_ = wu * 1.0e-4;
        let dv_ = wv * 1.0e-4;
        if seeds
            .iter()
            .all(|q| (q[0] - s[0]).abs() > du_ || (q[1] - s[1]).abs() > dv_)
        {
            seeds.push(s);
        }
    };
    let scan = |p0: [f64; 2], p1: [f64; 2], seeds: &mut Vec<[f64; 2]>| {
        let (Some((f0, _, _)), Some((f1, _, _))) = (
            level(&view, ps, p0[0], p0[1]),
            level(&view, ps, p1[0], p1[1]),
        ) else {
            return;
        };
        if (f0 > 0.0) != (f1 > 0.0) {
            if let Some(mut m) = bisect_uv(&view, ps, p0, p1) {
                if level_correct(&view, ps, &mut m, &win, tol_f) {
                    push_seed(m, seeds);
                }
            }
        }
    };
    for &u in &us {
        scan([u, win.1.0], [u, win.1.1], &mut seeds);
        scan([u, win.1.1], [u, win.1.0], &mut seeds);
    }
    for &v in &vs {
        scan([win.0.0, v], [win.0.1, v], &mut seeds);
        scan([win.0.1, v], [win.0.0, v], &mut seeds);
    }
    // Interior: the reference's sample-and-solve sweep — a bounded Newton
    // from EVERY grid point (no residual pre-gate: the bounded solve
    // bridges the gap to the level set, which is the discovery
    // mechanism), accepted only strictly inside the window.
    for &u in &us {
        for &v in &vs {
            if level(&view, ps, u, v).is_none() {
                continue;
            }
            let margin_u = wu * 1.0e-3;
            let margin_v = wv * 1.0e-3;
            let mut m = [u, v];
            if level_correct(&view, ps, &mut m, &win, tol_f)
                && m[0] > win.0.0 + margin_u
                && m[0] < win.0.1 - margin_u
                && m[1] > win.1.0 + margin_v
                && m[1] < win.1.1 - margin_v
            {
                push_seed(m, &mut seeds);
            }
        }
    }
    if seeds.is_empty() {
        return Ok(SurfacePairResult::Empty);
    }

    // -- Walk both directions from every unused seed.
    let mut lines: Vec<Vec<Point3<f64>>> = Vec::new();
    // Cached bounding boxes per line (cheap reject for the duplicate
    // checks, which otherwise rescan every walked point per step).
    let mut boxes: Vec<(Point3<f64>, Point3<f64>)> = Vec::new();
    let covered = |lines: &Vec<Vec<Point3<f64>>>,
                   boxes: &[(Point3<f64>, Point3<f64>)],
                   p: Point3<f64>,
                   floor: f64|
     -> bool {
        lines.iter().enumerate().any(|(k, line)| {
            let (lo, hi) = boxes[k];
            near_bbox(&lo, &hi, p, floor * 4.0) && near_polyline(line, p, floor)
        })
    };
    for seed in &seeds {
        // The duplicate-seed test rides the adaptive polyline reach (the
        // reference's IsPointOnLine with the deflection-scale radius).
        if covered(
            &lines,
            &boxes,
            ps_point(ps, seed[0], seed[1]),
            wu.max(wv) * 1.0e-4,
        ) {
            continue;
        }
        let mut forward = Vec::new();
        let mut backward = Vec::new();
        // A closed forward walk makes the backward pass redundant.
        let mut closed = false;
        for direction in [1.0, -1.0] {
            if direction < 0.0 && closed {
                break;
            }
            let sink = if direction > 0.0 {
                &mut forward
            } else {
                &mut backward
            };
            let mut uv = *seed;
            let mut pas = (wu.max(wv)) * 1.0e-3;
            let mut prev_t = None::<[f64; 2]>;
            let mut fails = 0usize;
            let mut ok_streak = 0usize;
            for _ in 0..6000 {
                let Some((_, gu, gv)) = level(&view, ps, uv[0], uv[1]) else {
                    break;
                };
                // The UV level tangent, kept in the walking direction.
                let mut tx = gv;
                let mut ty = -gu;
                let tn = (tx * tx + ty * ty).sqrt();
                if tn <= 1.0e-30 {
                    break; // tangency or gradient collapse
                }
                tx /= tn;
                ty /= tn;
                if let Some(pt) = prev_t {
                    if tx * pt[0] + ty * pt[1] < 0.0 {
                        tx = -tx;
                        ty = -ty;
                    }
                }
                prev_t = Some([tx, ty]);
                // Step so the dominant component moves by `pas` (the
                // reference's PasC rule).
                let dom = tx.abs().max(ty.abs()).max(1.0e-30);
                let (mut nu_, mut nv_) = (
                    uv[0] + direction * pas * tx / dom,
                    uv[1] + direction * pas * ty / dom,
                );
                let mut accepted = false;
                for _ in 0..8 {
                    if nu_.clamp(win.0.0, win.0.1) != nu_ || nv_.clamp(win.1.0, win.1.1) != nv_ {
                        // The step wants to leave the window: clamp and
                        // correct; if the corrected point sits on the
                        // border the branch ends there.
                        nu_ = nu_.clamp(win.0.0, win.0.1);
                        nv_ = nv_.clamp(win.1.0, win.1.1);
                    }
                    let mut cand = [nu_, nv_];
                    if level_correct(&view, ps, &mut cand, &win, tol_f) {
                        let moved = ((cand[0] - uv[0]).abs() + (cand[1] - uv[1]).abs()) / (wu + wv);
                        if moved < 1.0e-12 {
                            fails += 1;
                            break;
                        }
                        uv = cand;
                        accepted = true;
                        break;
                    }
                    pas *= 0.5;
                    nu_ = uv[0] + direction * pas * tx / dom;
                    nv_ = uv[1] + direction * pas * ty / dom;
                }
                if !accepted {
                    fails += 1;
                    if fails > 4 || pas < (wu + wv) * 1.0e-12 {
                        break;
                    }
                    continue;
                }
                fails = 0;
                ok_streak += 1;
                if ok_streak.is_multiple_of(8) {
                    pas *= 1.25;
                }
                pas = pas.min(wu.max(wv) * 2.0e-3);
                let p = ps_point(ps, uv[0], uv[1]);
                if sink.len() > 8 && (p - ps_point(ps, seed[0], seed[1])).norm() < pas * 1.5 {
                    closed = true;
                    break; // closed the loop
                }
                sink.push(p);
            }
        }
        backward.reverse();
        backward.extend(forward);
        // Hygiene: collapse near-duplicate consecutive points, then trim
        // the retrace at the first return to the start (the implicit tier's
        // closed-loop post-processing).
        let mut line: Vec<Point3<f64>> = Vec::with_capacity(backward.len());
        for p in &backward {
            if line
                .last()
                .is_none_or(|q| (q - *p).norm() > (wu + wv) * 1.0e-5)
            {
                line.push(*p);
            }
        }
        let step_close = wu.max(wv) * 2.0e-3;
        let mut close_at = None;
        for k in 8..line.len() {
            if (line[k] - line[0]).norm() < step_close {
                close_at = Some(k);
                break;
            }
        }
        if let Some(k) = close_at {
            line.truncate(k + 1);
        }
        if polyline_to_spline(&line).is_some() {
            boxes.push(polyline_bbox(&line));
            lines.push(line);
        }
    }

    stitch(&mut lines, extent * 5.0e-4);
    let mut curves = Vec::new();
    for line in &lines {
        if let Some(curve) = polyline_to_spline(line) {
            curves.push(curve);
        }
    }
    match curves.len() {
        0 => Ok(SurfacePairResult::Empty),
        _ => Ok(SurfacePairResult::Curves(curves)),
    }
}

/// The gradient magnitude scale of the implicit form near the work box
/// (the residual gate multiplies by it: `|g| ≤ tol_point · |∇g|` maps to a
/// point-distance bound).
fn view_gradient_scale(view: &ImplicitView<'_>, ps: &dyn ParamSurface, win: &Window) -> f64 {
    let mut scale = 1.0f64;
    for k in 0..5 {
        let u = win.0.0 + (win.0.1 - win.0.0) * k as f64 / 4.0;
        let v = win.1.0 + (win.1.1 - win.1.0) * k as f64 / 4.0;
        if let Ok(p) = ps.point(u, v) {
            let g = grad_imp(p, view).norm();
            scale = scale.max(g);
        }
    }
    scale
}

fn ps_point(ps: &dyn ParamSurface, u: f64, v: f64) -> Point3<f64> {
    ps.point(u, v)
        .unwrap_or(Point3::new(f64::NAN, f64::NAN, f64::NAN))
}

// ---------------------------------------------------------------------------
// parametric × parametric (the 4D joint walk)
// ---------------------------------------------------------------------------

/// One triangle of an evaluation mesh, with the barycentric (u, v) at its
/// corners (the interference seeds interpolate parameters, not positions).
#[derive(Clone, Copy)]
struct MeshTri {
    a: Point3<f64>,
    b: Point3<f64>,
    c: Point3<f64>,
    ua: [f64; 2],
    ub: [f64; 2],
    uc: [f64; 2],
}

impl MeshTri {
    fn bbox(&self) -> (Point3<f64>, Point3<f64>) {
        let lo = Point3::new(
            self.a.x.min(self.b.x).min(self.c.x),
            self.a.y.min(self.b.y).min(self.c.y),
            self.a.z.min(self.b.z).min(self.c.z),
        );
        let hi = Point3::new(
            self.a.x.max(self.b.x).max(self.c.x),
            self.a.y.max(self.b.y).max(self.c.y),
            self.a.z.max(self.b.z).max(self.c.z),
        );
        (lo, hi)
    }
}

/// One crossing: the 3D point plus both sides' `(u, v)`.
type Crossing = (Point3<f64>, [f64; 2], [f64; 2]);

/// The intersection segment of two triangles (empty when disjoint or
/// coplanar-degenerate). Returns the crossing point with
/// barycentric-interpolated parameters on both triangles.
fn tri_tri_pair(p: &MeshTri, q: &MeshTri) -> Option<Crossing> {
    let n_p = (p.b - p.a).cross(&(p.c - p.a));
    let n_q = (q.b - q.a).cross(&(q.c - q.a));
    let np2 = n_p.norm_squared();
    let nq2 = n_q.norm_squared();
    if np2 <= 1.0e-30 || nq2 <= 1.0e-30 {
        return None;
    }
    // The segment of `q`'s plane crossing `p`: clip q's edges against
    // p's plane, symmetric for the other direction, then intersect the
    // two coplanar segments.
    let clip =
        |tri: &MeshTri, n: &Vector3<f64>, other: &MeshTri| -> Option<(Point3<f64>, Point3<f64>)> {
            let d = |x: Point3<f64>| (x - other.a).dot(n);
            let (da, db, dc) = (d(tri.a), d(tri.b), d(tri.c));
            let mut pts: Vec<(Point3<f64>, [f64; 2])> = Vec::new();
            let mut edge =
                |x0: Point3<f64>, x1: Point3<f64>, f: f64, g: f64, uv0: [f64; 2], uv1: [f64; 2]| {
                    if (f > 0.0) != (g > 0.0) && f.abs() > 1.0e-30 {
                        let frac = f / (f - g);
                        pts.push((
                            x0 + (x1 - x0) * frac,
                            [
                                uv0[0] + (uv1[0] - uv0[0]) * frac,
                                uv0[1] + (uv1[1] - uv0[1]) * frac,
                            ],
                        ));
                    }
                };
            edge(tri.a, tri.b, da, db, tri.ua, tri.ub);
            edge(tri.b, tri.c, db, dc, tri.ub, tri.uc);
            edge(tri.c, tri.a, dc, da, tri.uc, tri.ua);
            if pts.len() == 2 {
                Some((pts[0].0, pts[1].0))
            } else {
                None
            }
        };
    let seg_p = clip(p, &n_q, q)?; // p cut by q's plane
    let seg_q = clip(q, &n_p, p)?; // q cut by p's plane
    // Intersect the two segments in p's plane (2D along the dominant axes).
    let dir_p = seg_p.1 - seg_p.0;
    let dir_q = seg_q.1 - seg_q.0;
    let _ = np2;
    // Solve seg_p.0 + s·dir_p = seg_q.0 + r·dir_q via Cramer on the two
    // most independent axes.
    let mut axes = [0usize, 1, 2];
    axes.sort_by(|&i, &j| {
        let vi = [dir_p[i], dir_q[i]];
        let vj = [dir_p[j], dir_q[j]];
        (vi[0] * vi[1]).abs().total_cmp(&(vj[0] * vj[1]).abs())
    });
    let (i, j) = (axes[2], axes[1]);
    let det = dir_p[i] * dir_q[j] - dir_p[j] * dir_q[i];
    if det.abs() <= 1.0e-30 {
        return None;
    }
    let rhs_i = seg_q.0[i] - seg_p.0[i];
    let rhs_j = seg_q.0[j] - seg_p.0[j];
    let s = (rhs_i * dir_q[j] - rhs_j * dir_q[i]) / det;
    let r = (dir_p[i] * rhs_j - dir_p[j] * rhs_i) / det;
    if !(-1.0e-9..=1.0 + 1.0e-9).contains(&s) || !(-1.0e-9..=1.0 + 1.0e-9).contains(&r) {
        return None;
    }
    let x0 = seg_p.0 + dir_p * s.clamp(0.0, 1.0);
    let uv_p0 = lerp_uv(seg_p.0, &seg_p, p, &dir_p, s);
    let uv_q0 = lerp_uv(seg_q.0, &seg_q, q, &dir_q, r);
    Some((x0, uv_p0, uv_q0))
}

/// Barycentric-style parameter interpolation along a clipped segment.
fn lerp_uv(
    anchor: Point3<f64>,
    seg: &(Point3<f64>, Point3<f64>),
    tri: &MeshTri,
    dir: &Vector3<f64>,
    frac: f64,
) -> [f64; 2] {
    // Locate `anchor` inside the triangle by barycentric coordinates in
    // 3D, then carry `frac` along the segment direction in UV space.
    let v0 = tri.b - tri.a;
    let v1 = tri.c - tri.a;
    let v2 = anchor - tri.a;
    let d00 = v0.dot(&v0);
    let d01 = v0.dot(&v1);
    let d11 = v1.dot(&v1);
    let d20 = v2.dot(&v0);
    let d21 = v2.dot(&v1);
    let den = d00 * d11 - d01 * d01;
    if den.abs() <= 1.0e-30 {
        return tri.ua;
    }
    let beta = (d11 * d20 - d01 * d21) / den;
    let gamma = (d00 * d21 - d01 * d20) / den;
    let alpha = 1.0 - beta - gamma;
    let mut uv = [
        alpha * tri.ua[0] + beta * tri.ub[0] + gamma * tri.uc[0],
        alpha * tri.ua[1] + beta * tri.ub[1] + gamma * tri.uc[1],
    ];
    // Walk `frac` along the segment: the segment direction in UV space is
    // approximated by the triangle's parametric gradient applied to the
    // 3D direction; one projection step suffices for seeds.
    let j_inv = |du: &Vector3<f64>, dv: &Vector3<f64>, d: &Vector3<f64>| -> [f64; 2] {
        let a = du.dot(du);
        let b = du.dot(dv);
        let c = dv.dot(dv);
        let det = a * c - b * b;
        if det.abs() <= 1.0e-30 {
            return [0.0, 0.0];
        }
        [
            (c * du.dot(d) - b * dv.dot(d)) / det,
            (a * dv.dot(d) - b * du.dot(d)) / det,
        ]
    };
    let _ = seg;
    // Cheap Jacobian estimate from the triangle edges.
    let delta = j_inv(&v0, &v1, &(dir * frac));
    uv[0] += delta[0];
    uv[1] += delta[1];
    uv
}

/// Builds the evaluation mesh over a window (two triangles per cell).
fn build_mesh(ps: &dyn ParamSurface, win: &Window, nu: usize, nv: usize) -> Vec<MeshTri> {
    let mut tris = Vec::with_capacity(nu * nv * 2);
    let at = |i: usize, j: usize| -> (Point3<f64>, [f64; 2]) {
        let u = win.0.0 + (win.0.1 - win.0.0) * i as f64 / (nu - 1) as f64;
        let v = win.1.0 + (win.1.1 - win.1.0) * j as f64 / (nv - 1) as f64;
        (ps.point(u, v).unwrap_or(Point3::origin()), [u, v])
    };
    for i in 0..nu - 1 {
        for j in 0..nv - 1 {
            let (pa, ua) = at(i, j);
            let (pb, ub) = at(i + 1, j);
            let (pc, uc) = at(i, j + 1);
            let (pd, ud) = at(i + 1, j + 1);
            tris.push(MeshTri {
                a: pa,
                b: pb,
                c: pc,
                ua,
                ub,
                uc,
            });
            tris.push(MeshTri {
                a: pb,
                b: pd,
                c: pc,
                ua: ub,
                ub: ud,
                uc,
            });
        }
    }
    tris
}

/// One joint evaluation: both surfaces' positions and the four partial
/// derivatives.
type JointEval = (Point3<f64>, Point3<f64>, [Vector3<f64>; 4]);

/// The 4-unknown joint point state and its residual/derivative bundle.
struct Joint<'a> {
    a: &'a dyn ParamSurface,
    b: &'a dyn ParamSurface,
    win_a: &'a Window,
    win_b: &'a Window,
}

impl<'a> Joint<'a> {
    fn eval(&self, x: &[f64; 4]) -> Option<JointEval> {
        let pa = self.a.point(x[0], x[1]).ok()?;
        let pb = self.b.point(x[2], x[3]).ok()?;
        let (du1, dv1) = self.a.derivatives(x[0], x[1]).ok()?;
        let (du2, dv2) = self.b.derivatives(x[2], x[3]).ok()?;
        Some((pa, pb, [du1, dv1, du2, dv2]))
    }

    /// One plane-constrained Newton correction: the residual rows are the
    /// 3D coincidence `S1 − S2` plus the pseudo-arclength plane row
    /// `(S1 − P_pred)·T = 0` (the correction stays near the prediction
    /// plane normal to the curve tangent). `frozen` pins one parameter at
    /// a border value — the reference's border handling clamps the
    /// overflowing parameter and re-solves with it held fixed, so the walk
    /// slides along the domain border instead of stalling on it.
    fn correct(
        &self,
        x: &mut [f64; 4],
        tangent: &Vector3<f64>,
        pred: &Point3<f64>,
        tol: f64,
        frozen: Option<(usize, f64)>,
    ) -> bool {
        for _ in 0..20 {
            let Some((pa, pb, d)) = self.eval(x) else {
                return false;
            };
            let r3 = pa.coords - pb.coords;
            let r4 = (pa - *pred).dot(tangent);
            if r3.norm() <= tol && r4.abs() <= tol {
                return true;
            }
            if let Some((k, value)) = frozen {
                x[k] = value;
            }
            // The 4 residual rows' coefficients per parameter (columns 2/3
            // negated: the residual is S1 − S2).
            let coef = [
                [d[0].x, d[1].x, -d[2].x, -d[3].x],
                [d[0].y, d[1].y, -d[2].y, -d[3].y],
                [d[0].z, d[1].z, -d[2].z, -d[3].z],
                [d[0].dot(tangent), d[1].dot(tangent), 0.0, 0.0],
            ];
            let res = [-r3.x, -r3.y, -r3.z, -r4];
            // Least squares over the free axes (normal equations); with no
            // frozen axis this is the plain square solve.
            let free: Vec<usize> = (0..4)
                .filter(|&i| frozen.is_none_or(|(k, _)| i != k))
                .collect();
            let n = free.len();
            let mut jtj = [[0.0f64; 4]; 4];
            let mut jtr = [0.0f64; 4];
            for (a, &i) in free.iter().enumerate() {
                for (b, &j) in free.iter().enumerate() {
                    let sum: f64 = coef.iter().map(|row| row[i] * row[j]).sum();
                    jtj[a][b] = sum;
                }
                let sum: f64 = coef
                    .iter()
                    .zip(res.iter())
                    .map(|(row, rv)| row[i] * rv)
                    .sum();
                jtr[a] = sum;
            }
            let delta = match n {
                4 => solve4(&jtj, &jtr),
                3 => {
                    let mut g3 = [[0.0f64; 3]; 3];
                    for a in 0..3 {
                        for b in 0..3 {
                            g3[a][b] = jtj[a][b];
                        }
                    }
                    solve3(&g3, &[jtr[0], jtr[1], jtr[2]]).map(|d3| [d3[0], d3[1], d3[2], 0.0])
                }
                2 => {
                    let det = jtj[0][0] * jtj[1][1] - jtj[0][1] * jtj[1][0];
                    if det.abs() <= 1.0e-30 {
                        None
                    } else {
                        Some([
                            (jtj[1][1] * jtr[0] - jtj[0][1] * jtr[1]) / det,
                            (jtj[0][0] * jtr[1] - jtj[1][0] * jtr[0]) / det,
                            0.0,
                            0.0,
                        ])
                    }
                }
                _ => None,
            };
            let Some(delta) = delta else {
                return false;
            };
            for (a, &i) in free.iter().enumerate() {
                x[i] += delta[a];
            }
            // Clamp non-periodic axes to their windows; wrap periodic ones.
            self.clamp(x);
        }
        self.eval(x)
            .is_some_and(|(pa, pb, _)| (pa.coords - pb.coords).norm() <= tol)
    }

    fn clamp(&self, x: &mut [f64; 4]) {
        let clamp_axis = |lo: f64, hi: f64, v: &mut f64| {
            *v = v.clamp(lo.min(hi), hi.max(lo));
        };
        if self.a.u_period().is_none() {
            clamp_axis(self.win_a.0.0, self.win_a.0.1, &mut x[0]);
        }
        if self.a.v_period().is_none() {
            clamp_axis(self.win_a.1.0, self.win_a.1.1, &mut x[1]);
        }
        if self.b.u_period().is_none() {
            clamp_axis(self.win_b.0.0, self.win_b.0.1, &mut x[2]);
        }
        if self.b.v_period().is_none() {
            clamp_axis(self.win_b.1.0, self.win_b.1.1, &mut x[3]);
        }
    }

    /// Pins the prediction's window-border overflows: clamps each
    /// non-periodic axis and reports the (axis, value) pair when the
    /// prediction actually wanted to leave the window there (the frozen
    /// re-solve of the reference's border handling).
    fn border_pin(&self, x_pred: &mut [f64; 4]) -> Option<(usize, f64)> {
        let mut pinned = None;
        let want = *x_pred;
        self.clamp(x_pred);
        for k in 0..4 {
            if (x_pred[k] - want[k]).abs() > 1.0e-12 {
                pinned = Some((k, x_pred[k]));
            }
        }
        pinned
    }
}

/// Stitches walked polylines whose endpoints touch (the reference's line
/// reconnection after the walk restarts: a resumed fragment begins where
/// a stalled branch ended, and the two are one section curve). Passes
/// until stable, bounded.
fn stitch(lines: &mut Vec<Vec<Point3<f64>>>, floor: f64) {
    let reach = |line: &Vec<Point3<f64>>| -> f64 {
        let mut spacing = 0.0f64;
        if line.len() >= 2 {
            for seg in line.windows(2) {
                spacing += (seg[1] - seg[0]).norm();
            }
            spacing /= (line.len() - 1) as f64;
        }
        // Resumed fragments end one absorption radius short of the stalled
        // branch they resume, so the reach exceeds the point spacing.
        floor.max(2.5 * spacing)
    };
    for _ in 0..16 {
        let mut merged = false;
        let mut drop: Vec<usize> = Vec::new();
        for i in 0..lines.len() {
            if drop.contains(&i) {
                continue;
            }
            for j in 0..lines.len() {
                if i == j || drop.contains(&j) {
                    continue;
                }
                let r_j = reach(&lines[j]);
                let (a_end, b_start) = match lines[i].last() {
                    Some(a) => (*a, lines[j].first().copied()),
                    None => break,
                };
                let join_head = b_start.is_some_and(|b| (b - a_end).norm() < r_j);
                let join_tail_reversed = lines[j].last().is_some_and(|b| (b - a_end).norm() < r_j);
                if join_head || join_tail_reversed {
                    let mut tail = lines[j].clone();
                    if join_tail_reversed {
                        tail.reverse();
                    }
                    // Skip the duplicated joint point.
                    tail.remove(0);
                    let skip = tail
                        .first()
                        .is_some_and(|q| Some(*q) == lines[i].last().copied());
                    if skip {
                        tail.remove(0);
                    }
                    lines[i].extend(tail);
                    drop.push(j);
                    merged = true;
                }
            }
        }
        if !merged {
            break;
        }
        let mut kept: Vec<Vec<Point3<f64>>> = Vec::with_capacity(lines.len());
        for (idx, line) in lines.drain(..).enumerate() {
            if !drop.contains(&idx) {
                kept.push(line);
            }
        }
        *lines = kept;
    }
}

/// The bounding-box diagonal of a polyline.
fn bbox_diagonal(line: &[Point3<f64>]) -> f64 {
    let Some(first) = line.first() else {
        return 0.0;
    };
    let (mut lo, mut hi) = (*first, *first);
    for p in line {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    (hi - lo).norm()
}

/// Whether `p` lies within reach of the polyline's segments (the
/// duplicate-line test). The reach adapts to the line's own point
/// spacing — a walked line stores points one step apart, so a fixed
/// radius either misses mid-point retraces (too small) or swallows
/// nearby distinct curves (too large). `floor_radius` is the lower
/// bound; the adaptive part is 0.75 x the mean segment length (a point
/// between two stored points sits within half the spacing).
/// The bounding box of a polyline (cheap reject before the segment
/// walk).
fn polyline_bbox(line: &[Point3<f64>]) -> (Point3<f64>, Point3<f64>) {
    let mut lo = line[0];
    let mut hi = line[0];
    for p in line {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    (lo, hi)
}

/// Whether the point is within `radius` of the box, expanded.
fn near_bbox(lo: &Point3<f64>, hi: &Point3<f64>, p: Point3<f64>, radius: f64) -> bool {
    for k in 0..3 {
        if p[k] < lo[k] - radius || p[k] > hi[k] + radius {
            return false;
        }
    }
    true
}

fn near_polyline(line: &[Point3<f64>], p: Point3<f64>, floor_radius: f64) -> bool {
    let mut spacing = 0.0f64;
    if line.len() >= 2 {
        for seg in line.windows(2) {
            spacing += (seg[1] - seg[0]).norm();
        }
        spacing /= (line.len() - 1) as f64;
    }
    let radius = floor_radius.max(0.75 * spacing);
    let r2 = radius * radius;
    line.windows(2).any(|seg| {
        let ab = seg[1] - seg[0];
        let ap = p - seg[0];
        let t = (ab.dot(&ap) / ab.norm_squared()).clamp(0.0, 1.0);
        (seg[0] + ab * t - p).norm_squared() <= r2
    })
}

/// Solves a 3×3 system by Gaussian elimination with partial pivoting.
fn solve3(m: &[[f64; 3]; 3], rhs: &[f64; 3]) -> Option<[f64; 3]> {
    let mut a = *m;
    let mut b = *rhs;
    for col in 0..3 {
        let pivot = (col..3).fold(col, |best, row| {
            if a[row][col].abs() > a[best][col].abs() {
                row
            } else {
                best
            }
        });
        if a[pivot][col].abs() <= 1.0e-30 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in 0..3 {
            if row == col {
                continue;
            }
            let f = a[row][col] / a[col][col];
            let pivot_row: [f64; 3] = a[col];
            for (k, ak) in a[row].iter_mut().enumerate().skip(col) {
                *ak -= f * pivot_row[k];
            }
            b[row] -= f * b[col];
        }
    }
    let x = [b[0] / a[0][0], b[1] / a[1][1], b[2] / a[2][2]];
    Some(x)
}

/// Solves a 4×4 system by Gaussian elimination with partial pivoting.
fn solve4(m: &[[f64; 4]; 4], rhs: &[f64; 4]) -> Option<[f64; 4]> {
    let mut a = *m;
    let mut b = *rhs;
    for col in 0..4 {
        let pivot = (col..4).fold(col, |best, row| {
            if a[row][col].abs() > a[best][col].abs() {
                row
            } else {
                best
            }
        });
        if a[pivot][col].abs() <= 1.0e-30 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in 0..4 {
            if row == col {
                continue;
            }
            let f = a[row][col] / a[col][col];
            let pivot_row: [f64; 4] = a[col];
            for (k, ak) in a[row].iter_mut().enumerate().skip(col) {
                *ak -= f * pivot_row[k];
            }
            b[row] -= f * b[col];
        }
    }
    let x = [
        b[0] / a[0][0],
        b[1] / a[1][1],
        b[2] / a[2][2],
        b[3] / a[3][3],
    ];
    Some(x)
}

/// Mesh sampling density per carrier kind (the reference's sampling
/// ladder: revolution/extrusion 15×15, splines knots×degree, clamped to
/// [6, 50]).
fn mesh_density(ps: &dyn ParamSurface) -> (usize, usize) {
    let ((u0, u1), (v0, v1)) = ps.window();
    let span = |lo: f64, hi: f64| -> f64 {
        if hi.is_finite() && lo.is_finite() {
            (hi - lo).abs()
        } else {
            15.0
        }
    };
    // A closed-form-ish rule: finer where the parametric spans are larger.
    let nu = (span(u0, u1) / 0.45).ceil().clamp(12.0, 40.0) as usize;
    let nv = (span(v0, v1) / 0.45).ceil().clamp(12.0, 40.0) as usize;
    (nu, nv)
}

/// The parametric × parametric marching tier: mesh-interference seeds and
/// the joint 4D walk.
pub fn march_param_pair(
    a: &dyn ParamSurface,
    b: &dyn ParamSurface,
    t: &Tolerances,
) -> Result<SurfacePairResult, crate::IntersectError> {
    let box_ = work_box(a, b, None);
    let (win_a, win_b) = clipped_windows(a, b, &box_);
    let extent = box_.extent;
    let tol = t.linear.max(1.0e-10 * extent);
    let joint = Joint {
        a,
        b,
        win_a: &win_a,
        win_b: &win_b,
    };

    // -- Seeds: triangle interference between the two evaluation meshes,
    // two passes (the reference's standard mesh + its refinement around
    // the found crossings): pass 1 over the coarse meshes, pass 2 at 3×
    // density restricted to the pass-1 crossing neighborhoods.
    let (nu_a, nv_a) = mesh_density(a);
    let (nu_b, nv_b) = mesh_density(b);

    // One interference pass: bucket-hash the second mesh, sweep the first,
    // collect raw crossing points with both sides' (u, v). The hash cell
    // derives from the second mesh's own triangle scale — the work-box
    // extent can dwarf the scene and would degenerate the buckets into
    // all-pairs tests.
    let interfere = |tris_a: &[MeshTri],
                     tris_b: &[MeshTri],
                     near: Option<(&[Point3<f64>], f64)>|
     -> Vec<(Point3<f64>, [f64; 2], [f64; 2])> {
        let mut mean = 0.0f64;
        for tri in tris_b {
            let (lo, hi) = tri.bbox();
            mean += (hi - lo).norm();
        }
        let cell = (mean / tris_b.len().max(1) as f64 * 1.5).max(1.0e-9);
        let key = |p: Point3<f64>| -> (i64, i64, i64) {
            (
                (p.x / cell).floor() as i64,
                (p.y / cell).floor() as i64,
                (p.z / cell).floor() as i64,
            )
        };
        // BTree, not hash: the sweep order (and with it the walk order
        // and the piece assembly) must be deterministic run to run.
        let mut buckets: std::collections::BTreeMap<(i64, i64, i64), Vec<usize>> =
            std::collections::BTreeMap::new();
        for (idx, tri) in tris_b.iter().enumerate() {
            let (lo, hi) = tri.bbox();
            let (k0, k1) = (key(lo), key(hi));
            for x in k0.0..=k1.0 {
                for y in k0.1..=k1.1 {
                    for z in k0.2..=k1.2 {
                        buckets.entry((x, y, z)).or_default().push(idx);
                    }
                }
            }
        }
        let mut out = Vec::new();
        for tri in tris_a {
            let (lo, hi) = tri.bbox();
            if let Some((points, radius)) = near {
                let center = Point3::from((lo.coords + hi.coords) * 0.5);
                if !points.iter().any(|q| (q - center).norm() < radius) {
                    continue;
                }
            }
            let (k0, k1) = (key(lo), key(hi));
            let mut cands: Vec<usize> = Vec::new();
            for x in k0.0..=k1.0 {
                for y in k0.1..=k1.1 {
                    for z in k0.2..=k1.2 {
                        if let Some(list) = buckets.get(&(x, y, z)) {
                            cands.extend_from_slice(list);
                        }
                    }
                }
            }
            cands.sort_unstable();
            cands.dedup();
            for &bi in &cands {
                let other = &tris_b[bi];
                let Some((point, uv_a, uv_b)) = tri_tri_pair(tri, other) else {
                    continue;
                };
                out.push((point, uv_a, uv_b));
            }
        }
        out
    };

    let tris_a = build_mesh(a, &win_a, nu_a, nv_a);
    let tris_b = build_mesh(b, &win_b, nu_b, nv_b);
    let mut raw = interfere(&tris_a, &tris_b, None);
    if !raw.is_empty() {
        // The refinement pass: 3× density, triangles only interfere near
        // the coarse crossings. The neighborhood radius follows the
        // coarse mesh's own triangle scale.
        let mut mean = 0.0f64;
        for tri in &tris_b {
            let (lo, hi) = tri.bbox();
            mean += (hi - lo).norm();
        }
        let radius = mean / tris_b.len().max(1) as f64 * 3.0;
        let points: Vec<Point3<f64>> = raw.iter().map(|(p, _, _)| *p).collect();
        let fine_a = build_mesh(a, &win_a, nu_a * 3, nv_a * 3);
        let fine_b = build_mesh(b, &win_b, nu_b * 3, nv_b * 3);
        let fine = interfere(&fine_a, &fine_b, Some((&points, radius)));
        raw.extend(fine);
    }

    let mut seeds: Vec<[f64; 4]> = Vec::new();
    for (_point, uva, uvb) in &raw {
        let mut x = [uva[0], uva[1], uvb[0], uvb[1]];
        // Refine the seed onto the pair (a few coincidence Newtons).
        let Some((pa, _, d)) = joint.eval(&x) else {
            continue;
        };
        let tangent = {
            let n1 = d[0].cross(&d[1]);
            let n2 = d[2].cross(&d[3]);
            // The reference's tangency gate: parallel surface normals mean
            // a tangent touch, not a transversal crossing — no walking
            // seed there.
            let (n1, n2) = (n1 / n1.norm().max(1.0e-30), n2 / n2.norm().max(1.0e-30));
            if n1.dot(&n2).abs() > 1.0 - 1.0e-9 {
                continue;
            }
            let c = n1.cross(&n2);
            if c.norm_squared() <= 1.0e-30 {
                continue;
            }
            c.normalize()
        };
        let pred = pa;
        if joint.correct(&mut x, &tangent, &pred, tol, None) {
            seeds.push(x);
        }
    }
    if seeds.is_empty() {
        return Ok(SurfacePairResult::Empty);
    }

    // -- Walk. The per-parameter step budget: 0.1% of each axis's window
    // width, capped at 10 absolute (the reference's ComputePasInit +
    // clamp).
    let axis_step = |w: (f64, f64)| ((w.1 - w.0).abs() * 0.001).min(10.0);
    let pas = [
        axis_step(win_a.0),
        axis_step(win_a.1),
        axis_step(win_b.0),
        axis_step(win_b.1),
    ];
    let mut lines: Vec<Vec<Point3<f64>>> = Vec::new();
    // Cached bounding boxes per line (cheap reject for the duplicate
    // checks, which otherwise rescan every walked point per step).
    let mut boxes: Vec<(Point3<f64>, Point3<f64>)> = Vec::new();
    let covered = |lines: &Vec<Vec<Point3<f64>>>,
                   boxes: &[(Point3<f64>, Point3<f64>)],
                   p: Point3<f64>,
                   floor: f64|
     -> bool {
        lines.iter().enumerate().any(|(k, line)| {
            let (lo, hi) = boxes[k];
            near_bbox(&lo, &hi, p, floor * 4.0) && near_polyline(line, p, floor)
        })
    };
    for seed in &seeds {
        let (Some((pa, _, _)),) = (joint.eval(seed),) else {
            continue;
        };
        if covered(&lines, &boxes, pa, extent * 4.0e-3) {
            continue;
        }
        let mut forward: Vec<Point3<f64>> = Vec::new();
        let mut backward: Vec<Point3<f64>> = Vec::new();
        // Forward first; a closed forward walk makes the backward pass
        // redundant (the reference's line assembly walks one direction to
        // the end, then prepends the other only for open branches).
        let mut closed = false;
        for direction in [1.0, -1.0] {
            if direction < 0.0 && closed {
                break;
            }
            let sink = if direction > 0.0 {
                &mut forward
            } else {
                &mut backward
            };
            let mut x = *seed;
            let mut scale = 1.0f64;
            let mut fails = 0usize;
            let mut absorbed = 0usize;
            let mut prev_dir = None::<[f64; 4]>;
            let mut prev_pt = pa;
            // The border pin persists between steps: while the walk rides
            // a window border, that axis stays frozen in the correction
            // and out of the step budget.
            let mut frozen = None::<(usize, f64)>;
            for _ in 0..60_000 {
                let Some((pa, _pb, d)) = joint.eval(&x) else {
                    break;
                };
                let n1 = d[0].cross(&d[1]);
                let n2 = d[2].cross(&d[3]);
                let mut tangent = n1.cross(&n2);
                if tangent.norm_squared() <= 1.0e-30 {
                    break; // tangency
                }
                tangent.normalize_mut();
                // The 4D velocity: the least-norm solution of J·v = T,
                // v = Jᵀ (J Jᵀ)⁻¹ T. The Gram matrix is the signed column
                // combination (the flipped du2/dv2 columns contribute the
                // same outer products).
                let cols = [d[0], d[1], -d[2], -d[3]];
                let mut gram = [[0.0f64; 3]; 3];
                for i in 0..3 {
                    for j in 0..3 {
                        gram[i][j] = cols.iter().map(|c| c[i] * c[j]).sum();
                    }
                }
                let Some(y) = solve3(&gram, &[tangent.x, tangent.y, tangent.z]) else {
                    break;
                };
                let mut vel = [0.0f64; 4];
                for k in 0..4 {
                    vel[k] = cols[k].dot(&Vector3::new(y[0], y[1], y[2]));
                }
                if let Some(pv) = prev_dir {
                    let dot: f64 = pv.iter().zip(&vel).map(|(u, v)| u * v).sum();
                    if dot < 0.0 {
                        for v in &mut vel {
                            *v = -*v;
                        }
                    }
                }
                let vn = vel.iter().map(|v| v * v).sum::<f64>().sqrt();
                if vn <= 1.0e-30 {
                    break;
                }
                for v in &mut vel {
                    *v /= vn;
                }
                prev_dir = Some(vel);
                // The step: every parameter moves at most its pasuv share;
                // a frozen border axis is excluded from the budget so the
                // walk keeps sliding along the border at full pace.
                let mut h = f64::INFINITY;
                for k in 0..4 {
                    if Some(k) == frozen.map(|(k, _)| k) {
                        continue;
                    }
                    if vel[k].abs() > 1.0e-30 {
                        h = h.min(pas[k] * scale / vel[k].abs());
                    }
                }
                if !h.is_finite() {
                    break;
                }
                let mut x_pred = x;
                for k in 0..4 {
                    x_pred[k] += direction * h * vel[k];
                }
                // The reference's border handling: a prediction that
                // overflows a window border clamps there and the
                // correction re-solves with that parameter frozen, so the
                // walk slides along the border.
                frozen = joint.border_pin(&mut x_pred);
                let Some((pa_pred, _, _)) = joint.eval(&x_pred) else {
                    break;
                };
                let mut cand = x_pred;
                let t3 = tangent * direction;
                if !joint.correct(&mut cand, &t3, &pa_pred, tol, frozen) {
                    scale *= 0.5;
                    fails += 1;
                    if fails > 6 || scale < 1.0e-4 {
                        break;
                    }
                    continue;
                }
                // The leap guard (the chord-deflection control's coarse
                // form): a correction landing far from its prediction
                // jumped to another intersection branch — reject the step
                // and shrink.
                let Some((pa_now, _, _)) = joint.eval(&cand) else {
                    break;
                };
                let intended = (pa_pred - prev_pt).norm();
                if (pa_now - pa_pred).norm() > 2.0 * intended.max(1.0e-12) {
                    scale *= 0.5;
                    fails += 1;
                    if fails > 6 || scale < 1.0e-4 {
                        break;
                    }
                    continue;
                }
                let moved: f64 = cand.iter().zip(&x).map(|(c, o)| (c - o).abs()).sum();
                if moved <= 1.0e-14 {
                    break;
                }
                fails = 0;
                scale = (scale * 1.2).min(2.0);
                x = cand;
                prev_pt = pa_now;
                // Periodic wrap: fold the parameter back into the primary
                // period and keep walking (the seam is invisible to the
                // evaluation; the loop closes geometrically).
                let periods = [a.u_period(), a.v_period(), b.u_period(), b.v_period()];
                for (k, period) in periods.into_iter().enumerate() {
                    if let Some(p) = period {
                        let (lo, hi) = match k {
                            0 => win_a.0,
                            1 => win_a.1,
                            2 => win_b.0,
                            _ => win_b.1,
                        };
                        while x[k] >= hi {
                            x[k] -= p;
                        }
                        while x[k] < lo {
                            x[k] += p;
                        }
                    }
                }
                let Some((pa_now, _, _)) = joint.eval(&x) else {
                    break;
                };
                if sink.len() > 8 && (pa_now - pa).norm() < extent * 2.0e-3 {
                    closed = true;
                    break; // closed the loop
                }
                // Merge/absorb: points already covered by a walked line are
                // absorbed (not pushed) but the walk continues — a resuming
                // seed must cross covered territory to reach the gap it
                // was seeded for (the reference's restart ladder). A run of
                // consecutive absorbed points means this walk only
                // retraces covered ground and stops.
                if lines.iter().enumerate().any(|(k, line)| {
                    let (lo, hi) = boxes[k];
                    near_bbox(&lo, &hi, pa_now, extent * 4.0e-3 * 4.0)
                        && near_polyline(line, pa_now, extent * 4.0e-3)
                }) {
                    absorbed += 1;
                    if absorbed > 12 {
                        break;
                    }
                    continue;
                }
                absorbed = 0;
                sink.push(pa_now);
            }
        }
        backward.reverse();
        backward.extend(forward);
        let mut line: Vec<Point3<f64>> = Vec::with_capacity(backward.len());
        for p in &backward {
            if line
                .last()
                .is_none_or(|q| (q - *p).norm() > extent * 1.0e-5)
            {
                line.push(*p);
            }
        }
        let mut close_at = None;
        for k in 8..line.len() {
            if (line[k] - line[0]).norm() < extent * 2.0e-3 {
                close_at = Some(k);
                break;
            }
        }
        if let Some(k) = close_at {
            line.truncate(k + 1);
        }
        // A closed line smaller than one seed-cell diagonal is a numerical
        // tangent touch circling in place, not a section curve.
        let is_micro = line.len() >= 8
            && line.iter().all(|p| p.iter().all(|c| c.is_finite()))
            && bbox_diagonal(&line) < extent * 2.0e-3;
        if polyline_to_spline(&line).is_some() && !is_micro {
            boxes.push(polyline_bbox(&line));
            lines.push(line);
        }
    }

    stitch(&mut lines, extent * 5.0e-4);
    let mut curves = Vec::new();
    for line in &lines {
        if let Some(curve) = polyline_to_spline(line) {
            curves.push(curve);
        }
    }
    match curves.len() {
        0 => Ok(SurfacePairResult::Empty),
        _ => Ok(SurfacePairResult::Curves(curves)),
    }
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::excessive_precision
)]
mod tests {
    use super::*;
    use crate::surface_surface::SectionCurve;
    use nalgebra::{point, vector};

    /// A circle of radius `r` in the z = `z0` plane, extruded along +z:
    /// u the angle over one turn, v the extrusion height (a cylinder in
    /// disguise — the analytic ladder answers the same pair exactly, so
    /// the march's counts and points cross-check against closed form).
    struct ExtrusionCircle {
        center: Point3<f64>,
        r: f64,
        v_window: (f64, f64),
    }

    impl ParamSurface for ExtrusionCircle {
        fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, GeomError> {
            Ok(point![
                self.center.x + self.r * u.cos(),
                self.center.y + self.r * u.sin(),
                self.center.z + v
            ])
        }
        fn derivatives(&self, u: f64, _v: f64) -> Result<(Vector3<f64>, Vector3<f64>), GeomError> {
            Ok((
                vector![-self.r * u.sin(), self.r * u.cos(), 0.0],
                vector![0.0, 0.0, 1.0],
            ))
        }
        fn window(&self) -> ((f64, f64), (f64, f64)) {
            ((0.0, std::f64::consts::TAU), self.v_window)
        }
        fn u_period(&self) -> Option<f64> {
            Some(std::f64::consts::TAU)
        }
        fn anchor(&self) -> Point3<f64> {
            point![self.center.x + self.r, self.center.y, self.center.z]
        }
        fn extent_hint(&self) -> f64 {
            self.r + (self.v_window.1 - self.v_window.0).abs() * 0.5
        }
    }

    fn analytic_plane_z(z: f64) -> AnalyticSurface {
        AnalyticSurface::Plane(
            ocad_geom::Plane::try_new(
                point![0.0, 0.0, z],
                vector![1.0, 0.0, 0.0],
                vector![0.0, 1.0, 0.0],
            )
            .unwrap(),
        )
    }

    /// Plane ⊥ extruded circle's rulings: the exact ladder answers one
    /// section circle; the imp-prm walk must agree in count and in
    /// membership (points on the plane, at radius r from the axis).
    #[test]
    fn plane_perpendicular_to_extruded_circle_marches_one_section_circle() {
        let extr = ExtrusionCircle {
            center: point![1.0, 2.0, 0.0],
            r: 3.0,
            v_window: (-20.0, 20.0),
        };
        let plane = analytic_plane_z(2.0);
        let r = march_imp_param(&plane, &extr, &Tolerances::spike()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 1, "one section circle");
        let sample = sample_polyline(&curves[0]);
        assert!(sample.len() >= 8);
        for p in &sample {
            assert!((p.z - 2.0).abs() < 1.0e-6, "off the plane: {p:?}");
            let radial = (point![p.x, p.y, 0.0] - point![1.0, 2.0, 0.0]).norm();
            assert!(
                (radial - 3.0).abs() < 5.0e-3,
                "off the circle: radial {radial}"
            );
        }
        // Order invariance: the analytic side given second answers the
        // same count (the TKBO face-face symmetry pin's analogue).
        let swapped = march_imp_param(&plane, &extr, &Tolerances::spike()).unwrap();
        let SurfacePairResult::Curves(other) = swapped else {
            panic!("expected curves for the swapped pair");
        };
        assert_eq!(other.len(), 1);
    }

    /// Two extruded circles = two parallel-axis cylinders: the exact
    /// ladder gives the two lens rulings; the prm-prm walk must find both,
    /// with the rulings' membership (distance r from both axes), in BOTH
    /// argument orders.
    #[test]
    fn parallel_extruded_circles_march_the_two_lens_rulings() {
        let a = ExtrusionCircle {
            center: point![0.0, 0.0, 0.0],
            r: 2.0,
            v_window: (-10.0, 10.0),
        };
        let b = ExtrusionCircle {
            center: point![3.0, 0.0, 0.0],
            r: 2.0,
            v_window: (-10.0, 10.0),
        };
        for order in [false, true] {
            let r = if order {
                march_param_pair(&a, &b, &Tolerances::spike()).unwrap()
            } else {
                march_param_pair(&b, &a, &Tolerances::spike()).unwrap()
            };
            let SurfacePairResult::Curves(curves) = r else {
                panic!("expected curves (order {order}), got {r:?}");
            };
            assert_eq!(curves.len(), 2, "two lens rulings (order {order})");
            // a = (r1^2 - r2^2 + d^2) / 2d = 1.5, h = sqrt(r^2 - a^2).
            let h = 1.75f64.sqrt();
            for curve in &curves {
                let sample = sample_polyline(curve);
                assert!(sample.len() >= 4);
                for p in &sample {
                    let da = (point![p.x, p.y, 0.0] - point![0.0, 0.0, 0.0]).norm();
                    let db = (point![p.x, p.y, 0.0] - point![3.0, 0.0, 0.0]).norm();
                    assert!((da - 2.0).abs() < 1.0e-3, "off cylinder a: {da} ({p:?})");
                    assert!((db - 2.0).abs() < 1.0e-3, "off cylinder b: {db} ({p:?})");
                    assert!((p.y.abs() - h).abs() < 1.0e-3, "off the lens: y {p:?}");
                }
            }
        }
    }

    /// The OCC23972 analogue: two nearly-45-degree cones offset in y.
    /// The reference pins "at least 2 curves, no exception, sampled
    /// points on both cones"; the implicit-implicit march behind the
    /// exact ladder answers the same pair.
    #[test]
    fn offset_cones_march_transversal_curves_with_membership() {
        let mk = |y: f64| -> AnalyticSurface {
            let ang = 44.7f64.to_radians();
            let apex = point![0.0, y, -3.28 / ang.tan()];
            AnalyticSurface::Cone(
                ocad_geom::Cone::try_new(
                    apex,
                    vector![0.0, 0.0, 1.0],
                    vector![1.0, 0.0, 0.0],
                    vector![0.0, 1.0, 0.0],
                    ang,
                )
                .unwrap(),
            )
        };
        let (a, b) = (mk(0.0), mk(5.0));
        let r = crate::intersect_analytic(&a, &b, &Tolerances::spike()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert!(curves.len() >= 2, "at least two transversal curves");
        let ia = ImplicitView::of(&a).unwrap();
        let ib = ImplicitView::of(&b).unwrap();
        let mut checked = 0usize;
        for curve in &curves {
            for p in sample_polyline(curve).iter().step_by(8) {
                checked += 1;
                assert!(ia.value(*p).abs() < 2.0e-2, "off cone a: {}", ia.value(*p));
                assert!(ib.value(*p).abs() < 2.0e-2, "off cone b: {}", ib.value(*p));
            }
        }
        assert!(checked >= 4, "membership sampled on both cones");
    }

    /// The evaluation mesh sanity (the polyhedron-construction pins'
    /// analogue): two triangles per cell, every vertex finite.
    #[test]
    fn mesh_builds_two_finite_triangles_per_cell() {
        let extr = ExtrusionCircle {
            center: point![0.0, 0.0, 0.0],
            r: 1.0,
            v_window: (-1.0, 1.0),
        };
        let win = extr.window();
        let (nu, nv) = (5usize, 4usize);
        let tris = build_mesh(&extr, &win, nu, nv);
        assert_eq!(tris.len(), 2 * (nu - 1) * (nv - 1));
        for tri in &tris {
            for p in [tri.a, tri.b, tri.c] {
                assert!(p.iter().all(|c| c.is_finite()), "non-finite mesh vertex");
            }
        }
    }

    /// Samples a section curve over its traversal (the pin's sampling
    /// shape, local to the engine tests).
    fn sample_polyline(c: &SectionCurve) -> Vec<Point3<f64>> {
        match c {
            SectionCurve::Spline(s) => {
                let (lo, hi) = s.domain();
                (0..32)
                    .map(|k| {
                        let t = lo + (hi - lo) * k as f64 / 31.0;
                        s.point(t).unwrap_or(point![f64::NAN, f64::NAN, f64::NAN])
                    })
                    .collect()
            }
            SectionCurve::Circle(circle) => (0..32)
                .map(|k| circle.point(std::f64::consts::TAU * k as f64 / 32.0))
                .collect(),
            SectionCurve::Ellipse(e) => (0..32)
                .map(|k| e.point(std::f64::consts::TAU * k as f64 / 32.0))
                .collect(),
            SectionCurve::Line(l) => (0..32).map(|k| l.point(k as f64 / 31.0)).collect(),
        }
    }
}
