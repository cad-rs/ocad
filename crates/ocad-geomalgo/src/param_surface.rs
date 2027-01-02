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
use ocad_kernel::precision;
use ocad_math::Tolerances;

use crate::implicit::Implicit;
use crate::surface_surface::{SectionCurve, SurfacePairResult, polyline_to_spline};

/// The sine of the angle between the two carriers' normals below which
/// their intersection is a tangent contact rather than a crossing.
const TANGENT_SIN: f64 = 1.0e-7;

/// Position and the two first partials at one parameter pair.
pub type ParamPointAndDerivatives = (Point3<f64>, Vector3<f64>, Vector3<f64>);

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
    /// Position and the two first partials in one evaluation; carriers
    /// with a shared basis pass override this to avoid evaluating twice.
    fn point_and_derivatives(&self, u: f64, v: f64) -> Result<ParamPointAndDerivatives, GeomError> {
        let p = self.point(u, v)?;
        let (du, dv) = self.derivatives(u, v)?;
        Ok((p, du, dv))
    }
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
    /// Whether the carrier is a B-spline patch (both sides spline halves
    /// the walk's deflection budget, the reference's own rule).
    fn is_spline(&self) -> bool {
        false
    }
    /// Whether `(u, v)` is a parameterization singularity (a point where
    /// one surface derivative collapses, e.g. a revolution pole); the
    /// walking tier stops the line there instead of sliding on the
    /// collapsed preimage.
    fn is_singular(&self, _u: f64, _v: f64) -> bool {
        false
    }
    /// Whether the caller handed this port a trimmed window (a face
    /// boundary). The untrimmed pairs' near-parallel approach and its
    /// tangent-piece re-split engage only when both carriers are plain.
    fn has_caller_window(&self) -> bool {
        false
    }
    /// Whether the window is a face's UV domain (the face-face path), so a
    /// full-period seam is interior rather than a face boundary.
    fn is_face_window(&self) -> bool {
        false
    }
    /// Explicit seed-mesh sample counts `(u, v)` for this carrier (the
    /// reference's surface-type sampling ladder); `None` falls back to the
    /// span-proportional density.
    fn mesh_counts(&self) -> Option<(usize, usize)> {
        None
    }
    /// Face-domain sample counts `(u, v)` of the reference's seed-search
    /// ladder over the given window (surface-type dependent, at least
    /// 10 x 10, at most 50 x 50).
    fn seed_sample_counts(&self, window: ((f64, f64), (f64, f64))) -> (usize, usize) {
        let _ = window;
        (10, 10)
    }
    /// The parameters at which one patch of the surface gives way to the
    /// next, along `u` and along `v`, where it is made of patches.
    fn patch_lines(&self) -> Option<[Vec<f64>; 2]> {
        None
    }
    /// UV polylines of the face's trimmed boundary loops, when the carrier
    /// carries them. The seed search samples these arcs for boundary
    /// zeroes instead of only the rectangular window borders.
    fn boundary_arcs(&self) -> Vec<Vec<(f64, f64)>> {
        Vec::new()
    }
    /// Whether `(u, v)` lies inside the face domain within `tol`.
    fn contains_domain_uv(&self, u: f64, v: f64, tol: f64) -> bool {
        let ((u0, u1), (v0, v1)) = self.window();
        u >= u0 - tol && u <= u1 + tol && v >= v0 - tol && v <= v1 + tol
    }
    /// The parameter increment along `u` that moves the surface point by
    /// `r3d` (the reference's surface resolution): the walker's stop and
    /// deflection resolutions read it at the linear confusion.
    fn u_resolution(&self, r3d: f64) -> f64 {
        r3d * 0.01
    }
    /// The parameter increment along `v` that moves the surface point by
    /// `r3d`.
    fn v_resolution(&self, r3d: f64) -> f64 {
        r3d * 0.01
    }
    /// Sample counts of the offset-mesh pass used when the surface pair is
    /// in near contact without a transversal crossing: the reference's
    /// near-contact mesh refinement starts from the carrier's own sample
    /// ladder. Defaults to the seed-mesh counts.
    fn offset_mesh_counts(&self) -> Option<(usize, usize)> {
        self.mesh_counts()
    }
    /// The exact curve at fixed `u = value` (`fixed_u`) or `v = value`,
    /// when the carrier expresses it (the B-spline surface's tensor-product
    /// iso curve, rational weights included). The implicit tier emits it
    /// for a window border that lies on the implicit surface.
    fn iso_curve_section(&self, _fixed_u: bool, _value: f64) -> Option<SectionCurve> {
        None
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
    let finite = |ps: &dyn ParamSurface| {
        let ((u0, u1), (v0, v1)) = ps.window();
        u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()
    };
    if finite(a) && finite(b) {
        let mut extent = 0.0f64;
        for ps in [a, b] {
            let ((u0, u1), (v0, v1)) = ps.window();
            for i in 0..=4 {
                for j in 0..=4 {
                    let u = u0 + (u1 - u0) * (i as f64) / 4.0;
                    let v = v0 + (v1 - v0) * (j as f64) / 4.0;
                    if let Ok(p) = ps.point(u, v) {
                        extent = extent.max((p - center).norm());
                    }
                }
            }
        }
        if let Some(e) = imp_extent {
            extent = extent.max(e);
        }
        if extent < 1.0e-9 {
            extent = 1.0;
        }
        return WorkBox { center, extent };
    }
    let mut extent = a.extent_hint().max(b.extent_hint()).max(1.0);
    if let Some(e) = imp_extent {
        extent = extent.max(e);
    }
    extent = extent.max((anchor_a - anchor_b).norm() * 1.5);
    // Grow the box to cover both carriers' sampled windows: a carrier much
    // larger than its anchor's reach leaves the opposite side of its
    // domain outside the hint-based extent, and intersections there lose
    // their seeds (bug24429's second crossing sat beyond the box).
    for ps in [a, b] {
        let ((u0, u1), (v0, v1)) = ps.window_near(center, extent);
        let at = |t: f64, lo: f64, hi: f64| {
            if hi.is_finite() && lo.is_finite() {
                lo + (hi - lo) * t
            } else {
                0.0
            }
        };
        for i in 0..=4 {
            for j in 0..=4 {
                let Ok(p) = ps.point(at(i as f64 / 4.0, u0, u1), at(j as f64 / 4.0, v0, v1)) else {
                    continue;
                };
                if p.iter().all(|c| c.is_finite()) {
                    extent = extent.max((p - center).norm());
                }
            }
        }
    }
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

/// The walking windows used by the parametric-parametric tier: the same
/// natural bounds the reference's joint walker receives, without the
/// periodic one-period widening — a periodic surface is walked over one
/// period and its seam ends the line (the reference's separate pieces).
fn bounded_windows(a: &dyn ParamSurface, b: &dyn ParamSurface, box_: &WorkBox) -> (Window, Window) {
    (
        a.window_near(box_.center, box_.extent),
        b.window_near(box_.center, box_.extent),
    )
}

// ---------------------------------------------------------------------------
// implicit × parametric (the 2D UV level-set walk)
// ---------------------------------------------------------------------------

/// The implicit forms the marching tier carries (the quadric families plus
/// the ring torus), re-exported from the implicit-implicit tier's view.
use crate::surface_surface::ImplicitOf as ImplicitView;

/// The level-set function value and UV gradient at `(u, v)`.
/// The level-set sample: the implicit value, its gradient dot the two
/// surface derivatives, the derivatives themselves, and the implicit
/// gradient.
type LevelSample = (
    f64,
    f64,
    f64,
    Vector3<f64>,
    Vector3<f64>,
    nalgebra::Vector3<f64>,
);

fn level(view: &ImplicitView<'_>, ps: &dyn ParamSurface, u: f64, v: f64) -> Option<LevelSample> {
    let (p, du, dv) = ps.point_and_derivatives(u, v).ok()?;
    let f = view.value(p);
    let grad = view.gradient(p);
    Some((f, grad.dot(&du), grad.dot(&dv), du, dv, grad))
}

/// One minimum-norm Newton correction of `(u, v)` onto the level set,
/// clamped to the window (periodic axes fold across the seam instead):
/// `Δ = −Jᵀ(JJᵀ)⁻¹F`, the pseudo-inverse step the underdetermined level
/// set needs.
/// A level sample is on the surface when its residual sits within `tol`
/// of the implicit gradient's point-distance form (`|F| <= tol * |grad F|`):
/// the local-gradient gate keeps the solved point on the level set near
/// where the gradient shrinks (a cone apex or a sphere pole), instead of
/// letting a window-global residual accept a drifted point there.
fn level_ok(f: f64, grad: &Vector3<f64>, tol: f64) -> bool {
    f == 0.0 || f.abs() <= tol * grad.norm()
}

fn level_correct(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    uv: &mut [f64; 2],
    win: &Window,
    tol: f64,
    refine_near: bool,
) -> bool {
    let fold = |axis: usize, x: &mut [f64; 2]| {
        let (period, (lo, hi)) = match axis {
            0 => (ps.u_period(), win.0),
            _ => (ps.v_period(), win.1),
        };
        let Some(p) = period else {
            return;
        };
        // The walking windows are widened by one period per side, so the
        // natural window is the widened one shrunk back.
        let (nat_lo, nat_hi) = (lo + p, hi - p);
        while x[axis] >= nat_hi {
            x[axis] -= p;
        }
        while x[axis] < nat_lo {
            x[axis] += p;
        }
    };
    for _ in 0..16 {
        let Some((f, gu, gv, su, sv, grad)) = level(view, ps, uv[0], uv[1]) else {
            return false;
        };
        let denom = gu * gu + gv * gv;
        let ns = su.cross(&sv);
        let sine = if grad.norm() > 1.0e-300 && ns.norm() > 1.0e-300 {
            grad.cross(&ns).norm() / (grad.norm() * ns.norm())
        } else {
            1.0
        };
        let healthy = refine_near
            && sine >= TANGENT_SIN
            && denom.is_finite()
            && denom > grad.dot(&grad) * su.norm_squared().max(sv.norm_squared()) * 1.0e-16;
        if level_ok(f, &grad, tol) {
            if !healthy {
                return true;
            }
            let du = f * gu / denom;
            let dv = f * gv / denom;
            // Within the loose point tolerance, still take Newton steps
            // while the gradient is healthy: a tiny feature is resolved at
            // its own zero instead of accepted off the true level.
            if du.abs() <= 1.0e-13 * (1.0 + uv[0].abs())
                && dv.abs() <= 1.0e-13 * (1.0 + uv[1].abs())
            {
                return true;
            }
        } else if denom <= 1.0e-30 || !denom.is_finite() {
            return false;
        }
        uv[0] -= f * gu / denom;
        uv[1] -= f * gv / denom;
        fold(0, uv);
        fold(1, uv);
        uv[0] = uv[0].clamp(win.0.0, win.0.1);
        uv[1] = uv[1].clamp(win.1.0, win.1.1);
    }
    level(view, ps, uv[0], uv[1]).is_some_and(|(f, _, _, _, _, grad)| level_ok(f, &grad, tol))
}

/// Where the level set near `uv` crosses the window border nearest `uv`, a
/// border of constant `u` if `across_u`: Newton along the border.
fn level_on_border(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    uv: [f64; 2],
    across_u: bool,
    win: &Window,
    tol: f64,
) -> Option<[f64; 2]> {
    let (held, free) = if across_u { (0, 1) } else { (1, 0) };
    let spans = [win.0, win.1];
    let nearest = |x: f64, (lo, hi): (f64, f64)| if x - lo <= hi - x { lo } else { hi };
    let mut on = uv;
    on[held] = nearest(uv[held], spans[held]);
    for _ in 0..16 {
        let (f, gu, gv, _, _, _) = level(view, ps, on[0], on[1])?;
        let step = f / [gu, gv][free];
        if !step.is_finite() {
            return None;
        }
        on[free] = (on[free] - step).clamp(spans[free].0, spans[free].1);
        if step.abs() <= 1.0e-14 * (spans[free].1 - spans[free].0) {
            break;
        }
    }
    let (f, _, _, _, _, grad) = level(view, ps, on[0], on[1])?;
    level_ok(f, &grad, tol).then_some(on)
}

/// The reference's interior seed search: minimum-norm Newton on the level
/// set, bounded to the local sample window (periodic seam folding stays
/// with the caller's widened walking window).
fn level_correct_in_box(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    uv: &mut [f64; 2],
    bounds: &Window,
    tol: f64,
) -> bool {
    for _ in 0..16 {
        let Some((f, gu, gv, _, _, grad)) = level(view, ps, uv[0], uv[1]) else {
            return false;
        };
        if level_ok(f, &grad, tol) {
            return true;
        }
        let denom = gu * gu + gv * gv;
        if denom <= 1.0e-30 || !denom.is_finite() {
            return false;
        }
        uv[0] -= f * gu / denom;
        uv[1] -= f * gv / denom;
        uv[0] = uv[0].clamp(bounds.0.0, bounds.0.1);
        uv[1] = uv[1].clamp(bounds.1.0, bounds.1.1);
    }
    level(view, ps, uv[0], uv[1]).is_some_and(|(f, _, _, _, _, grad)| level_ok(f, &grad, tol))
}

/// The implicit level and gradient norm at a parameter pair (point-only
/// evaluation for fast sample rejection along boundary arcs).
fn implicit_value_at(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    u: f64,
    v: f64,
) -> Option<(f64, f64)> {
    let p = ps.point(u, v).ok()?;
    let grad = view.gradient(p);
    Some((view.value(p), grad.norm()))
}

/// Refines the critical point of the implicit level on the parametric
/// surface (`dF/du = dF/dv = 0` — the tangency of the two carriers on a
/// regular parameterization): Newton on the UV gradient with a finite
/// difference Jacobian, bounded to the walk window.
fn refine_level_critical(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    seed: [f64; 2],
    win: &Window,
) -> Option<[f64; 2]> {
    let grad_at = |uv: [f64; 2]| -> Option<[f64; 2]> {
        let (_, gu, gv, _, _, _) = level(view, ps, uv[0], uv[1])?;
        Some([gu, gv])
    };
    let fold = |uv: &mut [f64; 2]| {
        let (up, vp) = (ps.u_period(), ps.v_period());
        if let Some(p) = up {
            let lo = win.0.0 + p;
            let hi = win.0.1 - p;
            while uv[0] >= hi {
                uv[0] -= p;
            }
            while uv[0] < lo {
                uv[0] += p;
            }
        } else {
            uv[0] = uv[0].clamp(win.0.0, win.0.1);
        }
        if let Some(p) = vp {
            let lo = win.1.0 + p;
            let hi = win.1.1 - p;
            while uv[1] >= hi {
                uv[1] -= p;
            }
            while uv[1] < lo {
                uv[1] += p;
            }
        } else {
            uv[1] = uv[1].clamp(win.1.0, win.1.1);
        }
    };
    let mut uv = seed;
    for _ in 0..40 {
        let [gu, gv] = grad_at(uv)?;
        if gu * gu + gv * gv <= 1.0e-30 {
            return Some(uv);
        }
        let hu = 1.0e-7 * (1.0 + uv[0].abs());
        let hv = 1.0e-7 * (1.0 + uv[1].abs());
        let gpu = grad_at([uv[0] + hu, uv[1]])?;
        let gmu = grad_at([uv[0] - hu, uv[1]])?;
        let gpv = grad_at([uv[0], uv[1] + hv])?;
        let gmv = grad_at([uv[0], uv[1] - hv])?;
        let j11 = (gpu[0] - gmu[0]) / (2.0 * hu);
        let j21 = (gpu[1] - gmu[1]) / (2.0 * hu);
        let j12 = (gpv[0] - gmv[0]) / (2.0 * hv);
        let j22 = (gpv[1] - gmv[1]) / (2.0 * hv);
        let det = j11 * j22 - j12 * j21;
        if det.abs() <= 1.0e-30 {
            return None;
        }
        let du = -(j22 * gu - j12 * gv) / det;
        let dv = -(-j21 * gu + j11 * gv) / det;
        let span_u = (win.0.1 - win.0.0).abs().max(1.0);
        let span_v = (win.1.1 - win.1.0).abs().max(1.0);
        uv[0] += du.clamp(-0.25 * span_u, 0.25 * span_u);
        uv[1] += dv.clamp(-0.25 * span_v, 0.25 * span_v);
        fold(&mut uv);
        if du.abs() <= 1.0e-13 * (1.0 + uv[0].abs()) && dv.abs() <= 1.0e-13 * (1.0 + uv[1].abs()) {
            return Some(uv);
        }
    }
    let [gu, gv] = grad_at(uv)?;
    if gu * gu + gv * gv <= 1.0e-16 {
        return Some(uv);
    }
    None
}

/// The sine of the angle between the implicit carrier's gradient and the
/// parametric carrier's normal at `(u, v)`: zero along a tangent contact.
fn level_normal_sine(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    u: f64,
    v: f64,
) -> Option<f64> {
    let (_, _, _, su, sv, grad) = level(view, ps, u, v)?;
    let ns = su.cross(&sv);
    let denom = grad.norm() * ns.norm();
    if denom <= 1.0e-300 {
        return None;
    }
    Some(grad.cross(&ns).norm() / denom)
}

/// The restricted level's UV gradient and its finite-difference Jacobian
/// (the second derivatives of `F(S(u, v))`). `None` where the stencil leaves
/// the walk window or evaluation fails; `allow_boundary` falls back to a
/// one-sided stencil at the window edge (a closed seam's critical point sits
/// on the parameter boundary).
fn level_gradient_jacobian(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    uv: [f64; 2],
    win: &Window,
    allow_boundary: bool,
) -> Option<([[f64; 2]; 2], [f64; 2])> {
    let grad_at = |u: f64, v: f64| -> Option<[f64; 2]> {
        let (_, gu, gv, _, _, _) = level(view, ps, u, v)?;
        Some([gu, gv])
    };
    let span_u = (win.0.1 - win.0.0).abs().max(1.0e-6);
    let span_v = (win.1.1 - win.1.0).abs().max(1.0e-6);
    let hu = 1.0e-6 * span_u;
    let hv = 1.0e-6 * span_v;
    let (ulo, uhi) = (win.0.0.min(win.0.1), win.0.0.max(win.0.1));
    let (vlo, vhi) = (win.1.0.min(win.1.1), win.1.0.max(win.1.1));
    let centre = grad_at(uv[0], uv[1])?;
    let column = |axis: usize, h: f64, lo: f64, hi: f64| -> Option<[f64; 2]> {
        let x = uv[axis];
        let at = |delta: f64| -> Option<[f64; 2]> {
            let p = if axis == 0 {
                [x + delta, uv[1]]
            } else {
                [uv[0], x + delta]
            };
            grad_at(p[0], p[1])
        };
        if x - h >= lo && x + h <= hi {
            let gm = at(-h)?;
            let gp = at(h)?;
            return Some([(gp[0] - gm[0]) / (2.0 * h), (gp[1] - gm[1]) / (2.0 * h)]);
        }
        if !allow_boundary {
            return None;
        }
        if x + 2.0 * h <= hi {
            let g1 = at(h)?;
            let g2 = at(2.0 * h)?;
            return Some([
                (-3.0 * centre[0] + 4.0 * g1[0] - g2[0]) / (2.0 * h),
                (-3.0 * centre[1] + 4.0 * g1[1] - g2[1]) / (2.0 * h),
            ]);
        }
        if x - 2.0 * h >= lo {
            let g1 = at(-h)?;
            let g2 = at(-2.0 * h)?;
            return Some([
                (3.0 * centre[0] - 4.0 * g1[0] + g2[0]) / (2.0 * h),
                (3.0 * centre[1] - 4.0 * g1[1] + g2[1]) / (2.0 * h),
            ]);
        }
        None
    };
    let col_u = column(0, hu, ulo, uhi)?;
    let col_v = column(1, hv, vlo, vhi)?;
    let jac = [[col_u[0], col_v[0]], [col_u[1], col_v[1]]];
    Some((jac, centre))
}

/// The tangent-contact direction in UV at `(u, v)`: along a tangent curve
/// the restricted level has a double zero, so the Jacobian of its UV
/// gradient is rank one with the curve tangent as its null direction.
/// `None` where that Jacobian is not rank one (an isolated tangency has no
/// common-zone direction to follow).
fn level_valley_tangent(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    uv: [f64; 2],
    win: &Window,
    prev: Option<[f64; 2]>,
) -> Option<[f64; 2]> {
    let (jac, _) = level_gradient_jacobian(view, ps, uv, win, false)?;
    let a = jac[0][0];
    let b = jac[0][1];
    let c = jac[1][0];
    let d = jac[1][1];
    let g00 = a * a + c * c;
    let g01 = a * b + c * d;
    let g11 = b * b + d * d;
    let tr = g00 + g11;
    // Below the roundoff floor of the finite-difference gradient Jacobian
    // the level is indistinguishable from identically zero on the carrier
    // (a coincident patch), not a double-zero valley.
    if tr <= 1.0e-12 {
        return None;
    }
    let disc = ((g00 - g11) * (g00 - g11) + 4.0 * g01 * g01).sqrt();
    let lam = 0.5 * (tr - disc);
    if lam > 1.0e-6 * tr {
        return None;
    }
    let t = if g01.abs() > 1.0e-300 {
        let v1 = [lam - g11, g01];
        let v2 = [g01, lam - g00];
        if v1[0] * v1[0] + v1[1] * v1[1] >= v2[0] * v2[0] + v2[1] * v2[1] {
            v1
        } else {
            v2
        }
    } else if g00 <= g11 {
        [1.0, 0.0]
    } else {
        [0.0, 1.0]
    };
    let n = (t[0] * t[0] + t[1] * t[1]).sqrt();
    if !n.is_finite() || n <= 1.0e-30 {
        return None;
    }
    let mut t = [t[0] / n, t[1] / n];
    if let Some(p) = prev
        && t[0] * p[0] + t[1] * p[1] < 0.0
    {
        t = [-t[0], -t[1]];
    }
    Some(t)
}

/// The local UV curvature radius of the level curve at `uv` along `d2d`:
/// the step cap that keeps a small feature (a tiny loop much narrower than
/// the window) from being stepped over. `None` where the curve is straight
/// to the stencil's precision.
fn level_curvature_radius(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    uv: [f64; 2],
    d2d: [f64; 2],
    win: &Window,
) -> Option<f64> {
    // Along a tangent contact the level has a double zero, so the
    // curvature formula divides two vanishing quantities; no cap there.
    if level_normal_sine(view, ps, uv[0], uv[1]).is_some_and(|s| s < TANGENT_SIN) {
        return None;
    }
    let (jac, g) = level_gradient_jacobian(view, ps, uv, win, false)?;
    let gnorm = (g[0] * g[0] + g[1] * g[1]).sqrt();
    if gnorm <= 1.0e-30 {
        return None;
    }
    let bend = (d2d[0] * d2d[0] * jac[0][0]
        + d2d[0] * d2d[1] * (jac[0][1] + jac[1][0])
        + d2d[1] * d2d[1] * jac[1][1])
        .abs();
    if bend <= 1.0e-30 {
        return None;
    }
    Some(gnorm / bend)
}

/// An isolated touch point where the restricted level has a full-rank
/// gradient Jacobian and the refined critical point lies on the implicit
/// carrier: a tangent contact that collapses to one point (not a tangent
/// curve).
fn isolated_level_touch(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    seed: [f64; 2],
    win: &Window,
    tol: f64,
) -> Option<Point3<f64>> {
    let (jac, _) = level_gradient_jacobian(view, ps, seed, win, true)?;
    let tr = jac[0][0] + jac[1][1];
    let det = jac[0][0] * jac[1][1] - jac[0][1] * jac[1][0];
    // A definite Hessian makes the level's critical point a strict
    // extremum (an isolated touch point), not a rank-one valley or a
    // saddle through crossing branches.
    if tr.abs() <= 1.0e-12 || det <= 1.0e-6 * tr * tr {
        return None;
    }
    let uvt = refine_level_critical(view, ps, seed, win)?;
    let (f, _, _, _, _, grad) = level(view, ps, uvt[0], uvt[1])?;
    if !level_ok(f, &grad, tol.max(1.0e-9)) {
        return None;
    }
    // Recheck the Hessian at the refined point: on a tangent contact curve
    // (a double-zero valley) the critical refinement lands on the valley
    // where the Hessian is rank one, not at an isolated extremum.
    let (jac, _) = level_gradient_jacobian(view, ps, uvt, win, true)?;
    let tr = jac[0][0] + jac[1][1];
    let det = jac[0][0] * jac[1][1] - jac[0][1] * jac[1][0];
    if tr.abs() <= 1.0e-7 || det <= 1.0e-6 * tr * tr {
        return None;
    }
    ps.point(uvt[0], uvt[1]).ok()
}

/// The angular parameter of an implicit carrier whose parameterization
/// wraps around an axis (the reference surface boundary seam at u = 0).
fn implicit_angular_parameter(imp: &AnalyticSurface, p: Point3<f64>) -> Option<f64> {
    match imp {
        AnalyticSurface::Cylinder(c) => {
            let rel = p - c.origin();
            let ax = c.axis();
            let radial = rel - ax * rel.dot(&ax);
            Some(ocad_math::deterministic::atan2(
                radial.dot(&c.y_dir()),
                radial.dot(&c.x_dir()),
            ))
        }
        AnalyticSurface::Cone(c) => {
            let rel = p - c.apex();
            let ax = c.axis();
            let radial = rel - ax * rel.dot(&ax);
            Some(ocad_math::deterministic::atan2(
                radial.dot(&c.y_dir()),
                radial.dot(&c.x_dir()),
            ))
        }
        _ => None,
    }
}

/// Interior polyline indices where a line crosses the implicit carrier's
/// angular seam (the reference boundary-split point). The angle is
/// unwrapped continuously along the line so a closed loop wrapping the
/// axis yields one crossing per full turn.
fn implicit_seam_cuts(imp: &AnalyticSurface, line: &[Point3<f64>]) -> Vec<usize> {
    let tau = std::f64::consts::TAU;
    let mut cuts = Vec::new();
    let Some(mut prev) = line
        .first()
        .and_then(|p| implicit_angular_parameter(imp, *p))
    else {
        return cuts;
    };
    let mut unwrapped = prev;
    for i in 1..line.len() {
        let Some(angle) = implicit_angular_parameter(imp, line[i]) else {
            return Vec::new();
        };
        let mut delta = angle - prev;
        while delta > std::f64::consts::PI {
            delta -= tau;
        }
        while delta < -std::f64::consts::PI {
            delta += tau;
        }
        let next = unwrapped + delta;
        let (lo, hi) = (unwrapped.min(next), unwrapped.max(next));
        let k0 = (lo / tau).ceil() as i32;
        let k1 = (hi / tau).floor() as i32;
        for k in k0..=k1 {
            let target = k as f64 * tau;
            if target < lo || target > hi {
                continue;
            }
            let pick = if (unwrapped - target).abs() <= (next - target).abs() {
                i - 1
            } else {
                i
            };
            if pick > 0 && pick + 1 < line.len() && cuts.last().copied() != Some(pick) {
                cuts.push(pick);
            }
        }
        prev = angle;
        unwrapped = next;
    }
    cuts.sort_unstable();
    cuts.dedup();
    cuts
}

/// The implicit carrier's parameterization singular points (the sphere
/// poles and the cone apex — the reference's singular-pole special points).
fn implicit_singular_points(imp: &AnalyticSurface) -> Vec<Point3<f64>> {
    match imp {
        AnalyticSurface::Sphere(s) => vec![
            s.center() + s.z_dir() * s.radius(),
            s.center() - s.z_dir() * s.radius(),
        ],
        AnalyticSurface::Cone(c) => vec![c.apex()],
        _ => Vec::new(),
    }
}

fn section_curve_point(curve: &SectionCurve, t: f64) -> Option<Point3<f64>> {
    match curve {
        SectionCurve::Line(l) => Some(l.point(t)),
        SectionCurve::Circle(c) => Some(c.point(t)),
        SectionCurve::Ellipse(e) => Some(e.point(t)),
        SectionCurve::Parabola(p) => Some(p.point(t)),
        SectionCurve::Hyperbola(h) => Some(h.point(t)),
        SectionCurve::Spline(s) => s.point(t).ok(),
    }
}

/// Splits a section curve at any of `points` lying on it (a singular point
/// of the other carrier decomposes the line there, the reference's
/// special-point split). Only clamped splines are split exactly, through
/// the curve's segment constructor; other curve kinds are kept whole.
fn split_curve_at_singular_points(
    curve: SectionCurve,
    points: &[Point3<f64>],
    tol: f64,
) -> Vec<SectionCurve> {
    if points.is_empty() {
        return vec![curve];
    }
    let SectionCurve::Spline(bspline) = &curve else {
        return vec![curve];
    };
    let (lo, hi) = bspline.domain();
    let span = hi - lo;
    if !(span.is_finite() && span > 0.0) {
        return vec![curve];
    }
    const SAMPLES: usize = 512;
    let step = span / SAMPLES as f64;
    let d2 = |t: f64, pole: Point3<f64>| -> f64 {
        section_curve_point(&curve, t).map_or(f64::INFINITY, |p| (p - pole).norm_squared())
    };
    let mut cuts: Vec<f64> = Vec::new();
    for &pole in points {
        let mut idx = 0usize;
        let mut best = f64::INFINITY;
        for k in 0..=SAMPLES {
            let v = d2(lo + step * k as f64, pole);
            if v < best {
                best = v;
                idx = k;
            }
        }
        if best > tol * tol {
            continue;
        }
        let mut a = lo + step * (idx.saturating_sub(1)) as f64;
        let mut b = lo + step * (idx + 1).min(SAMPLES) as f64;
        // Golden-section minimum of the squared distance in the bracket.
        let phi = 0.5 * (5.0f64.sqrt() - 1.0);
        let (mut c, mut d) = (b - phi * (b - a), a + phi * (b - a));
        let (mut fc, mut fd) = (d2(c, pole), d2(d, pole));
        for _ in 0..96 {
            if b - a <= 1.0e-14 * span.max(1.0) {
                break;
            }
            if fc < fd {
                b = d;
                d = c;
                fd = fc;
                c = b - phi * (b - a);
                fc = d2(c, pole);
            } else {
                a = c;
                c = d;
                fc = fd;
                d = a + phi * (b - a);
                fd = d2(d, pole);
            }
        }
        let t = 0.5 * (a + b);
        let margin = 1.0e-6 * span;
        if d2(t, pole) <= tol * tol && t > lo + margin && t < hi - margin {
            cuts.push(t);
        }
    }
    if cuts.is_empty() {
        return vec![curve];
    }
    cuts.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
    cuts.dedup_by(|x, y| (*x - *y).abs() <= 1.0e-9 * span);
    let mut bounds = vec![lo];
    bounds.extend(cuts);
    bounds.push(hi);
    let mut out = Vec::new();
    for pair in bounds.windows(2) {
        if pair[1] - pair[0] <= 1.0e-12 * span {
            continue;
        }
        if let Ok(piece) = bspline.segment(pair[0], pair[1]) {
            out.push(SectionCurve::Spline(piece));
        }
    }
    if out.is_empty() { vec![curve] } else { out }
}

/// One window border that lies on the implicit surface (a tangent
/// intersection along a face border): its carrier parameter axis, the fixed
/// value, and the span along the other parameter.
#[derive(Clone, Copy)]
struct CoincidentBorder {
    fixed_u: bool,
    value: f64,
    range: (f64, f64),
}

/// Finds the natural-window borders whose every sample sits on the
/// implicit level set, and emits each as its carrier's exact iso curve
/// (falling back to a densely sampled spline when the carrier has no exact
/// iso). A full-period periodic border is emitted once.
fn coincident_border_curves(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    tol: f64,
) -> (
    Vec<crate::surface_surface::SectionCurve>,
    Vec<CoincidentBorder>,
) {
    let nat = ps.window();
    let (u_period, v_period) = (ps.u_period(), ps.v_period());
    let full_period = |range: (f64, f64), period: Option<f64>| -> bool {
        match period {
            Some(p) => {
                range.0.is_finite()
                    && range.1.is_finite()
                    && (range.1 - range.0 - p).abs() <= 1.0e-9 * p.max(1.0)
            }
            None => false,
        }
    };
    let u_full = full_period(nat.0, u_period);
    let v_full = full_period(nat.1, v_period);
    let mut sides: Vec<(bool, f64, (f64, f64))> = Vec::new();
    if nat.0.0.is_finite() && nat.0.1.is_finite() && nat.1.0.is_finite() && nat.1.1.is_finite() {
        if nat.1.1 > nat.1.0 {
            sides.push((true, nat.0.0, nat.1));
            if !u_full {
                sides.push((true, nat.0.1, nat.1));
            }
        }
        if nat.0.1 > nat.0.0 {
            sides.push((false, nat.1.0, nat.0));
            if !v_full {
                sides.push((false, nat.1.1, nat.0));
            }
        }
    }
    let mut curves = Vec::new();
    let mut found = Vec::new();
    let mut emitted: Vec<Vec<Point3<f64>>> = Vec::new();
    for (fixed_u, value, range) in sides {
        const SAMPLES: usize = 257;
        let mut ok = true;
        let mut pts = Vec::with_capacity(SAMPLES);
        let mut length = 0.0f64;
        let mut prev: Option<Point3<f64>> = None;
        for k in 0..SAMPLES {
            let t = range.0 + (range.1 - range.0) * k as f64 / (SAMPLES - 1) as f64;
            let (u, v) = if fixed_u { (value, t) } else { (t, value) };
            let Some((f, _, _, _, _, grad)) = level(view, ps, u, v) else {
                ok = false;
                break;
            };
            if !level_ok(f, &grad, tol) {
                ok = false;
                break;
            }
            let Ok(p) = ps.point(u, v) else {
                ok = false;
                break;
            };
            if let Some(q) = prev {
                length += (p - q).norm();
            }
            prev = Some(p);
            pts.push(p);
        }
        if !ok || length <= tol.max(1.0e-12) {
            continue;
        }
        // A closed carrier's two window sides can map onto the same
        // geometric border curve (its parameter seam): emit it once, while
        // still recording both sides so border-adjacent seeds are pruned.
        found.push(CoincidentBorder {
            fixed_u,
            value,
            range,
        });
        let duplicate = emitted.iter().any(|q| {
            let stride = (pts.len() / 16).max(1);
            pts.iter()
                .step_by(stride)
                .all(|pt| point_polyline_distance(*pt, q) <= tol * 4.0)
        });
        if duplicate {
            continue;
        }
        let curve = ps
            .iso_curve_section(fixed_u, value)
            .or_else(|| polyline_to_spline(&pts));
        if let Some(curve) = curve {
            emitted.push(pts);
            curves.push(curve);
        }
    }
    (curves, found)
}

/// Position of an analytic carrier at its own `(u, v)` parameters.
fn analytic_point(imp: &AnalyticSurface, u: f64, v: f64) -> Point3<f64> {
    match imp {
        AnalyticSurface::Plane(x) => x.point(u, v),
        AnalyticSurface::Cylinder(x) => x.point(u, v),
        AnalyticSurface::Cone(x) => x.point(u, v),
        AnalyticSurface::Sphere(x) => x.point(u, v),
        AnalyticSurface::Torus(x) => x.point(u, v),
    }
}

/// Emits one polyline run of the implicit window border, skipping runs
/// shorter than the coincidence tolerance.
fn push_window_border_run(run: &mut Vec<Point3<f64>>, curves: &mut Vec<SectionCurve>, tol: f64) {
    if run.len() >= 2 {
        let length: f64 = run.windows(2).map(|w| (w[1] - w[0]).norm()).sum();
        if length > tol * 4.0
            && let Some(curve) = polyline_to_spline(run)
        {
            curves.push(curve);
        }
    }
    run.clear();
}

/// The implicit carrier's window borders lying strictly inside the
/// parametric patch: the second half of a coincident region boundary (the
/// reference's certified parameter inverse — the point is projected onto
/// the parametric patch and classified strictly inside its natural
/// window; border segments shared exactly with the patch boundary stay
/// with the patch's own border curves).
fn implicit_window_border_curves(
    imp: &AnalyticSurface,
    ps: &dyn ParamSurface,
    imp_window: (f64, f64, f64, f64),
    tol: f64,
) -> Vec<SectionCurve> {
    let ((u0, u1), (v0, v1)) = ((imp_window.0, imp_window.1), (imp_window.2, imp_window.3));
    let (ulo, uhi) = (u0.min(u1), u0.max(u1));
    let (vlo, vhi) = (v0.min(v1), v0.max(v1));
    if !(ulo.is_finite() && uhi.is_finite() && vlo.is_finite() && vhi.is_finite())
        || uhi - ulo <= 0.0
        || vhi - vlo <= 0.0
    {
        return Vec::new();
    }
    let ((pu0, pu1), (pv0, pv1)) = ps.window();
    let (pulo, puhi) = (pu0.min(pu1), pu0.max(pu1));
    let (pvlo, pvhi) = (pv0.min(pv1), pv0.max(pv1));
    if !(pulo.is_finite() && puhi.is_finite() && pvlo.is_finite() && pvhi.is_finite())
        || puhi - pulo <= 0.0
        || pvhi - pvlo <= 0.0
    {
        return Vec::new();
    }
    let period_u = match imp {
        AnalyticSurface::Plane(_) => None,
        _ => Some(std::f64::consts::TAU),
    };
    let period_v = match imp {
        AnalyticSurface::Torus(_) => Some(std::f64::consts::TAU),
        _ => None,
    };
    let full = |span: f64, period: Option<f64>| period.is_some_and(|p| span >= p - 1.0e-9 * p);
    let skip_u_sides = full(uhi - ulo, period_u);
    let skip_v_sides = full(vhi - vlo, period_v);
    let win = ((pulo, puhi), (pvlo, pvhi));
    let margin_u = 1.0e-6 * (puhi - pulo);
    let margin_v = 1.0e-6 * (pvhi - pvlo);
    let center = [0.5 * (pulo + puhi), 0.5 * (pvlo + pvhi)];
    let mut curves = Vec::new();
    let mut side = |fixed_u: bool, fixed: f64, range: (f64, f64)| {
        const SAMPLES: usize = 129;
        let span = range.1 - range.0;
        if span <= 0.0 {
            return;
        }
        let at = |s: f64| if fixed_u { (fixed, s) } else { (s, fixed) };
        let classify = |s: f64, guess: &mut [f64; 2]| -> bool {
            let (u, v) = at(s);
            let Some((uv, dist)) = project_param(ps, analytic_point(imp, u, v), *guess, &win)
            else {
                return false;
            };
            *guess = uv;
            dist <= tol
                && uv[0] > pulo + margin_u
                && uv[0] < puhi - margin_u
                && uv[1] > pvlo + margin_v
                && uv[1] < pvhi - margin_v
        };
        let mut guess = center;
        let mut ts: Vec<f64> = Vec::with_capacity(SAMPLES);
        let mut flags: Vec<bool> = Vec::with_capacity(SAMPLES);
        let mut pts: Vec<Point3<f64>> = Vec::with_capacity(SAMPLES);
        for k in 0..SAMPLES {
            let t = range.0 + span * k as f64 / (SAMPLES - 1) as f64;
            let inside = classify(t, &mut guess);
            let (u, v) = at(t);
            ts.push(t);
            flags.push(inside);
            pts.push(analytic_point(imp, u, v));
        }
        let refine = |a: f64, b: f64, a_inside: bool, guess: &mut [f64; 2]| -> Point3<f64> {
            let (mut lo, mut hi) = (a, b);
            for _ in 0..40 {
                let mid = 0.5 * (lo + hi);
                if classify(mid, guess) == a_inside {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let mid = 0.5 * (lo + hi);
            let (u, v) = at(mid);
            analytic_point(imp, u, v)
        };
        let mut run: Vec<Point3<f64>> = Vec::new();
        for k in 0..SAMPLES {
            if k == 0 {
                if flags[0] {
                    run.push(pts[0]);
                }
                continue;
            }
            if flags[k] != flags[k - 1] {
                let mut g = guess;
                let p_b = refine(ts[k - 1], ts[k], flags[k - 1], &mut g);
                if flags[k] {
                    run.clear();
                    run.push(p_b);
                    run.push(pts[k]);
                } else {
                    run.push(p_b);
                    push_window_border_run(&mut run, &mut curves, tol);
                }
            } else if flags[k] {
                run.push(pts[k]);
            }
        }
        if !run.is_empty() {
            push_window_border_run(&mut run, &mut curves, tol);
        }
    };
    if !skip_u_sides {
        side(true, ulo, (vlo, vhi));
        side(true, uhi, (vlo, vhi));
    }
    if !skip_v_sides {
        side(false, vlo, (ulo, uhi));
        side(false, vhi, (ulo, uhi));
    }
    curves
}

/// The implicit × parametric marching tier: bounds seeds (open branches),
/// interior grid seeds (closed loops), and the UV level-set walk.
pub fn march_imp_param(
    imp: &AnalyticSurface,
    ps: &dyn ParamSurface,
    t: &Tolerances,
) -> Result<SurfacePairResult, crate::IntersectError> {
    march_imp_param_in(imp, ps, t, None)
}

/// A point where two surfaces meet along a curve the caller knows already.
#[derive(Clone, Copy, Debug)]
pub struct KnownMeeting {
    /// The place on the known curve.
    pub foot: Point3<f64>,
    /// The nearer end of the known curve.
    pub end: Point3<f64>,
}

/// Curves known to be part of an intersection before it is walked. They stand
/// for the meeting: walked lines give up what runs along them, and begin or
/// end on them.
pub trait KnownCurves {
    /// The known place a point of the intersection belongs to, where the
    /// surfaces are not told apart between the two.
    fn meeting(&self, p: Point3<f64>) -> Option<KnownMeeting>;

    /// The end of a known curve that the surfaces still meet all the way to
    /// from `p`, where a walk has stopped.
    fn end_reached(&self, p: Point3<f64>) -> Option<Point3<f64>>;
}

/// [`march_imp_param`] beside curves known to be part of the intersection.
pub fn march_imp_param_beside(
    imp: &AnalyticSurface,
    ps: &dyn ParamSurface,
    t: &Tolerances,
    known: &dyn KnownCurves,
) -> Result<SurfacePairResult, crate::IntersectError> {
    march_imp_param_impl(imp, ps, t, None, Some(known))
}

/// Parts the walked lines from the known curves they run along.
fn part_from_known(
    lines: &mut Vec<Vec<Point3<f64>>>,
    ends: &mut Vec<(bool, bool)>,
    known: &dyn KnownCurves,
) {
    let (walked, walked_ends) = (std::mem::take(lines), std::mem::take(ends));
    for (line, hard) in walked.into_iter().zip(walked_ends) {
        let met: Vec<Option<KnownMeeting>> = line.iter().map(|p| known.meeting(*p)).collect();
        let closed = line.first() == line.last();
        // The branch leaves between the last point on the known curve and the
        // first off it: at the curve's end where that lies in between.
        let parting = |on: usize, off: usize| {
            met[on].map(|m| {
                let step = (line[off] - line[on]).norm();
                if (m.end - line[on]).norm() <= step {
                    m.end
                } else {
                    m.foot
                }
            })
        };
        let mut at = 0;
        while at < line.len() {
            if met[at].is_some() {
                at += 1;
                continue;
            }
            let from = at;
            while at < line.len() && met[at].is_none() {
                at += 1;
            }
            let stopped = |p: Point3<f64>| (!closed).then(|| known.end_reached(p)).flatten();
            let head = match from.checked_sub(1) {
                Some(on) => parting(on, from),
                None => stopped(line[from]),
            };
            let tail = if at < line.len() {
                parting(at, at - 1)
            } else {
                stopped(line[at - 1])
            };
            ends.push((
                head.is_some() || (from == 0 && hard.0),
                tail.is_some() || (at == line.len() && hard.1),
            ));
            lines.push(
                head.into_iter()
                    .chain(line[from..at].iter().copied())
                    .chain(tail)
                    .collect(),
            );
        }
    }
}

/// Lines across the window along `u` and `v`, a few to each patch, of a
/// surface with more patches than the sample ladder has steps.
fn fine_lines(ps: &dyn ParamSurface, win: Window) -> Option<[Vec<f64>; 2]> {
    const LADDER: usize = 25;
    const PER_PATCH: usize = 3;
    let lines = ps.patch_lines()?;
    if lines.iter().all(|lines| lines.len() <= LADDER) {
        return None;
    }
    let [along_u, along_v] = &lines;
    let fill = |(lo, hi): (f64, f64), lines: &[f64]| {
        let inside = lines.iter().copied().filter(|&x| x > lo && x < hi);
        let breaks: Vec<f64> = [lo].into_iter().chain(inside).chain([hi]).collect();
        let parts = (0..PER_PATCH).map(|k| k as f64 / PER_PATCH as f64);
        let steps = breaks.windows(2);
        let mut fine: Vec<f64> = steps
            .flat_map(|step| {
                parts
                    .clone()
                    .map(|part| step[0] + (step[1] - step[0]) * part)
            })
            .collect();
        fine.push(hi);
        fine
    };
    Some([fill(win.0, along_u), fill(win.1, along_v)])
}

/// The steps between neighbours on a grid of lines over which the surface
/// changes sides of the implicit one.
fn sign_changes(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    [along_u, along_v]: &[Vec<f64>; 2],
) -> Vec<[[f64; 2]; 2]> {
    let side = |at: [f64; 2]| implicit_value_at(view, ps, at[0], at[1]).map(|(f, _)| f > 0.0);
    let mut found = Vec::new();
    let mut last: Vec<Option<bool>> = Vec::new();
    for (k, &v) in along_v.iter().enumerate() {
        let row: Vec<Option<bool>> = along_u.iter().map(|&u| side([u, v])).collect();
        let differ = |a: Option<bool>, b: Option<bool>| a.zip(b).is_some_and(|(a, b)| a != b);
        for (i, &u) in along_u.iter().enumerate() {
            if i > 0 && differ(row[i - 1], row[i]) {
                found.push([[along_u[i - 1], v], [u, v]]);
            }
            if k > 0 && differ(last[i], row[i]) {
                found.push([[u, along_v[k - 1]], [u, v]]);
            }
        }
        last = row;
    }
    found
}

/// The crossing between two places on either side of the implicit surface.
fn between(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    mut a: [f64; 2],
    mut b: [f64; 2],
) -> [f64; 2] {
    let side = |at: [f64; 2]| implicit_value_at(view, ps, at[0], at[1]).map(|(f, _)| f > 0.0);
    let start = side(a);
    let middle = |a: [f64; 2], b: [f64; 2]| [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
    for _ in 0..40 {
        let m = middle(a, b);
        if side(m) == start {
            a = m;
        } else {
            b = m;
        }
    }
    middle(a, b)
}

/// The samples of a polyline, and between them the places where `value` turns
/// back having passed zero: a section that dips over the line and returns
/// within one step changes no sign from sample to sample.
fn with_turns(
    samples: Vec<(f64, f64)>,
    value: impl Fn((f64, f64)) -> Option<f64>,
) -> Vec<(f64, f64)> {
    const PHI: f64 = 0.618_033_988_749_894_9;
    const STEPS: usize = 40;
    let values: Vec<Option<f64>> = samples.iter().map(|&at| value(at)).collect();
    let between =
        |a: (f64, f64), b: (f64, f64), s: f64| (a.0 + (b.0 - a.0) * s, a.1 + (b.1 - a.1) * s);
    // The place of the least value towards zero between two samples, if it
    // lies beyond.
    let turn = |k: usize, side: f64| -> Option<(f64, f64)> {
        let reach = |s: f64| {
            value(between(samples[k], samples[k + 1], s)).map_or(f64::INFINITY, |f| side * f)
        };
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..STEPS {
            let (m1, m2) = (hi - PHI * (hi - lo), lo + PHI * (hi - lo));
            let (f1, f2) = (reach(m1), reach(m2));
            if f1.min(f2) < 0.0 {
                let s = if f1 < f2 { m1 } else { m2 };
                return Some(between(samples[k], samples[k + 1], s));
            }
            if f1 < f2 {
                hi = m2;
            } else {
                lo = m1;
            }
        }
        None
    };
    let mut out = Vec::with_capacity(samples.len());
    for (k, &sample) in samples.iter().enumerate() {
        out.push(sample);
        let (Some(here), Some(&Some(next))) = (values[k], values.get(k + 1)) else {
            continue;
        };
        if here * next <= 0.0 {
            continue;
        }
        // Only next to a sample nearer zero than its neighbours.
        let nearest = |i: usize| {
            let size = |i: usize| values.get(i).copied().flatten().map(f64::abs);
            let own = size(i).unwrap_or(f64::INFINITY);
            [i.checked_sub(1), Some(i + 1)]
                .into_iter()
                .flatten()
                .all(|other| size(other).is_none_or(|other| other >= own))
        };
        if nearest(k) || nearest(k + 1) {
            out.extend(turn(k, here.signum()));
        }
    }
    out
}

/// The other parameters of a point on the border of a surface's window, where
/// the surface closes on itself along that border but reports no period.
fn seam_images(ps: &dyn ParamSurface, seed: [f64; 2], tolerance: f64) -> Vec<[f64; 2]> {
    let window = ps.window();
    let Ok(here) = ps.point(seed[0], seed[1]) else {
        return Vec::new();
    };
    let sides = [(0, window.0, ps.u_period()), (1, window.1, ps.v_period())];
    let mut images = Vec::new();
    for (axis, (lo, hi), period) in sides {
        let near = 1.0e-9 * (hi - lo);
        if period.is_some() || !near.is_finite() || near <= 0.0 {
            continue;
        }
        let across = if (seed[axis] - lo).abs() <= near {
            hi
        } else if (seed[axis] - hi).abs() <= near {
            lo
        } else {
            continue;
        };
        let mut image = seed;
        image[axis] = across;
        if ps
            .point(image[0], image[1])
            .is_ok_and(|there| (there - here).norm() <= tolerance)
        {
            images.push(image);
        }
    }
    images
}

/// A point of the section a little way into the window from a seed on its
/// border.
fn way_in(
    view: &ImplicitView<'_>,
    ps: &dyn ParamSurface,
    seed: [f64; 2],
    tolerance: f64,
) -> Option<Point3<f64>> {
    const REACH: f64 = 0.02;
    let window = ps.window();
    let spans = [window.0.1 - window.0.0, window.1.1 - window.1.0];
    let (_, gu, gv, ..) = level(view, ps, seed[0], seed[1])?;
    let along = [gv, -gu];
    let share = (along[0] / spans[0]).abs().max((along[1] / spans[1]).abs());
    if !share.is_finite() || share <= 0.0 {
        return None;
    }
    [REACH / share, -REACH / share]
        .into_iter()
        .find_map(|step| {
            let mut at = [seed[0] + step * along[0], seed[1] + step * along[1]];
            let inside = at[0] >= window.0.0
                && at[0] <= window.0.1
                && at[1] >= window.1.0
                && at[1] <= window.1.1;
            (inside && level_correct(view, ps, &mut at, &window, tolerance, false))
                .then(|| ps.point(at[0], at[1]).ok())
                .flatten()
        })
}

/// [`march_imp_param`] with an optional implicit-carrier UV window (flat
/// `(u1, u2, v1, v2)`): window borders lying strictly inside the
/// parametric patch are emitted as region-boundary curves when the two
/// carriers coincide along them.
pub fn march_imp_param_in(
    imp: &AnalyticSurface,
    ps: &dyn ParamSurface,
    t: &Tolerances,
    imp_window: Option<(f64, f64, f64, f64)>,
) -> Result<SurfacePairResult, crate::IntersectError> {
    march_imp_param_impl(imp, ps, t, imp_window, None)
}

fn march_imp_param_impl(
    imp: &AnalyticSurface,
    ps: &dyn ParamSurface,
    t: &Tolerances,
    imp_window: Option<(f64, f64, f64, f64)>,
    known: Option<&dyn KnownCurves>,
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
    // The point-distance gate the local-gradient check compares against.
    let tol_point = 1.0e-9 * extent.max(1.0);
    let apex = match imp {
        AnalyticSurface::Cone(c) => Some(c.apex()),
        _ => None,
    };

    // -- Seeds (reference seed-search shape): boundary roots along the
    // face's trimmed boundary arcs and interior roots from the face-domain
    // sample ladder, each interior sample corrected by a local Newton
    // search window around it.
    let mut seeds: Vec<[f64; 2]> = Vec::new();
    let sample_win = ps.window_near(box_.center, box_.extent);
    let ((su0, su1), (sv0, sv1)) = sample_win;
    let sample_span_u = (su1 - su0).abs();
    let sample_span_v = (sv1 - sv0).abs();
    if !(sample_span_u.is_finite()
        && sample_span_v.is_finite()
        && sample_span_u > 0.0
        && sample_span_v > 0.0)
    {
        return Ok(SurfacePairResult::Empty);
    }
    let tol_root = match imp {
        AnalyticSurface::Sphere(s) => 2.0e-6 * s.radius(),
        AnalyticSurface::Cylinder(c) => 2.0e-6 * c.radius(),
        _ => precision::LINEAR,
    };
    let seed_du = sample_span_u * 1.0e-4;
    let seed_dv = sample_span_v * 1.0e-4;
    let mut push_seed = |m: [f64; 2]| {
        if ps.is_singular(m[0], m[1]) {
            return;
        }
        if seeds
            .iter()
            .all(|q| (q[0] - m[0]).abs() > seed_du || (q[1] - m[1]).abs() > seed_dv)
        {
            seeds.push(m);
        }
    };
    let tol_seed = tol_point * 1.0e-3;
    let mut arcs = ps.boundary_arcs();
    let has_face_arcs = !arcs.is_empty();
    let (mut boundary_curves, coincident_borders) = coincident_border_curves(&view, ps, tol_seed);
    if has_face_arcs {
        boundary_curves.clear();
    }
    if let Some(imp_window) = imp_window {
        let window_tol = t.linear.max(1.0e-9 * extent);
        boundary_curves.extend(implicit_window_border_curves(
            imp, ps, imp_window, window_tol,
        ));
    }
    let singular = implicit_singular_points(imp);
    if !singular.is_empty() {
        let tol_pole = tol_seed.max(1.0e-9);
        boundary_curves = boundary_curves
            .into_iter()
            .flat_map(|curve| split_curve_at_singular_points(curve, &singular, tol_pole))
            .collect();
    }
    let nat = ps.window();
    let near_coincident_border = |seed: [f64; 2]| -> bool {
        coincident_borders.iter().any(|b| {
            let (fixed, other) = if b.fixed_u {
                (seed[0], seed[1])
            } else {
                (seed[1], seed[0])
            };
            let (fixed_span, other_span) = if b.fixed_u {
                (nat.0.1 - nat.0.0, nat.1.1 - nat.1.0)
            } else {
                (nat.1.1 - nat.1.0, nat.0.1 - nat.0.0)
            };
            let tol_fixed = 1.0e-4 * fixed_span.abs().max(1.0e-12);
            let fixed_period = if b.fixed_u {
                ps.u_period()
            } else {
                ps.v_period()
            };
            let mut f = fixed;
            if let Some(p) = fixed_period {
                f += ((b.value - f) / p).round() * p;
            }
            if (f - b.value).abs() > tol_fixed {
                return false;
            }
            let tol_other = 1.0e-4 * other_span.abs().max(1.0e-12);
            let period = if b.fixed_u {
                ps.v_period()
            } else {
                ps.u_period()
            };
            let mut o = other;
            if let Some(p) = period {
                while o < b.range.0 {
                    o += p;
                }
                while o >= b.range.0 + p {
                    o -= p;
                }
            }
            o >= b.range.0 - tol_other && o <= b.range.1 + tol_other
        })
    };
    if arcs.is_empty() {
        let corners = [(su0, sv0), (su1, sv0), (su1, sv1), (su0, sv1)];
        for i in 0..4 {
            arcs.push(vec![corners[i], corners[(i + 1) % 4]]);
        }
    }
    let lines = fine_lines(ps, sample_win);
    let most = lines.iter().flatten().map(Vec::len).max().unwrap_or(0);
    let resample_arc = |arc: &[(f64, f64)]| -> Vec<(f64, f64)> {
        if arc.len() < 2 {
            return arc.to_vec();
        }
        let samples = arc.len().max(100).max(most);
        let mut lengths = Vec::with_capacity(arc.len() - 1);
        let mut total = 0.0;
        for w in arc.windows(2) {
            let d = ((w[1].0 - w[0].0).powi(2) + (w[1].1 - w[0].1).powi(2)).sqrt();
            lengths.push(d);
            total += d;
        }
        if !(total.is_finite() && total > 0.0) {
            return arc.to_vec();
        }
        let mut out = Vec::with_capacity(samples + 1);
        for k in 0..=samples {
            let target = total * k as f64 / samples as f64;
            let mut acc = 0.0;
            let mut seg = 0usize;
            while seg + 1 < lengths.len() && acc + lengths[seg] < target {
                acc += lengths[seg];
                seg += 1;
            }
            let frac = if lengths[seg] > 0.0 {
                ((target - acc) / lengths[seg]).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let a = arc[seg];
            let b = arc[seg + 1];
            out.push((a.0 + (b.0 - a.0) * frac, a.1 + (b.1 - a.1) * frac));
        }
        out
    };
    for arc in &arcs {
        let pts = with_turns(resample_arc(arc), |(u, v)| {
            implicit_value_at(&view, ps, u, v).map(|(f, _)| f)
        });
        if pts.len() < 2 {
            continue;
        }
        let vals: Vec<Option<(f64, f64)>> = pts
            .iter()
            .map(|&(u, v)| implicit_value_at(&view, ps, u, v))
            .collect();
        let all_zero = vals
            .iter()
            .all(|value| value.is_some_and(|(f, grad)| f == 0.0 || f.abs() <= tol_root * grad));
        if all_zero && vals.iter().any(Option::is_some) {
            if has_face_arcs {
                let line: Vec<Point3<f64>> = pts
                    .iter()
                    .filter_map(|&(u, v)| ps.point(u, v).ok())
                    .collect();
                if let Some(curve) = polyline_to_spline(&line) {
                    boundary_curves.push(curve);
                }
            }
            continue;
        }
        for k in 0..pts.len() {
            let Some((f, grad)) = vals[k] else {
                continue;
            };
            if !(f == 0.0 || f.abs() <= tol_root * grad) {
                continue;
            }
            let near_zero = |idx: usize| -> bool {
                vals[idx].is_some_and(|(f0, g0)| f0 == 0.0 || f0.abs() <= tol_root * g0)
            };
            let prev = k > 0 && near_zero(k - 1);
            let next = k + 1 < pts.len() && near_zero(k + 1);
            if !(prev || next) {
                let mut m = [pts[k].0, pts[k].1];
                if level_correct(&view, ps, &mut m, &win, tol_root, false) {
                    push_seed(m);
                }
            }
        }
        for k in 0..pts.len() - 1 {
            let (Some((f0, _)), Some((f1, _))) = (vals[k], vals[k + 1]) else {
                continue;
            };
            if f0 == 0.0 || f1 == 0.0 || (f0 > 0.0) == (f1 > 0.0) {
                continue;
            }
            let a = pts[k];
            let b = pts[k + 1];
            let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
            let mut flo = f0;
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                let u = a.0 + (b.0 - a.0) * mid;
                let v = a.1 + (b.1 - a.1) * mid;
                let Some((fm, _)) = implicit_value_at(&view, ps, u, v) else {
                    break;
                };
                if (fm > 0.0) == (flo > 0.0) {
                    lo = mid;
                    flo = fm;
                } else {
                    hi = mid;
                }
                if hi - lo < 1.0e-12 {
                    break;
                }
            }
            let mid = 0.5 * (lo + hi);
            let mut m = [a.0 + (b.0 - a.0) * mid, a.1 + (b.1 - a.1) * mid];
            if level_correct(&view, ps, &mut m, &win, tol_root, false) {
                push_seed(m);
            }
        }
    }
    let (nbsu, nbsv) = ps.seed_sample_counts(sample_win);
    let nbsu = nbsu.clamp(2, 50);
    let nbsv = nbsv.clamp(2, 50);
    let step_u = sample_span_u / (nbsu + 1) as f64;
    let step_v = sample_span_v / (nbsv + 1) as f64;
    let du_search = sample_span_u / (nbsu as f64 * 0.5);
    let dv_search = sample_span_v / (nbsv as f64 * 0.5);
    let toler_u = ps.u_resolution(precision::LINEAR);
    let toler_v = ps.v_resolution(precision::LINEAR);
    let mut class_tol = toler_u.max(toler_v) * 1000.0;
    class_tol = class_tol.min(du_search * 0.001).min(dv_search * 0.001);
    let umin = su0 + du_search * 0.01;
    let umax = su1 - du_search * 0.01;
    let vmin = sv0 + dv_search * 0.01;
    let vmax = sv1 - dv_search * 0.01;
    let mut samples = Vec::with_capacity(nbsu * nbsv + 12);
    for index in 1..=nbsu * nbsv {
        let iv = 1 + index / nbsu;
        let iu = 1 + index - (iv - 1) * nbsu;
        samples.push([su0 + iu as f64 * step_u, sv0 + iv as f64 * step_v]);
    }
    let corners = [
        (umin + du_search * 0.02, vmin + dv_search * 0.02),
        (umax - du_search * 0.02, vmin + dv_search * 0.02),
        (umin + du_search * 0.02, vmax - dv_search * 0.02),
        (umax - du_search * 0.02, vmax - dv_search * 0.02),
        (umin + du_search * 0.02, vmin + dv_search * 0.02),
        (umax - du_search * 0.02, vmin + dv_search * 0.02),
        (umin + du_search * 0.02, vmax - dv_search * 0.02),
        (umax - du_search * 0.02, vmax - dv_search * 0.02),
        (umin + du_search * 0.005, vmin + dv_search * 0.005),
        (umax - du_search * 0.005, vmin + dv_search * 0.005),
        (umin + du_search * 0.005, vmax - dv_search * 0.005),
        (umax - du_search * 0.005, vmax - dv_search * 0.005),
    ];
    for (cu, cv) in corners {
        samples.push([cu, cv]);
    }
    for sample in samples {
        let [u, v] = sample;
        if ps.is_singular(u, v) {
            continue;
        }
        let lu0 = (u - du_search).max(umin);
        let lu1 = (u + du_search).min(umax);
        let lv0 = (v - dv_search).max(vmin);
        let lv1 = (v + dv_search).min(vmax);
        if lu1 <= lu0 || lv1 <= lv0 {
            continue;
        }
        let Some((f, _, _, _, _, _)) = level(&view, ps, u, v) else {
            continue;
        };
        if let (Ok(p1), Ok(p2)) = (ps.point(lu0, lv0), ps.point(lu1, lv1)) {
            let d2 = (p1 - p2).norm_squared();
            if f * f > 3.0 * d2 {
                continue;
            }
        }
        let mut m = [u, v];
        let local = ((lu0, lu1), (lv0, lv1));
        if !level_correct_in_box(&view, ps, &mut m, &local, tol_root) {
            continue;
        }
        if !ps.contains_domain_uv(m[0], m[1], class_tol) {
            continue;
        }
        if level_normal_sine(&view, ps, m[0], m[1]).is_none_or(|sine| sine >= TANGENT_SIN) {
            push_seed(m);
        }
    }
    for [a, b] in lines
        .iter()
        .flat_map(|lines| sign_changes(&view, ps, lines))
    {
        let mut m = between(&view, ps, a, b);
        if level_correct(&view, ps, &mut m, &win, tol_root, false)
            && ps.contains_domain_uv(m[0], m[1], class_tol)
            && level_normal_sine(&view, ps, m[0], m[1]).is_none_or(|sine| sine >= TANGENT_SIN)
        {
            push_seed(m);
        }
    }
    // Where the surface closes on itself without saying so, the section goes on
    // from the other side of the seam.
    let images: Vec<[f64; 2]> = seeds
        .iter()
        .flat_map(|&seed| seam_images(ps, seed, tol_point))
        .collect();
    for image in images {
        if seeds
            .iter()
            .all(|q| (q[0] - image[0]).abs() > seed_du || (q[1] - image[1]).abs() > seed_dv)
        {
            seeds.push(image);
        }
    }
    if seeds.is_empty() && boundary_curves.is_empty() {
        return Ok(SurfacePairResult::Empty);
    }
    // -- Walk both directions from every unused seed. The step control is
    // the reference's deflection walk: chord/tangent angle gates, a sag
    // (deflection) budget on the chord, a confused-point crawl, and a
    // step-collapse stop at the surface's own parameter resolutions (the
    // walking tier of docs/tech-selection.md §31; the control's shape is
    // the reference implementation's, provenance in §33).
    const COS_REF_3D: f64 = 0.98; // ~11.5 deg
    const COS_REF_2D: f64 = 0.88; // ~25 deg
    const MAX_DIVISION: i32 = 60;
    // The walking budget share and the sag budget of the reference
    // intersection flow: the uv step share defaults to 1e-3, the
    // deflection to 0.1 at the intersect-command level (halved only for
    // spline-spline pairs, which this analytic-carrier tier never sees).
    let pas = 1.0e-3;
    let fleche = 0.1;

    // The outcome of one step's deflection test.
    #[derive(PartialEq, Clone, Copy)]
    enum Deflect {
        Ok,
        /// The chord vanished: the walk sits on its previous point and
        /// the next step crawls at the realized displacement's scale.
        PointConfondu,
        /// The step was too big: retry from the previous point, smaller.
        StepTooBig,
        /// The walk has come to rest: the line ends here.
        Stop,
    }

    let mut lines: Vec<Vec<Point3<f64>>> = Vec::new();
    let mut isolated: Vec<Point3<f64>> = Vec::new();
    // Per line: whether the head/tail end landed on a window boundary (a
    // hard end for splicing: the level set leaves the carrier there).
    let mut ends: Vec<(bool, bool)> = Vec::new();
    // Cached bounding boxes per line (cheap reject for the duplicate
    // checks, which otherwise rescan every walked point per step).
    let mut boxes: Vec<(Point3<f64>, Point3<f64>)> = Vec::new();
    let mut indices: Vec<LineIndex> = Vec::new();
    for seed in &seeds {
        if near_coincident_border(*seed) {
            continue;
        }
        // The duplicate-seed test rides the adaptive polyline reach; the
        // floor follows the walk's step budget (the dedup radius follows
        // the walking point spacing, so a distinct branch closer than one
        // step to an existing line is below this tier's resolution).
        let Some(seed_point) = ps.point(seed[0], seed[1]).ok() else {
            continue;
        };
        // A seed on a singular parametrization point (a pole: one surface
        // derivative vanishes — the degenerate boundary collapses to a
        // point) has no regular level-set tangent; skip it (the pole line
        // would otherwise spawn a degenerate walk that crawls along the
        // collapsed boundary).
        if let Ok((su, sv)) = ps.derivatives(seed[0], seed[1]) {
            let scale = extent.max(1.0e-12);
            if su.norm() <= 1.0e-12 * scale || sv.norm() <= 1.0e-12 * scale {
                continue;
            }
        }
        // A seed on a seam lies on the end of a line that came to the seam from
        // the other side; what counts there is the way into the surface.
        let floor = wu.max(wv) * 2.0e-3;
        if lines_hit(&lines, &indices, seed_point, floor)
            && (seam_images(ps, *seed, tol_point).is_empty()
                || way_in(&view, ps, *seed, tol_point)
                    .is_none_or(|inside| lines_hit(&lines, &indices, inside, floor)))
        {
            continue;
        }
        let mut forward = Vec::new();
        let mut backward = Vec::new();
        // A closed forward walk makes the backward pass redundant.
        let mut closed = false;
        // Whether each direction's walk ended pinned on a window edge.
        let (mut head_hard, mut tail_hard) = (false, false);
        for direction in [1.0, -1.0] {
            if direction < 0.0 && closed {
                break;
            }
            let mut hit_singular = false;
            let sink = if direction > 0.0 {
                &mut forward
            } else {
                &mut backward
            };
            sink.push(seed_point);
            // Periodic axes fold instead of clamping (the seam is
            // invisible to the evaluation, so a walk crossing it keeps
            // going); their widened edges are never boundary ends. The
            // natural window is the widened one shrunk by the periods the
            // clip added.
            // Folds and returns the period offset it applied, so the
            // displacement arithmetic downstream stays honest (a folded
            // coordinate differs from its prediction by whole periods).
            let fold = |axis: usize, x: &mut [f64; 2]| -> f64 {
                let (period, (lo, hi)) = match axis {
                    0 => (ps.u_period(), win.0),
                    _ => (ps.v_period(), win.1),
                };
                let Some(p) = period else {
                    return 0.0;
                };
                let (nat_lo, nat_hi) = (lo + p, hi - p);
                let before = x[axis];
                while x[axis] >= nat_hi {
                    x[axis] -= p;
                }
                while x[axis] < nat_lo {
                    x[axis] += p;
                }
                before - x[axis]
            };
            // The per-axis parameter tolerance at a point: the 3D
            // resolution mapped through the local first derivatives (the
            // reference surface resolutions; a plane answers the raw 3D
            // value, curved carriers divide by the derivative magnitude).
            let resolutions = |uv: &[f64; 2]| -> (f64, f64) {
                match level(&view, ps, uv[0], uv[1]) {
                    Some((_, _, _, su, sv, _)) => {
                        let nu = su.norm().max(1.0e-30);
                        let nv = sv.norm().max(1.0e-30);
                        (
                            ocad_kernel::precision::LINEAR / nu,
                            ocad_kernel::precision::LINEAR / nv,
                        )
                    }
                    None => (
                        ocad_kernel::precision::LINEAR,
                        ocad_kernel::precision::LINEAR,
                    ),
                }
            };
            // The walking direction at `uv`: the normalized UV level
            // tangent with its 3D image. Along a tangent contact the level
            // gradient vanishes and the common-zone direction comes from
            // the level gradient's rank-one Jacobian instead; `None` leaves
            // the caller to blind-step along its previous direction.
            let tangent_dir =
                |uv: &[f64; 2], prev: Option<[f64; 2]>| -> Option<([f64; 2], Vector3<f64>)> {
                    let (_, gu, gv, su, sv, grad) = level(&view, ps, uv[0], uv[1])?;
                    let n2g = grad.dot(&grad);
                    let sine = level_normal_sine(&view, ps, uv[0], uv[1])?;
                    if sine < TANGENT_SIN
                        && let Some(d2d) = level_valley_tangent(&view, ps, *uv, &win, prev)
                    {
                        let d3d = d2d[0] * su + d2d[1] * sv;
                        return Some((d2d, d3d));
                    }
                    // The tangency test rides an epsilon-angle form: the
                    // tangent components fall below the gradient scaled by
                    // 1e-16 against the surface derivatives.
                    let eps = n2g * 1.0e-16;
                    let tg = [gv, -gu];
                    if (tg[0] * tg[0] <= eps * sv.norm_squared())
                        && (tg[1] * tg[1] <= eps * su.norm_squared())
                    {
                        return None;
                    }
                    let n = (tg[0] * tg[0] + tg[1] * tg[1]).sqrt();
                    if !n.is_finite() || n <= 1.0e-30 {
                        return None;
                    }
                    let d2d = [tg[0] / n, tg[1] / n];
                    let d3d = d2d[0] * su + d2d[1] * sv;
                    Some((d2d, d3d))
                };
            let Some((mut prev_d2d, mut prev_d3d)) = tangent_dir(seed, None) else {
                continue; // a tangency point carries no branch
            };
            let mut blind_steps = 0usize;
            // First step: the walking budget shared over the direction's
            // parameter travel (pas · window over the tangent component),
            // with degenerate directions answered by the other axis.
            let (tol_u0, tol_v0) = resolutions(seed);
            let mut step = if prev_d2d[0].abs() < tol_u0 {
                pas * wv / prev_d2d[1].abs().max(1.0e-30)
            } else if prev_d2d[1].abs() < tol_v0 {
                pas * wu / prev_d2d[0].abs().max(1.0e-30)
            } else {
                pas * (wu / prev_d2d[0].abs()).min(wv / prev_d2d[1].abs())
            };
            // The local curvature radius caps the step so a feature much
            // narrower than the window (a tiny loop) is not stepped across.
            let mut step_cap = level_curvature_radius(&view, ps, *seed, prev_d2d, &win)
                .map_or(f64::INFINITY, |radius| 0.1 * radius);
            let small_feature = step_cap.is_finite() && step_cap < 0.01 * wu.max(wv);
            step = step.min(step_cap);
            // The confused-point cycle guard: a walk sitting on its own
            // previous point ten times over is a rest, not a branch.
            let mut confused_cycles = 0i32;
            let mut uv = *seed;
            // Continuous parameter offset from the seed (unfolded): the
            // closure test's coordinates.
            let mut rel = [0.0f64, 0.0f64];
            let mut last_p = seed_point;
            let mut status_prev = Deflect::Ok;
            let mut nb_division = 0i32;
            for _ in 0..100_000 {
                // Cadrage: the prediction, folded on periodic axes and
                // clamped into the window elsewhere. A clamped axis pins
                // the step to the border (the walk slides along it); a
                // periodic axis never counts as a boundary.
                let mut cand = [
                    uv[0] + direction * step * prev_d2d[0],
                    uv[1] + direction * step * prev_d2d[1],
                ];
                let (fold_u, fold_v) = (fold(0, &mut cand), fold(1, &mut cand));
                // A prediction reaching the border by a step that merely
                // stays on it (the level set runs along the window edge)
                // is not a frame exit: only a step crossing beyond the
                // border ends the walk there (the reference snaps points
                // within the parameter rounding unit of the border and
                // continues along it).
                let eps_u = ocad_kernel::precision::eps_of((win.0.1 - win.0.0).abs());
                let eps_v = ocad_kernel::precision::eps_of((win.1.1 - win.1.0).abs());
                let cadre_u = ps.u_period().is_none()
                    && (cand[0] < win.0.0 - eps_u || cand[0] > win.0.1 + eps_u);
                let cadre_v = ps.v_period().is_none()
                    && (cand[1] < win.1.0 - eps_v || cand[1] > win.1.1 + eps_v);
                cand[0] = cand[0].clamp(win.0.0, win.0.1);
                cand[1] = cand[1].clamp(win.1.0, win.1.1);
                if !level_correct(&view, ps, &mut cand, &win, tol_point, small_feature) {
                    step *= 0.5;
                    let (tu, tv) = resolutions(&uv);
                    if step * prev_d2d[0].abs() <= tu && step * prev_d2d[1].abs() <= tv {
                        break; // the step collapsed onto the resolution
                    }
                    continue;
                }
                let (du, dv) = (cand[0] + fold_u - uv[0], cand[1] + fold_v - uv[1]);
                let duv = du * du + dv * dv;
                let Ok(p) = ps.point(cand[0], cand[1]) else {
                    break;
                };
                if ps.is_singular(cand[0], cand[1]) {
                    sink.push(p);
                    hit_singular = true;
                    break;
                }
                // A near-vanishing restricted gradient on a crossing branch
                // means the walk is entering the point tolerance band around
                // a degenerate critical point (a cusp or node of the level
                // set). Refine the critical point and end the line exactly
                // there so the loose level gate cannot carry the walk across
                // the band onto the other branch.
                if let Some((_, gu, gv, su, sv, grad)) = level(&view, ps, cand[0], cand[1]) {
                    let g2 = gu * gu + gv * gv;
                    let scale = grad.norm() * su.norm().max(sv.norm()).max(1.0e-300);
                    let near_critical = scale > 0.0
                        && g2.sqrt() < 1.0e-3 * scale
                        && level_normal_sine(&view, ps, cand[0], cand[1])
                            .is_some_and(|s| s >= TANGENT_SIN);
                    if near_critical
                        && let Some(uvt) = refine_level_critical(&view, ps, cand, &win)
                        && level(&view, ps, uvt[0], uvt[1]).is_some_and(|(f, _, _, _, _, grad)| {
                            level_ok(f, &grad, tol_point.max(1.0e-9))
                        })
                        && level_gradient_jacobian(&view, ps, uvt, &win, true).is_some_and(
                            |(jac, _)| {
                                let tr = jac[0][0] + jac[1][1];
                                let det = jac[0][0] * jac[1][1] - jac[0][1] * jac[1][0];
                                tr.abs() > 1.0e-12 && det.abs() <= 1.0e-6 * tr * tr
                            },
                        )
                        && {
                            // A degenerate extremum of a crossing level set
                            // (a cusp) has both signs around it; a tangent
                            // contact valley keeps one sign throughout.
                            let h = 1.0e-3 * wu.max(wv);
                            let mut pos = false;
                            let mut neg = false;
                            for d in [[h, 0.0], [-h, 0.0], [0.0, h], [0.0, -h]] {
                                let q = [uvt[0] + d[0], uvt[1] + d[1]];
                                if let Some((f, ..)) = level(&view, ps, q[0], q[1]) {
                                    if f > 0.0 {
                                        pos = true;
                                    }
                                    if f < 0.0 {
                                        neg = true;
                                    }
                                }
                            }
                            pos && neg
                        }
                        && let Ok(pt) = ps.point(uvt[0], uvt[1])
                        && (pt - p).norm() <= 1.0e-3 * extent.max(1.0)
                    {
                        sink.push(pt);
                        uv = uvt;
                        hit_singular = true;
                        break;
                    }
                }
                let chord = p - last_p;
                let norme = chord.norm_squared();

                // The deflection test on this step (the reference's
                // TestDeflection): angle gates, the sag budget, the
                // confused-point crawl.
                let heading = match tangent_dir(&cand, Some(prev_d2d)) {
                    Some(h) => {
                        blind_steps = 0;
                        Some(h)
                    }
                    None if blind_steps < 4 && sink.len() > 1 => {
                        blind_steps += 1;
                        Some((prev_d2d, prev_d3d))
                    }
                    None => None,
                };
                let Some((cur_d2d, cur_d3d)) = heading else {
                    // The restricted level gradient vanished: the walk
                    // reached a tangency (or a singular point) of the two
                    // carriers. Refine the critical point and end the line
                    // exactly there with a hard end, so the branches that
                    // meet there are not spliced through a numerical gap.
                    let refined = refine_level_critical(&view, ps, cand, &win)
                        .filter(|uvt| {
                            level(&view, ps, uvt[0], uvt[1]).is_some_and(|(f, _, _, _, _, grad)| {
                                level_ok(f, &grad, tol_point.max(1.0e-9))
                            })
                        })
                        .and_then(|uvt| ps.point(uvt[0], uvt[1]).ok().map(|pt| (uvt, pt)));
                    if let Some((uvt, pt)) = refined {
                        uv = uvt;
                        sink.push(pt);
                        hit_singular = true;
                    } else {
                        sink.push(p);
                    }
                    break; // walked into a tangency: the line ends here
                };
                let mut status = Deflect::Ok;
                if (norme <= 4.0 * ocad_kernel::precision::SQUARE_LINEAR)
                    && (duv
                        <= ocad_kernel::precision::PARAMETER * ocad_kernel::precision::PARAMETER
                        || status_prev != Deflect::Ok)
                {
                    // Confused point: the chord vanished. The next step
                    // crawls along the direction at the realized
                    // displacement's scale, bounded by the remaining
                    // window budget.
                    status = Deflect::PointConfondu;
                    if status_prev == Deflect::StepTooBig {
                        status = Deflect::Stop;
                    }
                } else {
                    let cosi = chord.dot(&prev_d3d);
                    let mut cosi2 = 0.0;
                    if cosi * direction >= 0.0 {
                        let denom = prev_d3d.norm_squared() * norme;
                        if denom > 0.0 {
                            cosi2 = cosi * cosi / denom;
                        }
                    }
                    if cosi2 < COS_REF_3D {
                        step /= 2.0;
                        let (tu, tv) = resolutions(&uv);
                        status = if step * prev_d2d[0].abs() < tu && step * prev_d2d[1].abs() < tv {
                            Deflect::Stop
                        } else {
                            Deflect::StepTooBig
                        };
                    }
                }
                if status == Deflect::Ok || status == Deflect::PointConfondu {
                    // A step that stays at the previous point in 2D is a
                    // rest, whatever the 3D chord does: the tolerance is
                    // the parameter resolution, narrowed by a tenth of
                    // the step's own reach where that is tighter.
                    let (tu, tv) = resolutions(&uv);
                    let reach_u = 0.1 * (step * prev_d2d[0].abs());
                    let reach_v = 0.1 * (step * prev_d2d[1].abs());
                    let a_tol_u = if reach_u > 0.0 { tu.min(reach_u) } else { tu };
                    let a_tol_v = if reach_v > 0.0 { tv.min(reach_v) } else { tv };
                    if du.abs() < a_tol_u && dv.abs() < a_tol_v {
                        status = Deflect::Stop;
                    }
                    let cosi2d = direction * (du * prev_d2d[0] + dv * prev_d2d[1]);
                    if cosi2d < 0.0 && status == Deflect::PointConfondu {
                        status = Deflect::Stop; // stepping backwards: rest
                    }
                }
                if status == Deflect::Stop {
                    // The step was rejected: the line ends at the last
                    // accepted point (the reference's ArretSurPoint precedents).
                    break;
                }
                if status == Deflect::StepTooBig {
                    // Retry from the previous point with the halved step.
                    status_prev = Deflect::StepTooBig;
                    continue;
                }
                // The angle gates against the NEW tangent and the sag
                // budget, then the push. (nb_division bounds the
                // consecutive halvings so a pathological stretch cannot
                // grind the walk to a halt silently.)
                let cosi2d = direction * (du * prev_d2d[0] + dv * prev_d2d[1]);
                if nb_division < MAX_DIVISION && status != Deflect::PointConfondu {
                    let mut halve = false;
                    if duv > 0.0 {
                        let c2 = cosi2d * cosi2d / duv;
                        if c2 < COS_REF_2D || cosi2d < 0.0 {
                            halve = true;
                        }
                    }
                    if !halve {
                        let c3 = chord.dot(&cur_d3d);
                        let denom = cur_d3d.norm_squared() * norme;
                        if denom > 0.0 && c3 * c3 / denom < COS_REF_3D {
                            halve = true;
                        }
                    }
                    if !halve && duv > 0.0 {
                        let c2 = du * cur_d2d[0] + dv * cur_d2d[1];
                        if c2 * c2 / duv < COS_REF_2D
                            || cur_d2d[0] * prev_d2d[0] + cur_d2d[1] * prev_d2d[1] < 0.0
                        {
                            halve = true;
                        }
                    }
                    if halve {
                        step /= 2.0;
                        nb_division += 1;
                        let (tu, tv) = resolutions(&uv);
                        if step * prev_d2d[0].abs() < tu && step * prev_d2d[1].abs() < tv {
                            break;
                        }
                        continue;
                    }
                }
                // The sag (deflection) budget: the chord's deviation from
                // the tangent turn, scaled off the reference's sag form.
                let n1 = prev_d3d / prev_d3d.norm().max(1.0e-30);
                let n2 = cur_d3d / cur_d3d.norm().max(1.0e-30);
                let sag = (n1 - n2).norm_squared() * norme / 64.0;
                // The next step from the realized displacement, bounded by
                // the remaining window budget per axis.
                let grow = |du: f64, dv: f64| -> f64 {
                    let (tu, tv) = resolutions(&uv);
                    let (d2x, d2y) = (cur_d2d[0].abs(), cur_d2d[1].abs());
                    let step_u = (1.5 * du).abs().min(pas * wu);
                    let step_v = (1.5 * dv).abs().min(pas * wv);
                    let next = if d2x < tu {
                        step_v / d2y.max(1.0e-30)
                    } else if d2y < tv {
                        step_u / d2x.max(1.0e-30)
                    } else {
                        (step_u / d2x).min(step_v / d2y)
                    };
                    next.min(step_cap)
                };
                if status == Deflect::PointConfondu {
                    // The confused-point crawl: the next step rides the
                    // realized displacement (1.5x), bounded by the window.
                    step = grow(du, dv);
                } else if sag > fleche * fleche {
                    // The sagitta overshot the budget: reject the step and
                    // retry smaller from the same point.
                    step /= 2.0;
                    let (tu, tv) = resolutions(&uv);
                    if step * prev_d2d[0].abs() < tu && step * prev_d2d[1].abs() < tv {
                        break;
                    }
                    status_prev = Deflect::StepTooBig;
                    continue;
                } else if sag <= 0.25 * fleche * fleche {
                    step = grow(du, dv);
                } else {
                    step = step.min(grow(du, dv));
                }
                // Closed-loop detection (the reference's TestArretPassage):
                // the step segment crosses the walk's own seed in the
                // parameter plane — (seed - prev) . (seed - cand) < 0 (the
                // reference's Dup*UV1mUtest + Dvp*UV2mVtest < 0), or the
                // candidate lands within the parameter tolerances of the
                // seed. The relative coordinates accumulate the continuous
                // increments `du`/`dv` (the folded step deltas), so a
                // periodic axis wraps without the sign flip a per-point
                // modular fold would fake at the half period. The old 3D
                // proximity test (dist < 2 fleche after 8 points) mis-fired
                // on every slow walk.
                //
                // The straddle arm carries the reference's reach gates
                // (TestArretPassage's DD1/DD2 <= DDD) and its
                // anisotropy-scaled dot (Dv*Dvp scaled by tolu/tolv): the
                // seed must lie within this step's own span AND count as
                // crossed at the parameters' own resolution scales. A
                // plain dot fakes a closure on a hairpin's second leg —
                // its u runs back under the walk's cumulative
                // displacement while a whole leg-width away in v, which
                // the scaled dot weighs at the v resolution and rejects
                // (bug29994's 0.286 of retrace).
                if sink.len() > 8 {
                    let rel_cur = [rel[0] + du, rel[1] + dv];
                    // The seed's lattice copies (periodic axes wrap by the
                    // period): pick the copy nearest the step's end so the
                    // segment is tested against the right datum.
                    let k0 = ps
                        .u_period()
                        .map(|per| (rel_cur[0] / per).round())
                        .unwrap_or(0.0);
                    let k1 = ps
                        .v_period()
                        .map(|per| (rel_cur[1] / per).round())
                        .unwrap_or(0.0);
                    let p0 = ps.u_period().unwrap_or(0.0);
                    let p1 = ps.v_period().unwrap_or(0.0);
                    let (du_prev, dv_prev) = (rel[0] - k0 * p0, rel[1] - k1 * p1);
                    let (du_cur, dv_cur) = (rel_cur[0] - k0 * p0, rel_cur[1] - k1 * p1);
                    let (tolu, tolv) = resolutions(&uv);
                    let dd1 = du_cur * du_cur + dv_cur * dv_cur;
                    let dd2 = du_prev * du_prev + dv_prev * dv_prev;
                    let scale = (tolu / tolv).clamp(1.0e-12, 1.0e12);
                    let land_u = tolu.min(0.5 * step);
                    let land_v = tolv.min(0.5 * step);
                    if (du_prev * du_cur + dv_prev * dv_cur * scale < 0.0
                        && dd1 <= duv
                        && dd2 <= duv)
                        || (du_cur.abs() < land_u && dv_cur.abs() < land_v)
                    {
                        closed = true;
                        sink.push(seed_point);
                        break;
                    }
                }
                if cadre_u || cadre_v {
                    // The prediction crossed the frame and the solve
                    // landed pinned on it: the level set leaves the
                    // carrier there. When the landing sits on a vanishing
                    // level gradient (a tangency at the window edge), the
                    // solve moved along the edge to the tolerance floor;
                    // refine the critical point so the line ends on the
                    // exact tangency instead of a boundary drift.
                    let near_critical = level(&view, ps, cand[0], cand[1]).is_some_and(
                        |(_, gu, gv, su, sv, grad)| {
                            let scale =
                                grad.norm_squared() * su.norm_squared().max(sv.norm_squared());
                            gu * gu + gv * gv <= 1.0e-6 * scale
                        },
                    );
                    let mut landing = (cand, p);
                    if near_critical
                        && let Some(uvt) =
                            refine_level_critical(&view, ps, cand, &win).filter(|uvt| {
                                level(&view, ps, uvt[0], uvt[1]).is_some_and(
                                    |(f, _, _, _, _, grad)| {
                                        level_ok(f, &grad, tol_point.max(1.0e-9))
                                    },
                                )
                            })
                        && let Ok(pt) = ps.point(uvt[0], uvt[1])
                        && (pt - p).norm() <= 1.0e-3 * extent.max(1.0)
                    {
                        landing = (uvt, pt);
                        hit_singular = true;
                    }
                    // The correction moves both parameters, so it leaves the
                    // border it was pinned to: find the crossing on it.
                    if !hit_singular
                        && cadre_u != cadre_v
                        && let Some(on) = level_on_border(&view, ps, cand, cadre_u, &win, tol_point)
                        && let Ok(pt) = ps.point(on[0], on[1])
                        && (pt - p).norm() <= chord.norm()
                    {
                        landing = (on, pt);
                    }
                    sink.push(landing.1);
                    uv = landing.0;
                    break;
                }
                sink.push(p);
                uv = cand;
                rel[0] += du;
                rel[1] += dv;
                prev_d2d = cur_d2d;
                prev_d3d = cur_d3d;
                if sink.len() % 16 == 0
                    && let Some(radius) = level_curvature_radius(&view, ps, cand, cur_d2d, &win)
                {
                    step_cap = 0.1 * radius;
                }
                last_p = p;
                status_prev = status;
                if status == Deflect::PointConfondu {
                    confused_cycles += 1;
                } else {
                    confused_cycles = 0;
                }
                if confused_cycles > 10 {
                    break;
                }
            }
            // A walk that stops at a singular point of the implicit
            // carrier (a cone apex) lands within the walk resolution of
            // it; pin the endpoint exactly and mark the end hard so the
            // splicer does not join the branches meeting there.
            let mut end_singular = false;
            if let Some(a) = apex
                && sink.len() > 1
                && let Some(last) = sink.last_mut()
                && (*last - a).norm() <= 1.0e-7 * extent.max(1.0)
            {
                *last = a;
                end_singular = true;
            }
            // A walk that rests pinned on a non-periodic window edge
            // leaves the carrier beyond it: that end is hard for splicing.
            let bound_end = hit_singular
                || end_singular
                || (ps.u_period().is_none() && (uv[0] <= win.0.0 || uv[0] >= win.0.1))
                || (ps.v_period().is_none() && (uv[1] <= win.1.0 || uv[1] >= win.1.1));
            if direction > 0.0 {
                tail_hard = bound_end;
            } else {
                head_hard = bound_end;
            }
        }
        backward.reverse();
        backward.append(&mut forward);
        // Hygiene: collapse near-duplicate consecutive points (3D confusion
        // distance — parameter spans are not geometric scales), then trim
        // the retrace at the first return to the start (the implicit tier's
        // closed-loop post-processing).
        let mut line: Vec<Point3<f64>> = Vec::with_capacity(backward.len());
        for p in &backward {
            if line
                .last()
                .is_none_or(|q| (q - *p).norm() > ocad_kernel::precision::LINEAR)
            {
                line.push(*p);
            }
        }
        // The reference boundary-split: a curve crossing the implicit
        // carrier's angular seam is cut there into separate pieces (a
        // closed loop wrapping the axis yields two arcs sharing the seam
        // and its seed). The seam ends are hard so stitching cannot merge
        // the pieces back.
        let cuts = implicit_seam_cuts(imp, &line);
        if cuts.is_empty() {
            if polyline_to_spline(&line).is_some() {
                boxes.push(polyline_bbox(&line));
                indices.push(LineIndex::build(&line));
                ends.push((head_hard, tail_hard));
                lines.push(line);
            }
        } else {
            let last_idx = line.len() - 1;
            let mut start = 0usize;
            for cut in cuts.iter().copied().chain(std::iter::once(last_idx)) {
                if cut <= start {
                    continue;
                }
                let piece = line[start..=cut].to_vec();
                let piece_ends = if closed {
                    (true, true)
                } else {
                    (
                        if start == 0 { head_hard } else { true },
                        if cut == last_idx { tail_hard } else { true },
                    )
                };
                if polyline_to_spline(&piece).is_some() {
                    boxes.push(polyline_bbox(&piece));
                    indices.push(LineIndex::build(&piece));
                    ends.push(piece_ends);
                    lines.push(piece);
                }
                start = cut;
            }
        }
    }

    if let Some(known) = known {
        part_from_known(&mut lines, &mut ends, known);
    }
    stitch(&mut lines, &mut ends, extent * 5.0e-4);
    drop_covered_lines(&mut lines, &mut ends, extent * 1.0e-5);
    if lines.is_empty() && boundary_curves.is_empty() {
        // No walked branch survived: the seeds may be isolated tangent
        // touches (a definite level extremum on the implicit carrier)
        // rather than curves.
        for seed in &seeds {
            if level_normal_sine(&view, ps, seed[0], seed[1]).is_some_and(|s| s < 1.0e-5)
                && let Some(point) = isolated_level_touch(&view, ps, *seed, &win, tol_point)
                && isolated
                    .iter()
                    .all(|q| (q - point).norm() > extent * 1.0e-6)
            {
                isolated.push(point);
            }
        }
    }
    let mut curves = boundary_curves;
    if let SurfacePairResult::Curves(walked) = finish(lines) {
        curves.extend(walked);
    }
    Ok(match (curves.is_empty(), isolated.is_empty()) {
        (true, true) => SurfacePairResult::Empty,
        (false, true) => SurfacePairResult::Curves(curves),
        (true, false) => SurfacePairResult::Points(isolated),
        (false, false) => SurfacePairResult::Mixed {
            curves,
            points: isolated,
        },
    })
}

/// The walked polylines' shared epilogue: stitch touching fragments, then
/// resample each line into a chord-length spline.
fn finish(lines: Vec<Vec<Point3<f64>>>) -> SurfacePairResult {
    let curves: Vec<crate::SectionCurve> = lines
        .iter()
        .filter_map(|line| polyline_to_spline(line))
        .collect();
    match curves.len() {
        0 => SurfacePairResult::Empty,
        _ => SurfacePairResult::Curves(curves),
    }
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

/// Where two triangles cross: the middle of the stretch of their planes'
/// common line that lies in both, with its parameters on each. `None` when
/// they miss each other or are coplanar.
fn tri_tri_pair(p: &MeshTri, q: &MeshTri) -> Option<Crossing> {
    let n_p = (p.b - p.a).cross(&(p.c - p.a));
    let n_q = (q.b - q.a).cross(&(q.c - q.a));
    let line = n_p.cross(&n_q);
    if line.norm_squared() <= 1.0e-24 * n_p.norm_squared() * n_q.norm_squared() {
        return None;
    }
    // Each triangle is cut by the other's plane in a stretch of that line.
    let cut = |tri: &MeshTri, other: &MeshTri, n: &Vector3<f64>| -> Option<[Point3<f64>; 2]> {
        let corners = [tri.a, tri.b, tri.c];
        let sides = corners.map(|x| (x - other.a).dot(n));
        let mut ends = [Point3::origin(); 2];
        let mut found = 0;
        for k in 0..3 {
            let (f, g) = (sides[k], sides[(k + 1) % 3]);
            if (f > 0.0) != (g > 0.0) {
                *ends.get_mut(found)? =
                    corners[k] + (corners[(k + 1) % 3] - corners[k]) * (f / (f - g));
                found += 1;
            }
        }
        if found < 2 {
            return None;
        }
        if (ends[1] - ends[0]).dot(&line) < 0.0 {
            ends.swap(0, 1);
        }
        Some(ends)
    };
    let of_p = cut(p, q, &n_q)?;
    let of_q = cut(q, p, &n_p)?;
    let along = |x: &Point3<f64>| x.coords.dot(&line);
    let from = if along(&of_p[0]) > along(&of_q[0]) {
        of_p[0]
    } else {
        of_q[0]
    };
    let to = if along(&of_p[1]) < along(&of_q[1]) {
        of_p[1]
    } else {
        of_q[1]
    };
    if along(&from) > along(&to) {
        return None;
    }
    let middle = nalgebra::center(&from, &to);
    Some((middle, uv_in_triangle(middle, p), uv_in_triangle(middle, q)))
}

/// The parameters at a point of a triangle, by its barycentric coordinates.
fn uv_in_triangle(at: Point3<f64>, tri: &MeshTri) -> [f64; 2] {
    let v0 = tri.b - tri.a;
    let v1 = tri.c - tri.a;
    let v2 = at - tri.a;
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
    [0, 1].map(|k| alpha * tri.ua[k] + beta * tri.ub[k] + gamma * tri.uc[k])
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
/// The intersection curve's 4D tangent: the null vector of the pair's
/// Jacobian (columns `[du1, dv1, -du2, -dv2]`), i.e. the signed 3x3
/// minors — the per-surface uv tangent pairs the deflection gates compare
/// are this vector's halves (the reference's `DirectionOnS1/S2`).
fn kernel_tangent(cols: &[Vector3<f64>; 4]) -> [f64; 4] {
    let det3 = |a: Vector3<f64>, b: Vector3<f64>, c: Vector3<f64>| {
        a.x * (b.y * c.z - b.z * c.y) - a.y * (b.x * c.z - b.z * c.x)
            + a.z * (b.x * c.y - b.y * c.x)
    };
    let (c0, c1, c2, c3) = (cols[0], cols[1], cols[2], cols[3]);
    [
        det3(c1, c2, c3),
        -det3(c0, c2, c3),
        det3(c0, c1, c3),
        -det3(c0, c1, c2),
    ]
}

/// The kernel direction closest to `prev` at a near-degenerate pair: the
/// Jacobian's row space in four parameters is orthonormalized and `prev`
/// projected onto its orthogonal complement. Near a tangency the Jacobian
/// rank drops and the determinant minor vector becomes noise; the
/// continuation direction is the nearest vector in the wider kernel.
fn kernel_near(cols: &[Vector3<f64>; 4], prev: [f64; 4]) -> Option<[f64; 4]> {
    let mut basis: Vec<[f64; 4]> = Vec::with_capacity(3);
    let rows = [
        [cols[0].x, cols[1].x, cols[2].x, cols[3].x],
        [cols[0].y, cols[1].y, cols[2].y, cols[3].y],
        [cols[0].z, cols[1].z, cols[2].z, cols[3].z],
    ];
    for mut row in rows {
        let orig = row.iter().map(|x| x * x).sum::<f64>().sqrt();
        if orig <= 1.0e-30 {
            continue;
        }
        for q in &basis {
            let d: f64 = row.iter().zip(q.iter()).map(|(a, b)| a * b).sum();
            for (rk, qk) in row.iter_mut().zip(q.iter()) {
                *rk -= d * qk;
            }
        }
        let n = row.iter().map(|x| x * x).sum::<f64>().sqrt();
        if n <= orig * 1.0e-10 {
            continue;
        }
        for x in &mut row {
            *x /= n;
        }
        basis.push(row);
    }
    let mut v = prev;
    for q in &basis {
        let d: f64 = v.iter().zip(q.iter()).map(|(a, b)| a * b).sum();
        for (vk, qk) in v.iter_mut().zip(q.iter()) {
            *vk -= d * qk;
        }
    }
    let n = v.iter().map(|x| x * x).sum::<f64>().sqrt();
    if n <= 1.0e-10 {
        return None;
    }
    for x in &mut v {
        *x /= n;
    }
    Some(v)
}

/// The per-surface parameter velocities carrying the unit 3D tangent on
/// both carriers: solve `[d0 d1] (u, v) = T` for each surface separately.
/// Unlike the normalised four-parameter kernel vector, this keeps the
/// physical scale (a tangent direction lies in both tangent planes to
/// first order) and stays well conditioned where the parameter scales of
/// the two surfaces differ.
fn pair_velocity(d: &[Vector3<f64>; 4], tangent: &Vector3<f64>) -> Option<[f64; 4]> {
    let solve2 = |a: Vector3<f64>, b: Vector3<f64>| -> Option<[f64; 2]> {
        let aa = a.norm_squared();
        let ab = a.dot(&b);
        let bb = b.norm_squared();
        let det = aa * bb - ab * ab;
        if det <= aa * bb * 1.0e-24 || det <= 1.0e-300 {
            return None;
        }
        let ra = a.dot(tangent);
        let rb = b.dot(tangent);
        Some([(bb * ra - ab * rb) / det, (aa * rb - ab * ra) / det])
    };
    let v1 = solve2(d[0], d[1])?;
    let v2 = solve2(d[2], d[3])?;
    Some([v1[0], v1[1], v2[0], v2[1]])
}

/// The reference's per-parameter walking resolutions: the surface
/// resolution at the linear confusion, scaled with the parameter bounds
/// and floored at one hundred-thousandth of the walk's initial budget.
const WALK_PAS_MAX: f64 = 0.2 * 1.0e-3;

fn walk_resolutions(
    a: &dyn ParamSurface,
    b: &dyn ParamSurface,
    win_a: &Window,
    win_b: &Window,
) -> [f64; 4] {
    let r3d = precision::LINEAR;
    let windows = [win_a.0, win_a.1, win_b.0, win_b.1];
    let mut reso = [
        a.u_resolution(r3d),
        a.v_resolution(r3d),
        b.u_resolution(r3d),
        b.v_resolution(r3d),
    ];
    for k in 0..4 {
        let (lo, hi) = windows[k];
        let maxv = lo.abs().max(hi.abs());
        if maxv.is_finite() && maxv > 0.0 {
            let scaled = reso[k] * maxv;
            if scaled > reso[k] && scaled < 10.0 {
                reso[k] = scaled;
            }
        }
        let host = WALK_PAS_MAX * (hi - lo).abs();
        if host.is_finite() && host > 0.0 && reso[k] > 0.0001 * host {
            reso[k] = 0.00001 * host;
        }
    }
    reso
}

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
    /// a border value, so the walk slides along the domain border instead
    /// of stalling on it.
    fn correct(
        &self,
        x: &mut [f64; 4],
        tangent: &Vector3<f64>,
        pred: &Point3<f64>,
        tol: f64,
        frozen: Option<(usize, f64)>,
    ) -> bool {
        self.correct_bounded(x, tangent, pred, tol, frozen, None)
    }

    /// The same correction with periodic axes folding across their seam
    /// instead of clamping to the window (the closed-loop completion walk
    /// crosses the seam). `None` keeps the window-clamped behavior.
    fn correct_bounded(
        &self,
        x: &mut [f64; 4],
        tangent: &Vector3<f64>,
        pred: &Point3<f64>,
        tol: f64,
        frozen: Option<(usize, f64)>,
        fold: Option<&[Option<f64>; 4]>,
    ) -> bool {
        let gate = tol * 1.0e-4;
        for _ in 0..20 {
            let Some((pa, pb, d)) = self.eval(x) else {
                return false;
            };
            let r3 = pa.coords - pb.coords;
            let r4 = (pa - *pred).dot(tangent);
            let constrained = frozen.is_none();
            if r3.norm() <= gate && (!constrained || r4.abs() <= gate) {
                return true;
            }
            if let Some((k, value)) = frozen {
                x[k] = value;
            }
            // The 4 residual rows' coefficients per parameter (columns 2/3
            // negated: the residual is S1 − S2).
            let mut coef = [
                [d[0].x, d[1].x, -d[2].x, -d[3].x],
                [d[0].y, d[1].y, -d[2].y, -d[3].y],
                [d[0].z, d[1].z, -d[2].z, -d[3].z],
                [d[0].dot(tangent), d[1].dot(tangent), 0.0, 0.0],
            ];
            let mut res = [-r3.x, -r3.y, -r3.z, -r4];
            if frozen.is_some() {
                // A border-frozen parameter turns the solve into the three
                // coincidence equations over the remaining three unknowns:
                // the plane row belongs to the unconstrained tangent step.
                coef[3] = [0.0; 4];
                res[3] = 0.0;
            }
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
            let mut delta = [0.0f64; 4];
            if n == 4 {
                let Some(d4) = solve(&coef, &res) else {
                    return false;
                };
                delta = d4;
            } else {
                let sol: Option<Vec<f64>> = match n {
                    3 => solve(&sub3(&jtj), &[jtr[0], jtr[1], jtr[2]]).map(|d3| d3.to_vec()),
                    2 => {
                        let det = jtj[0][0] * jtj[1][1] - jtj[0][1] * jtj[1][0];
                        if det.abs() <= 1.0e-30 {
                            None
                        } else {
                            Some(vec![
                                (jtj[1][1] * jtr[0] - jtj[0][1] * jtr[1]) / det,
                                (jtj[0][0] * jtr[1] - jtj[1][0] * jtr[0]) / det,
                            ])
                        }
                    }
                    1 => {
                        let d0 = jtj[0][0];
                        if d0.abs() <= 1.0e-30 {
                            None
                        } else {
                            Some(vec![jtr[0] / d0])
                        }
                    }
                    _ => None,
                };
                let Some(sol) = sol else {
                    return false;
                };
                for (a, &i) in free.iter().enumerate() {
                    delta[i] = sol[a];
                }
            }
            for k in 0..4 {
                x[k] += delta[k];
            }
            // Clamp the parameters to their windows, folding periodic axes
            // across the seam when the caller walks a closed loop.
            self.apply_bounds(x, fold);
        }
        self.eval(x).is_some_and(|(pa, pb, _)| {
            (pa.coords - pb.coords).norm() <= gate && frozen.is_none_or(|_| true)
        })
    }

    fn clamp(&self, x: &mut [f64; 4]) {
        self.apply_bounds(x, None);
    }

    /// Window bounds for the correction: plain clamping, or folding across
    /// the seam on the periodic axes the caller lists.
    fn apply_bounds(&self, x: &mut [f64; 4], fold: Option<&[Option<f64>; 4]>) {
        let axis = |k: usize, lo: f64, hi: f64, v: &mut f64| match fold.and_then(|f| f[k]) {
            Some(period) => {
                while *v > hi {
                    *v -= period;
                }
                while *v < lo {
                    *v += period;
                }
            }
            None => {
                *v = v.clamp(lo.min(hi), hi.max(lo));
            }
        };
        axis(0, self.win_a.0.0, self.win_a.0.1, &mut x[0]);
        axis(1, self.win_a.1.0, self.win_a.1.1, &mut x[1]);
        axis(2, self.win_b.0.0, self.win_b.0.1, &mut x[2]);
        axis(3, self.win_b.1.0, self.win_b.1.1, &mut x[3]);
    }

    /// Pins the prediction's window-border overflows: clamps each axis
    /// and reports the (axis, value) pair when the prediction actually
    /// wanted to leave the window there.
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

/// Solves an approximate parameter quadruple onto the surface pair: the
/// least-norm Newton step on the 3D coincidence residual (the reference's
/// start-point solve for the underdetermined pair system), with an active
/// set for parameters sitting on a window bound (a bound parameter is
/// frozen while the remaining system is solved in the least-squares sense).
fn refine_start(joint: &Joint<'_>, x: &mut [f64; 4], tol: f64) -> bool {
    for _ in 0..40 {
        let Some((pa, pb, d)) = joint.eval(x) else {
            return false;
        };
        let r3 = pa - pb;
        if r3.norm() <= tol {
            return true;
        }
        let cols = [d[0], d[1], -d[2], -d[3]];
        let rhs_vec = Vector3::new(-r3.x, -r3.y, -r3.z);
        let mut frozen = [false; 4];
        let mut candidate = *x;
        for _ in 0..5 {
            let free: Vec<usize> = (0..4).filter(|&k| !frozen[k]).collect();
            if free.is_empty() {
                return false;
            }
            let mut delta = [0.0f64; 4];
            if free.len() == 4 {
                // Underdetermined: the minimum-norm step.
                let mut gram = [[0.0f64; 3]; 3];
                for i in 0..3 {
                    for j in 0..3 {
                        gram[i][j] = cols.iter().map(|c| c[i] * c[j]).sum();
                    }
                }
                let Some(y) = solve(&gram, &[rhs_vec.x, rhs_vec.y, rhs_vec.z]) else {
                    return false;
                };
                let y = Vector3::new(y[0], y[1], y[2]);
                for k in 0..4 {
                    delta[k] = cols[k].dot(&y);
                }
            } else {
                // Bound parameters frozen: square/overdetermined least
                // squares over the free columns.
                let n = free.len();
                let mut jtj = [[0.0f64; 4]; 4];
                let mut jtr = [0.0f64; 4];
                for (a, &i) in free.iter().enumerate() {
                    for (b, &j) in free.iter().enumerate() {
                        jtj[a][b] = cols[i].dot(&cols[j]);
                    }
                    jtr[a] = cols[i].dot(&rhs_vec);
                }
                let sol = if n == 3 {
                    solve(&sub3(&jtj), &[jtr[0], jtr[1], jtr[2]]).map(|v| [v[0], v[1], v[2], 0.0])
                } else if n == 2 {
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
                } else if n == 1 {
                    let d0 = jtj[0][0];
                    if d0.abs() <= 1.0e-30 {
                        None
                    } else {
                        Some([jtr[0] / d0, 0.0, 0.0, 0.0])
                    }
                } else {
                    None
                };
                let Some(sol) = sol else {
                    return false;
                };
                for (a, &i) in free.iter().enumerate() {
                    delta[i] = sol[a];
                }
            }
            let mut raw = *x;
            for k in 0..4 {
                raw[k] += delta[k];
            }
            candidate = raw;
            joint.clamp(&mut candidate);
            let mut violated = false;
            for k in 0..4 {
                if !frozen[k] && (candidate[k] - raw[k]).abs() > 0.0 {
                    frozen[k] = true;
                    violated = true;
                }
            }
            if !violated {
                break;
            }
        }
        *x = candidate;
    }
    joint
        .eval(x)
        .is_some_and(|(pa, pb, _)| (pa - pb).norm() <= tol)
}

/// Stitches walked polylines whose endpoints touch: a resumed fragment
/// begins where a stalled branch ended, and the two are one section
/// curve. Passes until stable, bounded. `ends[k]` carries `(head, tail)`
/// hardness: an end that landed on a window boundary is a hard stop (the
/// level set leaves the carrier there), so it never joins — two arcs
/// meeting only through a geometric domain wrap stay separate pieces,
/// exactly like the reference's separate boundary-terminated lines.
fn point_segment_distance(p: Point3<f64>, a: Point3<f64>, b: Point3<f64>) -> f64 {
    let ab = b - a;
    let denom = ab.norm_squared();
    if denom <= 1.0e-300 {
        return (p - a).norm();
    }
    let t = ((p - a).dot(&ab) / denom).clamp(0.0, 1.0);
    (p - (a + ab * t)).norm()
}

fn point_polyline_distance(p: Point3<f64>, poly: &[Point3<f64>]) -> f64 {
    let mut best = f64::INFINITY;
    for seg in poly.windows(2) {
        best = best.min(point_segment_distance(p, seg[0], seg[1]));
    }
    best
}

fn polyline_length(poly: &[Point3<f64>]) -> f64 {
    poly.windows(2).map(|seg| (seg[1] - seg[0]).norm()).sum()
}

/// Truncates a closed polyline that runs out along itself and retraces its
/// way back (a folded patch edge whose parameter edge doubles back, the
/// reference's unfolded arc) at its farthest point from the start. `link`
/// is the closed-end and retrace tolerance in 3D.
fn unfold_polyline(points: Vec<Point3<f64>>, link: f64) -> Vec<Point3<f64>> {
    let n = points.len();
    if n < 5 {
        return points;
    }
    let start = points[0];
    let end = points[n - 1];
    if (start - end).norm() > link {
        return points;
    }
    let mut far = 0usize;
    let mut far_d = -1.0f64;
    for (i, p) in points.iter().enumerate() {
        let d = (p - start).norm_squared();
        if d > far_d {
            far_d = d;
            far = i;
        }
    }
    if far == 0 || far + 1 >= n {
        return points;
    }
    let out = &points[..=far];
    let back: Vec<Point3<f64>> = points[far..].iter().rev().copied().collect();
    let length = |w: &[Point3<f64>]| -> f64 { w.windows(2).map(|s| (s[1] - s[0]).norm()).sum() };
    let size = length(out);
    if size <= 1.0e-300 {
        return points;
    }
    let along = |path: &[Point3<f64>], f: f64| -> Point3<f64> {
        let mut left = f * length(path);
        for s in path.windows(2) {
            let step = (s[1] - s[0]).norm();
            if left <= step && step > 0.0 {
                let r = left / step;
                return s[0] + (s[1] - s[0]) * r;
            }
            left -= step;
        }
        path.last().copied().unwrap_or(start)
    };
    let tol = link.max(1.0e-3 * size);
    let retraces = [0.25, 0.5, 0.75]
        .iter()
        .all(|&f| (along(out, f) - along(&back, f)).norm() <= tol);
    if retraces {
        points[..=far].to_vec()
    } else {
        points
    }
}

/// Collapsed window edges (poles) of a parametric carrier: a boundary side
/// whose sampled points all collapse onto one 3D point (a sphere's pole, a
/// cone apex or a triangle patch's corner). Those points carry no regular
/// surface normal and are outside the stepping machinery.
fn surface_poles(ps: &dyn ParamSurface, win: &Window, extent: f64) -> Vec<Point3<f64>> {
    let ((u0, u1), (v0, v1)) = *win;
    if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()) {
        return Vec::new();
    }
    let collapse_tol = (extent * 1.0e-7).max(1.0e-12);
    let mut poles: Vec<Point3<f64>> = Vec::new();
    let mut sample = |a: [f64; 2], b: [f64; 2]| {
        const SAMPLES: usize = 9;
        let mut pts = Vec::with_capacity(SAMPLES);
        for k in 0..SAMPLES {
            let t = k as f64 / (SAMPLES - 1) as f64;
            let Ok(p) = ps.point(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t) else {
                return;
            };
            if !p.iter().all(|c| c.is_finite()) {
                return;
            }
            pts.push(p);
        }
        let first = pts[0];
        if pts.iter().all(|p| (*p - first).norm() <= collapse_tol) {
            let mut sum = Vector3::new(0.0, 0.0, 0.0);
            for p in &pts {
                sum += p.coords;
            }
            let mean = Point3::from(sum / SAMPLES as f64);
            if poles
                .iter()
                .all(|q| (*q - mean).norm() > collapse_tol * 4.0)
            {
                poles.push(mean);
            }
        }
    };
    if u0 != u1 {
        sample([u0, v0], [u0, v1]);
        sample([u1, v0], [u1, v1]);
    }
    if v0 != v1 {
        sample([u0, v0], [u1, v0]);
        sample([u0, v1], [u1, v1]);
    }
    poles
}

fn boundary_sides(ps: &dyn ParamSurface, win: &Window) -> Vec<Vec<Point3<f64>>> {
    let ((u0, u1), (v0, v1)) = *win;
    const SAMPLES: usize = 257;
    let mut sides = Vec::new();
    let mut sample = |a: [f64; 2], b: [f64; 2]| {
        let pts: Vec<Point3<f64>> = (0..=SAMPLES)
            .filter_map(|k| {
                let t = k as f64 / SAMPLES as f64;
                ps.point(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
                    .ok()
            })
            .collect();
        if pts.len() == SAMPLES + 1 {
            let length = polyline_length(&pts);
            let unfolded = unfold_polyline(pts, 1.0e-7 * length.max(1.0e-30));
            sides.push(unfolded);
        }
    };
    if u0.is_finite() && v0.is_finite() && v1.is_finite() && u0 != u1 {
        sample([u0, v0], [u0, v1]);
    }
    if u1.is_finite() && v0.is_finite() && v1.is_finite() && u0 != u1 {
        sample([u1, v0], [u1, v1]);
    }
    if v0.is_finite() && u0.is_finite() && u1.is_finite() && v0 != v1 {
        sample([u0, v0], [u1, v0]);
    }
    if v1.is_finite() && u0.is_finite() && u1.is_finite() && v0 != v1 {
        sample([u0, v1], [u1, v1]);
    }
    sides
}

/// A pair of parametric carriers whose intersection has no interior
/// crossing (two patches meeting along a shared boundary) yields the
/// 3D-coincident boundary curve: sample each natural window side and
/// match whole sides whose every sample lies on the other side's polyline.
fn coincident_boundary_polylines(
    a: &dyn ParamSurface,
    b: &dyn ParamSurface,
    win_a: &Window,
    win_b: &Window,
    extent: f64,
) -> Vec<Vec<Point3<f64>>> {
    let tol = 1.0e-6 * extent.max(1.0);
    let sides_a = boundary_sides(a, win_a);
    let sides_b = boundary_sides(b, win_b);
    let side_matches = |p: &[Point3<f64>], q: &[Point3<f64>]| -> bool {
        polyline_length(p) > tol
            && polyline_length(q) > tol
            && p.iter().all(|pt| point_polyline_distance(*pt, q) <= tol)
    };
    let mut found: Vec<Vec<Point3<f64>>> = Vec::new();
    let poly_close = |p: &[Point3<f64>], q: &[Point3<f64>]| -> bool {
        let stride = (p.len() / 16).max(1);
        p.iter()
            .step_by(stride)
            .all(|pt| point_polyline_distance(*pt, q) <= tol * 4.0)
    };
    for p in &sides_a {
        if sides_b.iter().any(|q| side_matches(p, q)) {
            let duplicate = found.iter().any(|f| poly_close(p, f) || poly_close(f, p));
            if !duplicate {
                found.push(p.clone());
            }
        }
    }
    for q in &sides_b {
        if sides_a.iter().any(|p| side_matches(q, p)) {
            let duplicate = found.iter().any(|f| poly_close(q, f) || poly_close(f, q));
            if !duplicate {
                found.push(q.clone());
            }
        }
    }
    // A patch side can also lie on the other carrier's interior (an ordinary
    // curve of the other surface rather than a boundary of it): project each
    // side onto the other carrier and keep the runs that land on it.
    let side_runs = |from: &dyn ParamSurface,
                     from_win: &Window,
                     onto: &dyn ParamSurface,
                     onto_win: &Window|
     -> Vec<Vec<Point3<f64>>> {
        let mut runs = Vec::new();
        // Only an exact coincidence (surface-evaluation rounding) counts:
        // a boundary grazing the other carrier near a high-order contact
        // lies within the loose boundary tolerance without being on it.
        let side_tol = 1.0e-9 * extent.max(1.0);
        let min_run = 1.0e-4 * extent.max(1.0);
        let center = [
            0.5 * (onto_win.0.0 + onto_win.0.1),
            0.5 * (onto_win.1.0 + onto_win.1.1),
        ];
        for side in boundary_sides(from, from_win) {
            if polyline_length(&side) <= min_run {
                continue;
            }
            let mut run: Vec<Point3<f64>> = Vec::new();
            let mut start_uv = center;
            for p in side {
                match project_param(onto, p, start_uv, onto_win) {
                    Some((uv, dist)) if dist <= side_tol => {
                        start_uv = uv;
                        run.push(p);
                    }
                    _ => {
                        if run.len() >= 2 && polyline_length(&run) > min_run {
                            runs.push(std::mem::take(&mut run));
                        } else {
                            run.clear();
                        }
                    }
                }
            }
            if run.len() >= 2 && polyline_length(&run) > min_run {
                runs.push(run);
            }
        }
        runs
    };
    for run in side_runs(a, win_a, b, win_b)
        .into_iter()
        .chain(side_runs(b, win_b, a, win_a))
    {
        let duplicate = found
            .iter()
            .any(|f| poly_close(&run, f) || poly_close(f, &run));
        if !duplicate {
            found.push(run);
        }
    }
    found
}

fn coincident_boundary_curves(
    a: &dyn ParamSurface,
    b: &dyn ParamSurface,
    win_a: &Window,
    win_b: &Window,
    extent: f64,
) -> Vec<crate::surface_surface::SectionCurve> {
    coincident_boundary_polylines(a, b, win_a, win_b, extent)
        .iter()
        .filter_map(|points| polyline_to_spline(points))
        .collect()
}

// ---------------------------------------------------------------------------
// Near-contact boundary hairpin fallback
// ---------------------------------------------------------------------------

/// One endpoint of two triangles' overlap segment: its parameters on both
/// carriers.
#[derive(Clone, Copy)]
struct OverlapPoint {
    uv_a: [f64; 2],
    uv_b: [f64; 2],
}

/// Uniform sampling grid of one carrier for the near-contact offset pass:
/// positions, parameters and unit normals at every grid node.
struct OffsetGrid {
    pts: Vec<Point3<f64>>,
    uv: Vec<[f64; 2]>,
    normals: Vec<Vector3<f64>>,
    nu: usize,
    nv: usize,
}

fn offset_grid(ps: &dyn ParamSurface, win: &Window, nu: usize, nv: usize) -> Option<OffsetGrid> {
    let ((u0, u1), (v0, v1)) = *win;
    if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()) {
        return None;
    }
    let mut pts = Vec::with_capacity(nu * nv);
    let mut uv = Vec::with_capacity(nu * nv);
    let mut normals = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        let u = u0 + (u1 - u0) * i as f64 / (nu - 1).max(1) as f64;
        for j in 0..nv {
            let v = v0 + (v1 - v0) * j as f64 / (nv - 1).max(1) as f64;
            let p = ps.point(u, v).ok()?;
            let (du, dv) = ps.derivatives(u, v).ok()?;
            let n = du.cross(&dv);
            let len = n.norm();
            let normal = if len > 1.0e-30 {
                n / len
            } else {
                Vector3::zeros()
            };
            pts.push(p);
            uv.push([u, v]);
            normals.push(normal);
        }
    }
    Some(OffsetGrid {
        pts,
        uv,
        normals,
        nu,
        nv,
    })
}

/// The mesh deflection of one grid: the largest distance from the carrier at
/// a triangle centroid to the triangle plane, scaled and floored the way the
/// reference sizes its offset pass.
fn offset_mesh_deflection(ps: &dyn ParamSurface, grid: &OffsetGrid) -> Option<f64> {
    let at = |i: usize, j: usize| -> usize { i * grid.nv + j };
    let mut max = 0.0f64;
    for i in 0..grid.nu.saturating_sub(1) {
        for j in 0..grid.nv.saturating_sub(1) {
            let ia = at(i, j);
            let ib = at(i + 1, j);
            let ic = at(i, j + 1);
            let id = at(i + 1, j + 1);
            let first = [
                (grid.pts[ia], grid.uv[ia]),
                (grid.pts[ib], grid.uv[ib]),
                (grid.pts[id], grid.uv[id]),
            ];
            let second = [
                (grid.pts[ia], grid.uv[ia]),
                (grid.pts[id], grid.uv[id]),
                (grid.pts[ic], grid.uv[ic]),
            ];
            for tri in [first, second] {
                let (pa, qa) = tri[0];
                let (pb, qb) = tri[1];
                let (pc, qc) = tri[2];
                let center_uv = [(qa[0] + qb[0] + qc[0]) / 3.0, (qa[1] + qb[1] + qc[1]) / 3.0];
                let s = ps.point(center_uv[0], center_uv[1]).ok()?;
                let n = (pb - pa).cross(&(pc - pa));
                let len = n.norm();
                if len <= 1.0e-30 {
                    continue;
                }
                let d = ((s - pa).dot(&n) / len).abs();
                if d > max {
                    max = d;
                }
            }
        }
    }
    Some((1.2 * max).max(1.0e-4))
}

/// Builds the triangulated evaluation mesh with every node translated along
/// its carrier normal by `sign * 1.5 * deflection`.
fn offset_mesh_tris(grid: &OffsetGrid, deflection: f64, sign: f64) -> Vec<MeshTri> {
    let at = |i: usize, j: usize| -> (Point3<f64>, [f64; 2]) {
        let idx = i * grid.nv + j;
        (
            grid.pts[idx] + grid.normals[idx] * (sign * 1.5 * deflection),
            grid.uv[idx],
        )
    };
    let mut tris = Vec::new();
    for i in 0..grid.nu.saturating_sub(1) {
        for j in 0..grid.nv.saturating_sub(1) {
            let (pa, ua) = at(i, j);
            let (pb, ub) = at(i + 1, j);
            let (pc, uc) = at(i, j + 1);
            let (pd, ud) = at(i + 1, j + 1);
            tris.push(MeshTri {
                a: pa,
                b: pb,
                c: pd,
                ua,
                ub,
                uc: ud,
            });
            tris.push(MeshTri {
                a: pa,
                b: pd,
                c: pc,
                ua,
                ub: ud,
                uc,
            });
        }
    }
    tris
}

/// Cuts one triangle by a plane, interpolating the node parameters along
/// the crossed edges; returns the two cut points.
type TriCutPoint = (Point3<f64>, [f64; 2]);
type NearCornerCandidate = (f64, [f64; 2], [f64; 2], [f64; 2]);

fn clip_triangle_plane(
    tri: &MeshTri,
    plane_origin: Point3<f64>,
    normal: &Vector3<f64>,
) -> Option<(TriCutPoint, TriCutPoint)> {
    let d = |x: Point3<f64>| (x - plane_origin).dot(normal);
    let (da, db, dc) = (d(tri.a), d(tri.b), d(tri.c));
    let mut pts: Vec<(Point3<f64>, [f64; 2])> = Vec::with_capacity(2);
    let mut edge =
        |x0: Point3<f64>, x1: Point3<f64>, f: f64, g: f64, uv0: [f64; 2], uv1: [f64; 2]| {
            if (f > 0.0) != (g > 0.0) && (f - g).abs() > 1.0e-300 {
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
        Some((pts[0], pts[1]))
    } else {
        None
    }
}

/// The overlap segment of two triangles, as the two endpoints' parameter
/// pairs on both carriers.
fn triangle_overlap_segment(p: &MeshTri, q: &MeshTri) -> Option<[OverlapPoint; 2]> {
    let n_p = (p.b - p.a).cross(&(p.c - p.a));
    let n_q = (q.b - q.a).cross(&(q.c - q.a));
    if n_p.norm_squared() <= 1.0e-60 || n_q.norm_squared() <= 1.0e-60 {
        return None;
    }
    let sp = clip_triangle_plane(p, q.a, &n_q)?;
    let sq = clip_triangle_plane(q, p.a, &n_p)?;
    let (p0, pu0) = sp.0;
    let (p1, pu1) = sp.1;
    let (q0, qu0) = sq.0;
    let (q1, qu1) = sq.1;
    let dp = p1 - p0;
    let dq = q1 - q0;
    let dir = if dp.norm_squared() >= dq.norm_squared() {
        dp
    } else {
        dq
    };
    let ax = if dir.x.abs() >= dir.y.abs() && dir.x.abs() >= dir.z.abs() {
        0
    } else if dir.y.abs() >= dir.z.abs() {
        1
    } else {
        2
    };
    let (p_lo, p_hi) = (p0[ax].min(p1[ax]), p0[ax].max(p1[ax]));
    let (q_lo, q_hi) = (q0[ax].min(q1[ax]), q0[ax].max(q1[ax]));
    let lo = p_lo.max(q_lo);
    let hi = p_hi.min(q_hi);
    let span = (p_hi - p_lo).max(q_hi - q_lo).max(1.0e-30);
    if hi < lo - 1.0e-12 * span {
        return None;
    }
    let lo = lo.min(hi);
    let hi = hi.max(lo);
    let uv_at =
        |a: Point3<f64>, b: Point3<f64>, uv0: [f64; 2], uv1: [f64; 2], val: f64| -> [f64; 2] {
            let d = b - a;
            let d2 = d.norm_squared();
            let t = if d2 <= 1.0e-60 {
                0.0
            } else if d[ax].abs() > 1.0e-30 {
                (val - a[ax]) / d[ax]
            } else {
                let mut other = 0usize;
                for k in 0..3 {
                    if d[k].abs() > d[other].abs() {
                        other = k;
                    }
                }
                if d[other].abs() > 1.0e-30 {
                    (val - a[other]) / d[other]
                } else {
                    0.0
                }
            };
            let t = t.clamp(0.0, 1.0);
            [
                uv0[0] + (uv1[0] - uv0[0]) * t,
                uv0[1] + (uv1[1] - uv0[1]) * t,
            ]
        };
    let mut out = [OverlapPoint {
        uv_a: [0.0; 2],
        uv_b: [0.0; 2],
    }; 2];
    for (slot, val) in [lo, hi].into_iter().enumerate() {
        out[slot] = OverlapPoint {
            uv_a: uv_at(p0, p1, pu0, pu1, val),
            uv_b: uv_at(q0, q1, qu0, qu1, val),
        };
    }
    Some(out)
}

/// The distance from `p` to the carrier, starting the two-parameter Newton
/// projection at `start_uv` and staying inside the walk window.
fn project_param(
    ps: &dyn ParamSurface,
    p: Point3<f64>,
    start_uv: [f64; 2],
    win: &Window,
) -> Option<([f64; 2], f64)> {
    let ((u0, u1), (v0, v1)) = *win;
    let (ulo, uhi) = (u0.min(u1), u0.max(u1));
    let (vlo, vhi) = (v0.min(v1), v0.max(v1));
    let mut u = start_uv[0].clamp(ulo, uhi);
    let mut v = start_uv[1].clamp(vlo, vhi);
    for _ in 0..40 {
        let x = ps.point(u, v).ok()?;
        let (du, dv) = ps.derivatives(u, v).ok()?;
        let r = x - p;
        let a = du.dot(&du);
        let b = du.dot(&dv);
        let c = dv.dot(&dv);
        let det = a * c - b * b;
        if det.abs() <= 1.0e-30 * a.max(c).max(1.0) {
            break;
        }
        let ru = du.dot(&r);
        let rv = dv.dot(&r);
        let step_u = (-c * ru + b * rv) / det;
        let step_v = (b * ru - a * rv) / det;
        let nu = (u + step_u).clamp(ulo, uhi);
        let nv = (v + step_v).clamp(vlo, vhi);
        let moved = (nu - u).abs() + (nv - v).abs();
        u = nu;
        v = nv;
        if moved <= 1.0e-15 {
            break;
        }
    }
    let x = ps.point(u, v).ok()?;
    Some(([u, v], (x - p).norm()))
}

fn project_distance(
    ps: &dyn ParamSurface,
    p: Point3<f64>,
    start_uv: [f64; 2],
    win: &Window,
) -> Option<f64> {
    project_param(ps, p, start_uv, win).map(|(_, distance)| distance)
}

/// Builds the thin closed hairpin from a window corner to a far point on
/// the incident boundary edge: the outbound branch follows the edge exactly
/// and the return branch stays just inside the window, so consecutive
/// interpolation nodes never coincide.
fn near_contact_hairpin(
    a: &dyn ParamSurface,
    win: &Window,
    corner: [f64; 2],
    far: [f64; 2],
    keep_u: bool,
    tol: f64,
) -> Option<crate::surface_surface::SectionCurve> {
    let ((u0, u1), (v0, v1)) = *win;
    let (ulo, uhi) = (u0.min(u1), u0.max(u1));
    let (vlo, vhi) = (v0.min(v1), v0.max(v1));
    let mid = if keep_u {
        [0.5 * (corner[0] + far[0]), corner[1]]
    } else {
        [corner[0], 0.5 * (corner[1] + far[1])]
    };
    let (du, dv) = a.derivatives(mid[0], mid[1]).ok()?;
    let fixed_speed = if keep_u { dv.norm() } else { du.norm() };
    let span_fixed = if keep_u {
        (vhi - vlo).abs()
    } else {
        (uhi - ulo).abs()
    };
    let mut delta = if fixed_speed > 1.0e-30 {
        (tol * 0.05) / fixed_speed
    } else {
        span_fixed * 1.0e-9
    };
    delta = delta.min(span_fixed * 0.1).max(span_fixed * 1.0e-12);
    let inward = if keep_u {
        let fixed = corner[1];
        if (fixed - vlo).abs() <= (fixed - vhi).abs() {
            1.0
        } else {
            -1.0
        }
    } else {
        let fixed = corner[0];
        if (fixed - ulo).abs() <= (fixed - uhi).abs() {
            1.0
        } else {
            -1.0
        }
    };
    let sample = |t: f64, off: f64| -> Option<Point3<f64>> {
        if keep_u {
            a.point(
                corner[0] + (far[0] - corner[0]) * t,
                corner[1] + inward * off,
            )
            .ok()
        } else {
            a.point(
                corner[0] + inward * off,
                corner[1] + (far[1] - corner[1]) * t,
            )
            .ok()
        }
    };
    const SEGMENTS: usize = 64;
    let mut pts: Vec<Point3<f64>> = Vec::with_capacity(2 * SEGMENTS + 1);
    for k in 0..=SEGMENTS {
        let t = k as f64 / SEGMENTS as f64;
        pts.push(sample(t, 0.0)?);
    }
    for k in 1..=SEGMENTS {
        let t = 1.0 - k as f64 / SEGMENTS as f64;
        let off = delta * (std::f64::consts::PI * t).sin();
        pts.push(sample(t, off)?);
    }
    polyline_to_spline(&pts)
}

/// The reference's near-contact corner fallback: when the evaluation meshes
/// find no transversal crossing, the offset-mesh pass intersects both
/// carriers' shifted triangulations and returns a hairpin along the window
/// boundary next to the closest interior crossing to a window corner.
fn near_contact_corner_curve(
    a: &dyn ParamSurface,
    b: &dyn ParamSurface,
    win_a: &Window,
    win_b: &Window,
    tol: f64,
) -> Option<crate::surface_surface::SectionCurve> {
    if !(a.is_spline() && b.is_spline()) {
        return None;
    }
    let (nua, nva) = a.offset_mesh_counts().unwrap_or_else(|| mesh_density(a));
    let (nub, nvb) = b.offset_mesh_counts().unwrap_or_else(|| mesh_density(b));
    let (nua, nva) = (nua.clamp(2, 40), nva.clamp(2, 40));
    let (nub, nvb) = (nub.clamp(2, 40), nvb.clamp(2, 40));
    let grid_a = offset_grid(a, win_a, nua, nva)?;
    let grid_b = offset_grid(b, win_b, nub, nvb)?;
    let defl_a = offset_mesh_deflection(a, &grid_a)?;
    let defl_b = offset_mesh_deflection(b, &grid_b)?;
    let ((ua0, ua1), (va0, va1)) = *win_a;
    let ((ub0, ub1), (vb0, vb1)) = *win_b;
    let (ual, uah) = (ua0.min(ua1), ua0.max(ua1));
    let (val, vah) = (va0.min(va1), va0.max(va1));
    let (ubl, ubh) = (ub0.min(ub1), ub0.max(ub1));
    let (vbl, vbh) = (vb0.min(vb1), vb0.max(vb1));
    let mu = ((uah - ual) * 1.0e-9).max(1.0e-12);
    let mv = ((vah - val) * 1.0e-9).max(1.0e-12);
    let mub = ((ubh - ubl) * 1.0e-9).max(1.0e-12);
    let mvb = ((vbh - vbl) * 1.0e-9).max(1.0e-12);
    let inside = |uv_a: [f64; 2], uv_b: [f64; 2]| -> bool {
        uv_a[0] > ual + mu
            && uv_a[0] < uah - mu
            && uv_a[1] > val + mv
            && uv_a[1] < vah - mv
            && uv_b[0] > ubl + mub
            && uv_b[0] < ubh - mub
            && uv_b[1] > vbl + mvb
            && uv_b[1] < vbh - mvb
    };
    let su = (uah - ual).abs().max(1.0e-30);
    let sv = (vah - val).abs().max(1.0e-30);
    let corners = [[ual, val], [ual, vah], [uah, val], [uah, vah]];
    let mut candidates: Vec<NearCornerCandidate> = Vec::new();
    for sign_a in [1.0f64, -1.0] {
        let tris_a = offset_mesh_tris(&grid_a, defl_a, sign_a);
        for sign_b in [1.0f64, -1.0] {
            let tris_b = offset_mesh_tris(&grid_b, defl_b, sign_b);
            for ta in &tris_a {
                let (alo, ahi) = ta.bbox();
                for tb in &tris_b {
                    let (blo, bhi) = tb.bbox();
                    if alo.x > bhi.x
                        || blo.x > ahi.x
                        || alo.y > bhi.y
                        || blo.y > ahi.y
                        || alo.z > bhi.z
                        || blo.z > ahi.z
                    {
                        continue;
                    }
                    let Some(pair) = triangle_overlap_segment(ta, tb) else {
                        continue;
                    };
                    for pt in pair {
                        if !inside(pt.uv_a, pt.uv_b) {
                            continue;
                        }
                        let mut best_d = f64::INFINITY;
                        let mut best_corner = corners[0];
                        for c in corners {
                            let d = (((pt.uv_a[0] - c[0]) / su).powi(2)
                                + ((pt.uv_a[1] - c[1]) / sv).powi(2))
                            .sqrt();
                            if d < best_d {
                                best_d = d;
                                best_corner = c;
                            }
                        }
                        candidates.push((best_d, pt.uv_a, pt.uv_b, best_corner));
                    }
                }
            }
        }
    }
    candidates.sort_by(|x, y| x.0.total_cmp(&y.0));
    for (_d, uv_a, uv_b, corner) in candidates {
        let du = (uv_a[0] - corner[0]).abs() / su;
        let dv = (uv_a[1] - corner[1]).abs() / sv;
        let keep_u = du <= dv;
        let far = if keep_u {
            [uv_a[0].clamp(ual, uah), corner[1]]
        } else {
            [corner[0], uv_a[1].clamp(val, vah)]
        };
        let edge_len = if keep_u {
            (far[0] - corner[0]).abs()
        } else {
            (far[1] - corner[1]).abs()
        };
        if edge_len <= su.max(sv) * 1.0e-9 {
            continue;
        }
        let Some(far_point) = a.point(far[0], far[1]).ok() else {
            continue;
        };
        let Some(dist) = project_distance(b, far_point, uv_b, win_b) else {
            continue;
        };
        if dist > tol {
            continue;
        }
        if let Some(curve) = near_contact_hairpin(a, win_a, corner, far, keep_u, tol) {
            return Some(curve);
        }
    }
    None
}

/// One produced walked piece before the spline filter.
struct WalkSegment {
    points: Vec<Point3<f64>>,
    ends: (bool, bool),
    single: bool,
}

/// One loop-gap completion request: a bridging continuation from one
/// hard stop (parameters and point) of a nearly-closed line toward the
/// other stop's point.
struct BridgeRequest {
    from_x: [f64; 4],
    from_pt: Point3<f64>,
    to_pt: Point3<f64>,
    /// Whether the gap is at the first carrier's periodic seam (the
    /// reference splits the loop there) rather than the second's.
    seam_on_first: bool,
}

/// The inclusive sub-ranges of a walked line after splitting at its deep
/// tangent minima (the normalized normal cross product below the tangent
/// gate). Without splitting the whole line is one range.
fn tangent_split_ranges(line_m: &[f64], line_len: usize, split: bool) -> Vec<(usize, usize)> {
    if line_len < 2 {
        return Vec::new();
    }
    let last = line_len - 1;
    let mut cuts = Vec::new();
    if split && line_len > 6 && line_m.len() == line_len {
        let mut i = 1usize;
        while i + 1 < line_m.len() {
            if line_m[i] < 1.0e-2 {
                let mut best = i;
                let mut j = i;
                while j + 1 < line_m.len() && line_m[j + 1] < 1.0e-2 {
                    j += 1;
                    if line_m[j] < line_m[best] {
                        best = j;
                    }
                }
                if best > 2 && best + 2 < line_len {
                    cuts.push(best);
                }
                i = j;
            }
            i += 1;
        }
    }
    let mut split_at = Vec::with_capacity(cuts.len() + 2);
    split_at.push(0);
    split_at.extend(cuts);
    if split_at.last().copied() != Some(last) {
        split_at.push(last);
    }
    split_at
        .windows(2)
        .filter_map(|pair| (pair[1] > pair[0]).then_some((pair[0], pair[1])))
        .collect()
}

/// Drops walked lines whose sampled points are all covered by another
/// walked line: duplicate walks over the same geometric branch.
fn drop_covered_lines(lines: &mut Vec<Vec<Point3<f64>>>, ends: &mut Vec<(bool, bool)>, cover: f64) {
    if lines.len() < 2 {
        return;
    }
    let indices: Vec<LineIndex> = lines.iter().map(|line| LineIndex::build(line)).collect();
    let mut drop: Vec<usize> = Vec::new();
    for k in 0..lines.len() {
        if drop.contains(&k) {
            continue;
        }
        let line_k = &lines[k];
        let length = polyline_length(line_k);
        // Another line's reach, its point spacing, takes in all of a shorter
        // line beside it.
        let in_reach = ends[k] == (true, true)
            && lines
                .iter()
                .any(|other| other.len() > line_k.len() && length <= 2.0 * mean_spacing(other));
        if line_k.len() < 4 || length <= 2.0 * cover || in_reach {
            // A sliver shorter than the coverage diameter is covered by an
            // endpoint neighborhood alone; the reference keeps those seam
            // slivers as separate section pieces.
            continue;
        }
        let stride = (line_k.len() / 128).max(1);
        let mut checked = 0usize;
        let mut covered = 0usize;
        for (i, p) in line_k.iter().enumerate() {
            if i % stride != 0 && i + 1 != line_k.len() {
                continue;
            }
            checked += 1;
            let seen = lines
                .iter()
                .zip(indices.iter())
                .enumerate()
                .any(|(j, (other, index))| {
                    j != k && !drop.contains(&j) && index.near(other, *p, cover)
                });
            if seen {
                covered += 1;
            }
        }
        if checked > 0 && covered == checked {
            drop.push(k);
        }
    }
    for k in drop.into_iter().rev() {
        lines.remove(k);
        ends.remove(k);
    }
}

fn stitch(lines: &mut Vec<Vec<Point3<f64>>>, ends: &mut Vec<(bool, bool)>, floor: f64) {
    // Resumed fragments end one absorption radius short of the stalled
    // branch they resume, so the reach exceeds the point spacing.
    let reach = |line: &Vec<Point3<f64>>| floor.max(2.5 * mean_spacing(line));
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
                let a_tail_free = !ends[i].1;
                let join_head =
                    a_tail_free && !ends[j].0 && b_start.is_some_and(|b| (b - a_end).norm() < r_j);
                let join_tail_reversed = a_tail_free
                    && !ends[j].1
                    && lines[j].last().is_some_and(|b| (b - a_end).norm() < r_j);
                if join_head || join_tail_reversed {
                    let mut tail = std::mem::take(&mut lines[j]);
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
                    // Head survives the join; the tail becomes the joined
                    // fragment's far end (its head when reversed).
                    ends[i].1 = if join_head { ends[j].1 } else { ends[j].0 };
                    drop.push(j);
                    merged = true;
                }
            }
        }
        if !merged {
            break;
        }
        let mut kept: Vec<Vec<Point3<f64>>> = Vec::with_capacity(lines.len());
        let mut kept_ends: Vec<(bool, bool)> = Vec::with_capacity(lines.len());
        for (idx, line) in lines.drain(..).enumerate() {
            if !drop.contains(&idx) {
                kept.push(line);
                kept_ends.push(ends[idx]);
            }
        }
        *lines = kept;
        *ends = kept_ends;
    }
}

/// The mean distance between consecutive polyline points (the walked
/// lines store one point per step, so this is the walk's step length).
fn mean_spacing(line: &[Point3<f64>]) -> f64 {
    if line.len() < 2 {
        return 0.0;
    }
    line.windows(2)
        .map(|seg| (seg[1] - seg[0]).norm())
        .sum::<f64>()
        / (line.len() - 1) as f64
}

/// The bounding box of a polyline (cheap reject before the segment
/// walk). An empty line yields two origin points.
fn polyline_bbox(line: &[Point3<f64>]) -> (Point3<f64>, Point3<f64>) {
    let Some(&first) = line.first() else {
        return (Point3::origin(), Point3::origin());
    };
    let mut lo = first;
    let mut hi = first;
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

#[cfg(test)]
fn near_polyline(line: &[Point3<f64>], p: Point3<f64>, floor_radius: f64) -> bool {
    let radius = floor_radius.max(0.75 * mean_spacing(line));
    let r2 = radius * radius;
    line.windows(2).any(|seg| {
        let ab = seg[1] - seg[0];
        let ap = p - seg[0];
        let t = (ab.dot(&ap) / ab.norm_squared()).clamp(0.0, 1.0);
        (seg[0] + ab * t - p).norm_squared() <= r2
    })
}

/// The segment spatial hash over one finished walked polyline (the
/// corpus scorer's `PolySet` shape): segments bucketed by their bbox
/// cells, the query scans only the cells the reach ball touches. The
/// boolean parity with the naive bbox + full polyline scan is exact —
/// the same segments, the same point-segment tests, a different visit
/// order (the near-tangent seed farms made the naive per-seed full scans
/// quadratic in the walked length).
struct LineIndex {
    /// The polyline's bbox (the cheap reject the naive path used).
    lo: Point3<f64>,
    hi: Point3<f64>,
    cell: f64,
    buckets: std::collections::BTreeMap<(i64, i64, i64), Vec<usize>>,
    /// Total segment length over indexed segments (the mean-spacing
    /// reach input).
    length_sum: f64,
    segments: usize,
}

impl LineIndex {
    fn build(line: &[Point3<f64>]) -> Self {
        let (lo, hi) = polyline_bbox(line);
        let mut length_sum = 0.0;
        for seg in line.windows(2) {
            length_sum += (seg[1] - seg[0]).norm();
        }
        let segments = line.len().saturating_sub(1);
        let spacing = if segments > 0 {
            length_sum / segments as f64
        } else {
            0.0
        };
        // The reach never exceeds max(floor, 0.75 * spacing); a cell of
        // twice the mean spacing keeps the usual query at one bucket,
        // with the bbox-span insertion covering the outliers.
        let cell = (spacing * 2.0).max(1.0e-12);
        let key = |p: Point3<f64>| -> (i64, i64, i64) {
            (
                (p.x / cell).floor() as i64,
                (p.y / cell).floor() as i64,
                (p.z / cell).floor() as i64,
            )
        };
        let mut buckets: std::collections::BTreeMap<(i64, i64, i64), Vec<usize>> =
            std::collections::BTreeMap::new();
        for (i, seg) in line.windows(2).enumerate() {
            let k0 = key(Point3::new(
                seg[0].x.min(seg[1].x),
                seg[0].y.min(seg[1].y),
                seg[0].z.min(seg[1].z),
            ));
            let k1 = key(Point3::new(
                seg[0].x.max(seg[1].x),
                seg[0].y.max(seg[1].y),
                seg[0].z.max(seg[1].z),
            ));
            for x in k0.0..=k1.0 {
                for y in k0.1..=k1.1 {
                    for z in k0.2..=k1.2 {
                        buckets.entry((x, y, z)).or_default().push(i);
                    }
                }
            }
        }
        LineIndex {
            lo,
            hi,
            cell,
            buckets,
            length_sum,
            segments,
        }
    }

    fn spacing(&self) -> f64 {
        if self.segments > 0 {
            self.length_sum / self.segments as f64
        } else {
            0.0
        }
    }

    /// The bbox reject plus the cell-hash segment scan: the same accept
    /// set as `near_bbox` + `near_polyline` over the same line (the bbox
    /// gate runs at the naive `floor * 4.0`, the scan at the naive
    /// `max(floor, 0.75 * spacing)` reach).
    fn near(&self, line: &[Point3<f64>], p: Point3<f64>, floor: f64) -> bool {
        if !near_bbox(&self.lo, &self.hi, p, floor * 4.0) {
            return false;
        }
        let radius = floor.max(0.75 * self.spacing());
        let radius2 = radius * radius;
        let span = (radius / self.cell).ceil() as i64 + 1;
        // A reach far above the cell scale degenerates the neighborhood
        // below the naive scan (span^3 cells versus a linear sweep); the
        // corpus scorer falls back the same way.
        if ((2 * span + 1) as usize)
            .checked_pow(3)
            .map(|cells| cells >= self.segments)
            .unwrap_or(true)
        {
            for seg in line.windows(2) {
                let ab = seg[1] - seg[0];
                let ap = p - seg[0];
                let t = (ab.dot(&ap) / ab.norm_squared()).clamp(0.0, 1.0);
                if (seg[0] + ab * t - p).norm_squared() <= radius2 {
                    return true;
                }
            }
            return false;
        }
        let key = |c: f64| (c / self.cell).floor() as i64;
        let (px, py, pz) = (key(p.x), key(p.y), key(p.z));
        for dx in -span..=span {
            for dy in -span..=span {
                for dz in -span..=span {
                    let Some(list) = self.buckets.get(&(px + dx, py + dy, pz + dz)) else {
                        continue;
                    };
                    for &i in list {
                        let a = line[i];
                        let b = line[i + 1];
                        let ab = b - a;
                        let ap = p - a;
                        let t = (ab.dot(&ap) / ab.norm_squared()).clamp(0.0, 1.0);
                        if (a + ab * t - p).norm_squared() <= radius2 {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }
}

/// Whether `p` touches any walked line (the duplicate-seed and merge
/// tests), over the per-line segment hashes.
fn lines_hit(
    lines: &[Vec<Point3<f64>>],
    indices: &[LineIndex],
    p: Point3<f64>,
    floor: f64,
) -> bool {
    lines
        .iter()
        .zip(indices.iter())
        .any(|(line, index)| index.near(line, p, floor))
}

/// The top-left 3×3 block of a 4×4 system.
fn sub3(m: &[[f64; 4]; 4]) -> [[f64; 3]; 3] {
    let mut out = [[0.0f64; 3]; 3];
    for (row, values) in out.iter_mut().enumerate() {
        values.copy_from_slice(&m[row][..3]);
    }
    out
}

/// Solves a small dense system by Gaussian elimination with partial
/// pivoting.
fn solve<const N: usize>(m: &[[f64; N]; N], rhs: &[f64; N]) -> Option<[f64; N]> {
    let mut a = *m;
    let mut b = *rhs;
    for col in 0..N {
        let pivot = (col..N).fold(col, |best, row| {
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
        for row in 0..N {
            if row == col {
                continue;
            }
            let f = a[row][col] / a[col][col];
            let pivot_row: [f64; N] = a[col];
            for (k, ak) in a[row].iter_mut().enumerate().skip(col) {
                *ak -= f * pivot_row[k];
            }
            b[row] -= f * b[col];
        }
    }
    Some(std::array::from_fn(|k| b[k] / a[k][k]))
}

/// Mesh sampling density per carrier kind (the reference's sampling
/// ladder: revolution/extrusion 15×15, splines knots×degree, clamped to
/// [6, 50]).
fn mesh_density(ps: &dyn ParamSurface) -> (usize, usize) {
    if let Some(counts) = ps.mesh_counts() {
        return (counts.0.max(2), counts.1.max(2));
    }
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
    march_param_pair_impl(a, b, t, None, false, None)
}

/// [`march_param_pair`] beside curves known to be part of the intersection.
pub fn march_param_pair_beside(
    a: &dyn ParamSurface,
    b: &dyn ParamSurface,
    t: &Tolerances,
    known: &dyn KnownCurves,
) -> Result<SurfacePairResult, crate::IntersectError> {
    march_param_pair_impl(a, b, t, None, false, Some(known))
}

/// The walk started from an approximate intersection parameter quadruple
/// (the reference's start-point form): the seed is solved onto the pair
/// and only the branch through it is marched.
pub fn march_param_pair_from(
    a: &dyn ParamSurface,
    b: &dyn ParamSurface,
    t: &Tolerances,
    start: [f64; 4],
) -> Result<SurfacePairResult, crate::IntersectError> {
    march_param_pair_impl(a, b, t, Some(start), false, None)
}

/// Joint walker variant that splits a walked line at exact tangency
/// points of the two carriers (the cylinder-cylinder quartic's
/// tangent-node pieces of the reference's dedicated solver).
pub(crate) fn march_param_pair_split(
    a: &dyn ParamSurface,
    b: &dyn ParamSurface,
    t: &Tolerances,
) -> Result<SurfacePairResult, crate::IntersectError> {
    march_param_pair_impl(a, b, t, None, true, None)
}

/// Normalized cross product of the two carriers' normals: zero where their
/// tangent planes coincide.
fn tangency_metric(d: &[Vector3<f64>; 4]) -> f64 {
    let n1 = d[0].cross(&d[1]);
    let n2 = d[2].cross(&d[3]);
    let denom = n1.norm() * n2.norm();
    if denom > 1.0e-300 {
        n1.cross(&n2).norm() / denom
    } else {
        0.0
    }
}

/// Residual of an exact tangency between two carrier surfaces: the 3D
/// coincidence rows plus the normalized normal cross product. Its zeros
/// are the points where the intersection curve reaches a tangent contact.
fn tangency_residual(joint: &Joint, x: &[f64; 4]) -> Option<[f64; 6]> {
    let (pa, pb, d) = joint.eval(x)?;
    let n1 = d[0].cross(&d[1]);
    let n2 = d[2].cross(&d[3]);
    let denom = n1.norm() * n2.norm();
    if denom <= 1.0e-300 {
        return None;
    }
    let c = n1.cross(&n2) / denom;
    Some([pa.x - pb.x, pa.y - pb.y, pa.z - pb.z, c.x, c.y, c.z])
}

/// Completes a walk that stalled just short of a tangent contact by solving
/// coincidence plus parallel normals from its last parameter point.
fn refine_tangency(joint: &Joint, x0: &[f64; 4]) -> Option<[f64; 4]> {
    let mut x = *x0;
    let norm2 = |r: &[f64; 6]| r.iter().map(|v| v * v).sum::<f64>();
    let mut r = tangency_residual(joint, &x)?;
    let mut res = norm2(&r);
    for _ in 0..64 {
        if res.sqrt() <= 1.0e-13 {
            return Some(x);
        }
        let mut jac = [[0.0f64; 4]; 6];
        for k in 0..4 {
            let h = 1.0e-7 * (1.0 + x[k].abs());
            let mut xp = x;
            let mut xm = x;
            xp[k] += h;
            xm[k] -= h;
            let rp = tangency_residual(joint, &xp)?;
            let rm = tangency_residual(joint, &xm)?;
            for row in 0..6 {
                jac[row][k] = (rp[row] - rm[row]) / (2.0 * h);
            }
        }
        let mut gram = [[0.0f64; 4]; 4];
        let mut rhs = [0.0f64; 4];
        for a in 0..4 {
            for b in 0..4 {
                gram[a][b] = (0..6).map(|row| jac[row][a] * jac[row][b]).sum();
            }
            rhs[a] = -(0..6).map(|row| jac[row][a] * r[row]).sum::<f64>();
        }
        // Degenerate tangency loci (a rank-deficient residual Jacobian, as
        // at a polynomial isolated touch) make the normal equations
        // singular; fall back to Levenberg-Marquardt damping.
        let trace = (0..4).map(|i| gram[i][i]).sum::<f64>();
        let mut delta = None;
        for lambda in [0.0, 1.0e-12, 1.0e-8, 1.0e-4, 1.0e-2] {
            let mut damped = gram;
            let add = lambda * trace.max(1.0e-30);
            for (i, row) in damped.iter_mut().enumerate() {
                row[i] += add;
            }
            if let Some(d) = solve(&damped, &rhs) {
                delta = Some(d);
                break;
            }
        }
        let delta = delta?;
        let mut alpha = 1.0;
        let mut accepted = false;
        for _ in 0..8 {
            let mut trial = x;
            for k in 0..4 {
                trial[k] += alpha * delta[k];
            }
            if let Some(rt) = tangency_residual(joint, &trial) {
                let nt = norm2(&rt);
                if nt < res {
                    x = trial;
                    r = rt;
                    res = nt;
                    accepted = true;
                    break;
                }
            }
            alpha *= 0.5;
        }
        if !accepted {
            break;
        }
    }
    (res.sqrt() <= 1.0e-11).then_some(x)
}

/// The tangency residual and its finite-difference Jacobian in the four
/// joint parameters. Along a tangent curve the residual is zero with a
/// one-dimensional null space (the curve's 4D parameter tangent).
fn tangency_jacobian(joint: &Joint, x: &[f64; 4]) -> Option<([[f64; 4]; 6], [f64; 6])> {
    let r = tangency_residual(joint, x)?;
    let mut jac = [[0.0f64; 4]; 6];
    for k in 0..4 {
        let h = 1.0e-7 * (1.0 + x[k].abs());
        let mut xp = *x;
        let mut xm = *x;
        xp[k] += h;
        xm[k] -= h;
        let rp = tangency_residual(joint, &xp)?;
        let rm = tangency_residual(joint, &xm)?;
        for row in 0..6 {
            jac[row][k] = (rp[row] - rm[row]) / (2.0 * h);
        }
    }
    Some((jac, r))
}

/// An isolated tangent touch of the two parametric carriers: a seed where
/// the normals are parallel and the exact tangency solve converges to a
/// point on both carriers (not a common-zone curve to walk).
fn isolated_pair_touch(joint: &Joint<'_>, seed: &[f64; 4], tol: f64) -> Option<Point3<f64>> {
    let (_, _, d) = joint.eval(seed)?;
    let n1 = d[0].cross(&d[1]);
    let n2 = d[2].cross(&d[3]);
    let denom = n1.norm() * n2.norm();
    if denom <= 1.0e-300 {
        return None;
    }
    if n1.cross(&n2).norm() / denom >= 1.0e-5 {
        return None;
    }
    let tx = refine_tangency(joint, seed)?;
    let (pa, pb, d2) = joint.eval(&tx)?;
    if (pa - pb).norm() > tol * 1.0e-3 {
        return None;
    }
    let m1 = d2[0].cross(&d2[1]);
    let m2 = d2[2].cross(&d2[3]);
    let mden = m1.norm() * m2.norm();
    if mden <= 1.0e-300 || m1.cross(&m2).norm() / mden >= TANGENT_SIN {
        return None;
    }
    Some(pa)
}

/// The 4D tangent direction of a tangent contact curve: the null vector of
/// the tangency residual Jacobian when that Jacobian has the rank-three
/// signature of a common-zone curve (the coincidence rows' rank plus the
/// normal-alignment rows' transverse constraint). `None` at a transversal
/// point or an isolated tangency without a curve direction.
fn tangency_null_direction(joint: &Joint, x: &[f64; 4]) -> Option<[f64; 4]> {
    let (jac, _) = tangency_jacobian(joint, x)?;
    let mut basis: Vec<[f64; 4]> = Vec::with_capacity(3);
    for row in jac {
        let orig = row.iter().map(|v| v * v).sum::<f64>().sqrt();
        if orig <= 1.0e-30 {
            continue;
        }
        let mut v = row;
        for q in &basis {
            let d: f64 = v.iter().zip(q.iter()).map(|(a, b)| a * b).sum();
            for (vk, qk) in v.iter_mut().zip(q.iter()) {
                *vk -= d * qk;
            }
        }
        let n = v.iter().map(|a| a * a).sum::<f64>().sqrt();
        if n <= 1.0e-7 * orig {
            continue;
        }
        for vk in &mut v {
            *vk /= n;
        }
        basis.push(v);
        if basis.len() == 4 {
            return None;
        }
    }
    if basis.len() != 3 {
        return None;
    }
    let det3 = |a: [f64; 3], b: [f64; 3], c: [f64; 3]| -> f64 {
        a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
            + a[2] * (b[0] * c[1] - b[1] * c[0])
    };
    let minor = |j: usize| -> f64 {
        let cs: Vec<usize> = (0..4).filter(|&c| c != j).collect();
        det3(
            [basis[0][cs[0]], basis[0][cs[1]], basis[0][cs[2]]],
            [basis[1][cs[0]], basis[1][cs[1]], basis[1][cs[2]]],
            [basis[2][cs[0]], basis[2][cs[1]], basis[2][cs[2]]],
        )
    };
    let mut v = [minor(0), -minor(1), minor(2), -minor(3)];
    let n = v.iter().map(|a| a * a).sum::<f64>().sqrt();
    if !n.is_finite() || n <= 1.0e-30 {
        return None;
    }
    for vk in &mut v {
        *vk /= n;
    }
    Some(v)
}

/// The 3D unit tangent along a tangent contact curve, oriented like `prev`.
fn tangency_heading(
    joint: &Joint,
    x: &[f64; 4],
    d: &[Vector3<f64>; 4],
    prev: Option<Vector3<f64>>,
) -> Option<Vector3<f64>> {
    let v = tangency_null_direction(joint, x)?;
    let mut t = d[0] * v[0] + d[1] * v[1];
    let n = t.norm();
    if !n.is_finite() || n <= 1.0e-30 {
        return None;
    }
    t /= n;
    if let Some(p) = prev
        && t.dot(&p) < 0.0
    {
        t = -t;
    }
    Some(t)
}

/// Solves the normal equations of an overdetermined parameter step over
/// the free columns of `rows` (the least-squares correction the nearly
/// rank-deficient coincidence system needs).
fn normal_step(rows: &[[f64; 4]], rhs: &[f64], free: &[usize]) -> Option<[f64; 4]> {
    let n = free.len();
    if n == 0 || n > 4 {
        return None;
    }
    let mut gram = [[0.0f64; 4]; 4];
    let mut vec = [0.0f64; 4];
    for (a, &i) in free.iter().enumerate() {
        for (b, &j) in free.iter().enumerate() {
            gram[a][b] = rows.iter().map(|row| row[i] * row[j]).sum();
        }
        vec[a] = rows
            .iter()
            .zip(rhs.iter())
            .map(|(row, rv)| row[i] * rv)
            .sum();
    }
    let sol: Option<Vec<f64>> = match n {
        4 => solve(&gram, &vec).map(|s| s.to_vec()),
        3 => solve(&sub3(&gram), &[vec[0], vec[1], vec[2]]).map(|s| s.to_vec()),
        2 => {
            let det = gram[0][0] * gram[1][1] - gram[0][1] * gram[1][0];
            if det.abs() <= 1.0e-30 {
                None
            } else {
                Some(vec![
                    (gram[1][1] * vec[0] - gram[0][1] * vec[1]) / det,
                    (gram[0][0] * vec[1] - gram[1][0] * vec[0]) / det,
                ])
            }
        }
        1 => {
            let d0 = gram[0][0];
            if d0.abs() <= 1.0e-30 {
                None
            } else {
                Some(vec![vec[0] / d0])
            }
        }
        _ => None,
    };
    let sol = sol?;
    let mut delta = [0.0f64; 4];
    for (a, &i) in free.iter().enumerate() {
        delta[i] = sol[a];
    }
    Some(delta)
}

/// The least-squares Newton correction for a point on a tangent contact
/// curve: the coincidence rows (rank deficient where the tangent planes
/// coincide), the normal-alignment rows pinning the transverse drift, and
/// the pseudo-arclength row along the curve tangent (dropped when a border
/// parameter is frozen).
fn tangent_correct(
    joint: &Joint<'_>,
    x: &mut [f64; 4],
    tangent: &Vector3<f64>,
    pred: &Point3<f64>,
    tol: f64,
    frozen: Option<(usize, f64)>,
) -> bool {
    let gate = tol * 1.0e-3;
    let tan_gate = 1.0e-8;
    for _ in 0..24 {
        let Some((pa, pb, d)) = joint.eval(x) else {
            return false;
        };
        let Some(r6) = tangency_residual(joint, x) else {
            return false;
        };
        let r3 = pa.coords - pb.coords;
        let r4 = (pa - *pred).dot(tangent);
        let cnorm = (r6[3] * r6[3] + r6[4] * r6[4] + r6[5] * r6[5]).sqrt();
        if r3.norm() <= gate && cnorm <= tan_gate && (frozen.is_some() || r4.abs() <= gate) {
            return true;
        }
        if let Some((k, value)) = frozen {
            x[k] = value;
        }
        let Some((jac, _)) = tangency_jacobian(joint, x) else {
            return false;
        };
        let mut rows = [[0.0f64; 4]; 7];
        let mut res = [0.0f64; 7];
        rows[..6].copy_from_slice(&jac);
        res[..6].copy_from_slice(&r6);
        let nrows = if frozen.is_none() {
            rows[6] = [d[0].dot(tangent), d[1].dot(tangent), 0.0, 0.0];
            res[6] = r4;
            7
        } else {
            6
        };
        let free: Vec<usize> = (0..4)
            .filter(|&i| frozen.is_none_or(|(k, _)| i != k))
            .collect();
        let neg: Vec<f64> = res[..nrows].iter().map(|v| -v).collect();
        let Some(delta) = normal_step(&rows[..nrows], &neg, &free) else {
            return false;
        };
        for k in 0..4 {
            x[k] += delta[k];
        }
        joint.apply_bounds(x, None);
    }
    let Some((pa, pb, _)) = joint.eval(x) else {
        return false;
    };
    let Some(r6) = tangency_residual(joint, x) else {
        return false;
    };
    (pa - pb).norm() <= gate && (r6[3] * r6[3] + r6[4] * r6[4] + r6[5] * r6[5]).sqrt() <= tan_gate
}

/// The closest point on a mesh triangle and its interpolated parameters.
fn closest_on_triangle(p: Point3<f64>, tri: &MeshTri) -> Option<(f64, [f64; 2])> {
    let (a, b, c) = (tri.a, tri.b, tri.c);
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(&ap);
    let d2 = ac.dot(&ap);
    let (wa, wb, wc) = if d1 <= 0.0 && d2 <= 0.0 {
        (1.0, 0.0, 0.0)
    } else {
        let bp = p - b;
        let d3 = ab.dot(&bp);
        let d4 = ac.dot(&bp);
        if d3 >= 0.0 && d4 <= d3 {
            (0.0, 1.0, 0.0)
        } else {
            let vc = d1 * d4 - d3 * d2;
            if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
                let v = d1 / (d1 - d3);
                (1.0 - v, v, 0.0)
            } else {
                let cp = p - c;
                let d5 = ab.dot(&cp);
                let d6 = ac.dot(&cp);
                if d6 >= 0.0 && d5 <= d6 {
                    (0.0, 0.0, 1.0)
                } else {
                    let vb = d5 * d2 - d1 * d6;
                    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
                        let w = d2 / (d2 - d6);
                        (1.0 - w, 0.0, w)
                    } else {
                        let va = d3 * d6 - d5 * d4;
                        if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
                            let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                            (0.0, 1.0 - w, w)
                        } else {
                            let den = va + vb + vc;
                            if den.abs() <= 1.0e-30 {
                                return None;
                            }
                            let v = vb / den;
                            let w = vc / den;
                            (1.0 - v - w, v, w)
                        }
                    }
                }
            }
        }
    };
    let q = Point3::from(a.coords * wa + b.coords * wb + c.coords * wc);
    let uv = [
        wa * tri.ua[0] + wb * tri.ub[0] + wc * tri.uc[0],
        wa * tri.ua[1] + wb * tri.ub[1] + wc * tri.uc[1],
    ];
    Some(((q - p).norm(), uv))
}

/// Solves an approximate mesh-contact point onto the tangent contact
/// locus: coincidence and normal alignment with the pseudo-arclength row
/// holding the along-curve position.
fn refine_tangent_seed(joint: &Joint<'_>, x: &mut [f64; 4], tol: f64) -> bool {
    let gate = tol * 1.0e-3;
    for _ in 0..4 {
        let Some((pa, _, d)) = joint.eval(x) else {
            return false;
        };
        let n1 = d[0].cross(&d[1]);
        let n2 = d[2].cross(&d[3]);
        let (n1n, n2n) = (n1.norm(), n2.norm());
        if n1n <= 1.0e-30 || n2n <= 1.0e-30 {
            return false;
        }
        let cross = n1.cross(&n2);
        let heading = if cross.norm() > 1.0e-12 * n1n * n2n {
            Some(cross / cross.norm())
        } else {
            tangency_null_direction(joint, x).and_then(|v| {
                let t = d[0] * v[0] + d[1] * v[1];
                let n = t.norm();
                (n > 1.0e-30).then(|| t / n)
            })
        };
        let Some(heading) = heading else {
            return false;
        };
        let pred = pa;
        if tangent_correct(joint, x, &heading, &pred, tol, None) {
            if let Some((pa2, pb2, _)) = joint.eval(x) {
                return (pa2 - pb2).norm() <= gate;
            }
        }
    }
    false
}

/// Tangent-contact seeds for a pair whose meshes touch without crossing:
/// vertices of each mesh within a fraction of the other mesh's cell scale
/// of its triangles, each solved onto the tangent locus.
#[allow(clippy::too_many_arguments)]
fn tangent_contact_seeds(
    joint: &Joint<'_>,
    a: &dyn ParamSurface,
    b: &dyn ParamSurface,
    mesh_a: &Window,
    mesh_b: &Window,
    nu_a: usize,
    nv_a: usize,
    nu_b: usize,
    nv_b: usize,
    tris_a: &[MeshTri],
    tris_b: &[MeshTri],
    tol: f64,
) -> (Vec<[f64; 4]>, Vec<Point3<f64>>) {
    let mean_diag = |tris: &[MeshTri]| -> f64 {
        let sum: f64 = tris
            .iter()
            .map(|t| {
                let (lo, hi) = t.bbox();
                (hi - lo).norm()
            })
            .sum();
        (sum / tris.len().max(1) as f64).max(1.0e-9)
    };
    let near_tol = 0.5 * mean_diag(tris_a).max(mean_diag(tris_b));
    let grid = |ps: &dyn ParamSurface,
                win: &Window,
                nu: usize,
                nv: usize|
     -> Vec<(Point3<f64>, [f64; 2])> {
        let mut pts = Vec::with_capacity(nu * nv);
        let du = (nu.saturating_sub(1)).max(1) as f64;
        let dv = (nv.saturating_sub(1)).max(1) as f64;
        for i in 0..nu {
            let u = win.0.0 + (win.0.1 - win.0.0) * i as f64 / du;
            for j in 0..nv {
                let v = win.1.0 + (win.1.1 - win.1.0) * j as f64 / dv;
                if let Ok(p) = ps.point(u, v)
                    && p.iter().all(|c| c.is_finite())
                {
                    pts.push((p, [u, v]));
                }
            }
        }
        pts
    };
    let va = grid(a, mesh_a, nu_a, nv_a);
    let vb = grid(b, mesh_b, nu_b, nv_b);
    let mut candidates: Vec<[f64; 4]> = Vec::new();
    let mut collect = |verts: &[(Point3<f64>, [f64; 2])], tris: &[MeshTri], swap: bool| {
        for (p, uv) in verts {
            let mut best: Option<(f64, [f64; 2])> = None;
            for tri in tris {
                let (lo, hi) = tri.bbox();
                if p.x < lo.x - near_tol
                    || p.x > hi.x + near_tol
                    || p.y < lo.y - near_tol
                    || p.y > hi.y + near_tol
                    || p.z < lo.z - near_tol
                    || p.z > hi.z + near_tol
                {
                    continue;
                }
                let Some((dist, uv_other)) = closest_on_triangle(*p, tri) else {
                    continue;
                };
                if dist <= near_tol && best.is_none_or(|(d, _)| dist < d) {
                    best = Some((dist, uv_other));
                }
            }
            if let Some((_, uv_other)) = best {
                let x = if swap {
                    [uv_other[0], uv_other[1], uv[0], uv[1]]
                } else {
                    [uv[0], uv[1], uv_other[0], uv_other[1]]
                };
                candidates.push(x);
            }
        }
    };
    collect(&va, tris_b, false);
    collect(&vb, tris_a, true);
    // Pre-filter and thin the raw candidates before the expensive tangency
    // solve: a mesh-contact candidate can only lie on a tangent contact if
    // the two carriers' normals are already nearly parallel there, and
    // neighbouring vertices of one contact patch yield the same solve.
    let mut thinned: Vec<([f64; 4], Point3<f64>)> = Vec::new();
    let mut touch_cands: Vec<([f64; 4], Point3<f64>)> = Vec::new();
    for mut x in candidates {
        joint.clamp(&mut x);
        let Some((pa, _, d)) = joint.eval(&x) else {
            continue;
        };
        let n1 = d[0].cross(&d[1]);
        let n2 = d[2].cross(&d[3]);
        let (n1n, n2n) = (n1.norm(), n2.norm());
        if !touch_cands
            .iter()
            .any(|(_, qp)| (*qp - pa).norm() <= near_tol * 0.4)
        {
            touch_cands.push((x, pa));
        }
        if n1n <= 1.0e-30 || n2n <= 1.0e-30 {
            continue;
        }
        if n1.cross(&n2).norm() > 0.5 * n1n * n2n {
            continue;
        }
        let duplicate = thinned.iter().any(|(q, qp)| {
            (0..4).all(|k| (q[k] - x[k]).abs() <= 1.0e-6) || (*qp - pa).norm() <= near_tol * 0.5
        });
        if !duplicate {
            thinned.push((x, pa));
        }
    }
    let mut touches: Vec<Point3<f64>> = Vec::new();
    for (x, _) in &touch_cands {
        if let Some(point) = isolated_touch_from_candidate(joint, x, tol)
            && touches
                .iter()
                .all(|q| (*q - point).norm() > near_tol * 0.25)
        {
            touches.push(point);
        }
    }
    let mut seeds: Vec<[f64; 4]> = Vec::new();
    let mut seed_pts: Vec<Point3<f64>> = Vec::new();
    for (mut x, _) in thinned {
        if refine_tangent_seed(joint, &mut x, tol)
            && let Some((pa, _, _)) = joint.eval(&x)
        {
            let duplicate = seeds.iter().zip(seed_pts.iter()).any(|(q, qp)| {
                (0..4).all(|k| (q[k] - x[k]).abs() <= 1.0e-6)
                    || (*qp - pa).norm() <= near_tol * 0.25
            });
            if !duplicate {
                seeds.push(x);
                seed_pts.push(pa);
            }
        }
    }
    (seeds, touches)
}

/// Solves a mesh-contact candidate onto the tangency locus and accepts it
/// only when the solution is an isolated touch (no tangent curve passes
/// through it): coincident points, parallel normals and a rank-four
/// tangency Jacobian inside both carriers' windows.
fn isolated_touch_from_candidate(
    joint: &Joint<'_>,
    seed: &[f64; 4],
    tol: f64,
) -> Option<Point3<f64>> {
    let tx = refine_tangency(joint, seed)?;
    let inside = (0..4).all(|k| {
        let (lo, hi) = match k {
            0 => joint.win_a.0,
            1 => joint.win_a.1,
            2 => joint.win_b.0,
            _ => joint.win_b.1,
        };
        let (lo, hi) = (lo.min(hi), lo.max(hi));
        let pad = 1.0e-9 * (hi - lo).abs().max(1.0);
        tx[k] >= lo - pad && tx[k] <= hi + pad
    });
    if !inside {
        return None;
    }
    let (pa, pb, d) = joint.eval(&tx)?;
    if (pa - pb).norm() > tol * 1.0e-3 {
        return None;
    }
    let n1 = d[0].cross(&d[1]);
    let n2 = d[2].cross(&d[3]);
    let denom = n1.norm() * n2.norm();
    if denom <= 1.0e-300 || n1.cross(&n2).norm() / denom >= TANGENT_SIN {
        return None;
    }
    // A tangent contact curve also satisfies coincidence and parallel
    // normals at every point; its tangency Jacobian keeps the curve's null
    // direction. Only a rank-deficient solve without a curve direction is
    // an isolated touch.
    if tangency_null_direction(joint, &tx).is_some() {
        return None;
    }
    Some(pa)
}

/// Records a walk endpoint: an endpoint within the dedup spacing replaces
/// the last stored point so the exact border/tangency point survives.
fn record_walk_endpoint(
    sink: &mut Vec<Point3<f64>>,
    sink_m: &mut Vec<f64>,
    sink_x: &mut Vec<[f64; 4]>,
    params: [f64; 4],
    point: Point3<f64>,
    metric_value: f64,
    snap: f64,
) {
    if let Some(last) = sink.last_mut() {
        if (*last - point).norm() <= snap {
            *last = point;
            if let Some(last_m) = sink_m.last_mut() {
                *last_m = metric_value;
            }
            if let Some(last_x) = sink_x.last_mut() {
                *last_x = params;
            }
            return;
        }
    }
    sink.push(point);
    sink_m.push(metric_value);
    sink_x.push(params);
}

/// Refines each deep tangent minimum of a walked polyline onto the exact
/// tangency point before the line is split there.
fn refine_tangent_minima(
    joint: &Joint<'_>,
    line: &mut [Point3<f64>],
    line_x: &mut [[f64; 4]],
    line_m: &mut [f64],
) {
    if line.len() < 3 || line_x.len() != line.len() || line_m.len() != line.len() {
        return;
    }
    let refine_one =
        |line: &mut [Point3<f64>], line_x: &mut [[f64; 4]], line_m: &mut [f64], idx: usize| {
            if let Some(tx) = refine_tangency(joint, &line_x[idx])
                && let Some((pt, _, d)) = joint.eval(&tx)
            {
                let refined_m = tangency_metric(&d);
                if refined_m < line_m[idx] {
                    line[idx] = pt;
                    line_x[idx] = tx;
                    line_m[idx] = refined_m;
                }
            }
        };
    let last = line.len() - 1;
    if line_m[0] < 1.0e-2 {
        refine_one(line, line_x, line_m, 0);
    }
    if line_m[last] < 1.0e-2 {
        refine_one(line, line_x, line_m, last);
    }
    let mut i = 1usize;
    while i < last {
        if line_m[i] >= 1.0e-2 {
            i += 1;
            continue;
        }
        let start = i;
        while i + 1 < last && line_m[i + 1] < 1.0e-2 {
            i += 1;
        }
        let end = i;
        let mut best = start;
        for j in start..=end {
            if line_m[j] < line_m[best] {
                best = j;
            }
        }
        refine_one(line, line_x, line_m, best);
        i = end + 1;
    }
}

/// The loop-gap completion walk (a deliberate divergence from the
/// reference recorded in tech-selection: the reference fills an open
/// line's last uncovered gap by re-seeding from its own walked points;
/// here one directed continuation from a stop point covers the gap).
/// Starting at the parameter point `start` — one hard stop of an open
/// line whose two ends nearly meet — the walk steps along the section
/// toward the opposite stop `target`, folding periodic axes across their
/// seam, and ends exactly on `target` once within `snap`. `None` — the
/// arc budget ran out, the walk stalled, or it lost the target — leaves
/// the line unchanged.
#[allow(clippy::too_many_arguments)]
fn walk_gap_bridge(
    joint: &Joint<'_>,
    periods: &[Option<f64>; 4],
    pas_init: &[f64; 4],
    fleche: f64,
    tol: f64,
    snap: f64,
    max_arc: f64,
    start: &[f64; 4],
    target: Point3<f64>,
    direction: f64,
) -> Option<Vec<Point3<f64>>> {
    let mut x = *start;
    let (pa, _, d) = joint.eval(&x)?;
    let gap0 = (pa - target).norm();
    if gap0 <= snap {
        // Already closed: nothing to bridge.
        return None;
    }
    let mut last_dist = gap0;
    let n1 = d[0].cross(&d[1]);
    let n2 = d[2].cross(&d[3]);
    let n1n = n1.norm();
    let n2n = n2.norm();
    let cross = n1.cross(&n2);
    if n1n <= 1.0e-30 || n2n <= 1.0e-30 || cross.norm() <= 1.0e-12 * n1n * n2n {
        return None;
    }
    let mut pasuv = *pas_init;
    let mut step_reso = [tol * 1.0e4; 4];
    let mut prev_t = None::<Vector3<f64>>;
    let mut piece = vec![pa];
    let mut walked = 0.0f64;
    let mut cooldown = 0usize;
    for _ in 0..30_000 {
        let (_pa, _, d) = joint.eval(&x)?;
        let n1 = d[0].cross(&d[1]);
        let n2 = d[2].cross(&d[3]);
        let n1n = n1.norm();
        let n2n = n2.norm();
        let cross = n1.cross(&n2);
        let tangent = if n1n > 1.0e-30 && n2n > 1.0e-30 && cross.norm() > 1.0e-12 * n1n * n2n {
            let mut t = cross / cross.norm();
            if let Some(pt) = prev_t {
                if t.dot(&pt) < 0.0 {
                    t = -t;
                }
            }
            t
        } else {
            return None;
        };
        prev_t = Some(tangent);
        let vel = pair_velocity(&d, &tangent)
            .unwrap_or_else(|| kernel_tangent(&[d[0], d[1], -d[2], -d[3]]));
        let vn: f64 = vel.iter().map(|v| v * v).sum::<f64>().sqrt();
        if vn <= 1.0e-30 {
            return None;
        }
        let mut h = f64::INFINITY;
        for k in 0..4 {
            if vel[k].abs() > 1.0e-30 {
                h = h.min(pasuv[k] / vel[k].abs());
            }
        }
        if !h.is_finite() {
            return None;
        }
        // The target-proportional step cap: the closing distance sets the
        // chord ceiling so the walk resolves a corner stop instead of
        // leaping across it.
        {
            let dir3d = vel[0] * d[0] + vel[1] * d[1] + vel[2] * d[2] + vel[3] * d[3];
            let speed3d = dir3d.norm();
            if speed3d > 1.0e-30 {
                let h_cap = (last_dist * 0.5) / speed3d;
                if h > h_cap {
                    h = h_cap;
                }
            }
        }
        let x_prev = x;
        let mut cand = x;
        for k in 0..4 {
            cand[k] += direction * h * vel[k];
        }
        let (pa_pred, _, _) = joint.eval(&cand)?;
        let t3 = tangent * direction;
        if !joint.correct_bounded(&mut cand, &t3, &pa_pred, tol, None, Some(periods)) {
            for p in &mut pasuv {
                *p *= 0.5;
            }
            if (0..4).all(|k| pasuv[k] < step_reso[k]) {
                return None;
            }
            continue;
        }
        let (pa_cand, _, d_cand) = joint.eval(&cand)?;
        // The target stop: within the snap of the opposite line end the
        // gap is closed and the piece ends exactly on the target. The
        // loose band bounds the final chord's sagitta against the
        // curve's own radius of curvature.
        let dist = (pa_cand - target).norm();
        if dist <= snap || dist <= gap0 * 5.0e-3 {
            piece.push(target);
            return Some(piece);
        }
        // Receding from the target: the closest approach lies between the
        // last point and this candidate; halve the step and retry from
        // the same point.
        if dist > last_dist {
            for p in &mut pasuv {
                *p *= 0.5;
            }
            if (0..4).all(|k| pasuv[k] < step_reso[k]) {
                return None;
            }
            continue;
        }
        last_dist = dist;
        let dpar = [
            cand[0] - x_prev[0],
            cand[1] - x_prev[1],
            cand[2] - x_prev[2],
            cand[3] - x_prev[3],
        ];
        let last_pt = piece.last().copied()?;
        let chord = (pa_cand - last_pt).norm();
        if chord <= 1.0e-14 {
            return None;
        }
        walked += chord;
        if walked > max_arc {
            return None;
        }
        // The deflection gates (the reference's TestDeflection): a tangent
        // flip halves with a cooldown, the sagitta band [fleche/2, fleche]
        // keeps the chord error budget.
        if cooldown > 0 {
            cooldown -= 1;
        } else {
            let tangent_cand = {
                let q1 = d_cand[0].cross(&d_cand[1]);
                let q2 = d_cand[2].cross(&d_cand[3]);
                let c = q1.cross(&q2);
                let (qn1, qn2, cn) = (q1.norm(), q2.norm(), c.norm());
                if qn1 <= 1.0e-30 || qn2 <= 1.0e-30 || cn <= 1.0e-12 * qn1 * qn2 {
                    return None;
                }
                let mut t = c / cn;
                if t.dot(&tangent) < 0.0 {
                    t = -t;
                }
                t
            };
            if tangent.dot(&tangent_cand) < 0.0 {
                for p in &mut pasuv {
                    *p *= 0.5;
                }
                cooldown = 2;
                if (0..4).all(|k| pasuv[k] < step_reso[k]) {
                    return None;
                }
                continue;
            }
            let fleche_courante = (tangent - tangent_cand).norm() * chord / 8.0;
            if fleche_courante > fleche {
                let ratio = fleche / fleche_courante;
                for p in &mut pasuv {
                    *p *= ratio;
                }
                if (0..4).all(|k| pasuv[k] < step_reso[k]) {
                    return None;
                }
                continue;
            }
        }
        for k in 0..4 {
            let speed = [d[0], d[1], d[2], d[3]][k].norm();
            step_reso[k] = tol / speed.max(1.0e-30);
        }
        // A step under its own resolution in every parameter crawls in
        // place (the reference's ArretSurPointPrecedent): the gap's far
        // stop stays out of reach, the bridge gives up.
        if (0..4).all(|k| dpar[k].abs() < step_reso[k]) {
            return None;
        }
        piece.push(pa_cand);
        x = cand;
    }
    None
}

/// Refines triangle-crossing seeds onto the surface pair: clamps into
/// the carrier windows, gates out tangent touches, and solves the pair
/// coincidence with the joint correction.
fn refine_pair_crossings(joint: &Joint<'_>, raw: &[Crossing], tol: f64, seeds: &mut Vec<[f64; 4]>) {
    for (_point, uva, uvb) in raw {
        let mut x = [uva[0], uva[1], uvb[0], uvb[1]];
        // Triangle-interpolated uvs at shared domain edges land
        // sub-tolerance outside the carrier's natural domain (a
        // ruling is both faces' bound): clamp onto the domain before
        // evaluating - the reference's solver box tolerates domain
        // +-1% instead of rejecting.
        joint.clamp(&mut x);
        // Refine the seed onto the pair (a few coincidence Newtons).
        let Some((pa, _pb, d)) = joint.eval(&x) else {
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
}

/// Where a line that stopped at `x` on a seam goes on: the same place as the
/// far side of the seam names it, and the way the walk runs from there.
/// `None` where a side of either window that is no seam stops it too.
fn past_seam(
    joint: &Joint<'_>,
    windows: &[(f64, f64); 4],
    periods: &[Option<f64>; 4],
    mut x: [f64; 4],
) -> Option<([f64; 4], f64)> {
    let mut inward = [0.0f64; 4];
    for k in 0..4 {
        let (lo, hi) = windows[k];
        let slack = 1.0e-9 * (hi - lo);
        let (at_lo, at_hi) = (x[k] - lo < slack, hi - x[k] < slack);
        if !(at_lo || at_hi) {
            continue;
        }
        periods[k].filter(|period| hi - lo >= period * (1.0 - 1.0e-9))?;
        (x[k], inward[k]) = if at_lo { (hi, -1.0) } else { (lo, 1.0) };
    }
    let (_, _, d) = joint.eval(&x)?;
    let across = d[0].cross(&d[1]).cross(&d[2].cross(&d[3]));
    let along = pair_velocity(&d, &across.try_normalize(1.0e-30)?)?;
    let enters = |way: f64| (0..4).all(|k| inward[k] == 0.0 || way * along[k] * inward[k] > 0.0);
    [1.0, -1.0]
        .into_iter()
        .find(|&way| enters(way))
        .map(|way| (x, way))
}

/// Points put between those of a line too short to carry a spline.
fn fill_short_line(
    joint: &Joint<'_>,
    line: &mut Vec<Point3<f64>>,
    line_x: &mut Vec<[f64; 4]>,
    line_m: &mut Vec<f64>,
    tol: f64,
) {
    const ENOUGH: usize = 5;
    while (2..ENOUGH).contains(&line.len()) {
        let gaps = line.windows(2).map(|w| (w[1] - w[0]).norm());
        let Some((at, _)) = gaps.enumerate().max_by(|a, b| a.1.total_cmp(&b.1)) else {
            return;
        };
        let Some(along) = (line[at + 1] - line[at]).try_normalize(1.0e-30) else {
            return;
        };
        let mut x: [f64; 4] = std::array::from_fn(|k| 0.5 * (line_x[at][k] + line_x[at + 1][k]));
        let Some((near, _, _)) = joint.eval(&x) else {
            return;
        };
        if !joint.correct(&mut x, &along, &near, tol, None) {
            return;
        }
        let Some((p, _, d)) = joint.eval(&x) else {
            return;
        };
        line.insert(at + 1, p);
        line_x.insert(at + 1, x);
        line_m.insert(at + 1, tangency_metric(&d));
    }
}

/// The size, as a part of the pair's extent, under which a walked line is a
/// numerical loop at a touch rather than a section curve.
const MICRO: f64 = 2.0e-3;

fn march_param_pair_impl(
    a: &dyn ParamSurface,
    b: &dyn ParamSurface,
    t: &Tolerances,
    forced_seed: Option<[f64; 4]>,
    split_tangencies: bool,
    known: Option<&dyn KnownCurves>,
) -> Result<SurfacePairResult, crate::IntersectError> {
    let box_ = work_box(a, b, None);
    let (win_a, win_b) = bounded_windows(a, b, &box_);
    // The seed-mesh windows: the carrier's own natural window where it is
    // finite (so a periodic axis is sampled over one period, not the walk's
    // widened copy); infinite axes keep the work-box-clipped window.
    let mesh_window = |ps: &dyn ParamSurface, walked: &Window| -> Window {
        let base = ps.window();
        let pick = |base: (f64, f64), walked: (f64, f64)| -> (f64, f64) {
            if base.0.is_finite() && base.1.is_finite() {
                base
            } else {
                walked
            }
        };
        (pick(base.0, walked.0), pick(base.1, walked.1))
    };
    let mesh_a = mesh_window(a, &win_a);
    let mesh_b = mesh_window(b, &win_b);
    let extent = box_.extent;
    let tol = t.linear.max(1.0e-10 * extent);
    let joint = Joint {
        a,
        b,
        win_a: &win_a,
        win_b: &win_b,
    };

    let mut seeds: Vec<[f64; 4]> = Vec::new();
    let mut touch_points: Vec<Point3<f64>> = Vec::new();
    if let Some(start) = forced_seed {
        let mut x = start;
        let ok = refine_start(&joint, &mut x, tol * 1.0e-3);
        if ok {
            seeds.push(x);
        }
    } else {
        // -- Seeds: triangle interference between the two evaluation meshes,
        // two passes: pass 1 over the coarse meshes, pass 2 at 3× density
        // restricted to the pass-1 crossing neighborhoods.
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
            let reaches: Vec<_> = tris_b
                .iter()
                .map(|tri| {
                    let (lo, hi) = tri.bbox();
                    (key(lo), key(hi))
                })
                .collect();
            for (idx, &(k0, k1)) in reaches.iter().enumerate() {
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
                let over = |low: i64, high: i64| (high - low) as f64 + 1.0;
                let cells = over(k0.0, k1.0) * over(k0.1, k1.1) * over(k0.2, k1.2);
                if cells > tris_b.len() as f64 {
                    // A triangle far larger than the second mesh's own covers
                    // more cells than there are triangles in them.
                    cands.extend((0..tris_b.len()).filter(|&k| {
                        let (l0, l1) = reaches[k];
                        (k0.0 <= l1.0 && l0.0 <= k1.0)
                            && (k0.1 <= l1.1 && l0.1 <= k1.1)
                            && (k0.2 <= l1.2 && l0.2 <= k1.2)
                    }));
                } else {
                    for x in k0.0..=k1.0 {
                        for y in k0.1..=k1.1 {
                            for z in k0.2..=k1.2 {
                                if let Some(list) = buckets.get(&(x, y, z)) {
                                    cands.extend_from_slice(list);
                                }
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

        let tris_a = build_mesh(a, &mesh_a, nu_a, nv_a);
        let tris_b = build_mesh(b, &mesh_b, nu_b, nv_b);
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
            let fine_a = build_mesh(a, &mesh_a, nu_a * 3, nv_a * 3);
            let fine_b = build_mesh(b, &mesh_b, nu_b * 3, nv_b * 3);
            let fine = interfere(&fine_a, &fine_b, Some((&points, radius)));
            raw.extend(fine);
        } else {
            // The coarse pass saw nothing: a grazing crossing may hide
            // under the linear mesh's chord error (the reference's
            // IntPolyh refines adaptively), so one global finer pass
            // runs before the pair is declared empty. Only pairs the
            // coarse pass missed pay for this.
            let fine_a = build_mesh(a, &mesh_a, nu_a * 3, nv_a * 3);
            let fine_b = build_mesh(b, &mesh_b, nu_b * 3, nv_b * 3);
            raw = interfere(&fine_a, &fine_b, None);
        }

        seeds.clear();
        refine_pair_crossings(&joint, &raw, tol, &mut seeds);
        if seeds.is_empty() {
            // The reference's advanced shifted-mesh pass: when the
            // standard mesh finds no crossing, the two carriers can still
            // touch within one chord error of the sample mesh. Four shifted
            // meshes, offset along the surface normals by 1.5 times the
            // sampling deflection, expose the near-contact branch.
            let oa = offset_grid(a, &mesh_a, nu_a, nv_a);
            let ob = offset_grid(b, &mesh_b, nu_b, nv_b);
            if let (Some(grid_a), Some(grid_b)) = (oa, ob)
                && let (Some(defl_a), Some(defl_b)) = (
                    offset_mesh_deflection(a, &grid_a),
                    offset_mesh_deflection(b, &grid_b),
                )
            {
                for sign_a in [1.0f64, -1.0] {
                    let tris_a_shifted = offset_mesh_tris(&grid_a, defl_a, sign_a);
                    for sign_b in [1.0f64, -1.0] {
                        let tris_b_shifted = offset_mesh_tris(&grid_b, defl_b, sign_b);
                        let shifted = interfere(&tris_a_shifted, &tris_b_shifted, None);
                        refine_pair_crossings(&joint, &shifted, tol, &mut seeds);
                    }
                }
            }
        }
        // Tangent contacts are seeded beside the crossing seeds, ahead of
        // them: a tangent curve (or an isolated touch) between two patches
        // whose meshes otherwise cross can leave no triangle-interference
        // seed along it, and a near-tangent crossing seed would walk only a
        // stretch of the curve and prune the true tangent seeds behind it.
        let (tangent_seeds, tangent_touches) = tangent_contact_seeds(
            &joint, a, b, &mesh_a, &mesh_b, nu_a, nv_a, nu_b, nv_b, &tris_a, &tris_b, tol,
        );
        for point in tangent_touches {
            if touch_points
                .iter()
                .all(|q| (*q - point).norm() > extent * 1.0e-6)
            {
                touch_points.push(point);
            }
        }
        let crossing = std::mem::take(&mut seeds);
        for x in tangent_seeds.into_iter().chain(crossing) {
            if seeds
                .iter()
                .all(|q| (0..4).any(|k| (q[k] - x[k]).abs() > 1.0e-6))
            {
                seeds.push(x);
            }
        }
    }
    if seeds.is_empty() {
        let curves = coincident_boundary_curves(a, b, &win_a, &win_b, extent);
        if !curves.is_empty() {
            return Ok(SurfacePairResult::Curves(curves));
        }
        if let Some(curve) = near_contact_corner_curve(a, b, &win_a, &win_b, tol) {
            return Ok(SurfacePairResult::Curves(vec![curve]));
        }
        if !touch_points.is_empty() {
            return Ok(SurfacePairResult::Points(touch_points));
        }
        return Ok(SurfacePairResult::Empty);
    }

    // -- Walk. The per-parameter step budgets evolve under the deflection
    // tests (the reference's pasuv state machine): the budget starts at
    // 0.2 of the uv step increment times the axis's window span, capped
    // at 10, and the deflection tests grow it toward the walked line's
    // own span calibration.
    const INCREMENT: f64 = 1.0e-3;
    const PAS_MAX: f64 = 0.2 * INCREMENT;
    // The deflection budget (the reference's fleche): the sagitta band
    // [fleche/2, fleche] is the accepted chord error; two spline patches
    // shrink it tenfold (the reference's own rule).
    let fleche = if a.is_spline() && b.is_spline() {
        0.01
    } else {
        0.1
    };
    let windows = [win_a.0, win_a.1, win_b.0, win_b.1];
    // The untrimmed pair (the §48 rule): the near-parallel approach and
    // its tangent-piece re-split engage for the plain analytic pairs the
    // reference walks untrimmed; face-window pairs keep their walked
    // segmentation.
    let untrimmed = !a.has_caller_window() && !b.has_caller_window();
    let pas_base = |k: usize| (PAS_MAX * (windows[k].1 - windows[k].0).abs()).min(10.0);
    let param_reso = walk_resolutions(a, b, &win_a, &win_b);
    let mut lines: Vec<Vec<Point3<f64>>> = Vec::new();
    // Whether the walk hit a true tangent contact (the reference's
    // ArretSurPoint): such pairs split their walked lines at the tangent
    // minima like the reference's dedicated tangent-node solvers.
    let mut tangence_fired = false;
    // The metrics of the lines pushed as single unsplitted pieces: a walk
    // that fires the pair's tangence flag later in the seed loop arrives
    // after their assembly, so they re-split once the loop is done.
    let mut whole_m: Vec<Option<Vec<f64>>> = Vec::new();
    // The loop-gap completion requests (collected during the seed loop,
    // walked after it: a bridging continuation from one hard stop of a
    // nearly-closed line to the other).
    let mut bridges: Vec<BridgeRequest> = Vec::new();
    // The pair's whole-walk step budget: the corpus's legitimate pairs
    // spend well under 100k steps; the budget bounds the pathological
    // spiral pairs deterministically (a step count, not a clock).
    let mut step_budget: usize = 200_000;
    // Every end splices in the parametric-parametric tier (the walk
    // slides along borders by design), so all hardness flags stay false.
    let mut ends: Vec<(bool, bool)> = Vec::new();
    // Cached bounding boxes per line (cheap reject for the duplicate
    // checks, which otherwise rescan every walked point per step).
    let mut boxes: Vec<(Point3<f64>, Point3<f64>)> = Vec::new();
    let mut indices: Vec<LineIndex> = Vec::new();
    let covered = |lines: &Vec<Vec<Point3<f64>>>,
                   indices: &[LineIndex],
                   p: Point3<f64>,
                   floor: f64|
     -> bool {
        lines
            .iter()
            .zip(indices.iter())
            .any(|(line, index)| index.near(line, p, floor))
    };
    // A walk stops at every seam, and the stretch beyond has a seed of its
    // own only by luck: what no other line takes up there is walked on from
    // the far side.
    let around = [a.u_period(), a.v_period(), b.u_period(), b.v_period()];
    let joined = extent * 1.0e-5;
    let mut seam_ends: Vec<(Point3<f64>, [f64; 4])> = Vec::new();
    let mut fresh = seeds.iter().copied();
    let mut passed = 0usize;
    loop {
        if step_budget == 0 {
            break;
        }
        let (seed, only) = if let Some(seed) = fresh.next() {
            (seed, None)
        } else if let Some(&(end, x)) = seam_ends.get(passed) {
            passed += 1;
            let meets = |p: &Point3<f64>| (p - end).norm() <= joined;
            let here = lines.iter().flat_map(|line| [line.first(), line.last()]);
            let bridged = |bridge: &BridgeRequest| meets(&bridge.from_pt) || meets(&bridge.to_pt);
            if here.flatten().filter(|p| meets(p)).count() > 1 || bridges.iter().any(bridged) {
                continue;
            }
            match past_seam(&joint, &windows, &around, x) {
                Some((seed, way)) => (seed, Some(way)),
                None => continue,
            }
        } else {
            break;
        };
        let seed = &seed;
        let (Some((pa, _, _)),) = (joint.eval(seed),) else {
            continue;
        };
        // The seed prune (the reference's IsPointOnLine over the walked
        // lines): a seed on walked territory is covered, no new walk. The
        // floor stays at the geometric tolerance — the line's own point
        // spacing supplies the reach, so a seed beyond a walk's end is not
        // swallowed by the deflection budget.
        let seed_cover = (extent * 1.0e-5).max(tol);
        if only.is_none() && covered(&lines, &indices, pa, seed_cover) {
            continue;
        }
        let metric = tangency_metric;
        let seed_metric = joint.eval(seed).map(|(_, _, d)| metric(&d)).unwrap_or(1.0);
        let seed_tangent =
            seed_metric < TANGENT_SIN && tangency_null_direction(&joint, seed).is_some();
        let mut forward: Vec<Point3<f64>> = Vec::new();
        let mut backward: Vec<Point3<f64>> = Vec::new();
        let mut forward_m: Vec<f64> = Vec::new();
        let mut backward_m: Vec<f64> = Vec::new();
        let mut forward_x: Vec<[f64; 4]> = Vec::new();
        let mut backward_x: Vec<[f64; 4]> = Vec::new();
        // A closed forward walk makes the backward pass redundant.
        let mut closed = false;
        // The cadre hardness: a direction that lands on a non-periodic
        // window border leaves the carrier there (the splice blocker).
        let mut head_hard = false;
        let mut tail_hard = false;
        let mut head_border = false;
        let mut tail_border = false;
        // Whether the border reached is a periodic seam of a full-period
        // window (interior to the trimmed face domain) rather than a real
        // face boundary.
        let mut head_seam = false;
        let mut tail_seam = false;
        let mut head_seam_first = false;
        let mut tail_seam_first = false;
        // The exit parameters per direction (the loop-gap completion
        // starts a bridge walk from one stop toward the other).
        let mut head_x = None::<[f64; 4]>;
        let mut tail_x = None::<[f64; 4]>;
        for direction in [1.0, -1.0] {
            if direction < 0.0 && closed {
                break;
            }
            if step_budget == 0 {
                break;
            }
            if only.is_some_and(|way| way != direction) {
                if direction > 0.0 {
                    (tail_hard, tail_border, tail_seam) = (true, true, true);
                } else {
                    (head_hard, head_border, head_seam) = (true, true, true);
                }
                continue;
            }
            let (sink, sink_m, sink_x) = if direction > 0.0 {
                (&mut forward, &mut forward_m, &mut forward_x)
            } else {
                (&mut backward, &mut backward_m, &mut backward_x)
            };
            sink.push(pa);
            sink_m.push(seed_metric);
            sink_x.push(*seed);
            let mut x = *seed;
            let seed_params = *seed;
            // The near-parallel zone (the tangent contact approach): once
            // entered, the step budgets shrink so the walk reaches the
            // contact instead of crossing the dip boundary. `zone_min`
            // tracks the deepest contact approach in the zone; the line
            // ends on a turn-away only past a clear rise from it.
            let mut para_zone = false;
            let mut zone_min = f64::INFINITY;
            let mut pasuv = [pas_base(0), pas_base(1), pas_base(2), pas_base(3)];
            // The calibration ceilings (the reference's pasInit): raised
            // toward the walked line's own uv span as the line grows.
            let mut pas_init = pasuv;
            // The per-parameter resolutions (the reference's Reso: the
            // parameter delta that moves the 3D point by the linear
            // confusion at the carrier's largest derivative).
            let step_reso = param_reso;
            let mut prev_t3 = None::<Vector3<f64>>;
            // The state at the last committed point: the tangent (3D + the
            // per-surface uv velocity pairs) the deflection gates compare
            // against. Retries never advance it.
            let mut prev_pt = pa;
            let mut ok_streak = 0usize;
            let mut confondu = 0usize;
            let mut inflexion_cooldown = 0usize;
            // The no-append stall breaker (the reference's
            // LevelOfIterWithoutAppend): retries that keep refusing the
            // point end the walk instead of spinning.
            let mut stalled = 0usize;
            // The walked line's own parameter extent (the ComputePasInit
            // calibration input).
            let mut walk_lo = *seed;
            let mut walk_hi = *seed;
            // The border pin persists between steps: while the walk rides
            // a window border, that axis stays frozen in the correction
            // and out of the step budget.
            let mut frozen = None::<(usize, f64)>;
            for _ in 0..30_000 {
                let Some((_pa, _pb, d)) = joint.eval(&x) else {
                    break;
                };
                let n1 = d[0].cross(&d[1]);
                let n2 = d[2].cross(&d[3]);
                let (n1n, n2n) = (n1.norm(), n2.norm());
                let cross = n1.cross(&n2);
                let cross_n = cross.norm();
                let tangent = if seed_tangent {
                    // Tangent-contact following: the common-zone direction
                    // is the tangency residual's null direction; when that
                    // direction cannot be re-established (the tangency
                    // Jacobian drops rank along a symmetric contact), step
                    // straight on along the previous tangent projected into
                    // the current tangent planes.
                    if let Some(t) = tangency_heading(&joint, &x, &d, prev_t3) {
                        t
                    } else if let Some(pt) = prev_t3 {
                        let mut t = pt;
                        if n1n > 1.0e-30 {
                            t -= n1 * (t.dot(&n1) / (n1n * n1n));
                        }
                        if n2n > 1.0e-30 {
                            t -= n2 * (t.dot(&n2) / (n2n * n2n));
                        }
                        let l = t.norm();
                        if l <= 1.0e-12 {
                            break;
                        }
                        t / l
                    } else {
                        break;
                    }
                } else if n1n > 1.0e-30 && n2n > 1.0e-30 && cross_n > 1.0e-12 * n1n * n2n {
                    let mut t = cross / cross_n;
                    if let Some(pt) = prev_t3 {
                        if t.dot(&pt) < 0.0 {
                            t = -t;
                        }
                    }
                    t
                } else if let Some(pt) = prev_t3 {
                    // Near a tangency the surface normals are parallel and
                    // the cross product loses its direction: continue on
                    // the previous tangent projected into the current
                    // tangent planes.
                    let mut t = pt;
                    if n1n > 1.0e-30 {
                        t -= n1 * (t.dot(&n1) / (n1n * n1n));
                    }
                    if n2n > 1.0e-30 {
                        t -= n2 * (t.dot(&n2) / (n2n * n2n));
                    }
                    let l = t.norm();
                    if l <= 1.0e-12 {
                        break;
                    }
                    t / l
                } else {
                    break; // tangency without a continuation direction
                };
                prev_t3 = Some(tangent);
                let cols = [d[0], d[1], -d[2], -d[3]];
                let vel = match pair_velocity(&d, &tangent) {
                    Some(v) => v,
                    None => {
                        let mut k = kernel_tangent(&cols);
                        let kn = k.iter().map(|x| x * x).sum::<f64>().sqrt();
                        if kn <= 1.0e-30 {
                            break;
                        }
                        for x in &mut k {
                            *x /= kn;
                        }
                        k
                    }
                };
                let vn = vel.iter().map(|v| v * v).sum::<f64>().sqrt();
                if vn <= 1.0e-30 {
                    break;
                }
                // The true uv tangents (the Jacobian's kernel), normalized;
                // the sign is set against the step's own displacement at
                // the gates (the walk's sens).
                // The step: every parameter moves at most its budget share;
                // a frozen border axis is excluded from the budget so the
                // walk keeps sliding along the border at full pace.
                let mut h = f64::INFINITY;
                for k in 0..4 {
                    if Some(k) == frozen.map(|(k, _)| k) {
                        continue;
                    }
                    if vel[k].abs() > 1.0e-30 {
                        h = h.min(pasuv[k] / vel[k].abs());
                    }
                }
                if !h.is_finite() {
                    break;
                }
                let x_prev = x;
                let mut x_pred = x;
                for k in 0..4 {
                    x_pred[k] += direction * h * vel[k];
                }
                frozen = joint.border_pin(&mut x_pred);
                let Some((pa_pred, _, _)) = joint.eval(&x_pred) else {
                    break;
                };
                let mut cand = x_pred;
                let t3 = tangent * direction;
                let corrected = if seed_tangent {
                    tangent_correct(&joint, &mut cand, &t3, &pa_pred, tol, frozen)
                } else {
                    joint.correct(&mut cand, &t3, &pa_pred, tol, frozen)
                };
                if !corrected {
                    // The correction refused: halve every budget and retry
                    // from the same point.
                    for p in &mut pasuv {
                        *p *= 0.5;
                    }
                    if (0..4).all(|k| pasuv[k] < step_reso[k]) {
                        break;
                    }
                    continue;
                }
                let dpar = [
                    cand[0] - x_prev[0],
                    cand[1] - x_prev[1],
                    cand[2] - x_prev[2],
                    cand[3] - x_prev[3],
                ];
                // The leap guard: a correction landing far from its
                // prediction jumped to another intersection branch.
                let Some((pa_now, _, d_cand)) = joint.eval(&cand) else {
                    break;
                };
                // The candidate point's tangents (the reference's
                // TgCourante / DirectionOnS1/S2): the 3D unit tangent and
                // the 4D kernel, both at `cand`.
                let n1_cand = d_cand[0].cross(&d_cand[1]);
                let n2_cand = d_cand[2].cross(&d_cand[3]);
                let tangent_cand = if seed_tangent {
                    tangency_heading(&joint, &cand, &d_cand, Some(tangent)).unwrap_or(tangent)
                } else {
                    let mut tc = n1_cand.cross(&n2_cand);
                    if tc.norm_squared() <= 1.0e-30 {
                        // A degenerate tangent at a window border is the
                        // carrier's own edge (a singular parameter point):
                        // the border point is the curve's endpoint, which
                        // ends the line hard.
                        x = cand;
                        if let Some((pa_now, _, _)) = joint.eval(&cand) {
                            record_walk_endpoint(
                                sink,
                                sink_m,
                                sink_x,
                                x,
                                pa_now,
                                metric(&d_cand),
                                extent * 1.0e-5,
                            );
                        }
                        if direction > 0.0 {
                            tail_hard = true;
                        } else {
                            head_hard = true;
                        }
                        break;
                    }
                    tc.normalize_mut();
                    if tc.dot(&tangent) < 0.0 {
                        tc = -tc;
                    }
                    tc
                };
                let cols_cand = [d_cand[0], d_cand[1], -d_cand[2], -d_cand[3]];
                let mut kern_cand = pair_velocity(&d_cand, &tangent_cand).unwrap_or_else(|| {
                    kernel_near(&cols_cand, vel).unwrap_or_else(|| kernel_tangent(&cols_cand))
                });
                let kdot_cand: f64 = kern_cand.iter().zip(&dpar).map(|(a, b)| a * b).sum();
                if kdot_cand < 0.0 {
                    for v in &mut kern_cand {
                        *v = -*v;
                    }
                }
                let kn_cand = kern_cand.iter().map(|v| v * v).sum::<f64>().sqrt();
                if kn_cand > 1.0e-30 {
                    for v in &mut kern_cand {
                        *v /= kn_cand;
                    }
                }
                let intended = (pa_pred - prev_pt).norm();
                if (pa_now - pa_pred).norm() > 2.0 * intended.max(1.0e-12) {
                    for p in &mut pasuv {
                        *p *= 0.5;
                    }
                    if (0..4).all(|k| pasuv[k] < step_reso[k]) {
                        break;
                    }
                    continue;
                }
                let moved: f64 = cand.iter().zip(&x).map(|(c, o)| (c - o).abs()).sum();
                if moved <= 1.0e-14 {
                    break;
                }
                stalled += 1;
                step_budget = step_budget.saturating_sub(1);
                if stalled > 60 {
                    break; // no append for 60 iterations: stalled
                }

                // The deflection tests run on the accepted step before
                // the point joins the line (the reference's
                // TestDeflection). The tangence stop (the reference's
                // IsTangent / ComputeTangence ahead of its TestDeflection):
                // while the
                // carriers' tangent planes are separated past the walking
                // resolutions the intersection is transversal; at a tangent
                // contact the line ends on the contact point (the
                // reference's ArretSurPoint). The contact test is the four
                // cross-plane derivative components against the confusion
                // resolutions. The near-parallel approach (normals within
                // 1e-9) shrinks the steps so the walk reaches the contact;
                // a shallow dip that turns away before the contact ends the
                // line at its turn (the near-tangent pass of a double
                // branch).
                if !seed_tangent {
                    let (n1n, n2n) = (n1_cand.norm(), n2_cand.norm());
                    if n1n > 1.0e-30 && n2n > 1.0e-30 {
                        let (n1u, n2u) = (n1_cand / n1n, n2_cand / n2n);
                        let reso = ocad_kernel::precision::LINEAR;
                        let tg0 = d_cand[1].dot(&n2u);
                        let tg1 = d_cand[0].dot(&n2u);
                        let tg2 = d_cand[3].dot(&n1u);
                        let tg3 = d_cand[2].dot(&n1u);
                        let (nd0, nd1, nd2, nd3) = (
                            d_cand[0].norm(),
                            d_cand[1].norm(),
                            d_cand[2].norm(),
                            d_cand[3].norm(),
                        );
                        let four = tg0.abs() <= reso * nd1
                            && tg1.abs() <= reso * nd0
                            && tg2.abs() <= reso * nd3
                            && tg3.abs() <= reso * nd2;
                        let para = n1u.dot(&n2u).abs() > 0.999999999;
                        if four {
                            tangence_fired = true;
                            sink.push(pa_now);
                            sink_m.push(metric(&d_cand));
                            sink_x.push(cand);
                            if direction > 0.0 {
                                tail_hard = true;
                            } else {
                                head_hard = true;
                            }
                            x = cand;
                            break;
                        }
                        if para && untrimmed {
                            let m_cand = metric(&d_cand);
                            if m_cand < zone_min {
                                zone_min = m_cand;
                            }
                            let turned_away = para_zone && m_cand > zone_min * 4.0;
                            if turned_away {
                                tangence_fired = true;
                                sink.push(pa_now);
                                sink_m.push(metric(&d_cand));
                                sink_x.push(cand);
                                if direction > 0.0 {
                                    tail_hard = true;
                                } else {
                                    head_hard = true;
                                }
                                x = cand;
                                break;
                            }
                            para_zone = true;
                            tangence_fired = true;
                            zone_min = metric(&d_cand);
                            for p in &mut pasuv {
                                *p *= 0.5;
                            }
                            if (0..4).all(|k| pasuv[k] < step_reso[k]) {
                                tangence_fired = true;
                                sink.push(pa_now);
                                sink_m.push(metric(&d_cand));
                                sink_x.push(cand);
                                if direction > 0.0 {
                                    tail_hard = true;
                                } else {
                                    head_hard = true;
                                }
                                x = cand;
                                break;
                            }
                        } else {
                            para_zone = false;
                        }
                    }
                }
                let chord = (pa_now - prev_pt).norm();
                // The inflexion gate: the 3D tangent flipped between the
                // previous and the candidate point (the reference's
                // TgCourante.Dot(previousd) < 0). A cooldown keeps the
                // halving from oscillating (STATIC_PRECEDENT_INFLEXION).
                let mut skip_tests = false;
                if inflexion_cooldown > 0 {
                    inflexion_cooldown -= 1;
                    // The reference returns OK for the cooldown calls: the
                    // point is accepted without the remaining tests.
                    skip_tests = true;
                } else if tangent.dot(&tangent_cand) < 0.0 {
                    for p in &mut pasuv {
                        *p *= 0.5;
                    }
                    inflexion_cooldown = 2;
                    if (0..4).all(|k| pasuv[k] < step_reso[k]) {
                        break;
                    }
                    continue;
                }
                // Confused points: the chord vanished under the confusion
                // radius — grow the budgets toward the local resolutions.
                if chord < precision::LINEAR {
                    for k in 0..4 {
                        pas_init[k] = pas_init[k].max(5.0 * step_reso[k]);
                        pasuv[k] = pasuv[k].max((1.5 * pasuv[k]).min(pas_init[k]));
                    }
                    confondu += 1;
                    if confondu > 5 {
                        break;
                    }
                } else if !skip_tests {
                    confondu = 0;
                    // A step whose every parameter moved under its own
                    // resolution retraced into the walk (the reference's
                    // ArretSurPointPrecedent).
                    if (0..4).all(|k| dpar[k].abs() < step_reso[k]) {
                        // The border arrival: a walk crawling below its own
                        // resolutions against a window border has effectively
                        // arrived there — no later step can cover the
                        // remaining distance (it is under the resolution too).
                        // The arrived parameter clamps to the exact border
                        // value and the coincidence re-solves over the rest,
                        // so the line ends on the border like a pinned
                        // arrival instead of stopping short of it.
                        let arrived = (0..4).find_map(|k| {
                            let motion = direction * vel[k];
                            if motion.abs() <= 1.0e-30 {
                                return None;
                            }
                            let (lo, hi) = windows[k];
                            let heads_to = |value: f64, remaining: f64| {
                                remaining.is_finite()
                                    && remaining >= 0.0
                                    && remaining <= step_reso[k]
                                    && (x[k] - value) * motion <= 0.0
                            };
                            if heads_to(lo, x[k] - lo) {
                                Some((k, lo))
                            } else if heads_to(hi, hi - x[k]) {
                                Some((k, hi))
                            } else {
                                None
                            }
                        });
                        if let Some((k, value)) = arrived {
                            let mut xb = x;
                            xb[k] = value;
                            let t3 = tangent * direction;
                            if joint.correct(&mut xb, &t3, &prev_pt, tol, Some((k, value))) {
                                if let Some((pa_end, _, d_end)) = joint.eval(&xb) {
                                    x = xb;
                                    record_walk_endpoint(
                                        sink,
                                        sink_m,
                                        sink_x,
                                        x,
                                        pa_end,
                                        metric(&d_end),
                                        extent * 1.0e-5,
                                    );
                                    let seam_border = match k {
                                        0 => a.u_period(),
                                        1 => a.v_period(),
                                        2 => b.u_period(),
                                        _ => b.v_period(),
                                    }
                                    .is_some_and(|p| {
                                        let (lo, hi) = windows[k];
                                        hi - lo >= p - 1.0e-9 * p
                                    });
                                    if direction > 0.0 {
                                        tail_hard = true;
                                        tail_border = true;
                                        tail_seam = seam_border;
                                        tail_seam_first = seam_border && k < 2;
                                    } else {
                                        head_hard = true;
                                        head_border = true;
                                        head_seam = seam_border;
                                        head_seam_first = seam_border && k < 2;
                                    }
                                    break;
                                }
                            }
                        }
                        break;
                    }
                    // The 2D gates (the reference's TestDeflection): the
                    // displacement keeps the walk direction against the
                    // tangent at the previous point AND the tangent at the
                    // candidate, and the 2D tangents do not turn past a
                    // right angle (scaled by the resolution coefficient
                    // tolCoeff = exp(min(sqrt(ResoUV/Duv)*tolArea, 7)) —
                    // small steps get a looser gate).
                    const COS_REF_2D: f64 = 0.9396926207859084; // cos(pi/9)
                    const ANG_REF_2D: f64 = std::f64::consts::FRAC_PI_2;
                    const D_MAX: f64 = 7.0;
                    const TOL_AREA: f64 = 100.0;
                    let mut kern = pair_velocity(&d, &tangent)
                        .unwrap_or_else(|| kernel_tangent(&[d[0], d[1], -d[2], -d[3]]));
                    let kdot: f64 = kern.iter().zip(&dpar).map(|(a, b)| a * b).sum();
                    if kdot < 0.0 {
                        for v in &mut kern {
                            *v = -*v;
                        }
                    }
                    let kn = kern.iter().map(|v| v * v).sum::<f64>().sqrt();
                    if kn > 1.0e-30 {
                        for v in &mut kern {
                            *v /= kn;
                        }
                    }
                    let mut rejected = false;
                    for s in 0..2 {
                        let (du, dv) = (dpar[2 * s], dpar[2 * s + 1]);
                        let duv = du * du + dv * dv;
                        if duv <= 1.0e-300 {
                            continue;
                        }
                        let reso_uv = step_reso[2 * s] * step_reso[2 * s]
                            + step_reso[2 * s + 1] * step_reso[2 * s + 1];
                        let d1 = if duv > 1.0e-14 {
                            ((reso_uv / duv).abs().sqrt() * TOL_AREA).min(D_MAX)
                        } else {
                            D_MAX
                        };
                        let tol_coeff = d1.exp();
                        let cos_ref = COS_REF_2D / tol_coeff;
                        let ang_ref = ANG_REF_2D * tol_coeff;
                        let prev_dir = {
                            let (tu, tv) = (kern[2 * s], kern[2 * s + 1]);
                            let tl = (tu * tu + tv * tv).sqrt();
                            (tl > 1.0e-30).then_some((tu / tl, tv / tl))
                        };
                        let cur_dir = {
                            let (tu, tv) = (kern_cand[2 * s], kern_cand[2 * s + 1]);
                            let tl = (tu * tu + tv * tv).sqrt();
                            (tl > 1.0e-30).then_some((tu / tl, tv / tl))
                        };
                        if let Some((px, py)) = prev_dir {
                            let cosi = du * px + dv * py;
                            if cosi * cosi < cos_ref * duv {
                                rejected = true;
                                break;
                            }
                        }
                        if let Some((cx, cy)) = cur_dir {
                            let cosi = du * cx + dv * cy;
                            if cosi * cosi < cos_ref * duv {
                                rejected = true;
                                break;
                            }
                        }
                        if let (Some((px, py)), Some((cx, cy))) = (prev_dir, cur_dir) {
                            let cross = px * cy - py * cx;
                            let dot = px * cx + py * cy;
                            if cross.atan2(dot).abs() > ang_ref {
                                rejected = true;
                                break;
                            }
                        }
                    }
                    if rejected {
                        for p in &mut pasuv {
                            *p *= 0.5;
                        }
                        if (0..4).all(|k| pasuv[k] < step_reso[k]) {
                            break;
                        }
                        continue;
                    }
                    // The sagitta band (the reference's FlecheCourante):
                    // |previousd - TgCourante| * chord / 8 against the
                    // budget [fleche/2, fleche].
                    let fleche_courante = (tangent - tangent_cand).norm() * chord / 8.0;
                    if fleche_courante > fleche {
                        let ratio = fleche / fleche_courante;
                        for p in &mut pasuv {
                            *p *= ratio;
                        }
                        if (0..4).all(|k| pasuv[k] < step_reso[k]) {
                            break;
                        }
                        continue;
                    }
                    ok_streak += 1;
                    if fleche_courante <= fleche * 0.5 {
                        ok_streak = 0;
                        let ratio = if fleche_courante > 1.0e-16 {
                            0.5 * fleche / fleche_courante
                        } else {
                            10.0
                        };
                        // Floors: the realized displacements, then the
                        // resolutions.
                        for k in 0..4 {
                            pasuv[k] = pasuv[k].max(dpar[k].abs()).max(step_reso[k]);
                        }
                        let cap = (0..4)
                            .map(|k| pas_init[k] / pasuv[k])
                            .fold(f64::INFINITY, f64::min);
                        let ratio = ratio.min(cap);
                        for k in 0..4 {
                            pasuv[k] = (ratio * pasuv[k]).min(pas_init[k]);
                        }
                    } else if ok_streak >= 5 {
                        // Five accepted steps in a row: grow the budgets
                        // toward their ceilings (the reference's
                        // NbPasOKConseq arm).
                        ok_streak = 0;
                        for k in 0..4 {
                            if pasuv[k] < pas_init[k] {
                                let mut t = (pas_init[k] - pasuv[k]) * 0.25;
                                if t > 0.1 * pas_init[k] {
                                    t = 0.1 * pasuv[k];
                                }
                                pasuv[k] += t;
                            }
                        }
                    }
                }
                x = cand;
                for k in 0..4 {
                    walk_lo[k] = walk_lo[k].min(cand[k]);
                    walk_hi[k] = walk_hi[k].max(cand[k]);
                }
                prev_pt = pa_now;
                if (tail_hard && direction > 0.0) || (head_hard && direction < 0.0) {
                    break;
                }
                let Some((pa_now, _, _)) = joint.eval(&x) else {
                    break;
                };
                // The closure test (the reference's TestArret): the step
                // passed the walk's own first point on BOTH surfaces'
                // parameter planes — the loop closed geometrically. The
                // deltas fold across periodic axes.
                if sink.len() > 8 {
                    let crossed = [0usize, 2].iter().all(|&s| {
                        (seed_params[s] - x_prev[s]) * (seed_params[s] - x[s])
                            + (seed_params[s + 1] - x_prev[s + 1]) * (seed_params[s + 1] - x[s + 1])
                            < 0.0
                    });
                    if crossed {
                        closed = true;
                        // Close the loop exactly at the seed point: the
                        // crossing step stops near it, and the stored
                        // curve's two ends must meet (the reference's
                        // closed WLine).
                        record_walk_endpoint(
                            sink,
                            sink_m,
                            sink_x,
                            seed_params,
                            pa,
                            seed_metric,
                            extent * 1.0e-5,
                        );
                        break; // closed the loop
                    }
                }
                // The cadre stop (the reference's Arrive): a walk resting
                // pinned on a window border leaves the carrier beyond it —
                // the landing point joins the line and the end is hard for
                // splicing.
                let mut on_border = false;
                for k in 0..4 {
                    let (lo, hi) = windows[k];
                    let span = (hi - lo).abs();
                    if span.is_finite()
                        && ((x[k] - lo).abs() < span * 1.0e-9 || (x[k] - hi).abs() < span * 1.0e-9)
                    {
                        on_border = true;
                        let seam_border = match k {
                            0 => a.u_period(),
                            1 => a.v_period(),
                            2 => b.u_period(),
                            _ => b.v_period(),
                        }
                        .is_some_and(|p| hi - lo >= p - 1.0e-9 * p);
                        if direction > 0.0 {
                            tail_hard = true;
                            tail_border = true;
                            tail_seam = seam_border;
                            tail_seam_first = seam_border && k < 2;
                        } else {
                            head_hard = true;
                            head_border = true;
                            head_seam = seam_border;
                            head_seam_first = seam_border && k < 2;
                        }
                        break;
                    }
                }
                if on_border {
                    record_walk_endpoint(
                        sink,
                        sink_m,
                        sink_x,
                        x,
                        pa_now,
                        metric(&d_cand),
                        extent * 1.0e-5,
                    );
                }
                if tail_hard && direction > 0.0 || head_hard && direction < 0.0 {
                    break;
                }
                stalled = 0;
                sink.push(pa_now);
                sink_m.push(metric(&d_cand));
                sink_x.push(x);
                // The line-span calibration (the reference's
                // ComputePasInit): the ceilings rise toward twice pasMax
                // times the walked line's own uv extent, with the 1%
                // window share as the floor.
                if sink.len() % 16 == 0 {
                    for k in 0..4 {
                        let window_span = (windows[k].1 - windows[k].0).abs();
                        let line_span = walk_hi[k] - walk_lo[k];
                        pas_init[k] = pas_init[k]
                            .max((2.0 * PAS_MAX * line_span.max(0.01 * window_span)).min(10.0));
                    }
                }
            }
            if sink.len() > 1 {
                if let Some((_, _, d_end)) = joint.eval(&x) {
                    if metric(&d_end) < 1.0e-2 {
                        if let Some(tx) = refine_tangency(&joint, &x) {
                            let windows = [win_a.0, win_a.1, win_b.0, win_b.1];
                            let inside = (0..4).all(|k| {
                                let (lo, hi) = windows[k];
                                let span = (hi - lo).abs();
                                let pad = if span.is_finite() { span * 1.0e-8 } else { 0.0 };
                                tx[k] >= lo - pad && tx[k] <= hi + pad
                            });
                            if inside {
                                if let Some((pt, _, d_t)) = joint.eval(&tx) {
                                    if let Some(last) = sink.last_mut() {
                                        let dist = (pt - *last).norm();
                                        if dist <= extent * 1.0e-9 {
                                            *last = pt;
                                            if let Some(m) = sink_m.last_mut() {
                                                *m = metric(&d_t);
                                            }
                                            if let Some(last_x) = sink_x.last_mut() {
                                                *last_x = tx;
                                            }
                                        } else if dist < extent * 1.0e-3 {
                                            sink.push(pt);
                                            sink_m.push(metric(&d_t));
                                            sink_x.push(tx);
                                        }
                                    }
                                    if direction > 0.0 {
                                        tail_hard = true;
                                    } else {
                                        head_hard = true;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if sink.len() <= 1 {
                let seed_border = (0..4).any(|k| {
                    let (lo, hi) = windows[k];
                    let span = (hi - lo).abs();
                    span.is_finite()
                        && ((seed[k] - lo).abs() < span * 1.0e-9
                            || (seed[k] - hi).abs() < span * 1.0e-9)
                });
                if seed_border {
                    if direction > 0.0 {
                        tail_hard = true;
                    } else {
                        head_hard = true;
                    }
                }
            }
            if direction > 0.0 {
                tail_x = Some(x);
            } else {
                head_x = Some(x);
            }
        }
        backward.reverse();
        backward_m.reverse();
        backward_x.reverse();
        backward.extend(forward);
        backward_m.extend(forward_m);
        backward_x.extend(forward_x);
        let mut line: Vec<Point3<f64>> = Vec::with_capacity(backward.len());
        let mut line_m: Vec<f64> = Vec::with_capacity(backward_m.len());
        let mut line_x: Vec<[f64; 4]> = Vec::with_capacity(backward_x.len());
        for (idx, p) in backward.iter().enumerate() {
            if line
                .last()
                .is_none_or(|q| (q - *p).norm() > extent * 1.0e-5)
            {
                line.push(*p);
                line_m.push(backward_m.get(idx).copied().unwrap_or(1.0));
                line_x.push(backward_x.get(idx).copied().unwrap_or(*seed));
            }
        }
        // The dedup spacing above is coarser than the step collapse near a
        // tangent contact; the walk's final endpoint must survive so a
        // refined tangency is not dropped.
        if let (Some(&end), Some(last)) = (backward.last(), line.last_mut()) {
            if *last != end {
                *last = end;
                if let Some(m) = line_m.last_mut() {
                    *m = backward_m.last().copied().unwrap_or(*m);
                }
                if let (Some(last_x), Some(&x_last)) = (line_x.last_mut(), backward_x.last()) {
                    *last_x = x_last;
                }
            }
        }
        refine_tangent_minima(&joint, &mut line, &mut line_x, &mut line_m);
        // From one border to the next a line may be as short as it likes.
        let crosses = head_border
            && tail_border
            && line
                .first()
                .zip(line.last())
                .is_some_and(|(a, b)| (a - b).norm() > joined);
        if crosses {
            fill_short_line(&joint, &mut line, &mut line_x, &mut line_m, tol);
        }
        // A closed loop cut at the same periodic border point from both
        // directions is the reference's boundary-split closed WLine: keep
        // its two seed-to-border arcs separate (the reference returns one
        // curve per side of the seam). A tangency contact is not such a
        // border seam: tangent ends stay in one line for the tangent-node
        // split below.
        let finite_natural = |ps: &dyn ParamSurface| {
            let ((u0, u1), (v0, v1)) = ps.window();
            u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()
        };
        let closed_at_border = head_border
            && tail_border
            // A loop closed across a full-period seam is one curve on a
            // face-face pair (the reference's face-face domain); a surface
            // trim keeps the seam as a boundary.
            && !(head_seam && tail_seam && a.is_face_window() && b.is_face_window())
            && finite_natural(a)
            && finite_natural(b)
            && line.len() > 4
            && line
                .first()
                .zip(line.last())
                .is_some_and(|(a, b)| (*a - *b).norm() <= extent * 1.0e-5)
            && line_m
                .first()
                .zip(line_m.last())
                .is_some_and(|(a, b)| a.max(*b) > 1.0e-2);
        let last_idx = line.len() - 1;
        let mut segments: Vec<WalkSegment> = Vec::new();
        let mut border_split = false;
        // Whether this line was assembled whole (a single unsplitted
        // piece): such a push records its metrics for the late re-split.
        let mut assembled_whole = false;
        if closed_at_border {
            border_split = true;
            let ranges = tangent_split_ranges(
                &line_m,
                line.len(),
                split_tangencies || (tangence_fired && untrimmed),
            );
            if ranges.len() > 1 {
                for (s, e) in ranges {
                    segments.push(WalkSegment {
                        points: line[s..=e].to_vec(),
                        ends: (true, true),
                        single: false,
                    });
                }
            } else {
                let mut seed_idx = None;
                let mut best = f64::INFINITY;
                for (idx, p) in line.iter().enumerate().skip(1).take(line.len() - 2) {
                    let d = (*p - pa).norm();
                    if d < best {
                        best = d;
                        seed_idx = Some(idx);
                    }
                }
                // Begun next to the seam, the loop stays whole: the scrap
                // between the two would be dropped as too small.
                let scrap = |piece: &[Point3<f64>]| {
                    let (lo, hi) = polyline_bbox(piece);
                    (hi - lo).norm() < extent * MICRO
                };
                if let Some(idx) = seed_idx.filter(|&idx| {
                    best <= extent * 1.0e-3 && !scrap(&line[..=idx]) && !scrap(&line[idx..])
                }) {
                    for (lo, hi) in [(0usize, idx), (idx, line.len() - 1)] {
                        if hi <= lo {
                            continue;
                        }
                        let piece = line[lo..=hi].to_vec();
                        let piece_m = line_m[lo..=hi].to_vec();
                        let piece_ranges = tangent_split_ranges(
                            &piece_m,
                            piece.len(),
                            split_tangencies || (tangence_fired && untrimmed),
                        );
                        let single = piece_ranges.len() == 1;
                        for (s, e) in piece_ranges {
                            segments.push(WalkSegment {
                                points: piece[s..=e].to_vec(),
                                ends: (true, true),
                                single,
                            });
                        }
                    }
                } else {
                    border_split = false;
                }
            }
        }
        if !border_split {
            // A closed line smaller than one seed-cell diagonal is a
            // numerical tangent touch circling in place, not a section
            // curve. (The loop's own closure is the walk's crossing
            // test; the assembled line keeps its walked extent.)
            let ranges = tangent_split_ranges(
                &line_m,
                line.len(),
                split_tangencies || (tangence_fired && untrimmed),
            );
            let single = ranges.len() == 1;
            assembled_whole = single;
            // The loop-gap completion: a single open line with two hard
            // stops whose ends nearly meet across an uncovered gap gets a
            // bridging walk (the reference's re-seed contract, recorded as
            // a divergence in tech-selection §54).
            if single && head_hard && tail_hard {
                if let (Some(hx), Some(tx)) = (head_x, tail_x) {
                    let first = line[0];
                    let last = line[last_idx];
                    let gap = (first - last).norm();
                    if gap > extent * 1.0e-9 && gap <= polyline_length(&line) * 2.0e-2 {
                        bridges.push(BridgeRequest {
                            from_x: if head_border { hx } else { tx },
                            from_pt: if head_border { first } else { last },
                            to_pt: if head_border { last } else { first },
                            seam_on_first: (head_seam && head_seam_first)
                                || (tail_seam && tail_seam_first),
                        });
                    }
                }
            }
            for (s, e) in ranges {
                segments.push(WalkSegment {
                    points: line[s..=e].to_vec(),
                    ends: (
                        if s == 0 { head_hard } else { true },
                        if e == last_idx { tail_hard } else { true },
                    ),
                    single,
                });
            }
        }
        let unsplitted = !border_split && assembled_whole;
        for (seam, x, end) in [
            (tail_seam, tail_x, line.last()),
            (head_seam, head_x, line.first()),
        ] {
            if seam && let (Some(x), Some(&end)) = (x, end) {
                seam_ends.push((end, x));
            }
        }
        for segment in segments {
            let piece = segment.points;
            let (lo, hi) = polyline_bbox(&piece);
            let is_micro = segment.single
                && !crosses
                && piece.len() >= 8
                && piece.iter().all(|p| p.iter().all(|c| c.is_finite()))
                && (hi - lo).norm() < extent * MICRO;
            let splined = polyline_to_spline(&piece).is_some();
            if splined && !is_micro {
                boxes.push(polyline_bbox(&piece));
                indices.push(LineIndex::build(&piece));
                lines.push(piece);
                ends.push(segment.ends);
                whole_m.push(unsplitted.then(|| line_m.clone()));
            }
        }
    }

    // The late tangence re-split: walks that fired the pair's tangence
    // flag after earlier lines were assembled whole re-split those lines
    // at their tangent minima now (the reference's tangent-node pieces).
    if tangence_fired && untrimmed {
        for k in (0..lines.len()).rev() {
            let Some(m) = &whole_m[k] else {
                continue;
            };
            let ranges = tangent_split_ranges(m, lines[k].len(), true);
            if ranges.len() <= 1 {
                continue;
            }
            let base = lines[k].clone();
            let base_ends = ends[k];
            let mut replacement: Vec<WalkSegment> = Vec::new();
            for (s, e) in &ranges {
                let piece = base[*s..=*e].to_vec();
                let (lo, hi) = polyline_bbox(&piece);
                let is_micro = piece.len() >= 8
                    && piece.iter().all(|p| p.iter().all(|c| c.is_finite()))
                    && (hi - lo).norm() < extent * MICRO;
                if polyline_to_spline(&piece).is_some() && !is_micro {
                    replacement.push(WalkSegment {
                        points: piece,
                        ends: (
                            if *s == 0 { base_ends.0 } else { true },
                            if *e == base.len() - 1 {
                                base_ends.1
                            } else {
                                true
                            },
                        ),
                        single: false,
                    });
                }
            }
            if replacement.is_empty() {
                continue;
            }
            lines[k] = replacement[0].points.clone();
            ends[k] = replacement[0].ends;
            whole_m[k] = None;
            boxes[k] = polyline_bbox(&lines[k]);
            indices[k] = LineIndex::build(&lines[k]);
            for (offset, seg) in replacement[1..].iter().enumerate() {
                let at = k + 1 + offset;
                lines.insert(at, seg.points.clone());
                ends.insert(at, seg.ends);
                whole_m.insert(at, None);
                boxes.insert(at, polyline_bbox(&seg.points));
                indices.insert(at, LineIndex::build(&seg.points));
            }
        }
    }

    // The tangent-contact pairs' line-level dedup (the reference's
    // AddWLine): walks that stop at the same tangent contact from
    // different seeds cover the same ring side; a line whose sampled
    // points are all covered by the other lines is a duplicate piece.
    if tangence_fired && untrimmed && lines.len() > 1 {
        // The duplicate arcs are two walks over the same true branch: their
        // points sit on one polyline within the curve's own accuracy, two
        // orders below the ring separation at the touch.
        let cover = (extent * 1.0e-5).max(tol);
        let sample_step = 4usize;
        let mut drop: Vec<usize> = Vec::new();
        for k in 0..lines.len() {
            let line_k = &lines[k];
            let mut checked = 0usize;
            let mut covered_pts = 0usize;
            for (i, p) in line_k.iter().enumerate() {
                if i % sample_step != 0 {
                    continue;
                }
                checked += 1;
                let seen =
                    lines
                        .iter()
                        .zip(indices.iter())
                        .enumerate()
                        .any(|(j, (other, index))| {
                            j != k && !drop.contains(&j) && index.near(other, *p, cover)
                        });
                if seen {
                    covered_pts += 1;
                }
            }
            if checked > 0 && covered_pts == checked && line_k.len() >= 8 {
                drop.push(k);
            }
        }
        for k in drop.into_iter().rev() {
            lines.remove(k);
            ends.remove(k);
            whole_m.remove(k);
            boxes.remove(k);
            indices.remove(k);
        }
    }

    if lines.is_empty() {
        let curves = coincident_boundary_curves(a, b, &win_a, &win_b, extent);
        if !curves.is_empty() {
            return Ok(SurfacePairResult::Curves(curves));
        }
        if let Some(curve) = near_contact_corner_curve(a, b, &win_a, &win_b, tol) {
            return Ok(SurfacePairResult::Curves(vec![curve]));
        }
    }
    // The loop-gap completion walks: one directed continuation per
    // request, tried in both tangent orientations, appended as a
    // separate hard-ended piece (the reference keeps the re-seeded
    // piece as its own curve).
    let periods = [a.u_period(), a.v_period(), b.u_period(), b.v_period()];
    for req in bridges {
        if step_budget == 0 {
            break;
        }
        let gap = (req.from_pt - req.to_pt).norm();
        let max_arc = 2.0 * gap * 1.1;
        let snap = tol * 10.0;
        for direction in [1.0, -1.0] {
            if let Some(piece) = walk_gap_bridge(
                &joint,
                &periods,
                &[pas_base(0), pas_base(1), pas_base(2), pas_base(3)],
                fleche,
                tol,
                snap,
                max_arc,
                &req.from_x,
                req.to_pt,
                direction,
            ) {
                let (lo, hi) = polyline_bbox(&piece);
                let face_face = a.is_face_window() && b.is_face_window();
                // A micro bridge is the face-face seam-closed loop's
                // numerical gap, not a reference re-seeded piece.
                let is_micro = face_face
                    && piece.len() >= 8
                    && piece.iter().all(|p| p.iter().all(|c| c.is_finite()))
                    && (hi - lo).norm() < extent * MICRO;
                if !face_face || !is_micro {
                    if polyline_to_spline(&piece).is_some() {
                        boxes.push((lo, hi));
                        indices.push(LineIndex::build(&piece));
                        lines.push(piece);
                        ends.push((true, true));
                    }
                } else if req.seam_on_first {
                    // The reference splits the loop at the first face's
                    // seam: the gap becomes two micro arcs beside the loop.
                    let mid = piece.len() / 2;
                    let left = piece[..=mid].to_vec();
                    let right = piece[mid..].to_vec();
                    if polyline_to_spline(&left).is_some() && polyline_to_spline(&right).is_some() {
                        boxes.push(polyline_bbox(&left));
                        boxes.push(polyline_bbox(&right));
                        indices.push(LineIndex::build(&left));
                        indices.push(LineIndex::build(&right));
                        lines.push(left);
                        lines.push(right);
                        ends.push((true, true));
                        ends.push((true, true));
                    }
                } else if let Some(k) = lines.iter().position(|line| {
                    let m = extent * 1.0e-5;
                    (line.last().is_some_and(|p| (p - piece[0]).norm() <= m))
                        || (line.first().is_some_and(|p| (p - piece[0]).norm() <= m))
                }) {
                    // The second face's seam is interior: the gap closes
                    // the loop into one curve.
                    let starts_at_tail = lines[k]
                        .last()
                        .is_some_and(|p| (p - piece[0]).norm() <= extent * 1.0e-5);
                    let tail = if starts_at_tail {
                        piece[1..].to_vec()
                    } else {
                        let mut r = piece.clone();
                        r.reverse();
                        r[1..].to_vec()
                    };
                    lines[k].extend(tail);
                    boxes[k] = polyline_bbox(&lines[k]);
                    indices[k] = LineIndex::build(&lines[k]);
                } else if polyline_to_spline(&piece).is_some() {
                    boxes.push((lo, hi));
                    indices.push(LineIndex::build(&piece));
                    lines.push(piece);
                    ends.push((true, true));
                }
                break;
            }
        }
    }
    // Shared patch-boundary arcs are part of the intersection whether or
    // not interior curves also exist (the reference's boundary-coincidence
    // arcs beside the traced pieces). Their ends are hard: a boundary arc
    // meeting a transversal branch at a patch corner keeps the corner as a
    // curve endpoint instead of being spliced through it.
    for side in coincident_boundary_polylines(a, b, &win_a, &win_b, extent) {
        if polyline_to_spline(&side).is_some() {
            boxes.push(polyline_bbox(&side));
            indices.push(LineIndex::build(&side));
            lines.push(side);
            ends.push((true, true));
        }
    }
    if let Some(known) = known {
        part_from_known(&mut lines, &mut ends, known);
    }
    stitch(&mut lines, &mut ends, extent * 5.0e-4);
    drop_covered_lines(&mut lines, &mut ends, extent * 1.0e-5);
    boxes.clear();
    indices.clear();
    for line in &lines {
        boxes.push(polyline_bbox(line));
        indices.push(LineIndex::build(line));
    }
    // Snap curve ends that stopped just short of a shared patch corner onto
    // the exact corner: near a singular corner the walk's deflection gate
    // ends a few steps early, and the branches meeting there must share the
    // exact vertex.
    let corner_tol = 1.0e-6 * extent.max(1.0);
    let mut corners: Vec<Point3<f64>> = Vec::new();
    let corners_of = |ps: &dyn ParamSurface, win: &Window| -> Vec<Point3<f64>> {
        let mut out = Vec::new();
        for u in [win.0.0, win.0.1] {
            for v in [win.1.0, win.1.1] {
                if let Ok(p) = ps.point(u, v) {
                    out.push(p);
                }
            }
        }
        out
    };
    let ca = corners_of(a, &win_a);
    let cb = corners_of(b, &win_b);
    for p in &ca {
        if cb.iter().any(|q| (*q - *p).norm() <= corner_tol)
            && corners.iter().all(|c| (*c - *p).norm() > corner_tol)
        {
            corners.push(*p);
        }
    }
    for q in &cb {
        if ca.iter().any(|p| (*p - *q).norm() <= corner_tol)
            && corners.iter().all(|c| (*c - *q).norm() > corner_tol)
        {
            corners.push(*q);
        }
    }
    let snap_radius = extent * 5.0e-3;
    let snap_end = |p: &mut Point3<f64>| {
        let mut best = snap_radius;
        let mut target = None;
        for c in &corners {
            let d = (*c - *p).norm();
            if d < best {
                best = d;
                target = Some(*c);
            }
        }
        if let Some(c) = target {
            *p = c;
        }
    };
    for line in &mut lines {
        let n = line.len();
        if n > 0 {
            snap_end(&mut line[0]);
            if n > 1 {
                snap_end(&mut line[n - 1]);
            }
        }
    }
    // Collapsed-edge poles lying on the other carrier are isolated contact
    // points when no walked branch ends there (the reference's pole rule: a
    // pole on the other surface where no arc ends touches it alone).
    let pole_tol = (extent * 1.0e-7).max(tol * 1.0e-3);
    let on_tol = tol.max(extent * 1.0e-7);
    let poles_a = surface_poles(a, &win_a, extent);
    let poles_b = surface_poles(b, &win_b, extent);
    for (pole, other, other_win, other_poles) in [
        (&poles_a, b, &win_b, &poles_b),
        (&poles_b, a, &win_a, &poles_a),
    ] {
        let center = [
            0.5 * (other_win.0.0 + other_win.0.1),
            0.5 * (other_win.1.0 + other_win.1.1),
        ];
        for p in pole.iter() {
            let shared = other_poles.iter().any(|q| (*q - *p).norm() <= on_tol);
            let projected =
                project_param(other, *p, center, other_win).is_some_and(|(_, dist)| dist <= on_tol);
            if (shared || projected)
                && touch_points
                    .iter()
                    .all(|q| (*q - *p).norm() > pole_tol * 100.0)
            {
                touch_points.push(*p);
            }
        }
    }
    // Isolated tangent touches ride beside the curves (a rank-four tangency
    // seed or a mesh-contact point that leaves no branch to walk).
    let mut isolated: Vec<Point3<f64>> = Vec::new();
    let mut add_isolated = |point: Point3<f64>| {
        let on_line = lines
            .iter()
            .zip(indices.iter())
            .any(|(line, index)| index.near(line, point, (extent * 1.0e-3).max(tol)));
        if !on_line
            && isolated
                .iter()
                .all(|q| (*q - point).norm() > extent * 1.0e-6)
        {
            isolated.push(point);
        }
    };
    for point in &touch_points {
        add_isolated(*point);
    }
    for seed in &seeds {
        if let Some(point) = isolated_pair_touch(&joint, seed, tol) {
            add_isolated(point);
        }
    }
    if !isolated.is_empty() {
        return Ok(match finish(lines) {
            SurfacePairResult::Empty => SurfacePairResult::Points(isolated),
            SurfacePairResult::Curves(curves) => SurfacePairResult::Mixed {
                curves,
                points: isolated,
            },
            other => other,
        });
    }
    Ok(finish(lines))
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

    #[test]
    fn implicit_seam_cuts_find_the_axis_seam_once_per_turn() {
        let cylinder = ocad_geom::Cylinder::try_new(
            point![0.0, 0.0, 0.0],
            vector![1.0, 0.0, 0.0],
            vector![0.0, 0.0, 1.0],
            vector![0.0, -1.0, 0.0],
            1.0,
        )
        .unwrap();
        let imp = AnalyticSurface::Cylinder(cylinder);
        let pts: Vec<Point3<f64>> = (0..=64)
            .map(|k| {
                let angle = -std::f64::consts::FRAC_PI_2 + std::f64::consts::TAU * k as f64 / 64.0;
                point![0.0, -angle.sin(), angle.cos()]
            })
            .collect();
        let cuts = implicit_seam_cuts(&imp, &pts);
        assert_eq!(cuts, vec![16]);
    }

    /// A parabolic sheet z = u^2 over the unit square in (x, y): the
    /// restricted level of the plane z = 0 has a double zero along u = 0,
    /// whose tangent the valley check reports.
    struct ParabolicSheet;

    impl ParamSurface for ParabolicSheet {
        fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, GeomError> {
            Ok(point![u, v, u * u])
        }
        fn derivatives(&self, u: f64, _v: f64) -> Result<(Vector3<f64>, Vector3<f64>), GeomError> {
            Ok((vector![1.0, 0.0, 2.0 * u], vector![0.0, 1.0, 0.0]))
        }
        fn window(&self) -> ((f64, f64), (f64, f64)) {
            ((-1.0, 1.0), (-1.0, 1.0))
        }
        fn anchor(&self) -> Point3<f64> {
            point![0.0, 0.0, 0.0]
        }
        fn extent_hint(&self) -> f64 {
            2.0
        }
    }

    /// A saddle sheet z = u * v: the restricted level of the plane z = 0
    /// has a full-rank gradient Jacobian at the crossing.
    struct SaddleSheet;

    impl ParamSurface for SaddleSheet {
        fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, GeomError> {
            Ok(point![u, v, u * v])
        }
        fn derivatives(&self, u: f64, v: f64) -> Result<(Vector3<f64>, Vector3<f64>), GeomError> {
            Ok((vector![1.0, 0.0, v], vector![0.0, 1.0, u]))
        }
        fn window(&self) -> ((f64, f64), (f64, f64)) {
            ((-1.0, 1.0), (-1.0, 1.0))
        }
        fn anchor(&self) -> Point3<f64> {
            point![0.0, 0.0, 0.0]
        }
        fn extent_hint(&self) -> f64 {
            2.0
        }
    }

    #[test]
    fn level_valley_tangent_finds_the_double_zero_direction() {
        let plane = analytic_plane_z(0.0);
        let view = ImplicitView::of(&plane).unwrap();
        let win = ((-1.0, 1.0), (-1.0, 1.0));
        let sheet = ParabolicSheet;
        let t = level_valley_tangent(&view, &sheet, [0.0, 0.25], &win, None).unwrap();
        assert!(t[0].abs() < 1.0e-6, "tangent must run along v: {t:?}");
        assert!((t[1].abs() - 1.0).abs() < 1.0e-6, "{t:?}");
        assert!(level_valley_tangent(&view, &sheet, [0.0, -1.0], &win, None).is_none());
        assert!(level_valley_tangent(&view, &SaddleSheet, [0.0, 0.0], &win, None).is_none());
    }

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

    /// A plane lying on a window border of the parametric carrier: the
    /// whole border is the intersection and is emitted once as one curve
    /// (the tangent border case), without duplicate walked fragments.
    #[test]
    fn implicit_plane_on_a_window_border_emits_the_border_curve() {
        let extr = ExtrusionCircle {
            center: point![0.0, 0.0, 0.0],
            r: 2.0,
            v_window: (0.0, 1.0),
        };
        let plane = analytic_plane_z(1.0);
        let r = march_imp_param(&plane, &extr, &Tolerances::spike()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected one border curve, got {r:?}");
        };
        assert_eq!(curves.len(), 1, "one border curve, no duplicates");
        let sample = sample_polyline(&curves[0]);
        assert!(sample.len() >= 8);
        for p in &sample {
            assert!((p.z - 1.0).abs() < 1e-6, "off the plane: {p:?}");
            let radial = p.x.hypot(p.y);
            assert!((radial - 2.0).abs() < 1e-2, "off the border: {p:?}");
        }
    }

    /// Two crossing triangles meet in the middle of the stretch they share,
    /// not wherever roundoff puts it; ones whose stretches are apart miss.
    #[test]
    fn crossing_triangles_meet_in_the_middle_of_their_common_stretch() {
        let upright = |z: f64| MeshTri {
            a: point![-1.0, 0.0, z],
            b: point![1.0, 0.0, z],
            c: point![0.0, 0.0, z + 2.0],
            ua: [0.0, 0.0],
            ub: [1.0, 0.0],
            uc: [0.0, 1.0],
        };
        let across = MeshTri {
            a: point![0.0, -1.0, 0.0],
            b: point![0.0, 1.0, 0.0],
            c: point![0.0, 0.0, 2.0],
            ..upright(0.0)
        };
        let (at, of_p, of_q) = tri_tri_pair(&upright(1.0), &across).unwrap();
        assert!((at - point![0.0, 0.0, 1.5]).norm() < 1.0e-12, "{at:?}");
        assert!((of_p[0] - 0.375).abs() < 1.0e-12 && (of_p[1] - 0.25).abs() < 1.0e-12);
        assert!((of_q[0] - 0.125).abs() < 1.0e-12 && (of_q[1] - 0.75).abs() < 1.0e-12);
        assert!(tri_tri_pair(&upright(2.5), &across).is_none());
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
                let zmin = sample.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
                let zmax = sample.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
                assert!(
                    (zmin + 10.0).abs() < 1.0e-4 && (zmax - 10.0).abs() < 1.0e-4,
                    "the ruling lands on the window borders: z [{zmin}, {zmax}]"
                );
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

    /// The forced-start form walks from one solved seed: one lens ruling,
    /// endpoints included in the walked span.
    #[test]
    fn forced_start_traces_a_single_lens_ruling() {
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
        let h = 1.75f64.sqrt();
        let ua = h.atan2(1.5);
        let ub = h.atan2(-1.5);
        let r = march_param_pair_from(&a, &b, &Tolerances::spike(), [ua, 0.0, ub, 0.0]).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected one curve from the forced start, got {r:?}");
        };
        assert_eq!(curves.len(), 1, "the forced start traces one line");
        let sample = sample_polyline(&curves[0]);
        let zmin = sample.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        let zmax = sample.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
        assert!((zmin + 10.0).abs() < 1.0e-4 && (zmax - 10.0).abs() < 1.0e-4);
        for p in &sample {
            let da = (point![p.x, p.y, 0.0] - point![0.0, 0.0, 0.0]).norm();
            let db = (point![p.x, p.y, 0.0] - point![3.0, 0.0, 0.0]).norm();
            assert!((da - 2.0).abs() < 1.0e-3 && (db - 2.0).abs() < 1.0e-3);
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

    #[test]
    fn record_walk_endpoint_snaps_a_border_point_within_dedup_spacing() {
        let mut sink = vec![point![1.0, 0.0, 0.0019]];
        let mut metrics = vec![0.5];
        let mut params = vec![[0.0; 4]];
        record_walk_endpoint(
            &mut sink,
            &mut metrics,
            &mut params,
            [1.0, 2.0, 3.0, 4.0],
            point![1.0, 0.0, 0.0],
            0.9,
            0.0038,
        );
        assert_eq!(sink, vec![point![1.0, 0.0, 0.0]]);
        assert_eq!(metrics, vec![0.9]);
        assert_eq!(params, vec![[1.0, 2.0, 3.0, 4.0]]);
        record_walk_endpoint(
            &mut sink,
            &mut metrics,
            &mut params,
            [4.0, 3.0, 2.0, 1.0],
            point![0.0, 0.0, 0.0],
            0.1,
            0.0038,
        );
        assert_eq!(sink.len(), 2);
        assert_eq!(metrics, vec![0.9, 0.1]);
        assert_eq!(params, vec![[1.0, 2.0, 3.0, 4.0], [4.0, 3.0, 2.0, 1.0]]);
    }

    /// The bug29807 i5002 pair (two DRAW cones, one quasi-cylindrical):
    /// both intersection branches are closed loops whose walk ends on the
    /// carriers' angular seam. The border arrival (a retrace stop within
    /// one resolution of the seam) lands the end exactly on it, so every
    /// branch's two ends coincide — without it one loop stops ~2e-5 short
    /// and its ends will not weld.
    #[test]
    fn quasi_cylindrical_cone_loops_close_on_the_seam() {
        let cone = |origin: [f64; 3], x: [f64; 3], y: [f64; 3], r: f64, semi_deg: f64| {
            let semi = semi_deg.to_radians();
            let v_zero = r / semi.tan();
            let apex = point![origin[0], origin[1], origin[2]] - vector![0.0, 0.0, 1.0] * v_zero;
            AnalyticSurface::Cone(
                ocad_geom::Cone::try_new(
                    apex,
                    vector![0.0, 0.0, 1.0],
                    vector![x[0], x[1], x[2]],
                    vector![y[0], y[1], y[2]],
                    semi,
                )
                .unwrap()
                .with_v_zero(v_zero),
            )
        };
        let a = cone(
            [11.4307383137554, 3.49999999999979, -89.7537975119388],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            80.00072567014229,
            9.45659107381736,
        );
        let b = cone(
            [-3.6479413426839, -11.578679656441, -89.9782110643133],
            [0.0, 1.0, 0.0],
            [-1.0, 0.0, 0.0],
            5.0,
            0.250951325477062,
        );
        let tol = Tolerances {
            linear: 1.0e-4,
            angular: 1.0e-12,
        };
        let r = crate::intersect_analytic(&a, &b, &tol).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 2, "two closed branches");
        for curve in &curves {
            let pts = sample_polyline(curve);
            let gap = (pts[0] - pts[pts.len() - 1]).norm();
            // The seam ends weld in the partition builder (1e-7); the
            // arrival's own correction gate keeps them an order below it.
            assert!(gap < 1.0e-7, "branch ends apart by {gap:e}");
        }
    }

    /// The bug23176 pair (a quasi-cylindrical cone and a cylinder with
    /// parallel axes, restored analytically from the corpus draw files):
    /// two near-tangent branches. One branch's walk stalls at the branch
    /// touch ~1.076 before closing; the loop-gap completion bridge walks
    /// the gap through the angular seam as its own hard-ended piece.
    #[test]
    fn line_index_parity_with_naive_scan() {
        let mut line = Vec::new();
        let mut x = 0.123456789f64;
        for _i in 0..600 {
            x = x * 1.7 + 0.31;
            let y = (x * 12.9898).sin() * 3.0;
            let z = (x * 78.233).cos() * 0.5;
            line.push(Point3::new(x.fract() * 40.0, y, z));
        }
        let index = LineIndex::build(&line);
        let mut pr = 0.987654321f64;
        let mut checked = 0usize;
        for k in 0..4000 {
            pr = pr * 1.13 + 0.7;
            let p = Point3::new(
                pr.fract() * 42.0 - 1.0,
                (pr * 3.7).sin() * 3.2,
                (pr * 9.1).cos() * 0.6,
            );
            let floor = 1.0e-4 * (1.0 + (k % 7) as f64 * 12.0);
            let naive = near_bbox(
                &polyline_bbox(&line).0,
                &polyline_bbox(&line).1,
                p,
                floor * 4.0,
            ) && near_polyline(&line, p, floor);
            let hashed = index.near(&line, p, floor);
            assert_eq!(naive, hashed, "parity break at k={k} floor={floor}");
            checked += naive as usize;
        }
        assert!(checked > 10, "probe never hits the line");
    }

    #[test]
    fn near_tangent_cylinder_cone_branch_gets_the_gap_arc() {
        let axis = vector![-0.93969262078590854, 0.34202014332566877, 0.0];
        let semi = 1.5668389936197462f64;
        let r1 = 156.70305356996514;
        let v_zero = r1 / semi.tan();
        let apex = point![
            -531.89069676872464,
            28.254400967036187,
            -0.0051904731220062264
        ] - axis * v_zero;
        let a = AnalyticSurface::Cone(
            ocad_geom::Cone::try_new(
                apex,
                axis,
                vector![0.0, 0.0, -1.0],
                vector![-0.34202014332566877, -0.93969262078590854, 0.0],
                semi,
            )
            .unwrap()
            .with_v_zero(v_zero),
        );
        let b = AnalyticSurface::Cylinder(
            ocad_geom::Cylinder::try_new(
                point![-212.8829589484819, -89.000367684101306, 30.468033867163403],
                axis,
                vector![0.0, 0.0, -1.0],
                vector![-0.34202014332566877, -0.93969262078590854, 0.0],
                204.0473341228325,
            )
            .unwrap(),
        );
        let tol = Tolerances {
            linear: 1.0e-7,
            angular: 1.0e-12,
        };
        let r = crate::intersect_analytic(&a, &b, &tol).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 4, "long arc, gap arc, two split arcs");
        let lengths: Vec<f64> = curves
            .iter()
            .map(|c| match c {
                SectionCurve::Spline(s) => {
                    let (lo, hi) = s.domain();
                    let n = 4096;
                    (0..n)
                        .map(|k| {
                            let t0 = lo + (hi - lo) * k as f64 / n as f64;
                            let t1 = lo + (hi - lo) * (k + 1) as f64 / n as f64;
                            (s.point(t1).unwrap() - s.point(t0).unwrap()).norm()
                        })
                        .sum()
                }
                other => panic!("expected splines, got {other:?}"),
            })
            .collect();
        assert!(
            lengths
                .iter()
                .any(|l| (l - 1.0763736344442598).abs() < 1.0e-6),
            "the bridged gap arc is present: {lengths:?}"
        );
        assert!(
            lengths.iter().any(|l| (l - 1280.9909353).abs() < 1.0e-3),
            "the long stalled arc is present: {lengths:?}"
        );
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
            SectionCurve::Parabola(par) => (-8..=8).map(|k| par.point(k as f64)).collect(),
            SectionCurve::Hyperbola(hyp) => (-4..=4).map(|k| hyp.point(k as f64)).collect(),
            SectionCurve::Line(l) => (0..32).map(|k| l.point(k as f64 / 31.0)).collect(),
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::excessive_precision, clippy::panic)]
mod resolution_tests {
    use super::*;

    #[derive(Clone, Copy)]
    struct FixedSurface {
        u_res: f64,
        v_res: f64,
        win: Window,
    }

    impl ParamSurface for FixedSurface {
        fn point(&self, _u: f64, _v: f64) -> Result<Point3<f64>, GeomError> {
            Ok(Point3::origin())
        }
        fn derivatives(&self, _u: f64, _v: f64) -> Result<(Vector3<f64>, Vector3<f64>), GeomError> {
            Ok((Vector3::zeros(), Vector3::zeros()))
        }
        fn window(&self) -> Window {
            self.win
        }
        fn anchor(&self) -> Point3<f64> {
            Point3::origin()
        }
        fn extent_hint(&self) -> f64 {
            1.0
        }
        fn u_resolution(&self, _r3d: f64) -> f64 {
            self.u_res
        }
        fn v_resolution(&self, _r3d: f64) -> f64 {
            self.v_res
        }
    }

    #[test]
    fn walk_resolutions_follow_the_reference_pas_init_rules() {
        let small = FixedSurface {
            u_res: 1.0e-10,
            v_res: 1.0e-10,
            win: ((0.0, 1.0), (0.0, 1.0)),
        };
        let reso = walk_resolutions(&small, &small, &small.win, &small.win);
        for value in reso {
            assert!((value - 1.0e-10).abs() <= 1.0e-22);
        }
        let wide = FixedSurface {
            u_res: 1.0e-10,
            v_res: 1.0e-10,
            win: ((0.0, 100.0), (0.0, 100.0)),
        };
        let reso = walk_resolutions(&wide, &wide, &wide.win, &wide.win);
        for value in reso {
            assert!((value - 1.0e-8).abs() <= 1.0e-20, "{value:e}");
        }
        let coarse = FixedSurface {
            u_res: 5.0e-7,
            v_res: 5.0e-7,
            win: ((0.0, 1.0), (0.0, 1.0)),
        };
        let reso = walk_resolutions(&coarse, &coarse, &coarse.win, &coarse.win);
        let expected = 0.2 * 1.0e-3 * 1.0e-5;
        for value in reso {
            assert!((value - expected).abs() <= expected * 1.0e-12, "{value:e}");
        }
    }

    #[test]
    fn trait_default_resolution_is_the_reference_parametric_rule() {
        let default_surface = DefaultSurface;
        assert!((default_surface.u_resolution(1.0e-7) - 1.0e-9).abs() <= 1.0e-20);
        assert!((default_surface.v_resolution(1.0e-7) - 1.0e-9).abs() <= 1.0e-20);
    }

    struct CrossSheetA;

    impl ParamSurface for CrossSheetA {
        fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, GeomError> {
            Ok(nalgebra::point![u, v, 0.0])
        }
        fn derivatives(&self, _u: f64, _v: f64) -> Result<(Vector3<f64>, Vector3<f64>), GeomError> {
            Ok((
                nalgebra::vector![1.0, 0.0, 0.0],
                nalgebra::vector![0.0, 1.0, 0.0],
            ))
        }
        fn window(&self) -> Window {
            ((0.0, 1.0), (0.0, 1.0))
        }
        fn anchor(&self) -> Point3<f64> {
            Point3::origin()
        }
        fn extent_hint(&self) -> f64 {
            1.0
        }
        fn is_spline(&self) -> bool {
            true
        }
        fn mesh_counts(&self) -> Option<(usize, usize)> {
            Some((15, 15))
        }
        fn u_resolution(&self, _r3d: f64) -> f64 {
            1.0e-9
        }
        fn v_resolution(&self, _r3d: f64) -> f64 {
            1.0e-9
        }
    }

    struct CrossSheetB;

    impl ParamSurface for CrossSheetB {
        fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, GeomError> {
            Ok(nalgebra::point![u, v, 2.0 * u - 1.0])
        }
        fn derivatives(&self, _u: f64, _v: f64) -> Result<(Vector3<f64>, Vector3<f64>), GeomError> {
            Ok((
                nalgebra::vector![1.0, 0.0, 2.0],
                nalgebra::vector![0.0, 1.0, 0.0],
            ))
        }
        fn window(&self) -> Window {
            ((0.0, 1.0), (0.0, 1.0))
        }
        fn anchor(&self) -> Point3<f64> {
            Point3::origin()
        }
        fn extent_hint(&self) -> f64 {
            1.0
        }
        fn is_spline(&self) -> bool {
            true
        }
        fn mesh_counts(&self) -> Option<(usize, usize)> {
            Some((15, 15))
        }
        fn u_resolution(&self, _r3d: f64) -> f64 {
            1.0e-9
        }
        fn v_resolution(&self, _r3d: f64) -> f64 {
            1.0e-9
        }
    }

    #[test]
    fn high_tolerance_walk_uses_resolution_not_the_face_tolerance() {
        let tol = Tolerances {
            linear: 2.0e-3,
            angular: 1.0e-12,
        };
        let result = march_param_pair(&CrossSheetA, &CrossSheetB, &tol).unwrap();
        let SurfacePairResult::Curves(curves) = result else {
            panic!("expected a walked curve, got {result:?}");
        };
        assert!(!curves.is_empty());
    }

    struct SmallSheet;

    impl ParamSurface for SmallSheet {
        fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, GeomError> {
            Ok(nalgebra::point![u, v, 0.0])
        }
        fn derivatives(&self, _u: f64, _v: f64) -> Result<(Vector3<f64>, Vector3<f64>), GeomError> {
            Ok((
                nalgebra::vector![1.0, 0.0, 0.0],
                nalgebra::vector![0.0, 1.0, 0.0],
            ))
        }
        fn window(&self) -> Window {
            ((0.0, 0.001), (0.0, 0.001))
        }
        fn anchor(&self) -> Point3<f64> {
            Point3::origin()
        }
        fn extent_hint(&self) -> f64 {
            10.0
        }
    }

    #[test]
    fn finite_window_work_box_follows_the_sampled_geometry_scale() {
        let sheet = SmallSheet;
        let box_ = work_box(&sheet, &sheet, None);
        assert!(
            box_.extent > 0.0 && box_.extent < 0.01,
            "extent={}",
            box_.extent
        );
    }

    struct DefaultSurface;

    impl ParamSurface for DefaultSurface {
        fn point(&self, _u: f64, _v: f64) -> Result<Point3<f64>, GeomError> {
            Ok(Point3::origin())
        }
        fn derivatives(&self, _u: f64, _v: f64) -> Result<(Vector3<f64>, Vector3<f64>), GeomError> {
            Ok((Vector3::zeros(), Vector3::zeros()))
        }
        fn window(&self) -> Window {
            ((0.0, 1.0), (0.0, 1.0))
        }
        fn anchor(&self) -> Point3<f64> {
            Point3::origin()
        }
        fn extent_hint(&self) -> f64 {
            1.0
        }
    }
}
