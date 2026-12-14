//! Geometric extrema: the isolated extremum distances between two curves,
//! a curve and a surface, or two surfaces, over the carriers' accessible
//! windows (docs/tech-selection.md §32; the reference engines' proven shape
//! is recorded there).
//!
//! Three tiers mirror the reference dispatch:
//!
//! * **analytic ladder** ([`analytic`]): closed forms for line×line,
//!   line×circle, circle×circle (same plane), circle×sphere, line×plane,
//!   and plane×plane — including the trimmed-window parallel arbitration
//!   the reference applies to parallel lines, concentric circles, and a
//!   circle against its own axis line (the corpus pins those verdicts);
//! * **generic search** ([`search`]): deterministic grid seeding plus a
//!   bounded local refinement for the free carriers and for the pairs the
//!   ladder declines;
//! * a **port view** ([`CurveCarrier`] / [`SurfaceCarrier`]) that lets the
//!   callers hand over bare analytic payloads with windows, or generic
//!   port objects.
//!
//! The output contract distinguishes the empty pair, the parallel pair
//! (infinitely many solutions at one distance — the corpus's infinite
//! verdict), and the isolated solutions. Every comparison runs at the
//! kernel's shared precision scale ([`ocad_kernel::precision`]) — the
//! engine declares no tolerances of its own.

pub mod analytic;
pub mod search;

use nalgebra::{Point3, Vector3};
use ocad_geom::{Circle3, GeomError, Line3, ParamCurve3, Plane, Sphere};
use ocad_kernel::precision::{ANGULAR, LINEAR, REAL_EPSILON, SQUARE_LINEAR};

/// One isolated extremum: the pair of points, the parameters that attain
/// them, and the squared distance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Extremum {
    /// Point on the first carrier.
    pub point_a: Point3<f64>,
    /// Point on the second carrier.
    pub point_b: Point3<f64>,
    /// The squared distance between the two points.
    pub sq_dist: f64,
    /// The parameters on the first carrier.
    pub params_a: SideParams,
    /// The parameters on the second carrier.
    pub params_b: SideParams,
}

/// The parameters of one side of an extremum: one value for a curve
/// carrier, two for a surface carrier.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SideParams {
    /// The curve parameter.
    Curve(f64),
    /// The surface `(u, v)`.
    Surface(f64, f64),
}

impl SideParams {
    /// The leading parameter (the curve parameter, or the surface `u`) —
    /// what the window admission checks.
    fn leading(&self) -> f64 {
        match *self {
            SideParams::Curve(t) => t,
            SideParams::Surface(u, _) => u,
        }
    }
}

impl Extremum {
    /// Builds a curve×curve solution.
    pub fn curves(ta: f64, pa: Point3<f64>, tb: f64, pb: Point3<f64>) -> Self {
        Extremum {
            point_a: pa,
            point_b: pb,
            sq_dist: (pa - pb).norm_squared(),
            params_a: SideParams::Curve(ta),
            params_b: SideParams::Curve(tb),
        }
    }

    /// Builds a curve×surface solution (surface first is the caller's
    /// re-map).
    pub fn curve_surface(t: f64, pc: Point3<f64>, uv: (f64, f64), ps: Point3<f64>) -> Self {
        Extremum {
            point_a: pc,
            point_b: ps,
            sq_dist: (pc - ps).norm_squared(),
            params_a: SideParams::Curve(t),
            params_b: SideParams::Surface(uv.0, uv.1),
        }
    }

    /// Builds a surface×surface solution.
    pub fn surfaces(uv1: (f64, f64), p1: Point3<f64>, uv2: (f64, f64), p2: Point3<f64>) -> Self {
        Extremum {
            point_a: p1,
            point_b: p2,
            sq_dist: (p1 - p2).norm_squared(),
            params_a: SideParams::Surface(uv1.0, uv1.1),
            params_b: SideParams::Surface(uv2.0, uv2.1),
        }
    }

    /// The leading parameter on the first carrier.
    pub fn param_a(&self) -> f64 {
        self.params_a.leading()
    }

    /// The leading parameter on the second carrier.
    pub fn param_b(&self) -> f64 {
        self.params_b.leading()
    }
}

/// The outcome of one extrema query.
#[derive(Debug, Clone, PartialEq)]
pub enum PairExtrema {
    /// No solution inside the windows.
    Empty,
    /// Parallel carriers: every pair of corresponding points sits at the
    /// same distance (the corpus's infinite-solutions verdict).
    Parallel {
        /// The constant squared distance between corresponding points.
        sq_dist: f64,
    },
    /// The isolated solutions, unordered.
    Points(Vec<Extremum>),
}

impl PairExtrema {
    /// Drops solutions outside either curve carrier's window (periodic
    /// carriers wrap their parameters first). The reference filters the
    /// elementary results against the windows with an epsilon-scale slack;
    /// the same slack applies here.
    pub(crate) fn filtered(self, a: &CurveCarrier, b: &CurveCarrier) -> PairExtrema {
        match self {
            PairExtrema::Points(points) => {
                let kept: Vec<Extremum> = points
                    .into_iter()
                    .filter(|e| a.admits(e.param_a()) && b.admits(e.param_b()))
                    .collect();
                if kept.is_empty() {
                    PairExtrema::Empty
                } else {
                    PairExtrema::Points(kept)
                }
            }
            other => other,
        }
    }
}

// ---------------------------------------------------------------------------
// Carrier port views
// ---------------------------------------------------------------------------

/// The curve view one query hands over: an analytic payload with its
/// accessible window, or a generic port object whose own bounds are the
/// window.
#[derive(Clone, Copy)]
pub enum CurveCarrier<'a> {
    /// A straight carrier: the parameter is arc length along the line.
    /// The window may be unbounded on either side.
    Line {
        /// The underlying infinite line.
        line: &'a Line3,
        /// The accessible parameter window `(u_min, u_max)`.
        window: (f64, f64),
    },
    /// A circular carrier: the parameter is the angle in the carrier's own
    /// frame. The window wraps with 2π.
    Circle {
        /// The underlying full circle.
        circle: &'a Circle3,
        /// The accessible angular window `(u_min, u_max)`.
        window: (f64, f64),
    },
    /// Any other carrier through the parametric port; its bounds are the
    /// window.
    Generic(&'a dyn ParamCurve3),
}

impl<'a> CurveCarrier<'a> {
    /// The accessible window.
    pub(crate) fn window(&self) -> (f64, f64) {
        match self {
            CurveCarrier::Line { window, .. } | CurveCarrier::Circle { window, .. } => *window,
            CurveCarrier::Generic(c) => c.bounds(),
        }
    }

    /// Position at `t`.
    pub(crate) fn point(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        match self {
            CurveCarrier::Line { line, .. } => Ok(line.point(t)),
            CurveCarrier::Circle { circle, .. } => Ok(circle.point(t)),
            CurveCarrier::Generic(c) => c.value(t),
        }
    }

    /// First derivative at `t`.
    pub(crate) fn derivative(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        match self {
            CurveCarrier::Line { line, .. } => Ok(line.derivative()),
            CurveCarrier::Circle { circle, .. } => Ok(circle.derivative(t)),
            CurveCarrier::Generic(c) => c.d1(t),
        }
    }

    /// Whether the carrier wraps with the returned period (`None` for open
    /// carriers).
    pub(crate) fn period(&self) -> Option<f64> {
        match self {
            CurveCarrier::Circle { .. } => Some(std::f64::consts::TAU),
            _ => None,
        }
    }

    /// Whether `t` (period-wrapped for periodic carriers) sits in the
    /// accessible window, with an epsilon-scale slack.
    pub(crate) fn admits(&self, t: f64) -> bool {
        let (lo, hi) = self.window();
        let t = match self.period() {
            Some(period) => wrap_into(t, lo, lo + period),
            None => t,
        };
        t >= lo - REAL_EPSILON && t <= hi + REAL_EPSILON
    }
}

/// The surface view: the analytic payloads the ladder covers, or a generic
/// parametric surface.
#[derive(Clone, Copy)]
pub enum SurfaceCarrier<'a> {
    /// An infinite plane.
    Plane(&'a Plane),
    /// A full sphere.
    Sphere(&'a Sphere),
    /// Any other carrier through the parametric-surface port.
    Param(&'a dyn crate::ParamSurface),
}

impl<'a> SurfaceCarrier<'a> {
    /// Position at `(u, v)`.
    pub(crate) fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, GeomError> {
        match self {
            SurfaceCarrier::Plane(p) => Ok(p.point(u, v)),
            SurfaceCarrier::Sphere(s) => Ok(s.point(u, v)),
            SurfaceCarrier::Param(s) => s.point(u, v),
        }
    }

    /// The surface parameters of a nearby point: the exact analytic
    /// inverses for the ladder payloads, `None` for the generic port (its
    /// callers seed their own projections).
    pub fn parameters_of(&self, p: Point3<f64>) -> Option<(f64, f64)> {
        match self {
            SurfaceCarrier::Plane(pl) => {
                let rel = p - pl.origin();
                Some((rel.dot(&pl.u_dir()), rel.dot(&pl.v_dir())))
            }
            SurfaceCarrier::Sphere(s) => {
                let rel = p - s.center();
                let v = ocad_math::deterministic::asin(
                    (rel.dot(&s.z_dir()) / s.radius()).clamp(-1.0, 1.0),
                );
                let cos_v = ocad_math::deterministic::cos(v);
                if cos_v.abs() < ANGULAR {
                    return Some((0.0, v));
                }
                let x = rel.dot(&s.x_dir()) / cos_v / s.radius();
                let y = rel.dot(&s.y_dir()) / cos_v / s.radius();
                let u = ocad_math::deterministic::atan2(y, x);
                Some((u, v))
            }
            SurfaceCarrier::Param(_) => None,
        }
    }

    /// The nearest foot of `p` on the carrier with its parameters and the
    /// distance: the quadric families in closed form through their own
    /// parametric inverses, the generic port through a window grid seed
    /// plus damped Gauss-Newton refinement. `None` where no finite foot
    /// resolves (a degenerate window).
    pub fn point_surface(&self, p: Point3<f64>) -> Option<(Point3<f64>, (f64, f64), f64)> {
        match self {
            SurfaceCarrier::Plane(pl) => {
                let n = pl.normal();
                let foot = p - n * ((p - pl.origin()).dot(&n));
                let rel = foot - pl.origin();
                Some((
                    foot,
                    (rel.dot(&pl.u_dir()), rel.dot(&pl.v_dir())),
                    (p - foot).norm(),
                ))
            }
            SurfaceCarrier::Sphere(sp) => {
                let rel = p - sp.center();
                let len = rel.norm();
                if len < LINEAR {
                    return None;
                }
                let foot = sp.center() + rel * (sp.radius() / len);
                let uv = self.parameters_of(foot)?;
                Some((foot, uv, (p - foot).norm()))
            }
            _ => {
                // The quadric tubes (cylinder, cone, torus) and the
                // generic port: seed from the closed-form inverse where
                // it exists, else a window grid, then polish.
                let mut seed = self.parameters_of(p);
                if seed.is_none() {
                    let ((u0, u1), (v0, v1)) = self.param_window()?;
                    let n = 8usize;
                    let mut best = (f64::INFINITY, (u0, v0));
                    for i in 0..=n {
                        let u = u0 + (u1 - u0) * (i as f64 / n as f64);
                        for j in 0..=n {
                            let v = v0 + (v1 - v0) * (j as f64 / n as f64);
                            if let Ok(q) = self.point(u, v) {
                                let sq = (p - q).norm_squared();
                                if sq < best.0 {
                                    best = (sq, (u, v));
                                }
                            }
                        }
                    }
                    if best.0.is_finite() {
                        seed = Some(best.1);
                    }
                }
                let (mut u, mut v) = seed?;
                // Damped Gauss-Newton on d(u,v) = |S(u,v) - p|^2.
                for _ in 0..32 {
                    let Ok(q) = self.point(u, v) else {
                        break;
                    };
                    let derived = match self {
                        SurfaceCarrier::Param(port) => port.derivatives(u, v),
                        _ => numeric_derivatives(self, u, v),
                    };
                    let Ok((du, dv)) = derived else {
                        break;
                    };
                    let r = q - p;
                    let gu = r.dot(&du);
                    let gv = r.dot(&dv);
                    let h11 = du.dot(&du);
                    let h12 = du.dot(&dv);
                    let h22 = dv.dot(&dv);
                    let det = h11 * h22 - h12 * h12;
                    if !det.is_finite() || det.abs() <= 1.0e-30 {
                        break;
                    }
                    let delta_u = -(h22 * gu - h12 * gv) / det;
                    let delta_v = -(h11 * gv - h12 * gu) / det;
                    u += delta_u;
                    v += delta_v;
                    if delta_u * delta_u + delta_v * delta_v < 1.0e-24 {
                        break;
                    }
                }
                let ((u0, u1), (v0, v1)) = self
                    .param_window()
                    .unwrap_or(((-1.0e100, 1.0e100), (-1.0e100, 1.0e100)));
                u = u.clamp(u0.min(u1), u1.max(u0));
                v = v.clamp(v0.min(v1), v1.max(v0));
                let foot = self.point(u, v).ok()?;
                Some((foot, (u, v), (p - foot).norm()))
            }
        }
    }

    /// The accessible window when the carrier declares one (the generic
    /// port); `None` for the analytic payloads the ladder covers.
    pub(crate) fn param_window(&self) -> Option<((f64, f64), (f64, f64))> {
        match self {
            SurfaceCarrier::Param(s) => Some(s.window()),
            _ => None,
        }
    }
}

/// Wraps `t` into the half-open window `[lo, hi)`.
pub(crate) fn wrap_into(t: f64, lo: f64, hi: f64) -> f64 {
    let period = hi - lo;
    let mut t = t;
    while t < lo {
        t += period;
    }
    while t >= hi {
        t -= period;
    }
    t
}

/// The angle of `p` in the circle's own frame, normalized to `[0, 2π)`.
pub(crate) fn angle_on(circle: &Circle3, p: Point3<f64>) -> f64 {
    let v = p - circle.center();
    ocad_math::deterministic::atan2(v.dot(&circle.y_dir()), v.dot(&circle.x_dir()))
        .rem_euclid(std::f64::consts::TAU)
}

/// The extrema distances from `p` to a circle restricted to the window:
/// the in-plane direction's angle and its antipode, each adjusted into the
/// window's period with the parameter-scale angular slack. Returns
/// `(param, point, sq_dist)` sorted by distance. A direction at the
/// center is degenerate and yields nothing.
pub fn point_circle_windowed(
    p: Point3<f64>,
    circle: &Circle3,
    window: (f64, f64),
) -> Vec<(f64, Point3<f64>, f64)> {
    let axis = circle.normal();
    let foot = p - axis * ((p - circle.center()).dot(&axis));
    let mut out = Vec::new();
    let rel = foot - circle.center();
    let tol_u = LINEAR / circle.radius();
    if rel.norm_squared() > SQUARE_LINEAR {
        let base = angle_on(circle, foot);
        for theta in [base, base + std::f64::consts::PI] {
            // Adjust the candidate into the window's period and snap a
            // near-window-start wrap onto the start.
            let (lo, hi) = (window.0, window.0 + std::f64::consts::TAU);
            let mut theta = wrap_into(theta, lo, hi);
            if (theta - std::f64::consts::TAU - lo).abs() < tol_u {
                theta = lo;
            }
            if theta >= lo - tol_u && theta <= window.1 + tol_u {
                let q = circle.point(theta);
                out.push((theta, q, (p - q).norm_squared()));
            }
        }
    }
    out.sort_by(|a, b| a.2.total_cmp(&b.2));
    out
}

// ---------------------------------------------------------------------------
// Dispatch
// ---------------------------------------------------------------------------

/// The extrema between two curve carriers.
pub fn curve_curve(a: &CurveCarrier, b: &CurveCarrier) -> PairExtrema {
    let outcome = match (a, b) {
        (
            CurveCarrier::Line {
                line: l1,
                window: w1,
            },
            CurveCarrier::Line {
                line: l2,
                window: w2,
            },
        ) => analytic::line_line(l1, *w1, l2, *w2),
        (
            CurveCarrier::Line { line: l, window: w },
            CurveCarrier::Circle {
                circle: c,
                window: cw,
            },
        ) => analytic::line_circle(l, *w, c, *cw),
        (
            CurveCarrier::Circle {
                circle: c,
                window: cw,
            },
            CurveCarrier::Line { line: l, window: w },
        ) => analytic::line_circle_swapped(l, *w, c, *cw),
        (
            CurveCarrier::Circle {
                circle: c1,
                window: w1,
            },
            CurveCarrier::Circle {
                circle: c2,
                window: w2,
            },
        ) => analytic::circle_circle(c1, *w1, c2, *w2)
            .unwrap_or_else(|| search::curve_curve_generic(a, b)),
        _ => search::curve_curve_generic(a, b),
    };
    outcome.filtered(a, b)
}

/// The extrema between a curve carrier and a surface carrier.
pub fn curve_surface(c: &CurveCarrier, s: &SurfaceCarrier) -> PairExtrema {
    let outcome = match (c, s) {
        (CurveCarrier::Circle { circle, window }, SurfaceCarrier::Sphere(sphere)) => {
            analytic::circle_sphere(circle, *window, sphere)
        }
        (CurveCarrier::Line { line, window }, SurfaceCarrier::Plane(plane)) => {
            analytic::line_plane(line, *window, plane)
        }
        _ => search::curve_surface_generic(c, s),
    };
    // The curve window filters; the analytic surface windows of the
    // ladder carry the natural domain and admit everything.
    match outcome {
        PairExtrema::Points(points) => {
            let kept: Vec<Extremum> = points
                .into_iter()
                .filter(|e| c.admits(e.param_a()))
                .collect();
            if kept.is_empty() {
                PairExtrema::Empty
            } else {
                PairExtrema::Points(kept)
            }
        }
        other => other,
    }
}

/// The extrema between two surface carriers.
pub fn surface_surface(a: &SurfaceCarrier, b: &SurfaceCarrier) -> PairExtrema {
    match (a, b) {
        (SurfaceCarrier::Plane(p1), SurfaceCarrier::Plane(p2)) => {
            analytic::plane_plane(p1, p2).unwrap_or_else(|| search::surface_surface_generic(a, b))
        }
        (SurfaceCarrier::Sphere(s1), SurfaceCarrier::Sphere(s2)) => analytic::sphere_sphere(s1, s2),
        _ => search::surface_surface_generic(a, b),
    }
}

#[cfg(test)]
mod tests;

/// Central-difference first derivatives of an analytic carrier (the
/// generic port overrides with exact forms through its own port).
pub(crate) fn numeric_derivatives(
    s: &SurfaceCarrier<'_>,
    u: f64,
    v: f64,
) -> Result<(nalgebra::Vector3<f64>, nalgebra::Vector3<f64>), GeomError> {
    let h = 1.0e-7;
    let pu_p = s.point(u + h, v)?;
    let pu_m = s.point(u - h, v)?;
    let pv_p = s.point(u, v + h)?;
    let pv_m = s.point(u, v - h)?;
    Ok(((pu_p - pu_m) / (2.0 * h), (pv_p - pv_m) / (2.0 * h)))
}
