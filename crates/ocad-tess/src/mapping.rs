//! Surface evaluation and inverse parameter maps used by face meshing.
//!
//! Analytic carriers use closed-form inversions. Swept carriers and splines
//! use deterministic numeric projections (a coarse sample seed followed by
//! damped Newton on the distance residual) and keep the branch continuous by
//! accepting the previous sample's parameters as the seed. Closed spline
//! carriers are detected from equal first/last control columns and wrapped
//! into their domain on evaluation.

use nalgebra::{Point3, Vector3};

use ocad_brep::{Curve3, Surface};
use ocad_geom::BSplineSurface;
use ocad_math::deterministic;

use crate::TessError;

/// Position and the two first partial derivatives of a point on a spline.
type SplineJet = (Point3<f64>, Vector3<f64>, Vector3<f64>);

/// A surface together with its periodic/closed axis facts, optionally
/// viewed transposed: every entry point swaps the two parameters, so a face
/// whose boundary winds in `v` can run the first-parameter band machinery
/// on the same geometry. The transposed normal negates the swapped one to
/// keep the surface's own orientation.
pub(crate) struct SurfaceEval<'a> {
    surface: &'a Surface,
    closed_u: bool,
    closed_v: bool,
    transposed: bool,
    /// Characteristic first-derivative scale of a spline carrier per
    /// parameter unit (pole-hull diagonal over each domain span): a partial
    /// derivative below a small fraction of it belongs to a collapsed
    /// parameter direction (a pole edge or apex), not to a tangent.
    spline_scale: Option<(f64, f64)>,
}

impl<'a> SurfaceEval<'a> {
    /// Wraps `surface` for evaluation and projection.
    pub(crate) fn new(surface: &'a Surface) -> Self {
        let (closed_u, closed_v) = match surface {
            Surface::Spline(s) => (columns_equal(s), rows_equal(s)),
            _ => (false, false),
        };
        let spline_scale = match surface {
            Surface::Spline(s) => {
                let mut lo = nalgebra::Vector3::repeat(f64::INFINITY);
                let mut hi = nalgebra::Vector3::repeat(f64::NEG_INFINITY);
                for c in s.controls() {
                    if c.w.abs() <= 1e-12 {
                        continue;
                    }
                    let p = c.xyz();
                    for k in 0..3 {
                        lo[k] = lo[k].min(p[k]);
                        hi[k] = hi[k].max(p[k]);
                    }
                }
                let diag = (hi - lo).norm();
                let ((u0, u1), (v0, v1)) = s.domain();
                let su = diag / (u1 - u0).max(1e-12);
                let sv = diag / (v1 - v0).max(1e-12);
                (diag.is_finite() && diag > 0.0).then_some((su, sv))
            }
            _ => None,
        };
        Self {
            surface,
            closed_u,
            closed_v,
            transposed: false,
            spline_scale,
        }
    }

    /// The transposed view of `surface` (see the struct doc).
    pub(crate) fn new_transposed(surface: &'a Surface) -> Self {
        let mut eval = Self::new(surface);
        eval.transposed = true;
        eval
    }

    /// Natural `(u, v)` bounds.
    pub(crate) fn bounds(&self) -> (f64, f64, f64, f64) {
        let (u0, u1, v0, v1) = self.surface.uv_bounds();
        if self.transposed {
            (v0, v1, u0, u1)
        } else {
            (u0, u1, v0, v1)
        }
    }

    /// Periodic span on each axis, when the axis wraps.
    pub(crate) fn periods(&self) -> (Option<f64>, Option<f64>) {
        let (u_period, v_period) = self.periods_inner();
        if self.transposed {
            (v_period, u_period)
        } else {
            (u_period, v_period)
        }
    }

    fn periods_inner(&self) -> (Option<f64>, Option<f64>) {
        match self.surface {
            Surface::Plane(_) => (None, None),
            Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) => {
                (Some(std::f64::consts::TAU), None)
            }
            Surface::Torus(_) => (Some(std::f64::consts::TAU), Some(std::f64::consts::TAU)),
            Surface::Spline(s) => {
                let ((u0, u1), (v0, v1)) = s.domain();
                (
                    self.closed_u.then_some(u1 - u0),
                    self.closed_v.then_some(v1 - v0),
                )
            }
            Surface::Revolution(s) => {
                let v_period = match &s.basis {
                    Curve3::Circle(_) | Curve3::Ellipse(_) => {
                        let (a, b) = s.basis.domain();
                        Some((b - a).abs())
                    }
                    _ => None,
                };
                (Some(std::f64::consts::TAU), v_period)
            }
            Surface::Extrusion(s) => {
                let period = match &s.basis {
                    Curve3::Circle(_) | Curve3::Ellipse(_) => {
                        let (a, b) = s.basis.domain();
                        Some(b - a)
                    }
                    _ => None,
                };
                (period, None)
            }
            // The offset carrier keeps its basis's parameterization, so the
            // periodic axes are the basis's.
            Surface::Offset(s) => SurfaceEval::new(&s.basis).periods(),
        }
    }

    /// Whether a carrier's surface is curved (planes need no interior
    /// refinement).
    pub(crate) fn is_plane(&self) -> bool {
        matches!(self.surface, Surface::Plane(_))
    }

    /// Whether `pos` sits at a revolution pole (a cone apex or a sphere
    /// pole): the angular coordinate is undefined there (`atan2` at zero
    /// radius) and any angle evaluates to the same position.
    pub(crate) fn at_angular_pole(&self, pos: Point3<f64>) -> bool {
        let (origin, axis, scale) = match self.surface {
            Surface::Cone(s) => {
                let d = pos - s.apex();
                let along = d.dot(&s.axis());
                return (d - along * s.axis()).norm() <= 1e-9 * (1.0 + along.abs());
            }
            Surface::Sphere(s) => (s.center(), s.z_dir(), 1.0 + s.radius()),
            _ => return false,
        };
        let d = pos - origin;
        let along = d.dot(&axis);
        let radial = d - along * axis;
        radial.norm() <= 1e-9 * scale
    }

    fn wrap_axis(u: f64, closed: bool, lo: f64, hi: f64) -> f64 {
        if !closed {
            return u.clamp(lo, hi);
        }
        let span = hi - lo;
        if span <= 0.0 || !span.is_finite() {
            return u;
        }
        let rel = (u - lo).rem_euclid(span);
        if rel >= span {
            lo
        } else {
            let x = lo + rel;
            // Keep the upper end representable for exact boundary snapshots.
            if (x - lo).abs() <= span * 1e-15 && u > lo + span * 0.5 {
                hi
            } else {
                x
            }
        }
    }

    /// Canonical parameter pair (wrapped/clamped into the carrier domain).
    pub(crate) fn canonical_uv(&self, u: f64, v: f64) -> (f64, f64) {
        if self.transposed {
            // The carrier's u-domain wraps the caller's v: wrap both, then
            // swap back into the transposed order.
            let (uu, vv) = self.canonical_uv_inner(v, u);
            (vv, uu)
        } else {
            self.canonical_uv_inner(u, v)
        }
    }

    fn canonical_uv_inner(&self, u: f64, v: f64) -> (f64, f64) {
        let (u0, u1, v0, v1) = self.bounds();
        let (u_period, v_period) = self.periods();
        let uu = if u0.is_finite() && u1.is_finite() {
            Self::wrap_axis(u, u_period.is_some(), u0, u1)
        } else {
            u
        };
        let vv = if v0.is_finite() && v1.is_finite() {
            Self::wrap_axis(v, v_period.is_some(), v0, v1)
        } else {
            v
        };
        (uu, vv)
    }

    /// Position at `(u, v)`; closed spline axes accept parameters outside
    /// their base domain by wrapping.
    pub(crate) fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, TessError> {
        if self.transposed {
            return self.point_inner(v, u);
        }
        self.point_inner(u, v)
    }

    fn point_inner(&self, u: f64, v: f64) -> Result<Point3<f64>, TessError> {
        match self.surface {
            Surface::Plane(s) => Ok(s.point(u, v)),
            Surface::Cylinder(s) => Ok(s.point(u, v)),
            Surface::Cone(s) => Ok(s.point(u, v)),
            Surface::Sphere(s) => Ok(s.point(u, v)),
            Surface::Torus(s) => Ok(s.point(u, v)),
            Surface::Spline(s) => {
                let (u, v) = self.canonical_uv(u, v);
                s.point(u, v).map_err(|_| TessError::Evaluation)
            }
            Surface::Revolution(s) => s.point(u, v).map_err(|_| TessError::Evaluation),
            Surface::Extrusion(s) => s.point(u, v).map_err(|_| TessError::Evaluation),
            // The offset carrier evaluates through its basis (position =
            // basis point plus the offset along the basis normal).
            Surface::Offset(s) => s.point(u, v).map_err(|_| TessError::Evaluation),
        }
    }

    fn spline_derivatives(
        &self,
        s: &BSplineSurface,
        u: f64,
        v: f64,
    ) -> Result<SplineJet, TessError> {
        let (u, v) = self.canonical_uv(u, v);
        let p = s.point(u, v).map_err(|_| TessError::Evaluation)?;
        let du = s.u_derivative(u, v).map_err(|_| TessError::Evaluation)?;
        let dv = s.v_derivative(u, v).map_err(|_| TessError::Evaluation)?;
        Ok((p, du, dv))
    }

    /// Unit parametrization normal at `(u, v)`; the transposed view negates
    /// the swapped normal to keep the surface's own orientation.
    pub(crate) fn normal(&self, u: f64, v: f64) -> Result<Vector3<f64>, TessError> {
        if self.transposed {
            return Ok(-self.normal_inner(v, u)?);
        }
        self.normal_inner(u, v)
    }

    fn normal_inner(&self, u: f64, v: f64) -> Result<Vector3<f64>, TessError> {
        match self.surface {
            Surface::Plane(s) => Ok(s.normal()),
            Surface::Cylinder(s) => Ok(s.normal(u)),
            Surface::Cone(s) => {
                let tangent =
                    -deterministic::sin(u) * s.x_dir() + deterministic::cos(u) * s.y_dir();
                let radial = deterministic::cos(u) * s.x_dir() + deterministic::sin(u) * s.y_dir();
                let slope = s.semi_angle().tan();
                let du = tangent * (v * slope);
                let dv = s.axis() + radial * slope;
                let n = du.cross(&dv);
                let len = n.norm();
                if len <= 1e-14 {
                    Err(TessError::Evaluation)
                } else {
                    Ok(n / len)
                }
            }
            Surface::Sphere(s) => Ok(s.normal(u, v)),
            Surface::Torus(s) => Ok(s.normal(u, v)),
            Surface::Spline(s) => {
                let (u, v) = self.canonical_uv(u, v);
                let du = s.u_derivative(u, v).map_err(|_| TessError::Evaluation)?;
                let dv = s.v_derivative(u, v).map_err(|_| TessError::Evaluation)?;
                if let Some((su, sv)) = self.spline_scale {
                    if du.norm() <= 1e-9 * su || dv.norm() <= 1e-9 * sv {
                        return Err(TessError::Evaluation);
                    }
                }
                let n = du.cross(&dv);
                let len = n.norm();
                if len <= 1e-14 {
                    Err(TessError::Evaluation)
                } else {
                    Ok(n / len)
                }
            }
            Surface::Revolution(s) => {
                let du = s.u_derivative(u, v).map_err(|_| TessError::Evaluation)?;
                let dv = s.v_derivative(u, v).map_err(|_| TessError::Evaluation)?;
                let n = du.cross(&dv);
                let len = n.norm();
                if len <= 1e-14 {
                    Err(TessError::Evaluation)
                } else {
                    Ok(n / len)
                }
            }
            Surface::Extrusion(s) => {
                let du = s.u_derivative(u).map_err(|_| TessError::Evaluation)?;
                let n = du.cross(&s.v_derivative());
                let len = n.norm();
                if len <= 1e-14 {
                    Err(TessError::Evaluation)
                } else {
                    Ok(n / len)
                }
            }
            // An offset surface's normal is its basis's, flipped for a
            // negative distance.
            Surface::Offset(s) => {
                let n = SurfaceEval::new(&s.basis).normal(u, v)?;
                Ok(if s.distance < 0.0 { -n } else { n })
            }
        }
    }

    /// Inverse parameter map: the `(u, v)` of `p` on this surface, seeded by
    /// `hint` when one is supplied; the transposed view swaps the hint and
    /// the result.
    pub(crate) fn project(
        &self,
        p: Point3<f64>,
        hint: Option<(f64, f64)>,
    ) -> Result<(f64, f64), TessError> {
        if self.transposed {
            let (u, v) = self.project_inner(p, hint.map(|(u, v)| (v, u)))?;
            return Ok((v, u));
        }
        self.project_inner(p, hint)
    }

    fn project_inner(
        &self,
        p: Point3<f64>,
        hint: Option<(f64, f64)>,
    ) -> Result<(f64, f64), TessError> {
        match self.surface {
            Surface::Plane(s) => {
                let d = p - s.origin();
                Ok((d.dot(&s.u_dir()), d.dot(&s.v_dir())))
            }
            Surface::Cylinder(s) => {
                let d = p - s.origin();
                let v = d.dot(&s.axis());
                let radial = d - v * s.axis();
                let u = deterministic::atan2(radial.dot(&s.y_dir()), radial.dot(&s.x_dir()));
                Ok((u.rem_euclid(std::f64::consts::TAU), v))
            }
            Surface::Cone(s) => {
                let d = p - s.apex();
                let v = d.dot(&s.axis());
                let radial = d - v * s.axis();
                let u = deterministic::atan2(radial.dot(&s.y_dir()), radial.dot(&s.x_dir()));
                Ok((u.rem_euclid(std::f64::consts::TAU), v))
            }
            Surface::Sphere(s) => {
                let d = p - s.center();
                let u = deterministic::atan2(d.dot(&s.y_dir()), d.dot(&s.x_dir()));
                let v = deterministic::atan2(
                    d.dot(&s.z_dir()),
                    d.dot(&s.x_dir()).hypot(d.dot(&s.y_dir())),
                );
                Ok((u.rem_euclid(std::f64::consts::TAU), v))
            }
            Surface::Torus(s) => {
                let d = p - s.center();
                let u = deterministic::atan2(d.dot(&s.y_dir()), d.dot(&s.x_dir()));
                let radial = deterministic::cos(u) * s.x_dir() + deterministic::sin(u) * s.y_dir();
                let rho = d.dot(&radial);
                let z = d.dot(&s.z_dir());
                let v = deterministic::atan2(z, rho - s.major_radius());
                Ok((
                    u.rem_euclid(std::f64::consts::TAU),
                    v.rem_euclid(std::f64::consts::TAU),
                ))
            }
            Surface::Spline(s) => self.project_spline(s, p, hint),
            Surface::Revolution(s) => {
                let origin = s.origin;
                let axis = s.dir;
                let d = p - origin;
                let target_z = d.dot(&axis);
                let target_p = d - target_z * axis;
                let target_r = target_p.norm();
                let v = if let Curve3::Line(line) = &s.basis {
                    let p0 = line.origin() - origin;
                    let t = line.derivative();
                    let z0 = p0.dot(&axis);
                    let tz = t.dot(&axis);
                    let r0v = p0 - z0 * axis;
                    let rtv = t - tz * axis;
                    let r0n = r0v.norm();
                    let rtn = rtv.norm();
                    let e = if r0n > 1e-12 {
                        r0v / r0n
                    } else if rtn > 1e-12 {
                        rtv / rtn
                    } else {
                        Vector3::x()
                    };
                    let r0 = r0v.dot(&e);
                    let rt = rtv.dot(&e);
                    let r_target = if target_p.norm() > 1e-12 {
                        target_p.dot(&e) * target_r / target_p.norm()
                    } else {
                        target_r
                    };
                    let denom = tz * tz + rt * rt;
                    if denom <= 1e-24 {
                        return Err(TessError::UnsupportedSurface);
                    }
                    ((target_z - z0) * tz + (r_target - r0) * rt) / denom
                } else {
                    let (v0, v1) = s.basis.domain();
                    let profile = |v: f64| -> Option<(f64, f64)> {
                        let c = s.basis.point(v).ok()? - origin;
                        let z = c.dot(&axis);
                        let r = (c - z * axis).norm();
                        Some((z, r))
                    };
                    let cost = |v: f64| -> f64 {
                        match profile(v) {
                            Some((z, r)) => (z - target_z).powi(2) + (r - target_r).powi(2),
                            None => f64::INFINITY,
                        }
                    };
                    if matches!(&s.basis, Curve3::Circle(_) | Curve3::Ellipse(_)) {
                        minimize_1d_periodic(v0, v1, hint.map(|h| h.1), cost)?
                    } else {
                        minimize_1d(v0, v1, hint.map(|h| h.1), cost)?
                    }
                };
                let c = s.basis.point(v).map_err(|_| TessError::Evaluation)? - origin;
                let c_perp = c - c.dot(&axis) * axis;
                let u = if c_perp.norm() <= 1e-12 || target_p.norm() <= 1e-12 {
                    hint.map_or(0.0, |h| h.0)
                } else {
                    let cross = c_perp.cross(&target_p).dot(&axis);
                    deterministic::atan2(cross, c_perp.dot(&target_p))
                };
                Ok((u, v))
            }
            Surface::Extrusion(s) => {
                let dir = s.dir;
                let (u0, u1) = s.u_domain();
                if let Curve3::Line(line) = &s.basis {
                    // Solve p = origin + u * tangent + v * dir in least squares.
                    let d = p - line.origin();
                    let t = line.derivative();
                    let tt = t.dot(&t);
                    let td = t.dot(&dir);
                    let dd = dir.dot(&dir);
                    let det = tt * dd - td * td;
                    if det.abs() <= 1e-18 {
                        return Err(TessError::UnsupportedSurface);
                    }
                    let pt = d.dot(&t);
                    let pd = d.dot(&dir);
                    let u = (pt * dd - pd * td) / det;
                    let v = (pd * tt - pt * td) / det;
                    return Ok((u, v));
                }
                let cost = |u: f64| -> f64 {
                    match s.basis.point(u) {
                        Ok(c) => {
                            let w = p - c;
                            let wd = w.dot(&dir);
                            let perp = w - wd * dir;
                            perp.norm_squared()
                        }
                        Err(_) => f64::INFINITY,
                    }
                };
                let period = matches!(&s.basis, Curve3::Circle(_) | Curve3::Ellipse(_));
                let u = if period {
                    minimize_1d_periodic(u0, u1, hint.map(|h| h.0), cost)?
                } else {
                    minimize_1d_domain(u0, u1, hint.map(|h| h.0), cost)?
                };
                let c = s.basis.point(u).map_err(|_| TessError::Evaluation)?;
                let v = (p - c).dot(&dir);
                Ok((u, v))
            }
            // Projection onto the offset carrier: project onto the basis and
            // correct the sample back along the basis normal, twice. The
            // offset keeps the basis parameterization, so this lands on the
            // same `(u, v)`.
            Surface::Offset(s) => {
                let basis = SurfaceEval::new(&s.basis);
                let mut uv = basis.project(p, hint)?;
                for _ in 0..2 {
                    let n = basis.normal(uv.0, uv.1)?;
                    uv = basis.project(p - s.distance * n, Some(uv))?;
                }
                Ok(uv)
            }
        }
    }

    fn project_spline(
        &self,
        s: &BSplineSurface,
        p: Point3<f64>,
        hint: Option<(f64, f64)>,
    ) -> Result<(f64, f64), TessError> {
        let ((u0, u1), (v0, v1)) = s.domain();
        let (u_period, v_period) = self.periods();
        let open_clamp = |x: f64, lo: f64, hi: f64, period: Option<f64>| {
            if period.is_some() { x } else { x.clamp(lo, hi) }
        };
        let mut best_seed = (u0, v0);
        if let Some(h) = hint {
            best_seed = (
                if u_period.is_some() {
                    h.0
                } else {
                    h.0.clamp(u0, u1)
                },
                if v_period.is_some() {
                    h.1
                } else {
                    h.1.clamp(v0, v1)
                },
            );
        } else {
            let nu = 48usize;
            let nv = 16usize;
            let mut best_d = f64::INFINITY;
            for j in 0..=nv {
                let v = v0 + (v1 - v0) * j as f64 / nv as f64;
                for i in 0..=nu {
                    let u = u0 + (u1 - u0) * i as f64 / nu as f64;
                    if let Ok(q) = s.point(u, v) {
                        let d = (q - p).norm_squared();
                        if d < best_d {
                            best_d = d;
                            best_seed = (u, v);
                        }
                    }
                }
            }
        }
        // Slightly nudge a clamped seed inward so one-sided derivatives are
        // available at the domain ends.
        let nudge = |x: f64, lo: f64, hi: f64, period: Option<f64>| {
            if period.is_some() {
                x
            } else {
                let eps = 1e-9 * (hi - lo).max(1.0);
                x.clamp(lo + eps, hi - eps)
            }
        };
        let mut u = nudge(best_seed.0, u0, u1, u_period);
        let mut v = nudge(best_seed.1, v0, v1, v_period);
        let mut f = self.distance_sq(s, u, v, p);
        for _ in 0..40 {
            let (_, du, dv) = match self.spline_derivatives(s, u, v) {
                Ok(x) => x,
                Err(_) => break,
            };
            let q = match self.point(u, v) {
                Ok(x) => x,
                Err(_) => break,
            };
            let r = q - p;
            let g0 = r.dot(&du);
            let g1 = r.dot(&dv);
            let a = du.dot(&du);
            let b = du.dot(&dv);
            let c = dv.dot(&dv);
            let det = a * c - b * b;
            if !det.is_finite() || det.abs() <= 1e-24 * (a * c).max(1.0) {
                break;
            }
            let mut step_u = (-g0 * c + g1 * b) / det;
            let mut step_v = (-g1 * a + g0 * b) / det;
            let lim_u = (u1 - u0) * 0.5;
            let lim_v = (v1 - v0) * 0.5;
            if step_u.abs() > lim_u && lim_u > 0.0 {
                step_u = step_u.signum() * lim_u;
            }
            if step_v.abs() > lim_v && lim_v > 0.0 {
                step_v = step_v.signum() * lim_v;
            }
            let mut alpha = 1.0f64;
            let mut accepted = false;
            for _ in 0..16 {
                let nu = open_clamp(u + alpha * step_u, u0, u1, u_period);
                let nv = open_clamp(v + alpha * step_v, v0, v1, v_period);
                let nf = self.distance_sq(s, nu, nv, p);
                if nf < f {
                    u = nu;
                    v = nv;
                    f = nf;
                    accepted = true;
                    break;
                }
                alpha *= 0.5;
            }
            if !accepted {
                break;
            }
            if (alpha * step_u).abs() + (alpha * step_v).abs()
                <= 1e-13 * (u1 - u0 + v1 - v0).max(1.0)
            {
                break;
            }
        }
        let (u, v) = self.canonical_uv(u, v);
        Ok((u, v))
    }

    fn distance_sq(&self, s: &BSplineSurface, u: f64, v: f64, p: Point3<f64>) -> f64 {
        let (u, v) = self.canonical_uv(u, v);
        match s.point(u, v) {
            Ok(q) => (q - p).norm_squared(),
            Err(_) => f64::INFINITY,
        }
    }
}

fn columns_equal(s: &BSplineSurface) -> bool {
    let nu = s.n_u();
    let nv = s.n_v();
    let controls = s.controls();
    if nu < 2 || nv == 0 {
        return false;
    }
    let mut max_diff = 0.0f64;
    let mut max_mag = 0.0f64;
    for j in 0..nv {
        let a = controls[j * nu];
        let b = controls[j * nu + nu - 1];
        max_diff = max_diff.max((a - b).norm());
        max_mag = max_mag.max(a.norm()).max(b.norm());
    }
    max_diff <= 1e-9 * max_mag.max(1.0)
}

fn rows_equal(s: &BSplineSurface) -> bool {
    let nu = s.n_u();
    let nv = s.n_v();
    let controls = s.controls();
    if nv < 2 || nu == 0 {
        return false;
    }
    let mut max_diff = 0.0f64;
    let mut max_mag = 0.0f64;
    for i in 0..nu {
        let a = controls[i];
        let b = controls[(nv - 1) * nu + i];
        max_diff = max_diff.max((a - b).norm());
        max_mag = max_mag.max(a.norm()).max(b.norm());
    }
    max_diff <= 1e-9 * max_mag.max(1.0)
}

fn minimize_1d(
    lo: f64,
    hi: f64,
    hint: Option<f64>,
    cost: impl Fn(f64) -> f64,
) -> Result<f64, TessError> {
    minimize_1d_domain(lo, hi, hint, cost)
}

/// Deterministic one-dimensional minimizer for a periodic carrier: the
/// hint's local window may run past the base domain because the cost is
/// periodic, keeping the branch continuous across the seam.
fn minimize_1d_periodic(
    lo: f64,
    hi: f64,
    hint: Option<f64>,
    cost: impl Fn(f64) -> f64,
) -> Result<f64, TessError> {
    if !lo.is_finite() || !hi.is_finite() || hi < lo {
        return Err(TessError::UnsupportedSurface);
    }
    let span = hi - lo;
    if span.abs() <= 1e-15 {
        return Ok(lo);
    }
    let hint = hint.filter(|h| h.is_finite());
    let (center, width) = match hint {
        Some(h) => (h, span / 8.0),
        None => (lo, span),
    };
    let (a, b) = if hint.is_some() {
        (center - width, center + width)
    } else {
        (lo, hi)
    };
    let samples = 48usize;
    let mut best_t = a;
    let mut best_c = f64::INFINITY;
    let mut values = Vec::with_capacity(samples + 1);
    values.push(a);
    for i in 1..=samples {
        let t = a + (b - a) * i as f64 / samples as f64;
        values.push(t);
        let c = cost(t);
        if c < best_c {
            best_c = c;
            best_t = t;
        }
    }
    let phi = (5.0_f64.sqrt() - 1.0) / 2.0;
    // Find the best sampled index by re-evaluating the window (cheap).
    let mut best_index = 0usize;
    for (i, &t) in values.iter().enumerate() {
        if (t - best_t).abs() <= 1e-15 {
            best_index = i;
            break;
        }
    }
    let mut left = if best_index == 0 {
        a
    } else {
        values[best_index - 1]
    };
    let mut right = if best_index == samples {
        b
    } else {
        values[best_index + 1]
    };
    let mut c = right - phi * (right - left);
    let mut d = left + phi * (right - left);
    let mut fc = cost(c);
    let mut fd = cost(d);
    for _ in 0..60 {
        if (right - left).abs() <= 1e-14 * span.max(1.0) {
            break;
        }
        if fc < fd {
            right = d;
            d = c;
            fd = fc;
            c = right - phi * (right - left);
            fc = cost(c);
        } else {
            left = c;
            c = d;
            fc = fd;
            d = left + phi * (right - left);
            fd = cost(d);
        }
    }
    let t = (left + right) * 0.5;
    let ct = cost(t);
    if ct <= best_c { Ok(t) } else { Ok(best_t) }
}

/// Deterministic one-dimensional minimizer over a bounded interval: a coarse
/// sweep (or a local window around the hint) followed by golden-section
/// refinement.
fn minimize_1d_domain(
    lo: f64,
    hi: f64,
    hint: Option<f64>,
    cost: impl Fn(f64) -> f64,
) -> Result<f64, TessError> {
    if !lo.is_finite() || !hi.is_finite() || hi < lo {
        return Err(TessError::UnsupportedSurface);
    }
    if (hi - lo).abs() <= 1e-15 {
        return Ok(lo);
    }
    let samples = 48usize;
    let (mut a, mut b) = if let Some(h) = hint.filter(|h| h.is_finite()) {
        let h = h.clamp(lo, hi);
        let width = (hi - lo) / 8.0;
        ((h - width).max(lo), (h + width).min(hi))
    } else {
        (lo, hi)
    };
    let scan_a = a;
    let scan_b = b;
    let mut best_t = a;
    let mut best_c = f64::INFINITY;
    let mut best_index = 0usize;
    let mut values = Vec::with_capacity(samples + 1);
    values.push(a);
    for i in 1..=samples {
        let t = scan_a + (scan_b - scan_a) * i as f64 / samples as f64;
        values.push(t);
        let c = cost(t);
        if c < best_c {
            best_c = c;
            best_t = t;
            best_index = i;
        }
    }
    let left = if best_index == 0 {
        scan_a
    } else {
        values[best_index - 1]
    };
    let right = if best_index == samples {
        scan_b
    } else {
        values[best_index + 1]
    };
    a = left;
    b = right;
    let phi = (5.0_f64.sqrt() - 1.0) / 2.0;
    let mut c = b - phi * (b - a);
    let mut d = a + phi * (b - a);
    let mut fc = cost(c);
    let mut fd = cost(d);
    for _ in 0..60 {
        if (b - a).abs() <= 1e-14 * (hi - lo).max(1.0) {
            break;
        }
        if fc < fd {
            b = d;
            d = c;
            fd = fc;
            c = b - phi * (b - a);
            fc = cost(c);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + phi * (b - a);
            fd = cost(d);
        }
    }
    let t = (a + b) * 0.5;
    let ct = cost(t);
    if ct <= best_c { Ok(t) } else { Ok(best_t) }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::Vector3;
    use ocad_geom::{Cylinder, Plane, Sphere, Torus};

    fn sample(surface: &Surface, u: f64, v: f64) -> Point3<f64> {
        SurfaceEval::new(surface).point(u, v).unwrap()
    }

    #[test]
    fn analytic_inverse_maps_round_trip() {
        let plane = Surface::Plane(
            Plane::try_new(
                Point3::new(1.0, 2.0, 3.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
            )
            .unwrap(),
        );
        let p = sample(&plane, 4.5, -2.0);
        let (u, v) = SurfaceEval::new(&plane).project(p, None).unwrap();
        assert!((u - 4.5).abs() < 1e-12 && (v + 2.0).abs() < 1e-12);

        let cylinder = Surface::Cylinder(
            Cylinder::try_new(
                Point3::origin(),
                Vector3::z(),
                Vector3::x(),
                Vector3::y(),
                5.0,
            )
            .unwrap(),
        );
        let p = sample(&cylinder, 1.2, 3.5);
        let (u, v) = SurfaceEval::new(&cylinder).project(p, None).unwrap();
        assert!((u - 1.2).abs() < 1e-12 && (v - 3.5).abs() < 1e-12);

        let sphere = Surface::Sphere(
            Sphere::try_new(
                Point3::new(1.0, 0.0, 0.0),
                Vector3::x(),
                Vector3::y(),
                Vector3::z(),
                4.0,
            )
            .unwrap(),
        );
        let p = sample(&sphere, 0.7, 0.3);
        let (u, v) = SurfaceEval::new(&sphere).project(p, None).unwrap();
        assert!((u - 0.7).abs() < 1e-12 && (v - 0.3).abs() < 1e-12);

        let torus = Surface::Torus(
            Torus::try_new(
                Point3::origin(),
                Vector3::x(),
                Vector3::y(),
                Vector3::z(),
                10.0,
                3.0,
            )
            .unwrap(),
        );
        let p = sample(&torus, 2.1, 0.9);
        let (u, v) = SurfaceEval::new(&torus).project(p, None).unwrap();
        assert!((u - 2.1).abs() < 1e-12 && (v - 0.9).abs() < 1e-12);
    }

    #[test]
    fn swept_and_spline_inverse_maps_round_trip() {
        use ocad_brep::{ExtrusionSurface, RevolutionSurface, Surface};
        use ocad_geom::Line3;

        let basis_line =
            Curve3::Line(Line3::try_new(Point3::new(2.0, 0.0, 0.0), Vector3::z()).unwrap());
        let rev = Surface::Revolution(
            RevolutionSurface::try_new(basis_line, Point3::origin(), Vector3::z()).unwrap(),
        );
        let p = sample(&rev, 0.7, 3.4);
        let (u, v) = SurfaceEval::new(&rev).project(p, None).unwrap();
        assert!((u - 0.7).abs() < 1e-9 && (v - 3.4).abs() < 1e-9);

        let basis_line = Curve3::Line(Line3::try_new(Point3::origin(), Vector3::x()).unwrap());
        let ext = Surface::Extrusion(ExtrusionSurface::try_new(basis_line, Vector3::z()).unwrap());
        let p = sample(&ext, 3.0, 5.0);
        let (u, v) = SurfaceEval::new(&ext).project(p, None).unwrap();
        assert!((u - 3.0).abs() < 1e-12 && (v - 5.0).abs() < 1e-12);

        let spline = Surface::Spline(
            BSplineSurface::try_new(
                1,
                1,
                vec![0.0, 0.0, 1.0, 1.0],
                vec![0.0, 0.0, 1.0, 1.0],
                vec![
                    nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                    nalgebra::Vector4::new(1.0, 0.0, 0.0, 1.0),
                    nalgebra::Vector4::new(0.0, 1.0, 0.0, 1.0),
                    nalgebra::Vector4::new(1.0, 1.0, 0.0, 1.0),
                ],
            )
            .unwrap(),
        );
        let p = sample(&spline, 0.3, 0.7);
        let (u, v) = SurfaceEval::new(&spline)
            .project(p, Some((0.25, 0.75)))
            .unwrap();
        assert!((u - 0.3).abs() < 1e-9 && (v - 0.7).abs() < 1e-9);
    }

    #[test]
    fn collapsed_pole_edge_has_no_normal_and_a_clean_nearby_limit() {
        let apex = Point3::new(100.0, 200.0, 300.0);
        let c = |p: Point3<f64>| nalgebra::Vector4::new(p.x, p.y, p.z, 1.0);
        let surface = Surface::Spline(
            BSplineSurface::try_new(
                2,
                2,
                vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                vec![
                    c(apex),
                    c(Point3::new(100.5, 200.0, 300.0)),
                    c(Point3::new(101.0, 200.0, 300.0)),
                    c(apex),
                    c(Point3::new(100.5, 201.0, 298.0)),
                    c(Point3::new(100.5, 201.5, 298.0)),
                    c(apex),
                    c(Point3::new(100.0, 202.0, 296.0)),
                    c(Point3::new(100.0, 202.5, 295.0)),
                ],
            )
            .unwrap(),
        );
        let eval = SurfaceEval::new(&surface);
        assert!(eval.normal(0.0, 0.6).is_err());
        let near = eval.normal(1.0e-5, 0.6).unwrap();
        let farther = eval.normal(1.0e-3, 0.6).unwrap();
        assert!(
            (near - farther).norm() < 0.05,
            "near-pole normal turned: {near:?} vs {farther:?}"
        );
    }
}
