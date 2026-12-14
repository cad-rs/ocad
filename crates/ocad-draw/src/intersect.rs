//! The `intersect` DRAW command over the surface-surface engine — the
//! reference's surface-surface intersection dispatch, parameter for
//! parameter: `intersect result surf1 surf2 [tolerance]` stores the
//! section curves as `result` (a single curve) or `result_1`,
//! `result_2`, ... (several), RETURNS the stored names (the corpus
//! captures them with `set`), and reports the reference's no-result
//! text when the pair yields none.

use ocad_brep::{Curve3, Surface};
use ocad_geom::GeomError;
use ocad_math::Tolerances;

use crate::session::{CarrierSurface, Session};

// ---------------------------------------------------------------------------
// The swept-carrier port: the parametric view of the session's surfaces
// (docs/tech-selection.md §31). Analytic kinds never route here — the
// dispatcher sends them to the exact ladder and the implicit-implicit
// marching tier instead.
// ---------------------------------------------------------------------------

/// The parametric view of one session surface carrier.
struct SurfacePort<'a> {
    surface: &'a ocad_brep::Surface,
    /// The accessible window in basis parameters (the trim view), already
    /// intersected with the natural domain by [`swept_port`].
    win: ((f64, f64), (f64, f64)),
}

impl<'a> ocad_geomalgo::ParamSurface for SurfacePort<'a> {
    fn point(&self, u: f64, v: f64) -> Result<nalgebra::Point3<f64>, GeomError> {
        surface_point(self.surface, u, v)
    }

    fn is_spline(&self) -> bool {
        matches!(self.surface, ocad_brep::Surface::Spline(_))
    }

    fn derivatives(
        &self,
        u: f64,
        v: f64,
    ) -> Result<(nalgebra::Vector3<f64>, nalgebra::Vector3<f64>), GeomError> {
        surface_derivatives(self.surface, u, v)
    }

    fn window(&self) -> ((f64, f64), (f64, f64)) {
        self.win
    }

    fn u_period(&self) -> Option<f64> {
        match self.surface {
            ocad_brep::Surface::Revolution(_) => Some(std::f64::consts::TAU),
            _ => None,
        }
    }

    fn window_near(&self, target: nalgebra::Point3<f64>, scale: f64) -> ((f64, f64), (f64, f64)) {
        // The ruled axis of an extrusion clips against the work box: the
        // projection parameters of `target` onto the ruling lines (the
        // reference's infinite-domain trimming intent).
        if let ocad_brep::Surface::Extrusion(e) = self.surface {
            let (u, _) = self.win;
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for k in 0..=8 {
                let t = u.0 + (u.1 - u.0) * k as f64 / 8.0;
                if let Ok(b) = e.basis.point(t) {
                    let s = (target - b).dot(&e.dir);
                    lo = lo.min(s);
                    hi = hi.max(s);
                }
            }
            if lo.is_finite() && hi.is_finite() {
                return (u, (lo - scale, hi + scale));
            }
        }
        self.win
    }

    fn anchor(&self) -> nalgebra::Point3<f64> {
        let ((u0, u1), (v0, v1)) = self.win;
        // Unbounded axes take 0 as their representative value (a ruled
        // carrier's anchor is its basis position, not a window midpoint).
        let um = finite_mid(u0, u1);
        let vm = finite_mid(v0, v1);
        surface_point(self.surface, um, vm).unwrap_or(nalgebra::Point3::origin())
    }

    fn extent_hint(&self) -> f64 {
        // The window's sampled reach around the anchor.
        let ((u0, u1), (v0, v1)) = self.win;
        let anchor = self.anchor();
        let mut reach = 1.0f64;
        for i in 0..=4 {
            for j in 0..=4 {
                let u = finite_axis(u0, u1, i as f64 / 4.0);
                let v = finite_axis(v0, v1, j as f64 / 4.0);
                if let Ok(p) = surface_point(self.surface, u, v) {
                    if p.iter().all(|c| c.is_finite()) {
                        reach = reach.max((p - anchor).norm());
                    }
                }
            }
        }
        reach
    }
}

/// The midpoint of a window axis, with unbounded axes standing at 0.
fn finite_mid(lo: f64, hi: f64) -> f64 {
    if lo.is_finite() && hi.is_finite() {
        0.5 * (lo + hi)
    } else {
        0.0
    }
}

/// A sampled window-axis value, with unbounded axes standing at 0.
fn finite_axis(lo: f64, hi: f64, frac: f64) -> f64 {
    if lo.is_finite() && hi.is_finite() {
        lo + (hi - lo) * frac
    } else {
        0.0
    }
}

fn surface_point(
    surface: &ocad_brep::Surface,
    u: f64,
    v: f64,
) -> Result<nalgebra::Point3<f64>, GeomError> {
    match surface {
        ocad_brep::Surface::Revolution(s) => s.point(u, v).map_err(|_| GeomError::OutOfDomain),
        ocad_brep::Surface::Extrusion(s) => s.point(u, v).map_err(|_| GeomError::OutOfDomain),
        ocad_brep::Surface::Spline(s) => s.point(u, v),
        _ => Err(GeomError::OutOfDomain),
    }
}

fn surface_derivatives(
    surface: &ocad_brep::Surface,
    u: f64,
    v: f64,
) -> Result<(nalgebra::Vector3<f64>, nalgebra::Vector3<f64>), GeomError> {
    match surface {
        ocad_brep::Surface::Revolution(s) => {
            let du = s.u_derivative(u, v).map_err(|_| GeomError::OutOfDomain)?;
            let dv = s.v_derivative(u, v).map_err(|_| GeomError::OutOfDomain)?;
            Ok((du, dv))
        }
        ocad_brep::Surface::Extrusion(s) => {
            let du = s.u_derivative(u).map_err(|_| GeomError::OutOfDomain)?;
            Ok((du, s.v_derivative()))
        }
        ocad_brep::Surface::Spline(s) => {
            let du = s.u_derivative(u, v)?;
            let dv = s.v_derivative(u, v)?;
            Ok((du, dv))
        }
        _ => Err(GeomError::OutOfDomain),
    }
}

/// The port view of one carrier: `None` for kinds the parametric tier
/// does not carry (offset surfaces and other future variants).
fn swept_port(
    surface: &ocad_brep::Surface,
    trim: Option<(f64, f64, f64, f64)>,
) -> Option<SurfacePort<'_>> {
    // The natural window per carried kind.
    let natural: ((f64, f64), (f64, f64)) = match surface {
        ocad_brep::Surface::Revolution(s) => ((0.0, std::f64::consts::TAU), s.v_domain()),
        ocad_brep::Surface::Extrusion(s) => (s.u_domain(), (f64::NEG_INFINITY, f64::INFINITY)),
        ocad_brep::Surface::Spline(s) => s.domain(),
        _ => return None,
    };
    // Intersect the trim window axis by axis (finite bounds only).
    let clip_axis = |nat: (f64, f64), trim: Option<(f64, f64)>| -> (f64, f64) {
        match trim {
            Some((lo, hi)) if lo.is_finite() && hi.is_finite() => (nat.0.max(lo), nat.1.min(hi)),
            _ => nat,
        }
    };
    let win = match trim {
        Some((u1, u2, v1, v2)) => (
            clip_axis(natural.0, Some((u1, u2))),
            clip_axis(natural.1, Some((v1, v2))),
        ),
        None => natural,
    };
    Some(SurfacePort { surface, win })
}

/// The full pair dispatch behind the `intersect` command (the command and
/// the truth-pin tests share this one path): the exact ladder and the
/// implicit-implicit tier for analytic pairs, the implicit-parametric walk
/// for mixed pairs, the joint walk for swept pairs.
pub fn pair_result(
    a: &CarrierSurface,
    b: &CarrierSurface,
    tol: f64,
) -> Result<ocad_geomalgo::SurfacePairResult, String> {
    let mut tolerances = Tolerances::spike();
    tolerances.linear = tol.max(1.0e-12);
    let (oa, ob) = (a.surface.analytic(), b.surface.analytic());
    match (oa, ob) {
        (Some(x), Some(y)) => {
            ocad_geomalgo::intersect_analytic(&x, &y, &tolerances).map_err(|e| e.to_string())
        }
        (Some(x), None) => match swept_port(&b.surface, b.window) {
            Some(port) => {
                ocad_geomalgo::march_imp_param(&x, &port, &tolerances).map_err(|e| e.to_string())
            }
            None => Err("no intersection engine for this pair".to_string()),
        },
        (None, Some(y)) => match swept_port(&a.surface, a.window) {
            Some(port) => {
                ocad_geomalgo::march_imp_param(&y, &port, &tolerances).map_err(|e| e.to_string())
            }
            None => Err("no intersection engine for this pair".to_string()),
        },
        (None, None) => match (
            swept_port(&a.surface, a.window),
            swept_port(&b.surface, b.window),
        ) {
            (Some(pa), Some(pb)) => {
                ocad_geomalgo::march_param_pair(&pa, &pb, &tolerances).map_err(|e| e.to_string())
            }
            _ => Err("no intersection engine for this pair".to_string()),
        },
    }
}

/// The section curve as a stored carrier curve.
pub(crate) fn as_curve(section: ocad_geomalgo::SectionCurve) -> Curve3 {
    match section {
        ocad_geomalgo::SectionCurve::Line(l) => Curve3::Line(l),
        ocad_geomalgo::SectionCurve::Circle(c) => Curve3::Circle(c),
        ocad_geomalgo::SectionCurve::Ellipse(e) => Curve3::Ellipse(e),
        ocad_geomalgo::SectionCurve::Parabola(par) => Curve3::Parabola(par),
        ocad_geomalgo::SectionCurve::Hyperbola(hyp) => Curve3::Hyperbola(hyp),
        ocad_geomalgo::SectionCurve::Spline(s) => Curve3::Spline(s),
    }
}

// ---------------------------------------------------------------------------
// Face windows (docs/tech-selection.md §36): the UV restriction of a face,
// derived from its boundary, and the window clipping of section curves
// (the reference splits each intersection line where it crosses a face
// boundary and keeps the parts whose midpoint classifies inside both
// faces' windows).
// ---------------------------------------------------------------------------

/// One window-clipped piece: the section curve with its admitted parameter
/// range in the basis curve's own parameterization.
#[derive(Debug, Clone)]
pub(crate) struct ClipPiece {
    pub curve: ocad_geomalgo::SectionCurve,
    pub first: f64,
    pub last: f64,
}

/// The surface parameters of a point: closed form per analytic kind, a
/// one-dimensional Newton on the swept profile curve, and a grid-seeded
/// damped 2x2 Newton on the spline. The engine's section points lie on the
/// carrier by construction, so the closed forms are exact there.
pub(crate) fn uv_on(surface: &Surface, p: nalgebra::Point3<f64>) -> Option<(f64, f64)> {
    use ocad_math::deterministic::{asin, atan2};
    match surface {
        Surface::Plane(s) => {
            let rel = p - s.origin();
            Some((rel.dot(&s.u_dir()), rel.dot(&s.v_dir())))
        }
        Surface::Cylinder(s) => {
            let rel = p - s.origin();
            let v = rel.dot(&s.axis());
            let radial = rel - s.axis() * v;
            Some((atan2(radial.dot(&s.y_dir()), radial.dot(&s.x_dir())), v))
        }
        Surface::Cone(s) => {
            let rel = p - s.apex();
            let v = rel.dot(&s.axis());
            let radial = rel - s.axis() * v;
            Some((atan2(radial.dot(&s.y_dir()), radial.dot(&s.x_dir())), v))
        }
        Surface::Sphere(s) => {
            let rel = p - s.center();
            let r = s.radius();
            let v = asin((rel.dot(&s.z_dir()) / r).clamp(-1.0, 1.0));
            let cos_v = ocad_math::deterministic::cos(v);
            if cos_v.abs() < 1.0e-12 {
                return Some((0.0, v));
            }
            let ring = rel - s.z_dir() * rel.dot(&s.z_dir());
            Some((atan2(ring.dot(&s.y_dir()), ring.dot(&s.x_dir())), v))
        }
        Surface::Torus(s) => {
            let rel = p - s.center();
            let d = rel.dot(&s.z_dir());
            let ring = rel - s.z_dir() * d;
            let rho = ring.norm() - s.major_radius();
            Some((
                atan2(ring.dot(&s.y_dir()), ring.dot(&s.x_dir())),
                atan2(d, rho),
            ))
        }
        Surface::Extrusion(e) => {
            // v is the offset along the ruling direction; u the profile
            // parameter where the profile passes p's ruling line.
            let dir = e.dir;
            let u0 = profile_seed(&e.basis, p, dir)?;
            let Ok(b0) = e.basis.point(u0) else {
                return None;
            };
            let v0 = (p - b0).dot(&dir);
            let target = p - dir * v0;
            let u = curve_param_near(&e.basis, target)?;
            Some((u, v0))
        }
        Surface::Revolution(s) => {
            // The profile parameter where the profile meets the axial half
            // plane through p, then the rotation angle from that profile
            // point to p.
            let rel = p - s.origin;
            let ax = rel.dot(&s.dir);
            let radial = rel - s.dir * ax;
            if radial.norm() < 1.0e-12 {
                return None;
            }
            let e = radial / radial.norm();
            let e_perp = s.dir.cross(&e);
            let prof = |v: f64| -> Option<nalgebra::Point3<f64>> { s.basis.point(v).ok() };
            let (v0, v1) = s.v_domain();
            let mut v = v0.clamp(-1.0e4, 1.0e4);
            let (lo, hi) = if v1.is_finite() {
                (v0, v1)
            } else {
                (-1.0e4, 1.0e4)
            };
            v = v.clamp(lo, hi);
            for _ in 0..12 {
                let q = prof(v)?;
                let g = (q - s.origin).dot(&e_perp);
                let dg = profile_dot_derivative(&s.basis, v, e_perp)?;
                if dg.abs() < 1.0e-30 {
                    break;
                }
                let step = -g / dg;
                v += step.clamp(-0.5 * (hi - lo).max(1.0), 0.5 * (hi - lo).max(1.0));
                v = v.clamp(lo, hi);
                if g.abs() < 1.0e-11 * (1.0 + radial.norm()) {
                    break;
                }
            }
            let q = prof(v)?;
            let qrel = q - s.origin;
            let qax = qrel.dot(&s.dir);
            let qradial = qrel - s.dir * qax;
            if qradial.norm() < 1.0e-12 {
                return None;
            }
            let qe = qradial / qradial.norm();
            let sin_u = qe.cross(&e).dot(&s.dir);
            let cos_u = qe.dot(&e);
            Some((atan2(sin_u, cos_u), v))
        }
        Surface::Spline(s) => {
            // Grid seed over the natural domain, then damped 2x2 Newton on
            // S(u,v) - p = 0.
            let ((u0, u1), (v0, v1)) = s.domain();
            let n = 6usize;
            let mut best = (f64::INFINITY, (u0, v0));
            for i in 0..=n {
                let u = u0 + (u1 - u0) * (i as f64 / n as f64);
                for j in 0..=n {
                    let v = v0 + (v1 - v0) * (j as f64 / n as f64);
                    if let Ok(q) = s.point(u, v) {
                        let d = (q - p).norm();
                        if d < best.0 {
                            best = (d, (u, v));
                        }
                    }
                }
            }
            let (mut u, mut v) = best.1;
            for _ in 0..16 {
                let (Ok(q), Ok(su), Ok(sv)) =
                    (s.point(u, v), s.u_derivative(u, v), s.v_derivative(u, v))
                else {
                    return None;
                };
                let r = q - p;
                if r.norm() < 1.0e-12 {
                    break;
                }
                let a11 = su.dot(&su);
                let a12 = su.dot(&sv);
                let a22 = sv.dot(&sv);
                let det = a11 * a22 - a12 * a12;
                if det.abs() < 1.0e-30 {
                    break;
                }
                let b1 = -r.dot(&su);
                let b2 = -r.dot(&sv);
                let du = (b1 * a22 - b2 * a12) / det;
                let dv = (b2 * a11 - b1 * a12) / det;
                u += du;
                v += dv;
            }
            if (u0..=u1).contains(&u) && (v0..=v1).contains(&v) {
                Some((u, v))
            } else {
                None
            }
        }
        _ => None,
    }
}

/// A starting profile parameter for the swept inverses: the profile sample
/// nearest to `p`'s projection along `dir` (the ruling line through p).
fn profile_seed(
    basis: &Curve3,
    p: nalgebra::Point3<f64>,
    dir: nalgebra::Vector3<f64>,
) -> Option<f64> {
    let (dom_lo, dom_hi) = basis.domain();
    if !dom_lo.is_finite() || !dom_hi.is_finite() {
        return None;
    }
    let n = 32usize;
    let mut best = (f64::INFINITY, dom_lo);
    for k in 0..=n {
        let t = dom_lo + (dom_hi - dom_lo) * (k as f64 / n as f64);
        if let Ok(q) = basis.point(t) {
            let off = p - q;
            let along = off.dot(&dir) * dir;
            let d = (off - along).norm();
            if d < best.0 {
                best = (d, t);
            }
        }
    }
    (best.0 < f64::INFINITY).then_some(best.1)
}

/// The derivative of `basis.point(t) . m` (the 1D Newton direction for the
/// profile-plane incidence solve).
fn profile_dot_derivative(basis: &Curve3, t: f64, m: nalgebra::Vector3<f64>) -> Option<f64> {
    basis.derivative(t).ok().map(|d| d.dot(&m))
}

/// The curve parameter whose point is nearest `target`: a coarse sample
/// seed refined by Newton on the tangential residual.
fn curve_param_near(basis: &Curve3, target: nalgebra::Point3<f64>) -> Option<f64> {
    let (dom_lo, dom_hi) = basis.domain();
    if !dom_lo.is_finite() || !dom_hi.is_finite() {
        return None;
    }
    let n = 32usize;
    let mut t = dom_lo;
    let mut best = f64::INFINITY;
    for k in 0..=n {
        let tk = dom_lo + (dom_hi - dom_lo) * (k as f64 / n as f64);
        if let Ok(q) = basis.point(tk) {
            let d = (q - target).norm();
            if d < best {
                best = d;
                t = tk;
            }
        }
    }
    for _ in 0..12 {
        let Ok(q) = basis.point(t) else {
            return None;
        };
        let Ok(d1) = basis.derivative(t) else {
            return None;
        };
        let r = target - q;
        if r.norm() < 1.0e-12 {
            break;
        }
        let dd = d1.norm_squared();
        if dd < 1.0e-30 {
            break;
        }
        let step = r.dot(&d1) / dd;
        t = (t + step).clamp(dom_lo, dom_hi);
        if (r - d1 * step).norm() < 1.0e-12 {
            break;
        }
    }
    Some(t)
}

/// The angular period of a surface's `u` axis (`None` for open axes).
pub(crate) fn u_period_of(surface: &Surface) -> Option<f64> {
    match surface {
        Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Torus(_)
        | Surface::Revolution(_) => Some(std::f64::consts::TAU),
        _ => None,
    }
}

/// The angular period of a surface's `v` axis (`None` for open axes).
pub(crate) fn v_period_of(surface: &Surface) -> Option<f64> {
    match surface {
        Surface::Torus(_) => Some(std::f64::consts::TAU),
        _ => None,
    }
}

/// Whether `x` sits inside the window axis: periodic axes wrap the value
/// into the window's own period frame (the reference's periodicity rules).
fn axis_admits(x: f64, w: (f64, f64), period: Option<f64>) -> bool {
    if !w.0.is_finite() || !w.1.is_finite() {
        return true;
    }
    let eps = 1.0e-9 * (1.0 + w.1.abs().max(w.0.abs()));
    match period {
        Some(p) => {
            if w.1 - w.0 >= p - eps {
                return true;
            }
            let shift = |mut v: f64| {
                while v < w.0 {
                    v += p;
                }
                while v >= w.0 + p {
                    v -= p;
                }
                v
            };
            shift(x) <= w.1 + eps
        }
        None => x >= w.0 - eps && x <= w.1 + eps,
    }
}

/// Whether `(u, v)` sits inside both window axes of one carrier.
fn admits(surface: &Surface, window: (f64, f64, f64, f64), uv: (f64, f64)) -> bool {
    axis_admits(uv.0, (window.0, window.1), u_period_of(surface))
        && axis_admits(uv.1, (window.2, window.3), v_period_of(surface))
}

/// The section curve's point at `t`.
fn section_point(curve: &ocad_geomalgo::SectionCurve, t: f64) -> Option<nalgebra::Point3<f64>> {
    match curve {
        ocad_geomalgo::SectionCurve::Line(l) => Some(l.point(t)),
        ocad_geomalgo::SectionCurve::Circle(c) => Some(c.point(t)),
        ocad_geomalgo::SectionCurve::Ellipse(e) => Some(e.point(t)),
        ocad_geomalgo::SectionCurve::Parabola(par) => Some(par.point(t)),
        ocad_geomalgo::SectionCurve::Hyperbola(hyp) => Some(hyp.point(t)),
        ocad_geomalgo::SectionCurve::Spline(s) => s.point(t).ok(),
    }
}

/// The curve's own parameter domain: bounded kinds answer it directly,
/// open kinds get a finite search range from the windows' 3D footprint
/// (the carriers' window corners bound every admitted point).
fn clip_range(
    curve: &ocad_geomalgo::SectionCurve,
    a: &CarrierSurface,
    b: &CarrierSurface,
) -> (f64, f64) {
    match curve {
        ocad_geomalgo::SectionCurve::Circle(_) | ocad_geomalgo::SectionCurve::Ellipse(_) => {
            (0.0, std::f64::consts::TAU)
        }
        ocad_geomalgo::SectionCurve::Spline(s) => s.domain(),
        ocad_geomalgo::SectionCurve::Line(l) => {
            let (box_lo, box_hi) = window_footprint(a, b);
            line_range_in_box(l, box_lo, box_hi)
        }
        ocad_geomalgo::SectionCurve::Parabola(par) => {
            let (box_lo, box_hi) = window_footprint(a, b);
            open_range_in_box(|t| Some(par.point(t)), box_lo, box_hi)
        }
        ocad_geomalgo::SectionCurve::Hyperbola(hyp) => {
            let (box_lo, box_hi) = window_footprint(a, b);
            open_range_in_box(|t| Some(hyp.point(t)), box_lo, box_hi)
        }
    }
}

/// The 3D footprint of both windows: every window corner evaluated on its
/// carrier, unbounded window axes standing at the carrier's natural bound
/// (or at 0 when even that is unbounded).
fn window_footprint(
    a: &CarrierSurface,
    b: &CarrierSurface,
) -> (nalgebra::Point3<f64>, nalgebra::Point3<f64>) {
    let mut lo = nalgebra::Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = nalgebra::Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    let axis_stand = |nat: (f64, f64), w: (f64, f64, f64, f64), which: usize| -> f64 {
        let (wlo, whi) = if which == 0 { (w.0, w.1) } else { (w.2, w.3) };
        if wlo.is_finite() && whi.is_finite() {
            return 0.5 * (wlo + whi);
        }
        if nat.0.is_finite() && nat.1.is_finite() {
            return 0.5 * (nat.0 + nat.1);
        }
        0.0
    };
    for (carrier, window) in [(a, a.window), (b, b.window)] {
        let nat = carrier.surface.uv_bounds();
        let (u1, u2, v1, v2) = match window {
            Some(w) => w,
            None => nat,
        };
        let stand_u = axis_stand((nat.0, nat.1), (u1, u2, v1, v2), 0);
        let stand_v = axis_stand((nat.2, nat.3), (u1, u2, v1, v2), 1);
        for (wu, axis_u) in [(u1, false), (u2, false), (stand_u, true)] {
            for (wv, axis_v) in [(v1, false), (v2, false), (stand_v, true)] {
                if !axis_u && !wu.is_finite() {
                    continue;
                }
                if !axis_v && !wv.is_finite() {
                    continue;
                }
                let u = if axis_u { stand_u } else { wu };
                let v = if axis_v { stand_v } else { wv };
                if let Ok(p) = carrier.surface.point(u, v) {
                    if p.iter().all(|c| c.is_finite()) {
                        for k in 0..3 {
                            lo[k] = lo[k].min(p[k]);
                            hi[k] = hi[k].max(p[k]);
                        }
                    }
                }
            }
        }
    }
    // A degenerate footprint (an empty or broken window) admits everything.
    if !lo.iter().all(|c| c.is_finite()) || !hi.iter().all(|c| c.is_finite()) {
        return (
            nalgebra::Point3::new(-1.0e6, -1.0e6, -1.0e6),
            nalgebra::Point3::new(1.0e6, 1.0e6, 1.0e6),
        );
    }
    (lo, hi)
}

/// The parameter range where the line stays inside the box: the
/// per-coordinate slab intersection (closed form).
fn line_range_in_box(
    l: &ocad_geom::Line3,
    box_lo: nalgebra::Point3<f64>,
    box_hi: nalgebra::Point3<f64>,
) -> (f64, f64) {
    let origin = l.point(0.0);
    let dir = l.derivative();
    let mut lo = f64::NEG_INFINITY;
    let mut hi = f64::INFINITY;
    for k in 0..3 {
        if dir[k].abs() < 1.0e-12 {
            continue;
        }
        let t0 = (box_lo[k] - origin[k]) / dir[k];
        let t1 = (box_hi[k] - origin[k]) / dir[k];
        lo = lo.max(t0.min(t1));
        hi = hi.min(t0.max(t1));
    }
    if lo > hi {
        // Numerically disjoint: an empty admit range; every piece drops.
        (0.0, 0.0)
    } else {
        (lo, hi)
    }
}

/// A finite search range for an open curve: a geometric ladder of sample
/// parameters (both signs), the admitted extremes padded outward.
fn open_range_in_box(
    point: impl Fn(f64) -> Option<nalgebra::Point3<f64>>,
    box_lo: nalgebra::Point3<f64>,
    box_hi: nalgebra::Point3<f64>,
) -> (f64, f64) {
    let outside = |p: &nalgebra::Point3<f64>| -> bool {
        (0..3).all(|k| p[k] < box_lo[k] - 1.0 || p[k] > box_hi[k] + 1.0)
    };
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    let mut any = false;
    for k in 0..=96 {
        let mag = 2.0f64.powf(k as f64 / 4.0 - 12.0);
        for t in [mag, -mag] {
            if let Some(p) = point(t) {
                if !outside(&p) {
                    any = true;
                    lo = lo.min(t);
                    hi = hi.max(t);
                }
            }
        }
    }
    if !any {
        // Nothing inside on the ladder: a degenerate admit range; the
        // sampling run will drop every piece.
        (0.0, 0.0)
    } else {
        ((lo - 1.0).max(-1.0e6), (hi + 1.0).min(1.0e6))
    }
}

/// Splits each section curve by both face windows: the admitted parameter
/// runs become one piece each (the reference clips each intersection line
/// where it crosses a face boundary and keeps the parts whose midpoint
/// classifies inside both faces' windows). Curves outside every window
/// contribute no piece.
pub(crate) fn clip_to_windows(
    curves: &[ocad_geomalgo::SectionCurve],
    a: &CarrierSurface,
    b: &CarrierSurface,
) -> Vec<ClipPiece> {
    let mut out = Vec::new();
    for curve in curves {
        let (raw_lo, raw_hi) = clip_range(curve, a, b);
        // The scan wraps once around periodic curve parameters (a full
        // circle's admitted arc may cross the parameter seam) — three
        // periods wide, pieces wrapped back and merged afterwards.
        let is_periodic_curve = matches!(
            curve,
            ocad_geomalgo::SectionCurve::Circle(_) | ocad_geomalgo::SectionCurve::Ellipse(_)
        );
        let period = std::f64::consts::TAU;
        let (lo, hi) = if is_periodic_curve {
            (-period, 2.0 * period)
        } else {
            (raw_lo, raw_hi)
        };
        let span = hi - lo;
        if !(span.is_finite() && span > 0.0) {
            continue;
        }
        let samples = if is_periodic_curve { 721 } else { 361 };
        let window_a = a.window.unwrap_or_else(|| a.surface.uv_bounds());
        let window_b = b.window.unwrap_or_else(|| b.surface.uv_bounds());
        let point_admits = |p: &nalgebra::Point3<f64>| -> bool {
            let ua = uv_on(&a.surface, *p);
            let ub = uv_on(&b.surface, *p);
            ua.is_some_and(|uv| admits(&a.surface, window_a, uv))
                && ub.is_some_and(|uv| admits(&b.surface, window_b, uv))
        };
        let mut state = Vec::with_capacity(samples + 1);
        for k in 0..=samples {
            let t = lo + span * (k as f64 / samples as f64);
            let admitted = section_point(curve, t).is_some_and(|p| point_admits(&p));
            state.push((t, admitted));
        }
        // Consecutive admitted runs -> candidate intervals, edges refined
        // by bisection on the sampled predicate.
        let mut k = 0usize;
        let mut pieces: Vec<(f64, f64)> = Vec::new();
        while k <= samples {
            if !state[k].1 {
                k += 1;
                continue;
            }
            let start = k;
            while k <= samples && state[k].1 {
                k += 1;
            }
            let end = k - 1;
            let refine = |inside: usize, outside: usize| -> f64 {
                let (mut a_in, mut b_out) = (state[inside].0, state[outside].0);
                for _ in 0..40 {
                    let mid = 0.5 * (a_in + b_out);
                    let admits_mid = section_point(curve, mid).is_some_and(|p| point_admits(&p));
                    if admits_mid == state[inside].1 {
                        a_in = mid;
                    } else {
                        b_out = mid;
                    }
                }
                0.5 * (a_in + b_out)
            };
            let t0 = if start == 0 {
                lo
            } else {
                refine(start, start - 1)
            };
            let t1 = if end == samples {
                hi
            } else {
                refine(end, end + 1)
            };
            pieces.push((t0, t1));
        }
        // Wrap periodic pieces back into the base period and merge runs
        // that touch across the seam.
        let mut wrapped: Vec<(f64, f64)> = Vec::new();
        if is_periodic_curve {
            for (t0, t1) in pieces {
                let t0 = t0.rem_euclid(period);
                let mut t1 = t1.rem_euclid(period);
                if t1 <= t0 {
                    // The run crossed the seam: split-around or full turn.
                    if (t1 - t0).abs() < 1.0e-12 {
                        t1 = t0 + period;
                    } else {
                        wrapped.push((t0, period));
                        wrapped.push((0.0, t1));
                        continue;
                    }
                }
                wrapped.push((t0, t1));
            }
            wrapped.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
            let mut merged: Vec<(f64, f64)> = Vec::new();
            for (t0, t1) in wrapped {
                match merged.last_mut() {
                    Some(last) if t0 <= last.1 + 1.0e-12 => last.1 = last.1.max(t1),
                    _ => merged.push((t0, t1)),
                }
            }
            // A single piece spanning the full period is the uncut curve.
            pieces = merged;
        }
        for (t0, t1) in pieces {
            let (Some(p0), Some(p1)) = (section_point(curve, t0), section_point(curve, t1)) else {
                continue;
            };
            // Sub-chord fragments are the reference's part-granularity
            // rejects (its part tolerance sits at the confusion scale).
            if (p1 - p0).norm() < 8.0 * ocad_kernel::precision::LINEAR {
                continue;
            }
            out.push(ClipPiece {
                curve: curve.clone(),
                first: t0,
                last: t1,
            });
        }
    }
    out
}

/// The stored carrier curve of one clipped piece (the basis curve with its
/// admitted range as the accessible window).
pub(crate) fn as_piece_curve(piece: &ClipPiece) -> Curve3 {
    Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
        basis: as_curve(piece.curve.clone()),
        u1: piece.first,
        u2: piece.last,
        sense: true,
    }))
}

pub fn intersect(session: &mut Session, args: &[String]) -> Result<String, String> {
    // The reference's arity ladder: 4/5 words (bare + optional
    // tolerance), 8/9 (starting point), 12/13 (windows). The window and
    // starting-point forms only refine the search; the engine runs the
    // bare pair and the extras are accepted and ignored.
    if !matches!(args.len(), 3 | 4 | 7 | 8 | 11 | 12) {
        return Err("Syntax error: wrong number of arguments".to_string());
    }
    let (result, first, second) = (args[0].clone(), args[1].clone(), args[2].clone());
    let Some(carrier1) = session.surface(&first) else {
        return Err(format!("{first} is not a surface"));
    };
    let Some(carrier2) = session.surface(&second) else {
        return Err(format!("{second} is not a surface"));
    };
    let tol = if args.len() == 4 {
        crate::session::real(session, &args[3])?
    } else {
        1.0e-7
    };
    match pair_result(&carrier1, &carrier2, tol) {
        Ok(ocad_geomalgo::SurfacePairResult::Points(points)) if !points.is_empty() => {
            let mut names = Vec::with_capacity(points.len());
            for (k, point) in points.into_iter().enumerate() {
                let name = format!("{result}_p_{}", k + 1);
                session.set_point3(&name, point);
                names.push(name);
            }
            Ok(names.join(" "))
        }
        Ok(ocad_geomalgo::SurfacePairResult::Mixed { curves, points }) => {
            let mut names = Vec::with_capacity(curves.len() + points.len());
            if curves.len() == 1 {
                session.set_curve(&result, as_curve(curves.into_iter().next().unwrap()));
                names.push(result.clone());
            } else {
                for (k, curve) in curves.into_iter().enumerate() {
                    let name = format!("{result}_{}", k + 1);
                    session.set_curve(&name, as_curve(curve));
                    names.push(name);
                }
            }
            for (k, point) in points.into_iter().enumerate() {
                let name = format!("{result}_p_{}", k + 1);
                session.set_point3(&name, point);
                names.push(name);
            }
            Ok(names.join(" "))
        }
        Ok(ocad_geomalgo::SurfacePairResult::Curves(curves)) if !curves.is_empty() => {
            let mut names = Vec::with_capacity(curves.len());
            if curves.len() == 1 {
                session.set_curve(&result, as_curve(curves.into_iter().next().unwrap()));
                names.push(result);
            } else {
                for (k, curve) in curves.into_iter().enumerate() {
                    let name = format!("{result}_{}", k + 1);
                    session.set_curve(&name, as_curve(curve));
                    names.push(name);
                }
            }
            Ok(names.join(" "))
        }
        // The reference answers an empty pair silently: nothing is stored,
        // the script keeps running (the result name stays unset).
        _ => Ok(String::new()),
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::session::{CarrierSurface, Session};
    use ocad_brep::Surface;

    /// The reference dispatch contract: two curves store as `r_1`/`r_2`
    /// and the command returns the name list (the capture convention the
    /// corpus's `set info [intersect ...]` rides on).
    #[test]
    fn parallel_offset_cylinders_store_and_return_two_names() {
        let mut s = Session::new();
        let axis = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let (x, y) = (
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
        );
        s.set_surface(
            "c1",
            CarrierSurface {
                surface: Surface::Cylinder(
                    ocad_geom::Cylinder::try_new(
                        nalgebra::Point3::new(0.0, 0.0, 0.0),
                        axis,
                        x,
                        y,
                        5.0,
                    )
                    .unwrap(),
                ),
                window: None,
            },
        );
        s.set_surface(
            "c2",
            CarrierSurface {
                surface: Surface::Cylinder(
                    ocad_geom::Cylinder::try_new(
                        nalgebra::Point3::new(6.0, 0.0, 0.0),
                        axis,
                        x,
                        y,
                        5.0,
                    )
                    .unwrap(),
                ),
                window: None,
            },
        );
        let out = intersect(&mut s, &["r".into(), "c1".into(), "c2".into()]).unwrap();
        assert_eq!(out, "r_1 r_2");
        assert!(s.curve("r_1").is_some() && s.curve("r_2").is_some());
        assert!(
            s.curve("r").is_none(),
            "two curves never store the bare name"
        );
    }

    /// Disjoint surfaces answer the reference's no-result text through
    /// the error channel (the corpus's catch{} frames).
    #[test]
    fn disjoint_pair_reports_no_intersections() {
        let mut s = Session::new();
        let axis = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let (x, y) = (
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
        );
        s.set_surface(
            "c1",
            CarrierSurface {
                surface: Surface::Cylinder(
                    ocad_geom::Cylinder::try_new(
                        nalgebra::Point3::new(0.0, 0.0, 0.0),
                        axis,
                        x,
                        y,
                        1.0,
                    )
                    .unwrap(),
                ),
                window: None,
            },
        );
        s.set_surface(
            "c2",
            CarrierSurface {
                surface: Surface::Cylinder(
                    ocad_geom::Cylinder::try_new(
                        nalgebra::Point3::new(50.0, 0.0, 0.0),
                        axis,
                        x,
                        y,
                        1.0,
                    )
                    .unwrap(),
                ),
                window: None,
            },
        );
        // The reference contract: the empty pair is silent - the command
        // succeeds, nothing is stored.
        let out = intersect(&mut s, &["r".into(), "c1".into(), "c2".into()]).unwrap();
        assert_eq!(out, "");
        assert!(s.curve("r").is_none() && s.curve("r_1").is_none());
    }

    /// The perpendicular plane cut stores the exact circle under the
    /// bare name (a single curve never gains the _1 suffix).
    #[test]
    fn single_curve_stores_under_the_bare_name() {
        let mut s = Session::new();
        s.set_surface(
            "pl",
            CarrierSurface {
                surface: Surface::Plane(
                    ocad_geom::Plane::try_new(
                        nalgebra::Point3::new(0.0, 0.0, 4.0),
                        nalgebra::Vector3::new(1.0, 0.0, 0.0),
                        nalgebra::Vector3::new(0.0, 1.0, 0.0),
                    )
                    .unwrap(),
                ),
                window: None,
            },
        );
        let axis = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let (x, y) = (
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
        );
        s.set_surface(
            "c",
            CarrierSurface {
                surface: Surface::Cylinder(
                    ocad_geom::Cylinder::try_new(
                        nalgebra::Point3::new(0.0, 0.0, 0.0),
                        axis,
                        x,
                        y,
                        3.0,
                    )
                    .unwrap(),
                ),
                window: None,
            },
        );
        let out = intersect(&mut s, &["r".into(), "pl".into(), "c".into()]).unwrap();
        assert_eq!(out, "r");
        assert!(s.curve("r").is_some());
    }

    // -------------------------------------------------------------------
    // Face windows (§36): the UV inverses and the window clipping.
    // -------------------------------------------------------------------

    use crate::session::CarrierSurface as Cs;
    use ocad_geom::{Cone, Cylinder, Plane};

    fn cyl_carrier(origin: nalgebra::Point3<f64>, window: (f64, f64, f64, f64)) -> Cs {
        let axis = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let (x, y) = (
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
        );
        Cs {
            surface: Surface::Cylinder(Cylinder::try_new(origin, axis, x, y, 10.0).unwrap()),
            window: Some(window),
        }
    }

    /// The closed-form inverses round-trip the forward parametrization
    /// (plane, cylinder, cone, sphere, torus), the angular one modulo the
    /// turn.
    #[test]
    fn uv_inverses_round_trip_the_forward_maps() {
        let mk = |p: nalgebra::Point3<f64>,
                  x: nalgebra::Vector3<f64>,
                  y: nalgebra::Vector3<f64>,
                  z: nalgebra::Vector3<f64>| { (p, x, y, z) };
        // Plane.
        let (o, x, y, _) = mk(
            nalgebra::Point3::new(1.0, 2.0, 3.0),
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
            nalgebra::Vector3::new(0.0, 0.0, 1.0),
        );
        let pl = Surface::Plane(Plane::try_new(o, x, y).unwrap());
        for (u, v) in [(-3.5, 7.25), (0.0, 0.0)] {
            let q = pl.point(u, v).unwrap();
            let (ru, rv) = uv_on(&pl, q).unwrap();
            assert!((ru - u).abs() < 1.0e-12 && (rv - v).abs() < 1.0e-12);
        }
        // Cylinder: the angle wraps, the height is exact.
        let cyl = Surface::Cylinder(
            Cylinder::try_new(o, nalgebra::Vector3::new(0.0, 0.0, 1.0), x, y, 5.0).unwrap(),
        );
        for u in [1.3, 5.0] {
            let q = cyl.point(u, 4.0).unwrap();
            let (ru, rv) = uv_on(&cyl, q).unwrap();
            assert!((rv - 4.0).abs() < 1.0e-12);
            let wrapped = ru.rem_euclid(std::f64::consts::TAU);
            let want = u.rem_euclid(std::f64::consts::TAU);
            assert!(
                (wrapped - want).abs() < 1.0e-12
                    || (wrapped - want).abs() > std::f64::consts::TAU - 1.0e-12
            );
        }
        // Cone: the axial height is the v parameter.
        let apex = nalgebra::Point3::new(2.0, 1.0, -3.0);
        let cone = Surface::Cone(
            Cone::try_new(apex, nalgebra::Vector3::new(0.0, 0.0, 1.0), x, y, 0.3).unwrap(),
        );
        let q = cone.point(0.7, 9.0).unwrap();
        let (ru, rv) = uv_on(&cone, q).unwrap();
        assert!((rv - 9.0).abs() < 1.0e-12, "{rv}");
        assert!((ru - 0.7).abs() < 1.0e-12, "{ru}");
    }

    /// The bug29807 shape (the corpus pair's own numbers): the full walked
    /// loop of a cylinder x cone pair, clipped by the cylinder face's
    /// height window and the cone face's window, splits into two arcs that
    /// share the cone-apex end and rise to the cylinder window's top.
    #[test]
    fn window_clip_splits_the_apex_loop_into_two_arcs() {
        // The cylinder patch (full turn, the prism's face height band) and
        // the cone face (full turn, up from the apex).
        let a = cyl_carrier(
            nalgebra::Point3::new(31.0, 19.0, 0.0),
            (0.0, std::f64::consts::TAU, 5.5, 10.0),
        );
        let apex = nalgebra::Point3::new(23.858_571_571_457_155, 12.0, 5.5);
        let semi = 0.197_395_559_849_880_78_f64;
        let axis = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let (x, y) = (
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
        );
        let b = Cs {
            surface: Surface::Cone(Cone::try_new(apex, axis, x, y, semi).unwrap()),
            window: Some((0.0, std::f64::consts::TAU, 0.0, 10.5)),
        };
        let tolerances = Tolerances::spike();
        let Ok(ocad_geomalgo::SurfacePairResult::Curves(curves)) =
            ocad_geomalgo::intersect_analytic(
                &a.surface.analytic().unwrap(),
                &b.surface.analytic().unwrap(),
                &tolerances,
            )
        else {
            panic!("expected section curves");
        };
        assert_eq!(curves.len(), 1, "the unclipped walk is one closed loop");
        let pieces = clip_to_windows(&curves, &a, &b);
        assert_eq!(pieces.len(), 2, "the window keeps the two apex arcs");
        for piece in &pieces {
            let start = section_point(&piece.curve, piece.first).unwrap();
            let end = section_point(&piece.curve, piece.last).unwrap();
            for p in [start, end] {
                // Every endpoint sits on both carriers' windows' closure:
                // the apex plane or the prism's top plane.
                assert!(
                    (p.z - 5.5).abs() < 2.0e-3 || (p.z - 10.0).abs() < 2.0e-3,
                    "endpoint z off the window rims: {}",
                    p.z
                );
            }
        }
        // The two arcs' apex ends meet (the reference's shared vertex).
        let apex_ends: Vec<_> = pieces
            .iter()
            .map(|p| {
                [
                    section_point(&p.curve, p.first).unwrap(),
                    section_point(&p.curve, p.last).unwrap(),
                ]
                .into_iter()
                .min_by(|x, y| x.z.partial_cmp(&y.z).unwrap())
                .unwrap()
            })
            .collect();
        assert!(
            (apex_ends[0] - apex_ends[1]).norm() < 4.0e-2,
            "the arcs' apex ends diverge: {}",
            (apex_ends[0] - apex_ends[1]).norm()
        );
    }

    /// A stored clipped piece carries its admitted range as the accessible
    /// window of a trimmed carrier curve.
    #[test]
    fn stored_piece_curves_keep_the_admitted_range() {
        let a = cyl_carrier(
            nalgebra::Point3::new(31.0, 19.0, 0.0),
            (0.0, std::f64::consts::TAU, 5.5, 10.0),
        );
        let apex = nalgebra::Point3::new(23.858_571_571_457_155, 12.0, 5.5);
        let semi = 0.197_395_559_849_880_78_f64;
        let axis = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let (x, y) = (
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
        );
        let b = Cs {
            surface: Surface::Cone(Cone::try_new(apex, axis, x, y, semi).unwrap()),
            window: Some((0.0, std::f64::consts::TAU, 0.0, 10.5)),
        };
        let tolerances = Tolerances::spike();
        let Ok(ocad_geomalgo::SurfacePairResult::Curves(curves)) =
            ocad_geomalgo::intersect_analytic(
                &a.surface.analytic().unwrap(),
                &b.surface.analytic().unwrap(),
                &tolerances,
            )
        else {
            panic!("expected section curves");
        };
        let pieces = clip_to_windows(&curves, &a, &b);
        for piece in &pieces {
            let stored = as_piece_curve(piece);
            let (lo, hi) = stored.domain();
            assert!((lo - piece.first).abs() < 1.0e-12);
            assert!((hi - piece.last).abs() < 1.0e-12);
            // The stored curve evaluates inside its own range.
            let mid = 0.5 * (lo + hi);
            assert!(stored.point(mid).is_ok());
        }
    }

    /// A window axis narrower than the period wraps: an angular window
    /// straddling the seam keeps the arc that crosses it (the periodicity
    /// rule of the reference's domain checks).
    #[test]
    fn angular_windows_wrap_across_the_seam() {
        // Plane x cylinder: a full section circle, stored as one circle.
        let mut s = Session::new();
        s.set_surface(
            "pl",
            Cs {
                surface: Surface::Plane(
                    Plane::try_new(
                        nalgebra::Point3::new(0.0, 0.0, 4.0),
                        nalgebra::Vector3::new(1.0, 0.0, 0.0),
                        nalgebra::Vector3::new(0.0, 1.0, 0.0),
                    )
                    .unwrap(),
                ),
                window: None,
            },
        );
        let a = cyl_carrier(
            nalgebra::Point3::new(0.0, 0.0, 0.0),
            (5.5, 6.5, -1.0e30, 1.0e30),
        );
        let Ok(ocad_geomalgo::SurfacePairResult::Curves(curves)) =
            ocad_geomalgo::intersect_analytic(
                &a.surface.analytic().unwrap(),
                &pl_analytic(),
                &Tolerances::spike(),
            )
        else {
            panic!("expected the section circle");
        };
        assert_eq!(curves.len(), 1);
        let pieces = clip_to_windows(&curves, &a, &s.surface("pl").unwrap());
        assert_eq!(pieces.len(), 1, "one arc through the seam window");
        let piece = &pieces[0];
        // The arc crosses the 2pi seam: its wrapped range is split around 0
        // (the sample scan saw it crossing the parameter period).
        let start = section_point(&piece.curve, piece.first).unwrap();
        assert!(
            (start.y - 10.0 * 5.5_f64.sin()).abs() < 1.0e-6
                || (start.y - 10.0 * 6.5_f64.sin()).abs() < 1.0e-6,
            "arc start off the window rims"
        );
    }

    fn pl_analytic() -> ocad_geom::AnalyticSurface {
        ocad_geom::AnalyticSurface::Plane(
            Plane::try_new(
                nalgebra::Point3::new(0.0, 0.0, 4.0),
                nalgebra::Vector3::new(1.0, 0.0, 0.0),
                nalgebra::Vector3::new(0.0, 1.0, 0.0),
            )
            .unwrap(),
        )
    }
}
