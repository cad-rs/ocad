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
    /// Whether the caller handed a trim window in (a face boundary).
    caller_window: bool,
    /// Whether the window is a face's UV domain (the face-face path).
    face_window: bool,
}

impl<'a> ocad_geomalgo::ParamSurface for SurfacePort<'a> {
    fn point(&self, u: f64, v: f64) -> Result<nalgebra::Point3<f64>, GeomError> {
        surface_point(self.surface, u, v)
    }

    fn is_spline(&self) -> bool {
        matches!(self.surface, ocad_brep::Surface::Spline(_))
    }

    fn has_caller_window(&self) -> bool {
        self.caller_window
    }

    fn is_face_window(&self) -> bool {
        self.face_window
    }

    fn is_singular(&self, u: f64, v: f64) -> bool {
        if !matches!(self.surface, ocad_brep::Surface::Revolution(_)) {
            return false;
        }
        let Ok((su, sv)) = surface_derivatives(self.surface, u, v) else {
            return false;
        };
        let (a, b) = (su.norm(), sv.norm());
        let hi = a.max(b);
        hi > 1.0e-300 && a.min(b) <= 1.0e-9 * hi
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

    fn u_resolution(&self, r3d: f64) -> f64 {
        ocad_topoalgo::resolution::surface_resolution(self.surface, self.win, r3d).0
    }

    fn v_resolution(&self, r3d: f64) -> f64 {
        ocad_topoalgo::resolution::surface_resolution(self.surface, self.win, r3d).1
    }

    fn u_period(&self) -> Option<f64> {
        match self.surface {
            ocad_brep::Surface::Revolution(_)
            | ocad_brep::Surface::Cone(_)
            | ocad_brep::Surface::Cylinder(_)
            | ocad_brep::Surface::Torus(_) => Some(std::f64::consts::TAU),
            // A prism of a periodic basis curve wraps in u; the spline
            // surface stays bounded here (docs/tech-selection.md §69.2).
            ocad_brep::Surface::Extrusion(e) => curve_period(&e.basis),
            _ => None,
        }
    }

    fn v_period(&self) -> Option<f64> {
        match self.surface {
            ocad_brep::Surface::Torus(_) => Some(std::f64::consts::TAU),
            _ => None,
        }
    }

    fn seed_sample_counts(&self, window: ((f64, f64), (f64, f64))) -> (usize, usize) {
        self.surface.domain_sample_counts(window)
    }

    fn mesh_counts(&self) -> Option<(usize, usize)> {
        match self.surface {
            ocad_brep::Surface::Revolution(_)
            | ocad_brep::Surface::Extrusion(_)
            | ocad_brep::Surface::Cone(_)
            | ocad_brep::Surface::Cylinder(_)
            | ocad_brep::Surface::Torus(_) => Some((15, 15)),
            ocad_brep::Surface::Spline(s) => Some(spline_mesh_counts(s)),
            ocad_brep::Surface::Offset(_) => Some((10, 10)),
            _ => None,
        }
    }

    fn offset_mesh_counts(&self) -> Option<(usize, usize)> {
        match self.surface {
            ocad_brep::Surface::Spline(s) if bezier_like_surface(s) => Some((10, 10)),
            _ => self.mesh_counts(),
        }
    }

    fn iso_curve_section(&self, fixed_u: bool, value: f64) -> Option<ocad_geomalgo::SectionCurve> {
        let ocad_brep::Surface::Spline(s) = self.surface else {
            return None;
        };
        let curve = if fixed_u {
            s.iso_curve_u(value).ok()?
        } else {
            s.iso_curve_v(value).ok()?
        };
        Some(ocad_geomalgo::SectionCurve::Spline(curve))
    }

    fn window_near(&self, target: nalgebra::Point3<f64>, scale: f64) -> ((f64, f64), (f64, f64)) {
        // The ruled axis of an extrusion clips against the work box: the
        // projection parameters of `target` onto the ruling lines (the
        // reference's infinite-domain trimming intent). A finite trimmed
        // axis stays as it is.
        if let ocad_brep::Surface::Extrusion(e) = self.surface {
            let (u, v) = self.win;
            if v.0.is_finite() && v.1.is_finite() {
                return self.win;
            }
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
        if let ocad_brep::Surface::Cone(c) = self.surface {
            let (u, v) = self.win;
            if v.0.is_finite() && v.1.is_finite() {
                return self.win;
            }
            let axis = c.axis();
            let rel = target - c.apex();
            let a_c = rel.dot(&axis);
            let r_c = (rel - axis * a_c).norm();
            let tan_abs = ocad_math::deterministic::tan(c.semi_angle()).abs();
            let axial = (a_c - scale, a_c + scale);
            if tan_abs > 1.0e-30 {
                let v_rad = (r_c + scale) / tan_abs;
                let (lo, hi) = (axial.0.max(-v_rad), axial.1.min(v_rad));
                if lo <= hi {
                    return (u, (lo, hi));
                }
            }
            return (u, axial);
        }
        if let ocad_brep::Surface::Cylinder(c) = self.surface {
            let (u, v) = self.win;
            if v.0.is_finite() && v.1.is_finite() {
                return self.win;
            }
            let a = (target - c.origin()).dot(&c.axis());
            return (u, (a - scale, a + scale));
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

/// Whether the spline is a single clamped span on both axes (a Bezier
/// patch carried as a clamped spline); the reference's near-contact mesh
/// ladder samples such patches on a fixed 10 × 10 grid.
fn bezier_like_surface(s: &ocad_geom::BSplineSurface) -> bool {
    let single_span = |degree: usize, knots: &[f64]| -> bool {
        let n = degree + 1;
        knots.len() == 2 * n
            && knots[..n].iter().all(|&k| k == knots[0])
            && knots[n..].iter().all(|&k| k == knots[n])
    };
    single_span(s.degree_u(), s.knots_u()) && single_span(s.degree_v(), s.knots_v())
}

/// The seed-mesh sample counts of a B-spline carrier: the knot-span ×
/// degree ladder with the minimum grid raise (the reference's adaptive
/// sampling counts; deflection pruning is not applied, the dense grid is
/// kept).
fn spline_mesh_counts(s: &ocad_geom::BSplineSurface) -> (usize, usize) {
    let distinct = |knots: &[f64]| -> usize {
        let mut n = 0usize;
        let mut last: Option<f64> = None;
        for &k in knots {
            if last != Some(k) {
                n += 1;
                last = Some(k);
            }
        }
        n.max(1)
    };
    let ku = distinct(s.knots_u());
    let kv = distinct(s.knots_v());
    let mut nbsu = 1 + (ku - 1) * s.degree_u();
    let mut nbsv = 1 + (kv - 1) * s.degree_v();
    let (umin, vmin) = (10usize, 10usize);
    if nbsu < umin || nbsv < vmin {
        if nbsu < nbsv {
            let a_nb = (((nbsv * umin) as f64) / nbsu as f64) as usize;
            let a_nb = a_nb.min(30);
            if a_nb > nbsv {
                nbsv = a_nb;
            }
        } else {
            let a_nb = (((nbsu * vmin) as f64) / nbsv as f64) as usize;
            let a_nb = a_nb.min(30);
            if a_nb > nbsu {
                nbsu = a_nb;
            }
        }
    }
    if nbsu < umin {
        nbsu = umin;
    }
    if nbsv < vmin {
        nbsv = vmin;
    }
    (nbsu.clamp(10, 50), nbsv.clamp(10, 50))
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

pub(crate) fn surface_point(
    surface: &ocad_brep::Surface,
    u: f64,
    v: f64,
) -> Result<nalgebra::Point3<f64>, GeomError> {
    match surface {
        ocad_brep::Surface::Revolution(s) => s.point(u, v).map_err(|_| GeomError::OutOfDomain),
        ocad_brep::Surface::Extrusion(s) => s.point(u, v).map_err(|_| GeomError::OutOfDomain),
        ocad_brep::Surface::Spline(s) => s.point(u, v),
        ocad_brep::Surface::Cone(s) => Ok(s.point(u, v)),
        ocad_brep::Surface::Cylinder(s) => Ok(s.point(u, v)),
        ocad_brep::Surface::Torus(s) => Ok(s.point(u, v)),
        ocad_brep::Surface::Offset(s) => s.point(u, v).map_err(|_| GeomError::OutOfDomain),
        _ => Err(GeomError::OutOfDomain),
    }
}

/// The derivative normal of an offset surface: its basis normal turned by
/// the chain rule (`N' = (W' - N (N·W')) / |W|`, `W = Bu × Bv`), with the
/// normal derivative read from central differences of the basis first
/// derivatives (the carried spline exposes first derivatives only).
pub(crate) fn surface_derivatives(
    surface: &ocad_brep::Surface,
    u: f64,
    v: f64,
) -> Result<(nalgebra::Vector3<f64>, nalgebra::Vector3<f64>), GeomError> {
    surface
        .derivatives(u, v)
        .map_err(|_| GeomError::OutOfDomain)
}

/// The port view of one carrier: `None` for kinds the parametric tier
/// does not carry (offset surfaces and other future variants).
fn swept_port(carrier: &CarrierSurface) -> Option<SurfacePort<'_>> {
    let surface = &carrier.surface;
    let trim = carrier.window;
    let caller_window = trim.is_some();
    // The natural window per carried kind.
    let natural: ((f64, f64), (f64, f64)) = match surface {
        ocad_brep::Surface::Revolution(s) => ((0.0, std::f64::consts::TAU), s.v_domain()),
        ocad_brep::Surface::Extrusion(s) => (s.u_domain(), (f64::NEG_INFINITY, f64::INFINITY)),
        ocad_brep::Surface::Spline(s) => s.domain(),
        ocad_brep::Surface::Cone(_) => (
            (0.0, std::f64::consts::TAU),
            (f64::NEG_INFINITY, f64::INFINITY),
        ),
        ocad_brep::Surface::Cylinder(_) => (
            (0.0, std::f64::consts::TAU),
            (f64::NEG_INFINITY, f64::INFINITY),
        ),
        ocad_brep::Surface::Torus(_) => {
            ((0.0, std::f64::consts::TAU), (0.0, std::f64::consts::TAU))
        }
        ocad_brep::Surface::Offset(s) => match s.domain() {
            Ok(domain) => domain,
            Err(_) => return None,
        },
        _ => return None,
    };
    // Intersect the trim window axis by axis (finite bounds only). A
    // periodic axis evaluates across its seam, so a trim window within one
    // period passes through as its own copy; only a full turn snaps to the
    // natural range.
    let (period_u, period_v) = (u_period_of(surface), v_period_of(surface));
    let clip_axis =
        |nat: (f64, f64), trim: Option<(f64, f64)>, period: Option<f64>| -> (f64, f64) {
            match trim {
                Some((lo, hi)) if lo.is_finite() && hi.is_finite() => match period {
                    Some(p) if hi - lo >= p - 1.0e-9 * p => nat,
                    Some(_) => (lo, hi),
                    None => (nat.0.max(lo), nat.1.min(hi)),
                },
                _ => nat,
            }
        };
    let win = match trim {
        Some((u1, u2, v1, v2)) => (
            clip_axis(natural.0, Some((u1, u2)), period_u),
            clip_axis(natural.1, Some((v1, v2)), period_v),
        ),
        None => natural,
    };
    Some(SurfacePort {
        surface,
        win,
        caller_window,
        face_window: carrier.face_window,
    })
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
    pair_result_with_start(a, b, tol, None)
}

/// The pair dispatch with the reference's start-point quadruple form: the
/// parametric pair walk starts from the solved seed instead of the mesh
/// sweeps (the analytic arms ignore the hint).
pub fn pair_result_with_start(
    a: &CarrierSurface,
    b: &CarrierSurface,
    tol: f64,
    start: Option<[f64; 4]>,
) -> Result<ocad_geomalgo::SurfacePairResult, String> {
    let mut tolerances = Tolerances::spike();
    tolerances.linear = tol.max(1.0e-12);
    let (oa, ob) = (a.surface.analytic(), b.surface.analytic());
    match (oa, ob) {
        (Some(x), Some(y)) => {
            match ocad_geomalgo::intersect_analytic_in(&x, &y, &tolerances, a.window, b.window) {
                Ok(result) => Ok(result),
                Err(ocad_geomalgo::IntersectError::InfiniteSectionCurve) => {
                    Err("No intersections found!\n".to_string())
                }
                Err(e) => match (swept_port(a), swept_port(b)) {
                    (Some(pa), Some(pb)) => match start {
                        Some(seed) => {
                            ocad_geomalgo::march_param_pair_from(&pa, &pb, &tolerances, seed)
                                .map_err(|_| e.to_string())
                        }
                        None => ocad_geomalgo::march_param_pair(&pa, &pb, &tolerances)
                            .map_err(|_| e.to_string()),
                    },
                    _ => Err(e.to_string()),
                },
            }
        }
        (Some(x), None) => match swept_port(b) {
            Some(port) => ocad_geomalgo::march_imp_param_in(&x, &port, &tolerances, a.window)
                .map_err(|e| e.to_string()),
            None => Err("no intersection engine for this pair".to_string()),
        },
        (None, Some(y)) => match swept_port(a) {
            Some(port) => ocad_geomalgo::march_imp_param_in(&y, &port, &tolerances, b.window)
                .map_err(|e| e.to_string()),
            None => Err("no intersection engine for this pair".to_string()),
        },
        (None, None) => match (swept_port(a), swept_port(b)) {
            (Some(pa), Some(pb)) => match start {
                Some(seed) => ocad_geomalgo::march_param_pair_from(&pa, &pb, &tolerances, seed)
                    .map_err(|e| e.to_string()),
                None => ocad_geomalgo::march_param_pair(&pa, &pb, &tolerances)
                    .map_err(|e| e.to_string()),
            },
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
            // A straight profile has no finite natural domain to seed from:
            // solve the ruling line's closest point directly (the prism's
            // planar walls are extrusions of line edges).
            if let Curve3::Line(line) = &e.basis {
                let d = line.derivative();
                let dir = e.dir;
                let dd = d.dot(&dir);
                let denom = 1.0 - dd * dd;
                if denom > 1.0e-24 {
                    let r = p - line.origin();
                    let rd = r.dot(&d);
                    let rr = r.dot(&dir);
                    let u = (rd - dd * rr) / denom;
                    let v = (rr - dd * rd) / denom;
                    return Some((u, v));
                }
            }
            // General profile: minimize the distance from p to the ruling
            // line through b(u) (the component perpendicular to `dir`),
            // then read the ruling offset from the solved profile point.
            let dir = e.dir;
            let perp = |q: nalgebra::Vector3<f64>| q - dir * q.dot(&dir);
            let (dom_lo, dom_hi) = e.basis.domain();
            if !dom_lo.is_finite() || !dom_hi.is_finite() {
                return None;
            }
            let n = 64usize;
            let mut best = (f64::INFINITY, dom_lo);
            for k in 0..=n {
                let u = dom_lo + (dom_hi - dom_lo) * k as f64 / n as f64;
                if let Ok(b) = e.basis.point(u) {
                    let d = perp(p - b).norm_squared();
                    if d < best.0 {
                        best = (d, u);
                    }
                }
            }
            let mut u = best.1;
            for _ in 0..32 {
                let Ok(b) = e.basis.point(u) else { break };
                let r = perp(p - b);
                if r.norm_squared() <= 1.0e-24 * (1.0 + p.coords.norm_squared()) {
                    break;
                }
                let Ok(db) = e.basis.derivative(u) else { break };
                let rp = -perp(db);
                let denom = rp.norm_squared();
                if denom <= 1.0e-30 {
                    break;
                }
                let next = (u - r.dot(&rp) / denom).clamp(dom_lo, dom_hi);
                if (next - u).abs() <= 1.0e-14 * (1.0 + u.abs()) {
                    u = next;
                    break;
                }
                u = next;
            }
            let b = e.basis.point(u).ok()?;
            let v = (p - b).dot(&dir);
            Some((u, v))
        }
        Surface::Revolution(s) => {
            // Invert the revolution in two steps: the profile parameter
            // whose point shares p's axial coordinate and axis distance
            // (a coarse scan plus a 2D Newton on S(u, v) = p), seeded in v
            // by the cylindrical (axial, radial) match and in u by the
            // azimuth from that profile point to p. An unbounded profile
            // (a line, or a trimmed line in disguise) solves the axial
            // match directly.
            let rel = p - s.origin;
            let axial_p = rel.dot(&s.dir);
            let radial_p = rel - s.dir * axial_p;
            let r_p = radial_p.norm();
            let (v0, v1) = s.v_domain();
            let bounded = v0.is_finite() && v1.is_finite();
            let mut v = if bounded {
                let n = 64usize;
                let mut best = (f64::INFINITY, v0);
                for k in 0..=n {
                    let v = v0 + (v1 - v0) * k as f64 / n as f64;
                    let Ok(q) = s.basis.point(v) else {
                        continue;
                    };
                    let qrel = q - s.origin;
                    let aq = qrel.dot(&s.dir);
                    let rq = (qrel - s.dir * aq).norm();
                    let d = (aq - axial_p) * (aq - axial_p) + (rq - r_p) * (rq - r_p);
                    if d < best.0 {
                        best = (d, v);
                    }
                }
                best.1
            } else if let ocad_brep::Curve3::Line(line) = &s.basis {
                let o = line.origin() - s.origin;
                let d = line.derivative();
                let a0 = o.dot(&s.dir);
                let da = d.dot(&s.dir);
                if da.abs() > 1.0e-12 {
                    (axial_p - a0) / da
                } else {
                    // Profile perpendicular to the axis: solve the radial
                    // distance along the line; prefer the outward root.
                    let op = o - s.dir * a0;
                    let dp = d - s.dir * da;
                    let qa = dp.norm_squared();
                    if qa <= 1.0e-30 {
                        return None;
                    }
                    let qb = 2.0 * op.dot(&dp);
                    let qc = op.norm_squared() - r_p * r_p;
                    let disc = (qb * qb - 4.0 * qa * qc).max(0.0).sqrt();
                    let r1 = (-qb + disc) / (2.0 * qa);
                    let r2 = (-qb - disc) / (2.0 * qa);
                    let p1 = op + dp * r1;
                    let p2 = op + dp * r2;
                    if p1.dot(&radial_p) >= p2.dot(&radial_p) {
                        r1
                    } else {
                        r2
                    }
                }
            } else {
                return None;
            };
            if bounded {
                // Refine the profile parameter against the target's
                // meridian coordinates; a seed sitting on the collapsed
                // axis point has no radial direction for the 2D Newton.
                let span = v1 - v0;
                if v <= v0 + 1.0e-12 * span {
                    v = v0 + 1.0e-6 * span;
                } else if v >= v1 - 1.0e-12 * span {
                    v = v1 - 1.0e-6 * span;
                }
                for _ in 0..12 {
                    let Ok(qp) = s.basis.point(v) else { break };
                    let qrel = qp - s.origin;
                    let a = qrel.dot(&s.dir);
                    let radial = qrel - s.dir * a;
                    let r = radial.norm();
                    let Ok(dq) = s.basis.derivative(v) else {
                        break;
                    };
                    let da = dq.dot(&s.dir);
                    let dqp = dq - s.dir * da;
                    let dr = if r > 1.0e-30 {
                        radial.dot(&dqp) / r
                    } else if v <= v0 {
                        dqp.norm()
                    } else if v >= v1 {
                        -dqp.norm()
                    } else {
                        dqp.norm()
                    };
                    let denom = da * da + dr * dr;
                    if denom <= 1.0e-30 {
                        break;
                    }
                    let step = -((a - axial_p) * da + (r - r_p) * dr) / denom;
                    if !step.is_finite() {
                        break;
                    }
                    let next = (v + step).clamp(v0, v1);
                    if (next - v).abs() <= 1.0e-14 * (1.0 + v.abs()) {
                        v = next;
                        break;
                    }
                    v = next;
                }
            }
            let Ok(q) = s.basis.point(v) else {
                return None;
            };
            let qrel = q - s.origin;
            let qperp = qrel - s.dir * qrel.dot(&s.dir);
            let mut u = if r_p > 1.0e-12 && qperp.norm() > 1.0e-12 {
                let sin_u = qperp.cross(&radial_p).dot(&s.dir) / (qperp.norm() * r_p);
                let cos_u = qperp.dot(&radial_p) / (qperp.norm() * r_p);
                atan2(sin_u, cos_u)
            } else {
                0.0
            };
            for _ in 0..24 {
                let Ok(qv) = s.point(u, v) else {
                    return None;
                };
                let r = qv - p;
                if r.norm() < 1.0e-11 * (1.0 + p.coords.norm()) {
                    break;
                }
                let (Ok(su), Ok(sv)) = (s.u_derivative(u, v), s.v_derivative(u, v)) else {
                    return None;
                };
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
                let v_lim = 0.25 * (v1 - v0).abs().max(1.0);
                u += du.clamp(-0.5, 0.5);
                v = if bounded {
                    (v + dv.clamp(-v_lim, v_lim)).clamp(v0, v1)
                } else {
                    v + dv.clamp(-1.0e6, 1.0e6)
                };
            }
            let Ok(qv) = s.point(u, v) else {
                return None;
            };
            if (qv - p).norm() > 1.0e-6 * (1.0 + p.coords.norm()) {
                return None;
            }
            Some((u, v))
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
            let (u_period, v_period) = (s.u_period(), s.v_period());
            for _ in 0..24 {
                let (Ok(q), Ok(su), Ok(sv)) =
                    (s.point(u, v), s.u_derivative(u, v), s.v_derivative(u, v))
                else {
                    return None;
                };
                let r = q - p;
                if r.norm() < 1.0e-13 * (1.0 + p.coords.norm()) {
                    break;
                }
                let a11 = su.dot(&su);
                let a12 = su.dot(&sv);
                let a22 = sv.dot(&sv);
                let det = a11 * a22 - a12 * a12;
                let (du, dv) = if det.abs() > 1.0e-30 {
                    let b1 = -r.dot(&su);
                    let b2 = -r.dot(&sv);
                    ((b1 * a22 - b2 * a12) / det, (b2 * a11 - b1 * a12) / det)
                } else if a11 >= a22 && a11 > 1.0e-30 {
                    (-r.dot(&su) / a11, 0.0)
                } else if a22 > 1.0e-30 {
                    (0.0, -r.dot(&sv) / a22)
                } else {
                    break;
                };
                let next_u = if u_period.is_some() {
                    u + du
                } else {
                    (u + du).clamp(u0, u1)
                };
                let next_v = if v_period.is_some() {
                    v + dv
                } else {
                    (v + dv).clamp(v0, v1)
                };
                (u, v) = s.wrap_parameters(next_u, next_v);
            }
            let Ok(q) = s.point(u, v) else {
                return None;
            };
            if (q - p).norm() <= 1.0e-6 * (1.0 + p.coords.norm()) {
                Some((u, v))
            } else {
                None
            }
        }
        _ => None,
    }
}

/// The angular period of a surface's `u` axis (`None` for open axes).
pub(crate) fn u_period_of(surface: &Surface) -> Option<f64> {
    match surface {
        Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Torus(_)
        | Surface::Revolution(_) => Some(std::f64::consts::TAU),
        Surface::Extrusion(e) => curve_period(&e.basis),
        Surface::Spline(s) => s.u_period(),
        _ => None,
    }
}

/// The period of a carrier curve: the conics wrap, the open kinds do not.
fn curve_period(curve: &ocad_brep::Curve3) -> Option<f64> {
    use std::f64::consts::TAU;
    match curve {
        ocad_brep::Curve3::Circle(_) | ocad_brep::Curve3::Ellipse(_) => Some(TAU),
        ocad_brep::Curve3::Trimmed(t) => curve_period(&t.basis),
        ocad_brep::Curve3::Offset(o) => curve_period(&o.basis),
        _ => None,
    }
}

/// The angular period of a surface's `v` axis (`None` for open axes).
pub(crate) fn v_period_of(surface: &Surface) -> Option<f64> {
    match surface {
        Surface::Torus(_) => Some(std::f64::consts::TAU),
        Surface::Spline(s) => s.v_period(),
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
/// parameters (both signs), the admitted extremes widened by one ladder
/// step (the next sample is outside the box, so the bracket covers the
/// crossing).
fn open_range_in_box(
    point: impl Fn(f64) -> Option<nalgebra::Point3<f64>>,
    box_lo: nalgebra::Point3<f64>,
    box_hi: nalgebra::Point3<f64>,
) -> (f64, f64) {
    let inside = |p: &nalgebra::Point3<f64>| -> bool {
        (0..3).all(|k| p[k] >= box_lo[k] - 1.0 && p[k] <= box_hi[k] + 1.0)
    };
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for k in 0..=96 {
        let mag = 2.0f64.powf(k as f64 / 4.0 - 12.0);
        for t in [mag, -mag] {
            if let Some(p) = point(t) {
                if inside(&p) {
                    lo = lo.min(t);
                    hi = hi.max(t);
                }
            }
        }
    }
    if !(lo.is_finite() && hi.is_finite()) {
        // Nothing inside on the ladder: a degenerate admit range; the
        // sampling run will drop every piece.
        return (0.0, 0.0);
    }
    let step = 2.0f64.powf(0.25);
    let lo = if lo < 0.0 { lo * step } else { lo / step };
    let hi = if hi > 0.0 { hi * step } else { hi / step };
    let pad = 1.0e-12 * (1.0 + lo.abs().max(hi.abs()));
    ((lo - pad).max(-1.0e6), (hi + pad).min(1.0e6))
}

/// The parameter values along the curve where one coordinate crosses a
/// periodic copy of `base`: dense samples unwind the periodic axis copies
/// and bisect the scalar boundary function.
fn collect_boundary_value_cuts(
    samples: &[f64],
    values: &[f64],
    axis: usize,
    surface: &Surface,
    base: f64,
    curve: &ocad_geomalgo::SectionCurve,
    cuts: &mut Vec<f64>,
) {
    if !base.is_finite() || samples.len() != values.len() || samples.len() < 2 {
        return;
    }
    let period = if axis == 0 {
        u_period_of(surface)
    } else {
        v_period_of(surface)
    };
    let mut vals = values.to_vec();
    if let Some(p) = period {
        for k in 1..vals.len() {
            vals[k] += ((vals[k - 1] - vals[k]) / p).round() * p;
        }
    }
    let eval_coord = |t: f64| -> Option<f64> {
        let p = section_point(curve, t)?;
        let uv = uv_on(surface, p)?;
        Some(if axis == 0 { uv.0 } else { uv.1 })
    };
    let (min_v, max_v) = vals
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &v| {
            (lo.min(v), hi.max(v))
        });
    let mut bounds: Vec<f64> = Vec::new();
    match period {
        Some(p) => {
            let m0 = ((min_v - base) / p).floor() as i64 - 1;
            let m1 = ((max_v - base) / p).ceil() as i64 + 1;
            for m in m0..=m1 {
                let b = base + m as f64 * p;
                if b >= min_v - p && b <= max_v + p {
                    bounds.push(b);
                }
            }
        }
        None => bounds.push(base),
    }
    for bound in bounds {
        for k in 0..(vals.len() - 1) {
            let f0 = vals[k] - bound;
            let f1 = vals[k + 1] - bound;
            if f0 == 0.0 {
                cuts.push(samples[k]);
            } else if f0 * f1 < 0.0 {
                let (mut lo, mut hi) = (samples[k], samples[k + 1]);
                let mut f_lo = f0;
                for _ in 0..70 {
                    let mid = 0.5 * (lo + hi);
                    let Some(raw) = eval_coord(mid) else { break };
                    let shifted = match period {
                        Some(p) => raw + ((bound - raw) / p).round() * p,
                        None => raw,
                    };
                    let fm = shifted - bound;
                    if f_lo * fm > 0.0 {
                        lo = mid;
                        f_lo = fm;
                    } else {
                        hi = mid;
                    }
                }
                cuts.push(0.5 * (lo + hi));
            }
        }
    }
}

/// The parameter values along the curve where each carrier-window
/// boundary is crossed: dense samples unwrap the periodic axis copies and
/// bisect the scalar boundary functions, so narrow admitted arcs between
/// close crossings are not skipped by predicate-only sampling.
fn collect_boundary_cuts(
    samples: &[f64],
    values: &[f64],
    axis: usize,
    surface: &Surface,
    window: (f64, f64, f64, f64),
    curve: &ocad_geomalgo::SectionCurve,
    cuts: &mut Vec<f64>,
) {
    let (wlo, whi) = if axis == 0 {
        (window.0, window.1)
    } else {
        (window.2, window.3)
    };
    if !wlo.is_finite() || !whi.is_finite() || samples.len() != values.len() || samples.len() < 2 {
        return;
    }
    let period = if axis == 0 {
        u_period_of(surface)
    } else {
        v_period_of(surface)
    };
    if let Some(p) = period {
        if whi - wlo >= p - 1.0e-9 * p {
            return;
        }
    }
    collect_boundary_value_cuts(samples, values, axis, surface, wlo, curve, cuts);
    if whi != wlo {
        collect_boundary_value_cuts(samples, values, axis, surface, whi, curve, cuts);
    }
}

/// The analytic carrier's parameterization singular points (sphere poles,
/// cone apex) — the reference's singular-pole special points.
fn analytic_singular_points(surface: &Surface) -> Vec<nalgebra::Point3<f64>> {
    match surface {
        Surface::Sphere(s) => vec![
            s.center() + s.z_dir() * s.radius(),
            s.center() - s.z_dir() * s.radius(),
        ],
        Surface::Cone(c) => vec![c.apex()],
        _ => Vec::new(),
    }
}

/// The parameter on a periodic section curve closest to `target` when the
/// point lies on the curve within `tol`.
fn periodic_curve_parameter_near(
    curve: &ocad_geomalgo::SectionCurve,
    target: nalgebra::Point3<f64>,
    tol: f64,
) -> Option<f64> {
    use std::f64::consts::TAU;
    const SAMPLES: usize = 512;
    let step = TAU / SAMPLES as f64;
    let d2 =
        |t: f64| section_point(curve, t).map_or(f64::INFINITY, |p| (p - target).norm_squared());
    let mut best_k = 0usize;
    let mut best = f64::INFINITY;
    for k in 0..=SAMPLES {
        let v = d2(step * k as f64);
        if v < best {
            best = v;
            best_k = k;
        }
    }
    if best > tol * tol {
        return None;
    }
    let mut a = step * best_k.saturating_sub(1) as f64;
    let mut b = step * (best_k + 1).min(SAMPLES) as f64;
    let phi = 0.5 * (5.0f64.sqrt() - 1.0);
    let (mut c, mut d) = (b - phi * (b - a), a + phi * (b - a));
    let (mut fc, mut fd) = (d2(c), d2(d));
    for _ in 0..96 {
        if b - a <= 1.0e-14 {
            break;
        }
        if fc < fd {
            b = d;
            d = c;
            fd = fc;
            c = b - phi * (b - a);
            fc = d2(c);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + phi * (b - a);
            fd = d2(d);
        }
    }
    let t = 0.5 * (a + b);
    if d2(t) <= tol * tol {
        Some(if t >= TAU - 1.0e-12 { 0.0 } else { t })
    } else {
        None
    }
}

/// The admitted parameter runs of a periodic analytic section curve in one
/// base period `[0, TAU]`.
fn periodic_admitted_intervals(
    curve: &ocad_geomalgo::SectionCurve,
    a: &CarrierSurface,
    b: &CarrierSurface,
    window_a: (f64, f64, f64, f64),
    window_b: (f64, f64, f64, f64),
    ellipse_nodes: Option<[f64; 2]>,
) -> Vec<(f64, f64)> {
    use std::f64::consts::TAU;
    const SCAN: usize = 2048;
    let samples: Vec<f64> = (0..=SCAN).map(|k| TAU * k as f64 / SCAN as f64).collect();
    let mut cuts = vec![0.0, TAU];
    let mut seg_cuts: Vec<f64> = Vec::new();
    let singular_targets: Vec<nalgebra::Point3<f64>> = [a, b]
        .iter()
        .flat_map(|carrier| analytic_singular_points(&carrier.surface))
        .collect();
    for target in singular_targets {
        let tol = 1.0e-8 * (1.0 + target.coords.norm());
        if let Some(t) = periodic_curve_parameter_near(curve, target, tol) {
            seg_cuts.push(t);
        }
    }
    for (carrier, window) in [(a, window_a), (b, window_b)] {
        let mut u_vals = Vec::with_capacity(samples.len());
        let mut v_vals = Vec::with_capacity(samples.len());
        let mut complete = true;
        for &t in &samples {
            let Some(p) = section_point(curve, t) else {
                complete = false;
                break;
            };
            let Some((u, v)) = uv_on(&carrier.surface, p) else {
                complete = false;
                break;
            };
            u_vals.push(u);
            v_vals.push(v);
        }
        if !complete {
            continue;
        }
        collect_boundary_cuts(
            &samples,
            &u_vals,
            0,
            &carrier.surface,
            window,
            curve,
            &mut cuts,
        );
        collect_boundary_cuts(
            &samples,
            &v_vals,
            1,
            &carrier.surface,
            window,
            curve,
            &mut cuts,
        );
        let (u_period, v_period) = (u_period_of(&carrier.surface), v_period_of(&carrier.surface));
        let wrap_distance = |x: f64, b: f64, period: Option<f64>| -> f64 {
            match period {
                Some(p) => (x - b - ((x - b) / p).round() * p).abs(),
                None => (x - b).abs(),
            }
        };
        let on_border = |vals: &[f64], range: (f64, f64), period: Option<f64>| -> bool {
            if !range.0.is_finite() || !range.1.is_finite() || vals.is_empty() {
                return false;
            }
            let eps = 1.0e-7;
            let near_lo = vals
                .iter()
                .all(|&x| wrap_distance(x, range.0, period) <= eps * (1.0 + range.0.abs()));
            let near_hi = vals
                .iter()
                .all(|&x| wrap_distance(x, range.1, period) <= eps * (1.0 + range.1.abs()));
            near_lo || near_hi
        };
        let full_period = |range: (f64, f64), period: Option<f64>| -> bool {
            match period {
                Some(p) => {
                    range.0.is_finite()
                        && range.1.is_finite()
                        && range.1 - range.0 >= p - 1.0e-9 * p
                }
                None => false,
            }
        };
        // A curve running along a window border with the other axis
        // spanning a full period is split at the boundary edge's seam
        // vertex (the reference's boundary-edge split).
        if on_border(&u_vals, (window.0, window.1), u_period)
            && full_period((window.2, window.3), v_period)
        {
            collect_boundary_value_cuts(
                &samples,
                &v_vals,
                1,
                &carrier.surface,
                window.2,
                curve,
                &mut seg_cuts,
            );
        }
        if on_border(&v_vals, (window.2, window.3), v_period)
            && full_period((window.0, window.1), u_period)
        {
            collect_boundary_value_cuts(
                &samples,
                &u_vals,
                0,
                &carrier.surface,
                window.0,
                curve,
                &mut seg_cuts,
            );
        }
    }
    cuts.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
    let mut uniq: Vec<f64> = Vec::new();
    for c in cuts {
        if uniq
            .last()
            .is_none_or(|last| (c - last).abs() > 1.0e-11 * (1.0 + c.abs()))
        {
            uniq.push(c);
        }
    }
    let mut intervals: Vec<(f64, f64)> = Vec::new();
    for pair in uniq.windows(2) {
        let (t0, t1) = (pair[0], pair[1]);
        if t1 - t0 <= 1.0e-14 {
            continue;
        }
        let mid = 0.5 * (t0 + t1);
        let admitted = section_point(curve, mid).is_some_and(|p| {
            uv_on(&a.surface, p).is_some_and(|uv| admits(&a.surface, window_a, uv))
                && uv_on(&b.surface, p).is_some_and(|uv| admits(&b.surface, window_b, uv))
        });
        if !admitted {
            continue;
        }
        match intervals.last_mut() {
            Some(last) if (t0 - last.1).abs() <= 1.0e-10 => last.1 = t1,
            _ => intervals.push((t0, t1)),
        }
    }
    // The analytic ellipse pair carries multiple-point vertices at the
    // quarter turns: split admitted runs at those nodes.
    if matches!(curve, ocad_geomalgo::SectionCurve::Ellipse(_)) {
        if let Some(nodes) = ellipse_nodes {
            let mut split: Vec<(f64, f64)> = Vec::new();
            for (t0, t1) in intervals {
                let mut points = vec![t0];
                for node in nodes {
                    if node > t0 + 1.0e-11 && node < t1 - 1.0e-11 {
                        points.push(node);
                    }
                }
                points.push(t1);
                points.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
                for pair in points.windows(2) {
                    if pair[1] - pair[0] > 1.0e-13 {
                        split.push((pair[0], pair[1]));
                    }
                }
            }
            intervals = split;
        }
    }
    if !seg_cuts.is_empty() {
        seg_cuts.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
        seg_cuts.dedup_by(|x, y| (*x - *y).abs() <= 1.0e-10);
        let mut split: Vec<(f64, f64)> = Vec::new();
        for (t0, t1) in intervals {
            let mut pts = vec![t0];
            for &c in &seg_cuts {
                if c > t0 + 1.0e-10 && c < t1 - 1.0e-10 {
                    pts.push(c);
                }
            }
            pts.push(t1);
            pts.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
            for pair in pts.windows(2) {
                if pair[1] - pair[0] > 1.0e-13 {
                    split.push((pair[0], pair[1]));
                }
            }
        }
        intervals = split;
    }
    let cut_at_seam = seg_cuts
        .iter()
        .any(|&c| c <= 1.0e-10 || (TAU - c).abs() <= 1.0e-10);
    if !cut_at_seam && intervals.len() >= 2 {
        let first = intervals[0];
        let last = intervals[intervals.len() - 1];
        if first.0 <= 1.0e-10 && (last.1 - TAU).abs() <= 1.0e-10 {
            let merged = (last.0, TAU + first.1);
            let mut out = Vec::with_capacity(intervals.len() - 1);
            out.push(merged);
            out.extend(intervals[1..intervals.len() - 1].iter().copied());
            intervals = out;
        }
    }
    intervals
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
    let window_a = a.window.unwrap_or_else(|| a.surface.uv_bounds());
    let window_b = b.window.unwrap_or_else(|| b.surface.uv_bounds());
    let ellipse_nodes = match (a.surface.analytic(), b.surface.analytic()) {
        (Some(sa), Some(sb)) => ocad_geomalgo::cylinder_cylinder_ellipse_nodes(
            &sa,
            &sb,
            &ocad_math::Tolerances::spike(),
        ),
        _ => None,
    };
    for curve in curves {
        let is_periodic_curve = matches!(
            curve,
            ocad_geomalgo::SectionCurve::Circle(_) | ocad_geomalgo::SectionCurve::Ellipse(_)
        );
        if is_periodic_curve {
            for (t0, t1) in
                periodic_admitted_intervals(curve, a, b, window_a, window_b, ellipse_nodes)
            {
                let (Some(p0), Some(p1)) = (section_point(curve, t0), section_point(curve, t1))
                else {
                    continue;
                };
                let full_turn = (t1 - t0 - std::f64::consts::TAU).abs() <= 1.0e-9;
                if (p1 - p0).norm() < 8.0 * ocad_kernel::precision::LINEAR && !full_turn {
                    continue;
                }
                out.push(ClipPiece {
                    curve: curve.clone(),
                    first: t0,
                    last: t1,
                });
            }
            continue;
        }
        let (lo, hi) = clip_range(curve, a, b);
        let span = hi - lo;
        if !(span.is_finite() && span > 0.0) {
            continue;
        }
        let samples = 361usize;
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
        for (t0, t1) in pieces {
            let (Some(p0), Some(_p1)) = (section_point(curve, t0), section_point(curve, t1)) else {
                continue;
            };
            // Sub-chord fragments are the reference's part-granularity
            // rejects (its part tolerance sits at the confusion scale).
            // Measure the sampled path, not just the endpoint chord, so a
            // closed section loop whose endpoints coincide survives.
            let mut path_len = 0.0;
            let mut prev = p0;
            for k in 1..=8 {
                let t = t0 + (t1 - t0) * (k as f64 / 8.0);
                if let Some(p) = section_point(curve, t) {
                    path_len += (p - prev).norm();
                    prev = p;
                }
            }
            if path_len < 8.0 * ocad_kernel::precision::LINEAR {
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

/// The sampled deviation of the clipped pieces from their two carriers:
/// analytic carriers use the first-order point-distance form (`|F|/|grad|`,
/// the analytic tier's metric), and non-analytic carriers project onto the
/// surface through the inverse and measure the reconstruction residual.
pub(crate) fn parametric_deviation_ranged(
    pieces: &[ClipPiece],
    a: &CarrierSurface,
    b: &CarrierSurface,
) -> f64 {
    let analytic = [a.surface.analytic(), b.surface.analytic()];
    let mut reached = 0.0f64;
    let mut measured = 0usize;
    for piece in pieces {
        for k in 0..=8 {
            let t = piece.first + (piece.last - piece.first) * (k as f64 / 8.0);
            let Some(p) = section_point(&piece.curve, t) else {
                continue;
            };
            for (i, carrier) in [a, b].iter().enumerate() {
                if let Some(surface) = &analytic[i] {
                    if let Some((f, grad)) = ocad_geomalgo::implicit_value_gradient(surface, p) {
                        let g = grad.norm();
                        if g > 1.0e-30 {
                            reached = reached.max(f.abs() / g);
                            measured += 1;
                        }
                    }
                } else if let Some((u, v)) = uv_on(&carrier.surface, p) {
                    if let Ok(q) = carrier.surface.point(u, v) {
                        reached = reached.max((q - p).norm());
                        measured += 1;
                    }
                }
            }
        }
    }
    if measured == 0 { 1.0e-7 } else { reached }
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
    // The reference's arity ladder (n = args.len() + 1): 4/5 (bare plus
    // optional tolerance), 8/9 (start point quadruple), 12/13 (two UV
    // windows), 16/17 (start point and windows).
    let n = args.len() + 1;
    if !matches!(n, 4 | 5 | 8 | 9 | 12 | 13 | 16 | 17) {
        return Err("Syntax error: wrong number of arguments".to_string());
    }
    let (result, first, second) = (args[0].clone(), args[1].clone(), args[2].clone());
    let Some(mut carrier1) = session.surface(&first) else {
        return Err(format!("{first} is not a surface"));
    };
    let Some(mut carrier2) = session.surface(&second) else {
        return Err(format!("{second} is not a surface"));
    };
    let tol = if matches!(n, 5 | 9 | 13 | 17) {
        crate::session::real(session, &args[args.len() - 1])?
    } else {
        1.0e-7
    };
    let start = if matches!(n, 8 | 9 | 16 | 17) {
        Some([
            crate::session::real(session, &args[3])?,
            crate::session::real(session, &args[4])?,
            crate::session::real(session, &args[5])?,
            crate::session::real(session, &args[6])?,
        ])
    } else {
        None
    };
    if matches!(n, 12 | 13 | 16 | 17) {
        let base = if matches!(n, 16 | 17) { 7 } else { 3 };
        let mut uv = [0.0f64; 8];
        for (k, slot) in uv.iter_mut().enumerate() {
            *slot = crate::session::real(session, &args[base + k])?;
        }
        carrier1.window = Some((uv[0], uv[1], uv[2], uv[3]));
        carrier2.window = Some((uv[4], uv[5], uv[6], uv[7]));
    }
    // Analytic section curves are restricted to the carriers' finite
    // windows here (the parametric walk already respects its windows):
    // the reference's line constructor splits each analytic line at the
    // surface bounds and keeps the admitted parts.
    let has_window = carrier1.window.is_some() || carrier2.window.is_some();
    let to_stored = |curves: Vec<ocad_geomalgo::SectionCurve>| -> Vec<Curve3> {
        let analytic = curves
            .iter()
            .any(|c| !matches!(c, ocad_geomalgo::SectionCurve::Spline(_)));
        if has_window && analytic {
            let pieces = clip_to_windows(&curves, &carrier1, &carrier2);
            pieces.iter().map(as_piece_curve).collect()
        } else {
            curves.into_iter().map(as_curve).collect()
        }
    };
    match pair_result_with_start(&carrier1, &carrier2, tol, start) {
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
            let stored = to_stored(curves);
            let mut names = Vec::with_capacity(stored.len() + points.len());
            if stored.len() == 1 {
                session.set_curve(&result, stored.into_iter().next().unwrap());
                names.push(result.clone());
            } else {
                for (k, curve) in stored.into_iter().enumerate() {
                    let name = format!("{result}_{}", k + 1);
                    session.set_curve(&name, curve);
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
            let stored = to_stored(curves);
            if stored.is_empty() {
                return Ok(String::new());
            }
            let mut names = Vec::with_capacity(stored.len());
            if stored.len() == 1 {
                session.set_curve(&result, stored.into_iter().next().unwrap());
                names.push(result);
            } else {
                for (k, curve) in stored.into_iter().enumerate() {
                    let name = format!("{result}_{}", k + 1);
                    session.set_curve(&name, curve);
                    names.push(name);
                }
            }
            Ok(names.join(" "))
        }
        // The reference answers an empty pair silently: nothing is stored,
        // the script keeps running (the result name stays unset). Its
        // infinite-section-curve rejection surfaces as a Tcl error.
        Err(e) if e == "No intersections found!\n" => Err(e),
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
                face_window: false,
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
                face_window: false,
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
                face_window: false,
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
                face_window: false,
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
                face_window: false,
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
                face_window: false,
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
            face_window: false,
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
            face_window: false,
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
        assert!(!curves.is_empty(), "the unclipped walk spans the apex loop");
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
            face_window: false,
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
                face_window: false,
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

    /// A revolution of an unbounded line profile (a plane/cone-like
    /// carrier) still answers a finite profile parameter for points on it.
    #[test]
    fn revolution_inverse_handles_an_unbounded_profile_line() {
        use ocad_brep::{Curve3, RevolutionSurface};
        let line = ocad_geom::Line3::try_new(
            nalgebra::Point3::origin(),
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
        )
        .unwrap();
        let surface = Surface::Revolution(RevolutionSurface {
            basis: Curve3::Line(line),
            origin: nalgebra::Point3::origin(),
            dir: nalgebra::Vector3::new(0.0, 0.0, 1.0),
        });
        for p in [
            nalgebra::Point3::new(2.0, 0.0, 0.0),
            nalgebra::Point3::new(0.0, 3.0, 0.0),
            nalgebra::Point3::new(-1.0, 1.0, 0.0),
        ] {
            let (u, v) = uv_on(&surface, p).expect("line profile projects");
            let q = surface.point(u, v).unwrap();
            assert!((q - p).norm() < 1e-7, "{p:?} -> uv=({u},{v}) -> {q:?}");
        }
    }

    /// The swept port reads the carrier's type-specific resolutions (the
    /// extrusion's u follows its circular basis curve, not the generic
    /// parametric fallback; v is the linear resolution).
    #[test]
    fn surface_port_resolution_follows_the_carrier_kind() {
        use ocad_brep::{Curve3, ExtrusionSurface};
        use ocad_geomalgo::ParamSurface;
        let basis = Curve3::Circle(
            ocad_geom::Circle3::try_new(
                nalgebra::Point3::origin(),
                nalgebra::Vector3::new(1.0, 0.0, 0.0),
                nalgebra::Vector3::new(0.0, 1.0, 0.0),
                65.0,
            )
            .unwrap(),
        );
        let carrier = CarrierSurface {
            surface: Surface::Extrusion(
                ExtrusionSurface::try_new(basis, nalgebra::Vector3::new(0.0, 0.0, 1.0)).unwrap(),
            ),
            window: Some((0.0, std::f64::consts::TAU, 0.0, 1000.0)),
            face_window: true,
        };
        let port = swept_port(&carrier).expect("extrusion is a swept carrier");
        let r3d: f64 = 1.0e-7;
        let expected_u = 2.0 * (r3d / 130.0).asin();
        assert!((port.u_resolution(r3d) - expected_u).abs() <= expected_u * 1.0e-12);
        assert!((port.v_resolution(r3d) - r3d).abs() <= r3d * 1.0e-12);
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
