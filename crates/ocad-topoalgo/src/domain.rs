//! Face-domain geometry in surface (u, v) coordinates (E-09 slice).
//!
//! Everything a classifier needs about "is this point inside this face's
//! trimmed domain", computed exactly for the analytic surfaces of the
//! spike: planes with line/circle boundary edges, and cylinder walls whose
//! edges are rulings (iso-u) or latitude arcs (iso-v). Anything else is a
//! typed [`DomainError::Unsupported`], never a silent guess.
//!
//! Ray parity uses a per-surface ray direction transversal to the edge
//! families: the +u ray on planes, the +v ray on cylinder walls (on a
//! periodic u axis a horizontal ray would wrap forever). The half-open
//! endpoint rule counts vertex-passing rays exactly once; true proximity
//! of the query point to any edge image is answered as
//! [`DomainSide::OnBoundary`] before parity is consulted.

use std::collections::BTreeMap;

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::{Line3, Plane};
use ocad_kernel::fast_path::{self, PathId};
use ocad_math::Tolerances;
use ocad_topo::{EdgeUse, FaceId};

/// A uv position pair.
type UvPair = ((f64, f64), (f64, f64));

/// Domain machinery limitations, all typed.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum DomainError {
    /// The surface or edge kind is outside the spike's supported set.
    #[error("face domain machinery does not support this surface/edge kind")]
    Unsupported,
    /// A referenced entity has no bound geometry.
    #[error("entity has no bound geometry")]
    Missing,
}

/// Where a (u, v) point sits relative to one face's trimmed domain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DomainSide {
    /// Strictly inside the trimmed area.
    Inside,
    /// Strictly outside every loop (even-odd).
    Outside,
    /// Within tolerance of some loop's edge image.
    OnBoundary,
}

/// Offsets one analytic carrier along its natural parametrization normal.
/// The mapping itself lives in the geometry crate, which owns the frame
/// handedness rules; this wrapper only lifts the analytic result into the
/// B-rep surface enum.
fn offset_analytic(surface: &Surface, distance: f64) -> Option<Surface> {
    let analytic = surface.analytic()?;
    let mapped = ocad_geom::offset_analytic(&analytic, distance)
        .ok()?
        .into_surface()?;
    Some(match mapped {
        ocad_geom::AnalyticSurface::Plane(surface) => Surface::Plane(surface),
        ocad_geom::AnalyticSurface::Cylinder(surface) => Surface::Cylinder(surface),
        ocad_geom::AnalyticSurface::Cone(surface) => Surface::Cone(surface),
        ocad_geom::AnalyticSurface::Sphere(surface) => Surface::Sphere(surface),
        ocad_geom::AnalyticSurface::Torus(surface) => Surface::Torus(surface),
    })
}

/// Reduces one `OFFSET_SURFACE` over analytic or reducible bases to the
/// equivalent analytic carrier; the offset keeps the basis parameters.
pub(crate) fn canonical_offset(surface: &Surface) -> Option<Surface> {
    let Surface::Offset(offset) = surface else {
        return None;
    };
    fast_path::attempt(PathId::OffsetAsAnalytic, || {
        let base = match &offset.basis {
            Surface::Offset(_) => canonical_offset(&offset.basis)?,
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Cone(_) => offset.basis.clone(),
            Surface::Spline(_) | Surface::Extrusion(_) => canonical_surface(&offset.basis)?,
            _ => return None,
        };
        offset_analytic(&base, offset.distance)
    })
}

/// The plane of an analytic plane or affine planar spline patch.
pub(crate) fn plane_view(surface: &Surface) -> Option<Plane> {
    match surface {
        Surface::Plane(plane) => Some(plane.clone()),
        Surface::Spline(spline) => {
            fast_path::attempt(PathId::SplineAsPlane, || spline_plane_view(spline))
        }
        Surface::Extrusion(extrusion) => {
            fast_path::attempt(PathId::SplineAsPlane, || extrusion.as_plane())
        }
        Surface::Offset(_) => fast_path::attempt(PathId::SplineAsPlane, || {
            canonical_offset(surface).and_then(|canonical| match canonical {
                Surface::Plane(plane) => Some(plane),
                _ => None,
            })
        }),
        _ => None,
    }
}

/// The plane of an affine planar spline patch, checked at its corners and
/// middle.
fn spline_plane_view(spline: &ocad_geom::BSplineSurface) -> Option<Plane> {
    spline.planar_view().filter(|plane| {
        let ((u0, u1), (v0, v1)) = spline.domain();
        let scale = spline
            .point(u0, v0)
            .map(|p| p.coords.norm())
            .unwrap_or(1.0)
            .max(spline.point(u1, v1).map(|p| p.coords.norm()).unwrap_or(1.0))
            .max(1.0);
        let tol = 1.0e-9 * scale;
        [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0), (0.5, 0.5)]
            .into_iter()
            .all(|(fu, fv)| {
                let u = u0 + (u1 - u0) * fu;
                let v = v0 + (v1 - v0) * fv;
                match spline.point(u, v) {
                    Ok(a) => (a - plane.point(u, v)).norm() <= tol,
                    Err(_) => false,
                }
            })
    })
}

/// The geometric plane of any planar carrier: the parameter-preserving
/// view when there is one, else the plane of an oblique bilinear patch or
/// of a straight-basis extrusion. The normal agrees with the carrier's
/// own cross product of partials; the parameters are not preserved.
pub fn geometric_plane(surface: &Surface) -> Option<Plane> {
    plane_view(surface).or_else(|| match surface {
        Surface::Spline(spline) => {
            fast_path::attempt(PathId::ObliquePlane, || spline.plane_carrier())
        }
        Surface::Extrusion(extrusion) => {
            fast_path::attempt(PathId::ObliquePlane, || extrusion.as_plane_geometric())
        }
        _ => None,
    })
}

/// The line of a straight edge or degree-one spline edge.
pub(crate) fn line_view(curve: &Curve3) -> Option<Line3> {
    match curve {
        Curve3::Line(line) => Some(line.clone()),
        Curve3::Spline(spline) => fast_path::attempt(PathId::SplineAsLine, || spline.line_view()),
        _ => None,
    }
}

/// The closed-form spline patch inverse retained as a fast path: bilinear
/// patches and affine planar views clamp to the patch domain.
fn spline_uv_closed_form(spline: &ocad_geom::BSplineSurface, p: Point3<f64>) -> Option<(f64, f64)> {
    let ((u0, u1), (v0, v1)) = spline.domain();
    let clamp = |u: f64, v: f64| -> (f64, f64) {
        if u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite() {
            (u.clamp(u0, u1), v.clamp(v0, v1))
        } else {
            (u, v)
        }
    };
    if let Some(uv) = spline.bilinear_uv(p) {
        return Some(clamp(uv.0, uv.1));
    }
    if let Some(pl) = spline.planar_view() {
        let d = p - pl.origin();
        return Some(clamp(d.dot(&pl.u_dir()), d.dot(&pl.v_dir())));
    }
    None
}

/// The planar surface reduced from a planar spline patch (analytic
/// surfaces stay borrowed by the caller).
pub(crate) fn canonical_surface(surface: &Surface) -> Option<Surface> {
    match surface {
        Surface::Spline(_) => fast_path::attempt(PathId::CanonicalSurface, || {
            plane_view(surface).map(Surface::Plane)
        }),
        Surface::Extrusion(s) => fast_path::attempt(PathId::CanonicalSurface, || {
            plane_view(surface)
                .map(Surface::Plane)
                .or_else(|| s.as_cylinder().map(Surface::Cylinder))
        }),
        Surface::Offset(_) => {
            fast_path::attempt(PathId::CanonicalSurface, || canonical_offset(surface))
        }
        _ => None,
    }
}

/// The straight curve reduced from a degree-one spline edge.
pub(crate) fn canonical_curve(curve: &Curve3) -> Option<Curve3> {
    match curve {
        Curve3::Spline(_) => fast_path::attempt(PathId::CanonicalCurve, || {
            line_view(curve).map(Curve3::Line)
        }),
        _ => None,
    }
}

/// A finite search window for an unbounded non-periodic extrusion basis:
/// the parabola parameter is a length scaled by its focal distance, the
/// hyperbola angle grows only logarithmically with the coordinate radius.
fn extrusion_u_window(basis: &Curve3, p: Point3<f64>) -> Option<(f64, f64)> {
    match basis {
        Curve3::Parabola(parabola) => {
            let r = (p - parabola.vertex()).norm();
            let span = (4.0 * parabola.focal() * r.max(1.0)).sqrt().max(2.0) + 2.0;
            Some((-span, span))
        }
        Curve3::Hyperbola(hyperbola) => {
            let r = (p - hyperbola.center()).norm();
            let scale = hyperbola
                .major_radius()
                .min(hyperbola.minor_radius())
                .max(1.0e-12);
            let span = (2.0 * r / scale).max(1.0).ln() + 2.0;
            Some((-span, span))
        }
        Curve3::Offset(offset) => extrusion_u_window(&offset.basis, p),
        _ => None,
    }
}

/// Maps a world point to face (u, v) parameters for the supported surfaces.
pub fn surface_to_uv(surface: &Surface, p: Point3<f64>) -> Result<(f64, f64), DomainError> {
    surface_to_uv_seeded(surface, p, None)
}

/// [`surface_to_uv`] with an optional previous parameter as the starting
/// guess for the carried surfaces' local inversion; the guess is accepted
/// only when the projected point lands on the carrier, otherwise the
/// global scan still runs.
pub fn surface_to_uv_seeded(
    surface: &Surface,
    p: Point3<f64>,
    seed: Option<(f64, f64)>,
) -> Result<(f64, f64), DomainError> {
    match surface {
        Surface::Plane(s) => {
            let d = p - s.origin();
            Ok((d.dot(&s.u_dir()), d.dot(&s.v_dir())))
        }
        Surface::Cylinder(s) => {
            let d = p - s.origin();
            let v = d.dot(&s.axis());
            let radial = d - v * s.axis();
            let u = ocad_math::deterministic::atan2(radial.dot(&s.y_dir()), radial.dot(&s.x_dir()));
            Ok((u.rem_euclid(std::f64::consts::TAU), v))
        }
        Surface::Cone(s) => {
            // Cone-of-revolution: v the axial distance from the apex, u the
            // angle over the frame the apex parametrization carries.
            let d = p - s.apex();
            let v = d.dot(&s.axis());
            let radial = d - v * s.axis();
            let u = ocad_math::deterministic::atan2(radial.dot(&s.y_dir()), radial.dot(&s.x_dir()));
            Ok((u.rem_euclid(std::f64::consts::TAU), v))
        }
        Surface::Sphere(s) => {
            // Longitude over the frame, latitude from the equator toward
            // the pole direction.
            let d = p - s.center();
            let longitude = ocad_math::deterministic::atan2(d.dot(&s.y_dir()), d.dot(&s.x_dir()));
            let latitude = ocad_math::deterministic::atan2(
                d.dot(&s.z_dir()),
                d.dot(&s.x_dir()).hypot(d.dot(&s.y_dir())),
            );
            Ok((longitude.rem_euclid(std::f64::consts::TAU), latitude))
        }
        Surface::Torus(s) => {
            let major = s.major_radius();
            let minor = s.minor_radius();
            let rel = p - s.center();
            let x = rel.dot(&s.x_dir());
            let y = rel.dot(&s.y_dir());
            let z = rel.dot(&s.z_dir());
            let mut u = ocad_math::deterministic::atan2(y, x);
            if major < minor {
                let (cosu, sinu) = (
                    ocad_math::deterministic::cos(u),
                    ocad_math::deterministic::sin(u),
                );
                let xm = x - major * cosu;
                let ym = y - major * sinu;
                let xp = x + major * cosu;
                let yp = y + major * sinu;
                let d1 = (xm * xm + ym * ym + z * z - minor * minor).abs();
                let d2 = (xp * xp + yp * yp + z * z - minor * minor).abs();
                if d2 < d1 {
                    u += std::f64::consts::PI;
                }
            }
            u = u.rem_euclid(std::f64::consts::TAU);
            let radial =
                x * ocad_math::deterministic::cos(u) + y * ocad_math::deterministic::sin(u) - major;
            let v = if z.hypot(radial) <= f64::MIN_POSITIVE {
                0.0
            } else {
                ocad_math::deterministic::atan2(z, radial).rem_euclid(std::f64::consts::TAU)
            };
            Ok((u, v))
        }
        Surface::Extrusion(s) => {
            if let Some(plane) = s.as_plane() {
                let d = p - plane.origin();
                return Ok((d.dot(&plane.u_dir()), d.dot(&plane.v_dir())));
            }
            if let Curve3::Line(line) = &s.basis {
                let tangent = line.derivative();
                let dlen = tangent.norm();
                if dlen <= 1.0e-12 {
                    return Err(DomainError::Unsupported);
                }
                let d = tangent / dlen;
                let e = s.dir;
                let de = d.dot(&e);
                let denom = 1.0 - de * de;
                if denom <= 1.0e-12 {
                    return Err(DomainError::Unsupported);
                }
                let w = p - line.point(0.0);
                let b1 = d.dot(&w);
                let b2 = e.dot(&w);
                let u = (b1 - de * b2) / denom;
                let v = (b2 - de * b1) / denom;
                return Ok((u / dlen, v));
            }
            // u: the perpendicular projection of p onto the basis curve
            // (coarse scan bracket + damped Newton on the squared distance,
            // refinement fallback); v: the along-direction residual at the
            // foot.
            let perp = |x: nalgebra::Vector3<f64>| x - s.dir * x.dot(&s.dir);
            let residual = |u: f64| -> Result<f64, DomainError> {
                let b = s.basis.point(u).map_err(|_| DomainError::Missing)?;
                Ok(perp(p - b).norm_squared())
            };
            let domain = s.u_domain();
            let (lo, hi) = if domain.0.is_finite() && domain.1.is_finite() && domain.1 > domain.0 {
                domain
            } else {
                extrusion_u_window(&s.basis, p).ok_or(DomainError::Unsupported)?
            };
            let refine = |mut u: f64| -> Result<(f64, bool), DomainError> {
                let mut converged = false;
                for _ in 0..24 {
                    let (b, d, a) = match &s.basis {
                        Curve3::Spline(c) => {
                            c.point_derivatives(u).map_err(|_| DomainError::Missing)?
                        }
                        basis => (
                            basis.point(u).map_err(|_| DomainError::Missing)?,
                            basis.derivative(u).map_err(|_| DomainError::Missing)?,
                            basis
                                .second_derivative(u)
                                .map_err(|_| DomainError::Missing)?,
                        ),
                    };
                    let r = perp(p - b);
                    let t = perp(d);
                    let acc = perp(a);
                    let f = r.norm_squared();
                    let fp = -2.0 * r.dot(&t);
                    let fpp = 2.0 * (t.norm_squared() - r.dot(&acc));
                    if fpp <= 1.0e-28 {
                        break;
                    }
                    let step = fp / fpp;
                    if step.abs() <= 1.0e-14 * (1.0 + u.abs()) {
                        u = (u - step).clamp(lo, hi);
                        converged = true;
                        break;
                    }
                    let mut alpha = 1.0;
                    let mut accepted = false;
                    for _ in 0..4 {
                        let cand = (u - alpha * step).clamp(lo, hi);
                        if residual(cand)? <= f {
                            let delta = (cand - u).abs();
                            u = cand;
                            accepted = true;
                            if delta <= 1.0e-14 * (1.0 + u.abs()) {
                                converged = true;
                            }
                            break;
                        }
                        alpha *= 0.5;
                    }
                    if !accepted {
                        break;
                    }
                    if converged {
                        break;
                    }
                }
                Ok((u, converged))
            };
            if let Some((su, _)) = seed {
                let su = su.clamp(lo, hi);
                let (u, converged) = refine(su)?;
                let fp = residual(u)?;
                let gate = 1.0e-10 * (1.0 + p.coords.norm());
                if converged && fp <= gate * gate {
                    let b = s.basis.point(u).map_err(|_| DomainError::Missing)?;
                    return Ok((u, (p - b).dot(&s.dir)));
                }
            }
            const SCAN: usize = 32;
            let mut best_u = lo;
            let mut best_f = f64::INFINITY;
            for k in 0..=SCAN {
                let u = lo + (hi - lo) * k as f64 / SCAN as f64;
                let f = residual(u)?;
                if f < best_f {
                    best_f = f;
                    best_u = u;
                }
            }
            let (mut u, mut converged) = refine(best_u)?;
            // The foot can lie on either side of a closed basis's seam.
            if (best_u == lo || best_u == hi) && closed_carrier_period(&s.basis).is_some() {
                let (other, settled) = refine(if best_u == lo { hi } else { lo })?;
                if residual(other)? < residual(u)? {
                    (u, converged) = (other, settled);
                }
            }
            if !converged {
                let other = minimize_in_domain(&(lo, hi), &residual)?;
                if residual(other)? < residual(u)? {
                    u = other;
                }
            }
            let b = s.basis.point(u).map_err(|_| DomainError::Missing)?;
            let v = (p - b).dot(&s.dir);
            Ok((u, v))
        }
        Surface::Offset(_) => {
            if let Some(canonical) = canonical_offset(surface) {
                return surface_to_uv_seeded(&canonical, p, seed);
            }
            if let Some(uv) = fast_path::attempt_result(PathId::OffsetExtrusionUv, || {
                offset_extrusion_profile_uv(surface, p)
            })? {
                return Ok(uv);
            }
            // Any remaining offset carrier keeps its basis parameterization;
            // seed from the basis inverse and refine on the offset carrier
            // over a finite window when the natural domain is unbounded.
            let Surface::Offset(offset) = surface else {
                return Err(DomainError::Unsupported);
            };
            let mut base = &offset.basis;
            while let Surface::Offset(inner) = base {
                base = &inner.basis;
            }
            let basis_seed = seed.or_else(|| surface_to_uv_seeded(base, p, None).ok());
            let (u0, u1, v0, v1) = surface.uv_bounds();
            let bounds = if [u0, u1, v0, v1].iter().all(|x| x.is_finite()) && u1 > u0 && v1 > v0 {
                (u0, u1, v0, v1)
            } else {
                let (su, sv) = basis_seed.ok_or(DomainError::Unsupported)?;
                let span = 1.0 + su.abs().max(sv.abs());
                (su - span, su + span, sv - span, sv + span)
            };
            // A walk already past the natural domain goes on from there.
            if let Some((u, v)) = seed
                && !((bounds.0..=bounds.1).contains(&u) && (bounds.2..=bounds.3).contains(&v))
                && let Some(uv) = extended_surface_uv(surface, p, bounds, seed)
            {
                return Ok(uv);
            }
            project_surface_uv(surface, p, bounds, basis_seed)
                .or_else(|error| extended_surface_uv(surface, p, bounds, None).ok_or(error))
        }
        Surface::Revolution(s) => {
            // The meridian foot: the basis point carrying the point's
            // (ring radius, axial height) pair; then u from the rotation
            // angle between the two radial directions about the axis.
            let d = p - s.origin;
            let axial = d.dot(&s.dir);
            let radial = d - s.dir * axial;
            let rho = radial.norm();
            let v = if let Curve3::Line(line) = &s.basis {
                // A straight basis line admits a closed-form foot: axial
                // height fixes v unless the line lies normal to the axis,
                // where the radius fixes it through a quadratic.
                let p0 = line.point(0.0) - s.origin;
                let tangent = line.derivative();
                let z0 = p0.dot(&s.dir);
                let tz = tangent.dot(&s.dir);
                if tz.abs() > 1.0e-12 {
                    (axial - z0) / tz
                } else {
                    let w0 = p0 - s.dir * z0;
                    let tw = tangent - s.dir * tz;
                    let a = tw.norm_squared();
                    let b = 2.0 * w0.dot(&tw);
                    let c = w0.norm_squared() - rho * rho;
                    let disc = (b * b - 4.0 * a * c).max(0.0);
                    let r0 = (-b - disc.sqrt()) / (2.0 * a);
                    let r1 = (-b + disc.sqrt()) / (2.0 * a);
                    let rel = p - line.point(0.0);
                    let nearest = rel.dot(&tangent) / tangent.norm_squared();
                    if (r0 - nearest).abs() <= (r1 - nearest).abs() {
                        r0
                    } else {
                        r1
                    }
                }
            } else {
                let residual = |v: f64| -> Result<f64, DomainError> {
                    let b = s.basis.point(v).map_err(|_| DomainError::Missing)? - s.origin;
                    let z = b.dot(&s.dir);
                    let r = (b - s.dir * z).norm();
                    Ok((r - rho) * (r - rho) + (z - axial) * (z - axial))
                };
                if matches!(&s.basis, Curve3::Circle(_) | Curve3::Ellipse(_)) {
                    minimize_periodic_in_domain(&s.v_domain(), &residual)?
                } else {
                    match meridian_foot(s, (rho, axial))? {
                        Some(v) => v,
                        None => minimize_in_domain(&s.v_domain(), &residual)?,
                    }
                }
            };
            let b = s.basis.point(v).map_err(|_| DomainError::Missing)? - s.origin;
            let bz = b.dot(&s.dir);
            let radial_b = b - s.dir * bz;
            let u = if rho <= 1.0e-10 * (1.0 + p.coords.norm())
                || radial_b.norm() <= 1.0e-10 * (1.0 + b.norm())
            {
                0.0
            } else {
                let scale = (radial_b.norm() * rho).max(1.0e-30);
                let cos = (radial_b.dot(&radial) / scale).clamp(-1.0, 1.0);
                let sin = (s.dir.dot(&radial_b.cross(&radial)) / scale).clamp(-1.0, 1.0);
                ocad_math::deterministic::atan2(sin, cos).rem_euclid(std::f64::consts::TAU)
            };
            Ok((u, v))
        }
        Surface::Spline(s) => {
            let ((u0, u1), (v0, v1)) = s.domain();
            if let Some(uv) = fast_path::attempt(PathId::SplineUv, || spline_uv_closed_form(s, p)) {
                return Ok(uv);
            }
            if !(u0.is_finite()
                && u1.is_finite()
                && v0.is_finite()
                && v1.is_finite()
                && u1 > u0
                && v1 > v0)
            {
                return Err(DomainError::Unsupported);
            }
            let u_period = s.u_period();
            let v_period = s.v_period();
            let fold = |x: f64, lo: f64, hi: f64, period: Option<f64>| match period {
                Some(p) if p > 0.0 => {
                    let w = lo + (x - lo).rem_euclid(p);
                    if w >= hi { lo } else { w }
                }
                _ => x.clamp(lo, hi),
            };
            let refine = |mut u: f64, mut v: f64| -> (f64, f64, f64) {
                for _ in 0..32 {
                    let Ok((q, du, dv)) = s.point_and_derivatives(u, v) else {
                        break;
                    };
                    let r = p - q;
                    if r.norm() <= 1.0e-12 * (1.0 + p.coords.norm()) {
                        break;
                    }
                    let g00 = du.dot(&du);
                    let g01 = du.dot(&dv);
                    let g11 = dv.dot(&dv);
                    let rhs0 = du.dot(&r);
                    let rhs1 = dv.dot(&r);
                    let det = g00 * g11 - g01 * g01;
                    if det.abs() <= 1.0e-30 {
                        break;
                    }
                    let step_u = (g11 * rhs0 - g01 * rhs1) / det;
                    let step_v = (g00 * rhs1 - g01 * rhs0) / det;
                    u = fold(u + step_u, u0, u1, u_period);
                    v = fold(v + step_v, v0, v1, v_period);
                    if step_u.abs() + step_v.abs() <= 1.0e-14 {
                        break;
                    }
                }
                let dist = s.point(u, v).map_or(f64::INFINITY, |q| (p - q).norm());
                (u, v, dist)
            };
            if let Some((su, sv)) = seed {
                let (u, v, dist) = refine(fold(su, u0, u1, u_period), fold(sv, v0, v1, v_period));
                if dist <= 1.0e-10 * (1.0 + p.coords.norm()) {
                    return Ok((u, v));
                }
            }
            let sample_grid = |grid: usize| -> Vec<(f64, f64, f64)> {
                let mut samples = Vec::with_capacity((grid + 1) * (grid + 1));
                for i in 0..=grid {
                    let u = u0 + (u1 - u0) * (i as f64) / (grid as f64);
                    for j in 0..=grid {
                        let v = v0 + (v1 - v0) * (j as f64) / (grid as f64);
                        let Ok(q) = s.point(u, v) else {
                            continue;
                        };
                        samples.push((u, v, (q - p).norm_squared()));
                    }
                }
                samples.sort_by(|a, b| a.2.total_cmp(&b.2));
                samples
            };
            let samples = s.samples_near(&p).unwrap_or_else(|| sample_grid(8));
            if samples.is_empty() {
                return Err(DomainError::Unsupported);
            }
            let scale = (1.0 + p.coords.norm()).max(1.0);
            let (mut u, mut v, mut dist) = refine(samples[0].0, samples[0].1);
            if dist > 1.0e-9 * scale {
                // The bounded projector searches the surface for extrema; a
                // single Newton start can land in a neighboring basin on
                // highly curved splines, so refine from the best spread of
                // scan minima and keep the closest foot.
                let mut seeds: Vec<(f64, f64)> = Vec::new();
                for &(su, sv, d) in &samples {
                    if seeds.len() >= 8 && d > samples[0].2 * 1.0e4 {
                        break;
                    }
                    let far_enough = seeds.iter().all(|&(pu, pv)| {
                        (su - pu).abs() > 1.0e-3 * (u1 - u0) || (sv - pv).abs() > 1.0e-3 * (v1 - v0)
                    });
                    if far_enough {
                        seeds.push((su, sv));
                    }
                    if seeds.len() >= 12 {
                        break;
                    }
                }
                for (su, sv) in seeds.into_iter().skip(1) {
                    let (fu, fv, fd) = refine(su, sv);
                    if fd < dist {
                        u = fu;
                        v = fv;
                        dist = fd;
                    }
                }
            }
            let ill_conditioned = s
                .point_and_derivatives(u, v)
                .ok()
                .is_some_and(|(_, du, dv)| {
                    let cross = du.cross(&dv).norm();
                    let scale = du.norm() * dv.norm();
                    scale > 0.0 && cross <= 1.0e-3 * scale
                });
            let scale = 1.0 + p.coords.norm();
            if u_period.is_none()
                && v_period.is_none()
                && dist > 1.0e-6 * scale
                && (ill_conditioned || dist > 1.0e-3 * scale)
            {
                let golden = 0.5 * (5.0_f64.sqrt() - 1.0);
                let minimize = |lo: f64, hi: f64, sample: &dyn Fn(f64) -> f64| -> f64 {
                    let mut a = lo;
                    let mut b = hi;
                    let mut c = b - golden * (b - a);
                    let mut d = a + golden * (b - a);
                    let mut fc = sample(c);
                    let mut fd = sample(d);
                    for _ in 0..32 {
                        if fc < fd {
                            b = d;
                            d = c;
                            fd = fc;
                            c = b - golden * (b - a);
                            fc = sample(c);
                        } else {
                            a = c;
                            c = d;
                            fc = fd;
                            d = a + golden * (b - a);
                            fd = sample(d);
                        }
                    }
                    0.5 * (a + b)
                };
                for _ in 0..8 {
                    let fixed_v = v;
                    u = minimize(u0, u1, &|candidate| {
                        s.point(candidate, fixed_v)
                            .map_or(f64::INFINITY, |q| (q - p).norm_squared())
                    });
                    let fixed_u = u;
                    v = minimize(v0, v1, &|candidate| {
                        s.point(fixed_u, candidate)
                            .map_or(f64::INFINITY, |q| (q - p).norm_squared())
                    });
                    let next_dist = s.point(u, v).map_or(f64::INFINITY, |q| (q - p).norm());
                    if next_dist <= 1.0e-12 * (1.0 + p.coords.norm()) {
                        break;
                    }
                }
            }
            Ok((u, v))
        }
    }
}

/// The meridian parameter of a surface of revolution nearest a place given by
/// its radius and height: Newton's method from the best of a scan along the
/// knots, from both sides of the seam where the meridian is closed. `None`
/// on an unbounded meridian, and where no start settles.
fn meridian_foot(
    s: &ocad_brep::RevolutionSurface,
    place: (f64, f64),
) -> Result<Option<f64>, DomainError> {
    let (lo, hi) = s.v_domain();
    if !(lo.is_finite() && hi.is_finite() && hi > lo) {
        return Ok(None);
    }
    let missing = |_| DomainError::Missing;
    let away = |v: f64| -> Result<f64, DomainError> {
        let b = s.basis.point(v).map_err(missing)? - s.origin;
        let z = b.dot(&s.dir);
        let rho = (b - s.dir * z).norm();
        Ok((rho - place.0).powi(2) + (z - place.1).powi(2))
    };
    // Newton's step on half the slope of the squared distance.
    let step = |v: f64| -> Result<Option<f64>, DomainError> {
        let b = s.basis.point(v).map_err(missing)? - s.origin;
        let (d, a) = (
            s.basis.derivative(v).map_err(missing)?,
            s.basis.second_derivative(v).map_err(missing)?,
        );
        let z = b.dot(&s.dir);
        let radial = b - s.dir * z;
        let rho = radial.norm();
        if rho <= 1.0e-12 {
            return Ok(None);
        }
        // The meridian lies in one plane through the axis.
        let out = radial / rho;
        let (dr, dz) = (d.dot(&out), d.dot(&s.dir));
        let (ar, az) = (a.dot(&out), a.dot(&s.dir));
        let (er, ez) = (rho - place.0, z - place.1);
        let bend = dr * dr + dz * dz + er * ar + ez * az;
        Ok((bend > 1.0e-28).then_some(-(er * dr + ez * dz) / bend))
    };
    let stops = crate::ruled::stops(Some(&s.basis), (lo, hi));
    let mut start = (lo, f64::INFINITY);
    for &v in &stops {
        let gap = away(v)?;
        if gap < start.1 {
            start = (v, gap);
        }
    }
    let mut starts = vec![start.0];
    if (start.0 == lo || start.0 == hi) && closed_carrier_period(&s.basis).is_some() {
        starts = vec![lo, hi];
    }
    let mut best: Option<(f64, f64)> = None;
    for mut v in starts {
        let mut gap = away(v)?;
        let mut settled = false;
        for _ in 0..40 {
            let Some(full) = step(v)? else { break };
            let mut share = full;
            let mut next = (v + share).clamp(lo, hi);
            // Held back while it leads away; the last steps only move by
            // rounding, which the distance no longer tells apart.
            while away(next)? > gap && share.abs() > 1.0e-9 * (hi - lo) {
                share *= 0.5;
                next = (v + share).clamp(lo, hi);
            }
            let moved = (next - v).abs();
            v = next;
            gap = away(v)?;
            if moved <= 1.0e-14 * (1.0 + v.abs()) {
                settled = true;
                break;
            }
        }
        if settled && best.is_none_or(|(_, known)| gap < known) {
            best = Some((v, gap));
        }
    }
    Ok(best.map(|(v, _)| v))
}

/// Minimizes a nonnegative residual over a finite parameter domain: a
/// fixed 64-sample scan brackets the best basin, then ternary refinement
/// narrows it (deterministic iteration counts; the residual of a swept
/// face's parameter fit may carry several local minima, so the scan
/// keeps the global best bracket).
fn minimize_in_domain(
    domain: &(f64, f64),
    residual: &dyn Fn(f64) -> Result<f64, DomainError>,
) -> Result<f64, DomainError> {
    let (lo, hi) = *domain;
    if !lo.is_finite() || !hi.is_finite() || hi <= lo {
        return Err(DomainError::Unsupported);
    }
    const SCAN: usize = 64;
    let mut best_k = 0usize;
    let mut best = residual(lo)?;
    for k in 1..=SCAN {
        let x = lo + (hi - lo) * k as f64 / SCAN as f64;
        let value = residual(x)?;
        if value < best {
            best = value;
            best_k = k;
        }
    }
    let pitch = (hi - lo) / SCAN as f64;
    let mut a = (lo + pitch * best_k as f64 - pitch).max(lo);
    let mut b = (lo + pitch * best_k as f64 + pitch).min(hi);
    // Ternary refinement inside the bracket.
    for _ in 0..60 {
        let m1 = a + (b - a) / 3.0;
        let m2 = b - (b - a) / 3.0;
        if residual(m1)? <= residual(m2)? {
            b = m2;
        } else {
            a = m1;
        }
    }
    Ok(0.5 * (a + b))
}

/// Periodic counterpart of [`minimize_in_domain`] for a closed basis curve
/// (circle or ellipse): the ternary bracket may cross the seam, so the
/// minimum near either end of the domain is found without clamping.
fn minimize_periodic_in_domain(
    domain: &(f64, f64),
    residual: &dyn Fn(f64) -> Result<f64, DomainError>,
) -> Result<f64, DomainError> {
    let (lo, hi) = *domain;
    if !lo.is_finite() || !hi.is_finite() || hi <= lo {
        return Err(DomainError::Unsupported);
    }
    let period = hi - lo;
    const SCAN: usize = 64;
    let pitch = period / SCAN as f64;
    let mut best_k = 0usize;
    let mut best = residual(lo)?;
    for k in 1..SCAN {
        let x = lo + pitch * k as f64;
        let value = residual(x)?;
        if value < best {
            best = value;
            best_k = k;
        }
    }
    let center = lo + pitch * best_k as f64;
    let mut a = center - pitch;
    let mut b = center + pitch;
    for _ in 0..60 {
        let m1 = a + (b - a) / 3.0;
        let m2 = b - (b - a) / 3.0;
        if residual(m1)? <= residual(m2)? {
            b = m2;
        } else {
            a = m1;
        }
    }
    let v = 0.5 * (a + b);
    Ok((v - lo).rem_euclid(period) + lo)
}

/// The surface's parametric spans (u span, v span), `INFINITY` on an
/// unbounded axis — the pair-scale quantity the boundary tolerances
/// scale with (the reference's min-range boundary snap).
pub fn surface_param_spans(surface: &Surface) -> (f64, f64) {
    match surface {
        Surface::Revolution(s) => {
            let (v0, v1) = s.v_domain();
            (std::f64::consts::TAU, v1 - v0)
        }
        Surface::Extrusion(s) => {
            let (u0, u1) = s.u_domain();
            (u1 - u0, f64::INFINITY)
        }
        Surface::Torus(_) => (std::f64::consts::TAU, std::f64::consts::TAU),
        Surface::Spline(s) => {
            let ((u0, u1), (v0, v1)) = s.domain();
            (u1 - u0, v1 - v0)
        }
        _ => (f64::INFINITY, f64::INFINITY),
    }
}

/// Closest parameter pair of `point` on `surface` inside a finite uv box,
/// refined by Gauss-Newton on the two first partials. A previous parameter
/// pair seeds the refinement; otherwise a coarse box scan finds the basin.
pub(crate) fn project_surface_uv(
    surface: &Surface,
    point: nalgebra::Point3<f64>,
    bounds: (f64, f64, f64, f64),
    seed: Option<(f64, f64)>,
) -> Result<(f64, f64), DomainError> {
    let (u0, u1, v0, v1) = bounds;
    let refine = |mut u: f64, mut v: f64| -> (f64, f64, f64) {
        for _ in 0..32 {
            let Ok((q, du, dv)) = surface.point_and_derivatives(u, v) else {
                break;
            };
            let r = point - q;
            let a = du.dot(&du);
            let b = du.dot(&dv);
            let c = dv.dot(&dv);
            let det = a * c - b * b;
            if det.abs() <= 1.0e-30 * (a * c).max(1.0) {
                break;
            }
            let rhs_u = du.dot(&r);
            let rhs_v = dv.dot(&r);
            let step_u = (c * rhs_u - b * rhs_v) / det;
            let step_v = (a * rhs_v - b * rhs_u) / det;
            if !step_u.is_finite() || !step_v.is_finite() {
                break;
            }
            let next_u = (u + step_u).clamp(u0, u1);
            let next_v = (v + step_v).clamp(v0, v1);
            let moved = (next_u - u).abs() + (next_v - v).abs();
            u = next_u;
            v = next_v;
            if moved <= 1.0e-13 * (1.0 + u.abs() + v.abs()) {
                break;
            }
        }
        let distance = surface
            .point(u, v)
            .map(|q| (point - q).norm())
            .unwrap_or(f64::INFINITY);
        (u, v, distance)
    };
    let tolerance = 1.0e-7 * (1.0 + point.coords.norm());
    if let Some((seed_u, seed_v)) = seed {
        let (u, v, distance) = refine(seed_u.clamp(u0, u1), seed_v.clamp(v0, v1));
        if distance <= tolerance {
            return Ok((u, v));
        }
    }
    const GRID: usize = 8;
    let mut best = (0.5 * (u0 + u1), 0.5 * (v0 + v1), f64::INFINITY);
    for i in 0..=GRID {
        let u = u0 + (u1 - u0) * (i as f64) / (GRID as f64);
        for j in 0..=GRID {
            let v = v0 + (v1 - v0) * (j as f64) / (GRID as f64);
            if let Ok(q) = surface.point(u, v) {
                let distance = (point - q).norm_squared();
                if distance < best.2 {
                    best = (u, v, distance);
                }
            }
        }
    }
    let (u, v, distance) = refine(best.0, best.1);
    if distance <= tolerance {
        Ok((u, v))
    } else {
        Err(DomainError::Unsupported)
    }
}

/// The parameters of a point on the continuation of a carrier past its
/// natural domain, where a mitred offset face reaches, followed from `seed`
/// or else from the window's nearest sample. `None` when no point within one
/// window's width of the window lands on `p`.
fn extended_surface_uv(
    surface: &Surface,
    p: Point3<f64>,
    (u0, u1, v0, v1): (f64, f64, f64, f64),
    seed: Option<(f64, f64)>,
) -> Option<(f64, f64)> {
    const GRID: usize = 8;
    let gap = |u: f64, v: f64| {
        let (q, du, dv) = surface.point_and_derivatives_extended(u, v).ok()?;
        Some((p - q, du, dv))
    };
    let grid = (0..=GRID).flat_map(|i| {
        (0..=GRID).map(move |j| {
            (
                u0 + (u1 - u0) * i as f64 / GRID as f64,
                v0 + (v1 - v0) * j as f64 / GRID as f64,
            )
        })
    });
    let starts: Vec<(f64, f64)> = seed.map_or_else(|| grid.collect(), |at| vec![at]);
    let ((mut u, mut v), mut distance) = starts
        .into_iter()
        .filter_map(|(u, v)| Some(((u, v), gap(u, v)?.0.norm())))
        .min_by(|a, b| a.1.total_cmp(&b.1))?;
    for _ in 0..32 {
        let (off, du, dv) = gap(u, v)?;
        let (a, b, c) = (du.dot(&du), du.dot(&dv), dv.dot(&dv));
        let det = a * c - b * b;
        if det <= 1.0e-30 {
            break;
        }
        let (along_u, along_v) = (off.dot(&du), off.dot(&dv));
        let step = (
            (c * along_u - b * along_v) / det,
            (a * along_v - b * along_u) / det,
        );
        let nearer = (0..8).find_map(|halvings| {
            let part = 0.5_f64.powi(halvings);
            let (nu, nv) = (u + part * step.0, v + part * step.1);
            let near = gap(nu, nv)?.0.norm();
            (near < distance).then_some((nu, nv, near))
        });
        let Some((nu, nv, near)) = nearer else {
            break;
        };
        (u, v, distance) = (nu, nv, near);
    }
    let (wide, tall) = (u1 - u0, v1 - v0);
    let within = (u0 - wide..=u1 + wide).contains(&u) && (v0 - tall..=v1 + tall).contains(&v);
    (within && distance <= 1.0e-7 * (1.0 + p.coords.norm())).then_some((u, v))
}

/// Offset over an extrusion reduces exactly to a 1D profile projection:
/// the offset displacement is the surface normal, perpendicular to the
/// ruling direction, so the query point's perpendicular component matches
/// the offset profile curve and the ruling parameter rides along unchanged.
fn offset_extrusion_profile_uv(
    surface: &Surface,
    p: Point3<f64>,
) -> Result<Option<(f64, f64)>, DomainError> {
    let Surface::Offset(offset) = surface else {
        return Ok(None);
    };
    let Surface::Extrusion(swept) = &offset.basis else {
        return Ok(None);
    };
    let dir = swept.dir;
    if dir.norm() <= 1.0e-12 {
        return Ok(None);
    }
    let perp = |vector: nalgebra::Vector3<f64>| vector - dir * vector.dot(&dir);
    let (u0, u1) = swept.u_domain();
    if !(u0.is_finite() && u1.is_finite() && u1 > u0) {
        return Ok(None);
    }
    let offset_profile = |u: f64| -> Option<nalgebra::Vector3<f64>> {
        let basis_point = swept.basis.point(u).ok()?;
        let derivative = swept.basis.derivative(u).ok()?;
        let normal = derivative.cross(&dir).try_normalize(1.0e-12)?;
        Some(perp(basis_point.coords + offset.distance * normal))
    };
    let target = perp(p.coords);
    let samples = 65usize;
    let mut best_u = u0;
    let mut best_distance = f64::INFINITY;
    for index in 0..samples {
        let u = u0 + (u1 - u0) * (index as f64 / (samples - 1) as f64);
        if let Some(profile_point) = offset_profile(u) {
            let distance = (target - profile_point).norm_squared();
            if distance < best_distance {
                best_distance = distance;
                best_u = u;
            }
        }
    }
    let mut window = (u1 - u0) / (samples - 1) as f64;
    for _ in 0..32 {
        let step = window / 8.0;
        let mut candidate_u = best_u;
        let mut candidate_distance = best_distance;
        for sign in [-1.0, 1.0] {
            let u = (best_u + sign * step).clamp(u0, u1);
            if let Some(profile_point) = offset_profile(u) {
                let distance = (target - profile_point).norm_squared();
                if distance < candidate_distance {
                    candidate_distance = distance;
                    candidate_u = u;
                }
            }
        }
        window *= 0.5;
        if (candidate_u - best_u).abs() <= 1.0e-12 {
            best_u = candidate_u;
            break;
        }
        best_u = candidate_u;
        best_distance = candidate_distance;
    }
    let normal_at = |u: f64| -> Option<nalgebra::Vector3<f64>> {
        let derivative = swept.basis.derivative(u).ok()?;
        derivative.cross(&dir).try_normalize(1.0e-12)
    };
    if let (Some(profile_point), Some(normal)) = (offset_profile(best_u), normal_at(best_u)) {
        let residual = target - profile_point;
        if residual.norm() <= 1.0e-5 * (1.0 + p.coords.norm()) {
            let basis_point = swept
                .basis
                .point(best_u)
                .map_err(|_| DomainError::Missing)?;
            let surface_point = basis_point.coords + offset.distance * normal;
            let v = (p.coords - surface_point).dot(&dir);
            return Ok(Some((best_u, v)));
        }
    }
    Ok(None)
}

/// Maps a (u, v) back to a world point for the supported surfaces.
pub fn uv_to_surface_point(surface: &Surface, u: f64, v: f64) -> Result<Point3<f64>, DomainError> {
    match surface {
        Surface::Plane(s) => Ok(s.point(u, v)),
        Surface::Cylinder(s) => Ok(s.point(u, v)),
        Surface::Cone(s) => Ok(s.point(u, v)),
        Surface::Sphere(s) => Ok(s.point(u, v)),
        Surface::Torus(s) => Ok(s.point(u, v)),
        Surface::Extrusion(s) => s.point(u, v).map_err(|_| DomainError::Missing),
        Surface::Revolution(s) => s.point(u, v).map_err(|_| DomainError::Missing),
        Surface::Spline(s) => s.point(u, v).map_err(|_| DomainError::Missing),
        Surface::Offset(s) => {
            if let Some(canonical) = canonical_offset(surface) {
                return uv_to_surface_point(&canonical, u, v);
            }
            // Non-canonical basis: the carrier evaluates in its own (basis)
            // parameterization, which is what pcurves on the offset face use.
            s.point(u, v).map_err(|_| DomainError::Missing)
        }
    }
}

/// The carrier-surface minimum distance of a swept (extrusion /
/// revolution) face carrier: the projection foot's world distance.
/// `surface_to_uv` minimizes exactly the squared point-carrier residual
/// for both kinds (the perpendicular residual for the extrusion, the
/// meridian-plane residual for the revolution), so the foot's distance
/// is the carrier minimum. The reference classifier's boundary gate
/// runs the same project-then-measure shape over the face's own
/// adaptor.
pub fn swept_surface_distance(surface: &Surface, p: Point3<f64>) -> Result<f64, DomainError> {
    let (u, v) = surface_to_uv(surface, p)?;
    let foot = uv_to_surface_point(surface, u, v)?;
    Ok((p - foot).norm())
}

/// The hit-level grazing gate: a crossing whose surface normal is
/// nearly perpendicular to the ray is tangential — the crossing count
/// is unstable there, and the direction ladder discards such a ray and
/// retries the next direction (the reference tangent gates are absolute
/// sine thresholds, e.g. the reference kernels' 1e-6 angular point
/// tolerance).
fn hit_grazes(
    surface: &Surface,
    u: f64,
    v: f64,
    direction: Vector3<f64>,
) -> Result<bool, DomainError> {
    const TANGENT_SIN: f64 = 1.0e-6;
    let (du, dv) = surface
        .derivatives(u, v)
        .map_err(|_| DomainError::Missing)?;
    let n = du.cross(&dv);
    let norm = n.norm();
    if norm <= 1.0e-300 {
        // Degenerate frame at the hit: the point sits on a surface
        // singularity — the ray is unreliable there.
        return Err(DomainError::Unsupported);
    }
    Ok((n.dot(&direction) / norm).abs() < TANGENT_SIN)
}

/// One ray-carrier meeting of a swept surface, as the hit's `(u, v)` (u
/// on the raw periodic branch, v the along-carrier parameter).
///
/// The ray-vs-carrier reduction follows the reference classifier's
/// per-face intersector in its dimension-reduced shape: the extrusion
/// carrier intersects the ray wherever its basis curve's perpendicular
/// projection crosses the ray's own (both live in the plane
/// perpendicular to the sweep direction), the revolution carrier
/// wherever the ray's (ring-radius, axial-height) profile crosses the
/// meridian curve in its half-plane. Transversal hits bracket through a
/// fixed scan and narrow by bisection on the exact side function;
/// grazing configurations (the reduced curve within tolerance of the
/// reduced ray line, or a hit at the axis where the angle is
/// undefined) report the ray unreliable and the caller retries another
/// direction. Whether a hit lies in the *face's* trimmed domain is the
/// caller's check.
pub fn swept_ray_carrier_hits(
    surface: &Surface,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    t: &Tolerances,
) -> Result<Vec<(f64, f64)>, DomainError> {
    swept_ray_carrier_hits_in(surface, origin, direction, t, None, None)
}

pub(crate) fn swept_ray_carrier_hits_in(
    surface: &Surface,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    t: &Tolerances,
    u_range: Option<(f64, f64)>,
    v_range: Option<(f64, f64)>,
) -> Result<Vec<(f64, f64)>, DomainError> {
    match surface {
        Surface::Extrusion(s) => {
            // A ruling-parallel ray never crosses the ruled wall
            // transversally (an exit goes through other faces — the
            // analytic cylinder wall's axis-parallel convention).
            let d_perp = direction - s.dir * direction.dot(&s.dir);
            let d_norm = d_perp.norm();
            if d_norm <= t.angular {
                return Ok(Vec::new());
            }
            let n = s.dir.cross(&d_perp);
            // |side| = d_norm * the curve-point-to-ray-line distance in
            // the perpendicular plane, so the grazing gate scales with
            // d_norm.
            let side = |u: f64| -> Result<f64, DomainError> {
                let b = s.point(u, 0.0).map_err(|_| DomainError::Missing)?;
                let w = b - origin - s.dir * (b - origin).dot(&s.dir);
                Ok(w.dot(&n))
            };
            let (u0, u1) = match u_range {
                Some((a, b)) if a.is_finite() && b.is_finite() && b > a => (a, b),
                _ => s.u_domain(),
            };
            if !(u0.is_finite() && u1.is_finite() && u1 > u0) {
                return Ok(Vec::new());
            }
            let at = |u: f64| -> Result<(Point3<f64>, f64), DomainError> {
                let b = s.point(u, 0.0).map_err(|_| DomainError::Missing)?;
                let w = b - origin - s.dir * (b - origin).dot(&s.dir);
                Ok((b, w.dot(&d_perp) / (d_norm * d_norm)))
            };
            let stops = crate::ruled::stops(Some(&s.basis), (u0, u1));
            let touches = |u: f64, f: f64| -> Result<bool, DomainError> {
                Ok(f.abs() < d_norm * t.linear && at(u)?.1 > -t.linear)
            };
            let mut hits = Vec::new();
            for u in crossings_between(&stops, &side, &touches)? {
                let (b, s_star) = at(u)?;
                if s_star > t.linear {
                    let v = (origin + s_star * direction - b).dot(&s.dir);
                    if hit_grazes(surface, u, v, direction)? {
                        return Err(DomainError::Unsupported);
                    }
                    hits.push((u, v));
                }
            }
            Ok(hits)
        }
        Surface::Revolution(s) => {
            let (v0, v1) = match v_range {
                Some((a, b)) if a.is_finite() && b.is_finite() && b > a => (a, b),
                _ => s.v_domain(),
            };
            if !(v0.is_finite() && v1.is_finite() && v1 > v0) {
                return Ok(Vec::new());
            }
            // The meridian's height and its offset from the axis.
            let ring = |v: f64| -> Result<(f64, Vector3<f64>), DomainError> {
                let d = s.point(0.0, v).map_err(|_| DomainError::Missing)? - s.origin;
                let z = d.dot(&s.dir);
                Ok((z, d - s.dir * z))
            };
            let d0 = origin - s.origin;
            let (z0, zd) = (d0.dot(&s.dir), direction.dot(&s.dir));
            let (radial0, radiald) = (d0 - s.dir * z0, direction - s.dir * zd);
            let stops = crate::ruled::stops(Some(&s.basis), (v0, v1));
            // The places along the ray, with the meridian parameter of each.
            let mut places: Vec<(f64, f64)> = Vec::new();
            let level = zd.abs() <= 1.0e-12;
            if level {
                // The ray stays at one height: the rings there are circles in
                // its own plane.
                let height = |v: f64| Ok(ring(v)?.0 - z0);
                let reach = radiald.norm_squared();
                let nearest = (radial0 - radiald * (radial0.dot(&radiald) / reach)).norm();
                let touches = |v: f64, f: f64| -> Result<bool, DomainError> {
                    Ok(f.abs() < t.linear && ring(v)?.1.norm() > nearest - t.linear)
                };
                for v in crossings_between(&stops, &height, &touches)? {
                    let half = radial0.dot(&radiald) / reach;
                    let rest = (radial0.norm_squared() - ring(v)?.1.norm_squared()) / reach;
                    let root = half * half - rest;
                    if root > 0.0 {
                        places.push((-half - root.sqrt(), v));
                        places.push((-half + root.sqrt(), v));
                    }
                }
            } else if zd.abs() <= 1.0e-5 {
                // Too nearly level for either way: another ray tells better.
                return Err(DomainError::Unsupported);
            } else {
                // Each height is passed once: the ray meets the wall where it
                // is as far from the axis there as the meridian is.
                let gap = |v: f64| -> Result<f64, DomainError> {
                    let (z, r) = ring(v)?;
                    let q = radial0 * zd + radiald * (z - z0);
                    Ok(q.norm_squared() - r.norm_squared() * zd * zd)
                };
                let touches = |v: f64, f: f64| -> Result<bool, DomainError> {
                    let (z, r) = ring(v)?;
                    let across = 2.0 * zd * zd * r.norm().max(t.linear);
                    Ok(f.abs() < across * t.linear && (z - z0) / zd > -t.linear)
                };
                for v in crossings_between(&stops, &gap, &touches)? {
                    places.push(((ring(v)?.0 - z0) / zd, v));
                }
            }
            let mut hits = Vec::new();
            for (along, v) in places {
                if along <= t.linear {
                    continue;
                }
                let r = ring(v)?.1;
                let q = radial0 + radiald * along;
                if r.norm() <= 1.0e-9 * (v1 - v0).abs().max(1.0) {
                    // On the axis the angle is undefined.
                    return Err(DomainError::Unsupported);
                }
                let turn = ocad_math::deterministic::atan2(s.dir.dot(&r.cross(&q)), r.dot(&q));
                let u = turn.rem_euclid(std::f64::consts::TAU);
                if hit_grazes(surface, u, v, direction)? {
                    return Err(DomainError::Unsupported);
                }
                hits.push((u, v));
            }
            Ok(hits)
        }
        _ => Err(DomainError::Unsupported),
    }
}

/// Where a function sampled at `stops` changes sign. Two crossings between
/// neighbouring samples show no change there, so every sample nearer zero
/// than its neighbours is followed to the nearest approach; one that touches
/// zero instead of crossing it makes the ray unreliable.
pub(crate) fn crossings_between(
    stops: &[f64],
    f: &dyn Fn(f64) -> Result<f64, DomainError>,
    touches: &dyn Fn(f64, f64) -> Result<bool, DomainError>,
) -> Result<Vec<f64>, DomainError> {
    let values = stops.iter().map(|&x| f(x)).collect::<Result<Vec<_>, _>>()?;
    let bisect = |mut a: f64, mut b: f64| -> Result<f64, DomainError> {
        let positive = f(a)? > 0.0;
        for _ in 0..52 {
            let m = 0.5 * (a + b);
            if (f(m)? > 0.0) == positive {
                a = m;
            } else {
                b = m;
            }
        }
        Ok(0.5 * (a + b))
    };
    let mut found = Vec::new();
    let last = stops.len() - 1;
    for k in 0..=last {
        let positive = values[k] > 0.0;
        if k < last && (values[k + 1] > 0.0) != positive {
            found.push(bisect(stops[k], stops[k + 1])?);
        }
        let (before, after) = (k.saturating_sub(1), (k + 1).min(last));
        let lowest = [before, after]
            .iter()
            .all(|&n| (values[n] > 0.0) == positive && values[n].abs() >= values[k].abs());
        if !lowest {
            continue;
        }
        const GOLDEN: f64 = 0.618_033_988_749_894_9;
        let (mut a, mut b) = (stops[before], stops[after]);
        let mut near = (stops[k], values[k]);
        for _ in 0..40 {
            let (x, y) = (b - GOLDEN * (b - a), a + GOLDEN * (b - a));
            let (fx, fy) = (f(x)?, f(y)?);
            for tried in [(x, fx), (y, fy)] {
                if (tried.1 > 0.0) != positive || tried.1.abs() < near.1.abs() {
                    near = tried;
                }
            }
            if (near.1 > 0.0) != positive {
                break;
            }
            if fx.abs() < fy.abs() {
                b = y;
            } else {
                a = x;
            }
        }
        if (near.1 > 0.0) != positive {
            found.push(bisect(stops[before], near.0)?);
            found.push(bisect(near.0, stops[after])?);
        } else if touches(near.0, near.1)? {
            return Err(DomainError::Unsupported);
        }
    }
    // Two samples equally near zero lead to the same crossings.
    found.sort_by(f64::total_cmp);
    let same = 1.0e-12 * (stops[last] - stops[0]);
    found.dedup_by(|a, b| (*a - *b).abs() <= same);
    Ok(found)
}

/// Shortest signed difference of two angles in (-pi, pi].
fn angle_diff(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(std::f64::consts::TAU);
    if d > std::f64::consts::PI {
        d - std::f64::consts::TAU
    } else {
        d
    }
}

/// Whether angle `a` lies in the arc range `[a0, a1]` (angles may wrap).
pub fn angle_in_range(a: f64, a0: f64, a1: f64, t: &Tolerances) -> bool {
    let span = angle_diff(a1, a0);
    let off = angle_diff(a, a0);
    if span >= 0.0 {
        off >= -t.angular && off <= span + t.angular
    } else {
        off >= span - t.angular && off <= t.angular
    }
}

/// The angular extent of a latitude arc on a cylinder wall as
/// `(start_u, signed_sweep)`: the sweep follows the arc's own parametrized
/// direction, signed by the winding around the cylinder axis. Deriving the
/// extent from the raw endpoint min/max would silently pick the
/// complementary arc for ranges that wrap the u seam.
fn arc_wall_extent(
    s: &ocad_geom::Cylinder,
    c: &ocad_geom::Circle3,
    range: (f64, f64),
) -> (f64, f64) {
    // The u direction follows the surface frame's x/y pair, which need not
    // agree with the axis vector (a negative-axis frame reverses it).
    let frame_normal = s.x_dir().cross(&s.y_dir());
    let winding = if c.normal().dot(&frame_normal) >= 0.0 {
        1.0
    } else {
        -1.0
    };
    let (p0, _) = {
        let p0 = c.point(range.0);
        let p1 = c.point(range.1);
        (p0, p1)
    };
    let start_u = {
        // raw u of the arc start (wrapped); the sweep extends from here.
        let rel = p0 - s.origin();
        let v = rel.dot(&s.axis());
        let radial = rel - v * s.axis();
        ocad_math::deterministic::atan2(radial.dot(&s.y_dir()), radial.dot(&s.x_dir()))
    };
    (start_u, (range.1 - range.0) * winding)
}

/// The uv image endpoints of an edge curve over its range.
fn edge_uv_endpoints(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
) -> Result<UvPair, DomainError> {
    let p0 = curve.point(range.0).map_err(|_| DomainError::Missing)?;
    let p1 = curve.point(range.1).map_err(|_| DomainError::Missing)?;
    Ok((surface_to_uv(surface, p0)?, surface_to_uv(surface, p1)?))
}

/// Longitude and v-span of a cone ruling or sphere meridian line. The
/// apex/pole endpoint has an undefined longitude, so the ruling's
/// longitude reads from the arc midpoint while the non-pole endpoint must
/// agree with it.
fn line_uv_span(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
    t: &Tolerances,
) -> Result<(f64, (f64, f64)), DomainError> {
    let p0 = curve.point(range.0).map_err(|_| DomainError::Missing)?;
    let p1 = curve.point(range.1).map_err(|_| DomainError::Missing)?;
    let pm = curve
        .point(0.5 * (range.0 + range.1))
        .map_err(|_| DomainError::Missing)?;
    let (u0, v0) = surface_to_uv(surface, p0)?;
    let (u1, v1) = surface_to_uv(surface, p1)?;
    let (um, _) = surface_to_uv(surface, pm)?;
    let near_pole = |p: Point3<f64>| -> bool {
        match surface {
            Surface::Cone(c) => {
                let d = p - c.apex();
                let axial = d.dot(&c.axis());
                (d - c.axis() * axial).norm() <= 1.0e-9 * axial.abs().max(1.0)
            }
            Surface::Sphere(sp) => {
                let d = p - sp.center();
                let axial = d.dot(&sp.z_dir());
                (d - sp.z_dir() * axial).norm() <= 1.0e-9 * sp.radius()
            }
            _ => false,
        }
    };
    let scale = match surface {
        Surface::Cone(c) => (v0.abs().max(v1.abs()) * c.semi_angle().tan().abs()).max(1.0),
        Surface::Sphere(s) => s.radius().max(1.0),
        _ => 1.0,
    };
    let ang_tol = t.angular.max(t.linear / scale);
    if (!near_pole(p0) && angle_diff(u0, um).abs() > ang_tol)
        || (!near_pole(p1) && angle_diff(u1, um).abs() > ang_tol)
    {
        return Err(DomainError::Unsupported);
    }
    Ok((um, (v0, v1)))
}

/// Wall-metric distance from `(u, v)` to one edge's uv image. On planes
/// the uv frame is orthonormal so this is the plain 2D distance; on
/// cylinder walls the angular coordinate is scaled by the radius, giving
/// true linear distance.
pub fn edge_uv_distance(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
    u: f64,
    v: f64,
    t: &Tolerances,
) -> Result<f64, DomainError> {
    let planar = canonical_surface(surface);
    let surface = planar.as_ref().unwrap_or(surface);
    let straight = canonical_curve(curve);
    let curve = straight.as_ref().unwrap_or(curve);
    match (surface, curve) {
        (Surface::Plane(_), Curve3::Line(_)) => {
            let ((u0, v0), (u1, v1)) = edge_uv_endpoints(surface, curve, range)?;
            Ok(point_segment_distance(u, v, u0, v0, u1, v1))
        }
        (Surface::Plane(plane), Curve3::Circle(c)) => {
            let (uc, vc) = surface_to_uv(surface, c.center())?;
            let (e0, e1) = edge_uv_endpoints(surface, curve, range)?;
            // A circle's own frame need not align with the plane's uv axes.
            let a0 = ocad_math::deterministic::atan2(e0.1 - vc, e0.0 - uc);
            let orientation = if c.normal().dot(&plane.normal()) >= 0.0 {
                1.0
            } else {
                -1.0
            };
            let sweep = orientation * (range.1 - range.0);
            let arc = PlaneArc {
                center: (uc, vc),
                radius: c.radius(),
                a0,
                sweep,
                e0,
                e1,
            };
            Ok(point_arc_distance(u, v, &arc, t))
        }
        (Surface::Cylinder(s), Curve3::Line(line)) => {
            let dir_world = line.derivative();
            let along = dir_world.dot(&s.axis()).abs();
            if (along - dir_world.norm()).abs() > t.angular {
                // Generic wall line (helix-like): outside the slice.
                return Err(DomainError::Unsupported);
            }
            // Iso-u ruling: distance in (r*angle, v) metric.
            let ((ue, v0), (_, v1)) = edge_uv_endpoints(surface, curve, range)?;
            let (lo, hi) = if v0 <= v1 { (v0, v1) } else { (v1, v0) };
            let dv = (v.clamp(lo, hi) - v).abs();
            let du = angle_diff(u, ue).abs() * s.radius();
            Ok((du * du + dv * dv).sqrt())
        }
        (Surface::Cylinder(s), Curve3::Circle(c)) => {
            // Iso-v latitude arc: its uv image is a horizontal segment at
            // v = v_center spanning the arc's angular extent; distance in
            // the (r*angle, v) wall metric.
            if (c.normal().dot(&s.axis()).abs() - 1.0).abs() > t.angular {
                return Err(DomainError::Unsupported);
            }
            let (_, vc) = surface_to_uv(surface, c.center())?;
            let dv = v - vc;
            let (start_u, sweep) = arc_wall_extent(s, c, range);
            let rel = (u - start_u).rem_euclid(std::f64::consts::TAU);
            let tau = std::f64::consts::TAU;
            let dang = if sweep >= 0.0 {
                if rel <= sweep {
                    0.0
                } else {
                    (rel - sweep).min(tau - rel)
                }
            } else {
                let back = tau + sweep;
                if rel >= back {
                    0.0
                } else {
                    (back - rel).min(tau - rel)
                }
            };
            Ok(((dang * s.radius()).powi(2) + dv * dv).sqrt())
        }
        (Surface::Cone(s), Curve3::Line(_)) => {
            // Iso-u ruling piece: on a cone the wall ruling is the slant
            // generator, so the gate is the endpoints' shared longitude
            // (the uv image is the vertical segment), not an
            // axis-parallel direction.
            let (ue, (v0, v1)) = line_uv_span(surface, curve, range, t)?;
            let (lo, hi) = if v0 <= v1 { (v0, v1) } else { (v1, v0) };
            let dv = (v.clamp(lo, hi) - v).abs();
            let radius = v.abs() * s.semi_angle().tan().abs();
            let du = angle_diff(u, ue).abs() * radius.max(t.linear);
            Ok((du * du + dv * dv).sqrt())
        }
        (Surface::Cone(s), Curve3::Circle(c)) => {
            let tau = std::f64::consts::TAU;
            if c.normal().dot(&s.axis()).abs() <= t.angular {
                // Meridian arc (the seam family): its uv image is the
                // vertical segment at the arc's longitude, read at the
                // range midpoint — the arc's own endpoints may be poles
                // whose raw longitude is atan2 noise.
                let t_mid = 0.5 * (range.0 + range.1);
                let (ue, _) = surface_to_uv(surface, c.point(t_mid))?;
                let (_, v0) = surface_to_uv(surface, c.point(range.0))?;
                let (_, v1) = surface_to_uv(surface, c.point(range.1))?;
                let (lo, hi) = if v0 <= v1 { (v0, v1) } else { (v1, v0) };
                let dv = (v.clamp(lo, hi) - v).abs();
                let radius = v.abs() * s.semi_angle().tan();
                let du = angle_diff(u, ue).abs() * radius.max(t.linear);
                return Ok((du * du + dv * dv).sqrt());
            }
            // Iso-v latitude rim: horizontal uv segment; the wall metric
            // scale is the rim's own radius.
            if (c.normal().dot(&s.axis()).abs() - 1.0).abs() > t.angular {
                return Err(DomainError::Unsupported);
            }
            let (_, vc) = surface_to_uv(surface, c.point(0.5 * (range.0 + range.1)))?;
            let dv = v - vc;
            let scale = vc.abs() * s.semi_angle().tan().abs();
            let (start_u, sweep) = arc_extent(surface, c, range);
            let rel = (u - start_u).rem_euclid(tau);
            let dang = if sweep >= 0.0 {
                if rel <= sweep {
                    0.0
                } else {
                    (rel - sweep).min(tau - rel)
                }
            } else {
                let back = tau + sweep;
                if rel >= back {
                    0.0
                } else {
                    (back - rel).min(tau - rel)
                }
            };
            Ok(((dang * scale.max(t.linear)).powi(2) + dv * dv).sqrt())
        }
        (Surface::Sphere(s), Curve3::Line(_)) => {
            // Iso-u meridian (including the pole placeholders): the gate
            // is the endpoints' shared longitude.
            let (ue, (v0, v1)) = line_uv_span(surface, curve, range, t)?;
            let (lo, hi) = if v0 <= v1 { (v0, v1) } else { (v1, v0) };
            let dv = (v.clamp(lo, hi) - v).abs();
            let parallel = s.radius() * v.cos();
            let du = angle_diff(u, ue).abs() * parallel.abs().max(t.linear);
            Ok((du * du + dv * dv).sqrt())
        }
        (Surface::Sphere(s), Curve3::Circle(c)) => {
            let tau = std::f64::consts::TAU;
            if c.normal().dot(&s.z_dir()).abs() <= t.angular {
                // Meridian arc (the seam family): vertical uv segment at
                // the arc's longitude, read at the range midpoint (the
                // pole endpoints carry atan2 noise).
                let t_mid = 0.5 * (range.0 + range.1);
                let (ue, _) = surface_to_uv(surface, c.point(t_mid))?;
                let (_, v0) = surface_to_uv(surface, c.point(range.0))?;
                let (_, v1) = surface_to_uv(surface, c.point(range.1))?;
                let (lo, hi) = if v0 <= v1 { (v0, v1) } else { (v1, v0) };
                let dv = (v.clamp(lo, hi) - v).abs();
                let parallel = (s.radius() * v.cos()).abs();
                let du = angle_diff(u, ue).abs() * parallel.max(t.linear);
                return Ok((du * du + dv * dv).sqrt());
            }
            // Latitude rim: horizontal uv segment at the rim's latitude.
            if (c.normal().dot(&s.z_dir()).abs() - 1.0).abs() > t.angular {
                return Err(DomainError::Unsupported);
            }
            let (_, vc) = surface_to_uv(surface, c.point(0.5 * (range.0 + range.1)))?;
            let dv = v - vc;
            let scale = (s.radius() * vc.cos()).abs();
            let (start_u, sweep) = arc_extent(surface, c, range);
            let rel = (u - start_u).rem_euclid(tau);
            let dang = if sweep >= 0.0 {
                if rel <= sweep {
                    0.0
                } else {
                    (rel - sweep).min(tau - rel)
                }
            } else {
                let back = tau + sweep;
                if rel >= back {
                    0.0
                } else {
                    (back - rel).min(tau - rel)
                }
            };
            Ok(((dang * scale.max(t.linear)).powi(2) + dv * dv).sqrt())
        }
        // Any curve not covered by an analytic arm (a spline rim on a
        // cylinder or plane, a trimmed/offset boundary): use the
        // metric-honest 3D distance from the parameter point's world image
        // to the exact edge curve.
        (surface, curve) => {
            let world = uv_to_surface_point(surface, u, v)?;
            world_distance_to_curve(curve, range, world)
        }
    }
}

/// Distance from `world` to the exact curve segment over `range`: a coarse
/// sample bracket followed by Newton on the squared distance.
fn world_distance_to_curve(
    curve: &Curve3,
    range: (f64, f64),
    world: Point3<f64>,
) -> Result<f64, DomainError> {
    let samples = match curve {
        Curve3::Spline(sp) => (sp.knots().len().saturating_sub(1) * 4).clamp(16, 64),
        _ => 64,
    };
    let mut best_t = range.0;
    let mut best_d = f64::INFINITY;
    for k in 0..=samples {
        let tt = crate::projection::parameter_at(range, k, samples);
        let Ok(p) = curve.point(tt) else {
            continue;
        };
        let d = (p - world).norm_squared();
        if d < best_d {
            best_d = d;
            best_t = tt;
        }
    }
    if !best_d.is_finite() {
        return Err(DomainError::Missing);
    }
    let (lo, hi) = if range.0 <= range.1 {
        (range.0, range.1)
    } else {
        (range.1, range.0)
    };
    let mut t = best_t;
    for _ in 0..24 {
        let Ok(p) = curve.point(t) else {
            break;
        };
        let Ok(d1) = curve.derivative(t) else {
            break;
        };
        let Ok(d2) = curve.second_derivative(t) else {
            break;
        };
        let r = p - world;
        let f = r.dot(&d1);
        let fpp = d1.norm_squared() + r.dot(&d2);
        if fpp <= 1.0e-30 {
            break;
        }
        let step = f / fpp;
        let next = (t - step).clamp(lo, hi);
        if (next - t).abs() <= 1.0e-14 * (1.0 + t.abs()) {
            t = next;
            break;
        }
        t = next;
    }
    let p = curve.point(t).map_err(|_| DomainError::Missing)?;
    Ok((p - world).norm())
}

/// 2D point-segment distance.
fn point_segment_distance(px: f64, py: f64, x0: f64, y0: f64, x1: f64, y1: f64) -> f64 {
    let dx = x1 - x0;
    let dy = y1 - y0;
    let len2 = dx * dx + dy * dy;
    if len2 <= 0.0 {
        return ((px - x0).powi(2) + (py - y0).powi(2)).sqrt();
    }
    let s = ((px - x0) * dx + (py - y0) * dy) / len2;
    let s = s.clamp(0.0, 1.0);
    let cx = x0 + s * dx;
    let cy = y0 + s * dy;
    ((px - cx).powi(2) + (py - cy).powi(2)).sqrt()
}

/// 2D point-to-arc distance (arc of the circle `(uc, vc, r)` over the
/// angle range; angles may wrap).
struct PlaneArc {
    center: (f64, f64),
    radius: f64,
    a0: f64,
    sweep: f64,
    e0: (f64, f64),
    e1: (f64, f64),
}

fn point_arc_distance(px: f64, py: f64, arc: &PlaneArc, t: &Tolerances) -> f64 {
    let (uc, vc) = arc.center;
    let dx = px - uc;
    let dy = py - vc;
    let angle = ocad_math::deterministic::atan2(dy, dx);
    let tau = std::f64::consts::TAU;
    let off = (angle - arc.a0).rem_euclid(tau);
    let in_range = if arc.sweep >= 0.0 {
        off <= arc.sweep + t.angular
    } else {
        off >= arc.sweep + tau - t.angular
    };
    if in_range {
        ((dx * dx + dy * dy).sqrt() - arc.radius).abs()
    } else {
        let d0 = ((px - arc.e0.0).powi(2) + (py - arc.e0.1).powi(2)).sqrt();
        let d1 = ((px - arc.e1.0).powi(2) + (py - arc.e1.1).powi(2)).sqrt();
        d0.min(d1)
    }
}

/// Classifies `(u, v)` against one face's loops (even-odd).
/// The exact v window of a full-turn revolution wall: `Some((v_lo,
/// v_hi))` when the face is one untrimmed seam-split turn (the seam edge
/// repeated across the full v extent, with only latitude rims at the two
/// extremes and degenerated pole edges). A trimmed wall that happens to
/// traverse part of its seam twice is not a full turn and stays on the
/// loop parity path.
fn wall_v_window(
    body: &Body,
    face: FaceId,
    surface: &Surface,
    t: &Tolerances,
) -> Option<(f64, f64)> {
    fast_path::attempt(PathId::WallVWindow, || {
        let axis = match surface {
            Surface::Cylinder(s) => s.axis(),
            Surface::Cone(s) => s.axis(),
            Surface::Sphere(s) => s.z_dir(),
            _ => return None,
        };
        let loops = body.topo().face_loops(face)?;
        if loops.len() != 1 {
            return None;
        }
        let uses = &loops[0].uses;
        let mut counts: std::collections::BTreeMap<ocad_topo::EdgeId, usize> =
            std::collections::BTreeMap::new();
        let mut spans: std::collections::BTreeMap<ocad_topo::EdgeId, (f64, f64)> =
            std::collections::BTreeMap::new();
        let mut v_lo = f64::INFINITY;
        let mut v_hi = f64::NEG_INFINITY;
        for use_ in uses {
            *counts.entry(use_.edge).or_default() += 1;
            let geo = body.edge(use_.edge).ok()?;
            let mut e_lo = f64::INFINITY;
            let mut e_hi = f64::NEG_INFINITY;
            for t_end in [geo.range.0, geo.range.1] {
                let p = geo.curve.point(t_end).ok()?;
                let (_, v) = surface_to_uv(surface, p).ok()?;
                e_lo = e_lo.min(v);
                e_hi = e_hi.max(v);
            }
            spans.insert(use_.edge, (e_lo, e_hi));
            v_lo = v_lo.min(e_lo);
            v_hi = v_hi.max(e_hi);
        }
        let full =
            |v0: f64, v1: f64| (v0 - v_lo).abs() <= t.linear && (v1 - v_hi).abs() <= t.linear;
        let at_extreme = |v0: f64, v1: f64| {
            ((v0 - v_lo).abs() <= t.linear && (v1 - v_lo).abs() <= t.linear)
                || ((v0 - v_hi).abs() <= t.linear && (v1 - v_hi).abs() <= t.linear)
        };
        let mut seam = false;
        for use_ in uses {
            let geo = body.edge(use_.edge).ok()?;
            let (e_lo, e_hi) = *spans.get(&use_.edge)?;
            let repeated = counts.get(&use_.edge).copied().unwrap_or(0) > 1;
            if repeated {
                if !full(e_lo, e_hi) {
                    return None;
                }
                seam = true;
                continue;
            }
            if geo.degenerated && at_extreme(e_lo, e_hi) {
                continue;
            }
            match &geo.curve {
                Curve3::Circle(c)
                    if c.normal().dot(&axis).abs() >= 1.0 - t.angular && at_extreme(e_lo, e_hi) =>
                {
                    continue;
                }
                _ => return None,
            }
        }
        seam.then_some((v_lo, v_hi))
    })
}

/// Whether the face's single wire is the untrimmed torus seam wire (two
/// closed seam circles traversed once each way).
fn full_torus_wire(body: &Body, face: FaceId) -> bool {
    fast_path::attempt(PathId::FullTorusWire, || {
        full_torus_wire_rule(body, face).then_some(())
    })
    .is_some()
}

/// [`full_torus_wire`]'s rule: one loop of four uses, two closed seam
/// circles each traversed once each way.
fn full_torus_wire_rule(body: &Body, face: FaceId) -> bool {
    let Some(loops) = body.topo().face_loops(face) else {
        return false;
    };
    if loops.len() != 1 || loops[0].uses.len() != 4 {
        return false;
    }
    let mut counts: std::collections::BTreeMap<ocad_topo::EdgeId, usize> =
        std::collections::BTreeMap::new();
    for use_ in &loops[0].uses {
        *counts.entry(use_.edge).or_default() += 1;
    }
    counts.len() == 2 && counts.values().all(|&c| c == 2)
}

/// Whether an edge `face` runs along both ways ends where its spline,
/// closed along `u`, draws together to a point.
fn seam_reaches_a_pole(body: &Body, face: FaceId, surface: &Surface) -> bool {
    let Surface::Spline(spline) = surface else {
        return false;
    };
    let ((u0, u1), (v0, v1)) = spline.domain();
    let point = |along: f64, v: f64| spline.point(u0 + (u1 - u0) * along, v).ok();
    let one =
        |ps: [Option<Point3<f64>>; 2]| matches!(ps, [Some(p), Some(q)] if (p - q).norm() <= 1.0e-6);
    let middle = 0.5 * (v0 + v1);
    if !one([point(0.0, middle), point(1.0, middle)]) {
        return false;
    }
    let poles: Vec<_> = [v0, v1]
        .into_iter()
        .filter(|&v| one([point(0.0, v), point(0.3, v)]) && one([point(0.0, v), point(0.6, v)]))
        .filter_map(|v| point(0.0, v))
        .collect();
    let topo = body.topo();
    topo.face_loops(face).unwrap_or(&[]).iter().any(|loop_| {
        loop_.uses.iter().enumerate().any(|(k, use_)| {
            let twice = loop_.uses[..k].iter().any(|other| other.edge == use_.edge);
            let ends = [topo.edge_start(use_.edge), topo.edge_end(use_.edge)];
            twice
                && ends.into_iter().flatten().any(|end| {
                    body.point(end)
                        .is_ok_and(|p| poles.iter().any(|pole| (pole - p).norm() <= 1.0e-6))
                })
        })
    })
}

/// Puts the samples of one run along the seam at the ends of `range` on the
/// side the run bounds.
///
/// A loop keeps the face to its left as the face's normal sees it, so the far
/// side is walked with `v` growing.
fn walk_seam_side(range: (f64, f64), sense: bool, chain: &mut [(f64, f64, bool)]) {
    let near = 1.0e-6 * (range.1 - range.0);
    // The run's own ends may be poles, where `u` is anything.
    let inner = chain.get(1..chain.len().saturating_sub(1)).unwrap_or(&[]);
    let on_seam =
        |s: &(f64, f64, bool)| (s.0 - range.0).abs() <= near || (s.0 - range.1).abs() <= near;
    if inner.is_empty() || !inner.iter().all(on_seam) {
        return;
    }
    let grows = chain[chain.len() - 1].1 > chain[0].1;
    let side = if grows == sense { range.1 } else { range.0 };
    chain.iter_mut().for_each(|s| s.0 = side);
}

/// Moves the ends of a run that sets out from the seam, or comes to it, to
/// the side the rest of the run is on.
fn keep_ends_beside(range: (f64, f64), chain: &mut [(f64, f64, bool)]) {
    let width = range.1 - range.0;
    let n = chain.len();
    if n < 3 {
        return;
    }
    for (end, beside) in [(0, 1), (n - 1, n - 2)] {
        let apart = chain[beside].0 - chain[end].0;
        if apart.abs() > 0.5 * width {
            chain[end].0 = if apart > 0.0 { range.1 } else { range.0 };
        }
    }
}

/// Per-body cache of the swept faces' query-independent domain tables.
#[derive(Default)]
pub struct FaceDomainCache {
    faces: BTreeMap<FaceId, Result<SweptFaceDomain, DomainError>>,
}

impl FaceDomainCache {
    /// Empty cache for one body's faces.
    pub fn new() -> Self {
        Self::default()
    }

    /// [`point_in_domain`] backed by this cache's face tables.
    pub fn point_in_domain(
        &mut self,
        body: &Body,
        face: FaceId,
        u: f64,
        v: f64,
        t: &Tolerances,
    ) -> Result<DomainSide, DomainError> {
        point_in_domain_impl(body, face, u, v, t, Some(self))
    }
}

pub fn point_in_domain(
    body: &Body,
    face: FaceId,
    u: f64,
    v: f64,
    t: &Tolerances,
) -> Result<DomainSide, DomainError> {
    point_in_domain_impl(body, face, u, v, t, None)
}

fn point_in_domain_impl(
    body: &Body,
    face: FaceId,
    u: f64,
    v: f64,
    t: &Tolerances,
    cache: Option<&mut FaceDomainCache>,
) -> Result<DomainSide, DomainError> {
    let geometry = body.face(face).map_err(|_| DomainError::Missing)?;
    // A full torus face has no trimmed boundary (its seam loop retraces);
    // every surface point belongs to the face.
    if matches!(geometry.surface, Surface::Torus(_)) && full_torus_wire(body, face) {
        return Ok(DomainSide::Inside);
    }
    let mut crossings = 0usize;
    let loops = body.topo().face_loops(face).ok_or(DomainError::Missing)?;
    // The analytic revolution wall whose ring traverses an edge twice (a
    // seam-split full turn): its uv domain is the exact rectangle [0,
    // 2π) × [v_lo, v_hi] — the reference's own 2D pcurve domain — so the
    // membership is the v-range test, with the boundary proximity from
    // the analytic wall arms. The per-edge ray parity has nothing to
    // count here (a sphere wall's ring is two meridians and two poles),
    // and the sampled chain winding is noise at the poles (the raw
    // longitude there is atan2 garbage).
    if let Some((v_lo, v_hi)) = wall_v_window(body, face, &geometry.surface, t) {
        let (v0, v1) = if v_lo <= v_hi {
            (v_lo, v_hi)
        } else {
            (v_hi, v_lo)
        };
        if v >= v0 - t.linear && v <= v1 + t.linear {
            for uses in loops.iter() {
                for use_ in &uses.uses {
                    let edge_geometry = body.edge(use_.edge).map_err(|_| DomainError::Missing)?;
                    let dist = edge_uv_distance(
                        &geometry.surface,
                        &edge_geometry.curve,
                        edge_geometry.range,
                        u,
                        v,
                        t,
                    )?;
                    if dist <= t.linear {
                        return Ok(DomainSide::OnBoundary);
                    }
                }
            }
            return Ok(DomainSide::Inside);
        }
        return Ok(DomainSide::Outside);
    }
    // The swept faces: membership runs on the whole loop's uv chain — a
    // periodic u axis splits a face's ring into per-edge copies of the
    // same seam curve (both meridians of a full-turn revolution sample
    // onto u≈0 raw), so only a loop-order chain unwrapped by whole
    // periods keeps the region's real extent. The per-face machinery is
    // query-independent: built here once for one-off callers, cached by
    // hot callers through [`SweptFaceDomain`].
    if SweptFaceDomain::carries(&geometry.surface, body, face) {
        if let Some(cache) = cache {
            cache
                .faces
                .entry(face)
                .or_insert_with(|| SweptFaceDomain::new(body, face));
            return match cache.faces.get(&face) {
                Some(Ok(domain)) => domain.classify(u, v, t),
                Some(Err(e)) => Err(e.clone()),
                None => Err(DomainError::Missing),
            };
        }
        let domain = SweptFaceDomain::new(body, face)?;
        return domain.classify(u, v, t);
    }
    // On a plane the uv frame is linear, so an edge's box carried into uv
    // bounds its uv image: an edge whose box lies farther than the tolerance
    // from the point holds no boundary point near it, and one whose box
    // misses the +u ray crosses it nowhere. A face with hundreds of holes
    // otherwise measured every hole for every point.
    let plane = match &geometry.surface {
        Surface::Plane(plane) => Some(plane),
        _ => None,
    };
    let reach = 10.0 * t.linear.max(1.0e-12);
    for uses in loops {
        for use_ in &uses.uses {
            let edge_geometry = body.edge(use_.edge).map_err(|_| DomainError::Missing)?;
            let (mut near, mut on_ray) = (true, true);
            if let Some(plane) = plane
                && let Some(bounds) =
                    crate::bounds::curve_bounds(&edge_geometry.curve, edge_geometry.range)
            {
                let span = |axis: Vector3<f64>| {
                    let mut low = -plane.origin().coords.dot(&axis);
                    let mut high = low;
                    for i in 0..3 {
                        let (a, b) = (axis[i] * bounds.min[i], axis[i] * bounds.max[i]);
                        low += a.min(b);
                        high += a.max(b);
                    }
                    (low - reach, high + reach)
                };
                let (u0, u1) = span(plane.u_dir());
                let (v0, v1) = span(plane.v_dir());
                let level = v >= v0 && v <= v1;
                near = level && u >= u0 && u <= u1;
                on_ray = level && u <= u1;
            }
            // Boundary proximity first: within tolerance of the uv image
            // means the point is on the face boundary.
            if near {
                let dist = edge_uv_distance(
                    &geometry.surface,
                    &edge_geometry.curve,
                    edge_geometry.range,
                    u,
                    v,
                    t,
                )?;
                if dist <= t.linear {
                    return Ok(DomainSide::OnBoundary);
                }
            }
            if on_ray {
                crossings += count_ray_crossing(
                    &geometry.surface,
                    &edge_geometry.curve,
                    edge_geometry.range,
                    u,
                    v,
                    t,
                )?;
            }
        }
    }
    if crossings % 2 == 1 {
        Ok(DomainSide::Inside)
    } else {
        Ok(DomainSide::Outside)
    }
}

/// The query-independent membership machinery of one swept face, in the
/// reference classifier's own shape: the boundary 2D discretization is
/// built once per face and every point test runs against it. Two tables:
/// each loop's traversal-order uv chain (per-use whole-period unwrapping,
/// pole samples breaking the branch propagation) and each boundary edge's
/// 3D sample polyline (the metric-honest boundary distance).
pub struct SweptFaceDomain {
    surface: Surface,
    sense: bool,
    period_u: Option<f64>,
    period_v: Option<f64>,
    /// Whether the face is a spline closed on itself with the sides of its
    /// seam told apart, by its own parameter curves or the way its loop runs.
    told_seam: bool,
    chains: Vec<Vec<(f64, f64, bool)>>,
    chain_edges: Vec<Vec<usize>>,
    chain_tol: Vec<(f64, f64)>,
    chain_bounds: Vec<((f64, f64), (f64, f64))>,
    boundaries: Vec<Vec<Point3<f64>>>,
    /// The box of each boundary polyline's samples: a query farther from
    /// it than the boundary band is that far from the polyline.
    boundary_boxes: Vec<(Point3<f64>, Point3<f64>)>,
    boundary_deflection: f64,
    edges: Vec<(Curve3, (f64, f64))>,
    /// Where each of `edges` lies in the chains; `None` for a seam, which
    /// bounds nothing.
    spans: Vec<Option<ChainSpan>>,
    u_bounds: (f64, f64),
    v_bounds: (f64, f64),
}

/// The samples of one edge use: `steps + 1` of them from `start` on, evenly
/// spaced over the edge's range in the use's direction.
#[derive(Clone, Copy)]
struct ChainSpan {
    chain: usize,
    start: usize,
    steps: usize,
    forward: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum PolygonSide {
    Inside,
    Outside,
    Uncertain,
}

fn polygon_ray_inside(chain: &[(f64, f64, bool)], qu: f64, qv: f64) -> bool {
    let n = chain.len();
    if n < 3 {
        return false;
    }
    let mut crossings = 0usize;
    for i in 0..n {
        let p0 = chain[i];
        let p1 = chain[(i + 1) % n];
        let d0 = p0.1 - qv;
        let d1 = p1.1 - qv;
        if (d0 < 0.0) != (d1 < 0.0) {
            let dx0 = p0.0 - qu;
            let dx1 = p1.0 - qu;
            if dx0 > 0.0 && dx1 > 0.0 {
                crossings += 1;
            } else if dx0 > 0.0 || dx1 > 0.0 {
                let denom = d1 - d0;
                if denom.abs() > 1.0e-14 {
                    let x_int = dx0 - d0 * (dx1 - dx0) / denom;
                    if x_int > 0.0 {
                        crossings += 1;
                    }
                }
            }
        }
    }
    crossings % 2 == 1
}

/// The two-dimensional polygon classification: the fast bounding-box
/// rejection, boundary tolerance band, and corner perturbation check the
/// reference 2D face classifier applies to its deflection-bounded polygon.
fn polygon_relation(
    chain: &[(f64, f64, bool)],
    qu: f64,
    qv: f64,
    tol_u: f64,
    tol_v: f64,
) -> PolygonSide {
    if chain.len() < 3 {
        return PolygonSide::Outside;
    }
    let mut umin = f64::INFINITY;
    let mut umax = f64::NEG_INFINITY;
    let mut vmin = f64::INFINITY;
    let mut vmax = f64::NEG_INFINITY;
    for &(pu, pv, _) in chain {
        if pu.is_finite() {
            umin = umin.min(pu);
            umax = umax.max(pu);
        }
        if pv.is_finite() {
            vmin = vmin.min(pv);
            vmax = vmax.max(pv);
        }
    }
    if qu < umin - tol_u || qu > umax + tol_u || qv < vmin - tol_v || qv > vmax + tol_v {
        return PolygonSide::Outside;
    }
    let n = chain.len();
    let mut crossings = 0usize;
    for i in 0..n {
        let p0 = chain[i];
        let p1 = chain[(i + 1) % n];
        let dx1 = p1.0 - qu;
        let dy1 = p1.1 - qv;
        if dx1.abs() < tol_u && dy1.abs() < tol_v {
            return PolygonSide::Uncertain;
        }
        let dx0 = p0.0 - qu;
        let dy0 = p0.1 - qv;
        let edge_dx = p1.0 - p0.0;
        if dx0 * dx1 < 0.0 && edge_dx.abs() > 1.0e-12 {
            let interp_y = p1.1 - (p1.1 - p0.1) / edge_dx * dx1;
            if (interp_y - qv).abs() <= tol_v {
                return PolygonSide::Uncertain;
            }
        }
        if (dy0 < 0.0) != (dy1 < 0.0) {
            if dx0 > 0.0 && dx1 > 0.0 {
                crossings += 1;
            } else if dx0 > 0.0 || dx1 > 0.0 {
                let denom = dy1 - dy0;
                if denom.abs() > 1.0e-14 {
                    let x_int = dx0 - dy0 * (dx1 - dx0) / denom;
                    if x_int > 0.0 {
                        crossings += 1;
                    }
                }
            }
        }
    }
    let inside = crossings % 2 == 1;
    if tol_u > 0.0 || tol_v > 0.0 {
        for (du, dv) in [
            (-tol_u, -tol_v),
            (tol_u, -tol_v),
            (-tol_u, tol_v),
            (tol_u, tol_v),
        ] {
            if polygon_ray_inside(chain, qu + du, qv + dv) != inside {
                return PolygonSide::Uncertain;
            }
        }
    }
    if inside {
        PolygonSide::Inside
    } else {
        PolygonSide::Outside
    }
}

impl SweptFaceDomain {
    /// Whether the face's membership runs on the chain tables: the swept
    /// carriers always, and a plane whose ring carries edges outside the
    /// analytic uv arms (a spline rim — the reference classifies such
    /// rings through sampled uv polylines too, while the analytic
    /// Line/Circle arms keep their exact paths).
    fn carries(surface: &Surface, body: &Body, face: FaceId) -> bool {
        fast_path::attempt(PathId::SweptRingCarriers, || {
            Some(Self::carries_rule(surface, body, face))
        })
        .unwrap_or(true)
    }

    /// [`Self::carries`]'s rule by carrier kind; without it every face
    /// runs on the chain tables.
    fn carries_rule(surface: &Surface, body: &Body, face: FaceId) -> bool {
        match surface {
            Surface::Extrusion(_) if plane_view(surface).is_some() => false,
            Surface::Extrusion(_) | Surface::Revolution(_) => true,
            // The sphere wall's ring is two meridian halves and two poles:
            // no latitude rims exist to enclose the uv region, so the
            // per-edge ray parity has nothing to count and the chain
            // machinery (the reference classifier's shape) owns the
            // membership.
            Surface::Sphere(_) | Surface::Torus(_) | Surface::Spline(_) | Surface::Offset(_) => {
                true
            }
            // Analytic faces keep the direct line/circle parity path; a
            // ring carrying an arc outside those curves (a spline or conic
            // split boundary) needs the loop-chain winding instead.
            Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) => {
                body.topo().face_loops(face).is_some_and(|loops| {
                    loops.iter().any(|uses| {
                        uses.uses.iter().any(|use_| {
                            body.edge(use_.edge).is_ok_and(|g| {
                                !matches!(g.curve, Curve3::Line(_) | Curve3::Circle(_))
                            })
                        })
                    })
                })
            }
        }
    }

    /// Builds the domain tables when this face needs them, or returns
    /// `None` for analytic faces that keep the direct uv parity path.
    pub fn prepare_for_face(body: &Body, face: FaceId) -> Result<Option<Self>, DomainError> {
        let geometry = body.face(face).map_err(|_| DomainError::Missing)?;
        if !Self::carries(&geometry.surface, body, face) {
            return Ok(None);
        }
        Self::new(body, face).map(Some)
    }

    /// Builds the tables for one swept (extrusion / revolution) face, or
    /// one plane face whose ring rides the chain tables (spline rim).
    pub fn new(body: &Body, face: FaceId) -> Result<Self, DomainError> {
        let geometry = body.face(face).map_err(|_| DomainError::Missing)?;
        let surface = geometry.surface.clone();
        if !Self::carries(&surface, body, face) {
            return Err(DomainError::Unsupported);
        }
        Self::outlined(body, face)
    }

    /// The longitudes a turned face lies between where its outline
    /// passes a pole: beside the meridians alone, those of the two sides of
    /// them cannot be told apart.
    pub(crate) fn longitudes_past_a_pole(body: &Body, face: FaceId) -> Option<(f64, f64)> {
        let surface = &body.face(face).ok()?.surface;
        if !matches!(surface, Surface::Revolution(_)) {
            return None;
        }
        let outline = Self::outlined(body, face).ok()?;
        let passes = outline.chains.iter().flatten().any(|sample| sample.2);
        let (lo, hi) = outline.u_bounds;
        let tau = std::f64::consts::TAU;
        let turns = (lo / tau + 1.0e-9).floor() * tau;
        let within = hi - lo < tau - 1.0e-6;
        (passes && lo.is_finite() && within).then_some((lo - turns, hi - turns))
    }

    fn outlined(body: &Body, face: FaceId) -> Result<Self, DomainError> {
        let geometry = body.face(face).map_err(|_| DomainError::Missing)?;
        let surface = geometry.surface.clone();
        // The periodic axes: a revolution turns the full u circle, an
        // extrusion is u-periodic exactly when its basis curve is closed
        // (the rim-circle wall), and a torus is periodic in both angles.
        // A spline closed on itself is unrolled like them unless the face's own
        // curves tell the sides of its seam apart: a piece of it may run along
        // one side only.
        let told_seam = body.topo().face_loops(face).is_some_and(|loops| {
            loops.iter().any(|loop_| {
                loop_.uses.iter().enumerate().any(|(k, use_)| {
                    loop_.uses[..k].iter().any(|other| other.edge == use_.edge)
                        && body
                            .face_pcurves(face, use_.edge)
                            .any(|pcurve| pcurve.sense.is_some())
                })
            })
        });
        // Between poles there is no rim to carry the unrolling from one side of
        // the seam to the other.
        let sided = !told_seam && seam_reaches_a_pole(body, face, &surface);
        let (period_u, period_v) = match &surface {
            Surface::Spline(_) if sided => (None, None),
            Surface::Spline(s) if !told_seam => (s.u_period(), s.v_period()),
            Surface::Revolution(s) => {
                (Some(std::f64::consts::TAU), closed_carrier_period(&s.basis))
            }
            Surface::Sphere(_) | Surface::Cylinder(_) | Surface::Cone(_) => {
                (Some(std::f64::consts::TAU), None)
            }
            Surface::Extrusion(s) => (closed_carrier_period(&s.basis), None),
            Surface::Torus(_) => (Some(std::f64::consts::TAU), Some(std::f64::consts::TAU)),
            _ => (None, None),
        };
        let loops = body.topo().face_loops(face).ok_or(DomainError::Missing)?;
        let face_tol = geometry.tolerance.max(0.0);
        let mut chains = Vec::with_capacity(loops.len());
        let mut chain_edges = Vec::with_capacity(loops.len());
        let mut chain_tol = Vec::with_capacity(loops.len());
        let mut chain_bounds = Vec::with_capacity(loops.len());
        let mut boundaries = Vec::with_capacity(loops.len());
        let mut boundary_deflection = 0.0f64;
        let mut edges: Vec<(Curve3, (f64, f64))> = Vec::new();
        let mut spans: Vec<Option<ChainSpan>> = Vec::new();
        for uses in loops {
            // The loop-order uv chain, walked in each use's traversal
            // sense (a reversed use descends its edge's range) and
            // unwrapped per use: each use's samples take the whole-period
            // branch nearest the previous use's end, so the two copies of
            // a seam-split ring keep their distinct u branches and the
            // chain closes around the face's real uv window.
            let mut chain: Vec<(f64, f64, bool)> = Vec::new();
            let mut loop_edges: Vec<usize> = Vec::new();
            let mut polyline: Vec<Point3<f64>> = Vec::new();
            let mut walked: Vec<ocad_topo::EdgeId> = Vec::new();
            let mut edge_counts: std::collections::BTreeMap<ocad_topo::EdgeId, usize> =
                std::collections::BTreeMap::new();
            for use_ in &uses.uses {
                *edge_counts.entry(use_.edge).or_default() += 1;
            }
            // A spline closed on itself has no period to unwrap by, and both
            // uses of its seam project onto the same side. The face's own
            // parameter curves tell the two apart.
            let closed_spline = matches!(surface, Surface::Spline(_))
                && uses.uses.iter().any(|use_| {
                    edge_counts.get(&use_.edge).copied().unwrap_or(0) > 1
                        && body
                            .face_pcurves(face, use_.edge)
                            .any(|pcurve| pcurve.sense.is_some())
                });
            let mut pole_run: Option<bool> = None;
            for use_ in &uses.uses {
                let is_seam_cut = edge_counts.get(&use_.edge).copied().unwrap_or(0) > 1;
                let edge_geometry = body.edge(use_.edge).map_err(|_| DomainError::Missing)?;
                if edge_geometry.degenerated {
                    walked.push(use_.edge);
                    pole_run = Some(use_.sense.is_forward());
                    continue;
                }
                let arrived_by = pole_run.take();
                let edge_index = edges.len();
                edges.push((edge_geometry.curve.clone(), edge_geometry.range));
                loop_edges.push(edge_index);
                let forward = use_.sense.is_forward();
                let mut use_chain: Vec<(f64, f64, bool)> = Vec::new();

                // The reference 2D classifier samples each wire at its
                // default 20 points per edge, quadrupled, and uses the
                // resulting polygon deflection as its boundary tolerance. A
                // curve of many pieces can turn within each of them.
                const PER_PIECE: usize = 4;
                let samples = match (&surface, &edge_geometry.curve) {
                    (Surface::Sphere(_), _) => 512usize,
                    (_, Curve3::Spline(curve)) => {
                        (PER_PIECE * curve.controls().len()).clamp(80, 512)
                    }
                    _ => 80usize,
                };
                let own_curve = closed_spline
                    .then(|| body.face_pcurve_for_use(face, use_.edge, use_.sense))
                    .flatten();
                let mut seed_uv: Option<(f64, f64)> = None;
                let mut prev_sample: Option<(f64, Point3<f64>)> = None;
                for k in 0..=samples {
                    let step = k as f64 / samples as f64;
                    let step = if forward { step } else { 1.0 - step };
                    let tt = edge_geometry.range.0
                        + (edge_geometry.range.1 - edge_geometry.range.0) * step;
                    let Ok(sp) = edge_geometry.curve.point(tt) else {
                        continue;
                    };
                    if !is_seam_cut {
                        if let Some((prev_t, prev_p)) = prev_sample {
                            for part in [0.25, 0.5, 0.75] {
                                let between = prev_t + part * (tt - prev_t);
                                let Ok(mid_p) = edge_geometry.curve.point(between) else {
                                    continue;
                                };
                                let ab = sp - prev_p;
                                let len2 = ab.norm_squared();
                                let dev = if len2 <= 1.0e-30 {
                                    (mid_p - prev_p).norm()
                                } else {
                                    let s = ((mid_p - prev_p).dot(&ab) / len2).clamp(0.0, 1.0);
                                    (mid_p - (prev_p + ab * s)).norm()
                                };
                                boundary_deflection = boundary_deflection.max(dev);
                            }
                        }
                        prev_sample = Some((tt, sp));
                        polyline.push(sp);
                    }
                    let stored = own_curve.map(|pcurve| pcurve.curve.point(tt));
                    let (pu, pv) = match stored {
                        Some(uv) => (uv.x, uv.y),
                        None => surface_to_uv_seeded(&surface, sp, seed_uv)?,
                    };
                    seed_uv = Some((pu, pv));
                    let pole = match &surface {
                        Surface::Revolution(s) => {
                            let d = sp - s.origin;
                            let axial = d.dot(&s.dir);
                            (d - s.dir * axial).norm() <= 1.0e-9 * d.norm().max(1.0)
                        }
                        Surface::Sphere(s) => {
                            let d = sp - s.center();
                            let axial = d.dot(&s.z_dir());
                            (d - s.z_dir() * axial).norm() <= 1.0e-9 * s.radius()
                        }
                        Surface::Cone(s) => {
                            let d = sp - s.apex();
                            let axial = d.dot(&s.axis());
                            (d - s.axis() * axial).norm() <= 1.0e-9 * d.norm().max(1.0)
                        }
                        Surface::Torus(s) => {
                            let d = sp - s.center();
                            let axial = d.dot(&s.z_dir());
                            (d - s.z_dir() * axial).norm() <= 1.0e-9 * d.norm().max(1.0)
                        }
                        _ => false,
                    };
                    use_chain.push((pu, pv, pole));
                }
                if sided && let Surface::Spline(spline) = &surface {
                    let (range, _) = spline.domain();
                    if is_seam_cut {
                        walk_seam_side(range, geometry.sense, &mut use_chain);
                    } else {
                        keep_ends_beside(range, &mut use_chain);
                    }
                }
                // Within-use branch: unfold the raw samples
                // sample-to-sample onto one whole-period branch (a
                // near-axis longitude is atan2 noise that flaps between
                // 0 and the period; the nearest-branch walk pins the use
                // to one side). Pole samples carry the running branch.
                let mut branched: Vec<(f64, f64, bool)> = Vec::with_capacity(use_chain.len());
                let mut cur_u: Option<f64> = None;
                let mut cur_v: Option<f64> = None;
                for &(mut pu, mut pv, pole) in &use_chain {
                    if let (Some(last), Some(p)) = (cur_v, period_v) {
                        while pv - last > p / 2.0 {
                            pv -= p;
                        }
                        while last - pv > p / 2.0 {
                            pv += p;
                        }
                    }
                    if pole {
                        branched.push((cur_u.unwrap_or(pu), pv, true));
                        continue;
                    }
                    if let (Some(last), Some(p)) = (cur_u, period_u) {
                        while pu - last > p / 2.0 {
                            pu -= p;
                        }
                        while last - pu > p / 2.0 {
                            pu += p;
                        }
                    }
                    cur_u = Some(pu);
                    cur_v = Some(pv);
                    branched.push((pu, pv, false));
                }
                // Leading pole placeholders inherit the first defined
                // sample's branch (a use that starts on the axis carries
                // no longitude of its own).
                if let Some(first) = branched.iter().position(|s| !s.2) {
                    let inherited = branched[first].0;
                    for sample in &mut branched[..first] {
                        sample.0 = inherited;
                    }
                }
                // Whole-period shift of the whole use so its first
                // evaluable sample continues the chain (nearest branch to
                // the previous use's end; a chain start takes the raw
                // branch). A seam-split ring's second use anchors at a
                // pole (the pole's own longitude is undefined), where the
                // nearest-branch rule has nothing to lean on: it takes the
                // next branch eastward so the two meridian copies close
                // the uv window around the whole period (the reference's
                // two seam pcurves at u and u+2π). A turned face's collapsed
                // pole edge tells which way round the loop goes there, and it
                // matters where a section has cut a notch into one side.
                let pole_anchored = chain.last().is_some_and(|&(_, _, pole)| pole);
                let first_pu = branched
                    .iter()
                    .find(|s| !s.2)
                    .map(|s| s.0)
                    .or_else(|| branched.first().map(|s| s.0));
                if let (Some(p), Some(last), Some(first_pu)) = (period_u, chain.last(), first_pu) {
                    let frac = (last.0 - first_pu) / p;
                    let mut turns = frac.round();
                    if last.2 && (frac - frac.floor() - 0.5).abs() <= 1.0e-6 {
                        // Half-turn tie at a pole: keep the loop's positive
                        // orientation (top boundary runs decreasing u, bottom
                        // boundary increasing u).
                        turns = if last.1 >= 0.0 {
                            frac.floor()
                        } else {
                            frac.ceil()
                        };
                    }
                    if pole_anchored && walked.contains(&use_.edge) {
                        let back = matches!(surface, Surface::Revolution(_) | Surface::Cone(_))
                            && arrived_by == Some(false);
                        turns += if back { -1.0 } else { 1.0 };
                    }
                    // Between two meridians of a turned face the side the face
                    // lies on tells the way round the pole.
                    let turned = matches!(surface, Surface::Revolution(_) | Surface::Torus(_));
                    let apart = (frac - frac.round()).abs() > 1.0e-6;
                    if turned
                        && last.2
                        && apart
                        && let Some(inside) = branched.iter().find(|s| !s.2)
                    {
                        let rise = inside.1 - last.1;
                        let above = rise > period_v.map_or(0.0, |p| (rise / p).round() * p);
                        let turn = turn_at_pole(last.0, first_pu, above, geometry.sense, None);
                        turns = ((last.0 + turn - first_pu) / p).round();
                    }
                    let shift = turns * p;
                    if shift.abs() > 1.0e-9 {
                        for sample in branched.iter_mut() {
                            sample.0 += shift;
                        }
                    }
                }
                let first_pv = branched
                    .iter()
                    .find(|s| !s.2)
                    .map(|s| s.1)
                    .or_else(|| branched.first().map(|s| s.1));
                if let (Some(p), Some(last), Some(first_pv)) = (period_v, chain.last(), first_pv) {
                    let shift = ((last.1 - first_pv) / p).round() * p;
                    if shift.abs() > 1.0e-9 {
                        for sample in branched.iter_mut() {
                            sample.1 += shift;
                        }
                    }
                }
                walked.push(use_.edge);
                use_chain = branched;
                spans.push(
                    (!is_seam_cut && use_chain.len() == samples + 1).then_some(ChainSpan {
                        chain: chains.len(),
                        start: chain.len(),
                        steps: samples,
                        forward,
                    }),
                );
                chain.extend(use_chain);
            }
            let mut deflection_u = 0.0f64;
            let mut deflection_v = 0.0f64;
            for i in 1..chain.len().saturating_sub(1) {
                let p0 = chain[i - 1];
                let p1 = chain[i];
                let p2 = chain[i + 1];
                let dx = p2.0 - p0.0;
                let dy = p2.1 - p0.1;
                let len2 = dx * dx + dy * dy;
                if len2 <= 1.0e-30 {
                    continue;
                }
                let s = ((p1.0 - p0.0) * dx + (p1.1 - p0.1) * dy) / len2;
                deflection_u = deflection_u.max((p0.0 + s * dx - p1.0).abs());
                deflection_v = deflection_v.max((p0.1 + s * dy - p1.1).abs());
            }
            let mut cu_lo = f64::INFINITY;
            let mut cu_hi = f64::NEG_INFINITY;
            let mut cv_lo = f64::INFINITY;
            let mut cv_hi = f64::NEG_INFINITY;
            for &(pu, pv, _) in &chain {
                if pu.is_finite() {
                    cu_lo = cu_lo.min(pu);
                    cu_hi = cu_hi.max(pu);
                }
                if pv.is_finite() {
                    cv_lo = cv_lo.min(pv);
                    cv_hi = cv_hi.max(pv);
                }
            }
            chains.push(chain);
            chain_edges.push(loop_edges);
            chain_tol.push((deflection_u.max(face_tol), deflection_v.max(face_tol)));
            chain_bounds.push(((cu_lo, cu_hi), (cv_lo, cv_hi)));
            boundaries.push(polyline);
        }
        let mut u_lo = f64::INFINITY;
        let mut u_hi = f64::NEG_INFINITY;
        let mut v_lo = f64::INFINITY;
        let mut v_hi = f64::NEG_INFINITY;
        for chain in &chains {
            for &(u, v, _) in chain {
                if u.is_finite() {
                    u_lo = u_lo.min(u);
                    u_hi = u_hi.max(u);
                }
                if v.is_finite() {
                    v_lo = v_lo.min(v);
                    v_hi = v_hi.max(v);
                }
            }
        }
        let u_bounds = if u_lo.is_finite() && u_hi.is_finite() && u_hi > u_lo {
            (u_lo, u_hi)
        } else {
            (f64::NEG_INFINITY, f64::INFINITY)
        };
        let v_bounds = if v_lo.is_finite() && v_hi.is_finite() && v_hi > v_lo {
            (v_lo, v_hi)
        } else {
            (f64::NEG_INFINITY, f64::INFINITY)
        };
        let boundary_boxes = boundaries
            .iter()
            .map(|polyline| {
                let lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
                let hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
                polyline
                    .iter()
                    .fold((lo, hi), |(lo, hi), p| (lo.inf(p), hi.sup(p)))
            })
            .collect();
        Ok(Self {
            surface,
            sense: geometry.sense,
            period_u,
            period_v,
            told_seam: sided || told_seam && matches!(geometry.surface, Surface::Spline(_)),
            chains,
            chain_edges,
            chain_tol,
            chain_bounds,
            boundaries,
            boundary_boxes,
            boundary_deflection,
            edges,
            spans,
            u_bounds,
            v_bounds,
        })
    }

    /// The face's parameter window spanned by its boundary loops: the
    /// finite carrier bounds the face actually occupies when the carrier
    /// itself is unbounded (a line basis for a revolution).
    pub fn parameter_bounds(&self) -> ((f64, f64), (f64, f64)) {
        (self.u_bounds, self.v_bounds)
    }

    fn query_for_chain(&self, chain_index: usize, u: f64, v: f64) -> (f64, f64) {
        let ((umin, umax), (vmin, vmax)) = self.chain_bounds[chain_index];
        let mut query_u = u;
        if let Some(p) = self.period_u {
            let turns = ((query_u - umin) / p + 1.0e-9).floor();
            query_u -= turns * p;
            if umax - umin >= p - 1.0e-6 {
                let edge = 1.0e-9 * p;
                if query_u - umin <= edge {
                    query_u = umin + edge;
                } else if umax - query_u <= edge {
                    query_u = umax - edge;
                }
            }
        }
        let mut query_v = v;
        if let Some(p) = self.period_v {
            let turns = ((query_v - vmin) / p + 1.0e-9).floor();
            query_v -= turns * p;
            if vmax - vmin >= p - 1.0e-6 {
                let edge = 1.0e-9 * p;
                if query_v - vmin <= edge {
                    query_v = vmin + edge;
                } else if vmax - query_v <= edge {
                    query_v = vmax - edge;
                }
            }
        }
        if self.told_seam {
            // A point of the seam lies on the outline of the parameters but
            // inside the face.
            let inset = |x: f64, lo: f64, hi: f64| {
                let edge = 1.0e-9 * (hi - lo);
                if (lo - edge..=hi + edge).contains(&x) {
                    x.clamp(lo + edge, hi - edge)
                } else {
                    x
                }
            };
            query_u = inset(query_u, umin, umax);
            query_v = inset(query_v, vmin, vmax);
        }
        (query_u, query_v)
    }

    /// Exact parity of one loop along a probing ray `(qu, qv) + s * dir`.
    /// Returns `None` when the ray grazes a boundary sample or runs along
    /// an edge (the direction is ambiguous and the caller retries), and
    /// `Some(inside)` otherwise. Mirrors the reference face classifier's
    /// line/edge intersection: the ray line's signed offset is sampled
    /// along each curve and every sign change is bisected to the crossing.
    fn exact_loop_inside_dir(
        &self,
        loop_index: usize,
        qu: f64,
        qv: f64,
        dir: (f64, f64),
    ) -> Option<bool> {
        let dnorm = dir.0.hypot(dir.1);
        if dnorm <= 1.0e-12 {
            return None;
        }
        let mut crossings = 0usize;
        const STEPS: usize = 64;
        for &edge_index in &self.chain_edges[loop_index] {
            let (curve, range) = &self.edges[edge_index];
            let (mut t0, mut t1) = *range;
            if t0 > t1 {
                std::mem::swap(&mut t0, &mut t1);
            }
            if t1 - t0 <= 1.0e-12 {
                continue;
            }
            let point_at = |tt: f64, seed: Option<(f64, f64)>| -> Option<(f64, f64)> {
                let p = curve.point(tt).ok()?;
                surface_to_uv_seeded(&self.surface, p, seed).ok()
            };
            let mut prev_t = t0;
            let mut prev_uv = point_at(prev_t, None)?;
            let signed = |uv: (f64, f64)| -> f64 { dir.0 * (uv.1 - qv) - dir.1 * (uv.0 - qu) };
            let ambiguous = |uv: (f64, f64)| -> bool {
                let len = (uv.0 - qu).hypot(uv.1 - qv).max(1.0);
                signed(uv).abs() <= 1.0e-11 * dnorm * len
            };
            for k in 1..=STEPS {
                let t = if k == STEPS {
                    t1
                } else {
                    t0 + (t1 - t0) * (k as f64) / (STEPS as f64)
                };
                let uv = point_at(t, Some(prev_uv))?;
                let s0 = signed(prev_uv);
                let s1 = signed(uv);
                if ambiguous(prev_uv) || ambiguous(uv) {
                    return None;
                }
                if (s0 < 0.0) != (s1 < 0.0) {
                    let mut a = prev_t;
                    let mut b = t;
                    let fa = s0;
                    for _ in 0..48 {
                        let m = 0.5 * (a + b);
                        let uvm = point_at(m, Some(prev_uv))?;
                        let sm = signed(uvm);
                        if (sm < 0.0) == (fa < 0.0) {
                            a = m;
                        } else {
                            b = m;
                        }
                        if (b - a).abs() <= 1.0e-12 * (1.0 + t.abs()) {
                            break;
                        }
                    }
                    let root = 0.5 * (a + b);
                    let root_uv = point_at(root, Some(prev_uv))?;
                    let along = dir.0 * (root_uv.0 - qu) + dir.1 * (root_uv.1 - qv);
                    if along > 0.0 {
                        crossings += 1;
                    }
                }
                prev_t = t;
                prev_uv = uv;
            }
        }
        Some(crossings % 2 == 1)
    }

    /// Exact face classification with the reference classifier's probing
    /// ray ladder: the axis rays first, then rays aimed at interior points
    /// of the boundary chain (the reference's boundary sampling points).
    /// A direction that grazes a boundary sample or curve is skipped.
    fn exact_ray_classify(&self, u: f64, v: f64) -> Option<bool> {
        if self.period_u.is_some() || self.period_v.is_some() || self.told_seam {
            return None;
        }
        let mut directions: Vec<(f64, f64)> = vec![(1.0, 0.0), (0.0, 1.0)];
        for chain in &self.chains {
            if chain.len() < 3 {
                continue;
            }
            let n = chain.len();
            for fraction in [0.123f64, 0.3341, 0.5452] {
                let position = ((n - 1) as f64) * fraction + 0.37;
                let index = (position.floor() as usize).min(n - 2);
                let local = (position - index as f64).clamp(0.05, 0.95);
                let a = chain[index];
                let b = chain[index + 1];
                let point = (a.0 + (b.0 - a.0) * local, a.1 + (b.1 - a.1) * local);
                directions.push((point.0 - u, point.1 - v));
            }
        }
        for dir in directions {
            let mut inside_count = 0usize;
            let mut clean = true;
            for loop_index in 0..self.chains.len() {
                if self.chain_edges[loop_index].is_empty() {
                    continue;
                }
                match self.exact_loop_inside_dir(loop_index, u, v, dir) {
                    Some(inside) => {
                        if inside {
                            inside_count += 1;
                        }
                    }
                    None => {
                        clean = false;
                        break;
                    }
                }
            }
            if clean {
                return Some(inside_count % 2 == 1);
            }
        }
        None
    }

    /// One probing ray from the query: parity of crossings with every
    /// loop chain, or `None` when the ray is ambiguous (through a vertex or
    /// collinear with a boundary segment). Mirrors the reference's periodic
    /// classifier fallback (boundary probing directions + the 2D ray
    /// intersection classifier).
    fn ray_parity(&self, u: f64, v: f64, direction: (f64, f64)) -> Option<bool> {
        let eps = 1.0e-11;
        let mut inside_loops = 0usize;
        for (chain_index, chain) in self.chains.iter().enumerate() {
            if chain.len() < 3 {
                continue;
            }
            let (qu, qv) = self.query_for_chain(chain_index, u, v);
            let n = chain.len();
            let closed = (chain[0].0 - chain[n - 1].0).abs() <= 1.0e-12
                && (chain[0].1 - chain[n - 1].1).abs() <= 1.0e-12;
            let segments = if closed { n - 1 } else { n };
            let mut crossings = 0usize;
            for i in 0..segments {
                let p0 = chain[i];
                let p1 = chain[(i + 1) % n];
                let ax = p0.0 - qu;
                let ay = p0.1 - qv;
                let ex = p1.0 - p0.0;
                let ey = p1.1 - p0.1;
                let scale = (ex * ex + ey * ey)
                    .sqrt()
                    .max(direction.0.hypot(direction.1));
                let edge_tol = eps * scale.max(1.0);
                let cross_d_a = direction.0 * ay - direction.1 * ax;
                let cross_de = direction.0 * ey - direction.1 * ex;
                if cross_de.abs() <= edge_tol {
                    if cross_d_a.abs() <= edge_tol {
                        return None;
                    }
                    continue;
                }
                // q + s*d = p0 + t*(p1-p0)
                let s = (ax * ey - ay * ex) / cross_de;
                let t = (ax * direction.1 - ay * direction.0) / cross_de;
                if t.abs() <= 1.0e-9 || (t - 1.0).abs() <= 1.0e-9 {
                    return None;
                }
                if s > 0.0 && t > 0.0 && t < 1.0 {
                    crossings += 1;
                }
            }
            if crossings % 2 == 1 {
                inside_loops += 1;
            }
        }
        Some(inside_loops % 2 == 1)
    }

    fn exact_periodic_inside(&self, u: f64, v: f64) -> Option<bool> {
        let mut directions: Vec<(f64, f64)> = Vec::new();
        for (chain_index, chain) in self.chains.iter().enumerate() {
            if chain.len() < 3 {
                continue;
            }
            let (qu, qv) = self.query_for_chain(chain_index, u, v);
            let n = chain.len();
            for fraction in [0.123f64, 0.3341, 0.5452] {
                // Probe an interior point of a chain segment (the
                // reference probes an interior pcurve parameter), so the
                // ray is not deliberately aimed at a sampled vertex.
                let position = ((n - 1) as f64) * fraction + 0.37;
                let index = (position.floor() as usize).min(n - 2);
                let local = (position - index as f64).clamp(0.05, 0.95);
                let a = chain[index];
                let b = chain[index + 1];
                let point = (a.0 + (b.0 - a.0) * local, a.1 + (b.1 - a.1) * local);
                directions.push((point.0 - qu, point.1 - qv));
            }
        }
        directions.push((1.0, 0.0));
        directions.push((0.0, 1.0));
        for direction in directions {
            let norm = direction.0.hypot(direction.1);
            if norm <= 1.0e-12 {
                continue;
            }
            let unit = (direction.0 / norm, direction.1 / norm);
            if let Some(inside) = self.ray_parity(u, v, unit) {
                return Some(inside);
            }
        }
        None
    }

    fn winding_side(&self, u: f64, v: f64) -> DomainSide {
        let mut crossings = 0usize;
        for (chain_index, chain) in self.chains.iter().enumerate() {
            if chain.is_empty() {
                continue;
            }
            let unwrapped: Vec<(f64, f64)> = chain.iter().map(|s| (s.0, s.1)).collect();
            let (query_u, query_v) = self.query_for_chain(chain_index, u, v);
            let mut total = 0.0f64;
            let mut pairs: Vec<((f64, f64), (f64, f64))> =
                unwrapped.windows(2).map(|w| (w[0], w[1])).collect();
            if let (Some(last), Some(first)) = (unwrapped.last(), unwrapped.first()) {
                pairs.push((*last, *first));
            }
            for (pair_a, pair_b) in &pairs {
                let (qu, qp_v) = *pair_a;
                let (pu, pv) = *pair_b;
                let a0 = ocad_math::deterministic::atan2(qp_v - query_v, qu - query_u);
                let a1 = ocad_math::deterministic::atan2(pv - query_v, pu - query_u);
                let mut d = a1 - a0;
                while d > std::f64::consts::PI {
                    d -= std::f64::consts::TAU;
                }
                while d < -std::f64::consts::PI {
                    d += std::f64::consts::TAU;
                }
                total += d;
            }
            crossings += (total.abs() > std::f64::consts::PI) as usize;
        }
        if crossings % 2 == 1 {
            DomainSide::Inside
        } else {
            DomainSide::Outside
        }
    }

    /// The side of a point as near to an edge as the edge's chords are.
    /// Moved by what separates chord from edge at its foot, the point lies
    /// by the chord as it did by the edge, and the chain can tell its side.
    fn side_by_edge(&self, index: usize, at: f64, uv: (f64, f64)) -> Option<bool> {
        let span = self.spans[index]?;
        let (curve, range) = &self.edges[index];
        let along = (at - range.0) / (range.1 - range.0);
        let along = if span.forward { along } else { 1.0 - along };
        let place = (along * span.steps as f64).clamp(0.0, span.steps as f64);
        let k = (place.floor() as usize).min(span.steps - 1);
        let f = place - k as f64;
        let chain = &self.chains[span.chain];
        let (a, b) = (chain[span.start + k], chain[span.start + k + 1]);
        if a.2 || b.2 {
            return None;
        }
        let chord = (a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f);
        let foot = surface_to_uv_seeded(&self.surface, curve.point(at).ok()?, Some(chord)).ok()?;
        let apart = |x: f64, period: Option<f64>| match period {
            Some(p) => x - (x / p).round() * p,
            None => x,
        };
        let shift = (
            apart(chord.0 - foot.0, self.period_u),
            apart(chord.1 - foot.1, self.period_v),
        );
        let crossed = (0..self.chains.len())
            .filter(|&index| {
                let (u, v) = if index == span.chain {
                    (uv.0 + shift.0, uv.1 + shift.1)
                } else {
                    uv
                };
                let (qu, qv) = self.query_for_chain(index, u, v);
                polygon_ray_inside(&self.chains[index], qu, qv)
            })
            .count();
        Some(crossed % 2 == 1)
    }

    /// The face's domain side at the surface point `(u, v)`.
    pub fn classify(&self, u: f64, v: f64, t: &Tolerances) -> Result<DomainSide, DomainError> {
        // Boundary proximity first: both the metric 3D distance and the
        // parameter-space distance the reference 2D classifier applies
        // with the face tolerance in UV units.
        let world = match uv_to_surface_point(&self.surface, u, v) {
            Ok(world) => world,
            // A parameter outside the carrier's domain: the query sits on
            // the extension of the surface, where no face lies.
            Err(DomainError::Missing) => return Ok(DomainSide::Outside),
            Err(e) => return Err(e),
        };
        // A loop whose samples' box lies beyond the boundary band cannot
        // bring the distance within it: of a plate's hundreds of holes,
        // only those around the query are measured.
        let band = t.linear + self.boundary_deflection;
        let mut poly_min = f64::INFINITY;
        for (polyline, (lo, hi)) in self.boundaries.iter().zip(&self.boundary_boxes) {
            let gap = (lo - world).sup(&(world - hi)).sup(&Vector3::zeros());
            if gap.norm() > band {
                continue;
            }
            let mut best = f64::INFINITY;
            let mut prev: Option<Point3<f64>> = None;
            for p in polyline {
                best = best.min((p - world).norm());
                if let Some(q) = prev {
                    let ab = p - q;
                    let s = ((world - q).dot(&ab) / ab.norm_squared().max(1.0e-30)).clamp(0.0, 1.0);
                    best = best.min((q + ab * s - world).norm());
                }
                prev = Some(*p);
            }
            poly_min = poly_min.min(best);
        }
        if poly_min <= t.linear {
            return Ok(DomainSide::OnBoundary);
        }
        // The sampled polylines carry chord sagitta on curved rims; when a
        // query lands within that coarse band, confirm the boundary
        // distance against the exact carrier curves.
        if poly_min <= t.linear + self.boundary_deflection {
            let mut nearest: Option<(f64, usize, f64)> = None;
            for (index, (curve, range)) in self.edges.iter().enumerate() {
                if let Ok((at, dist)) =
                    ocad_geom::project::curve_closest_point(curve, *range, world)
                {
                    if dist <= t.linear {
                        return Ok(DomainSide::OnBoundary);
                    }
                    if self.spans[index].is_some() && nearest.is_none_or(|(best, ..)| dist < best) {
                        nearest = Some((dist, index, at));
                    }
                }
            }
            if !matches!(self.surface, Surface::Sphere(_))
                && let Some((_, index, at)) = nearest
                && let Some(inside) = self.side_by_edge(index, at, (u, v))
            {
                return Ok(if inside {
                    DomainSide::Inside
                } else {
                    DomainSide::Outside
                });
            }
        }
        if let Surface::Sphere(sphere) = &self.surface {
            return Ok(self.classify_sphere(sphere, world));
        }
        let mut crossings = 0usize;
        let mut uncertain = false;
        for chain_index in 0..self.chains.len() {
            let chain = &self.chains[chain_index];
            if chain.len() < 3 {
                continue;
            }
            let (qu, qv) = self.query_for_chain(chain_index, u, v);
            let (tol_u, tol_v) = self.chain_tol[chain_index];
            // The polygon test's own box rejection, read from the stored
            // bounds instead of a pass over the chain.
            let ((umin, umax), (vmin, vmax)) = self.chain_bounds[chain_index];
            if qu < umin - tol_u || qu > umax + tol_u || qv < vmin - tol_v || qv > vmax + tol_v {
                continue;
            }
            match polygon_relation(chain, qu, qv, tol_u, tol_v) {
                PolygonSide::Inside => crossings += 1,
                PolygonSide::Outside => {}
                PolygonSide::Uncertain => {
                    uncertain = true;
                    break;
                }
            }
        }
        if uncertain {
            if let Some(inside) = self.exact_ray_classify(u, v) {
                return Ok(if inside {
                    DomainSide::Inside
                } else {
                    DomainSide::Outside
                });
            }
            if let Some(inside) = self.exact_periodic_inside(u, v) {
                return Ok(if inside {
                    DomainSide::Inside
                } else {
                    DomainSide::Outside
                });
            }
            return Ok(self.winding_side(u, v));
        }
        Ok(if crossings % 2 == 1 {
            DomainSide::Inside
        } else {
            DomainSide::Outside
        })
    }
}

impl SweptFaceDomain {
    /// Sphere membership from the 3D boundary loops: the seam-split
    /// periodic chains lose branch continuity at poles when the body keeps
    /// no pcurves, while the 3D boundary curves themselves are closed and
    /// branch-free. Each loop is projected stereographically from a pole
    /// away from the boundary; its oriented winding decides the loop's
    /// left side, and the face interior lies to the left of all its loops.
    fn classify_sphere(&self, sphere: &ocad_geom::Sphere, query: Point3<f64>) -> DomainSide {
        let center = sphere.center();
        let radius = sphere.radius();
        let q = (query - center) / radius;
        let face_normal = if self.sense { q } else { -q };
        let candidates = [
            -q,
            sphere.x_dir(),
            -sphere.x_dir(),
            sphere.y_dir(),
            -sphere.y_dir(),
            sphere.z_dir(),
            -sphere.z_dir(),
        ];
        let mut pole = -q;
        let mut best_margin = f64::NEG_INFINITY;
        for candidate in candidates {
            let len = candidate.norm();
            if len <= 1.0e-12 {
                continue;
            }
            let s = candidate / len;
            if s.dot(&q) > 0.9 || 1.0 - q.dot(&s) <= 0.1 {
                continue;
            }
            let mut margin = 2.0f64;
            for polyline in &self.boundaries {
                for p in polyline {
                    let pr = (p - center) / radius;
                    margin = margin.min(1.0 - pr.dot(&s));
                }
            }
            if margin > best_margin {
                best_margin = margin;
                pole = s;
            }
        }
        let helper = if pole.x.abs() < 0.9 {
            Vector3::x()
        } else {
            Vector3::y()
        };
        let e1 = pole.cross(&helper);
        let e1 = match e1.try_normalize(1.0e-12) {
            Some(v) => v,
            None => return DomainSide::Outside,
        };
        let e2 = pole.cross(&e1);
        let project = |p_rel: Vector3<f64>| -> Option<(f64, f64)> {
            let denom = 1.0 - p_rel.dot(&pole);
            (denom > 1.0e-12).then(|| (p_rel.dot(&e1) / denom, p_rel.dot(&e2) / denom))
        };
        let tangent_helper = if face_normal.x.abs() < 0.9 {
            Vector3::x()
        } else {
            Vector3::y()
        };
        let Some(t1) = face_normal.cross(&tangent_helper).try_normalize(1.0e-12) else {
            return DomainSide::Outside;
        };
        let t2 = face_normal.cross(&t1);
        let denom_q = 1.0 - q.dot(&pole);
        let df = |v: Vector3<f64>| -> (f64, f64) {
            let inv = denom_q * denom_q;
            let scale = denom_q;
            (
                ((v.dot(&e1)) * scale + q.dot(&e1) * v.dot(&pole)) / inv,
                ((v.dot(&e2)) * scale + q.dot(&e2) * v.dot(&pole)) / inv,
            )
        };
        let d1 = df(t1);
        let d2 = df(t2);
        let orient = d1.0 * d2.1 - d1.1 * d2.0;
        if orient.abs() <= 1.0e-14 {
            return DomainSide::Outside;
        }
        let Some(q_plane) = project(q) else {
            return DomainSide::Outside;
        };
        for polyline in &self.boundaries {
            let points: Vec<(f64, f64)> = polyline
                .iter()
                .filter_map(|p| project((p - center) / radius))
                .collect();
            if points.len() < 2 {
                continue;
            }
            let mut area2 = 0.0f64;
            let mut total = 0.0f64;
            for i in 0..points.len() {
                let a = points[i];
                let b = points[(i + 1) % points.len()];
                area2 += a.0 * b.1 - b.0 * a.1;
                let a0 = ocad_math::deterministic::atan2(a.1 - q_plane.1, a.0 - q_plane.0);
                let a1 = ocad_math::deterministic::atan2(b.1 - q_plane.1, b.0 - q_plane.0);
                let mut d = a1 - a0;
                while d > std::f64::consts::PI {
                    d -= std::f64::consts::TAU;
                }
                while d < -std::f64::consts::PI {
                    d += std::f64::consts::TAU;
                }
                total += d;
            }
            if area2.abs() <= 1.0e-14 {
                continue;
            }
            let winding = (total / std::f64::consts::TAU).round();
            let area_sign = area2.signum();
            let interior = winding * area_sign > 0.5;
            let plane_left = if area_sign > 0.0 { interior } else { !interior };
            let sphere_left = if orient > 0.0 {
                plane_left
            } else {
                !plane_left
            };
            if !sphere_left {
                return DomainSide::Outside;
            }
        }
        DomainSide::Inside
    }
}

/// Whether an arc about the axis, from `start` on over `sweep`, holds the
/// longitude `u`. Its end toward smaller longitudes counts and the other does
/// not, whichever way the arc runs: a ray through the vertex two arcs of one
/// rim share crosses the rim once.
fn spans_longitude((start, sweep): (f64, f64), u: f64, t: &Tolerances) -> bool {
    let tau = std::f64::consts::TAU;
    let span = sweep.abs();
    let mut along = (u - start.min(start + sweep)).rem_euclid(tau);
    if tau - along <= t.angular {
        along = 0.0;
    }
    span >= tau - t.angular || span - along > t.angular
}

/// Counts the crossings of the domain ray (horizontal +u on planes,
/// vertical +v on cylinder walls) with one edge's uv image. All membership
/// tests run against the piece's own uv endpoints — computed here from the
/// curve range and the face surface — never against mixed frames.
#[allow(clippy::too_many_lines)]
pub fn count_ray_crossing(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
    u: f64,
    v: f64,
    t: &Tolerances,
) -> Result<usize, DomainError> {
    let planar = canonical_surface(surface);
    let surface = planar.as_ref().unwrap_or(surface);
    let straight = canonical_curve(curve);
    let curve = straight.as_ref().unwrap_or(curve);
    // The piece's uv endpoints (for planes these are exact; for cylinder
    // walls the u values are wrapped angles, compared with angle_diff).
    let (a, b) = {
        let p0 = curve.point(range.0).map_err(|_| DomainError::Missing)?;
        let p1 = curve.point(range.1).map_err(|_| DomainError::Missing)?;
        (surface_to_uv(surface, p0)?, surface_to_uv(surface, p1)?)
    };
    match surface {
        Surface::Plane(_) => {
            let tau = std::f64::consts::TAU;
            // Horizontal (+u) ray against a uv line segment or arc.
            if let Curve3::Circle(c) = curve {
                let (uc, vc) = surface_to_uv(surface, c.center())?;
                let r = c.radius();
                // Arc membership in the uv frame: angles of the endpoints
                // and of each candidate, in the arc's traversal direction.
                let winding = if c.normal().dot(&surface_param_normal(surface)) >= 0.0 {
                    1.0
                } else {
                    -1.0
                };
                let a0 = ocad_math::deterministic::atan2(a.1 - vc, a.0 - uc);
                let a1 = ocad_math::deterministic::atan2(b.1 - vc, b.0 - uc);
                let mut span = (a1 - a0) * winding;
                span = span.rem_euclid(tau);
                if span <= t.angular || (span - tau).abs() <= t.angular {
                    span = tau; // full circle (endpoints coincide within tolerance)
                }
                // The ray runs at the line pieces' level, a tolerance above
                // the query: a vertex on the query's level then lies below
                // the ray for every piece alike. An arc ending there tangent
                // to the ray (a fillet's quarter meeting a straight side)
                // crosses the raised ray once; at the query's own level its
                // double root sat on the arc's end and was lost.
                let dv = v + t.linear.max(1.0e-12) - vc;
                if dv.abs() > r + t.linear {
                    return Ok(0);
                }
                // A tangent ray meets the circle in two coincident roots,
                // which the arc-membership loop counts as an even pair.
                let du = (r * r - dv * dv).max(0.0).sqrt();
                let mut count = 0;
                for cand in [uc + du, uc - du] {
                    let ac = ocad_math::deterministic::atan2(dv, cand - uc);
                    let mut off = (ac - a0) * winding;
                    off = off.rem_euclid(tau);
                    // Half-open membership, the arc twin of the line
                    // branch's straddle rule: the traversal start counts,
                    // the end does not, so a vertex shared with the next
                    // piece is counted exactly once.
                    let on_start = off <= t.angular || (tau - off) <= t.angular;
                    let in_span = off < span - t.angular;
                    if (on_start || in_span) && cand > u + t.linear {
                        count += 1;
                    }
                }
                return Ok(count);
            }
            // Line piece: half-open straddle rule with the tolerance band
            // absorbing endpoint roundoff at a ray lying on a vertex level.
            if matches!(curve, Curve3::Line(_)) {
                let h = v + t.linear.max(1.0e-12);
                if (a.1 > h) != (b.1 > h) {
                    let s = (v - a.1) / (b.1 - a.1);
                    let u_hit = a.0 + s * (b.0 - a.0);
                    if u_hit > u { Ok(1) } else { Ok(0) }
                } else {
                    Ok(0)
                }
            } else {
                count_ray_crossing_sampled(surface, curve, range, u, v)
            }
        }
        Surface::Cylinder(s) => {
            // Vertical (+v) ray.
            if let Curve3::Circle(c) = curve {
                // Iso-v latitude arc: uv image is a horizontal segment.
                let (_, vc) = surface_to_uv(surface, c.center())?;
                if vc > v + t.linear && spans_longitude(arc_wall_extent(s, c, range), u, t) {
                    Ok(1)
                } else {
                    Ok(0)
                }
            } else if matches!(curve, Curve3::Line(_)) {
                // Iso-u ruling: a vertical ray crosses only through grazing.
                let ue = a.0;
                let du = angle_diff(u, ue).abs();
                if du <= t.angular {
                    return Err(DomainError::Unsupported); // ray along the ruling
                }
                Ok(0)
            } else {
                count_ray_crossing_sampled(surface, curve, range, u, v)
            }
        }
        Surface::Cone(_) | Surface::Sphere(_) => {
            // Revolution walls share the cylinder wall's uv topology:
            // latitude rims (horizontal uv segments), meridian arcs and
            // rulings (iso-u verticals).
            let axis = match surface {
                Surface::Cone(cs) => cs.axis(),
                Surface::Sphere(ss) => ss.z_dir(),
                _ => return Err(DomainError::Unsupported),
            };
            if let Curve3::Circle(c) = curve {
                if c.normal().dot(&axis).abs() <= t.angular {
                    // Meridian arc: a vertical uv segment crosses a
                    // vertical ray only through grazing. The arc's
                    // longitude reads at the range midpoint (the pole
                    // endpoints carry atan2 noise).
                    let t_mid = 0.5 * (range.0 + range.1);
                    let (ue, _) = surface_to_uv(surface, c.point(t_mid))?;
                    if angle_diff(u, ue).abs() <= t.angular {
                        return Err(DomainError::Unsupported);
                    }
                    return Ok(0);
                }
                let (_, vc) = surface_to_uv(surface, c.point(0.5 * (range.0 + range.1)))?;
                // The ray on a cone runs away from its apex, where a wall ends
                // with no edge to cross.
                let away = if matches!(surface, Surface::Cone(_)) && v < 0.0 {
                    v - vc
                } else {
                    vc - v
                };
                if away > t.linear && spans_longitude(arc_extent(surface, c, range), u, t) {
                    Ok(1)
                } else {
                    Ok(0)
                }
            } else if matches!(curve, Curve3::Line(_)) {
                let _ = line_uv_span(surface, curve, range, t)?;
                Ok(0)
            } else {
                count_ray_crossing_sampled(surface, curve, range, u, v)
            }
        }
        _ => count_ray_crossing_sampled(surface, curve, range, u, v),
    }
}

/// The generic ray-crossing arm: the edge's uv polyline sampled through
/// `surface_to_uv`, half-open straddle of the +v ray. The boundary gate
/// ran before the crosser (metric-honest 3D distance), so grazing samples
/// here are genuine geometry. A periodic u axis wraps the raw samples at
/// the seam; the chain unwraps whole periods sample-to-sample, anchored at
/// the sample nearest the query so the +v comparison runs on the query's
/// own branch.
fn count_ray_crossing_sampled(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
    u: f64,
    v: f64,
) -> Result<usize, DomainError> {
    const SAMPLES: usize = 32;
    let (u_period, _) = crate::projection::surface_periods(surface);
    let period = (u_period > 0.0).then_some(u_period);
    // Raw samples first, then rotate to the query-nearest anchor
    // and unwrap the chain.
    let mut raw: Vec<(f64, f64)> = Vec::with_capacity(SAMPLES + 1);
    for k in 0..=SAMPLES {
        let tt = crate::projection::parameter_at(range, k, SAMPLES);
        let Ok(sp) = curve.point(tt) else {
            continue;
        };
        raw.push(surface_to_uv(surface, sp)?);
    }
    if raw.is_empty() {
        return Ok(0);
    }
    let anchor = raw
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            let da = (a.0 - u).abs();
            let db = (b.0 - u).abs();
            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(i, _)| i)
        .unwrap_or(0);
    let mut chain: Vec<(f64, f64)> = Vec::with_capacity(raw.len());
    for k in 0..raw.len() {
        let (mut pu, pv) = raw[(anchor + k) % raw.len()];
        if let Some(p) = period {
            if let Some(last) = chain.last() {
                while pu - last.0 > std::f64::consts::PI {
                    pu -= p;
                }
                while last.0 - pu > std::f64::consts::PI {
                    pu += p;
                }
            }
        }
        chain.push((pu, pv));
    }
    let mut count = 0usize;
    for pair in chain.windows(2) {
        let (qu, qv) = pair[0];
        let (pu, pv) = pair[1];
        if (qv > v) != (pv > v) {
            let s = (v - qv) / (pv - qv);
            let u_hit = qu + s * (pu - qu);
            if u_hit > u {
                count += 1;
            }
        }
    }
    Ok(count)
}

/// The `du x dv` direction of a supported surface's parametrization.
fn surface_param_normal(surface: &Surface) -> Vector3<f64> {
    match surface {
        Surface::Plane(s) => s.normal(),
        Surface::Cylinder(s) => s.x_dir().cross(&s.y_dir()),
        Surface::Cone(s) => s.x_dir().cross(&s.y_dir()),
        Surface::Sphere(s) => s.x_dir().cross(&s.y_dir()),
        Surface::Torus(s) => s.z_dir(),
        _ => Vector3::new(0.0, 0.0, 1.0),
    }
}

/// The angular extent of a latitude arc on a revolution wall as
/// `(start_u, signed_sweep)` (the wall-generic form of the cylinder
/// helper).
fn arc_extent(surface: &Surface, c: &ocad_geom::Circle3, range: (f64, f64)) -> (f64, f64) {
    // The parameter's u direction follows the surface frame's x/y pair,
    // which need not agree with the axis vector (an indirect frame
    // reverses it).
    let winding = if c.normal().dot(&surface_param_normal(surface)) >= 0.0 {
        1.0
    } else {
        -1.0
    };
    let start_u = surface_to_uv(surface, c.point(range.0))
        .map(|(u, _)| u)
        .unwrap_or(range.0);
    let span = (range.1 - range.0) * winding;
    (start_u, span)
}

/// Signed uv area of one loop, in the face's own (u, v) coordinates.
/// Exact for the shapes the spike produces: on planes, straight loops and
/// circle-arc loops (exact circular-segment corrections); on cylinder
/// walls, rectangle loops of rulings and latitude arcs with the angular
/// coordinate *unwrapped* along the traversal (so a loop crossing the
/// u = 2pi seam yields its true rectangle area, not a wrapped sliver).
pub fn loop_uv_signed_area(
    body: &Body,
    face: FaceId,
    loop_index: usize,
) -> Result<f64, DomainError> {
    let geometry = body.face(face).map_err(|_| DomainError::Missing)?;
    let loops = body.topo().face_loops(face).ok_or(DomainError::Missing)?;
    let uses: &[EdgeUse] = loops
        .get(loop_index)
        .map(|l| l.uses.as_slice())
        .ok_or(DomainError::Missing)?;
    let canonical = canonical_surface(&geometry.surface);
    let surface = canonical.as_ref().unwrap_or(&geometry.surface);
    // Plane branch: plain wrapped coordinates are exact (orthonormal uv).
    if let Some(plane) = plane_view(surface) {
        let mut twice_area = 0.0;
        for use_ in uses {
            let edge_geometry = body.edge(use_.edge).map_err(|_| DomainError::Missing)?;
            if matches!(
                edge_geometry.curve,
                Curve3::Spline(_) | Curve3::Trimmed(_) | Curve3::Offset(_)
            ) {
                twice_area += planar_numeric_arc_twice_area(
                    &edge_geometry.curve,
                    edge_geometry.range,
                    use_.sense.is_forward(),
                    plane.origin(),
                    &plane.normal(),
                )?;
                continue;
            }
            let (p0, p1) = traversal_endpoints(
                &edge_geometry.curve,
                edge_geometry.range,
                use_.sense.is_forward(),
            )?;
            let (u0, v0) = surface_to_uv(surface, p0)?;
            let (u1, v1) = surface_to_uv(surface, p1)?;
            twice_area += u0 * v1 - u1 * v0;
            let delta = if use_.sense.is_forward() {
                edge_geometry.range.1 - edge_geometry.range.0
            } else {
                edge_geometry.range.0 - edge_geometry.range.1
            };
            twice_area += planar_arc_correction(&edge_geometry.curve, delta, &plane.normal());
        }
        return Ok(twice_area / 2.0);
    }
    // Cylinder wall branch: unwrap u along the traversal. Latitude arcs
    // advance u by sign(circle normal . axis) * parameter span; rulings
    // hold u; the loop must be made of rulings and latitude arcs (typed
    // otherwise).
    // Cone-of-revolution walls run the same walk (latitude arcs advance u
    // by their winding span, rulings hold u, the uv window stays the exact
    // rectangle the measurement calibers integrate over).
    let axis = match surface {
        Surface::Cylinder(s) => s.axis(),
        Surface::Cone(s) => s.axis(),
        _ => return Err(DomainError::Unsupported),
    };
    let mut twice_area = 0.0;
    // Running unwrapped cursor (u of the previous traversal endpoint).
    let mut cursor: Option<f64> = None;
    // First unwrapped endpoint, for the shoelace closing term: a winding
    // loop's last endpoint sits a whole period away from the first, so the
    // closing edge (last -> first) is not zero.
    let mut first: Option<(f64, f64)> = None;
    let mut last: Option<(f64, f64)> = None;
    for use_ in uses {
        let edge_geometry = body.edge(use_.edge).map_err(|_| DomainError::Missing)?;
        if edge_geometry.degenerated {
            continue;
        }
        let (p0, p1) = traversal_endpoints(
            &edge_geometry.curve,
            edge_geometry.range,
            use_.sense.is_forward(),
        )?;
        let (raw0, v0) = surface_to_uv(surface, p0)?;
        let (_, v1) = surface_to_uv(surface, p1)?;
        let (u0, u1) = match (&edge_geometry.curve, cursor) {
            (Curve3::Circle(_), _) => {
                // u advance comes from the parameter span, signed by the
                // circle's winding around the axis.
                let c = match &edge_geometry.curve {
                    Curve3::Circle(c) => c,
                    _ => unreachable!("matched circle"),
                };
                let winding = c.normal().dot(&axis).signum();
                let delta = if use_.sense.is_forward() {
                    edge_geometry.range.1 - edge_geometry.range.0
                } else {
                    edge_geometry.range.0 - edge_geometry.range.1
                };
                let base = match cursor {
                    Some(c_cursor) => c_cursor,
                    None => raw0,
                };
                (base, base + winding * delta)
            }
            (Curve3::Line(_), Some(c_cursor)) => {
                // Ruling: both ends share the cursor's unwrapped u.
                (c_cursor, c_cursor)
            }
            (Curve3::Line(_), None) => {
                // A ruling's endpoints share one u modulo the period; the
                // wrapped values can land on opposite sides of the seam
                // (2pi - eps vs 0) and a raw (raw0, raw1) pair would inject
                // a spurious full turn into the shoelace. Keep the start's
                // representative for both ends.
                (raw0, raw0)
            }
            (Curve3::Spline(_), _) => return Err(DomainError::Unsupported),
            (Curve3::Ellipse(_) | Curve3::Parabola(_) | Curve3::Hyperbola(_), _) => {
                return Err(DomainError::Unsupported);
            }
            (Curve3::Trimmed(_) | Curve3::Offset(_), _) => return Err(DomainError::Unsupported),
        };
        if first.is_none() {
            first = Some((u0, v0));
        }
        last = Some((u1, v1));
        twice_area += u0 * v1 - u1 * v0;
        cursor = Some(u1);
    }
    if let (Some((u_first, v_first)), Some((u_last, v_last))) = (first, last) {
        twice_area += u_last * v_first - u_first * v_last;
    }
    Ok(twice_area / 2.0)
}

/// Sampled signed uv area of one loop: walks each edge in traversal order,
/// maps the samples onto the surface parameters, unwraps periodic
/// coordinates across the seam, and accumulates the shoelace sum. Used as
/// the fallback when a loop carries an edge kind (splines) the exact
/// rectangle walk does not cover; the sign matches the exact branch.
pub(crate) fn loop_uv_signed_area_sampled(
    body: &Body,
    face: FaceId,
    loop_index: usize,
) -> Result<f64, DomainError> {
    let geometry = body.face(face).map_err(|_| DomainError::Missing)?;
    let loops = body.topo().face_loops(face).ok_or(DomainError::Missing)?;
    let uses: &[EdgeUse] = loops
        .get(loop_index)
        .map(|l| l.uses.as_slice())
        .ok_or(DomainError::Missing)?;
    let canonical = canonical_surface(&geometry.surface);
    let surface = canonical.as_ref().unwrap_or(&geometry.surface);
    let (raw_u_period, raw_v_period) = crate::projection::surface_periods(surface);
    let u_period = (raw_u_period > 0.0).then_some(raw_u_period);
    let v_period = (raw_v_period > 0.0).then_some(raw_v_period);
    let unwrap = |raw: f64, previous: f64, period: Option<f64>| -> f64 {
        match period {
            Some(p) => raw + ((previous - raw) / p).round() * p,
            None => raw,
        }
    };
    const SAMPLES: usize = 64;
    let mut previous: Option<(f64, f64)> = None;
    let mut twice_area = 0.0;
    for use_ in uses {
        let edge_geometry = body.edge(use_.edge).map_err(|_| DomainError::Missing)?;
        if edge_geometry.degenerated {
            continue;
        }
        let (t0, t1) = edge_geometry.range;
        let (start, end) = if use_.sense.is_forward() {
            (t0, t1)
        } else {
            (t1, t0)
        };
        for step in 0..=SAMPLES {
            let s = step as f64 / SAMPLES as f64;
            // Keep the final sample exactly on the stored end: a linear
            // interpolation at 1.0 can round one ulp past a spline domain.
            let t = if step == SAMPLES {
                end
            } else {
                start + (end - start) * s
            };
            let p = edge_geometry
                .curve
                .point(t)
                .map_err(|_| DomainError::Missing)?;
            let (raw_u, raw_v) = surface_to_uv(surface, p)?;
            let (u, v) = match previous {
                Some((pu, pv)) => (unwrap(raw_u, pu, u_period), unwrap(raw_v, pv, v_period)),
                None => (raw_u, raw_v),
            };
            if let Some((pu, pv)) = previous {
                twice_area += pu * v - u * pv;
            }
            previous = Some((u, v));
        }
    }
    Ok(twice_area / 2.0)
}

/// Exact circular-segment twice-area between an arc's chord and the arc
/// (the shoelace accumulator counts doubled areas), signed by the
/// traversal's raw parameter advance `delta` and the arc normal's
/// projection onto the surface parameter normal `n_param`. Pure: callers
/// derive `delta` from whatever encodes the traversal direction.
/// The whole-period branch of `x` nearest to `anchor` (the walk's
/// periodic-axis unwrapping rule).
fn nearest_uv_branch(x: f64, anchor: f64, period: Option<f64>) -> f64 {
    match period {
        None => x,
        Some(p) => x + ((anchor - x) / p).round() * p,
    }
}

/// The cumulative antiderivative of one metric density over its
/// parameter's domain: a fixed trapezoid table with linear lookup, and
/// whole-period extension on a periodic axis (the density is periodic,
/// so each period adds the same total).
struct DensityTable {
    /// Where each cell starts; the last one ends at `end`.
    starts: Vec<f64>,
    end: f64,
    /// The integral up to each cell's start, and up to `end`.
    cumulative: Vec<f64>,
    /// The density at both ends of each cell.
    values: Vec<(f64, f64)>,
    period: Option<f64>,
}

impl DensityTable {
    /// Cells follow `knots`: the density of a basis of low degree bends or
    /// jumps there, and no cell may reach across.
    fn build(
        (x0, x1): (f64, f64),
        knots: &[f64],
        period: Option<f64>,
        density: &dyn Fn(f64) -> Result<f64, DomainError>,
    ) -> Result<Self, DomainError> {
        const N: usize = 256;
        let mut ends = vec![x0];
        ends.extend(knots.iter().copied().filter(|&k| k > x0 && k < x1));
        ends.push(x1);
        ends.sort_by(f64::total_cmp);
        ends.dedup_by(|a, b| (*a - *b).abs() <= 1.0e-12 * (x1 - x0));
        let xs = ocad_math::gauss_points::gauss_points(3);
        let ws = ocad_math::gauss_points::gauss_weights(3);
        let mut table = Self {
            starts: Vec::new(),
            end: x1,
            cumulative: vec![0.0],
            values: Vec::new(),
            period,
        };
        let mut acc = 0.0;
        for pair in ends.windows(2) {
            let share = (pair[1] - pair[0]) / (x1 - x0);
            let cells = ((share * N as f64).ceil() as usize).max(4);
            let dx = (pair[1] - pair[0]) / cells as f64;
            for k in 0..cells {
                let a = pair[0] + dx * k as f64;
                let half = 0.5 * dx;
                let mut sum = 0.0;
                for (&x, &w) in xs.iter().zip(&ws) {
                    sum += w * density(a + half + half * x)?;
                }
                acc += half * sum;
                // The far end is read from within: the density there may
                // belong to the next span.
                let inside = a + dx * (1.0 - 1.0e-9);
                table.starts.push(a);
                table.values.push((density(a)?, density(inside)?));
                table.cumulative.push(acc);
            }
        }
        Ok(table)
    }

    /// The antiderivative at `x`, unwrapped (whole periods accumulate).
    /// Cubic Hermite interpolation keeps the table's cumulative and node
    /// densities consistent.
    fn at(&self, x: f64) -> f64 {
        let (x0, total) = (self.starts[0], self.cumulative[self.starts.len()]);
        let bounded = |y: f64| -> f64 {
            if y <= x0 {
                return 0.0;
            }
            if y >= self.end {
                return total;
            }
            let i = self.starts.partition_point(|&start| start <= y) - 1;
            let dx = self.starts.get(i + 1).unwrap_or(&self.end) - self.starts[i];
            let t = (y - self.starts[i]) / dx;
            let (t2, t3) = (t * t, t * t * t);
            let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
            let h10 = t3 - 2.0 * t2 + t;
            let h01 = -2.0 * t3 + 3.0 * t2;
            let h11 = t3 - t2;
            h00 * self.cumulative[i]
                + h10 * dx * self.values[i].0
                + h01 * self.cumulative[i + 1]
                + h11 * dx * self.values[i].1
        };
        match self.period {
            None => bounded(x),
            Some(p) => {
                let folded = x - x0;
                let periods = folded.div_euclid(p);
                bounded(x0 + folded - periods * p) + periods * total
            }
        }
    }
}

/// Finite parameter range for a swept carrier's density table: the natural
/// domain when finite, otherwise the face's rectangular window, and failing
/// that the extents of the face loops' uv images (needed for line-based
/// extrusion/revolution carriers whose natural parameter is unbounded).
fn swept_density_range(
    body: &Body,
    face: FaceId,
    surface: &Surface,
    domain: (f64, f64),
    u_parameter: bool,
    window: Option<(f64, f64, f64, f64)>,
) -> Result<(f64, f64), DomainError> {
    let finite = |(a, b): (f64, f64)| a.is_finite() && b.is_finite() && b > a;
    if finite(domain) {
        return Ok(domain);
    }
    if let Some((u1, u2, v1, v2)) = window {
        let (a, b) = if u_parameter { (u1, u2) } else { (v1, v2) };
        let range = if a <= b { (a, b) } else { (b, a) };
        if finite(range) {
            return Ok(range);
        }
    }
    let loops = body.topo().face_loops(face).ok_or(DomainError::Missing)?;
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for loop_ in loops {
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).map_err(|_| DomainError::Missing)?;
            if edge.degenerated {
                continue;
            }
            for t in [edge.range.0, edge.range.1] {
                let point = edge.curve.point(t).map_err(|_| DomainError::Missing)?;
                let (u, v) = surface_to_uv(surface, point)?;
                let value = if u_parameter { u } else { v };
                lo = lo.min(value);
                hi = hi.max(value);
            }
        }
    }
    if !finite((lo, hi)) {
        return Err(DomainError::Unsupported);
    }
    Ok((lo, hi))
}

/// [`Curve3::period`], looking through a trim at the curve it cuts.
pub(crate) fn closed_carrier_period(curve: &Curve3) -> Option<f64> {
    match curve {
        Curve3::Trimmed(trimmed) => closed_carrier_period(&trimmed.basis),
        curve => curve.period(),
    }
}

/// The radial distance of `p` from the revolution axis of `surface`.
fn revolution_axis_radius(surface: &Surface, p: Point3<f64>) -> Option<f64> {
    let Surface::Revolution(surface) = surface else {
        return None;
    };
    let delta = p - surface.origin;
    let axial = delta.dot(&surface.dir);
    Some((delta - surface.dir * axial).norm())
}

/// Whether `p` lies on the revolution axis, where its azimuth is
/// undefined and must inherit the neighbouring path's unwrapped u.
pub fn on_revolution_axis(surface: &Surface, p: Point3<f64>) -> bool {
    revolution_axis_radius(surface, p).is_some_and(|rho| rho <= 1.0e-10 * (1.0 + p.coords.norm()))
}

/// Whether an edge that ends at `p` ends at a pole: a fitted curve's end is off
/// the axis by its fit, and its own longitude means nothing there.
pub(crate) fn ends_at_pole(surface: &Surface, p: Point3<f64>) -> bool {
    revolution_axis_radius(surface, p).is_some_and(|rho| rho <= 1.0e-7)
}

/// How far the longitude turns at a pole where an outline comes in at `from`
/// and leaves at `to`. The face lies on the outline's left, so the way round
/// follows from whether it lies `above` the pole in `v`; the nearer way would
/// be a guess at half a turn and wrong beyond it. Where both ends are one
/// longitude, a pole edge's sense in `edge` tells a whole turn from none.
pub(crate) fn turn_at_pole(
    from: f64,
    to: f64,
    above: bool,
    sense: bool,
    edge: Option<bool>,
) -> f64 {
    let tau = std::f64::consts::TAU;
    let way = if above == sense { 1.0 } else { -1.0 };
    let turn = ((to - from) * way).rem_euclid(tau);
    if turn > 1.0e-6 && tau - turn > 1.0e-6 {
        return turn * way;
    }
    let slip = if turn > 1.0 { turn - tau } else { turn };
    let whole = edge.map_or(0.0, |forward| if forward { tau } else { -tau });
    slip * way + whole
}

/// A single pole parameter of `surface`, when exactly one end of the
/// revolution basis touches the axis.
pub(crate) fn revolution_pole_parameter(surface: &Surface) -> Option<f64> {
    let Surface::Revolution(surface) = surface else {
        return None;
    };
    let (v0, v1) = surface.v_domain();
    let radius = |v: f64| -> Option<(f64, f64)> {
        let basis = surface.basis.point(v).ok()?;
        let delta = basis - surface.origin;
        let axial = delta.dot(&surface.dir);
        let rho = (delta - surface.dir * axial).norm();
        Some((rho, basis.coords.norm()))
    };
    let (r0, n0) = radius(v0)?;
    let (r1, n1) = radius(v1)?;
    let p0 = r0 <= 1.0e-8 * (1.0 + n0);
    let p1 = r1 <= 1.0e-8 * (1.0 + n1);
    match (p0, p1) {
        (true, false) => Some(v0),
        (false, true) => Some(v1),
        _ => None,
    }
}

/// The angular reach of a swept face around its revolution axis: the
/// complement of the largest uncovered gap between sampled edge azimuths.
pub(crate) fn face_u_span(body: &Body, face: FaceId) -> Result<f64, DomainError> {
    let surface = body
        .face(face)
        .map_err(|_| DomainError::Missing)?
        .surface
        .clone();
    let Surface::Revolution(revolution) = &surface else {
        return Err(DomainError::Unsupported);
    };
    let loops = body.topo().face_loops(face).ok_or(DomainError::Missing)?;
    let tau = std::f64::consts::TAU;
    // A wire that traverses the same non-degenerate edge twice is the
    // periodic seam pair: the face wraps the full revolution, so its
    // angular span is the whole period regardless of where its other
    // boundary curves sample.
    for loop_ in loops {
        let mut counts: std::collections::BTreeMap<ocad_topo::EdgeId, usize> =
            std::collections::BTreeMap::new();
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).map_err(|_| DomainError::Missing)?;
            if edge.degenerated {
                continue;
            }
            *counts.entry(use_.edge).or_default() += 1;
        }
        if counts.values().any(|&count| count > 1) {
            return Ok(tau);
        }
    }
    let mut angles = Vec::new();
    for loop_ in loops {
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).map_err(|_| DomainError::Missing)?;
            if edge.degenerated {
                continue;
            }
            let aligned_closed = match &edge.curve {
                Curve3::Circle(circle) => circle.normal().dot(&revolution.dir).abs() > 0.5,
                Curve3::Ellipse(ellipse) => ellipse.normal().dot(&revolution.dir).abs() > 0.5,
                _ => false,
            };
            if aligned_closed && (edge.range.1 - edge.range.0).abs() >= tau - 1.0e-9 {
                return Ok(tau);
            }
            let forward = use_.sense.is_forward();
            let (t0, t1) = edge.range;
            let walk = if forward { (t0, t1) } else { (t1, t0) };
            const STEPS: usize = 64;
            for index in 0..=STEPS {
                let t = crate::projection::parameter_at(walk, index, STEPS);
                let point = edge.curve.point(t).map_err(|_| DomainError::Missing)?;
                if on_revolution_axis(&surface, point) {
                    continue;
                }
                let (raw_u, _) = surface_to_uv(&surface, point)?;
                angles.push(raw_u.rem_euclid(tau));
            }
        }
    }
    if angles.len() < 2 {
        return Ok(tau);
    }
    angles.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut largest_gap = f64::NEG_INFINITY;
    for index in 0..angles.len() {
        let next = if index + 1 < angles.len() {
            angles[index + 1]
        } else {
            angles[0] + tau
        };
        largest_gap = largest_gap.max(next - angles[index]);
    }
    if !largest_gap.is_finite() || largest_gap <= tau * 1.0e-9 {
        return Ok(tau);
    }
    Ok(tau - largest_gap)
}

/// One loop's contribution to a swept face's area: the boundary integral
/// of the carrier's metric-density antiderivative along the loop's uv
/// image (Green's theorem — the carrier's area element depends on one
/// parameter alone). The extrusion carrier's element is `|C'(u) x D|`
/// (u alone); the revolution carrier's, with a planar profile, is
/// `rho(v) * |M'(v)|` (v alone — an azimuthal profile component would
/// make the density ride the rotation angle too, and the slice rejects
/// that case). Rulings and latitude rims answer in closed form; other
/// piece kinds integrate sampled.
#[allow(clippy::too_many_lines)]
pub fn swept_loop_density_integral(
    body: &Body,
    face: FaceId,
    loop_index: usize,
) -> Result<f64, DomainError> {
    let geometry = body.face(face).map_err(|_| DomainError::Missing)?;
    let loops = body.topo().face_loops(face).ok_or(DomainError::Missing)?;
    let uses: &[EdgeUse] = loops
        .get(loop_index)
        .map(|l| l.uses.as_slice())
        .ok_or(DomainError::Missing)?;
    let surface = geometry.surface.clone();
    // `density_rides_u`: whether the density's parameter is u (extrusion)
    // or v (revolution); the walk integrates it against the other
    // parameter's differential.
    let (table, density_rides_u) = match &surface {
        Surface::Extrusion(s) => {
            let (u0, u1) =
                swept_density_range(body, face, &surface, s.u_domain(), true, geometry.window)?;
            let period = closed_carrier_period(&s.basis);
            let dir = s.dir;
            let density = |u: f64| -> Result<f64, DomainError> {
                let c = s.basis.derivative(u).map_err(|_| DomainError::Missing)?;
                Ok(c.cross(&dir).norm())
            };
            let knots = crate::measure::extrusion_knot_breaks(&s.basis);
            (
                DensityTable::build((u0, u1), &knots, period, &density)?,
                true,
            )
        }
        Surface::Revolution(s) => {
            let (v0, v1) =
                swept_density_range(body, face, &surface, s.v_domain(), false, geometry.window)?;
            // Rotation is an isometry, so |Su x Sv| depends only on v:
            // with rho the ring radius and m the basis tangent, the
            // azimuthal component rotates within the ring plane and crosses
            // with Su only to zero; the metric keeps the axial and radial
            // tangent components.
            let density = |v: f64| -> Result<f64, DomainError> {
                let b = s.basis.point(v).map_err(|_| DomainError::Missing)? - s.origin;
                let axial = b.dot(&s.dir);
                let radial = b - s.dir * axial;
                let rho = radial.norm();
                if rho <= 1.0e-14 {
                    return Ok(0.0);
                }
                let radial_hat = radial / rho;
                let m = s.basis.derivative(v).map_err(|_| DomainError::Missing)?;
                let mz = m.dot(&s.dir);
                let mr = m.dot(&radial_hat);
                Ok(rho * (mr * mr + mz * mz).sqrt())
            };
            let knots = crate::measure::extrusion_knot_breaks(&s.basis);
            (
                DensityTable::build((v0, v1), &knots, None, &density)?,
                false,
            )
        }
        _ => return Err(DomainError::Unsupported),
    };
    // The u axis is the periodic one for both carriers (a revolution
    // always turns; an extrusion is periodic over a closed basis).
    let u_period = match &surface {
        Surface::Revolution(_) => Some(std::f64::consts::TAU),
        Surface::Extrusion(s) => closed_carrier_period(&s.basis),
        _ => None,
    };
    let tau = std::f64::consts::TAU;
    let same_ruling = |a: f64, b: f64| -> bool {
        let turn = u_period.unwrap_or(tau);
        let turns = u_period.map_or(0.0, |turn| ((a - b) / turn).round());
        (a - b - turns * turn).abs() <= turn * 1.0e-9
    };
    let mut integral = 0.0;
    let carrier_axis = match &surface {
        Surface::Extrusion(s) => Some(s.dir),
        Surface::Revolution(s) => Some(s.dir),
        _ => None,
    };
    let revolution = matches!(surface, Surface::Revolution(_));
    // Integrated by parts, `-u f(v) dv`: on a meridian that closes, both uses
    // of the seam read one `v`, and `F(v) du` cannot tell them apart. Equal
    // to `integral` up to that, wherever the loop does not run round the axis.
    let closed_meridian =
        matches!(&surface, Surface::Revolution(s) if closed_carrier_period(&s.basis).is_some());
    let mut by_parts = 0.0;
    let mut cursor: Option<f64> = None;
    let mut loop_start: Option<f64> = None;
    // The pole a loop starts at, and the sense of the pole edge just passed.
    let mut from_pole: Option<(f64, bool, Option<bool>)> = None;
    let mut pole_edge: Option<bool> = None;
    let only_poles = uses
        .iter()
        .all(|use_| body.edge(use_.edge).is_ok_and(|edge| edge.degenerated));
    for use_ in uses {
        let edge_geometry = body.edge(use_.edge).map_err(|_| DomainError::Missing)?;
        if edge_geometry.degenerated {
            if revolution && !only_poles {
                pole_edge = Some(use_.sense.is_forward());
            } else if revolution {
                // A pole edge is a collapsed latitude arc: in UV it spans
                // the face's angular reach at the pole's v, signed by its
                // traversal (a partial revolution must not take a full turn).
                let p = edge_geometry
                    .curve
                    .point(edge_geometry.range.0)
                    .map_err(|_| DomainError::Missing)?;
                let (_, v) = surface_to_uv(&surface, p)?;
                let f = table.at(v);
                let sign = if use_.sense.is_forward() { 1.0 } else { -1.0 };
                let span = face_u_span(body, face)?;
                let jump = sign * span;
                integral += jump * f;
                let anchor = cursor.unwrap_or(0.0);
                if loop_start.is_none() {
                    loop_start = Some(anchor);
                }
                cursor = Some(anchor + jump);
            }
            continue;
        }
        let forward = use_.sense.is_forward();
        let (pa, pb) = traversal_endpoints(&edge_geometry.curve, edge_geometry.range, forward)?;
        let (ura, va) = surface_to_uv(&surface, pa)?;
        let (urb, vb) = surface_to_uv(&surface, pb)?;
        let near_a = revolution && ends_at_pole(&surface, pa);
        let near_b = revolution && ends_at_pole(&surface, pb);
        // The unwrapped u pair: a circle's advance follows its parameter
        // span signed by the winding around the carrier axis (the
        // cylinder walk's rule); other pieces take the nearest branches.
        let (ua, ub) = match (&edge_geometry.curve, cursor) {
            (Curve3::Circle(circle), _)
                if carrier_axis.is_some_and(|axis| circle.normal().dot(&axis).abs() > 0.5) =>
            {
                let axis = carrier_axis.ok_or(DomainError::Unsupported)?;
                let winding = circle.normal().dot(&axis).signum();
                let span = if forward {
                    edge_geometry.range.1 - edge_geometry.range.0
                } else {
                    edge_geometry.range.0 - edge_geometry.range.1
                };
                let start = match cursor {
                    Some(cur) => nearest_uv_branch(ura, cur, u_period),
                    None => ura,
                };
                (start, start + span * winding)
            }
            (Curve3::Ellipse(ellipse), _)
                if carrier_axis.is_some_and(|axis| ellipse.normal().dot(&axis).abs() > 0.5) =>
            {
                let axis = carrier_axis.ok_or(DomainError::Unsupported)?;
                let winding = ellipse.normal().dot(&axis).signum();
                let span = if forward {
                    edge_geometry.range.1 - edge_geometry.range.0
                } else {
                    edge_geometry.range.0 - edge_geometry.range.1
                };
                let start = match cursor {
                    Some(cur) => nearest_uv_branch(ura, cur, u_period),
                    None => ura,
                };
                (start, start + span * winding)
            }
            (_, cur) => {
                let a = match cur {
                    Some(c) if near_a => c,
                    Some(c) => nearest_uv_branch(ura, c, u_period),
                    None => ura,
                };
                let b = if near_b {
                    a
                } else {
                    nearest_uv_branch(urb, a, u_period)
                };
                (a, b)
            }
        };
        if loop_start.is_none() {
            loop_start = Some(ua);
        }
        let mut cursor_end = ub;
        // Closed forms where the piece's uv image is exact; sampled
        // otherwise.
        let contribution = match (&surface, &edge_geometry.curve) {
            // A ruling on the extrusion wall: u holds, v moves.
            (Surface::Extrusion(_), Curve3::Line(_)) if same_ruling(ura, urb) => {
                table.at(ua) * (vb - va)
            }
            // A latitude rim on the revolution wall: v holds, u moves.
            (Surface::Revolution(_), Curve3::Circle(_))
                if (va - vb).abs() <= 1.0e-9 * (1.0 + va.abs().max(vb.abs())) =>
            {
                table.at(va) * (ub - ua)
            }
            _ => {
                // Gauss along the edge parameter spans, mirroring the
                // boundary-integral quadrature used for non-swept carriers:
                // the area density is constant along the swept direction, so
                // the line integral carries its antiderivative in the swept
                // parameter times the other parameter's differential.
                let (lo, hi) = if edge_geometry.range.0 <= edge_geometry.range.1 {
                    (edge_geometry.range.0, edge_geometry.range.1)
                } else {
                    (edge_geometry.range.1, edge_geometry.range.0)
                };
                let mut nodes =
                    crate::measure::boundary_edge_quadrature(&edge_geometry.curve, lo, hi);
                nodes.sort_by(|a, b| a.0.total_cmp(&b.0));
                let direction = if forward {
                    (edge_geometry.range.1 - edge_geometry.range.0).signum()
                } else {
                    (edge_geometry.range.0 - edge_geometry.range.1).signum()
                };
                if direction < 0.0 {
                    nodes.reverse();
                }
                let mut acc = 0.0;
                let mut prev_u = ua;
                let mut first_off_axis = true;
                let mut turned = 0.0;
                for (tt, weight) in nodes {
                    let Ok(p) = edge_geometry.curve.point(tt) else {
                        continue;
                    };
                    let Ok(dp) = edge_geometry.curve.derivative(tt) else {
                        continue;
                    };
                    let (raw_u, v) = surface_to_uv(&surface, p)?;
                    let on_axis = revolution && on_revolution_axis(&surface, p);
                    let u = if on_axis {
                        prev_u
                    } else {
                        nearest_uv_branch(raw_u, prev_u, u_period)
                    };
                    if first_off_axis && !on_axis {
                        first_off_axis = false;
                        // An edge leaving a revolution pole inherits the
                        // previous edge's unwrapped angle through the axis
                        // point, whose own azimuth is undefined; the branch
                        // jump to the curve's interior angle is part of the
                        // boundary integral.
                        if revolution && near_a && cursor.is_some() {
                            let edge = pole_edge.take();
                            let turn = turn_at_pole(ua, raw_u, v > va, geometry.sense, edge);
                            acc += table.at(va) * turn;
                            turned = turn - (u - ua);
                        } else if revolution && near_a {
                            loop_start = Some(u);
                            from_pole = Some((va, v > va, pole_edge.take()));
                        }
                    }
                    let u = u + std::mem::take(&mut turned);
                    let (_, su, sv) = surface
                        .point_and_derivatives(raw_u, v)
                        .map_err(|_| DomainError::Missing)?;
                    let (g00, g01, g11) = (su.dot(&su), su.dot(&sv), sv.dot(&sv));
                    let det = g00 * g11 - g01 * g01;
                    let (a, b) = (su.dot(&dp), sv.dot(&dp));
                    let (du_dt, dv_dt) = if det.is_finite() && det > 1.0e-30 {
                        ((g11 * a - g01 * b) / det, (g00 * b - g01 * a) / det)
                    } else if on_axis {
                        (0.0, if g11 > 1.0e-30 { b / g11 } else { 0.0 })
                    } else {
                        (0.0, 0.0)
                    };
                    let integrand = if density_rides_u {
                        table.at(u) * dv_dt
                    } else {
                        table.at(v) * du_dt
                    };
                    acc += weight * direction * integrand;
                    if closed_meridian {
                        let density = su.cross(&sv).norm();
                        by_parts -= weight * direction * u * density * dv_dt;
                    }
                    prev_u = u;
                }
                // At a revolution pole the endpoint azimuth is undefined;
                // inherit the interior limit instead of snapping to the
                // pole's arbitrary raw angle.
                cursor_end = if near_b {
                    prev_u
                } else {
                    nearest_uv_branch(urb, prev_u, u_period)
                };
                acc
            }
        };
        cursor = Some(cursor_end);
        integral += contribution;
    }
    if let (Some((v, above, edge)), Some(start), Some(end)) = (from_pole, loop_start, cursor) {
        let turn = turn_at_pole(end, start, above, geometry.sense, pole_edge.or(edge));
        integral += table.at(v) * turn;
        cursor = Some(end + turn);
    }
    if revolution {
        if let (Some(start), Some(end)) = (loop_start, cursor) {
            let winding = ((end - start) / tau).round();
            if winding == 0.0 && closed_meridian {
                return Ok(by_parts);
            }
            if winding != 0.0 {
                if let Some(pole_v) = revolution_pole_parameter(&surface) {
                    integral -= winding * tau * table.at(pole_v);
                }
            }
        }
    }
    Ok(integral)
}

pub fn planar_arc_twice_area(c: &ocad_geom::Circle3, delta: f64, n_param: &Vector3<f64>) -> f64 {
    // The turn magnitude wraps; the direction lives in `winding`, so a
    // reversed arc must not rem_euclid to its complement (which would
    // replace a quarter turn by three quarters).
    let magnitude = delta.abs();
    // A computed magnitude a rounding step away from a whole-turn multiple
    // is a whole-turn arc whose unwrapped range picked up one floating
    // error (a closed edge's range read back from a rewritten placement);
    // snap it so the arc keeps its full sweep instead of collapsing to a
    // sliver.
    let turns = (magnitude / std::f64::consts::TAU).round();
    let turn = if turns >= 1.0
        && (magnitude - turns * std::f64::consts::TAU).abs() <= magnitude.max(1.0) * 1e-9
    {
        turns * std::f64::consts::TAU
    } else {
        let wrapped = magnitude.rem_euclid(std::f64::consts::TAU);
        if wrapped == 0.0 && magnitude > 0.0 {
            std::f64::consts::TAU
        } else {
            wrapped
        }
    };
    let winding = delta.signum() * c.normal().dot(n_param).signum();
    winding * c.radius() * c.radius() * (turn - ocad_math::deterministic::sin(turn))
}

/// Signed twice-area between an ellipse arc and its chord: the eccentric
/// sweep `delta` times the semi-axis rectangle, minus the sine of the sweep,
/// with the plane winding of the ellipse normal. A full turn gives the
/// ellipse's `2 pi a b`.
fn planar_ellipse_arc_twice_area(
    ellipse: &ocad_geom::Ellipse3,
    delta: f64,
    n_param: &Vector3<f64>,
) -> f64 {
    let winding = ellipse.normal().dot(n_param).signum();
    winding
        * ellipse.major_radius()
        * ellipse.minor_radius()
        * (delta - ocad_math::deterministic::sin(delta))
}

/// Signed twice-area between a parabola arc and its chord: `-delta^3/(12 f)`
/// in the focal parameterization `P(u) = V + u^2/(4f) X + u Y`, with the
/// plane winding of the parabola normal.
fn planar_parabola_arc_twice_area(
    parabola: &ocad_geom::Parabola3,
    delta: f64,
    n_param: &Vector3<f64>,
) -> f64 {
    let winding = parabola.normal().dot(n_param).signum();
    -winding * delta * delta * delta / (12.0 * parabola.focal())
}

/// Signed twice-area between a hyperbola arc and its chord: the hyperbolic
/// sweep `delta` times the semi-axis rectangle, minus `sinh(delta)`, with the
/// plane winding of the hyperbola normal.
fn planar_hyperbola_arc_twice_area(
    hyperbola: &ocad_geom::Hyperbola3,
    delta: f64,
    n_param: &Vector3<f64>,
) -> f64 {
    let normal = hyperbola.x_dir().cross(&hyperbola.y_dir());
    let winding = normal.dot(n_param).signum();
    winding
        * hyperbola.major_radius()
        * hyperbola.minor_radius()
        * (delta - ocad_math::deterministic::sinh(delta))
}

/// Exact arc-minus-chord area correction of one planar edge curve.
fn planar_arc_correction(curve: &Curve3, delta: f64, n_param: &Vector3<f64>) -> f64 {
    match curve {
        Curve3::Circle(circle) => planar_arc_twice_area(circle, delta, n_param),
        Curve3::Ellipse(ellipse) => planar_ellipse_arc_twice_area(ellipse, delta, n_param),
        Curve3::Parabola(parabola) => planar_parabola_arc_twice_area(parabola, delta, n_param),
        Curve3::Hyperbola(hyperbola) => planar_hyperbola_arc_twice_area(hyperbola, delta, n_param),
        _ => 0.0,
    }
}

/// Traversal endpoints of one edge use in world space.
pub(crate) fn traversal_endpoints(
    curve: &Curve3,
    range: (f64, f64),
    forward: bool,
) -> Result<(Point3<f64>, Point3<f64>), DomainError> {
    let p0 = curve.point(range.0).map_err(|_| DomainError::Missing)?;
    let p1 = curve.point(range.1).map_err(|_| DomainError::Missing)?;
    Ok(if forward { (p0, p1) } else { (p1, p0) })
}

/// Twice the signed planar area contribution of one edge whose carrier has
/// no closed-form chord correction (splines and trimmed/offset curves),
/// obtained from the line integral `integral (p x p') . n dt` with
/// composite Gauss quadrature split at spline knots.
fn planar_numeric_arc_twice_area(
    curve: &Curve3,
    range: (f64, f64),
    forward: bool,
    origin: Point3<f64>,
    n: &Vector3<f64>,
) -> Result<f64, DomainError> {
    let (start, end) = if forward {
        (range.0, range.1)
    } else {
        (range.1, range.0)
    };
    let span = end - start;
    if span == 0.0 {
        return Ok(0.0);
    }
    const ORDER: usize = 8;
    let nodes = ocad_math::gauss_points::gauss_points(ORDER);
    let weights = ocad_math::gauss_points::gauss_weights(ORDER);
    let mut intervals: Vec<(f64, f64)> = Vec::new();
    if let Curve3::Spline(spline) = curve {
        let (lo, hi) = if start <= end {
            (start, end)
        } else {
            (end, start)
        };
        let mut breaks = vec![lo, hi];
        for &knot in spline.knots() {
            if knot > lo && knot < hi {
                breaks.push(knot);
            }
        }
        breaks.sort_by(|a, b| a.total_cmp(b));
        breaks.dedup_by(|a, b| (*a - *b).abs() <= 1e-15);
        for pair in breaks.windows(2) {
            let a = if start <= end { pair[0] } else { pair[1] };
            let b = if start <= end { pair[1] } else { pair[0] };
            intervals.push((a, b));
        }
    } else {
        let count = 16usize;
        for i in 0..count {
            let a = start + span * i as f64 / count as f64;
            let b = start + span * (i + 1) as f64 / count as f64;
            intervals.push((a, b));
        }
    }
    let mut integral = 0.0;
    for (a, b) in intervals {
        let mid = 0.5 * (a + b);
        let half = 0.5 * (b - a);
        for (node, weight) in nodes.iter().zip(weights.iter()) {
            let t = mid + half * *node;
            let p = curve.point(t).map_err(|_| DomainError::Missing)?;
            let d = curve.derivative(t).map_err(|_| DomainError::Missing)?;
            let rel = p - origin;
            integral += weight * half * rel.cross(&d).dot(n);
        }
    }
    Ok(integral)
}

/// Signed planar loop area along the unit normal `n`: shoelace over
/// traversal chords plus exact arc-segment corrections for circles,
/// ellipses, parabolas and hyperbolas, for a loop lying in a plane whose
/// normal is `n`.
pub fn planar_loop_area_along(
    body: &Body,
    face: FaceId,
    loop_index: usize,
    n: Vector3<f64>,
) -> Result<f64, DomainError> {
    let loops = body.topo().face_loops(face).ok_or(DomainError::Missing)?;
    let uses: &[EdgeUse] = loops
        .get(loop_index)
        .map(|l| l.uses.as_slice())
        .ok_or(DomainError::Missing)?;
    let mut twice_area = 0.0;
    for use_ in uses {
        let edge_geometry = body.edge(use_.edge).map_err(|_| DomainError::Missing)?;
        if matches!(
            edge_geometry.curve,
            Curve3::Spline(_) | Curve3::Trimmed(_) | Curve3::Offset(_)
        ) {
            twice_area += planar_numeric_arc_twice_area(
                &edge_geometry.curve,
                edge_geometry.range,
                use_.sense.is_forward(),
                Point3::origin(),
                &n,
            )?;
            continue;
        }
        let (p0, p1) = traversal_endpoints(
            &edge_geometry.curve,
            edge_geometry.range,
            use_.sense.is_forward(),
        )?;
        twice_area += p0.coords.cross(&p1.coords).dot(&n);
        let delta = if use_.sense.is_forward() {
            edge_geometry.range.1 - edge_geometry.range.0
        } else {
            edge_geometry.range.0 - edge_geometry.range.1
        };
        twice_area += planar_arc_correction(&edge_geometry.curve, delta, &n);
    }
    Ok(twice_area / 2.0)
}

/// Orients a face's loops by boundary role: outer boundaries run
/// counter-clockwise around the face's outward normal, holes run
/// clockwise. `outer` lists the desired role per loop (true = outer).
/// Measurement and witness code can then sum signed areas directly.
pub fn orient_face_loops(
    body: &Body,
    face: FaceId,
    outer: &[bool],
) -> Result<Vec<ocad_topo::Loop>, DomainError> {
    let geometry = body.face(face).map_err(|_| DomainError::Missing)?;
    let loops = body.topo().face_loops(face).ok_or(DomainError::Missing)?;
    if outer.len() != loops.len() {
        return Err(DomainError::Missing);
    }
    let mut out = Vec::with_capacity(loops.len());
    for (loop_index, (want_outer, uses)) in outer.iter().zip(loops).enumerate() {
        let positive = match &geometry.surface {
            Surface::Plane(s) => Some(
                planar_loop_area_along(
                    body,
                    face,
                    loop_index,
                    body.face_outward_normal(face, s.normal()),
                )? > 0.0,
            ),
            Surface::Cylinder(_) | Surface::Cone(_) => {
                let flip = if geometry.sense { 1.0 } else { -1.0 };
                let area = match loop_uv_signed_area(body, face, loop_index) {
                    Ok(area) => area,
                    Err(DomainError::Unsupported) => {
                        loop_uv_signed_area_sampled(body, face, loop_index)?
                    }
                    Err(e) => return Err(e),
                };
                // A latitude circle without rulings projects to a zero-area
                // strip in the universal cover: no winding sign exists, so
                // the source traversal is kept (which also makes this
                // orientation pass idempotent).
                (area.abs() > 1e-9).then_some(flip * area > 0.0)
            }
            // Closed/surface-domain faces without a planar signed area have
            // no per-loop winding to compare against: keep the source
            // traversal, which already encodes the face's region together
            // with the face sense.
            _ => None,
        };
        let Some(positive) = positive else {
            out.push(uses.clone());
            continue;
        };
        let wants_positive = *want_outer;
        if positive == wants_positive {
            out.push(uses.clone());
        } else {
            out.push(ocad_topo::Loop {
                uses: uses
                    .uses
                    .iter()
                    .rev()
                    .map(|u| ocad_topo::EdgeUse {
                        edge: u.edge,
                        sense: u.sense.flipped(),
                    })
                    .collect(),
            });
        }
    }
    Ok(out)
}

/// Samples each face boundary edge into a UV polyline in loop traversal
/// order, with periodic axes unwrapped continuously along the edge. The
/// parametric intersection seed search walks these arcs for boundary roots.
pub fn face_boundary_uv_arcs(
    body: &Body,
    face: FaceId,
    samples_per_edge: usize,
) -> Vec<Vec<(f64, f64)>> {
    let Ok(geometry) = body.face(face) else {
        return Vec::new();
    };
    let Some(loops) = body.topo().face_loops(face) else {
        return Vec::new();
    };
    let period_u = match geometry.surface {
        Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Revolution(_)
        | Surface::Torus(_) => Some(std::f64::consts::TAU),
        _ => None,
    };
    let period_v = match geometry.surface {
        Surface::Torus(_) => Some(std::f64::consts::TAU),
        _ => None,
    };
    let unwrap = |value: f64, previous: Option<f64>, period: Option<f64>| -> f64 {
        let (Some(p), Some(prev)) = (period, previous) else {
            return value;
        };
        if p <= 0.0 {
            return value;
        }
        let mut x = value;
        while x - prev > 0.5 * p {
            x -= p;
        }
        while prev - x > 0.5 * p {
            x += p;
        }
        x
    };
    let count = samples_per_edge.max(16);
    let mut arcs = Vec::new();
    for bound in loops {
        for use_ in &bound.uses {
            let Ok(edge) = body.edge(use_.edge) else {
                continue;
            };
            if edge.degenerated {
                continue;
            }
            let (t0, t1) = edge.range;
            let reversed = !use_.sense.is_forward();
            let mut pts: Vec<(f64, f64)> = Vec::with_capacity(count + 1);
            let mut seed: Option<(f64, f64)> = None;
            let mut previous: Option<(f64, f64)> = None;
            for k in 0..=count {
                let frac = k as f64 / count as f64;
                let t = if reversed {
                    t1 + (t0 - t1) * frac
                } else {
                    t0 + (t1 - t0) * frac
                };
                let Ok(p) = edge.curve.point(t) else {
                    continue;
                };
                let Ok((raw_u, raw_v)) = surface_to_uv_seeded(&geometry.surface, p, seed) else {
                    continue;
                };
                let u = unwrap(raw_u, previous.map(|p| p.0), period_u);
                let v = unwrap(raw_v, previous.map(|p| p.1), period_v);
                seed = Some((raw_u, raw_v));
                previous = Some((u, v));
                pts.push((u, v));
            }
            if pts.len() >= 2 {
                arcs.push(pts);
            }
        }
    }
    arcs
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_build::BodyBuilder;
    use ocad_geom::{
        Circle3, Cone, Cylinder, Ellipse3, Hyperbola3, Line3, Parabola3, Plane, Sphere,
    };
    use ocad_topo::FaceUse;
    use ocad_topo::Loop;
    use ocad_topo::Sense;

    fn tols() -> Tolerances {
        Tolerances::spike()
    }

    /// Builds one half-cylinder wall face spanning wall u in [pi, 2pi]
    /// (wrapping the u = 2pi seam), v in [0, 10], r = 5.
    fn seam_wrapping_half_wall() -> (Body, FaceId) {
        let pi = std::f64::consts::PI;
        let tau = std::f64::consts::TAU;
        let mut b = BodyBuilder::new();
        let va = b.add_vertex(Point3::new(-5.0, 0.0, 0.0));
        let vb = b.add_vertex(Point3::new(-5.0, 0.0, 10.0));
        let vc = b.add_vertex(Point3::new(5.0, 0.0, 10.0));
        let vd = b.add_vertex(Point3::new(5.0, 0.0, 0.0));
        let cap_top = Circle3::try_new(
            Point3::new(0.0, 0.0, 10.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            5.0,
        )
        .unwrap();
        let cap_bottom = Circle3::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            5.0,
        )
        .unwrap();
        // Rulings run bottom -> top so the loop A->B->C->D is CCW in uv.
        let e_ruling_seam = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(-5.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0))
                        .unwrap(),
                ),
                (0.0, 10.0),
                va,
                vb,
                &tols(),
            )
            .unwrap();
        let e_arc_top = b
            .add_edge(Curve3::Circle(cap_top), (pi, tau), vb, vc, &tols())
            .unwrap();
        let e_ruling_seam2 = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(5.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0))
                        .unwrap(),
                ),
                (0.0, 10.0),
                vd,
                vc,
                &tols(),
            )
            .unwrap();
        let e_arc_bottom = b
            .add_edge(Curve3::Circle(cap_bottom), (pi, tau), va, vd, &tols())
            .unwrap();
        let cyl = Cylinder::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            5.0,
        )
        .unwrap();
        let loop_ = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_ruling_seam,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_arc_top,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_ruling_seam2,
                    sense: Sense::Reversed,
                },
                EdgeUse {
                    edge: e_arc_bottom,
                    sense: Sense::Reversed,
                },
            ],
        };
        let face = b
            .add_face(Surface::Cylinder(cyl), true, vec![loop_], &tols())
            .unwrap();
        (b.build(), face)
    }

    /// Builds one planar disc face (r = 1, uv = (x, y)) whose loop is two
    /// half-circle arcs joined at the seam vertices (1, 0) and (-1, 0) —
    /// the loaded cap form shared by the boolean operands.
    fn two_arc_disc() -> (Body, FaceId) {
        let pi = std::f64::consts::PI;
        let tau = std::f64::consts::TAU;
        let mut b = BodyBuilder::new();
        let va = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let vb = b.add_vertex(Point3::new(-1.0, 0.0, 0.0));
        let upper = Circle3::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let e_upper = b
            .add_edge(Curve3::Circle(upper), (0.0, pi), va, vb, &tols())
            .unwrap();
        let lower = Circle3::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let e_lower = b
            .add_edge(Curve3::Circle(lower), (pi, tau), vb, va, &tols())
            .unwrap();
        let loop_ = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_upper,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_lower,
                    sense: Sense::Forward,
                },
            ],
        };
        let face = b
            .add_face(
                Surface::Plane(
                    ocad_geom::Plane::try_new(
                        Point3::new(0.0, 0.0, 0.0),
                        Vector3::new(1.0, 0.0, 0.0),
                        Vector3::new(0.0, 1.0, 0.0),
                    )
                    .unwrap(),
                ),
                true,
                vec![loop_],
                &tols(),
            )
            .unwrap();
        (b.build(), face)
    }

    #[test]
    fn disc_probe_through_arc_junction_counts_once() {
        // The horizontal ray from (0.5, 0) crosses the rim exactly at the
        // upper arc's end = lower arc's start. Both arcs counting that
        // vertex made the crossing even and classified the disc interior
        // as outside — the boolean stage then dropped every cap section
        // piece (cyl_cut_box_segment's wire walk stuck at a floating node).
        let (body, face) = two_arc_disc();
        let t = tols();
        assert_eq!(
            point_in_domain(&body, face, 0.5, 0.0, &t).unwrap(),
            DomainSide::Inside
        );
        // The opposite junction (-1, 0): the upper arc's start end.
        assert_eq!(
            point_in_domain(&body, face, -0.5, 0.0, &t).unwrap(),
            DomainSide::Inside
        );
        // Off-axis control: the ray crosses arc interiors only.
        assert_eq!(
            point_in_domain(&body, face, 0.0, 0.5, &t).unwrap(),
            DomainSide::Inside
        );
        assert_eq!(
            point_in_domain(&body, face, 3.0, 0.0, &t).unwrap(),
            DomainSide::Outside
        );
    }

    /// A plane face whose ring meets a concave quarter arc (a fillet's)
    /// tangent to the u direction at the vertex (2, 0): the corner square
    /// [-1, 2] x [-1, 2] less the disc of radius 2 about (2, 2).
    fn quarter_fillet_face() -> (Body, FaceId) {
        let mut b = BodyBuilder::new();
        let corners = [
            (2.0, -1.0),
            (2.0, 0.0),
            (0.0, 2.0),
            (-1.0, 2.0),
            (-1.0, -1.0),
        ];
        let v: Vec<_> = corners
            .iter()
            .map(|&(x, y)| b.add_vertex(Point3::new(x, y, 0.0)))
            .collect();
        let line = |b: &mut BodyBuilder, i: usize, j: usize| {
            let (p, q) = (
                Point3::new(corners[i].0, corners[i].1, 0.0),
                Point3::new(corners[j].0, corners[j].1, 0.0),
            );
            let line = Line3::try_new(p, (q - p).normalize()).unwrap();
            let edge = b
                .add_edge(
                    Curve3::Line(line),
                    (0.0, (q - p).norm()),
                    v[i],
                    v[j],
                    &tols(),
                )
                .unwrap();
            EdgeUse {
                edge,
                sense: Sense::Forward,
            }
        };
        let pi = std::f64::consts::PI;
        let quarter = Circle3::try_new(
            Point3::new(2.0, 2.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
        )
        .unwrap();
        // The arc runs (0, 2) -> (2, 0) as its angle grows; the ring takes
        // it the other way.
        let arc = b
            .add_edge(Curve3::Circle(quarter), (pi, 1.5 * pi), v[2], v[1], &tols())
            .unwrap();
        let mut uses = vec![line(&mut b, 0, 1)];
        uses.push(EdgeUse {
            edge: arc,
            sense: Sense::Reversed,
        });
        uses.push(line(&mut b, 2, 3));
        uses.push(line(&mut b, 3, 4));
        uses.push(line(&mut b, 4, 0));
        let plane = Plane::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let face = b
            .add_face(Surface::Plane(plane), true, vec![Loop { uses }], &tols())
            .unwrap();
        (b.build(), face)
    }

    #[test]
    fn ray_through_a_tangent_arc_end_counts_once() {
        // From (0, 0) and (-0.5, 0) the +u ray leaves through the vertex
        // (2, 0), where the quarter arc ends tangent to it and the straight
        // side goes on down: one crossing. The arc's double root sat on its
        // own end, which the half-open rule does not count, while the side
        // straddled nothing at the query's level: the per-edge parity read
        // the corner outside (and a fillet's cut tool lost its vertex).
        use ocad_kernel::fast_path::{PathId, Policy, with_policy};
        let (body, face) = quarter_fillet_face();
        let t = tols();
        let per_edge = Policy::GENERAL.with(PathId::SweptRingCarriers);
        for policy in [Policy::GENERAL, per_edge, Policy::ALL] {
            with_policy(policy, || {
                for (u, v, want) in [
                    (0.0, 0.0, DomainSide::Inside),
                    (-0.5, 0.0, DomainSide::Inside),
                    (1.5, -0.5, DomainSide::Inside),
                    (1.0, 0.5, DomainSide::Outside),
                    (3.0, 0.0, DomainSide::Outside),
                ] {
                    assert_eq!(
                        point_in_domain(&body, face, u, v, &t).unwrap(),
                        want,
                        "{policy:?} at ({u}, {v})"
                    );
                }
            });
        }
    }

    #[test]
    fn disc_rim_points_classify_through_the_exact_ray_fallback() {
        // Just inside and outside the rim: the sampled polygon is
        // ambiguous this close to the boundary, and the exact probing
        // rays from the face classifier must settle both sides.
        let (body, face) = two_arc_disc();
        let t = tols();
        assert_eq!(
            point_in_domain(&body, face, 1.0 - 1.0e-6, 0.0, &t).unwrap(),
            DomainSide::Inside
        );
        assert_eq!(
            point_in_domain(&body, face, 1.0 + 1.0e-6, 0.0, &t).unwrap(),
            DomainSide::Outside
        );
        assert_eq!(
            point_in_domain(&body, face, -1.0 + 1.0e-6, 0.0, &t).unwrap(),
            DomainSide::Inside
        );
        assert_eq!(
            point_in_domain(&body, face, -1.0 - 1.0e-6, 0.0, &t).unwrap(),
            DomainSide::Outside
        );
    }

    #[test]
    fn wrapped_arc_wall_classifies_across_the_seam() {
        let (body, face) = seam_wrapping_half_wall();
        let t = tols();
        let pi = std::f64::consts::PI;
        // Mid-wall point on the wrapped half: inside.
        assert_eq!(
            point_in_domain(&body, face, 3.0 * pi / 2.0, 5.0, &t).unwrap(),
            DomainSide::Inside
        );
        // The complementary half: outside this face.
        assert_eq!(
            point_in_domain(&body, face, pi / 2.0, 5.0, &t).unwrap(),
            DomainSide::Outside
        );
        // Points on the boundary rulings and cap arcs.
        assert_eq!(
            point_in_domain(&body, face, pi, 5.0, &t).unwrap(),
            DomainSide::OnBoundary
        );
        assert_eq!(
            point_in_domain(&body, face, 3.0 * pi / 2.0, 10.0, &t).unwrap(),
            DomainSide::OnBoundary
        );
    }

    #[test]
    fn sampled_uv_area_agrees_with_the_exact_wall_walk() {
        let (body, face) = seam_wrapping_half_wall();
        let exact = loop_uv_signed_area(&body, face, 0).unwrap();
        let sampled = loop_uv_signed_area_sampled(&body, face, 0).unwrap();
        assert!((exact - sampled).abs() < 1e-2 * exact.abs().max(1.0));
        assert_eq!(exact.signum(), sampled.signum());
    }

    #[test]
    fn sphere_face_keeps_its_source_loop_traversal() {
        let mut b = BodyBuilder::new();
        let seam = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let circle = Circle3::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let edge = b
            .add_edge(
                Curve3::Circle(circle),
                (0.0, std::f64::consts::TAU),
                seam,
                seam,
                &tols(),
            )
            .unwrap();
        let sphere = Sphere::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Sphere(sphere),
                true,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge,
                        sense: Sense::Forward,
                    }],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let oriented = orient_face_loops(&body, face, &[true]).unwrap();
        assert_eq!(oriented.len(), 1);
        assert_eq!(oriented[0].uses[0].sense, Sense::Forward);
    }

    #[test]
    fn arc_segment_area_is_odd_in_the_sweep() {
        let circle = Circle3::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
        )
        .unwrap();
        let n = Vector3::new(0.0, 0.0, 1.0);
        let quarter = std::f64::consts::FRAC_PI_2;
        let forward = planar_arc_twice_area(&circle, quarter, &n);
        let backward = planar_arc_twice_area(&circle, -quarter, &n);
        assert_eq!(forward.signum(), 1.0);
        assert_eq!(backward.signum(), -1.0);
        assert!(
            (forward + backward).abs() < 1e-12,
            "{forward} vs {backward}"
        );
        // A reversed half turn has the same magnitude as a forward half turn.
        let half = planar_arc_twice_area(&circle, std::f64::consts::PI, &n);
        let back_half = planar_arc_twice_area(&circle, -std::f64::consts::PI, &n);
        assert!((half + back_half).abs() < 1e-12, "{half} vs {back_half}");
    }

    #[test]
    fn whole_turn_arc_survives_a_rounding_step() {
        // A closed edge's unwrapped range read back from a rewritten
        // placement lands its sweep one rounding step above or below a
        // whole turn; the arc keeps the full disk either way instead of
        // collapsing to a sliver.
        let circle = Circle3::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            3.0,
        )
        .unwrap();
        let n = Vector3::new(0.0, 0.0, 1.0);
        let tau = std::f64::consts::TAU;
        let full = planar_arc_twice_area(&circle, tau, &n);
        let expected = 9.0 * tau;
        assert!((full - expected).abs() < 1e-9, "{full} vs {expected}");
        let above = planar_arc_twice_area(&circle, tau * (1.0 + 1e-13), &n);
        let below = planar_arc_twice_area(&circle, tau * (1.0 - 1e-13), &n);
        assert!((above - expected).abs() < 1e-6, "{above} vs {expected}");
        assert!((below - expected).abs() < 1e-6, "{below} vs {expected}");
        // A genuine near-full arc (not a rounding artifact) stays put.
        let near_full = planar_arc_twice_area(&circle, tau * 0.99999999, &n);
        assert!(
            (near_full - expected).abs() < 1e-2,
            "{near_full} vs {expected}"
        );
    }

    #[test]
    fn winding_latitude_loop_keeps_its_traversal() {
        // A full circle around a cylinder is a winding loop whose uv image
        // is a zero-area strip; orientation must keep the source traversal
        // instead of inventing a sign.
        let mut b = BodyBuilder::new();
        let seam = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let circle = Circle3::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let edge = b
            .add_edge(
                Curve3::Circle(circle),
                (0.0, std::f64::consts::TAU),
                seam,
                seam,
                &tols(),
            )
            .unwrap();
        let cylinder = ocad_geom::Cylinder::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Cylinder(cylinder),
                true,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge,
                        sense: Sense::Forward,
                    }],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let area = loop_uv_signed_area(&body, face, 0).unwrap();
        assert!(area.abs() < 1e-9, "winding loop area {area}");
        let oriented = orient_face_loops(&body, face, &[true]).unwrap();
        assert_eq!(oriented[0].uses[0].sense, Sense::Forward);
        let oriented = orient_face_loops(&body, face, &[false]).unwrap();
        assert_eq!(oriented[0].uses[0].sense, Sense::Forward);
    }

    /// A loop that starts on a cylinder ruling must not pick up a turn
    /// from the ruling's wrapped endpoints: the two endpoints share one u
    /// modulo the period, so numeric noise straddling the seam (2pi - eps
    /// vs 0) must keep the same unwrapped representative at both ends.
    #[test]
    fn ruling_at_loop_start_keeps_one_unwrapped_u() {
        let t = tols();
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(1.0, 0.0, 1.0));
        let v2 = b.add_vertex(Point3::new(-1.0, 0.0, 1.0));
        let v3 = b.add_vertex(Point3::new(-1.0, 0.0, 0.0));
        let start = Point3::new(1.0, -1.0e-16, 0.0);
        let end = Point3::new(1.0, 0.0, 1.0);
        let delta = end - start;
        let length = delta.norm();
        let line = Line3::try_new(start, delta / length).unwrap();
        let l1 = b
            .add_edge(Curve3::Line(line), (0.0, length), v0, v1, &t)
            .unwrap();
        let top = Circle3::try_new(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let a1 = b
            .add_edge(Curve3::Circle(top), (0.0, std::f64::consts::PI), v1, v2, &t)
            .unwrap();
        let l2 = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(-1.0, 0.0, 1.0), Vector3::new(0.0, 0.0, -1.0))
                        .unwrap(),
                ),
                (0.0, 1.0),
                v2,
                v3,
                &t,
            )
            .unwrap();
        let bottom = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let a0 = b
            .add_edge(
                Curve3::Circle(bottom),
                (std::f64::consts::PI, std::f64::consts::TAU),
                v3,
                v0,
                &t,
            )
            .unwrap();
        let cylinder = ocad_geom::Cylinder::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Cylinder(cylinder),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: l1,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: a1,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: l2,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: a0,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &t,
            )
            .unwrap();
        let body = b.build();
        let area = loop_uv_signed_area(&body, face, 0).unwrap();
        assert!(
            (area + std::f64::consts::PI).abs() < 1.0e-9,
            "ruling-start cylinder band area {area}"
        );
    }

    fn plane_z0_surface() -> Surface {
        Surface::Plane(
            Plane::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
            )
            .unwrap(),
        )
    }

    fn chord_edge(
        b: &mut BodyBuilder,
        from: ocad_topo::VertexId,
        to: ocad_topo::VertexId,
        p0: Point3<f64>,
        p1: Point3<f64>,
    ) -> ocad_topo::EdgeId {
        let delta = p1 - p0;
        let length = delta.norm();
        let line = Line3::try_new(p0, delta / length).unwrap();
        b.add_edge(Curve3::Line(line), (0.0, length), from, to, &tols())
            .unwrap()
    }

    #[test]
    fn planar_conic_loops_use_exact_arc_corrections() {
        let tau = std::f64::consts::TAU;
        let pi = std::f64::consts::PI;
        let n = Vector3::new(0.0, 0.0, 1.0);

        // Offset ellipse disk: area pi a b, independent of the center.
        let ellipse = Ellipse3::try_new(
            Point3::new(1.0, 2.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(-1.0, 0.0, 0.0),
            3.0,
            1.0,
        )
        .unwrap();
        let mut b = BodyBuilder::new();
        let v = b.add_vertex(ellipse.point(0.0));
        let disk_edge = b
            .add_edge(Curve3::Ellipse(ellipse.clone()), (0.0, tau), v, v, &tols())
            .unwrap();
        let face = b
            .add_face(
                plane_z0_surface(),
                true,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge: disk_edge,
                        sense: Sense::Forward,
                    }],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let signed = loop_uv_signed_area(&body, face, 0).unwrap();
        assert!((signed - 3.0 * pi).abs() < 1e-12, "ellipse disk {signed}");
        let area = crate::measure::face_area(
            &body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &tols(),
        )
        .unwrap();
        assert!((area - 3.0 * pi).abs() < 1e-12, "ellipse face area {area}");
        let oriented = orient_face_loops(&body, face, &[true]).unwrap();
        assert_eq!(oriented[0].uses[0].sense, Sense::Forward);
        let quarter = std::f64::consts::FRAC_PI_2;
        let forward = planar_ellipse_arc_twice_area(&ellipse, quarter, &n);
        let backward = planar_ellipse_arc_twice_area(&ellipse, -quarter, &n);
        let flipped = planar_ellipse_arc_twice_area(&ellipse, quarter, &(-n));
        assert!((forward + backward).abs() < 1e-12);
        assert!((forward + flipped).abs() < 1e-12);

        // Half ellipse bounded by its major axis: area pi a b / 2.
        let half_ellipse = Ellipse3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            3.0,
            1.0,
        )
        .unwrap();
        let mut hb = BodyBuilder::new();
        let h0 = hb.add_vertex(half_ellipse.point(0.0));
        let h1 = hb.add_vertex(half_ellipse.point(pi));
        let arc = hb
            .add_edge(
                Curve3::Ellipse(half_ellipse.clone()),
                (0.0, pi),
                h0,
                h1,
                &tols(),
            )
            .unwrap();
        let chord = chord_edge(
            &mut hb,
            h1,
            h0,
            half_ellipse.point(pi),
            half_ellipse.point(0.0),
        );
        let half_face = hb
            .add_face(
                plane_z0_surface(),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: arc,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: chord,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let half_body = hb.build();
        let area = crate::measure::face_area(
            &half_body,
            &FaceUse {
                face: half_face,
                sense: Sense::Forward,
            },
            &tols(),
        )
        .unwrap();
        assert!((area - 1.5 * pi).abs() < 1e-12, "half ellipse area {area}");

        // Parabola arc from u = 0 to 2 against its chord: area 1/3.
        let parabola = Parabola3::try_new(Point3::origin(), n, 1.0).unwrap();
        let mut pb = BodyBuilder::new();
        let p0 = pb.add_vertex(parabola.point(0.0));
        let p1 = pb.add_vertex(parabola.point(2.0));
        let p_arc = pb
            .add_edge(
                Curve3::Parabola(parabola.clone()),
                (0.0, 2.0),
                p0,
                p1,
                &tols(),
            )
            .unwrap();
        let p_chord = chord_edge(&mut pb, p1, p0, parabola.point(2.0), parabola.point(0.0));
        let p_face = pb
            .add_face(
                plane_z0_surface(),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: p_arc,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: p_chord,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let p_body = pb.build();
        let signed = loop_uv_signed_area(&p_body, p_face, 0).unwrap();
        assert!(
            (signed + 1.0 / 3.0).abs() < 1e-12,
            "parabola signed {signed}"
        );
        let area = crate::measure::face_area(
            &p_body,
            &FaceUse {
                face: p_face,
                sense: Sense::Forward,
            },
            &tols(),
        )
        .unwrap();
        assert!((area - 1.0 / 3.0).abs() < 1e-12, "parabola area {area}");
        let oriented = orient_face_loops(&p_body, p_face, &[true]).unwrap();
        assert_eq!(oriented[0].uses[0].sense, Sense::Reversed);

        // Hyperbola arc from u = 0 to 1 against its chord:
        // area a b (sinh(1) - 1) / 2.
        let hyperbola = Hyperbola3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
            1.0,
        )
        .unwrap();
        let mut hb = BodyBuilder::new();
        let hv0 = hb.add_vertex(hyperbola.point(0.0));
        let hv1 = hb.add_vertex(hyperbola.point(1.0));
        let h_arc = hb
            .add_edge(
                Curve3::Hyperbola(hyperbola.clone()),
                (0.0, 1.0),
                hv0,
                hv1,
                &tols(),
            )
            .unwrap();
        let h_chord = chord_edge(
            &mut hb,
            hv1,
            hv0,
            hyperbola.point(1.0),
            hyperbola.point(0.0),
        );
        let h_face = hb
            .add_face(
                plane_z0_surface(),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: h_arc,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: h_chord,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let h_body = hb.build();
        let signed = loop_uv_signed_area(&h_body, h_face, 0).unwrap();
        let expected = 1.0 - ocad_math::deterministic::sinh(1.0);
        assert!(
            (signed - expected).abs() < 1e-12,
            "hyperbola signed {signed} expected {expected}"
        );
        let area = crate::measure::face_area(
            &h_body,
            &FaceUse {
                face: h_face,
                sense: Sense::Forward,
            },
            &tols(),
        )
        .unwrap();
        assert!(
            (area + expected).abs() < 1e-12,
            "hyperbola area {area} expected {}",
            -expected
        );
        let oriented = orient_face_loops(&h_body, h_face, &[true]).unwrap();
        assert_eq!(oriented[0].uses[0].sense, Sense::Reversed);
    }
    /// A torus patch point on its latitude boundary: the sampled boundary
    /// polyline's chord deflection exceeds the default confirmation band, so
    /// the exact Edge check must run, and the periodic parameter window must
    /// not wrap a boundary value lying just below the chain minimum.
    #[test]
    fn torus_latitude_boundary_point_classifies_on_the_face() {
        let big = 100.0;
        let tube = 30.0;
        let torus = ocad_geom::Torus::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            big,
            tube,
        )
        .unwrap();
        let surface = Surface::Torus(torus.clone());
        let (u0, u1) = (0.0f64, 1.0f64);
        let (v0, v1) = (0.3f64, 0.5f64);
        let point = |u: f64, v: f64| surface.point(u, v).unwrap();
        let mut b = BodyBuilder::new();
        let v00 = b.add_vertex(point(u0, v0));
        let v10 = b.add_vertex(point(u1, v0));
        let v11 = b.add_vertex(point(u1, v1));
        let v01 = b.add_vertex(point(u0, v1));
        let latitude = |v: f64| {
            let ring = big + tube * v.cos();
            Circle3::try_new(
                Point3::new(0.0, 0.0, tube * v.sin()),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                ring,
            )
            .unwrap()
        };
        let meridian = |u: f64| {
            let radial = Vector3::new(u.cos(), u.sin(), 0.0);
            Circle3::try_new(
                Point3::from(radial * big),
                radial,
                Vector3::new(0.0, 0.0, 1.0),
                tube,
            )
            .unwrap()
        };
        let bottom = b
            .add_edge(Curve3::Circle(latitude(v0)), (u0, u1), v00, v10, &tols())
            .unwrap();
        let right = b
            .add_edge(Curve3::Circle(meridian(u1)), (v0, v1), v10, v11, &tols())
            .unwrap();
        let top = b
            .add_edge(Curve3::Circle(latitude(v1)), (u0, u1), v01, v11, &tols())
            .unwrap();
        let left = b
            .add_edge(Curve3::Circle(meridian(u0)), (v0, v1), v00, v01, &tols())
            .unwrap();
        let face = b
            .add_face(
                surface.clone(),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: bottom,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: right,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: top,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: left,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let domain = SweptFaceDomain::new(&body, face).unwrap();
        let (u, v) = surface_to_uv(&surface, point(0.5, v0)).unwrap();
        let side = domain.classify(u, v - 1.0e-15, &tols()).unwrap();
        assert!(
            matches!(side, DomainSide::OnBoundary | DomainSide::Inside),
            "boundary point classified {side:?}"
        );
        let side_inside = domain.classify(0.5, v0 + 0.05, &tols()).unwrap();
        assert_eq!(side_inside, DomainSide::Inside);
        assert_eq!(domain.exact_periodic_inside(0.5, 0.4), Some(true));
        assert_eq!(domain.exact_periodic_inside(0.5, 0.6), Some(false));
    }

    /// A non-canonical offset carrier (spline basis) projects through the
    /// generic Gauss-Newton foot on the carrier's own parameterization, and
    /// an analytic-basis offset still routes through its canonical form.
    #[test]
    fn offset_carrier_projection_covers_spline_and_analytic_bases() {
        // Spline basis: the corpus ruled Bezier patch offset by +1.
        let row0 = [(0.0, 0.0, 0.0), (0.0, 5.0, 5.0), (2.0, 14.0, 3.0)];
        let row1 = [(10.0, -5.0, -3.0), (13.0, 3.0, 0.0), (12.0, 10.0, 5.0)];
        let mut controls = Vec::new();
        for row in [row0, row1] {
            for (x, y, z) in row {
                controls.push(nalgebra::Vector4::new(x, y, z, 1.0));
            }
        }
        let spline = ocad_geom::BSplineSurface::try_new(
            2,
            1,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let carrier = Surface::Offset(Box::new(ocad_brep::OffsetSurface {
            basis: Surface::Spline(spline.clone()),
            distance: 1.0,
        }));
        let (u0, v0) = (0.3, 0.7);
        let on_carrier = carrier.point(u0, v0).unwrap();
        let (u, v) = surface_to_uv(&carrier, on_carrier).unwrap();
        assert!(
            (u - u0).abs() < 1.0e-5 && (v - v0).abs() < 1.0e-5,
            "({u}, {v})"
        );
        let back = uv_to_surface_point(&carrier, u, v).unwrap();
        assert!((back - on_carrier).norm() < 1.0e-6);
        // A point clearly off the carrier keeps a typed failure.
        let off = on_carrier + nalgebra::Vector3::new(0.0, 0.0, 50.0);
        assert!(surface_to_uv(&carrier, off).is_err());

        // Analytic basis: the cylinder offset keeps its canonical route.
        let cylinder = ocad_geom::Cylinder::try_new(
            nalgebra::Point3::origin(),
            nalgebra::Vector3::new(0.0, 0.0, 1.0),
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
            2.0,
        )
        .unwrap();
        let offset_cyl = Surface::Offset(Box::new(ocad_brep::OffsetSurface {
            basis: Surface::Cylinder(cylinder),
            distance: 1.0,
        }));
        let (cu, cv) = (1.2, 3.0);
        let point = offset_cyl.point(cu, cv).unwrap();
        let (u, v) = surface_to_uv(&offset_cyl, point).unwrap();
        assert!(
            (u - cu).abs() < 1.0e-6 && (v - cv).abs() < 1.0e-6,
            "({u}, {v})"
        );
    }
    fn test_cone() -> Cone {
        Cone::try_new(
            Point3::origin(),
            Vector3::z(),
            Vector3::x(),
            Vector3::y(),
            std::f64::consts::FRAC_PI_4,
        )
        .unwrap()
    }

    /// A cone ruling through the apex has an undefined longitude at the
    /// apex; the ruling longitude comes from the midpoint and the v-span
    /// from the endpoints.
    #[test]
    fn cone_ruling_line_reads_longitude_at_midpoint_not_apex() {
        let cone = test_cone();
        let surface = Surface::Cone(cone.clone());
        let v = 10.0;
        let base = cone.apex() + cone.axis() * v + cone.y_dir() * (v * cone.semi_angle().tan());
        let delta = base - cone.apex();
        let len = delta.norm();
        let line = Line3::try_new(cone.apex(), delta / len).unwrap();
        let curve = Curve3::Line(line);
        let (u, (v0, v1)) = line_uv_span(&surface, &curve, (0.0, len), &tols()).unwrap();
        assert!(
            angle_diff(u, std::f64::consts::FRAC_PI_2).abs() < 1.0e-9,
            "u={u}"
        );
        assert!(
            v0.abs() < 1.0e-9 && (v1 - v).abs() < 1.0e-9,
            "v=({v0},{v1})"
        );
    }

    /// A cone seam ruling accepts endpoint longitude roundoff within the
    /// linear tolerance.
    #[test]
    fn cone_ruling_tolerates_seam_longitude_roundoff() {
        let cone = test_cone();
        let surface = Surface::Cone(cone.clone());
        let tan = cone.semi_angle().tan();
        let p0 = cone.apex() + cone.axis() + cone.x_dir() * tan;
        let eps: f64 = 5.0e-12;
        let radial = cone.x_dir() * eps.cos() + cone.y_dir() * eps.sin();
        let p1 = cone.apex() + cone.axis() * 2.0 + radial * (2.0 * tan);
        let delta = p1 - p0;
        let len = delta.norm();
        let line = Line3::try_new(p0, delta / len).unwrap();
        let curve = Curve3::Line(line);
        let (u, _) = line_uv_span(&surface, &curve, (0.0, len), &tols()).unwrap();
        assert!(angle_diff(u, 0.0).abs() < 1.0e-9, "u={u}");
    }

    /// A cone latitude arc's parameter origin is the circle frame's own
    /// zero, not the cone's u zero; the boundary distance reads the arc's
    /// actual longitude.
    #[test]
    fn cone_latitude_arc_uses_circle_frame_longitude() {
        let cone = test_cone();
        let surface = Surface::Cone(cone.clone());
        let v = 10.0;
        let radius = v * cone.semi_angle().tan();
        let center = cone.apex() + cone.axis() * v;
        let circle = Circle3::try_new(center, Vector3::y(), -Vector3::x(), radius).unwrap();
        let curve = Curve3::Circle(circle);
        let dist = edge_uv_distance(
            &surface,
            &curve,
            (0.0, std::f64::consts::FRAC_PI_2),
            0.75 * std::f64::consts::PI,
            v,
            &tols(),
        )
        .unwrap();
        assert!(dist < 1.0e-9, "dist={dist}");
    }

    /// A latitude rim on a cone whose frame is indirect (x cross y
    /// opposite the axis, as the file records may carry): the arc sweep
    /// still follows the u parameter, so a ray through the rim counts.
    #[test]
    fn cone_latitude_arc_on_indirect_frame_counts_crossing() {
        let cone = Cone::try_new(
            Point3::origin(),
            Vector3::y(),
            Vector3::x(),
            Vector3::z(),
            0.5,
        )
        .unwrap();
        let surface = Surface::Cone(cone.clone());
        let v_rim = 10.0;
        let radius = v_rim * cone.semi_angle().tan();
        let center = cone.apex() + cone.axis() * v_rim;
        let circle = Circle3::try_new(center, Vector3::x(), Vector3::z(), radius).unwrap();
        let curve = Curve3::Circle(circle);
        let (_, sweep) = arc_extent(
            &surface,
            match &curve {
                Curve3::Circle(c) => c,
                _ => unreachable!(),
            },
            (0.0, std::f64::consts::PI),
        );
        assert!(sweep > 0.0, "sweep={sweep}");
        let count = count_ray_crossing(
            &surface,
            &curve,
            (0.0, std::f64::consts::PI),
            0.6 * std::f64::consts::PI,
            0.5 * v_rim,
            &tols(),
        )
        .unwrap();
        assert_eq!(count, 1);
    }

    /// A ray through the vertex two arcs of a rim share counts once, on
    /// either side of rounding and whichever way each arc runs.
    #[test]
    fn a_shared_rim_vertex_counts_once() {
        use std::f64::consts::{FRAC_PI_2, PI};
        let cone = test_cone();
        let radius = 10.0 * cone.semi_angle().tan();
        let center = cone.apex() + cone.axis() * 10.0;
        let wall = Cylinder::try_new(cone.apex(), cone.axis(), cone.x_dir(), cone.y_dir(), radius);
        let ahead = Circle3::try_new(center, cone.x_dir(), cone.y_dir(), radius).unwrap();
        let back = Circle3::try_new(center, cone.y_dir(), cone.x_dir(), radius).unwrap();
        // The quarter up to the vertex and the one past it, each both ways.
        let before = [(&ahead, (0.0, FRAC_PI_2)), (&back, (0.0, FRAC_PI_2))];
        let after = [(&ahead, (FRAC_PI_2, PI)), (&back, (-FRAC_PI_2, 0.0))];
        for surface in [Surface::Cone(cone), Surface::Cylinder(wall.unwrap())] {
            for u in [FRAC_PI_2 - 1.0e-14, FRAC_PI_2, FRAC_PI_2 + 1.0e-14] {
                let count = |(circle, range): (&Circle3, (f64, f64))| {
                    let curve = Curve3::Circle(circle.clone());
                    count_ray_crossing(&surface, &curve, range, u, 5.0, &tols()).unwrap()
                };
                for first in before {
                    for second in after {
                        assert_eq!(count(first) + count(second), 1, "{surface:?} at {u}");
                    }
                }
            }
        }
    }

    /// An offset-over-extrusion carrier (spline basis, unbounded ruling
    /// axis) projects through the deterministic mid-profile seed without a
    /// caller seed.
    #[test]
    fn offset_extrusion_carrier_projects_without_a_seed() {
        let row0 = [(0.0, 0.0, 0.0), (0.0, 5.0, 5.0), (2.0, 14.0, 3.0)];
        let row1 = [(10.0, -5.0, -3.0), (13.0, 3.0, 0.0), (12.0, 10.0, 5.0)];
        let mut controls = Vec::new();
        for row in [row0, row1] {
            for (x, y, z) in row {
                controls.push(nalgebra::Vector4::new(x, y, z, 1.0));
            }
        }
        let spline = ocad_geom::BSplineSurface::try_new(
            2,
            1,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let iso = spline.iso_curve_v(0.0).unwrap();
        let extrusion = ocad_brep::ExtrusionSurface::try_new(
            Curve3::Spline(iso),
            nalgebra::Vector3::new(0.0, 0.0, 20.0),
        )
        .unwrap();
        let carrier = Surface::Offset(Box::new(ocad_brep::OffsetSurface {
            basis: Surface::Extrusion(extrusion),
            distance: 1.0,
        }));
        let (u0, v0) = (0.4, 7.0);
        let on_carrier = carrier.point(u0, v0).unwrap();
        let (u, v) = surface_to_uv(&carrier, on_carrier).unwrap();
        assert!(
            (u - u0).abs() < 1.0e-4 && (v - v0).abs() < 1.0e-4,
            "({u}, {v})"
        );
    }
}
