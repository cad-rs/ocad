//! Point classification against a solid (E-09 slice): ray parity with a
//! deterministic direction-retry ladder, in the shape of the reference's
//! solid classifier and springrep's nine fallback directions: a ray that
//! grazes an edge or touches a face
//! tangentially is abandoned, never guessed; the answer must come from a
//! clean ray or be reported as undecidable.

use std::collections::BTreeMap;

use nalgebra::{Point3, Vector3, vector};
use ocad_brep::Body;
use ocad_kernel::fast_path::{self, PathId};
use ocad_math::Tolerances;
use ocad_topo::{FaceId, SolidId};

use crate::domain::{
    DomainError, DomainSide, SweptFaceDomain, point_in_domain, surface_to_uv,
    swept_ray_carrier_hits_in, swept_surface_distance, uv_to_surface_point,
};

/// Classification result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PointClass {
    /// Strictly inside the solid.
    Inside,
    /// Strictly outside the solid.
    Outside,
    /// On the solid's boundary (within tolerance of a face interior or an
    /// edge).
    OnBoundary,
}

/// Classification failures, all typed.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum ClassifyError {
    /// The surface kinds are outside the supported slice.
    #[error("classification does not support this geometry")]
    Unsupported,
    /// A referenced entity has no bound geometry.
    #[error("entity has no bound geometry")]
    Missing,
    /// Every retry direction produced a degenerate ray.
    #[error("classification is undecidable with the available ray directions")]
    Undecidable,
}

/// Whether `q`, a point of the plane a carrier lies in, lies on the carrier
/// itself: a spline patch or an extrusion recognised as a plane covers only
/// part of that plane, and the inverse of a point beyond it clamps onto its
/// rim, where the face's domain would then claim it.
fn on_carrier(
    surface: &ocad_brep::Surface,
    q: Point3<f64>,
    tol: f64,
) -> Result<bool, ClassifyError> {
    if matches!(surface, ocad_brep::Surface::Plane(_)) {
        return Ok(true);
    }
    let (u, v) = surface_to_uv(surface, q).map_err(|_| ClassifyError::Unsupported)?;
    let foot = crate::domain::uv_to_surface_point(surface, u, v).map_err(domain_map)?;
    Ok((foot - q).norm() <= 4.0 * tol)
}

/// Distance from a point to a supported surface (plane: signed plane
/// offset; cylinder: radial distance minus radius; swept carriers: the
/// projection foot's distance — the carrier minimum, unsigned).
fn surface_distance_reduced(
    surface: &ocad_brep::Surface,
    p: Point3<f64>,
) -> Result<Option<f64>, ClassifyError> {
    if let Some(plane) = crate::domain::geometric_plane(surface) {
        return Ok(Some((p - plane.origin()).dot(&plane.normal())));
    }
    match surface {
        ocad_brep::Surface::Cylinder(s) => {
            let d = p - s.origin();
            let along = d.dot(&s.axis());
            let radial = (d - along * s.axis()).norm();
            Ok(Some(radial - s.radius()))
        }
        ocad_brep::Surface::Cone(s) => {
            let d = p - s.apex();
            let v = d.dot(&s.axis());
            let radial = (d - v * s.axis()).norm();
            let angle = s.semi_angle().abs();
            Ok(Some(radial * angle.cos() - v.abs() * angle.sin()))
        }
        ocad_brep::Surface::Sphere(s) => Ok(Some((p - s.center()).norm() - s.radius())),
        ocad_brep::Surface::Torus(s) => {
            let d = p - s.center();
            let z = d.dot(&s.z_dir());
            let rho = d.dot(&s.x_dir()).hypot(d.dot(&s.y_dir()));
            let dr = rho - s.major_radius();
            Ok(Some((dr * dr + z * z).sqrt() - s.minor_radius()))
        }
        ocad_brep::Surface::Extrusion(_) | ocad_brep::Surface::Revolution(_) => {
            swept_surface_distance(surface, p)
                .map(Some)
                .map_err(domain_map)
        }
        ocad_brep::Surface::Spline(s) => {
            let (u, v) = surface_to_uv(surface, p).map_err(domain_map)?;
            // A solve landing on the carrier's extension measures from the
            // patch rim.
            let ((u0, u1), (v0, v1)) = s.domain();
            let (u, v) = (u.clamp(u0, u1), v.clamp(v0, v1));
            let foot = crate::domain::uv_to_surface_point(surface, u, v).map_err(domain_map)?;
            Ok(Some((p - foot).norm()))
        }
        _ => Ok(None),
    }
}

fn surface_distance(surface: &ocad_brep::Surface, p: Point3<f64>) -> Result<f64, ClassifyError> {
    if let Some(distance) = fast_path::attempt_result(PathId::SurfaceDistance, || {
        surface_distance_reduced(surface, p)
    })? {
        return Ok(distance);
    }
    let (u, v) = surface_to_uv(surface, p).map_err(domain_map)?;
    let foot = crate::domain::uv_to_surface_point(surface, u, v).map_err(domain_map)?;
    Ok((p - foot).norm())
}

/// One ray-face crossing with its carrier point and domain side.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RayFaceHit {
    /// Ray parameter (distance for a unit direction).
    pub distance: f64,
    /// Point on the carrier.
    pub point: Point3<f64>,
    /// Carrier parameters at `point`.
    pub uv: (f64, f64),
    /// Where `point` lies in the face's trimmed domain.
    pub side: DomainSide,
}

/// All crossings of a ray with one face's carrier.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RayFaceHits {
    /// Crossings sorted by distance.
    pub hits: Vec<RayFaceHit>,
    /// A tangent/degenerate hit or a boundary/carrier-domain graze; callers
    /// needing a clean decision must not decide from this result.
    pub grazing: bool,
    /// The ray runs along a free-form face so closely that it may cross it
    /// twice where one crossing was found, or none.
    pub skims: bool,
}

/// Casts a ray against one face's carrier and classifies every hit in the
/// face's trimmed domain. `direction` must be a unit vector; the caller
/// owns the domain query for swept faces only through this entry.
pub fn ray_face_hits(
    body: &Body,
    face: ocad_topo::FaceId,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    t: &Tolerances,
) -> Result<RayFaceHits, ClassifyError> {
    ray_face_hits_prepared(body, face, origin, direction, t, None, None)
}

/// [`ray_face_hits`] with caller-cached swept-face domain and spline seed
/// grid tables. A `None` table is built on demand for the face when its
/// carrier needs one.
pub fn ray_face_hits_prepared(
    body: &Body,
    face: ocad_topo::FaceId,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    t: &Tolerances,
    swept: Option<&SweptFaceDomain>,
    spline_grid: Option<&SplineRayGrid>,
) -> Result<RayFaceHits, ClassifyError> {
    let owned;
    let swept = match swept {
        Some(domain) => Some(domain),
        None => {
            owned = SweptFaceDomain::prepare_for_face(body, face).map_err(domain_map)?;
            owned.as_ref()
        }
    };
    ray_face_hits_with_swept(body, face, origin, direction, t, swept, spline_grid)
}

#[allow(clippy::too_many_arguments)]
fn push_domain_hit(
    out: &mut RayFaceHits,
    body: &Body,
    face: ocad_topo::FaceId,
    surface: &ocad_brep::Surface,
    swept: Option<&SweptFaceDomain>,
    q: Point3<f64>,
    distance: f64,
    t: &Tolerances,
) -> Result<(), ClassifyError> {
    let uv = surface_to_uv(surface, q).map_err(|_| ClassifyError::Unsupported)?;
    push_domain_uv_hit(out, body, face, swept, uv, q, distance, t)
}

/// Appends one ray crossing whose surface parameters are already known.
#[allow(clippy::too_many_arguments)]
fn push_domain_uv_hit(
    out: &mut RayFaceHits,
    body: &Body,
    face: ocad_topo::FaceId,
    swept: Option<&SweptFaceDomain>,
    uv: (f64, f64),
    point: Point3<f64>,
    distance: f64,
    t: &Tolerances,
) -> Result<(), ClassifyError> {
    let side = if let Some(domain) = swept {
        match domain.classify(uv.0, uv.1, t) {
            Ok(side) => side,
            Err(DomainError::Unsupported) => {
                out.grazing = true;
                return Ok(());
            }
            Err(DomainError::Missing) => return Err(ClassifyError::Missing),
        }
    } else {
        match point_in_domain(body, face, uv.0, uv.1, t) {
            Ok(side) => side,
            Err(DomainError::Unsupported) => {
                out.grazing = true;
                return Ok(());
            }
            Err(DomainError::Missing) => return Err(ClassifyError::Missing),
        }
    };
    out.hits.push(RayFaceHit {
        distance,
        point,
        uv,
        side,
    });
    Ok(())
}

/// Where a line meets a torus whose tube reaches past its axis, each sheet on
/// its own: the distance, and the parameters there. A narrow ring has the two
/// so near each other that their common quartic has all but double roots.
/// `None` where the line touches a sheet.
fn spindle_hits(
    torus: &ocad_geom::Torus,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    t: &Tolerances,
) -> Option<Vec<(f64, (f64, f64))>> {
    let (major, minor) = (torus.major_radius(), torus.minor_radius());
    let axes = [torus.x_dir(), torus.y_dir(), torus.z_dir()];
    let arm = origin - torus.center();
    let [ox, oy, oz] = axes.map(|axis| arm.dot(&axis));
    let [dx, dy, dz] = axes.map(|axis| direction.dot(&axis));
    // The squares of the distances from the centre and from the axis.
    let square = direction.norm_squared();
    let (half, rest) = (ox * dx + oy * dy + oz * dz, arm.norm_squared());
    let (wa, wb, wc) = (dx * dx + dy * dy, ox * dx + oy * dy, ox * ox + oy * oy);
    let spread = half * half - square * (rest - (major + minor).powi(2));
    if spread <= 0.0 {
        return Some(Vec::new());
    }
    let whole = [-1.0, 1.0].map(|sign| (sign * spread.sqrt() - half) / square);
    let level = |s: f64| (wa * s * s + 2.0 * wb * s + wc).max(0.0).sqrt();
    let between = |f: &dyn Fn(f64) -> f64, mut from: f64, mut to: f64| {
        let rising = f(to) > 0.0;
        for _ in 0..200 {
            let middle = 0.5 * (from + to);
            if middle <= from || middle >= to {
                break;
            }
            if (f(middle) > 0.0) == rising {
                to = middle;
            } else {
                from = middle;
            }
        }
        0.5 * (from + to)
    };
    let mut hits = Vec::new();
    // The outer sheet, where the ring's radius is taken off, and the inner.
    for sheet in [-1.0, 1.0] {
        let off = |s: f64| {
            square * s * s + 2.0 * half * s + rest + major * major - minor * minor
                + sheet * 2.0 * major * level(s)
        };
        let slope = |s: f64| {
            let level = level(s).max(f64::MIN_POSITIVE);
            2.0 * (square * s + half) + sheet * 2.0 * major * (wa * s + wb) / level
        };
        // Parted where the slope stops growing or falling, and then where it
        // is level, each part crosses the sheet once at most.
        let mut parts = vec![whole[0]];
        let bend = (major * (wa * wc - wb * wb).max(0.0) / square).cbrt();
        let reach = wb * wb - wa * (wc - bend * bend);
        if sheet < 0.0 && wa > 0.0 && reach > 0.0 {
            parts.extend([-1.0, 1.0].map(|sign| (sign * reach.sqrt() - wb) / wa));
        }
        parts.retain(|s| (whole[0]..whole[1]).contains(s));
        parts.push(whole[1]);
        let mut stops = vec![whole[0]];
        for pair in parts.windows(2) {
            if slope(pair[0]) * slope(pair[1]) < 0.0 {
                let level = between(&slope, pair[0], pair[1]);
                if off(level).abs() <= 2.0 * minor * t.linear {
                    return None;
                }
                stops.push(level);
            }
            stops.push(pair[1]);
        }
        for pair in stops.windows(2) {
            if (off(pair[0]) > 0.0) == (off(pair[1]) > 0.0) {
                continue;
            }
            let s = between(&off, pair[0], pair[1]);
            let atan2 = ocad_math::deterministic::atan2;
            let angle = |y: f64, x: f64| atan2(y, x).rem_euclid(std::f64::consts::TAU);
            let (x, y, z) = (ox + s * dx, oy + s * dy, oz + s * dz);
            let u = angle(-sheet * y, -sheet * x);
            hits.push((s, (u, angle(z, -sheet * level(s) - major))));
        }
    }
    Some(hits)
}

fn ray_face_hits_with_swept(
    body: &Body,
    face: ocad_topo::FaceId,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    t: &Tolerances,
    swept: Option<&SweptFaceDomain>,
    spline_grid: Option<&SplineRayGrid>,
) -> Result<RayFaceHits, ClassifyError> {
    let geometry = body.face(face).map_err(|_| ClassifyError::Missing)?;
    let mut out = RayFaceHits::default();
    let plane_surface = crate::domain::geometric_plane(&geometry.surface);
    if let Some(s) = plane_surface {
        let denom = direction.dot(&s.normal());
        if denom.abs() > t.angular {
            let s_star = (s.origin() - origin).dot(&s.normal()) / denom;
            if s_star > t.linear {
                let q = origin + s_star * direction;
                if on_carrier(&geometry.surface, q, geometry.tolerance.max(t.linear))? {
                    push_domain_hit(&mut out, body, face, &geometry.surface, swept, q, s_star, t)?;
                }
            }
        }
        out.hits.sort_by(|a, b| a.distance.total_cmp(&b.distance));
        return Ok(out);
    }
    match &geometry.surface {
        ocad_brep::Surface::Cone(s) => {
            let axis = s.axis();
            let w = origin - s.apex();
            let va = w.dot(&axis);
            let da = direction.dot(&axis);
            let wp = w - va * axis;
            let dp = direction - da * axis;
            let tan = s.semi_angle().tan();
            let tt = tan * tan;
            let a = dp.norm_squared() - tt * da * da;
            let b = 2.0 * (wp.dot(&dp) - tt * va * da);
            let c = wp.norm_squared() - tt * va * va;
            let mut roots: Vec<f64> = Vec::new();
            if a.abs() <= 1.0e-14 {
                if b.abs() > 1.0e-14 {
                    roots.push(-c / b);
                }
            } else {
                let disc = b * b - 4.0 * a * c;
                let scale = (b * b + (4.0 * a * c).abs()).max(1.0);
                if disc < -1.0e-12 * scale {
                    return Ok(out);
                }
                if disc.abs() <= 1.0e-12 * scale {
                    out.grazing = true;
                    return Ok(out);
                }
                let root = disc.sqrt();
                roots.push((-b - root) / (2.0 * a));
                roots.push((-b + root) / (2.0 * a));
            }
            for s_star in roots {
                if s_star <= t.linear {
                    continue;
                }
                let q = origin + s_star * direction;
                push_domain_hit(&mut out, body, face, &geometry.surface, swept, q, s_star, t)?;
            }
        }
        ocad_brep::Surface::Sphere(s) => {
            let w = origin - s.center();
            let a = direction.norm_squared();
            let b = 2.0 * w.dot(&direction);
            let c = w.norm_squared() - s.radius() * s.radius();
            let disc = b * b - 4.0 * a * c;
            let scale = (b * b + (4.0 * a * c).abs()).max(1.0);
            if disc < -1.0e-12 * scale {
                return Ok(out);
            }
            if disc.abs() <= 1.0e-12 * scale {
                out.grazing = true;
                return Ok(out);
            }
            let root = disc.sqrt();
            for s_star in [(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)] {
                if s_star <= t.linear {
                    continue;
                }
                let q = origin + s_star * direction;
                push_domain_hit(&mut out, body, face, &geometry.surface, swept, q, s_star, t)?;
            }
        }
        ocad_brep::Surface::Cylinder(s) => {
            let w = origin - s.origin();
            let dw = direction - direction.dot(&s.axis()) * s.axis();
            let ww = w - w.dot(&s.axis()) * s.axis();
            let a = dw.norm_squared();
            let b = 2.0 * dw.dot(&ww);
            let c = ww.norm_squared() - s.radius() * s.radius();
            if a <= t.linear * t.linear {
                return Ok(out);
            }
            let disc = b * b - 4.0 * a * c;
            if disc < -t.linear {
                return Ok(out);
            }
            if disc.abs() <= t.linear {
                out.grazing = true;
                return Ok(out);
            }
            let root = disc.sqrt();
            for s_star in [(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)] {
                if s_star <= t.linear {
                    continue;
                }
                let q = origin + s_star * direction;
                push_domain_hit(&mut out, body, face, &geometry.surface, swept, q, s_star, t)?;
            }
        }
        ocad_brep::Surface::Torus(s) if s.minor_radius() > s.major_radius() => {
            let Some(hits) = spindle_hits(s, origin, direction, t) else {
                out.grazing = true;
                return Ok(out);
            };
            for (distance, uv) in hits {
                if distance > t.linear {
                    let q = origin + distance * direction;
                    push_domain_uv_hit(&mut out, body, face, swept, uv, q, distance, t)?;
                }
            }
        }
        ocad_brep::Surface::Torus(s) => {
            let o = origin - s.center();
            let xdir = s.x_dir();
            let ydir = s.y_dir();
            let zdir = s.z_dir();
            let (ox, oy, oz) = (o.dot(&xdir), o.dot(&ydir), o.dot(&zdir));
            let (dx, dy, dz) = (
                direction.dot(&xdir),
                direction.dot(&ydir),
                direction.dot(&zdir),
            );
            let major = s.major_radius();
            let minor = s.minor_radius();
            let a = direction.norm_squared();
            let q2 = a;
            let q1 = 2.0 * (ox * dx + oy * dy + oz * dz);
            let q0 = ox * ox + oy * oy + oz * oz + major * major - minor * minor;
            let wa = dx * dx + dy * dy;
            let wb = 2.0 * (ox * dx + oy * dy);
            let wc = ox * ox + oy * oy;
            let f4 = q2 * q2;
            let f3 = 2.0 * q2 * q1;
            let f2 = q1 * q1 + 2.0 * q2 * q0 - 4.0 * major * major * wa;
            let f1 = 2.0 * q1 * q0 - 4.0 * major * major * wb;
            let f0 = q0 * q0 - 4.0 * major * major * wc;
            let sol = ocad_math::direct_polynomial_roots::DirectPolynomialRoots::quartic(
                f4, f3, f2, f1, f0,
            );
            if !sol.is_done() || sol.infinite_roots() {
                out.grazing = true;
                return Ok(out);
            }
            let mut roots: Vec<f64> = sol.roots().to_vec();
            roots.sort_by(f64::total_cmp);
            let mut prev: Option<f64> = None;
            for s_star in roots {
                if let Some(pv) = prev
                    && (s_star - pv).abs() <= 1.0e-7
                {
                    out.grazing = true;
                    return Ok(out);
                }
                prev = Some(s_star);
                if s_star <= t.linear {
                    continue;
                }
                let q = origin + s_star * direction;
                push_domain_hit(&mut out, body, face, &geometry.surface, swept, q, s_star, t)?;
            }
        }
        ocad_brep::Surface::Spline(spline) => {
            let bilinear = fast_path::attempt(PathId::BilinearRayHits, || {
                bilinear_ray_hits(spline, origin, direction, t)
            });
            let hits = match bilinear {
                Some(Ok(hits)) => hits,
                Some(Err(())) => {
                    out.grazing = true;
                    return Ok(out);
                }
                None => {
                    let built;
                    let grid = match spline_grid {
                        Some(grid) => grid,
                        None => {
                            built = SplineRayGrid::new(spline);
                            match &built {
                                Some(grid) => grid,
                                None => return Err(ClassifyError::Unsupported),
                            }
                        }
                    };
                    let (hits, grazing, skims) =
                        spline_ray_hits(spline, grid, origin, direction, t);
                    out.skims |= skims;
                    if grazing {
                        out.grazing = true;
                    }
                    hits
                }
            };
            for (u, v) in hits {
                let Ok(q) = spline.point(u, v) else {
                    out.grazing = true;
                    return Ok(out);
                };
                let distance = (q - origin).dot(&direction);
                if distance <= t.linear {
                    continue;
                }
                push_domain_uv_hit(&mut out, body, face, swept, (u, v), q, distance, t)?;
            }
        }
        ocad_brep::Surface::Extrusion(_) | ocad_brep::Surface::Revolution(_) => {
            let domain = swept.ok_or(ClassifyError::Missing)?;
            let ((u0, u1), (v0, v1)) = domain.parameter_bounds();
            let hits = match swept_ray_carrier_hits_in(
                &geometry.surface,
                origin,
                direction,
                t,
                Some((u0, u1)),
                Some((v0, v1)),
            ) {
                Ok(hits) => hits,
                Err(DomainError::Unsupported) => {
                    out.grazing = true;
                    return Ok(out);
                }
                Err(e) => return Err(domain_map(e)),
            };
            for (u, v) in hits {
                let point = uv_to_surface_point(&geometry.surface, u, v).map_err(domain_map)?;
                let distance = (point - origin).dot(&direction);
                push_domain_uv_hit(
                    &mut out,
                    body,
                    face,
                    Some(domain),
                    (u, v),
                    point,
                    distance,
                    t,
                )?;
            }
        }
        _ => return Err(ClassifyError::Unsupported),
    }
    out.hits.sort_by(|a, b| a.distance.total_cmp(&b.distance));
    Ok(out)
}

/// One ray-face crossing count, or degenerate. A domain-level grazing
/// (tangent-level plane hit, ray along a ruling) marks the *ray*
/// degenerate — the reference classifier
/// discards such rays and retries the next direction — so it comes back
/// as `Err(())`, not as a hard error. With the count comes whether the ray
/// skims the face.
fn ray_face_crossings(
    body: &Body,
    face: ocad_topo::FaceId,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    t: &Tolerances,
    (swept, spline_grid): (Option<&SweptFaceDomain>, Option<&SplineRayGrid>),
) -> Result<Result<(usize, bool), ()>, ClassifyError> {
    let result = ray_face_hits_with_swept(body, face, origin, direction, t, swept, spline_grid)?;
    if result.grazing {
        return Ok(Err(()));
    }
    let mut count = 0usize;
    for hit in result.hits {
        match hit.side {
            DomainSide::Inside => count += 1,
            DomainSide::Outside => {}
            DomainSide::OnBoundary => return Ok(Err(())),
        }
    }
    Ok(Ok((count, result.skims)))
}

/// A reusable sample grid over a spline surface's parameter domain for ray
/// intersection seeding. Built once per face and passed to
/// [`ray_face_hits_prepared`].
#[derive(Debug, Clone)]
pub struct SplineRayGrid {
    u_range: (f64, f64),
    v_range: (f64, f64),
    /// Cells along each parameter.
    cells: [usize; 2],
    points: Vec<Point3<f64>>,
    lo: Point3<f64>,
    hi: Point3<f64>,
    /// The boxes of the rows of cells at each step of the first parameter,
    /// or of the second where `strips_along_v`.
    strips: Vec<(Point3<f64>, Point3<f64>)>,
    strips_along_v: bool,
}

impl SplineRayGrid {
    /// Samples the spline surface on a deterministic grid over its full
    /// domain; returns `None` if the surface cannot be evaluated.
    pub fn new(spline: &ocad_geom::BSplineSurface) -> Option<Self> {
        let ((u0, u1), (v0, v1)) = spline.domain();
        if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite())
            || u1 <= u0
            || v1 <= v0
        {
            return None;
        }
        // A long strip of many pieces takes the cells its width has no use for.
        const LEAST: usize = 16;
        const MOST: usize = 64;
        let wanted = [spline.n_u(), spline.n_v()].map(|n| (4 * n).max(LEAST));
        let spare = |other: usize| MOST * MOST / other.min(MOST);
        let mut cells = [
            wanted[0].min(spare(wanted[1])),
            wanted[1].min(spare(wanted[0])),
        ];
        // One straight across that turns too far within a cell, as a thread's
        // flank does, needs few cells there, and the rest along its turns.
        const TURN: f64 = 0.25;
        const ACROSS: usize = 4;
        const LONGEST: usize = MOST * MOST / ACROSS;
        let straight = [
            spline.n_u() == 2 && spline.degree_u() == 1,
            spline.n_v() == 2 && spline.degree_v() == 1,
        ];
        for along in 0..2 {
            let turns = || (turning(spline, along) / TURN).ceil() as usize;
            if straight[1 - along] && wanted[along] > cells[along] && turns() > cells[along] {
                cells[along] = wanted[along].min(LONGEST);
                cells[1 - along] = ACROSS;
            }
        }
        let mut points = Vec::with_capacity((cells[0] + 1) * (cells[1] + 1));
        let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for i in 0..=cells[0] {
            let u = u0 + (u1 - u0) * i as f64 / cells[0] as f64;
            for j in 0..=cells[1] {
                let v = v0 + (v1 - v0) * j as f64 / cells[1] as f64;
                let p = spline.point(u, v).ok()?;
                if !p.coords.iter().all(|x| x.is_finite()) {
                    return None;
                }
                lo = Point3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
                hi = Point3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
                points.push(p);
            }
        }
        let strips_along_v = cells[1] > cells[0];
        let row = cells[1] + 1;
        let (long, across) = if strips_along_v {
            (cells[1], cells[0])
        } else {
            (cells[0], cells[1])
        };
        let strips = (0..long)
            .map(|k| {
                let corners = (0..=across).flat_map(|m| [(k, m), (k + 1, m)]);
                corners
                    .map(|(k, m)| {
                        if strips_along_v {
                            points[m * row + k]
                        } else {
                            points[k * row + m]
                        }
                    })
                    .fold(
                        (
                            Point3::from([f64::INFINITY; 3]),
                            Point3::from([f64::NEG_INFINITY; 3]),
                        ),
                        |(lo, hi), p| (lo.inf(&p), hi.sup(&p)),
                    )
            })
            .collect();
        Some(Self {
            u_range: (u0, u1),
            v_range: (v0, v1),
            cells,
            points,
            lo,
            hi,
            strips,
            strips_along_v,
        })
    }

    fn uv(&self, i: usize, j: usize) -> (f64, f64) {
        let u =
            self.u_range.0 + (self.u_range.1 - self.u_range.0) * i as f64 / self.cells[0] as f64;
        let v =
            self.v_range.0 + (self.v_range.1 - self.v_range.0) * j as f64 / self.cells[1] as f64;
        (u, v)
    }
}

/// How far the first row of a surface's controls turns in all, one way or the
/// other.
fn turning(spline: &ocad_geom::BSplineSurface, way: usize) -> f64 {
    let (count, stride) = [(spline.n_u(), 1), (spline.n_v(), spline.n_u())][way];
    let row = spline.controls().iter().step_by(stride).take(count);
    let places: Vec<_> = row.map(|c| c.xyz()).collect();
    let steps: Vec<_> = places
        .windows(2)
        .map(|pair| pair[1] - pair[0])
        .filter(|step| step.norm() > 1.0e-12)
        .collect();
    steps.windows(2).map(|pair| pair[0].angle(&pair[1])).sum()
}

/// How often a cell the ray meets is quartered when its crossing is not found.
const RAY_CELL_DEPTH: u32 = 4;

fn line_meets_box(
    origin: Point3<f64>,
    direction: Vector3<f64>,
    lo: Point3<f64>,
    hi: Point3<f64>,
    tol: f64,
) -> bool {
    let mut tmin = f64::NEG_INFINITY;
    let mut tmax = f64::INFINITY;
    for axis in 0..3 {
        let o = origin[axis];
        let d = direction[axis];
        let a = lo[axis] - tol;
        let b = hi[axis] + tol;
        if d.abs() <= 1.0e-15 {
            if o < a || o > b {
                return false;
            }
        } else {
            let t1 = (a - o) / d;
            let t2 = (b - o) / d;
            let (lo_t, hi_t) = if t1 <= t2 { (t1, t2) } else { (t2, t1) };
            tmin = tmin.max(lo_t);
            tmax = tmax.min(hi_t);
            if tmin > tmax {
                return false;
            }
        }
    }
    tmax >= -tol
}

/// Ray intersections with a general spline surface, seeded from a grid of
/// surface points and refined by Newton on the two coordinates perpendicular
/// to the ray. Returns the carrier `(u, v)` pairs, whether any near-tangent
/// contact was detected, and whether the ray skims the surface.
fn spline_ray_hits(
    spline: &ocad_geom::BSplineSurface,
    grid: &SplineRayGrid,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    t: &Tolerances,
) -> (Vec<(f64, f64)>, bool, bool) {
    let mut out: Vec<(f64, f64)> = Vec::new();
    if !line_meets_box(origin, direction, grid.lo, grid.hi, t.linear + 1.0e-7) {
        return (out, false, false);
    }
    let row = grid.cells[1] + 1;
    let ep = perpendicular_unit(direction);
    let eq = direction.cross(&ep);
    let q2 = |p: Point3<f64>| {
        let w = p - origin;
        [w.dot(&ep), w.dot(&eq)]
    };
    let size_hint = (grid.hi - grid.lo).norm().max(1.0);
    let tol_res = (1.0e-7 * size_hint).max(t.linear);
    let mut grazing = false;
    let ((u0, u1), (v0, v1)) = (grid.u_range, grid.v_range);
    let clamp = |uv: (f64, f64)| -> (f64, f64) { (uv.0.clamp(u0, u1), uv.1.clamp(v0, v1)) };
    let eval = |uv: (f64, f64)| -> Option<(Point3<f64>, Vector3<f64>, Vector3<f64>)> {
        let p = spline.point(uv.0, uv.1).ok()?;
        let su = spline.u_derivative(uv.0, uv.1).ok()?;
        let sv = spline.v_derivative(uv.0, uv.1).ok()?;
        if !p.coords.iter().all(|x| x.is_finite())
            || !su.iter().all(|x| x.is_finite())
            || !sv.iter().all(|x| x.is_finite())
        {
            return None;
        }
        Some((p, su, sv))
    };
    let newton = |from: (f64, f64)| -> Option<(f64, f64)> {
        let mut uv = from;
        let mut best: Option<((f64, f64), f64)> = None;
        for _ in 0..24 {
            let (p, su, sv) = eval(uv)?;
            let f = q2(p);
            let res = f[0].hypot(f[1]);
            // On to rounding once it is close: which cell a crossing by a
            // cell's edge belongs to is told by its last digits, and
            // stopping short both cells can disown it.
            if best.is_some_and(|(_, least)| res >= least) {
                break;
            }
            best = Some((uv, res));
            if res <= 1.0e-14 * size_hint {
                break;
            }
            let (j11, j12) = (su.dot(&ep), sv.dot(&ep));
            let (j21, j22) = (su.dot(&eq), sv.dot(&eq));
            let det = j11 * j22 - j12 * j21;
            if det.abs() <= 1.0e-300 {
                break;
            }
            let du = (f[0] * j22 - f[1] * j12) / det;
            let dv = (f[1] * j11 - f[0] * j21) / det;
            uv = clamp((uv.0 - du, uv.1 - dv));
        }
        best.and_then(|(uv, res)| (res <= tol_res).then_some(uv))
    };
    // Cells to search: their corners' parameters and shadows, and how often
    // they were quartered.
    type Cell = ([(f64, f64); 2], [[f64; 2]; 4], u32);
    let mut cells: Vec<Cell> = Vec::new();
    let meets = |shadows: &[[f64; 2]; 4]| {
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for shadow in shadows {
            for a in 0..2 {
                lo[a] = lo[a].min(shadow[a]);
                hi[a] = hi[a].max(shadow[a]);
            }
        }
        let cell = ((hi[0] - lo[0]).max(hi[1] - lo[1])).max(tol_res);
        let pad = 0.25 * cell + tol_res;
        lo[0] - pad <= 0.0 && hi[0] + pad >= 0.0 && lo[1] - pad <= 0.0 && hi[1] + pad >= 0.0
    };
    let shadow = |i: usize, j: usize| q2(grid.points[i * row + j]);
    for (k, &(lo, hi)) in grid.strips.iter().enumerate() {
        // No cell of the strip reaches farther than this beyond its corners.
        let pad = 0.25 * (hi - lo).norm() + 2.0 * tol_res;
        if !line_meets_box(origin, direction, lo, hi, pad) {
            continue;
        }
        let across = if grid.strips_along_v {
            grid.cells[0]
        } else {
            grid.cells[1]
        };
        for m in 0..across {
            let (i, j) = if grid.strips_along_v { (m, k) } else { (k, m) };
            let shadows = [
                shadow(i, j),
                shadow(i + 1, j),
                shadow(i + 1, j + 1),
                shadow(i, j + 1),
            ];
            if meets(&shadows) {
                cells.push(([grid.uv(i, j), grid.uv(i + 1, j + 1)], shadows, 0));
            }
        }
    }
    // Whether the surface leans to one side of the ray all over a cell, as far
    // as its corners tell: only then can the ray cross it just once.
    let leans = |[a, b]: [(f64, f64); 2], at: (f64, f64)| -> bool {
        let lean = |uv| eval(uv).map(|(_, su, sv)| su.cross(&sv).dot(&direction) > 0.0);
        let here = lean(at);
        [a, (b.0, a.1), b, (a.0, b.1)]
            .into_iter()
            .all(|corner| lean(corner) == here)
    };
    let mut skims = false;
    while let Some(([a, b], shadows, depth)) = cells.pop() {
        let middle = (0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1));
        let slack_u = (b.0 - a.0) * 1.0e-6;
        let slack_v = (b.1 - a.1) * 1.0e-6;
        let own = newton(middle).filter(|uv| {
            uv.0 >= a.0 - slack_u
                && uv.0 <= b.0 + slack_u
                && uv.1 >= a.1 - slack_v
                && uv.1 <= b.1 + slack_v
        });
        let both_ways = !leans([a, b], own.unwrap_or(middle));
        skims |= both_ways && depth == RAY_CELL_DEPTH;
        let twice = both_ways && depth < RAY_CELL_DEPTH;
        let Some(uv) = own.filter(|_| !twice) else {
            // From the middle of a cell the ray all but skims, Newton can
            // leave it with the crossing still inside, or find one of two:
            // look closer.
            if depth < RAY_CELL_DEPTH {
                let at = |u: f64, v: f64| spline.point(u, v).ok().map(q2);
                let (u, v) = middle;
                let around = (at(u, a.1), at(b.0, v), at(u, b.1), at(a.0, v), at(u, v));
                if let (Some(south), Some(east), Some(north), Some(west), Some(centre)) = around {
                    let quarters = [
                        ([a, middle], [shadows[0], south, centre, west]),
                        ([(u, a.1), (b.0, v)], [south, shadows[1], east, centre]),
                        ([middle, b], [centre, east, shadows[2], north]),
                        ([(a.0, v), (u, b.1)], [west, centre, north, shadows[3]]),
                    ];
                    for (corners, shadows) in quarters {
                        if meets(&shadows) {
                            cells.push((corners, shadows, depth + 1));
                        }
                    }
                }
            }
            continue;
        };
        let Some((p, su, sv)) = eval(uv) else {
            continue;
        };
        let normal = su.cross(&sv);
        let nlen = normal.norm();
        if nlen <= 1.0e-15 {
            continue;
        }
        if (normal.dot(&direction).abs() / nlen) <= 1.0e-6 {
            grazing = true;
            continue;
        }
        // One crossing on the seam of a carrier closed on itself comes from
        // both its sides.
        let known = out.iter().any(|q| {
            (q.0 - uv.0).abs() + (q.1 - uv.1).abs() <= 1.0e-6
                || eval(*q).is_some_and(|(other, _, _)| (other - p).norm() <= 1.0e-9 * size_hint)
        });
        if !known {
            out.push(uv);
        }
    }
    (out, grazing, skims)
}

fn perpendicular_unit(v: Vector3<f64>) -> Vector3<f64> {
    let n = v.norm();
    let v = if n > 1.0e-15 { v / n } else { Vector3::z() };
    let axis = if v.x.abs() < 0.9 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    let r = v.cross(&axis);
    r / r.norm().max(1.0e-15)
}

/// Ray intersections with a non-rational bilinear spline patch: the
/// coplanarity condition between the ray and each patch ruling is quadratic
/// in the patch `v`; each real root yields one ruling/ray crossing, returned
/// as `(u, v)` patch parameters. `None` means the patch is outside the
/// bilinear subset; `Some(Err(()))` marks a tangent or degenerate ray.
#[allow(clippy::type_complexity)]
fn bilinear_ray_hits(
    spline: &ocad_geom::BSplineSurface,
    origin: Point3<f64>,
    dir: Vector3<f64>,
    t: &Tolerances,
) -> Option<Result<Vec<(f64, f64)>, ()>> {
    if spline.degree_u() != 1 || spline.degree_v() != 1 || spline.n_u() != 2 || spline.n_v() != 2 {
        return None;
    }
    let controls = spline.controls();
    if controls.len() != 4 {
        return None;
    }
    let w0 = controls[0].w;
    if w0.abs() <= 1.0e-14
        || controls
            .iter()
            .any(|c| (c.w - w0).abs() > 1.0e-9 * w0.abs())
    {
        return None;
    }
    let p = |c: &nalgebra::Vector4<f64>| Point3::new(c.x, c.y, c.z);
    let (p00, p10, p01, p11) = (
        p(&controls[0]),
        p(&controls[1]),
        p(&controls[2]),
        p(&controls[3]),
    );
    let a = p00.coords;
    let b = p10.coords - p00.coords;
    let c = p01.coords - p00.coords;
    let d = p11.coords - p10.coords - p01.coords + p00.coords;
    let u_vec = origin.coords - a;
    let bd = b.cross(&dir);
    let dd = d.cross(&dir);
    let c2 = -c.dot(&dd);
    let c1 = u_vec.dot(&dd) - c.dot(&bd);
    let c0 = u_vec.dot(&bd);
    let scale = c2.abs().max(c1.abs()).max(c0.abs()).max(1.0);
    let eps = 1.0e-14 * scale;
    let roots: Vec<f64> = if c2.abs() <= eps {
        if c1.abs() <= eps {
            if c0.abs() <= eps {
                return Some(Err(()));
            }
            return Some(Ok(Vec::new()));
        }
        vec![-c0 / c1]
    } else {
        let disc = c1 * c1 - 4.0 * c2 * c0;
        let tol_disc = 1.0e-12 * (c1 * c1).max((4.0 * c2 * c0).abs()).max(1.0);
        if disc < -tol_disc {
            return Some(Ok(Vec::new()));
        }
        if disc <= tol_disc {
            let root = -c1 / (2.0 * c2);
            return Some(if (-1.0e-9..=1.0 + 1.0e-9).contains(&root) {
                Err(())
            } else {
                Ok(Vec::new())
            });
        }
        let sq = disc.sqrt();
        vec![(-c1 - sq) / (2.0 * c2), (-c1 + sq) / (2.0 * c2)]
    };
    let ((u0, u1), (v0, v1)) = spline.domain();
    let tol = t.linear.max(1.0e-7) * 10.0;
    let mut hits: Vec<(f64, f64)> = Vec::new();
    for tv in roots {
        if !(-1.0e-9..=1.0 + 1.0e-9).contains(&tv) {
            continue;
        }
        let tv = tv.clamp(0.0, 1.0);
        let ruling = b + tv * d;
        let denom = ruling.cross(&dir);
        let denom_sq = denom.norm_squared();
        if denom_sq <= 1.0e-24 {
            return Some(Err(()));
        }
        let line_pt = a + tv * c;
        let w = origin.coords - line_pt;
        let sv = w.cross(&dir).dot(&denom) / denom_sq;
        if !(-1.0e-9..=1.0 + 1.0e-9).contains(&sv) {
            continue;
        }
        let sv = sv.clamp(0.0, 1.0);
        let hit = line_pt + sv * ruling;
        let ray_r = (hit - origin.coords).dot(&dir);
        if ray_r <= t.linear {
            continue;
        }
        let on_ray = origin.coords + ray_r * dir;
        if (hit - on_ray).norm() > tol {
            continue;
        }
        let u = u0 + sv * (u1 - u0);
        let v = v0 + tv * (v1 - v0);
        if !hits
            .iter()
            .any(|&(u2, v2)| (u - u2).abs() <= 1.0e-9 && (v - v2).abs() <= 1.0e-9)
        {
            hits.push((u, v));
        }
    }
    Some(Ok(hits))
}

fn domain_map(e: DomainError) -> ClassifyError {
    match e {
        DomainError::Unsupported => ClassifyError::Unsupported,
        DomainError::Missing => ClassifyError::Missing,
    }
}

/// Per-body cache of face-domain tables reused across repeated point
/// classifications; one cache belongs to one body (or its geometry copy).
#[derive(Default)]
pub struct ClassifyCache {
    swept: BTreeMap<FaceId, Option<SweptFaceDomain>>,
    /// Each spline face's ray-seeding grid (`None` where the patch cannot
    /// be sampled) and the box of its control net, built once: every ray of
    /// every query reuses them instead of sampling the patch again.
    splines: BTreeMap<FaceId, SplineFaceTables>,
    /// Each face's conservative box (`None` where no box is known).
    reach: BTreeMap<FaceId, Option<FaceReach>>,
}

/// A face's conservative box ([`crate::bounds`]) and the largest tolerance
/// its boundary carries. A point farther from the grown box than the
/// query's tolerance is not on the face, and a ray that misses the grown
/// box neither crosses nor grazes it: the face contributes nothing to the
/// query, so the classifier skips it — the reference's face-box sorting
/// ahead of its ray intersections, which a plate of hundreds of holes
/// otherwise paid in full for every point.
#[derive(Debug, Clone, Copy)]
struct FaceReach {
    lo: Point3<f64>,
    hi: Point3<f64>,
    tolerance: f64,
}

impl FaceReach {
    fn of(body: &Body, face: FaceId) -> Option<Self> {
        let bounds = crate::bounds::faces_bounds(body, &[face])?;
        if !bounds.is_valid() {
            return None;
        }
        let topo = body.topo();
        let mut tolerance = body.face(face).ok()?.tolerance;
        for loop_ in topo.face_loops(face)? {
            for use_ in &loop_.uses {
                tolerance = tolerance.max(body.edge(use_.edge).ok()?.tolerance);
                for vertex in [topo.edge_start(use_.edge), topo.edge_end(use_.edge)]
                    .into_iter()
                    .flatten()
                {
                    tolerance = tolerance.max(body.vertex_tolerance(vertex).ok()?);
                }
            }
        }
        tolerance.is_finite().then_some(Self {
            lo: bounds.min,
            hi: bounds.max,
            tolerance,
        })
    }

    /// The growth for a query at tolerance `linear`: well beyond either
    /// tolerance, plus the rounding of coordinates far from the origin.
    fn margin(&self, linear: f64) -> f64 {
        let scale = self.lo.coords.amax().max(self.hi.coords.amax());
        10.0 * self.tolerance.max(linear) + 1.0e-9 * scale
    }

    /// Whether `p` lies in the grown box.
    fn holds(&self, p: Point3<f64>, linear: f64) -> bool {
        let m = self.margin(linear);
        (0..3).all(|i| p[i] >= self.lo[i] - m && p[i] <= self.hi[i] + m)
    }

    /// Whether the ray from `origin` along `direction` meets the grown box.
    fn meets(&self, origin: Point3<f64>, direction: Vector3<f64>, linear: f64) -> bool {
        let m = self.margin(linear);
        let (mut near, mut far) = (0.0_f64, f64::INFINITY);
        for i in 0..3 {
            let (lo, hi) = (self.lo[i] - m, self.hi[i] + m);
            if direction[i] == 0.0 {
                if origin[i] < lo || origin[i] > hi {
                    return false;
                }
                continue;
            }
            let a = (lo - origin[i]) / direction[i];
            let b = (hi - origin[i]) / direction[i];
            near = near.max(a.min(b));
            far = far.min(a.max(b));
            if near > far {
                return false;
            }
        }
        true
    }
}

/// The tables a spline face's queries reuse.
struct SplineFaceTables {
    grid: Option<SplineRayGrid>,
    /// The boxes of the patches' control points: positive weights keep each
    /// patch in their convex hull, so a point farther than the tolerance from
    /// every box is farther than that from the face.
    hulls: Vec<(Point3<f64>, Point3<f64>)>,
}

impl SplineFaceTables {
    fn new(spline: &ocad_geom::BSplineSurface) -> Self {
        Self {
            grid: SplineRayGrid::new(spline),
            hulls: spline.patch_boxes(),
        }
    }

    /// Whether `p` lies farther than `reach` from every patch's box (a box
    /// that is not finite rules nothing out).
    fn beyond(&self, p: Point3<f64>, reach: f64) -> bool {
        self.hulls.iter().all(|(lo, hi)| {
            let gap = (lo - p).sup(&(p - hi)).sup(&Vector3::zeros());
            let gap_squared = gap.norm_squared();
            gap_squared.is_finite() && gap_squared > reach * reach
        })
    }
}

impl ClassifyCache {
    /// Empty cache for one body's faces.
    pub fn new() -> Self {
        Self::default()
    }

    /// The face's ray tables (its swept-face domain and spline seed grid,
    /// where its carrier takes one), built on first use.
    pub(crate) fn ray_tables(
        &mut self,
        body: &Body,
        face: FaceId,
    ) -> Result<(Option<&SweptFaceDomain>, Option<&SplineRayGrid>), ClassifyError> {
        if let std::collections::btree_map::Entry::Vacant(slot) = self.swept.entry(face) {
            slot.insert(SweptFaceDomain::prepare_for_face(body, face).map_err(domain_map)?);
        }
        if !self.splines.contains_key(&face)
            && let Ok(geometry) = body.face(face)
            && let ocad_brep::Surface::Spline(spline) = &geometry.surface
        {
            self.splines.insert(face, SplineFaceTables::new(spline));
        }
        Ok((
            self.swept.get(&face).and_then(Option::as_ref),
            self.splines
                .get(&face)
                .and_then(|tables| tables.grid.as_ref()),
        ))
    }
}

/// Classifies a point against the solid bounded by one closed shell.
///
/// Boundary proximity is decided first (face-distance plus domain check);
/// then ray parity along a fixed ladder of directions retries until a ray
/// crosses every face cleanly. Deterministic: same input, same direction
/// order, same answer.
pub fn classify_point(
    body: &Body,
    solid: SolidId,
    p: Point3<f64>,
    t: &Tolerances,
) -> Result<PointClass, ClassifyError> {
    let mut cache = ClassifyCache::new();
    classify_point_cached(body, solid, p, t, &mut cache)
}

/// Classifies a point against every solid of a body: inside if any solid
/// contains it, with a boundary hit winning over an outside reading from
/// another component.
pub fn classify_point_in_body(
    body: &Body,
    p: Point3<f64>,
    t: &Tolerances,
    cache: &mut ClassifyCache,
) -> Result<PointClass, ClassifyError> {
    let solids = body.topo().len_solids();
    if solids == 0 {
        return Err(ClassifyError::Missing);
    }
    let mut inside = false;
    for index in 0..solids as u32 {
        match classify_point_cached(body, SolidId(index), p, t, cache)? {
            PointClass::Inside => inside = true,
            PointClass::OnBoundary => return Ok(PointClass::OnBoundary),
            PointClass::Outside => {}
        }
    }
    Ok(if inside {
        PointClass::Inside
    } else {
        PointClass::Outside
    })
}

fn at_a_vertex(body: &Body, face: FaceId, p: Point3<f64>, reach: f64) -> bool {
    let topo = body.topo();
    topo.iter_face_edge_uses(face)
        .filter_map(|use_| topo.edge_start(use_.edge))
        .chain(
            topo.iter_face_edge_uses(face)
                .filter_map(|use_| topo.edge_end(use_.edge)),
        )
        .any(|vertex| body.point(vertex).is_ok_and(|q| (q - p).norm() <= reach))
}

/// Whether `face` alone bounds a volume: it has edges, and each that is not
/// a pole is run along twice.
fn closes_on_itself(body: &Body, face: FaceId) -> bool {
    let mut runs = std::collections::BTreeMap::new();
    for loop_ in body.topo().face_loops(face).unwrap_or(&[]) {
        for use_ in &loop_.uses {
            if body.edge(use_.edge).is_ok_and(|edge| !edge.degenerated) {
                *runs.entry(use_.edge).or_insert(0) += 1;
            }
        }
    }
    !runs.is_empty() && runs.values().all(|&count| count == 2)
}

/// Side classification for a one-face open solid (the halfspace form): the
/// face's supporting surface divides space and the effective outward normal
/// selects the material side. Closed one-face primitives (spheres, tori) are
/// excluded by the caller and keep the ray rules.
fn halfspace_side_class(
    body: &Body,
    use_: ocad_topo::FaceUse,
    p: Point3<f64>,
    t: &Tolerances,
) -> Result<PointClass, ClassifyError> {
    let geometry = body.face(use_.face).map_err(|_| ClassifyError::Missing)?;
    let surface = &geometry.surface;
    let Ok((u, v)) = surface_to_uv(surface, p) else {
        return Ok(PointClass::Outside);
    };
    let foot = uv_to_surface_point(surface, u, v).map_err(domain_map)?;
    let (du, dv) = surface
        .derivatives(u, v)
        .map_err(|_| ClassifyError::Unsupported)?;
    let cross = du.cross(&dv);
    let len = cross.norm();
    if !(len.is_finite() && len > 1.0e-14) {
        return Err(ClassifyError::Unsupported);
    }
    let mut normal = cross / len;
    if geometry.sense != use_.sense.is_forward() {
        normal = -normal;
    }
    let signed = (p - foot).dot(&normal);
    let tol = t.linear.max(1.0e-12);
    Ok(if signed < -tol {
        PointClass::Inside
    } else if signed > tol {
        PointClass::Outside
    } else {
        PointClass::OnBoundary
    })
}

/// [`classify_point`] backed by a per-body face-domain cache.
pub fn classify_point_cached(
    body: &Body,
    solid: SolidId,
    p: Point3<f64>,
    t: &Tolerances,
    cache: &mut ClassifyCache,
) -> Result<PointClass, ClassifyError> {
    let faces = body
        .solid_all_faces(solid)
        .map_err(|_| ClassifyError::Missing)?;
    for use_ in &faces {
        cache
            .reach
            .entry(use_.face)
            .or_insert_with(|| FaceReach::of(body, use_.face));
        if cache.splines.contains_key(&use_.face) {
            continue;
        }
        let geometry = body.face(use_.face).map_err(|_| ClassifyError::Missing)?;
        if let ocad_brep::Surface::Spline(spline) = &geometry.surface {
            cache
                .splines
                .insert(use_.face, SplineFaceTables::new(spline));
        }
    }
    // Boundary proximity: on a face surface and inside its domain, or on
    // an edge (domain boundary detection covers edges through their uv
    // images; an explicit edge-distance pass catches edge neighborhoods
    // outside any face's uv reach, which cannot happen for closed shells
    // but stays honest for open inputs).
    let reach: Vec<Option<FaceReach>> = faces
        .iter()
        .map(|use_| cache.reach.get(&use_.face).copied().flatten())
        .collect();
    for (index, use_) in faces.iter().enumerate() {
        if reach[index].is_some_and(|reach| !reach.holds(p, t.linear)) {
            continue;
        }
        if cache
            .splines
            .get(&use_.face)
            .is_some_and(|tables| tables.beyond(p, t.linear))
        {
            continue;
        }
        // At a pole the parameters cannot tell that the point is on the face.
        if at_a_vertex(body, use_.face, p, t.linear) {
            return Ok(PointClass::OnBoundary);
        }
        let geometry = body.face(use_.face).map_err(|_| ClassifyError::Missing)?;
        let dist = surface_distance(&geometry.surface, p)?;
        if dist.abs() <= t.linear && on_carrier(&geometry.surface, p, t.linear)? {
            let (u, v) =
                surface_to_uv(&geometry.surface, p).map_err(|_| ClassifyError::Unsupported)?;
            // A domain graze (e.g. the query sitting on a ruling's
            // tolerance) cannot *confirm* boundary proximity; treating it
            // as not-on-boundary lets the ray ladder decide, which is the
            // reference's discard-and-retry behavior. Missing stays hard.
            let side = match point_in_domain(body, use_.face, u, v, t) {
                Ok(side) => side,
                Err(DomainError::Unsupported) => DomainSide::Outside,
                Err(e) => return Err(domain_map(e)),
            };
            if side == DomainSide::Inside || side == DomainSide::OnBoundary {
                return Ok(PointClass::OnBoundary);
            }
        }
    }
    let single_open_face = faces.len() == 1
        && body.solid(solid).is_ok_and(|data| data.voids.is_empty())
        && body.face(faces[0].face).is_ok_and(|geometry| {
            !matches!(
                geometry.surface,
                ocad_brep::Surface::Sphere(_) | ocad_brep::Surface::Torus(_)
            )
        })
        && !closes_on_itself(body, faces[0].face);
    if single_open_face {
        return halfspace_side_class(body, faces[0], p, t);
    }
    // Ray parity ladder: unit directions, deterministic order. A face the
    // ray keeps clear of is skipped; the swept faces' member tables build
    // the first time a ray reaches them and every later ray and query
    // reuses them (the analytic arms don't carry one).
    let directions = [
        vector![1.0, 0.0, 0.0],
        vector![0.0, 1.0, 0.0],
        vector![0.0, 0.0, 1.0],
        vector![1.0, 1.0, 0.0],
        vector![1.0, 0.0, 1.0],
        vector![0.0, 1.0, 1.0],
        vector![1.0, 1.0, 1.0],
        vector![1.0, -1.0, 0.0],
        vector![1.0, 2.0, 3.0],
    ];
    // What a ray that skims a face says stands only if no other says more.
    let mut doubtful = None;
    for dir in directions {
        let dir = dir.normalize();
        let mut parity = 0usize;
        let mut skims = false;
        let mut clean = true;
        for (index, use_) in faces.iter().enumerate() {
            if reach[index].is_some_and(|reach| !reach.meets(p, dir, t.linear)) {
                continue;
            }
            if let std::collections::btree_map::Entry::Vacant(entry) = cache.swept.entry(use_.face)
            {
                entry.insert(
                    SweptFaceDomain::prepare_for_face(body, use_.face).map_err(domain_map)?,
                );
            }
            let swept = cache.swept.get(&use_.face).and_then(|entry| entry.as_ref());
            let grid = cache
                .splines
                .get(&use_.face)
                .and_then(|tables| tables.grid.as_ref());
            match ray_face_crossings(body, use_.face, p, dir, t, (swept, grid)) {
                Ok(Ok((count, skimmed))) => {
                    parity += count;
                    skims |= skimmed;
                }
                Ok(Err(())) => {
                    clean = false;
                    break;
                }
                Err(e) => return Err(e),
            }
        }
        if clean {
            let class = if parity % 2 == 1 {
                PointClass::Inside
            } else {
                PointClass::Outside
            };
            if !skims {
                return Ok(class);
            }
            doubtful.get_or_insert(class);
        }
    }
    doubtful.ok_or(ClassifyError::Undecidable)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_brep::{Curve3, Surface};
    use ocad_build::BodyBuilder;
    use ocad_geom::{Line3, Plane};
    use ocad_topo::{EdgeUse, Loop, Sense};

    pub(crate) fn tols() -> Tolerances {
        Tolerances::spike()
    }

    /// Builds the unit cube with a shared edge pool.
    fn unit_cube() -> (Body, SolidId) {
        cube_with_top(None)
    }

    /// The unit cube, its top face carried by `top` when given (a surface
    /// through the top's four edges, normal up) instead of the plane z = 1.
    fn cube_with_top(top: Option<ocad_geom::BSplineSurface>) -> (Body, SolidId) {
        let corners = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let mut b = BodyBuilder::new();
        let v: Vec<_> = corners
            .iter()
            .map(|c| b.add_vertex(Point3::from_slice(c)))
            .collect();
        // Straight edges between indexed corners.
        let pairs = [
            (0usize, 1usize),
            (1, 2),
            (2, 3),
            (3, 0),
            (4, 5),
            (5, 6),
            (6, 7),
            (7, 4),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ];
        let mut edges = Vec::new();
        for (a, c) in pairs {
            let pa = Point3::new(corners[a][0], corners[a][1], corners[a][2]);
            let pc = Point3::new(corners[c][0], corners[c][1], corners[c][2]);
            let dir = (pc - pa).normalize();
            let len = (pc - pa).norm();
            let e = b
                .add_edge(
                    Curve3::Line(Line3::try_new(pa, dir).unwrap()),
                    (0.0, len),
                    v[a],
                    v[c],
                    &tols(),
                )
                .unwrap();
            edges.push(e);
        }
        let edge_of =
            |a: usize, c: usize, edges: &[ocad_topo::EdgeId]| -> (ocad_topo::EdgeId, bool) {
                for (i, &(x, y)) in pairs.iter().enumerate() {
                    if (x == a && y == c) || (x == c && y == a) {
                        return (edges[i], (x == a && y == c));
                    }
                }
                unreachable!("cube edge {a}-{c}");
            };
        // Faces, each an outward loop: bottom (z=0, normal -z => clockwise
        // seen from +z), top, and four sides.
        let quads: [([usize; 4], nalgebra::Point3<f64>); 6] = [
            ([3, 2, 1, 0], Point3::new(0.0, 0.0, 0.0)), // bottom, normal -z
            ([4, 5, 6, 7], Point3::new(0.0, 0.0, 1.0)), // top, normal +z
            ([0, 1, 5, 4], Point3::new(0.0, 0.0, 0.0)), // front y=0, normal -y
            ([1, 2, 6, 5], Point3::new(1.0, 0.0, 0.0)), // right x=1, +x
            ([2, 3, 7, 6], Point3::new(0.0, 1.0, 0.0)), // back y=1, +y
            ([3, 0, 4, 7], Point3::new(-1.0, 0.0, 0.0)), // left x=0, -x
        ];
        let mut face_ids = Vec::new();
        for (order, origin) in quads {
            let mut uses = Vec::new();
            for w in order.windows(2) {
                let (e, forward) = edge_of(w[0], w[1], &edges);
                uses.push(EdgeUse {
                    edge: e,
                    sense: ocad_topo::Sense::from_bool(forward),
                });
            }
            let (e, forward) = edge_of(order[3], order[0], &edges);
            uses.push(EdgeUse {
                edge: e,
                sense: ocad_topo::Sense::from_bool(forward),
            });
            // The plane frame is picked per face from its first two loop
            // directions; orthonormal (u, v) is what domain checks need.
            let u3 =
                Point3::from_slice(&corners[order[1]]) - Point3::from_slice(&corners[order[0]]);
            let v3 =
                Point3::from_slice(&corners[order[3]]) - Point3::from_slice(&corners[order[0]]);
            let u3 = u3.normalize();
            let v3 = v3.normalize();
            let surface = match &top {
                Some(spline) if order == [4, 5, 6, 7] => Surface::Spline(spline.clone()),
                _ => Surface::Plane(Plane::try_new(origin, u3, v3).unwrap()),
            };
            let face = b
                .add_face(surface, true, vec![Loop { uses }], &tols())
                .unwrap();
            face_ids.push(face);
        }
        let shell = b
            .add_shell(
                face_ids
                    .iter()
                    .map(|f| ocad_topo::FaceUse {
                        face: *f,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &tols(),
            )
            .unwrap();
        let solid = b.add_solid(shell).unwrap();
        (b.build(), solid)
    }

    /// Rays down through the spline-topped cube's bump, all cast with one
    /// cache: each meets the patch at the bump's height and the floor at
    /// z = 0, the same distances a fresh cache per ray gives.
    #[test]
    fn rays_through_a_spline_top_agree_with_one_cache_and_fresh_ones() {
        use nalgebra::Vector4;
        let heights = [[1.0, 1.0, 1.0], [1.0, 1.5, 1.0], [1.0, 1.0, 1.0]];
        let mut controls = Vec::new();
        for (j, row) in heights.iter().enumerate() {
            for (i, &z) in row.iter().enumerate() {
                controls.push(Vector4::new(0.5 * i as f64, 0.5 * j as f64, z, 1.0));
            }
        }
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let bump =
            ocad_geom::BSplineSurface::try_new(2, 2, knots.clone(), knots, controls).unwrap();
        let (body, _) = cube_with_top(Some(bump));
        let t = tols();
        let top = |x: f64, y: f64| 1.0 + 0.5 * (2.0 * x * (1.0 - x)) * (2.0 * y * (1.0 - y));
        let mut cache = ClassifyCache::new();
        for i in (1..10).step_by(2) {
            for j in (1..10).step_by(2) {
                let (x, y) = (0.1 * i as f64, 0.1 * j as f64);
                let origin = Point3::new(x, y, 3.0);
                let down = -Vector3::z();
                let shared = crate::raycast_cached(&body, origin, down, &t, &mut cache).unwrap();
                let fresh = crate::raycast(&body, origin, down, &t).unwrap();
                assert_eq!(shared, fresh, "ray at ({x}, {y})");
                assert_eq!(shared.len(), 2, "ray at ({x}, {y}): {shared:?}");
                assert!((shared[0] - (3.0 - top(x, y))).abs() < 1.0e-7, "{shared:?}");
                assert!((shared[1] - 3.0).abs() < 1.0e-9, "{shared:?}");
            }
        }
    }

    /// A cube whose top bulges as a biquadratic patch: one cache serves
    /// every query, its rays meeting the patch through the grid built once,
    /// and the control-net box ruling the patch out below the cube's middle;
    /// each answer follows the bump's height.
    #[test]
    fn spline_topped_cube_classifies_by_the_bump_with_one_cache() {
        use nalgebra::Vector4;
        let heights = [[1.0, 1.0, 1.0], [1.0, 1.5, 1.0], [1.0, 1.0, 1.0]];
        let mut controls = Vec::new();
        for (j, row) in heights.iter().enumerate() {
            for (i, &z) in row.iter().enumerate() {
                controls.push(Vector4::new(0.5 * i as f64, 0.5 * j as f64, z, 1.0));
            }
        }
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let bump =
            ocad_geom::BSplineSurface::try_new(2, 2, knots.clone(), knots, controls).unwrap();
        let (body, solid) = cube_with_top(Some(bump));
        let t = tols();
        // z = 1 + 0.5 B(x) B(y), with B(s) = 2 s (1 - s) the middle quadratic basis.
        let top = |x: f64, y: f64| 1.0 + 0.5 * (2.0 * x * (1.0 - x)) * (2.0 * y * (1.0 - y));
        let mut cache = ClassifyCache::new();
        for i in (1..10).step_by(2) {
            for j in (1..10).step_by(2) {
                let (x, y) = (0.1 * i as f64, 0.1 * j as f64);
                for z in [0.2, 0.9, 1.02, 1.06, 1.1, 1.2] {
                    if (z - top(x, y)).abs() < 1.0e-3 {
                        continue;
                    }
                    let p = Point3::new(x, y, z);
                    let expected = if z < top(x, y) {
                        PointClass::Inside
                    } else {
                        PointClass::Outside
                    };
                    let cached = classify_point_cached(&body, solid, p, &t, &mut cache);
                    assert_eq!(cached, Ok(expected), "{p:?}");
                    assert_eq!(classify_point(&body, solid, p, &t), Ok(expected), "{p:?}");
                }
            }
        }
        let peak = Point3::new(0.5, 0.5, top(0.5, 0.5));
        assert_eq!(
            classify_point_cached(&body, solid, peak, &t, &mut cache),
            Ok(PointClass::OnBoundary)
        );
    }

    /// Builds a plate x in [0,10], y in [0,2], z in [0,10] with one
    /// through-hole of radius 1 at (x, z) = (5, 5): the boolean probe's
    /// hole-wall shape in minimal form.
    pub(crate) fn holed_plate() -> (Body, SolidId) {
        let corners = [
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 0.0, 10.0],
            [0.0, 0.0, 10.0],
            [0.0, 2.0, 0.0],
            [10.0, 2.0, 0.0],
            [10.0, 2.0, 10.0],
            [0.0, 2.0, 10.0],
        ];
        let t = tols();
        let mut b = BodyBuilder::new();
        let v: Vec<_> = corners
            .iter()
            .map(|c| b.add_vertex(Point3::from_slice(c)))
            .collect();
        let vb_cap = b.add_vertex(Point3::new(6.0, 0.0, 5.0));
        let vt_cap = b.add_vertex(Point3::new(6.0, 2.0, 5.0));
        let mut edges: Vec<(usize, usize, ocad_topo::EdgeId)> = Vec::new();
        let line = |b: &mut BodyBuilder, a: usize, c: usize| -> ocad_topo::EdgeId {
            let pa = Point3::new(corners[a][0], corners[a][1], corners[a][2]);
            let pc = Point3::new(corners[c][0], corners[c][1], corners[c][2]);
            let dir = (pc - pa).normalize();
            let len = (pc - pa).norm();
            b.add_edge(
                Curve3::Line(Line3::try_new(pa, dir).unwrap()),
                (0.0, len),
                v[a],
                v[c],
                &t,
            )
            .unwrap()
        };
        let box_pairs = [
            (0usize, 1usize),
            (1, 2),
            (2, 3),
            (3, 0),
            (4, 5),
            (5, 6),
            (6, 7),
            (7, 4),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ];
        for (a, c) in box_pairs {
            let e = line(&mut b, a, c);
            edges.push((a, c, e));
        }
        let cap_circle =
            |b: &mut BodyBuilder, y: f64, cap_vertex: ocad_topo::VertexId| -> ocad_topo::EdgeId {
                let circle = ocad_geom::Circle3::try_new(
                    Point3::new(5.0, y, 5.0),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 0.0, 1.0),
                    1.0,
                )
                .unwrap();
                b.add_edge(
                    Curve3::Circle(circle),
                    (0.0, std::f64::consts::TAU),
                    cap_vertex,
                    cap_vertex,
                    &t,
                )
                .unwrap()
            };
        let e_cap_bottom = cap_circle(&mut b, 0.0, vb_cap);
        let e_cap_top = cap_circle(&mut b, 2.0, vt_cap);
        // Seam ruling closing the wall loop (as the loaded bodies have).
        let e_ruling = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(6.0, 0.0, 5.0), Vector3::new(0.0, 1.0, 0.0))
                        .unwrap(),
                ),
                (0.0, 2.0),
                vb_cap,
                vt_cap,
                &t,
            )
            .unwrap();
        let edge_of = |a: usize, c: usize| -> (ocad_topo::EdgeId, bool) {
            for &(x, y, e) in &edges {
                if (x == a && y == c) || (x == c && y == a) {
                    return (e, x == a && y == c);
                }
            }
            unreachable!("plate edge {a}-{c}");
        };
        let quad = |order: [usize; 4]| -> Loop {
            let mut uses = Vec::new();
            for w in order.windows(2) {
                let (e, forward) = edge_of(w[0], w[1]);
                uses.push(EdgeUse {
                    edge: e,
                    sense: ocad_topo::Sense::from_bool(forward),
                });
            }
            let (e, forward) = edge_of(order[3], order[0]);
            uses.push(EdgeUse {
                edge: e,
                sense: ocad_topo::Sense::from_bool(forward),
            });
            Loop { uses }
        };
        let plane = |origin: [f64; 3], u: [f64; 3], vv: [f64; 3]| -> Surface {
            Surface::Plane(
                Plane::try_new(
                    Point3::new(origin[0], origin[1], origin[2]),
                    Vector3::new(u[0], u[1], u[2]),
                    Vector3::new(vv[0], vv[1], vv[2]),
                )
                .unwrap(),
            )
        };
        let bottom_loop = quad([3, 2, 1, 0]);
        let top_loop = quad([4, 5, 6, 7]);
        let hole_loop_bottom = Loop {
            uses: vec![EdgeUse {
                edge: e_cap_bottom,
                sense: Sense::Forward,
            }],
        };
        let hole_loop_top = Loop {
            uses: vec![EdgeUse {
                edge: e_cap_top,
                sense: Sense::Forward,
            }],
        };
        let f_bottom = b
            .add_face(
                plane([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
                true,
                vec![bottom_loop, hole_loop_bottom],
                &t,
            )
            .unwrap();
        let f_top = b
            .add_face(
                plane([0.0, 2.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
                true,
                vec![top_loop, hole_loop_top],
                &t,
            )
            .unwrap();
        let f_x0 = b
            .add_face(
                plane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
                true,
                vec![quad([0, 3, 7, 4])],
                &t,
            )
            .unwrap();
        let f_x10 = b
            .add_face(
                plane([10.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
                true,
                vec![quad([1, 5, 6, 2])],
                &t,
            )
            .unwrap();
        let f_z0 = b
            .add_face(
                plane([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
                true,
                vec![quad([0, 1, 5, 4])],
                &t,
            )
            .unwrap();
        let f_z10 = b
            .add_face(
                plane([0.0, 0.0, 10.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
                true,
                vec![quad([3, 2, 6, 7])],
                &t,
            )
            .unwrap();
        let wall = ocad_geom::Cylinder::try_new(
            Point3::new(5.0, 0.0, 5.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap();
        let f_wall = b
            .add_face(
                Surface::Cylinder(wall),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_cap_bottom,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_ruling,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_cap_top,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_ruling,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &t,
            )
            .unwrap();
        let shell = b
            .add_shell(
                [f_bottom, f_top, f_x0, f_x10, f_z0, f_z10, f_wall]
                    .iter()
                    .map(|f| ocad_topo::FaceUse {
                        face: *f,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        let solid = b.add_solid(shell).unwrap();
        (b.build(), solid)
    }

    #[test]
    fn holed_plate_classes() {
        let (body, solid) = holed_plate();
        let t = tols();
        // Mid-plate in the material, away from the hole.
        assert_eq!(
            classify_point(&body, solid, Point3::new(2.0, 1.0, 2.0), &t).unwrap(),
            PointClass::Inside
        );
        // Inside the hole void.
        assert_eq!(
            classify_point(&body, solid, Point3::new(5.0, 1.0, 5.0), &t).unwrap(),
            PointClass::Outside
        );
        // Above the plate.
        assert_eq!(
            classify_point(&body, solid, Point3::new(2.0, 3.0, 2.0), &t).unwrap(),
            PointClass::Outside
        );
    }

    #[test]
    fn tangent_height_query_retries_instead_of_failing() {
        let (body, solid) = holed_plate();
        let t = tols();
        // z = 4 is exactly the tangent height of the hole circle (center
        // v = 5, r = 1): the +x ray's plane hit grazes the hole circle in
        // uv, the wall crossing is tangential, and every axis ray lands
        // on a grazing configuration. The ladder must retry through the
        // degenerate directions and still decide - not error out.
        assert_eq!(
            classify_point(&body, solid, Point3::new(2.0, 1.0, 4.0), &t).unwrap(),
            PointClass::Inside
        );
    }

    #[test]
    fn hole_rim_and_rim_neighbors() {
        let (body, solid) = holed_plate();
        let t = tols();
        // The rim point at the hole's -z extreme lies on both the bottom
        // face and the wall.
        assert_eq!(
            classify_point(&body, solid, Point3::new(5.0, 0.0, 4.0), &t).unwrap(),
            PointClass::OnBoundary
        );
        // A hair above the rim, on the wall surface: boundary.
        let above = classify_point(&body, solid, Point3::new(5.0, 1e-8, 4.0), &t);
        assert!(
            above.is_ok(),
            "rim-adjacent query must not error: {above:?}"
        );
        // A hair below the rim, off every surface: decided, no error.
        let below = classify_point(&body, solid, Point3::new(5.0, -1e-8, 4.0), &t);
        assert!(
            below.is_ok(),
            "rim-adjacent query must not error: {below:?}"
        );
    }

    #[test]
    fn cube_interior_exterior_and_boundary() {
        let (body, solid) = unit_cube();
        let t = tols();
        assert_eq!(
            classify_point(&body, solid, Point3::new(0.5, 0.5, 0.5), &t).unwrap(),
            PointClass::Inside
        );
        assert_eq!(
            classify_point(&body, solid, Point3::new(1.5, 0.5, 0.5), &t).unwrap(),
            PointClass::Outside
        );
        assert_eq!(
            classify_point(&body, solid, Point3::new(0.5, 0.5, 0.0), &t).unwrap(),
            PointClass::OnBoundary
        );
        assert_eq!(
            classify_point(&body, solid, Point3::new(0.5, 0.0, 0.5), &t).unwrap(),
            PointClass::OnBoundary
        );
        // An edge: the vertical line x=y=1.
        assert_eq!(
            classify_point(&body, solid, Point3::new(1.0, 1.0, 0.5), &t).unwrap(),
            PointClass::OnBoundary
        );
    }

    /// A capped cylinder built the way STEP loads one (two seam-split half
    /// walls plus two full-circle cap discs) — the shape whose cap-seam
    /// neighborhood used to hard-fail the boundary pass.
    fn capped_cylinder() -> (Body, SolidId) {
        let t = tols();
        let (cx, cy, r, z0, z1) = (2.0, 1.0, 0.5, -1.0, 3.0);
        let mut b = BodyBuilder::new();
        let a0 = b.add_vertex(Point3::new(cx + r, cy, z0));
        let a1 = b.add_vertex(Point3::new(cx + r, cy, z1));
        let b0 = b.add_vertex(Point3::new(cx - r, cy, z0));
        let b1 = b.add_vertex(Point3::new(cx - r, cy, z1));
        let circle = |z: f64| {
            ocad_geom::Circle3::try_new(
                Point3::new(cx, cy, z),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                r,
            )
            .unwrap()
        };
        let (cb0, cb1, ct0, ct1) = (circle(z0), circle(z0), circle(z1), circle(z1));
        let axis = Vector3::new(0.0, 0.0, 1.0);
        let ab1 = b
            .add_edge(
                Curve3::Circle(cb0.clone()),
                (0.0, std::f64::consts::PI),
                a0,
                b0,
                &t,
            )
            .unwrap();
        let ab2 = b
            .add_edge(
                Curve3::Circle(cb0),
                (std::f64::consts::PI, std::f64::consts::TAU),
                b0,
                a0,
                &t,
            )
            .unwrap();
        let at1 = b
            .add_edge(
                Curve3::Circle(ct0.clone()),
                (0.0, std::f64::consts::PI),
                a1,
                b1,
                &t,
            )
            .unwrap();
        let at2 = b
            .add_edge(
                Curve3::Circle(ct0),
                (std::f64::consts::PI, std::f64::consts::TAU),
                b1,
                a1,
                &t,
            )
            .unwrap();
        let ra = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(cx + r, cy, z0), axis).unwrap()),
                (0.0, z1 - z0),
                a0,
                a1,
                &t,
            )
            .unwrap();
        let rb = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(cx - r, cy, z0), axis).unwrap()),
                (0.0, z1 - z0),
                b0,
                b1,
                &t,
            )
            .unwrap();
        let full0 = b
            .add_edge(
                Curve3::Circle(cb1),
                (0.0, std::f64::consts::TAU),
                a0,
                a0,
                &t,
            )
            .unwrap();
        let full1 = b
            .add_edge(
                Curve3::Circle(ct1),
                (0.0, std::f64::consts::TAU),
                a1,
                a1,
                &t,
            )
            .unwrap();
        let surf = Surface::Cylinder(
            ocad_geom::Cylinder::try_new(
                Point3::new(cx, cy, z0),
                axis,
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                r,
            )
            .unwrap(),
        );
        let mut wall = |uses| {
            b.add_face(surf.clone(), true, vec![Loop { uses }], &t)
                .unwrap()
        };
        let f0 = wall(vec![
            EdgeUse {
                edge: ab1,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: rb,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: at1,
                sense: Sense::Reversed,
            },
            EdgeUse {
                edge: ra,
                sense: Sense::Reversed,
            },
        ]);
        let f1 = wall(vec![
            EdgeUse {
                edge: ab2,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: ra,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: at2,
                sense: Sense::Reversed,
            },
            EdgeUse {
                edge: rb,
                sense: Sense::Reversed,
            },
        ]);
        let mut disc = |full, z, sense| {
            b.add_face(
                Surface::Plane(
                    Plane::try_new(
                        Point3::new(cx, cy, z),
                        Vector3::new(1.0, 0.0, 0.0),
                        Vector3::new(0.0, 1.0, 0.0),
                    )
                    .unwrap(),
                ),
                sense,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge: full,
                        sense: Sense::Forward,
                    }],
                }],
                &t,
            )
            .unwrap()
        };
        let f2 = disc(full0, z0, false);
        let f3 = disc(full1, z1, true);
        let solid = b
            .add_shell(
                vec![f0, f1, f2, f3]
                    .into_iter()
                    .map(|f| ocad_topo::FaceUse {
                        face: f,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        let solid = b.add_solid(solid).unwrap();
        (b.build(), solid)
    }

    #[test]
    fn cap_seam_neighborhood_classifies_instead_of_failing() {
        // Points 1e-5 off the cap, sitting on the seam ruling's tolerance:
        // the boundary pass grazes the ruling (domain Unsupported) and must
        // fall through to the ray ladder, not hard-fail.
        let (body, solid) = capped_cylinder();
        let t = tols();
        let eps = 1e-5;
        for p in [
            Point3::new(2.5, 1.0, -1.0 - eps), // below the cap at the +x seam
            Point3::new(1.5, 1.0, -1.0 - eps), // below the cap at the -x seam
            Point3::new(2.5, 1.0, 3.0 + eps),  // above the top cap at the seam
            Point3::new(2.0, 1.0, -1.0 - eps), // below the cap at the axis
            Point3::new(2.0, 1.0, 3.0 + eps),  // above the top cap at the axis
        ] {
            let class = classify_point(&body, solid, p, &t).expect("classify");
            assert_eq!(class, PointClass::Outside, "at {p:?}");
        }
        // And just inside the caps: Inside.
        for p in [
            Point3::new(2.0, 1.0, -1.0 + eps),
            Point3::new(2.0, 1.0, 3.0 - eps),
        ] {
            let class = classify_point(&body, solid, p, &t).expect("classify");
            assert_eq!(class, PointClass::Inside, "at {p:?}");
        }
    }

    /// A capped cylinder whose wall is a *revolution* carrier (the
    /// meridian ruling revolved a full turn) — same geometry as
    /// [`capped_cylinder`], different surface kind, the swept classify
    /// arms' minimal solid.
    pub(crate) fn revolution_cylinder() -> (Body, SolidId) {
        swept_wall_solid(WallKind::RevolutionCylinder)
    }

    /// A cone frustum: a slanted meridian revolved a full turn, planar
    /// caps of different radii.
    fn revolution_frustum() -> (Body, SolidId) {
        swept_wall_solid(WallKind::RevolutionFrustum)
    }

    /// A capped cylinder whose wall is an *extrusion* carrier (the rim
    /// circle extruded along the axis).
    pub(crate) fn extrusion_cylinder() -> (Body, SolidId) {
        swept_wall_solid(WallKind::ExtrusionCylinder)
    }

    #[derive(Clone, Copy)]
    enum WallKind {
        RevolutionCylinder,
        RevolutionFrustum,
        ExtrusionCylinder,
    }

    /// A trimmed line over `[u1, u2]` in the line's own parametrization.
    fn trimmed_line(line: Line3, u1: f64, u2: f64) -> Curve3 {
        Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
            basis: Curve3::Line(line),
            u1,
            u2,
            sense: true,
        }))
    }

    /// One swept-wall solid, built the way the loaded bodies carry
    /// seam-split walls: two half-wall faces (bottom half rim, ruling,
    /// top half rim reversed, ruling back) plus two planar full-circle
    /// caps. A single full-turn wall loop (both rims forward) would not
    /// bound the band-shaped uv region and would mislead any
    /// cycle-winding membership.
    fn swept_wall_solid(kind: WallKind) -> (Body, SolidId) {
        let t = tols();
        let (r0, r1, z0, z1) = match kind {
            WallKind::RevolutionCylinder | WallKind::ExtrusionCylinder => (1.0, 1.0, -1.0, 2.0),
            WallKind::RevolutionFrustum => (2.0, 1.0, -1.0, 2.0),
        };
        let h = z1 - z0;
        let mut b = BodyBuilder::new();
        let a0 = b.add_vertex(Point3::new(r0, 0.0, z0));
        let b0 = b.add_vertex(Point3::new(-r0, 0.0, z0));
        let a1 = b.add_vertex(Point3::new(r1, 0.0, z1));
        let b1 = b.add_vertex(Point3::new(-r1, 0.0, z1));
        let circle = |r: f64, z: f64| {
            ocad_geom::Circle3::try_new(
                Point3::new(0.0, 0.0, z),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                r,
            )
            .unwrap()
        };
        let axis = Vector3::new(0.0, 0.0, 1.0);
        let mut half = |c: ocad_geom::Circle3, range: (f64, f64), from, to| {
            b.add_edge(Curve3::Circle(c), range, from, to, &t).unwrap()
        };
        let cb1 = half(circle(r0, z0), (0.0, std::f64::consts::PI), a0, b0);
        let cb2 = half(
            circle(r0, z0),
            (std::f64::consts::PI, std::f64::consts::TAU),
            b0,
            a0,
        );
        let ct1 = half(circle(r1, z1), (0.0, std::f64::consts::PI), a1, b1);
        let ct2 = half(
            circle(r1, z1),
            (std::f64::consts::PI, std::f64::consts::TAU),
            b1,
            a1,
        );
        let mut ruling = |from: ocad_topo::VertexId, to: ocad_topo::VertexId, x: f64| {
            let p0 = Point3::new(x, 0.0, z0);
            let p1 = Point3::new(x * r1 / r0, 0.0, z1);
            let len = (p1 - p0).norm();
            b.add_edge(
                Curve3::Line(Line3::try_new(p0, (p1 - p0).normalize()).unwrap()),
                (0.0, len),
                from,
                to,
                &t,
            )
            .unwrap()
        };
        let ra = ruling(a0, a1, r0);
        let rb = ruling(b0, b1, -r0);
        let wall_surface = match kind {
            WallKind::RevolutionCylinder => {
                // The meridian rides a trimmed line: a swept surface's
                // bounded basis (a raw line's own domain is unbounded).
                let meridian =
                    Line3::try_new(Point3::new(r0, 0.0, z0), Vector3::new(0.0, 0.0, 1.0)).unwrap();
                Surface::Revolution(
                    ocad_brep::RevolutionSurface::try_new(
                        trimmed_line(meridian, 0.0, h),
                        Point3::origin(),
                        axis,
                    )
                    .unwrap(),
                )
            }
            WallKind::RevolutionFrustum => {
                let pa = Point3::new(r0, 0.0, z0);
                let pb = Point3::new(r1, 0.0, z1);
                let meridian = Line3::try_new(pa, (pb - pa).normalize()).unwrap();
                Surface::Revolution(
                    ocad_brep::RevolutionSurface::try_new(
                        trimmed_line(meridian, 0.0, (pb - pa).norm()),
                        Point3::origin(),
                        axis,
                    )
                    .unwrap(),
                )
            }
            WallKind::ExtrusionCylinder => {
                let rim = ocad_geom::Circle3::try_new(
                    Point3::new(0.0, 0.0, z0),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                    r0,
                )
                .unwrap();
                Surface::Extrusion(
                    ocad_brep::ExtrusionSurface::try_new(Curve3::Circle(rim), axis).unwrap(),
                )
            }
        };
        let mut wall = |uses: Vec<EdgeUse>| {
            b.add_face(wall_surface.clone(), true, vec![Loop { uses }], &t)
                .unwrap()
        };
        let f0 = wall(vec![
            EdgeUse {
                edge: cb1,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: rb,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: ct1,
                sense: Sense::Reversed,
            },
            EdgeUse {
                edge: ra,
                sense: Sense::Reversed,
            },
        ]);
        let f1 = wall(vec![
            EdgeUse {
                edge: cb2,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: ra,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: ct2,
                sense: Sense::Reversed,
            },
            EdgeUse {
                edge: rb,
                sense: Sense::Reversed,
            },
        ]);
        let e_bottom_full = b
            .add_edge(
                Curve3::Circle(circle(r0, z0)),
                (0.0, std::f64::consts::TAU),
                a0,
                a0,
                &t,
            )
            .unwrap();
        let e_top_full = b
            .add_edge(
                Curve3::Circle(circle(r1, z1)),
                (0.0, std::f64::consts::TAU),
                a1,
                a1,
                &t,
            )
            .unwrap();
        let mut disc = |edge, z: f64, sense| {
            b.add_face(
                Surface::Plane(
                    Plane::try_new(
                        Point3::new(0.0, 0.0, z),
                        Vector3::new(1.0, 0.0, 0.0),
                        Vector3::new(0.0, 1.0, 0.0),
                    )
                    .unwrap(),
                ),
                sense,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge,
                        sense: Sense::Forward,
                    }],
                }],
                &t,
            )
            .unwrap()
        };
        let f_bottom = disc(e_bottom_full, z0, false);
        let f_top = disc(e_top_full, z1, true);
        let solid = b
            .add_shell(
                [f0, f1, f_bottom, f_top]
                    .into_iter()
                    .map(|f| ocad_topo::FaceUse {
                        face: f,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        let solid = b.add_solid(solid).unwrap();
        (b.build(), solid)
    }

    #[test]
    fn revolution_wall_classes() {
        let (body, solid) = revolution_cylinder();
        let t = tols();
        assert_eq!(
            classify_point(&body, solid, Point3::new(0.5, 0.0, 0.5), &t).unwrap(),
            PointClass::Inside
        );
        assert_eq!(
            classify_point(&body, solid, Point3::new(1.5, 0.0, 0.5), &t).unwrap(),
            PointClass::Outside
        );
        // On the wall and just off it, at angles away from the seam.
        assert_eq!(
            classify_point(&body, solid, Point3::new(0.0, 1.0, 0.5), &t).unwrap(),
            PointClass::OnBoundary
        );
        let above = classify_point(&body, solid, Point3::new(0.0, 1.0 + 1e-8, 0.5), &t);
        assert!(above.is_ok(), "wall-adjacent query must not error");
        // On the caps.
        assert_eq!(
            classify_point(&body, solid, Point3::new(0.5, 0.0, -1.0), &t).unwrap(),
            PointClass::OnBoundary
        );
    }

    #[test]
    fn revolution_frustum_classes() {
        let (body, solid) = revolution_frustum();
        let t = tols();
        // Inside the frustum (radius at z=0.5 runs 2..1, midpoint 1.5).
        assert_eq!(
            classify_point(&body, solid, Point3::new(0.5, 0.5, 0.5), &t).unwrap(),
            PointClass::Inside
        );
        // Outside past the slanted wall (radius 1.5 at z=0.5, point at 1.4).
        assert_eq!(
            classify_point(&body, solid, Point3::new(1.9, 0.0, 0.5), &t).unwrap(),
            PointClass::Outside
        );
        // On the slanted wall: radius 1.5 at z=0.5.
        assert_eq!(
            classify_point(&body, solid, Point3::new(-1.5, 0.0, 0.5), &t).unwrap(),
            PointClass::OnBoundary
        );
    }

    #[test]
    fn extrusion_wall_classes() {
        let (body, solid) = extrusion_cylinder();
        let t = tols();
        assert_eq!(
            classify_point(&body, solid, Point3::new(0.5, 0.0, 0.5), &t).unwrap(),
            PointClass::Inside
        );
        assert_eq!(
            classify_point(&body, solid, Point3::new(1.5, 0.0, 0.5), &t).unwrap(),
            PointClass::Outside
        );
        // On the wall at the -y side (the far half of the rim, where the
        // seam-adjacent branch mapping matters).
        assert_eq!(
            classify_point(&body, solid, Point3::new(0.0, -1.0, 0.5), &t).unwrap(),
            PointClass::OnBoundary
        );
        // Inside near the seam ruling.
        assert_eq!(
            classify_point(&body, solid, Point3::new(0.5, 0.0, 1.9), &t).unwrap(),
            PointClass::Inside
        );
    }

    /// The ray carrier contract for a finite spline patch: a ray that
    /// crosses the carrier's extended plane outside the patch must not
    /// produce a boundary hit (the pre-contract geometric-plane shortcut
    /// clamped such hits onto the rim and poisoned the classifier).
    #[test]
    fn planar_spline_patch_ray_hits_respect_the_patch_bounds() {
        use ocad_kernel::fast_path::{Policy, with_policy};
        // The general ray march, and the patch's plane (the oblique-plane
        // recognition): a crossing of the plane beyond the patch is no hit.
        for policy in [Policy::GENERAL, Policy::ALL] {
            with_policy(policy, planar_spline_patch_ray_hits_under_the_policy);
        }
    }

    fn planar_spline_patch_ray_hits_under_the_policy() {
        use nalgebra::Vector4;
        let t = tols();
        let spline = ocad_geom::BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            vec![
                Vector4::new(0.0, 0.0, 0.0, 1.0),
                Vector4::new(1.0, 0.0, 0.0, 1.0),
                Vector4::new(0.0, 1.0, 0.0, 1.0),
                Vector4::new(1.0, 1.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let mut b = BodyBuilder::new();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ];
        let verts: Vec<_> = corners.iter().map(|&p| b.add_vertex(p)).collect();
        let mut edges = Vec::new();
        for k in 0..4 {
            let a = corners[k];
            let c = corners[(k + 1) % 4];
            let line = Line3::try_new(a, (c - a).normalize()).unwrap();
            edges.push(
                b.add_edge(
                    Curve3::Line(line),
                    (0.0, (c - a).norm()),
                    verts[k],
                    verts[(k + 1) % 4],
                    &t,
                )
                .unwrap(),
            );
        }
        let face = b
            .add_face(
                Surface::Spline(spline),
                true,
                vec![Loop {
                    uses: edges
                        .iter()
                        .map(|&edge| EdgeUse {
                            edge,
                            sense: Sense::Forward,
                        })
                        .collect(),
                }],
                &t,
            )
            .unwrap();
        let body = b.build();
        let inside = ray_face_hits_prepared(
            &body,
            face,
            Point3::new(0.5, 0.5, 1.0),
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
            &t,
            None,
            None,
        )
        .unwrap();
        assert_eq!(inside.hits.len(), 1);
        assert_eq!(inside.hits[0].side, DomainSide::Inside);
        let outside = ray_face_hits_prepared(
            &body,
            face,
            Point3::new(5.0, 0.5, 1.0),
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
            &t,
            None,
            None,
        )
        .unwrap();
        assert!(
            outside.hits.is_empty() && !outside.grazing,
            "off-patch plane hit must be no carrier hit: {outside:?}"
        );
        let behind = ray_face_hits_prepared(
            &body,
            face,
            Point3::new(0.5, 0.5, -1.0),
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
            &t,
            None,
            None,
        )
        .unwrap();
        assert!(
            behind.hits.is_empty() && !behind.grazing,
            "a crossing behind the ray origin must be filtered: {behind:?}"
        );
    }
}
