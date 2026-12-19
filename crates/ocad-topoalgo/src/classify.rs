//! Point classification against a solid (E-09 slice): ray parity with a
//! deterministic direction-retry ladder, in the shape of the reference's
//! solid classifier and springrep's nine fallback directions: a ray that
//! grazes an edge or touches a face
//! tangentially is abandoned, never guessed; the answer must come from a
//! clean ray or be reported as undecidable.

use nalgebra::{Point3, Vector3, vector};
use ocad_brep::Body;
use ocad_math::Tolerances;
use ocad_topo::SolidId;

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

/// Distance from a point to a supported surface (plane: signed plane
/// offset; cylinder: radial distance minus radius; swept carriers: the
/// projection foot's distance — the carrier minimum, unsigned).
fn surface_distance(surface: &ocad_brep::Surface, p: Point3<f64>) -> Result<f64, ClassifyError> {
    if let Some(plane) = crate::domain::geometric_plane(surface) {
        return Ok((p - plane.origin()).dot(&plane.normal()));
    }
    match surface {
        ocad_brep::Surface::Cylinder(s) => {
            let d = p - s.origin();
            let along = d.dot(&s.axis());
            let radial = (d - along * s.axis()).norm();
            Ok(radial - s.radius())
        }
        ocad_brep::Surface::Cone(s) => {
            let d = p - s.apex();
            let v = d.dot(&s.axis());
            let radial = (d - v * s.axis()).norm();
            let angle = s.semi_angle().abs();
            Ok(radial * angle.cos() - v.abs() * angle.sin())
        }
        ocad_brep::Surface::Sphere(s) => Ok((p - s.center()).norm() - s.radius()),
        ocad_brep::Surface::Torus(s) => {
            let d = p - s.center();
            let z = d.dot(&s.z_dir());
            let rho = d.dot(&s.x_dir()).hypot(d.dot(&s.y_dir()));
            let dr = rho - s.major_radius();
            Ok((dr * dr + z * z).sqrt() - s.minor_radius())
        }
        ocad_brep::Surface::Extrusion(_) | ocad_brep::Surface::Revolution(_) => {
            swept_surface_distance(surface, p).map_err(domain_map)
        }
        ocad_brep::Surface::Spline(s) => {
            let (u, v) = surface_to_uv(surface, p).map_err(domain_map)?;
            // A solve landing on the carrier's extension measures from the
            // patch rim.
            let ((u0, u1), (v0, v1)) = s.domain();
            let (u, v) = (u.clamp(u0, u1), v.clamp(v0, v1));
            let foot = crate::domain::uv_to_surface_point(surface, u, v).map_err(domain_map)?;
            Ok((p - foot).norm())
        }
        _ => Err(ClassifyError::Unsupported),
    }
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
    let geometry = body.face(face).map_err(|_| ClassifyError::Missing)?;
    let swept = match &geometry.surface {
        ocad_brep::Surface::Extrusion(_)
            if crate::domain::plane_view(&geometry.surface).is_none() =>
        {
            Some(SweptFaceDomain::new(body, face).map_err(domain_map)?)
        }
        ocad_brep::Surface::Revolution(_) => {
            Some(SweptFaceDomain::new(body, face).map_err(domain_map)?)
        }
        _ => None,
    };
    ray_face_hits_with_swept(body, face, origin, direction, t, swept.as_ref())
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
    let (u, v) = surface_to_uv(surface, q).map_err(|_| ClassifyError::Unsupported)?;
    let side = if let Some(domain) = swept {
        match domain.classify(u, v, t) {
            Ok(side) => side,
            Err(DomainError::Unsupported) => {
                out.grazing = true;
                return Ok(());
            }
            Err(DomainError::Missing) => return Err(ClassifyError::Missing),
        }
    } else {
        match point_in_domain(body, face, u, v, t) {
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
        point: q,
        uv: (u, v),
        side,
    });
    Ok(())
}

fn ray_face_hits_with_swept(
    body: &Body,
    face: ocad_topo::FaceId,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    t: &Tolerances,
    swept: Option<&SweptFaceDomain>,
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
                push_domain_hit(&mut out, body, face, &geometry.surface, swept, q, s_star, t)?;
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
            let Some(hits) = bilinear_ray_hits(spline, origin, direction, t) else {
                return Err(ClassifyError::Unsupported);
            };
            let Ok(hits) = hits else {
                out.grazing = true;
                return Ok(out);
            };
            for (u, v) in hits {
                let Ok(q) = spline.point(u, v) else {
                    out.grazing = true;
                    return Ok(out);
                };
                let distance = (q - origin).dot(&direction);
                push_domain_hit(
                    &mut out,
                    body,
                    face,
                    &geometry.surface,
                    swept,
                    q,
                    distance,
                    t,
                )?;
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
                let side = match domain.classify(u, v, t) {
                    Ok(side) => side,
                    Err(DomainError::Unsupported) => {
                        out.grazing = true;
                        continue;
                    }
                    Err(DomainError::Missing) => return Err(ClassifyError::Missing),
                };
                let point = uv_to_surface_point(&geometry.surface, u, v).map_err(domain_map)?;
                let distance = (point - origin).dot(&direction);
                out.hits.push(RayFaceHit {
                    distance,
                    point,
                    uv: (u, v),
                    side,
                });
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
/// as `Err(())`, not as a hard error.
fn ray_face_crossings(
    body: &Body,
    face: ocad_topo::FaceId,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    t: &Tolerances,
    swept: Option<&SweptFaceDomain>,
) -> Result<Result<usize, ()>, ClassifyError> {
    let result = ray_face_hits_with_swept(body, face, origin, direction, t, swept)?;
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
    Ok(Ok(count))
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
    let faces = body
        .solid_all_faces(solid)
        .map_err(|_| ClassifyError::Missing)?;
    // Boundary proximity: on a face surface and inside its domain, or on
    // an edge (domain boundary detection covers edges through their uv
    // images; an explicit edge-distance pass catches edge neighborhoods
    // outside any face's uv reach, which cannot happen for closed shells
    // but stays honest for open inputs).
    for use_ in &faces {
        let geometry = body.face(use_.face).map_err(|_| ClassifyError::Missing)?;
        let dist = surface_distance(&geometry.surface, p)?;
        if dist.abs() <= t.linear {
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
    // Ray parity ladder: unit directions, deterministic order. The swept
    // faces' member tables build once per query (every direction reuses
    // them); the analytic arms don't carry one.
    let swept_domains: Vec<Option<SweptFaceDomain>> = faces
        .iter()
        .map(|use_| {
            let geometry = body.face(use_.face).map_err(|_| ClassifyError::Missing)?;
            let swept = match geometry.surface {
                ocad_brep::Surface::Extrusion(_)
                    if crate::domain::plane_view(&geometry.surface).is_none() =>
                {
                    Some(SweptFaceDomain::new(body, use_.face).map_err(domain_map)?)
                }
                ocad_brep::Surface::Revolution(_) => {
                    Some(SweptFaceDomain::new(body, use_.face).map_err(domain_map)?)
                }
                ocad_brep::Surface::Torus(_) | ocad_brep::Surface::Spline(_) => {
                    Some(SweptFaceDomain::new(body, use_.face).map_err(domain_map)?)
                }
                _ => None,
            };
            Ok(swept)
        })
        .collect::<Result<Vec<_>, ClassifyError>>()?;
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
    for dir in directions {
        let dir = dir.normalize();
        let mut parity = 0usize;
        let mut clean = true;
        for (index, use_) in faces.iter().enumerate() {
            match ray_face_crossings(body, use_.face, p, dir, t, swept_domains[index].as_ref()) {
                Ok(Ok(count)) => {
                    parity += count;
                }
                Ok(Err(())) => {
                    clean = false;
                    break;
                }
                Err(e) => return Err(e),
            }
        }
        if clean {
            return Ok(if parity % 2 == 1 {
                PointClass::Inside
            } else {
                PointClass::Outside
            });
        }
    }
    Err(ClassifyError::Undecidable)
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
            let face = b
                .add_face(
                    Surface::Plane(Plane::try_new(origin, u3, v3).unwrap()),
                    true,
                    vec![Loop { uses }],
                    &tols(),
                )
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
}
