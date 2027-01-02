//! Solid measurement (E-04 slice): exact volume of an analytic solid by
//! the divergence theorem, `V = (1/3) * integral over the boundary of
//! p . n_out dA`.
//!
//! For plane faces the integral reduces to the signed polygon vector area
//! (chords + exact circular-segment corrections for arc edges); for
//! cylinder wall patches with iso-u/iso-v bounded loops it reduces to
//! `R^2 *` the signed uv area, exact because `p . n = R` on a cylinder
//! anchored on its axis. Both come out exact — no quadrature, no
//! sampling — which is what makes the boolean spike's volume identities
//! checkable to machine precision.

use std::collections::BTreeMap;

use ocad_brep::{Body, Curve3, Surface};
use ocad_kernel::fast_path::{self, PathId};
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceUse, SolidId};

use crate::domain::{
    DomainError, loop_uv_signed_area, loop_uv_signed_area_sampled, planar_loop_area_along,
    surface_to_uv, surface_to_uv_seeded,
};

impl From<DomainError> for MeasureError {
    fn from(error: DomainError) -> Self {
        match error {
            DomainError::Unsupported => MeasureError::Unsupported,
            DomainError::Missing => MeasureError::Missing,
        }
    }
}

/// Measurement failures, all typed.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum MeasureError {
    /// A face surface or edge kind is outside the supported slice.
    #[error("measurement does not support this geometry")]
    Unsupported,
    /// A referenced entity has no bound geometry.
    #[error("entity has no bound geometry")]
    Missing,
}

fn domain_map(e: DomainError) -> MeasureError {
    match e {
        DomainError::Unsupported => MeasureError::Unsupported,
        DomainError::Missing => MeasureError::Missing,
    }
}

fn signed_uv_area(
    body: &Body,
    face: ocad_topo::FaceId,
    loop_index: usize,
) -> Result<f64, MeasureError> {
    match loop_uv_signed_area(body, face, loop_index) {
        Ok(area) => Ok(area),
        Err(DomainError::Unsupported) => {
            loop_uv_signed_area_sampled(body, face, loop_index).map_err(domain_map)
        }
        Err(e) => Err(domain_map(e)),
    }
}

/// Signed volume contribution of one face of the shell (E-04): the exact
/// divergence integral `(1/3) * integral p . n_out dA` over that face.
/// The sum over the shell is [`solid_volume`]; callers instrument
/// per-face values to attribute a volume identity mismatch.
pub fn face_volume(body: &Body, use_: &FaceUse, _t: &Tolerances) -> Result<f64, MeasureError> {
    let geometry = body.face(use_.face).map_err(|_| MeasureError::Missing)?;
    let loops = body
        .topo()
        .face_loops(use_.face)
        .ok_or(MeasureError::Missing)?;
    let canonical = crate::domain::canonical_surface(&geometry.surface);
    let surface = canonical.as_ref().unwrap_or(&geometry.surface);
    if let Surface::Offset(_) = surface {
        return offset_face_volume(body, surface, geometry.window, loops, geometry.sense);
    }
    // The geometric plane covers the oblique planar patches too: the
    // integral runs along the loop in space, not in the carrier's own
    // parameters.
    if let Some(s) = crate::domain::geometric_plane(surface) {
        // p . n_out is constant over a plane: the face integral is
        // (offset of the plane along n_out) times the signed area.
        let n = s.normal();
        let n_out = body.face_outward_normal(use_.face, n);
        let offset = n_out.dot(&s.origin().coords);
        let mut area = 0.0;
        for loop_index in 0..loops.len() {
            area +=
                planar_loop_area_along(body, use_.face, loop_index, n_out).map_err(domain_map)?;
        }
        return Ok(offset * area / 3.0);
    }
    if let Surface::Cylinder(cyl) = surface {
        let (uv_area, vector_area) = cylinder_boundary_integrals(body, use_.face, cyl)?;
        let origin = cyl.origin().coords;
        let r = cyl.radius();
        return Ok((origin.dot(&vector_area) + r * r * uv_area) / 3.0);
    }
    if let Some(cyl) = match surface {
        Surface::Extrusion(e) => e.as_cylinder(),
        _ => None,
    } {
        let (uv_area, vector_area) = cylinder_boundary_integrals(body, use_.face, &cyl)?;
        let r = cyl.radius();
        return Ok((cyl.origin().coords.dot(&vector_area) + r * r * uv_area) / 3.0);
    }
    match surface {
        Surface::Cone(s) => cone_loop_volume(body, use_.face, s),
        Surface::Sphere(s) => {
            // Divergence integral over a spherical patch: p = C + R q with
            // outward normal n_out = sense q, so
            // (1/3) int p . n_out dA
            //   = (C . int n_out dA + sense R * patch_area) / 3.
            // The boundary loop integral gives int n_out dA directly; the
            // area reuses the spherical solid-angle integral.
            let area = sphere_face_area(body, use_.face, s)?;
            let center = s.center();
            let radius = s.radius();
            let loops = body
                .topo()
                .face_loops(use_.face)
                .ok_or(MeasureError::Missing)?;
            let mut boundary_area = nalgebra::Vector3::zeros();
            for loop_ in loops {
                for use_ in &loop_.uses {
                    let edge = body.edge(use_.edge).map_err(|_| MeasureError::Missing)?;
                    if edge.degenerated {
                        continue;
                    }
                    let (t0, t1) = edge.range;
                    let (start, end) = if use_.sense.is_forward() {
                        (t0, t1)
                    } else {
                        (t1, t0)
                    };
                    for (t, weight) in edge_quadrature(&edge.curve, start, end) {
                        let p = edge.curve.point(t).map_err(|_| MeasureError::Missing)?;
                        let dp = edge
                            .curve
                            .derivative(t)
                            .map_err(|_| MeasureError::Missing)?;
                        let (q, dq) = sphere_direction_and_derivative(p - center, &dp);
                        boundary_area += q.cross(&dq) * (radius * radius * weight);
                    }
                }
            }
            let boundary_area = boundary_area * 0.5;
            let sign = if geometry.sense { 1.0 } else { -1.0 };
            Ok((center.coords.dot(&boundary_area) + sign * radius * area) / 3.0)
        }
        Surface::Torus(s) => {
            let big = s.major_radius();
            let small = s.minor_radius();
            if torus_loops_cancel(loops) {
                let sense = if geometry.sense { 1.0 } else { -1.0 };
                return Ok(sense
                    * 2.0
                    * std::f64::consts::PI
                    * std::f64::consts::PI
                    * big
                    * small
                    * small);
            }
            let surface = Surface::Torus(s.clone());
            let pot = |v: f64| {
                -(small / 3.0)
                    * ((big * big + small * small) * v.sin()
                        + big * small * (1.5 * v + 0.25 * (2.0 * v).sin()))
            };
            let local = torus_loop_integral(body, &surface, loops, &pot)?;
            let vector_area = loops_vector_area(body, loops)?;
            Ok(local + s.center().coords.dot(&vector_area) / 3.0)
        }
        Surface::Spline(spline) => {
            if is_bilinear_patch(spline) {
                return bilinear_face_volume(body, use_, spline);
            }
            if spline_face_covers_domain(body, use_.face, spline)? {
                return spline_full_face_volume(spline, geometry.sense);
            }
            if spline.u_period().is_some() && cancelled_loops_ignoring_degenerate(body, loops)? {
                return spline_full_face_volume(spline, geometry.sense);
            }
            spline_trimmed_face_volume(body, use_, spline)
        }
        Surface::Revolution(surface) => revolution_face_volume(body, use_.face, surface),
        Surface::Extrusion(surface) => extrusion_face_volume(body, use_.face, surface),
        _ => Err(MeasureError::Unsupported),
    }
}

pub(crate) fn extrusion_knot_breaks(basis: &Curve3) -> Vec<f64> {
    match basis {
        Curve3::Spline(spline) => spline.knots().to_vec(),
        Curve3::Trimmed(trimmed) => extrusion_knot_breaks(&trimmed.basis),
        _ => Vec::new(),
    }
}

fn extrusion_g(basis: &Curve3, dir: &nalgebra::Vector3<f64>, u: f64) -> Result<f64, MeasureError> {
    let point = basis.point(u).map_err(|_| MeasureError::Missing)?;
    let tangent = basis.derivative(u).map_err(|_| MeasureError::Missing)?;
    Ok(point.coords.dot(&tangent.cross(dir)))
}

fn extrusion_integral(
    basis: &Curve3,
    dir: &nalgebra::Vector3<f64>,
    from: f64,
    to: f64,
) -> Result<f64, MeasureError> {
    if (to - from).abs() <= 1.0e-15 {
        return Ok(0.0);
    }
    let sign = if to >= from { 1.0 } else { -1.0 };
    let (lo, hi) = if to >= from { (from, to) } else { (to, from) };
    let mut breaks = vec![lo];
    let mut interior: Vec<f64> = extrusion_knot_breaks(basis)
        .into_iter()
        .filter(|&k| k > lo && k < hi)
        .collect();
    interior.sort_by(f64::total_cmp);
    interior.dedup();
    breaks.extend(interior);
    breaks.push(hi);
    let order = if matches!(basis, Curve3::Spline(_)) {
        16
    } else {
        32
    };
    let xs = ocad_math::gauss_points::gauss_points(order);
    let ws = ocad_math::gauss_points::gauss_weights(order);
    let mut total = 0.0;
    for pair in breaks.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if b <= a {
            continue;
        }
        let mid = 0.5 * (a + b);
        let half = 0.5 * (b - a);
        for (&x, &w) in xs.iter().zip(&ws) {
            // Rounding can carry a node out of a very short panel, and there
            // out of the basis's domain.
            let value = extrusion_g(basis, dir, (mid + half * x).clamp(a, b))?;
            total += w * value * half;
        }
    }
    Ok(sign * total)
}

/// Divergence volume of one face on a linear-extrusion surface. With
/// `S(u,v) = c(u) + d v` the vector-area normal is `N(u) = c'(u) x d`,
/// independent of `v`, and `p . N = c(u) . (c'(u) x d)` because `d . N = 0`.
/// An antiderivative `F(u)` of that density turns the face integral into
/// the loop boundary integral `∮ F(u) dv` (Green's theorem), integrated
/// here with Gauss quadrature along each edge and the periodic `u` branch
/// unwrapped when the basis is a full circle or ellipse.
fn extrusion_face_volume(
    body: &Body,
    face: ocad_topo::FaceId,
    surface: &ocad_brep::ExtrusionSurface,
) -> Result<f64, MeasureError> {
    let parameterized = Surface::Extrusion(surface.clone());
    let (raw_lo, raw_hi) = surface.u_domain();
    let period = crate::domain::closed_carrier_period(&surface.basis);
    if period.is_some() && !(raw_lo.is_finite() && raw_hi.is_finite() && raw_hi > raw_lo) {
        return Err(MeasureError::Unsupported);
    }
    // An unbounded non-periodic basis (a parabola or hyperbola) has no
    // natural left end; any finite anchor works because only potential
    // differences around a closed loop enter the integral.
    let domain_lo = if raw_lo.is_finite() { raw_lo } else { 0.0 };
    // The potential at every knot, so that a query integrates over no more
    // than the span it lies in.
    let end = period.map_or(raw_hi, |p| domain_lo + p);
    let mut stops: Vec<(f64, f64)> = vec![(domain_lo, 0.0)];
    let mut sum = 0.0;
    let mut knots = extrusion_knot_breaks(&surface.basis);
    knots.retain(|&k| k > domain_lo && k < end);
    knots.extend(period.map(|_| end));
    knots.sort_by(f64::total_cmp);
    knots.dedup();
    for knot in knots {
        let from = stops.last().map_or(domain_lo, |stop| stop.0);
        sum += extrusion_integral(&surface.basis, &surface.dir, from, knot)?;
        stops.push((knot, sum));
    }
    let potential = |u: f64| -> Result<f64, MeasureError> {
        let turns = period.map_or(0.0, |p| ((u - domain_lo) / p).floor());
        let inside = u - turns * period.unwrap_or(0.0);
        let index = stops.partition_point(|stop| stop.0 <= inside).max(1) - 1;
        let (from, before) = stops[index];
        let rest = extrusion_integral(&surface.basis, &surface.dir, from, inside)?;
        Ok(turns * sum + before + rest)
    };
    let loops = body.topo().face_loops(face).ok_or(MeasureError::Missing)?;
    let nearest = |x: f64, anchor: f64| match period {
        Some(p) => x + ((anchor - x) / p).round() * p,
        None => x,
    };
    let mut total = 0.0;
    for loop_ in loops {
        let mut cursor: Option<f64> = None;
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).map_err(|_| MeasureError::Missing)?;
            if edge.degenerated {
                continue;
            }
            let forward = use_.sense.is_forward();
            let (pa, pb) = crate::domain::traversal_endpoints(&edge.curve, edge.range, forward)
                .map_err(domain_map)?;
            let (ura, _) = surface_to_uv(&parameterized, pa).map_err(domain_map)?;
            let (urb, _) = surface_to_uv(&parameterized, pb).map_err(domain_map)?;
            let mut prev_u = match cursor {
                Some(current) => nearest(ura, current),
                None => ura,
            };
            let (lo, hi) = if edge.range.0 <= edge.range.1 {
                (edge.range.0, edge.range.1)
            } else {
                (edge.range.1, edge.range.0)
            };
            let mut nodes = boundary_edge_quadrature(&edge.curve, lo, hi);
            nodes.sort_by(|a, b| a.0.total_cmp(&b.0));
            let direction = if forward {
                (edge.range.1 - edge.range.0).signum()
            } else {
                (edge.range.0 - edge.range.1).signum()
            };
            if direction < 0.0 {
                nodes.reverse();
            }
            let mut integral = 0.0;
            for (t, weight) in nodes {
                let point = edge.curve.point(t).map_err(|_| MeasureError::Missing)?;
                let dp = edge
                    .curve
                    .derivative(t)
                    .map_err(|_| MeasureError::Missing)?;
                let seed = Some((prev_u, 0.0));
                let (raw_u, _) = crate::domain::surface_to_uv_seeded(&parameterized, point, seed)
                    .map_err(domain_map)?;
                let u = nearest(raw_u, prev_u);
                prev_u = u;
                let su = surface.u_derivative(u).map_err(|_| MeasureError::Missing)?;
                let sv = surface.dir;
                let a = su.norm_squared();
                let b = su.dot(&sv);
                let c = sv.norm_squared();
                let det = a * c - b * b;
                let rhs_u = su.dot(&dp);
                let rhs_v = sv.dot(&dp);
                // Where the profile touches the axis, an edge moves in `v` alone.
                let dv_dt = if a <= 1.0e-20 * c {
                    rhs_v / c
                } else if det <= 1.0e-28 * (a * c).max(1.0) {
                    return Err(MeasureError::Unsupported);
                } else {
                    (a * rhs_v - b * rhs_u) / det
                };
                integral += weight * potential(u)? * dv_dt;
            }
            let _ = urb;
            total += direction * integral;
            cursor = Some(prev_u);
        }
    }
    Ok(total / 3.0)
}

/// Divergence volume for a profile whose parameter range closes back on
/// itself (a torus-like surface of revolution). The boundary-integral
/// antiderivative follows the edge parameter map directly in `v`.
fn revolution_face_volume_closed_profile(
    body: &Body,
    face: ocad_topo::FaceId,
    surface: &ocad_brep::RevolutionSurface,
) -> Result<f64, MeasureError> {
    let parameterized = Surface::Revolution(surface.clone());
    let loops = body.topo().face_loops(face).ok_or(MeasureError::Missing)?;
    let tau = std::f64::consts::TAU;
    let nearest = |x: f64, anchor: f64| x + ((anchor - x) / tau).round() * tau;
    let potential = |u: f64, v: f64| -> Result<f64, MeasureError> {
        let b = surface.basis.point(v).map_err(|_| MeasureError::Missing)? - surface.origin;
        let z = b.dot(&surface.dir);
        let r = b - surface.dir * z;
        let rho2 = r.norm_squared();
        let m = surface
            .basis
            .derivative(v)
            .map_err(|_| MeasureError::Missing)?;
        let z_prime = m.dot(&surface.dir);
        let r_prime = m - surface.dir * z_prime;
        let r_dot = r.dot(&r_prime);
        let origin = surface.origin.coords;
        let origin_axial = origin.dot(&surface.dir);
        let origin_perp = origin - surface.dir * origin_axial;
        let c = origin_perp.dot(&r);
        let s = origin_perp.dot(&surface.dir.cross(&r));
        let g = z_prime * rho2 - r_dot * (origin_axial + z);
        let sin = ocad_math::deterministic::sin(u);
        let cos = ocad_math::deterministic::cos(u);
        Ok(u * g + z_prime * (c * sin - s * cos))
    };
    let mut total = 0.0;
    for loop_ in loops {
        let mut cursor: Option<f64> = None;
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).map_err(|_| MeasureError::Missing)?;
            if edge.degenerated {
                continue;
            }
            let forward = use_.sense.is_forward();
            let (pa, pb) = crate::domain::traversal_endpoints(&edge.curve, edge.range, forward)
                .map_err(domain_map)?;
            let (ura, _) = surface_to_uv(&parameterized, pa).map_err(domain_map)?;
            let (urb, _) = surface_to_uv(&parameterized, pb).map_err(domain_map)?;
            if let Curve3::Circle(circle) = &edge.curve {
                let center = circle.center() - surface.origin;
                let radial = center - surface.dir * center.dot(&surface.dir);
                if radial.norm() <= 1.0e-7 && circle.normal().cross(&surface.dir).norm() <= 1.0e-9 {
                    let winding = if circle.normal().dot(&surface.dir) >= 0.0 {
                        1.0
                    } else {
                        -1.0
                    };
                    let start = match cursor {
                        Some(current) => nearest(ura, current),
                        None => ura,
                    };
                    let span = if forward {
                        edge.range.1 - edge.range.0
                    } else {
                        edge.range.0 - edge.range.1
                    };
                    cursor = Some(start + span * winding);
                    continue;
                }
            }
            let mut prev_u = match cursor {
                Some(current) => nearest(ura, current),
                None => ura,
            };
            let (lo, hi) = if edge.range.0 <= edge.range.1 {
                (edge.range.0, edge.range.1)
            } else {
                (edge.range.1, edge.range.0)
            };
            let mut nodes = edge_quadrature(&edge.curve, lo, hi);
            nodes.sort_by(|a, b| a.0.total_cmp(&b.0));
            let direction = if forward {
                (edge.range.1 - edge.range.0).signum()
            } else {
                (edge.range.0 - edge.range.1).signum()
            };
            if direction < 0.0 {
                nodes.reverse();
            }
            let mut integral = 0.0;
            for (t, weight) in nodes {
                let point = edge.curve.point(t).map_err(|_| MeasureError::Missing)?;
                let dp = edge
                    .curve
                    .derivative(t)
                    .map_err(|_| MeasureError::Missing)?;
                let (raw_u, v) = surface_to_uv(&parameterized, point).map_err(domain_map)?;
                let u = nearest(raw_u, prev_u);
                prev_u = u;
                let su = surface
                    .u_derivative(u, v)
                    .map_err(|_| MeasureError::Missing)?;
                let sv = surface
                    .v_derivative(u, v)
                    .map_err(|_| MeasureError::Missing)?;
                let a = su.norm_squared();
                let b = su.dot(&sv);
                let c = sv.norm_squared();
                let det = a * c - b * b;
                let rhs_u = su.dot(&dp);
                let rhs_v = sv.dot(&dp);
                // Where the profile touches the axis, an edge moves in `v` alone.
                let dv_dt = if a <= 1.0e-20 * c {
                    rhs_v / c
                } else if det <= 1.0e-28 * (a * c).max(1.0) {
                    return Err(MeasureError::Unsupported);
                } else {
                    (a * rhs_v - b * rhs_u) / det
                };
                let f = potential(u, v)?;
                integral += weight * f * dv_dt;
            }
            total += direction * integral;
            cursor = Some(nearest(urb, prev_u));
        }
    }
    Ok(total / 3.0)
}

/// Divergence volume of a face of revolution. With the axis origin `O` and
/// profile coordinates `z = (C - O) . a`, `r` perpendicular to the axis,
/// the surface integrand is `g(v) = z'|r|^2 - (r.r') z` (independent of the
/// rotation angle), plus the offset term `O . (Su x Sv)`. Integrating the
/// periodic 1-form `G(v) du` (with `G' = g`) along the face loops gives the
/// profile contribution through Green's theorem; a loop winding around a
/// pole adds the pole's full-turn `G` term. The offset contribution uses
/// the loops' vector area, so the result stays independent of the seam and
/// branch-cut choices.
fn revolution_face_volume(
    body: &Body,
    face: ocad_topo::FaceId,
    surface: &ocad_brep::RevolutionSurface,
) -> Result<f64, MeasureError> {
    let parameterized = Surface::Revolution(surface.clone());
    let loops = body.topo().face_loops(face).ok_or(MeasureError::Missing)?;
    let (basis_lo, basis_hi) = surface.basis.domain();
    if basis_lo.is_finite()
        && basis_hi.is_finite()
        && basis_hi > basis_lo
        && let (Ok(p0), Ok(p1)) = (surface.basis.point(basis_lo), surface.basis.point(basis_hi))
        && (p0 - p1).norm() <= 1.0e-9 * (1.0 + p0.coords.norm() + p1.coords.norm())
    {
        return revolution_face_volume_closed_profile(body, face, surface);
    }
    let tau = std::f64::consts::TAU;
    let nearest = |x: f64, anchor: f64| x + ((anchor - x) / tau).round() * tau;
    let g = |v: f64| -> Result<f64, MeasureError> {
        let b = surface.basis.point(v).map_err(|_| MeasureError::Missing)? - surface.origin;
        let z = b.dot(&surface.dir);
        let r = b - surface.dir * z;
        let rho2 = r.norm_squared();
        let m = surface
            .basis
            .derivative(v)
            .map_err(|_| MeasureError::Missing)?;
        let z_prime = m.dot(&surface.dir);
        let r_prime = m - surface.dir * z_prime;
        Ok(z_prime * rho2 - r.dot(&r_prime) * z)
    };
    let (v_domain_lo, _) = surface.v_domain();
    if !v_domain_lo.is_finite() {
        return Err(MeasureError::Unsupported);
    }
    let xs = ocad_math::gauss_points::gauss_points(16);
    let ws = ocad_math::gauss_points::gauss_weights(16);
    // `g` over a stretch of the profile, no panel across a knot or longer
    // than a quarter of the stretch from the domain's start.
    let knots = extrusion_knot_breaks(&surface.basis);
    let gathered = |from: f64, to: f64| -> Result<f64, MeasureError> {
        if !(from.is_finite() && to.is_finite()) {
            return Err(MeasureError::Missing);
        }
        let (lo, hi) = (from.min(to), from.max(to));
        let longest = 0.25 * (hi - v_domain_lo).abs().max((v_domain_lo - lo).abs());
        let mut ends = vec![lo];
        ends.extend(knots.iter().copied().filter(|&k| k > lo && k < hi));
        ends.push(hi);
        let mut sum = 0.0;
        for pair in ends.windows(2).filter(|pair| pair[1] > pair[0]) {
            let panels = ((pair[1] - pair[0]) / longest).ceil().clamp(1.0, 4.0) as usize;
            let half = 0.5 * (pair[1] - pair[0]) / panels as f64;
            for panel in 0..panels {
                let mid = pair[0] + half * (2 * panel + 1) as f64;
                for (&x, &w) in xs.iter().zip(&ws) {
                    sum += w * g(mid + half * x)? * half;
                }
            }
        }
        Ok(if to >= from { sum } else { -sum })
    };
    let antiderivative = |v: f64| gathered(v_domain_lo, v);
    if cancelled_loops_ignoring_degenerate(body, loops)? {
        let geometry = body.face(face).map_err(|_| MeasureError::Missing)?;
        let sense = if geometry.sense { 1.0 } else { -1.0 };
        let (v0, v1) = surface.v_domain();
        if !v1.is_finite() {
            return Err(MeasureError::Unsupported);
        }
        let _ = v0;
        return Ok(sense * tau * antiderivative(v1)? / 3.0);
    }
    let pole_v = crate::domain::revolution_pole_parameter(&parameterized);
    let sense = body.face(face).map_err(|_| MeasureError::Missing)?.sense;
    let mut profile_integral = 0.0;
    for loop_ in loops {
        let mut cursor: Option<f64> = None;
        let mut loop_start: Option<f64> = None;
        // The pole the loop starts at, and the sense of the pole edge just passed.
        let mut from_pole: Option<(f64, bool, Option<bool>)> = None;
        let mut pole_edge: Option<bool> = None;
        let only_poles = loop_
            .uses
            .iter()
            .all(|use_| body.edge(use_.edge).is_ok_and(|edge| edge.degenerated));
        let mut integral = 0.0;
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).map_err(|_| MeasureError::Missing)?;
            if edge.degenerated && !only_poles {
                pole_edge = Some(use_.sense.is_forward());
                continue;
            }
            if edge.degenerated {
                let p = edge
                    .curve
                    .point(edge.range.0)
                    .map_err(|_| MeasureError::Missing)?;
                let (_, v) = surface_to_uv(&parameterized, p).map_err(domain_map)?;
                let sign = if use_.sense.is_forward() { 1.0 } else { -1.0 };
                let span = crate::domain::face_u_span(body, face).map_err(domain_map)?;
                let jump = sign * span;
                integral += jump * antiderivative(v)?;
                let anchor = cursor.unwrap_or(0.0);
                if loop_start.is_none() {
                    loop_start = Some(anchor);
                }
                cursor = Some(anchor + jump);
                continue;
            }
            let forward = use_.sense.is_forward();
            let (pa, _) = crate::domain::traversal_endpoints(&edge.curve, edge.range, forward)
                .map_err(domain_map)?;
            let (ura, _) = surface_to_uv(&parameterized, pa).map_err(domain_map)?;
            let near_a = crate::domain::ends_at_pole(&parameterized, pa);
            let initial_u = match cursor {
                Some(current) if near_a => current,
                Some(current) => nearest(ura, current),
                None => ura,
            };
            if loop_start.is_none() {
                loop_start = Some(initial_u);
            }
            let (start, end) = if forward {
                edge.range
            } else {
                (edge.range.1, edge.range.0)
            };
            // The azimuth is followed from node to node, so they go in turn.
            let mut nodes = edge_quadrature(&edge.curve, start, end);
            nodes.sort_by(|a, b| (a.0 - start).abs().total_cmp(&(b.0 - start).abs()));
            // An edge leaves the axis at an azimuth its end point there does
            // not tell: that of its tangent, read against a point beside it;
            // where it leaves along the axis, that point's own.
            let azimuth_at_axis = |t: f64, beside: f64, ahead: f64| {
                let off_axis = |q: nalgebra::Vector3<f64>| q - surface.dir * q.dot(&surface.dir);
                let along = off_axis(edge.curve.derivative(t).ok()? * ahead);
                let point = edge.curve.point(beside).ok()?;
                let arm = off_axis(point - surface.origin);
                if arm.norm() <= 1.0e-12 {
                    return None;
                }
                let (raw_u, _) = surface_to_uv(&parameterized, point).ok()?;
                if along.norm() <= 1.0e-9 {
                    return Some(raw_u);
                }
                let sine = surface.dir.dot(&along.cross(&arm));
                Some(raw_u - ocad_math::deterministic::atan2(sine, along.dot(&arm)))
            };
            let ahead = (end - start).signum();
            let mut previous_u = initial_u;
            if near_a
                && let Some(&(beside, _)) = nodes.first()
                && let Some(u) = azimuth_at_axis(start, beside, ahead)
            {
                let point = edge.curve.point(start).map_err(|_| MeasureError::Missing)?;
                let (_, v) = surface_to_uv(&parameterized, point).map_err(domain_map)?;
                let inside = edge
                    .curve
                    .point(beside)
                    .map_err(|_| MeasureError::Missing)?;
                let (_, near) = surface_to_uv(&parameterized, inside).map_err(domain_map)?;
                if cursor.is_none() {
                    previous_u = u;
                    loop_start = Some(u);
                    from_pole = Some((v, near > v, pole_edge.take()));
                } else {
                    let edge = pole_edge.take();
                    let turn = crate::domain::turn_at_pole(initial_u, u, near > v, sense, edge);
                    previous_u = initial_u + turn;
                }
                if cursor.is_some() {
                    integral += antiderivative(v)? * (previous_u - initial_u);
                }
            }
            let mut last: Option<(f64, f64)> = None;
            for &(t, weight) in &nodes {
                let point = edge.curve.point(t).map_err(|_| MeasureError::Missing)?;
                let along = edge
                    .curve
                    .derivative(t)
                    .map_err(|_| MeasureError::Missing)?;
                let (raw_u, v) = surface_to_uv(&parameterized, point).map_err(domain_map)?;
                let up_to = match last {
                    Some((from, sum)) => sum + gathered(from, v)?,
                    None => antiderivative(v)?,
                };
                last = Some((v, up_to));
                let arm = point - surface.origin;
                let arm = arm - surface.dir * arm.dot(&surface.dir);
                let square = arm.norm_squared();
                if square > 1.0e-24 {
                    let turning = surface.dir.dot(&arm.cross(&along)) / square;
                    integral += weight * up_to * turning;
                    previous_u = nearest(raw_u, previous_u);
                }
            }
            let (_, pb) = crate::domain::traversal_endpoints(&edge.curve, edge.range, forward)
                .map_err(domain_map)?;
            let last_u = if crate::domain::ends_at_pole(&parameterized, pb) {
                nodes
                    .last()
                    .and_then(|&(beside, _)| azimuth_at_axis(end, beside, -ahead))
            } else {
                Some(surface_to_uv(&parameterized, pb).map_err(domain_map)?.0)
            };
            previous_u = last_u.map_or(previous_u, |u| nearest(u, previous_u));
            cursor = Some(previous_u);
        }
        if let (Some((v, above, edge)), Some(start), Some(end)) = (from_pole, loop_start, cursor) {
            let turn = crate::domain::turn_at_pole(end, start, above, sense, pole_edge.or(edge));
            integral += antiderivative(v)? * turn;
            cursor = Some(end + turn);
        }
        let mut j = -integral;
        if let (Some(start), Some(end)) = (loop_start, cursor) {
            let winding = ((end - start) / tau).round();
            if winding != 0.0 {
                if let Some(pole_v) = pole_v {
                    j += winding * tau * antiderivative(pole_v)?;
                }
            }
        }
        profile_integral += j;
    }
    let vector_area = loops_vector_area(body, loops)?;
    let origin = surface.origin.coords;
    Ok((origin.dot(&vector_area) + profile_integral) / 3.0)
}

/// Whether every non-degenerate edge of these loops is traversed equally in
/// both directions: the whole-surface seam balance of a closed spline body
/// such as an ellipsoid or a converted sphere.
fn cancelled_loops_ignoring_degenerate(
    body: &Body,
    loops: &[ocad_topo::Loop],
) -> Result<bool, MeasureError> {
    let mut balance: std::collections::BTreeMap<ocad_topo::EdgeId, i32> =
        std::collections::BTreeMap::new();
    let mut any = false;
    for loop_ in loops {
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).map_err(|_| MeasureError::Missing)?;
            if edge.degenerated {
                continue;
            }
            any = true;
            let entry = balance.entry(use_.edge).or_insert(0);
            *entry += if use_.sense.is_forward() { 1 } else { -1 };
        }
    }
    Ok(any && balance.values().all(|&v| v == 0))
}

/// Full-domain divergence volume of a closed spline surface (an ellipsoid
/// or converted sphere): `(1/3) int p . (Su x Sv) du dv` over the natural
/// domain.
fn spline_full_face_volume(
    spline: &ocad_geom::BSplineSurface,
    sense: bool,
) -> Result<f64, MeasureError> {
    let total = spline_whole_integral(spline, |point, du, dv| point.coords.dot(&du.cross(&dv)))?;
    let sign = if sense { 1.0 } else { -1.0 };
    Ok(sign * total / 3.0)
}

/// The integral over a spline's whole domain of a density of its point and
/// partials, by tensor-product Gauss quadrature on each of its patches. The
/// order rises in each direction until that changes next to nothing, so that a
/// patch costs what its own shape asks for.
fn spline_whole_integral(
    spline: &ocad_geom::BSplineSurface,
    density: impl Fn(nalgebra::Point3<f64>, nalgebra::Vector3<f64>, nalgebra::Vector3<f64>) -> f64,
) -> Result<f64, MeasureError> {
    const ORDERS: [usize; 5] = [6, 12, 24, 40, ocad_math::gauss_points::GAUSS_POINTS_MAX];
    const AGREE: f64 = 1.0e-12;
    let ((u0, u1), (v0, v1)) = spline.domain();
    if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite() && u1 > u0 && v1 > v0)
    {
        return Err(MeasureError::Unsupported);
    }
    let rules = ORDERS.map(|order| {
        let points = ocad_math::gauss_points::gauss_points(order);
        let weights = ocad_math::gauss_points::gauss_weights(order);
        let pairs = points.iter().copied().zip(weights.iter().copied());
        pairs.collect::<Vec<_>>()
    });
    let spans = |knots: &[f64], lo: f64, hi: f64| -> Vec<(f64, f64)> {
        let inside = |pair: &&[f64]| pair[1] > pair[0] && pair[0] >= lo && pair[1] <= hi;
        let pairs = knots.windows(2).filter(inside);
        let found: Vec<(f64, f64)> = pairs.map(|pair| (pair[0], pair[1])).collect();
        if found.is_empty() {
            return vec![(lo, hi)];
        }
        found
    };
    // One patch by the rules numbered `at`: the integral, and that of the
    // density's size.
    let patch = |(ua, ub): (f64, f64), (va, vb): (f64, f64), at: [usize; 2]| {
        let (half_u, half_v) = (0.5 * (ub - ua), 0.5 * (vb - va));
        let (mut sum, mut size) = (0.0, 0.0);
        for &(xu, wu) in &rules[at[0]] {
            let u = ua + half_u * (xu + 1.0);
            for &(xv, wv) in &rules[at[1]] {
                let v = va + half_v * (xv + 1.0);
                let (point, du, dv) = spline
                    .point_and_derivatives(u, v)
                    .map_err(|_| MeasureError::Unsupported)?;
                let part = wu * wv * density(point, du, dv);
                sum += part;
                size += part.abs();
            }
        }
        Ok::<_, MeasureError>((sum * half_u * half_v, size * half_u * half_v))
    };
    let u_spans = spans(spline.knots_u(), u0, u1);
    let v_spans = spans(spline.knots_v(), v0, v1);
    let mut total = 0.0;
    for &along_u in &u_spans {
        // Patches beside each other ask for much the same orders.
        let mut from = [0, 0];
        for &along_v in &v_spans {
            let mut at = from;
            let (mut sum, _) = patch(along_u, along_v, at)?;
            let mut settled = [false; 2];
            while let Some(way) = (0..2).find(|&way| !settled[way]) {
                if at[way] + 1 == ORDERS.len() {
                    settled[way] = true;
                    continue;
                }
                let mut next = at;
                next[way] += 1;
                let (finer, size) = patch(along_u, along_v, next)?;
                settled[way] = (finer - sum).abs() <= AGREE * size;
                if settled[way] {
                    from[way] = at[way];
                } else {
                    // What was enough the other way may not be any more.
                    settled[1 - way] = false;
                }
                (at, sum) = (next, finer);
            }
            total += sum;
        }
    }
    Ok(total)
}

/// Whether every boundary edge of a spline face runs along the natural
/// parameter domain border, so the face spans the whole surface domain with
/// only collapsed-pole borders omitted from the topological loops.
fn spline_face_covers_domain(
    body: &Body,
    face: ocad_topo::FaceId,
    spline: &ocad_geom::BSplineSurface,
) -> Result<bool, MeasureError> {
    let covers = fast_path::attempt_result(PathId::SplineFaceCoversDomain, || {
        spline_face_covers_domain_rule(body, face, spline).map(|covers| covers.then_some(()))
    })?;
    Ok(covers.is_some())
}

/// [`spline_face_covers_domain`]'s rule.
fn spline_face_covers_domain_rule(
    body: &Body,
    face: ocad_topo::FaceId,
    spline: &ocad_geom::BSplineSurface,
) -> Result<bool, MeasureError> {
    let ((u0, u1), (v0, v1)) = spline.domain();
    if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite() && u1 > u0 && v1 > v0)
    {
        return Ok(false);
    }
    let loops = body.topo().face_loops(face).ok_or(MeasureError::Missing)?;
    let surface = Surface::Spline(spline.clone());
    let tol_u = 1.0e-5 * (u1 - u0).max(1.0);
    let tol_v = 1.0e-5 * (v1 - v0).max(1.0);
    let u_period = spline.u_period();
    let v_period = spline.v_period();
    let on_border = |x: f64, lo: f64, hi: f64, period: Option<f64>, tol: f64| -> bool {
        match period {
            Some(p) if p > 0.0 => {
                let r = (x - lo).rem_euclid(p);
                r <= tol || p - r <= tol
            }
            _ => (x - lo).abs() <= tol || (hi - x).abs() <= tol,
        }
    };
    let mut any_edge = false;
    for loop_ in loops {
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).map_err(|_| MeasureError::Missing)?;
            if edge.degenerated {
                continue;
            }
            any_edge = true;
            let (lo, hi) = if edge.range.0 <= edge.range.1 {
                (edge.range.0, edge.range.1)
            } else {
                (edge.range.1, edge.range.0)
            };
            for fraction in [0.2, 0.5, 0.8] {
                let t = lo + (hi - lo) * fraction;
                let point = edge.curve.point(t).map_err(|_| MeasureError::Missing)?;
                let Ok((u, v)) = surface_to_uv_seeded(&surface, point, None) else {
                    return Ok(false);
                };
                if !on_border(u, u0, u1, u_period, tol_u) && !on_border(v, v0, v1, v_period, tol_v)
                {
                    return Ok(false);
                }
            }
        }
    }
    Ok(any_edge)
}

/// Full-domain area of a spline face spanning the natural domain:
/// tensor-product Gauss quadrature over the knot spans of `|Su x Sv|`.
fn spline_full_face_area(spline: &ocad_geom::BSplineSurface) -> Result<f64, MeasureError> {
    Ok(spline_whole_integral(spline, |_, du, dv| du.cross(&dv).norm())?.abs())
}

/// Divergence volume of a trimmed non-planar B-spline face: the boundary
/// integral of the density `p . (Su x Sv)` antiderivative along the face
/// loops (Green's theorem in parameter space). When `u` is periodic and `v`
/// is open the `v`-antiderivative is periodic in `u` and the integral runs
/// along `du`, so seamless latitude loops still enclose the band; otherwise
/// the `u`-antiderivative runs along `dv`. Open axes clamp to the surface
/// domain; the stored loops already follow the face sense, so the boundary
/// integral carries the outward orientation.
fn spline_trimmed_face_volume(
    body: &Body,
    use_: &FaceUse,
    spline: &ocad_geom::BSplineSurface,
) -> Result<f64, MeasureError> {
    let density = |u: f64, v: f64| -> Result<f64, MeasureError> {
        let (u, v) = spline.wrap_parameters(u, v);
        let (point, du, dv) = spline
            .point_and_derivatives(u, v)
            .map_err(|_| MeasureError::Missing)?;
        Ok(point.coords.dot(&du.cross(&dv)))
    };
    Ok(spline_boundary_integral(body, use_.face, spline, &density)? / 3.0)
}

/// The 1D Gauss integral of `sample` on `[a, b]`, split at the interior
/// knots in `knots`.
fn spline_gauss_1d(
    knots: &[f64],
    a: f64,
    b: f64,
    xs: &[f64],
    ws: &[f64],
    mut sample: impl FnMut(f64) -> Result<f64, MeasureError>,
) -> Result<f64, MeasureError> {
    if b <= a {
        return Ok(0.0);
    }
    let mut breaks = vec![a];
    let mut interior: Vec<f64> = knots.iter().copied().filter(|&k| k > a && k < b).collect();
    interior.sort_by(f64::total_cmp);
    interior.dedup();
    breaks.extend(interior);
    breaks.push(b);
    let mut total = 0.0;
    for pair in breaks.windows(2) {
        let (seg_a, seg_b) = (pair[0], pair[1]);
        if seg_b <= seg_a {
            continue;
        }
        let mid = 0.5 * (seg_a + seg_b);
        let half = 0.5 * (seg_b - seg_a);
        for (&x, &w) in xs.iter().zip(ws) {
            total += w * sample(mid + half * x)? * half;
        }
    }
    Ok(total)
}

/// Green boundary integral of a parametric density over a face on a
/// spline surface: `integral_D density du dv = contour(omega)` with the
/// primitive chosen so it stays single-valued on periodic carriers.
fn spline_boundary_integral(
    body: &Body,
    face: ocad_topo::FaceId,
    spline: &ocad_geom::BSplineSurface,
    density: &dyn Fn(f64, f64) -> Result<f64, MeasureError>,
) -> Result<f64, MeasureError> {
    let ((u0, u1), (v0, v1)) = spline.domain();
    if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite() && u1 > u0 && v1 > v0)
    {
        return Err(MeasureError::Unsupported);
    }
    let u_period = spline.u_period();
    let v_period = spline.v_period();
    let order = 8usize;
    let xs = ocad_math::gauss_points::gauss_points(order);
    let ws = ocad_math::gauss_points::gauss_weights(order);
    let integrate_u = |a: f64, b: f64, v: f64| -> Result<f64, MeasureError> {
        spline_gauss_1d(spline.knots_u(), a, b, &xs, &ws, |u| density(u, v))
    };
    let integrate_v = |a: f64, b: f64, u: f64| -> Result<f64, MeasureError> {
        spline_gauss_1d(spline.knots_v(), a, b, &xs, &ws, |v| density(u, v))
    };
    let surface = Surface::Spline(spline.clone());
    // Borders that coincide in space are told apart by nothing but the
    // parameter along which the primitive runs.
    let open_v = (0..3).any(|k| {
        let u = u0 + (u1 - u0) * (0.2 + 0.3 * f64::from(k));
        let ends = spline.point(u, v0).ok().zip(spline.point(u, v1).ok());
        ends.is_some_and(|(a, b)| (a - b).norm() > 1.0e-6)
    });
    let use_v_primitive = u_period.is_some() && v_period.is_none();
    let potential_u = |u: f64, v: f64| -> Result<f64, MeasureError> {
        if let Some(period) = u_period {
            let turns = ((u - u0) / period).floor();
            let residual = u - (u0 + turns * period);
            let mut total = turns * integrate_u(u0, u1, v)?;
            if residual > 0.0 {
                total += integrate_u(u0, u0 + residual, v)?;
            }
            Ok(total)
        } else {
            let u = u.clamp(u0, u1);
            if (u - u0).abs() <= 1.0e-15 * (u1 - u0).max(1.0) {
                Ok(0.0)
            } else {
                integrate_u(u0, u, v)
            }
        }
    };
    let potential_v = |u: f64, v: f64| -> Result<f64, MeasureError> {
        let v = v.clamp(v0, v1);
        if (v - v0).abs() <= 1.0e-15 * (v1 - v0).max(1.0) {
            Ok(0.0)
        } else {
            integrate_v(v0, v, u)
        }
    };
    let loops = body.topo().face_loops(face).ok_or(MeasureError::Missing)?;
    let nearest = |x: f64, anchor: f64, lo: f64, hi: f64, period: Option<f64>| match period {
        Some(p) if p > 0.0 => x + ((anchor - x) / p).round() * p,
        _ => x.clamp(lo, hi),
    };
    // A seam run both ways adds nothing where the primitive is the same on
    // either side of it.
    let seams_cancel = use_v_primitive && u_period.is_some() && open_v;
    let mut runs: BTreeMap<ocad_topo::EdgeId, i32> = BTreeMap::new();
    for use_ in loops.iter().flat_map(|loop_| &loop_.uses) {
        *runs.entry(use_.edge).or_default() += if use_.sense.is_forward() { 1 } else { -1 };
    }
    let mut integral = 0.0;
    for loop_ in loops {
        let mut cursor: Option<(f64, f64)> = None;
        for edge_use in &loop_.uses {
            let edge = body
                .edge(edge_use.edge)
                .map_err(|_| MeasureError::Missing)?;
            if seams_cancel && !edge.degenerated && runs.get(&edge_use.edge) == Some(&0) {
                cursor = None;
                continue;
            }
            if edge.degenerated {
                // A side of the domain drawn together to a point: nothing in
                // space, but the potential is not nothing along it.
                if u_period.is_none() && v_period.is_none() {
                    integral += collapsed_side(body, face, edge_use, &potential_u)?;
                }
                continue;
            }
            let forward = edge_use.sense.is_forward();
            let (pa, pb) = crate::domain::traversal_endpoints(&edge.curve, edge.range, forward)
                .map_err(domain_map)?;
            let (ura, vra) = surface_to_uv(&surface, pa).map_err(domain_map)?;
            let (urp, vrp) = surface_to_uv(&surface, pb).map_err(domain_map)?;
            let mut prev_u = match cursor {
                Some((cu, _)) => nearest(ura, cu, u0, u1, u_period),
                None => nearest(ura, ura, u0, u1, u_period),
            };
            let mut prev_v = match cursor {
                Some((_, cv)) => nearest(vra, cv, v0, v1, v_period),
                None => nearest(vra, vra, v0, v1, v_period),
            };
            let (lo, hi) = if edge.range.0 <= edge.range.1 {
                (edge.range.0, edge.range.1)
            } else {
                (edge.range.1, edge.range.0)
            };
            let mut nodes = boundary_edge_quadrature(&edge.curve, lo, hi);
            nodes.sort_by(|a, b| a.0.total_cmp(&b.0));
            let direction = if forward {
                (edge.range.1 - edge.range.0).signum()
            } else {
                (edge.range.0 - edge.range.1).signum()
            };
            if direction < 0.0 {
                nodes.reverse();
            }
            let mut edge_integral = 0.0;
            for (t, weight) in nodes {
                let point = edge.curve.point(t).map_err(|_| MeasureError::Missing)?;
                let dp = edge
                    .curve
                    .derivative(t)
                    .map_err(|_| MeasureError::Missing)?;
                let seed = Some((prev_u.clamp(u0, u1), prev_v.clamp(v0, v1)));
                let (raw_u, raw_v) =
                    surface_to_uv_seeded(&surface, point, seed).map_err(domain_map)?;
                let u = nearest(raw_u, prev_u, u0, u1, u_period);
                let v = nearest(raw_v, prev_v, v0, v1, v_period);
                prev_u = u;
                prev_v = v;
                let (_, su, sv) = spline
                    .point_and_derivatives(u, v)
                    .map_err(|_| MeasureError::Missing)?;
                let (g00, g01, g11) = (su.dot(&su), su.dot(&sv), sv.dot(&sv));
                let det = g00 * g11 - g01 * g01;
                if !det.is_finite() || det <= 1.0e-30 {
                    // Singular boundary nodes carry no defined parameter rates.
                    continue;
                }
                let (a, b) = (su.dot(&dp), sv.dot(&dp));
                let integrand = if use_v_primitive {
                    let du_dt = (g11 * a - g01 * b) / det;
                    -potential_v(u, v)? * du_dt
                } else {
                    let dv_dt = (g00 * b - g01 * a) / det;
                    potential_u(u, v)? * dv_dt
                };
                edge_integral += weight * integrand;
            }
            integral += direction * edge_integral;
            cursor = Some((
                nearest(urp, prev_u, u0, u1, u_period),
                nearest(vrp, prev_v, v0, v1, v_period),
            ));
        }
    }
    Ok(integral)
}

/// The boundary integral of a potential along a degenerated edge, over its
/// image in the face's parameters; nothing where it has none.
fn collapsed_side(
    body: &Body,
    face: ocad_topo::FaceId,
    use_: &EdgeUse,
    potential: &dyn Fn(f64, f64) -> Result<f64, MeasureError>,
) -> Result<f64, MeasureError> {
    const PANELS: usize = 4;
    let geometry = body.face(face).map_err(|_| MeasureError::Missing)?;
    let image = geometry.pcurves.iter().find(|image| {
        image.edge == use_.edge && image.sense.is_none_or(|sense| sense == use_.sense)
    });
    let Some(image) = image else {
        return Ok(0.0);
    };
    let (from, to) = image.range;
    let step = (to - from) / PANELS as f64;
    let order = 8usize;
    let xs = ocad_math::gauss_points::gauss_points(order);
    let ws = ocad_math::gauss_points::gauss_weights(order);
    let mut total = 0.0;
    for panel in 0..PANELS {
        let middle = from + (panel as f64 + 0.5) * step;
        for (x, w) in xs.iter().zip(ws.iter()) {
            let s = middle + 0.5 * step * x;
            let at = image.curve.point(s);
            let along = image.curve.derivative(s);
            total += 0.5 * step * w * potential(at.x, at.y)? * along.y;
        }
    }
    Ok(if use_.sense.is_forward() {
        total
    } else {
        -total
    })
}

/// Whether the patch is a non-rational bilinear patch: degree one in
/// both directions over four unit-weight poles, where the point and the
/// first partials are polynomial in the parameters.
fn is_bilinear_patch(spline: &ocad_geom::BSplineSurface) -> bool {
    fast_path::attempt(PathId::BilinearPatch, || {
        is_bilinear_patch_rule(spline).then_some(())
    })
    .is_some()
}

/// [`is_bilinear_patch`]'s rule.
fn is_bilinear_patch_rule(spline: &ocad_geom::BSplineSurface) -> bool {
    spline.degree_u() == 1
        && spline.degree_v() == 1
        && spline.n_u() == 2
        && spline.n_v() == 2
        && spline
            .controls()
            .iter()
            .all(|pole| (pole.w - 1.0).abs() <= 1.0e-12)
}

/// Signed volume contribution of a face on a bilinear patch: the density
/// `p . (S_u x S_v)` is a polynomial of degree two in each parameter, so
/// the boundary integral of its `v`-antiderivative along the loop's uv
/// image (Green's theorem) is exact. At a node the antiderivative comes
/// from the quadratic through the density at three `v` stations; the
/// parameter speeds along the edge solve `S_u u' + S_v v' = p'`. The stored
/// loops follow the face sense, so the boundary integral carries the
/// outward orientation without a second sense factor.
fn bilinear_face_volume(
    body: &Body,
    use_: &FaceUse,
    spline: &ocad_geom::BSplineSurface,
) -> Result<f64, MeasureError> {
    let loops = body
        .topo()
        .face_loops(use_.face)
        .ok_or(MeasureError::Missing)?;
    let surface = Surface::Spline(spline.clone());
    let ((u_lo, u_hi), (v_lo, v_hi)) = spline.domain();
    if !(u_hi - u_lo).is_finite() || !(v_hi - v_lo).is_finite() {
        return Err(MeasureError::Unsupported);
    }
    let _ = u_lo;
    let step = (v_hi - v_lo) / 4.0;
    let density = |u: f64, v: f64| -> Result<f64, MeasureError> {
        let p = spline.point(u, v).map_err(|_| MeasureError::Missing)?;
        let du = spline
            .u_derivative(u, v)
            .map_err(|_| MeasureError::Missing)?;
        let dv = spline
            .v_derivative(u, v)
            .map_err(|_| MeasureError::Missing)?;
        Ok(p.coords.dot(&du.cross(&dv)))
    };
    let antiderivative = |u: f64, v: f64| -> Result<f64, MeasureError> {
        // Newton forward differences through the stations v_lo, v_lo +
        // step, v_lo + 2 step, integrated in s = (v - v_lo) / step.
        let (p0, p1, p2) = (
            density(u, v_lo)?,
            density(u, v_lo + step)?,
            density(u, v_lo + 2.0 * step)?,
        );
        let (d1, d2) = (p1 - p0, p2 - 2.0 * p1 + p0);
        let s = (v - v_lo) / step;
        Ok(step * (p0 * s + d1 * s * s / 2.0 + d2 * (s * s * s / 6.0 - s * s / 4.0)))
    };
    let mut total = 0.0;
    for loop_ in loops {
        for edge_use in &loop_.uses {
            let edge = body
                .edge(edge_use.edge)
                .map_err(|_| MeasureError::Missing)?;
            if edge.degenerated {
                continue;
            }
            let (t0, t1) = edge.range;
            let (start, end) = if edge_use.sense.is_forward() {
                (t0, t1)
            } else {
                (t1, t0)
            };
            for (t, weight) in edge_quadrature(&edge.curve, start, end) {
                let p = edge.curve.point(t).map_err(|_| MeasureError::Missing)?;
                let dp = edge
                    .curve
                    .derivative(t)
                    .map_err(|_| MeasureError::Missing)?;
                let (u, v) = crate::domain::surface_to_uv(&surface, p).map_err(domain_map)?;
                let su = spline
                    .u_derivative(u, v)
                    .map_err(|_| MeasureError::Missing)?;
                let sv = spline
                    .v_derivative(u, v)
                    .map_err(|_| MeasureError::Missing)?;
                let (g00, g01, g11) = (su.dot(&su), su.dot(&sv), sv.dot(&sv));
                let det = g00 * g11 - g01 * g01;
                if !det.is_finite() || det <= 1.0e-30 {
                    // Singular boundary nodes carry no defined parameter rates.
                    continue;
                }
                let (a, b) = (su.dot(&dp), sv.dot(&dp));
                let u_speed = (g11 * a - g01 * b) / det;
                total += antiderivative(u, v)? * u_speed * weight;
            }
        }
    }
    // Green's theorem: the loop integral of the v-antiderivative in u is
    // the negated surface integral of the density; the stored loops already
    // follow the face sense.
    Ok(-total / 3.0)
}

/// Boundary integrals for a cylindrical face patch over its loops:
/// `(uv_area, vector_area)` where `uv_area = -sum(v du)` and
/// `vector_area = -R sum(v n_s(u) du)` (Green's theorem on the cylinder,
/// which keeps the offset between disjoint latitude circles). Latitude
/// circles and rulings use closed forms; other carrier curves integrate
/// the same parameter derivatives along their parameter span.
fn cylinder_boundary_integrals(
    body: &Body,
    face: ocad_topo::FaceId,
    cyl: &ocad_geom::Cylinder,
) -> Result<(f64, nalgebra::Vector3<f64>), MeasureError> {
    let loops = body.topo().face_loops(face).ok_or(MeasureError::Missing)?;
    let surface = Surface::Cylinder(cyl.clone());
    let axis = cyl.axis();
    let origin = cyl.origin();
    let radius = cyl.radius();
    let x = cyl.x_dir();
    let y = cyl.y_dir();
    let frame_normal = x.cross(&y);
    let mut uv_area = 0.0;
    let mut vector_area = nalgebra::Vector3::zeros();
    for loop_ in loops {
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).map_err(|_| MeasureError::Missing)?;
            if edge.degenerated {
                continue;
            }
            let (p0, _) = crate::domain::traversal_endpoints(
                &edge.curve,
                edge.range,
                use_.sense.is_forward(),
            )
            .map_err(domain_map)?;
            match &edge.curve {
                Curve3::Circle(circle) if circle.normal().cross(&axis).norm() <= 1.0e-9 => {
                    let (u0, v) = surface_to_uv(&surface, p0).map_err(domain_map)?;
                    let winding = if circle.normal().dot(&frame_normal) >= 0.0 {
                        1.0
                    } else {
                        -1.0
                    };
                    let delta = if use_.sense.is_forward() {
                        edge.range.1 - edge.range.0
                    } else {
                        edge.range.0 - edge.range.1
                    };
                    let du = winding * delta;
                    let u1 = u0 + du;
                    uv_area -= v * du;
                    let n_integral = x * (u1.sin() - u0.sin()) + y * (u0.cos() - u1.cos());
                    vector_area -= radius * v * n_integral;
                }
                Curve3::Line(_) => {}
                _ => {
                    let (start, end) = if use_.sense.is_forward() {
                        edge.range
                    } else {
                        (edge.range.1, edge.range.0)
                    };
                    let mut uv_sum = 0.0;
                    let mut vec_sum = nalgebra::Vector3::zeros();
                    for (t, weight) in edge_quadrature(&edge.curve, start, end) {
                        let p = edge.curve.point(t).map_err(|_| MeasureError::Missing)?;
                        let dp = edge
                            .curve
                            .derivative(t)
                            .map_err(|_| MeasureError::Missing)?;
                        let (u, v) = surface_to_uv(&surface, p).map_err(domain_map)?;
                        let radial = x * u.cos() + y * u.sin();
                        let tangent = -x * u.sin() + y * u.cos();
                        let rho = (p - origin - axis * v).norm();
                        let du = dp.dot(&tangent) / rho;
                        let v = (p - origin).dot(&axis);
                        uv_sum += weight * v * du;
                        vec_sum += radial * (weight * radius * v * du);
                    }
                    uv_area -= uv_sum;
                    vector_area -= vec_sum;
                }
            }
        }
    }
    Ok((uv_area, vector_area))
}

/// Exact signed volume of the solid bounded by one shell. Positive iff the
/// faces are oriented outwards; void shells subtract their cavity magnitude,
/// so the result follows the outer shell's orientation.
pub fn solid_volume(body: &Body, solid: SolidId, t: &Tolerances) -> Result<f64, MeasureError> {
    // Cones about the origin far larger than the body cancel to its volume
    // and leave their rounding.
    const FAR: f64 = 100.0;
    // The edges tell a small piece of a large surface from all of it.
    let edges = (0..body.topo().len_edges() as u32).filter_map(|edge| body.edge(EdgeId(edge)).ok());
    let places = edges.flat_map(|edge| {
        let (from, to) = edge.range;
        [0.0, 0.25, 0.5, 0.75, 1.0].map(|k| edge.curve.point(from + (to - from) * k).ok())
    });
    let bounds = places.flatten().fold(None, |bounds, p| match bounds {
        None => Some((p, p)),
        Some((low, high)) => Some((p.inf(&low), p.sup(&high))),
    });
    if let Some((low, high)) = bounds {
        let middle = nalgebra::center(&low, &high).coords;
        if middle.norm() > FAR * (high - low).norm() {
            let shift = ocad_math::Rigid3::new(nalgebra::Matrix3::identity(), -middle);
            return volume_about_origin(&ocad_build::transformed_body(body, &shift), solid, t);
        }
    }
    volume_about_origin(body, solid, t)
}

fn volume_about_origin(body: &Body, solid: SolidId, t: &Tolerances) -> Result<f64, MeasureError> {
    let data = body.solid(solid).map_err(|_| MeasureError::Missing)?;
    let outer = body
        .topo()
        .shell_faces(data.shell)
        .ok_or(MeasureError::Missing)?;
    let mut total = 0.0f64;
    for use_ in outer {
        total += face_volume(body, use_, t)?;
    }
    let outer_sign = if total >= 0.0 { 1.0 } else { -1.0 };
    for void in data.voids {
        let faces = body.topo().shell_faces(void).ok_or(MeasureError::Missing)?;
        let mut cavity = 0.0f64;
        for use_ in faces {
            cavity += face_volume(body, use_, t)?;
        }
        total -= outer_sign * cavity.abs();
    }
    Ok(total)
}

/// How near the apex, along the axis and relative to the apex's distance
/// from the origin, a cone point counts as the apex itself.
const APEX_V: f64 = 1.0e-12;

/// Exact unsigned area of one face: planes sum their loops' signed uv
/// areas (holes enter negative), cylinder walls scale the same sum by the
/// radius (`dA = R du dv`). The absolute value makes the result
/// orientation-independent: loops are anchored to the face's outward
/// normal, which is anti-parallel to the parametrization on `sense=false`
/// faces.
///
/// A face with no loops carries its natural restriction (the reference's
/// face-from-surface-with-tolerance form): the area integrates
/// |Du x Dv| over the surface's natural domain — gauss in both directions
/// (the reference's Gauss caliber; the abscissa table lives in
/// ocad-math). Carried for the revolution surfaces the DRAW `mkface`
/// produces; the analytic kinds keep their loop calibers.
pub fn face_area(body: &Body, use_: &FaceUse, _t: &Tolerances) -> Result<f64, MeasureError> {
    let geometry = body.face(use_.face).map_err(|_| MeasureError::Missing)?;
    let loops = body
        .topo()
        .face_loops(use_.face)
        .ok_or(MeasureError::Missing)?;
    let canonical = crate::domain::canonical_surface(&geometry.surface);
    let surface = canonical.as_ref().unwrap_or(&geometry.surface);
    if loops.is_empty() {
        return natural_area(surface);
    }
    if let Some(area) =
        fast_path::attempt_result(PathId::PlanarFaceArea, || -> Result<_, MeasureError> {
            if crate::domain::plane_view(surface).is_none() {
                return Ok(None);
            }
            let mut area = 0.0;
            for loop_index in 0..loops.len() {
                area += signed_uv_area(body, use_.face, loop_index)?;
            }
            Ok(Some(area.abs()))
        })?
    {
        return Ok(area);
    }
    // A planar spline (or other geometric-plane carrier) whose
    // parameterization is not the plane's own: integrate the loop in space.
    if let Some(plane) = crate::domain::geometric_plane(surface) {
        let n_out = body.face_outward_normal(use_.face, plane.normal());
        let mut area = 0.0;
        for loop_index in 0..loops.len() {
            area +=
                planar_loop_area_along(body, use_.face, loop_index, n_out).map_err(domain_map)?;
        }
        return Ok(area.abs());
    }
    // The swept carriers: the boundary integral of the metric density's
    // antiderivative over each loop's uv image (the uv-area pre-pass
    // below only serves the analytic scalings, which the swept density
    // walk replaces).
    if matches!(surface, Surface::Extrusion(_) | Surface::Revolution(_)) {
        let mut total = 0.0;
        for loop_index in 0..loops.len() {
            total += crate::domain::swept_loop_density_integral(body, use_.face, loop_index)
                .map_err(domain_map)?;
        }
        return Ok(total.abs());
    }
    if let Surface::Sphere(s) = surface {
        return sphere_face_area(body, use_.face, s);
    }
    if let Surface::Cylinder(s) = surface {
        let (uv_area, _) = cylinder_boundary_integrals(body, use_.face, s)?;
        return Ok(s.radius() * uv_area.abs());
    }
    if let Surface::Spline(s) = surface {
        if spline_face_covers_domain(body, use_.face, s)? {
            return spline_full_face_area(s);
        }
        if s.u_period().is_some() && cancelled_loops_ignoring_degenerate(body, loops)? {
            return spline_full_face_area(s);
        }
        return spline_face_area(body, use_.face, s);
    }
    if let Surface::Offset(_) = surface {
        return offset_face_area(body, surface, geometry.window, loops);
    }
    let mut uv_area = 0.0;
    for loop_index in 0..loops.len() {
        uv_area += signed_uv_area(body, use_.face, loop_index)?;
    }
    match surface {
        Surface::Plane(_) => Ok(uv_area.abs()),
        Surface::Cylinder(s) => Ok(s.radius() * uv_area.abs()),
        // The lateral wall's dA = |v| |k| sqrt(1 + k^2) du dv over the
        // trimmed uv domain: Green's theorem along the boundary loops with
        // F(v) = |k| sqrt(1 + k^2) v |v| / 2, F'(v) = |v| |k| sqrt(1 + k^2).
        Surface::Cone(s) => {
            let k = s.semi_angle().tan().abs();
            let scale = k * (1.0 + k * k).sqrt();
            let turn = cone_loop_integral(body, use_.face, s, &|_, v| 0.5 * scale * v * v.abs())?;
            Ok(turn.abs())
        }
        Surface::Torus(s) => {
            let big = s.major_radius();
            let small = s.minor_radius();
            if torus_loops_cancel(loops) {
                return Ok(4.0 * std::f64::consts::PI * std::f64::consts::PI * big * small);
            }
            let surface = Surface::Torus(s.clone());
            let pot = |v: f64| -small * (big * v + small * v.sin());
            Ok(torus_loop_integral(body, &surface, loops, &pot)?.abs())
        }
        // The swept carriers: the boundary integral of the metric
        // density's antiderivative over each loop's uv image.
        Surface::Extrusion(_) | Surface::Revolution(_) => {
            let mut total = 0.0;
            for loop_index in 0..loops.len() {
                total += crate::domain::swept_loop_density_integral(body, use_.face, loop_index)
                    .map_err(|e| {
                        if std::env::var("OCAD_AREA_DEBUG").is_ok() {
                            eprintln!(
                                "swept area face {:?} loop {loop_index} err {e:?}",
                                use_.face
                            );
                        }
                        domain_map(e)
                    })?;
            }
            Ok(total.abs())
        }
        _ => Err(MeasureError::Unsupported),
    }
}

/// Unit radial direction and its derivative from a sphere-local point and
/// point derivative. Projecting to the direction removes the small radial
/// deviation of boundary curves that approximate the sphere.
fn sphere_direction_and_derivative(
    local: nalgebra::Vector3<f64>,
    derivative: &nalgebra::Vector3<f64>,
) -> (nalgebra::Vector3<f64>, nalgebra::Vector3<f64>) {
    let distance = local.norm();
    if !(distance.is_finite() && distance > 0.0) {
        return (nalgebra::Vector3::zeros(), nalgebra::Vector3::zeros());
    }
    let q = local / distance;
    let dq = (*derivative - q * q.dot(derivative)) / distance;
    (q, dq)
}

/// Gauss-Legendre nodes and weights over an edge's traversal range. Spline
/// edges break at their interior knots so every polynomial span gets its own
/// rule; the node list carries the traversal sign (reversed ranges have
/// negative weights).
fn edge_quadrature(curve: &Curve3, start: f64, end: f64) -> Vec<(f64, f64)> {
    let order = match curve {
        Curve3::Spline(_) => 16,
        _ => 32,
    };
    let xs = ocad_math::gauss_points::gauss_points(order);
    let ws = ocad_math::gauss_points::gauss_weights(order);
    let mut nodes = Vec::new();
    for pair in edge_breaks(curve, start, end).windows(2) {
        let (mid, half) = (0.5 * (pair[0] + pair[1]), 0.5 * (pair[1] - pair[0]));
        for (&x, &w) in xs.iter().zip(&ws) {
            nodes.push((mid + half * x, half * w));
        }
    }
    nodes
}

/// The ends of an edge's smooth panels in traversal order: a spline edge
/// breaks at its interior knots. Empty for an edge of no length.
fn edge_breaks(curve: &Curve3, start: f64, end: f64) -> Vec<f64> {
    let (lo, hi) = (start.min(end), start.max(end));
    if !(lo.is_finite() && hi.is_finite() && hi > lo) {
        return Vec::new();
    }
    let mut breaks = vec![lo];
    if let Curve3::Spline(spline) = curve {
        let mut interior: Vec<f64> = spline
            .knots()
            .iter()
            .copied()
            .filter(|&k| k > lo && k < hi)
            .collect();
        interior.sort_by(f64::total_cmp);
        interior.dedup();
        breaks.extend(interior);
    }
    breaks.push(hi);
    if end < start {
        breaks.reverse();
    }
    breaks
}

/// Knot spans of a long spline edge one Gauss panel covers.
const SPANS_PER_PANEL: usize = 8;

/// Boundary quadrature for volume/area loop integrals; a spline edge with
/// many knot spans (a converted boolean curve) shares one Gauss rule among
/// neighbouring spans rather than spending one on each. The panels follow
/// the knots, which crowd where the curve turns sharply: a single rule over
/// the whole edge missed such turns by up to 6e-5 of the volume. A curve of
/// lower degree bends or breaks at its knots and gets a rule on every span.
pub(crate) fn boundary_edge_quadrature(curve: &Curve3, start: f64, end: f64) -> Vec<(f64, f64)> {
    if let Curve3::Spline(spline) = curve {
        let (lo, hi) = if start <= end {
            (start, end)
        } else {
            (end, start)
        };
        let mut interior: Vec<f64> = spline
            .knots()
            .iter()
            .copied()
            .filter(|&k| k > lo && k < hi)
            .collect();
        interior.sort_by(f64::total_cmp);
        interior.dedup();
        if interior.len() > 32 && spline.degree() >= 3 {
            let sign = if end >= start { 1.0 } else { -1.0 };
            let xs = ocad_math::gauss_points::gauss_points(16);
            let ws = ocad_math::gauss_points::gauss_weights(16);
            let mut breaks = vec![lo];
            breaks.extend(
                interior
                    .iter()
                    .copied()
                    .skip(SPANS_PER_PANEL - 1)
                    .step_by(SPANS_PER_PANEL),
            );
            breaks.push(hi);
            return breaks
                .windows(2)
                .flat_map(|pair| {
                    let mid = 0.5 * (pair[0] + pair[1]);
                    let half = 0.5 * (pair[1] - pair[0]);
                    xs.iter()
                        .zip(ws.iter())
                        .map(move |(&x, &w)| (mid + half * x, half * sign * w))
                })
                .collect();
        }
    }
    edge_quadrature(curve, start, end)
}

/// The most times one panel of [`halved_until_settled`] is halved.
const HALVINGS: usize = 20;

/// `f` integrated from `a` to `b` by one Gauss rule.
fn gauss_panel(
    f: &impl Fn(f64) -> Result<f64, MeasureError>,
    a: f64,
    b: f64,
) -> Result<f64, MeasureError> {
    const ORDER: usize = 16;
    let (mid, half) = (0.5 * (a + b), 0.5 * (b - a));
    let xs = ocad_math::gauss_points::gauss_points(ORDER);
    let ws = ocad_math::gauss_points::gauss_weights(ORDER);
    let mut sum = 0.0;
    for (&x, &w) in xs.iter().zip(&ws) {
        sum += w * f(mid + half * x)?;
    }
    Ok(half * sum)
}

/// `f` integrated over `range`, whose one-panel value is `whole`, halving
/// each panel until its halves agree with it. The solid-angle field peaks
/// where a boundary passes the reference direction's antipode, which a fixed
/// rule does not notice.
fn halved_until_settled(
    f: &impl Fn(f64) -> Result<f64, MeasureError>,
    range: (f64, f64),
    whole: f64,
    tolerance: f64,
    halvings: usize,
) -> Result<f64, MeasureError> {
    let mid = 0.5 * (range.0 + range.1);
    let (left, right) = (gauss_panel(f, range.0, mid)?, gauss_panel(f, mid, range.1)?);
    if halvings == 0 || (left + right - whole).abs() <= tolerance.max(1.0e-14 * whole.abs()) {
        return Ok(left + right);
    }
    Ok(
        halved_until_settled(f, (range.0, mid), left, tolerance, halvings - 1)?
            + halved_until_settled(f, (mid, range.1), right, tolerance, halvings - 1)?,
    )
}

/// Area of one spherical face by the solid-angle line integral
/// (`a` is a reference direction chosen away from the loop; the result is
/// the face area modulo the full-sphere solid angle `4 pi`).
fn sphere_face_area(
    body: &Body,
    face: ocad_topo::FaceId,
    sphere: &ocad_geom::Sphere,
) -> Result<f64, MeasureError> {
    let geometry = body.face(face).map_err(|_| MeasureError::Missing)?;
    let orientation = if geometry.sense { 1.0 } else { -1.0 };
    let loops = body.topo().face_loops(face).ok_or(MeasureError::Missing)?;
    let radius = sphere.radius();
    let center = sphere.center();
    let local = |p: nalgebra::Point3<f64>| -> nalgebra::Vector3<f64> { p.coords - center.coords };
    let unit = |p: nalgebra::Point3<f64>| -> nalgebra::Vector3<f64> {
        let v = local(p);
        v / v.norm()
    };
    let mut edges = Vec::new();
    for uses in loops.iter() {
        for use_ in &uses.uses {
            let edge = body.edge(use_.edge).map_err(|_| MeasureError::Missing)?;
            if edge.degenerated {
                continue;
            }
            let (t0, t1) = edge.range;
            let (start, end) = if use_.sense.is_forward() {
                (t0, t1)
            } else {
                (t1, t0)
            };
            edges.push((&edge.curve, start, end));
        }
    }
    if edges.is_empty() {
        return Ok(4.0 * std::f64::consts::PI * radius * radius);
    }
    // Reference directions for the solid-angle field; pick the one whose
    // antipode sits farthest from every boundary sample.
    let candidates: [(f64, f64, f64); 13] = [
        (1.0, 0.0, 0.0),
        (-1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, -1.0, 0.0),
        (0.0, 0.0, 1.0),
        (0.0, 0.0, -1.0),
        (0.5773502691896258, 0.5773502691896258, 0.5773502691896258),
        (-0.5773502691896258, 0.5773502691896258, 0.5773502691896258),
        (0.5773502691896258, -0.5773502691896258, 0.5773502691896258),
        (0.5773502691896258, 0.5773502691896258, -0.5773502691896258),
        (-0.5773502691896258, -0.5773502691896258, 0.5773502691896258),
        (-0.5773502691896258, 0.5773502691896258, -0.5773502691896258),
        (0.5773502691896258, -0.5773502691896258, -0.5773502691896258),
    ];
    // Dense boundary sampling catches a pole/singularity the sparse
    // quadrature nodes could otherwise miss when choosing the reference
    // direction for the solid-angle field.
    let mut samples = Vec::new();
    for &(curve, start, end) in &edges {
        const SAMPLES: usize = 64;
        for step in 0..=SAMPLES {
            let t = start + (end - start) * step as f64 / SAMPLES as f64;
            if let Ok(p) = curve.point(t) {
                samples.push(unit(p));
            }
        }
    }
    let mut best_a = nalgebra::Vector3::new(1.0, 0.0, 0.0);
    let mut best_margin = -1.0f64;
    for (x, y, z) in candidates {
        let a = nalgebra::Vector3::new(x, y, z);
        let margin = samples
            .iter()
            .map(|q| 1.0 + q.dot(&a))
            .fold(f64::INFINITY, f64::min);
        // Keep the first direction on near-ties: boundary sampling noise
        // must not switch the reference axis and perturb the integral.
        if margin > best_margin + 1.0e-9 {
            best_margin = margin;
            best_a = a;
        }
    }
    let sphere_area = 4.0 * std::f64::consts::PI * radius * radius;
    let mut total: f64 = 0.0;
    for &(curve, start, end) in &edges {
        let density = |t: f64| -> Result<f64, MeasureError> {
            let p = curve.point(t).map_err(|_| MeasureError::Missing)?;
            let dp = curve.derivative(t).map_err(|_| MeasureError::Missing)?;
            let (q, dq) = sphere_direction_and_derivative(local(p), &dp);
            let denom = 1.0 + q.dot(&best_a);
            Ok(if denom.abs() > 1.0e-12 {
                q.cross(&dq).dot(&best_a) * radius * radius / denom
            } else {
                0.0
            })
        };
        for pair in edge_breaks(curve, start, end).windows(2) {
            let whole = gauss_panel(&density, pair[0], pair[1])?;
            total += halved_until_settled(
                &density,
                (pair[0], pair[1]),
                whole,
                1.0e-14 * sphere_area,
                HALVINGS,
            )?;
        }
    }
    let area = (orientation * total).rem_euclid(sphere_area);
    if area.abs() <= 1.0e-9 * sphere_area && total.abs() <= 1.0e-9 * sphere_area {
        Ok(sphere_area)
    } else {
        Ok(area)
    }
}

/// Face area on a non-planar spline surface: Green's identity in the
/// surface's parameter plane with the primitive chosen along the
/// non-periodic axis, so seamless latitude loops on a `u`-periodic carrier
/// still enclose the band. This mirrors the reference's Gauss surface
/// integral over the face domain, replacing its pcurve walk with the
/// edges' projected uv image.
fn spline_face_area(
    body: &Body,
    face: ocad_topo::FaceId,
    spline: &ocad_geom::BSplineSurface,
) -> Result<f64, MeasureError> {
    let density = |u: f64, v: f64| -> Result<f64, MeasureError> {
        let (u, v) = spline.wrap_parameters(u, v);
        let (_, du, dv) = spline
            .point_and_derivatives(u, v)
            .map_err(|_| MeasureError::Unsupported)?;
        Ok(du.cross(&dv).norm())
    };
    Ok(spline_boundary_integral(body, face, spline, &density)?.abs())
}

/// Area of a face on a non-canonical offset surface. The analytic and
/// planar-spline bases reduce to canonical carriers above; the remaining
/// bases (a surface of revolution or a general spline) keep the offset
/// parameterization and have no closed-form density table. The metric
/// density |Du x Dv| is integrated through the uv boundary loops with
/// Gauss quadrature (Green's theorem), the same boundary-integral shape as
/// the spline path, and the boundary uv images come from a local Newton
/// projection bounded by the face window (or the finite natural domain).
fn offset_face_area(
    body: &Body,
    surface: &Surface,
    window: Option<(f64, f64, f64, f64)>,
    loops: &[ocad_topo::Loop],
) -> Result<f64, MeasureError> {
    let integrand = |u: f64, v: f64| -> Result<f64, MeasureError> {
        let (_, du, dv) = offset_partials(surface, u, v)?;
        Ok(du.cross(&dv).norm())
    };
    Ok(offset_face_integral(body, surface, window, loops, integrand)?.abs())
}

/// Divergence volume contribution of a face on a non-canonical offset
/// surface: `(1/3) integral p . n_out dA`, with the density `p . (Du x Dv)`
/// integrated over the face domain by the same boundary quadrature as
/// [`offset_face_area`].
fn offset_face_volume(
    body: &Body,
    surface: &Surface,
    window: Option<(f64, f64, f64, f64)>,
    loops: &[ocad_topo::Loop],
    sense: bool,
) -> Result<f64, MeasureError> {
    let integrand = |u: f64, v: f64| -> Result<f64, MeasureError> {
        let (point, du, dv) = offset_partials(surface, u, v)?;
        Ok(point.coords.dot(&du.cross(&dv)))
    };
    let integral = offset_face_integral(body, surface, window, loops, integrand)?;
    // Loops wind about the outward normal, so an integral along them has the
    // face's sense in it already; one over the whole carrier does not.
    let whole = loops.is_empty() || cancelled_loops_ignoring_degenerate(body, loops)?;
    let sign = if whole && !sense { -1.0 } else { 1.0 };
    Ok(sign * integral / 3.0)
}

/// An offset carrier's point and partials, on its continuation where a
/// mitred face reaches past the natural domain.
fn offset_partials(
    surface: &Surface,
    u: f64,
    v: f64,
) -> Result<ocad_brep::SurfacePartials, MeasureError> {
    surface
        .point_and_derivatives(u, v)
        .or_else(|_| surface.point_and_derivatives_extended(u, v))
        .map_err(|_| MeasureError::Unsupported)
}

/// Scalar integral of `integrand` over a face on a non-canonical offset
/// surface, using a finite uv box (the face window or the finite natural
/// domain), tensor Gauss when the face has no boundary loops, and
/// Gauss-Green boundary integration along the uv-projected loops otherwise.
fn offset_face_integral<F>(
    body: &Body,
    surface: &Surface,
    window: Option<(f64, f64, f64, f64)>,
    loops: &[ocad_topo::Loop],
    integrand: F,
) -> Result<f64, MeasureError>
where
    F: Fn(f64, f64) -> Result<f64, MeasureError>,
{
    let (u0, u1, v0, v1) = match window {
        Some((a, b, c, d)) if [a, b, c, d].iter().all(|value| value.is_finite()) => {
            (a.min(b), a.max(b), c.min(d), c.max(d))
        }
        _ => {
            let (a, b, c, d) = surface.uv_bounds();
            if [a, b, c, d].iter().all(|value| value.is_finite()) && b > a && d > c {
                (a, b, c, d)
            } else {
                let (pu, pv) = crate::projection::surface_periods(surface);
                let unwrap = |raw: f64, previous: Option<f64>, period: f64| -> f64 {
                    match previous {
                        Some(prev) if period > 0.0 => {
                            raw + ((prev - raw) / period).round() * period
                        }
                        _ => raw,
                    }
                };
                let mut lo_u = f64::INFINITY;
                let mut hi_u = f64::NEG_INFINITY;
                let mut lo_v = f64::INFINITY;
                let mut hi_v = f64::NEG_INFINITY;
                for loop_ in loops {
                    let mut prev_uv: Option<(f64, f64)> = None;
                    for use_ in &loop_.uses {
                        let edge = body.edge(use_.edge).map_err(|_| MeasureError::Missing)?;
                        if edge.degenerated {
                            continue;
                        }
                        let (t0, t1) = edge.range;
                        let (start, end) = if use_.sense.is_forward() {
                            (t0, t1)
                        } else {
                            (t1, t0)
                        };
                        for k in 0..=32 {
                            let t = start + (end - start) * k as f64 / 32.0;
                            let p = edge.curve.point(t).map_err(|_| MeasureError::Missing)?;
                            let (raw_u, raw_v) =
                                crate::domain::surface_to_uv(surface, p).map_err(domain_map)?;
                            let u = unwrap(raw_u, prev_uv.map(|q| q.0), pu);
                            let v = unwrap(raw_v, prev_uv.map(|q| q.1), pv);
                            prev_uv = Some((u, v));
                            lo_u = lo_u.min(u);
                            hi_u = hi_u.max(u);
                            lo_v = lo_v.min(v);
                            hi_v = hi_v.max(v);
                        }
                    }
                }
                if !(lo_u.is_finite() && lo_v.is_finite() && hi_u > lo_u && hi_v > lo_v) {
                    return Err(MeasureError::Unsupported);
                }
                (lo_u, hi_u, lo_v, hi_v)
            }
        }
    };
    if !(u1 > u0 && v1 > v0) {
        return Err(MeasureError::Unsupported);
    }
    let order = 24usize;
    let xs = ocad_math::gauss_points::gauss_points(order);
    let ws = ocad_math::gauss_points::gauss_weights(order);
    let full_domain = loops.is_empty() || cancelled_loops_ignoring_degenerate(body, loops)?;
    if full_domain {
        let half_u = 0.5 * (u1 - u0);
        let half_v = 0.5 * (v1 - v0);
        let mut total = 0.0;
        for (iu, &xu) in xs.iter().enumerate() {
            let u = u0 + half_u * (xu + 1.0);
            for (iv, &xv) in xs.iter().enumerate() {
                let v = v0 + half_v * (xv + 1.0);
                total += ws[iu] * ws[iv] * integrand(u, v)?;
            }
        }
        return Ok(total * half_u * half_v);
    }
    let potential = |u: f64, v: f64| -> Result<f64, MeasureError> {
        let span = u - u0;
        if span.abs() <= 1.0e-15 * (u1 - u0).max(1.0) {
            return Ok(0.0);
        }
        let half = 0.5 * span;
        let mid = u0 + half;
        let mut total = 0.0;
        for (&x, &w) in xs.iter().zip(ws.iter()) {
            total += w * integrand(mid + half * x, v)?;
        }
        Ok(half * total)
    };
    let (period_u, period_v) = crate::projection::surface_periods(surface);
    let unwrap_near = |raw: f64, prev: Option<f64>, period: f64| -> f64 {
        match prev {
            Some(value) if period > 0.0 => raw + ((value - raw) / period).round() * period,
            _ => raw,
        }
    };
    let mut integral = 0.0;
    for loop_ in loops {
        let mut prev: Option<(f64, f64)> = None;
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).map_err(|_| MeasureError::Missing)?;
            if edge.degenerated {
                continue;
            }
            let (t0, t1) = edge.range;
            let (start, end) = if use_.sense.is_forward() {
                (t0, t1)
            } else {
                (t1, t0)
            };
            if (end - start).abs() <= 1.0e-15 {
                continue;
            }
            let mut nodes = boundary_edge_quadrature(&edge.curve, start, end);
            if end >= start {
                nodes.sort_by(|a, b| a.0.total_cmp(&b.0));
            } else {
                nodes.sort_by(|a, b| b.0.total_cmp(&a.0));
            }
            for (t, weight) in nodes {
                let p = edge.curve.point(t).map_err(|_| MeasureError::Missing)?;
                let dp = edge
                    .curve
                    .derivative(t)
                    .map_err(|_| MeasureError::Missing)?;
                let (raw_u, raw_v) =
                    crate::domain::surface_to_uv_seeded(surface, p, prev).map_err(domain_map)?;
                let u = unwrap_near(raw_u, prev.map(|q| q.0), period_u);
                let v = unwrap_near(raw_v, prev.map(|q| q.1), period_v);
                prev = Some((u, v));
                let (_, su, sv) = offset_partials(surface, u, v)?;
                let (g00, g01, g11) = (su.dot(&su), su.dot(&sv), sv.dot(&sv));
                let det = g00 * g11 - g01 * g01;
                if !det.is_finite() || det <= 1.0e-30 {
                    // Singular boundary nodes carry no defined parameter rates.
                    continue;
                }
                let (a, b) = (su.dot(&dp), sv.dot(&dp));
                let dv_dt = (g00 * b - g01 * a) / det;
                integral += potential(u, v)? * dv_dt * weight;
            }
        }
    }
    Ok(integral)
}

/// Area of a face's natural bounds: the double integral of |Du x Dv| over
/// the surface's own domain, tensor-product gauss at the largest tabulated
/// order (the same maximum the reference's default caliber tops out at).
fn natural_area(surface: &Surface) -> Result<f64, MeasureError> {
    let revolution = match surface {
        Surface::Revolution(s) => s,
        _ => return Err(MeasureError::Unsupported),
    };
    let order = ocad_math::gauss_points::GAUSS_POINTS_MAX;
    let xs = ocad_math::gauss_points::gauss_points(order);
    let ws = ocad_math::gauss_points::gauss_weights(order);
    let (u0, u1) = (0.0, std::f64::consts::TAU);
    let (v0, v1) = revolution.v_domain();
    let half_u = (u1 - u0) / 2.0;
    let half_v = (v1 - v0) / 2.0;
    let mut total = 0.0;
    for (iu, &xu) in xs.iter().enumerate() {
        let u = u0 + half_u * (xu + 1.0);
        for (iv, &xv) in xs.iter().enumerate() {
            let v = v0 + half_v * (xv + 1.0);
            let du = revolution
                .u_derivative(u, v)
                .map_err(|_| MeasureError::Unsupported)?;
            let dv = revolution
                .v_derivative(u, v)
                .map_err(|_| MeasureError::Unsupported)?;
            total += ws[iu] * ws[iv] * du.cross(&dv).norm();
        }
    }
    Ok(total * half_u * half_v)
}

/// Whether every edge of these loops is traversed equally in both
/// directions (the untrimmed periodic seam ring of a whole torus face).
fn torus_loops_cancel(loops: &[ocad_topo::Loop]) -> bool {
    let mut balance: std::collections::BTreeMap<ocad_topo::EdgeId, i32> =
        std::collections::BTreeMap::new();
    let mut any = false;
    for loop_ in loops {
        for use_ in &loop_.uses {
            any = true;
            let entry = balance.entry(use_.edge).or_insert(0);
            *entry += if use_.sense.is_forward() { 1 } else { -1 };
        }
    }
    any && balance.values().all(|&v| v == 0)
}

/// Divergence volume of a cone face with general boundary loops: the
/// integrand `t v (A.rho(u) - t A.a)` has the v-antiderivative
/// `P(u,v) = t v^2/2 (A.rho(u) - t A.a)`. The boundary integral is
/// `-h * contour(P du) / 3`, where `h` is the frame handedness sign
/// `(x_dir x y_dir) . axis`, because `Du x Dv` reverses with the frame.
fn cone_loop_volume(
    body: &Body,
    face: ocad_topo::FaceId,
    cone: &ocad_geom::Cone,
) -> Result<f64, MeasureError> {
    let k = cone.semi_angle().tan();
    let apex = cone.apex().coords;
    let axis_anchor = apex.dot(&cone.axis());
    let handedness = cone.x_dir().cross(&cone.y_dir()).dot(&cone.axis()).signum();
    let potential =
        |rho: nalgebra::Vector3<f64>, v: f64| 0.5 * k * v * v * (apex.dot(&rho) - k * axis_anchor);
    Ok(-handedness * cone_loop_integral(body, face, cone, &potential)? / 3.0)
}

/// The contour integral of `potential du` round a cone face's loops, the
/// potential given the direction off the axis and the height from the apex.
/// It must vanish at the apex, where a loop may turn at will.
fn cone_loop_integral(
    body: &Body,
    face: ocad_topo::FaceId,
    cone: &ocad_geom::Cone,
    potential: &dyn Fn(nalgebra::Vector3<f64>, f64) -> f64,
) -> Result<f64, MeasureError> {
    let loops = body.topo().face_loops(face).ok_or(MeasureError::Missing)?;
    let k = cone.semi_angle().tan();
    let (axis, x, y) = (cone.axis(), cone.x_dir(), cone.y_dir());
    let mut total = 0.0;
    for use_ in loops.iter().flat_map(|loop_| &loop_.uses) {
        let edge = body.edge(use_.edge).map_err(|_| MeasureError::Missing)?;
        if edge.degenerated {
            continue;
        }
        let (start, end) = if use_.sense.is_forward() {
            edge.range
        } else {
            (edge.range.1, edge.range.0)
        };
        for (t, weight) in boundary_edge_quadrature(&edge.curve, start, end) {
            let arm = edge.curve.point(t).map_err(|_| MeasureError::Missing)? - cone.apex();
            let way = edge
                .curve
                .derivative(t)
                .map_err(|_| MeasureError::Missing)?;
            let v = arm.dot(&axis);
            // Negative on the nappe behind the apex, as the frame has it.
            let radius = k * v;
            if radius.abs() <= APEX_V * (1.0 + cone.apex().coords.norm()) {
                continue;
            }
            let (cos, sin) = (arm.dot(&x) / radius, arm.dot(&y) / radius);
            let du = (way.dot(&y) * cos - way.dot(&x) * sin) / radius;
            total += weight * du * potential(x * cos + y * sin, v);
        }
    }
    Ok(total)
}

/// Nodes and weights of the four-point Gauss rule on `[0, 1]`.
const GAUSS_4: [(f64, f64); 4] = [
    (0.069_431_844_202_973_71, 0.173_927_422_568_726_93),
    (0.330_009_478_207_571_9, 0.326_072_577_431_273_1),
    (0.669_990_521_792_428_1, 0.326_072_577_431_273_1),
    (0.930_568_155_797_026_3, 0.173_927_422_568_726_93),
];

/// Green boundary integral of a torus carrier's density antiderivative
/// along all face loops, in traversal order; the loop closure is included
/// with the nearest whole-period branch.
fn torus_loop_integral(
    body: &Body,
    surface: &Surface,
    loops: &[ocad_topo::Loop],
    pot: &dyn Fn(f64) -> f64,
) -> Result<f64, MeasureError> {
    let tau = std::f64::consts::TAU;
    // A point on the torus's own axis (the apex of a spindle or horn
    // torus) has no `u` of its own: a step into or out of it runs along a
    // meridian at constant `u`, so it keeps the `u` it came in with, and
    // the turn about the apex is the pole edge's (the reading of `u` at
    // the apex is rounding noise and may land half a turn either way).
    let on_axis = |p: nalgebra::Point3<f64>| match surface {
        Surface::Torus(s) => {
            let rel = p - s.center();
            let radial = rel - s.z_dir() * rel.dot(&s.z_dir());
            radial.norm() <= 1.0e-12 * (s.major_radius() + s.minor_radius())
        }
        _ => false,
    };
    // The Gauss sum over a stretch of an edge off the axis, whose `v` is
    // read on the branch nearest `near`.
    let gauss = |curve: &Curve3, from: f64, to: f64, near: f64| -> Result<f64, MeasureError> {
        let Surface::Torus(s) = surface else {
            return Err(MeasureError::Unsupported);
        };
        let mut sum = 0.0;
        for (at, weight) in GAUSS_4 {
            let t = from + (to - from) * at;
            let p = curve.point(t).map_err(|_| MeasureError::Missing)?;
            let way = curve.derivative(t).map_err(|_| MeasureError::Missing)?;
            let rel = p - s.center();
            let (x, y) = (rel.dot(&s.x_dir()), rel.dot(&s.y_dir()));
            let du = (x * way.dot(&s.y_dir()) - y * way.dot(&s.x_dir())) / (x * x + y * y);
            let v = surface_to_uv(surface, p).map_err(domain_map)?.1;
            sum += weight * (to - from) * du * pot(v + ((near - v) / tau).round() * tau);
        }
        Ok(sum)
    };
    // The same integral, halved where the halves disagree with the whole: a
    // section turns sharply where its cutter all but touches the tube.
    // Beside the axis `u` turns fast, and its rate is known to fewer digits.
    let sizes = (0..8).map(|k| pot(f64::from(k) * tau / 8.0).abs());
    let least = 1.0e-12 * tau * sizes.fold(0.0, f64::max);
    let stretch = |curve: &Curve3, from: f64, to: f64, near: f64| -> Result<f64, MeasureError> {
        const DEEPEST: usize = HALVINGS;
        let mut sum = 0.0;
        let mut open = vec![(from, to, gauss(curve, from, to, near)?, 0)];
        while let Some((from, to, whole, depth)) = open.pop() {
            let mid = 0.5 * (from + to);
            let halves = (gauss(curve, from, mid, near)?, gauss(curve, mid, to, near)?);
            let both = halves.0 + halves.1;
            if depth == DEEPEST || (both - whole).abs() <= least.max(1.0e-9 * both.abs()) {
                sum += both;
            } else {
                open.push((mid, to, halves.1, depth + 1));
                open.push((from, mid, halves.0, depth + 1));
            }
        }
        Ok(sum)
    };
    let pole_v = |edge: &ocad_brep::EdgeGeometry| -> Result<f64, MeasureError> {
        let p = edge
            .curve
            .point(edge.range.0)
            .map_err(|_| MeasureError::Missing)?;
        Ok(surface_to_uv(surface, p).map_err(domain_map)?.1)
    };
    // The `u` at which the edge after use `k` sets out from the pole.
    let leaving_u = |uses: &[(&ocad_topo::EdgeUse, &ocad_brep::EdgeGeometry)],
                     k: usize|
     -> Result<Option<f64>, MeasureError> {
        let next = (1..uses.len())
            .map(|step| uses[(k + step) % uses.len()])
            .find(|(_, edge)| !edge.degenerated);
        let Some((use_, edge)) = next else {
            return Ok(None);
        };
        let (t0, t1) = edge.range;
        let part = if use_.sense.is_forward() {
            1.0 / 64.0
        } else {
            63.0 / 64.0
        };
        let p = edge
            .curve
            .point(t0 + (t1 - t0) * part)
            .map_err(|_| MeasureError::Missing)?;
        Ok(Some(surface_to_uv(surface, p).map_err(domain_map)?.0))
    };
    let mut total = 0.0;
    // The turn in u each loop makes, and the poles bounding the face alone
    // (a file's vertex loops), which carry no direction of their own.
    let mut turns = 0.0;
    let mut lone_poles = Vec::new();
    for loop_ in loops {
        let mut uses = Vec::with_capacity(loop_.uses.len());
        for use_ in &loop_.uses {
            uses.push((
                use_,
                body.edge(use_.edge).map_err(|_| MeasureError::Missing)?,
            ));
        }
        if !uses.is_empty() && uses.iter().all(|(_, edge)| edge.degenerated) {
            for (use_, edge) in &uses {
                lone_poles.push((pole_v(edge)?, use_.sense.is_forward()));
            }
            continue;
        }
        // Start off the poles, so each is come to with a known `u`.
        let first = uses.iter().position(|(_, edge)| !edge.degenerated);
        uses.rotate_left(first.unwrap_or(0));
        let mut prev: Option<(f64, f64)> = None;
        let mut start: Option<(f64, f64)> = None;
        let mut left = (0.0, false);
        for (k, &(use_, edge_geometry)) in uses.iter().enumerate() {
            if edge_geometry.degenerated {
                let v = pole_v(edge_geometry)?;
                let (pu, pv) = prev.unwrap_or((0.0, v));
                // A pole edge turns to where the loop leaves the pole, a whole
                // turn where it leaves the way it came.
                let direction = if use_.sense.is_forward() { 1.0 } else { -1.0 };
                let turn =
                    leaving_u(&uses, k)?.map_or(0.0, |u| (direction * (u - pu)).rem_euclid(tau));
                let whole = !(1.0e-6..=tau - 1.0e-6).contains(&turn);
                let delta = direction * if whole { tau } else { turn };
                // The antiderivative grows by the turn: the pole is read on
                // the branch the loop came in on.
                let v = v + ((pv - v) / tau).round() * tau;
                total += 0.5 * (pot(pv) + pot(v)) * delta;
                prev = Some((pu + delta, v));
                continue;
            }
            let (t0, t1) = edge_geometry.range;
            let (start_p, end_p) = if use_.sense.is_forward() {
                (t0, t1)
            } else {
                (t1, t0)
            };
            const STEPS: usize = 64;
            for step in 0..=STEPS {
                let param = if step == STEPS {
                    end_p
                } else {
                    start_p + (end_p - start_p) * step as f64 / STEPS as f64
                };
                let p = edge_geometry
                    .curve
                    .point(param)
                    .map_err(|_| MeasureError::Missing)?;
                let (raw_u, raw_v) = surface_to_uv(surface, p).map_err(domain_map)?;
                let apex = on_axis(p);
                match prev {
                    // A loop starting at the apex starts at its first
                    // point off it: the steps between run at constant u.
                    None if apex => {}
                    None => {
                        prev = Some((raw_u, raw_v));
                        start = Some((raw_u, raw_v));
                    }
                    Some((pu, pv)) => {
                        let u = if apex {
                            pu
                        } else {
                            raw_u + ((pu - raw_u) / tau).round() * tau
                        };
                        let v = raw_v + ((pv - raw_v) / tau).round() * tau;
                        total += if step == 0 || apex || left.1 {
                            0.5 * (pot(pv) + pot(v)) * (u - pu)
                        } else {
                            stretch(&edge_geometry.curve, left.0, param, pv)?
                        };
                        prev = Some((u, v));
                    }
                }
                left = (param, apex);
            }
        }
        if let (Some((pu, pv)), Some((su, sv))) = (prev, start) {
            let u = su + ((pu - su) / tau).round() * tau;
            let v = sv + ((pv - sv) / tau).round() * tau;
            total += 0.5 * (pot(pv) + pot(v)) * (u - pu);
            turns += u - su;
        }
    }
    // A lone pole closes the turn the other loops leave: the boundary of a
    // face on the torus turns no net amount in u. Where that leaves no
    // single answer, the pole's own direction is taken.
    let unturned = lone_poles.len() == 1 && (turns.abs() - tau).abs() <= 1.0e-6;
    for (v, forward) in lone_poles {
        let delta = if unturned {
            -turns
        } else if forward {
            tau
        } else {
            -tau
        };
        total += pot(v) * delta;
    }
    Ok(total)
}

/// The oriented vector area of the surface bounded by `loops`:
/// `(1/2) * integral(p x dp)` over every loop in traversal order.
fn loops_vector_area(
    body: &Body,
    loops: &[ocad_topo::Loop],
) -> Result<nalgebra::Vector3<f64>, MeasureError> {
    let mut integral = nalgebra::Vector3::zeros();
    for loop_ in loops {
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).map_err(|_| MeasureError::Missing)?;
            if edge.degenerated {
                continue;
            }
            let (t0, t1) = edge.range;
            let (start, end) = if use_.sense.is_forward() {
                (t0, t1)
            } else {
                (t1, t0)
            };
            for (t, weight) in edge_quadrature(&edge.curve, start, end) {
                let p = edge.curve.point(t).map_err(|_| MeasureError::Missing)?;
                let dp = edge
                    .curve
                    .derivative(t)
                    .map_err(|_| MeasureError::Missing)?;
                integral += p.coords.cross(&dp) * weight;
            }
        }
    }
    Ok(integral * 0.5)
}

/// Exact boundary area of one solid (the `sprops` mass).
pub fn solid_area(body: &Body, solid: SolidId, t: &Tolerances) -> Result<f64, MeasureError> {
    let faces = body
        .solid_all_faces(solid)
        .map_err(|_| MeasureError::Missing)?;
    faces.iter().map(|use_| face_area(body, use_, t)).sum()
}

/// Exact total length of the solid's edge occurrences (the `lprops` mass):
/// every loop use counts its edge's parametrized traversal, so an edge
/// shared by two faces counts twice, matching the reference's occurrence
/// caliber. The `skip_shared` caliber (each edge once) is
/// [`solid_length_shared`].
pub fn solid_length(body: &Body, solid: SolidId, t: &Tolerances) -> Result<f64, MeasureError> {
    let faces = body
        .solid_all_faces(solid)
        .map_err(|_| MeasureError::Missing)?;
    let mut total = 0.0;
    for use_ in faces {
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(MeasureError::Missing)?;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                total += edge_traversal_length(body, edge_use)?;
            }
        }
    }
    let _ = t;
    Ok(total)
}

/// [`solid_length`] with each distinct edge counted once (`lprops -skip`).
pub fn solid_length_shared(
    body: &Body,
    solid: SolidId,
    _t: &Tolerances,
) -> Result<f64, MeasureError> {
    let faces = body
        .solid_all_faces(solid)
        .map_err(|_| MeasureError::Missing)?;
    let mut seen = std::collections::BTreeSet::new();
    let mut total = 0.0;
    for use_ in faces {
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(MeasureError::Missing)?;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                if seen.insert(edge_use.edge) {
                    total += edge_traversal_length(body, edge_use)?;
                }
            }
        }
    }
    Ok(total)
}

/// Parametrized traversal length of one edge use: the range span for
/// lines (arc-length parameters), `R * |sweep|` for circles (angle
/// parameters).
fn edge_traversal_length(body: &Body, use_: &EdgeUse) -> Result<f64, MeasureError> {
    let geometry = body.edge(use_.edge).map_err(|_| MeasureError::Missing)?;
    let (t0, t1) = geometry.range;
    match &geometry.curve {
        Curve3::Line(_) => Ok((t1 - t0).abs()),
        Curve3::Circle(c) => Ok(c.radius() * (t1 - t0).abs()),
        // Conic arc lengths are non-algebraic; the edge-level exact caliber
        // does not host them (the DRAW carrier slice integrates numerically).
        Curve3::Ellipse(_) | Curve3::Parabola(_) | Curve3::Hyperbola(_) => {
            Err(MeasureError::Unsupported)
        }
        Curve3::Trimmed(_) | Curve3::Offset(_) => Err(MeasureError::Unsupported),
        Curve3::Spline(_) => Err(MeasureError::Unsupported),
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Vector3, point, vector};
    use ocad_brep::{Curve3, EdgeGeometry};
    use ocad_build::BodyBuilder;
    use ocad_geom::{Circle3, Cylinder, Line3, Plane, Sphere};
    use ocad_topo::Sense;
    use ocad_topo::{EdgeUse, FaceId, FaceUse, Loop, VertexId};

    const X: Vector3<f64> = vector![1.0, 0.0, 0.0];
    const Y: Vector3<f64> = vector![0.0, 1.0, 0.0];
    const Z: Vector3<f64> = vector![0.0, 0.0, 1.0];
    fn tols() -> Tolerances {
        Tolerances::spike()
    }

    #[test]
    fn box_volume_is_exact() {
        // Box 2 x 3 x 4 = 24. Every face is built independently with its
        // own four vertices, a frame (u, v) whose cross product is the
        // outward normal, sense=true, and a counter-clockwise loop in
        // (u, v). Volume must come out exact to the last ulp range.
        let (sx, sy, sz) = (2.0f64, 3.0, 4.0);
        let mut b = BodyBuilder::new();
        let quad_face = |b: &mut BodyBuilder,
                         origin: nalgebra::Point3<f64>,
                         u: Vector3<f64>,
                         v: Vector3<f64>,
                         du: f64,
                         dv: f64|
         -> FaceId {
            let p = |a: f64, c: f64| origin + a * u + c * v;
            let corners = [p(0.0, 0.0), p(du, 0.0), p(du, dv), p(0.0, dv)];
            let vs: Vec<VertexId> = corners.iter().map(|c| b.add_vertex(*c)).collect();
            let mut uses = Vec::new();
            for w in corners.windows(2) {
                let dir = (w[1] - w[0]).normalize();
                let e = b
                    .add_edge(
                        Curve3::Line(Line3::try_new(w[0], dir).unwrap()),
                        (0.0, (w[1] - w[0]).norm()),
                        vs[uses.len()],
                        vs[uses.len() + 1],
                        &tols(),
                    )
                    .unwrap();
                uses.push(EdgeUse {
                    edge: e,
                    sense: Sense::Forward,
                });
            }
            let last = (corners[3], corners[0]);
            let dir = (last.1 - last.0).normalize();
            let e = b
                .add_edge(
                    Curve3::Line(Line3::try_new(last.0, dir).unwrap()),
                    (0.0, (last.1 - last.0).norm()),
                    vs[3],
                    vs[0],
                    &tols(),
                )
                .unwrap();
            uses.push(EdgeUse {
                edge: e,
                sense: Sense::Forward,
            });
            b.add_face(
                Surface::Plane(Plane::try_new(origin, u, v).unwrap()),
                true,
                vec![Loop { uses }],
                &tols(),
            )
            .unwrap()
        };
        // z = 0 (outward -z): frame (y, x).
        #[allow(clippy::unwrap_used)]
        let faces = [
            // z = 0 (outward -z): frame (y, x).
            quad_face(&mut b, point![0.0, 0.0, 0.0], Y, X, sy, sx),
            // z = sz (+z): frame (x, y).
            quad_face(&mut b, point![0.0, 0.0, sz], X, Y, sx, sy),
            // y = 0 (-y): frame (x, z).
            quad_face(&mut b, point![0.0, 0.0, 0.0], X, Z, sx, sz),
            // y = sy (+y): frame (z, x).
            quad_face(&mut b, point![0.0, sy, 0.0], Z, X, sz, sx),
            // x = sx (+x): frame (y, z).
            quad_face(&mut b, point![sx, 0.0, 0.0], Y, Z, sy, sz),
            // x = 0 (-x): frame (z, y).
            quad_face(&mut b, point![0.0, 0.0, 0.0], Z, Y, sz, sy),
        ];
        let shell = b
            .add_shell(
                faces
                    .iter()
                    .map(|f| FaceUse {
                        face: *f,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &tols(),
            )
            .unwrap();
        let solid = b.add_solid(shell).unwrap();
        let body = b.build();
        let volume = solid_volume(&body, solid, &tols()).unwrap();
        assert!((volume - 24.0).abs() < 1e-9, "volume {volume}");
    }

    #[test]
    fn cylinder_with_caps_is_exact() {
        // Cylinder r=2, height 5 along z, capped by two planes: volume
        // pi * 4 * 5. The lateral wall is one loop around the seam.
        let (r, h) = (2.0f64, 5.0);
        let mut b = BodyBuilder::new();
        let v_seam0 = b.add_vertex(point![r, 0.0, 0.0]);
        let v_seam1 = b.add_vertex(point![r, 0.0, h]);
        let seam = b
            .add_edge(
                Curve3::Line(Line3::try_new(point![r, 0.0, 0.0], Z).unwrap()),
                (0.0, h),
                v_seam0,
                v_seam1,
                &tols(),
            )
            .unwrap();
        // Full circles are closed edges (same vertex at both ends).
        let circle_bot = Circle3::try_new(point![0.0, 0.0, 0.0], X, Y, r).unwrap();
        let circle_top = Circle3::try_new(point![0.0, 0.0, h], X, Y, r).unwrap();
        let e_bot = b
            .add_edge(
                Curve3::Circle(circle_bot),
                (0.0, std::f64::consts::TAU),
                v_seam0,
                v_seam0,
                &tols(),
            )
            .unwrap();
        let e_top = b
            .add_edge(
                Curve3::Circle(circle_top),
                (0.0, std::f64::consts::TAU),
                v_seam1,
                v_seam1,
                &tols(),
            )
            .unwrap();
        // Wall: CCW in unwrapped uv = bottom circle forward (u: 0 -> tau),
        // seam up at u = tau, top circle backward (u: tau -> 0), seam down.
        let wall = b
            .add_face(
                Surface::Cylinder(
                    ocad_geom::Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, r).unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_bot,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: seam,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_top,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: seam,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        // Caps: plane frame (X, Y) with parametrization normal +z; the
        // bottom cap faces -z so sense=false, the top faces +z with
        // sense=true.
        let cap_bot = b
            .add_face(
                Surface::Plane(Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap()),
                false,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge: e_bot,
                        sense: Sense::Forward,
                    }],
                }],
                &tols(),
            )
            .unwrap();
        let cap_top = b
            .add_face(
                Surface::Plane(Plane::try_new(point![0.0, 0.0, h], X, Y).unwrap()),
                true,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge: e_top,
                        sense: Sense::Forward,
                    }],
                }],
                &tols(),
            )
            .unwrap();
        let shell = b
            .add_shell(
                vec![
                    FaceUse {
                        face: wall,
                        sense: Sense::Forward,
                    },
                    FaceUse {
                        face: cap_bot,
                        sense: Sense::Forward,
                    },
                    FaceUse {
                        face: cap_top,
                        sense: Sense::Forward,
                    },
                ],
                &tols(),
            )
            .unwrap();
        let solid = b.add_solid(shell).unwrap();
        let body = b.build();
        let volume = solid_volume(&body, solid, &tols()).unwrap();
        let expected = std::f64::consts::PI * r * r * h;
        assert!(
            (volume - expected).abs() < 1e-9,
            "volume {volume} vs {expected}"
        );
        // Face-geometry sanity for the helpers above.
        let edge: &EdgeGeometry = body.edge(seam).unwrap();
        assert_eq!(edge.range, (0.0, h));

        // Area and length identities on the same body: lateral wall
        // 2*pi*r*h plus TWO caps of pi*r^2 each; the two latitude circles
        // plus the seam ruling, occurrence-counted (the seam is used
        // twice: up and down the wall loop).
        let area = solid_area(&body, solid, &tols()).unwrap();
        let expected_area = std::f64::consts::TAU * r * h + 2.0 * std::f64::consts::PI * r * r;
        assert!(
            (area - expected_area).abs() < 1e-9,
            "area {area} vs {expected_area}"
        );
        let length = solid_length(&body, solid, &tols()).unwrap();
        // Occurrence caliber: each latitude circle serves its wall loop AND
        // its cap loop (2 uses x TAU*r per circle), the seam ruling runs up
        // and down the wall loop (2 uses x h).
        let expected_length = 2.0 * 2.0 * (std::f64::consts::TAU * r) + 2.0 * h;
        assert!(
            (length - expected_length).abs() < 1e-9,
            "length {length} vs {expected_length}"
        );
        let shared = solid_length_shared(&body, solid, &tols()).unwrap();
        let expected_shared = 2.0 * (std::f64::consts::TAU * r) + h;
        assert!(
            (shared - expected_shared).abs() < 1e-9,
            "shared length {shared} vs {expected_shared}"
        );
    }

    #[test]
    fn spherical_patch_volume_and_area_follow_the_boundary() {
        let t = tols();
        let r = 2.0f64;
        let center = point![3.0, -1.0, 2.0];
        let sphere = Sphere::try_new(center, X, Y, Z, r).unwrap();

        let mut b = BodyBuilder::new();
        let face = b
            .add_face(Surface::Sphere(sphere.clone()), true, vec![], &t)
            .unwrap();
        let shell = b
            .add_shell(
                vec![FaceUse {
                    face,
                    sense: Sense::Forward,
                }],
                &t,
            )
            .unwrap();
        let solid = b.add_solid(shell).unwrap();
        let body = b.build();
        let volume = solid_volume(&body, solid, &t).unwrap();
        let expected = 4.0 * std::f64::consts::PI * r * r * r / 3.0;
        assert!((volume - expected).abs() < 1e-9, "volume {volume}");

        // Upper hemisphere: the equator loop's vector integral contributes
        // pi r^2 along the pole, so an off-origin center shows up in the
        // divergence term.
        let mut b = BodyBuilder::new();
        let vertex = b.add_vertex(point![center.x + r, center.y, center.z]);
        let circle = Circle3::try_new(center, X, Y, r).unwrap();
        let edge = b
            .add_edge(
                Curve3::Circle(circle),
                (0.0, std::f64::consts::TAU),
                vertex,
                vertex,
                &t,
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
                &t,
            )
            .unwrap();
        let body = b.build();
        let area = face_area(
            &body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &t,
        )
        .unwrap();
        let expected_area = 2.0 * std::f64::consts::PI * r * r;
        assert!((area - expected_area).abs() < 1e-9, "area {area}");
        let got = face_volume(
            &body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &t,
        )
        .unwrap();
        let boundary = std::f64::consts::PI * r * r * center.z;
        let expected = (boundary + r * expected_area) / 3.0;
        assert!((got - expected).abs() < 1e-9, "volume {got} vs {expected}");
    }

    #[test]
    fn cylinder_band_with_disjoint_latitude_loops_measures_exact() {
        let t = tols();
        let (r, h) = (2.0f64, 3.0);
        let mut b = BodyBuilder::new();
        let bottom = b.add_vertex(point![r, 0.0, 0.0]);
        let top = b.add_vertex(point![r, 0.0, h]);
        let bottom_circle = Circle3::try_new(point![0.0, 0.0, 0.0], X, Y, r).unwrap();
        let top_circle = Circle3::try_new(point![0.0, 0.0, h], X, Y, r).unwrap();
        let bottom_edge = b
            .add_edge(
                Curve3::Circle(bottom_circle),
                (0.0, std::f64::consts::TAU),
                bottom,
                bottom,
                &t,
            )
            .unwrap();
        let top_edge = b
            .add_edge(
                Curve3::Circle(top_circle),
                (0.0, std::f64::consts::TAU),
                top,
                top,
                &t,
            )
            .unwrap();
        let face = b
            .add_face(
                Surface::Cylinder(Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, r).unwrap()),
                true,
                vec![
                    Loop {
                        uses: vec![EdgeUse {
                            edge: bottom_edge,
                            sense: Sense::Forward,
                        }],
                    },
                    Loop {
                        uses: vec![EdgeUse {
                            edge: top_edge,
                            sense: Sense::Reversed,
                        }],
                    },
                ],
                &t,
            )
            .unwrap();
        let body = b.build();
        let area = face_area(
            &body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &t,
        )
        .unwrap();
        let expected_area = std::f64::consts::TAU * r * h;
        assert!((area - expected_area).abs() < 1e-9, "area {area}");
        let got = face_volume(
            &body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &t,
        )
        .unwrap();
        let expected = r * expected_area / 3.0;
        assert!((got - expected).abs() < 1e-9, "volume {got} vs {expected}");
    }

    #[test]
    fn cylinder_arc_area_uses_the_parametric_frame_orientation() {
        let t = tols();
        let (r, h) = (2.0f64, 3.0);
        let mut b = BodyBuilder::new();
        let a_pt = point![r, 0.0, h];
        let theta = std::f64::consts::FRAC_PI_2;
        let b_pt = point![r * theta.cos(), r * theta.sin(), h];
        let va = b.add_vertex(a_pt);
        let vb = b.add_vertex(b_pt);
        let arc = Circle3::try_new(point![0.0, 0.0, h], X, Y, r).unwrap();
        let arc_edge = b
            .add_edge(Curve3::Circle(arc), (0.0, theta), va, vb, &t)
            .unwrap();
        let chord = Curve3::Spline(
            ocad_geom::BSplineCurve::try_new(
                1,
                vec![0.0, 0.0, 1.0, 1.0],
                vec![
                    nalgebra::Vector4::new(b_pt.x, b_pt.y, b_pt.z, 1.0),
                    nalgebra::Vector4::new(a_pt.x, a_pt.y, a_pt.z, 1.0),
                ],
            )
            .unwrap(),
        );
        let chord_edge = b.add_edge(chord, (0.0, 1.0), vb, va, &t).unwrap();
        // A left-handed surface frame: x cross y opposes the axis, so the
        // standard circle's parameter winds backwards in the cylinder's u.
        let cylinder = Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, -Y, r).unwrap();
        let face = b
            .add_face(
                Surface::Cylinder(cylinder),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: arc_edge,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: chord_edge,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &t,
            )
            .unwrap();
        let body = b.build();
        let area = face_area(
            &body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &t,
        )
        .unwrap();
        assert!(area < 1.0e-8, "closed zero-width loop area {area}");
    }

    /// The geometry corpus `revsurf/A1` surface: the degree-5 basis curve
    /// (6 poles, Bezier on [-1, 1], XZ plane) revolved around the axis
    /// through (1, 0, 0) along z. The curve's far end touches the axis, so
    /// the integrand's radial factor vanishes there; the gauss natural
    /// area must still land on the reference harness's `sprops` mass
    /// 13.8136 (Pappus cross-check: int 2 pi r |T| dv, computed to 1e-4).
    #[test]
    fn analytic_offset_surfaces_measure_as_their_bases() {
        use ocad_brep::OffsetSurface;
        let wrap = |mut body: Body| -> Body {
            for index in 0..body.topo().len_faces() {
                let face = FaceId(index as u32);
                let surface = body.face(face).unwrap().surface.clone();
                let wrapped = match surface {
                    Surface::Plane(plane) => {
                        let normal = plane.normal();
                        let base = Plane::try_new(
                            plane.origin() - normal * 1.5,
                            plane.u_dir(),
                            plane.v_dir(),
                        )
                        .unwrap();
                        Surface::Offset(Box::new(OffsetSurface {
                            basis: Surface::Offset(Box::new(OffsetSurface {
                                basis: Surface::Plane(base),
                                distance: 0.5,
                            })),
                            distance: 1.0,
                        }))
                    }
                    Surface::Cylinder(cylinder) => {
                        let base = Cylinder::try_new(
                            cylinder.origin(),
                            cylinder.axis(),
                            cylinder.x_dir(),
                            cylinder.y_dir(),
                            cylinder.radius() - 0.25,
                        )
                        .unwrap();
                        Surface::Offset(Box::new(OffsetSurface {
                            basis: Surface::Cylinder(base),
                            distance: 0.25,
                        }))
                    }
                    Surface::Sphere(sphere) => {
                        let base = Sphere::try_new(
                            sphere.center(),
                            sphere.x_dir(),
                            sphere.y_dir(),
                            sphere.z_dir(),
                            sphere.radius() - 0.25,
                        )
                        .unwrap();
                        Surface::Offset(Box::new(OffsetSurface {
                            basis: Surface::Sphere(base),
                            distance: 0.25,
                        }))
                    }
                    Surface::Torus(torus) => {
                        let base = ocad_geom::Torus::try_new(
                            torus.center(),
                            torus.x_dir(),
                            torus.y_dir(),
                            torus.z_dir(),
                            torus.major_radius(),
                            torus.minor_radius() - 0.25,
                        )
                        .unwrap();
                        Surface::Offset(Box::new(OffsetSurface {
                            basis: Surface::Torus(base),
                            distance: 0.25,
                        }))
                    }
                    Surface::Cone(cone) => {
                        let distance = 0.5;
                        let base = match ocad_geom::offset_analytic(
                            &ocad_geom::AnalyticSurface::Cone(cone),
                            -distance,
                        )
                        .unwrap()
                        .into_surface()
                        .unwrap()
                        {
                            ocad_geom::AnalyticSurface::Cone(base) => base,
                            _ => unreachable!(),
                        };
                        Surface::Offset(Box::new(OffsetSurface {
                            basis: Surface::Cone(base),
                            distance,
                        }))
                    }
                    _ => continue,
                };
                body.set_face_surface(face, wrapped).unwrap();
            }
            body
        };
        let pi = std::f64::consts::PI;

        let cylinder = wrap(ocad_build::prim::cylinder_solid(2.0, 5.0).unwrap());
        let volume = solid_volume(&cylinder, SolidId(0), &tols()).unwrap();
        let area = solid_area(&cylinder, SolidId(0), &tols()).unwrap();
        assert!(
            (volume - 20.0 * pi).abs() < 1e-9,
            "cylinder volume {volume}"
        );
        assert!((area - 28.0 * pi).abs() < 1e-9, "cylinder area {area}");

        let sphere = wrap(ocad_build::prim::sphere_solid(3.0).unwrap());
        let volume = solid_volume(&sphere, SolidId(0), &tols()).unwrap();
        let area = solid_area(&sphere, SolidId(0), &tols()).unwrap();
        assert!((volume - 36.0 * pi).abs() < 1e-8, "sphere volume {volume}");
        assert!((area - 36.0 * pi).abs() < 1e-8, "sphere area {area}");

        let torus = wrap(ocad_build::prim::torus_solid(4.0, 1.0).unwrap());
        let volume = solid_volume(&torus, SolidId(0), &tols()).unwrap();
        let area = solid_area(&torus, SolidId(0), &tols()).unwrap();
        let expected_volume = 8.0 * pi * pi;
        let expected_area = 16.0 * pi * pi;
        assert!(
            (volume - expected_volume).abs() < 1e-8,
            "torus volume {volume}"
        );
        assert!((area - expected_area).abs() < 1e-8, "torus area {area}");

        let cone = wrap(ocad_build::prim::cone_solid(2.0, 1.0, 3.0).unwrap());
        let volume = solid_volume(&cone, SolidId(0), &tols()).unwrap();
        assert!((volume - 7.0 * pi).abs() < 1e-8, "cone volume {volume}");
    }

    #[test]
    fn trimmed_spline_face_volume_matches_exact_integral() {
        use nalgebra::Vector4;
        use ocad_geom::BSplineSurface;
        let mut controls = Vec::new();
        for j in 0..3 {
            for i in 0..3 {
                let x = [0.0, 0.5, 1.0][i];
                let y = [0.0, 0.5, 1.0][j];
                let z = if i == 1 && j == 1 { 9.0 } else { 0.0 };
                controls.push(Vector4::new(x, y, z, 1.0));
            }
        }
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let spline = BSplineSurface::try_new(2, 2, knots.clone(), knots, controls).unwrap();
        let mut b = BodyBuilder::new();
        let corners = [
            point![0.0, 0.0, 0.0],
            point![1.0, 0.0, 0.0],
            point![1.0, 1.0, 0.0],
            point![0.0, 1.0, 0.0],
        ];
        let verts: Vec<VertexId> = corners.iter().map(|&p| b.add_vertex(p)).collect();
        let dirs = [X, Y, -X, -Y];
        let mut edges = Vec::new();
        for k in 0..4 {
            let start = corners[k];
            let end = corners[(k + 1) % 4];
            let edge = b
                .add_edge(
                    Curve3::Line(Line3::try_new(start, dirs[k]).unwrap()),
                    (0.0, (end - start).norm()),
                    verts[k],
                    verts[(k + 1) % 4],
                    &tols(),
                )
                .unwrap();
            edges.push(edge);
        }
        let top = b
            .add_face(
                Surface::Spline(spline),
                true,
                vec![Loop {
                    uses: (0..4)
                        .map(|k| EdgeUse {
                            edge: edges[k],
                            sense: Sense::Forward,
                        })
                        .collect(),
                }],
                &tols(),
            )
            .unwrap();
        let bottom = b
            .add_face(
                Surface::Plane(Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap()),
                false,
                vec![Loop {
                    uses: (0..4)
                        .rev()
                        .map(|k| EdgeUse {
                            edge: edges[k],
                            sense: Sense::Reversed,
                        })
                        .collect(),
                }],
                &tols(),
            )
            .unwrap();
        let shell = b
            .add_shell(
                vec![
                    FaceUse {
                        face: top,
                        sense: Sense::Forward,
                    },
                    FaceUse {
                        face: bottom,
                        sense: Sense::Forward,
                    },
                ],
                &tols(),
            )
            .unwrap();
        let solid = b.add_solid(shell).unwrap();
        let body = b.build();
        let volume = solid_volume(&body, solid, &tols()).unwrap();
        assert!((volume - 1.0).abs() < 1e-8, "dome volume {volume}");
        let area = solid_area(&body, solid, &tols()).unwrap();
        assert!(area > 2.0, "dome area {area}");
    }

    #[test]
    fn reversed_spline_face_volume_matches_its_plane_carrier() {
        use nalgebra::Vector4;
        use ocad_geom::BSplineSurface;
        let t = tols();
        let square_face = |surface: Surface, sense: bool| -> Body {
            let mut b = BodyBuilder::new();
            let corners = [
                point![0.0, 0.0, 1.0],
                point![1.0, 0.0, 1.0],
                point![1.0, 1.0, 1.0],
                point![0.0, 1.0, 1.0],
            ];
            let verts: Vec<VertexId> = corners.iter().map(|&p| b.add_vertex(p)).collect();
            let dirs = [X, Y, -X, -Y];
            let mut edges = Vec::new();
            for k in 0..4 {
                let start = corners[k];
                let end = corners[(k + 1) % 4];
                edges.push(
                    b.add_edge(
                        Curve3::Line(Line3::try_new(start, dirs[k]).unwrap()),
                        (0.0, (end - start).norm()),
                        verts[k],
                        verts[(k + 1) % 4],
                        &t,
                    )
                    .unwrap(),
                );
            }
            b.add_face(
                surface,
                sense,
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
            b.build()
        };
        let plane = Surface::Plane(Plane::try_new(point![0.0, 0.0, 1.0], X, Y).unwrap());
        let plane_body = square_face(plane, false);
        let expected = face_volume(
            &plane_body,
            &FaceUse {
                face: FaceId(0),
                sense: Sense::Forward,
            },
            &t,
        )
        .unwrap();
        assert!((expected - 1.0 / 3.0).abs() < 1e-9, "plane {expected}");
        let bilinear = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            vec![
                Vector4::new(0.0, 0.0, 1.0, 1.0),
                Vector4::new(1.0, 0.0, 1.0, 1.0),
                Vector4::new(0.0, 1.0, 1.0, 1.0),
                Vector4::new(1.0, 1.0, 1.0, 1.0),
            ],
        )
        .unwrap();
        let bilinear_body = square_face(Surface::Spline(bilinear), false);
        let bilinear_volume = face_volume(
            &bilinear_body,
            &FaceUse {
                face: FaceId(0),
                sense: Sense::Forward,
            },
            &t,
        )
        .unwrap();
        assert!(
            (bilinear_volume - expected).abs() < 1e-9,
            "bilinear {bilinear_volume} vs plane {expected}"
        );
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let mut controls = Vec::new();
        for j in 0..3 {
            for i in 0..3 {
                controls.push(Vector4::new(
                    [0.0, 0.5, 1.0][i],
                    [0.0, 0.5, 1.0][j],
                    1.0,
                    1.0,
                ));
            }
        }
        let quadratic = BSplineSurface::try_new(2, 2, knots.clone(), knots, controls).unwrap();
        let quadratic_body = square_face(Surface::Spline(quadratic), false);
        let quadratic_volume = face_volume(
            &quadratic_body,
            &FaceUse {
                face: FaceId(0),
                sense: Sense::Forward,
            },
            &t,
        )
        .unwrap();
        assert!(
            (quadratic_volume - expected).abs() < 1e-9,
            "quadratic {quadratic_volume} vs plane {expected}"
        );

        let twisted = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            vec![
                Vector4::new(0.0, 0.0, 0.0, 1.0),
                Vector4::new(1.0, 0.0, 0.0, 1.0),
                Vector4::new(0.0, 1.0, 0.0, 1.0),
                Vector4::new(1.0, 1.0, 1.0, 1.0),
            ],
        )
        .unwrap();
        let twisted_volume = |sense: bool| -> f64 {
            let mut b = BodyBuilder::new();
            let corners = [
                point![0.0, 0.0, 0.0],
                point![1.0, 0.0, 0.0],
                point![1.0, 1.0, 1.0],
                point![0.0, 1.0, 0.0],
            ];
            let dirs = [
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 1.0),
                Vector3::new(-1.0, 0.0, -1.0),
                Vector3::new(0.0, -1.0, 0.0),
            ];
            let verts: Vec<VertexId> = corners.iter().map(|&p| b.add_vertex(p)).collect();
            let edges: Vec<ocad_topo::EdgeId> = (0..4)
                .map(|k| {
                    let end = corners[(k + 1) % 4];
                    let start = corners[k];
                    b.add_edge(
                        Curve3::Line(Line3::try_new(start, dirs[k].normalize()).unwrap()),
                        (0.0, (end - start).norm()),
                        verts[k],
                        verts[(k + 1) % 4],
                        &t,
                    )
                    .unwrap()
                })
                .collect();
            let mut uses: Vec<EdgeUse> = edges
                .iter()
                .map(|&edge| EdgeUse {
                    edge,
                    sense: Sense::Forward,
                })
                .collect();
            if !sense {
                uses.reverse();
                for use_ in &mut uses {
                    use_.sense = use_.sense.flipped();
                }
            }
            let face = b
                .add_face(
                    Surface::Spline(twisted.clone()),
                    sense,
                    vec![Loop { uses }],
                    &t,
                )
                .unwrap();
            let body = b.build();
            face_volume(
                &body,
                &FaceUse {
                    face,
                    sense: Sense::Forward,
                },
                &t,
            )
            .unwrap()
        };
        assert!(
            (twisted_volume(true) + 1.0 / 12.0).abs() < 1e-9,
            "twisted upper {}",
            twisted_volume(true)
        );
        assert!(
            (twisted_volume(false) - 1.0 / 12.0).abs() < 1e-9,
            "twisted lower {}",
            twisted_volume(false)
        );
    }

    #[test]
    fn ellipse_extrusion_wall_area_unwraps_closed_seam() {
        use ocad_geom::Ellipse3;
        let a = 5.0_f64;
        let b = 4.0_f64;
        let dir = vector![0.6, 0.0, 0.8];
        let height = 3.0_f64;
        let tau = std::f64::consts::TAU;
        let basis = Curve3::Ellipse(Ellipse3::try_new(point![0.0, 0.0, 0.0], X, Y, a, b).unwrap());
        let top_basis = Curve3::Ellipse(
            Ellipse3::try_new(point![0.0, 0.0, 0.0] + dir * height, X, Y, a, b).unwrap(),
        );
        let surface =
            Surface::Extrusion(ocad_brep::ExtrusionSurface::try_new(basis.clone(), dir).unwrap());
        let mut builder = BodyBuilder::new();
        let v_bottom = builder.add_vertex(point![a, 0.0, 0.0]);
        let v_top = builder.add_vertex(point![a, 0.0, 0.0] + dir * height);
        let bottom = builder
            .add_edge(basis, (0.0, tau), v_bottom, v_bottom, &tols())
            .unwrap();
        let top = builder
            .add_edge(top_basis, (0.0, tau), v_top, v_top, &tols())
            .unwrap();
        let seam = builder
            .add_edge(
                Curve3::Line(Line3::try_new(point![a, 0.0, 0.0], dir).unwrap()),
                (0.0, height),
                v_bottom,
                v_top,
                &tols(),
            )
            .unwrap();
        let use_edge = |edge, forward: bool| EdgeUse {
            edge,
            sense: if forward {
                Sense::Forward
            } else {
                Sense::Reversed
            },
        };
        let face = builder
            .add_face(
                surface,
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(seam, false),
                        use_edge(bottom, true),
                        use_edge(seam, true),
                        use_edge(top, false),
                    ],
                }],
                &tols(),
            )
            .unwrap();
        builder.set_face_outer(face, vec![true]).unwrap();
        let shell = builder
            .add_shell(
                vec![FaceUse {
                    face,
                    sense: Sense::Forward,
                }],
                &tols(),
            )
            .unwrap();
        let solid = builder.add_solid(shell).unwrap();
        let body = builder.build();
        let expected = std::f64::consts::TAU * height * b;
        let area = solid_area(&body, solid, &tols()).unwrap();
        assert!(
            (area - expected).abs() < 1.0e-9,
            "extrusion wall area {area} expected {expected}"
        );
    }

    #[test]
    fn periodic_spline_trimmed_face_volume_unwraps_the_seam() {
        use ocad_geom::convert_surface::cylinder_to_bspline;
        let mut cylinder = ocad_build::prim::cylinder_solid(2.0, 3.0).unwrap();
        let wall = FaceId(0);
        let Surface::Cylinder(analytic) = cylinder.face(wall).unwrap().surface.clone() else {
            panic!("cylinder wall");
        };
        let spline = cylinder_to_bspline(&analytic, 0.0, 3.0).unwrap();
        assert!(spline.u_period().is_some(), "wall spline must close in u");
        cylinder
            .set_face_surface(wall, Surface::Spline(spline))
            .unwrap();
        let pi = std::f64::consts::PI;
        let volume = solid_volume(&cylinder, SolidId(0), &tols()).unwrap();
        let expected = 12.0 * pi;
        assert!(
            (volume - expected).abs() < 1e-7,
            "spline cylinder volume {volume}"
        );
        let area = face_area(
            &cylinder,
            &FaceUse {
                face: wall,
                sense: Sense::Forward,
            },
            &tols(),
        )
        .unwrap();
        assert!(
            (area - expected).abs() < 1e-7,
            "spline cylinder wall area {area}"
        );
    }

    #[test]
    fn whole_spline_sphere_measures_area_and_volume() {
        use ocad_geom::convert_surface::sphere_to_bspline;
        let radius = 5.0;
        let mut body = ocad_build::prim::sphere_solid(radius).unwrap();
        let face = FaceId(0);
        let Surface::Sphere(sphere) = body.face(face).unwrap().surface.clone() else {
            panic!("sphere face");
        };
        let spline = sphere_to_bspline(&sphere).unwrap();
        body.set_face_surface(face, Surface::Spline(spline))
            .unwrap();
        let pi = std::f64::consts::PI;
        let volume = solid_volume(&body, SolidId(0), &tols()).unwrap();
        let expected_volume = 500.0 * pi / 3.0;
        assert!(
            (volume - expected_volume).abs() < 1e-6,
            "spline sphere volume {volume}"
        );
        let area = face_area(
            &body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &tols(),
        )
        .unwrap();
        let expected_area = 100.0 * pi;
        assert!(
            (area - expected_area).abs() < 1e-6,
            "spline sphere area {area}"
        );
    }

    #[test]
    fn seamless_periodic_spline_band_measures_its_loops() {
        use ocad_geom::convert_surface::cylinder_to_bspline;
        let pi = std::f64::consts::PI;
        let analytic = Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let spline = cylinder_to_bspline(&analytic, 0.0, 3.0).unwrap();
        assert!(spline.u_period().is_some(), "band spline must close in u");
        let mut b = BodyBuilder::new();
        let v_bottom = b.add_vertex(point![2.0, 0.0, 0.0]);
        let v_top = b.add_vertex(point![2.0, 0.0, 3.0]);
        let bottom = Circle3::try_new(point![0.0, 0.0, 0.0], X, Y, 2.0).unwrap();
        let top = Circle3::try_new(point![0.0, 0.0, 3.0], X, Y, 2.0).unwrap();
        let tau = std::f64::consts::TAU;
        let e_bottom = b
            .add_edge(
                Curve3::Circle(bottom),
                (0.0, tau),
                v_bottom,
                v_bottom,
                &tols(),
            )
            .unwrap();
        let e_top = b
            .add_edge(Curve3::Circle(top), (0.0, tau), v_top, v_top, &tols())
            .unwrap();
        let face = b
            .add_face(
                Surface::Spline(spline),
                true,
                vec![
                    Loop {
                        uses: vec![EdgeUse {
                            edge: e_bottom,
                            sense: Sense::Forward,
                        }],
                    },
                    Loop {
                        uses: vec![EdgeUse {
                            edge: e_top,
                            sense: Sense::Reversed,
                        }],
                    },
                ],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let use_ = FaceUse {
            face,
            sense: Sense::Forward,
        };
        let volume = face_volume(&body, &use_, &tols()).unwrap();
        let area = face_area(&body, &use_, &tols()).unwrap();
        assert!(
            (volume - 8.0 * pi).abs() < 1e-9,
            "wall volume {volume} expected {}",
            8.0 * pi
        );
        assert!(
            (area - 12.0 * pi).abs() < 1e-9,
            "wall area {area} expected {}",
            12.0 * pi
        );
    }

    #[test]
    fn revolution_natural_area_matches_the_corpus_anchor() {
        let poles: [[f64; 3]; 6] = [
            [-1.0, 0.0, 0.0],
            [-0.6, 0.0, 0.56],
            [-0.0894736842105263, 0.0, -0.5],
            [0.473684210526316, 0.0, -0.305263157894737],
            [0.752631578947368, 0.0, -0.173684210526316],
            [1.0, 0.0, 0.0],
        ];
        let basis = Curve3::Spline(
            ocad_geom::BSplineCurve::try_new(
                5,
                vec![-1., -1., -1., -1., -1., -1., 1., 1., 1., 1., 1., 1.],
                poles
                    .iter()
                    .map(|p| nalgebra::Vector4::new(p[0], p[1], p[2], 1.0))
                    .collect(),
            )
            .unwrap(),
        );
        let surface = Surface::Revolution(
            ocad_brep::RevolutionSurface::try_new(
                basis,
                point![1.0, 0.0, 0.0],
                vector![0.0, 0.0, 1.0],
            )
            .unwrap(),
        );
        let mut b = BodyBuilder::new();
        let face = b.add_face(surface, true, vec![], &tols()).unwrap();
        let shell = b
            .add_shell(
                vec![FaceUse {
                    face,
                    sense: Sense::Forward,
                }],
                &tols(),
            )
            .unwrap();
        let solid = b.add_solid(shell).unwrap();
        let body = b.build();
        let area = solid_area(&body, solid, &tols()).unwrap();
        assert!(
            (area - 13.8136).abs() < 13.8136 * 1e-5,
            "natural area {area} vs 13.8136"
        );
    }

    #[test]
    fn cone_face_volume_agrees_between_boundary_and_closed_forms() {
        let apex = point![0.0, 0.0, -2.0];
        let build = |spline_seam: bool, sense: bool, left_handed: bool| -> f64 {
            let y_dir = if left_handed { -Y } else { Y };
            let cone =
                ocad_geom::Cone::try_new(apex, Z, X, y_dir, std::f64::consts::FRAC_PI_4).unwrap();
            let mut b = BodyBuilder::new();
            let bottom_pt = point![2.0, 0.0, 0.0];
            let top_pt = point![3.0, 0.0, 1.0];
            let v_bottom = b.add_vertex(bottom_pt);
            let v_top = b.add_vertex(top_pt);
            let bottom_circle = Circle3::try_new(point![0.0, 0.0, 0.0], X, Y, 2.0).unwrap();
            let top_circle = Circle3::try_new(point![0.0, 0.0, 1.0], X, Y, 3.0).unwrap();
            let tau = std::f64::consts::TAU;
            let e_bottom = b
                .add_edge(
                    Curve3::Circle(bottom_circle),
                    (0.0, tau),
                    v_bottom,
                    v_bottom,
                    &tols(),
                )
                .unwrap();
            let e_top = b
                .add_edge(
                    Curve3::Circle(top_circle),
                    (0.0, tau),
                    v_top,
                    v_top,
                    &tols(),
                )
                .unwrap();
            let direction = (top_pt - bottom_pt).normalize();
            let e_seam = if spline_seam {
                let curve = Curve3::Spline(
                    ocad_geom::BSplineCurve::try_new(
                        1,
                        vec![0.0, 0.0, 1.0, 1.0],
                        vec![
                            nalgebra::Vector4::new(bottom_pt.x, bottom_pt.y, bottom_pt.z, 1.0),
                            nalgebra::Vector4::new(top_pt.x, top_pt.y, top_pt.z, 1.0),
                        ],
                    )
                    .unwrap(),
                );
                b.add_edge(curve, (0.0, 1.0), v_bottom, v_top, &tols())
                    .unwrap()
            } else {
                b.add_edge(
                    Curve3::Line(Line3::try_new(bottom_pt, direction).unwrap()),
                    (0.0, (top_pt - bottom_pt).norm()),
                    v_bottom,
                    v_top,
                    &tols(),
                )
                .unwrap()
            };
            let mut uses = vec![
                EdgeUse {
                    edge: e_bottom,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_seam,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_top,
                    sense: Sense::Reversed,
                },
                EdgeUse {
                    edge: e_seam,
                    sense: Sense::Reversed,
                },
            ];
            if !sense {
                uses.reverse();
                for use_ in &mut uses {
                    use_.sense = use_.sense.flipped();
                }
            }
            let face = b
                .add_face(
                    Surface::Cone(cone.clone()),
                    sense,
                    vec![Loop { uses }],
                    &tols(),
                )
                .unwrap();
            let body = b.build();
            face_volume(
                &body,
                &FaceUse {
                    face,
                    sense: Sense::Forward,
                },
                &tols(),
            )
            .unwrap()
        };
        let magnitude = 10.0 * std::f64::consts::PI / 3.0;
        for &(spline_seam, sense, left_handed) in &[
            (false, true, false),
            (true, true, false),
            (false, false, false),
            (true, false, false),
            (false, true, true),
            (true, true, true),
            (false, false, true),
            (true, false, true),
        ] {
            let expected = if sense { magnitude } else { -magnitude };
            let volume = build(spline_seam, sense, left_handed);
            assert!(
                (volume - expected).abs() < 1e-9,
                "spline seam {spline_seam} sense {sense} left {left_handed}: {volume} vs {expected}"
            );
        }
    }
}
