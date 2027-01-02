//! The edge/face common-part judgment (tech-selection §27.3): the
//! closed-form bean-vs-surface passes for the analytic subset, as pure
//! geometry over (curve window, surface) with a domain-membership
//! predicate supplied by the caller. Each rule is unit-tested against the
//! collected reference behavior; divergences from the reference's
//! numerical bean-face intersector are recorded in §27.
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

use nalgebra::{Point3, Vector3};
use ocad_brep::{Curve3, Surface};
use ocad_geom::{Circle3, Cylinder, Line3, Plane, Sphere};

use crate::domain::{
    DomainError, canonical_curve, canonical_surface, crossings_between, surface_to_uv,
};

/// The angular equality bound for the parallel arms.
const TOLANG: f64 = 1.0e-9;

/// One common part of an edge/face intersection, on the edge's parameter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum EfPart {
    /// The edge crosses the face at one parameter; the window is the
    /// contact band around it.
    Point {
        /// The crossing parameter.
        t: f64,
        /// The contact band around the crossing.
        window: (f64, f64),
    },
    /// The edge rides on the face over the parameter window.
    Ride {
        /// The riding window.
        window: (f64, f64),
    },
}

/// The domain sight predicate: true when the surface point at (u, v) is
/// not outside the face (inside or on its boundary — the reference's
/// projectable gate; the caller owns the classification and the
/// tolerance policy).
pub type Domain<'a> = dyn Fn(f64, f64) -> bool + 'a;

/// A face's finite `(u, v)` parameter window, `((u_min, u_max), (v_min, v_max))`.
pub type UvWindow = ((f64, f64), (f64, f64));

/// The common parts of an edge window and a face. `tol` is the summed
/// edge+face tolerance band (the reference's criteria).
pub fn edge_face_parts(
    curve: &Curve3,
    range: (f64, f64),
    tol: f64,
    surface: &Surface,
    domain: &Domain<'_>,
) -> Vec<EfPart> {
    edge_face_parts_in(curve, range, tol, surface, None, domain)
}

/// The common parts over a face's finite carrier parameter window: the
/// window sizes the parametric carrier's grid when the face's boundary
/// bounded a swept or free-form surface whose natural domain is unbounded.
pub fn edge_face_parts_in(
    curve: &Curve3,
    range: (f64, f64),
    tol: f64,
    surface: &Surface,
    uv_window: Option<UvWindow>,
    domain: &Domain<'_>,
) -> Vec<EfPart> {
    // Reduce planar spline patches and degree-one spline edges to their
    // analytic carriers before dispatch.
    let planar = canonical_surface(surface);
    let surface = planar.as_ref().unwrap_or(surface);
    let straight = canonical_curve(curve);
    let curve = straight.as_ref().unwrap_or(curve);
    if let Surface::Extrusion(ext) = surface {
        if let Some(plane) = ext.as_plane_geometric() {
            let surface_orig = surface;
            let adapter = |lu: f64, lv: f64| -> bool {
                let p = plane.point(lu, lv);
                match crate::domain::surface_to_uv(surface_orig, p) {
                    Ok((ue, ve)) => domain(ue, ve),
                    Err(_) => false,
                }
            };
            match curve {
                Curve3::Line(line) => {
                    return line_plane(line, range, tol, &plane, &adapter);
                }
                Curve3::Circle(circle) => {
                    return circle_plane(circle, range, tol, &plane, &adapter);
                }
                _ => {}
            }
        }
        if let Some(cyl) = ext.as_cylinder() {
            let cyl_surface = Surface::Cylinder(cyl.clone());
            match curve {
                Curve3::Line(line) => {
                    return line_quadric(line, range, tol, &Quadric::Cylinder(cyl), &{
                        let surface_orig = surface;
                        |lu: f64, lv: f64| -> bool {
                            match crate::domain::surface_to_uv(
                                surface_orig,
                                surface_orig.point(lu, lv).unwrap_or_default(),
                            ) {
                                Ok((ue, ve)) => domain(ue, ve),
                                Err(_) => false,
                            }
                        }
                    });
                }
                Curve3::Circle(circle) => {
                    let _ = cyl_surface;
                    return circle_quadric(circle, range, tol, &Quadric::Cylinder(cyl), &{
                        let surface_orig = surface;
                        |lu: f64, lv: f64| -> bool {
                            match crate::domain::surface_to_uv(
                                surface_orig,
                                surface_orig.point(lu, lv).unwrap_or_default(),
                            ) {
                                Ok((ue, ve)) => domain(ue, ve),
                                Err(_) => false,
                            }
                        }
                    });
                }
                _ => {}
            }
        }
    }
    match (curve, surface) {
        (Curve3::Line(line), Surface::Plane(plane)) => line_plane(line, range, tol, plane, domain),
        (Curve3::Line(line), Surface::Cylinder(cyl)) => {
            line_quadric(line, range, tol, &Quadric::Cylinder(cyl.clone()), domain)
        }
        (Curve3::Line(line), Surface::Cone(cone)) => {
            line_quadric(line, range, tol, &Quadric::Cone(cone.clone()), domain)
        }
        (Curve3::Line(line), Surface::Sphere(sph)) => {
            line_quadric(line, range, tol, &Quadric::Sphere(sph.clone()), domain)
        }
        (Curve3::Circle(circle), Surface::Plane(plane)) => {
            circle_plane(circle, range, tol, plane, domain)
        }
        (Curve3::Circle(circle), Surface::Cylinder(cyl)) => {
            circle_quadric(circle, range, tol, &Quadric::Cylinder(cyl.clone()), domain)
        }
        (Curve3::Circle(circle), Surface::Cone(cone)) => {
            circle_quadric(circle, range, tol, &Quadric::Cone(cone.clone()), domain)
        }
        (Curve3::Circle(circle), Surface::Sphere(sph)) => {
            circle_quadric(circle, range, tol, &Quadric::Sphere(sph.clone()), domain)
        }
        (Curve3::Line(line), Surface::Torus(torus)) => line_torus(line, range, tol, torus, domain),
        (Curve3::Circle(circle), Surface::Torus(torus)) => {
            circle_torus(circle, range, tol, torus, domain)
        }
        _ => {
            if let Surface::Extrusion(wall) = surface
                && let Some(window) = finite_window(surface, uv_window)
                && !curve_rides_surface(curve, range, tol, surface, window, domain)
                && let Some(met) =
                    crate::ruled::curve_through_wall(curve, range, wall, window.0, tol)
            {
                return met
                    .into_iter()
                    .filter(|(_, (u, v))| domain(*u, *v))
                    .map(|(t, uv)| crossing_part(curve, surface, t, uv, tol))
                    .collect();
            }
            if let Curve3::Line(line) = curve
                && let Some(parts) =
                    line_surface_parts(line, range, tol, surface, uv_window, domain)
            {
                return parts;
            }
            if let Some(window) = finite_window(surface, uv_window)
                && curve_rides_surface(curve, range, tol, surface, window, domain)
            {
                return vec![EfPart::Ride { window: range }];
            }
            if let Some(parts) = implicit_parts(curve, range, tol, surface, domain) {
                return parts;
            }
            generic_edge_face_parts(curve, range, tol, surface, uv_window, domain)
        }
    }
}

/// Where a curve goes through or touches a plane, quadric or torus: where its
/// signed distance from the whole surface changes sign or comes to nothing.
/// A seam or a pole of the surface means nothing to that distance. `None` for
/// other surfaces, and for a curve that runs along this one.
fn implicit_parts(
    curve: &Curve3,
    range: (f64, f64),
    tol: f64,
    surface: &Surface,
    domain: &Domain<'_>,
) -> Option<Vec<EfPart>> {
    const SAMPLES: usize = 96;
    let whole = surface.analytic()?;
    let (lo, hi) = (range.0.min(range.1), range.0.max(range.1));
    let span = hi - lo;
    if !(span.is_finite() && span > 1.0e-12) {
        return None;
    }
    let distance = |t: f64| {
        let p = curve.point(t).map_err(|_| DomainError::Missing)?;
        let (value, slope) =
            ocad_geomalgo::implicit_value_gradient(&whole, p).ok_or(DomainError::Unsupported)?;
        let steep = slope.norm();
        Ok(if steep > 1.0e-9 { value / steep } else { value })
    };
    let stops: Vec<f64> = (0..=SAMPLES)
        .map(|k| crate::projection::parameter_at((lo, hi), k, SAMPLES))
        .collect();
    let mut along = true;
    for &t in &stops {
        along &= distance(t).ok()?.abs() <= tol;
    }
    if along {
        return None;
    }
    let accept = tol.max(1.0e-9);
    let touched = std::cell::RefCell::new(Vec::new());
    let touches = |t: f64, gap: f64| {
        if gap.abs() <= accept {
            touched.borrow_mut().push(t);
        }
        Ok(false)
    };
    let mut met = crossings_between(&stops, &distance, &touches).ok()?;
    met.extend(touched.take());
    met.sort_by(f64::total_cmp);
    met.dedup_by(|b, a| *b - *a <= 1.0e-9 * span);
    let part = |t: f64| {
        let p = curve.point(t).ok()?;
        let (u, v) = surface_to_uv(surface, p).ok()?;
        // The implicit form of a cone has a second sheet, which is no part
        // of the surface.
        let on = (surface.point(u, v).ok()? - p).norm() <= accept;
        (on && domain(u, v)).then(|| crossing_part(curve, surface, t, (u, v), tol))
    };
    Some(met.into_iter().filter_map(part).collect())
}

/// The general curve/surface arm: sample the curve's distance to the
/// carrier (projected through the shared uv inverse), refine every local
/// minimum by golden section, and keep the crossings inside the face
/// domain. This follows the reference's curve/face extremum sweep for the
/// carriers without a closed-form common-part rule.
fn generic_edge_face_parts(
    curve: &Curve3,
    range: (f64, f64),
    tol: f64,
    surface: &Surface,
    uv_window: Option<UvWindow>,
    domain: &Domain<'_>,
) -> Vec<EfPart> {
    let lo = range.0.min(range.1);
    let hi = range.0.max(range.1);
    let span = hi - lo;
    if !(lo.is_finite() && hi.is_finite() && span > 1.0e-12) {
        return Vec::new();
    }
    let window = finite_window(surface, uv_window);
    let seed = std::cell::Cell::new(None::<(f64, f64)>);
    let project = |t: f64| -> Option<(Point3<f64>, (f64, f64), f64)> {
        let p = curve.point(t).ok()?;
        if let Some(window) = window {
            let (u, v, d) = project_window_point(surface, window, seed.get(), &p, f64::INFINITY)?;
            seed.set(Some((u, v)));
            return Some((p, (u, v), d));
        }
        let (u, v) = crate::domain::surface_to_uv(surface, p).ok()?;
        let q = surface.point(u, v).ok()?;
        Some((p, (u, v), (p - q).norm()))
    };
    let dist = |t: f64| -> f64 { project(t).map_or(f64::INFINITY, |(_, _, d)| d) };
    const SAMPLES: usize = 96;
    let mut ts = [0.0f64; SAMPLES + 1];
    let mut ds = [f64::INFINITY; SAMPLES + 1];
    for i in 0..=SAMPLES {
        let t = crate::projection::parameter_at((lo, hi), i, SAMPLES);
        ts[i] = t;
        ds[i] = dist(t);
    }
    // Coincidence over a whole window: the sampled curve stays inside the
    // tolerance band and the window midpoint lies on the face domain.
    if ds.iter().all(|d| d.is_finite() && *d <= tol)
        && let Some((_, uv, _)) = project(0.5 * (lo + hi))
        && domain(uv.0, uv.1)
    {
        return vec![EfPart::Ride { window: range }];
    }
    let accept = tol.max(1.0e-9);
    let mut candidates: Vec<(f64, f64, (f64, f64))> = Vec::new();
    let phi = 0.618_033_988_749_894_9;
    let bracket_min = |a: f64, b: f64| -> Option<(f64, f64, (f64, f64))> {
        let mut lo_b = a;
        let mut hi_b = b;
        if hi_b - lo_b <= 1.0e-15 {
            let (_, uv, d) = project(lo_b)?;
            return Some((lo_b, d, uv));
        }
        let mut m1 = hi_b - phi * (hi_b - lo_b);
        let mut m2 = lo_b + phi * (hi_b - lo_b);
        let mut f1 = dist(m1);
        let mut f2 = dist(m2);
        for _ in 0..90 {
            if hi_b - lo_b <= 1.0e-14 * span.max(1.0) {
                break;
            }
            if f1 < f2 {
                hi_b = m2;
                m2 = m1;
                f2 = f1;
                m1 = hi_b - phi * (hi_b - lo_b);
                f1 = dist(m1);
            } else {
                lo_b = m1;
                m1 = m2;
                f1 = f2;
                m2 = lo_b + phi * (hi_b - lo_b);
                f2 = dist(m2);
            }
        }
        let t = 0.5 * (lo_b + hi_b);
        let (_, uv, d) = project(t)?;
        Some((t, d, uv))
    };
    for i in 0..=SAMPLES {
        let left = if i == 0 { f64::INFINITY } else { ds[i - 1] };
        let right = if i == SAMPLES {
            f64::INFINITY
        } else {
            ds[i + 1]
        };
        if !(ds[i].is_finite() && ds[i] <= left && ds[i] <= right) {
            continue;
        }
        let a = if i == 0 { ts[0] } else { ts[i - 1] };
        let b = if i == SAMPLES { ts[SAMPLES] } else { ts[i + 1] };
        let Some((t, d, uv)) = bracket_min(a, b) else {
            continue;
        };
        if d > accept || !domain(uv.0, uv.1) {
            continue;
        }
        if candidates
            .iter()
            .any(|(tc, ..)| (tc - t).abs() <= 1.0e-9 * span)
        {
            continue;
        }
        candidates.push((t, d, uv));
    }
    let mut met: Vec<(f64, (f64, f64))> = candidates
        .into_iter()
        .map(|(t, _, uv)| settled(curve, surface, (t, uv), (lo, hi), accept))
        .collect();
    met.sort_by(|a, b| a.0.total_cmp(&b.0));
    met.dedup_by(|b, a| b.0 - a.0 <= 1.0e-9 * span);
    met.into_iter()
        .map(|(t, uv)| crossing_part(curve, surface, t, uv, tol))
        .collect()
}

/// A crossing moved to where the curve only touches the surface, if its dip
/// past it there is within `accept`: rounding alone puts the crossings of so
/// shallow a dip far from the touching point, and where the slope vanishes
/// tells it better than any distance.
fn settled(
    curve: &Curve3,
    surface: &Surface,
    found: (f64, (f64, f64)),
    (lo, hi): (f64, f64),
    accept: f64,
) -> (f64, (f64, f64)) {
    const SHALLOW: f64 = 0.02;
    let speed = curve.derivative(found.0).map_or(0.0, |way| way.norm());
    if speed <= 1.0e-12 {
        return found;
    }
    // The foot of the curve's point, its height over that, and the sine at
    // which the curve rises.
    let over = |t: f64, (mut u, mut v): (f64, f64)| {
        let p = curve.point(t).ok()?;
        for _ in 0..12 {
            let (at, du, dv) = surface.point_and_derivatives_extended(u, v).ok()?;
            let gap = p - at;
            let (a, b, c) = (du.dot(&du), du.dot(&dv), dv.dot(&dv));
            let det = a * c - b * b;
            if det <= 1.0e-18 * a * c {
                return None;
            }
            let (x, y) = (gap.dot(&du), gap.dot(&dv));
            let step = ((c * x - b * y) / det, (a * y - b * x) / det);
            (u, v) = (u + step.0, v + step.1);
            if (du * step.0 + dv * step.1).norm() <= 1.0e-13 * (1.0 + p.coords.norm()) {
                break;
            }
        }
        let (at, du, dv) = surface.point_and_derivatives_extended(u, v).ok()?;
        let normal = du.cross(&dv).try_normalize(f64::MIN_POSITIVE)?;
        let rise = curve.derivative(t).ok()?.dot(&normal) / speed;
        Some(((u, v), (p - at).dot(&normal), rise))
    };
    let touch = || {
        let (mut uv, _, mut rise) = over(found.0, found.1)?;
        if rise.abs() > SHALLOW {
            return None;
        }
        let step = 1.0e-5 / speed;
        let (mut t, mut height) = (found.0, 0.0);
        for _ in 0..12 {
            let (.., after) = over(t + step, uv)?;
            let (.., before) = over(t - step, uv)?;
            let bend = (after - before) / (2.0 * step);
            // Along a straight run only rounding tells one place from another.
            if bend.abs() <= 1.0e-4 * speed {
                return None;
            }
            let moved = rise / bend;
            t -= moved;
            (uv, height, rise) = over(t, uv)?;
            if moved.abs() * speed <= 1.0e-12 {
                break;
            }
        }
        // The range may end on the touching point, which rounding puts past it.
        let within = t.clamp(lo, hi);
        if within != t {
            if (t - within).abs() * speed > accept {
                return None;
            }
            (uv, height, _) = over(within, uv)?;
        }
        (height.abs() <= accept).then_some((within, uv))
    };
    touch().unwrap_or(found)
}

/// The part of a curve within the tolerance of a surface it goes through at
/// `t`.
fn crossing_part(curve: &Curve3, surface: &Surface, t: f64, uv: (f64, f64), tol: f64) -> EfPart {
    let slope = surface.derivatives(uv.0, uv.1).map_or(0.0, |(du, dv)| {
        let n = du.cross(&dv);
        let len = n.norm();
        if len <= 1.0e-14 {
            0.0
        } else {
            let tangent = curve.derivative(t).unwrap_or_default();
            (n / len).dot(&tangent).abs()
        }
    });
    EfPart::Point {
        t,
        window: crossing_window(t, slope, tol),
    }
}

/// The line/parametric-surface arm: a carrier grid in the face's uv
/// window, line/triangle seeds, and the exact three-variable root. This
/// is the reference curve/surface polyhedron sweep in the shape the
/// closed-form carriers do not need.
fn line_surface_parts(
    line: &Line3,
    range: (f64, f64),
    tol: f64,
    surface: &Surface,
    uv_window: Option<UvWindow>,
    domain: &Domain<'_>,
) -> Option<Vec<EfPart>> {
    let window = finite_window(surface, uv_window)?;
    if line_rides_surface(line, range, tol, surface, window, domain) {
        return Some(vec![EfPart::Ride { window: range }]);
    }
    let mesh = ParamMesh::build(surface, window)?;
    let lo = range.0.min(range.1);
    let hi = range.0.max(range.1);
    let (t0, t1) = clip_line_box(line, &mesh, lo, hi)?;
    if t1 - t0 <= 1.0e-12 {
        return Some(Vec::new());
    }
    let seeds = mesh.line_seeds(line, t0, t1, tol);
    let accept = tol.max(1.0e-9);
    let span = (hi - lo).max(1.0);
    let mut roots: Vec<(f64, f64, f64)> = Vec::new();
    for (su, sv, sw) in seeds {
        let Some((u, v, t, dist)) = solve_line_surface(surface, line, window, (t0, t1), su, sv, sw)
        else {
            continue;
        };
        if dist > accept || t < lo - 1.0e-9 || t > hi + 1.0e-9 || !domain(u, v) {
            continue;
        }
        if roots.iter().any(|&(rt, ru, rv)| {
            (rt - t).abs() <= 1.0e-9 * span
                && (ru - u).abs() <= 1.0e-8 * (1.0 + u.abs())
                && (rv - v).abs() <= 1.0e-8 * (1.0 + v.abs())
        }) {
            continue;
        }
        roots.push((t, u, v));
    }
    let carrier = Curve3::Line(line.clone());
    for root in &mut roots {
        let (t, (u, v)) = settled(
            &carrier,
            surface,
            (root.0, (root.1, root.2)),
            (lo, hi),
            accept,
        );
        *root = (t, u, v);
    }
    roots.sort_by(|a, b| a.0.total_cmp(&b.0));
    roots.dedup_by(|b, a| {
        b.0 - a.0 <= 1.0e-9 * span
            && (b.1 - a.1).abs() <= 1.0e-8 * (1.0 + a.1.abs())
            && (b.2 - a.2).abs() <= 1.0e-8 * (1.0 + a.2.abs())
    });
    let dir = line.derivative();
    let mut parts = Vec::with_capacity(roots.len());
    for (t, u, v) in roots {
        let slope = surface
            .derivatives(u, v)
            .ok()
            .map(|(du, dv)| {
                let n = du.cross(&dv);
                let len = n.norm();
                if len <= 1.0e-14 {
                    0.0
                } else {
                    (n / len).dot(&dir).abs()
                }
            })
            .unwrap_or(0.0);
        parts.push(EfPart::Point {
            t,
            window: crossing_window(t, slope, tol),
        });
    }
    Some(parts)
}

/// The carrier grid's finite uv window. A supplied face window bounds a
/// swept carrier's unbounded parameter; otherwise the natural bounds must
/// already be finite.
fn finite_window(surface: &Surface, given: Option<UvWindow>) -> Option<UvWindow> {
    let natural = surface.uv_bounds();
    let ((mut u0, mut u1), (mut v0, mut v1)) =
        given.unwrap_or(((natural.0, natural.1), (natural.2, natural.3)));
    if u0 > u1 {
        std::mem::swap(&mut u0, &mut u1);
    }
    if v0 > v1 {
        std::mem::swap(&mut v0, &mut v1);
    }
    if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()) {
        return None;
    }
    clamp_window_to_carrier(surface, &mut u0, &mut u1, &mut v0, &mut v1);
    if !(u0.is_finite()
        && u1.is_finite()
        && v0.is_finite()
        && v1.is_finite()
        && u1 - u0 > 1.0e-12
        && v1 - v0 > 1.0e-12)
    {
        return None;
    }
    Some(((u0, u1), (v0, v1)))
}

/// Restricts a window only on axes whose carrier evaluator rejects
/// parameters outside its natural domain (unbounded rotation axes stay
/// free, so a chain's unwrapped branch survives).
fn clamp_window_to_carrier(
    surface: &Surface,
    u0: &mut f64,
    u1: &mut f64,
    v0: &mut f64,
    v1: &mut f64,
) {
    match surface {
        Surface::Spline(s) => {
            let ((a, b), (c, d)) = s.domain();
            *u0 = u0.max(a).min(b);
            *u1 = u1.max(a).min(b);
            *v0 = v0.max(c).min(d);
            *v1 = v1.max(c).min(d);
        }
        Surface::Extrusion(e) => {
            let (a, b) = e.basis.domain();
            if a.is_finite() && b.is_finite() {
                *u0 = u0.max(a).min(b);
                *u1 = u1.max(a).min(b);
            }
        }
        Surface::Revolution(r) => {
            let (a, b) = r.basis.domain();
            if a.is_finite() && b.is_finite() {
                *v0 = v0.max(a).min(b);
                *v1 = v1.max(a).min(b);
            }
        }
        Surface::Offset(o) => clamp_window_to_carrier(&o.basis, u0, u1, v0, v1),
        _ => {}
    }
}

/// The number of grid cells along each parameter direction: the
/// reference's carrier-dependent sample counts, range scaling on dense
/// carriers and the forty-cell polyhedron cap.
fn grid_counts(surface: &Surface, window: UvWindow) -> (usize, usize) {
    let (base_u, base_v) = match surface {
        Surface::Spline(s) => (
            distinct_knots(s.knots_u()) * s.degree_u(),
            distinct_knots(s.knots_v()) * s.degree_v(),
        ),
        Surface::Extrusion(_) | Surface::Revolution(_) => (10, 15),
        _ => (10, 10),
    };
    let (base_u, base_v) = (base_u.max(2), base_v.max(2));
    let natural = surface.uv_bounds();
    let scaled = |base: usize, lo: f64, hi: f64, nlo: f64, nhi: f64| -> usize {
        let mut n = base as i64;
        if base > 10 && nlo.is_finite() && nhi.is_finite() && nhi > nlo {
            let fraction = ((hi - lo) / (nhi - nlo)) as i64;
            n *= fraction;
            if n > base as i64 || n > 50 {
                n = base as i64;
            }
            if n < 5 {
                n = 5;
            }
        }
        n.clamp(3, 40) as usize
    };
    let nu = scaled(base_u, window.0.0, window.0.1, natural.0, natural.1);
    let nv = scaled(base_v, window.1.0, window.1.1, natural.2, natural.3);
    let Surface::Spline(spline) = surface else {
        return (nu, nv);
    };
    // A strip of many turns has many spans, and each bends its own way.
    let halves = |knots: &[f64], (lo, hi): (f64, f64)| {
        let inside: Vec<f64> = knots
            .iter()
            .copied()
            .filter(|knot| *knot > lo && *knot < hi)
            .collect();
        2 * distinct_knots(&inside)
    };
    (
        nu.max(halves(spline.knots_u(), window.0)),
        nv.max(halves(spline.knots_v(), window.1)),
    )
}

fn distinct_knots(knots: &[f64]) -> usize {
    let mut count = 0usize;
    let mut previous: Option<f64> = None;
    for &knot in knots {
        if previous != Some(knot) {
            count += 1;
            previous = Some(knot);
        }
    }
    count.max(1)
}

/// The sampled carrier grid (points, uv parameters, bounds and the
/// chord deviation bound used to pad the mesh query).
struct ParamMesh {
    nu: usize,
    nv: usize,
    us: Vec<f64>,
    vs: Vec<f64>,
    points: Vec<Point3<f64>>,
    min: Point3<f64>,
    max: Point3<f64>,
    deflection: f64,
}

impl ParamMesh {
    fn build(surface: &Surface, window: UvWindow) -> Option<Self> {
        let ((u0, u1), (v0, v1)) = window;
        let (nu, nv) = grid_counts(surface, window);
        if nu == 0 || nv == 0 {
            return None;
        }
        let mut us = Vec::with_capacity(nu + 1);
        let mut vs = Vec::with_capacity(nv + 1);
        for i in 0..=nu {
            us.push(u0 + (u1 - u0) * (i as f64) / (nu as f64));
        }
        for j in 0..=nv {
            vs.push(v0 + (v1 - v0) * (j as f64) / (nv as f64));
        }
        let mut points = Vec::with_capacity((nu + 1) * (nv + 1));
        let mut min = Point3::from([f64::INFINITY; 3]);
        let mut max = Point3::from([f64::NEG_INFINITY; 3]);
        for &u in &us {
            for &v in &vs {
                let p = surface.point(u, v).ok()?;
                for k in 0..3 {
                    min.coords[k] = min.coords[k].min(p.coords[k]);
                    max.coords[k] = max.coords[k].max(p.coords[k]);
                }
                points.push(p);
            }
        }
        let mesh = Self {
            nu,
            nv,
            us,
            vs,
            points,
            min,
            max,
            deflection: 0.0,
        };
        let mut max_deviation = 0.0f64;
        for i in 0..nu {
            for j in 0..nv {
                for second in [false, true] {
                    let (uvs, ps) = mesh.cell_triangle(i, j, second);
                    let uc = (uvs[0].0 + uvs[1].0 + uvs[2].0) / 3.0;
                    let vc = (uvs[0].1 + uvs[1].1 + uvs[2].1) / 3.0;
                    let center = surface.point(uc, vc).ok()?;
                    let n = (ps[1] - ps[0]).cross(&(ps[2] - ps[0]));
                    let len = n.norm();
                    if len <= 1.0e-14 {
                        continue;
                    }
                    let deviation = ((center - ps[0]).dot(&n) / len).abs();
                    max_deviation = max_deviation.max(deviation);
                }
            }
        }
        let deflection = (max_deviation * 1.2).max(1.0e-4);
        let mut mesh = mesh;
        mesh.deflection = deflection;
        for k in 0..3 {
            mesh.min.coords[k] -= deflection;
            mesh.max.coords[k] += deflection;
        }
        Some(mesh)
    }

    fn node_index(&self, i: usize, j: usize) -> usize {
        i * (self.nv + 1) + j
    }

    fn node_uv(&self, i: usize, j: usize) -> (f64, f64) {
        (self.us[i], self.vs[j])
    }

    fn cell_triangle(
        &self,
        i: usize,
        j: usize,
        second: bool,
    ) -> ([(f64, f64); 3], [Point3<f64>; 3]) {
        let nodes = if second {
            [(i, j), (i + 1, j + 1), (i, j + 1)]
        } else {
            [(i, j), (i + 1, j), (i + 1, j + 1)]
        };
        let uvs = [
            self.node_uv(nodes[0].0, nodes[0].1),
            self.node_uv(nodes[1].0, nodes[1].1),
            self.node_uv(nodes[2].0, nodes[2].1),
        ];
        let ps = [
            self.points[self.node_index(nodes[0].0, nodes[0].1)],
            self.points[self.node_index(nodes[1].0, nodes[1].1)],
            self.points[self.node_index(nodes[2].0, nodes[2].1)],
        ];
        (uvs, ps)
    }

    /// The line/triangle seeds inside the clipped line window, sorted and
    /// deduplicated by parameter triple.
    fn line_seeds(&self, line: &Line3, t0: f64, t1: f64, tol: f64) -> Vec<(f64, f64, f64)> {
        let origin = line.origin();
        let dir = line.derivative();
        let mut seeds: Vec<(f64, f64, f64)> = Vec::new();
        let bary_margin = 1.0e-8;
        for i in 0..self.nu {
            for j in 0..self.nv {
                for second in [false, true] {
                    let (uvs, ps) = self.cell_triangle(i, j, second);
                    let n = (ps[1] - ps[0]).cross(&(ps[2] - ps[0]));
                    let len = n.norm();
                    if len <= 1.0e-14 {
                        continue;
                    }
                    let normal = n / len;
                    let denom = normal.dot(&dir);
                    if denom.abs() > 1.0e-9 {
                        let t = normal.dot(&(ps[0] - origin)) / denom;
                        if t < t0 - 1.0e-9 || t > t1 + 1.0e-9 {
                            continue;
                        }
                        let p = origin + dir * t;
                        if let Some((wa, wb, wc)) = triangle_weights(&p, &ps[0], &ps[1], &ps[2])
                            && wa >= -bary_margin
                            && wb >= -bary_margin
                            && wc >= -bary_margin
                        {
                            let u = wa * uvs[0].0 + wb * uvs[1].0 + wc * uvs[2].0;
                            let v = wa * uvs[0].1 + wb * uvs[1].1 + wc * uvs[2].1;
                            seeds.push((u, v, t));
                        }
                    } else if normal.dot(&(origin - ps[0])).abs() <= self.deflection + tol {
                        const STEPS: usize = 4;
                        for k in 0..=STEPS {
                            let t = t0 + (t1 - t0) * (k as f64) / (STEPS as f64);
                            let p = origin + dir * t;
                            let offset = normal.dot(&(p - ps[0]));
                            let projected = p - normal * offset;
                            if let Some((wa, wb, wc)) =
                                triangle_weights(&projected, &ps[0], &ps[1], &ps[2])
                                && wa >= -bary_margin
                                && wb >= -bary_margin
                                && wc >= -bary_margin
                            {
                                let u = wa * uvs[0].0 + wb * uvs[1].0 + wc * uvs[2].0;
                                let v = wa * uvs[0].1 + wb * uvs[1].1 + wc * uvs[2].1;
                                seeds.push((u, v, t));
                            }
                        }
                    }
                }
            }
        }
        seeds.sort_by(|a, b| {
            a.2.total_cmp(&b.2)
                .then(a.0.total_cmp(&b.0))
                .then(a.1.total_cmp(&b.1))
        });
        let mut unique: Vec<(f64, f64, f64)> = Vec::with_capacity(seeds.len());
        const SEED_TOL: f64 = 1.0e-8;
        for seed in seeds {
            if unique.last().is_some_and(|&(u, v, t)| {
                (u - seed.0).abs() <= SEED_TOL
                    && (v - seed.1).abs() <= SEED_TOL
                    && (t - seed.2).abs() <= SEED_TOL
            }) {
                continue;
            }
            unique.push(seed);
        }
        unique
    }
}

/// Slab clipping of one line parameter window against the mesh box
/// (already padded by the grid deflection).
fn clip_line_box(line: &Line3, mesh: &ParamMesh, lo: f64, hi: f64) -> Option<(f64, f64)> {
    let origin = line.origin();
    let dir = line.derivative();
    let (mut t0, mut t1) = (lo.min(hi), lo.max(hi));
    for k in 0..3 {
        let o = origin.coords[k];
        let d = dir[k];
        if d.abs() <= 1.0e-14 {
            if o < mesh.min.coords[k] || o > mesh.max.coords[k] {
                return None;
            }
            continue;
        }
        let a = (mesh.min.coords[k] - o) / d;
        let b = (mesh.max.coords[k] - o) / d;
        let (a, b) = if a <= b { (a, b) } else { (b, a) };
        t0 = t0.max(a);
        t1 = t1.min(b);
        if t0 > t1 {
            return None;
        }
    }
    Some((t0, t1))
}

/// Coincidence check of a line against the carrier over the whole
/// window: the reference's twenty-three-segment test projects the
/// endpoints and the interior sample points onto the bounded surface,
/// then checks that the range midpoint lies on the face.
fn line_rides_surface(
    line: &Line3,
    range: (f64, f64),
    tol: f64,
    surface: &Surface,
    window: UvWindow,
    domain: &Domain<'_>,
) -> bool {
    curve_rides_surface(
        &Curve3::Line(line.clone()),
        range,
        tol,
        surface,
        window,
        domain,
    )
}

/// The reference's coincidence test over a general curve window: the
/// twenty-three-segment sample walk projects endpoints and interior
/// points onto the bounded carrier, then checks the range midpoint lies
/// on the face.
fn curve_rides_surface(
    curve: &Curve3,
    range: (f64, f64),
    tol: f64,
    surface: &Surface,
    window: UvWindow,
    domain: &Domain<'_>,
) -> bool {
    let lo = range.0.min(range.1);
    let hi = range.0.max(range.1);
    let span = hi - lo;
    if !(span.is_finite() && span > 1.0e-12) {
        return false;
    }
    const NB_SEG: usize = 23;
    let criteria = tol;
    let mut seed: Option<(f64, f64)> = None;
    let within = |t: f64, seed: &mut Option<(f64, f64)>| -> bool {
        let Ok(p) = curve.point(t) else {
            return false;
        };
        let Some((u, v, d)) = project_window_point(surface, window, *seed, &p, criteria) else {
            return false;
        };
        *seed = Some((u, v));
        d <= criteria
    };
    if !within(lo, &mut seed) || !within(hi, &mut seed) {
        return false;
    }
    let step = span / NB_SEG as f64;
    for i in 1..NB_SEG {
        let t = lo + (i as f64) * step;
        if !within(t, &mut seed) {
            return false;
        }
    }
    let mid = 0.5 * (lo + hi);
    let Ok(p) = curve.point(mid) else {
        return false;
    };
    project_window_point(surface, window, seed, &p, criteria)
        .is_some_and(|(u, v, d)| d <= criteria && domain(u, v))
}

/// Closest point on the bounded carrier: a seeded Newton step when it
/// lands inside the tolerance band, otherwise a bounded window scan and
/// Newton refinement from spread minima.
fn project_window_point(
    surface: &Surface,
    window: UvWindow,
    seed: Option<(f64, f64)>,
    p: &Point3<f64>,
    accept: f64,
) -> Option<(f64, f64, f64)> {
    if let Some(seed) = seed
        && let Some((u, v, d)) = project_point(surface, window, seed, p)
        && d <= accept
    {
        return Some((u, v, d));
    }
    let ((u0, u1), (v0, v1)) = window;
    const GRID: usize = 8;
    let near = match surface {
        Surface::Spline(spline) => spline.samples_near(p).map(|mut samples| {
            samples.retain(|&(u, v, _)| (u0..=u1).contains(&u) && (v0..=v1).contains(&v));
            samples
        }),
        _ => None,
    };
    // Every near patch may lie outside the window.
    let near = near.filter(|samples| !samples.is_empty());
    let even = near.is_none();
    let mut samples = near.unwrap_or_default();
    for i in (0..=GRID).filter(|_| even) {
        let u = u0 + (u1 - u0) * (i as f64) / (GRID as f64);
        for j in 0..=GRID {
            let v = v0 + (v1 - v0) * (j as f64) / (GRID as f64);
            if let Ok(q) = surface.point(u, v) {
                samples.push((u, v, (q - p).norm_squared()));
            }
        }
    }
    samples.sort_by(|a, b| a.2.total_cmp(&b.2));
    let mut best: Option<(f64, f64, f64)> = None;
    let mut chosen: Vec<(f64, f64)> = Vec::new();
    for &(su, sv, _) in &samples {
        let near = chosen.iter().any(|&(cu, cv)| {
            (su - cu).abs() <= 1.0e-3 * (u1 - u0) && (sv - cv).abs() <= 1.0e-3 * (v1 - v0)
        });
        if near {
            continue;
        }
        chosen.push((su, sv));
        if let Some((u, v, d)) = project_point(surface, window, (su, sv), p) {
            if best.is_none_or(|b| d < b.2) {
                best = Some((u, v, d));
            }
            if d <= accept {
                return best;
            }
        }
        if chosen.len() >= 3 {
            break;
        }
    }
    best
}

/// Least-squares Newton projection of a point onto the carrier, started
/// from a mesh parameter seed.
fn project_point(
    surface: &Surface,
    window: UvWindow,
    seed: (f64, f64),
    p: &Point3<f64>,
) -> Option<(f64, f64, f64)> {
    let ((u0, u1), (v0, v1)) = window;
    let mut u = seed.0.clamp(u0, u1);
    let mut v = seed.1.clamp(v0, v1);
    let mut best = (u, v, f64::INFINITY);
    for _ in 0..30 {
        let q = surface.point(u, v).ok()?;
        let r = q - p;
        let dist = r.norm();
        if dist < best.2 {
            best = (u, v, dist);
        }
        if dist <= 1.0e-11 * (1.0 + p.coords.norm()) {
            break;
        }
        let (du, dv) = surface.derivatives(u, v).ok()?;
        let g00 = du.dot(&du);
        let g01 = du.dot(&dv);
        let g11 = dv.dot(&dv);
        let det = g00 * g11 - g01 * g01;
        if det.abs() <= 1.0e-30 {
            break;
        }
        let rhs0 = -du.dot(&r);
        let rhs1 = -dv.dot(&r);
        let step_u = (g11 * rhs0 - g01 * rhs1) / det;
        let step_v = (g00 * rhs1 - g01 * rhs0) / det;
        let mut alpha = 1.0;
        let mut moved = false;
        for _ in 0..8 {
            let nu = (u + alpha * step_u).clamp(u0, u1);
            let nv = (v + alpha * step_v).clamp(v0, v1);
            if let Ok(q2) = surface.point(nu, nv) {
                let d2 = (q2 - p).norm();
                if d2 < dist {
                    let step = (nu - u).abs() + (nv - v).abs();
                    if step > 1.0e-15 * (1.0 + nu.abs() + nv.abs()) {
                        u = nu;
                        v = nv;
                        moved = true;
                    }
                    if d2 < best.2 {
                        best = (nu, nv, d2);
                    }
                    break;
                }
            }
            alpha *= 0.5;
        }
        if !moved {
            break;
        }
    }
    Some(best)
}

/// The exact line/carrier root by Newton on `S(u, v) - (O + t D) = 0`,
/// bounded by the face window and the clipped line parameter interval.
fn solve_line_surface(
    surface: &Surface,
    line: &Line3,
    window: UvWindow,
    w_bound: (f64, f64),
    seed_u: f64,
    seed_v: f64,
    seed_w: f64,
) -> Option<(f64, f64, f64, f64)> {
    let ((u0, u1), (v0, v1)) = window;
    let (w0, w1) = w_bound;
    let origin = line.origin();
    let dir = line.derivative();
    let mut u = seed_u.clamp(u0, u1);
    let mut v = seed_v.clamp(v0, v1);
    let mut w = seed_w.clamp(w0, w1);
    let mut best = (u, v, w, f64::INFINITY);
    for _ in 0..40 {
        let q = surface.point(u, v).ok()?;
        let p = origin + dir * w;
        let r = q - p;
        let dist = r.norm();
        if dist < best.3 {
            best = (u, v, w, dist);
        }
        if dist <= 1.0e-11 * (1.0 + p.coords.norm()) {
            break;
        }
        let (du, dv) = surface.derivatives(u, v).ok()?;
        let jacobian = nalgebra::Matrix3::from_columns(&[du, dv, -dir]);
        let delta = jacobian.lu().solve(&(-r))?;
        if !delta.iter().all(|x| x.is_finite()) || delta.norm() > 1.0e12 {
            break;
        }
        let mut alpha = 1.0;
        let mut moved = false;
        for _ in 0..8 {
            let nu = (u + alpha * delta.x).clamp(u0, u1);
            let nv = (v + alpha * delta.y).clamp(v0, v1);
            let nw = (w + alpha * delta.z).clamp(w0, w1);
            if let Ok(q2) = surface.point(nu, nv) {
                let p2 = origin + dir * nw;
                let r2 = q2 - p2;
                let d2 = r2.norm();
                if d2 < dist {
                    let step = (nu - u).abs() + (nv - v).abs() + (nw - w).abs();
                    if step > 1.0e-15 * (1.0 + nu.abs() + nv.abs() + nw.abs()) {
                        u = nu;
                        v = nv;
                        w = nw;
                        moved = true;
                    }
                    if d2 < best.3 {
                        best = (nu, nv, nw, d2);
                    }
                    break;
                }
            }
            alpha *= 0.5;
        }
        if !moved {
            break;
        }
    }
    Some(best)
}

/// Unclamped barycentric weights of a point in the triangle's plane.
fn triangle_weights(
    p: &Point3<f64>,
    a: &Point3<f64>,
    b: &Point3<f64>,
    c: &Point3<f64>,
) -> Option<(f64, f64, f64)> {
    let n = (b - a).cross(&(c - a));
    let nn = n.norm_squared();
    if nn <= 1.0e-28 {
        return None;
    }
    let wa = (c - b).cross(&(p - b)).dot(&n) / nn;
    let wb = (a - c).cross(&(p - c)).dot(&n) / nn;
    let wc = (b - a).cross(&(p - a)).dot(&n) / nn;
    Some((wa, wb, wc))
}

/// The sight test for a line window vs a plane: the window midpoint's
/// foot must not fall outside the face's domain.
fn sight(line: &Line3, range: (f64, f64), plane: &Plane, domain: &Domain<'_>) -> bool {
    let mid = 0.5 * (range.0 + range.1);
    let local = line.point(mid) - plane.origin();
    domain(local.dot(&plane.u_dir()), local.dot(&plane.v_dir()))
}

/// The sight test for a line window vs a quadric.
fn quadric_sight(quadric: &Quadric, line: &Line3, range: (f64, f64), domain: &Domain<'_>) -> bool {
    let mid = 0.5 * (range.0 + range.1);
    let p = line.point(mid);
    quadric.uv(&p).is_some_and(|(u, v)| domain(u, v))
}

/// The crossing window on the line around a transversal meeting: the
/// parameters whose points sit within `tol` of the surface, capped at the
/// merge scale.
fn crossing_window(t: f64, slope: f64, tol: f64) -> (f64, f64) {
    // A tangential latch (the direction orthogonal to the surface
    // gradient) has no crossing band: the reference's range collapses
    // to the point, which routes the part into the touching arm.
    if slope.abs() <= 1.0e-12 {
        return (t, t);
    }
    let half = (tol / slope.abs()).min(2.0e-6);
    (t - half, t + half)
}

/// Line vs plane (the reference's fast line/plane pass): an in-plane line
/// rides over the whole window (both ends within the band, parallel or
/// not); a transversal line crosses at one parameter with the meeting
/// point inside the domain.
fn line_plane(
    line: &Line3,
    range: (f64, f64),
    tol: f64,
    plane: &Plane,
    domain: &Domain,
) -> Vec<EfPart> {
    let n = plane.normal();
    let d = line.derivative();
    let direc = d.dot(&n);
    let dis = (line.origin() - plane.origin()).dot(&n);
    let at = |t: f64| (dis + direc * (t - 0.0)).abs();
    // Distances at the window ends.
    let d1 = at(range.0);
    let d2 = at(range.1);
    if direc.abs() < TOLANG {
        let s_ok = dis.abs() <= tol && sight(line, range, plane, domain);
        if s_ok {
            return vec![EfPart::Ride { window: range }];
        }
        return Vec::new();
    }
    if d1 <= tol && d2 <= tol && sight(line, range, plane, domain) {
        // Both ends in the band: the window lies in the plane.
        return vec![EfPart::Ride { window: range }];
    }
    let t = -dis / direc;
    if t < range.0 - 1e-12 || t > range.1 + 1e-12 {
        return Vec::new();
    }
    let p = line.point(t);
    let local = p - plane.origin();
    let (u, v) = (local.dot(&plane.u_dir()), local.dot(&plane.v_dir()));
    if !domain(u, v) {
        return Vec::new();
    }
    vec![EfPart::Point {
        t,
        window: crossing_window(t, direc, tol),
    }]
}

/// The quadric carriers wrapped for the distance function.
enum Quadric {
    Cylinder(Cylinder),
    Cone(ocad_geom::Cone),
    Sphere(Sphere),
}

impl Quadric {
    /// The point the surface is placed by.
    fn place(&self) -> Point3<f64> {
        match self {
            Quadric::Cylinder(c) => c.origin(),
            Quadric::Cone(c) => c.apex(),
            Quadric::Sphere(s) => s.center(),
        }
    }

    /// The implicit distance signed value at a point: zero on the
    /// surface.
    fn value(&self, p: &Point3<f64>) -> f64 {
        match self {
            Quadric::Cylinder(c) => {
                let w = p - c.origin();
                let axial = w.dot(&c.axis());
                let radial = w - axial * c.axis();
                radial.norm() - c.radius()
            }
            Quadric::Cone(c) => {
                let w = p - c.apex();
                let axial = w.dot(&c.axis());
                let radial = (w - axial * c.axis()).norm();
                radial - axial * c.semi_angle().tan()
            }
            Quadric::Sphere(s) => (p - s.center()).norm() - s.radius(),
        }
    }

    /// The surface point's parameters.
    fn uv(&self, p: &Point3<f64>) -> Option<(f64, f64)> {
        match self {
            Quadric::Cylinder(c) => {
                let w = p - c.origin();
                let v = w.dot(&c.axis());
                let radial = w - v * c.axis();
                let u = radial
                    .dot(&c.y_dir())
                    .atan2(radial.dot(&c.x_dir()))
                    .rem_euclid(std::f64::consts::TAU);
                Some((u, v))
            }
            Quadric::Cone(c) => {
                let w = p - c.apex();
                let v = w.dot(&c.axis());
                let radial = w - v * c.axis();
                let u = radial
                    .dot(&c.y_dir())
                    .atan2(radial.dot(&c.x_dir()))
                    .rem_euclid(std::f64::consts::TAU);
                Some((u, v))
            }
            Quadric::Sphere(s) => {
                let w = p - s.center();
                let longitude = w.dot(&s.y_dir()).atan2(w.dot(&s.x_dir()));
                let latitude = w
                    .dot(&s.z_dir())
                    .atan2(w.dot(&s.x_dir()).hypot(w.dot(&s.y_dir())));
                Some((longitude.rem_euclid(std::f64::consts::TAU), latitude))
            }
        }
    }
}

/// Line vs a quadric wall: riding when the whole window sits on the
/// surface (the carrier line's every point within the band), otherwise
/// the exact roots of the distance function inside the window and
/// domain. The line's squared distance to a cylinder, cone, or sphere
/// wall is a quadratic in the line parameter, so the roots (a tangency
/// being its double root) come out exactly — the reference bean pass's
/// own coefficient analysis on these carriers.
fn line_quadric(
    line: &Line3,
    range: (f64, f64),
    tol: f64,
    quadric: &Quadric,
    domain: &Domain,
) -> Vec<EfPart> {
    let d = line.derivative();
    let span = range.1 - range.0;
    let whole_on = [0.0, 0.25, 0.5, 0.75, 1.0]
        .iter()
        .all(|&frac| quadric.value(&line.point(range.0 + frac * span)).abs() <= tol)
        && quadric_sight(quadric, line, range, domain);
    if whole_on {
        return vec![EfPart::Ride { window: range }];
    }
    // The quadratic distance coefficients per carrier: f(t) = A t² + B t + C.
    let (a, b, c) = match quadric {
        Quadric::Cylinder(cy) => {
            let axis = cy.axis();
            let w = line.origin() - cy.origin();
            let wp = w - axis * w.dot(&axis);
            let dp = d - axis * d.dot(&axis);
            (
                dp.dot(&dp),
                2.0 * wp.dot(&dp),
                wp.dot(&wp) - cy.radius() * cy.radius(),
            )
        }
        Quadric::Cone(k) => {
            let axis = k.axis();
            let tan = k.semi_angle().tan();
            let w = line.origin() - k.apex();
            let wp = w - axis * w.dot(&axis);
            let dp = d - axis * d.dot(&axis);
            let z0 = w.dot(&axis);
            let z1 = d.dot(&axis);
            (
                dp.dot(&dp) - tan * tan * z1 * z1,
                2.0 * (wp.dot(&dp) - tan * tan * z0 * z1),
                wp.dot(&wp) - tan * tan * z0 * z0,
            )
        }
        Quadric::Sphere(s) => {
            let w = line.origin() - s.center();
            (
                d.dot(&d),
                2.0 * w.dot(&d),
                w.dot(&w) - s.radius() * s.radius(),
            )
        }
    };
    // The roots in the window; a near-zero discriminant is the tangency
    // (one double root), a degenerate leading coefficient degrades to
    // the linear root.
    let scale = a.abs().max(b.abs()).max(c.abs()).max(1.0);
    let disc = b * b - 4.0 * a * c;
    // The tangency band: the tolerance-derived width, plus the double
    // precision noise of the discriminant itself (the coefficients carry
    // rounding from the same world distances, so a true tangency's disc
    // sits at a few ulps of b², far below any tolerance scale — the
    // reference's own exact root work on these carriers).
    let band = (8.0 * f64::EPSILON * b.abs() * b.abs())
        .max(8.0 * f64::EPSILON * (4.0 * a * c).abs())
        .max(4.0 * a.abs() * 2.0 * tol * (2.0 * tol + tol));
    // Far from the origin the rounding of the coordinates alone opens the one
    // meeting into two, as far apart as its root.
    let middle = line.point(-b / (2.0 * a));
    let rounding = 8.0 * f64::EPSILON * (middle.coords.norm() + quadric.place().coords.norm());
    let touches = || quadric.value(&middle).abs() <= rounding;
    let roots: Vec<f64> = if a.abs() <= 1.0e-14 * scale {
        if b.abs() <= 1.0e-14 * scale {
            Vec::new()
        } else {
            vec![-c / b]
        }
    } else if disc.abs() <= band || touches() {
        vec![-b / (2.0 * a)]
    } else if disc < 0.0 {
        Vec::new()
    } else {
        let sq = disc.sqrt();
        vec![(-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a)]
    };
    let mut out = Vec::new();
    for t in roots {
        if t < range.0 - 1.0e-12 || t > range.1 + 1.0e-12 {
            continue;
        }
        let p = line.point(t);
        if let Some((u, v)) = quadric.uv(&p)
            && domain(u, v)
        {
            let slope = (d.dot(&surface_gradient(quadric, &p))).abs();
            out.push(EfPart::Point {
                t,
                window: crossing_window(t, slope, tol),
            });
        }
    }
    out
}

/// The surface gradient at a point (for the crossing window's slope).
fn surface_gradient(quadric: &Quadric, p: &Point3<f64>) -> Vector3<f64> {
    match quadric {
        Quadric::Cylinder(c) => {
            let w = p - c.origin();
            let axial = w.dot(&c.axis());
            let radial = w - axial * c.axis();
            if radial.norm() > 1e-12 {
                radial / radial.norm()
            } else {
                c.x_dir()
            }
        }
        Quadric::Cone(c) => {
            let w = p - c.apex();
            let axial = w.dot(&c.axis());
            let radial = w - axial * c.axis();
            let rn = radial.norm();
            if rn > 1e-12 {
                radial / rn - c.axis() * c.semi_angle().tan()
            } else {
                c.x_dir()
            }
        }
        Quadric::Sphere(s) => {
            let w = p - s.center();
            if w.norm() > 1e-12 {
                w / w.norm()
            } else {
                s.x_dir()
            }
        }
    }
}

/// The torus implicit squared-tube value and outward gradient.
fn torus_value_gradient(torus: &ocad_geom::Torus, p: &Point3<f64>) -> (f64, Vector3<f64>) {
    let d = p - torus.center();
    let x = d.dot(&torus.x_dir());
    let y = d.dot(&torus.y_dir());
    let z = d.dot(&torus.z_dir());
    let rho = x.hypot(y);
    let dr = rho - torus.major_radius();
    let value = dr * dr + z * z - torus.minor_radius() * torus.minor_radius();
    let radial = if rho > 1.0e-14 {
        (x * torus.x_dir() + y * torus.y_dir()) / rho
    } else {
        torus.x_dir()
    };
    let grad = radial * dr + torus.z_dir() * z;
    (value, grad)
}

/// Line vs torus: the quartic of the line parameter substituted into the
/// torus implicit (the same reduced quartic the solid classifier uses);
/// crossing points inside the window and face domain become point parts.
fn line_torus(
    line: &Line3,
    range: (f64, f64),
    tol: f64,
    torus: &ocad_geom::Torus,
    domain: &Domain,
) -> Vec<EfPart> {
    let o = line.origin() - torus.center();
    let dir = line.derivative();
    let xdir = torus.x_dir();
    let ydir = torus.y_dir();
    let zdir = torus.z_dir();
    let (ox, oy, oz) = (o.dot(&xdir), o.dot(&ydir), o.dot(&zdir));
    let (dx, dy, dz) = (dir.dot(&xdir), dir.dot(&ydir), dir.dot(&zdir));
    let major = torus.major_radius();
    let minor = torus.minor_radius();
    let q2 = dir.norm_squared();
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
    let sol =
        ocad_math::direct_polynomial_roots::DirectPolynomialRoots::quartic(f4, f3, f2, f1, f0);
    if !sol.is_done() || sol.infinite_roots() {
        return Vec::new();
    }
    let mut roots: Vec<f64> = sol.roots().to_vec();
    roots.sort_by(f64::total_cmp);
    roots.dedup_by(|a, b| (*a - *b).abs() <= 1.0e-7);
    let surface = Surface::Torus(torus.clone());
    let mut out = Vec::new();
    for t in roots {
        if t < range.0 - 1.0e-12 || t > range.1 + 1.0e-12 {
            continue;
        }
        let p = line.point(t);
        let Ok((u, v)) = crate::domain::surface_to_uv(&surface, p) else {
            continue;
        };
        if !domain(u, v) {
            continue;
        }
        let (_, grad) = torus_value_gradient(torus, &p);
        let slope = dir.dot(&grad).abs();
        out.push(EfPart::Point {
            t,
            window: crossing_window(t, slope, tol),
        });
    }
    out
}

/// `f` at `steps` even steps over `range`, and where it turns back between
/// them having passed zero by more than `band`: two roots within one step
/// change no sign from sample to sample.
fn samples_with_turns(
    f: impl Fn(f64) -> f64,
    range: (f64, f64),
    steps: usize,
    band: f64,
) -> Vec<(f64, f64)> {
    let span = range.1 - range.0;
    let even: Vec<(f64, f64)> = (0..=steps)
        .map(|i| range.0 + span * i as f64 / steps as f64)
        .map(|t| (t, f(t)))
        .collect();
    let mut out = Vec::with_capacity(even.len());
    for (i, &(t, v)) in even.iter().enumerate() {
        let (before, after) = (even[i.saturating_sub(1)], even[(i + 1).min(steps)]);
        let side = v.signum();
        let nearest = v != 0.0
            && [before, after]
                .iter()
                .all(|near| near.1 * side > 0.0 && near.1.abs() >= v.abs());
        let turn = nearest
            .then(|| least(|t| side * f(t), before.0, after.0))
            .filter(|&(_, least)| least < -band)
            .map(|(at, least)| (at, side * least));
        out.extend(turn.filter(|turn| turn.0 < t));
        out.push((t, v));
        out.extend(turn.filter(|turn| turn.0 > t));
    }
    out
}

/// Where the slope of `f` changes sign in the range, if it does. Rounding hides
/// how low a least value is for a long way around it, but not which way `f`
/// runs on either side.
fn turning_point(f: impl Fn(f64) -> f64, (mut lo, mut hi): (f64, f64)) -> Option<f64> {
    let step = 1.0e-3 * (hi - lo);
    let rise = |t: f64| f(t + step) - f(t - step);
    (lo, hi) = (lo + step, hi - step);
    let falls = rise(lo) < 0.0;
    if falls == (rise(hi) < 0.0) {
        return None;
    }
    for _ in 0..60 {
        let middle = 0.5 * (lo + hi);
        if (rise(middle) < 0.0) == falls {
            lo = middle;
        } else {
            hi = middle;
        }
    }
    Some(0.5 * (lo + hi))
}

/// Where `f` is least between `lo` and `hi`, by golden section, and its value
/// there.
fn least(f: impl Fn(f64) -> f64, mut lo: f64, mut hi: f64) -> (f64, f64) {
    const PHI: f64 = 0.618_033_988_749_894_9;
    const STEPS: usize = 40;
    let (mut m1, mut m2) = (hi - PHI * (hi - lo), lo + PHI * (hi - lo));
    let (mut f1, mut f2) = (f(m1), f(m2));
    for _ in 0..STEPS {
        if f1 < f2 {
            hi = m2;
            (m2, f2) = (m1, f1);
            m1 = hi - PHI * (hi - lo);
            f1 = f(m1);
        } else {
            lo = m1;
            (m1, f1) = (m2, f2);
            m2 = lo + PHI * (hi - lo);
            f2 = f(m2);
        }
    }
    if f1 < f2 { (m1, f1) } else { (m2, f2) }
}

/// Circle vs torus: sample the circle parameter over the window, bracket
/// sign changes of the torus implicit and refine each root by bisection;
/// a sample whose value sits inside the tolerance band reports a tangent
/// contact.
fn circle_torus(
    circle: &Circle3,
    range: (f64, f64),
    tol: f64,
    torus: &ocad_geom::Torus,
    domain: &Domain,
) -> Vec<EfPart> {
    let surface = Surface::Torus(torus.clone());
    const STEPS: usize = 256;
    let value = |t: f64| -> f64 { torus_value_gradient(torus, &circle.point(t)).0 };
    let mut roots: Vec<(f64, bool)> = Vec::new();
    let band = 4.0 * torus.minor_radius().max(1.0) * tol;
    let samples = samples_with_turns(value, range, STEPS, band);
    for pair in samples.windows(2) {
        let ((prev_t, prev_v), (t, v)) = (pair[0], pair[1]);
        if prev_v.abs() <= band && prev_v * v <= 0.0 {
            roots.push((prev_t, true));
        } else if prev_v * v < 0.0 {
            let (mut a, mut b) = (prev_t, t);
            let (mut va, mut vb) = (prev_v, v);
            for _ in 0..80 {
                let m = 0.5 * (a + b);
                let vm = value(m);
                if vm == 0.0 {
                    a = m;
                    b = m;
                    break;
                }
                if (va < 0.0) == (vm < 0.0) {
                    a = m;
                    va = vm;
                } else {
                    b = m;
                    vb = vm;
                }
            }
            let _ = vb;
            roots.push((0.5 * (a + b), false));
        }
    }
    let mut out = Vec::new();
    for (t, _) in roots {
        let p = circle.point(t);
        let Ok((u, v)) = crate::domain::surface_to_uv(&surface, p) else {
            continue;
        };
        if !domain(u, v) {
            continue;
        }
        let (_, grad) = torus_value_gradient(torus, &p);
        let slope = circle.derivative(t).dot(&grad).abs();
        out.push(EfPart::Point {
            t,
            window: crossing_window(t, slope, tol),
        });
    }
    out
}

/// Circle vs plane: coplanar rides over the whole window, otherwise the
/// crossing points with the plane (the plane's line vs the circle).
fn circle_plane(
    circle: &Circle3,
    range: (f64, f64),
    tol: f64,
    plane: &Plane,
    domain: &Domain,
) -> Vec<EfPart> {
    let n = plane.normal();
    let h = circle.center() - plane.origin();
    let circle_normal = circle.normal();
    // Coplanar means the circle's own plane coincides with the face
    // plane (center in the plane, normals parallel); endpoints touching
    // the plane say nothing about the carrier.
    let parallel = (circle_normal.dot(&n)).abs() > 1.0 - 1e-9;
    // Coplanar means the circle's own plane coincides with the face
    // plane: the in-plane offset of the centers plays no role.
    if parallel && h.dot(&n).abs() <= tol {
        // Coplanar: the in-domain arc runs become the parts (the
        // reference's bean ranges over the face polygon; a window wholly
        // inside rides, partial windows turn into vertex-arm material at
        // their run midpoints).
        const STEPS: usize = 128;
        let span = range.1 - range.0;
        let mut runs: Vec<(f64, f64)> = Vec::new();
        let mut run_start: Option<f64> = None;
        for i in 0..=STEPS {
            let t = range.0 + span * (i as f64) / STEPS as f64;
            let local = circle.point(t) - plane.origin();
            let seen = domain(local.dot(&plane.u_dir()), local.dot(&plane.v_dir()));
            match (seen, run_start) {
                (true, None) => run_start = Some(t),
                (false, Some(s)) => {
                    runs.push((s, t));
                    run_start = None;
                }
                _ => {}
            }
        }
        if let Some(s) = run_start {
            runs.push((s, range.1));
        }
        let mut out = Vec::new();
        for (s, e) in runs {
            if e - s <= 0.0 {
                continue;
            }
            if (s - range.0).abs() < 1e-9 && (e - range.1).abs() < 1e-9 {
                out.push(EfPart::Ride { window: range });
            } else {
                let mid = 0.5 * (s + e);
                out.push(EfPart::Point {
                    t: mid,
                    window: (s, e),
                });
            }
        }
        return out;
    }
    let mut out = Vec::new();
    for t in circle_plane_roots(circle, range, plane, tol) {
        let p = circle.point(t);
        let local = p - plane.origin();
        let (u, v) = (local.dot(&plane.u_dir()), local.dot(&plane.v_dir()));
        if !domain(u, v) {
            continue;
        }
        let tangent = circle.derivative(t).normalize();
        let slope = tangent.dot(&n);
        out.push(EfPart::Point {
            t,
            window: crossing_window(t, slope, tol),
        });
    }
    out
}

/// The circle's parameters where it meets the plane (up to two).
fn circle_plane_roots(circle: &Circle3, range: (f64, f64), plane: &Plane, tol: f64) -> Vec<f64> {
    // Signed plane distance along the circle is offset + amp*cos(t - phi);
    // solving it in closed form keeps the two closely spaced crossings of
    // a near-tangent plane that a sampled sign scan would step over.
    let n = plane.normal();
    let offset = (circle.center() - plane.origin()).dot(&n);
    let a = circle.x_dir().dot(&n);
    let b = circle.y_dir().dot(&n);
    let amp = circle.radius() * a.hypot(b);
    if amp <= 1.0e-15 {
        return Vec::new();
    }
    let rhs = -offset / amp;
    if (rhs.abs() - 1.0).max(0.0) * amp > tol {
        return Vec::new();
    }
    let clamped = rhs.clamp(-1.0, 1.0);
    let phi = ocad_math::deterministic::atan2(b, a);
    // At a tangency rounding alone would open the one meeting into two, as
    // far apart as the root of the rounding.
    let rounding = 8.0
        * f64::EPSILON
        * (circle.center().coords.norm() + plane.origin().coords.norm() + circle.radius());
    let delta = if (1.0 - clamped.abs()) * amp <= rounding {
        if clamped > 0.0 {
            0.0
        } else {
            std::f64::consts::PI
        }
    } else {
        ocad_math::deterministic::acos(clamped)
    };
    let tau = std::f64::consts::TAU;
    let span = range.1 - range.0;
    let mut roots = Vec::new();
    for angle in [phi + delta, phi - delta] {
        let base = angle.rem_euclid(tau);
        let k_first = ((range.0 - base) / tau).floor() as i64;
        let k_last = ((range.1 - base) / tau).ceil() as i64;
        for k in k_first..=k_last {
            let t = base + k as f64 * tau;
            if t >= range.0 - 1.0e-12 && t <= range.1 + 1.0e-12 {
                roots.push(t.clamp(range.0, range.1));
            }
        }
    }
    roots.sort_by(|a, b| a.total_cmp(b));
    roots.dedup_by(|a, b| (*a - *b).abs() < 1.0e-9);
    // A full-turn window's end coincides with its start: the wrap root is
    // the same physical meeting.
    if roots.len() > 1 && span > tau - 1.0e-9 {
        roots.retain(|t| range.1 - *t > 1.0e-9);
    }
    roots
}

/// Circle vs a quadric wall: riding when the whole window sits on the
/// surface, else the sampled transversal roots inside the domain.
fn circle_quadric(
    circle: &Circle3,
    range: (f64, f64),
    tol: f64,
    quadric: &Quadric,
    domain: &Domain,
) -> Vec<EfPart> {
    let mid = 0.5 * (range.0 + range.1);
    let mid_p = circle.point(mid);
    let whole_on = quadric.value(&circle.point(range.0)).abs() <= tol
        && quadric.value(&circle.point(range.1)).abs() <= tol
        && quadric.value(&mid_p).abs() <= tol
        && quadric.uv(&mid_p).is_some_and(|(u, v)| domain(u, v));
    if whole_on {
        return vec![EfPart::Ride { window: range }];
    }
    let f = |t: f64| quadric.value(&circle.point(t));
    let mut out = Vec::new();
    const STEPS: usize = 128;
    let samples = samples_with_turns(f, range, STEPS, tol);
    let span = range.1 - range.0;
    let crossing = |mut lo: f64, mut hi: f64| {
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if f(lo) * f(mid) <= 0.0 {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        0.5 * (lo + hi)
    };
    let mut met = |t: f64| {
        let p = circle.point(t);
        if quadric.uv(&p).is_some_and(|(u, v)| domain(u, v)) {
            let slope = circle.derivative(t).dot(&surface_gradient(quadric, &p));
            out.push(EfPart::Point {
                t,
                window: crossing_window(t, slope.abs(), tol),
            });
        }
    };
    let mut k = 0;
    while k + 1 < samples.len() {
        let (t, v) = samples[k];
        let near = samples[k..].iter().take_while(|s| s.1.abs() <= tol).count();
        if near == 0 {
            let (next, w) = samples[k + 1];
            if v * w < 0.0 && w.abs() > tol {
                met(crossing(t, next));
            }
            k += 1;
            continue;
        }
        // Where the circle runs all but along the surface, it is near it for
        // far longer than any tolerance around the place it crosses.
        let before = k.checked_sub(1).map(|k| samples[k]);
        match (before, samples.get(k + near)) {
            (Some(before), Some(after)) if before.1 * after.1 < 0.0 => {
                met(crossing(before.0, after.0));
            }
            _ => {
                met(t);
                let from = k.saturating_sub(1);
                let to = (k + near + 1).min(samples.len());
                for pair in samples[from..to].windows(2) {
                    if pair[0].1 * pair[1].1 < 0.0 {
                        met(crossing(pair[0].0, pair[1].0));
                    }
                }
            }
        }
        k += near;
    }
    // Tangential contacts touch zero without a sign change: refine every
    // local minimum of |f| and keep touches within the tolerance band
    // (the reference's curve/face extremum sweep finds these contacts).
    let refine_min = |a: f64, b: f64| -> (f64, f64) {
        let phi = 0.618_033_988_749_894_9;
        let mut lo = a;
        let mut hi = b;
        let mut m1 = hi - phi * (hi - lo);
        let mut m2 = lo + phi * (hi - lo);
        let mut f1 = f(m1).abs();
        let mut f2 = f(m2).abs();
        for _ in 0..80 {
            if hi - lo <= 1.0e-14 * span.max(1.0) {
                break;
            }
            if f1 < f2 {
                hi = m2;
                m2 = m1;
                f2 = f1;
                m1 = hi - phi * (hi - lo);
                f1 = f(m1).abs();
            } else {
                lo = m1;
                m1 = m2;
                f1 = f2;
                m2 = lo + phi * (hi - lo);
                f2 = f(m2).abs();
            }
        }
        let t = 0.5 * (lo + hi);
        (t, f(t).abs())
    };
    for i in 1..samples.len().saturating_sub(1) {
        let (_, vi) = samples[i];
        let vi = vi.abs();
        if vi > samples[i - 1].1.abs() || vi > samples[i + 1].1.abs() {
            continue;
        }
        let around = (samples[i - 1].0, samples[i + 1].0);
        let (mut tm, mut fm) = refine_min(around.0, around.1);
        if let Some(turn) = turning_point(f, around) {
            let there = f(turn).abs();
            if there <= tol {
                (tm, fm) = (turn, there);
            }
        }
        if fm > tol {
            continue;
        }
        if out
            .iter()
            .any(|part| matches!(part, EfPart::Point { t, .. } if (t - tm).abs() <= 1.0e-9 * span.max(1.0)))
        {
            continue;
        }
        let p = circle.point(tm);
        if let Some((u, v2)) = quadric.uv(&p) {
            if domain(u, v2) {
                let tangent = circle.derivative(tm);
                let slope = tangent.dot(&surface_gradient(quadric, &p)).abs();
                out.push(EfPart::Point {
                    t: tm,
                    window: crossing_window(tm, slope, tol),
                });
            }
        }
    }
    out
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::vector;

    const ORIGIN: Point3<f64> = Point3::new(0.0, 0.0, 0.0);

    fn plane_xy() -> Plane {
        Plane::try_new(ORIGIN, vector![1.0, 0.0, 0.0], vector![0.0, 1.0, 0.0]).unwrap()
    }

    fn inside_all(_: f64, _: f64) -> bool {
        true
    }

    fn inside_none(_: f64, _: f64) -> bool {
        false
    }

    #[test]
    fn a_line_touches_a_far_cylinder_once() {
        // A turned frame, so that every coordinate is rounded.
        let turn = nalgebra::Rotation3::from_euler_angles(0.4, 0.7, 0.3);
        let [x, y, z] = [Vector3::x(), Vector3::y(), Vector3::z()].map(|axis| turn * axis);
        let radius = 5.9;
        for k in 0..20 {
            let origin = Point3::new(-76609.3 + f64::from(k), -40985.7, 130388.1);
            let wall = Cylinder::try_new(origin, z, x, y, radius).unwrap();
            let from = origin + x * radius - y * 9.0 + z * 3.0;
            let parts = line_quadric(
                &Line3::try_new(from, y).unwrap(),
                (0.0, 20.0),
                2.0e-9,
                &Quadric::Cylinder(wall),
                &inside_all,
            );
            let [EfPart::Point { t, .. }] = parts[..] else {
                panic!("{k}: {parts:?}");
            };
            assert!((t - 9.0).abs() < 1.0e-8, "{k}: {t}");
        }
    }

    #[test]
    fn a_circle_touches_a_ball_inside_it_once() {
        for (radius, inner) in [
            (7.378_302_832_393_317_5, 6.467_569_810_377_453),
            (9.404_228_208_994_128, 5.500_813_617_437_609),
            (3.3, 3.2),
        ] {
            let circle = Circle3::try_new(ORIGIN, Vector3::x(), Vector3::y(), radius).unwrap();
            let middle = ORIGIN + Vector3::x() * (radius - inner);
            let [x, y, z] = [Vector3::x(), Vector3::y(), Vector3::z()];
            let ball = Sphere::try_new(middle, x, y, z, inner).unwrap();
            let half = std::f64::consts::FRAC_PI_2;
            let quadric = Quadric::Sphere(ball);
            let parts = circle_quadric(&circle, (-half, half), 1.0e-7, &quadric, &inside_all);
            let [EfPart::Point { t, .. }] = parts[..] else {
                panic!("{radius}: {parts:?}");
            };
            assert!(t.abs() < 1.0e-9, "{radius}: {t}");
        }
    }

    #[test]
    fn a_circle_barely_into_a_cylinder_crosses_it_twice() {
        let circle = Circle3::try_new(ORIGIN, Vector3::x(), Vector3::y(), 1.0).unwrap();
        for reach in [1.0e-6, 1.0e-4, 1.0e-2] {
            let at = vector![0.6, 0.8, 0.0] * (2.0 - reach);
            let wall = ocad_geom::Cylinder::try_new(
                ORIGIN + at,
                Vector3::z(),
                Vector3::x(),
                Vector3::y(),
                1.0,
            )
            .unwrap();
            let half = (1.0 - 0.5 * reach).acos();
            let middle = 0.8_f64.atan2(0.6);
            for range in [(0.0, 6.2), (-1.5, 3.1), (middle - 0.01 - half, 4.0)] {
                let quadric = Quadric::Cylinder(wall.clone());
                let mut found: Vec<f64> =
                    circle_quadric(&circle, range, 2.0e-9, &quadric, &inside_all)
                        .iter()
                        .map(|part| match part {
                            EfPart::Point { t, .. } => *t,
                            EfPart::Ride { .. } => f64::NAN,
                        })
                        .collect();
                found.sort_by(f64::total_cmp);
                assert_eq!(found.len(), 2, "{reach} {range:?}: {found:?}");
                assert!((found[0] - (middle - half)).abs() < 1.0e-8, "{found:?}");
                assert!((found[1] - (middle + half)).abs() < 1.0e-8, "{found:?}");
            }
        }
    }

    #[test]
    fn line_in_plane_rides_the_whole_window() {
        let line = Line3::try_new(ORIGIN, vector![1.0, 0.0, 0.0]).unwrap();
        let parts = line_plane(&line, (0.0, 1.0), 2.0e-9, &plane_xy(), &inside_all);
        assert_eq!(parts, vec![EfPart::Ride { window: (0.0, 1.0) }]);
    }

    #[test]
    fn parallel_out_of_plane_line_has_no_parts() {
        let line = Line3::try_new(Point3::new(0.0, 0.0, 1.0), vector![1.0, 0.0, 0.0]).unwrap();
        let parts = line_plane(&line, (0.0, 1.0), 2.0e-9, &plane_xy(), &inside_all);
        assert!(parts.is_empty());
    }

    #[test]
    fn crossing_line_gets_one_point_inside_the_domain() {
        let line = Line3::try_new(Point3::new(0.5, 0.5, -1.0), vector![0.0, 0.0, 1.0]).unwrap();
        let parts = line_plane(&line, (0.0, 2.0), 2.0e-9, &plane_xy(), &inside_all);
        assert_eq!(parts.len(), 1);
        let EfPart::Point { t, .. } = parts[0] else {
            panic!("expected a crossing");
        };
        assert!((t - 1.0).abs() < 1e-9);
    }

    #[test]
    fn crossing_outside_the_domain_is_dropped() {
        let line = Line3::try_new(Point3::new(0.5, 0.5, -1.0), vector![0.0, 0.0, 1.0]).unwrap();
        let parts = line_plane(&line, (0.0, 2.0), 2.0e-9, &plane_xy(), &inside_none);
        assert!(parts.is_empty());
    }

    #[test]
    fn line_on_cylinder_wall_rides() {
        let cyl = Cylinder::try_new(
            ORIGIN,
            vector![0.0, 0.0, 1.0],
            vector![1.0, 0.0, 0.0],
            vector![0.0, 1.0, 0.0],
            1.0,
        )
        .unwrap();
        // A seam-parallel line at radius 1.
        let line = Line3::try_new(Point3::new(1.0, 0.0, 0.0), vector![0.0, 0.0, 1.0]).unwrap();
        let parts = line_quadric(
            &line,
            (0.0, 2.0),
            2.0e-9,
            &Quadric::Cylinder(cyl),
            &inside_all,
        );
        assert_eq!(parts, vec![EfPart::Ride { window: (0.0, 2.0) }]);
    }

    #[test]
    fn line_crossing_cylinder_wall_gets_two_roots() {
        let cyl = Cylinder::try_new(
            ORIGIN,
            vector![0.0, 0.0, 1.0],
            vector![1.0, 0.0, 0.0],
            vector![0.0, 1.0, 0.0],
            1.0,
        )
        .unwrap();
        let line = Line3::try_new(Point3::new(-2.0, 0.5, 1.0), vector![1.0, 0.0, 0.0]).unwrap();
        let parts = line_quadric(
            &line,
            (0.0, 4.0),
            2.0e-9,
            &Quadric::Cylinder(cyl),
            &inside_all,
        );
        assert_eq!(parts.len(), 2);
    }

    #[test]
    fn coplanar_circle_rides_the_window() {
        let circle =
            Circle3::try_new(ORIGIN, vector![1.0, 0.0, 0.0], vector![0.0, 1.0, 0.0], 1.0).unwrap();
        let tau = std::f64::consts::TAU;
        let parts = circle_plane(&circle, (0.0, tau), 2.0e-9, &plane_xy(), &inside_all);
        assert_eq!(parts, vec![EfPart::Ride { window: (0.0, tau) }]);
    }

    #[test]
    fn circle_crossing_a_perpendicular_plane_gets_two_points() {
        let circle =
            Circle3::try_new(ORIGIN, vector![1.0, 0.0, 0.0], vector![0.0, 1.0, 0.0], 1.0).unwrap();
        let plane_xz =
            Plane::try_new(ORIGIN, vector![1.0, 0.0, 0.0], vector![0.0, 0.0, 1.0]).unwrap();
        let tau = std::f64::consts::TAU;
        let parts = circle_plane(&circle, (0.0, tau), 2.0e-9, &plane_xz, &inside_all);
        assert_eq!(parts.len(), 2);
    }

    #[test]
    fn line_through_sphere_gets_two_roots() {
        let sph = ocad_geom::Sphere::try_new(
            ORIGIN,
            vector![1.0, 0.0, 0.0],
            vector![0.0, 1.0, 0.0],
            vector![0.0, 0.0, 1.0],
            1.0,
        )
        .unwrap();
        let line = Line3::try_new(Point3::new(-2.0, 0.0, 0.0), vector![1.0, 0.0, 0.0]).unwrap();
        let parts = line_quadric(
            &line,
            (0.0, 4.0),
            2.0e-9,
            &Quadric::Sphere(sph),
            &inside_all,
        );
        assert_eq!(parts.len(), 2);
    }

    #[test]
    fn edge_face_parts_dispatches_line_plane() {
        let curve = Curve3::Line(Line3::try_new(ORIGIN, vector![1.0, 0.0, 0.0]).unwrap());
        let parts = edge_face_parts(
            &curve,
            (0.0, 1.0),
            2.0e-9,
            &Surface::Plane(plane_xy()),
            &inside_all,
        );
        assert_eq!(parts.len(), 1);
    }

    fn bilinear_xy_plane() -> Surface {
        let controls = vec![
            nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
            nalgebra::Vector4::new(1.0, 0.0, 0.0, 1.0),
            nalgebra::Vector4::new(0.0, 1.0, 0.0, 1.0),
            nalgebra::Vector4::new(1.0, 1.0, 0.0, 1.0),
        ];
        let spline = ocad_geom::BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        Surface::Spline(spline)
    }

    #[test]
    fn line_lying_on_a_bilinear_spline_rides_through_coincidence() {
        let dir = vector![1.0, 1.0, 0.0].normalize();
        let line = Line3::try_new(Point3::new(0.1, 0.1, 0.0), dir).unwrap();
        let range = (0.0, (0.5_f64).hypot(0.5));
        let parts = edge_face_parts_in(
            &Curve3::Line(line),
            range,
            2.0e-9,
            &bilinear_xy_plane(),
            Some(((0.0, 1.0), (0.0, 1.0))),
            &inside_all,
        );
        assert_eq!(parts, vec![EfPart::Ride { window: range }]);
    }

    #[test]
    fn line_crossing_a_bilinear_spline_finds_the_root() {
        let line = Line3::try_new(Point3::new(0.25, 0.75, -1.0), vector![0.0, 0.0, 1.0]).unwrap();
        let parts = edge_face_parts_in(
            &Curve3::Line(line),
            (0.0, 2.0),
            2.0e-9,
            &bilinear_xy_plane(),
            Some(((0.0, 1.0), (0.0, 1.0))),
            &inside_all,
        );
        assert_eq!(parts.len(), 1);
        let EfPart::Point { t, .. } = parts[0] else {
            panic!("expected one crossing");
        };
        assert!((t - 1.0).abs() < 1.0e-9, "t = {t}");
    }

    #[test]
    fn spline_curve_lying_on_a_spline_face_rides_through_coincidence() {
        let spline = ocad_geom::BSplineCurve::try_new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![
                nalgebra::Vector4::new(0.1, 0.1, 0.0, 1.0),
                nalgebra::Vector4::new(0.6, 0.6, 0.0, 1.0),
            ],
        )
        .unwrap();
        let parts = edge_face_parts_in(
            &Curve3::Spline(spline),
            (0.0, 1.0),
            2.0e-9,
            &bilinear_xy_plane(),
            Some(((0.0, 1.0), (0.0, 1.0))),
            &inside_all,
        );
        assert_eq!(parts, vec![EfPart::Ride { window: (0.0, 1.0) }]);
    }

    #[test]
    fn a_curve_that_passes_a_seam_before_it_enters_a_ball_is_found() {
        let (x, y, z) = (Vector3::x(), Vector3::y(), Vector3::z());
        let ball = Surface::Sphere(Sphere::try_new(Point3::origin(), x, y, z, 1.0).unwrap());
        // It draws in from radius 1.2 to 0.8 while it turns past the seam.
        for turn in [1.0, -1.0] {
            let points: Vec<nalgebra::Vector4<f64>> = (0..=32)
                .map(|k| f64::from(k) / 32.0)
                .map(|s| {
                    let (sin, cos) = (turn * (s - 0.25)).sin_cos();
                    let r = 1.2 - 0.4 * s;
                    nalgebra::Vector4::new(r * cos, r * sin, 0.0, 1.0)
                })
                .collect();
            let curve = ocad_geom::interpolate::interpolate_curve(&points, (0.0, 1.0)).unwrap();
            let curve = Curve3::Spline(curve);
            let parts = edge_face_parts(&curve, (0.0, 1.0), 2.0e-7, &ball, &inside_all);
            let [EfPart::Point { t, .. }] = parts[..] else {
                panic!("one crossing, not {parts:?}");
            };
            assert!((curve.point(t).unwrap().coords.norm() - 1.0).abs() < 1.0e-12);
        }
    }
}
