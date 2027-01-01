//! Face-face surface-surface intersection, closed-form slice (TS-19, G-10).
//!
//! Dispatch is by analytic surface kind, in the shape of the reference
//! pipeline recorded in docs/tech-selection.md (the reference's
//! implicit-implicit patch intersection + its quadric-quadric solver,
//! SolveSpace's exact-case ladder): exact
//! results first, and every configuration the closed form cannot express is
//! reported as a typed [`IntersectError::UnsupportedPair`] instead of being
//! silently handed to numerics. Degenerate contacts (coincident surfaces,
//! tangency) are *results*, not errors — the caller decides the policy
//! (the boolean spike rejects them; glue/ fuzzy modes will take them later).
//!
//! Supported in this slice (all that `trj2_as1-pe-203.stp` needs):
//! plane-plane, plane-cylinder (axis perpendicular to or parallel to the
//! plane), and cylinder-cylinder with parallel axes. The oblique-ellipse and
//! general-quadric cases belong to the algebra tier (G-10 second tier, with
//! TS-14 root isolation) and are pending; B-spline pairs belong to the
//! registered marching tier (G-12).

use nalgebra::{Point3, Vector3, Vector4};
use ocad_geom::{AnalyticSurface, Circle3, Cone, Cylinder, Ellipse3, Line3, Plane, Sphere};
use ocad_math::Tolerances;

/// One exact intersection curve between two surfaces.
#[derive(Debug, Clone, PartialEq)]
pub enum SectionCurve {
    /// An infinite straight line (plane-plane, plane-parallel-cylinder,
    /// parallel-cylinder rulings); callers trim to the face domains.
    Line(Line3),
    /// A full circle in space (plane-cylinder, axis perpendicular to the
    /// plane).
    Circle(Circle3),
    /// A full ellipse in space (the oblique plane-cylinder section).
    Ellipse(ocad_geom::Ellipse3),
    /// A parabola in space (the plane-cone section parallel to a
    /// generatrix).
    Parabola(ocad_geom::Parabola3),
    /// One hyperbola branch in space (the plane-cone section steeper than
    /// the generatrices; the pair emits one branch per nappe).
    Hyperbola(ocad_geom::Hyperbola3),
    /// A marched intersection curve, interpolated as a clamped rational
    /// B-spline over the marching polyline (the reference's walking
    /// lines are the same approximation shape).
    Spline(ocad_geom::BSplineCurve),
}

/// Outcome of a closed-form surface-pair intersection.
#[derive(Debug, Clone, PartialEq)]
pub enum SurfacePairResult {
    /// The surfaces share no points.
    Empty,
    /// The two surface *kinds* coincide over a 2D region (equal planes,
    /// coaxial equal-radius cylinders). A boolean must treat this as
    /// face-on-face contact, not as curve intersection.
    Same,
    /// Tangential touch without transversal crossing (tangent line,
    /// tangent cylinder): the tangency curve itself (the reference's
    /// tgline output — cylinder-on-plane rides one ruling, externally
    /// touching cylinders share one). The boolean layer drops it (the
    /// contact has no measure); the section-output layers keep it.
    Tangent(Vec<SectionCurve>),
    /// Transversal intersection: one or more exact curves.
    Curves(Vec<SectionCurve>),
    /// Isolated contact points (the reference's section-point outputs: a
    /// skew external tangency of two cylinders touches at one point).
    Points(Vec<Point3<f64>>),
    /// Section curves and isolated contact points from the same solve
    /// (the reference reports lines and points concurrently: a coaxial
    /// cone-sphere pair crosses in one circle and touches at the apex).
    Mixed {
        curves: Vec<SectionCurve>,
        points: Vec<Point3<f64>>,
    },
    /// Coincident-region boundary (the windowed section callers only):
    /// the overlap ring of the two carriers' trim windows on the shared
    /// surface (the corpus region truth's construction shape). The
    /// windowless boolean solve keeps the bare `Same` face-face contact.
    Regions(Vec<SectionCurve>),
}

/// Typed rejection of a surface pair the closed-form slice does not cover.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum IntersectError {
    /// The pair needs the algebra tier (resultants + root isolation) or the
    /// registered marching tier. Carries the two surface kinds for the
    /// numerical-methods register (G-12).
    #[error("surface pair ({a}, {b}) is outside the closed-form slice")]
    UnsupportedPair {
        /// First surface kind.
        a: &'static str,
        /// Second surface kind.
        b: &'static str,
    },
    /// Two nearly parallel cylinders whose section is an unbounded-scale
    /// quartic (the reference's infinite-section-curve failure status).
    #[error("infinite section curve")]
    InfiniteSectionCurve,
}

/// Intersects two analytic surfaces: the exact closed-form ladder first,
/// then the marching tier over the implicit forms (the reference's
/// walking-line shape), and a typed rejection for what remains.
pub fn intersect_analytic(
    a: &AnalyticSurface,
    b: &AnalyticSurface,
    t: &Tolerances,
) -> Result<SurfacePairResult, IntersectError> {
    intersect_analytic_in(a, b, t, None, None)
}

/// [`intersect_analytic`] with optional carrier UV windows (flat
/// `(u1, u2, v1, v2)` tuples) for the marching fallbacks: the exact
/// ladder answers whole-curve sections that callers clip afterwards,
/// while the joint walk seeds and stays inside the face windows.
pub fn intersect_analytic_in(
    a: &AnalyticSurface,
    b: &AnalyticSurface,
    t: &Tolerances,
    win_a: Option<(f64, f64, f64, f64)>,
    win_b: Option<(f64, f64, f64, f64)>,
) -> Result<SurfacePairResult, IntersectError> {
    intersect_analytic_in_with_heights(a, b, t, win_a, win_b, (0.0, 0.0))
}

/// [`intersect_analytic_in`] with the cylindrical face heights the
/// reference plane/cylinder solver receives (`0.0` for an unbounded or
/// non-cylindrical side).
pub fn intersect_analytic_in_with_heights(
    a: &AnalyticSurface,
    b: &AnalyticSurface,
    t: &Tolerances,
    win_a: Option<(f64, f64, f64, f64)>,
    win_b: Option<(f64, f64, f64, f64)>,
    heights: (f64, f64),
) -> Result<SurfacePairResult, IntersectError> {
    let result = match (a, b) {
        (AnalyticSurface::Plane(p1), AnalyticSurface::Plane(p2)) => Ok(plane_plane(p1, p2, t)),
        (AnalyticSurface::Plane(p), AnalyticSurface::Cylinder(c)) => {
            plane_cylinder(p, c, t, heights.1)
        }
        (AnalyticSurface::Cylinder(c), AnalyticSurface::Plane(p)) => {
            plane_cylinder(p, c, t, heights.0)
        }
        (AnalyticSurface::Plane(p), AnalyticSurface::Sphere(s)) => Ok(plane_sphere(p, s)),
        (AnalyticSurface::Sphere(s), AnalyticSurface::Plane(p)) => Ok(plane_sphere(p, s)),
        (AnalyticSurface::Sphere(s), AnalyticSurface::Cylinder(c))
        | (AnalyticSurface::Cylinder(c), AnalyticSurface::Sphere(s)) => {
            // The closed form covers the center-on-axis sphere; the
            // general off-axis pair rides the implicit march (the
            // viviani-class quartic).
            let axis = c.axis().normalize();
            let delta = s.center() - c.origin();
            let off_axis = (delta - delta.dot(&axis) * axis).norm();
            if off_axis <= t.linear {
                sphere_cylinder(s, c, t)
            } else {
                march_pair_win(a, b, t, win_a, win_b)
            }
        }
        (AnalyticSurface::Plane(p), AnalyticSurface::Cone(c)) => Ok(plane_cone(p, c, t)),
        (AnalyticSurface::Cone(c), AnalyticSurface::Plane(p)) => Ok(plane_cone(p, c, t)),
        (AnalyticSurface::Plane(p), AnalyticSurface::Torus(tr))
        | (AnalyticSurface::Torus(tr), AnalyticSurface::Plane(p)) => match plane_torus(p, tr, t) {
            Some(result) => Ok(result),
            None => march_pair_win(a, b, t, win_a, win_b),
        },
        (AnalyticSurface::Cylinder(c1), AnalyticSurface::Cylinder(c2)) => {
            let parallel = c1.axis().cross(&c2.axis()).norm() < t.angular;
            if parallel {
                // Through the tail post-process: the parallel pair's
                // Same answer carries the window-overlap region ring.
                Ok(cylinder_cylinder_parallel(c1, c2, t))
            } else {
                if let Some(result) = cylinder_cylinder_equal_radius_ellipses(c1, c2, t) {
                    return Ok(result);
                }
                if let Some(point) = cylinder_cylinder_skew_tangent(c1, c2, t) {
                    return Ok(SurfacePairResult::Points(vec![point]));
                }
                if cylinder_cylinder_infinite_extent(c1, c2, t) {
                    return Err(IntersectError::InfiniteSectionCurve);
                }
                match cylinder_cylinder_general(c1, c2, t, win_a, win_b) {
                    Some(result) => Ok(result),
                    None => march_pair_win(a, b, t, win_a, win_b),
                }
            }
        }
        (AnalyticSurface::Cylinder(c), AnalyticSurface::Cone(k))
        | (AnalyticSurface::Cone(k), AnalyticSurface::Cylinder(c)) => {
            let quasi = (std::f64::consts::FRAC_PI_2 - k.semi_angle().abs()).abs() < t.linear;
            if !quasi {
                if let Some(result) = cylinder_cone_coaxial(c, k, t) {
                    return Ok(result);
                }
            }
            // The general quartic: the ruling reduction over the cone's
            // angle finds every closed loop without a seed mesh (the
            // reference's ruled graph); the walker's result is kept when it
            // already covers the loops (its seam segmentation is the
            // reference's piece layout).
            let ruled = if quasi {
                None
            } else {
                let cone = AnalyticSurface::Cone(k.clone());
                let cylinder = AnalyticSurface::Cylinder(c.clone());
                ruled_quadric_section(&cone, &cylinder, t)
            };
            let walked = march_pair_win(a, b, t, win_a, win_b);
            Ok(arbitrate_ruled(ruled, walked, t))
        }
        (AnalyticSurface::Sphere(s1), AnalyticSurface::Sphere(s2)) => Ok(sphere_sphere(s1, s2, t)),
        (AnalyticSurface::Cone(c), AnalyticSurface::Sphere(sp))
        | (AnalyticSurface::Sphere(sp), AnalyticSurface::Cone(c)) => {
            Ok(cone_sphere_coaxial(c, sp, t))
        }
        (AnalyticSurface::Sphere(sp), AnalyticSurface::Torus(tor))
        | (AnalyticSurface::Torus(tor), AnalyticSurface::Sphere(sp)) => {
            match sphere_torus(sp, tor, t) {
                Some(result) => Ok(result),
                None => march_pair_win(a, b, t, win_a, win_b),
            }
        }
        (AnalyticSurface::Cone(c1), AnalyticSurface::Cone(c2)) => match cone_cone(c1, c2, t) {
            Some(result) => Ok(result),
            None => {
                // The general quartic: the ruling reduction over the first
                // cone's angle (the reference's ruled graph).
                let ruled = ruled_quadric_section(a, b, t);
                let walked = march_pair_win(a, b, t, win_a, win_b);
                Ok(arbitrate_ruled(ruled, walked, t))
            }
        },
        (AnalyticSurface::Cylinder(c), AnalyticSurface::Torus(tor))
        | (AnalyticSurface::Torus(tor), AnalyticSurface::Cylinder(c)) => {
            match cylinder_torus(c, tor, t) {
                Some(result) => Ok(result),
                // Off-axis/misaligned pairs have no closed-form ring; the
                // parametric walk owns the general quartic section, as the
                // reference retries its parametric intersector when the
                // analytic quadric solver reports no geometric solution.
                None => march_pair_win(a, b, t, win_a, win_b),
            }
        }
        (AnalyticSurface::Cone(c), AnalyticSurface::Torus(tor))
        | (AnalyticSurface::Torus(tor), AnalyticSurface::Cone(c)) => match cone_torus(c, tor, t) {
            Some(result) => Ok(result),
            None => march_pair_win(a, b, t, win_a, win_b),
        },
        (x, y) if carries_implicit(x) && carries_implicit(y) => {
            march_pair_win(a, b, t, win_a, win_b)
        }
        (x, y) => Err(IntersectError::UnsupportedPair {
            a: kind_name(x),
            b: kind_name(y),
        }),
    };
    // The windowed coincident-region boundary: an arm answered
    // face-face contact and both carriers carry trim windows — the
    // region is the window overlap ring (the corpus region truth's
    // analytic construction); without windows the region is unbounded
    // and the bare `Same` stands.
    if let Ok(SurfacePairResult::Same) = result {
        if let (Some(wa), Some(wb)) = (win_a, win_b) {
            if let Some(boundaries) = coincident_region_boundary(a, b, wa, wb) {
                if !boundaries.is_empty() {
                    return Ok(SurfacePairResult::Regions(boundaries));
                }
            }
        }
    }
    result
}

/// One circular arc (angles `a0..a1` in the plane frame `x`/`y`)
/// as exact rational quadratic splines: three control points per
/// piece with the middle weight `cos(span/2)`, spans split at pi/2.
/// The straight-chord rim left the region boundary up to 0.3 off the
/// carrier surface.
fn arc_spline(
    center: Point3<f64>,
    x: Vector3<f64>,
    y: Vector3<f64>,
    radius: f64,
    a0: f64,
    a1: f64,
) -> Vec<SectionCurve> {
    let mut out = Vec::new();
    let span_total = a1 - a0;
    if span_total.abs() <= 1.0e-9 {
        return out;
    }
    let pieces = ((span_total.abs() / std::f64::consts::FRAC_PI_2).ceil() as usize).max(1);
    let piece = span_total / pieces as f64;
    for k in 0..pieces {
        let s0 = a0 + piece * k as f64;
        let s1 = s0 + piece;
        let half = piece / 2.0;
        let w_mid = half.cos();
        let mid = s0 + half;
        let p0 = center + radius * (s0.cos() * x + s0.sin() * y);
        let p1 = center + radius * (s1.cos() * x + s1.sin() * y);
        let m = center + (radius / w_mid) * (mid.cos() * x + mid.sin() * y);
        let controls = vec![
            Vector4::new(p0.x, p0.y, p0.z, 1.0),
            Vector4::new(m.x, m.y, m.z, w_mid),
            Vector4::new(p1.x, p1.y, p1.z, 1.0),
        ];
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        if let Ok(spline) = ocad_geom::BSplineCurve::try_new(2, knots, controls) {
            out.push(SectionCurve::Spline(spline));
        }
    }
    out
}

/// One cylinder rim arc at fixed height `vv`.
fn cylinder_rim_arc(cy: &Cylinder, vv: f64, a0: f64, a1: f64) -> Vec<SectionCurve> {
    let center = cy.origin() + cy.axis().normalize() * vv;
    arc_spline(center, cy.x_dir(), cy.y_dir(), cy.radius(), a0, a1)
}

/// The coincident-region boundary ring for two carriers answering
/// `Same`, as the overlap of their trim windows mapped to 3D. Covered:
/// coincident planes (rect-rect clip in plane a's frame) and coaxial
/// equal-radius cylinders (angle x height rect); `None` for the pairs
/// this slice does not bound yet.
fn coincident_region_boundary(
    a: &AnalyticSurface,
    b: &AnalyticSurface,
    wa: (f64, f64, f64, f64),
    wb: (f64, f64, f64, f64),
) -> Option<Vec<SectionCurve>> {
    if std::env::var_os("OCAD_SSI_DEBUG").is_some() {
        eprintln!("region builder wa={wa:?} wb={wb:?}");
    }
    match (a, b) {
        (AnalyticSurface::Plane(p1), AnalyticSurface::Plane(p2)) => {
            // Plane b's window corners in plane a's frame: the offset
            // plus the two axis images, then clip rectangle a by
            // rectangle b's half-planes (Sutherland-Hodgman, 4 edges).
            let d = p2.origin() - p1.origin();
            let (e1, e2) = (p1.u_dir(), p1.v_dir());
            let (u2o, v2o) = (d.dot(&e1), d.dot(&e2));
            let (bu1, bu2, bv1, bv2) = wb;
            let (du1, dv1) = (p2.u_dir().dot(&e1), p2.u_dir().dot(&e2));
            let (dw1, dw2) = (p2.v_dir().dot(&e1), p2.v_dir().dot(&e2));
            let corners = [
                [
                    u2o + bu1 * du1 + v2o + bv1 * dw1,
                    v2o + bu1 * dv1 + bv1 * dw2,
                ],
                [
                    u2o + bu2 * du1 + v2o + bv1 * dw1,
                    v2o + bu2 * dv1 + bv1 * dw2,
                ],
                [
                    u2o + bu2 * du1 + v2o + bv2 * dw1,
                    v2o + bu2 * dv1 + bv2 * dw2,
                ],
                [
                    u2o + bu1 * du1 + v2o + bv2 * dw1,
                    v2o + bu1 * dv1 + bv2 * dw2,
                ],
            ];
            // Rectangle a's four half-plane clips over the closed
            // polygon of b's transformed corners.
            let mut poly: Vec<[f64; 2]> = corners.to_vec();
            let (a1, a2, b1, b2) = wa;
            for (axis, bound, keep_greater) in [
                (0usize, a1, true),
                (0, a2, false),
                (1, b1, true),
                (1, b2, false),
            ] {
                let mut next = Vec::new();
                let n = poly.len();
                for k in 0..n {
                    let cur = poly[k];
                    let nxt = poly[(k + 1) % n];
                    let inside = |q: &[f64; 2]| {
                        if keep_greater {
                            q[axis] >= bound
                        } else {
                            q[axis] <= bound
                        }
                    };
                    if inside(&cur) {
                        next.push(cur);
                    }
                    let dc = nxt[axis] - cur[axis];
                    let crosses = (inside(&cur), inside(&nxt)) != (true, true)
                        && (inside(&cur) != inside(&nxt))
                        && dc.abs() > 1.0e-15;
                    if crosses {
                        let t = (bound - cur[axis]) / dc;
                        let mut q = cur;
                        q[0] += t * (nxt[0] - cur[0]);
                        q[1] += t * (nxt[1] - cur[1]);
                        next.push(q);
                    }
                }
                poly = next;
                if poly.is_empty() {
                    return None;
                }
            }
            if poly.len() < 3 {
                return None;
            }
            let mut curves = Vec::new();
            for k in 0..poly.len() {
                let p0 = p1.point(poly[k][0], poly[k][1]);
                let p1n = poly[(k + 1) % poly.len()];
                let pa = p1.point(p1n[0], p1n[1]);
                let dir = pa - p0;
                if dir.norm() <= 1.0e-12 {
                    continue;
                }
                if let Ok(line) = Line3::try_new(p0, dir.normalize()) {
                    curves.push(SectionCurve::Line(line));
                }
            }
            Some(curves)
        }
        (AnalyticSurface::Sphere(s1), AnalyticSurface::Sphere(s2)) => {
            // Same carrier (the tail Same answer only reaches here for
            // coincident centers and radii): the window rectangles live
            // in the shared (lon, lat) frame — the corpus patches share
            // the frame; other orientations stay unbounded (None).
            let (u1lo, u1hi, v1lo, v1hi) = wa;
            let (u2lo, u2hi, v2lo, v2hi) = wb;
            if s1.center() != s2.center()
                || (s1.radius() - s2.radius()).abs() > 1.0e-9
                || s1.x_dir().dot(&s2.x_dir()) < 1.0 - 1.0e-9
                || s1.y_dir().dot(&s2.y_dir()) < 1.0 - 1.0e-9
            {
                return None;
            }
            let span_full = |lo: f64, hi: f64| hi - lo >= std::f64::consts::TAU - 1.0e-9;
            let (ulo, uhi) = if span_full(u1lo, u1hi) {
                (u2lo, u2hi)
            } else if span_full(u2lo, u2hi) {
                (u1lo, u1hi)
            } else {
                (u1lo.max(u2lo), u1hi.min(u2hi))
            };
            let (vlo, vhi) = (v1lo.max(v2lo), v1hi.min(v2hi));
            if uhi <= ulo || vhi <= vlo {
                return None;
            }
            let r = s1.radius();
            let c = s1.center();
            let (x, y, z) = (s1.x_dir(), s1.y_dir(), s1.z_dir());
            let mut curves = Vec::new();
            for &u in &[ulo, uhi] {
                // The meridian at fixed lon: its plane frame is the
                // radial direction at u and the polar axis.
                let ru = u.cos() * x + u.sin() * y;
                curves.extend(arc_spline(c, ru, z, r, vlo, vhi));
            }
            for &v in &[vlo, vhi] {
                // The latitude at fixed lat: the circle radius r cos v
                // at height r sin v.
                let center = c + z * (r * v.sin());
                curves.extend(arc_spline(center, x, y, r * v.cos(), ulo, uhi));
            }
            Some(curves)
        }
        (AnalyticSurface::Cylinder(c1), AnalyticSurface::Cylinder(c2)) => {
            // Coaxial same-radius cylinders: the windows are (angle,
            // height) rectangles in the shared parameterization. The
            // angle intervals wrap at a turn; take the direct overlap
            // when both sit in [0, TAU] unwrapped (the corpus cases do),
            // else the full turn if either window covers it.
            let same_frame = c1.origin().coords.cross(&c2.origin().coords).norm() < 1.0e-9
                || (c1.origin() - c2.origin()).cross(&c1.axis()).norm() < 1.0e-9;
            if !same_frame {
                return None;
            }
            let (au1, au2, av1, av2) = wa;
            let (bu1, bu2, bv1, bv2) = wb;
            let angle_full = |lo: f64, hi: f64| hi - lo >= std::f64::consts::TAU - 1.0e-9;
            let (alo, ahi) = if angle_full(au1, au2) {
                (bu1, bu2)
            } else if angle_full(bu1, bu2) {
                (au1, au2)
            } else {
                (au1.max(bu1), au2.min(bu2))
            };
            // The axial windows live in each carrier's own frame (the
            // runner re-bases v=0 at the case window's low end): overlap
            // them in world-axis coordinates and map back to a's v.
            let s = c1.axis().normalize();
            let za = c1.origin().coords.dot(&s);
            let zb = c2.origin().coords.dot(&s);
            let (wlo, whi) = ((za + av1).max(zb + bv1), (za + av2).min(zb + bv2));
            let (vlo, vhi) = (wlo - za, whi - za);
            let eps_a = 1.0e-9 * (1.0 + alo.abs().max(ahi.abs()));
            let eps_v = 1.0e-9 * (1.0 + vlo.abs().max(vhi.abs()));
            if ahi < alo - eps_a || vhi < vlo - eps_v {
                return None;
            }
            let angle_span = ahi - alo;
            let height_span = vhi - vlo;
            let angle_point = angle_span <= eps_a;
            let height_point = height_span <= eps_v;
            if angle_point && height_point {
                return None;
            }
            if angle_point {
                // The patches share only an angular border ruling.
                let ang = 0.5 * (alo + ahi);
                let p0 = c1.point(ang, vlo);
                let p1 = c1.point(ang, vhi);
                let dir = p1 - p0;
                if dir.norm() <= 1.0e-12 {
                    return None;
                }
                let line = Line3::try_new(p0, dir.normalize()).ok()?;
                return Some(vec![SectionCurve::Line(line)]);
            }
            if height_point {
                // The patches share only a height rim arc.
                let vv = 0.5 * (vlo + vhi);
                if angle_span >= std::f64::consts::TAU - 1.0e-9 {
                    let center = c1.origin() + c1.axis() * vv;
                    let circle =
                        ocad_geom::Circle3::try_new(center, c1.x_dir(), c1.y_dir(), c1.radius())
                            .ok()?;
                    return Some(vec![SectionCurve::Circle(circle)]);
                }
                return Some(cylinder_rim_arc(c1, vv, alo, ahi));
            }
            let mut curves = Vec::new();
            let full_turn = angle_span >= std::f64::consts::TAU - 1.0e-9;
            if !full_turn {
                // The angular window bounds: the two seam rails.
                for &(ang, v0, v1) in &[(alo, vlo, vhi), (ahi, vlo, vhi)] {
                    let p0 = c1.point(ang, v0);
                    let p1n = c1.point(ang, v1);
                    let dir = p1n - p0;
                    if dir.norm() > 1.0e-12 {
                        if let Ok(line) = Line3::try_new(p0, dir.normalize()) {
                            curves.push(SectionCurve::Line(line));
                        }
                    }
                }
            }
            for &(vv, a0, a1n) in &[(vlo, alo, ahi), (vhi, alo, ahi)] {
                if full_turn || a1n - a0 >= std::f64::consts::TAU - 1.0e-9 {
                    // The rim rides a full turn: the circle at height vv.
                    let center = c1.origin() + c1.axis() * vv;
                    if let Ok(circle) =
                        ocad_geom::Circle3::try_new(center, c1.x_dir(), c1.y_dir(), c1.radius())
                    {
                        curves.push(SectionCurve::Circle(circle));
                    }
                } else {
                    curves.extend(cylinder_rim_arc(c1, vv, a0, a1n));
                }
            }
            Some(curves)
        }
        _ => None,
    }
}

/// Whether the analytic kind carries an implicit form (the quadric
/// families plus the ring torus).
fn carries_implicit(s: &AnalyticSurface) -> bool {
    matches!(
        s,
        AnalyticSurface::Plane(_)
            | AnalyticSurface::Cylinder(_)
            | AnalyticSurface::Cone(_)
            | AnalyticSurface::Sphere(_)
            | AnalyticSurface::Torus(_)
    )
}

/// The implicit form's value and gradient at one world point for the
/// analytic kinds that carry one (`None` for the swept/free-form
/// carriers). The published view the topology tiers share with the pair
/// dispatch.
pub fn implicit_value_gradient(
    surface: &AnalyticSurface,
    p: Point3<f64>,
) -> Option<(f64, Vector3<f64>)> {
    let view = ImplicitOf::of(surface)?;
    Some((view.value(p), view.gradient(p)))
}

// ---------------------------------------------------------------------------
// The marching tier: implicit-implicit walking (the reference's
// walking-line shape)
// ---------------------------------------------------------------------------

/// The implicit view of one analytic surface: value, gradient, and the
/// parametric seed grid the sampler walks. The parametric tier
/// (`param_surface`) reuses the same view for the implicit side.
pub(crate) enum ImplicitOf<'a> {
    Plane(&'a Plane),
    Cylinder(&'a Cylinder),
    Cone(&'a ocad_geom::Cone),
    Sphere(&'a ocad_geom::Sphere),
    Torus(&'a ocad_geom::Torus),
}

impl<'a> ImplicitOf<'a> {
    pub(crate) fn of(s: &'a AnalyticSurface) -> Option<ImplicitOf<'a>> {
        match s {
            AnalyticSurface::Plane(x) => Some(ImplicitOf::Plane(x)),
            AnalyticSurface::Cylinder(x) => Some(ImplicitOf::Cylinder(x)),
            AnalyticSurface::Cone(x) => Some(ImplicitOf::Cone(x)),
            AnalyticSurface::Sphere(x) => Some(ImplicitOf::Sphere(x)),
            AnalyticSurface::Torus(x) => Some(ImplicitOf::Torus(x)),
            #[allow(unreachable_patterns)]
            _ => None,
        }
    }
}

use crate::implicit::Implicit;

impl<'a> Implicit for ImplicitOf<'a> {
    fn value(&self, p: Point3<f64>) -> f64 {
        match self {
            ImplicitOf::Plane(x) => x.value(p),
            ImplicitOf::Cylinder(x) => x.value(p),
            ImplicitOf::Cone(x) => x.value(p),
            ImplicitOf::Sphere(x) => x.value(p),
            ImplicitOf::Torus(x) => x.value(p),
        }
    }
    fn gradient(&self, p: Point3<f64>) -> Vector3<f64> {
        match self {
            ImplicitOf::Plane(x) => x.gradient(p),
            ImplicitOf::Cylinder(x) => x.gradient(p),
            ImplicitOf::Cone(x) => x.gradient(p),
            ImplicitOf::Sphere(x) => x.gradient(p),
            ImplicitOf::Torus(x) => x.gradient(p),
        }
    }
    fn work_extent(&self) -> f64 {
        match self {
            ImplicitOf::Plane(x) => x.work_extent(),
            ImplicitOf::Cylinder(x) => x.work_extent(),
            ImplicitOf::Cone(x) => x.work_extent(),
            ImplicitOf::Sphere(x) => x.work_extent(),
            ImplicitOf::Torus(x) => x.work_extent(),
        }
    }
}

/// The plane-cone section: the exact conic the cutting plane carves from
/// the double cone (the reference's plane/cone analytic arm). The cone's
/// implicit form restricted to the plane expands to a two-dimensional
/// conic in the plane's own coordinates; the relation between the plane's
/// tilt and the generatrix angle classifies the kind, and the algebra
/// delivers the parameters. The through-apex family degenerates to the
/// apex point, one tangency generatrix, or the two generatrices.
fn plane_cone(p: &Plane, c: &Cone, tol: &Tolerances) -> SurfacePairResult {
    let n = p.normal();
    let o = p.origin();
    let apex = c.apex();
    let axis = c.axis();
    let semi = c.semi_angle();
    let cos_semi_sq = 1.0 / (1.0 + semi.tan() * semi.tan());
    // The generatrix tilt is a magnitude: a negative semi-angle flips the
    // opening direction (the carrier keeps the signed angle), the section
    // classification only compares the widths.
    let sin_alpha = semi.sin().abs();
    let cos_theta = n.dot(&axis);
    // The apex's signed distance to the plane drives the degenerate
    // family.
    let d = (apex - o).dot(&n);

    if d.abs() <= tol.linear * 10.0 {
        // The apex lies in the plane: the section is the apex alone, one
        // tangency generatrix, or the two generatrices the plane sweeps
        // (the k > 1 test below rejects the point-only case).
        // The in-plane part of the axis and its in-plane perpendicular.
        let w = axis - n * cos_theta;
        let lm = w.norm();
        if lm <= 1.0e-30 {
            // The axis is the plane normal: nothing but the apex.
            return SurfacePairResult::Empty;
        }
        let m = w / lm;
        let l = n.cross(&m);
        // Generatrix directions: unit vectors at angle `semi` from the
        // axis, living in the plane. Solve in the (m, l) basis.
        let pa = m.dot(&axis);
        let qa = l.dot(&axis);
        let span = (pa * pa + qa * qa).sqrt();
        if span < 1.0e-30 {
            return SurfacePairResult::Empty;
        }
        let k = semi.cos().abs() / span;
        // A plane steeper than the generatrix slope misses every
        // generatrix (the apex alone); the tangency case lands at k = 1,
        // within a rounding step of it either side - a clamp, not a
        // rejection, or a generatrix-parallel cut reads as empty.
        const K_SLACK: f64 = 1.0e-9;
        if k > 1.0 + K_SLACK {
            // No generatrix lies in the plane: the apex alone.
            return SurfacePairResult::Empty;
        }
        let k = if (1.0 - k).abs() <= K_SLACK { 1.0 } else { k };
        let rest = (1.0 - k * k).sqrt();
        let pe = pa / span;
        let qe = qa / span;
        let mut lines = Vec::new();
        for sign in [1.0, -1.0] {
            let gm = k * pe - sign * rest * qe;
            let gl = k * qe + sign * rest * pe;
            let dir = m * gm + l * gl;
            if let Ok(line) = Line3::try_new(apex, dir) {
                // The tangency degeneracy (k = 1) gives the same line
                // twice; keep one.
                if lines.iter().any(|other| match other {
                    SectionCurve::Line(earlier) => {
                        earlier.derivative().cross(&dir).norm() <= 1.0e-12
                    }
                    _ => false,
                }) {
                    continue;
                }
                lines.push(SectionCurve::Line(line));
            }
        }
        return match lines.len() {
            0 => SurfacePairResult::Empty,
            1 => SurfacePairResult::Tangent(lines),
            _ => SurfacePairResult::Curves(lines),
        };
    }

    // The generic conic: expand the cone's implicit form over the plane's
    // own (u, v) coordinates.
    let e1 = p.u_dir();
    let e2 = p.v_dir();
    let w = o - apex;
    let cw = axis.dot(&w);
    let cu = axis.dot(&e1);
    let cv = axis.dot(&e2);
    let w2 = w.norm_squared();
    let wu = w.dot(&e1);
    let wv = w.dot(&e2);
    let a_uu = cu * cu - cos_semi_sq;
    let b_uv = 2.0 * cu * cv;
    let c_vv = cv * cv - cos_semi_sq;
    let d_u = 2.0 * (cw * cu - cos_semi_sq * wu);
    let d_v = 2.0 * (cw * cv - cos_semi_sq * wv);
    let f_c = cw * cw - cos_semi_sq * w2;

    // The geometric classification rides the tilt comparison (well
    // conditioned); the algebra below only extracts parameters.
    if cos_theta.abs() >= 1.0 - tol.angular {
        // Plane perpendicular to the axis: a circle, real when the
        // squared radius -f0/a_uu is positive.
        if a_uu.abs() <= 1.0e-30 {
            return SurfacePairResult::Empty;
        }
        let f0 = f_c + (d_u * (-d_u / (2.0 * a_uu)) + d_v * (-d_v / (2.0 * c_vv))) * 0.5;
        let radius_sq = -f0 / a_uu;
        if radius_sq <= 0.0 {
            return SurfacePairResult::Empty;
        }
        let center = o + e1 * (-d_u / (2.0 * a_uu)) + e2 * (-d_v / (2.0 * c_vv));
        if let Ok(circle) = ocad_geom::Circle3::try_new(center, e1, e2, radius_sq.sqrt()) {
            return SurfacePairResult::Curves(vec![SectionCurve::Circle(circle)]);
        }
        return SurfacePairResult::Empty;
    }
    let disc = b_uv * b_uv - 4.0 * a_uu * c_vv;
    let norm = a_uu
        .abs()
        .max(c_vv.abs())
        .max(b_uv.abs() * 0.5)
        .max(1.0e-30);
    if (cos_theta.abs() - sin_alpha).abs() <= tol.angular * 1.0e-3
        || disc.abs() <= tol.angular * norm * norm
    {
        // Parabola: the quadratic part is rank one, the non-zero
        // eigenvalue is the trace.
        let lambda_t = a_uu + c_vv;
        // Eigenvector for lambda_t and the null direction, numerically.
        let (et, eo) = eigen_directions(a_uu, b_uv * 0.5, c_vv, lambda_t);
        let lt = d_u * et.0 + d_v * et.1;
        let lo = d_u * eo.0 + d_v * eo.1;
        if lambda_t.abs() <= 1.0e-30 || lo.abs() <= 1.0e-30 {
            return SurfacePairResult::Empty;
        }
        let vt = -lt / (2.0 * lambda_t);
        let shifted = f_c - lt * lt / (4.0 * lambda_t);
        let vo = -shifted / lo;
        let focal = (lo / (4.0 * lambda_t)).abs();
        let vertex = o + e1 * (vt * et.0 + vo * eo.0) + e2 * (vt * et.1 + vo * eo.1);
        // The focal axis opens away from the apex side.
        let open_dir3 = e1 * eo.0 + e2 * eo.1;
        let sign = (lo / lambda_t).signum();
        let vx = open_dir3 * sign;
        if let Ok(parabola) = ocad_geom::Parabola3::try_new_with_x(vertex, n, vx, focal) {
            return SurfacePairResult::Curves(vec![SectionCurve::Parabola(parabola)]);
        }
        return SurfacePairResult::Empty;
    }
    // Centered conic (ellipse or hyperbola): solve M c = -d/2.
    let m11 = a_uu;
    let m12 = b_uv * 0.5;
    let m22 = c_vv;
    let det = m11 * m22 - m12 * m12;
    if det.abs() <= 1.0e-30 {
        return SurfacePairResult::Empty;
    }
    let u0 = (-d_u * 0.5 * m22 - m12 * (-d_v * 0.5)) / det;
    let v0 = (m11 * (-d_v * 0.5) - m12 * (-d_u * 0.5)) / det;
    let f0 = f_c + 0.5 * (d_u * u0 + d_v * v0);
    // Eigenvalues of the quadratic form.
    let half = (m11 + m22) * 0.5;
    let root = (((m11 - m22) * 0.5) * ((m11 - m22) * 0.5) + m12 * m12).sqrt();
    let (l1, l2) = (half + root, half - root);
    if disc > 0.0 {
        // Hyperbola: `l_major u^2 + l_minor v^2 = -f0`; the transverse
        // axis is the eigendirection whose eigenvalue has the opposite
        // sign to f0, and each branch sits on one side of the center.
        let (l_major, l_minor) = if f0.signum() == l1.signum() && l1 != 0.0 {
            (l2, l1)
        } else {
            (l1, l2)
        };
        if l_major == 0.0 || f0 == 0.0 {
            return SurfacePairResult::Empty;
        }
        let major_r = (f0 / l_major).abs().sqrt();
        let minor_r = (f0 / l_minor).abs().sqrt();
        let (xt, yt) = eigen_directions(m11, m12, m22, l_major);
        let x3 = e1 * xt.0 + e2 * xt.1;
        let y3 = e1 * yt.0 + e2 * yt.1;
        let center = o + e1 * u0 + e2 * v0;
        let mut curves = Vec::new();
        if let (Ok(h1), Ok(h2)) = (
            ocad_geom::Hyperbola3::try_new(center, x3, y3, major_r, minor_r),
            ocad_geom::Hyperbola3::try_new(center, -x3, -y3, major_r, minor_r),
        ) {
            curves.push(SectionCurve::Hyperbola(h1));
            curves.push(SectionCurve::Hyperbola(h2));
        }
        return match curves.len() {
            0 => SurfacePairResult::Empty,
            _ => SurfacePairResult::Curves(curves),
        };
    }
    // Ellipse: real when the squared radii -f0/lambda are positive.
    if l1 * f0 >= 0.0 || l2 * f0 >= 0.0 {
        return SurfacePairResult::Empty;
    }
    let r1 = (-f0 / l1).sqrt();
    let r2 = (-f0 / l2).sqrt();
    let (xt, yt) = eigen_directions(m11, m12, m22, l1);
    let x3 = e1 * xt.0 + e2 * xt.1;
    let y3 = e1 * yt.0 + e2 * yt.1;
    let center = o + e1 * u0 + e2 * v0;
    if let Ok(ellipse) = ocad_geom::Ellipse3::try_new(center, x3, y3, r1, r2) {
        return SurfacePairResult::Curves(vec![SectionCurve::Ellipse(ellipse)]);
    }
    SurfacePairResult::Empty
}

/// The rulings two cones of one apex share: a unit direction at each cone's
/// own angle to its axis lies on both, and the two angles place it in the
/// axes' plane up to its height out of that plane. The far nappe counts, so
/// the second angle is taken from either end of its axis.
fn cones_from_one_apex(c1: &Cone, c2: &Cone, t: &Tolerances) -> SurfacePairResult {
    let (a1, a2) = (c1.axis(), c2.axis());
    let across = a1.cross(&a2);
    let sine_sq = across.norm_squared();
    let along = a1.dot(&a2);
    let cosine = |cone: &Cone| ocad_math::deterministic::cos(cone.semi_angle()).abs();
    let (near, far) = (cosine(c1), cosine(c2));
    if sine_sq.sqrt() <= t.angular {
        return if (near - far).abs() <= t.angular {
            SurfacePairResult::Same
        } else {
            SurfacePairResult::Empty
        };
    }
    let (mut crossing, mut touching) = (Vec::new(), Vec::new());
    for far in [far, -far] {
        let flat = (a1 * (near - along * far) + a2 * (far - along * near)) / sine_sq;
        let rest = 1.0 - flat.norm_squared();
        let touches = rest.abs() <= 1.0e-12;
        if rest < 0.0 && !touches {
            continue;
        }
        let out = across * (rest.max(0.0) / sine_sq).sqrt();
        let (list, ways) = if touches {
            (&mut touching, vec![flat])
        } else {
            (&mut crossing, vec![flat + out, flat - out])
        };
        list.extend(
            ways.into_iter()
                .filter_map(|way| Line3::try_new(c1.apex(), way).ok())
                .map(SectionCurve::Line),
        );
    }
    if !crossing.is_empty() {
        SurfacePairResult::Curves(crossing)
    } else if !touching.is_empty() {
        SurfacePairResult::Tangent(touching)
    } else {
        SurfacePairResult::Empty
    }
}

/// The coaxial cone-sphere section: with the sphere's center on the cone's
/// axis, the sphere equation pulls to one quadratic in the axial parameter.
/// Each root is a circle at that height, and a root at the apex (the
/// sphere passing through it) degenerates to the contact point. Off-axis
/// centers and tilted axes are the walking tier's general quartic.
/// Two parallel-axis equal-angle cones: subtracting the implicit forms
/// gives a plane through the axis midpoint, and the plane-cone section is
/// the exact conic of the pair (the coaxial case's circle included).
fn cone_cone(c1: &Cone, c2: &Cone, t: &Tolerances) -> Option<SurfacePairResult> {
    if (c2.apex() - c1.apex()).norm() <= t.linear {
        return Some(cones_from_one_apex(c1, c2, t));
    }
    let a1 = c1.axis();
    let a2 = c2.axis();
    if a1.cross(&a2).norm() > t.angular {
        return None;
    }
    if (c1.semi_angle().abs() - c2.semi_angle().abs()).abs() > t.linear.max(t.angular) {
        return None;
    }
    let d = c2.apex() - c1.apex();
    let dp = d.dot(&a1);
    let dperp = d - a1 * dp;
    let c = ocad_math::deterministic::cos(c1.semi_angle());
    let s = ocad_math::deterministic::sin(c1.semi_angle());
    let (c2s, s2s) = (c * c, s * s);
    let n = dperp * c2s - a1 * (dp * s2s);
    let nn = n.norm();
    if nn <= 1.0e-300 {
        return None;
    }
    let rhs = (c2s * dperp.norm_squared() - dp * dp * s2s) * 0.5;
    let p0 = c1.apex() + n * (rhs / (nn * nn));
    let nhat = n / nn;
    let (ux, vy) = in_plane_frame(nhat);
    let plane = Plane::try_new(p0, ux, vy).ok()?;
    Some(plane_cone(&plane, c1, t))
}

fn cone_sphere_coaxial(c: &Cone, sp: &Sphere, t: &Tolerances) -> SurfacePairResult {
    let circle_on_cone = |c: &Cone, v: f64| {
        let radius = (v * c.semi_angle().tan()).abs();
        ocad_geom::Circle3::try_new(c.apex() + c.axis() * v, c.x_dir(), c.y_dir(), radius)
            .ok()
            .map(SectionCurve::Circle)
    };
    let axis = c.axis();
    // The sphere center must sit on the cone's axis line.
    let rel = sp.center() - c.apex();
    let along = rel.dot(&axis);
    let off = rel - axis * along;
    if off.norm() > t.linear {
        return march_pair(
            &AnalyticSurface::Cone(c.clone()),
            &AnalyticSurface::Sphere(sp.clone()),
            t,
        )
        .unwrap_or(SurfacePairResult::Empty);
    }
    // |P(v) - center|^2 = (v - d)^2 + v^2 tan^2 semi = R^2, P the cone
    // point at height v: one quadratic, two roots.
    let tan_a = c.semi_angle().tan();
    let a = 1.0 + tan_a * tan_a;
    let b = -2.0 * along;
    let c0 = along * along - sp.radius() * sp.radius();
    let disc = b * b - 4.0 * a * c0;
    // A sphere inscribed in the cone: rounding alone parts its double root.
    let touches = disc.abs() <= 1.0e-13 * b * b;
    if (disc < 0.0 && !touches) || a <= 1.0e-30 {
        return SurfacePairResult::Empty;
    }
    if touches && let Some(circle) = circle_on_cone(c, -b / (2.0 * a)) {
        return SurfacePairResult::Tangent(vec![circle]);
    }
    let root = disc.max(0.0).sqrt();
    let v1 = (-b + root) / (2.0 * a);
    let v2 = (-b - root) / (2.0 * a);
    let mut curves = Vec::new();
    let mut points = Vec::new();
    for v in [v1, v2] {
        let radius = v * tan_a;
        if radius.abs() <= t.linear * 10.0 {
            // A zero-radius root is the apex itself, a contact point when
            // the sphere passes through it (the quadratic guarantees it).
            points.push(c.apex());
        } else {
            curves.extend(circle_on_cone(c, v));
        }
    }
    match (curves.len(), points.len()) {
        (0, 0) => SurfacePairResult::Empty,
        (0, _) => SurfacePairResult::Points(points),
        (_, 0) => SurfacePairResult::Curves(curves),
        _ => SurfacePairResult::Mixed { curves, points },
    }
}

/// The quadric form `(x - origin)^T M (x - origin) + k = 0` of the analytic
/// quadric kinds, with `M x = c x - axis (axis . x)` (a cone's squashed
/// isotropic form, a cylinder's axial projection, a sphere's identity).
pub struct QuadricForm {
    kind: QuadricKind,
    axis: Vector3<f64>,
    /// `cos^2(semi-angle)` for a cone, 1 otherwise.
    c: f64,
    /// `sin^2(semi-angle)` for a cone, 0 otherwise.
    s: f64,
    /// The squared radius of a cylinder or sphere, 0 for a cone.
    r2: f64,
    origin: Point3<f64>,
    k: f64,
}

#[derive(Copy, Clone)]
enum QuadricKind {
    Cone,
    Cylinder,
    Sphere,
}

impl QuadricForm {
    /// `None` for a surface that is no such quadric.
    pub fn of(surface: &AnalyticSurface) -> Option<Self> {
        match surface {
            AnalyticSurface::Cylinder(cy) => {
                let r2 = cy.radius() * cy.radius();
                Some(Self {
                    kind: QuadricKind::Cylinder,
                    axis: cy.axis(),
                    c: 1.0,
                    s: 0.0,
                    r2,
                    origin: cy.origin(),
                    k: -r2,
                })
            }
            AnalyticSurface::Cone(cone) => {
                let ca = ocad_math::deterministic::cos(cone.semi_angle());
                let sa = ocad_math::deterministic::sin(cone.semi_angle());
                Some(Self {
                    kind: QuadricKind::Cone,
                    axis: cone.axis(),
                    c: ca * ca,
                    s: sa * sa,
                    r2: 0.0,
                    origin: cone.apex(),
                    k: 0.0,
                })
            }
            AnalyticSurface::Sphere(sp) => {
                let r2 = sp.radius() * sp.radius();
                Some(Self {
                    kind: QuadricKind::Sphere,
                    axis: Vector3::zeros(),
                    c: 1.0,
                    s: 0.0,
                    r2,
                    origin: sp.center(),
                    k: -r2,
                })
            }
            _ => None,
        }
    }

    pub fn origin(&self) -> Point3<f64> {
        self.origin
    }

    /// `M x`.
    pub fn apply(&self, x: Vector3<f64>) -> Vector3<f64> {
        x * self.c - self.axis * self.axis.dot(&x)
    }

    /// The ruling quadratic's discriminant `beta^2 - alpha gamma`, in the
    /// cancellation-free geometric form (the distance of the ruling line
    /// from the quadric's axis/center against the radius/opening):
    /// a cone `cos^2 a (sin^2 a |z x (q x d)|^2 - cos^2 a |q_p x d_p|^2)`,
    /// a cylinder `|d_p|^2 r^2 - |q_p x d_p|^2`, a sphere
    /// `|d|^2 R^2 - |q x d|^2`. The naive `beta^2 - alpha gamma` cancels
    /// five digits near a turn (large apex offsets), leaving the sampled
    /// points off the surfaces there.
    pub fn discriminant(&self, q: Vector3<f64>, d: Vector3<f64>) -> f64 {
        match self.kind {
            QuadricKind::Cone => {
                let zqd = self.axis.cross(&q.cross(&d));
                let qp = q - self.axis * self.axis.dot(&q);
                let dp = d - self.axis * self.axis.dot(&d);
                let qpxdp = qp.cross(&dp);
                self.c * (self.s * zqd.norm_squared() - self.c * qpxdp.norm_squared())
            }
            QuadricKind::Cylinder => {
                let qp = q - self.axis * self.axis.dot(&q);
                let dp = d - self.axis * self.axis.dot(&d);
                dp.norm_squared() * self.r2 - qp.cross(&dp).norm_squared()
            }
            QuadricKind::Sphere => d.norm_squared() * self.r2 - q.cross(&d).norm_squared(),
        }
    }
}

/// The ruling of a ruled analytic carrier at angle `u`: its base point and
/// direction, with `h` the carrier's own axial parameter (`v`).
fn ruling(surface: &AnalyticSurface, u: f64) -> Option<(Point3<f64>, Vector3<f64>)> {
    use ocad_math::deterministic::{cos, sin};
    match surface {
        AnalyticSurface::Cylinder(cy) => {
            let e = cy.x_dir() * cos(u) + cy.y_dir() * sin(u);
            Some((cy.origin() + e * cy.radius(), cy.axis()))
        }
        AnalyticSurface::Cone(cone) => {
            let e = cone.x_dir() * cos(u) + cone.y_dir() * sin(u);
            let t = ocad_math::deterministic::tan(cone.semi_angle());
            Some((cone.apex(), cone.axis() + e * t))
        }
        _ => None,
    }
}

/// The ruled-graph reduction for two quadrics (the reference's
/// `IntPatch_ImpImpIntersection` cone/cone and cone/cylinder solvers and
/// cadrs' `ruled` graph): parameterize the first carrier's rulings
/// `B(u) + h D(u)`, substitute into the second quadric and solve the
/// quadratic in `h`. The discriminant's roots are the turns where the two
/// branches meet; each positive stretch yields one closed loop, and a
/// discriminant positive over the whole period yields the two branches as
/// separate closed loops. `None` where the reduction degenerates (a ruling
/// parallel to the other axis, a near-plane cone, a tangency) so the
/// caller keeps the marching tier.
fn ruled_quadric_section(
    a: &AnalyticSurface,
    b: &AnalyticSurface,
    tol: &Tolerances,
) -> Option<SurfacePairResult> {
    const TAU: f64 = std::f64::consts::TAU;
    let quad = QuadricForm::of(b)?;
    let near_plane = |s: &AnalyticSurface| -> bool {
        matches!(
            s,
            AnalyticSurface::Cone(c)
                if (std::f64::consts::FRAC_PI_2 - c.semi_angle().abs()).abs() < tol.linear.max(1.0e-6)
        )
    };
    if near_plane(a) || near_plane(b) {
        return None;
    }
    if !matches!(a, AnalyticSurface::Cylinder(_) | AnalyticSurface::Cone(_)) {
        return None;
    }
    // Gate on a constant-sign, non-vanishing ruling coefficient: where a
    // ruling runs along one of the second quadric's asymptotes the
    // quadratic degenerates and the branches change over there. A base
    // point lying on the quadric for every ruling (a cone whose apex sits
    // on the other surface) leaves a constant root h = 0, and the two
    // branches swap through that node: not a smooth ruled graph.
    let mut sign = 0.0f64;
    let mut alpha_min = f64::INFINITY;
    let mut base_value_max = 0.0f64;
    let mut base_scale_max = 0.0f64;
    for k in 0..32 {
        let u = TAU * (k as f64) / 32.0;
        let (base, dir) = ruling(a, u)?;
        let dn2 = dir.norm_squared();
        if dn2 <= 1.0e-24 || !dn2.is_finite() {
            return None;
        }
        let al = dir.dot(&quad.apply(dir)) / dn2;
        if !al.is_finite() || al == 0.0 {
            return None;
        }
        if k > 0 && (al > 0.0) != (sign > 0.0) {
            return None;
        }
        sign = al;
        alpha_min = alpha_min.min(al.abs());
        let base_q = base - quad.origin;
        let ga = base_q.dot(&quad.apply(base_q)) + quad.k;
        base_value_max = base_value_max.max(ga.abs());
        base_scale_max = base_scale_max.max(base_q.norm_squared().max(quad.k.abs()));
    }
    if alpha_min < 1.0e-12 || base_value_max <= 1.0e-12 * base_scale_max.max(1.0e-300) {
        return None;
    }
    let delta = |u: f64| -> Option<f64> {
        let (base, dir) = ruling(a, u)?;
        let base_q = base - quad.origin;
        Some(quad.discriminant(base_q, dir))
    };
    // The discriminant's roots on one period: dense scan plus bisection.
    const SCAN: usize = 1024;
    let mut roots: Vec<f64> = Vec::new();
    let mut prev_u = 0.0f64;
    let mut prev_d = delta(0.0)?;
    for k in 1..=SCAN {
        let u = TAU * (k as f64) / (SCAN as f64);
        let d = if k == SCAN { prev_d } else { delta(u)? };
        if prev_d * d < 0.0 {
            let (mut lo, mut hi) = (prev_u, u);
            let mut f_lo = prev_d;
            for _ in 0..80 {
                let mid = 0.5 * (lo + hi);
                let fm = delta(mid)?;
                if f_lo * fm <= 0.0 {
                    hi = mid;
                } else {
                    lo = mid;
                    f_lo = fm;
                }
            }
            roots.push(0.5 * (lo + hi));
        }
        prev_u = u;
        prev_d = d;
    }
    let mut curves: Vec<SectionCurve> = Vec::new();
    if roots.is_empty() {
        if delta(0.0)? <= 0.0 {
            return None;
        }
        // No turns: each branch wraps the angle once as a closed loop.
        for branch in [1.0f64, -1.0] {
            let pts = sample_ruling_branch(a, &quad, 0.0, TAU, branch, 2048)?;
            curves.push(ruling_loop_spline(&pts)?);
        }
    } else {
        for k in 0..roots.len() {
            let t0 = roots[k];
            let t1 = if k + 1 < roots.len() {
                roots[k + 1]
            } else {
                roots[0] + TAU
            };
            if delta(0.5 * (t0 + t1))? <= 0.0 {
                continue;
            }
            let plus = sample_ruling_branch(a, &quad, t0, t1, 1.0, 2048)?;
            let minus = sample_ruling_branch(a, &quad, t0, t1, -1.0, 2048)?;
            let mut pts = plus;
            // The two branches meet at the turns: the reverse branch
            // closes the loop back onto its first point.
            pts.extend(minus.into_iter().rev().skip(1));
            if let (Some(first), Some(last)) = (pts.first().copied(), pts.last().copied()) {
                if (first - last).norm() > 1.0e-12 * (1.0 + first.coords.norm()) {
                    pts.push(first);
                }
            }
            if pts.len() < 4 {
                continue;
            }
            curves.push(ruling_loop_spline(&pts)?);
        }
    }
    if curves.is_empty() {
        return None;
    }
    Some(SurfacePairResult::Curves(curves))
}

/// The ruled graph and the walked result combined: the walked result is
/// kept when it already covers every curve the ruled graph finds (its
/// seam segmentation is the reference's piece layout), and the ruled
/// graph answers when the walker missed a loop its seed mesh did not see.
fn arbitrate_ruled(
    ruled: Option<SurfacePairResult>,
    walked: Result<SurfacePairResult, IntersectError>,
    t: &Tolerances,
) -> SurfacePairResult {
    let Some(ruled) = ruled else {
        return walked.unwrap_or(SurfacePairResult::Empty);
    };
    let ruled_curves: Vec<SectionCurve> = match &ruled {
        SurfacePairResult::Curves(cs) => cs.clone(),
        SurfacePairResult::Mixed { curves, .. } => curves.clone(),
        _ => Vec::new(),
    };
    if ruled_curves.is_empty() {
        return walked.unwrap_or(ruled);
    }
    let Ok(walked) = walked else {
        return ruled;
    };
    let walked_curves: Vec<SectionCurve> = match &walked {
        SurfacePairResult::Curves(cs) => cs.clone(),
        SurfacePairResult::Mixed { curves, .. } => curves.clone(),
        _ => Vec::new(),
    };
    if walked_curves.is_empty() {
        // The walker found nothing (or only contact points): the ruled
        // curves are the section; keep any isolated points beside them.
        return match walked {
            SurfacePairResult::Points(points) if !points.is_empty() => SurfacePairResult::Mixed {
                curves: ruled_curves,
                points,
            },
            _ => ruled,
        };
    }
    let scale = ruled_curves
        .iter()
        .flat_map(|c| sample_curve_points(c, 16))
        .map(|p| p.coords.norm())
        .fold(1.0f64, f64::max);
    let band = (1.0e-4 * scale).max(10.0 * t.linear);
    let covered = ruled_curves.iter().all(|rc| {
        sample_curve_points(rc, 16).iter().all(|&p| {
            walked_curves
                .iter()
                .any(|wc| distance_to_curve(wc, p) <= band)
        })
    });
    if covered {
        return walked;
    }
    // The walker missed a loop: the ruled graph answers, keeping any
    // isolated walker contact points beside it.
    match walked {
        SurfacePairResult::Mixed { points, .. } if !points.is_empty() => SurfacePairResult::Mixed {
            curves: ruled_curves,
            points,
        },
        _ => ruled,
    }
}

/// Samples a section curve uniformly over its traversal (the coverage
/// probe; the infinite line kind is measured by its own distance).
fn sample_curve_points(curve: &SectionCurve, n: usize) -> Vec<Point3<f64>> {
    use std::f64::consts::TAU;
    let n = n.max(2);
    match curve {
        SectionCurve::Circle(c) => (0..n)
            .map(|k| c.point(TAU * k as f64 / (n - 1) as f64))
            .collect(),
        SectionCurve::Ellipse(e) => (0..n)
            .map(|k| e.point(TAU * k as f64 / (n - 1) as f64))
            .collect(),
        SectionCurve::Parabola(par) => (0..n)
            .map(|k| par.point(-8.0 + 16.0 * k as f64 / (n - 1) as f64))
            .collect(),
        SectionCurve::Hyperbola(hyp) => (0..n)
            .map(|k| hyp.point(-4.0 + 8.0 * k as f64 / (n - 1) as f64))
            .collect(),
        SectionCurve::Spline(s) => {
            let (lo, hi) = s.domain();
            (0..n)
                .map(|k| {
                    let t = lo + (hi - lo) * k as f64 / (n - 1) as f64;
                    s.point(t).unwrap_or(Point3::origin())
                })
                .collect()
        }
        SectionCurve::Line(_) => Vec::new(),
    }
}

/// The distance from a point to a section curve (the infinite line kind
/// by its perpendicular distance, the bounded kinds by the sampled
/// segment distance).
fn distance_to_curve(curve: &SectionCurve, p: Point3<f64>) -> f64 {
    match curve {
        SectionCurve::Line(l) => {
            let d = l.derivative();
            let w = p - l.origin();
            (w - d * w.dot(&d)).norm()
        }
        _ => {
            let pts = sample_curve_points(curve, 129);
            pts.windows(2)
                .map(|seg| {
                    let ab = seg[1] - seg[0];
                    let len2 = ab.norm_squared();
                    let s = if len2 > 0.0 {
                        ((p - seg[0]).dot(&ab) / len2).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    (seg[0] + ab * s - p).norm()
                })
                .fold(f64::INFINITY, f64::min)
        }
    }
}

/// The ruling-solver loop as a spline: chord-length clamped interpolation
/// of every sampled point. The analytic sampler already chose its count
/// for the tight turns, so the walked-polyline sample cap (which would
/// thin the near-turn spans) is not applied.
fn ruling_loop_spline(points: &[Point3<f64>]) -> Option<SectionCurve> {
    if points.len() < 4 {
        return None;
    }
    let mut total = 0.0;
    let mut prev = points[0];
    for p in points {
        total += (p - prev).norm();
        prev = *p;
    }
    if total <= 1.0e-12 {
        return None;
    }
    let samples: Vec<nalgebra::Vector4<f64>> = points
        .iter()
        .map(|p| nalgebra::Vector4::new(p.x, p.y, p.z, 1.0))
        .collect();
    let spline = ocad_geom::interpolate::interpolate_curve_chord(&samples, (0.0, total)).ok()?;
    Some(SectionCurve::Spline(spline))
}

/// Samples one branch of the ruling quadratic over `[t0, t1]` at `n + 1`
/// points, clustered toward both ends (the cosine map) where the branch
/// leaves a turn with a square-root parameter speed. The non-leading root
/// comes from the roots' product, keeping the small root accurate when
/// the direct difference cancels.
fn sample_ruling_branch(
    a: &AnalyticSurface,
    quad: &QuadricForm,
    t0: f64,
    t1: f64,
    branch: f64,
    n: usize,
) -> Option<Vec<Point3<f64>>> {
    let mut pts = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let xi = i as f64 / n as f64;
        let s = 0.5 * (1.0 - ocad_math::deterministic::cos(std::f64::consts::PI * xi));
        let u = t0 + (t1 - t0) * s;
        let (base, dir) = ruling(a, u)?;
        let base_q = base - quad.origin;
        let md = quad.apply(dir);
        let al = dir.dot(&md);
        if al == 0.0 || !al.is_finite() {
            return None;
        }
        let be = base_q.dot(&md);
        let ga = base_q.dot(&quad.apply(base_q)) + quad.k;
        let disc = quad.discriminant(base_q, dir).max(0.0);
        let sq = disc.sqrt();
        let h_plus = (-be + sq) / al;
        let h = if branch > 0.0 {
            h_plus
        } else if h_plus != 0.0 {
            ga / (al * h_plus)
        } else {
            (-be - sq) / al
        };
        let p = base + dir * h;
        if !p.iter().all(|c| c.is_finite()) {
            return None;
        }
        pts.push(p);
    }
    Some(pts)
}

/// The sphere-torus closed-form ladder: the meridian circle when a sphere
/// of the tube's radius sits on the torus core circle, and the circles
/// about the axis when the sphere center lies on the torus axis. Anything
/// else defers to the marching tier (`None`).
fn sphere_torus(sp: &Sphere, tor: &ocad_geom::Torus, t: &Tolerances) -> Option<SurfacePairResult> {
    let axis = tor.z_dir();
    let offset = sp.center() - tor.center();
    let scale = tor.major_radius() + tor.minor_radius() + sp.radius() + offset.norm();
    let h = offset.dot(&axis);
    let radial = offset - axis * h;
    let s = radial.norm();
    if s > 1.0e-9 * scale {
        // A sphere centred on the core circle at the tube's radius touches
        // the tube along the meridian circle through its centre alone.
        let slack = 64.0 * f64::EPSILON * scale;
        let stray = (s - tor.major_radius()).hypot(h) + (sp.radius() - tor.minor_radius()).abs();
        if stray <= slack.min(t.linear) {
            let x_dir = radial / s;
            let circle = Circle3::try_new(sp.center(), x_dir, axis, sp.radius()).ok()?;
            return Some(SurfacePairResult::Curves(vec![SectionCurve::Circle(
                circle,
            )]));
        }
        // Off-axis external/internal tangency: the sphere's and the tube's
        // meridian circles touch at one point of the radial plane through
        // the sphere centre (the reference's tangent-point output).
        let meridian = (s, h, sp.radius());
        let tube = (tor.major_radius(), 0.0, tor.minor_radius());
        let d = (tube.0 - meridian.0).hypot(tube.1 - meridian.1);
        let touch_tol = slack.max(t.linear);
        let external = (d - (tube.2 + meridian.2)).abs() <= touch_tol;
        let internal = (d - (tube.2 - meridian.2).abs()).abs() <= touch_tol;
        if (external || internal)
            && let Some(crossings) = meridian_crossings(meridian, tube, scale, t.linear)
            && crossings.len() == 1
        {
            let (rho, z) = crossings[0];
            let point = tor.center() + (radial / s) * rho + axis * z;
            return Some(SurfacePairResult::Points(vec![point]));
        }
        return None;
    }
    let crossings = meridian_crossings(
        (0.0, h, sp.radius()),
        (tor.major_radius(), 0.0, tor.minor_radius()),
        scale,
        t.linear,
    )?;
    let mut curves = Vec::new();
    for (rho, z) in crossings {
        if let Ok(circle) = Circle3::try_new(tor.center() + axis * z, tor.x_dir(), tor.y_dir(), rho)
        {
            curves.push(SectionCurve::Circle(circle));
        }
    }
    Some(if curves.is_empty() {
        SurfacePairResult::Empty
    } else {
        SurfacePairResult::Curves(curves)
    })
}

/// Circle-circle crossings in a meridian half-plane `(rho, z)`: each
/// circle is `(center_rho, center_z, radius)`. `None` for coincident
/// centers or a crossing at or beyond the axis (`rho <= 0`).
fn meridian_crossings(
    first: (f64, f64, f64),
    second: (f64, f64, f64),
    scale: f64,
    linear: f64,
) -> Option<Vec<(f64, f64)>> {
    let ((x1, z1, r1), (x2, z2, r2)) = (first, second);
    let (dx, dz) = (x2 - x1, z2 - z1);
    let dist = dx.hypot(dz);
    let slack = 1.0e-9 * scale;
    if dist < slack {
        return None;
    }
    let rounding = 8.0 * f64::EPSILON * (x1.abs() + x2.abs() + z1.abs() + z2.abs() + r1 + r2);
    if dist > r1 + r2 + rounding || dist < (r1 - r2).abs() - rounding {
        return Some(Vec::new());
    }
    let along = (r1 * r1 - r2 * r2 + dist * dist) / (2.0 * dist);
    let across = (r1 * r1 - along * along).max(0.0).sqrt();
    let (ux, uz) = (dx / dist, dz / dist);
    let sides: &[f64] = if 2.0 * across <= linear {
        &[0.0]
    } else {
        &[1.0, -1.0]
    };
    let mut crossings = Vec::with_capacity(sides.len());
    for side in sides {
        let rho = x1 + along * ux - side * across * uz;
        if rho <= slack {
            return None;
        }
        crossings.push((rho, z1 + along * uz + side * across * ux));
    }
    Some(crossings)
}

/// The unit eigenvector of the symmetric 2x2 form [[a, b], [b, c]] for the
/// eigenvalue closest to `target`, as (u, v) coefficients, with its
/// perpendicular partner.
fn eigen_directions(a: f64, b: f64, c: f64, target: f64) -> ((f64, f64), (f64, f64)) {
    // The row (b, v - a) vanishes on the eigenvector for eigenvalue v;
    // a diagonal form answers with the axis whose diagonal matches.
    let (mut u, mut v) = if b.abs() > 1.0e-30 {
        (b, target - a)
    } else if (a - target).abs() <= (c - target).abs() {
        (1.0, 0.0)
    } else {
        (0.0, 1.0)
    };
    let norm = (u * u + v * v).sqrt();
    if norm <= 1.0e-30 {
        u = 1.0;
        v = 0.0;
    } else {
        u /= norm;
        v /= norm;
    }
    ((u, v), (-v, u))
}

/// One marched polyline, fitted into a spline over its chord length.
pub(crate) fn polyline_to_spline(points: &[Point3<f64>]) -> Option<SectionCurve> {
    if points.len() < 4 {
        return None;
    }
    // Keep only walked vertices: they lie on both carrier surfaces, while
    // samples interpolated along a chord leave the curved surfaces by the
    // chord sagitta (the 1880-long loops read that as 1e-5..1e-3 surface
    // deviation). Above the cap, select existing vertices spread uniformly
    // in chord length instead of synthesizing samples.
    const MAX_SAMPLES: usize = 2048;
    let mut lengths = Vec::with_capacity(points.len());
    let mut total = 0.0;
    let mut prev = points[0];
    for p in points {
        total += (p - prev).norm();
        lengths.push(total);
        prev = *p;
    }
    if total <= 1.0e-12 {
        return None;
    }
    let mut indices = Vec::with_capacity(MAX_SAMPLES);
    if points.len() <= MAX_SAMPLES {
        indices.extend(0..points.len());
    } else {
        indices.push(0);
        let mut cursor = 0usize;
        for k in 1..MAX_SAMPLES {
            let target = total * k as f64 / (MAX_SAMPLES - 1) as f64;
            while cursor + 1 < points.len() && lengths[cursor + 1] <= target {
                cursor += 1;
            }
            let mut pick = cursor;
            if cursor + 1 < points.len() {
                let d0 = (lengths[cursor] - target).abs();
                let d1 = (lengths[cursor + 1] - target).abs();
                if d1 < d0 {
                    pick = cursor + 1;
                }
            }
            if k == MAX_SAMPLES - 1 {
                pick = points.len() - 1;
            }
            if indices.last().is_none_or(|&last| pick > last) {
                indices.push(pick);
            }
        }
    }
    let samples: Vec<nalgebra::Vector4<f64>> = indices
        .iter()
        .map(|&k| {
            let p = points[k];
            nalgebra::Vector4::new(p.x, p.y, p.z, 1.0)
        })
        .collect();
    let spline = ocad_geom::interpolate::interpolate_curve_chord(&samples, (0.0, total)).ok()?;
    Some(SectionCurve::Spline(spline))
}

/// The parametric view of one analytic carrier: the port the joint
/// parametric walker consumes for the quadric-quartic fallback pairs
/// (cylinder-cylinder, general cylinder-cone, plane-torus, cone-cone).
struct AnalyticPort<'a> {
    surface: &'a AnalyticSurface,
    win: Option<((f64, f64), (f64, f64))>,
}

impl<'a> AnalyticPort<'a> {
    fn windowed(s: &'a AnalyticSurface, win: Option<(f64, f64, f64, f64)>) -> Self {
        Self {
            surface: s,
            win: win.map(|(u0, u1, v0, v1)| ((u0, u1), (v0, v1))),
        }
    }
}

fn angular_resolution(r3d: f64, radius: f64) -> f64 {
    if radius > ocad_kernel::precision::LINEAR {
        let res = r3d / (2.0 * radius);
        if res <= 1.0 {
            2.0 * res.asin()
        } else {
            std::f64::consts::TAU
        }
    } else {
        0.0
    }
}

impl crate::param_surface::ParamSurface for AnalyticPort<'_> {
    fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, ocad_geom::GeomError> {
        Ok(match self.surface {
            AnalyticSurface::Plane(x) => x.point(u, v),
            AnalyticSurface::Cylinder(x) => x.point(u, v),
            AnalyticSurface::Cone(x) => x.point(u, v),
            AnalyticSurface::Sphere(x) => x.point(u, v),
            AnalyticSurface::Torus(x) => x.point(u, v),
        })
    }

    fn derivatives(
        &self,
        u: f64,
        v: f64,
    ) -> Result<(Vector3<f64>, Vector3<f64>), ocad_geom::GeomError> {
        use ocad_math::deterministic::{cos, sin};
        Ok(match self.surface {
            AnalyticSurface::Plane(x) => (x.u_dir(), x.v_dir()),
            AnalyticSurface::Cylinder(x) => {
                let (cu, su) = (cos(u), sin(u));
                let tangent = x.y_dir() * cu - x.x_dir() * su;
                (tangent * x.radius(), x.axis())
            }
            AnalyticSurface::Cone(x) => {
                let (cu, su) = (cos(u), sin(u));
                let radial = x.x_dir() * cu + x.y_dir() * su;
                let tangent = x.y_dir() * cu - x.x_dir() * su;
                let t = ocad_math::deterministic::tan(x.semi_angle());
                (tangent * (v * t), x.axis() + radial * t)
            }
            AnalyticSurface::Sphere(x) => {
                let (cu, su) = (cos(u), sin(u));
                let (cv, sv) = (cos(v), sin(v));
                let radial = x.x_dir() * cu + x.y_dir() * su;
                let tangent = x.y_dir() * cu - x.x_dir() * su;
                let r = x.radius();
                (
                    tangent * (r * cv),
                    radial * (-r * sv) + x.z_dir() * (r * cv),
                )
            }
            AnalyticSurface::Torus(x) => {
                let (cu, su) = (cos(u), sin(u));
                let (cv, sv) = (cos(v), sin(v));
                let radial = x.x_dir() * cu + x.y_dir() * su;
                let tangent = x.y_dir() * cu - x.x_dir() * su;
                let ring = x.major_radius() + x.minor_radius() * cv;
                let r = x.minor_radius();
                (tangent * ring, radial * (-r * sv) + x.z_dir() * (r * cv))
            }
        })
    }

    fn u_resolution(&self, r3d: f64) -> f64 {
        match self.surface {
            AnalyticSurface::Plane(_) => r3d,
            AnalyticSurface::Cylinder(x) => angular_resolution(r3d, x.radius()),
            AnalyticSurface::Cone(x) => {
                let ((_, _), (v0, v1)) = self.window();
                if !v0.is_finite() || !v1.is_finite() || (v1 - v0).abs() > 1.0e10 {
                    return r3d * 0.01;
                }
                let radius =
                    v0.abs().max(v1.abs()) * ocad_math::deterministic::tan(x.semi_angle()).abs();
                if radius > ocad_kernel::precision::LINEAR {
                    r3d / radius
                } else {
                    0.0
                }
            }
            AnalyticSurface::Sphere(x) => angular_resolution(r3d, x.radius()),
            AnalyticSurface::Torus(x) => {
                angular_resolution(r3d, x.major_radius() + x.minor_radius())
            }
        }
    }

    fn v_resolution(&self, r3d: f64) -> f64 {
        match self.surface {
            AnalyticSurface::Plane(_) | AnalyticSurface::Cylinder(_) => r3d,
            AnalyticSurface::Cone(x) => r3d * ocad_math::deterministic::cos(x.semi_angle()).abs(),
            AnalyticSurface::Sphere(x) => angular_resolution(r3d, x.radius()),
            AnalyticSurface::Torus(x) => angular_resolution(r3d, x.minor_radius()),
        }
    }

    fn window(&self) -> ((f64, f64), (f64, f64)) {
        const TAU: f64 = std::f64::consts::TAU;
        let natural = match self.surface {
            AnalyticSurface::Plane(_) => (
                (f64::NEG_INFINITY, f64::INFINITY),
                (f64::NEG_INFINITY, f64::INFINITY),
            ),
            AnalyticSurface::Cylinder(_) | AnalyticSurface::Cone(_) => {
                ((0.0, TAU), (f64::NEG_INFINITY, f64::INFINITY))
            }
            AnalyticSurface::Sphere(_) => (
                (0.0, TAU),
                (-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2),
            ),
            AnalyticSurface::Torus(_) => ((0.0, TAU), (0.0, TAU)),
        };
        let Some(win) = self.win else {
            return natural;
        };
        let period_u = match self.surface {
            AnalyticSurface::Plane(_) => None,
            _ => Some(TAU),
        };
        let period_v = match self.surface {
            AnalyticSurface::Torus(_) => Some(TAU),
            _ => None,
        };
        let canonical = |range: (f64, f64), nat: (f64, f64), period: Option<f64>| match period {
            Some(p)
                if range.0.is_finite()
                    && range.1.is_finite()
                    && range.1 - range.0 >= p - 1.0e-9 * p =>
            {
                if nat.0.is_finite() && nat.1.is_finite() && (nat.1 - nat.0 - p).abs() <= 1.0e-9 * p
                {
                    nat
                } else {
                    (0.0, p)
                }
            }
            _ => range,
        };
        (
            canonical(win.0, natural.0, period_u),
            canonical(win.1, natural.1, period_v),
        )
    }

    fn u_period(&self) -> Option<f64> {
        match self.surface {
            AnalyticSurface::Plane(_) => None,
            _ => Some(std::f64::consts::TAU),
        }
    }

    fn v_period(&self) -> Option<f64> {
        match self.surface {
            AnalyticSurface::Torus(_) => Some(std::f64::consts::TAU),
            _ => None,
        }
    }

    fn window_near(&self, target: Point3<f64>, scale: f64) -> ((f64, f64), (f64, f64)) {
        let apply =
            |range: (f64, f64), clip: Option<(f64, f64)>, period: Option<f64>| -> (f64, f64) {
                match clip {
                    None => range,
                    Some((lo, hi)) if lo.is_finite() && hi.is_finite() => match period {
                        Some(p) => {
                            let width = hi - lo;
                            if width <= 0.0 {
                                (lo, hi)
                            } else if width >= p - 1.0e-9 * p {
                                if range.0.is_finite()
                                    && range.1.is_finite()
                                    && (range.1 - range.0 - p).abs() <= 1.0e-9 * p
                                {
                                    range
                                } else {
                                    (0.0, p)
                                }
                            } else {
                                (lo, hi)
                            }
                        }
                        None => (range.0.max(lo), range.1.min(hi)),
                    },
                    Some((lo, hi)) => (
                        if lo.is_finite() {
                            range.0.max(lo)
                        } else {
                            range.0
                        },
                        if hi.is_finite() {
                            range.1.min(hi)
                        } else {
                            range.1
                        },
                    ),
                }
            };
        let period_u = match self.surface {
            AnalyticSurface::Plane(_) => None,
            _ => Some(std::f64::consts::TAU),
        };
        let period_v = match self.surface {
            AnalyticSurface::Torus(_) => Some(std::f64::consts::TAU),
            _ => None,
        };
        let base = match self.surface {
            AnalyticSurface::Plane(x) => {
                let rel = target - x.origin();
                let uc = rel.dot(&x.u_dir());
                let vc = rel.dot(&x.v_dir());
                ((uc - scale, uc + scale), (vc - scale, vc + scale))
            }
            AnalyticSurface::Cylinder(x) => {
                let vc = (target - x.origin()).dot(&x.axis());
                ((0.0, std::f64::consts::TAU), (vc - scale, vc + scale))
            }
            AnalyticSurface::Cone(x) => {
                let axis = x.axis();
                let rel = target - x.apex();
                let a_c = rel.dot(&axis);
                let r_c = (rel - axis * a_c).norm();
                let tan_abs = ocad_math::deterministic::tan(x.semi_angle()).abs();
                let axial = (a_c - scale, a_c + scale);
                let mut cone = ((0.0, std::f64::consts::TAU), axial);
                if tan_abs > 1.0e-30 {
                    let v_rad = (r_c + scale) / tan_abs;
                    let (lo, hi) = (axial.0.max(-v_rad), axial.1.min(v_rad));
                    if lo <= hi {
                        cone = ((0.0, std::f64::consts::TAU), (lo, hi));
                    }
                }
                cone
            }
            _ => self.window(),
        };
        match self.win {
            Some((wu, wv)) => {
                let mut out = (
                    apply(base.0, Some(wu), period_u),
                    apply(base.1, Some(wv), period_v),
                );
                // A cone window whose boundary passes through the apex
                // (the carrier's v = 0) keeps the walker able to cross the
                // singular point: the clip stage splits the walked line at
                // the window border afterwards.
                if let AnalyticSurface::Cone(c) = self.surface {
                    let margin = (std::f64::consts::FRAC_PI_2 - c.semi_angle().abs()).abs();
                    if margin >= 1.0e-7 {
                        let widen = 1.0e-3 * scale;
                        if wv.0.is_finite() && wv.0.abs() <= 1.0e-12 && out.1.0 >= wv.0 - 1.0e-12 {
                            out.1.0 -= widen;
                        }
                        if wv.1.is_finite() && wv.1.abs() <= 1.0e-12 && out.1.1 <= wv.1 + 1.0e-12 {
                            out.1.1 += widen;
                        }
                    }
                }
                out
            }
            None => base,
        }
    }

    fn anchor(&self) -> Point3<f64> {
        match self.surface {
            AnalyticSurface::Plane(x) => x.origin(),
            AnalyticSurface::Cylinder(x) => x.origin(),
            AnalyticSurface::Cone(x) => x.apex(),
            AnalyticSurface::Sphere(x) => x.center(),
            AnalyticSurface::Torus(x) => x.center(),
        }
    }

    fn extent_hint(&self) -> f64 {
        match self.surface {
            AnalyticSurface::Plane(_) | AnalyticSurface::Cone(_) => 10.0,
            AnalyticSurface::Cylinder(x) => x.radius() * 4.0 + 10.0,
            AnalyticSurface::Sphere(x) => x.radius() * 4.0 + 10.0,
            AnalyticSurface::Torus(x) => (x.major_radius() + x.minor_radius()) * 2.0 + 10.0,
        }
    }

    fn mesh_counts(&self) -> Option<(usize, usize)> {
        Some((15, 15))
    }

    fn has_caller_window(&self) -> bool {
        self.win.is_some()
    }
}

/// The marching tier for a pair of analytic surfaces carrying implicit
/// forms: the joint parametric walk over the two carriers' natural
/// domains. The reference's implicit-implicit tier builds its walking
/// lines on the same pair of surface parameters (the cylinder-cylinder
/// quartic path in particular splits at both carriers' seams).
fn march_pair(
    a: &AnalyticSurface,
    b: &AnalyticSurface,
    t: &Tolerances,
) -> Result<SurfacePairResult, IntersectError> {
    march_pair_win(a, b, t, None, None)
}

fn march_pair_win(
    a: &AnalyticSurface,
    b: &AnalyticSurface,
    t: &Tolerances,
    win_a: Option<(f64, f64, f64, f64)>,
    win_b: Option<(f64, f64, f64, f64)>,
) -> Result<SurfacePairResult, IntersectError> {
    let mut found = walk_pair_win(a, b, t, win_a, win_b)?;
    if let SurfacePairResult::Curves(curves) | SurfacePairResult::Mixed { curves, .. } = &mut found
    {
        for curve in curves {
            if let SectionCurve::Spline(walked) = curve
                && let Some(closer) = held_to_both(walked, a, b, 0.05 * t.linear)
            {
                *curve = closer;
            }
        }
    }
    Ok(found)
}

/// A walked section put through more points, until its middles between them
/// lie within `reach` of both surfaces. `None` where they do already, or the
/// surfaces run too near to parallel to say where it belongs.
fn held_to_both(
    walked: &ocad_geom::BSplineCurve,
    a: &AnalyticSurface,
    b: &AnalyticSurface,
    reach: f64,
) -> Option<SectionCurve> {
    const MOST: usize = 1024;
    let (on_a, on_b) = (ImplicitOf::of(a)?, ImplicitOf::of(b)?);
    let onto = |mut p: Point3<f64>| {
        for _ in 0..4 {
            let [(off_a, na), (off_b, nb)] = [&on_a, &on_b].map(|surface| {
                let slope = surface.gradient(p);
                let steep = slope.norm();
                (surface.value(p) / steep, slope / steep)
            });
            let lean = na.dot(&nb);
            let apart = 1.0 - lean * lean;
            if !apart.is_finite() || apart < 1.0e-6 {
                return None;
            }
            p -= na * ((off_a - lean * off_b) / apart) + nb * ((off_b - lean * off_a) / apart);
        }
        Some(p)
    };
    let mut curve = walked.clone();
    let mut closer = false;
    loop {
        let (from, to) = curve.domain();
        let mut at = curve.knots().to_vec();
        at.retain(|t| (from..=to).contains(t));
        at.dedup();
        let mut points = vec![curve.point(from).ok()?];
        let mut worst = 0.0_f64;
        for pair in at.windows(2) {
            let middle = curve.point(0.5 * (pair[0] + pair[1])).ok()?;
            let held = onto(middle)?;
            worst = worst.max((held - middle).norm());
            points.push(held);
            let end = curve.point(pair[1]).ok()?;
            points.push(if pair[1] == to { end } else { onto(end)? });
        }
        if worst <= reach || points.len() > MOST {
            return closer.then_some(SectionCurve::Spline(curve));
        }
        let Some(SectionCurve::Spline(next)) = polyline_to_spline(&points) else {
            return None;
        };
        (curve, closer) = (next, true);
    }
}

fn walk_pair_win(
    a: &AnalyticSurface,
    b: &AnalyticSurface,
    t: &Tolerances,
    win_a: Option<(f64, f64, f64, f64)>,
    win_b: Option<(f64, f64, f64, f64)>,
) -> Result<SurfacePairResult, IntersectError> {
    // The parametric side of the reference's implicit-parametric tier is
    // the non-quadric carrier (the torus), with the plane as the level
    // function; the torus parameter map covers the spindle branch.
    match (a, b) {
        (AnalyticSurface::Plane(_), AnalyticSurface::Torus(_)) => {
            let port = AnalyticPort::windowed(b, win_b);
            return crate::param_surface::march_imp_param_in(a, &port, t, None);
        }
        (AnalyticSurface::Torus(_), AnalyticSurface::Plane(_)) => {
            let port = AnalyticPort::windowed(a, win_a);
            return crate::param_surface::march_imp_param_in(b, &port, t, None);
        }
        _ => {}
    }
    // A plane's parameter frame has no seams: the level-set walk on the
    // plane's (u, v) domain carries the whole section as one closed curve
    // (the other carrier's implicit form is the level function).
    if let AnalyticSurface::Plane(_) = a {
        let port = AnalyticPort::windowed(a, win_a);
        return crate::param_surface::march_imp_param_in(b, &port, t, win_b);
    }
    if let AnalyticSurface::Plane(_) = b {
        let port = AnalyticPort::windowed(b, win_b);
        return crate::param_surface::march_imp_param_in(a, &port, t, win_a);
    }
    let both_cylinders = matches!(
        (a, b),
        (AnalyticSurface::Cylinder(_), AnalyticSurface::Cylinder(_))
    );
    let split_tangencies = both_cylinders || (win_a.is_none() && win_b.is_none());
    let split_windows = |s: &AnalyticSurface, win: Option<(f64, f64, f64, f64)>| {
        quasi_plane_cone_windows(s, win, t.linear)
    };
    let windows_a = split_windows(a, win_a);
    let windows_b = split_windows(b, win_b);
    let list_a: Vec<Option<(f64, f64, f64, f64)>> = match windows_a {
        Some(parts) => parts.into_iter().map(Some).collect(),
        None => vec![win_a],
    };
    let list_b: Vec<Option<(f64, f64, f64, f64)>> = match windows_b {
        Some(parts) => parts.into_iter().map(Some).collect(),
        None => vec![win_b],
    };
    let mut curves = Vec::new();
    let mut points = Vec::new();
    for wa in &list_a {
        for wb in &list_b {
            let pa = AnalyticPort::windowed(a, *wa);
            let pb = AnalyticPort::windowed(b, *wb);
            let result = if split_tangencies {
                crate::param_surface::march_param_pair_split(&pa, &pb, t)?
            } else {
                crate::param_surface::march_param_pair(&pa, &pb, t)?
            };
            match result {
                SurfacePairResult::Curves(cs) => curves.extend(cs),
                SurfacePairResult::Regions(cs) => curves.extend(cs),
                SurfacePairResult::Points(ps) => points.extend(ps),
                SurfacePairResult::Mixed {
                    curves: cs,
                    points: ps,
                } => {
                    curves.extend(cs);
                    points.extend(ps);
                }
                SurfacePairResult::Empty
                | SurfacePairResult::Same
                | SurfacePairResult::Tangent(_) => {}
            }
        }
    }
    Ok(match (curves.is_empty(), points.is_empty()) {
        (true, true) => SurfacePairResult::Empty,
        (false, true) => SurfacePairResult::Curves(curves),
        (true, false) => SurfacePairResult::Points(points),
        (false, false) => SurfacePairResult::Mixed { curves, points },
    })
}

/// The reference's quasi-plane cone preparation: a cone whose half angle
/// sits within the tolerance of a right angle is split across the apex
/// (the carrier's `v = 0`) into its two nappe windows before intersection
/// (the reference's surface-area trim split). `None` when the cone is not
/// quasi-plane or the window already lies on one side.
fn quasi_plane_cone_windows(
    s: &AnalyticSurface,
    win: Option<(f64, f64, f64, f64)>,
    tol: f64,
) -> Option<Vec<(f64, f64, f64, f64)>> {
    let AnalyticSurface::Cone(c) = s else {
        return None;
    };
    let margin = (std::f64::consts::FRAC_PI_2 - c.semi_angle().abs()).abs();
    if margin >= tol {
        return None;
    }
    let (u0, u1, v0, v1) =
        win.unwrap_or((0.0, std::f64::consts::TAU, f64::NEG_INFINITY, f64::INFINITY));
    if v1 < 0.0 || v0 > 0.0 {
        return None;
    }
    let lower_hi = v1.min(0.0);
    let upper_lo = v0.max(0.0);
    let mut parts = Vec::new();
    if lower_hi > v0 || (!v0.is_finite() && lower_hi.is_finite()) {
        parts.push((u0, u1, v0, lower_hi));
    }
    if v1 > upper_lo || (!v1.is_finite() && upper_lo.is_finite()) {
        parts.push((u0, u1, upper_lo, v1));
    }
    if parts.is_empty() { None } else { Some(parts) }
}

/// Stable names for the register (G-12).
fn kind_name(s: &AnalyticSurface) -> &'static str {
    match s {
        AnalyticSurface::Plane(_) => "plane",
        AnalyticSurface::Cylinder(_) => "cylinder",
        AnalyticSurface::Cone(_) => "cone",
        AnalyticSurface::Sphere(_) => "sphere",
        AnalyticSurface::Torus(_) => "torus",
    }
}

/// Plane-sphere: the exact section circle when the plane cuts the sphere,
/// the touch at tangency, `Empty` when the plane misses. The tangency band
/// is the radius' rounding unit rather than the caller's linear tolerance,
/// so a tiny loop whose squared radius sits far below `tol^2` still reports
/// its circle.
fn plane_sphere(pl: &Plane, s: &ocad_geom::Sphere) -> SurfacePairResult {
    let n = pl.normal();
    let r = s.radius();
    let gap = (s.center() - pl.origin()).dot(&n);
    let rounding = 4.0 * (r.next_up() - r);
    if (gap.abs() - r).abs() <= rounding {
        // The tangency degenerates to the touch point (the reference's
        // section-point output).
        return SurfacePairResult::Points(vec![s.center() - gap * n]);
    }
    if gap.abs() >= r {
        return SurfacePairResult::Empty;
    }
    let r_section2 = r * r - gap * gap;
    let center = s.center() - gap * n;
    let (x_dir, y_dir) = in_plane_frame(n);
    match Circle3::try_new(center, x_dir, y_dir, r_section2.sqrt()) {
        Ok(circle) => SurfacePairResult::Curves(vec![SectionCurve::Circle(circle)]),
        Err(_) => SurfacePairResult::Empty,
    }
}

/// Plane-torus: the reference analytic solver's two coaxial arms —
/// the plane perpendicular to the torus axis (one circle on the tangent
/// ring, two when the cut crosses the tube, empty outside), and the
/// plane containing the axis through the torus center (two circles of
/// the tube radius). Any other arrangement falls through to marching
/// (`None`).
fn plane_torus(pl: &Plane, tor: &ocad_geom::Torus, t: &Tolerances) -> Option<SurfacePairResult> {
    // The reference solver's radial-delta tolerance.
    const EPS_DELTA_RADIUS: f64 = 1.0e-13;
    let r_min = tor.minor_radius();
    let r_maj = tor.major_radius();
    if r_min >= r_maj {
        return None;
    }
    let n = pl.normal();
    let axis = tor.z_dir();
    let parallel = axis.cross(&n).norm() <= t.angular;
    if parallel {
        // Plane perpendicular to the torus axis: signed distance of the
        // center to the plane; circles at R_maj +/- sqrt(r_min^2 - d^2).
        let dist = (tor.center() - pl.origin()).dot(&n);
        let dr = dist.abs() - r_min;
        if dr > EPS_DELTA_RADIUS {
            return Some(SurfacePairResult::Empty);
        }
        let dist = if dr.abs() < EPS_DELTA_RADIUS {
            if dist < 0.0 { -r_min } else { r_min }
        } else {
            dist
        };
        let center = tor.center() - n * dist;
        let dt = (r_min * r_min - dist * dist).abs().sqrt();
        let (x_dir, y_dir) = in_plane_frame(n);
        let mut curves = Vec::new();
        for radius in [r_maj + dt, r_maj - dt] {
            if curves.is_empty() || (dr < -EPS_DELTA_RADIUS && dt > t.linear) {
                if let Ok(circle) = Circle3::try_new(center, x_dir, y_dir, radius) {
                    curves.push(SectionCurve::Circle(circle));
                }
                if dr.abs() < EPS_DELTA_RADIUS {
                    break;
                }
            }
        }
        return Some(SurfacePairResult::Curves(curves));
    }
    let normal = !parallel && axis.dot(&n).abs() <= t.angular;
    if !normal {
        return None;
    }
    // Plane containing the axis direction: only the plane through the
    // torus center gives analytic circles (two tubes).
    let dist = (tor.center() - pl.origin()).dot(&n).abs();
    if dist > 1.0e-14 {
        return None;
    }
    let a_dir = axis.cross(&n).normalize();
    let (x_dir, y_dir) = in_plane_frame(n);
    let mut curves = Vec::new();
    for side in [1.0, -1.0] {
        let center = tor.center() + a_dir * (r_maj * side);
        if let Ok(circle) = Circle3::try_new(center, x_dir, y_dir, r_min) {
            curves.push(SectionCurve::Circle(circle));
        }
    }
    Some(SurfacePairResult::Curves(curves))
}

/// Plane-plane: transversal pairs give the exact line
/// `direction = n1 x n2`; parallel pairs are either coincident (`Same`) or
/// disjoint (`Empty`). There is no tangency concept between planes.
fn plane_plane(p1: &Plane, p2: &Plane, t: &Tolerances) -> SurfacePairResult {
    let n1 = p1.normal();
    let n2 = p2.normal();
    let cross = n1.cross(&n2);
    if cross.norm() <= t.angular {
        // Parallel: coincident when a point of one lies on the other.
        let gap = (p2.origin() - p1.origin()).dot(&n1);
        if t.is_zero(gap) {
            SurfacePairResult::Same
        } else {
            SurfacePairResult::Empty
        }
    } else {
        let direction = cross.normalize();
        // A point on both planes: the standard triple-product formula
        // p = ((d1 n2 - d2 n1) x (n1 x n2)) / |n1 x n2|^2 with di = ni . pi.
        let d1 = n1.dot(&p1.origin().coords);
        let d2 = n2.dot(&p2.origin().coords);
        let point = ((d1 * n2 - d2 * n1).cross(&cross)) / cross.norm_squared();
        match Line3::try_new(nalgebra::Point3::from(point), direction) {
            Ok(line) => SurfacePairResult::Curves(vec![SectionCurve::Line(line)]),
            Err(_) => SurfacePairResult::Empty,
        }
    }
}

/// Sphere-sphere: the Apollonius radical-plane circle exactly
/// (transversal overlap), the touch point (tangency), `Same` for the
/// coincident carrier (the windowed region ring comes from the tail
/// post-process), `Empty` otherwise.
fn sphere_sphere(
    s1: &ocad_geom::Sphere,
    s2: &ocad_geom::Sphere,
    t: &Tolerances,
) -> SurfacePairResult {
    let d_vec = s2.center() - s1.center();
    let d = d_vec.norm();
    let (r1, r2) = (s1.radius(), s2.radius());
    let (r_min, r_max) = if r1 > r2 { (r2, r1) } else { (r1, r2) };
    // The reference's globe-globe solver mirrors the tolerance gates
    // exactly: identical carriers inside the tolerance, concentric
    // distinct radii empty, internal tangency (within tolerance) a point,
    // separated or nested pairs empty, and every remaining pair the
    // radical-plane circle — near external tangency keeps the tiny
    // positive-radius circle; only a circle under 0.01 confusion
    // collapses to a point.
    if d <= t.linear && (r1 - r2).abs() <= t.linear {
        return SurfacePairResult::Same;
    }
    if d <= t.linear {
        return SurfacePairResult::Empty;
    }
    let dir = d_vec / d;
    // What the rounding of the centers adds to a touch would open it into a
    // circle as wide as its root.
    let rounding =
        8.0 * f64::EPSILON * (s1.center().coords.norm() + s2.center().coords.norm() + r1 + r2);
    let t_internal = r_max - d - r_min;
    if t_internal >= -rounding && t_internal <= t.linear {
        let along = if r1 == r_max {
            (r1 + (r2 + d)) * 0.5
        } else {
            (-r1 + (d - r2)) * 0.5
        };
        return SurfacePairResult::Points(vec![s1.center() + dir * along]);
    }
    if d > r1 + r2 + t.linear || r_max > d + r_min + t.linear {
        return SurfacePairResult::Empty;
    }
    let mut alpha = 0.5 * (r1 * r1 - r2 * r2 + d * d) / d;
    let beta_sq = r1 * r1 - alpha * alpha;
    let beta = if beta_sq > 0.0 { beta_sq.sqrt() } else { 0.0 };
    if beta <= 1.0e-9 || d >= r1 + r2 - rounding {
        alpha = (r1 + (d - r2)) * 0.5;
        return SurfacePairResult::Points(vec![s1.center() + dir * alpha]);
    }
    let center = s1.center() + dir * alpha;
    let (x_dir, y_dir) = in_plane_frame(dir);
    match Circle3::try_new(center, x_dir, y_dir, beta) {
        Ok(circle) => SurfacePairResult::Curves(vec![SectionCurve::Circle(circle)]),
        Err(_) => SurfacePairResult::Empty,
    }
}

/// Sphere-cylinder, the center-on-axis closed form (the dispatch arm
/// rejects off-axis centers to the march tier first): the height
/// circles sit at `h = h_c +- sqrt(R_s^2 - R_c^2)`; wall tangency
/// (`R_s ~ R_c`) rides one tangent circle (the reference's tgline).
fn sphere_cylinder(
    s: &ocad_geom::Sphere,
    cy: &Cylinder,
    t: &Tolerances,
) -> Result<SurfacePairResult, IntersectError> {
    let a = cy.axis().normalize();
    let delta = s.center() - cy.origin();
    let h_c = delta.dot(&a);
    let (r_s, r_c) = (s.radius(), cy.radius());
    if r_s < r_c - t.linear {
        return Ok(SurfacePairResult::Empty);
    }
    let discriminant = r_s * r_s - r_c * r_c;
    if discriminant <= (1.0e-13 * r_c * r_c).max(t.linear * t.linear) {
        // Wall tangency: the equator circle of the sphere rides the
        // cylinder.
        let (x_dir, y_dir) = in_plane_frame(a);
        let center = s.center();
        return match Circle3::try_new(center, x_dir, y_dir, r_s) {
            Ok(circle) => Ok(SurfacePairResult::Tangent(vec![SectionCurve::Circle(
                circle,
            )])),
            Err(_) => Ok(SurfacePairResult::Empty),
        };
    }
    let h = discriminant.sqrt();
    let (x_dir, y_dir) = in_plane_frame(a);
    let mut curves = Vec::new();
    let base = cy.origin() + a * h_c;
    for signed in [-h, h] {
        let center = base + a * signed;
        if let Ok(circle) = Circle3::try_new(center, x_dir, y_dir, r_c) {
            curves.push(SectionCurve::Circle(circle));
        }
    }
    if curves.is_empty() {
        return Ok(SurfacePairResult::Empty);
    }
    Ok(SurfacePairResult::Curves(curves))
}

/// Plane-cylinder with the axis perpendicular to the plane (a section
/// circle), parallel to the plane (zero, one, or two rulings), or oblique
/// (an ellipse: unsupported here, algebra tier).
fn plane_cylinder(
    pl: &Plane,
    cy: &Cylinder,
    t: &Tolerances,
    height: f64,
) -> Result<SurfacePairResult, IntersectError> {
    const ANGULAR_FLOOR: f64 = 1.0e-8;
    let n = pl.normal();
    let axis = cy.axis();
    let dot = axis.dot(&n);
    let alignment = dot.abs();
    let radius = cy.radius();
    let tol = t.linear;
    let mut parallel_tol = ANGULAR_FLOOR;
    let mut linear_tol = tol;
    let mut adjust_direction = false;
    // Nearly parallel axes count as parallel when their deviation over
    // the cylindrical face height fits the linear tolerance; the resulting
    // ruling directions then follow points shifted along the axis (the
    // reference quadric solver's near-parallel arm).
    let axis_angle = dot.clamp(-1.0, 1.0).acos();
    if axis_angle > std::f64::consts::FRAC_PI_4 {
        let deviation = (axis_angle - std::f64::consts::FRAC_PI_2).abs();
        if deviation > ANGULAR_FLOOR {
            let sine = deviation.sin().abs();
            let tolerance_delta = (sine - tol).abs();
            if tolerance_delta < tol || (height > 0.0 && sine * height < 2.0 * tol) {
                parallel_tol = sine * 2.0;
                linear_tol = tol.max(sine * height * 1.01);
                adjust_direction = true;
            }
        }
    }
    let parallel = alignment < parallel_tol
        && (height <= 0.0 || alignment == 0.0 || height * alignment <= linear_tol);
    if parallel {
        let dist = (cy.origin() - pl.origin()).dot(&n);
        let foot = cy.origin() - dist * n;
        if (dist.abs() - radius).abs() < tol {
            let dir = if adjust_direction {
                let shifted = cy.origin() + axis * 100.0;
                let shifted_dist = (shifted - pl.origin()).dot(&n);
                let projected = shifted - shifted_dist * n;
                (projected - foot).normalize()
            } else {
                axis
            };
            if dir.norm() <= 1.0e-300 {
                return Ok(SurfacePairResult::Empty);
            }
            match Line3::try_new(foot, dir) {
                Ok(line) => Ok(SurfacePairResult::Tangent(vec![SectionCurve::Line(line)])),
                Err(_) => Ok(SurfacePairResult::Empty),
            }
        } else if dist.abs() < radius {
            let h2 = radius * radius - dist * dist;
            if h2 <= 0.0 {
                return Ok(SurfacePairResult::Empty);
            }
            let half_gap = h2.sqrt();
            let Some(side_axis) = axis.cross(&n).try_normalize(1.0e-14) else {
                return Ok(SurfacePairResult::Empty);
            };
            let p1 = foot - side_axis * half_gap;
            let p2 = foot + side_axis * half_gap;
            let (dir1, dir2) = if adjust_direction {
                let shifted = cy.origin() + axis * 100.0;
                let shifted_dist = (shifted - pl.origin()).dot(&n);
                let arg = radius * radius - shifted_dist * shifted_dist;
                let shifted_half = if arg > 0.0 { arg.sqrt() } else { 0.0 };
                let projected = shifted - shifted_dist * n;
                let pp1 = projected - side_axis * shifted_half;
                let pp2 = projected + side_axis * shifted_half;
                ((pp1 - p1).normalize(), (pp2 - p2).normalize())
            } else {
                (axis, axis)
            };
            let mut curves = Vec::new();
            for (anchor, direction) in [(p1, dir1), (p2, dir2)] {
                if direction.norm() <= 1.0e-300 {
                    continue;
                }
                if let Ok(line) = Line3::try_new(anchor, direction) {
                    curves.push(SectionCurve::Line(line));
                }
            }
            if curves.is_empty() {
                Ok(SurfacePairResult::Empty)
            } else {
                Ok(SurfacePairResult::Curves(curves))
            }
        } else {
            Ok(SurfacePairResult::Empty)
        }
    } else {
        let cos_phi = dot;
        let center = cy.origin() + axis * ((pl.origin() - cy.origin()).dot(&n) / cos_phi);
        let axey = n.cross(&axis);
        let sint = axey.norm();
        if sint < tol / radius {
            let (x_dir, y_dir) = (cy.x_dir(), cy.y_dir());
            match Circle3::try_new(center, x_dir, y_dir, radius) {
                Ok(circle) => Ok(SurfacePairResult::Curves(vec![SectionCurve::Circle(
                    circle,
                )])),
                Err(_) => Ok(SurfacePairResult::Empty),
            }
        } else {
            let major_dir = (axis - n * cos_phi).normalize();
            let minor_dir = major_dir.cross(&n);
            let major = radius / cos_phi.abs();
            let ellipse =
                Ellipse3::try_new(center, major_dir, minor_dir, major, radius).map_err(|_| {
                    IntersectError::UnsupportedPair {
                        a: "plane",
                        b: "cylinder",
                    }
                })?;
            Ok(SurfacePairResult::Curves(vec![SectionCurve::Ellipse(
                ellipse,
            )]))
        }
    }
}

/// Cylinder-cylinder with parallel axes: coaxial pairs are same-or-empty,
/// parallel pairs give the two common rulings of the overlapping lens,
/// tangent distances report [`SurfacePairResult::Tangent`]. Non-parallel
/// axes are the quartic algebra tier (unsupported here).
fn cylinder_cylinder_parallel(c1: &Cylinder, c2: &Cylinder, t: &Tolerances) -> SurfacePairResult {
    if c1.axis().dot(&c2.axis()).abs() < 1.0 - t.angular {
        // Non-parallel axes are the quartic algebra tier.
        return SurfacePairResult::Empty;
    }
    let a1 = c1.axis();
    // Perpendicular distance between the two axis lines.
    let delta = c2.origin() - c1.origin();
    let along = delta.dot(&a1);
    let perp = delta - along * a1;
    let dist = perp.norm();
    let (r1, r2) = (c1.radius(), c2.radius());
    if t.is_zero(dist) {
        // Coaxial: equal radii mean the lateral surfaces coincide.
        if t.within(r1, r2) {
            SurfacePairResult::Same
        } else {
            SurfacePairResult::Empty
        }
    } else if dist > r1 + r2 + t.linear || dist < (r1 - r2).abs() - t.linear {
        SurfacePairResult::Empty
    } else if t.within(dist, r1 + r2) || t.within(dist, (r1 - r2).abs()) {
        // The shared ruling (the reference's tgline): the contact line
        // runs along the axes through the touch point.
        let touch = c1.origin() + perp * (r1 / dist);
        match Line3::try_new(touch, a1) {
            Ok(line) => SurfacePairResult::Tangent(vec![SectionCurve::Line(line)]),
            Err(_) => SurfacePairResult::Empty,
        }
    } else {
        // Two rulings through the lens: intersect the cross-plane circles.
        // 2D circle-circle with centers o1 = 0, o2 = perp.
        let d = dist;
        let a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
        let h2 = r1 * r1 - a * a;
        let e = perp / d;
        // Perpendicular to e inside the cross-plane: the axis cross e.
        let foot = a1.cross(&e);
        let base = a * e;
        let h = h2.sqrt();
        let make = |side: f64| {
            let p = c1.origin() + base + side * h * foot;
            Line3::try_new(p, a1).ok().map(SectionCurve::Line)
        };
        let curves: Vec<_> = [make(1.0), make(-1.0)].into_iter().flatten().collect();
        SurfacePairResult::Curves(curves)
    }
}

/// The reference's infinite-section-curve limit: the non-analytical
/// cylinder pair solver estimates the boundary parameter range of the
/// quartic and fails the whole operation when it exceeds 1e5 radii. For
/// nearly parallel axes the range scales as the radii over the axis
/// angle, so the condition reduces to that estimate against the bound.
fn cylinder_cylinder_infinite_extent(c1: &Cylinder, c2: &Cylinder, t: &Tolerances) -> bool {
    let a1 = c1.axis();
    let a2 = c2.axis();
    let cross = a1.cross(&a2).norm();
    if cross <= t.angular || cross >= 0.05 {
        return false;
    }
    let (r1, r2) = (c1.radius(), c2.radius());
    let extent = 2.0 * (r1 + r2) / cross;
    if extent <= 1.0e5 * r1.max(r2) {
        return false;
    }
    // The axes must be close enough to intersect somewhere: the skew
    // distance between the axis lines stays within the radii sum.
    let delta = c2.origin() - c1.origin();
    let dot = a1.dot(&a2);
    let denom = 1.0 - dot * dot;
    if denom <= 1.0e-30 {
        return false;
    }
    let s = (delta.dot(&a1) - dot * delta.dot(&a2)) / denom;
    let u = (dot * delta.dot(&a1) - delta.dot(&a2)) / denom;
    let p1 = c1.origin() + a1 * s;
    let p2 = c2.origin() + a2 * u;
    (p2 - p1).norm() <= r1 + r2 + t.linear
}

/// Equal-radius non-parallel cylinders whose axes intersect: the two
/// bisector-plane ellipses of the reference's quadric-quadric solver. The
/// plane normals are the normalized axis sum and difference, the major
/// axis is the other diagonal, and the two semi-axes are `R / |cos(A/2)|`
/// (sum plane) and `R / |sin(A/2)|` (difference plane) with the cylinder
/// radius as the minor semi-axis. `None` when the configuration is not
/// the coincident-radius intersecting-axis family.
fn cylinder_cylinder_equal_radius_ellipses(
    c1: &Cylinder,
    c2: &Cylinder,
    t: &Tolerances,
) -> Option<SurfacePairResult> {
    let (r1, r2) = (c1.radius(), c2.radius());
    let r_max = r1.max(r2);
    if r_max <= 1.0e-30 || (r1 - r2).abs() / r_max > 1.0e-13 {
        return None;
    }
    let a1 = c1.axis();
    let a2 = c2.axis();
    let cross = a1.cross(&a2);
    let cross_norm = cross.norm();
    if cross_norm <= t.angular {
        return None;
    }
    // Closest points of the two axis lines: a coplanar pair meets at the
    // shared point, a skew pair has a nonzero gap.
    let delta = c2.origin() - c1.origin();
    let a1_dot_a2 = a1.dot(&a2);
    let denom = 1.0 - a1_dot_a2 * a1_dot_a2;
    if denom <= 1.0e-30 {
        return None;
    }
    let s = (delta.dot(&a1) - a1_dot_a2 * delta.dot(&a2)) / denom;
    let u = (a1_dot_a2 * delta.dot(&a1) - delta.dot(&a2)) / denom;
    let foot1 = c1.origin() + a1 * s;
    let foot2 = c2.origin() + a2 * u;
    let gap = (foot2 - foot1).norm();
    let scale = 1.0 + foot1.coords.norm().max(foot2.coords.norm());
    if gap > 1.0e-12 * scale {
        return None;
    }
    let sum = a1 + a2;
    let diff = a1 - a2;
    let (sum_n, diff_n) = (sum.norm(), diff.norm());
    if sum_n <= 1.0e-12 || diff_n <= 1.0e-12 {
        return None;
    }
    let d_sum = sum / sum_n;
    let d_diff = diff / diff_n;
    let half_angle = 0.5 * ocad_math::deterministic::acos(a1_dot_a2.clamp(-1.0, 1.0));
    let cos_half = ocad_math::deterministic::cos(half_angle);
    let sin_half = ocad_math::deterministic::sin(half_angle);
    if cos_half <= 1.0e-12 || sin_half <= 1.0e-12 {
        return None;
    }
    let center = foot1;
    let radius = 0.5 * (r1 + r2);
    // Plane 1: normal along the axis sum, major axis along the difference.
    let ellipse1 = Ellipse3::try_new(
        center,
        d_diff,
        d_sum.cross(&d_diff),
        radius / cos_half,
        radius,
    )
    .ok()
    .map(SectionCurve::Ellipse);
    // Plane 2: normal along the axis difference, major axis along the sum.
    let ellipse2 = Ellipse3::try_new(
        center,
        d_sum,
        d_diff.cross(&d_sum),
        radius / sin_half,
        radius,
    )
    .ok()
    .map(SectionCurve::Ellipse);
    match (ellipse1, ellipse2) {
        (Some(e1), Some(e2)) => Some(SurfacePairResult::Curves(vec![e1, e2])),
        (Some(e), None) | (None, Some(e)) => Some(SurfacePairResult::Curves(vec![e])),
        (None, None) => None,
    }
}

/// The two tangent-node parameters of the equal-radius intersecting-axis
/// cylinder pair's bisector ellipses (quarter turns of the conic frame);
/// `None` for every other pair. The clip stage splits admitted ellipse
/// pieces at these nodes, matching the reference's multiple-point vertices.
pub fn cylinder_cylinder_ellipse_nodes(
    a: &AnalyticSurface,
    b: &AnalyticSurface,
    t: &Tolerances,
) -> Option<[f64; 2]> {
    match (a, b) {
        (AnalyticSurface::Cylinder(c1), AnalyticSurface::Cylinder(c2)) => {
            if c1.axis().cross(&c2.axis()).norm() < t.angular {
                return None;
            }
            cylinder_cylinder_equal_radius_ellipses(c1, c2, t)
                .is_some()
                .then_some([
                    std::f64::consts::FRAC_PI_2,
                    3.0 * std::f64::consts::FRAC_PI_2,
                ])
        }
        _ => None,
    }
}

/// One cylinder-cylinder explicit parameterization: the linear elimination
/// of the two axial parameters reduces the coincidence system to
/// `cos(u2 - phi2) = m cos(u1 - psi) + c` (the reference solver's
/// cylindrical trig reduction). `params` returns `(u2, v1, v2)` for a
/// chosen branch sign at `u1`.
struct CyCyEquation {
    axis1: [f64; 3],
    axis2_neg: [f64; 3],
    a1: Vector3<f64>,
    b1: Vector3<f64>,
    a2: Vector3<f64>,
    b2: Vector3<f64>,
    d: Vector3<f64>,
    i: usize,
    j: usize,
    det: f64,
    phi2: f64,
    m: f64,
    c: f64,
    psi: f64,
}

impl CyCyEquation {
    fn g(&self, u1: f64) -> f64 {
        use ocad_math::deterministic::cos;
        self.m * cos(u1 - self.psi) + self.c
    }

    fn params(&self, u1: f64, sign: f64) -> (f64, f64, f64) {
        self.params_with_g(u1, sign, self.g(u1))
    }

    /// [`Self::params`] with `g(u1)` given: at a joint of the two branches
    /// (`g = ±1`) the caller passes the exact value.
    fn params_with_g(&self, u1: f64, sign: f64, g: f64) -> (f64, f64, f64) {
        use ocad_math::deterministic::{acos, cos, sin};
        let g = g.clamp(-1.0, 1.0);
        let u2 = self.phi2 + sign * acos(g);
        let r =
            self.a1 * cos(u1) + self.b1 * sin(u1) + self.a2 * cos(u2) + self.b2 * sin(u2) + self.d;
        let comp = |v: &Vector3<f64>, k: usize| -> f64 { v[k] };
        let l1 = (comp(&r, self.i) * self.axis2_neg[self.j]
            - comp(&r, self.j) * self.axis2_neg[self.i])
            / self.det;
        let l2 = (self.axis1[self.i] * comp(&r, self.j) - self.axis1[self.j] * comp(&r, self.i))
            / self.det;
        (u2, l1, l2)
    }
}

fn cycy_equation(c1: &Cylinder, c2: &Cylinder) -> Option<CyCyEquation> {
    let z1 = c1.axis();
    let z2 = c2.axis();
    let axis1 = [z1.x, z1.y, z1.z];
    let axis2_neg = [-z2.x, -z2.y, -z2.z];
    let (r1, r2) = (c1.radius(), c2.radius());
    let a1 = c1.x_dir() * (-r1);
    let b1 = c1.y_dir() * (-r1);
    let a2 = c2.x_dir() * r2;
    let b2 = c2.y_dir() * r2;
    let d = c2.origin() - c1.origin();
    let pairs = [(0usize, 1usize), (1, 2), (0, 2)];
    let mut best = (0usize, 1usize, 0.0f64);
    for &(i, j) in &pairs {
        let det = axis1[i] * axis2_neg[j] - axis1[j] * axis2_neg[i];
        if det.abs() > best.2.abs() {
            best = (i, j, det);
        }
    }
    let (i, j, det) = best;
    if det.abs() <= 1.0e-12 {
        return None;
    }
    let k = (0usize..3).find(|&k| k != i && k != j)?;
    let comp = |v: &Vector3<f64>, k: usize| -> f64 { v[k] };
    let l1 = |v: Vector3<f64>| -> f64 {
        (comp(&v, i) * axis2_neg[j] - comp(&v, j) * axis2_neg[i]) / det
    };
    let l2 = |v: Vector3<f64>| -> f64 { (axis1[i] * comp(&v, j) - axis1[j] * comp(&v, i)) / det };
    let a1c = l1(a1) * axis1[k] + l2(a1) * axis2_neg[k] - comp(&a1, k);
    let a1s = l1(b1) * axis1[k] + l2(b1) * axis2_neg[k] - comp(&b1, k);
    let a2c = l1(a2) * axis1[k] + l2(a2) * axis2_neg[k] - comp(&a2, k);
    let a2s = l1(b2) * axis1[k] + l2(b2) * axis2_neg[k] - comp(&b2, k);
    let d0 = l1(d) * axis1[k] + l2(d) * axis2_neg[k] - comp(&d, k);
    let amp2 = (a2c * a2c + a2s * a2s).sqrt();
    let scale = 1.0 + a1c.abs() + a1s.abs() + a2c.abs() + a2s.abs() + d0.abs();
    if !amp2.is_finite() || amp2 <= 1.0e-30 * scale {
        return None;
    }
    let phi2 = ocad_math::deterministic::atan2(a2s, a2c);
    let bc = -a1c / amp2;
    let bs = -a1s / amp2;
    let c = -d0 / amp2;
    let m = (bc * bc + bs * bs).sqrt();
    let psi = if m > 0.0 {
        ocad_math::deterministic::atan2(bs, bc)
    } else {
        0.0
    };
    if !m.is_finite() || !c.is_finite() || m <= 1.0e-14 * (1.0 + c.abs()) {
        return None;
    }
    Some(CyCyEquation {
        axis1,
        axis2_neg,
        a1,
        b1,
        a2,
        b2,
        d,
        i,
        j,
        det,
        phi2,
        m,
        c,
        psi,
    })
}

/// The `u` values in `[lo, hi]` where `g(u) = val`; a near-tangent extremum
/// (`|rhs|` within rounding of 1) collapses to its single touch point.
fn cycy_g_roots(eq: &CyCyEquation, val: f64, lo: f64, hi: f64) -> Vec<f64> {
    use ocad_math::deterministic::acos;
    const TAU: f64 = std::f64::consts::TAU;
    let mut out = Vec::new();
    if eq.m <= 1.0e-300 {
        return out;
    }
    let rhs = (val - eq.c) / eq.m;
    if !rhs.is_finite() || rhs > 1.0 + 1.0e-12 || rhs < -1.0 - 1.0e-12 {
        return out;
    }
    let bases = if rhs >= 1.0 - 1.0e-12 {
        vec![eq.psi]
    } else if rhs <= -1.0 + 1.0e-12 {
        vec![eq.psi + std::f64::consts::PI]
    } else {
        let th = acos(rhs);
        vec![eq.psi + th, eq.psi - th]
    };
    for base in bases {
        let k0 = ((lo - base - 1.0e-12) / TAU).ceil() as i64;
        let k1 = ((hi - base + 1.0e-12) / TAU).floor() as i64;
        for k in k0..=k1 {
            let u = base + k as f64 * TAU;
            if u >= lo - 1.0e-11 && u <= hi + 1.0e-11 {
                out.push(u.clamp(lo, hi));
            }
        }
    }
    out.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
    let mut dedup: Vec<f64> = Vec::new();
    for u in out {
        if dedup
            .last()
            .is_none_or(|last| (u - last).abs() > 1.0e-10 * (1.0 + u.abs()))
        {
            dedup.push(u);
        }
    }
    dedup
}

/// The total `u` measure where `|g(u)| <= 1` over one natural turn: the
/// reference solver uses the larger of the two parameterization directions
/// as the curve parameter.
fn cycy_valid_measure(eq: &CyCyEquation) -> f64 {
    const TAU: f64 = std::f64::consts::TAU;
    let mut cuts = vec![0.0, TAU];
    cuts.extend(cycy_g_roots(eq, 1.0, 0.0, TAU));
    cuts.extend(cycy_g_roots(eq, -1.0, 0.0, TAU));
    cuts.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
    let mut measure = 0.0;
    for pair in cuts.windows(2) {
        if pair[1] - pair[0] <= 1.0e-14 {
            continue;
        }
        let mid = 0.5 * (pair[0] + pair[1]);
        if eq.g(mid).abs() <= 1.0 + 1.0e-9 {
            measure += pair[1] - pair[0];
        }
    }
    measure
}

struct CyCyWindow {
    u: (f64, f64),
    v: (f64, f64),
}

fn cycy_window(win: Option<(f64, f64, f64, f64)>) -> Option<CyCyWindow> {
    const TAU: f64 = std::f64::consts::TAU;
    let (mut u0, mut u1, v0, v1) = match win {
        Some((u0, u1, v0, v1)) => (u0, u1, v0, v1),
        None => (0.0, TAU, f64::NEG_INFINITY, f64::INFINITY),
    };
    if !u0.is_finite() || !u1.is_finite() {
        u0 = 0.0;
        u1 = TAU;
    }
    if u1 < u0 {
        std::mem::swap(&mut u0, &mut u1);
    }
    if u1 - u0 > TAU {
        u1 = u0 + TAU;
    }
    if u1 - u0 <= 1.0e-14 {
        return None;
    }
    Some(CyCyWindow {
        u: (u0, u1),
        v: (v0, v1),
    })
}

fn range_admits(x: f64, range: (f64, f64), eps: f64) -> bool {
    if range.0.is_finite() && x < range.0 - eps {
        return false;
    }
    if range.1.is_finite() && x > range.1 + eps {
        return false;
    }
    true
}

fn periodic_u_admits(x: f64, range: (f64, f64)) -> bool {
    const TAU: f64 = std::f64::consts::TAU;
    let width = range.1 - range.0;
    if width >= TAU - 1.0e-10 {
        return true;
    }
    let d = (x - range.0).rem_euclid(TAU);
    d <= width + 1.0e-12 * (1.0 + TAU)
}

/// The parameter of one branch between two cuts `a < b` of the first
/// cylinder's angle, as a smooth function of `tau` in `[0, 1]`.
///
/// Where the branch ends at a joint (`g = ±1`) its points move as the square
/// root of the distance in angle, which no polynomial in the angle follows;
/// a map that arrives there at zero speed makes them smooth in `tau`.
#[derive(Clone, Copy)]
struct BranchMap {
    a: f64,
    b: f64,
    joint_a: bool,
    joint_b: bool,
}

impl BranchMap {
    fn angle(&self, tau: f64) -> f64 {
        let width = self.b - self.a;
        match (self.joint_a, self.joint_b) {
            (true, true) => {
                let half = ocad_math::deterministic::sin(0.5 * std::f64::consts::PI * tau);
                self.a + width * half * half
            }
            (true, false) => self.a + width * tau * tau,
            (false, true) => self.b - width * (1.0 - tau) * (1.0 - tau),
            (false, false) => self.a + width * tau,
        }
    }

    fn tau(&self, u: f64) -> f64 {
        let x = ((u - self.a) / (self.b - self.a)).clamp(0.0, 1.0);
        match (self.joint_a, self.joint_b) {
            (true, true) => {
                2.0 * std::f64::consts::FRAC_1_PI * ocad_math::deterministic::asin(x.sqrt())
            }
            (true, false) => x.sqrt(),
            (false, true) => 1.0 - (1.0 - x).sqrt(),
            (false, false) => x,
        }
    }
}

/// The most samples one branch arc is fitted through.
const BRANCH_SAMPLES: usize = 1025;

/// One explicit branch arc from `s0` to `s1`, fitted by a clamped cubic
/// spline through exact curve points at their arc lengths.
///
/// Every span whose midpoint lies off the spline by more than the
/// resolution target is halved until none is left, so the samples gather
/// where the arc turns sharply.
fn cycy_branch_spline(
    eval: &dyn Fn(f64) -> Option<Point3<f64>>,
    map: &BranchMap,
    s0: f64,
    s1: f64,
    scale: f64,
    tolerance: f64,
) -> Option<SectionCurve> {
    // A finer aim runs out of samples halfway through a refinement, and what
    // it leaves is worse.
    const FINEST: f64 = 1.0e-8;
    // Trimmed edges end on the fit, so their gaps at a vertex are its error:
    // a tenth of the nanometre the checker allows a unit-sized face, and
    // well within the tolerance however large the cylinders are.
    // Far from the origin the points themselves are rounded more coarsely
    // than that, and a finer fit would follow the rounding.
    let far = eval(s0)?.coords.amax();
    let target = (1.0e-10 * (1.0 + scale))
        .min((0.1 * tolerance).max(FINEST))
        .max(32.0 * f64::EPSILON * far);
    let (tau0, tau1) = (map.tau(s0), map.tau(s1));
    let at = |tau: f64| eval(map.angle(tau).clamp(s0, s1));
    let homogeneous =
        |p: Point3<f64>| -> nalgebra::Vector4<f64> { nalgebra::Vector4::new(p.x, p.y, p.z, 1.0) };
    let first = 17usize;
    // The samples, and the exact point halfway (in `tau`) along each span.
    let mut samples: Vec<(f64, Point3<f64>)> = Vec::with_capacity(first);
    for k in 0..first {
        let tau = tau0 + (tau1 - tau0) * k as f64 / (first - 1) as f64;
        let point = match k {
            0 => eval(s0)?,
            k if k == first - 1 => eval(s1)?,
            _ => at(tau)?,
        };
        samples.push((tau, point));
    }
    let mut middles: Vec<Point3<f64>> = samples
        .windows(2)
        .map(|pair| at(0.5 * (pair[0].0 + pair[1].0)))
        .collect::<Option<_>>()?;
    loop {
        // Richardson's correction of the chord sums: the length of each span
        // to fifth order, so that uneven spans do not kink the parameter.
        let mut lengths = Vec::with_capacity(samples.len());
        lengths.push(0.0f64);
        for (pair, middle) in samples.windows(2).zip(&middles) {
            let halves = (middle - pair[0].1).norm() + (pair[1].1 - middle).norm();
            let whole = (pair[1].1 - pair[0].1).norm();
            lengths.push(lengths[lengths.len() - 1] + (4.0 * halves - whole) / 3.0);
        }
        let total = lengths[lengths.len() - 1];
        if !(total.is_finite() && total > 1.0e-12) {
            return None;
        }
        let points: Vec<_> = samples.iter().map(|&(_, p)| homogeneous(p)).collect();
        let spline =
            ocad_geom::interpolate::interpolate_curve_with_params(&points, &lengths).ok()?;
        let mut coarse = Vec::with_capacity(middles.len());
        for (k, middle) in middles.iter().enumerate() {
            let before = (middle - samples[k].1).norm();
            let after = (samples[k + 1].1 - middle).norm();
            let share = before / (before + after);
            let t = lengths[k] + (lengths[k + 1] - lengths[k]) * share;
            let (point, speed) = spline.point_and_derivative(t).ok()?;
            let off = middle - point;
            let along = off.dot(&speed) / speed.norm_squared().max(f64::MIN_POSITIVE);
            coarse.push((off - speed * along).norm() > target);
        }
        let halved = coarse.iter().filter(|&&coarse| coarse).count();
        if halved == 0 || samples.len() + halved > BRANCH_SAMPLES {
            return Some(SectionCurve::Spline(spline));
        }
        let mut finer = Vec::with_capacity(samples.len() + halved);
        let mut finer_middles = Vec::with_capacity(middles.len() + halved);
        for (k, pair) in samples.windows(2).enumerate() {
            finer.push(pair[0]);
            if coarse[k] {
                let tau = 0.5 * (pair[0].0 + pair[1].0);
                finer.push((tau, middles[k]));
                finer_middles.push(at(0.5 * (pair[0].0 + tau))?);
                finer_middles.push(at(0.5 * (tau + pair[1].0))?);
            } else {
                finer_middles.push(middles[k]);
            }
        }
        finer.push(samples[samples.len() - 1]);
        samples = finer;
        middles = finer_middles;
    }
}

/// General non-parallel cylinder-cylinder intersection: the explicit
/// cylindrical parameterization evaluated branch by branch inside both
/// carrier windows, split at surface seams, window borders and tangent
/// nodes (the reference's analytic-reduction branch structure). `None`
/// when the reduction is too ill-conditioned and the walking fallback
/// should own the pair.
fn cylinder_cylinder_general(
    c1: &Cylinder,
    c2: &Cylinder,
    t: &Tolerances,
    win_a: Option<(f64, f64, f64, f64)>,
    win_b: Option<(f64, f64, f64, f64)>,
) -> Option<SurfacePairResult> {
    const TAU: f64 = std::f64::consts::TAU;
    let eq_ab = cycy_equation(c1, c2)?;
    let eq_ba = cycy_equation(c2, c1);
    let swapped = match &eq_ba {
        Some(ba) => cycy_valid_measure(ba) > cycy_valid_measure(&eq_ab) + 1.0e-12,
        None => false,
    };
    let eq = if swapped { eq_ba.as_ref()? } else { &eq_ab };
    let (a_cyl, b_cyl) = if swapped { (c2, c1) } else { (c1, c2) };
    let (raw_wa, raw_wb) = if swapped {
        (win_b, win_a)
    } else {
        (win_a, win_b)
    };
    let wa = cycy_window(raw_wa)?;
    let wb = cycy_window(raw_wb)?;
    let (ulo, uhi) = wa.u;
    if uhi <= ulo {
        return Some(SurfacePairResult::Empty);
    }
    let scale = a_cyl.radius().max(b_cyl.radius());
    let v_eps_a = 1.0e-9 * (1.0 + wa.v.0.abs().min(f64::MAX).max(wa.v.1.abs().min(f64::MAX)));
    let v_eps_b = 1.0e-9 * (1.0 + wb.v.0.abs().min(f64::MAX).max(wb.v.1.abs().min(f64::MAX)));
    // Where `g = ±1` the two branches meet. There the rounding of `g` grows
    // into the branch term as its square root (`acos(1 - e)` is about
    // `sqrt(2e)`), so the two branches, each evaluated at the same joint,
    // ended a few 1e-7 apart along the curve, beyond the vertex tolerance:
    // the section loop stayed open and the solid between went missing.
    // The joints read `g` exactly.
    let joints: Vec<(f64, f64)> = [1.0f64, -1.0]
        .into_iter()
        .flat_map(|val| {
            cycy_g_roots(eq, val, ulo, uhi)
                .into_iter()
                .map(move |u| (u, val))
        })
        .collect();
    let mut cuts = vec![ulo, uhi];
    cuts.extend(joints.iter().map(|&(u, _)| u));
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
    let endpoint_eps = 1.0e-10 * (1.0 + ulo.abs().max(uhi.abs()));
    let mut curves: Vec<SectionCurve> = Vec::new();
    for pair in uniq.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if b - a <= 1.0e-13 * (1.0 + a.abs()) {
            continue;
        }
        let mid = 0.5 * (a + b);
        if eq.g(mid).abs() > 1.0 + 1.0e-9 {
            continue;
        }
        let is_joint = |u: f64| joints.iter().any(|&(at, _)| at.to_bits() == u.to_bits());
        let map = BranchMap {
            a,
            b,
            joint_a: is_joint(a),
            joint_b: is_joint(b),
        };
        for &sign in &[1.0f64, -1.0f64] {
            let eval = |u: f64| -> Option<(f64, f64, f64, Point3<f64>)> {
                let (u2, v1, v2) = eq.params(u, sign);
                if !(u2.is_finite() && v1.is_finite() && v2.is_finite()) {
                    return None;
                }
                Some((u2, v1, v2, a_cyl.point(u, v1)))
            };
            let admitted = |u2: f64, v1: f64, v2: f64| -> bool {
                range_admits(v1, wa.v, v_eps_a)
                    && range_admits(v2, wb.v, v_eps_b)
                    && periodic_u_admits(u2, wb.u)
            };
            let mut splits = vec![a, b];
            let k0 = ((a - endpoint_eps) / TAU).ceil() as i64;
            let k1 = ((b + endpoint_eps) / TAU).floor() as i64;
            for k in k0..=k1 {
                let seam = k as f64 * TAU;
                if seam > a + endpoint_eps && seam < b - endpoint_eps {
                    splits.push(seam);
                }
            }
            let scan_n = 2048usize;
            let Some((mut pu2, start_v1, start_v2, _)) = eval(a) else {
                continue;
            };
            let mut prev_ok = admitted(pu2, start_v1, start_v2);
            let mut prev_seam = (pu2 / TAU).floor() as i64;
            let mut prev_u = a;
            for idx in 1..=scan_n {
                let u = a + (b - a) * idx as f64 / scan_n as f64;
                let Some((u2, v1, v2, _)) = eval(u) else {
                    break;
                };
                let ok = admitted(u2, v1, v2);
                if ok != prev_ok {
                    let was = prev_ok;
                    let (mut lo, mut hi) = (prev_u, u);
                    for _ in 0..60 {
                        let m = 0.5 * (lo + hi);
                        let ok_m =
                            eval(m).is_some_and(|(u2m, v1m, v2m, _)| admitted(u2m, v1m, v2m));
                        if ok_m == was {
                            lo = m;
                        } else {
                            hi = m;
                        }
                    }
                    let root = 0.5 * (lo + hi);
                    if root > a + endpoint_eps && root < b - endpoint_eps {
                        splits.push(root);
                    }
                }
                let seam = (u2 / TAU).floor() as i64;
                if seam != prev_seam {
                    let boundary = prev_seam.max(seam) as f64 * TAU;
                    let f_prev = pu2 - boundary;
                    let (mut lo, mut hi) = (prev_u, u);
                    for _ in 0..60 {
                        let m = 0.5 * (lo + hi);
                        let Some((u2m, _, _, _)) = eval(m) else { break };
                        let fm = u2m - boundary;
                        if f_prev * fm > 0.0 {
                            lo = m;
                        } else {
                            hi = m;
                        }
                    }
                    let root = 0.5 * (lo + hi);
                    if root > a + endpoint_eps && root < b - endpoint_eps {
                        splits.push(root);
                    }
                }
                prev_u = u;
                pu2 = u2;
                prev_ok = ok;
                prev_seam = seam;
            }
            splits.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
            let mut piece_bounds: Vec<f64> = Vec::new();
            for s in splits {
                if piece_bounds
                    .last()
                    .is_none_or(|last| (s - last).abs() > 1.0e-10 * (1.0 + s.abs()))
                {
                    piece_bounds.push(s);
                }
            }
            for pair in piece_bounds.windows(2) {
                let (s0, s1) = (pair[0], pair[1]);
                if s1 - s0 <= 1.0e-12 {
                    continue;
                }
                let sm = 0.5 * (s0 + s1);
                let Some((mu2, mv1, mv2, _)) = eval(sm) else {
                    continue;
                };
                if !admitted(mu2, mv1, mv2) {
                    continue;
                }
                let point_eval = |u: f64| -> Option<Point3<f64>> {
                    let joint = joints.iter().find(|&&(at, _)| at.to_bits() == u.to_bits());
                    let (u2, v1, _) = match joint {
                        Some(&(_, g)) => eq.params_with_g(u, sign, g),
                        None => eq.params(u, sign),
                    };
                    if !(u2.is_finite() && v1.is_finite()) {
                        return None;
                    }
                    Some(a_cyl.point(u, v1))
                };
                if let Some(curve) = cycy_branch_spline(&point_eval, &map, s0, s1, scale, t.linear)
                {
                    curves.push(curve);
                }
            }
        }
    }
    if curves.is_empty() {
        Some(SurfacePairResult::Empty)
    } else {
        Some(SurfacePairResult::Curves(curves))
    }
}

/// The skew-tangent contact of two non-parallel cylinders: when the axis
/// lines pass each other at exactly the sum (or the absolute difference)
/// of the radii, the surfaces touch at the single point where both common
/// perpendiculars meet. `Some(point)` at the tangency, `None` otherwise
/// (the general quartic belongs to the walking tier).
fn cylinder_cylinder_skew_tangent(
    c1: &Cylinder,
    c2: &Cylinder,
    t: &Tolerances,
) -> Option<Point3<f64>> {
    let a1 = c1.axis();
    let a2 = c2.axis();
    let delta = c2.origin() - c1.origin();
    let a1_sq = a1.norm_squared();
    let a2_sq = a2.norm_squared();
    let a1_dot_a2 = a1.dot(&a2);
    // The common perpendicular's feet: solve the 2x2 line-parameter system.
    let det = a1_sq * a2_sq - a1_dot_a2 * a1_dot_a2;
    if det.abs() < 1.0e-30 {
        return None;
    }
    let s = (delta.dot(&a1) * a2_sq - delta.dot(&a2) * a1_dot_a2) / det;
    let u = (delta.dot(&a1) * a1_dot_a2 - delta.dot(&a2) * a1_sq) / det;
    let foot1 = c1.origin() + a1 * s;
    let foot2 = c2.origin() + a2 * u;
    let dist = (foot2 - foot1).norm();
    if dist <= 1.0e-30 {
        return None;
    }
    let (r1, r2) = (c1.radius(), c2.radius());
    // Only the external contact (axis distance = r1 + r2) is an isolated
    // point; the internal separation (|r1 - r2|) still carries a curve
    // (the surfaces meet away from the closest feet), so the walkers own
    // that case.
    if !t.within(dist, r1 + r2) {
        return None;
    }
    // The contact sits on the perpendicular line, at cylinder 1's radius
    // from its foot toward cylinder 2.
    let perp = (foot2 - foot1) / dist;
    Some(foot1 + perp * r1)
}

/// Deterministic in-plane orthonormal frame for a unit normal: cross with
/// the basis vector of the smallest component, so the helper is never
/// near-parallel to `n`.
/// Coaxial cylinder and torus: the reference's analytic arm — the radius
/// band bounds (`R_maj ± R_min`) decide empty/same, and the ring of the
/// cylinder cuts the tube at one or two axial offsets `±sqrt(R_min^2 -
/// (R_cyl - R_maj)^2)`.
fn cylinder_torus(
    c: &Cylinder,
    tor: &ocad_geom::Torus,
    t: &Tolerances,
) -> Option<SurfacePairResult> {
    if tor.minor_radius() >= tor.major_radius() {
        return None;
    }
    if tor.z_dir().cross(&c.axis()).norm() > t.angular {
        return None;
    }
    let d = c.origin() - tor.center();
    let axis_part = tor.z_dir() * d.dot(&tor.z_dir());
    if (d - axis_part).norm() > t.linear {
        return None;
    }
    let rc = c.radius();
    let r_maj = tor.major_radius();
    let r_min = tor.minor_radius();
    if rc + t.linear < r_maj - r_min || rc - t.linear > r_maj + r_min {
        return Some(SurfacePairResult::Empty);
    }
    let dist = (r_min * r_min - (rc - r_maj) * (rc - r_maj)).abs().sqrt();
    let mut curves = Vec::new();
    let offsets: &[f64] = if dist > t.linear && rc > r_maj - r_min && rc < r_maj + r_min {
        &[dist, -dist]
    } else {
        &[dist]
    };
    for &dz in offsets {
        let center = tor.center() + tor.z_dir() * dz;
        if let Ok(circle) = Circle3::try_new(center, tor.x_dir(), tor.y_dir(), rc) {
            curves.push(SectionCurve::Circle(circle));
        }
    }
    match curves.len() {
        0 => Some(SurfacePairResult::Empty),
        _ => Some(SurfacePairResult::Curves(curves)),
    }
}

/// Coaxial cylinder and cone: the reference analytic solver's two
/// circles, one on each nappe, at `dist = R_cyl / tan(semi)` above and
/// below the cone apex on the shared axis. Non-coaxial pairs fall through
/// to the marching tier (`None`).
fn cylinder_cone_coaxial(cy: &Cylinder, cone: &Cone, t: &Tolerances) -> Option<SurfacePairResult> {
    let axis = cy.axis();
    if axis.cross(&cone.axis()).norm() > t.angular {
        return None;
    }
    let offset = cone.apex() - cy.origin();
    let along = offset.dot(&axis);
    let scale = 1.0 + cone.apex().coords.norm().max(cy.origin().coords.norm());
    if (offset - axis * along).norm() > 1.0e-12 * scale {
        return None;
    }
    let tan_semi = ocad_math::deterministic::tan(cone.semi_angle());
    if !tan_semi.is_finite() || tan_semi.abs() <= 1.0e-15 {
        return None;
    }
    let radius = cy.radius();
    let dist = radius / tan_semi;
    let apex = cone.apex();
    let mut curves = Vec::new();
    for signed in [-dist, dist] {
        let center = apex + axis * signed;
        if let Ok(circle) = Circle3::try_new(center, cy.x_dir(), cy.y_dir(), radius) {
            curves.push(SectionCurve::Circle(circle));
        }
    }
    if curves.is_empty() {
        None
    } else {
        Some(SurfacePairResult::Curves(curves))
    }
}

/// Coaxial cone and ring torus: the two meridian branches around the
/// apex (z relative to the torus center) with `rho = |w| tan(semi)` cut
/// the tube circle `(rho - R)^2 + z^2 = r^2`, each branch a quadratic in
/// the axial coordinate; up to four coaxial circles.
fn cone_torus(c: &Cone, tor: &ocad_geom::Torus, t: &Tolerances) -> Option<SurfacePairResult> {
    let r_maj = tor.major_radius();
    let r_min = tor.minor_radius();
    if r_min >= r_maj {
        return None;
    }
    let axis = tor.z_dir();
    if tor.z_dir().cross(&c.axis()).norm() > t.angular {
        return None;
    }
    let rel = c.apex() - tor.center();
    let h = rel.dot(&axis);
    if (rel - axis * h).norm() > t.linear {
        return None;
    }
    let k = ocad_math::deterministic::tan(c.semi_angle()).abs();
    if !k.is_finite() || k <= 1.0e-15 {
        return None;
    }
    let a = k * k + 1.0;
    let c0 = r_maj * r_maj + h * h - r_min * r_min;
    let mut circles: Vec<SectionCurve> = Vec::new();
    let mut add_root = |w: f64| {
        let radius = k * w.abs();
        if radius <= t.linear {
            return;
        }
        let center = tor.center() + axis * (h + w);
        if circles.iter().any(|q| match q {
            SectionCurve::Circle(circ) => {
                (circ.center() - center).norm() <= t.linear
                    && (circ.radius() - radius).abs() <= t.linear
            }
            _ => false,
        }) {
            return;
        }
        if let Ok(circle) = Circle3::try_new(center, tor.x_dir(), tor.y_dir(), radius) {
            circles.push(SectionCurve::Circle(circle));
        }
    };
    // w >= 0: rho = k w, (k w - R)^2 + (h + w)^2 = r^2.
    let b_pos = 2.0 * h - 2.0 * k * r_maj;
    let disc_pos = b_pos * b_pos - 4.0 * a * c0;
    if disc_pos >= -t.linear {
        let root = disc_pos.max(0.0).sqrt();
        for w in [(-b_pos + root) / (2.0 * a), (-b_pos - root) / (2.0 * a)] {
            if w >= -t.linear {
                add_root(w);
            }
        }
    }
    // w <= 0: rho = -k w, (k w + R)^2 + (h + w)^2 = r^2.
    let b_neg = 2.0 * h + 2.0 * k * r_maj;
    let disc_neg = b_neg * b_neg - 4.0 * a * c0;
    if disc_neg >= -t.linear {
        let root = disc_neg.max(0.0).sqrt();
        for w in [(-b_neg + root) / (2.0 * a), (-b_neg - root) / (2.0 * a)] {
            if w <= t.linear {
                add_root(w);
            }
        }
    }
    match circles.len() {
        0 => Some(SurfacePairResult::Empty),
        _ => Some(SurfacePairResult::Curves(circles)),
    }
}

fn in_plane_frame(n: Vector3<f64>) -> (Vector3<f64>, Vector3<f64>) {
    let ax = n.x.abs();
    let ay = n.y.abs();
    let az = n.z.abs();
    let helper = if ax <= ay && ax <= az {
        // X x n = (0, -nz, ny)
        Vector3::new(0.0, -n.z, n.y)
    } else if ay <= az {
        // Y x n = (nz, 0, -nx)
        Vector3::new(n.z, 0.0, -n.x)
    } else {
        // Z x n = (-ny, nx, 0)
        Vector3::new(-n.y, n.x, 0.0)
    };
    let x = helper.normalize();
    let y = n.cross(&x);
    (x, y)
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
    use nalgebra::{point, vector};

    const X: Vector3<f64> = vector![1.0, 0.0, 0.0];
    const Y: Vector3<f64> = vector![0.0, 1.0, 0.0];
    const Z: Vector3<f64> = vector![0.0, 0.0, 1.0];
    fn tols() -> Tolerances {
        Tolerances::spike()
    }

    fn on_plane_point(p: &Plane, q: nalgebra::Point3<f64>) -> bool {
        ((q - p.origin()).dot(&p.normal())).abs() < 1e-9
    }

    #[test]
    fn transversal_planes_give_the_exact_line() {
        let p1 = Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap();
        let p2 = Plane::try_new(point![0.0, 0.0, 0.0], Y, Z).unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Plane(p1),
            &AnalyticSurface::Plane(p2),
            &tols(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        let [SectionCurve::Line(line)] = curves.as_slice() else {
            panic!("expected one line, got {curves:?}");
        };
        // The intersection of z=0 and x=0 is the y axis.
        assert!(line.point(0.0).coords.norm() < 1e-12);
        assert!(line.derivative().dot(&Y).abs() > 1.0 - 1e-12);
    }

    #[test]
    fn parallel_planes_classify_same_vs_empty() {
        let p1 = Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap();
        let same = Plane::try_new(point![3.0, -2.0, 0.0], Y, X).unwrap();
        let far = Plane::try_new(point![0.0, 0.0, 5.0], X, Y).unwrap();
        let a = AnalyticSurface::Plane(p1.clone());
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Plane(same), &tols()).unwrap(),
            SurfacePairResult::Same
        );
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Plane(far), &tols()).unwrap(),
            SurfacePairResult::Empty
        );
    }

    #[test]
    fn plane_perpendicular_to_cylinder_axis_gives_section_circle() {
        let pl = Plane::try_new(point![0.0, 0.0, 2.0], X, Y).unwrap();
        let cy = Cylinder::try_new(point![1.0, 2.0, 0.0], Z, X, Y, 3.0).unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Plane(pl.clone()),
            &AnalyticSurface::Cylinder(cy.clone()),
            &tols(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        let [SectionCurve::Circle(circle)] = curves.as_slice() else {
            panic!("expected one circle, got {curves:?}");
        };
        assert!((circle.center() - point![1.0, 2.0, 2.0]).norm() < 1e-12);
        assert!((circle.radius() - 3.0).abs() < 1e-15);
        // Every sampled circle point sits on both surfaces.
        for k in 0..8 {
            let q = circle.point(k as f64 * std::f64::consts::FRAC_PI_4);
            assert!(on_plane_point(&pl, q));
            let radial = (q - point![1.0, 2.0, 2.0]).norm();
            assert!((radial - 3.0).abs() < 1e-9);
        }
    }

    #[test]
    fn perpendicular_axis_always_gives_the_section_circle() {
        // Infinite surfaces: wherever the plane sits along the axis, the
        // section circle exists, centered at the axis crossing.
        for z in [3.0f64, 5.0, -7.0] {
            let pl = Plane::try_new(point![0.0, 0.0, z], X, Y).unwrap();
            let cy = Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 3.0).unwrap();
            let r = intersect_analytic(
                &AnalyticSurface::Plane(pl),
                &AnalyticSurface::Cylinder(cy),
                &tols(),
            )
            .unwrap();
            let SurfacePairResult::Curves(curves) = r else {
                panic!("expected the section circle at z = {z}, got {r:?}");
            };
            let [SectionCurve::Circle(circle)] = curves.as_slice() else {
                panic!("expected one circle");
            };
            assert!((circle.center().z - z).abs() < 1e-12);
            assert!((circle.radius() - 3.0).abs() < 1e-12);
        }
    }

    #[test]
    fn axis_parallel_to_plane_gives_two_rulings() {
        let pl = Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap();
        // Axis along x at height z = 1, radius 2: the rulings lie in the
        // plane z = 0, at y = +/- sqrt(r^2 - 1^2), running along x.
        let cy = Cylinder::try_new(point![0.0, 0.0, 1.0], X, Y, Z, 2.0).unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Plane(pl.clone()),
            &AnalyticSurface::Cylinder(cy),
            &tols(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 2);
        let h = 3.0f64.sqrt();
        let mut ys = Vec::new();
        for c in &curves {
            let SectionCurve::Line(l) = c else {
                panic!("expected lines");
            };
            let anchor = l.point(0.0);
            // On the plane...
            assert!(on_plane_point(&pl, anchor), "anchor off plane: {anchor:?}");
            // ...on the cylinder (distance to the axis line is r; the axis
            // is the line through (0,0,1) along x)...
            let radial = (anchor - point![0.0, 0.0, 1.0]).norm();
            assert!((radial - 2.0).abs() < 1e-12, "radial {radial}");
            // ...and along the axis direction.
            assert!(l.derivative().dot(&X).abs() > 1.0 - 1e-12);
            ys.push(anchor.y);
        }
        ys.sort_by(|a, b| a.total_cmp(b));
        assert!((ys[0] + h).abs() < 1e-12 && (ys[1] - h).abs() < 1e-12);
    }

    #[test]
    fn oblique_plane_cut_lands_the_exact_ellipse() {
        let pl = Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap();
        // Axis (1,0,1)/sqrt(2): oblique against the plane normal z. The
        // 45-degree cut of the unit cylinder is the ellipse with major
        // sqrt(2) across the tilt and minor 1 across it.
        let axis = vector![1.0, 0.0, 1.0].normalize();
        let x_dir = vector![1.0, 0.0, -1.0].normalize();
        let y_dir = vector![0.0, 1.0, 0.0];
        let cy = Cylinder::try_new(point![0.0, 0.0, 0.0], axis, x_dir, y_dir, 1.0).unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Plane(pl),
            &AnalyticSurface::Cylinder(cy),
            &tols(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected the section curve");
        };
        let SectionCurve::Ellipse(e) = &curves[0] else {
            panic!("exact ellipse expected, got {curves:?}");
        };
        assert!((e.major_radius() - std::f64::consts::SQRT_2).abs() < 1e-12);
        assert!((e.minor_radius() - 1.0).abs() < 1e-12);
        // Identical planes answer the Same classification, not curves.
        assert!(matches!(
            intersect_analytic(
                &AnalyticSurface::Plane(Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap()),
                &AnalyticSurface::Plane(Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap()),
                &tols(),
            ),
            Ok(SurfacePairResult::Same)
        ));
    }

    #[test]
    fn crossing_cylinder_branches_meet_at_one_point() {
        // Two cylinders whose axes pass 7.4 apart: the section runs on two
        // branches over the first cylinder's angle, meeting where it turns
        // along that cylinder's rulings. Each branch's end there was a few
        // 1e-7 from the other's, the section loop stayed open, and the
        // pair's intersection came out empty.
        let c1 = Cylinder::try_new(point![0.0, 0.0, -15.0], Z, X, Y, 5.6605865794015955).unwrap();
        let c2 = Cylinder::try_new(
            point![-2.8381537957170657, 10.495971657141283, 11.906059768077657],
            vector![0.5261751756221273, -0.3265352439396138, -0.7851843216877934],
            vector![0.8503762017830836, 0.20204556402975107, 0.4858373241084678],
            vector![
                -2.7755575615628914e-17,
                -0.9233376005130501,
                0.3839891606267075
            ],
            5.949168582838241,
        )
        .unwrap();
        let window = Some((0.0, std::f64::consts::TAU, 0.0, 30.0));
        let r = intersect_analytic_in(
            &AnalyticSurface::Cylinder(c1),
            &AnalyticSurface::Cylinder(c2),
            &tols(),
            window,
            window,
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        let mut ends = Vec::new();
        for curve in &curves {
            let SectionCurve::Spline(spline) = curve else {
                continue;
            };
            let (t0, t1) = spline.domain();
            ends.push(spline.point(t0).unwrap());
            ends.push(spline.point(t1).unwrap());
        }
        assert!(ends.len() >= 4, "{} ends", ends.len());
        let mut joints = 0;
        for (i, p) in ends.iter().enumerate() {
            for q in &ends[i + 1..] {
                let gap = (p - q).norm();
                assert!(gap < 1.0e-12 || gap > 1.0e-5, "ends {gap:e} apart");
                joints += usize::from(gap < 1.0e-12);
            }
        }
        assert!(joints >= 2, "{joints} joints");
    }

    #[test]
    fn crossing_cylinder_branches_stay_on_both_cylinders() {
        // The branches run into their joints as a square root of the angle;
        // fitted over the angle they left the cylinders by up to 2.5e-5.
        let c1 = Cylinder::try_new(point![0.0, 0.0, -15.0], Z, X, Y, 2.1607168148032927).unwrap();
        let c2 = Cylinder::try_new(
            point![3.1260475644894816, -5.425303293542028, -16.32875582448873],
            vector![-0.3046300438209569, 0.3572136172718012, 0.8829490178018418],
            vector![0.9524707535676055, 0.11424812727882626, 0.28239481052533394],
            vector![0.0, 0.9270090598526406, -0.3750389352468938],
            2.916114924931594,
        )
        .unwrap();
        let window = Some((0.0, std::f64::consts::TAU, 0.0, 30.0));
        let r = intersect_analytic_in(
            &AnalyticSurface::Cylinder(c1.clone()),
            &AnalyticSurface::Cylinder(c2.clone()),
            &tols(),
            window,
            window,
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert!(!curves.is_empty());
        for curve in &curves {
            let SectionCurve::Spline(spline) = curve else {
                panic!("expected a spline, got {curve:?}");
            };
            let (t0, t1) = spline.domain();
            for k in 0..=4000 {
                let p = spline.point(t0 + (t1 - t0) * k as f64 / 4000.0).unwrap();
                for c in [&c1, &c2] {
                    let d = p - c.origin();
                    let off = (d - c.axis() * d.dot(&c.axis())).norm() - c.radius();
                    assert!(off.abs() < 1.0e-8, "{off:e} off at sample {k}");
                }
            }
        }
    }

    #[test]
    fn coaxial_cylinders_classify_same_vs_empty() {
        let c1 = Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let c2 = Cylinder::try_new(point![0.0, 0.0, 5.0], Z, Y, X, 2.0).unwrap();
        let c3 = Cylinder::try_new(point![0.0, 0.0, 5.0], Z, X, Y, 1.0).unwrap();
        let a = AnalyticSurface::Cylinder(c1);
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Cylinder(c2), &tols()).unwrap(),
            SurfacePairResult::Same
        );
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Cylinder(c3), &tols()).unwrap(),
            SurfacePairResult::Empty
        );
    }

    #[test]
    fn parallel_cylinders_give_the_two_lens_rulings() {
        // r = 2 axes at (0,0,0) and (2,0,0), both along z: distance 2 in
        // (1,0,0); a = (4 - 4 + 4) / 4 = 1, h = sqrt(4 - 1) = sqrt(3).
        let c1 = Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let c2 = Cylinder::try_new(point![2.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Cylinder(c1.clone()),
            &AnalyticSurface::Cylinder(c2),
            &tols(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 2);
        let h = 3.0f64.sqrt();
        for c in &curves {
            let SectionCurve::Line(l) = c else {
                panic!("expected lines");
            };
            let p = l.point(0.0);
            assert!(((p - point![0.0, 0.0, p.z]).norm() - 2.0).abs() < 1e-9);
            assert!(((p - point![2.0, 0.0, p.z]).norm() - 2.0).abs() < 1e-9);
            assert!((p.y.abs() - h).abs() < 1e-9);
        }
    }

    #[test]
    fn coincident_planes_with_windows_answer_the_overlap_ring() {
        let t = Tolerances::spike();
        let a = AnalyticSurface::Plane(Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap());
        let b = AnalyticSurface::Plane(Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap());
        let win_a = Some((-2.0, 3.0, -1.0, 4.0));
        let win_b = Some((-1.0, 2.0, 0.0, 3.0));
        let r = intersect_analytic_in(&a, &b, &t, win_a, win_b).unwrap();
        let SurfacePairResult::Regions(curves) = r else {
            panic!("expected region boundaries, got {r:?}");
        };
        // The overlap rect (-1..2, 0..3): four edges.
        assert_eq!(curves.len(), 4);
        let corners: Vec<_> = curves
            .iter()
            .filter_map(|c| match c {
                SectionCurve::Line(l) => Some(l.origin()),
                _ => None,
            })
            .collect();
        for (x, y) in [(-1.0, 0.0), (2.0, 0.0), (2.0, 3.0), (-1.0, 3.0)] {
            assert!(
                corners
                    .iter()
                    .any(|p| (p.x - x).abs() < 1e-9 && (p.y - y).abs() < 1e-9),
                "corner ({x},{y}) missing in {corners:?}"
            );
        }
        // Disjoint windows: no region, the bare Same stands.
        let r = intersect_analytic_in(&a, &b, &t, Some((-2.0, -1.0, -1.0, 0.0)), win_b).unwrap();
        assert!(matches!(r, SurfacePairResult::Same));
    }

    #[test]
    fn coaxial_cylinders_with_windows_answer_the_overlap_ring() {
        let t = Tolerances::spike();
        let a = AnalyticSurface::Cylinder(
            Cylinder::try_new(point![0.0, 0.0, -2.0], Z, X, Y, 1.0).unwrap(),
        );
        let b = AnalyticSurface::Cylinder(
            Cylinder::try_new(point![0.0, 0.0, -2.0], Z, X, Y, 1.0).unwrap(),
        );
        let win_a = Some((0.0, std::f64::consts::TAU, 0.0, 4.0));
        let win_b = Some((0.0, std::f64::consts::TAU, 1.0, 3.0));
        let r = intersect_analytic_in(&a, &b, &t, win_a, win_b).unwrap();
        let SurfacePairResult::Regions(curves) = r else {
            panic!("expected region boundaries, got {r:?}");
        };
        // The full-turn angular windows carry no angular boundary: the
        // ring is the two height circles (window heights 1 and 3 map to
        // z=-1 and z=+1 with the origin at z=-2).
        assert_eq!(curves.len(), 2, "the two height circles");
        let rims: Vec<_> = curves
            .iter()
            .filter_map(|c| match c {
                SectionCurve::Circle(cc) => Some(cc.center().z),
                _ => None,
            })
            .collect();
        assert!(rims.iter().any(|z| (*z + 1.0).abs() < 1e-9));
        assert!(rims.iter().any(|z| (*z - 1.0).abs() < 1e-9));
    }

    #[test]
    fn coaxial_cylinder_windows_touching_along_a_border_give_the_shared_curve() {
        let t = Tolerances::spike();
        let a = AnalyticSurface::Cylinder(
            Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 1.0).unwrap(),
        );
        let b = AnalyticSurface::Cylinder(
            Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 1.0).unwrap(),
        );
        let half = std::f64::consts::FRAC_PI_2;
        let r = intersect_analytic_in(
            &a,
            &b,
            &t,
            Some((0.0, half, 0.0, 2.0)),
            Some((half, 2.0 * half, 0.0, 2.0)),
        )
        .unwrap();
        let SurfacePairResult::Regions(curves) = r else {
            panic!("expected the shared border ruling, got {r:?}");
        };
        assert_eq!(curves.len(), 1);
        let SectionCurve::Line(line) = &curves[0] else {
            panic!("expected one line");
        };
        assert!((line.point(0.0) - point![0.0, 1.0, 0.0]).norm() < 1e-9);
        assert!((line.point(2.0) - point![0.0, 1.0, 2.0]).norm() < 1e-9);

        let full = std::f64::consts::TAU;
        let r = intersect_analytic_in(
            &a,
            &b,
            &t,
            Some((0.0, full, 0.0, 1.0)),
            Some((0.0, full, 1.0, 2.0)),
        )
        .unwrap();
        let SurfacePairResult::Regions(curves) = r else {
            panic!("expected the shared rim circle, got {r:?}");
        };
        assert_eq!(curves.len(), 1);
        let SectionCurve::Circle(circle) = &curves[0] else {
            panic!("expected one circle");
        };
        assert!((circle.center() - point![0.0, 0.0, 1.0]).norm() < 1e-9);
    }

    #[test]
    fn cylinder_tangency_and_separation() {
        let c1 = Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let touching = Cylinder::try_new(point![4.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let inside = Cylinder::try_new(point![0.5, 0.0, 0.0], Z, X, Y, 1.0).unwrap();
        let far = Cylinder::try_new(point![10.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let a = AnalyticSurface::Cylinder(c1);
        let touch_result =
            intersect_analytic(&a, &AnalyticSurface::Cylinder(touching), &tols()).unwrap();
        let SurfacePairResult::Tangent(curves) = touch_result else {
            panic!("expected tangency curves, got {touch_result:?}");
        };
        assert_eq!(curves.len(), 1, "one shared ruling");
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Cylinder(inside), &tols()).unwrap(),
            SurfacePairResult::Empty
        );
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Cylinder(far), &tols()).unwrap(),
            SurfacePairResult::Empty
        );
    }

    /// A sphere of the tube's radius centred on the torus core circle
    /// touches the tube along the meridian circle through its centre.
    #[test]
    fn sphere_on_core_circle_with_tube_radius_gives_the_meridian_circle() {
        let x = nalgebra::Vector3::new(0.0, -1.0, 0.0);
        let y = nalgebra::Vector3::new(1.0, 0.0, 0.0);
        let z = nalgebra::Vector3::new(0.0, 0.0, -1.0);
        let torus =
            ocad_geom::Torus::try_new(point![0.0, 500.0, 0.0], x, y, z, 500.0, 20.0).unwrap();
        let sphere = Sphere::try_new(point![0.0, 0.0, 0.0], X, Y, Z, 20.0).unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Sphere(sphere.clone()),
            &AnalyticSurface::Torus(torus.clone()),
            &tols(),
        )
        .unwrap();
        let SurfacePairResult::Curves(ref curves) = r else {
            panic!("expected one circle, got {r:?}");
        };
        assert_eq!(curves.len(), 1);
        let SectionCurve::Circle(circle) = &curves[0] else {
            panic!("expected a circle, got {:?}", curves[0]);
        };
        assert!((circle.center() - point![0.0, 0.0, 0.0]).norm() < 1e-12);
        assert!((circle.radius() - 20.0).abs() < 1e-12);
        assert!(circle.normal().y.abs() < 1e-12 && circle.normal().z.abs() < 1e-12);
        for k in 0..16 {
            let p = circle.point(std::f64::consts::TAU * k as f64 / 16.0);
            let rel = p - torus.center();
            let axial = rel.dot(&torus.z_dir());
            let ring = rel - torus.z_dir() * axial;
            let rho = ring.norm();
            let torus_res =
                (rho - torus.major_radius()).powi(2) + axial * axial - torus.minor_radius().powi(2);
            assert!(torus_res.abs() < 1e-9, "off torus: {p:?}");
            assert!(((p - sphere.center()).norm() - sphere.radius()).abs() < 1e-12);
        }
        // The swapped argument order answers the same circle.
        let swapped = intersect_analytic(
            &AnalyticSurface::Torus(torus),
            &AnalyticSurface::Sphere(sphere),
            &tols(),
        )
        .unwrap();
        assert_eq!(swapped, r);
    }

    /// A sphere centred on the torus axis cuts the tube in the two circles
    /// of the meridian circle-circle crossings.
    #[test]
    fn coaxial_sphere_torus_gives_two_circles() {
        let torus = ocad_geom::Torus::try_new(point![0.0, 0.0, 0.0], X, Y, Z, 4.0, 1.5).unwrap();
        let sphere = Sphere::try_new(point![0.0, 0.0, 0.0], X, Y, Z, 3.0).unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Sphere(sphere),
            &AnalyticSurface::Torus(torus.clone()),
            &tols(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected two circles, got {r:?}");
        };
        assert_eq!(curves.len(), 2);
        let mut zs = Vec::new();
        for curve in &curves {
            let SectionCurve::Circle(circle) = curve else {
                panic!("expected a circle, got {curve:?}");
            };
            assert!(circle.normal().z.abs() > 1.0 - 1e-12);
            zs.push((circle.center().z, circle.radius()));
            for k in 0..16 {
                let p = circle.point(std::f64::consts::TAU * k as f64 / 16.0);
                let rho = p.x.hypot(p.y);
                assert!(((rho - 4.0).powi(2) + p.z * p.z - 1.5_f64.powi(2)).abs() < 1e-9);
                assert!((rho * rho + p.z * p.z - 9.0).abs() < 1e-9);
            }
        }
        zs.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        let across = (9.0 - 2.84375_f64.powi(2)).sqrt();
        assert!((zs[0].0 + across).abs() < 1e-12);
        assert!((zs[1].0 - across).abs() < 1e-12);
        assert!((zs[0].1 - 2.84375).abs() < 1e-12);
        assert!((zs[1].1 - 2.84375).abs() < 1e-12);
    }

    fn draw_cone(
        origin: [f64; 3],
        axis: Vector3<f64>,
        x_dir: Vector3<f64>,
        semi_deg: f64,
        radius: f64,
    ) -> AnalyticSurface {
        let ang = semi_deg * std::f64::consts::PI / 180.0;
        let v0 = radius / ang.tan();
        let apex = point![origin[0], origin[1], origin[2]] - axis * v0;
        AnalyticSurface::Cone(
            Cone::try_new(apex, axis, x_dir, axis.cross(&x_dir), ang)
                .unwrap()
                .with_v_zero(v0),
        )
    }

    /// A closed spline section's sampled length and its worst radial
    /// residual on the two analytic carriers.
    fn spline_length_and_residuals(
        curve: &SectionCurve,
        a: &AnalyticSurface,
        b: &AnalyticSurface,
    ) -> (f64, f64) {
        let SectionCurve::Spline(spline) = curve else {
            panic!("expected a spline, got {curve:?}");
        };
        let (lo, hi) = spline.domain();
        let samples = 4096usize;
        let mut len = 0.0;
        let first = spline.point(lo).unwrap();
        let mut prev = first;
        let mut worst = 0.0f64;
        for k in 1..=samples {
            let t = lo + (hi - lo) * k as f64 / samples as f64;
            let p = spline.point(t).unwrap();
            len += (p - prev).norm();
            prev = p;
            for s in [a, b] {
                let residual = match s {
                    AnalyticSurface::Cone(c) => {
                        let rel = p - c.apex();
                        let axial = c.axis().dot(&rel);
                        let radial = (rel - c.axis() * axial).norm();
                        (radial - axial.abs() * c.semi_angle().tan().abs()).abs()
                    }
                    AnalyticSurface::Cylinder(c) => {
                        let rel = p - c.origin();
                        let axial = c.axis().dot(&rel);
                        let radial = (rel - c.axis() * axial).norm();
                        (radial - c.radius()).abs()
                    }
                    _ => panic!("unexpected carrier {s:?}"),
                };
                worst = worst.max(residual);
            }
        }
        let close = (first - prev).norm();
        assert!(close < 1.0e-6, "loop not closed: gap {close}");
        (len, worst)
    }

    /// Two parallel-axis cones of different openings (the reference's
    /// cone/cone quartic): the ruling reduction finds both closed loops,
    /// where a coarse seed mesh can miss one.
    #[test]
    fn ruled_cone_cone_sections_both_loops() {
        let c1 = draw_cone(
            [11.4307383137554, 3.49999999999979, -89.7537975119388],
            Z,
            X,
            80.000725670142287,
            9.45659107381736,
        );
        let c2 = draw_cone(
            [-3.6479413426839, -11.578679656441, -89.9782110643133],
            Z,
            Y,
            5.0,
            0.250951325477062,
        );
        let r = intersect_analytic(&c1, &c2, &tols()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected two loops, got {r:?}");
        };
        assert_eq!(curves.len(), 2);
        let mut lengths = Vec::new();
        for curve in &curves {
            let (len, worst) = spline_length_and_residuals(curve, &c1, &c2);
            assert!(worst < 1.0e-7, "loop leaves a cone by {worst}");
            lengths.push(len);
        }
        lengths.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert!((lengths[0] - 1.29339267).abs() < 1.0e-4, "{lengths:?}");
        assert!((lengths[1] - 2.87315587).abs() < 1.0e-4, "{lengths:?}");
    }

    /// A shallow cone and an offset cylinder: the ruling reduction over the
    /// cone's angle finds both closed loops (the far-apex frame made the
    /// seed box's mesh miss one), in either argument order.
    #[test]
    fn ruled_cone_cylinder_sections_both_loops() {
        let cone = draw_cone(
            [320.17855390753601, 4365.6832614985851, 2.0],
            Z,
            X,
            7.0,
            4365.0,
        );
        let cylinder = AnalyticSurface::Cylinder(
            Cylinder::try_new(
                point![120.7, -50.0, 103.15],
                Y,
                vector![0.0, 0.0, -1.0],
                vector![-1.0, 0.0, 0.0],
                97.5,
            )
            .unwrap(),
        );
        // The solver itself, in both ruling orders: the dispatch uses the
        // cone's rulings; the cylinder's must find the same two loops.
        for (a, b) in [(&cone, &cylinder), (&cylinder, &cone)] {
            let Some(ruled) = ruled_quadric_section(a, b, &tols()) else {
                panic!("ruled graph bailed on a regular pair");
            };
            let SurfacePairResult::Curves(curves) = ruled else {
                panic!("expected two loops, got {ruled:?}");
            };
            assert_eq!(curves.len(), 2);
            for curve in &curves {
                let (len, worst) = spline_length_and_residuals(curve, &cone, &cylinder);
                assert!(worst < 1.0e-7, "loop leaves a carrier by {worst}");
                assert!((len - 615.25387).abs() < 1.0e-3, "loop length {len}");
            }
        }
    }
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::approx_constant,
    clippy::excessive_precision
)]
mod march_tests {
    use super::*;

    fn tols() -> Tolerances {
        Tolerances::spike()
    }

    fn cylinder(axis: Vector3<f64>, radius: f64, origin: [f64; 3]) -> AnalyticSurface {
        let x = if axis.x.abs() < 0.9 {
            Vector3::new(1.0, 0.0, 0.0)
        } else {
            Vector3::new(0.0, 1.0, 0.0)
        };
        let x = (x - axis * x.dot(&axis)).normalize();
        let y = axis.cross(&x);
        AnalyticSurface::Cylinder(
            Cylinder::try_new(
                Point3::new(origin[0], origin[1], origin[2]),
                axis,
                x,
                y,
                radius,
            )
            .unwrap(),
        )
    }

    fn plane(origin: [f64; 3], normal: Vector3<f64>) -> AnalyticSurface {
        let x = if normal.x.abs() < 0.9 {
            Vector3::new(1.0, 0.0, 0.0)
        } else {
            Vector3::new(0.0, 1.0, 0.0)
        };
        let x = (x - normal * x.dot(&normal)).normalize();
        let y = normal.cross(&x);
        AnalyticSurface::Plane(
            Plane::try_new(Point3::new(origin[0], origin[1], origin[2]), x, y).unwrap(),
        )
    }

    /// The oblique cylinder-plane section: one exact closed curve
    /// (the reference's analytic arm), membership pinned through the
    /// implicit forms.
    #[test]
    fn oblique_plane_cylinder_marches_one_closed_curve() {
        let pl = plane([1.0, 2.0, 3.0], Vector3::new(3.0, 1.0, 1.0).normalize());
        let cy = cylinder(Vector3::new(0.0, 0.0, 1.0), 5.0, [0.0, 0.0, 0.0]);
        let r = intersect_analytic(&pl, &cy, &tols()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 1, "an oblique cut is one closed curve");
        let SectionCurve::Ellipse(e) = &curves[0] else {
            panic!("exact ellipse expected, got {curves:?}");
        };
        let ia = ImplicitOf::of(&pl).unwrap();
        let ib = ImplicitOf::of(&cy).unwrap();
        for k in 0..40 {
            let t = std::f64::consts::TAU * k as f64 / 40.0;
            let p = e.point(t);
            let f_plane = ia.value(p);
            assert!(f_plane.abs() < 1e-9, "plane residual {f_plane}");
            let f_cyl = ib.value(p);
            assert!(f_cyl.abs() < 1e-8, "cylinder residual {f_cyl}");
        }
    }

    /// Perpendicular tori meet at the four axis tangency points; the walked
    /// pieces must end on those points, not at the near-tangent samples.
    #[test]
    fn perpendicular_tori_curves_end_at_the_tangency_points() {
        use ocad_geom::Torus;
        let origin = Point3::origin();
        let x = Vector3::new(1.0, 0.0, 0.0);
        let a = Torus::try_new(
            origin,
            x,
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            100.0,
            20.0,
        )
        .unwrap();
        let b = Torus::try_new(
            origin,
            x,
            Vector3::new(0.0, 0.0, -1.0),
            Vector3::new(0.0, 1.0, 0.0),
            100.0,
            20.0,
        )
        .unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Torus(a),
            &AnalyticSurface::Torus(b),
            &tols(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 8);
        let tangencies = [
            Point3::new(120.0, 0.0, 0.0),
            Point3::new(80.0, 0.0, 0.0),
            Point3::new(-80.0, 0.0, 0.0),
            Point3::new(-120.0, 0.0, 0.0),
        ];
        for curve in &curves {
            let SectionCurve::Spline(spline) = curve else {
                panic!("expected walked splines, got {curve:?}");
            };
            let (t0, t1) = spline.domain();
            for t in [t0, t1] {
                let p = spline.point(t).unwrap();
                assert!(
                    tangencies.iter().any(|q| (p - *q).norm() < 1e-8),
                    "endpoint {p:?} is not a tangency point"
                );
            }
        }
    }

    /// Two equal oblique cylinders (the bug21750 configuration shape):
    /// the reference reports exactly two intersection curves.
    #[test]
    fn equal_oblique_cylinders_march_two_curves() {
        let c1 = cylinder(
            Vector3::new(-0.86602540378443815, 0.50000000000000089, 0.0),
            76.5,
            [1031.3339148728076, -113.25868616662650, 56.152387686082520],
        );
        let c2 = cylinder(
            Vector3::new(0.86602540378443915, -0.49999999999999933, 0.0),
            76.5,
            [1017.0706583606553, -103.24955863669388, 56.152387686082548],
        );
        let r = intersect_analytic(&c1, &c2, &tols()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 2, "the reference reports two curves");
        // Antiparallel equal radii hit the exact ruling arm: each line
        // lies on both cylinders (membership through the ruling anchor).
        let AnalyticSurface::Cylinder(cc1) = &c1 else {
            unreachable!()
        };
        for curve in &curves {
            let SectionCurve::Line(line) = curve else {
                panic!("exact ruling expected, got {curve:?}");
            };
            let foot = line.origin() - cc1.axis() * (line.origin() - cc1.origin()).dot(&cc1.axis());
            let perp = (foot - cc1.origin()) - cc1.axis() * (foot - cc1.origin()).dot(&cc1.axis());
            assert!((perp.norm() - 76.5).abs() < 1e-6, "ruling off the wall");
        }
    }

    /// A plane through a sphere's center cuts one great circle — the
    /// section varies along the SEED GRID's u axis only, pinning the
    /// both-axis scan (the bug370 configuration).
    #[test]
    fn center_plane_sphere_marches_one_great_circle() {
        let pl = plane([0.0, 0.0, 0.0], Vector3::new(1.0, 0.0, 0.0));
        let sphere = AnalyticSurface::Sphere(
            ocad_geom::Sphere::try_new(
                Point3::new(0.0, 0.0, 0.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                1.0,
            )
            .unwrap(),
        );
        let r = intersect_analytic(&pl, &sphere, &tols()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 1, "one great circle");
        // The exact plane-sphere ladder carries the section as a circle
        // (radius 1, centered at the origin); the marched fallback behind
        // it stays for the kinds the ladder does not cover.
        let SectionCurve::Circle(circle) = &curves[0] else {
            panic!("exact section circle expected, got {curves:?}");
        };
        assert!((circle.radius() - 1.0).abs() < 1e-12);
        assert!(circle.center().coords.norm() < 1e-12);
        // The marching tier itself still handles the same pair directly.
        let SurfacePairResult::Curves(marched) = march_pair(&pl, &sphere, &tols()).unwrap() else {
            panic!("expected marched curves");
        };
        assert_eq!(marched.len(), 1);
        let SectionCurve::Spline(spline) = &marched[0] else {
            panic!("marched spline expected");
        };
        let ia = ImplicitOf::of(&pl).unwrap();
        let ib = ImplicitOf::of(&sphere).unwrap();
        for k in 4..20 {
            let t = spline.domain().0 + (spline.domain().1 - spline.domain().0) * k as f64 / 24.0;
            let p = spline.point(t).unwrap();
            assert!(ia.value(p).abs() < 1e-6, "plane residual {}", ia.value(p));
            // The level-set tier's coarse chord resampling bounds the
            // walked spline's surface deviation.
            assert!(ib.value(p).abs() < 5e-4, "sphere residual {}", ib.value(p));
        }
    }

    /// The plane-torus analytic arm (the reference's coaxial cases): a
    /// cut perpendicular to the axis gives the exact circles R ± sqrt(r² -
    /// d²); the tangent plane gives one circle; a miss is empty; the
    /// plane containing the axis through the center gives the two tube
    /// circles of radius r.
    #[test]
    fn plane_torus_analytic_arm() {
        let torus = AnalyticSurface::Torus(
            ocad_geom::Torus::try_new(
                Point3::new(0.0, 0.0, 0.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                100.0,
                10.0,
            )
            .unwrap(),
        );
        // A cut 5 above the center: radii 100 +/- sqrt(100 - 25).
        let pl = plane([0.0, 0.0, 5.0], Vector3::new(0.0, 0.0, 1.0));
        let r = intersect_analytic(&pl, &torus, &tols()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 2);
        let h = 75.0f64.sqrt();
        for (curve, want) in curves.iter().zip([100.0 + h, 100.0 - h]) {
            let SectionCurve::Circle(circle) = curve else {
                panic!("analytic circle expected, got {curve:?}");
            };
            assert!((circle.radius() - want).abs() < 1e-9, "radius {want}");
            assert!((circle.center().z - 5.0).abs() < 1e-12);
            assert!(circle.normal().z.abs() > 1.0 - 1e-12);
        }
        // Tangent at the very top: one circle of the major radius.
        let top = plane([0.0, 0.0, 10.0], Vector3::new(0.0, 0.0, 1.0));
        let r = intersect_analytic(&top, &torus, &tols()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 1);
        let SectionCurve::Circle(circle) = &curves[0] else {
            panic!("tangent circle expected, got {:?}", curves[0]);
        };
        assert!((circle.radius() - 100.0).abs() < 1e-9);
        assert!((circle.center().z - 10.0).abs() < 1e-12);
        // A miss: empty.
        let miss = plane([0.0, 0.0, 11.0], Vector3::new(0.0, 0.0, 1.0));
        assert!(matches!(
            intersect_analytic(&miss, &torus, &tols()).unwrap(),
            SurfacePairResult::Empty
        ));
        // The axial plane through the center: two tube circles of radius 10
        // at (0, 0, +/-100) in the plane y = 0.
        let axial = plane([0.0, 0.0, 0.0], Vector3::new(0.0, 1.0, 0.0));
        let r = intersect_analytic(&axial, &torus, &tols()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 2);
        for curve in &curves {
            let SectionCurve::Circle(circle) = curve else {
                panic!("tube circle expected, got {curve:?}");
            };
            assert!((circle.radius() - 10.0).abs() < 1e-9);
            assert!((circle.center().x.abs() - 100.0).abs() < 1e-9);
            assert!(circle.center().y.abs() < 1e-9 && circle.center().z.abs() < 1e-9);
            assert!(circle.normal().y.abs() > 1.0 - 1e-12);
        }
    }

    /// A horizontal plane cutting a torus above the tube center: two
    /// closed rings (the classic double-section case).
    #[test]
    fn plane_torus_marches_two_rings() {
        let pl = plane([0.0, 0.0, 1.0], Vector3::new(0.0, 0.0, 1.0));
        let torus = AnalyticSurface::Torus(
            ocad_geom::Torus::try_new(
                Point3::new(0.0, 0.0, 0.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                5.0,
                2.0,
            )
            .unwrap(),
        );
        let r = intersect_analytic(&pl, &torus, &tols()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 2, "two rings at height 1");
    }

    /// A perpendicular plane-cylinder cut stays in the exact circle arm
    /// (regression over the closed-form ladder).
    #[test]
    fn perpendicular_plane_cylinder_keeps_the_exact_circle() {
        let pl = plane([0.0, 0.0, 4.0], Vector3::new(0.0, 0.0, 1.0));
        let cy = cylinder(Vector3::new(0.0, 0.0, 1.0), 3.0, [0.0, 0.0, 0.0]);
        let r = intersect_analytic(&pl, &cy, &tols()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves");
        };
        assert!(matches!(curves[0], SectionCurve::Circle(_)));
    }

    /// A plane inside the circle band (`sin(angle) < linear_tol / radius`)
    /// still gets a circle centered on the axis-plane crossing, so every
    /// point stays on the cylinder surface.
    #[test]
    fn near_perpendicular_plane_cylinder_circle_stays_on_the_cylinder() {
        let n = Vector3::new(1.0e-7, 0.0, 1.0).normalize();
        let pl = plane([0.0, 0.0, 4.0], n);
        let cy = cylinder(Vector3::new(0.0, 0.0, 1.0), 3.0, [0.0, 0.0, 0.0]);
        let t = Tolerances {
            linear: 1.0e-6,
            angular: 1.0e-12,
        };
        let r = intersect_analytic(&pl, &cy, &t).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves");
        };
        let SectionCurve::Circle(circle) = &curves[0] else {
            panic!("exact circle expected, got {curves:?}");
        };
        let axis_x = circle.center().x;
        let axis_y = circle.center().y;
        assert!(axis_x.abs() < 1.0e-12 && axis_y.abs() < 1.0e-12);
        let implicit = ImplicitOf::of(&cy).unwrap();
        for k in 0..16 {
            let t = std::f64::consts::TAU * k as f64 / 16.0;
            let residual = implicit.value(circle.point(t));
            assert!(residual.abs() < 1.0e-9, "cylinder residual {residual}");
        }
    }

    /// The oblique plane-cylinder cut lands the exact ellipse arm: the
    /// constructed ellipse samples satisfy both surfaces exactly.
    #[test]
    fn oblique_plane_cylinder_keeps_the_exact_ellipse() {
        let pl = plane([1.0, 2.0, 3.0], Vector3::new(3.0, 1.0, 1.0).normalize());
        let cy = cylinder(Vector3::new(0.0, 0.0, 1.0), 5.0, [0.0, 0.0, 0.0]);
        let r = intersect_analytic(&pl, &cy, &tols()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves");
        };
        let SectionCurve::Ellipse(e) = &curves[0] else {
            panic!("exact ellipse expected, got {curves:?}");
        };
        let ia = ImplicitOf::of(&pl).unwrap();
        let ib = ImplicitOf::of(&cy).unwrap();
        for k in 0..40 {
            let t = std::f64::consts::TAU * k as f64 / 40.0;
            let p = e.point(t);
            let f_plane = ia.value(p);
            assert!(f_plane.abs() < 1e-9, "plane residual {f_plane}");
            let f_cyl = ib.value(p);
            assert!(f_cyl.abs() < 1e-8, "cylinder residual {f_cyl}");
        }
    }
    /// The trimmed-cylinder seam-crossing pair (the corpus 0031552 data):
    /// the explicit solver keeps the exposed boundary arc on both sides of
    /// the second cylinder's seam.
    #[test]
    fn trimmed_cylinder_pair_splits_at_the_wrapped_window_seam() {
        let s1 = Cylinder::try_new(
            Point3::new(0.0, 557.800010681152, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(-1.0, 0.0, 0.0),
            347.850006103516,
        )
        .unwrap();
        let a2 = Vector3::new(-0.254420004160252, 0.96709382248213, 0.0).normalize();
        let x2 = Vector3::new(0.96709382248213, 0.254420004160252, 0.0).normalize();
        let s2 = Cylinder::try_new(
            Point3::new(5.45639675193397, 189.209310035068, 0.0),
            a2,
            x2,
            a2.cross(&x2),
            88.5,
        )
        .unwrap();
        let sa = AnalyticSurface::Cylinder(s1);
        let sb = AnalyticSurface::Cylinder(s2);
        let win_a = Some((3.2385, 6.28319, -39.957, 39.957));
        let win_b = Some((6.19592, 6.37045, 0.0, 10.0002));
        let r = intersect_analytic_in(&sa, &sb, &tols(), win_a, win_b).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected the two seam halves, got {r:?}");
        };
        assert_eq!(curves.len(), 2);
        let mut z_ranges = Vec::new();
        for curve in &curves {
            let SectionCurve::Spline(sp) = curve else {
                panic!("expected spline piece, got {curve:?}");
            };
            let (lo, hi) = sp.domain();
            let mut zlo = f64::INFINITY;
            let mut zhi = f64::NEG_INFINITY;
            let ia = ImplicitOf::of(&sa).unwrap();
            let ib = ImplicitOf::of(&sb).unwrap();
            for k in 0..=32 {
                let t = lo + (hi - lo) * k as f64 / 32.0;
                let p = sp.point(t).unwrap();
                zlo = zlo.min(p.z);
                zhi = zhi.max(p.z);
                assert!(ia.value(p).abs() < 1e-4, "first cylinder {}", ia.value(p));
                assert!(ib.value(p).abs() < 1e-4, "second cylinder {}", ib.value(p));
            }
            z_ranges.push((zlo, zhi));
        }
        let upper = z_ranges.iter().any(|&(lo, hi)| lo >= -1.0e-3 && hi > 7.0);
        let lower = z_ranges.iter().any(|&(lo, hi)| hi <= 1.0e-3 && lo < -7.0);
        assert!(upper && lower, "z ranges {z_ranges:?}");
    }

    /// Equal-radius intersecting-axis cylinders: two bisector-plane
    /// ellipses, every sample on both cylinders.
    #[test]
    fn equal_radius_intersecting_cylinders_give_two_ellipses() {
        let c1 = cylinder(Vector3::new(0.0, 0.0, 1.0), 5.0, [0.0, 0.0, 0.0]);
        let c2 = cylinder(Vector3::new(1.0, 0.0, 0.0), 5.0, [0.0, 0.0, 0.0]);
        let r = intersect_analytic(&c1, &c2, &tols()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected two ellipses, got {r:?}");
        };
        assert_eq!(curves.len(), 2);
        let ia = ImplicitOf::of(&c1).unwrap();
        let ib = ImplicitOf::of(&c2).unwrap();
        for curve in &curves {
            let SectionCurve::Ellipse(e) = curve else {
                panic!("expected ellipse, got {curve:?}");
            };
            for k in 0..40 {
                let t = std::f64::consts::TAU * k as f64 / 40.0;
                let p = e.point(t);
                assert!(ia.value(p).abs() < 1e-8, "first residual {}", ia.value(p));
                assert!(ib.value(p).abs() < 1e-8, "second residual {}", ib.value(p));
            }
        }
    }

    /// Coaxial cylinder-cone: one circle per nappe at `R_cyl / tan(semi)`
    /// above and below the apex.
    #[test]
    fn coaxial_cylinder_cone_gives_two_nappe_circles() {
        let cy = cylinder(Vector3::new(0.0, 0.0, 1.0), 2.0, [0.0, 0.0, 0.0]);
        let cone = ocad_geom::Cone::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            0.5,
        )
        .unwrap();
        let co = AnalyticSurface::Cone(cone.clone());
        let r = intersect_analytic(&cy, &co, &tols()).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected two circles, got {r:?}");
        };
        assert_eq!(curves.len(), 2);
        let dist = 2.0 / ocad_math::deterministic::tan(0.5);
        let mut centers: Vec<f64> = curves
            .iter()
            .map(|c| {
                let SectionCurve::Circle(circle) = c else {
                    panic!("expected circle, got {c:?}");
                };
                assert!((circle.radius() - 2.0).abs() < 1e-12);
                circle.center().z
            })
            .collect();
        centers.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        assert!((centers[0] + dist).abs() < 1e-10);
        assert!((centers[1] - dist).abs() < 1e-10);
    }
}

/// The reached-tolerance measure behind the `bopcurves` report: the largest
/// first-order deviation of the section curves from one of the two analytic
/// carriers, sampled along each curve (`|F| / |grad F|` at the samples; a
/// carrier without an analytic form contributes nothing, since the 3d
/// curve lies on it by the engine's own residual gate). A result with no
/// measurable sample reports the approximation tolerance the command
/// passes its engine.
pub fn section_deviation(
    curves: &[SectionCurve],
    a: &ocad_geom::AnalyticSurface,
    b: &ocad_geom::AnalyticSurface,
) -> f64 {
    let views = [ImplicitOf::of(a), ImplicitOf::of(b)];
    let mut reached = 0.0f64;
    let mut measured = 0usize;
    for curve in curves {
        let carrier = Carrier3View {
            curve: curve.clone(),
        };
        for k in 0..=8 {
            let t = k as f64 / 8.0;
            let Some(p) = carrier.point(t) else {
                continue;
            };
            for view in views.iter().flatten() {
                let grad = view.gradient(p).norm();
                if grad > 1.0e-30 {
                    reached = reached.max(view.value(p).abs() / grad);
                    measured += 1;
                }
            }
        }
    }
    if measured == 0 { 1.0e-7 } else { reached }
}

/// The first-order deviation sampled at the isolated contact points (the
/// same metric family as [`section_deviation`], one sample per point).
pub fn contact_deviation(
    points: &[Point3<f64>],
    a: &ocad_geom::AnalyticSurface,
    b: &ocad_geom::AnalyticSurface,
) -> f64 {
    let views = [ImplicitOf::of(a), ImplicitOf::of(b)];
    let mut reached = 0.0f64;
    let mut measured = 0usize;
    for p in points {
        for view in views.iter().flatten() {
            let grad = view.gradient(*p).norm();
            if grad > 1.0e-30 {
                reached = reached.max(view.value(*p).abs() / grad);
                measured += 1;
            }
        }
    }
    if measured == 0 { 1.0e-7 } else { reached }
}

/// The same first-order deviation over each curve's own clipped parameter
/// range `(first, last)` (the window-clipped pieces the face probe stores).
pub fn section_deviation_ranged(
    curves: &[(SectionCurve, f64, f64)],
    a: &ocad_geom::AnalyticSurface,
    b: &ocad_geom::AnalyticSurface,
) -> f64 {
    let views = [ImplicitOf::of(a), ImplicitOf::of(b)];
    let mut reached = 0.0f64;
    let mut measured = 0usize;
    for (curve, first, last) in curves {
        let carrier = Carrier3View {
            curve: curve.clone(),
        };
        for k in 0..=8 {
            let t = first + (last - first) * (k as f64 / 8.0);
            let Some(p) = carrier.point(t) else {
                continue;
            };
            for view in views.iter().flatten() {
                let grad = view.gradient(p).norm();
                if grad > 1.0e-30 {
                    reached = reached.max(view.value(p).abs() / grad);
                    measured += 1;
                }
            }
        }
    }
    if measured == 0 { 1.0e-7 } else { reached }
}

/// A tiny section-curve evaluator for the deviation sampling.
struct Carrier3View {
    curve: SectionCurve,
}

impl Carrier3View {
    fn point(&self, t: f64) -> Option<Point3<f64>> {
        match &self.curve {
            SectionCurve::Line(l) => Some(l.point(t)),
            SectionCurve::Circle(c) => Some(c.point(t)),
            SectionCurve::Ellipse(e) => Some(e.point(t)),
            SectionCurve::Spline(s) => s.point(t).ok(),
            SectionCurve::Parabola(par) => Some(par.point(t)),
            SectionCurve::Hyperbola(hyp) => Some(hyp.point(t)),
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod plane_cone_probe {
    use super::*;
    use nalgebra::Point3;
    use ocad_geom::{Cone, Plane};

    /// The corpus pair OCC513a × OCC513b: the cutting plane sits almost
    /// exactly at the generatrix angle of a 0.44-rad cone with a negative
    /// semi-angle — the marginal hyperbola/parabola frontier.
    #[test]
    fn occ513_marginal_frontier_yields_one_ellipse() {
        let plane = Plane::try_new(
            Point3::new(-19.16393280029, -10.75841522217, 38.50001144409),
            nalgebra::Vector3::new(0.903366553971716, 0.428869291469168, 0.0),
            nalgebra::Vector3::new(9.04100676107092e-16, -1.90438981867994e-15, 1.0),
        )
        .unwrap();
        let radius = 12.5651488304172;
        let semi = -0.443240731606482_f64;
        let location = Point3::new(-18.30619430542, -4.768371582031e-7, 38.50001144409);
        let apex = location - nalgebra::Vector3::new(1.0, 0.0, 0.0) * (radius / semi.tan());
        let cone = Cone::try_new(
            apex,
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
            nalgebra::Vector3::new(0.0, 0.0, 1.0),
            semi,
        )
        .unwrap();
        let tolerances = ocad_math::Tolerances::spike();
        let result = intersect_analytic(
            &ocad_geom::AnalyticSurface::Plane(plane),
            &ocad_geom::AnalyticSurface::Cone(cone),
            &tolerances,
        )
        .unwrap();
        // The reference yields one curve: the marginal section sits on
        // the hyperbola side of the frontier by 1e-8, an immensely
        // elongated ellipse pair branch — exactly the near-degenerate
        // case the marching tier lost.
        let SurfacePairResult::Curves(curves) = result else {
            panic!("the marginal frontier pair must yield curves");
        };
        assert_eq!(curves.len(), 1);
        assert!(matches!(curves[0], SectionCurve::Ellipse(_)));
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod plane_cone_cases {
    use super::*;
    use nalgebra::{Point3, Vector3};
    use ocad_geom::{Cone, Plane};

    /// The classic family: a unit 45-degree cone at the origin, cut by
    /// planes at every tilt — the reference analytic arm's case spread
    /// (circle, ellipse, parabola, hyperbola pair, through-apex lines).
    fn cone45() -> Cone {
        Cone::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, -1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            std::f64::consts::FRAC_PI_4,
        )
        .unwrap()
    }

    #[test]
    fn perpendicular_plane_gives_a_circle() {
        let plane = Plane::try_new(
            Point3::new(0.0, 0.0, -2.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let result = intersect_analytic(
            &ocad_geom::AnalyticSurface::Plane(plane),
            &ocad_geom::AnalyticSurface::Cone(cone45()),
            &ocad_math::Tolerances::spike(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = result else {
            panic!("circle section expected");
        };
        assert_eq!(curves.len(), 1);
        let SectionCurve::Circle(circle) = &curves[0] else {
            panic!("expected a circle, got {:?}", curves[0]);
        };
        // The nappe at z = -2 (v = 2 below the apex along -z): radius 2.
        assert!((circle.radius() - 2.0).abs() < 1.0e-9);
        assert!((circle.center().z + 2.0).abs() < 1.0e-9);
    }

    #[test]
    fn oblique_plane_gives_an_ellipse() {
        // A plane steeper than the generatrix angle (60 degrees from
        // horizontal on the 45-degree cone) closes around the nappe: the
        // bounded section is an ellipse. Hand expansion of the algebra's
        // own output: x^2/1.5 + (z+1.5)^2/0.75 = 1.
        let tilt = 60.0_f64.to_radians();
        let plane = Plane::try_new(
            Point3::new(0.0, 0.0, -1.0),
            Vector3::new(0.0, -tilt.sin(), tilt.cos()),
            Vector3::new(1.0, 0.0, 0.0),
        )
        .unwrap();
        let result = intersect_analytic(
            &ocad_geom::AnalyticSurface::Plane(plane),
            &ocad_geom::AnalyticSurface::Cone(cone45()),
            &ocad_math::Tolerances::spike(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = result else {
            panic!("ellipse section expected");
        };
        assert_eq!(curves.len(), 1);
        assert!(matches!(curves[0], SectionCurve::Ellipse(_)));
    }

    #[test]
    fn generatrix_parallel_plane_gives_a_parabola() {
        // Exactly at the generatrix angle the section leaves the nappe
        // unbounded on one side: the parabola frontier.
        let tilt = 45.0_f64.to_radians();
        let plane = Plane::try_new(
            Point3::new(0.0, 0.0, -1.0),
            Vector3::new(0.0, -tilt.sin(), tilt.cos()),
            Vector3::new(1.0, 0.0, 0.0),
        )
        .unwrap();
        let result = intersect_analytic(
            &ocad_geom::AnalyticSurface::Plane(plane),
            &ocad_geom::AnalyticSurface::Cone(cone45()),
            &ocad_math::Tolerances::spike(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = result else {
            panic!("parabola section expected, got {result:?}");
        };
        assert_eq!(curves.len(), 1, "{curves:?}");
        assert!(
            matches!(curves[0], SectionCurve::Parabola(_)),
            "{:?}",
            curves[0]
        );
    }

    #[test]
    fn axis_parallel_plane_gives_two_hyperbola_branches() {
        // The plane x = 2: parallel to the axis (shallower than any
        // generatrix), so the section runs unbounded on both nappes.
        let plane = Plane::try_new(
            Point3::new(2.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
        )
        .unwrap();
        let result = intersect_analytic(
            &ocad_geom::AnalyticSurface::Plane(plane),
            &ocad_geom::AnalyticSurface::Cone(cone45()),
            &ocad_math::Tolerances::spike(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = result else {
            panic!("hyperbola branches expected");
        };
        // One branch per nappe, both fed from the same section parameters.
        assert_eq!(curves.len(), 2);
        for curve in &curves {
            assert!(matches!(curve, SectionCurve::Hyperbola(_)));
        }
        // The two branches sit on opposite sides of the center: the pair
        // is centrally symmetric.
        let SectionCurve::Hyperbola(h1) = &curves[0] else {
            unreachable!()
        };
        let SectionCurve::Hyperbola(h2) = &curves[1] else {
            unreachable!()
        };
        let p1 = h1.point(1.1_f64);
        let p2 = h2.point(1.1_f64);
        let mirror = h1.center() + (h1.center() - p1);
        assert!((p2 - mirror).norm() < 1.0e-9);
    }

    #[test]
    fn through_apex_plane_gives_two_generatrices() {
        // The plane y = 0: it contains the axis, so the section is the
        // two generatrices.
        let plane = Plane::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
        )
        .unwrap();
        let result = intersect_analytic(
            &ocad_geom::AnalyticSurface::Plane(plane),
            &ocad_geom::AnalyticSurface::Cone(cone45()),
            &ocad_math::Tolerances::spike(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = result else {
            panic!("generatrix lines expected");
        };
        assert_eq!(curves.len(), 2);
        for curve in &curves {
            let SectionCurve::Line(line) = curve else {
                panic!("expected lines");
            };
            // Each generatrix makes the 45-degree angle with the axis and
            // passes through the apex.
            let d = line.derivative().normalize();
            let angle = (d.dot(&Vector3::new(0.0, 0.0, -1.0))).abs().acos();
            assert!((angle - std::f64::consts::FRAC_PI_4).abs() < 1.0e-9);
            assert!((line.point(0.0).z.abs()) < 1.0e-9);
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod bug29673_probe {
    use super::*;
    use ocad_geom::{Cone, Plane};

    /// bug29673: a horizontal plane containing a horizontal cone axis (the
    /// through-apex family, two generatrices) - the corpus pair's numbers.
    #[test]
    fn plane_containing_the_axis_yields_two_generatrices() {
        let plane = Plane::try_new(
            Point3::new(2000.1228668941912, -1293.0, 10000.0),
            nalgebra::Vector3::new(-0.258104768872902_7, -0.966116933028847, 0.0),
            nalgebra::Vector3::new(-0.966116933028847, 0.258104768872903, 0.0),
        )
        .unwrap();
        let radius = 0.12286689419124741_f64;
        let semi = 1.3097363389843149_f64;
        let frame_origin = Point3::new(2000.0, -1293.0, 10000.0);
        let axis = nalgebra::Vector3::new(0.0, -1.0, 0.0);
        let apex = frame_origin - axis * (radius / semi.tan());
        let cone = Cone::try_new(
            apex,
            axis,
            nalgebra::Vector3::new(-1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
            semi,
        )
        .unwrap();
        let r = intersect_analytic(
            &ocad_geom::AnalyticSurface::Plane(plane),
            &ocad_geom::AnalyticSurface::Cone(cone),
            &Tolerances::spike(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected the through-apex generatrices, got {r:?}");
        };
        assert_eq!(curves.len(), 2, "two generatrices through the apex");
    }

    /// bug29673: the apex-in-plane generatrix-parallel cut (|cos| matches
    /// the generatrix width to 1e-16) - the tangency degeneracy gives one
    /// generatrix; a strict k > 1 rejection read the rounding as empty.
    #[test]
    fn generatrix_parallel_apex_cut_yields_one_tangency_line() {
        let plane = Plane::try_new(
            Point3::new(2000.1228668941912, -1293.0, 10000.0),
            nalgebra::Vector3::new(-0.966116933028847, 0.258104768872903, 0.0),
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
        )
        .unwrap();
        let radius = 0.12286689419124741_f64;
        let semi = 1.3097363389843149_f64;
        let frame_origin = Point3::new(2000.0, -1293.0, 10000.0);
        let axis = nalgebra::Vector3::new(0.0, -1.0, 0.0);
        let apex = frame_origin - axis * (radius / semi.tan());
        let cone = Cone::try_new(
            apex,
            axis,
            nalgebra::Vector3::new(-1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
            semi,
        )
        .unwrap();
        let r = intersect_analytic(
            &ocad_geom::AnalyticSurface::Plane(plane),
            &ocad_geom::AnalyticSurface::Cone(cone),
            &Tolerances::spike(),
        )
        .unwrap();
        let SurfacePairResult::Tangent(curves) = r else {
            panic!("expected the tangency generatrix, got {r:?}");
        };
        assert_eq!(curves.len(), 1, "one generatrix, tangent to the plane");
    }

    /// bug22720: a plane through the sphere's center - the great circle
    /// (the corpus pair's own numbers).
    #[test]
    fn plane_through_the_center_yields_the_great_circle() {
        let plane = Plane::try_new(
            Point3::new(0.0, 0.0, 0.0),
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 0.0, 1.0),
        )
        .unwrap();
        let sphere = ocad_geom::Sphere::try_new(
            Point3::new(0.0, 0.0, 0.0),
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 0.0, 1.0),
            nalgebra::Vector3::new(0.0, -1.0, 0.0),
            1.0,
        )
        .unwrap();
        let r = intersect_analytic(
            &ocad_geom::AnalyticSurface::Plane(plane),
            &ocad_geom::AnalyticSurface::Sphere(sphere),
            &Tolerances::spike(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected the great circle, got {r:?}");
        };
        assert!(matches!(curves[0], SectionCurve::Circle(_)));
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod int_quad_quad_pins {
    //! The quadric-quadric analytic solver's behavioral pins, converted
    //! from the reference's IntAna_IntQuadQuad gtest cases (the parallel
    //! and skew cylinder arms' tolerance contracts).

    use super::*;
    use ocad_geom::{Cylinder, Sphere};

    fn z_cylinder(origin: (f64, f64, f64), radius: f64) -> AnalyticSurface {
        AnalyticSurface::Cylinder(
            Cylinder::try_new(
                Point3::new(origin.0, origin.1, origin.2),
                nalgebra::Vector3::new(0.0, 0.0, 1.0),
                nalgebra::Vector3::new(1.0, 0.0, 0.0),
                nalgebra::Vector3::new(0.0, 1.0, 0.0),
                radius,
            )
            .unwrap(),
        )
    }

    /// A near-tangent parallel pair (the center distance misses the radius
    /// sum by 1e-9, well inside the 1e-4 tolerance) reads as the tangency
    /// topology, not two rulings. Recorded divergence: the reference's
    /// solver collapses this to one line for the section consumers, ours
    /// answers the typed contact for the boolean pipeline.
    #[test]
    fn near_tangent_parallel_pair_reads_as_tangency() {
        let t = Tolerances::spike();
        let mut t = t;
        t.linear = 1.0e-4;
        let a = z_cylinder((0.0, 0.0, 0.0), 1.0);
        let b = z_cylinder((2.0 - 1.0e-9, 0.0, 0.0), 1.0);
        let r = intersect_analytic(&a, &b, &t).unwrap();
        assert!(
            matches!(r, SurfacePairResult::Tangent(_)),
            "near-tangent pair: {r:?}"
        );
    }

    /// A clear non-tangent parallel pair keeps the two rulings.
    #[test]
    fn non_tangent_parallel_pair_keeps_two_rulings() {
        let t = Tolerances::spike();
        let a = z_cylinder((0.0, 0.0, 0.0), 1.0);
        let b = z_cylinder((1.8, 0.0, 0.0), 1.0);
        let r = intersect_analytic(&a, &b, &t).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected the two rulings, got {r:?}");
        };
        assert_eq!(curves.len(), 2);
    }

    /// Skew externally tangent cylinders (perpendicular axes, the axis
    /// lines passing at exactly the radius sum) touch at one point; the
    /// point sits at each radius from the corresponding axis (the
    /// reference's point-contact arm).
    #[test]
    fn skew_external_tangency_touches_at_one_point() {
        let t = Tolerances::spike();
        let (r1, r2) = (3.0_f64, 2.0_f64);
        let a = z_cylinder((0.0, 0.0, 0.0), r1);
        let b = AnalyticSurface::Cylinder(
            Cylinder::try_new(
                Point3::new(0.0, r1 + r2, 0.0),
                nalgebra::Vector3::new(1.0, 0.0, 0.0),
                nalgebra::Vector3::new(0.0, 1.0, 0.0),
                nalgebra::Vector3::new(0.0, 0.0, 1.0),
                r2,
            )
            .unwrap(),
        );
        let r = intersect_analytic(&a, &b, &t).unwrap();
        let SurfacePairResult::Points(points) = r else {
            panic!("expected the tangency point, got {r:?}");
        };
        assert_eq!(points.len(), 1);
        let p = points[0];
        // Distance from cylinder 1's axis (the z-line through the origin)
        // and from cylinder 2's axis (the x-line through (0, r1+r2, 0)).
        let d1 = (p.x * p.x + p.y * p.y).sqrt();
        let d2 = ((p.y - r1 - r2) * (p.y - r1 - r2) + p.z * p.z).sqrt();
        assert!((d1 - r1).abs() < 1.0e-9, "axis-1 distance {d1}");
        assert!((d2 - r2).abs() < 1.0e-9, "axis-2 distance {d2}");
    }

    /// The coaxial cone-sphere pair (the corpus's own numbers: cone base
    /// radius 15 apex at z=10, sphere radius 10 at the origin): one circle
    /// at the lower crossing and the apex as the contact point, reported
    /// together (the reference's line-and-point outputs).
    #[test]
    fn coaxial_cone_sphere_yields_circle_and_apex_point() {
        let t = Tolerances::spike();
        let apex = Point3::new(0.0, 0.0, 10.0);
        let axis = nalgebra::Vector3::new(0.0, 0.0, -1.0);
        let (x, y) = (
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
        );
        let cone = AnalyticSurface::Cone(
            ocad_geom::Cone::try_new(apex, axis, x, y, (15.0f64 / 10.0).atan()).unwrap(),
        );
        let sphere = AnalyticSurface::Sphere(
            Sphere::try_new(
                Point3::new(0.0, 0.0, 0.0),
                x,
                y,
                nalgebra::Vector3::new(0.0, 0.0, 1.0),
                10.0,
            )
            .unwrap(),
        );
        let r = intersect_analytic(&cone, &sphere, &t).unwrap();
        let SurfacePairResult::Mixed { curves, points } = r else {
            panic!("expected the circle and the apex point together, got {r:?}");
        };
        assert_eq!(curves.len(), 1, "one crossing circle");
        assert_eq!(points.len(), 1, "the apex contact");
        assert!((points[0] - apex).norm() < 1.0e-9, "the point is the apex");
        let SectionCurve::Circle(circle) = &curves[0] else {
            panic!("expected a circle, got {:?}", curves[0]);
        };
        // The circle's plane sits at z ~ 3.846 with radius ~ 9.23.
        let z = circle.center().z;
        assert!((z - 3.8461538461538463).abs() < 1.0e-6, "circle height {z}");
        assert!(
            (circle.radius() - 9.23076923076923).abs() < 1.0e-5,
            "circle radius {}",
            circle.radius()
        );
        // Every sampled point sits on both carriers.
        for k in 0..12 {
            let p = circle.point(std::f64::consts::TAU * k as f64 / 12.0);
            let d_sphere = (p - Point3::new(0.0, 0.0, 0.0)).norm();
            assert!((d_sphere - 10.0).abs() < 1.0e-9, "off sphere: {d_sphere}");
            let cone_r = (p.x * p.x + p.y * p.y).sqrt();
            assert!(
                (cone_r - 1.5 * (10.0 - p.z)).abs() < 1.0e-9,
                "off cone: {cone_r}"
            );
        }
    }

    /// The coaxial cylinder-sphere pair (the closed-form ladder): the
    /// two exact height circles, every sample on both carriers (the
    /// reference's quadric-quadric smoke case).
    #[test]
    fn cylinder_sphere_pair_circles_on_both_carriers() {
        let t = Tolerances::spike();
        let a = z_cylinder((0.0, 0.0, 0.0), 3.0);
        let b = AnalyticSurface::Sphere(
            Sphere::try_new(
                Point3::new(0.0, 0.0, 0.0),
                nalgebra::Vector3::new(1.0, 0.0, 0.0),
                nalgebra::Vector3::new(0.0, 1.0, 0.0),
                nalgebra::Vector3::new(0.0, 0.0, 1.0),
                5.0,
            )
            .unwrap(),
        );
        let r = intersect_analytic(&a, &b, &t).unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected section curves, got {r:?}");
        };
        assert!(!curves.is_empty());
        let ia = ImplicitOf::of(&a).unwrap();
        let ib = ImplicitOf::of(&b).unwrap();
        let mut checked = 0usize;
        for curve in &curves {
            let samples: Vec<_> = match curve {
                SectionCurve::Spline(s) => {
                    let (lo, hi) = s.domain();
                    (0..=16)
                        .filter_map(|k| s.point(lo + (hi - lo) * (k as f64 / 16.0)).ok())
                        .collect()
                }
                SectionCurve::Circle(c) => (0..16)
                    .map(|k| c.point(std::f64::consts::TAU * k as f64 / 16.0))
                    .collect(),
                _ => Vec::new(),
            };
            for p in samples {
                checked += 1;
                assert!(ia.value(p).abs() < 2.0e-2, "off cylinder: {}", ia.value(p));
                assert!(ib.value(p).abs() < 2.0e-2, "off sphere: {}", ib.value(p));
            }
        }
        assert!(checked >= 8, "membership sampled on both carriers");
    }

    /// Two equal coaxial cones with offset apices meet on the bisector
    /// plane: one circle (the cone-cone arm reduces to plane-cone).
    #[test]
    fn coaxial_equal_cones_intersect_in_a_circle() {
        let x = nalgebra::Vector3::new(1.0, 0.0, 0.0);
        let y = nalgebra::Vector3::new(0.0, 1.0, 0.0);
        let z = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let c1 = ocad_geom::Cone::try_new(Point3::origin(), z, x, y, std::f64::consts::FRAC_PI_4)
            .unwrap();
        let c2 = ocad_geom::Cone::try_new(
            Point3::new(0.0, 0.0, 2.0),
            z,
            x,
            y,
            std::f64::consts::FRAC_PI_4,
        )
        .unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Cone(c1),
            &AnalyticSurface::Cone(c2),
            &Tolerances::spike(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected the bisector circle, got {r:?}");
        };
        let [SectionCurve::Circle(circle)] = curves.as_slice() else {
            panic!("expected one circle, got {curves:?}");
        };
        assert!((circle.center() - Point3::new(0.0, 0.0, 1.0)).norm() < 1e-12);
        assert!((circle.radius() - 1.0).abs() < 1e-12);
    }

    /// A coaxial cylinder crossing a ring torus in its tube band: two
    /// circles at the symmetric axial offsets from the torus center.
    #[test]
    fn coaxial_cylinder_torus_gives_symmetric_circles() {
        let x = nalgebra::Vector3::new(1.0, 0.0, 0.0);
        let y = nalgebra::Vector3::new(0.0, 1.0, 0.0);
        let z = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let torus = ocad_geom::Torus::try_new(Point3::origin(), x, y, z, 3.0, 1.0).unwrap();
        let cyl = Cylinder::try_new(Point3::origin(), z, x, y, 2.5).unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Cylinder(cyl),
            &AnalyticSurface::Torus(torus.clone()),
            &Tolerances::spike(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected two circles, got {r:?}");
        };
        assert_eq!(curves.len(), 2);
        let dz = (1.0f64 - (0.5f64).powi(2)).sqrt();
        let mut zs = Vec::new();
        for curve in &curves {
            let SectionCurve::Circle(circle) = curve else {
                panic!("expected a circle, got {curve:?}");
            };
            assert!((circle.radius() - 2.5).abs() < 1e-12);
            zs.push(circle.center().z);
            for k in 0..8 {
                let p = circle.point(std::f64::consts::TAU * k as f64 / 8.0);
                let rho = (p.x * p.x + p.y * p.y).sqrt();
                let torus_res = ((rho - 3.0).powi(2) + p.z * p.z - 1.0).abs();
                assert!(torus_res < 1e-9, "off torus: {p:?}");
            }
        }
        zs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert!((zs[0] + dz).abs() < 1e-12 && (zs[1] - dz).abs() < 1e-12);
        // Offset axes fall out of the analytic arm to the walking tier
        // (the reference retries its parametric intersector when the
        // quadric solver has no geometric solution).
        let off = Cylinder::try_new(Point3::new(1.0, 0.0, 0.0), z, x, y, 2.5).unwrap();
        let off_result = intersect_analytic(
            &AnalyticSurface::Cylinder(off),
            &AnalyticSurface::Torus(torus),
            &Tolerances::spike(),
        )
        .expect("offset axes must fall back to the walking tier");
        assert!(!matches!(off_result, SurfacePairResult::Same));
    }

    /// Coaxial cone-torus: a 60-degree cone from the torus center cuts
    /// the ring torus in four coaxial circles (two per opening side).
    #[test]
    fn coaxial_cone_torus_gives_four_circles() {
        let x = nalgebra::Vector3::new(1.0, 0.0, 0.0);
        let y = nalgebra::Vector3::new(0.0, 1.0, 0.0);
        let z = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let cone =
            ocad_geom::Cone::try_new(Point3::origin(), z, x, y, 60.0_f64.to_radians()).unwrap();
        let torus = ocad_geom::Torus::try_new(Point3::origin(), x, y, z, 30.0, 20.0).unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Cone(cone),
            &AnalyticSurface::Torus(torus),
            &Tolerances::spike(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected four circles, got {r:?}");
        };
        assert_eq!(curves.len(), 4);
        let k = 60.0_f64.to_radians().tan();
        let mut radii: Vec<f64> = curves
            .iter()
            .map(|c| match c {
                SectionCurve::Circle(circle) => {
                    assert!(circle.normal().z.abs() > 1.0 - 1e-12);
                    circle.radius()
                }
                other => panic!("expected circle, got {other:?}"),
            })
            .collect();
        radii.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let zs = [6.3760027791051055_f64, 19.60475933442806];
        for (z, r) in zs.iter().flat_map(|z| [(*z, z * k), (-*z, z * k)]) {
            assert!(
                radii.iter().any(|q| (*q - r).abs() < 1e-9),
                "missing circle radius {r} at z={z}"
            );
        }
    }
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::excessive_precision,
    clippy::too_many_arguments
)]
mod resolution_tests {
    use super::*;
    use crate::param_surface::ParamSurface;
    use nalgebra::{point, vector};

    const X: Vector3<f64> = vector![1.0, 0.0, 0.0];
    const Y: Vector3<f64> = vector![0.0, 1.0, 0.0];
    const Z: Vector3<f64> = vector![0.0, 0.0, 1.0];

    fn close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() <= expected.abs() * 1.0e-12,
            "resolution {actual:e} != reference {expected:e}"
        );
    }

    #[test]
    fn analytic_surface_resolution_matches_reference_controls() {
        let r3d = 1.0e-7;
        let plane_surface =
            AnalyticSurface::Plane(Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap());
        let plane = AnalyticPort::windowed(&plane_surface, None);
        close(plane.u_resolution(r3d), 1.0e-7);
        close(plane.v_resolution(r3d), 1.0e-7);

        let cylinder_surface = AnalyticSurface::Cylinder(
            Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap(),
        );
        let cylinder = AnalyticPort::windowed(&cylinder_surface, None);
        close(cylinder.u_resolution(r3d), 5.000_000_000_000_000_4e-8);
        close(cylinder.v_resolution(r3d), 1.0e-7);

        let sphere_surface =
            AnalyticSurface::Sphere(Sphere::try_new(point![0.0, 0.0, 0.0], X, Y, Z, 3.0).unwrap());
        let sphere = AnalyticPort::windowed(&sphere_surface, None);
        close(sphere.u_resolution(r3d), 3.333_333_333_333_333_4e-8);
        close(sphere.v_resolution(r3d), 3.333_333_333_333_333_4e-8);

        let torus_surface = AnalyticSurface::Torus(
            ocad_geom::Torus::try_new(point![0.0, 0.0, 0.0], X, Y, Z, 5.0, 1.5).unwrap(),
        );
        let torus = AnalyticPort::windowed(&torus_surface, None);
        close(torus.u_resolution(r3d), 1.538_461_538_461_538_5e-8);
        close(torus.v_resolution(r3d), 6.666_666_666_666_668_1e-8);

        // The reference probe's cone (semi-angle 0.5, zero-height radius 2,
        // reference V in [1, 5]); this carrier's axial v is
        // v_zero + cos(semi) * V, so the V resolution scales by cos(semi).
        let semi = 0.5_f64;
        let v_zero = 2.0 / semi.tan();
        let v0 = v_zero + semi.cos() * 1.0;
        let v1 = v_zero + semi.cos() * 5.0;
        let cone_surface =
            AnalyticSurface::Cone(Cone::try_new(point![0.0, 0.0, 0.0], Z, X, Y, semi).unwrap());
        let cone =
            AnalyticPort::windowed(&cone_surface, Some((0.0, std::f64::consts::TAU, v0, v1)));
        close(cone.u_resolution(r3d), 2.274_211_871_506_867_9e-8);
        close(cone.v_resolution(r3d), 1.0e-7 * semi.cos().abs());
    }
}
