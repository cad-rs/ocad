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

use nalgebra::{Point3, Vector3};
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
    /// tangent cylinder). Contact topology, not a section curve.
    Tangent,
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
    match (a, b) {
        (AnalyticSurface::Plane(p1), AnalyticSurface::Plane(p2)) => Ok(plane_plane(p1, p2, t)),
        (AnalyticSurface::Plane(p), AnalyticSurface::Cylinder(c)) => plane_cylinder(p, c, t),
        (AnalyticSurface::Cylinder(c), AnalyticSurface::Plane(p)) => plane_cylinder(p, c, t),
        (AnalyticSurface::Plane(p), AnalyticSurface::Sphere(s)) => Ok(plane_sphere(p, s, t)),
        (AnalyticSurface::Sphere(s), AnalyticSurface::Plane(p)) => Ok(plane_sphere(p, s, t)),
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
                return Ok(cylinder_cylinder_parallel(c1, c2, t));
            }
            if let Some(point) = cylinder_cylinder_skew_tangent(c1, c2, t) {
                return Ok(SurfacePairResult::Points(vec![point]));
            }
            march_pair_win(a, b, t, win_a, win_b)
        }
        (AnalyticSurface::Cone(c), AnalyticSurface::Sphere(sp))
        | (AnalyticSurface::Sphere(sp), AnalyticSurface::Cone(c)) => {
            Ok(cone_sphere_coaxial(c, sp, t))
        }
        (AnalyticSurface::Cone(c1), AnalyticSurface::Cone(c2)) => match cone_cone(c1, c2, t) {
            Some(result) => Ok(result),
            None => march_pair_win(a, b, t, win_a, win_b),
        },
        (AnalyticSurface::Cylinder(c), AnalyticSurface::Torus(tor))
        | (AnalyticSurface::Torus(tor), AnalyticSurface::Cylinder(c)) => {
            match cylinder_torus(c, tor, t) {
                Some(result) => Ok(result),
                None => Err(IntersectError::UnsupportedPair {
                    a: "cylinder",
                    b: "torus",
                }),
            }
        }
        (AnalyticSurface::Cone(c), AnalyticSurface::Torus(tor))
        | (AnalyticSurface::Torus(tor), AnalyticSurface::Cone(c)) => match cone_torus(c, tor, t) {
            Some(result) => Ok(result),
            None => Err(IntersectError::UnsupportedPair {
                a: "cone",
                b: "torus",
            }),
        },
        (x, y) if carries_implicit(x) && carries_implicit(y) => {
            march_pair_win(a, b, t, win_a, win_b)
        }
        (x, y) => Err(IntersectError::UnsupportedPair {
            a: kind_name(x),
            b: kind_name(y),
        }),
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

/// The coaxial cone-sphere section: with the sphere's center on the cone's
/// axis, the sphere equation pulls to one quadratic in the axial parameter.
/// Each root is a circle at that height, and a root at the apex (the
/// sphere passing through it) degenerates to the contact point. Off-axis
/// centers and tilted axes are the walking tier's general quartic.
/// Two parallel-axis equal-angle cones: subtracting the implicit forms
/// gives a plane through the axis midpoint, and the plane-cone section is
/// the exact conic of the pair (the coaxial case's circle included).
fn cone_cone(c1: &Cone, c2: &Cone, t: &Tolerances) -> Option<SurfacePairResult> {
    let a1 = c1.axis();
    let a2 = c2.axis();
    if a1.cross(&a2).norm() > t.angular {
        return None;
    }
    if (c1.semi_angle().abs() - c2.semi_angle().abs()).abs() > t.linear.max(t.angular) {
        return None;
    }
    let d = c2.apex() - c1.apex();
    if d.norm() <= t.linear {
        return Some(SurfacePairResult::Same);
    }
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
    let axis = c.axis();
    let parallel = sp.z_dir().cross(&axis).norm() >= t.angular;
    // The sphere center must sit on the cone's axis line.
    let rel = sp.center() - c.apex();
    let along = rel.dot(&axis);
    let off = rel - axis * along;
    if parallel || off.norm() > t.linear {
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
    if disc < 0.0 || a <= 1.0e-30 {
        return SurfacePairResult::Empty;
    }
    let root = disc.sqrt();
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
        } else if let Ok(circle) =
            ocad_geom::Circle3::try_new(c.apex() + axis * v, c.x_dir(), c.y_dir(), radius.abs())
        {
            curves.push(SectionCurve::Circle(circle));
        }
    }
    match (curves.len(), points.len()) {
        (0, 0) => SurfacePairResult::Empty,
        (0, _) => SurfacePairResult::Points(points),
        (_, 0) => SurfacePairResult::Curves(curves),
        _ => SurfacePairResult::Mixed { curves, points },
    }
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

/// One marched polyline, resampled into a spline over its chord length.
pub(crate) fn polyline_to_spline(points: &[Point3<f64>]) -> Option<SectionCurve> {
    if points.len() < 4 {
        return None;
    }
    // Chord-length samples over the marched polyline, resampled to a
    // bounded count: dense enough that the interpolating cubic tracks
    // the walked polyline's length and curvature (the 64-sample cap cut
    // corners on long loops: 0.3% length loss on a 1880-long curve).
    let resample = 256.min(points.len());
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
    let mut samples = Vec::with_capacity(resample);
    for k in 0..resample {
        let target = total * k as f64 / (resample - 1) as f64;
        let mut idx = lengths.partition_point(|&l| l < target);
        if idx == 0 {
            idx = 1;
        }
        if idx >= points.len() {
            idx = points.len() - 1;
        }
        let seg = lengths[idx] - lengths[idx - 1];
        let frac = if seg > 1.0e-30 {
            (target - lengths[idx - 1]) / seg
        } else {
            0.0
        };
        let p = points[idx - 1].lerp(&points[idx], frac);
        samples.push(nalgebra::Vector4::new(p.x, p.y, p.z, 1.0));
    }
    let spline = ocad_geom::interpolate::interpolate_curve(&samples, (0.0, total)).ok()?;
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

    fn window(&self) -> ((f64, f64), (f64, f64)) {
        if let Some(win) = self.win {
            return win;
        }
        const TAU: f64 = std::f64::consts::TAU;
        match self.surface {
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
        }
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
        let fit = |range: (f64, f64), clip: Option<(f64, f64)>| -> (f64, f64) {
            match clip {
                Some((lo, hi)) if lo.is_finite() && hi.is_finite() => {
                    (range.0.max(lo), range.1.min(hi))
                }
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
                None => range,
            }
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
                if tan_abs > 1.0e-30 {
                    let v_rad = (r_c + scale) / tan_abs;
                    let (lo, hi) = (axial.0.max(-v_rad), axial.1.min(v_rad));
                    if lo <= hi {
                        return ((0.0, std::f64::consts::TAU), (lo, hi));
                    }
                }
                ((0.0, std::f64::consts::TAU), axial)
            }
            _ => self.window(),
        };
        match self.win {
            Some((wu, wv)) => (fit(base.0, Some(wu)), fit(base.1, Some(wv))),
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
    // A plane's parameter frame has no seams: the level-set walk on the
    // plane's (u, v) domain carries the whole section as one closed curve
    // (the other carrier's implicit form is the level function).
    if let AnalyticSurface::Plane(_) = a {
        let port = AnalyticPort::windowed(a, win_a);
        return crate::param_surface::march_imp_param(b, &port, t);
    }
    if let AnalyticSurface::Plane(_) = b {
        let port = AnalyticPort::windowed(b, win_b);
        return crate::param_surface::march_imp_param(a, &port, t);
    }
    let pa = AnalyticPort::windowed(a, win_a);
    let pb = AnalyticPort::windowed(b, win_b);
    let both_cylinders = matches!(
        (a, b),
        (AnalyticSurface::Cylinder(_), AnalyticSurface::Cylinder(_))
    );
    let result = if both_cylinders {
        crate::param_surface::march_param_pair_split(&pa, &pb, t)?
    } else {
        crate::param_surface::march_param_pair(&pa, &pb, t)?
    };
    Ok(result)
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
/// the touch at tangency, `Empty` when the plane misses.
fn plane_sphere(pl: &Plane, s: &ocad_geom::Sphere, t: &Tolerances) -> SurfacePairResult {
    let n = pl.normal();
    let gap = (s.center() - pl.origin()).dot(&n);
    let r_section2 = s.radius() * s.radius() - gap * gap;
    if r_section2 < -t.linear * t.linear {
        return SurfacePairResult::Empty;
    }
    if r_section2 <= t.linear * t.linear {
        return SurfacePairResult::Tangent;
    }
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

/// Plane-cylinder with the axis perpendicular to the plane (a section
/// circle), parallel to the plane (zero, one, or two rulings), or oblique
/// (an ellipse: unsupported here, algebra tier).
fn plane_cylinder(
    pl: &Plane,
    cy: &Cylinder,
    t: &Tolerances,
) -> Result<SurfacePairResult, IntersectError> {
    let n = pl.normal();
    let axis_alignment = cy.axis().dot(&n).abs();
    if (axis_alignment - 1.0).abs() <= t.angular {
        // Plane perpendicular to the axis: both surfaces are infinite, so
        // the section circle always exists, centered where the axis
        // pierces the plane (the reference solver's line-plane crossing;
        // tangency and emptiness are impossible in this configuration).
        let gap = (cy.origin() - pl.origin()).dot(&n);
        let center = cy.origin() - gap * n;
        let (x_dir, y_dir) = in_plane_frame(n);
        match Circle3::try_new(center, x_dir, y_dir, cy.radius()) {
            Ok(circle) => Ok(SurfacePairResult::Curves(vec![SectionCurve::Circle(
                circle,
            )])),
            Err(_) => Ok(SurfacePairResult::Empty),
        }
    } else if axis_alignment <= t.angular {
        // Axis parallel to the plane, in the reference solver's shape
        // (the reference quadric-quadric solver's parallel branch): the
        // foot of the perpendicular from the axis anchor to the plane is
        // omega = anchor - dist * n; rulings run from omega +/- h * axey
        // with h^2 = r^2 - dist^2 and axey = axis x n (in-plane,
        // perpendicular to the axis). Tangent when |dist| ~= r.
        let dist = (cy.origin() - pl.origin()).dot(&n);
        let r = cy.radius();
        if (dist.abs() - r).abs() <= t.linear {
            Ok(SurfacePairResult::Tangent)
        } else if dist.abs() > r + t.linear {
            Ok(SurfacePairResult::Empty)
        } else {
            let omega = cy.origin() - dist * n;
            let h = (r * r - dist * dist).sqrt();
            let axey = cy.axis().cross(&n).normalize();
            let mut curves = Vec::new();
            for signed in [-h, h] {
                let anchor = omega + signed * axey;
                if let Ok(line) = Line3::try_new(anchor, cy.axis()) {
                    curves.push(SectionCurve::Line(line));
                }
            }
            Ok(SurfacePairResult::Curves(curves))
        }
    } else {
        // Oblique plane: the section ellipse, exactly. The axis meets the
        // plane at the ellipse center; the major semi-axis is R / |cos|
        // along the tilt direction m (the axis's in-plane projection),
        // the minor is R across it.
        let cos_phi = cy.axis().dot(&n);
        let center = cy.origin() + cy.axis() * ((pl.origin() - cy.origin()).dot(&n) / cos_phi);
        let major_dir = (cy.axis() - n * cos_phi).normalize();
        let minor_dir = major_dir.cross(&n);
        let major = cy.radius() / cos_phi.abs();
        let ellipse =
            Ellipse3::try_new(center, major_dir, minor_dir, major, cy.radius()).map_err(|_| {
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
        SurfacePairResult::Tangent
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
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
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
    fn cylinder_tangency_and_separation() {
        let c1 = Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let touching = Cylinder::try_new(point![4.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let inside = Cylinder::try_new(point![0.5, 0.0, 0.0], Z, X, Y, 1.0).unwrap();
        let far = Cylinder::try_new(point![10.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let a = AnalyticSurface::Cylinder(c1);
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Cylinder(touching), &tols()).unwrap(),
            SurfacePairResult::Tangent
        );
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Cylinder(inside), &tols()).unwrap(),
            SurfacePairResult::Empty
        );
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Cylinder(far), &tols()).unwrap(),
            SurfacePairResult::Empty
        );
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
        let SurfacePairResult::Curves(curves) = r else {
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
            matches!(r, SurfacePairResult::Tangent),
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

    /// The general cylinder-sphere pair (the walking tier): at least one
    /// real curve, every sample on both carriers (the reference's general
    /// quadric-quadric smoke case).
    #[test]
    fn cylinder_sphere_pair_marches_real_curves() {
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
            if let SectionCurve::Spline(s) = curve {
                let (lo, hi) = s.domain();
                for k in 0..=16 {
                    let p = s.point(lo + (hi - lo) * (k as f64 / 16.0)).unwrap();
                    checked += 1;
                    assert!(ia.value(p).abs() < 2.0e-2, "off cylinder: {}", ia.value(p));
                    assert!(ib.value(p).abs() < 2.0e-2, "off sphere: {}", ib.value(p));
                }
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
        // Offset axes fall out of the analytic arm to the walking tier.
        let off = Cylinder::try_new(Point3::new(1.0, 0.0, 0.0), z, x, y, 2.5).unwrap();
        assert!(matches!(
            intersect_analytic(
                &AnalyticSurface::Cylinder(off),
                &AnalyticSurface::Torus(torus),
                &Tolerances::spike(),
            ),
            Err(crate::IntersectError::UnsupportedPair { .. })
        ));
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
