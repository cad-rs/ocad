//! B-rep model: the topology arena bound to geometry (K-01, K-08; TS-16/17).
//!
//! A [`Body`] owns one [`ocad_topo::Topology`] plus parallel geometry tables:
//! vertex points, edge curves with parameter ranges and per-entity
//! tolerances, and face surfaces. Surfaces and curves are plain values
//! shared by cloning between bodies — boolean rebuilds re-use the *same
//! surface value* on every split face, which is what keeps analytic types
//! analytic through exact operations (G-01; the reference behavior of the
//! OCCT pipeline recorded in docs/tech-selection.md TS-20).
//!
//! Kernel crate: pure computation (chapter 6, rule 4). Bodies are immutable
//! values (rule 13): operations build and return new ones.

use nalgebra::{Point2, Point3};
use ocad_geom::{
    BSplineCurve, BSplineSurface, Circle3, Curve2, CurveKind, GeomError, Line3, ParamCurve3,
};
use ocad_kernel::fast_path::{self, PathId};
use ocad_topo::{EdgeId, FaceId, Sense, ShellId, SolidId, Topology, VertexId};

mod offset_support;

pub use offset_support::SurfaceAccuracy;

fn scaled_point(center: Point3<f64>, factor: f64, point: Point3<f64>) -> Point3<f64> {
    center + (point - center) * factor
}

/// Position and the two first surface partials at one `(u, v)` parameter.
pub type SurfacePartials = (Point3<f64>, nalgebra::Vector3<f64>, nalgebra::Vector3<f64>);

/// The curve carried by one edge, in its own parametrization: [`Line3`] by
/// arc length, [`Circle3`] by angle, the conics by their own angles
/// (eccentric / focal form / hyperbolic), splines by knot parameter.
#[derive(Debug, Clone, PartialEq)]
pub enum Curve3 {
    /// Straight segment.
    Line(Line3),
    /// Circular arc or full circle.
    Circle(Circle3),
    /// Elliptic arc or full ellipse.
    Ellipse(ocad_geom::Ellipse3),
    /// Parabolic arc.
    Parabola(ocad_geom::Parabola3),
    /// Hyperbolic arc.
    Hyperbola(ocad_geom::Hyperbola3),
    /// (Rational) B-spline, clamped.
    Spline(BSplineCurve),
    /// Trimmed carrier: the window (u1, u2) in BASIS parameters — the
    /// reference's trimmed curve does NOT re-base (its first parameter
    /// stays uTrim1). sense=false is the reversed traversal (the
    /// reference's trim with U1>U2 reverses): points stay, derivatives
    /// flip sign.
    Trimmed(Box<TrimmedCurve3>),
    /// Offset carrier: basis shifted by `distance` along the normal defined
    /// by a reference direction (the reference's offset curve).
    Offset(Box<OffsetCurve3>),
}

/// The trimmed-curve carrier payload.
#[derive(Debug, Clone, PartialEq)]
pub struct TrimmedCurve3 {
    pub basis: Curve3,
    pub u1: f64,
    pub u2: f64,
    /// true = the traversal runs u1 -> u2; false = reversed (derivatives
    /// flip sign, points unchanged).
    pub sense: bool,
}

/// The offset-curve carrier payload: `P(u) = B(u) + d * (T x D)/|T x D|`
/// with `T` the basis first derivative and `D` the reference direction
/// (the reference's offset-curve evaluation).
#[derive(Debug, Clone, PartialEq)]
pub struct OffsetCurve3 {
    pub basis: Curve3,
    pub distance: f64,
    pub ref_dir: nalgebra::Vector3<f64>,
}

impl Curve3 {
    /// The parameter length after which a closed curve repeats: a full
    /// conic's turn, or the domain of a spline that ends where it starts.
    pub fn period(&self) -> Option<f64> {
        match self {
            Curve3::Circle(_) | Curve3::Ellipse(_) => Some(std::f64::consts::TAU),
            Curve3::Spline(spline) => {
                let (lo, hi) = spline.domain();
                let (a, b) = (spline.point(lo).ok()?, spline.point(hi).ok()?);
                let scale = a.coords.norm().max(b.coords.norm()).max(1.0);
                (hi > lo && (a - b).norm() <= 1.0e-7 * scale).then_some(hi - lo)
            }
            _ => None,
        }
    }

    /// `t` brought into the domain, where the curve is a closed spline: it is
    /// evaluated there alone, but a surface on it is walked round and round.
    pub fn wrapped(&self, t: f64) -> f64 {
        let Curve3::Spline(spline) = self else {
            return t;
        };
        let (lo, hi) = spline.domain();
        if (lo..=hi).contains(&t) || self.period().is_none() {
            return t;
        }
        lo + (t - lo).rem_euclid(hi - lo)
    }

    /// Point at parameter `t`.
    pub fn point(&self, t: f64) -> Result<Point3<f64>, BodyError> {
        match self {
            Curve3::Line(c) => Ok(c.point(t)),
            Curve3::Circle(c) => Ok(c.point(t)),
            Curve3::Ellipse(c) => Ok(c.point(t)),
            Curve3::Parabola(c) => Ok(c.point(t)),
            Curve3::Hyperbola(c) => Ok(c.point(t)),
            Curve3::Spline(c) => c.point(t).map_err(|_| BodyError::Evaluation),
            Curve3::Trimmed(t2) => t2.basis.point(t),
            Curve3::Offset(o) => offset3_point(&o.basis, t, o.distance, o.ref_dir),
        }
    }

    /// First derivative at `t`.
    pub fn derivative(&self, t: f64) -> Result<nalgebra::Vector3<f64>, BodyError> {
        match self {
            Curve3::Line(c) => Ok(c.derivative()),
            Curve3::Circle(c) => Ok(c.derivative(t)),
            Curve3::Ellipse(c) => Ok(c.derivative(t)),
            Curve3::Parabola(c) => Ok(c.derivative(t)),
            Curve3::Hyperbola(c) => Ok(c.derivative(t)),
            Curve3::Spline(c) => c.derivative(t).map_err(|_| BodyError::Evaluation),
            Curve3::Trimmed(t2) => {
                let d = t2.basis.derivative(t)?;
                Ok(if t2.sense { d } else { -d })
            }
            Curve3::Offset(o) => {
                // The closed form: P' = B' + d*n' with n the unit normal
                // W/|W|, W = T x D (T the basis tangent, D the constant
                // reference direction) - the chain rule on the normal, no
                // numerical differentiation (chapter 6 rule 12).
                let basis_t1 = o.basis.derivative(t)?;
                let basis_t2 = o.basis.second_derivative(t)?;
                let w = basis_t1.cross(&o.ref_dir);
                let m = w.norm();
                if m <= 1e-12 {
                    return Err(BodyError::Evaluation);
                }
                let w1 = basis_t2.cross(&o.ref_dir);
                let n1 = w1 / m - w * (w.dot(&w1) / (m * m * m));
                Ok(basis_t1 + n1 * o.distance)
            }
        }
    }

    /// Position and first derivative at `t` in one evaluation for the
    /// hot carried curves; other variants share the point/derivative arms.
    pub fn point_and_derivative(
        &self,
        t: f64,
    ) -> Result<(Point3<f64>, nalgebra::Vector3<f64>), BodyError> {
        match self {
            Curve3::Line(c) => Ok((c.point(t), c.derivative())),
            Curve3::Circle(c) => Ok((c.point(t), c.derivative(t))),
            Curve3::Ellipse(c) => Ok((c.point(t), c.derivative(t))),
            Curve3::Parabola(c) => Ok((c.point(t), c.derivative(t))),
            Curve3::Hyperbola(c) => Ok((c.point(t), c.derivative(t))),
            Curve3::Spline(c) => c.point_and_derivative(t).map_err(|_| BodyError::Evaluation),
            Curve3::Trimmed(t2) => {
                let (p, d) = t2.basis.point_and_derivative(t)?;
                Ok((p, if t2.sense { d } else { -d }))
            }
            Curve3::Offset(_) => Ok((self.point(t)?, self.derivative(t)?)),
        }
    }

    /// Position and first derivative at an arbitrary parameter, extending
    /// the polynomial carriers past their clamped domains (the swept and
    /// offset surfaces evaluate their bases past the original trimming).
    pub fn point_and_derivative_extended(
        &self,
        t: f64,
    ) -> Result<(Point3<f64>, nalgebra::Vector3<f64>), BodyError> {
        match self {
            Curve3::Line(c) => Ok((c.point(t), c.derivative())),
            Curve3::Circle(c) => Ok((c.point(t), c.derivative(t))),
            Curve3::Ellipse(c) => Ok((c.point(t), c.derivative(t))),
            Curve3::Parabola(c) => Ok((c.point(t), c.derivative(t))),
            Curve3::Hyperbola(c) => Ok((c.point(t), c.derivative(t))),
            Curve3::Spline(c) => c
                .point_and_derivative_extended(t)
                .map_err(|_| BodyError::Evaluation),
            Curve3::Trimmed(t2) => {
                let (p, d) = t2.basis.point_and_derivative_extended(t)?;
                Ok((p, if t2.sense { d } else { -d }))
            }
            Curve3::Offset(_) => self.point_and_derivative(t),
        }
    }

    /// Second derivative at `t`.
    pub fn second_derivative(&self, t: f64) -> Result<nalgebra::Vector3<f64>, BodyError> {
        match self {
            Curve3::Line(c) => Ok(c.second_derivative()),
            Curve3::Circle(c) => Ok(c.second_derivative(t)),
            Curve3::Ellipse(c) => Ok(c.second_derivative(t)),
            Curve3::Parabola(c) => Ok(c.second_derivative()),
            Curve3::Hyperbola(c) => Ok(c.second_derivative(t)),
            Curve3::Spline(c) => c.second_derivative(t).map_err(|_| BodyError::Evaluation),
            Curve3::Trimmed(t2) => t2.basis.second_derivative(t),
            Curve3::Offset(o) => {
                // The closed form: P'' = B'' + d*n'' - the second chain
                // rule on the unit normal (see the D1 arm).
                let basis_t1 = o.basis.derivative(t)?;
                let basis_t2 = o.basis.second_derivative(t)?;
                let basis_t3 = o.basis.third_derivative(t)?;
                let w = basis_t1.cross(&o.ref_dir);
                let m = w.norm();
                if m <= 1e-12 {
                    return Err(BodyError::Evaluation);
                }
                let w1 = basis_t2.cross(&o.ref_dir);
                let w2 = basis_t3.cross(&o.ref_dir);
                let s1 = w.dot(&w1);
                let s2 = w1.dot(&w1);
                let s3 = w.dot(&w2);
                let m3 = m * m * m;
                let n2 = w2 / m - w1 * (2.0 * s1 / m3) - w * ((s2 + s3) / m3)
                    + w * (3.0 * s1 * s1 / (m3 * m));
                Ok(basis_t2 + n2 * o.distance)
            }
        }
    }

    /// Second derivative at an arbitrary parameter, extending the
    /// polynomial carriers past their clamped domains (the offset-mitre
    /// sections evaluate their bases past the source trimming; the
    /// reference's offset curves use the same natural extension). A nested
    /// offset keeps its in-domain closed form: past the domain it needs
    /// the basis third derivative, which has no extension contract here.
    pub fn second_derivative_extended(&self, t: f64) -> Result<nalgebra::Vector3<f64>, BodyError> {
        match self {
            Curve3::Line(c) => Ok(c.second_derivative()),
            Curve3::Circle(c) => Ok(c.second_derivative(t)),
            Curve3::Ellipse(c) => Ok(c.second_derivative(t)),
            Curve3::Parabola(c) => Ok(c.second_derivative()),
            Curve3::Hyperbola(c) => Ok(c.second_derivative(t)),
            Curve3::Spline(c) => c
                .point_derivatives_extended(t)
                .map(|(_, _, d2)| d2)
                .map_err(|_| BodyError::Evaluation),
            Curve3::Trimmed(t2) => t2.basis.second_derivative_extended(t),
            Curve3::Offset(_) => self.second_derivative(t),
        }
    }

    /// Third derivative at `t`. A nested offset refuses (its own third
    /// derivative rides the basis fourth derivative, not carried).
    pub fn third_derivative(&self, t: f64) -> Result<nalgebra::Vector3<f64>, BodyError> {
        match self {
            Curve3::Line(c) => Ok(c.third_derivative()),
            Curve3::Circle(c) => Ok(c.third_derivative(t)),
            Curve3::Ellipse(c) => Ok(c.third_derivative(t)),
            Curve3::Parabola(c) => Ok(c.third_derivative()),
            Curve3::Hyperbola(c) => Ok(c.third_derivative(t)),
            Curve3::Spline(c) => c.third_derivative(t).map_err(|_| BodyError::Evaluation),
            Curve3::Trimmed(t2) => {
                let d = t2.basis.third_derivative(t)?;
                Ok(if t2.sense { d } else { -d })
            }
            Curve3::Offset(_) => Err(BodyError::Unsupported),
        }
    }

    /// The natural parameter domain: unbounded for lines, parabolas and
    /// hyperbolas; one turn for circles and ellipses; the knot span for
    /// splines.
    pub fn domain(&self) -> (f64, f64) {
        match self {
            Curve3::Line(_) | Curve3::Parabola(_) | Curve3::Hyperbola(_) => {
                (f64::NEG_INFINITY, f64::INFINITY)
            }
            Curve3::Circle(_) | Curve3::Ellipse(_) => (0.0, std::f64::consts::TAU),
            Curve3::Trimmed(t2) => (t2.u1, t2.u2),
            Curve3::Offset(o) => o.basis.domain(),
            Curve3::Spline(c) => c.domain(),
        }
    }

    /// The factor mapping this curve's parameter under a positive uniform
    /// scaling `factor` about any center: the scaled curve satisfies
    /// `C'(factor * t) = scale(C(t))`. Arc-length and focal-parameter
    /// carriers scale their parameter; angle, hyperbolic and knot carriers
    /// keep it; trimmed and offset carriers inherit their basis.
    pub fn parameter_scaling(&self, factor: f64) -> f64 {
        match self {
            Curve3::Line(_) | Curve3::Parabola(_) => factor,
            Curve3::Trimmed(t2) => t2.basis.parameter_scaling(factor),
            Curve3::Offset(o) => o.basis.parameter_scaling(factor),
            _ => 1.0,
        }
    }

    /// The curve under a positive uniform scaling about `center`: the same
    /// geometric variant with scaled dimensions and parameters mapped by
    /// [`Self::parameter_scaling`]. Returns `None` for a non-positive or
    /// non-finite factor, or if a constructed carrier rejects its scaled data.
    pub fn scaled(&self, center: Point3<f64>, factor: f64) -> Option<Self> {
        if !(factor.is_finite() && factor > 0.0) {
            return None;
        }
        let sp = |point| scaled_point(center, factor, point);
        match self {
            Curve3::Line(c) => ocad_geom::Line3::try_new(sp(c.origin()), c.derivative())
                .ok()
                .map(Curve3::Line),
            Curve3::Circle(c) => ocad_geom::Circle3::try_new(
                sp(c.center()),
                c.x_dir(),
                c.y_dir(),
                c.radius() * factor,
            )
            .ok()
            .map(Curve3::Circle),
            Curve3::Ellipse(c) => ocad_geom::Ellipse3::try_new(
                sp(c.center()),
                c.x_dir(),
                c.y_dir(),
                c.major_radius() * factor,
                c.minor_radius() * factor,
            )
            .ok()
            .map(Curve3::Ellipse),
            Curve3::Parabola(c) => ocad_geom::Parabola3::try_new_with_x(
                sp(c.vertex()),
                c.normal(),
                c.x_dir(),
                c.focal() * factor,
            )
            .ok()
            .map(Curve3::Parabola),
            Curve3::Hyperbola(c) => ocad_geom::Hyperbola3::try_new(
                sp(c.center()),
                c.x_dir(),
                c.y_dir(),
                c.major_radius() * factor,
                c.minor_radius() * factor,
            )
            .ok()
            .map(Curve3::Hyperbola),
            Curve3::Spline(c) => {
                let controls = c
                    .controls()
                    .iter()
                    .map(|control| {
                        let p = sp(Point3::new(control.x, control.y, control.z));
                        nalgebra::Vector4::new(p.x, p.y, p.z, control.w)
                    })
                    .collect();
                BSplineCurve::try_new(c.degree(), c.knots().to_vec(), controls)
                    .ok()
                    .map(Curve3::Spline)
            }
            Curve3::Trimmed(t2) => {
                let window = t2.basis.parameter_scaling(factor);
                let basis = t2.basis.scaled(center, factor)?;
                Some(Curve3::Trimmed(Box::new(TrimmedCurve3 {
                    basis,
                    u1: t2.u1 * window,
                    u2: t2.u2 * window,
                    sense: t2.sense,
                })))
            }
            Curve3::Offset(o) => {
                let basis = o.basis.scaled(center, factor)?;
                Some(Curve3::Offset(Box::new(OffsetCurve3 {
                    basis,
                    distance: o.distance * factor,
                    ref_dir: o.ref_dir,
                })))
            }
        }
    }

    /// The curve under a rigid transform (same variant, K-06).
    pub fn transformed(&self, t: &ocad_math::Rigid3) -> Self {
        match self {
            Curve3::Line(c) => Curve3::Line(c.transformed(t)),
            Curve3::Circle(c) => Curve3::Circle(c.transformed(t)),
            Curve3::Ellipse(c) => Curve3::Ellipse(c.transformed(t)),
            Curve3::Parabola(c) => Curve3::Parabola(c.transformed(t)),
            Curve3::Hyperbola(c) => Curve3::Hyperbola(c.transformed(t)),
            Curve3::Spline(c) => Curve3::Spline(c.transformed(t)),
            Curve3::Trimmed(t2) => Curve3::Trimmed(Box::new(TrimmedCurve3 {
                basis: t2.basis.transformed(t),
                u1: t2.u1,
                u2: t2.u2,
                sense: t2.sense,
            })),
            // A rigid transform has scale factor 1, so the offset value
            // carries through unchanged (the reference scales the offset
            // value by |scale|).
            Curve3::Offset(o) => Curve3::Offset(Box::new(OffsetCurve3 {
                basis: o.basis.transformed(t),
                distance: o.distance,
                ref_dir: t.apply_vector(o.ref_dir),
            })),
        }
    }
}

/// The closed 3D carrier enum as the curve port (docs/tech-selection.md
/// §26): evaluation delegates to the carrier's own methods — the trimmed
/// window's reversal semantics live there and only there — and the spline
/// arm propagates the carrier's own evaluation error.
impl ParamCurve3 for Curve3 {
    fn value(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        match self {
            Curve3::Spline(c) => c.point(t),
            other => Self::point(other, t).map_err(|_| GeomError::OutOfDomain),
        }
    }

    fn d1(&self, t: f64) -> Result<nalgebra::Vector3<f64>, GeomError> {
        match self {
            Curve3::Spline(c) => c.derivative(t),
            other => Self::derivative(other, t).map_err(|_| GeomError::OutOfDomain),
        }
    }

    fn d2(&self, t: f64) -> Result<nalgebra::Vector3<f64>, GeomError> {
        match self {
            Curve3::Spline(c) => c.second_derivative(t),
            other => Self::second_derivative(other, t).map_err(|_| GeomError::OutOfDomain),
        }
    }

    fn bounds(&self) -> (f64, f64) {
        Self::domain(self)
    }

    fn kind(&self) -> CurveKind {
        match self {
            Curve3::Line(_) => CurveKind::Line,
            Curve3::Circle(_) => CurveKind::Circle,
            Curve3::Ellipse(_) => CurveKind::Ellipse,
            Curve3::Parabola(_) => CurveKind::Parabola,
            Curve3::Hyperbola(_) => CurveKind::Hyperbola,
            Curve3::Spline(_) => CurveKind::Spline,
            Curve3::Trimmed(_) => CurveKind::Trimmed,
            Curve3::Offset(_) => CurveKind::Offset,
        }
    }

    fn arcs(&self, range: (f64, f64)) -> Vec<ocad_geom::CurveArc> {
        match self {
            Curve3::Spline(c) => c.arcs(range),
            _ => Vec::new(),
        }
    }
}

/// The 3D offset evaluation (the reference's offset-curve formula):
/// `P(u) = B(u) + (T x D) * d / |T x D|` with `T` the basis first
/// derivative at `u` and `D` the reference direction.
pub fn offset3_point(
    basis: &Curve3,
    u: f64,
    distance: f64,
    ref_dir: nalgebra::Vector3<f64>,
) -> Result<Point3<f64>, BodyError> {
    let p = basis.point(u)?;
    let t_dir = basis.derivative(u)?;
    let n = t_dir.cross(&ref_dir);
    let r = n.norm();
    if r <= 1e-12 {
        return Ok(p);
    }
    Ok(p + n * (distance / r))
}

/// The surface carried by one face. The five analytic variants are kept
/// distinct from the spline variant so exact operations can never blur them
/// (G-01, TS-18).
#[derive(Debug, Clone, PartialEq)]
pub enum Surface {
    /// Plane.
    Plane(ocad_geom::Plane),
    /// Cylinder of revolution.
    Cylinder(ocad_geom::Cylinder),
    /// Cone of revolution.
    Cone(ocad_geom::Cone),
    /// Sphere.
    Sphere(ocad_geom::Sphere),
    /// Torus.
    Torus(ocad_geom::Torus),
    /// Linear extrusion of a basis curve along a fixed direction.
    Extrusion(ExtrusionSurface),
    /// (Rational) B-spline surface, clamped.
    Spline(BSplineSurface),
    /// Surface of revolution over a carried basis curve.
    Revolution(RevolutionSurface),
    /// Offset surface over a carried basis surface (the reference's offset
    /// surface): every point moves `distance` along the basis normal.
    Offset(Box<OffsetSurface>),
}

impl Surface {
    /// The analytic half of this surface, if it is analytic.
    pub fn analytic(&self) -> Option<ocad_geom::AnalyticSurface> {
        match self {
            Surface::Plane(s) => Some(ocad_geom::AnalyticSurface::Plane(s.clone())),
            Surface::Cylinder(s) => Some(ocad_geom::AnalyticSurface::Cylinder(s.clone())),
            Surface::Cone(s) => Some(ocad_geom::AnalyticSurface::Cone(s.clone())),
            Surface::Sphere(s) => Some(ocad_geom::AnalyticSurface::Sphere(s.clone())),
            Surface::Torus(s) => Some(ocad_geom::AnalyticSurface::Torus(s.clone())),
            Surface::Extrusion(_)
            | Surface::Spline(_)
            | Surface::Revolution(_)
            | Surface::Offset(_) => None,
        }
    }

    /// The analytic primitive equal to this carrier, including an
    /// extrusion whose basis and direction close to a plane or a right
    /// circular cylinder. The surface-surface and split-table paths use
    /// this closed form; the DRAW intersection probe keeps [`Self::analytic`]
    /// so an extrusion stays in its swept parameterization there.
    pub fn analytic_primitive(&self) -> Option<ocad_geom::AnalyticSurface> {
        if let Surface::Extrusion(s) = self {
            return fast_path::attempt(PathId::ExtrusionAsPrimitive, || {
                s.as_plane()
                    .or_else(|| s.as_plane_geometric())
                    .map(ocad_geom::AnalyticSurface::Plane)
                    .or_else(|| s.as_cylinder().map(ocad_geom::AnalyticSurface::Cylinder))
            });
        }
        self.analytic()
    }

    /// The `(u, v)` parameter factors of a positive uniform scaling: the
    /// scaled surface satisfies `S'(du * u, dv * v) = scale(S(u, v))`.
    /// Planes scale both parameters; cylinders and cones scale only their
    /// axial parameter; spheres, tori and splines keep angles and knots;
    /// swept and offset carriers follow their basis.
    pub fn parameter_scaling(&self, factor: f64) -> (f64, f64) {
        match self {
            Surface::Plane(_) => (factor, factor),
            Surface::Cylinder(_) | Surface::Cone(_) => (1.0, factor),
            Surface::Extrusion(s) => (s.basis.parameter_scaling(factor), factor),
            Surface::Revolution(s) => (1.0, s.basis.parameter_scaling(factor)),
            Surface::Offset(s) => s.basis.parameter_scaling(factor),
            Surface::Sphere(_) | Surface::Torus(_) | Surface::Spline(_) => (1.0, 1.0),
        }
    }

    /// The surface under a positive uniform scaling about `center`: the same
    /// geometric variant with scaled dimensions and parameters mapped by
    /// [`Self::parameter_scaling`]. Returns `None` for a non-positive or
    /// non-finite factor, or if a constructed carrier rejects its scaled data.
    pub fn scaled(&self, center: Point3<f64>, factor: f64) -> Option<Self> {
        if !(factor.is_finite() && factor > 0.0) {
            return None;
        }
        let sp = |point| scaled_point(center, factor, point);
        match self {
            Surface::Plane(s) => ocad_geom::Plane::try_new(sp(s.origin()), s.u_dir(), s.v_dir())
                .ok()
                .map(Surface::Plane),
            Surface::Cylinder(s) => ocad_geom::Cylinder::try_new(
                sp(s.origin()),
                s.axis(),
                s.x_dir(),
                s.y_dir(),
                s.radius() * factor,
            )
            .ok()
            .map(Surface::Cylinder),
            Surface::Cone(s) => ocad_geom::Cone::try_new(
                sp(s.apex()),
                s.axis(),
                s.x_dir(),
                s.y_dir(),
                s.semi_angle(),
            )
            .ok()
            .map(|cone| Surface::Cone(cone.with_v_zero(s.v_zero() * factor))),
            Surface::Sphere(s) => ocad_geom::Sphere::try_new(
                sp(s.center()),
                s.x_dir(),
                s.y_dir(),
                s.z_dir(),
                s.radius() * factor,
            )
            .ok()
            .map(Surface::Sphere),
            Surface::Torus(s) => ocad_geom::Torus::try_new(
                sp(s.center()),
                s.x_dir(),
                s.y_dir(),
                s.z_dir(),
                s.major_radius() * factor,
                s.minor_radius() * factor,
            )
            .ok()
            .map(Surface::Torus),
            Surface::Extrusion(s) => {
                let basis = s.basis.scaled(center, factor)?;
                ExtrusionSurface::try_new(basis, s.dir)
                    .ok()
                    .map(Surface::Extrusion)
            }
            Surface::Spline(s) => {
                let controls = s
                    .controls()
                    .iter()
                    .map(|control| {
                        let p = sp(Point3::new(control.x, control.y, control.z));
                        nalgebra::Vector4::new(p.x, p.y, p.z, control.w)
                    })
                    .collect();
                BSplineSurface::try_new(
                    s.degree_u(),
                    s.degree_v(),
                    s.knots_u().to_vec(),
                    s.knots_v().to_vec(),
                    controls,
                )
                .ok()
                .map(Surface::Spline)
            }
            Surface::Revolution(s) => {
                let basis = s.basis.scaled(center, factor)?;
                RevolutionSurface::try_new(basis, sp(s.origin), s.dir)
                    .ok()
                    .map(Surface::Revolution)
            }
            Surface::Offset(s) => {
                let basis = s.basis.scaled(center, factor)?;
                Some(Surface::Offset(Box::new(OffsetSurface {
                    basis,
                    distance: s.distance * factor,
                })))
            }
        }
    }

    /// The surface under a rigid transform (same variant, K-06).
    pub fn transformed(&self, t: &ocad_math::Rigid3) -> Self {
        match self {
            Surface::Plane(s) => Surface::Plane(s.transformed(t)),
            Surface::Cylinder(s) => Surface::Cylinder(s.transformed(t)),
            Surface::Cone(s) => Surface::Cone(s.transformed(t)),
            Surface::Sphere(s) => Surface::Sphere(s.transformed(t)),
            Surface::Torus(s) => Surface::Torus(s.transformed(t)),
            Surface::Spline(s) => Surface::Spline(s.transformed(t)),
            Surface::Revolution(s) => Surface::Revolution(s.transformed(t)),
            Surface::Extrusion(s) => Surface::Extrusion(s.transformed(t)),
            Surface::Offset(s) => Surface::Offset(Box::new(s.transformed(t))),
        }
    }

    /// The face-domain sampling ladder over `window`: sample counts along
    /// `u` and `v` for the walk seed search, keyed on the carrier kind
    /// (cylinder/sphere/cone curvature angle, torus ring and tube radii,
    /// extrusion/revolution 15, spline distinct-knot x degree with pole
    /// curvature analysis and anisotropy, default 10). Both directions
    /// clamp to [10, 50] except the cylinder's lower bound 2.
    pub fn domain_sample_counts(&self, window: ((f64, f64), (f64, f64))) -> (usize, usize) {
        let ((u0, u1), (v0, v1)) = window;
        let span_u = (u1 - u0).abs();
        let span_v = (v1 - v0).abs();
        let span_u = if span_u.is_finite() { span_u } else { 2.0e5 };
        let span_v = if span_v.is_finite() { span_v } else { 2.0e5 };
        const DEFLECTION: f64 = 1.0e-2;
        const ANGULAR: f64 = 1.0e-12;
        let max_angle = |radius: f64| -> f64 {
            if radius > DEFLECTION {
                2.0 * (1.0 - DEFLECTION / radius).acos()
            } else {
                std::f64::consts::FRAC_PI_2
            }
        };
        let count_from_angle = |span: f64, angle: f64| -> i64 {
            if angle > ANGULAR {
                (span / angle).floor() as i64
            } else {
                0
            }
        };
        let clamp = |value: i64, lo: i64, hi: i64| -> usize { value.clamp(lo, hi) as usize };
        match self {
            Surface::Plane(_) => (10, 10),
            Surface::Cylinder(s) => {
                let angle = max_angle(s.radius());
                let nbsu = count_from_angle(span_u, angle);
                let nbsv = ((span_v as i64) / 10).max(2);
                (clamp(nbsu, 2, 50), clamp(nbsv, 2, 50))
            }
            Surface::Cone(s) => {
                let radial = |v: f64| {
                    let p = s.point(0.0, v);
                    let rel = p - s.apex();
                    let axis = s.axis();
                    (rel - axis * rel.dot(&axis)).norm()
                };
                let radius = radial(v0).max(radial(v1));
                let angle = max_angle(radius);
                let nbsu = count_from_angle(span_u, angle);
                let nbsv = (span_v as i64) / 10;
                (clamp(nbsu, 10, 50), clamp(nbsv, 10, 50))
            }
            Surface::Sphere(s) => {
                let angle = max_angle(s.radius());
                let nbsu = count_from_angle(span_u, angle);
                let nbsv = count_from_angle(span_v, angle);
                (clamp(nbsu, 10, 50), clamp(nbsv, 10, 50))
            }
            Surface::Torus(s) => {
                let major = s.major_radius();
                let minor = s.minor_radius();
                let ring = |v: f64| (major + minor * v.cos()).abs();
                let radius_u = ring(v0).max(ring(v1));
                let radius_v = minor.abs();
                let nbsu = count_from_angle(span_u, max_angle(radius_u));
                let nbsv = count_from_angle(span_v, max_angle(radius_v));
                (clamp(nbsu, 10, 50), clamp(nbsv, 10, 50))
            }
            Surface::Extrusion(_) => {
                let nbsu = 15i64;
                let nbsv = ((span_v as i64) / 10).max(15);
                (clamp(nbsu, 15, 50), clamp(nbsv, 15, 50))
            }
            Surface::Revolution(_) => (15, 15),
            Surface::Spline(s) => {
                let knots = |ks: &[f64]| -> i64 {
                    let mut count = 0i64;
                    let mut previous: Option<f64> = None;
                    for &k in ks {
                        if previous != Some(k) {
                            count += 1;
                            previous = Some(k);
                        }
                    }
                    count.max(1)
                };
                let mut nbsu = (knots(s.knots_u()) * s.degree_u() as i64).max(4);
                let mut nbsv = (knots(s.knots_v()) * s.degree_v() as i64).max(4);
                if nbsu > 10 || nbsv > 10 {
                    let row = |j: usize, i: usize| -> [f64; 3] {
                        let c = s.controls()[j * s.n_u() + i];
                        [c.x, c.y, c.z]
                    };
                    let curvature_changes = |along_u: bool| -> i64 {
                        let lines = if along_u { s.n_v() } else { s.n_u() };
                        let length = if along_u { s.n_u() } else { s.n_v() };
                        let mut changes = 0i64;
                        for line in 0..lines {
                            if length < 3 {
                                continue;
                            }
                            let point = |k: usize| -> [f64; 3] {
                                if along_u { row(line, k) } else { row(k, line) }
                            };
                            let second = |k: usize| -> [f64; 3] {
                                let a = point(k);
                                let b = point(k + 1);
                                let c = point(k + 2);
                                [
                                    c[0] - 2.0 * b[0] + a[0],
                                    c[1] - 2.0 * b[1] + a[1],
                                    c[2] - 2.0 * b[2] + a[2],
                                ]
                            };
                            let mut previous = second(0);
                            let mut sign = 1i64;
                            let mut local = 0i64;
                            for k in 1..(length - 2) {
                                let next = second(k);
                                let dot = previous[0] * next[0]
                                    + previous[1] * next[1]
                                    + previous[2] * next[2];
                                previous = next;
                                if dot > 1.0e-7 || dot < -1.0e-7 {
                                    if dot > 0.0 {
                                        if sign == -1 {
                                            sign = 1;
                                            local += 1;
                                        }
                                    } else if sign == 1 {
                                        sign = -1;
                                        local += 1;
                                    }
                                }
                            }
                            changes = changes.max(local);
                        }
                        changes
                    };
                    nbsu = curvature_changes(true) + 5;
                    nbsv = curvature_changes(false) + 5;
                }
                nbsu = nbsu.clamp(10, 50);
                nbsv = nbsv.clamp(10, 50);
                let (ru, rv) = s.resolution(1.0);
                if ru.is_finite() && rv.is_finite() && ru > 0.0 && rv > 0.0 {
                    let ratio = (span_u / ru) / (span_v / rv);
                    if ratio >= 10.0 {
                        nbsu = (nbsu * 2).min(50);
                    } else if ratio <= 0.1 {
                        nbsv = (nbsv * 2).min(50);
                    }
                }
                (nbsu as usize, nbsv as usize)
            }
            Surface::Offset(_) => (10, 10),
        }
    }

    /// Position plus the parametrization normal, for the analytic variants.
    pub fn evaluate(&self, u: f64, v: f64) -> Result<ocad_geom::SurfacePoint, BodyError> {
        self.analytic()
            .map(|a| a.evaluate(u, v))
            .ok_or(BodyError::Evaluation)
    }

    /// The natural uv parameter bounds of the carried surface (the DRAW
    /// dump's domain: planes unbounded, quadrics of revolution u over one
    /// turn, spheres v half-turn, tori both turns, splines and surfaces of
    /// revolution by their basis domain).
    pub fn uv_bounds(&self) -> (f64, f64, f64, f64) {
        match self {
            Surface::Plane(_) => (
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
            ),
            Surface::Cylinder(_) | Surface::Cone(_) => {
                (0.0, std::f64::consts::TAU, f64::NEG_INFINITY, f64::INFINITY)
            }
            Surface::Sphere(_) => (
                0.0,
                std::f64::consts::TAU,
                -std::f64::consts::FRAC_PI_2,
                std::f64::consts::FRAC_PI_2,
            ),
            Surface::Torus(_) => (0.0, std::f64::consts::TAU, 0.0, std::f64::consts::TAU),
            Surface::Spline(s) => {
                let ((u0, u1), (v0, v1)) = s.domain();
                (u0, u1, v0, v1)
            }
            Surface::Revolution(s) => {
                let (v0, v1) = s.v_domain();
                (0.0, std::f64::consts::TAU, v0, v1)
            }
            Surface::Extrusion(s) => {
                let (u0, u1) = s.u_domain();
                (u0, u1, f64::NEG_INFINITY, f64::INFINITY)
            }
            Surface::Offset(s) => match s.domain() {
                Ok(((u0, u1), (v0, v1))) => (u0, u1, v0, v1),
                Err(_) => (
                    f64::NEG_INFINITY,
                    f64::INFINITY,
                    f64::NEG_INFINITY,
                    f64::INFINITY,
                ),
            },
        }
    }

    /// The `du x dv` direction of the uv parametrization (constant for
    /// planes and quadrics of revolution, pole-dependent otherwise).
    pub fn parametrization_normal(&self) -> Result<nalgebra::Vector3<f64>, BodyError> {
        match self {
            Surface::Plane(s) => Ok(s.normal()),
            Surface::Cylinder(s) => Ok(s.x_dir().cross(&s.y_dir())),
            // The swept/free-form kinds answer the parametrization
            // frame's own sign convention through the domain midpoint:
            // the orientation bookkeeping only consumes the frame's
            // side, and the midpoint keeps the answer deterministic.
            // The analytic kinds keep their carriers (their orientation
            // paths predate this arm; widening the answer changes
            // standing classification behavior).
            Surface::Revolution(_) | Surface::Extrusion(_) | Surface::Spline(_) => {
                let (u0, u1, v0, v1) = self.uv_bounds();
                let mid = |lo: f64, hi: f64| {
                    if lo.is_finite() && hi.is_finite() {
                        0.5 * (lo + hi)
                    } else {
                        0.0
                    }
                };
                let (du, dv) = self.derivatives(mid(u0, u1), mid(v0, v1))?;
                Ok(du.cross(&dv))
            }
            Surface::Sphere(_) | Surface::Torus(_) | Surface::Cone(_) | Surface::Offset(_) => {
                Err(BodyError::Unsupported)
            }
        }
    }

    /// Position, for any variant.
    pub fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, BodyError> {
        match self {
            Surface::Plane(s) => Ok(s.point(u, v)),
            Surface::Cylinder(s) => Ok(s.point(u, v)),
            Surface::Cone(s) => Ok(s.point(u, v)),
            Surface::Sphere(s) => Ok(s.point(u, v)),
            Surface::Torus(s) => Ok(s.point(u, v)),
            Surface::Spline(s) => s.point(u, v).map_err(|_| BodyError::Evaluation),
            Surface::Revolution(s) => s.point(u, v).map_err(|_| BodyError::Evaluation),
            Surface::Extrusion(s) => s.point(u, v),
            Surface::Offset(s) => s.point(u, v).map_err(|_| BodyError::Evaluation),
        }
    }

    /// The partial derivatives `(dS/du, dS/dv)` at `(u, v)`: exact closed
    /// forms per kind, the offset surface through a central difference of
    /// its (recursive) normal field.
    pub fn derivatives(
        &self,
        u: f64,
        v: f64,
    ) -> Result<(nalgebra::Vector3<f64>, nalgebra::Vector3<f64>), BodyError> {
        match self {
            Surface::Plane(s) => Ok((s.u_dir(), s.v_dir())),
            Surface::Sphere(s) => {
                use ocad_math::deterministic::{cos, sin};
                let (cu, su) = (cos(u), sin(u));
                let (cv, sv) = (cos(v), sin(v));
                let radial = s.x_dir() * cu + s.y_dir() * su;
                let tangent = s.y_dir() * cu - s.x_dir() * su;
                Ok((
                    tangent * (s.radius() * cv),
                    radial * (-s.radius() * sv) + s.z_dir() * (s.radius() * cv),
                ))
            }
            Surface::Revolution(s) => {
                let du = s.u_derivative(u, v).map_err(|_| BodyError::Evaluation)?;
                let dv = s.v_derivative(u, v).map_err(|_| BodyError::Evaluation)?;
                Ok((du, dv))
            }
            Surface::Extrusion(s) => {
                let du = s.u_derivative(u).map_err(|_| BodyError::Evaluation)?;
                Ok((du, s.v_derivative()))
            }
            Surface::Spline(s) => s.derivatives(u, v).map_err(|_| BodyError::Evaluation),
            Surface::Cone(s) => {
                use ocad_math::deterministic::{cos, sin};
                let cu = cos(u);
                let su = sin(u);
                let radial = s.x_dir() * cu + s.y_dir() * su;
                let tangent = s.y_dir() * cu - s.x_dir() * su;
                let t = ocad_math::deterministic::tan(s.semi_angle());
                Ok((tangent * (v * t), s.axis() + radial * t))
            }
            Surface::Cylinder(s) => {
                use ocad_math::deterministic::{cos, sin};
                let cu = cos(u);
                let su = sin(u);
                let tangent = s.y_dir() * cu - s.x_dir() * su;
                Ok((tangent * s.radius(), s.axis()))
            }
            Surface::Torus(s) => {
                use ocad_math::deterministic::{cos, sin};
                let (cu, su) = (cos(u), sin(u));
                let (cv, sv) = (cos(v), sin(v));
                let radial = s.x_dir() * cu + s.y_dir() * su;
                let tangent = s.y_dir() * cu - s.x_dir() * su;
                let ring = s.major_radius() + s.minor_radius() * cv;
                Ok((
                    tangent * ring,
                    radial * (-s.minor_radius() * sv) + s.z_dir() * (s.minor_radius() * cv),
                ))
            }
            Surface::Offset(s) => offset_support::offset_derivatives(s, u, v),
        }
    }
}

/// Position and the two first partials in one evaluation for the hot
/// carried surfaces.
impl Surface {
    /// Position and `(dS/du, dS/dv)` at `(u, v)`.
    pub fn point_and_derivatives(&self, u: f64, v: f64) -> Result<SurfacePartials, BodyError> {
        match self {
            Surface::Spline(s) => s
                .point_and_derivatives(u, v)
                .map_err(|_| BodyError::Evaluation),
            Surface::Revolution(s) => s.point_and_derivatives(u, v),
            Surface::Extrusion(s) => s.point_and_derivatives(u, v),
            _ => {
                let p = self.point(u, v)?;
                let (du, dv) = self.derivatives(u, v)?;
                Ok((p, du, dv))
            }
        }
    }

    /// Position and partials at an arbitrary parameter, extending the
    /// polynomial carriers past their clamped domains (the offset-mitre
    /// corners live outside the source faces' trimming; the reference's
    /// offset surfaces evaluate their basis by the same natural extension).
    pub fn point_and_derivatives_extended(
        &self,
        u: f64,
        v: f64,
    ) -> Result<SurfacePartials, BodyError> {
        match self {
            Surface::Spline(s) => s
                .point_and_derivatives_extended(u, v)
                .map_err(|_| BodyError::Evaluation),
            Surface::Offset(offset) => {
                // The displacement rotates the normal, so the offset
                // partials ride the basis second derivatives (the same
                // closed form the in-domain derivatives arm carries; the
                // provenance note lives in docs/offset-shell-design.md).
                let (basis, distance) =
                    offset_support::flattened_offset(offset).map_err(|_| BodyError::Evaluation)?;
                let jet = offset_support::surface_jet_extended(&basis, u, v)?;
                let (du, dv) = ocad_geom::offset_first_derivatives(&jet, distance)
                    .map_err(|_| BodyError::Evaluation)?;
                let point = jet.point.coords + jet.normal * distance;
                Ok((Point3::from(point), du, dv))
            }
            Surface::Extrusion(swept) => {
                let (basis_point, basis_du) = swept.basis_point_and_derivative(u)?;
                let point = basis_point.coords + swept.dir * v;
                Ok((Point3::from(point), basis_du, swept.dir))
            }
            _ => self.point_and_derivatives(u, v),
        }
    }
}

/// An offset surface (the reference's offset surface): the basis surface pushed by
/// `distance` along its own parametrization normal (the normalized
/// Du x Dv). The domain is the basis domain. Derivatives are not carried
/// (the DRAW iso slice samples the offset positions); the iso commands
/// evaluate through [`OffsetSurface::point`].
#[derive(Debug, Clone, PartialEq)]
pub struct OffsetSurface {
    pub basis: Surface,
    pub distance: f64,
}

impl OffsetSurface {
    /// Position at `(u, v)`: the basis point plus the offset along the
    /// basis normal (the reference's `P = B + d * N` shape).
    pub fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, BodyError> {
        let base = self.basis.point(u, v)?;
        let (du, dv) = self.basis.derivatives(u, v)?;
        let n = du.cross(&dv);
        let len = n.norm();
        if len <= 1e-12 {
            // A degenerate basis normal leaves the offset undefined; the
            // base point is the only honest answer (OCCT raises here).
            return Ok(base);
        }
        Ok(base + n * (self.distance / len))
    }

    /// The basis point at `(u, v)` (the offset's own basis evaluation).
    pub fn basis_point(&self, u: f64, v: f64) -> Result<Point3<f64>, BodyError> {
        self.basis.point(u, v)
    }

    /// The offset's domain: the basis domain (planes unbounded, quadrics of
    /// revolution one and half turns, splines their knot domain).
    pub fn domain(&self) -> Result<UvDomain, BodyError> {
        let (u0, u1, v0, v1) = self.basis.uv_bounds();
        Ok(((u0, u1), (v0, v1)))
    }

    /// Collapses nested offset carriers into one offset of the original
    /// basis with the sum of the signed distances.
    ///
    /// Distances add along the shared natural normal; callers must reject
    /// intermediate orientation reversals or degeneracies before using the
    /// collapsed form.
    pub fn flattened(&self) -> Result<Self, BodyError> {
        let (basis, distance) = offset_support::flattened_offset(self)?;
        Ok(Self { basis, distance })
    }

    /// Minimal accuracy record for this offset definition.
    ///
    /// The offset definition itself is exact; working nets built over it
    /// carry their own certified or uncertified error record.
    pub fn accuracy(&self) -> SurfaceAccuracy {
        SurfaceAccuracy::Exact
    }

    /// The surface under a rigid transform: the basis moves as a surface,
    /// the offset distance is scale-invariant under a rotation.
    pub fn transformed(&self, t: &ocad_math::Rigid3) -> Self {
        Self {
            basis: self.basis.transformed(t),
            distance: self.distance,
        }
    }
}

/// A `(u, v)` parameter window (the surface bounds shape).
pub type UvDomain = ((f64, f64), (f64, f64));

/// A surface of revolution (the reference's surface of revolution): the basis curve
/// revolved by the angle `u` around the axis through `origin` along `dir`,
/// right-hand rule; `v` runs in the basis curve's own parametrization, so
/// the v-domain is the basis domain and the u-domain is one turn
/// `[0, 2 pi]`.
#[derive(Debug, Clone, PartialEq)]
pub struct RevolutionSurface {
    pub basis: Curve3,
    pub origin: Point3<f64>,
    /// Unit axis direction.
    pub dir: nalgebra::Vector3<f64>,
}

impl RevolutionSurface {
    /// Builds the surface. `dir` must be finite and non-zero; it is
    /// normalized here (the reference's axis keeps a unit direction).
    pub fn try_new(
        basis: Curve3,
        origin: Point3<f64>,
        dir: nalgebra::Vector3<f64>,
    ) -> Result<Self, BodyError> {
        if !dir.iter().all(|v| v.is_finite()) || dir.norm() <= 1e-12 {
            return Err(BodyError::Unsupported);
        }
        Ok(Self {
            basis,
            origin,
            dir: dir.normalize(),
        })
    }

    /// The v-domain: the basis curve's natural domain.
    pub fn v_domain(&self) -> (f64, f64) {
        self.basis.domain()
    }

    /// The rotation carrying the basis point from angle 0 to `u`
    /// (Rodrigues' formula — a rotation about `dir` is exact in
    /// `+ - * /` arithmetic).
    fn rotated(&self, v: f64, u: f64) -> Result<Point3<f64>, BodyError> {
        let p = self.basis.point(self.basis.wrapped(v))?;
        Ok(rotate_about(&p, self.origin, self.dir, u))
    }

    /// Position at `(u, v)`.
    pub fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, BodyError> {
        self.rotated(v, u)
    }

    /// `dP/du = w x (P - origin)`: the angular speed of the rotation.
    pub fn u_derivative(&self, u: f64, v: f64) -> Result<nalgebra::Vector3<f64>, BodyError> {
        let p = self.rotated(v, u)?;
        Ok(self.dir.cross(&(p - self.origin)))
    }

    /// `dP/dv`: the basis tangent, carried through the same rotation.
    pub fn v_derivative(&self, u: f64, v: f64) -> Result<nalgebra::Vector3<f64>, BodyError> {
        let t = self.basis.derivative(self.basis.wrapped(v))?;
        Ok(rotate_about(&(self.origin + t), self.origin, self.dir, u) - self.origin)
    }

    /// `d2P/du2 = w x (w x (P - origin))`.
    pub fn uu_derivative(&self, u: f64, v: f64) -> Result<nalgebra::Vector3<f64>, BodyError> {
        let du = self.u_derivative(u, v)?;
        Ok(self.dir.cross(&du))
    }

    /// `d2P/dv2`: the basis second derivative, carried through the same
    /// rotation.
    pub fn vv_derivative(&self, u: f64, v: f64) -> Result<nalgebra::Vector3<f64>, BodyError> {
        let k = self.basis.second_derivative(self.basis.wrapped(v))?;
        Ok(rotate_about(&(self.origin + k), self.origin, self.dir, u) - self.origin)
    }

    /// `d2P/dudv = w x dP/dv` (the u-derivative of the carried tangent).
    pub fn uv_derivative(&self, u: f64, v: f64) -> Result<nalgebra::Vector3<f64>, BodyError> {
        let dv = self.v_derivative(u, v)?;
        Ok(self.dir.cross(&dv))
    }

    /// Position and the two first partials in one rotation of the basis.
    pub fn point_and_derivatives(&self, u: f64, v: f64) -> Result<SurfacePartials, BodyError> {
        use ocad_math::deterministic::{cos, sin};
        let (b, db) = self.basis.point_and_derivative(v)?;
        let s = sin(u);
        let c = cos(u);
        let rotate = |vec: nalgebra::Vector3<f64>| -> nalgebra::Vector3<f64> {
            let parallel = self.dir * vec.dot(&self.dir);
            let perpendicular = vec - parallel;
            let cross = self.dir.cross(&vec);
            perpendicular * c + cross * s + parallel
        };
        let rel = rotate(b - self.origin);
        let dv = rotate(db);
        let p = self.origin + rel;
        let du = self.dir.cross(&rel);
        Ok((p, du, dv))
    }

    /// The surface under a rigid transform: the basis curve moves as a
    /// curve, the axis point and direction move as a point and vector.
    pub fn transformed(&self, t: &ocad_math::Rigid3) -> Self {
        Self {
            basis: self.basis.transformed(t),
            origin: t.apply_point(self.origin),
            dir: t.apply_vector(self.dir).normalize(),
        }
    }
}

fn straight_basis_line(curve: &Curve3) -> Option<ocad_geom::Line3> {
    match curve {
        Curve3::Line(line) => Some(line.clone()),
        Curve3::Spline(spline) => spline.line_view(),
        Curve3::Trimmed(trimmed) => straight_basis_line(&trimmed.basis),
        _ => None,
    }
}

fn circle_basis(curve: &Curve3) -> Option<&ocad_geom::Circle3> {
    match curve {
        Curve3::Circle(circle) => Some(circle),
        Curve3::Trimmed(trimmed) => circle_basis(&trimmed.basis),
        _ => None,
    }
}

/// A linear-extrusion surface: the basis curve swept along the constant
/// unit `dir` by the parameter `v`; `u` runs in the basis curve's own
/// parametrization (the reference's linear-extrusion surface).
#[derive(Debug, Clone, PartialEq)]
pub struct ExtrusionSurface {
    pub basis: Curve3,
    /// Unit extrusion direction.
    pub dir: nalgebra::Vector3<f64>,
}

impl ExtrusionSurface {
    /// Builds the surface. `dir` must be finite and non-zero; it is
    /// normalized here.
    pub fn try_new(basis: Curve3, dir: nalgebra::Vector3<f64>) -> Result<Self, BodyError> {
        if !dir.iter().all(|v| v.is_finite()) || dir.norm() <= 1e-12 {
            return Err(BodyError::Unsupported);
        }
        Ok(Self {
            basis,
            dir: dir.normalize(),
        })
    }

    /// The u-domain: the basis curve's natural domain.
    pub fn u_domain(&self) -> (f64, f64) {
        self.basis.domain()
    }

    /// The basis point and tangent, extending polynomial bases past their
    /// clamped domains (the swept walls evaluate past the original
    /// trimming; the reference's swept surfaces behave the same).
    fn basis_point_and_derivative(
        &self,
        u: f64,
    ) -> Result<(Point3<f64>, nalgebra::Vector3<f64>), BodyError> {
        let u = self.basis.wrapped(u);
        let (lo, hi) = self.basis.domain();
        if (lo..=hi).contains(&u) {
            self.basis.point_and_derivative(u)
        } else {
            self.basis.point_and_derivative_extended(u)
        }
    }

    /// Position at `(u, v)`.
    pub fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, BodyError> {
        Ok(self.basis_point_and_derivative(u)?.0 + self.dir * v)
    }

    /// `dP/du`: the basis tangent.
    pub fn u_derivative(&self, u: f64) -> Result<nalgebra::Vector3<f64>, BodyError> {
        Ok(self.basis_point_and_derivative(u)?.1)
    }

    /// `dP/dv`: the constant extrusion direction.
    pub fn v_derivative(&self) -> nalgebra::Vector3<f64> {
        self.dir
    }

    /// `d2P/du2`: the basis second derivative.
    pub fn uu_derivative(&self, u: f64) -> Result<nalgebra::Vector3<f64>, BodyError> {
        self.basis.second_derivative(self.basis.wrapped(u))
    }

    /// Position and the two first partials from one basis evaluation.
    pub fn point_and_derivatives(&self, u: f64, v: f64) -> Result<SurfacePartials, BodyError> {
        let (b, db) = self.basis_point_and_derivative(u)?;
        Ok((b + self.dir * v, db, self.dir))
    }

    /// The geometric plane spanned by a straight-line basis and the
    /// extrusion direction, in an orthonormal frame (the parameterization
    /// differs from the extrusion's oblique `(u, v)` unless the two
    /// directions are perpendicular). A degree-one two-pole spline basis
    /// is a straight line too.
    pub fn as_plane_geometric(&self) -> Option<ocad_geom::Plane> {
        fast_path::attempt(PathId::ExtrusionAsObliquePlane, || {
            let line = straight_basis_line(&self.basis).or_else(|| match &self.basis {
                Curve3::Spline(spline) => spline.straight().map(|(line, _)| line),
                _ => None,
            })?;
            let direction = line.derivative();
            let d = direction.norm();
            if d <= 1.0e-12 {
                return None;
            }
            let u_dir = direction / d;
            let normal = u_dir.cross(&self.dir);
            let nlen = normal.norm();
            if nlen <= 1.0e-9 {
                return None;
            }
            let normal = normal / nlen;
            let v_dir = normal.cross(&u_dir);
            ocad_geom::Plane::try_new(line.point(0.0), u_dir, v_dir).ok()
        })
    }

    /// The equivalent plane when the basis is a straight line and the
    /// extrusion direction is perpendicular to it (the parameterization
    /// matches exactly).
    pub fn as_plane(&self) -> Option<ocad_geom::Plane> {
        fast_path::attempt(PathId::ExtrusionAsPlane, || {
            let line = straight_basis_line(&self.basis)?;
            let direction = line.derivative();
            let len = direction.norm();
            if len <= 1.0e-12 {
                return None;
            }
            let u_dir = direction / len;
            if u_dir.dot(&self.dir).abs() > 1.0e-9 {
                return None;
            }
            ocad_geom::Plane::try_new(line.point(0.0), u_dir, self.dir).ok()
        })
    }

    /// The equivalent right circular cylinder when the basis is a circle
    /// and the extrusion direction is parallel to its plane normal.
    pub fn as_cylinder(&self) -> Option<ocad_geom::Cylinder> {
        fast_path::attempt(PathId::ExtrusionAsCylinder, || {
            let circle = circle_basis(&self.basis)?;
            if circle.normal().cross(&self.dir).norm() > 1.0e-9 {
                return None;
            }
            ocad_geom::Cylinder::try_new(
                circle.center(),
                self.dir,
                circle.x_dir(),
                circle.y_dir(),
                circle.radius(),
            )
            .ok()
        })
    }

    /// The surface under a rigid transform: the basis curve moves as a
    /// curve, the direction moves as a vector.
    pub fn transformed(&self, t: &ocad_math::Rigid3) -> Self {
        Self {
            basis: self.basis.transformed(t),
            dir: t.apply_vector(self.dir).normalize(),
        }
    }
}

/// Rodrigues' rotation of `p` about the axis through `origin` along the
/// unit `dir`, by the angle `u` (right-hand rule — the reference's
/// rotation transform).
fn rotate_about(
    p: &Point3<f64>,
    origin: Point3<f64>,
    dir: nalgebra::Vector3<f64>,
    u: f64,
) -> Point3<f64> {
    let rel = p - origin;
    // sin/cos through the deterministic layer (TS-11): sin_cos hits the
    // platform libm directly.
    let s = ocad_math::deterministic::sin(u);
    let c = ocad_math::deterministic::cos(u);
    let parallel = dir * rel.dot(&dir);
    let perpendicular = rel - parallel;
    let cross = dir.cross(&rel);
    origin + perpendicular * c + cross * s + parallel
}

/// Geometry bound to one edge.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeGeometry {
    /// The carried curve. A degenerated edge carries a placeholder line
    /// over a zero range: every evaluation lands on its vertex point, and
    /// the real parameter window (if any) lives in the face's pcurve rows
    /// (the reference's no-3D-curve form; the optional-curve model lands
    /// with the face-zone slice, tech-selection §27 slice 5).
    pub curve: Curve3,
    /// Valid parameter range `[t0, t1]`; a closed edge has `t0 == t1`.
    pub range: (f64, f64),
    /// Edge tolerance in model units.
    pub tolerance: f64,
    /// Whether the edge collapses to its vertex (the reference's
    /// degenerated pole edge: no own geometry, one vertex carrying both
    /// ends).
    pub degenerated: bool,
}

/// A face-edge parameter-space curve (pcurve): the edge's two-dimensional
/// image on one face's surface parameterization. `range` is the curve's valid
/// parameter window; it normally matches the edge's range in the same
/// parameterization.
#[derive(Debug, Clone, PartialEq)]
pub struct Pcurve {
    /// The edge this 2D curve belongs to.
    pub edge: EdgeId,
    /// Parameter-space curve.
    pub curve: Curve2,
    /// Valid parameter range on `curve` (`(start, end)`).
    pub range: (f64, f64),
    /// Traversal orientation this branch belongs to; `None` applies to either
    /// direction (ordinary edges), while a seam edge carries one pcurve per
    /// loop-use direction.
    pub sense: Option<Sense>,
}

fn pcurve_uv(pcurve: &Pcurve, t: f64) -> Point2<f64> {
    let lo = pcurve.range.0.min(pcurve.range.1);
    let hi = pcurve.range.0.max(pcurve.range.1);
    let tt = if hi > lo { t.clamp(lo, hi) } else { t };
    pcurve.curve.point(tt)
}

/// Geometry bound to one face.
#[derive(Debug, Clone, PartialEq)]
pub struct FaceGeometry {
    /// The carried surface.
    pub surface: Surface,
    /// Whether the loops' natural traversal (as stored, composed with each
    /// bound's edge orientations) runs counter-clockwise around the
    /// surface's own normal — the STEP `same_sense` fact.
    pub sense: bool,
    /// Face tolerance in model units.
    pub tolerance: f64,
    /// Rectangular UV restriction carried by a natural face created from
    /// a trimmed surface carrier (`(u1, u2, v1, v2)`); `None` for faces
    /// whose domain comes from their loops.
    pub window: Option<(f64, f64, f64, f64)>,
    /// Whether each loop (in `face_loops` order) is a `FACE_OUTER_BOUND`;
    /// defaults to the first loop only, the topology's outer-loop convention.
    pub outer: Vec<bool>,
    /// Per-edge parameter-space curves attached to this face.
    pub pcurves: Vec<Pcurve>,
}

/// The tolerance of a vertex appended as a bare point: the reference's
/// confusion precision, the default its vertex maker applies.
pub const DEFAULT_VERTEX_TOLERANCE: f64 = 1.0e-7;

/// One solid body: topology plus geometry.
#[derive(Debug, Clone, Default)]
pub struct Body {
    topo: Topology,
    points: Vec<Point3<f64>>,
    vertex_tolerances: Vec<f64>,
    edges: Vec<EdgeGeometry>,
    faces: Vec<FaceGeometry>,
    shells: Vec<f64>,
    solids: Vec<ocad_topo::SolidData>,
    /// The whole-shape orientation flag (forward by default). The
    /// per-entity senses stay on the edge uses and face uses; this flag is
    /// what a shape-level orientation command sets and what container
    /// builders compose when they take the body as a sub-shape.
    pub orientation: ocad_topo::Orientation,
}

/// Errors raised while binding geometry to topology.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum BodyError {
    /// A lookup hit an index that has no bound geometry.
    #[error("entity has no bound geometry")]
    Missing,
    /// An evaluation went out of the parameter domain.
    #[error("evaluation outside the parameter domain")]
    OutOfDomain,
    /// The stored geometry failed to evaluate (only possible on splines
    /// whose stored range disagrees with their knots).
    #[error("geometric evaluation failed")]
    Evaluation,
    /// The query needs a capability this slice does not cover.
    #[error("not supported by the current slice")]
    Unsupported,
}

impl Body {
    /// An empty body.
    pub fn new() -> Self {
        Self::default()
    }

    /// The topology arena.
    pub fn topo(&self) -> &Topology {
        &self.topo
    }

    /// Point of `vertex`.
    pub fn point(&self, vertex: VertexId) -> Result<Point3<f64>, BodyError> {
        self.points
            .get(vertex.0 as usize)
            .copied()
            .ok_or(BodyError::Missing)
    }

    /// Geometry of `edge`.
    pub fn edge(&self, edge: EdgeId) -> Result<&EdgeGeometry, BodyError> {
        self.edges.get(edge.0 as usize).ok_or(BodyError::Missing)
    }

    /// Geometry of `face`.
    pub fn face(&self, face: FaceId) -> Result<&FaceGeometry, BodyError> {
        self.faces.get(face.0 as usize).ok_or(BodyError::Missing)
    }

    /// Tolerance of `shell`.
    pub fn shell_tolerance(&self, shell: ShellId) -> Result<f64, BodyError> {
        self.shells
            .get(shell.0 as usize)
            .copied()
            .ok_or(BodyError::Missing)
    }

    /// The solid (topology payload) of `solid`.
    pub fn solid(&self, solid: SolidId) -> Result<ocad_topo::SolidData, BodyError> {
        self.solids
            .get(solid.0 as usize)
            .cloned()
            .ok_or(BodyError::Missing)
    }

    /// Faces of the (single-shell) solid, with shell-level orientation.
    pub fn solid_faces(&self, solid: SolidId) -> Result<&[ocad_topo::FaceUse], BodyError> {
        let shell = self.solid(solid)?.shell;
        self.topo.shell_faces(shell).ok_or(BodyError::Missing)
    }

    /// Faces of the solid's outer shell followed by all void shell faces.
    /// Volume and area calibers sum these; the void shells enter with the
    /// orientation their faces carry (inward relative to the removed
    /// material), so signed volume contributions subtract.
    pub fn solid_all_faces(&self, solid: SolidId) -> Result<Vec<ocad_topo::FaceUse>, BodyError> {
        let data = self.solid(solid)?;
        let mut faces = self
            .topo
            .shell_faces(data.shell)
            .ok_or(BodyError::Missing)?
            .to_vec();
        for shell in data.voids {
            faces.extend_from_slice(self.topo.shell_faces(shell).ok_or(BodyError::Missing)?);
        }
        Ok(faces)
    }

    /// Point on an edge at parameter `t`.
    pub fn edge_point(&self, edge: EdgeId, t: f64) -> Result<Point3<f64>, BodyError> {
        let g = self.edge(edge)?;
        // The query is about the edge, so the parameter folds into the
        // edge's valid range (a degenerated edge's zero range pins every
        // evaluation onto its vertex point).
        let (t0, t1) = g.range;
        let tc = if t1 > t0 { t.clamp(t0, t1) } else { t0 };
        g.curve.point(tc)
    }

    /// Effective outward normal direction of a face at a surface point,
    /// composed of the surface normal, the face's `sense` fact, and the
    /// containing shell's face-use orientation.
    pub fn face_outward_normal(
        &self,
        face: FaceId,
        surface_normal: nalgebra::Vector3<f64>,
    ) -> nalgebra::Vector3<f64> {
        let face_forward = self.faces.get(face.0 as usize).is_some_and(|f| f.sense);
        let mut shell_forward = true;
        for i in 0..self.topo.len_shells() {
            let shell = ocad_topo::ShellId(i as u32);
            if let Some(faces) = self.topo.shell_faces(shell) {
                if let Some(use_) = faces.iter().find(|use_| use_.face == face) {
                    shell_forward = use_.sense.is_forward();
                    break;
                }
            }
        }
        if face_forward == shell_forward {
            surface_normal
        } else {
            -surface_normal
        }
    }

    /// Tolerance of `vertex`: the radius of the ball every bound
    /// geometry touching it must meet.
    pub fn vertex_tolerance(&self, vertex: VertexId) -> Result<f64, BodyError> {
        self.vertex_tolerances
            .get(vertex.0 as usize)
            .copied()
            .ok_or(BodyError::Missing)
    }

    /// Replaces the tolerance of `vertex`.
    pub fn set_vertex_tolerance(
        &mut self,
        vertex: VertexId,
        tolerance: f64,
    ) -> Result<(), BodyError> {
        let slot = self
            .vertex_tolerances
            .get_mut(vertex.0 as usize)
            .ok_or(BodyError::Missing)?;
        *slot = tolerance;
        Ok(())
    }

    /// Replaces the tolerance of `edge`.
    pub fn set_edge_tolerance(&mut self, edge: EdgeId, tolerance: f64) -> Result<(), BodyError> {
        let entry = self
            .edges
            .get_mut(edge.0 as usize)
            .ok_or(BodyError::Missing)?;
        entry.tolerance = tolerance;
        Ok(())
    }

    /// Replaces the tolerance of `face`.
    pub fn set_face_tolerance(&mut self, face: FaceId, tolerance: f64) -> Result<(), BodyError> {
        let entry = self
            .faces
            .get_mut(face.0 as usize)
            .ok_or(BodyError::Missing)?;
        entry.tolerance = tolerance;
        Ok(())
    }

    /// Appends one vertex carrying `point`, toleranced with the default
    /// [`DEFAULT_VERTEX_TOLERANCE`].
    pub fn add_vertex(&mut self, point: Point3<f64>) -> VertexId {
        self.add_vertex_with_tolerance(point, DEFAULT_VERTEX_TOLERANCE)
    }

    /// Appends one vertex carrying `point` within `tolerance`: the
    /// topology table and the geometry tables move together, so the
    /// parallel tables cannot drift apart (the reference's builder-object
    /// form - geometry hangs off the topology, one append per entity).
    pub fn add_vertex_with_tolerance(&mut self, point: Point3<f64>, tolerance: f64) -> VertexId {
        let id = self.topo.add_vertex();
        self.points.push(point);
        self.vertex_tolerances.push(tolerance);
        id
    }

    /// Appends one edge over `curve` restricted to `range` between two
    /// already-added vertices; a closed edge passes the same vertex twice.
    /// Returns `None` when a vertex id is out of range.
    pub fn add_edge(
        &mut self,
        start: VertexId,
        end: VertexId,
        curve: Curve3,
        range: (f64, f64),
        tolerance: f64,
    ) -> Option<EdgeId> {
        let id = self.topo.add_edge(start, end)?;
        self.edges.push(EdgeGeometry {
            curve,
            range,
            tolerance,
            degenerated: false,
        });
        Some(id)
    }

    /// Appends one degenerated edge at `vertex`: no own geometry, the
    /// vertex carries both ends (the reference's pole edge). The stored
    /// curve is a placeholder line over the zero range, so every
    /// evaluation lands on the vertex point.
    pub fn add_degenerated_edge(&mut self, vertex: VertexId, tolerance: f64) -> Option<EdgeId> {
        let point = self.point(vertex).ok()?;
        let curve = Curve3::Line(
            ocad_geom::Line3::try_new(point, nalgebra::Vector3::new(0.0, 0.0, 1.0)).ok()?,
        );
        let id = self.topo.add_edge(vertex, vertex)?;
        self.edges.push(EdgeGeometry {
            curve,
            range: (0.0, 0.0),
            tolerance,
            degenerated: true,
        });
        Some(id)
    }

    /// Appends one face over `loops` carrying `surface` (with the `sense`
    /// fact from the source geometry).
    pub fn add_face(
        &mut self,
        loops: Vec<ocad_topo::Loop>,
        surface: Surface,
        sense: bool,
        tolerance: f64,
    ) -> FaceId {
        let id = self.topo.add_face(loops);
        let outer = (0..self.topo.face_loops(id).map_or(0, |loops| loops.len()))
            .map(|index| index == 0)
            .collect();
        self.faces.push(FaceGeometry {
            surface,
            sense,
            tolerance,
            window: None,
            outer,
            pcurves: Vec::new(),
        });
        id
    }

    /// Attaches one interior loop to an already-added face.
    pub fn add_internal_loop(
        &mut self,
        face: FaceId,
        loop_: ocad_topo::Loop,
    ) -> Result<(), BodyError> {
        if self.topo.add_internal_loop(face, loop_) {
            Ok(())
        } else {
            Err(BodyError::Missing)
        }
    }

    /// Sets which loops of `face` are outer bounds, in `face_loops` order.
    pub fn set_face_outer(&mut self, face: FaceId, outer: Vec<bool>) -> Result<(), BodyError> {
        let loops = self.topo.face_loops(face).map_or(0, |loops| loops.len());
        if outer.len() != loops {
            return Err(BodyError::Missing);
        }
        let entry = self
            .faces
            .get_mut(face.0 as usize)
            .ok_or(BodyError::Missing)?;
        entry.outer = outer;
        Ok(())
    }

    /// Attaches a parameter-space curve to one edge of `face`.
    pub fn add_face_pcurve(&mut self, face: FaceId, pcurve: Pcurve) -> Result<(), BodyError> {
        let entry = self
            .faces
            .get_mut(face.0 as usize)
            .ok_or(BodyError::Missing)?;
        let edge_ok = (pcurve.edge.0 as usize) < self.edges.len();
        if !edge_ok {
            return Err(BodyError::Missing);
        }
        entry.pcurves.push(pcurve);
        Ok(())
    }

    /// Replaces the parameter-space curves attached to `face`. Every row's
    /// edge must exist on the body.
    pub fn set_face_pcurves(
        &mut self,
        face: FaceId,
        pcurves: Vec<Pcurve>,
    ) -> Result<(), BodyError> {
        let entry = self
            .faces
            .get_mut(face.0 as usize)
            .ok_or(BodyError::Missing)?;
        for pcurve in &pcurves {
            if (pcurve.edge.0 as usize) >= self.edges.len() {
                return Err(BodyError::Missing);
            }
        }
        entry.pcurves = pcurves;
        Ok(())
    }

    /// The parameter-space curve of `edge` on `face`, preferring the first
    /// attached pcurve.
    pub fn face_pcurve(&self, face: FaceId, edge: EdgeId) -> Option<&Pcurve> {
        self.faces
            .get(face.0 as usize)?
            .pcurves
            .iter()
            .find(|p| p.edge == edge)
    }

    /// All parameter-space curves of `edge` on `face`.
    pub fn face_pcurves(&self, face: FaceId, edge: EdgeId) -> impl Iterator<Item = &Pcurve> {
        self.faces
            .get(face.0 as usize)
            .into_iter()
            .flat_map(move |f| f.pcurves.iter().filter(move |p| p.edge == edge))
    }

    /// The parameter-space curve of `edge` on `face` for one loop-use
    /// direction: an oriented branch when present, otherwise the single
    /// unoriented curve.
    pub fn face_pcurve_for_use(&self, face: FaceId, edge: EdgeId, sense: Sense) -> Option<&Pcurve> {
        let pcurves = self.faces.get(face.0 as usize)?;
        let mut general = None;
        let mut ambiguous = false;
        for p in pcurves.pcurves.iter().filter(|p| p.edge == edge) {
            match p.sense {
                Some(s) if s == sense => return Some(p),
                None if general.is_none() => general = Some(p),
                None => ambiguous = true,
                _ => {}
            }
        }
        if ambiguous { None } else { general }
    }

    /// Maps an edge parameter to the face's parameter space through the
    /// attached pcurve, when one exists.
    pub fn edge_parameter_to_uv(&self, face: FaceId, edge: EdgeId, t: f64) -> Option<Point2<f64>> {
        let pcurve = self.face_pcurve(face, edge)?;
        Some(pcurve_uv(pcurve, t))
    }

    /// Maps an edge parameter to face parameters through the pcurve branch
    /// for one loop-use direction.
    pub fn edge_parameter_to_uv_for_use(
        &self,
        face: FaceId,
        edge: EdgeId,
        sense: Sense,
        t: f64,
    ) -> Option<Point2<f64>> {
        let pcurve = self.face_pcurve_for_use(face, edge, sense)?;
        Some(pcurve_uv(pcurve, t))
    }

    /// Replaces one face's carrying surface (used when re-choosing a
    /// periodic carrier frame without changing its geometry).
    pub fn set_face_surface(&mut self, face: FaceId, surface: Surface) -> Result<(), BodyError> {
        let entry = self
            .faces
            .get_mut(face.0 as usize)
            .ok_or(BodyError::Missing)?;
        entry.surface = surface;
        Ok(())
    }

    /// Sets the rectangular UV restriction carried beside a face.
    pub fn set_face_window(
        &mut self,
        face: FaceId,
        window: Option<(f64, f64, f64, f64)>,
    ) -> Result<(), BodyError> {
        let entry = self
            .faces
            .get_mut(face.0 as usize)
            .ok_or(BodyError::Missing)?;
        entry.window = window;
        Ok(())
    }

    /// Appends one shell over already-added faces.
    pub fn add_shell(&mut self, faces: Vec<ocad_topo::FaceUse>, tolerance: f64) -> ShellId {
        let id = self.topo.add_shell(faces);
        self.shells.push(tolerance);
        id
    }

    /// Appends one solid over an already-added shell. Returns `None` when
    /// the shell id is out of range.
    pub fn add_solid(&mut self, shell: ShellId) -> Option<SolidId> {
        self.add_solid_with_voids(shell, Vec::new())
    }

    /// Appends one solid over an outer shell and its void shells.
    pub fn add_solid_with_voids(&mut self, shell: ShellId, voids: Vec<ShellId>) -> Option<SolidId> {
        let id = self.topo.add_solid_with_voids(shell, voids.clone())?;
        debug_assert_eq!(id.0 as usize, self.solids.len());
        self.solids.push(ocad_topo::SolidData { shell, voids });
        Some(id)
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod compound_tests {
    use super::*;
    use nalgebra::{Point3, Vector3};
    use ocad_geom::{Circle3, Line3, TrimmedCurve2};

    /// TrimmedCurve3: the window stays in basis parameters; sense=false
    /// flips the derivative sign only (the reference's trimmed-curve
    /// semantics).
    #[test]
    fn trimmed_window_and_reversal() {
        let line = Line3::try_new(Point3::origin(), Vector3::new(1.0, 0.0, 0.0)).unwrap();
        let t = Curve3::Trimmed(Box::new(TrimmedCurve3 {
            basis: Curve3::Line(line.clone()),
            u1: 2.0,
            u2: 7.0,
            sense: true,
        }));
        assert_eq!(t.domain(), (2.0, 7.0));
        assert_eq!(t.point(4.0), Ok(Point3::new(4.0, 0.0, 0.0)));
        assert_eq!(t.derivative(4.0), Ok(Vector3::new(1.0, 0.0, 0.0)));
        let reversed = Curve3::Trimmed(Box::new(TrimmedCurve3 {
            basis: Curve3::Line(line),
            u1: 7.0,
            u2: 2.0,
            sense: false,
        }));
        assert_eq!(reversed.point(4.0), Ok(Point3::new(4.0, 0.0, 0.0)));
        assert_eq!(reversed.derivative(4.0), Ok(Vector3::new(-1.0, 0.0, 0.0)));
    }

    /// OffsetCurve3: P(u) = B(u) + (T x D) * d / |T x D| (the reference's
    /// offset-curve formula). A +Z line with reference +X offsets toward +Y.
    #[test]
    fn offset_point_formula() {
        let line =
            Curve3::Line(Line3::try_new(Point3::origin(), Vector3::new(0.0, 0.0, 1.0)).unwrap());
        let o = Curve3::Offset(Box::new(OffsetCurve3 {
            basis: line,
            distance: 5.0,
            ref_dir: Vector3::new(1.0, 0.0, 0.0),
        }));
        let p = o.point(3.0);
        assert_eq!(p, Ok(Point3::new(0.0, 5.0, 3.0)));
        // The offset carrier's domain follows its basis (a line: unbounded).
        assert_eq!(o.domain().1, f64::INFINITY);
        // Rigid transform: the offset value carries through unchanged
        // (scale factor 1).
        let moved = o.transformed(&ocad_math::Rigid3::new(
            nalgebra::Matrix3::identity(),
            Vector3::new(1.0, 2.0, 3.0),
        ));
        assert_eq!(moved.point(3.0), Ok(Point3::new(1.0, 7.0, 6.0)));
        let _ = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
    }

    /// The offset derivatives in closed form: offsetting a circle by +d
    /// yields the concentric circle of radius r+d, so the closed-form D1/D2
    /// must equal the concentric circle's exact derivatives (the former
    /// centered differences only approximated them; rule 12).
    #[test]
    fn offset_derivatives_closed_form_on_a_circle_basis() {
        use nalgebra::vector;
        let circle = Curve3::Circle(
            Circle3::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                3.0,
            )
            .unwrap(),
        );
        let offset = Curve3::Offset(Box::new(OffsetCurve3 {
            basis: circle.clone(),
            distance: 5.0,
            ref_dir: Vector3::new(0.0, 0.0, 1.0),
        }));
        let radius = 8.0;
        for &t in &[0.3, 1.1, 2.4, 4.9] {
            let (s, c) = (
                ocad_math::deterministic::sin(t),
                ocad_math::deterministic::cos(t),
            );
            let expected_p = Point3::new(radius * c, radius * s, 0.0);
            let expected_d1 = vector![radius * -s, radius * c, 0.0];
            let expected_d2 = vector![radius * -c, radius * -s, 0.0];
            assert!((offset.point(t).unwrap() - expected_p).norm() < 1e-9);
            assert!((offset.derivative(t).unwrap() - expected_d1).norm() < 1e-9);
            let got_d2 = offset.second_derivative(t).unwrap();
            assert!(
                (got_d2 - expected_d2).norm() < 1e-9,
                "t = {t} got {got_d2:?} want {expected_d2}"
            );
        }
    }

    /// 2D trimmed twin: same window semantics through the carrier enum.
    #[test]
    fn trimmed2_dispatch() {
        use ocad_geom::Line2;
        let line =
            Line2::try_new(nalgebra::Point2::origin(), nalgebra::Vector2::new(1.0, 0.0)).unwrap();
        let t = ocad_geom::Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: ocad_geom::Curve2::Line(line),
            u1: 1.0,
            u2: 4.0,
            sense: true,
        }));
        assert_eq!(t.point(2.0), nalgebra::Point2::new(2.0, 0.0));
        let _ = t.second_derivative(2.0);
    }

    /// The carrier enum as the curve port: every arm reports its kind, and
    /// evaluation delegates to the carrier (the trimmed arm's sense=false
    /// flips the port d1 like it flips the carrier derivative).
    #[test]
    fn curve3_port_reports_kinds_and_delegates() {
        use ocad_geom::{CurveKind, ParamCurve3};
        let line =
            Curve3::Line(Line3::try_new(Point3::origin(), Vector3::new(1.0, 0.0, 0.0)).unwrap());
        assert_eq!(line.kind(), CurveKind::Line);
        assert_eq!(line.value(2.0), Ok(Point3::new(2.0, 0.0, 0.0)));
        assert_eq!(line.bounds(), (f64::NEG_INFINITY, f64::INFINITY));

        let circle = Curve3::Circle(
            Circle3::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                3.0,
            )
            .unwrap(),
        );
        assert_eq!(circle.kind(), CurveKind::Circle);
        assert_eq!(circle.bounds(), (0.0, std::f64::consts::TAU));

        // The trimmed arm keeps its window as bounds and reverses d1.
        let trimmed = Curve3::Trimmed(Box::new(TrimmedCurve3 {
            basis: line,
            u1: 0.0,
            u2: 5.0,
            sense: false,
        }));
        assert_eq!(trimmed.kind(), CurveKind::Trimmed);
        assert_eq!(trimmed.bounds(), (0.0, 5.0));
        assert_eq!(trimmed.value(3.0), Ok(Point3::new(3.0, 0.0, 0.0)));
        assert_eq!(trimmed.d1(3.0), Ok(-nalgebra::Vector3::new(1.0, 0.0, 0.0)));

        // A spline evaluation outside its domain surfaces as an error
        // through the port (no silently wrong coordinate).
        let spline = Curve3::Spline(
            ocad_geom::BSplineCurve::try_new(
                1,
                vec![0.0, 0.0, 1.0, 1.0],
                vec![
                    nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                    nalgebra::Vector4::new(1.0, 0.0, 0.0, 1.0),
                ],
            )
            .unwrap(),
        );
        assert!(spline.value(4.0).is_err());
    }

    /// Plane and sphere partials (the arms the offset carrier needs for
    /// analytic bases): exact closed forms checked against central
    /// differences of the position functions.
    #[test]
    fn plane_and_sphere_derivatives_match_their_positions() {
        let plane = Surface::Plane(
            ocad_geom::Plane::try_new(
                Point3::new(1.0, 2.0, 3.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
            )
            .unwrap(),
        );
        let (du, dv) = plane.derivatives(2.0, -1.0).unwrap();
        assert_eq!(du, Vector3::new(1.0, 0.0, 0.0));
        assert_eq!(dv, Vector3::new(0.0, 1.0, 0.0));

        let radius = 2.5;
        let sphere = Surface::Sphere(
            ocad_geom::Sphere::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                radius,
            )
            .unwrap(),
        );
        for (u, v) in [(0.3, 0.4), (1.0, -0.2)] {
            let (du, dv) = sphere.derivatives(u, v).unwrap();
            let h = 1e-6;
            let (du_fd, dv_fd) = {
                let p1 = sphere.point(u + h, v).unwrap();
                let p0 = sphere.point(u - h, v).unwrap();
                let q1 = sphere.point(u, v + h).unwrap();
                let q0 = sphere.point(u, v - h).unwrap();
                ((p1 - p0) / (2.0 * h), (q1 - q0) / (2.0 * h))
            };
            assert!(
                (du - du_fd).norm() < 1e-5,
                "du at ({u},{v}): {du} vs {du_fd}"
            );
            assert!(
                (dv - dv_fd).norm() < 1e-5,
                "dv at ({u},{v}): {dv} vs {dv_fd}"
            );
        }
    }

    /// An offset evaluates over analytic bases too: `P = B + d * N` with
    /// the basis's own parametrization normal, and the domain is the
    /// basis's domain.
    #[test]
    fn offset_points_follow_analytic_basis_normals() {
        let cylinder = Surface::Cylinder(
            ocad_geom::Cylinder::try_new(
                Point3::origin(),
                Vector3::new(0.0, 0.0, 1.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                1.0,
            )
            .unwrap(),
        );
        let offset = Surface::Offset(Box::new(OffsetSurface {
            basis: cylinder,
            distance: 0.5,
        }));
        let p = offset.point(0.0, 3.0).unwrap();
        assert!(
            (p - Point3::new(1.5, 0.0, 3.0)).norm() < 1e-12,
            "offset cylinder point {p}"
        );
        let (u0, u1, _, _) = offset.uv_bounds();
        assert!((u0 - 0.0).abs() < 1e-12 && (u1 - std::f64::consts::TAU).abs() < 1e-12);

        let plane = Surface::Plane(
            ocad_geom::Plane::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
            )
            .unwrap(),
        );
        let offset = Surface::Offset(Box::new(OffsetSurface {
            basis: plane,
            distance: 2.0,
        }));
        let p = offset.point(4.0, -1.0).unwrap();
        assert!(
            (p - Point3::new(4.0, -1.0, 2.0)).norm() < 1e-12,
            "offset plane point {p}"
        );
    }
    /// The uv of the nearest extended-carrier point: a scan over the
    /// extended band refined by Newton on the point-carrier residual (the
    /// same shape the offset-mitre machinery seeds from).
    fn seed_uv(surface: &Surface, point: Point3<f64>) -> (f64, f64) {
        let (u0, u1, v0, v1) = surface.uv_bounds();
        let mut best = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let mut best_distance = f64::INFINITY;
        let grid = 12usize;
        let spans = [
            if u1.is_finite() && u0.is_finite() {
                u1 - u0
            } else {
                1.0
            },
            if v1.is_finite() && v0.is_finite() {
                v1 - v0
            } else {
                1.0
            },
        ];
        for i in 0..=grid {
            for j in 0..=grid {
                let u = if u1.is_finite() && u0.is_finite() {
                    u0 + spans[0] * (i as f64 / grid as f64)
                } else {
                    0.0
                };
                let v = if v1.is_finite() && v0.is_finite() {
                    v0 + spans[1] * (j as f64 / grid as f64)
                } else {
                    0.0
                };
                if let Ok((q, _, _)) = surface.point_and_derivatives_extended(u, v) {
                    let distance = (q - point).norm_squared();
                    if distance < best_distance {
                        best_distance = distance;
                        best = (u, v);
                    }
                }
            }
        }
        let mut uv = best;
        for _ in 0..24 {
            let Ok((q, du, dv)) = surface.point_and_derivatives_extended(uv.0, uv.1) else {
                break;
            };
            let residual = point - q;
            let a = du.dot(&du);
            let b = du.dot(&dv);
            let c = dv.dot(&dv);
            let det = a * c - b * b;
            if det.abs() <= 1.0e-30 {
                break;
            }
            let step_u = (c * residual.dot(&du) - b * residual.dot(&dv)) / det;
            let step_v = (a * residual.dot(&dv) - b * residual.dot(&du)) / det;
            uv = (uv.0 + step_u, uv.1 + step_v);
        }
        uv
    }

    /// The N1 mitre corner in isolation: two offset extrusion walls over the
    /// beziersurf cap's boundary isos plus the offset cap carrier. The
    /// 9-unknown Newton system `x = S_i'(uv_i)` must converge from the
    /// per-face proposals; the trace prints the residual trajectory for
    /// convergence debugging (temp/offset-shell handoff, vertex network).
    #[test]
    fn n1_mitre_corner_newton_converges_from_face_proposals() {
        use nalgebra::Vector4;
        let row0 = [(0.0f64, 0.0, 0.0), (0.0, 5.0, 5.0), (2.0, 14.0, 3.0)];
        let row1 = [(10.0, -5.0, -3.0), (13.0, 3.0, 0.0), (12.0, 10.0, 5.0)];
        let mut controls = Vec::new();
        for row in [row0, row1] {
            for (x, y, z) in row {
                controls.push(Vector4::new(x, y, z, 1.0));
            }
        }
        let cap = BSplineSurface::try_new(
            2,
            1,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let dir = Vector3::new(0.0, 0.0, 20.0);
        let iso_v0 = Curve3::Spline(cap.iso_curve_v(0.0).unwrap());
        let iso_u0 = Curve3::Spline(cap.iso_curve_u(0.0).unwrap());
        // The (0,0) corner: the v0-iso wall and the u0-iso wall meet here.
        // The modeling path's wall orientations give surface_distance = -1
        // for walls whose natural normal points into the material (the
        // outward offset goes along -natural), and the bottom cap's carrier
        // distance follows its own effective_forward.
        let wall_a = Surface::Offset(Box::new(OffsetSurface {
            basis: Surface::Extrusion(ExtrusionSurface::try_new(iso_v0, dir).unwrap()),
            distance: -1.0,
        }));
        let wall_b = Surface::Offset(Box::new(OffsetSurface {
            basis: Surface::Extrusion(ExtrusionSurface::try_new(iso_u0, dir).unwrap()),
            distance: 1.0,
        }));
        let cap_carrier = Surface::Offset(Box::new(OffsetSurface {
            basis: Surface::Spline(cap.clone()),
            distance: 1.0,
        }));
        let carriers = [wall_a, wall_b, cap_carrier];
        let source = cap.point(0.0, 0.0).unwrap();
        // Per-face proposals: p + d * normal at the projected uv.
        let mut proposals = Vec::new();
        for carrier in &carriers {
            let (u, v) = seed_uv(carrier, source);
            let (point, du, dv) = carrier.point_and_derivatives_extended(u, v).unwrap();
            let n = du.cross(&dv).normalize();
            proposals.push(Point3::from(point.coords + n * 1.0));
        }
        let mut unknowns = vec![0.0f64; 9];
        unknowns[0] = proposals[0].x;
        unknowns[1] = proposals[0].y;
        unknowns[2] = proposals[0].z;
        for (index, proposal) in proposals.iter().enumerate() {
            let (u, v) = seed_uv(&carriers[index], *proposal);
            unknowns[3 + 2 * index] = u;
            unknowns[4 + 2 * index] = v;
        }
        let evaluate = |unknowns: &[f64]| -> Option<Vec<f64>> {
            let x = Point3::new(unknowns[0], unknowns[1], unknowns[2]);
            let mut residuals = Vec::with_capacity(9);
            for index in 0..3 {
                let point = carriers[index]
                    .point_and_derivatives_extended(
                        unknowns[3 + 2 * index],
                        unknowns[4 + 2 * index],
                    )
                    .ok()?
                    .0;
                residuals.push(x.x - point.x);
                residuals.push(x.y - point.y);
                residuals.push(x.z - point.z);
            }
            Some(residuals)
        };
        let eps = 1.0e-6;
        let mut converged = false;
        for iteration in 0..48 {
            let Some(current) = evaluate(&unknowns) else {
                eprintln!("DBG it{iteration} eval fail");
                break;
            };
            let worst = current.iter().fold(0.0f64, |w, v| w.max(v.abs()));
            eprintln!("DBG it{iteration} worst {worst:.6}");
            if worst <= 1.0e-7 {
                converged = true;
                break;
            }
            let mut jacobian = nalgebra::DMatrix::zeros(9, 9);
            for column in 0..9 {
                let mut plus = unknowns.clone();
                plus[column] += eps;
                let mut minus = unknowns.clone();
                minus[column] -= eps;
                let Some(plus_residuals) = evaluate(&plus) else {
                    eprintln!("DBG it{iteration} col {column} plus eval fail");
                    break;
                };
                let Some(minus_residuals) = evaluate(&minus) else {
                    eprintln!("DBG it{iteration} col {column} minus eval fail");
                    break;
                };
                for row in 0..9 {
                    jacobian[(row, column)] =
                        (plus_residuals[row] - minus_residuals[row]) / (2.0 * eps);
                }
            }
            let Some(delta) = jacobian.lu().solve(&nalgebra::DVector::from_iterator(
                current.len(),
                current.iter().map(|value| -value),
            )) else {
                eprintln!("DBG it{iteration} singular");
                break;
            };
            if !delta.iter().all(|value| value.is_finite()) {
                eprintln!("DBG it{iteration} nonfinite delta");
                break;
            }
            for (index, value) in delta.iter().enumerate() {
                unknowns[index] += value;
            }
        }
        eprintln!("DBG converged {converged}");
        eprintln!("DBG uvs {:?}", &unknowns[3..9]);
        assert!(converged, "corner Newton must converge");
    }

    #[test]
    fn domain_sample_counts_follow_the_reference_ladder() {
        let plane = Surface::Plane(
            ocad_geom::Plane::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
            )
            .unwrap(),
        );
        assert_eq!(
            plane.domain_sample_counts(((0.0, 1.0), (0.0, 1.0))),
            (10, 10)
        );

        let cylinder = Surface::Cylinder(
            ocad_geom::Cylinder::try_new(
                Point3::origin(),
                Vector3::new(0.0, 0.0, 1.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                25.0,
            )
            .unwrap(),
        );
        assert_eq!(
            cylinder.domain_sample_counts(((0.0, std::f64::consts::TAU), (0.0, 100.0))),
            (50, 10)
        );

        let sphere = Surface::Sphere(
            ocad_geom::Sphere::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                1.0,
            )
            .unwrap(),
        );
        assert_eq!(
            sphere.domain_sample_counts((
                (0.0, std::f64::consts::TAU),
                (-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2)
            )),
            (22, 11)
        );

        let circle = Curve3::Circle(
            Circle3::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                2.0,
            )
            .unwrap(),
        );
        let extrusion = Surface::Extrusion(
            ExtrusionSurface::try_new(circle.clone(), Vector3::new(0.0, 0.0, 1.0)).unwrap(),
        );
        assert_eq!(
            extrusion.domain_sample_counts(((0.0, 1.0), (0.0, 500.0))),
            (15, 50)
        );
        let revolution = Surface::Revolution(
            RevolutionSurface::try_new(circle, Point3::origin(), Vector3::new(0.0, 0.0, 1.0))
                .unwrap(),
        );
        assert_eq!(
            revolution.domain_sample_counts(((0.0, std::f64::consts::TAU), (0.0, 1.0))),
            (15, 15)
        );

        let controls = vec![
            nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
            nalgebra::Vector4::new(1.0, 0.0, 0.0, 1.0),
            nalgebra::Vector4::new(0.0, 1.0, 0.0, 1.0),
            nalgebra::Vector4::new(1.0, 1.0, 0.0, 1.0),
        ];
        let spline = Surface::Spline(
            ocad_geom::BSplineSurface::try_new(
                1,
                1,
                vec![0.0, 0.0, 1.0, 1.0],
                vec![0.0, 0.0, 1.0, 1.0],
                controls,
            )
            .unwrap(),
        );
        assert_eq!(
            spline.domain_sample_counts(((0.0, 1.0), (0.0, 1.0))),
            (10, 10)
        );
    }
}
