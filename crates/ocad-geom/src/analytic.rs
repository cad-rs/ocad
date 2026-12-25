//! The five analytic surfaces (K-02), two analytic curves, and their
//! evaluation (E-01).
//!
//! Analytic surfaces are enum variants and are never converted to B-splines
//! by exact operations (G-01, TS-18). Normals are the cross product of the
//! analytic partial derivatives; trig goes through `ocad_math::deterministic`
//! (TS-11).

use nalgebra::{Point3, Vector3};

use crate::GeomError;
use ocad_math::Rigid3;
use ocad_math::deterministic::{cos, sin, tan};

pub(crate) fn finite_frame(
    x: Vector3<f64>,
    y: Vector3<f64>,
    z: Vector3<f64>,
) -> Result<(), GeomError> {
    let ok = [x, y, z].iter().all(|v| v.iter().all(|c| c.is_finite()))
        && ((x.norm() - 1.0).abs() < 1e-9
            && (y.norm() - 1.0).abs() < 1e-9
            && (z.norm() - 1.0).abs() < 1e-9
            && x.dot(&y).abs() < 1e-9
            && x.dot(&z).abs() < 1e-9
            && y.dot(&z).abs() < 1e-9);
    if ok {
        Ok(())
    } else {
        Err(GeomError::NotOrthonormal)
    }
}

/// The reference's automatic in-plane X direction for a plane normal: the
/// coordinate axis with the SMALLEST absolute component of `v` is zeroed,
/// and the remaining two components are arranged so the result stays
/// orthogonal to `v` (with the larger one first). Provenance:
/// docs/tech-selection.md.
pub fn default_plane_x_dir(v: Vector3<f64>) -> Vector3<f64> {
    let (a, b, c) = (v.x, v.y, v.z);
    let (aabs, babs, cabs) = (a.abs(), b.abs(), c.abs());
    if babs <= aabs && babs <= cabs {
        if aabs > cabs {
            Vector3::new(-c, 0.0, a)
        } else {
            Vector3::new(c, 0.0, -a)
        }
    } else if aabs <= babs && aabs <= cabs {
        if babs > cabs {
            Vector3::new(0.0, -c, b)
        } else {
            Vector3::new(0.0, c, -b)
        }
    } else if aabs > babs {
        Vector3::new(-b, a, 0.0)
    } else {
        Vector3::new(b, -a, 0.0)
    }
    .normalize()
}

/// A straight line, parametrized by arc length from the origin point.
#[derive(Debug, Clone, PartialEq)]
pub struct Line3 {
    origin: Point3<f64>,
    direction: Vector3<f64>,
}

impl Line3 {
    /// Builds a line from its anchor point and a unit direction.
    pub fn try_new(origin: Point3<f64>, direction: Vector3<f64>) -> Result<Self, GeomError> {
        if !direction.iter().all(|c| c.is_finite()) || (direction.norm() - 1.0).abs() >= 1e-9 {
            return Err(GeomError::NotOrthonormal);
        }
        Ok(Self { origin, direction })
    }

    /// Point at parameter `t` (arc length).
    pub fn point(&self, t: f64) -> Point3<f64> {
        self.origin + t * self.direction
    }

    /// The anchor point of the parametrization.
    pub fn origin(&self) -> Point3<f64> {
        self.origin
    }

    /// Constant derivative: the unit direction.
    pub fn derivative(&self) -> Vector3<f64> {
        self.direction
    }

    /// Constant zero second derivative.
    pub fn second_derivative(&self) -> Vector3<f64> {
        Vector3::zeros()
    }

    /// Constant zero third derivative.
    pub fn third_derivative(&self) -> Vector3<f64> {
        Vector3::zeros()
    }

    /// The line under a rigid transform.
    pub fn transformed(&self, t: &Rigid3) -> Self {
        Self {
            origin: t.apply_point(self.origin),
            direction: t.apply_vector(self.direction),
        }
    }
}

/// A full circle in the plane spanned by an orthonormal `(x, y)` frame;
/// `theta` is the angle in radians from `x_dir` towards `y_dir`.
#[derive(Debug, Clone, PartialEq)]
pub struct Circle3 {
    center: Point3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    radius: f64,
}

impl Circle3 {
    /// Builds a circle from its center, an orthonormal in-plane frame, and
    /// the radius; `theta` runs from `x_dir` towards `y_dir`.
    pub fn try_new(
        center: Point3<f64>,
        x_dir: Vector3<f64>,
        y_dir: Vector3<f64>,
        radius: f64,
    ) -> Result<Self, GeomError> {
        if !radius.is_finite() || radius <= 0.0 {
            return Err(GeomError::InvalidRadius);
        }
        finite_frame(x_dir, y_dir, x_dir.cross(&y_dir))?;
        Ok(Self {
            center,
            x_dir,
            y_dir,
            radius,
        })
    }

    /// Point at angle `theta` (radians from `x_dir` towards `y_dir`).
    pub fn point(&self, theta: f64) -> Point3<f64> {
        self.center + self.radius * (cos(theta) * self.x_dir + sin(theta) * self.y_dir)
    }

    /// The circle center.
    pub fn center(&self) -> Point3<f64> {
        self.center
    }

    /// The circle radius.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// The frame's first direction (angle zero).
    pub fn x_dir(&self) -> Vector3<f64> {
        self.x_dir
    }

    /// The frame's second direction (angle quarter turn).
    pub fn y_dir(&self) -> Vector3<f64> {
        self.y_dir
    }

    /// The circle plane normal (`x_dir x y_dir`).
    pub fn normal(&self) -> Vector3<f64> {
        self.x_dir.cross(&self.y_dir)
    }

    /// Tangent vector at `theta`, magnitude `radius`.
    pub fn derivative(&self, theta: f64) -> Vector3<f64> {
        self.radius * (-sin(theta) * self.x_dir + cos(theta) * self.y_dir)
    }

    /// Second derivative at `theta`: the inward radial vector, magnitude
    /// `radius^2`.
    pub fn second_derivative(&self, theta: f64) -> Vector3<f64> {
        -self.radius * (cos(theta) * self.x_dir + sin(theta) * self.y_dir)
    }

    /// Third derivative at `theta`.
    pub fn third_derivative(&self, theta: f64) -> Vector3<f64> {
        self.radius * (sin(theta) * self.x_dir - cos(theta) * self.y_dir)
    }

    /// The circle under a rigid transform.
    pub fn transformed(&self, t: &Rigid3) -> Self {
        Self {
            center: t.apply_point(self.center),
            x_dir: t.apply_vector(self.x_dir),
            y_dir: t.apply_vector(self.y_dir),
            radius: self.radius,
        }
    }
}

/// Evaluated surface location: position and the parametrization normal
/// (`du x dv`, unit length).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfacePoint {
    /// Position on the surface.
    pub point: Point3<f64>,
    /// Unit normal from the analytic partial derivatives.
    pub normal: Vector3<f64>,
}

/// A plane spanned by an orthonormal `(u, v)` frame.
#[derive(Debug, Clone, PartialEq)]
pub struct Plane {
    origin: Point3<f64>,
    u_dir: Vector3<f64>,
    v_dir: Vector3<f64>,
}

impl Plane {
    /// Builds a plane from its anchor point and an orthonormal `(u, v)`
    /// frame (the normal follows as `u x v`).
    pub fn try_new(
        origin: Point3<f64>,
        u_dir: Vector3<f64>,
        v_dir: Vector3<f64>,
    ) -> Result<Self, GeomError> {
        finite_frame(u_dir, v_dir, u_dir.cross(&v_dir))?;
        Ok(Self {
            origin,
            u_dir,
            v_dir,
        })
    }

    /// Position at `(u, v)` in the surface's own parameters.
    pub fn point(&self, u: f64, v: f64) -> Point3<f64> {
        self.origin + u * self.u_dir + v * self.v_dir
    }

    /// The anchor point of the parametrization.
    pub fn origin(&self) -> Point3<f64> {
        self.origin
    }

    /// First parametrization direction.
    pub fn u_dir(&self) -> Vector3<f64> {
        self.u_dir
    }

    /// Second parametrization direction.
    pub fn v_dir(&self) -> Vector3<f64> {
        self.v_dir
    }

    /// Constant unit normal.
    pub fn normal(&self) -> Vector3<f64> {
        self.u_dir.cross(&self.v_dir).normalize()
    }

    /// The plane under a rigid transform.
    pub fn transformed(&self, t: &Rigid3) -> Self {
        Self {
            origin: t.apply_point(self.origin),
            u_dir: t.apply_vector(self.u_dir),
            v_dir: t.apply_vector(self.v_dir),
        }
    }
}

/// A cylinder: `v` along the axis, `u` the angle around it.
#[derive(Debug, Clone, PartialEq)]
pub struct Cylinder {
    origin: Point3<f64>,
    axis: Vector3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    radius: f64,
}

impl Cylinder {
    /// Builds a cylinder from a point on the axis, an orthonormal frame
    /// with `axis` as the third direction, and the radius.
    pub fn try_new(
        origin: Point3<f64>,
        axis: Vector3<f64>,
        x_dir: Vector3<f64>,
        y_dir: Vector3<f64>,
        radius: f64,
    ) -> Result<Self, GeomError> {
        if !radius.is_finite() || radius <= 0.0 {
            return Err(GeomError::InvalidRadius);
        }
        finite_frame(x_dir, y_dir, axis)?;
        Ok(Self {
            origin,
            axis,
            x_dir,
            y_dir,
            radius,
        })
    }

    /// Position at `(u, v)` in the surface's own parameters.
    pub fn point(&self, u: f64, v: f64) -> Point3<f64> {
        self.origin + v * self.axis + self.radius * (cos(u) * self.x_dir + sin(u) * self.y_dir)
    }

    /// A point on the axis (the anchor of the parametrization).
    pub fn origin(&self) -> Point3<f64> {
        self.origin
    }

    /// Unit axis direction.
    pub fn axis(&self) -> Vector3<f64> {
        self.axis
    }

    /// Reference direction of the angular parametrization.
    pub fn x_dir(&self) -> Vector3<f64> {
        self.x_dir
    }

    /// In-plane direction completing the frame (`axis x x_dir` up to sign).
    pub fn y_dir(&self) -> Vector3<f64> {
        self.y_dir
    }

    /// The cylinder radius.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// Outward unit normal: the radial direction at `u`.
    pub fn normal(&self, u: f64) -> Vector3<f64> {
        cos(u) * self.x_dir + sin(u) * self.y_dir
    }

    /// The cylinder under a rigid transform.
    pub fn transformed(&self, t: &Rigid3) -> Self {
        Self {
            origin: t.apply_point(self.origin),
            axis: t.apply_vector(self.axis),
            x_dir: t.apply_vector(self.x_dir),
            y_dir: t.apply_vector(self.y_dir),
            radius: self.radius,
        }
    }
}

/// A cone with apex at the anchor point; at height `v` the radius is
/// `v * tan(semi_angle)` (`v > 0` above the apex).
#[derive(Debug, Clone, PartialEq)]
pub struct Cone {
    apex: Point3<f64>,
    axis: Vector3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    semi_angle: f64,
    /// This carrier's axial parameter at the reference's `V = 0` ring
    /// (the frame location the cone record was built from).
    v_zero: f64,
}

impl Cone {
    /// Builds a cone from its apex, an orthonormal frame with `axis` as
    /// the third direction, and the semi-opening angle in radians.
    pub fn try_new(
        apex: Point3<f64>,
        axis: Vector3<f64>,
        x_dir: Vector3<f64>,
        y_dir: Vector3<f64>,
        semi_angle: f64,
    ) -> Result<Self, GeomError> {
        // The reference's cone accepts any semi-angle with a nonzero
        // magnitude strictly inside (-pi/2, pi/2): a negative angle flips
        // the opening direction, not the surface kind.
        let magnitude = semi_angle.abs();
        if !(magnitude > 1.0e-12 && magnitude < std::f64::consts::FRAC_PI_2 - 1.0e-9) {
            return Err(GeomError::InvalidSemiAngle);
        }
        finite_frame(x_dir, y_dir, axis)?;
        Ok(Self {
            apex,
            axis,
            x_dir,
            y_dir,
            semi_angle,
            v_zero: 0.0,
        })
    }

    /// Sets this carrier's axial parameter at the frame location's ring
    /// (the reference record's zero-height ring), so reference `V`
    /// parameters map to this carrier's axial `v` as
    /// `v_zero + cos(semi_angle) * V`.
    pub fn with_v_zero(mut self, v_zero: f64) -> Self {
        self.v_zero = v_zero;
        self
    }

    /// The carrier's axial parameter of the zero-height ring.
    pub fn v_zero(&self) -> f64 {
        self.v_zero
    }

    /// Position at `(u, v)` in the surface's own parameters.
    pub fn point(&self, u: f64, v: f64) -> Point3<f64> {
        let radius = v * tan(self.semi_angle);
        self.apex + v * self.axis + radius * (cos(u) * self.x_dir + sin(u) * self.y_dir)
    }

    /// The apex of the cone.
    /// The semi-opening angle in radians.
    pub fn semi_angle(&self) -> f64 {
        self.semi_angle
    }

    pub fn apex(&self) -> Point3<f64> {
        self.apex
    }

    /// Unit axis direction (upward from the apex).
    pub fn axis(&self) -> Vector3<f64> {
        self.axis
    }

    /// Reference direction of the angular parametrization.
    pub fn x_dir(&self) -> Vector3<f64> {
        self.x_dir
    }

    /// In-plane direction completing the frame.
    pub fn y_dir(&self) -> Vector3<f64> {
        self.y_dir
    }

    /// The cone under a rigid transform.
    pub fn transformed(&self, t: &Rigid3) -> Self {
        Self {
            apex: t.apply_point(self.apex),
            axis: t.apply_vector(self.axis),
            x_dir: t.apply_vector(self.x_dir),
            y_dir: t.apply_vector(self.y_dir),
            semi_angle: self.semi_angle,
            v_zero: self.v_zero,
        }
    }
}

/// A sphere; `u` longitude, `v` latitude, `z_dir` the pole direction.
#[derive(Debug, Clone, PartialEq)]
pub struct Sphere {
    center: Point3<f64>,
    radius: f64,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    z_dir: Vector3<f64>,
}

impl Sphere {
    /// Builds a sphere from its center, an orthonormal frame (`z_dir` the
    /// pole direction), and the radius.
    pub fn try_new(
        center: Point3<f64>,
        x_dir: Vector3<f64>,
        y_dir: Vector3<f64>,
        z_dir: Vector3<f64>,
        radius: f64,
    ) -> Result<Self, GeomError> {
        if !radius.is_finite() || radius <= 0.0 {
            return Err(GeomError::InvalidRadius);
        }
        finite_frame(x_dir, y_dir, z_dir)?;
        Ok(Self {
            center,
            radius,
            x_dir,
            y_dir,
            z_dir,
        })
    }

    /// Position at `(u, v)` in the surface's own parameters.
    pub fn point(&self, u: f64, v: f64) -> Point3<f64> {
        self.center
            + self.radius
                * (cos(v) * (cos(u) * self.x_dir + sin(u) * self.y_dir) + sin(v) * self.z_dir)
    }

    /// Outward unit normal: the radial direction.
    pub fn normal(&self, u: f64, v: f64) -> Vector3<f64> {
        cos(v) * (cos(u) * self.x_dir + sin(u) * self.y_dir) + sin(v) * self.z_dir
    }

    /// The sphere center.
    pub fn center(&self) -> Point3<f64> {
        self.center
    }

    /// The sphere radius.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// The frame's longitude zero direction.
    pub fn x_dir(&self) -> Vector3<f64> {
        self.x_dir
    }

    /// The frame's longitude quarter direction.
    pub fn y_dir(&self) -> Vector3<f64> {
        self.y_dir
    }

    /// The pole direction.
    pub fn z_dir(&self) -> Vector3<f64> {
        self.z_dir
    }

    /// The sphere under a rigid transform.
    pub fn transformed(&self, t: &Rigid3) -> Self {
        Self {
            center: t.apply_point(self.center),
            radius: self.radius,
            x_dir: t.apply_vector(self.x_dir),
            y_dir: t.apply_vector(self.y_dir),
            z_dir: t.apply_vector(self.z_dir),
        }
    }
}

/// A torus: `R` from center to tube center, `r` the tube radius.
#[derive(Debug, Clone, PartialEq)]
pub struct Torus {
    center: Point3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    z_dir: Vector3<f64>,
    major_radius: f64,
    minor_radius: f64,
}

impl Torus {
    /// Builds a torus from its center, an orthonormal frame (`z_dir` the
    /// axis of revolution), and the two radii. `major_radius` may be zero
    /// (horn torus) or fall below `minor_radius` (self-intersecting
    /// spindle torus): the parametrization stays well defined either way,
    /// so only `minor_radius` must stay positive and both finite.
    pub fn try_new(
        center: Point3<f64>,
        x_dir: Vector3<f64>,
        y_dir: Vector3<f64>,
        z_dir: Vector3<f64>,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        if !major_radius.is_finite()
            || !minor_radius.is_finite()
            || major_radius < 0.0
            || minor_radius <= 0.0
        {
            return Err(GeomError::InvalidRadius);
        }
        finite_frame(x_dir, y_dir, z_dir)?;
        Ok(Self {
            center,
            x_dir,
            y_dir,
            z_dir,
            major_radius,
            minor_radius,
        })
    }

    /// The torus center.
    pub fn center(&self) -> Point3<f64> {
        self.center
    }

    /// Ring-plane direction (eccentric angle zero).
    pub fn x_dir(&self) -> Vector3<f64> {
        self.x_dir
    }

    /// Ring-plane direction a quarter turn along.
    pub fn y_dir(&self) -> Vector3<f64> {
        self.y_dir
    }

    /// The tube axis direction.
    pub fn z_dir(&self) -> Vector3<f64> {
        self.z_dir
    }

    /// Ring radius (center circle).
    pub fn major_radius(&self) -> f64 {
        self.major_radius
    }

    /// Tube radius.
    pub fn minor_radius(&self) -> f64 {
        self.minor_radius
    }

    /// Position at `(u, v)` in the surface's own parameters.
    pub fn point(&self, u: f64, v: f64) -> Point3<f64> {
        let ring = self.major_radius + self.minor_radius * cos(v);
        self.center
            + ring * (cos(u) * self.x_dir + sin(u) * self.y_dir)
            + self.minor_radius * sin(v) * self.z_dir
    }

    /// Unit normal of the tube: points away from the tube center circle.
    pub fn normal(&self, u: f64, v: f64) -> Vector3<f64> {
        cos(v) * (cos(u) * self.x_dir + sin(u) * self.y_dir) + sin(v) * self.z_dir
    }

    /// The torus under a rigid transform.
    pub fn transformed(&self, t: &Rigid3) -> Self {
        Self {
            center: t.apply_point(self.center),
            x_dir: t.apply_vector(self.x_dir),
            y_dir: t.apply_vector(self.y_dir),
            z_dir: t.apply_vector(self.z_dir),
            major_radius: self.major_radius,
            minor_radius: self.minor_radius,
        }
    }
}

/// The five analytic surfaces as enum variants (G-01).
#[derive(Debug, Clone, PartialEq)]
pub enum AnalyticSurface {
    /// Plane.
    Plane(Plane),
    /// Cylinder of revolution.
    Cylinder(Cylinder),
    /// Cone of revolution.
    Cone(Cone),
    /// Sphere.
    Sphere(Sphere),
    /// Torus.
    Torus(Torus),
}

/// The in-plane directions at angle `u`: the tangent (`-sin X + cos Y`)
/// and the radial (`cos X + sin Y`) — the two vectors every
/// surface-of-revolution partial derivative composes from.
fn plane_axes(u: f64, x_dir: Vector3<f64>, y_dir: Vector3<f64>) -> (Vector3<f64>, Vector3<f64>) {
    let (c, s) = (cos(u), sin(u));
    (-s * x_dir + c * y_dir, c * x_dir + s * y_dir)
}

impl AnalyticSurface {
    /// Position plus the unit normal from the analytic partial derivatives.
    pub fn evaluate(&self, u: f64, v: f64) -> SurfacePoint {
        let (point, du, dv) = match self {
            AnalyticSurface::Plane(s) => {
                let p = s.point(u, v);
                (p, s.u_dir, s.v_dir)
            }
            AnalyticSurface::Cylinder(s) => {
                let p = s.point(u, v);
                let (du, _) = plane_axes(u, s.x_dir, s.y_dir);
                (p, s.radius * du, s.axis)
            }
            AnalyticSurface::Cone(s) => {
                let p = s.point(u, v);
                let (du, radial) = plane_axes(u, s.x_dir, s.y_dir);
                let slope = tan(s.semi_angle);
                (p, v * slope * du, s.axis + slope * radial)
            }
            AnalyticSurface::Sphere(s) => {
                let p = s.point(u, v);
                let (du, radial) = plane_axes(u, s.x_dir, s.y_dir);
                let dv = s.radius * (-sin(v) * radial + cos(v) * s.z_dir);
                (p, s.radius * cos(v) * du, dv)
            }
            AnalyticSurface::Torus(s) => {
                let p = s.point(u, v);
                let (du, radial) = plane_axes(u, s.x_dir, s.y_dir);
                let dv = s.minor_radius * (-sin(v) * radial + cos(v) * s.z_dir);
                (p, (s.major_radius + s.minor_radius * cos(v)) * du, dv)
            }
        };
        SurfacePoint {
            point,
            normal: du.cross(&dv).normalize(),
        }
    }

    /// The surface under a rigid transform (same variant, K-06).
    pub fn transformed(&self, t: &Rigid3) -> Self {
        match self {
            AnalyticSurface::Plane(s) => AnalyticSurface::Plane(s.transformed(t)),
            AnalyticSurface::Cylinder(s) => AnalyticSurface::Cylinder(s.transformed(t)),
            AnalyticSurface::Cone(s) => AnalyticSurface::Cone(s.transformed(t)),
            AnalyticSurface::Sphere(s) => AnalyticSurface::Sphere(s.transformed(t)),
            AnalyticSurface::Torus(s) => AnalyticSurface::Torus(s.transformed(t)),
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    const X: Vector3<f64> = Vector3::new(1.0, 0.0, 0.0);
    const Y: Vector3<f64> = Vector3::new(0.0, 1.0, 0.0);
    const Z: Vector3<f64> = Vector3::new(0.0, 0.0, 1.0);
    const ORIGIN: Point3<f64> = Point3::new(0.0, 0.0, 0.0);

    #[test]
    fn default_plane_x_dir_is_orthonormal_in_every_component_order() {
        let vectors = [
            Vector3::new(0.0, 1.0, 1.1102230246251565e-16),
            Vector3::new(1.1102230246251565e-16, -1.0, 1.1102230246251565e-16),
            Vector3::new(
                -0.358_883_818_161_833_6,
                -0.861_629_160_441_525_5,
                0.358_883_818_161_833_5,
            ),
            Vector3::new(
                0.647_981_853_676_091_7,
                0.7547095802227719,
                -0.102_630_243_234_943_4,
            ),
            X,
            Y,
            Z,
        ];
        for v in vectors {
            let n = v.normalize();
            let x = default_plane_x_dir(n);
            let y = n.cross(&x);
            assert!((x.norm() - 1.0).abs() < 1e-12, "x={x:?}");
            assert!((y.norm() - 1.0).abs() < 1e-12, "y={y:?} for n={n:?}");
            assert!(x.dot(&n).abs() < 1e-12, "x={x:?} n={n:?}");
            assert!(y.dot(&n).abs() < 1e-12, "y={y:?} n={n:?}");
        }
    }

    #[test]
    fn line_and_circle_basics() {
        let l = Line3::try_new(ORIGIN, X).unwrap();
        assert_eq!(l.point(2.5), Point3::new(2.5, 0.0, 0.0));
        assert_eq!(l.derivative(), X);

        let c = Circle3::try_new(ORIGIN, X, Y, 2.0).unwrap();
        assert_eq!(c.point(0.0), Point3::new(2.0, 0.0, 0.0));
        let d = c.derivative(0.0);
        assert!((d - 2.0 * Y).norm() < 1e-12);
    }

    #[test]
    fn cylinder_positions_and_normals() {
        let s = Cylinder::try_new(ORIGIN, Z, X, Y, 3.0).unwrap();
        assert_eq!(s.point(0.0, 0.0), Point3::new(3.0, 0.0, 0.0));
        let half_pi = std::f64::consts::FRAC_PI_2;
        let p = s.point(half_pi, 2.0);
        let distance = (p - Point3::new(0.0, 3.0, 2.0)).norm();
        assert!(distance < 1e-12, "{p:?}");
        assert!((s.normal(half_pi) - Y).norm() < 1e-12);
    }

    #[test]
    fn sphere_radius_and_radial_normal() {
        let center = Point3::new(1.0, 2.0, 3.0);
        let s = Sphere::try_new(center, X, Y, Z, 2.0).unwrap();
        let p = s.point(1.0, 0.5);
        assert!(((p - center).norm() - 2.0).abs() < 1e-12);
        let n = s.normal(1.0, 0.5);
        assert!((n - (p - center).normalize()).norm() < 1e-12);
    }

    #[test]
    fn cone_radius_grows_with_height() {
        let s = Cone::try_new(ORIGIN, Z, X, Y, std::f64::consts::FRAC_PI_4).unwrap();
        let p = s.point(0.0, 2.0);
        let distance = (p - Point3::new(2.0, 0.0, 2.0)).norm();
        assert!(distance < 1e-12, "{p:?}");
    }

    #[test]
    fn torus_positions_and_normal() {
        let s = Torus::try_new(ORIGIN, X, Y, Z, 5.0, 1.0).unwrap();
        assert_eq!(s.point(0.0, 0.0), Point3::new(6.0, 0.0, 0.0));
        assert!((s.normal(0.0, 0.0) - X).norm() < 1e-12);
    }

    #[test]
    fn spindle_and_horn_tori_stay_valid() {
        // A spindle torus (major below minor): the tube crosses its own
        // axis; the parametrization keeps evaluating exactly.
        let spindle = Torus::try_new(ORIGIN, X, Y, Z, 2.0, 5.0).unwrap();
        assert_eq!(spindle.point(0.0, 0.0), Point3::new(7.0, 0.0, 0.0));
        // The inner sheet point wraps past the axis (ring radius goes
        // negative without wrapping the angle).
        let inner = spindle.point(0.0, std::f64::consts::PI);
        assert!(
            (inner - Point3::new(-3.0, 0.0, 0.0)).norm() < 1e-12,
            "{inner:?}"
        );
        let apex_normal = spindle.normal(0.0, std::f64::consts::PI);
        // The tube normal at the inner wrap points back toward the axis.
        assert!((apex_normal - Vector3::new(-1.0, 0.0, 0.0)).norm() < 1e-12);
        // A horn torus (zero major radius) is accepted too.
        let horn = Torus::try_new(ORIGIN, X, Y, Z, 0.0, 3.0).unwrap();
        assert_eq!(horn.point(0.0, 0.0), Point3::new(3.0, 0.0, 0.0));
        // The degenerate rejects stay: negative radii and a zero tube.
        assert_eq!(
            Torus::try_new(ORIGIN, X, Y, Z, -2.0, 5.0).map(|_| ()),
            Err(GeomError::InvalidRadius)
        );
        assert_eq!(
            Torus::try_new(ORIGIN, X, Y, Z, 2.0, 0.0).map(|_| ()),
            Err(GeomError::InvalidRadius)
        );
    }

    #[test]
    fn enum_dispatch_matches_direct_calls() {
        let cylinder = AnalyticSurface::Cylinder(Cylinder::try_new(ORIGIN, Z, X, Y, 3.0).unwrap());
        let sp = cylinder.evaluate(0.0, 0.0);
        assert_eq!(sp.point, Point3::new(3.0, 0.0, 0.0));
        assert!((sp.normal - X).norm() < 1e-12);

        let plane = AnalyticSurface::Plane(Plane::try_new(ORIGIN, X, Y).unwrap());
        let sp = plane.evaluate(1.0, 2.0);
        assert_eq!(sp.point, Point3::new(1.0, 2.0, 0.0));
        assert!((sp.normal - Z).norm() < 1e-12);
    }

    #[test]
    fn rejects_bad_frames_and_radii() {
        assert_eq!(
            Cylinder::try_new(ORIGIN, Z, X, Y, 0.0).map(|_| ()),
            Err(GeomError::InvalidRadius)
        );
        let skew = Vector3::new(1.0, 1.0, 0.0);
        assert_eq!(
            Sphere::try_new(ORIGIN, skew, Y, Z, 1.0).map(|_| ()),
            Err(GeomError::NotOrthonormal)
        );
        assert_eq!(
            Cone::try_new(ORIGIN, Z, X, Y, 2.0).map(|_| ()),
            Err(GeomError::InvalidSemiAngle)
        );
    }

    #[test]
    fn transform_moves_evaluation_points_exactly() {
        // K-06: transforming then evaluating must agree, per surface kind,
        // with evaluating then transforming.
        let t = Rigid3::new(
            nalgebra::Matrix3::new(0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0),
            Vector3::new(5.0, -2.0, 1.0),
        );
        let shift = |p: Point3<f64>| t.apply_point(p);
        let cylinder = Cylinder::try_new(Point3::new(1.0, 2.0, 3.0), Z, X, Y, 3.0).unwrap();
        let moved = cylinder.transformed(&t);
        let p = moved.point(1.1, 0.7);
        let expected = shift(cylinder.point(1.1, 0.7));
        assert!((p - expected).norm() < 1e-12);

        let plane = Plane::try_new(Point3::new(1.0, 0.0, 2.0), X, Y).unwrap();
        let moved = plane.transformed(&t);
        assert!((moved.point(0.3, 0.9) - shift(plane.point(0.3, 0.9))).norm() < 1e-12);

        let sphere = Sphere::try_new(Point3::new(0.0, 1.0, 0.0), X, Y, Z, 2.0).unwrap();
        let moved = sphere.transformed(&t);
        assert!((moved.point(0.4, 0.2) - shift(sphere.point(0.4, 0.2))).norm() < 1e-12);

        let circle = Circle3::try_new(ORIGIN, X, Y, 1.5).unwrap();
        let moved = circle.transformed(&t);
        assert!((moved.point(2.0) - shift(circle.point(2.0))).norm() < 1e-12);

        let line = Line3::try_new(ORIGIN, X).unwrap();
        let moved = line.transformed(&t);
        assert_eq!(moved.point(2.0), shift(Point3::new(2.0, 0.0, 0.0)));
        assert!((moved.derivative() - t.apply_vector(X)).norm() < 1e-15);

        // Enum dispatch keeps the variant.
        let moved_enum = AnalyticSurface::Cylinder(cylinder).transformed(&t);
        assert!(matches!(moved_enum, AnalyticSurface::Cylinder(_)));
        assert!((moved_enum.evaluate(1.1, 0.7).point - expected).norm() < 1e-12);
    }
}
