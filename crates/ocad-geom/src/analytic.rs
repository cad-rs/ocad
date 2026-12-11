//! The five analytic surfaces (K-02), two analytic curves, and their
//! evaluation (E-01).
//!
//! Analytic surfaces are enum variants and are never converted to B-splines
//! by exact operations (G-01, TS-18). Normals are the cross product of the
//! analytic partial derivatives; trig goes through `ocad_math::deterministic`
//! (TS-11).

use nalgebra::{Point3, Vector3};

use crate::GeomError;
use ocad_math::deterministic::{cos, sin};

fn finite_frame(x: Vector3<f64>, y: Vector3<f64>, z: Vector3<f64>) -> Result<(), GeomError> {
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

/// A straight line, parametrized by arc length from the origin point.
#[derive(Debug, Clone)]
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

    /// Constant derivative: the unit direction.
    pub fn derivative(&self) -> Vector3<f64> {
        self.direction
    }
}

/// A full circle in the plane spanned by an orthonormal `(x, y)` frame;
/// `theta` is the angle in radians from `x_dir` towards `y_dir`.
#[derive(Debug, Clone)]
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

    /// Tangent vector at `theta`, magnitude `radius`.
    pub fn derivative(&self, theta: f64) -> Vector3<f64> {
        self.radius * (-sin(theta) * self.x_dir + cos(theta) * self.y_dir)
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
#[derive(Debug, Clone)]
pub struct Plane {
    origin: Point3<f64>,
    u_dir: Vector3<f64>,
    v_dir: Vector3<f64>,
}

impl Plane {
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

    /// Constant unit normal.
    pub fn normal(&self) -> Vector3<f64> {
        self.u_dir.cross(&self.v_dir).normalize()
    }
}

/// A cylinder: `v` along the axis, `u` the angle around it.
#[derive(Debug, Clone)]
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

    /// Outward unit normal: the radial direction at `u`.
    pub fn normal(&self, u: f64) -> Vector3<f64> {
        cos(u) * self.x_dir + sin(u) * self.y_dir
    }
}

/// A cone with apex at the anchor point; at height `v` the radius is
/// `v * tan(semi_angle)` (`v > 0` above the apex).
#[derive(Debug, Clone)]
pub struct Cone {
    apex: Point3<f64>,
    axis: Vector3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    semi_angle: f64,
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
        if !(semi_angle > 0.0 && semi_angle < std::f64::consts::FRAC_PI_2) {
            return Err(GeomError::InvalidSemiAngle);
        }
        finite_frame(x_dir, y_dir, axis)?;
        Ok(Self {
            apex,
            axis,
            x_dir,
            y_dir,
            semi_angle,
        })
    }

    /// Position at `(u, v)` in the surface's own parameters.
    pub fn point(&self, u: f64, v: f64) -> Point3<f64> {
        let radius = v * self.semi_angle.tan();
        self.apex + v * self.axis + radius * (cos(u) * self.x_dir + sin(u) * self.y_dir)
    }
}

/// A sphere; `u` longitude, `v` latitude, `z_dir` the pole direction.
#[derive(Debug, Clone)]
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
}

/// A torus: `R` from center to tube center, `r` the tube radius.
#[derive(Debug, Clone)]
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
    /// axis of revolution), and the two radii; `major_radius` must exceed
    /// `minor_radius`.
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
            || major_radius <= minor_radius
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
}

/// The five analytic surfaces as enum variants (G-01).
#[derive(Debug, Clone)]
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
                let du = s.radius * (-sin(u) * s.x_dir + cos(u) * s.y_dir);
                (p, du, s.axis)
            }
            AnalyticSurface::Cone(s) => {
                let p = s.point(u, v);
                let du = v * s.semi_angle.tan() * (-sin(u) * s.x_dir + cos(u) * s.y_dir);
                let dv = s.axis + s.semi_angle.tan() * (cos(u) * s.x_dir + sin(u) * s.y_dir);
                (p, du, dv)
            }
            AnalyticSurface::Sphere(s) => {
                let p = s.point(u, v);
                let du = s.radius * cos(v) * (-sin(u) * s.x_dir + cos(u) * s.y_dir);
                let dv =
                    s.radius * (-sin(v) * (cos(u) * s.x_dir + sin(u) * s.y_dir) + cos(v) * s.z_dir);
                (p, du, dv)
            }
            AnalyticSurface::Torus(s) => {
                let p = s.point(u, v);
                let du = (s.major_radius + s.minor_radius * cos(v))
                    * (-sin(u) * s.x_dir + cos(u) * s.y_dir);
                let dv = s.minor_radius
                    * (-sin(v) * (cos(u) * s.x_dir + sin(u) * s.y_dir) + cos(v) * s.z_dir);
                (p, du, dv)
            }
        };
        SurfacePoint {
            point,
            normal: du.cross(&dv).normalize(),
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
}
