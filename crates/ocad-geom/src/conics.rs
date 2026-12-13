//! Conic section curves (the reference's geometry-carrier slice): ellipse,
//! parabola, hyperbola in 3D, mirroring the reference parametrizations.
//!
//! Parametrizations (each documented at its type): ellipse by the eccentric
//! angle over one turn, parabola by the reference's focal form
//! `P(u) = vertex + u²/(4f)·X + u·Y` (the dump prints its focal length),
//! hyperbola by the hyperbolic angle `P(u) = C +
//! R·cosh(u)·X + r·sinh(u)·Y` (main branch `u >= 0`, conjugate `u < 0`).
//! Provenance: docs/tech-selection.md.

use nalgebra::{Point3, Vector3};

use crate::analytic::default_plane_x_dir;
use crate::error::GeomError;
use ocad_math::deterministic::{cos, cosh, sin, sinh};

/// The shared centered-conic frame: an anchor point, an orthonormal
/// in-plane pair of axes, and the two radii (major along `x_dir`, minor
/// along `y_dir`). Ellipse and hyperbola carry it and share its
/// validation, accessors and rigid transform.
#[derive(Debug, Clone, PartialEq)]
struct ConicFrame {
    center: Point3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    major_radius: f64,
    minor_radius: f64,
}

impl ConicFrame {
    /// Builds the frame; both radii must be positive and finite, the axes
    /// orthonormal.
    fn try_new(
        center: Point3<f64>,
        x_dir: Vector3<f64>,
        y_dir: Vector3<f64>,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        if !(major_radius.is_finite() && major_radius > 0.0)
            || !(minor_radius.is_finite() && minor_radius > 0.0)
        {
            return Err(GeomError::InvalidRadius);
        }
        crate::analytic::finite_frame(x_dir, y_dir, x_dir.cross(&y_dir))?;
        Ok(Self {
            center,
            x_dir,
            y_dir,
            major_radius,
            minor_radius,
        })
    }

    /// The frame under a rigid transform (positions and axes move, radii
    /// stay).
    fn transformed(&self, t: &ocad_math::Rigid3) -> Self {
        Self {
            center: t.apply_point(self.center),
            x_dir: t.apply_vector(self.x_dir),
            y_dir: t.apply_vector(self.y_dir),
            major_radius: self.major_radius,
            minor_radius: self.minor_radius,
        }
    }
}

/// An ellipse centered at `center` in the orthonormal plane spanned by
/// `(x_dir, y_dir)`: `P(u) = C + R·cos(u)·X + r·sin(u)·Y`, `u` the
/// eccentric angle over one full turn. `R` is the major radius along
/// `x_dir`, `r` the minor radius along `y_dir`.
#[derive(Debug, Clone, PartialEq)]
pub struct Ellipse3 {
    frame: ConicFrame,
}

impl Ellipse3 {
    /// Builds an ellipse from its center, an orthonormal in-plane frame,
    /// and the two radii.
    pub fn try_new(
        center: Point3<f64>,
        x_dir: Vector3<f64>,
        y_dir: Vector3<f64>,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        Ok(Self {
            frame: ConicFrame::try_new(center, x_dir, y_dir, major_radius, minor_radius)?,
        })
    }

    /// Point at eccentric angle `u`.
    pub fn point(&self, u: f64) -> Point3<f64> {
        self.frame.center
            + self.frame.major_radius * cos(u) * self.frame.x_dir
            + self.frame.minor_radius * sin(u) * self.frame.y_dir
    }

    /// The ellipse center.
    pub fn center(&self) -> Point3<f64> {
        self.frame.center
    }

    /// Major radius (along `x_dir`).
    pub fn major_radius(&self) -> f64 {
        self.frame.major_radius
    }

    /// Minor radius (along `y_dir`).
    pub fn minor_radius(&self) -> f64 {
        self.frame.minor_radius
    }

    /// Major-axis direction (eccentric angle zero).
    pub fn x_dir(&self) -> Vector3<f64> {
        self.frame.x_dir
    }

    /// Minor-axis direction (eccentric angle quarter turn).
    pub fn y_dir(&self) -> Vector3<f64> {
        self.frame.y_dir
    }

    /// The ellipse plane normal (`x_dir x y_dir`).
    pub fn normal(&self) -> Vector3<f64> {
        self.frame.x_dir.cross(&self.frame.y_dir)
    }

    /// Tangent vector at `u`.
    pub fn derivative(&self, u: f64) -> Vector3<f64> {
        -self.frame.major_radius * sin(u) * self.frame.x_dir
            + self.frame.minor_radius * cos(u) * self.frame.y_dir
    }

    /// Second derivative at `u`.
    pub fn second_derivative(&self, u: f64) -> Vector3<f64> {
        -self.frame.major_radius * cos(u) * self.frame.x_dir
            - self.frame.minor_radius * sin(u) * self.frame.y_dir
    }

    /// Third derivative at `u`.
    pub fn third_derivative(&self, u: f64) -> Vector3<f64> {
        self.frame.major_radius * sin(u) * self.frame.x_dir
            - self.frame.minor_radius * cos(u) * self.frame.y_dir
    }

    /// The ellipse under a rigid transform.
    pub fn transformed(&self, t: &ocad_math::Rigid3) -> Self {
        Self {
            frame: self.frame.transformed(t),
        }
    }
}

/// A parabola with vertex at `vertex` opening along `x_dir` (the focal
/// axis): `P(u) = V + u²/(4f)·X + u·Y` — the reference's focal form, where
/// the focal length is the vertex-to-focus distance and the equation in
/// the local frame is `Y² = 4f·X` (the X axis of the local frame is the
/// axis of symmetry, the parabola opening toward its positive side).
/// Unbounded; trimmed windows make it measurable.
#[derive(Debug, Clone, PartialEq)]
pub struct Parabola3 {
    vertex: Point3<f64>,
    /// The reference frame's main direction: the plane normal (the dump
    /// "Axis").
    normal: Vector3<f64>,
    /// The focal axis (the dump "XAxis").
    x_dir: Vector3<f64>,
    /// `normal x x_dir` — parallel to the directrix.
    y_dir: Vector3<f64>,
    focal: f64,
}

impl Parabola3 {
    /// Builds a parabola from its vertex, the plane normal, and the focal
    /// length; the focal axis is the reference's default in-plane X
    /// direction for the normal.
    pub fn try_new(
        vertex: Point3<f64>,
        normal: Vector3<f64>,
        focal: f64,
    ) -> Result<Self, GeomError> {
        Self::try_new_with_x(vertex, normal, default_plane_x_dir(normal), focal)
    }

    /// Builds a parabola with an explicit focal-axis direction `vx`
    /// (orthogonalized against the normal, as the reference does for an
    /// explicit X direction).
    pub fn try_new_with_x(
        vertex: Point3<f64>,
        normal: Vector3<f64>,
        vx: Vector3<f64>,
        focal: f64,
    ) -> Result<Self, GeomError> {
        let norm = normal.norm();
        if !norm.is_finite() || norm <= 1e-12 {
            return Err(GeomError::NotOrthonormal);
        }
        if !focal.is_finite() || focal <= 0.0 {
            return Err(GeomError::InvalidRadius);
        }
        let n = normal / norm;
        let proj = vx - n * vx.dot(&n);
        let x = if proj.norm() <= 1e-12 {
            default_plane_x_dir(n)
        } else {
            proj.normalize()
        };
        Ok(Self {
            vertex,
            normal: n,
            x_dir: x,
            y_dir: n.cross(&x),
            focal,
        })
    }

    /// Point at parameter `u` (dimension of length).
    pub fn point(&self, u: f64) -> Point3<f64> {
        self.vertex + (u * u / (4.0 * self.focal)) * self.x_dir + u * self.y_dir
    }

    /// The vertex (the dump "Center" field).
    pub fn vertex(&self) -> Point3<f64> {
        self.vertex
    }

    /// The plane normal (the dump "Axis" field).
    pub fn normal(&self) -> Vector3<f64> {
        self.normal
    }

    /// The focal length (the reference's `Focal`).
    pub fn focal(&self) -> f64 {
        self.focal
    }

    /// Focal-axis direction (the dump "XAxis" field).
    pub fn x_dir(&self) -> Vector3<f64> {
        self.x_dir
    }

    /// The directrix-parallel direction of the parametrization (dump
    /// "YAxis").
    pub fn y_dir(&self) -> Vector3<f64> {
        self.y_dir
    }

    /// First derivative at `u`.
    pub fn derivative(&self, u: f64) -> Vector3<f64> {
        (u / (2.0 * self.focal)) * self.x_dir + self.y_dir
    }

    /// Second derivative at `u`.
    pub fn second_derivative(&self) -> Vector3<f64> {
        self.x_dir / (2.0 * self.focal)
    }

    /// Constant zero third derivative.
    pub fn third_derivative(&self) -> Vector3<f64> {
        Vector3::zeros()
    }

    /// The parabola under a rigid transform.
    pub fn transformed(&self, t: &ocad_math::Rigid3) -> Self {
        Self {
            vertex: t.apply_point(self.vertex),
            normal: t.apply_vector(self.normal),
            x_dir: t.apply_vector(self.x_dir),
            y_dir: t.apply_vector(self.y_dir),
            focal: self.focal,
        }
    }
}

/// A hyperbola centered at `center` in the orthonormal plane spanned by
/// `(x_dir, y_dir)`: `P(u) = C + R·cosh(u)·X + r·sinh(u)·Y`. The main
/// branch is `u >= 0`; `u < 0` traces the conjugate branch.
#[derive(Debug, Clone, PartialEq)]
pub struct Hyperbola3 {
    frame: ConicFrame,
}

impl Hyperbola3 {
    /// Builds a hyperbola from its center, an orthonormal in-plane frame,
    /// and the two radii (transverse `R` along `x_dir`, conjugate `r`
    /// along `y_dir`).
    pub fn try_new(
        center: Point3<f64>,
        x_dir: Vector3<f64>,
        y_dir: Vector3<f64>,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        Ok(Self {
            frame: ConicFrame::try_new(center, x_dir, y_dir, major_radius, minor_radius)?,
        })
    }

    /// Point at hyperbolic angle `u`.
    pub fn point(&self, u: f64) -> Point3<f64> {
        self.frame.center
            + self.frame.major_radius * cosh(u) * self.frame.x_dir
            + self.frame.minor_radius * sinh(u) * self.frame.y_dir
    }

    /// The hyperbola center (the reference's `Location`).
    pub fn center(&self) -> Point3<f64> {
        self.frame.center
    }

    /// Transverse radius (the reference's `MajorRadius`).
    pub fn major_radius(&self) -> f64 {
        self.frame.major_radius
    }

    /// Conjugate radius (the reference's `MinorRadius`).
    pub fn minor_radius(&self) -> f64 {
        self.frame.minor_radius
    }

    /// Transverse-axis direction.
    pub fn x_dir(&self) -> Vector3<f64> {
        self.frame.x_dir
    }

    /// Conjugate-axis direction.
    pub fn y_dir(&self) -> Vector3<f64> {
        self.frame.y_dir
    }

    /// First derivative at `u`.
    pub fn derivative(&self, u: f64) -> Vector3<f64> {
        self.frame.major_radius * sinh(u) * self.frame.x_dir
            + self.frame.minor_radius * cosh(u) * self.frame.y_dir
    }

    /// Second derivative at `u`.
    pub fn second_derivative(&self, u: f64) -> Vector3<f64> {
        self.frame.major_radius * cosh(u) * self.frame.x_dir
            + self.frame.minor_radius * sinh(u) * self.frame.y_dir
    }

    /// Third derivative at `u`.
    pub fn third_derivative(&self, u: f64) -> Vector3<f64> {
        self.frame.major_radius * sinh(u) * self.frame.x_dir
            + self.frame.minor_radius * cosh(u) * self.frame.y_dir
    }

    /// The hyperbola under a rigid transform.
    pub fn transformed(&self, t: &ocad_math::Rigid3) -> Self {
        Self {
            frame: self.frame.transformed(t),
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use nalgebra::Vector3;

    /// Ellipse: eccentric-angle parametrization hits the axes; the
    /// derivative rotates with the tangent.
    #[test]
    fn ellipse_axes_and_tangent() {
        let e = Ellipse3::try_new(
            nalgebra::Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            3.0,
            1.0,
        )
        .unwrap();
        let p0 = e.point(0.0);
        assert_eq!(p0, nalgebra::Point3::new(3.0, 0.0, 0.0));
        let p90 = e.point(std::f64::consts::FRAC_PI_2);
        assert!((p90.x - 0.0).abs() < 1e-12 && (p90.y - 1.0).abs() < 1e-12);
        // |d(0)| = minor radius (the y-tangent), |d(pi/2)| = major radius.
        assert!((e.derivative(0.0).norm() - 1.0).abs() < 1e-12);
        assert!((e.derivative(std::f64::consts::FRAC_PI_2).norm() - 3.0).abs() < 1e-12);
    }

    /// Parabola: the reference's focal form P(u) = V + u^2/(4f) X + u Y, so
    /// the focus sits at (f, 0) relative to the vertex.
    #[test]
    fn parabola_focal_form() {
        let p = Parabola3::try_new(nalgebra::Point3::origin(), Vector3::new(0.0, 0.0, 1.0), 2.0)
            .unwrap();
        // Focal axis = default X for the (0,0,1) normal.
        assert_eq!(p.x_dir(), Vector3::new(1.0, 0.0, 0.0));
        let u = 2.0;
        let got = p.point(u);
        // u^2/(4*2) = 0.5 along X, u = 2 along Y.
        assert!((got.x - 0.5).abs() < 1e-12 && (got.y - 2.0).abs() < 1e-12);
        assert!((p.derivative(u).x - u / (2.0 * 2.0)).abs() < 1e-12);
    }

    /// Hyperbola: cosh/sinh parametrization, |P(u)| grows on both branches;
    /// the conjugate branch (u < 0) mirrors through the conjugate axis.
    #[test]
    fn hyperbola_branches() {
        let h = Hyperbola3::try_new(
            nalgebra::Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
            1.0,
        )
        .unwrap();
        let v = h.point(0.0);
        assert_eq!(v, nalgebra::Point3::new(2.0, 0.0, 0.0));
        let u = 1.0;
        let pu = h.point(u);
        let pn = h.point(-u);
        assert!((pu.x - pn.x).abs() < 1e-12, "cosh is even");
        assert!((pu.y + pn.y).abs() < 1e-12, "sinh is odd");
        assert!(pu.x >= 2.0, "main branch stays on the transverse side");
    }

    /// The reference's default in-plane X direction for a plane normal: for
    /// the Z normal it is +X, for a general normal the smallest-component
    /// rule applies.
    #[test]
    fn default_x_direction_matches_the_reference() {
        assert_eq!(
            default_plane_x_dir(Vector3::new(0.0, 0.0, 1.0)),
            Vector3::new(1.0, 0.0, 0.0)
        );
        assert_eq!(
            default_plane_x_dir(Vector3::new(0.0, 1.0, 0.0)),
            Vector3::new(0.0, 0.0, 1.0)
        );
        assert_eq!(
            default_plane_x_dir(Vector3::new(-1.0, 0.0, 0.0)),
            Vector3::new(0.0, 0.0, -1.0)
        );
    }
}
