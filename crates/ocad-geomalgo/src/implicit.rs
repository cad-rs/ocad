//! Implicit forms of the analytic carriers (the reference's quadric
//! machinery provides value and gradient per surface kind; this module
//! carries the same contract over our own analytic types).
//!
//! Each form answers `F(p) = 0` on the surface, `grad F` pointing up the
//! gradient, and a work extent the marching tier clips infinite carriers
//! into (deterministic: fixed rules over the carrier's own radii).

use nalgebra::{Point3, Vector3};

use ocad_geom::{Cone, Cylinder, Plane, Sphere, Torus};

/// The implicit contract of one analytic surface.
pub trait Implicit {
    /// `F(p) = 0` on the surface.
    fn value(&self, p: Point3<f64>) -> f64;
    /// The gradient of [`Implicit::value`].
    fn gradient(&self, p: Point3<f64>) -> Vector3<f64>;
    /// The deterministic half-extent the marching tier clips an infinite
    /// carrier into (the work box spans `[-extent, extent]` per axis
    /// through the origin).
    fn work_extent(&self) -> f64;
}

impl Implicit for Plane {
    fn value(&self, p: Point3<f64>) -> f64 {
        (p - self.origin()).dot(&self.normal())
    }
    fn gradient(&self, _p: Point3<f64>) -> Vector3<f64> {
        self.normal()
    }
    fn work_extent(&self) -> f64 {
        10.0
    }
}

impl Implicit for Cylinder {
    fn value(&self, p: Point3<f64>) -> f64 {
        let rel = p - self.origin();
        let rel_perp = rel - self.axis() * rel.dot(&self.axis());
        rel_perp.norm_squared() - self.radius() * self.radius()
    }
    fn gradient(&self, p: Point3<f64>) -> Vector3<f64> {
        let rel = p - self.origin();
        let rel_perp = rel - self.axis() * rel.dot(&self.axis());
        rel_perp * 2.0
    }
    fn work_extent(&self) -> f64 {
        self.radius() * 4.0 + 10.0
    }
}

impl Implicit for Cone {
    fn value(&self, p: Point3<f64>) -> f64 {
        // {p : angle(rel, axis) = semi} rewritten as
        // (rel . axis)^2 = |rel|^2 cos^2(semi).
        let rel = p - self.apex();
        let axial = rel.dot(&self.axis());
        let t = self.semi_angle().tan();
        let cos_semi_sq = 1.0 / (1.0 + t * t);
        axial * axial - rel.norm_squared() * cos_semi_sq
    }
    fn gradient(&self, p: Point3<f64>) -> Vector3<f64> {
        let rel = p - self.apex();
        let t = self.semi_angle().tan();
        let cos_semi_sq = 1.0 / (1.0 + t * t);
        self.axis() * (2.0 * rel.dot(&self.axis())) - rel * (2.0 * cos_semi_sq)
    }
    fn work_extent(&self) -> f64 {
        10.0
    }
}

impl Implicit for Sphere {
    fn value(&self, p: Point3<f64>) -> f64 {
        (p - self.center()).norm_squared() - self.radius() * self.radius()
    }
    fn gradient(&self, p: Point3<f64>) -> Vector3<f64> {
        (p - self.center()) * 2.0
    }
    fn work_extent(&self) -> f64 {
        self.radius() * 4.0 + 10.0
    }
}

impl Implicit for Torus {
    fn value(&self, p: Point3<f64>) -> f64 {
        let rel = p - self.center();
        let z = self.z_dir();
        let axial = rel.dot(&z);
        let ring = rel - z * axial;
        let rho = ring.norm();
        (rho - self.major_radius()) * (rho - self.major_radius()) + axial * axial
            - self.minor_radius() * self.minor_radius()
    }
    fn gradient(&self, p: Point3<f64>) -> Vector3<f64> {
        let rel = p - self.center();
        let z = self.z_dir();
        let axial = rel.dot(&z);
        let ring = rel - z * axial;
        let rho = ring.norm();
        if rho <= 1e-12 {
            // On the axis: the ring term degenerates; the axial gradient
            // dominates and any radial direction serves. Use the x dir.
            let radial = self.x_dir() * (2.0 * (-self.major_radius()));
            return radial + z * (2.0 * axial);
        }
        ring * (2.0 * (rho - self.major_radius()) / rho) + z * (2.0 * axial)
    }
    fn work_extent(&self) -> f64 {
        (self.major_radius() + self.minor_radius()) * 2.0 + 10.0
    }
}

/// The implicit view of any analytic surface (the dispatch the marching
/// tier runs on).
pub fn implicit_of(kind: &ocad_geom::AnalyticSurface) -> Option<&'static dyn Implicit> {
    // The carriers live in the enum; each dispatch arm returns a wrapper
    // over a reference — the static lifetime comes from the caller pinning
    // the enum. Simpler contract: the marching tier takes the enum and
    // dispatches inline (see surface_surface::march_pair).
    let _ = kind;
    None
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    /// Every implicit form answers zero on its own surface and gradient
    /// points along the steepest constraint direction.
    #[test]
    fn forms_answer_zero_on_their_surfaces() {
        let plane = Plane::try_new(
            Point3::new(1.0, 2.0, 3.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let on_plane = Point3::new(5.0, -3.0, 3.0);
        assert!(plane.value(on_plane).abs() < 1e-12);
        let off = plane.value(Point3::new(5.0, -3.0, 7.0));
        assert!((off - 4.0).abs() < 1e-12);

        let cyl = Cylinder::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
        )
        .unwrap();
        assert!(cyl.value(Point3::new(2.0, 0.0, 5.0)).abs() < 1e-12);
        let g = cyl.gradient(Point3::new(2.0, 0.0, 5.0));
        assert!((g.x - 4.0).abs() < 1e-12 && g.z.abs() < 1e-12);

        let cone = Cone::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            0.4636476090008061, // atan(1/2): the ring r = 2 at height 4
        )
        .unwrap();
        let on_cone = Point3::new(2.0, 0.0, 4.0);
        assert!(cone.value(on_cone).abs() < 1e-12, "{}", cone.value(on_cone));

        let sphere = Sphere::try_new(
            Point3::new(1.0, 1.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            3.0,
        )
        .unwrap();
        let on_sphere = Point3::new(1.0, 1.0, 4.0);
        assert!(sphere.value(on_sphere).abs() < 1e-12);

        let torus = Torus::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            5.0,
            2.0,
        )
        .unwrap();
        let on_torus = Point3::new(7.0, 0.0, 0.0);
        assert!(
            torus.value(on_torus).abs() < 1e-12,
            "{}",
            torus.value(on_torus)
        );
        let on_tube = Point3::new(5.0, 0.0, 2.0);
        assert!(
            torus.value(on_tube).abs() < 1e-12,
            "{}",
            torus.value(on_tube)
        );
    }

    /// The cone apex is a degenerate point of the implicit form: the
    /// value vanishes and the gradient stays finite there (the reference
    /// quadric's apex pin — walkers pass through apex neighborhoods).
    #[test]
    fn cone_apex_value_and_gradient_stay_finite() {
        let cone = Cone::try_new(
            Point3::new(1.0, 2.0, 3.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            0.7,
        )
        .unwrap();
        let apex = cone.apex();
        assert!(cone.value(apex).abs() <= 1e-12, "{}", cone.value(apex));
        let g = cone.gradient(apex);
        assert!(g.iter().all(|c| c.is_finite()), "apex gradient {g:?}");
    }
}
