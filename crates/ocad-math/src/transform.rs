//! Rigid transformations (K-06, minimal slice).
//!
//! A rotation plus a translation, applied to points and directions. Pure
//! multiply-add on `f64`, so results are bit-identical across targets (5.3).

use nalgebra::{Matrix3, Point3, Vector3};

/// Rotation `R` plus translation `t`: `p' = t + R * p`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rigid3 {
    /// Rotation matrix (orthogonal, determinant +1 by contract).
    pub rotation: Matrix3<f64>,
    /// Translation applied after the rotation.
    pub translation: Vector3<f64>,
}

impl Rigid3 {
    /// The identity transform.
    pub fn identity() -> Self {
        Self {
            rotation: Matrix3::identity(),
            translation: Vector3::zeros(),
        }
    }

    /// Builds a transform from a rotation and a translation.
    pub fn new(rotation: Matrix3<f64>, translation: Vector3<f64>) -> Self {
        Self {
            rotation,
            translation,
        }
    }

    /// Applies the transform to a point.
    pub fn apply_point(&self, p: Point3<f64>) -> Point3<f64> {
        Point3::from(self.translation + self.rotation * p.coords)
    }

    /// Applies the rotation to a direction (no translation).
    pub fn apply_vector(&self, v: Vector3<f64>) -> Vector3<f64> {
        self.rotation * v
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::Vector3;

    fn rot_z(angle: f64) -> Matrix3<f64> {
        let (s, c) = (angle.sin(), angle.cos());
        Matrix3::new(c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)
    }

    #[test]
    fn identity_is_identity() {
        let t = Rigid3::identity();
        let p = Point3::new(1.0, 2.0, 3.0);
        assert_eq!(t.apply_point(p), p);
        let v = Vector3::new(3.0, -1.0, 0.5);
        assert_eq!(t.apply_vector(v), v);
    }

    #[test]
    fn quarter_turn_then_shift() {
        // +x direction becomes +y; the point (1,0,0) goes to (-2,3,0) after a
        // quarter turn about z followed by a translation of (-2,2,0).
        let t = Rigid3::new(
            rot_z(std::f64::consts::FRAC_PI_2),
            Vector3::new(-2.0, 2.0, 0.0),
        );
        let p = t.apply_point(Point3::new(1.0, 0.0, 0.0));
        assert!((p.x + 2.0).abs() < 1e-12 && (p.y - 3.0).abs() < 1e-12);
        let d = t.apply_vector(Vector3::new(1.0, 0.0, 0.0));
        assert!(d.x.abs() < 1e-12 && (d.y - 1.0).abs() < 1e-12);
    }
}
