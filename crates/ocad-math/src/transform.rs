//! Rigid and similarity transformations (K-06).
//!
//! A rotation plus a translation, optionally with a positive uniform scale,
//! applied to points and directions. Pure multiply-add on `f64`, so results
//! are bit-identical across targets (5.3).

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

    /// Composes two rigid transforms: the result applies `inner` first,
    /// then `self` (`p' = self(inner(p))`).
    pub fn compose(&self, inner: &Rigid3) -> Rigid3 {
        Rigid3 {
            rotation: self.rotation * inner.rotation,
            translation: self.translation + self.rotation * inner.translation,
        }
    }

    /// The inverse rigid transform: rotation transposed and translation
    /// negated in the rotated frame (`R = Rᵀ`, `t = -Rᵀt`).
    pub fn inverse(&self) -> Rigid3 {
        let rotation = self.rotation.transpose();
        Rigid3 {
            rotation,
            translation: -(rotation * self.translation),
        }
    }
}

/// Proper similarity transform `p' = t + s * R * p`: a rotation, a positive
/// uniform scale and a translation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Similarity3 {
    /// Rotation matrix (orthogonal, determinant +1 by contract).
    pub rotation: Matrix3<f64>,
    /// Positive uniform scale factor (finite by contract).
    pub scale: f64,
    /// Translation applied after scaling and rotation.
    pub translation: Vector3<f64>,
}

impl Similarity3 {
    /// The identity similarity: zero translation, identity rotation, scale 1.
    pub fn identity() -> Self {
        Self {
            rotation: Matrix3::identity(),
            scale: 1.0,
            translation: Vector3::zeros(),
        }
    }

    /// Builds a similarity from a rotation, translation and positive scale.
    pub fn new(rotation: Matrix3<f64>, translation: Vector3<f64>, scale: f64) -> Self {
        Self {
            rotation,
            scale,
            translation,
        }
    }

    /// Applies the similarity to a point.
    pub fn apply_point(&self, p: Point3<f64>) -> Point3<f64> {
        Point3::from(self.translation + self.rotation * (p.coords * self.scale))
    }

    /// Applies the linear part to a vector, including the uniform scale.
    pub fn apply_vector(&self, v: Vector3<f64>) -> Vector3<f64> {
        self.rotation * (v * self.scale)
    }

    /// Rotates a direction without scaling its length (phase, normals and
    /// other unit directions).
    pub fn apply_direction(&self, direction: Vector3<f64>) -> Vector3<f64> {
        self.rotation * direction
    }

    /// The rigid part (rotation and translation), discarding the scale.
    pub fn rigid_part(&self) -> Rigid3 {
        Rigid3 {
            rotation: self.rotation,
            translation: self.translation,
        }
    }

    /// Whether the scale is exactly one.
    pub fn is_rigid(&self) -> bool {
        self.scale == 1.0
    }

    /// Composes two similarities: the result applies `inner` first, then
    /// `self` (`p' = self(inner(p))`).
    pub fn compose(&self, inner: &Similarity3) -> Similarity3 {
        Similarity3 {
            rotation: self.rotation * inner.rotation,
            scale: self.scale * inner.scale,
            translation: self.translation + self.rotation * (inner.translation * self.scale),
        }
    }

    /// The inverse similarity when the scale is finite and non-zero:
    /// rotation transposed, scale inverted, translation `-Rᵀt / s`.
    pub fn inverse(&self) -> Option<Similarity3> {
        if !self.scale.is_finite() || self.scale == 0.0 {
            return None;
        }
        let rotation = self.rotation.transpose();
        let inv_scale = 1.0 / self.scale;
        Some(Similarity3 {
            rotation,
            scale: inv_scale,
            translation: -(rotation * self.translation) * inv_scale,
        })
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

    #[test]
    fn compose_applies_the_inner_transform_first() {
        let inner = Rigid3::new(
            rot_z(std::f64::consts::FRAC_PI_2),
            Vector3::new(1.0, 0.0, 0.0),
        );
        let outer = Rigid3::new(
            rot_z(std::f64::consts::FRAC_PI_2),
            Vector3::new(0.0, 2.0, 0.0),
        );
        let p = Point3::new(1.0, 0.0, 0.0);
        let composed = outer.compose(&inner);
        let expected = outer.apply_point(inner.apply_point(p));
        let got = composed.apply_point(p);
        assert!((got - expected).norm() < 1e-12);
    }

    #[test]
    fn inverse_undoes_a_composed_motion() {
        let t = Rigid3::new(rot_z(0.37), Vector3::new(2.0, -5.0, 1.5));
        let identity = t.compose(&t.inverse());
        let p = Point3::new(0.7, -1.3, 4.2);
        assert!((identity.apply_point(p) - p).norm() < 1e-12);
    }

    #[test]
    fn similarity_composes_scale_and_translation() {
        let inner = Similarity3::new(
            rot_z(std::f64::consts::FRAC_PI_2),
            Vector3::new(1.0, 0.0, 0.0),
            2.0,
        );
        let outer = Similarity3::new(Matrix3::identity(), Vector3::new(0.0, 3.0, 0.0), 4.0);
        let p = Point3::new(1.0, 0.0, 0.0);
        let composed = outer.compose(&inner);
        let expected = outer.apply_point(inner.apply_point(p));
        assert!((composed.apply_point(p) - expected).norm() < 1e-12);
        assert!((composed.scale - 8.0).abs() < 1e-12);
    }

    #[test]
    fn similarity_inverse_undoes_a_scaled_motion() {
        let t = Similarity3::new(rot_z(0.37), Vector3::new(2.0, -5.0, 1.5), 2.5);
        let inverse = t.inverse().expect("invertible scale");
        let p = Point3::new(0.7, -1.3, 4.2);
        assert!((t.apply_point(inverse.apply_point(p)) - p).norm() < 1e-12);
        assert!((inverse.apply_point(t.apply_point(p)) - p).norm() < 1e-12);
    }
}
