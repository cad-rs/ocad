//! Similarity and general affine body transforms (O-701, O-703).
//!
//! These signatures are the kernel-side API for the conformance adapter and
//! the SolidCraft backend adapter. Each call currently returns
//! [`TransformError::NotImplemented`] with the operation name until its
//! implementation lands; no transform silently returns the input body.

use nalgebra::{Matrix3, Vector3};
use ocad_brep::Body;
use ocad_math::{Similarity3, Tolerances};

/// Typed failures of the body transform operations.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum TransformError {
    /// The API exists but the implementation has not landed.
    #[error("{operation} is not implemented")]
    NotImplemented {
        /// Operation name as the operation catalogue and protocol use it.
        operation: &'static str,
    },
    /// The linear part is singular or not finite.
    #[error("the transform is singular or not finite")]
    Singular,
    /// A carrier has no exact form under this transform.
    #[error("a body carrier has no exact form under this transform")]
    UnsupportedCarrier,
}

/// Moves a body by a similarity: rotation, positive uniform scale and
/// translation.
///
/// API placeholder: returns [`TransformError::NotImplemented`] until the
/// similarity transform lands.
pub fn similarity_body(
    body: &Body,
    transform: &Similarity3,
    tolerances: &Tolerances,
) -> Result<Body, TransformError> {
    let _ = (body, transform, tolerances);
    Err(TransformError::NotImplemented {
        operation: "transform",
    })
}

/// Maps a body by `p -> linear * p + translation`, including stretches,
/// shears and mirrors.
///
/// API placeholder: returns [`TransformError::NotImplemented`] until the
/// general affine transform lands.
pub fn affine_body(
    body: &Body,
    linear: &Matrix3<f64>,
    translation: &Vector3<f64>,
    tolerances: &Tolerances,
) -> Result<Body, TransformError> {
    let _ = (body, linear, translation, tolerances);
    Err(TransformError::NotImplemented {
        operation: "affine",
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_box() -> Result<Body, String> {
        crate::prim::box_solid([0.0; 3], 10.0, 10.0, 10.0).map_err(|error| error.to_string())
    }

    #[test]
    fn transform_stubs_return_not_implemented() -> Result<(), String> {
        let body = sample_box()?;
        let tolerances = Tolerances::spike();
        assert!(matches!(
            similarity_body(&body, &Similarity3::identity(), &tolerances),
            Err(TransformError::NotImplemented {
                operation: "transform"
            })
        ));
        assert!(matches!(
            affine_body(&body, &Matrix3::identity(), &Vector3::zeros(), &tolerances),
            Err(TransformError::NotImplemented {
                operation: "affine"
            })
        ));
        Ok(())
    }
}
