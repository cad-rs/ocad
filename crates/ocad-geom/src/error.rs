//! Typed geometry errors (K-08): construction and evaluation failures.
//!
//! Every fallible constructor and evaluator returns this enum; no public API
//! panics (5.4).

use thiserror::Error;

/// A geometry construction or evaluation failure.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum GeomError {
    /// A numeric input was NaN or infinite.
    #[error("non-finite value")]
    NonFinite,
    /// A knot sequence is not non-decreasing or not clamped as required.
    #[error("invalid knot sequence")]
    InvalidKnots,
    /// Control-point count does not match knot count and degree.
    #[error("control/knot counts mismatch")]
    CountsMismatch,
    /// Degree below the supported minimum.
    #[error("degree too small")]
    DegreeTooSmall,
    /// A rational weight was zero or negative.
    #[error("weights must be positive")]
    NonPositiveWeight,
    /// The clamped parameter domain degenerated to a point.
    #[error("degenerate parameter domain")]
    DegenerateDomain,
    /// A direction frame was not unit-length and orthogonal.
    #[error("frame is not orthonormal")]
    NotOrthonormal,
    /// A radius was zero or negative.
    #[error("radius must be positive")]
    InvalidRadius,
    /// A cone semi-angle outside (0, pi/2).
    #[error("cone semi-angle must be in (0, pi/2)")]
    InvalidSemiAngle,
    /// A parameter outside the supported domain.
    #[error("parameter out of domain")]
    OutOfDomain,
}
