//! Explicit tolerance values (TL-01..TL-03, first version).
//!
//! Operations never hard-code tolerance constants (rule 15): callers pass a
//! [`Tolerances`] value down through the algorithm stack. This is the default
//! scalar scheme only; the replaceable policy interface (TL-02) grows around
//! it when the first operation-specific needs appear (WP2.15).

/// The two scalar tolerances every geometric decision needs.
///
/// Values are absolute and expressed in model units (millimeters and
/// radians). Linear is the point-coincidence/parametric-distance bound;
/// angular bounds direction and tangent comparisons.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tolerances {
    /// Point coincidence / distance bound in model units.
    pub linear: f64,
    /// Direction and angle comparison bound in radians.
    pub angular: f64,
}

impl Tolerances {
    /// The M0 spike default: 1e-9 model units and 1e-12 radians, the
    /// magnitudes the survey (requirements 4.18) shows strict kernels use.
    pub const fn spike() -> Self {
        Self {
            linear: 1e-9,
            angular: 1e-12,
        }
    }

    /// Whether two distances agree within the linear tolerance.
    pub fn within(&self, a: f64, b: f64) -> bool {
        (a - b).abs() <= self.linear
    }

    /// Whether a measured distance counts as zero.
    pub fn is_zero(&self, distance: f64) -> bool {
        distance.abs() <= self.linear
    }

    /// Whether a cosine difference counts as parallel/tangent agreement.
    pub fn cos_within(&self, cos_a: f64, cos_b: f64) -> bool {
        (cos_a - cos_b).abs() <= self.angular
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    #[test]
    fn spike_defaults_are_strict() {
        let t = Tolerances::spike();
        assert!(t.is_zero(1e-10));
        assert!(!t.is_zero(1e-8));
        assert!(t.within(1.0, 1.0 + 1e-10));
        assert!(t.cos_within(1.0, 1.0));
        assert!(!t.cos_within(1.0, 0.5));
    }
}
