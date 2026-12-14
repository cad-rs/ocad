//! The kernel's precision scale: every tolerance and magnitude engines
//! compare against lives here, named once. The values follow the
//! reference's own precision namespace — the linear confusion for contact
//! and parallel verdicts, the angular bound for direction agreement, the
//! parameter confusion for parameter-scale comparisons — so ported
//! verdicts reproduce the reference's decision boundaries exactly
//! (docs/tech-selection.md §32).

/// The linear confusion: the distance bound for contact, touching, and
/// parallel-verdict comparisons.
pub const LINEAR: f64 = 1.0e-7;

/// The square of the linear confusion: the rounding-scale filter of
/// solution collections.
pub const SQUARE_LINEAR: f64 = LINEAR * LINEAR;

/// The angular bound: direction and normal agreement in radians.
pub const ANGULAR: f64 = 1.0e-12;

/// The parameter confusion: parameter-scale comparisons (pole guards,
/// collection windows in parameter space).
pub const PARAMETER: f64 = 1.0e-9;

/// The floating-point epsilon slack of window filters.
pub const REAL_EPSILON: f64 = f64::EPSILON;

/// The magnitude at which a domain end counts as unbounded (the corpus
/// trims carriers with ±1e100 to mean unbounded).
pub const INFINITE_BOUND: f64 = 1.0e100;

/// The snapping threshold under which a polynomial coefficient counts as
/// zero.
pub const SNAP: f64 = 1.0e-12;

/// The machine-epsilon-scale relative unit of a magnitude: the rounding
/// unit for radius-scale comparisons (the reference's own per-value
/// rounding unit).
pub fn eps_of(x: f64) -> f64 {
    f64::EPSILON * x.abs().max(1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eps_of_tracks_magnitude() {
        assert!((eps_of(100.0) - 100.0 * f64::EPSILON).abs() < 1e-18);
        assert_eq!(eps_of(0.0), f64::EPSILON);
        assert!((eps_of(-50.0) - 50.0 * f64::EPSILON).abs() < 1e-18);
    }

    #[test]
    fn square_linear_is_derived() {
        assert!((SQUARE_LINEAR - LINEAR * LINEAR).abs() < 1e-30);
    }
}
