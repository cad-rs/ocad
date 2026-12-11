//! Filtered geometric predicates (G-06 in docs/requirements.md 4.16).
//!
//! Each predicate computes with `f64` first and returns `None` when the
//! floating-point result is within its a-priori error bound — the caller
//! must then fall back to exact arithmetic (TS-12). The fallback itself is
//! not in this module yet; it lands with the exact-arithmetic selection.

/// The sign of a strictly ordered quantity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sign {
    /// Strictly negative.
    Negative,
    /// Exactly zero (as far as the filter can decide).
    Zero,
    /// Strictly positive.
    Positive,
}

/// Error bound for `orient2d` in double precision: the standard constant
/// `3.33..e-16` (a fixed-point multiple of machine epsilon) times the
/// absolute term magnitudes covers all cancellation of the determinant.
const ORIENT2D_EPSILON: f64 = 3.3306690738754716e-16;

/// Orientation of the triangle `(a, b, c)` in the plane.
///
/// Returns `Some(Positive)` when `c` lies to the left of the directed line
/// `a -> b`, `Some(Negative)` when to the right, `Some(Zero)` when the
/// floating-point computation is provably exact (the error bound certifies
/// no cancellation), and `None` when the sign is uncertain and the caller
/// must re-run the determinant in exact arithmetic.
pub fn orient2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<Sign> {
    let acx = a[0] - c[0];
    let bcx = b[0] - c[0];
    let acy = a[1] - c[1];
    let bcy = b[1] - c[1];
    let det_left = acx * bcy;
    let det_right = acy * bcx;
    let det = det_left - det_right;

    let err_bound = ORIENT2D_EPSILON * (det_left.abs() + det_right.abs());
    if det.abs() > err_bound {
        return Some(sign_of(det));
    }
    // det == 0.0 certifies zero only when cancellation was impossible
    // (err_bound == 0); otherwise roundoff may have hidden a tiny determinant.
    if err_bound == 0.0 {
        return Some(sign_of(det));
    }
    None
}

fn sign_of(v: f64) -> Sign {
    if v > 0.0 {
        Sign::Positive
    } else if v < 0.0 {
        Sign::Negative
    } else {
        Sign::Zero
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    #[test]
    fn decides_clear_cases() {
        let a = [0.0, 0.0];
        let b = [1.0, 0.0];
        assert_eq!(orient2d(a, b, [0.5, 1.0]), Some(Sign::Positive));
        assert_eq!(orient2d(a, b, [0.5, -1.0]), Some(Sign::Negative));
    }

    #[test]
    fn defers_uncertain_zero_to_exact_fallback() {
        // The true determinant here is zero, but the a-priori bound is nonzero:
        // double precision alone cannot certify it, so the filter defers.
        let a = [0.0, 0.0];
        let b = [3.0, 3.0];
        assert_eq!(orient2d(a, b, [1.0, 1.0]), None);
    }

    #[test]
    fn certifies_zero_when_no_cancellation_is_possible() {
        // One triangle side is axis-aligned, so both products are exactly zero.
        let a = [0.0, 0.0];
        let b = [1.0, 0.0];
        assert_eq!(orient2d(a, b, [0.5, 0.0]), Some(Sign::Zero));
    }

    #[test]
    fn defers_near_degenerate_cases() {
        // 1e-200-scale coordinates make the determinant drown in cancellation:
        // the filter must report uncertainty instead of guessing a sign.
        let tiny = 1e-200;
        let a = [0.0, 0.0];
        let b = [1.0, tiny];
        let c = [2.0, 2.0 * tiny * (1.0 + f64::EPSILON)];
        assert_eq!(orient2d(a, b, c), None);
    }
}
