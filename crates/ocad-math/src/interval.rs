//! Closed intervals over `f64` with outward rounding.
//!
//! Implementation note: every endpoint is computed with the hardware's
//! round-to-nearest arithmetic and then widened by one `f64::next_down` /
//! `f64::next_up` step (TS-13). That guarantees containment without a
//! directed-rounding mode, at the cost of one ulp of slack per endpoint —
//! plenty for the certificate uses listed in docs/requirements.md 4.16.

use std::ops::{Add, Div, Mul, Neg, Sub};

/// A non-empty closed interval `[lo, hi]`, or the empty set.
///
/// The empty interval is represented as `lo = +inf, hi = -inf` so that
/// `PartialEq` distinguishes it from every non-empty interval and the
/// representation stays `Copy`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Interval {
    lo: f64,
    hi: f64,
}

impl Interval {
    /// Builds `[lo, hi]`. Returns an error when `lo > hi` or either bound is NaN.
    pub fn new(lo: f64, hi: f64) -> Result<Self, IntervalError> {
        if lo.is_nan() || hi.is_nan() {
            return Err(IntervalError::NaN);
        }
        if lo > hi {
            return Err(IntervalError::EmptyRange);
        }
        Ok(Self { lo, hi })
    }

    /// The interval that contains every point in `points`.
    pub fn hull(points: &[f64]) -> Result<Self, IntervalError> {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for &p in points {
            if p.is_nan() {
                return Err(IntervalError::NaN);
            }
            lo = lo.min(p);
            hi = hi.max(p);
        }
        Self::new(lo, hi)
    }

    /// The empty set.
    pub fn empty() -> Self {
        Self {
            lo: f64::INFINITY,
            hi: f64::NEG_INFINITY,
        }
    }

    /// True when this is the empty set.
    pub fn is_empty(&self) -> bool {
        self.lo > self.hi
    }

    /// Lower bound; meaningless when empty.
    pub fn lo(&self) -> f64 {
        self.lo
    }

    /// Upper bound; meaningless when empty.
    pub fn hi(&self) -> f64 {
        self.hi
    }

    /// True when `p` lies inside the interval.
    pub fn contains_point(&self, p: f64) -> bool {
        self.lo <= p && p <= self.hi
    }

    /// True when `other` is a subset of `self`.
    pub fn contains(&self, other: &Interval) -> bool {
        if other.is_empty() {
            return true;
        }
        if self.is_empty() {
            return false;
        }
        self.lo <= other.lo && other.hi <= self.hi
    }

    /// Midpoint, or `None` when empty or the midpoint overflows.
    pub fn mid(&self) -> Option<f64> {
        if self.is_empty() {
            return None;
        }
        // `lo + (hi - lo) / 2` avoids overflowing at extreme magnitudes.
        let mid = self.lo + (self.hi - self.lo) / 2.0;
        if mid.is_finite() { Some(mid) } else { None }
    }

    /// Widens one endpoint outward by one ulp, keeping the other bound.
    fn widen(mut self, left: bool) -> Self {
        if self.is_empty() {
            return self;
        }
        if left {
            self.lo = self.lo.next_down();
        } else {
            self.hi = self.hi.next_up();
        }
        self
    }

    fn binary_op(self, other: Interval, lo: f64, hi: f64) -> Self {
        if self.is_empty() || other.is_empty() {
            return Self::empty();
        }
        // Rounding-to-nearest may land inside the true range by at most half
        // an ulp; stepping outward once more than covers it.
        Self::new(lo, hi)
            .unwrap_or(Self::empty())
            .widen(true)
            .widen(false)
    }
}

/// Reasons an interval construction can fail.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntervalError {
    /// A bound was NaN.
    NaN,
    /// Lower bound exceeded upper bound.
    EmptyRange,
}

impl Add for Interval {
    type Output = Interval;
    fn add(self, other: Interval) -> Interval {
        self.binary_op(other, self.lo + other.lo, self.hi + other.hi)
    }
}

impl Sub for Interval {
    type Output = Interval;
    fn sub(self, other: Interval) -> Interval {
        self.binary_op(other, self.lo - other.hi, self.hi - other.lo)
    }
}

impl Neg for Interval {
    type Output = Interval;
    fn neg(self) -> Interval {
        if self.is_empty() {
            return Self::empty();
        }
        // Negation is exact: it swaps the bounds and flips signs.
        Self {
            lo: -self.hi,
            hi: -self.lo,
        }
    }
}

impl Mul for Interval {
    type Output = Interval;
    fn mul(self, other: Interval) -> Interval {
        if self.is_empty() || other.is_empty() {
            return Interval::empty();
        }
        // Any zero in `other` makes every product with zero exact, so the
        // four endpoint products still bound the true range.
        let candidates = [
            self.lo * other.lo,
            self.lo * other.hi,
            self.hi * other.lo,
            self.hi * other.hi,
        ];
        let lo = candidates.iter().cloned().fold(f64::INFINITY, f64::min);
        let hi = candidates.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        self.binary_op(other, lo, hi)
    }
}

impl Div for Interval {
    type Output = Interval;
    /// Division by an interval that contains zero is undefined on both sides
    /// of the pole, so the result is the empty set (not an error).
    fn div(self, other: Interval) -> Interval {
        if self.is_empty() || other.is_empty() || other.contains_point(0.0) {
            return Interval::empty();
        }
        let candidates = [
            self.lo / other.lo,
            self.lo / other.hi,
            self.hi / other.lo,
            self.hi / other.hi,
        ];
        let lo = candidates.iter().cloned().fold(f64::INFINITY, f64::min);
        let hi = candidates.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        self.binary_op(other, lo, hi)
    }
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]
mod tests {
    use super::*;

    fn interval(lo: f64, hi: f64) -> Interval {
        Interval::new(lo, hi).unwrap()
    }

    #[test]
    fn rejects_swapped_bounds() {
        assert_eq!(Interval::new(2.0, 1.0), Err(IntervalError::EmptyRange));
    }

    #[test]
    fn addition_contains_naive_sum() {
        // 0.1 + 0.2 != 0.3 in binary floats; the interval must still contain
        // the exact real sum's representative.
        let x = interval(0.1, 0.1);
        let y = interval(0.2, 0.2);
        let sum = x + y;
        assert!(sum.contains_point(0.3));
        assert!(sum.lo() <= 0.1 + 0.2 && sum.hi() >= 0.1 + 0.2);
    }

    #[test]
    fn subtraction_negates() {
        let x = interval(-1.0, 2.0);
        let y = interval(0.5, 3.0);
        let diff = x - y;
        assert!(diff.contains_point(-1.0 - 3.0));
        assert!(diff.contains_point(2.0 - 0.5));
        assert!(diff.lo() <= -4.0 && diff.hi() >= 1.5);
    }

    #[test]
    fn multiplication_over_sign_changes() {
        // x in [-2, 3], y in [-5, 4]: the attainable product range is
        // [-15 (3 * -5), 12 (3 * 4)] — note 15 is NOT attainable.
        let x = interval(-2.0, 3.0);
        let y = interval(-5.0, 4.0);
        let product = x * y;
        assert!(product.contains_point(-15.0));
        assert!(product.contains_point(12.0));
        assert!(!product.contains_point(15.0));
        assert!(product.lo() <= -15.0 && product.hi() >= 12.0);
    }

    #[test]
    fn division_by_zero_containing_is_empty() {
        let x = interval(1.0, 2.0);
        let y = interval(-1.0, 1.0);
        assert!((x / y).is_empty());
    }

    #[test]
    fn division_keeps_positive_quotients() {
        let x = interval(1.0, 4.0);
        let y = interval(2.0, 8.0);
        let q = x / y;
        assert!(q.contains_point(0.5));
        assert!(q.contains_point(2.0));
        assert!(q.lo() <= 1.0 / 8.0 && q.hi() >= 4.0 / 2.0);
    }

    #[test]
    fn hull_and_containment() {
        let h = Interval::hull(&[3.0, -1.0, 2.0]).unwrap();
        assert!(h.contains_point(-1.0) && h.contains_point(3.0));
        assert!(h.contains(&interval(0.0, 1.0)));
        assert!(!h.contains(&interval(-5.0, 1.0)));
    }

    #[test]
    fn empty_propagates_and_never_equals_a_point() {
        let e = Interval::empty();
        let x = interval(1.0, 2.0);
        assert!(e.is_empty());
        assert!((e + x).is_empty());
        assert_ne!(e, x);
        assert_eq!(e.mid(), None);
    }
}
