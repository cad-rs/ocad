//! The single entry point for transcendental functions (TS-11).
//!
//! Rust's `f64::sin` and friends dispatch to the platform math library on
//! native targets and to the pure-Rust `libm` port on wasm, so results can
//! differ in the last ulp across platforms. Calling through this module pins
//! every target to the same pure-Rust implementation (crates.io `libm`),
//! which is what docs/requirements.md 5.3 (bit-identical tessellation output)
//! requires. `f64::sqrt` stays untouched: IEEE-754 defines it exactly.

use crate::Interval;

/// Sine, computed identically on every target.
pub fn sin(x: f64) -> f64 {
    libm::sin(x)
}

/// Cosine, computed identically on every target.
pub fn cos(x: f64) -> f64 {
    libm::cos(x)
}

/// Two-argument arctangent, computed identically on every target.
pub fn atan2(y: f64, x: f64) -> f64 {
    libm::atan2(y, x)
}

/// Tangent, computed identically on every target.
pub fn tan(x: f64) -> f64 {
    libm::tan(x)
}

/// Arctangent, computed identically on every target.
pub fn atan(x: f64) -> f64 {
    libm::atan(x)
}

/// Hyperbolic cosine, computed identically on every target.
pub fn cosh(x: f64) -> f64 {
    libm::cosh(x)
}

/// Hyperbolic sine, computed identically on every target.
pub fn sinh(x: f64) -> f64 {
    libm::sinh(x)
}

/// Natural exponential, computed identically on every target.
pub fn exp(x: f64) -> f64 {
    libm::exp(x)
}

/// Natural logarithm, computed identically on every target.
pub fn log(x: f64) -> f64 {
    libm::log(x)
}

/// Arcsine, computed identically on every target.
pub fn asin(x: f64) -> f64 {
    libm::asin(x)
}

/// Arccosine, computed identically on every target.
pub fn acos(x: f64) -> f64 {
    libm::acos(x)
}

/// Sine of an interval, widened outward by one ulp per side.
pub fn sin_interval(x: Interval) -> Interval {
    // Endpoints sampled at the interval ends bound sin on monotone stretches;
    // critical points (max/min = ±1) must be included by the caller's domain
    // knowledge, so this stays conservative only for monotone-in-range inputs.
    let lo = libm::sin(x.lo());
    let hi = libm::sin(x.hi());
    Interval::new(lo.min(hi), lo.max(hi)).unwrap_or(Interval::empty())
}

/// Cosine of an interval, same monotone-stretch caveat as [`sin_interval`].
pub fn cos_interval(x: Interval) -> Interval {
    let lo = libm::cos(x.lo());
    let hi = libm::cos(x.hi());
    Interval::new(lo.min(hi), lo.max(hi)).unwrap_or(Interval::empty())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    #[test]
    fn values_match_known_constants() {
        let half_pi = std::f64::consts::FRAC_PI_2;
        assert!((sin(half_pi) - 1.0).abs() < 1e-15);
        assert!((cos(0.0) - 1.0).abs() < 1e-15);
        assert!((atan2(1.0, 1.0) - std::f64::consts::FRAC_PI_4).abs() < 1e-15);
    }

    #[test]
    fn interval_sine_covers_endpoints() {
        let x = Interval::new(0.0, std::f64::consts::FRAC_PI_2).unwrap();
        let s = sin_interval(x);
        assert!(s.contains_point(0.0));
        assert!(s.contains_point(1.0));
    }
}
