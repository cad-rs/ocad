//! Gauss-Legendre quadrature over the tabulated points: the symmetric-order
//! summation of the reference implementation plus its adaptive
//! interval-doubling overload. Provenance: docs/tech-selection.md.

use crate::functions::ScalarFunction;
use crate::gauss_points::{GAUSS_POINTS_MAX, gauss_points, gauss_weights};

/// One quadrature over `[lower, upper]` in the reference's scheme. Returns
/// `None` when an evaluation fails.
pub fn integrate_order(
    f: &mut dyn ScalarFunction,
    lower: f64,
    upper: f64,
    order: usize,
) -> Option<f64> {
    let order = order.min(GAUSS_POINTS_MAX);
    let gauss_p = gauss_points(order);
    let gauss_w = gauss_weights(order);

    // Change of variable to [lower, upper] with the reference's symmetry
    // split.
    let xm = 0.5 * (upper + lower);
    let xr = 0.5 * (upper - lower);
    let mut total = 0.0;

    let ind = order / 2;
    let ind1 = order.div_ceil(2);
    if ind1 > ind {
        // Odd order: the central node.
        total += f.value(xm)? * gauss_w[ind1 - 1];
    }
    for j in 0..ind {
        let dx = xr * gauss_p[j];
        let f1 = f.value(xm - dx)?;
        let f2 = f.value(xm + dx)?;
        total += gauss_w[j] * (f1 + f2);
    }
    Some(total * xr)
}

/// The reference's adaptive form `(F, L, U, Order, Tol)`:
/// double the interval count until the estimate stabilizes within `tol`.
pub fn integrate(
    f: &mut dyn ScalarFunction,
    lower: f64,
    upper: f64,
    order: usize,
    tol: f64,
) -> Option<f64> {
    let order = order.min(GAUSS_POINTS_MAX);
    let iter_max = 13usize;
    let mut len = integrate_order(f, lower, upper, order)?;
    let mut nb_intervals = 1usize;
    loop {
        let old_len = len;
        len = 0.0;
        nb_intervals *= 2;
        let du = (upper - lower) / nb_intervals as f64;
        for i in 0..nb_intervals {
            len += integrate_order(f, lower + i as f64 * du, lower + (i + 1) as f64 * du, order)?;
        }
        if (old_len - len).abs() <= tol || nb_intervals >= (1 << iter_max) {
            return Some(len);
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::float_cmp)]
mod tests {
    use super::*;

    #[test]
    fn polynomials_exact() {
        // x^4 over [-1, 1] = 2/5 with order 3 (5 points suffice for x^4).
        let mut f = |x: f64| Some(x.powi(4));
        let v = integrate_order(&mut f, -1.0, 1.0, 3).unwrap();
        assert!((v - 0.4).abs() < 1e-14, "{v}");

        // x^6 needs order 4 (an even order: the symmetric half sum has
        // no central node).
        let mut f = |x: f64| Some(x.powi(6));
        let v = integrate_order(&mut f, -1.0, 1.0, 4).unwrap();
        assert!((v - 2.0 / 7.0).abs() < 1e-13, "{v}");
        let mut constant = |_x: f64| Some(1.0);
        let v = integrate_order(&mut constant, 0.0, 55.0, 24).unwrap();
        assert!((v - 55.0).abs() < 1e-12, "{v}");
    }

    #[test]
    fn scaled_interval() {
        // (x-2)^2 over [0, 4] = 16/3.
        let mut f = |x: f64| Some((x - 2.0) * (x - 2.0));
        let v = integrate_order(&mut f, 0.0, 4.0, 2).unwrap();
        assert!((v - 16.0 / 3.0).abs() < 1e-13, "{v}");
    }

    #[test]
    fn adaptive_matches_high_order() {
        // sin over [0, pi]: the adaptive low-order form converges to 2.
        let mut f = |x: f64| Some(x.sin());
        let v = integrate(&mut f, 0.0, std::f64::consts::PI, 5, 1e-12).unwrap();
        assert!((v - 2.0).abs() < 1e-11, "{v}");
    }
}
