//! Direct root finding for real polynomials up to degree 4
//! (`math_DirectPolynomialRoots.cxx`): stable quadratic formula, Cardano's
//! cubic, and Ferrari's quartic with coefficient scaling plus a
//! Newton-Raphson refinement of every root.
//!
//! All real roots, unsorted; a constant polynomial "0 = 0" reports infinitely
//! many roots ([`DirectPolynomialRoots::infinite_roots`]).

use crate::deterministic::atan;

fn epsilon(value: f64) -> f64 {
    f64::EPSILON * value
}

/// Evaluates the polynomial at `x` by Horner's scheme
/// (`math_DirectPolynomialRoots.cxx` L64-L72). Coefficients run from the
/// highest degree down.
fn evaluate(poly: &[f64], x: f64) -> f64 {
    let mut result = poly[0];
    for &c in &poly[1..] {
        result = result * x + c;
    }
    result
}

/// Evaluates the polynomial and its derivative in one pass (L75-L89).
fn evaluate_with_derivative(poly: &[f64], x: f64) -> (f64, f64) {
    let mut value = poly[0] * x + poly[1];
    let mut derivative = poly[0];
    for &c in &poly[2..] {
        derivative = derivative * x + value;
        value = value * x + c;
    }
    (value, derivative)
}

/// Newton-Raphson refinement, kept only when it improved the residual
/// (L92-L120).
fn refine_root(poly: &[f64], guess: f64) -> f64 {
    let initial_value = evaluate(poly, guess);
    let mut solution = guess;
    let max_iterations = 10;
    for _ in 1..max_iterations {
        let (value, derivative) = evaluate_with_derivative(poly, solution);
        if derivative.abs() <= 1.0e-30 {
            break;
        }
        let delta = -value / derivative;
        if delta.abs() <= f64::EPSILON * solution.abs() {
            break;
        }
        solution += delta;
    }
    let value = evaluate(poly, solution);
    if value.abs() <= initial_value.abs() {
        solution
    } else {
        guess
    }
}

/// Base-2 exponent of `value` for coefficient scaling (L147-L158).
fn compute_base_exponent(value: f64) -> i32 {
    if value > 1.0 {
        (value.ln() * (1.0 / std::f64::consts::LN_2)) as i32
    } else if value < -1.0 {
        ((-value).ln() * (1.0 / std::f64::consts::LN_2)) as i32
    } else {
        0
    }
}

/// The `p < 0` cubic-discriminant path with the near-multiple-root clamp
/// (L196-L223).
fn compute_special_discriminant(beta: f64, gamma: f64, del: f64, a1: f64) -> f64 {
    let sigma = beta * gamma / 3.0 - 2.0 * beta * beta * beta / 27.0;
    let psi = gamma * gamma * (4.0 * gamma - beta * beta) / 27.0;

    let d1 = if sigma >= 0.0 {
        sigma + 2.0 * (-a1).sqrt()
    } else {
        sigma - 2.0 * (-a1).sqrt()
    };
    let d2 = psi / d1;

    if (del - d1).abs() >= 18.0 * f64::EPSILON * (del.abs() + d1.abs())
        && (del - d2).abs() >= 24.0 * f64::EPSILON * (del.abs() + d2.abs())
    {
        return (del - d1) * (del - d2) / 4.0;
    }
    0.0
}

/// Three-real-root cubic via the trigonometric (Viète) route (L226-L268).
#[allow(clippy::many_single_char_names)]
fn solve_cubic_three_real_roots(
    beta: f64,
    gamma: f64,
    del: f64,
    p: f64,
    q: f64,
    discr: f64,
    roots: &mut Vec<f64>,
) {
    if beta == 0.0 && q == 0.0 {
        roots.push((-p).sqrt());
        roots.push(-(-p).sqrt());
        roots.push(0.0);
        return;
    }
    let sb = if beta >= 0.0 { 1.0 } else { -1.0 };
    let omega = atan(0.5 * q / (-discr).sqrt());
    let sp3 = (-p / 3.0).sqrt();
    let y1 =
        -2.0 * sb * sp3 * crate::deterministic::cos(std::f64::consts::FRAC_PI_6 - sb * omega / 3.0);
    roots.push(-beta / 3.0 + y1);

    if beta * q <= 0.0 {
        roots.push(-beta / 3.0 + 2.0 * sp3 * crate::deterministic::sin(omega / 3.0));
    } else {
        let dbg = del - beta * gamma;
        let sdbg = if dbg >= 0.0 { 1.0 } else { -1.0 };
        let den1 = 8.0 * beta * beta / 9.0 - 4.0 * beta * y1 / 3.0 - 2.0 * q / y1;
        let den2 = 2.0 * y1 * y1 - q / y1;
        roots.push(dbg / den1 + sdbg * (-27.0 * discr).sqrt() / den2);
    }
    let _ = gamma;
    // Vieta's formula for the third root (OCCT theRoots[2] = -Del/R0/R1).
    let third = -del / (roots[0] * roots[1]);
    roots.push(third);
}

/// One-real-root cubic via Cardano (L271-L306).
fn solve_cubic_one_real_root(
    beta: f64,
    del: f64,
    p: f64,
    q: f64,
    discr: f64,
    roots: &mut Vec<f64>,
) {
    let mut u = discr.sqrt() + (q / 2.0).abs();
    u = if u >= 0.0 {
        libm::cbrt(u)
    } else {
        -libm::cbrt(-u)
    };

    let h = if p >= 0.0 {
        u * u + p / 3.0 + (p / u) * (p / u) / 9.0
    } else {
        u * q.abs() / (u * u - p / 3.0)
    };

    if beta * q >= 0.0 {
        if h.abs() <= f64::MIN_POSITIVE && q.abs() <= f64::MIN_POSITIVE {
            roots.push(-beta / 3.0 - u + p / (3.0 * u));
        } else {
            roots.push(-beta / 3.0 - q / h);
        }
    } else {
        roots.push(-del / (beta * beta / 9.0 + h - beta * q / (3.0 * h)));
    }
}

/// Multiple-root cubic (discriminant = 0), L309-L341.
fn solve_cubic_multiple_roots(
    beta: f64,
    gamma: f64,
    del: f64,
    p: f64,
    q: f64,
    roots: &mut Vec<f64>,
) {
    let sq = if q >= 0.0 { 1.0 } else { -1.0 };
    let sp3 = (-p / 3.0).sqrt();

    if beta * q <= 0.0 {
        let r = -beta / 3.0 + sq * sp3;
        roots.push(r);
        roots.push(r);
        if beta * q == 0.0 {
            roots.push(-beta / 3.0 - 2.0 * sq * sp3);
        } else {
            roots.push(-del / (roots[0] * roots[1]));
        }
    } else {
        roots.push(-gamma / (beta + 3.0 * sq * sp3));
        roots.push(roots[0]);
        roots.push(-beta / 3.0 - 2.0 * sq * sp3);
    }
}

/// Whether the quartic degenerates to its cubic part (L344-L393).
fn should_reduce_degree_quartic(a: f64, b: f64, c: f64, d: f64, e: f64) -> bool {
    if a.abs() <= 1.0e-30 {
        return true;
    }
    let mut max_coeff = 1.0e-30f64
        .max(b.abs())
        .max(c.abs())
        .max(d.abs())
        .max(e.abs());
    if max_coeff > 1.0e-30 {
        max_coeff = epsilon(100.0 * max_coeff);
    }
    if a.abs() <= max_coeff {
        let max_coeff_1000 = 1000.0 * max_coeff;
        let with_a = [b, c, d, e]
            .iter()
            .any(|&k| k.abs() > 1.0e-30 && k.abs() <= max_coeff_1000);
        return !with_a;
    }
    false
}

/// Ferrari's resolvent cubic, returning its largest root (L396-L428).
fn solve_ferrari_resolvent(a: f64, b: f64, c: f64, d: f64) -> Option<f64> {
    let r3 = -b;
    let s3 = a * c - 4.0 * d;
    let t3 = d * (4.0 * b - a * a) - c * c;

    let cubic = DirectPolynomialRoots::cubic(1.0, r3, s3, t3);
    if !cubic.is_done() {
        return None;
    }
    Some(
        cubic
            .roots()
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max),
    )
}

/// The two quadratic factors of the quartic after the resolvent root
/// (L445-L505): `(x² + p1·x + q1)·(x² + p2·x + q2)`.
#[allow(clippy::many_single_char_names)]
fn factor_quartic_via_ferrari(a: f64, b: f64, c: f64, d: f64, y0: f64) -> [f64; 4] {
    let discr = a * y0 * 0.5 - c;
    let sdiscr = if discr >= 0.0 { 1.0 } else { -1.0 };

    let mut p0 = a * a * 0.25 - b + y0;
    p0 = if p0 < 0.0 { 0.0 } else { p0.sqrt() };

    let mut q0 = y0 * y0 * 0.25 - d;
    if q0.abs() < 10.0 * f64::EPSILON || q0 < 0.0 {
        q0 = 0.0;
    } else {
        q0 = q0.sqrt();
    }

    let ademi = a * 0.5;
    let ydemi = y0 * 0.5;
    let sdiscr_q0 = sdiscr * q0;

    let eps = 100.0 * f64::EPSILON;
    let clean = |v: f64| if v.abs() <= eps { 0.0 } else { v };
    [
        clean(ademi + p0),
        clean(ydemi + sdiscr_q0),
        clean(ademi - p0),
        clean(ydemi - sdiscr_q0),
    ]
}

/// All real roots of `A·x⁴ + B·x³ + C·x² + D·x + E`, or of the lower-degree
/// tail when the leading coefficients vanish (the four `Solve` overloads of
/// `math_DirectPolynomialRoots.cxx` L556-L786, one entry point with degree
/// inferred from the slice length: 2 = linear, 3 = quadratic, 4 = cubic,
/// 5 = quartic).
#[derive(Debug, Clone)]
pub struct DirectPolynomialRoots {
    roots: Vec<f64>,
    done: bool,
    infinite: bool,
}

impl DirectPolynomialRoots {
    /// `A·x + B = 0`.
    pub fn linear(a: f64, b: f64) -> Self {
        let mut out = DirectPolynomialRoots {
            roots: Vec::new(),
            done: true,
            infinite: false,
        };
        out.solve_linear(a, b);
        out
    }

    /// `A·x² + B·x + C = 0`.
    pub fn quadratic(a: f64, b: f64, c: f64) -> Self {
        let mut out = DirectPolynomialRoots {
            roots: Vec::new(),
            done: true,
            infinite: false,
        };
        out.solve_quadratic(a, b, c);
        out
    }

    /// `A·x³ + B·x² + C·x + D = 0`.
    pub fn cubic(a: f64, b: f64, c: f64, d: f64) -> Self {
        let mut out = DirectPolynomialRoots {
            roots: Vec::new(),
            done: true,
            infinite: false,
        };
        out.solve_cubic(a, b, c, d);
        out
    }

    /// `A·x⁴ + B·x³ + C·x² + D·x + E = 0`.
    pub fn quartic(a: f64, b: f64, c: f64, d: f64, e: f64) -> Self {
        let mut out = DirectPolynomialRoots {
            roots: Vec::new(),
            done: true,
            infinite: false,
        };
        out.solve_quartic(a, b, c, d, e);
        out
    }

    /// Whether the solve ran to completion.
    pub fn is_done(&self) -> bool {
        self.done
    }

    /// `0 = 0`: every `x` is a root.
    pub fn infinite_roots(&self) -> bool {
        self.infinite
    }

    /// The real roots, unsorted (OCCT keeps the solver's emission order).
    pub fn roots(&self) -> &[f64] {
        &self.roots
    }

    /// OCCT `Value(i)` — the 1-based root read the callers use.
    pub fn value(&self, index: usize) -> f64 {
        self.roots[index - 1]
    }

    fn solve_linear(&mut self, a: f64, b: f64) {
        if a.abs() <= 1.0e-30 {
            if b.abs() <= 1.0e-30 {
                self.infinite = true;
                return;
            }
            self.roots.clear();
            return;
        }
        self.roots.push(-b / a);
    }

    fn solve_quadratic(&mut self, a: f64, b: f64, c: f64) {
        if a.abs() <= 1.0e-30 {
            self.solve_linear(b, c);
            return;
        }
        let p = b / a;
        let q = c / a;
        let eps_d = 3.0 * f64::EPSILON * (p * p + (4.0 * q).abs());
        let mut discrim = p * p - 4.0 * q;
        if discrim.abs() <= eps_d {
            discrim = 0.0;
        }
        if discrim < 0.0 {
            self.roots.clear();
        } else if discrim == 0.0 {
            let r = refine_root(&[1.0, p, q], -0.5 * p);
            self.roots = vec![r, r];
        } else {
            // Numerically stable formula: one root via the sign-matched sum,
            // the other via Vieta.
            let r0 = if p > 0.0 {
                -(p + discrim.sqrt()) / 2.0
            } else {
                -(p - discrim.sqrt()) / 2.0
            };
            let r0 = refine_root(&[1.0, p, q], r0);
            let r1 = refine_root(&[1.0, p, q], q / r0);
            self.roots = vec![r0, r1];
        }
    }

    #[allow(clippy::many_single_char_names)]
    fn solve_cubic(&mut self, a: f64, b: f64, c: f64, d: f64) {
        if a.abs() <= 1.0e-30 {
            self.solve_quadratic(b, c, d);
            return;
        }
        let beta = b / a;
        let gamma = c / a;
        let del = d / a;

        // Scale by the base-2 exponent to avoid overflow/underflow (L182-L192).
        let exp = compute_base_exponent(del) / 3;
        let scale = 2.0_f64.powi(exp);
        let scale2 = scale * scale;
        let sa = beta / scale;
        let sb = gamma / scale2;
        let sc = del / (scale2 * scale);

        // Depressed cubic t³ + p·t + q = 0.
        let p1 = sb;
        let p2 = -(sa * sa) / 3.0;
        let mut p = p1 + p2;
        let ep = 5.0 * f64::EPSILON * (p1.abs() + p2.abs());
        if p.abs() <= ep {
            p = 0.0;
        }
        let q1 = sc;
        let q2 = -sa * sb / 3.0;
        let q3 = 2.0 * (sa * sa * sa) / 27.0;
        let mut q = q1 + q2 + q3;
        let eq = 10.0 * f64::EPSILON * (q1.abs() + q2.abs() + q3.abs());
        if q.abs() <= eq {
            q = 0.0;
        }

        const OVERFLOW_LIMIT: f64 = 1.0e+80;
        if p.abs() > OVERFLOW_LIMIT {
            self.done = false;
            return;
        }

        let a1 = p * p * p / 27.0;
        let a2 = q * q / 4.0;
        let mut discr = a1 + a2;
        if p < 0.0 {
            discr = compute_special_discriminant(sa, sb, sc, a1);
        }

        let mut roots = Vec::new();
        if discr < 0.0 {
            solve_cubic_three_real_roots(sa, sb, sc, p, q, discr, &mut roots);
        } else if discr > 0.0 {
            solve_cubic_one_real_root(sa, sc, p, q, discr, &mut roots);
        } else {
            solve_cubic_multiple_roots(sa, sb, sc, p, q, &mut roots);
        }

        // Inverse scale + Newton refinement on the ORIGINAL coefficients.
        let poly = [a, b, c, d];
        self.roots = roots
            .into_iter()
            .map(|r| refine_root(&poly, r * scale))
            .collect();
    }

    #[allow(clippy::many_single_char_names)]
    fn solve_quartic(&mut self, a: f64, b: f64, c: f64, d: f64, e: f64) {
        if should_reduce_degree_quartic(a, b, c, d, e) {
            self.solve_cubic(b, c, d, e);
            return;
        }
        // Normalize by the leading coefficient (the five Solve args stay
        // intact for the final Newton refinement, OCCT L570-L573).
        let (na, nb, nc, nd) = (b / a, c / a, d / a, e / a);

        let exp = compute_base_exponent(nd) / 4;
        let scale = 2.0_f64.powi(exp);
        let scale2 = scale * scale;
        let sa = na / scale;
        let sb = nb / scale2;
        let sc = nc / (scale2 * scale);
        let sd = nd / (scale2 * scale2);

        let Some(y0) = solve_ferrari_resolvent(sa, sb, sc, sd) else {
            self.done = false;
            return;
        };
        let [p1, q1, p2, q2] = factor_quartic_via_ferrari(sa, sb, sc, sd, y0);

        let quad1 = DirectPolynomialRoots::quadratic(1.0, p1, q1);
        let quad2 = DirectPolynomialRoots::quadratic(1.0, p2, q2);
        if !quad1.is_done() || !quad2.is_done() {
            self.done = false;
            return;
        }
        let unscaled: Vec<f64> = quad1
            .roots()
            .iter()
            .chain(quad2.roots().iter())
            .map(|r| r * scale)
            .collect();
        let poly = [a, b, c, d, e];
        self.roots = unscaled
            .into_iter()
            .map(|r| refine_root(&poly, r))
            .collect();
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::float_cmp)]
mod tests {
    use super::*;

    #[test]
    fn quadratic_two_distinct_roots() {
        let r = DirectPolynomialRoots::quadratic(1.0, -3.0, 2.0);
        let mut roots = r.roots().to_vec();
        roots.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert!((roots[0] - 1.0).abs() < 1e-12);
        assert!((roots[1] - 2.0).abs() < 1e-12);
    }

    #[test]
    fn quadratic_no_real_roots() {
        let r = DirectPolynomialRoots::quadratic(1.0, 0.0, 1.0);
        assert!(r.roots().is_empty());
        assert!(r.is_done());
    }

    #[test]
    fn quadratic_double_root() {
        let r = DirectPolynomialRoots::quadratic(1.0, -2.0, 1.0);
        assert_eq!(r.roots().len(), 2);
        assert!((r.roots()[0] - 1.0).abs() < 1e-12);
        assert!((r.roots()[1] - 1.0).abs() < 1e-12);
    }

    #[test]
    fn cubic_three_real_roots() {
        // (x-1)(x-2)(x-3) = x³ - 6x² + 11x - 6
        let r = DirectPolynomialRoots::cubic(1.0, -6.0, 11.0, -6.0);
        let mut roots = r.roots().to_vec();
        roots.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (got, want) in roots.iter().zip([1.0, 2.0, 3.0]) {
            assert!((got - want).abs() < 1e-10, "{roots:?}");
        }
    }

    #[test]
    fn quartic_biquadratic() {
        // x⁴ - 5x² + 4 = (x²-1)(x²-4): roots ±1, ±2
        let r = DirectPolynomialRoots::quartic(1.0, 0.0, -5.0, 0.0, 4.0);
        let mut roots = r.roots().to_vec();
        roots.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (got, want) in roots.iter().zip([-2.0, -1.0, 1.0, 2.0]) {
            assert!((got - want).abs() < 1e-9, "{roots:?}");
        }
    }

    #[test]
    fn quartic_perfect_square() {
        // (x-2)⁴ expanded
        let r = DirectPolynomialRoots::quartic(1.0, -8.0, 24.0, -32.0, 16.0);
        assert!(!r.roots().is_empty(), "{:?}", r.roots());
        for got in r.roots() {
            assert!((got - 2.0).abs() < 1e-8, "{:?}", r.roots());
        }
    }

    #[test]
    fn linear_and_infinite() {
        let r = DirectPolynomialRoots::linear(2.0, -4.0);
        assert_eq!(r.roots(), [2.0]);
        let r = DirectPolynomialRoots::linear(0.0, 0.0);
        assert!(r.infinite_roots());
    }
}
