//! Brent's golden-section/parabolic one-dimensional minimization (the
//! reference solver, Numerical Recipes brent): given a bracketing
//! triplet `(a, b, c)` with `f(b) < f(a), f(c)`, converge on the minimum.
//! The iteration, constants (`CGOLD`, `ZEPS` default) and the
//! `IsSolutionReached` test are the reference's verbatim; the API is
//! Rust-native (`Option` solution instead of a `Done` flag).
//! Provenance: docs/tech-selection.md.

use crate::functions::ScalarFunction;

const CGOLD: f64 = 0.3819660; // 0.5*(3 - sqrt(5))

/// A located minimum.
#[derive(Debug, Clone, Copy)]
pub struct BrentMinimumSolution {
    /// The location of the minimum (`Location`).
    pub location: f64,
    /// The function value there (`Minimum`).
    pub minimum: f64,
    /// Performed iteration count.
    pub iterations: usize,
}

/// The Brent minimizer state (the reference solver).
#[derive(Debug, Clone)]
pub struct BrentMinimum {
    tol_x: f64,
    eps_z: f64,
    max_iterations: usize,
    /// `Some(value)` when `f(b)` is already known (the reference's second
    /// constructor).
    known_fbx: Option<f64>,
}

impl BrentMinimum {
    /// The reference constructor `(TolX, NbIterations, ZEPS)`.
    pub fn new(tol_x: f64, max_iterations: usize, z_eps: f64) -> Self {
        BrentMinimum {
            tol_x,
            eps_z: z_eps,
            max_iterations,
            known_fbx: None,
        }
    }

    /// The common default `ZEPS` (the reference's two-argument constructor).
    pub fn with_default_zeps(tol_x: f64, max_iterations: usize) -> Self {
        // Reference default argument: ZEPS = 1.0e-12.
        Self::new(tol_x, max_iterations, 1.0e-12)
    }

    /// The reference's second constructor: `f(b)` is supplied up front.
    pub fn with_known_value(tol_x: f64, fbx: f64, max_iterations: usize, z_eps: f64) -> Self {
        BrentMinimum {
            known_fbx: Some(fbx),
            ..Self::new(tol_x, max_iterations, z_eps)
        }
    }

    /// `Perform(F, ax, bx, cx)` — minimize over the bracketing triplet
    /// `(ax, bx, cx)`; `None` when the iteration budget runs out or an
    /// evaluation fails.
    #[allow(clippy::many_single_char_names)]
    pub fn perform(
        &self,
        f: &mut dyn ScalarFunction,
        ax: f64,
        bx: f64,
        cx: f64,
    ) -> Option<BrentMinimumSolution> {
        // Reference defaults: NbIterations = 100, ZEPS = 1.0e-12 are carried
        // by the constructors, not Perform.
        let iter_max = self.max_iterations.max(1);
        let x_tol = self.tol_x;
        let eps_z = self.eps_z;

        let mut e = 0.0f64;
        let mut d = f64::MAX;

        let (mut a, mut b) = if ax < cx { (ax, cx) } else { (cx, ax) };
        let (mut v, mut w, mut x) = (bx, bx, bx);
        let mut fx = match self.known_fbx {
            Some(value) => value,
            None => f.value(x)?,
        };
        let (mut fv, mut fw) = (fx, fx);

        let mut iter = 0usize;
        let is_solution_reached = |x: f64, a: f64, b: f64| {
            let two_tol = 2.0 * (x_tol * x.abs() + eps_z);
            x <= two_tol + a && x >= b - two_tol
        };

        while iter < iter_max {
            iter += 1;
            let xm = 0.5 * (a + b);
            let tol1 = x_tol * x.abs() + eps_z;
            let tol2 = 2.0 * tol1;
            if is_solution_reached(x, a, b) {
                return Some(BrentMinimumSolution {
                    location: x,
                    minimum: fx,
                    iterations: iter,
                });
            }
            if e.abs() > tol1 {
                let r = (x - w) * (fx - fv);
                let mut q = (x - v) * (fx - fw);
                let mut p = (x - v) * q - (x - w) * r;
                q = 2.0 * (q - r);
                if q > 0.0 {
                    p = -p;
                }
                q = q.abs();
                let etemp = e;
                e = d;
                if p.abs() >= 0.5 * q * etemp || p <= q * (a - x) || p >= q * (b - x) {
                    e = if x >= xm { a - x } else { b - x };
                    d = CGOLD * e;
                } else {
                    d = p / q;
                    let u = x + d;
                    if u - a < tol2 || b - u < tol2 {
                        d = (xm - x).copysign(tol1);
                    }
                }
            } else {
                e = if x >= xm { a - x } else { b - x };
                d = CGOLD * e;
            }
            let u = if d.abs() >= tol1 {
                x + d
            } else {
                x + d.copysign(tol1)
            };
            let fu = f.value(u)?;
            if fu <= fx {
                if u >= x {
                    a = x;
                } else {
                    b = x;
                }
                v = w;
                w = x;
                x = u;
                fv = fw;
                fw = fx;
                fx = fu;
            } else {
                if u < x {
                    a = u;
                } else {
                    b = u;
                }
                if fu <= fw || w == x {
                    v = w;
                    w = u;
                    fv = fw;
                    fw = fu;
                } else if fu <= fv || v == x || v == w {
                    v = u;
                    fv = fu;
                }
            }
        }
        None
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::excessive_precision, clippy::float_cmp)]
mod tests {
    use super::*;

    /// The reference test's QuadraticFunction case: the values and
    /// tolerances are the reference test's.
    #[test]
    fn quadratic_minimum() {
        let mut f = |x: f64| Some((x - 2.0) * (x - 2.0) + 1.0);
        let sol = BrentMinimum::with_default_zeps(1.0e-10, 100)
            .perform(&mut f, 0.0, 1.5, 4.0)
            .unwrap();
        assert!((sol.location - 2.0).abs() < 1.0e-8, "{}", sol.location);
        assert!((sol.minimum - 1.0).abs() < 1.0e-10, "{}", sol.minimum);
        assert!(sol.iterations > 0);
    }

    #[test]
    fn quartic_flat_minimum() {
        let mut f = |x: f64| Some((x - 1.0).powi(4) + 2.0);
        let sol = BrentMinimum::with_default_zeps(1.0e-10, 100)
            .perform(&mut f, 0.0, 0.8, 2.0)
            .unwrap();
        assert!((sol.location - 1.0).abs() < 1.0e-4, "{}", sol.location);
        assert!((sol.minimum - 2.0).abs() < 1.0e-6, "{}", sol.minimum);
    }

    #[test]
    fn cosine_minimum_at_pi() {
        let mut f = |x: f64| Some(x.cos());
        let sol = BrentMinimum::with_default_zeps(1.0e-10, 100)
            .perform(&mut f, 2.5, 3.1, 4.0)
            .unwrap();
        assert!((sol.location - std::f64::consts::PI).abs() < 1.0e-8);
        assert!((sol.minimum - (-1.0)).abs() < 1.0e-10);
    }

    #[test]
    fn known_value_constructor() {
        let mut f = |x: f64| Some((x - 2.0) * (x - 2.0) + 1.0);
        let fbx = 1.25f64; // f(1.5)
        let sol = BrentMinimum::with_known_value(1.0e-10, fbx, 100, 1.0e-12)
            .perform(&mut f, 0.0, 1.5, 4.0)
            .unwrap();
        assert!((sol.location - 2.0).abs() < 1.0e-8);
    }

    /// Tight ZEPS sharpens the result (reference test: 1e-2 default vs
    /// 1e-8 tight).
    #[test]
    fn zeps_controls_accuracy() {
        let mut f = |x: f64| Some((x - 2.0) * (x - 2.0) + 1.0);
        let loose = BrentMinimum::with_default_zeps(1.0e-4, 100)
            .perform(&mut f, 0.0, 1.5, 4.0)
            .unwrap();
        assert!((loose.location - 2.0).abs() < 1.0e-2);
        let tight = BrentMinimum::with_default_zeps(1.0e-10, 100)
            .perform(&mut f, 0.0, 1.5, 4.0)
            .unwrap();
        assert!((tight.location - 2.0).abs() < 1.0e-8);
    }
}
