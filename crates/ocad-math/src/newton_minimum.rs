//! Damped Newton minimization with convexity control: eigenvalue check on
//! the Hessian (non-convexity shifted by `CTol + 0.1·|λmin|` when allowed),
//! LU solve for the step (the reference's dense Gauss solve is nalgebra's
//! LU here), optional boundary projection, step halving on evaluation
//! failure and the ×0.4 backtracking. Convergence needs two consecutive
//! passes of `IsConverged` (step norm or value change within `XTol`).
//! Provenance: docs/tech-selection.md.

use crate::functions::FunctionWithHessian;
use nalgebra::linalg::LU;
use nalgebra::{DMatrix, DVector};

/// A located minimum (`Location()`/`Minimum()`/`NbIterations()`).
#[derive(Debug, Clone)]
pub struct NewtonMinimumSolution {
    /// The minimizer.
    pub location: DVector<f64>,
    /// The function value there.
    pub minimum: f64,
    /// Performed iteration count.
    pub iterations: usize,
}

/// The minimizer configuration (the reference solver's constructor +
/// `SetBoundary`).
#[derive(Debug, Clone)]
pub struct NewtonMinimum {
    tolerance: f64,
    max_iterations: usize,
    convexity: f64,
    with_singularity: bool,
    bounds: Option<(DVector<f64>, DVector<f64>)>,
}

impl NewtonMinimum {
    /// Mirrors the reference solver's constructor `(F, Tolerance,
    /// NbIterations, Convexity, WithSingularity)` (the reference defaults:
    /// `NbIterations = 100`, `Convexity = 1.0`, `WithSingularity = false`).
    pub fn new(
        tolerance: f64,
        max_iterations: usize,
        convexity: f64,
        with_singularity: bool,
    ) -> Self {
        NewtonMinimum {
            tolerance,
            max_iterations,
            convexity,
            with_singularity,
            bounds: None,
        }
    }

    /// `SetBoundary` — conditional optimization bounds.
    pub fn set_boundary(&mut self, left: DVector<f64>, right: DVector<f64>) {
        self.bounds = Some((left, right));
    }

    /// `Perform(F, StartingPoint)`; `None` on function/linear-solve failure,
    /// exhausted iterations without convergence, or non-convexity without
    /// the singularity treatment.
    pub fn perform(
        &self,
        f: &mut dyn FunctionWithHessian,
        starting_point: &DVector<f64>,
    ) -> Option<NewtonMinimumSolution> {
        let n = f.n_variables();
        let mut current = starting_point.clone();
        let mut step = DVector::from_element(n, 10.0 * self.tolerance);
        let bounds = self.bounds.clone();

        let mut previous_minimum = 0.0;
        let mut candidate_value = 0.0;
        let mut converged_passes = 0usize;
        let mut iteration = 0usize;
        let mut within_budget = true;

        // The condition re-checks AFTER the correction block, so the
        // reported minimum is the backtracked value of the last pass (the
        // reference's `while (ok && nbConv < 2)`).
        while within_budget && converged_passes < 2 {
            iteration += 1;

            // Position + convexity.
            let (current_value, gradient, mut hessian) = f.values_with_hessian(&current)?;
            if iteration == 1 {
                previous_minimum = current_value;
            }

            let eigen = DMatrix::from_fn(n, n, |r, c| hessian[(r, c)]).symmetric_eigen();
            let min_eigen_value = eigen.eigenvalues.min();
            if min_eigen_value < self.convexity {
                if self.with_singularity && min_eigen_value.abs() > self.convexity {
                    let delta = self.convexity + 0.1 * min_eigen_value.abs() - min_eigen_value;
                    for i in 0..n {
                        hessian[(i, i)] += delta;
                    }
                } else {
                    return None;
                }
            }

            // Newton step via LU (the reference's dense Gauss solve role).
            let lu = LU::new(DMatrix::from_fn(n, n, |r, c| hessian[(r, c)]));
            let solved = lu.solve(&gradient)?;
            if solved.iter().any(|v| !v.is_finite()) {
                // The reference's Gauss solve reports failure on a singular
                // matrix.
                return None;
            }
            for i in 0..n {
                step[i] = solved[i];
            }

            // Boundary projection.
            if let Some((left, right)) = &bounds {
                let mut clamp_factor = f64::MAX;
                for i in 0..n {
                    let abs_step = step[i].abs();
                    if abs_step < 1.0e-12 {
                        continue;
                    }
                    let following_i = current[i] - step[i];
                    if following_i < left[i] {
                        clamp_factor = clamp_factor.min((current[i] - left[i]).abs() / abs_step);
                    }
                    if following_i > right[i] {
                        clamp_factor = clamp_factor.min((current[i] - right[i]).abs() / abs_step);
                    }
                }
                if clamp_factor != f64::MAX {
                    if clamp_factor > 1.0e-9 {
                        step *= clamp_factor;
                    } else {
                        // Old point on the border, new point out: nullify
                        // the offending step coordinates.
                        for i in 0..n {
                            if ((current[i] - right[i]).abs() < 1.0e-9 && step[i] < 0.0)
                                || ((current[i] - left[i]).abs() < 1.0e-9 && step[i] > 0.0)
                            {
                                step[i] = 0.0;
                            }
                        }
                    }
                }
            }

            // Evaluation with halving on failure.
            let mut candidate;
            loop {
                candidate = &current - &step;
                match f.values_with_hessian(&candidate) {
                    Some((value, _, _)) => {
                        candidate_value = value;
                        break;
                    }
                    None => step /= 2.0,
                }
            }

            // Convergence: two consecutive passes.
            let step_norm = step.iter().map(|s| s * s).sum::<f64>().sqrt();
            let is_converged = step_norm <= self.tolerance
                || ((candidate_value - previous_minimum).abs()
                    <= self.tolerance * previous_minimum.abs());
            if is_converged {
                converged_passes += 1;
            } else {
                converged_passes = 0;
            }
            if converged_passes >= 2 {
                break;
            }

            // Control and correction: backtrack by 0.4 until the value
            // stops rising, then accept only a non-increasing value.
            let mut v_iter = candidate_value;
            let mut backtracks = 0usize;
            while v_iter > current_value && backtracks < 10 {
                step *= 0.4;
                candidate = &current - &step;
                if let Some((value, _, _)) = f.values_with_hessian(&candidate) {
                    v_iter = value;
                }
                backtracks += 1;
            }

            if v_iter <= current_value {
                current = candidate;
                previous_minimum = current_value;
                candidate_value = v_iter;
                within_budget = iteration < self.max_iterations;
            } else {
                // The value still rises after the backtracks (the
                // reference's direction-search error status).
                return None;
            }
        }

        Some(NewtonMinimumSolution {
            location: current,
            minimum: candidate_value,
            iterations: iteration,
        })
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::*;

    /// The reference test's QuadraticBowlWithHessian case:
    /// f = (x-1)² + 2(y-2)², Hessian [[2,0],[0,4]], minimum (1, 2).
    struct QuadraticBowl;
    impl FunctionWithHessian for QuadraticBowl {
        fn n_variables(&self) -> usize {
            2
        }
        fn values_with_hessian(
            &self,
            x: &DVector<f64>,
        ) -> Option<(f64, DVector<f64>, DMatrix<f64>)> {
            let f = (x[0] - 1.0).powi(2) + 2.0 * (x[1] - 2.0).powi(2);
            let g = DVector::from_vec(vec![2.0 * (x[0] - 1.0), 4.0 * (x[1] - 2.0)]);
            let h = DMatrix::from_row_slice(2, 2, &[2.0, 0.0, 0.0, 4.0]);
            Some((f, g, h))
        }
    }

    #[test]
    fn quadratic_bowl() {
        let solver = NewtonMinimum::new(1.0e-8, 100, 1.0, true);
        let start = DVector::from_vec(vec![0.0, 0.0]);
        let sol = solver.perform(&mut QuadraticBowl, &start).unwrap();
        assert!((sol.location[0] - 1.0).abs() < 1.0e-8, "{}", sol.location);
        assert!((sol.location[1] - 2.0).abs() < 1.0e-8, "{}", sol.location);
        assert!(sol.minimum.abs() < 1.0e-12, "{}", sol.minimum);
    }

    /// The reference test's Quadratic3DWithHessian case: minimum (1, 2, 3).
    struct Quadratic3D;
    impl FunctionWithHessian for Quadratic3D {
        fn n_variables(&self) -> usize {
            3
        }
        fn values_with_hessian(
            &self,
            x: &DVector<f64>,
        ) -> Option<(f64, DVector<f64>, DMatrix<f64>)> {
            let f = (x[0] - 1.0).powi(2) + 2.0 * (x[1] - 2.0).powi(2) + 3.0 * (x[2] - 3.0).powi(2);
            let g = DVector::from_vec(vec![
                2.0 * (x[0] - 1.0),
                4.0 * (x[1] - 2.0),
                6.0 * (x[2] - 3.0),
            ]);
            let h = DMatrix::from_row_slice(3, 3, &[2.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 6.0]);
            Some((f, g, h))
        }
    }

    #[test]
    fn quadratic_3d() {
        let solver = NewtonMinimum::new(1.0e-8, 100, 1.0, true);
        let start = DVector::from_vec(vec![0.0, 0.0, 0.0]);
        let sol = solver.perform(&mut Quadratic3D, &start).unwrap();
        assert!((sol.location[0] - 1.0).abs() < 1.0e-8);
        assert!((sol.location[1] - 2.0).abs() < 1.0e-8);
        assert!((sol.location[2] - 3.0).abs() < 1.0e-8);
    }
}
