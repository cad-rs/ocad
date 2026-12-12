//! Damped Newton minimization with convexity control
//! (`math_NewtonMinimum.cxx`): eigenvalue check on the Hessian
//! (non-convexity shifted by `CTol + 0.1·|λmin|` when allowed), LU solve for
//! the step (`math_Gauss` here is nalgebra's LU), optional boundary
//! projection, step halving on evaluation failure and the ×0.4 backtracking.
//! Convergence needs two consecutive passes of `IsConverged` (step norm or
//! value change within `XTol`).

use crate::functions::MultiVarFunctionWithHessian;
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
    pub nb_iterations: usize,
}

/// The minimizer configuration (`math_NewtonMinimum` constructor +
/// `SetBoundary`).
#[derive(Debug, Clone)]
pub struct NewtonMinimum {
    tolerance: f64,
    nb_iterations: usize,
    convexity: f64,
    with_singularity: bool,
    bounds: Option<(DVector<f64>, DVector<f64>)>,
}

impl NewtonMinimum {
    /// `math_NewtonMinimum(F, Tolerance, NbIterations, Convexity,
    /// WithSingularity)` (the OCCT defaults: `NbIterations = 100`,
    /// `Convexity = 1.0`, `WithSingularity = false`).
    pub fn new(
        tolerance: f64,
        nb_iterations: usize,
        convexity: f64,
        with_singularity: bool,
    ) -> Self {
        NewtonMinimum {
            tolerance,
            nb_iterations,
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
        f: &mut dyn MultiVarFunctionWithHessian,
        starting_point: &DVector<f64>,
    ) -> Option<NewtonMinimumSolution> {
        let n = f.nb_variables();
        let mut precedent = starting_point.clone();
        let mut step = DVector::from_element(n, 10.0 * self.tolerance);
        let bounds = self.bounds.clone();

        let mut previous_minimum = 0.0;
        let mut the_minimum = 0.0;
        let mut nb_conv = 0usize;
        let mut nbiter = 0usize;
        let mut ok = true;

        while ok && nb_conv < 2 {
            nbiter += 1;

            // Position + convexity (L100-L142).
            let (v_precedent, gradient, mut hessian) = f.values_with_hessian(&precedent)?;
            if nbiter == 1 {
                previous_minimum = v_precedent;
                the_minimum = v_precedent;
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

            // Newton step via LU (the OCCT math_Gauss role, L146-L153).
            let lu = LU::new(DMatrix::from_fn(n, n, |r, c| hessian[(r, c)]));
            let solved = lu.solve(&gradient)?;
            if solved.iter().any(|v| !v.is_finite()) {
                // The OCCT math_Gauss reports failure on a singular matrix.
                return None;
            }
            for i in 0..n {
                step[i] = solved[i];
            }

            // Boundary projection (L155-L205).
            if let Some((left, right)) = &bounds {
                let mut a_mult = f64::MAX;
                for i in 0..n {
                    let abs_step = step[i].abs();
                    if abs_step < 1.0e-12 {
                        continue;
                    }
                    let following_i = precedent[i] - step[i];
                    if following_i < left[i] {
                        a_mult = a_mult.min((precedent[i] - left[i]).abs() / abs_step);
                    }
                    if following_i > right[i] {
                        a_mult = a_mult.min((precedent[i] - right[i]).abs() / abs_step);
                    }
                }
                if a_mult != f64::MAX {
                    if a_mult > 1.0e-9 {
                        step *= a_mult;
                    } else {
                        // Old point on the border, new point out: nullify
                        // the offending step coordinates (L190-L202).
                        for i in 0..n {
                            if ((precedent[i] - right[i]).abs() < 1.0e-9 && step[i] < 0.0)
                                || ((precedent[i] - left[i]).abs() < 1.0e-9 && step[i] > 0.0)
                            {
                                step[i] = 0.0;
                            }
                        }
                    }
                }
            }

            // Evaluation with halving on failure (L207-L219).
            let mut suivant = &precedent - &step;
            let mut has_problem = true;
            while has_problem {
                suivant = &precedent - &step;
                match f.values_with_hessian(&suivant) {
                    Some((value, _, _)) => {
                        the_minimum = value;
                        has_problem = false;
                    }
                    None => step /= 2.0,
                }
            }

            // Convergence: two consecutive passes (L221-L228).
            let step_norm = step.iter().map(|s| s * s).sum::<f64>().sqrt();
            let is_converged = step_norm <= self.tolerance
                || ((the_minimum - previous_minimum).abs()
                    <= self.tolerance * previous_minimum.abs());
            if is_converged {
                nb_conv += 1;
            } else {
                nb_conv = 0;
            }

            // Control and correction (L230-L260): backtrack by 0.4 until the
            // value stops rising, then accept only a non-increasing value.
            let mut v_iter = the_minimum;
            let mut n_reduction = 0usize;
            while v_iter > v_precedent && n_reduction < 10 {
                step *= 0.4;
                suivant = &precedent - &step;
                if let Some((value, _, _)) = f.values_with_hessian(&suivant) {
                    v_iter = value;
                }
                n_reduction += 1;
            }

            if v_iter <= v_precedent {
                precedent = suivant;
                previous_minimum = v_precedent;
                the_minimum = v_iter;
                ok = nbiter < self.nb_iterations;
            } else {
                // math_DirectionSearchError.
                return None;
            }
        }

        Some(NewtonMinimumSolution {
            location: precedent,
            minimum: the_minimum,
            nb_iterations: nbiter,
        })
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::*;

    /// OCCT GTests/math_NewtonMinimum_Test.cxx QuadraticBowlWithHessian:
    /// f = (x-1)² + 2(y-2)², Hessian [[2,0],[0,4]], minimum (1, 2).
    struct QuadraticBowl;
    impl MultiVarFunctionWithHessian for QuadraticBowl {
        fn nb_variables(&self) -> usize {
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

    /// GTest Quadratic3DWithHessian: minimum (1, 2, 3).
    struct Quadratic3D;
    impl MultiVarFunctionWithHessian for Quadratic3D {
        fn nb_variables(&self) -> usize {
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
