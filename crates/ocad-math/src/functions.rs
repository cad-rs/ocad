//! The evaluator traits of the extrema layer (the roles of the
//! reference's scalar-function, function-set and Hessian-function
//! abstractions). Evaluators return `Option`
//! where the reference used a `bool` plus out-parameters; vectors are
//! `nalgebra::DVector`, matrices `DMatrix`.

use nalgebra::{DMatrix, DVector};

/// A scalar function of one variable (the reference's same-named role).
pub trait ScalarFunction {
    /// The value at `x`; `None` where the reference reports failure.
    fn value(&mut self, x: f64) -> Option<f64>;
}

impl<F: FnMut(f64) -> Option<f64>> ScalarFunction for F {
    fn value(&mut self, x: f64) -> Option<f64> {
        self(x)
    }
}

/// A system of N equations in M unknowns (the reference's function set).
pub trait FunctionSet {
    /// The number of equations.
    fn n_equations(&self) -> usize;
    /// The number of unknowns.
    fn n_variables(&self) -> usize;
    /// The equation values at `x`.
    fn value(&self, x: &DVector<f64>) -> Option<DVector<f64>>;
}

/// A function set with its Jacobian (the reference's derivative-bearing set).
pub trait FunctionSetWithDerivatives: FunctionSet {
    /// The Jacobian: `derivatives[j][i]` is ∂Fⱼ/∂xᵢ (the OCCT `D(J,I)`
    /// layout).
    fn derivatives(&self, x: &DVector<f64>) -> Option<DMatrix<f64>>;

    /// Value and Jacobian in one call (`Values`).
    fn values(&self, x: &DVector<f64>) -> Option<(DVector<f64>, DMatrix<f64>)>;
}

/// A multivariate function with gradient and Hessian
/// (the reference's Hessian-bearing multivariate function).
pub trait FunctionWithHessian {
    /// The number of variables.
    fn n_variables(&self) -> usize;
    /// Value, gradient and Hessian in one call (`Values`).
    fn values_with_hessian(&self, x: &DVector<f64>) -> Option<(f64, DVector<f64>, DMatrix<f64>)>;
}
