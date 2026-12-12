//! The function abstractions of the extrema layer (`math_Function`,
//! `math_FunctionSetWithDerivatives`, `math_MultipleVarFunctionWithHessian`).
//! Rust-native: evaluators return `Option` (OCCT's `bool` + out-params),
//! vectors are `nalgebra::DVector`, matrices `DMatrix`.

use nalgebra::{DMatrix, DVector};

/// A scalar function of one variable (`math_Function`).
pub trait ScalarFunction {
    /// The value at `x`; `None` when the evaluation fails (OCCT `false`).
    fn value(&mut self, x: f64) -> Option<f64>;
}

impl<F: FnMut(f64) -> Option<f64>> ScalarFunction for F {
    fn value(&mut self, x: f64) -> Option<f64> {
        self(x)
    }
}

/// A system of N equations in M unknowns (`math_FunctionSet`).
pub trait FunctionSet {
    /// The number of equations (`NbEquations`).
    fn nb_equations(&self) -> usize;
    /// The number of unknowns (`NbVariables`).
    fn nb_variables(&self) -> usize;
    /// The equation values at `x`.
    fn value(&self, x: &DVector<f64>) -> Option<DVector<f64>>;
}

/// A function set with its Jacobian (`math_FunctionSetWithDerivatives`).
pub trait FunctionSetWithDerivatives: FunctionSet {
    /// The Jacobian: `derivatives[j][i]` is ∂Fⱼ/∂xᵢ (the OCCT `D(J,I)`
    /// layout).
    fn derivatives(&self, x: &DVector<f64>) -> Option<DMatrix<f64>>;

    /// Value and Jacobian in one call (`Values`).
    fn values(&self, x: &DVector<f64>) -> Option<(DVector<f64>, DMatrix<f64>)>;
}

/// A multivariate function with gradient and Hessian
/// (`math_MultipleVarFunctionWithHessian`).
pub trait MultiVarFunctionWithHessian {
    /// The number of variables.
    fn nb_variables(&self) -> usize;
    /// Value, gradient and Hessian in one call (`Values`).
    fn values_with_hessian(&self, x: &DVector<f64>) -> Option<(f64, DVector<f64>, DMatrix<f64>)>;
}
