//! The line-search Newton root finder for function systems
//! (`math_FunctionSetRoot.cxx`): a Newton/SVD direction with quarter-domain
//! step clamping, boundary trimming, lambda growth descent, quadratic and
//! Brent minimization along the direction, and the OCCT stop tests (the
//! `Save[]` quasi-quadratic acceleration included). Linear algebra is
//! nalgebra's LU/SVD in place of `math_Gauss`/`math_SVD`/
//! `math_GaussLeastSquare`.

use nalgebra::{DMatrix, DVector, SVD};

use crate::brent_minimum::BrentMinimum;
use crate::functions::{FunctionSetWithDerivatives, ScalarFunction};

const EPS_SQRT: f64 = 1.0e-16;
const EPS: f64 = 1.0e-32;
const EPS2: f64 = 1.0e-64;
const PROGRES: f64 = 0.005;

/// The evaluation payload of [`FunctionSetRoot::perform`]'s `eval` helper:
/// (values, jacobian, gradient, 0.5·‖F‖², ‖∇(0.5·‖F‖²)‖²).
type EvalOut = (DVector<f64>, DMatrix<f64>, DVector<f64>, f64, f64);

/// A found root (`Root()` + the last equation values).
#[derive(Debug, Clone)]
pub struct FunctionSetRootSolution {
    /// The root vector.
    pub root: DVector<f64>,
    /// The equation values at the root.
    pub value: DVector<f64>,
    /// Performed iteration count.
    pub nb_iterations: usize,
}

/// The line evaluator `x -> 0.5·‖F(P0 + x·Dir)‖²` (`MyDirFunction`).
struct LineFunction<'a> {
    f: &'a dyn FunctionSetWithDerivatives,
    p0: DVector<f64>,
    dir: DVector<f64>,
}

impl ScalarFunction for LineFunction<'_> {
    fn value(&mut self, x: f64) -> Option<f64> {
        let p = &self.p0 + x * &self.dir;
        let fv = self.f.value(&p)?;
        let half_norm = 0.5 * fv.iter().map(|v| v * v).sum::<f64>();
        Some(half_norm)
    }
}

/// The `SearchDirection` helper (L451-L536): Newton via LU (square), SVD
/// (overdetermined or singular), least squares (underdetermined), the
/// quarter-domain clamp, and the gradient fallback.
#[allow(clippy::too_many_arguments)]
fn search_direction(
    df: &DMatrix<f64>,
    gh: &DVector<f64>,
    ff: &DVector<f64>,
    inv_length_max: &DVector<f64>,
) -> (DVector<f64>, f64, bool) {
    let n_eq = df.nrows();
    let n_inc = df.ncols();
    let mut change_direction = false;
    let mut direction = match n_inc.cmp(&n_eq) {
        std::cmp::Ordering::Equal => {
            let a = DMatrix::from_fn(n_eq, n_inc, |r, c| df[(r, c)]);
            let b = -ff;
            match a.clone().lu().solve(&b) {
                Some(x) => x,
                None => {
                    // Singular: forget the degenerate directions via SVD.
                    let svd = SVD::new(a, true, true);
                    match svd.solve(&b, 1.0e-9).ok() {
                        Some(x) => x,
                        None => {
                            change_direction = true;
                            DVector::zeros(n_inc)
                        }
                    }
                }
            }
        }
        std::cmp::Ordering::Greater => {
            let svd = SVD::new(DMatrix::from_fn(n_eq, n_inc, |r, c| df[(r, c)]), true, true);
            match svd.solve(&-ff, 1.0e-9).ok() {
                Some(x) => x,
                None => {
                    change_direction = true;
                    DVector::zeros(n_inc)
                }
            }
        }
        std::cmp::Ordering::Less => {
            // math_GaussLeastSquare: the min-norm least squares.
            let svd = SVD::new(DMatrix::from_fn(n_eq, n_inc, |r, c| df[(r, c)]), true, true);
            match svd.solve(&-ff, 1.0e-9).ok() {
                Some(x) => x,
                None => {
                    change_direction = true;
                    DVector::zeros(n_inc)
                }
            }
        }
    };

    // Block the over-long steps to a quarter of the domain (L496-L508).
    let ratio = direction
        .iter()
        .zip(inv_length_max.iter())
        .map(|(d, inv)| (d * inv).abs())
        .fold(0.0f64, f64::max);
    if ratio > 1.0 {
        direction /= ratio;
    }

    let mut dy = direction.dot(gh);
    if dy >= -EPS {
        // Newton does not descend: take the gradient.
        change_direction = true;
    }
    if change_direction {
        direction = -gh;
        dy = -gh.iter().map(|g| g * g).sum::<f64>();
    }
    (direction, dy, change_direction)
}

/// The boundary-constrained `SearchDirection` (L539-L620): solve the
/// sub-problem over the free coordinates, zero the constrained ones.
fn search_direction_constrained(
    df: &DMatrix<f64>,
    gh: &DVector<f64>,
    ff: &DVector<f64>,
    constraints: &DVector<f64>,
    inv_length_max: &DVector<f64>,
) -> (DVector<f64>, f64, bool) {
    let n_inc = df.ncols();
    let n_eq = df.nrows();
    let n_free = constraints.iter().filter(|c| **c == 0.0).count();
    if n_free == n_inc {
        return search_direction(df, gh, ff, inv_length_max);
    }
    if n_free == 0 {
        return (DVector::zeros(n_inc), 0.0, false);
    }
    // Sub-problem over the free coordinates.
    let mut free_idx = Vec::with_capacity(n_free);
    for i in 0..n_inc {
        if constraints[i] == 0.0 {
            free_idx.push(i);
        }
    }
    let mut df2 = DMatrix::zeros(n_eq, n_free);
    let mut my_gh = DVector::zeros(n_free);
    let mut my_inv = DVector::zeros(n_free);
    for (k, &i) in free_idx.iter().enumerate() {
        my_gh[k] = gh[i];
        my_inv[k] = inv_length_max[i];
        for j in 0..n_eq {
            df2[(j, k)] = df[(j, i)];
        }
    }
    let (my_dir, dy, changed) = search_direction(&df2, &my_gh, ff, &my_inv);
    let mut direction = DVector::zeros(n_inc);
    for (k, &i) in free_idx.iter().enumerate() {
        direction[i] = if changed { -gh[i] } else { my_dir[k] };
    }
    (direction, dy, changed)
}

/// `MinimizeDirection` (the 3-point form, L201-L258): Brent over
/// `[P1, P2]` along `P1 - P0`.
fn minimize_direction_3p(
    f: &dyn FunctionSetWithDerivatives,
    p0: &DVector<f64>,
    p1: &DVector<f64>,
    p2: &DVector<f64>,
    f1: f64,
    delta: &mut DVector<f64>,
    tol: &DVector<f64>,
) -> bool {
    let mut tol1d = 2.1f64;
    for i in 0..delta.len() {
        let invnorme = delta[i].abs();
        if invnorme > 1.0e-16 {
            tol1d = tol1d.min(tol[i] / invnorme);
        }
    }
    if tol1d > 1.9 {
        return false;
    }
    tol1d /= 3.0;

    *delta = p1 - p0;
    let invnorme = delta.iter().map(|d| d * d).sum::<f64>().sqrt();
    if invnorme <= 1.0e-16 {
        return false;
    }
    let dir = delta.clone() / invnorme;

    let mut line = LineFunction {
        f,
        p0: p1.clone(),
        dir: dir.clone(),
    };
    let cx = (p2 - p1).iter().map(|d| d * d).sum::<f64>().sqrt() / invnorme;
    if cx < 1.0e-2 {
        return false;
    }

    let sol = BrentMinimum::new(tol1d, 100, tol1d).perform(&mut line, -1.0, 0.0, cx);
    match sol {
        Some(sol) if sol.minimum < f1 => {
            *delta *= sol.location;
            true
        }
        _ => false,
    }
}

/// `MinimizeDirection` (the 2-point + derivative form, L263-L437): quadratic
/// interpolation first, Brent continuation when it does not progress.
#[allow(clippy::too_many_arguments)]
fn minimize_direction_2p(
    f: &dyn FunctionSetWithDerivatives,
    p: &DVector<f64>,
    dir: &DVector<f64>,
    p_value: f64,
    p_dir_value: f64,
    gradient: &DVector<f64>,
    d_gradient: &DVector<f64>,
    tol: &DVector<f64>,
) -> Option<f64> {
    if !p_value.is_finite() || !p_dir_value.is_finite() {
        return None;
    }
    let mut tol1d = 1.1f64;
    for i in 0..tol.len() {
        let absdir = dir[i].abs();
        if absdir > 1.0e-20 {
            tol1d = tol1d.min(tol[i] / absdir);
        }
    }
    if tol1d > 0.9 {
        return None;
    }

    // Quadratic interpolation (cuvette, linear, or quadratic cases).
    let df1 = gradient.dot(dir);
    let df2 = d_gradient.dot(dir);
    let mut tsol;
    if df1 < -1.0e-20 && df2 > 1.0e-20 {
        tsol = -df1 / (df2 - df1);
    } else {
        let cx = p_value;
        let bx = df1;
        let ax = p_dir_value - (bx + cx);
        if ax.abs() <= 1.0e-20 {
            tsol = if bx.abs() >= 1.0e-20 { -cx / bx } else { 0.0 };
        } else {
            let delta = bx * bx - 4.0 * ax * cx;
            if delta > 1.0e-9 {
                let delta = delta.sqrt();
                tsol = -(bx + delta);
                let tsolbis = delta - bx;
                if tsolbis.abs() < tsol.abs() {
                    tsol = tsolbis;
                }
                tsol /= 2.0 * ax;
            } else {
                tsol = -(0.5 * bx) / ax;
            }
        }
    }
    if tsol.abs() >= 1.0 {
        return None;
    }

    let mut line = LineFunction {
        f,
        p0: p.clone(),
        dir: dir.clone(),
    };
    let mut good = false;
    let fsol = line.value(tsol).unwrap_or(f64::INFINITY);
    if fsol < p_value {
        good = true;
    }

    // Continuation when the interpolation did not progress enough.
    if fsol > 0.2 * p_value && tol1d < 0.5 {
        let (ax, bx, cx) = if tsol < 0.0 {
            (tsol, 0.0, 1.0)
        } else {
            (0.0, tsol, 1.0)
        };
        let solver = BrentMinimum::new(tol1d, 100, tol1d);
        if let Some(sol) = solver.perform(&mut line, ax, bx, cx) {
            if sol.minimum <= fsol {
                tsol = sol.location;
                good = true;
                if gradient.iter().map(|g| g * g).sum::<f64>() > 1.0 / 1.0e-14
                    && tsol > ax
                    && tsol < cx
                {
                    // The objective changes too fast: split the interval.
                    if let Some(s) = solver.perform(&mut line, ax, (ax + tsol) / 2.0, tsol) {
                        if s.minimum <= sol.minimum {
                            tsol = s.location;
                        }
                    }
                    if let Some(s) = solver.perform(&mut line, tsol, (cx + tsol) / 2.0, cx) {
                        if s.minimum <= sol.minimum {
                            tsol = s.location;
                            good = true;
                        }
                    }
                }
            }
        }
    }
    let _ = fsol;
    if good { Some(tsol * 1.0) } else { None }
}

/// The `Bounds` trimming (L550-L632): clamp `sol` into the domain, tracking
/// which coordinates hit a boundary (`constraints`) and the shrinking ratio.
#[allow(clippy::too_many_arguments)]
fn bounds_trim(
    inf_bound: &DVector<f64>,
    sup_bound: &DVector<f64>,
    tol: &DVector<f64>,
    sol: &mut DVector<f64>,
    sol_save: &DVector<f64>,
    constraints: &mut DVector<f64>,
    delta: &mut DVector<f64>,
) -> (bool, bool) {
    let mut out = false;
    let mut monratio = 1.0f64;
    let mut is_new_sol = true;

    for i in 0..sol.len() {
        constraints[i] = 0.0;
        delta[i] = sol[i] - sol_save[i];
        if inf_bound[i] == sup_bound[i] {
            constraints[i] = 1.0;
            out = true;
        } else if sol[i] < inf_bound[i] {
            constraints[i] = 1.0;
            out = true;
            if -delta[i] > tol[i] {
                monratio = monratio.min((inf_bound[i] - sol_save[i]) / delta[i]);
            }
        } else if sol[i] > sup_bound[i] {
            constraints[i] = 1.0;
            out = true;
            if delta[i] > tol[i] {
                monratio = monratio.min((sup_bound[i] - sol_save[i]) / delta[i]);
            }
        }
    }

    if out {
        if monratio == 0.0 {
            is_new_sol = false;
            *sol = sol_save.clone();
            delta.fill(0.0);
        } else {
            *delta *= monratio;
            let d = delta.clone();
            *sol = sol_save + d;
            for i in 0..sol.len() {
                if sol[i] < inf_bound[i] {
                    sol[i] = inf_bound[i];
                    delta[i] = sol[i] - sol_save[i];
                } else if sol[i] > sup_bound[i] {
                    sol[i] = sup_bound[i];
                    delta[i] = sol[i] - sol_save[i];
                }
            }
        }
    }
    (out, is_new_sol)
}

/// The solver configuration (`math_FunctionSetRoot`).
#[derive(Debug, Clone)]
pub struct FunctionSetRoot {
    tolerance: DVector<f64>,
    nb_iterations: usize,
    inf_bound: Option<DVector<f64>>,
    sup_bound: Option<DVector<f64>>,
}

impl FunctionSetRoot {
    /// `math_FunctionSetRoot(F, Tolerance, NbIterations)`; the bounds stay
    /// unbounded unless [`FunctionSetRoot::with_bounds`].
    pub fn new(tolerance: DVector<f64>, nb_iterations: usize) -> Self {
        FunctionSetRoot {
            tolerance,
            nb_iterations,
            inf_bound: None,
            sup_bound: None,
        }
    }

    /// `SetBounds` (the 5-argument `Perform` form).
    pub fn with_bounds(
        tolerance: DVector<f64>,
        nb_iterations: usize,
        inf_bound: DVector<f64>,
        sup_bound: DVector<f64>,
    ) -> Self {
        FunctionSetRoot {
            tolerance,
            nb_iterations,
            inf_bound: Some(inf_bound),
            sup_bound: Some(sup_bound),
        }
    }

    /// `Perform(F, StartingPoint)`; `None` when no root within tolerance was
    /// reached.
    pub fn perform(
        &self,
        f: &dyn FunctionSetWithDerivatives,
        starting_point: &DVector<f64>,
    ) -> Option<FunctionSetRootSolution> {
        let n_inc = f.nb_variables();
        let n_eq = f.nb_equations();
        let iter_max = self.nb_iterations;

        // Unbounded defaults when no bounds are set (the OCCT RealFirst /
        // RealLast pair).
        let inf_bound = self
            .inf_bound
            .clone()
            .unwrap_or_else(|| DVector::from_element(n_inc, f64::MIN));
        let sup_bound = self
            .sup_bound
            .clone()
            .unwrap_or_else(|| DVector::from_element(n_inc, f64::MAX));

        let mut inv_length_max = DVector::zeros(n_inc);
        for i in 0..n_inc {
            inv_length_max[i] = 1.0 / ((sup_bound[i] - inf_bound[i]) / 4.0).max(1.0e-9);
        }

        // Initial evaluation + recentering onto the bounds (L868-L890).
        let mut sol = starting_point.clone();
        for i in 0..n_inc {
            if sol[i] <= inf_bound[i] {
                sol[i] = inf_bound[i];
            } else if sol[i] > sup_bound[i] {
                sol[i] = sup_bound[i];
            }
        }

        let eval = |f: &dyn FunctionSetWithDerivatives, x: &DVector<f64>| -> Option<EvalOut> {
            let (ff, df) = f.values(x)?;
            let f2 = 0.5 * ff.iter().map(|v| v * v).sum::<f64>();
            let gh = df.transpose() * &ff;
            let gnr1 = gh.iter().map(|g| g * g).sum::<f64>();
            Some((ff, df, gh, f2, gnr1))
        };

        let (mut ff, mut df, mut gh, mut f2, mut gnr1) = eval(f, &sol)?;
        let mut ambda2 = gnr1;
        let save_0 = f2.max(EPS_SQRT);
        let a_tol_func = f64::EPSILON * f2.abs();

        if f2 <= EPS || gnr1 <= EPS2 {
            return Some(FunctionSetRootSolution {
                root: sol,
                value: ff,
                nb_iterations: 0,
            });
        }

        #[allow(unused_assignments)]
        let mut change_direction = false;
        #[allow(unused_assignments)]
        let mut direction = DVector::zeros(n_inc);
        let mut dy;
        let mut ambda;
        let mut kount = 0usize;
        let mut save: Vec<f64> = vec![save_0];

        while kount < iter_max {
            kount += 1;
            let previous_minimum = f2;
            let previous_solution = sol.clone();
            let mut sol_save = sol.clone();

            let (dir, dy_new, changed) = search_direction(&df, &gh, &ff, &inv_length_max);
            direction = dir;
            dy = dy_new;
            change_direction = changed;
            // OCCT re-assigns ambda2 here; the next reader only appears on
            // the boundary path — a dead store kept verbatim.
            let _ = ambda2;
            if dy.abs() <= EPS {
                return Some(FunctionSetRootSolution {
                    root: sol,
                    value: ff,
                    nb_iterations: kount,
                });
            }
            if change_direction {
                ambda = (ambda2 / dy.abs().sqrt()).min(1.0);
            } else {
                ambda = 1.0;
                ambda2 = 0.5 * ambda / direction.iter().map(|d| d * d).sum::<f64>().sqrt();
                let _ = ambda2;
            }

            sol = &sol + ambda * &direction;
            #[allow(unused_assignments)]
            let mut dh_save = gh.clone();
            let mut constraints = DVector::zeros(n_inc);
            let mut delta = DVector::zeros(n_inc);
            let (mut sort, is_new_sol) = bounds_trim(
                &inf_bound,
                &sup_bound,
                &self.tolerance,
                &mut sol,
                &sol_save,
                &mut constraints,
                &mut delta,
            );

            if is_new_sol {
                let (nff, ndf, ngh, nf2, ngnr1) = eval(f, &sol)?;
                ff = nff;
                df = ndf;
                gh = ngh;
                f2 = nf2;
                gnr1 = ngnr1;
            }

            if f2 <= EPS || gnr1 <= EPS2 {
                return Some(FunctionSetRootSolution {
                    root: sol,
                    value: ff,
                    nb_iterations: kount,
                });
            }

            if sort || (f2 / previous_minimum > PROGRES) {
                dy = gh.dot(&direction);
                let mut old_f = previous_minimum;
                let mut stop = false;
                let mut good = false;
                let mut descente_iter = 0usize;

                // Standard processing without boundary handling (L1006-L1092).
                if !sort {
                    while f2 / previous_minimum > PROGRES && !stop {
                        if f2 < old_f && dy < 0.0 {
                            descente_iter += 1;
                            sol_save = sol.clone();
                            old_f = f2;
                            sol = &sol + ambda * &direction;
                            let (s, is_new) = bounds_trim(
                                &inf_bound,
                                &sup_bound,
                                &self.tolerance,
                                &mut sol,
                                &sol_save,
                                &mut constraints,
                                &mut delta,
                            );
                            stop = s;
                            ambda *= 1.7;
                            if is_new {
                                let (nff, ndf, ngh, nf2, ngnr1) = eval(f, &sol)?;
                                ff = nff;
                                df = ndf;
                                gh = ngh;
                                f2 = nf2;
                                gnr1 = ngnr1;
                            }
                            dy = gh.dot(&direction);
                            if dy.abs() <= EPS {
                                let root = if f2 > old_f { sol_save } else { sol };
                                let value = if f2 > old_f { ff.clone() } else { ff };
                                return Some(FunctionSetRootSolution {
                                    root,
                                    value,
                                    nb_iterations: kount,
                                });
                            }
                            dh_save = gh.clone();
                            if descente_iter >= 100 {
                                stop = true;
                            }
                        } else {
                            good = false;
                            if f2 >= old_f || f2 >= previous_minimum {
                                if descente_iter == 0 {
                                    // The first step faltered: the quadratic
                                    // interpolation on (SolSave, Delta) with
                                    // the recorded gradient (OCCT L1035-L1039,
                                    // the 2-point MinimizeDirection).
                                    descente_iter += 1;
                                    let dir = delta.clone();
                                    if let Some(tsol) = minimize_direction_2p(
                                        f,
                                        &sol_save,
                                        &dir,
                                        old_f,
                                        f2,
                                        &dh_save,
                                        &gh,
                                        &self.tolerance,
                                    ) {
                                        good = true;
                                        delta = dir * tsol;
                                    }
                                } else if change_direction
                                    || descente_iter > 1
                                    || old_f > previous_minimum
                                {
                                    // Progress was useful: minimize along
                                    // PreviousSolution -> SolSave -> Sol (the
                                    // 3-point form, OCCT L1040-L1044).
                                    descente_iter += 1;
                                    good = minimize_direction_3p(
                                        f,
                                        &previous_solution,
                                        &sol_save,
                                        &sol,
                                        old_f,
                                        &mut delta,
                                        &self.tolerance,
                                    );
                                }
                                if !good {
                                    sol = sol_save.clone();
                                    f2 = old_f;
                                } else {
                                    sol = &sol_save + &delta;
                                    let (s, is_new) = bounds_trim(
                                        &inf_bound,
                                        &sup_bound,
                                        &self.tolerance,
                                        &mut sol,
                                        &sol_save,
                                        &mut constraints,
                                        &mut delta,
                                    );
                                    #[allow(unused_assignments)]
                                    {
                                        sort = s;
                                    }
                                    if is_new {
                                        let (nff, ndf, ngh, nf2, ngnr1) = eval(f, &sol)?;
                                        ff = nff;
                                        df = ndf;
                                        gh = ngh;
                                        f2 = nf2;
                                        gnr1 = ngnr1;
                                    }
                                }
                                sort = false;
                            }
                            stop = true;
                        }
                    }
                }

                // Boundary-following branch (L1095-L1268): walk along the
                // boundary with constrained directions, then fall back to
                // the Brent minimization.
                if sort {
                    let mut stop = f2 > 1.001 * old_f;
                    let mut sortbis = sort;
                    #[allow(unused_assignments)]
                    let mut descente_iter = 0;
                    while sortbis && (f2 < old_f || descente_iter == 0) && !stop {
                        descente_iter += 1;
                        sol_save = sol.clone();
                        old_f = f2;
                        let (dir, dy_new, changed) = search_direction_constrained(
                            &df,
                            &gh,
                            &ff,
                            &constraints,
                            &inv_length_max,
                        );
                        direction = dir;
                        dy = dy_new;
                        change_direction = changed;
                        let _ = change_direction;
                        let _ = change_direction;
                        if dy < -EPS {
                            if change_direction {
                                ambda = (ambda2 / (-dy).sqrt()).min(1.0);
                            } else {
                                ambda = 1.0;
                                ambda2 = 0.5 * ambda
                                    / direction.iter().map(|d| d * d).sum::<f64>().sqrt();
                            }
                            sol = &sol + ambda * &direction;
                            let (_s, is_new) = bounds_trim(
                                &inf_bound,
                                &sup_bound,
                                &self.tolerance,
                                &mut sol,
                                &sol_save,
                                &mut constraints,
                                &mut delta,
                            );
                            sortbis = _s;
                            if is_new {
                                let (nff, ndf, ngh, nf2, ngnr1) = eval(f, &sol)?;
                                ff = nff;
                                df = ndf;
                                gh = ngh;
                                f2 = nf2;
                                gnr1 = ngnr1;
                            }
                            let _ = ambda2;
                        } else {
                            stop = true;
                        }
                        // The conditional descent (L1204-L1244).
                        while f2 / previous_minimum > PROGRES && f2 < old_f && !stop {
                            descente_iter += 1;
                            if f2 < old_f && dy < 0.0 {
                                sol_save = sol.clone();
                                old_f = f2;
                                sol = &sol + ambda * &direction;
                                let (s, is_new) = bounds_trim(
                                    &inf_bound,
                                    &sup_bound,
                                    &self.tolerance,
                                    &mut sol,
                                    &sol_save,
                                    &mut constraints,
                                    &mut delta,
                                );
                                sortbis = s;
                                let _ = s;
                                if is_new {
                                    let (nff, ndf, ngh, nf2, ngnr1) = eval(f, &sol)?;
                                    ff = nff;
                                    df = ndf;
                                    gh = ngh;
                                    f2 = nf2;
                                    gnr1 = ngnr1;
                                }
                            }
                            ambda2 = gnr1;
                            dy = gh.dot(&direction);
                            stop = dy >= 0.0 || descente_iter >= 10 || sortbis;
                        }
                        stop = dy >= 0.0 || descente_iter >= 10;
                    }
                    if (f2 / previous_minimum > PROGRES && f2 >= old_f) || f2 >= previous_minimum {
                        descente_iter += 1;
                        let mut delta_work = delta.clone();
                        let _ = descente_iter;
                        good = minimize_direction_3p(
                            f,
                            &previous_solution,
                            &sol_save,
                            &sol,
                            old_f,
                            &mut delta_work,
                            &self.tolerance,
                        );
                        if !good {
                            sol = sol_save.clone();
                            sort = false;
                        } else {
                            delta = delta_work;
                            sol = &sol_save + &delta;
                            let (s, is_new) = bounds_trim(
                                &inf_bound,
                                &sup_bound,
                                &self.tolerance,
                                &mut sol,
                                &sol_save,
                                &mut constraints,
                                &mut delta,
                            );
                            sort = s;
                            let _ = sort;
                            if is_new {
                                let (nff, ndf, ngh, nf2, ngnr1) = eval(f, &sol)?;
                                ff = nff;
                                df = ndf;
                                gh = ngh;
                                f2 = nf2;
                                gnr1 = ngnr1;
                            }
                        }
                        dy = gh.dot(&direction);
                    }
                    let _ = (stop, good, dy);
                }
                let _ = (sort, good, dy);
            }

            // Stop tests (L1280-L1390): the Save[] history acceleration.
            save.push(f2);
            let verif = if change_direction {
                true
            } else if kount > 1 {
                save[kount - 1] < 1.0e-4 * save[kount - 2]
            } else {
                f2 < 1.0e-6 * save_0
            };
            if verif {
                let reached = (0..n_inc)
                    .all(|i| ((previous_solution[i] - sol[i]).abs()) <= self.tolerance[i]);
                if reached {
                    let (root, value) = if previous_minimum < f2 {
                        (sol_save, ff.clone())
                    } else {
                        (sol.clone(), ff.clone())
                    };
                    return Some(FunctionSetRootSolution {
                        root,
                        value,
                        nb_iterations: kount,
                    });
                }
            }

            // Progress analysis (L1392-L1410): flip to the gradient after a
            // stalled window; the second flip terminates with Done (a
            // stationary point of the residual, OCCT L1400-L1412).
            if f2 - previous_minimum <= a_tol_func && kount > 5 && f2 >= 0.95 * save[kount - 5] {
                #[allow(unused_assignments)]
                if !change_direction {
                    change_direction = true;
                } else {
                    return Some(FunctionSetRootSolution {
                        root: sol,
                        value: ff,
                        nb_iterations: kount,
                    });
                }
            }
            let _ = gnr1;
            let _ = n_eq;
        }
        None
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::*;
    use crate::functions::FunctionSet;

    /// OCCT GTests/math_FunctionSetRoot_Test.cxx LinearSystem2D.
    struct LinearSystem2D;
    impl FunctionSet for LinearSystem2D {
        fn nb_equations(&self) -> usize {
            2
        }
        fn nb_variables(&self) -> usize {
            2
        }
        fn value(&self, x: &DVector<f64>) -> Option<DVector<f64>> {
            Some(DVector::from_vec(vec![
                2.0 * x[0] + x[1] - 5.0,
                x[0] + 2.0 * x[1] - 4.0,
            ]))
        }
    }
    impl FunctionSetWithDerivatives for LinearSystem2D {
        fn derivatives(&self, _x: &DVector<f64>) -> Option<DMatrix<f64>> {
            Some(DMatrix::from_row_slice(2, 2, &[2.0, 1.0, 1.0, 2.0]))
        }
        fn values(&self, x: &DVector<f64>) -> Option<(DVector<f64>, DMatrix<f64>)> {
            Some((self.value(x)?, self.derivatives(x)?))
        }
    }

    /// GTest SingleVariableSystem: x² = 4.
    struct SingleVariableSystem;
    impl FunctionSet for SingleVariableSystem {
        fn nb_equations(&self) -> usize {
            1
        }
        fn nb_variables(&self) -> usize {
            1
        }
        fn value(&self, x: &DVector<f64>) -> Option<DVector<f64>> {
            Some(DVector::from_vec(vec![x[0] * x[0] - 4.0]))
        }
    }
    impl FunctionSetWithDerivatives for SingleVariableSystem {
        fn derivatives(&self, x: &DVector<f64>) -> Option<DMatrix<f64>> {
            Some(DMatrix::from_row_slice(1, 1, &[2.0 * x[0]]))
        }
        fn values(&self, x: &DVector<f64>) -> Option<(DVector<f64>, DMatrix<f64>)> {
            Some((self.value(x)?, self.derivatives(x)?))
        }
    }

    /// GTest OverdeterminedSystem: 3 equations in 2 unknowns.
    struct OverdeterminedSystem;
    impl FunctionSet for OverdeterminedSystem {
        fn nb_equations(&self) -> usize {
            3
        }
        fn nb_variables(&self) -> usize {
            2
        }
        fn value(&self, x: &DVector<f64>) -> Option<DVector<f64>> {
            Some(DVector::from_vec(vec![
                x[0] + x[1] - 3.0,
                x[0] - x[1] - 1.0,
                2.0 * x[0] - 4.0,
            ]))
        }
    }
    impl FunctionSetWithDerivatives for OverdeterminedSystem {
        fn derivatives(&self, _x: &DVector<f64>) -> Option<DMatrix<f64>> {
            Some(DMatrix::from_row_slice(
                3,
                2,
                &[1.0, 1.0, 1.0, -1.0, 2.0, 0.0],
            ))
        }
        fn values(&self, x: &DVector<f64>) -> Option<(DVector<f64>, DMatrix<f64>)> {
            Some((self.value(x)?, self.derivatives(x)?))
        }
    }

    /// GTest ThreeVariableSystem: x + y + z = 6, 2x - y = 2, z = 2.
    struct ThreeVariableSystem;
    impl FunctionSet for ThreeVariableSystem {
        fn nb_equations(&self) -> usize {
            3
        }
        fn nb_variables(&self) -> usize {
            3
        }
        fn value(&self, x: &DVector<f64>) -> Option<DVector<f64>> {
            Some(DVector::from_vec(vec![
                x[0] + x[1] + x[2] - 6.0,
                2.0 * x[0] - x[1] - 2.0,
                x[2] - 2.0,
            ]))
        }
    }
    impl FunctionSetWithDerivatives for ThreeVariableSystem {
        fn derivatives(&self, _x: &DVector<f64>) -> Option<DMatrix<f64>> {
            Some(DMatrix::from_row_slice(
                3,
                3,
                &[1.0, 1.0, 1.0, 2.0, -1.0, 0.0, 0.0, 0.0, 1.0],
            ))
        }
        fn values(&self, x: &DVector<f64>) -> Option<(DVector<f64>, DMatrix<f64>)> {
            Some((self.value(x)?, self.derivatives(x)?))
        }
    }

    fn tol(n: usize, value: f64) -> DVector<f64> {
        DVector::from_element(n, value)
    }

    #[test]
    fn linear_system_basic() {
        let solver = FunctionSetRoot::new(tol(2, 1.0e-6), 100);
        let start = DVector::from_vec(vec![0.0, 0.0]);
        let sol = solver.perform(&LinearSystem2D, &start).unwrap();
        assert!((sol.root[0] - 2.0).abs() < 1.0e-6, "{}", sol.root);
        assert!((sol.root[1] - 1.0).abs() < 1.0e-6, "{}", sol.root);
    }

    #[test]
    fn single_variable() {
        let solver = FunctionSetRoot::new(tol(1, 1.0e-6), 100);
        let start = DVector::from_vec(vec![1.5]);
        let sol = solver.perform(&SingleVariableSystem, &start).unwrap();
        assert!((sol.root[0].abs() - 2.0).abs() < 1.0e-6, "{}", sol.root);
    }

    #[test]
    fn overdetermined_system() {
        let solver = FunctionSetRoot::new(tol(2, 1.0e-5), 100);
        let start = DVector::from_vec(vec![0.0, 0.0]);
        let sol = solver.perform(&OverdeterminedSystem, &start).unwrap();
        assert!((sol.root[0] - 2.0).abs() < 1.0e-3, "{}", sol.root);
        assert!((sol.root[1] - 1.0).abs() < 1.0e-3, "{}", sol.root);
    }

    #[test]
    fn three_variable_system() {
        let solver = FunctionSetRoot::new(tol(3, 1.0e-6), 100);
        let start = DVector::from_vec(vec![0.0, 0.0, 0.0]);
        let sol = solver.perform(&ThreeVariableSystem, &start).unwrap();
        for i in 0..3 {
            assert!((sol.root[i] - 2.0).abs() < 1.0e-6, "{}", sol.root);
        }
    }

    #[test]
    fn with_bounds_hits_interior() {
        let solver = FunctionSetRoot::with_bounds(
            tol(2, 1.0e-6),
            100,
            DVector::from_vec(vec![0.0, 0.0]),
            DVector::from_vec(vec![3.0, 3.0]),
        );
        let start = DVector::from_vec(vec![0.0, 0.0]);
        let sol = solver.perform(&LinearSystem2D, &start).unwrap();
        assert!((sol.root[0] - 2.0).abs() < 1.0e-6, "{}", sol.root);
        assert!((sol.root[1] - 1.0).abs() < 1.0e-6, "{}", sol.root);
    }
}
