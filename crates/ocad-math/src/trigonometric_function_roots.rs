//! Roots of `A·cos²x + 2B·cos x·sin x + C·cos x + D·sin x + E = 0`
//! (`math_TrigonometricFunctionRoots.cxx` L75-L551): closed-form handling of
//! the low-degree cases, otherwise the `tan(x/2)` substitution reduces the
//! equation to a quartic; every candidate angle is then Newton-refined on
//! the original trig form (`math_NewtonFunctionRoot`) and the `x = π` family
//! is checked separately.

use crate::deterministic::{acos, asin, atan, cos, sin};
use crate::direct_polynomial_roots::DirectPolynomialRoots;

/// `math_TrigonometricEquationFunction.hxx` — the trig form plus its
/// derivative, evaluated together.
fn trig_values(a: f64, b: f64, c: f64, d: f64, e: f64, x: f64) -> (f64, f64) {
    let cn = cos(x);
    let sn = sin(x);
    let aacn = a * cn;
    let f = aacn * cn + b * sn * (cn + cn) + c * cn + d * sn + e;
    let mut dv = -aacn * sn + b * (cn * cn - sn * sn);
    dv += dv;
    dv += -c * sn + d * cn;
    (f, dv)
}

/// `math_NewtonFunctionRoot.cxx` L120-L152 — plain Newton with the
/// best-so-far guard (the result is the iterate with the smallest |F|, which
/// may be the initial guess); the ocad callers need no finite window, so the
/// bounds stay at ±infinity as in the unbounded OCCT constructor.
#[allow(clippy::too_many_arguments)]
fn newton_root(
    a: f64,
    b: f64,
    c: f64,
    d: f64,
    e: f64,
    guess: f64,
    eps_x: f64,
    eps_f: f64,
    max_iterations: usize,
) -> Option<f64> {
    let mut x = guess;
    let mut best_x = x;
    let mut best_fx = f64::INFINITY;
    let mut dx = f64::INFINITY;
    let mut fx = f64::INFINITY;
    let mut it = 1usize;
    while it <= max_iterations && (dx.abs() > eps_x || fx.abs() > eps_f) {
        let (value, derivative) = trig_values(a, b, c, d, e, x);
        fx = value;
        if fx.abs() < best_fx {
            best_fx = fx.abs();
            best_x = x;
        }
        if derivative == 0.0 {
            return None;
        }
        dx = fx / derivative;
        x -= dx;
        it += 1;
    }
    Some(best_x)
}

/// All roots of the trigonometric polynomial in `[inf_bound, sup_bound]`.
#[derive(Debug, Clone)]
pub struct TrigonometricFunctionRoots {
    roots: Vec<f64>,
    done: bool,
    infinite: bool,
}

impl TrigonometricFunctionRoots {
    /// The full constructor (`theA, theB, theC, theD, theE, inf, sup`).
    #[allow(clippy::too_many_arguments)]
    #[allow(clippy::many_single_char_names)]
    pub fn new(a: f64, b: f64, c: f64, d: f64, e: f64, inf_bound: f64, sup_bound: f64) -> Self {
        const EPS: f64 = 1.5e-12;
        const TOL1: f64 = 1.0e-15;
        const NIT: usize = 10;
        const P_CONFUSION: f64 = 1.0e-9;
        let depi = 2.0 * std::f64::consts::PI;
        let pi = std::f64::consts::PI;

        let mut out = TrigonometricFunctionRoots {
            roots: Vec::new(),
            done: true,
            infinite: false,
        };

        // Window normalization (L96-L123).
        let (my_borne_inf, delta, modulo) = if inf_bound <= f64::MIN && sup_bound >= f64::MAX {
            (0.0, depi, 0.0)
        } else if sup_bound >= f64::MAX {
            (inf_bound, depi, inf_bound / depi)
        } else if inf_bound <= f64::MIN {
            (sup_bound - depi, depi, (sup_bound - depi) / depi)
        } else if (sup_bound - inf_bound) > depi {
            (inf_bound, depi, inf_bound / depi)
        } else {
            (inf_bound, sup_bound - inf_bound, inf_bound / depi)
        };
        let epsilon_delta = f64::EPSILON * delta.abs();

        // L125-L237: the A = B = 0 reductions.
        if a.abs() <= EPS && b.abs() <= EPS {
            if c.abs() <= EPS {
                if d.abs() <= EPS {
                    if e.abs() <= EPS {
                        out.infinite = true;
                    }
                    return out;
                }
                // d·sin(x) + e = 0 (L144-L173)
                let aa = -e / d;
                if aa.abs() > 1.0 {
                    return out;
                }
                let z1 = asin(aa);
                let mut candidates = [z1, pi - z1];
                for z in &mut candidates {
                    if *z <= -EPS {
                        *z = depi - z.abs();
                    }
                    *z += modulo.trunc() * depi;
                    let x = *z - my_borne_inf;
                    if x > -epsilon_delta && x < delta + epsilon_delta {
                        out.roots.push(*z);
                    }
                }
                return out;
            } else if d.abs() <= EPS {
                // c·cos(x) + e = 0 (L175-L207)
                let aa = -e / c;
                if aa.abs() > 1.0 {
                    return out;
                }
                let z1 = acos(aa);
                let mut candidates = [z1, -z1];
                for z in &mut candidates {
                    if *z <= -EPS {
                        *z = depi - z.abs();
                    }
                    *z += modulo.trunc() * 2.0 * pi;
                    let x = *z - my_borne_inf;
                    if x >= -epsilon_delta && x <= delta + epsilon_delta {
                        out.roots.push(*z);
                    }
                }
                return out;
            }
            // Second degree in tan(x/2): (E-C)·t² + 2D·t + (E+C) = 0
            // (L209-L236); the roots feed the shared tan-half-angle tail.
            let resol = DirectPolynomialRoots::quadratic(e - c, 2.0 * d, e + c);
            if !resol.is_done() {
                out.done = false;
                return out;
            }
            if resol.infinite_roots() {
                out.infinite = true;
                return out;
            }
            return out.finish_tan_half_angle_candidates(
                resol.roots().to_vec(),
                a,
                b,
                c,
                d,
                e,
                my_borne_inf,
                delta,
                epsilon_delta,
                modulo,
                depi,
                supm_infs100(inf_bound, sup_bound),
                EPS,
                TOL1,
                NIT,
            );
        }

        // L241-L354: two additional analytical cases with A = E = 0.
        if a.abs() <= EPS && e.abs() <= EPS && (c.abs() <= EPS || d.abs() <= EPS) {
            let mut candidates: Vec<f64> = Vec::new();
            if c.abs() <= EPS {
                // 2B·sin·cos + D·sin = 0
                candidates.push(0.0);
                candidates.push(pi);
                let aa = -d / (b * 2.0);
                if aa.abs() <= 1.0 + P_CONFUSION {
                    if aa >= 1.0 {
                        candidates.push(0.0);
                        candidates.push(0.0);
                    } else if aa <= -1.0 {
                        candidates.push(pi);
                        candidates.push(pi);
                    } else {
                        let z = acos(aa);
                        candidates.push(z);
                        candidates.push(2.0 * pi - z);
                    }
                }
            } else {
                // 2B·sin·cos + C·cos = 0
                candidates.push(pi / 2.0);
                candidates.push(3.0 * pi / 2.0);
                let aa = -c / (b * 2.0);
                if aa.abs() <= 1.0 + P_CONFUSION {
                    if aa >= 1.0 {
                        candidates.push(pi / 2.0);
                        candidates.push(pi / 2.0);
                    } else if aa <= -1.0 {
                        candidates.push(3.0 * pi / 2.0);
                        candidates.push(3.0 * pi / 2.0);
                    } else {
                        let z = asin(aa);
                        candidates.push(z);
                        candidates.push(pi - z);
                    }
                }
            }
            for z in candidates {
                let mut z = z;
                if z <= my_borne_inf - EPS {
                    z += depi;
                }
                z += modulo.trunc() * 2.0 * pi;
                let x = z - my_borne_inf;
                if x >= -P_CONFUSION && x <= delta + P_CONFUSION {
                    if z < inf_bound {
                        z = inf_bound;
                    }
                    if z > sup_bound {
                        z = sup_bound;
                    }
                    out.roots.push(z);
                }
            }
            return out;
        }

        // Equation du 4 ieme degre (L356-L434): the tan(x/2) quartic, with a
        // retry-by-rescaling when a near-double is not a genuine double root.
        let mut ko = [
            a - c + e,
            2.0 * d - 4.0 * b,
            2.0 * e - 2.0 * a,
            4.0 * b + 2.0 * d,
            a + c + e,
        ];
        let zer = loop {
            let resol = DirectPolynomialRoots::quartic(ko[0], ko[1], ko[2], ko[3], ko[4]);
            if !resol.is_done() {
                out.done = false;
                return out;
            }
            if resol.infinite_roots() {
                out.infinite = true;
                return out;
            }
            let mut sorted = resol.roots().to_vec();
            sorted.sort_by(|u, v| u.partial_cmp(v).unwrap_or(std::cmp::Ordering::Equal));
            let mut rescale = false;
            for i in 1..sorted.len() {
                if (sorted[i] - sorted[i - 1]).abs() < EPS {
                    // P'(qw): is the near-double a genuine double root?
                    let qw = sorted[i];
                    let va = ko[3] + qw * (2.0 * ko[2] + qw * (3.0 * ko[1] + qw * (4.0 * ko[0])));
                    if va.abs() > EPS {
                        rescale = true;
                        break;
                    }
                }
            }
            if rescale {
                for k in &mut ko {
                    *k *= 0.0001;
                }
                continue;
            }
            break sorted;
        };

        out.finish_tan_half_angle_candidates(
            zer,
            a,
            b,
            c,
            d,
            e,
            my_borne_inf,
            delta,
            epsilon_delta,
            modulo,
            depi,
            supm_infs100(inf_bound, sup_bound),
            EPS,
            TOL1,
            NIT,
        )
    }

    /// Whether the solve ran to completion.
    pub fn is_done(&self) -> bool {
        self.done
    }

    /// Every `x` in the window is a root.
    pub fn infinite_roots(&self) -> bool {
        self.infinite
    }

    /// The roots, in increasing order (the shared tail sorts on insertion).
    pub fn roots(&self) -> &[f64] {
        &self.roots
    }

    /// OCCT `Value(i)` — the 1-based read the callers use.
    pub fn value(&self, index: usize) -> f64 {
        self.roots[index - 1]
    }

    /// The shared tail (L437-L550): map each candidate `t = tan(x/2)` root to
    /// its angle, filter to the window, Newton-refine, insert ascending, then
    /// run the `x = π` special case.
    #[allow(clippy::too_many_arguments, clippy::many_single_char_names)]
    fn finish_tan_half_angle_candidates(
        mut self,
        zer: Vec<f64>,
        a: f64,
        b: f64,
        c: f64,
        d: f64,
        e: f64,
        my_borne_inf: f64,
        delta: f64,
        epsilon_delta: f64,
        modulo: f64,
        depi: f64,
        supm_infs100: f64,
        eps: f64,
        tol1: f64,
        nit: usize,
    ) -> Self {
        let pi = std::f64::consts::PI;
        let mut sol: Vec<f64> = Vec::new();
        for &z in &zer {
            let mut teta = atan(z);
            teta += teta;
            if z <= -eps {
                teta = depi - teta.abs();
            }
            teta += modulo.trunc() * depi;
            if teta - my_borne_inf < 0.0 {
                teta += depi;
            }
            let x = teta - my_borne_inf;
            if x >= -epsilon_delta && x <= delta + epsilon_delta {
                let refined = newton_root(a, b, c, d, e, teta, tol1, eps, nit).unwrap_or(teta);
                let teta = if (refined - teta).abs() <= supm_infs100 {
                    refined
                } else {
                    teta
                };
                match sol.iter().position(|&s| teta < s) {
                    Some(k) => sol.insert(k, teta),
                    None => sol.push(teta),
                }
            }
        }
        // Cas particulier de PI (L505-L550).
        if sol.len() < 4 {
            let start_index = sol.len() + 1;
            'outer: for sol_it in start_index..=4 {
                let teta = pi + modulo.trunc() * 2.0 * pi;
                let x = teta - my_borne_inf;
                if x < -epsilon_delta || x > delta + epsilon_delta || (a - c + e).abs() > eps {
                    continue;
                }
                let mut flag4 = false;
                let mut j = 0usize;
                for (idx, &s) in sol.iter().enumerate() {
                    j = idx;
                    if teta < s {
                        flag4 = true;
                        break;
                    }
                    if sol_it == start_index && (teta - s).abs() <= eps {
                        break 'outer;
                    }
                }
                if !flag4 {
                    sol.push(teta);
                } else {
                    sol.insert(j, teta);
                }
            }
        }
        self.roots = sol;
        self
    }
}

fn supm_infs100(inf_bound: f64, sup_bound: f64) -> f64 {
    (sup_bound - inf_bound) * 0.01
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::float_cmp)]
mod tests {
    use super::*;

    const TAU: f64 = 2.0 * std::f64::consts::PI;

    #[test]
    fn cos_only_equation() {
        // cos(x) = 0 on [0, 2π]: x = π/2, 3π/2
        let r = TrigonometricFunctionRoots::new(0.0, 0.0, 1.0, 0.0, 0.0, 0.0, TAU);
        let roots = r.roots();
        assert_eq!(roots.len(), 2, "{roots:?}");
        assert!(
            (roots[0] - std::f64::consts::FRAC_PI_2).abs() < 1e-6,
            "{roots:?}"
        );
        assert!(
            (roots[1] - 3.0 * std::f64::consts::FRAC_PI_2).abs() < 1e-6,
            "{roots:?}"
        );
    }

    #[test]
    fn sin_only_equation() {
        // sin(x) = 1/2 on [0, 2π]
        let r = TrigonometricFunctionRoots::new(0.0, 0.0, 0.0, 1.0, -0.5, 0.0, TAU);
        let roots = r.roots();
        assert_eq!(roots.len(), 2, "{roots:?}");
        let want = asin(0.5);
        assert!((roots[0] - want).abs() < 1e-8, "{roots:?}");
        assert!(
            (roots[1] - (std::f64::consts::PI - want)).abs() < 1e-8,
            "{roots:?}"
        );
    }

    #[test]
    fn unit_circle_zero_emits_double_roots() {
        // cos²+sin²-1 = 0 identically: the tan(x/2) quartic degenerates to
        // z=0, so OCCT emits [0, 0, π, π] (double roots) and leaves
        // `infinite` false — the CALLER dedups the coincident intersection
        // points (Traitement_Points_Confondus).
        let r = TrigonometricFunctionRoots::new(1.0, 0.0, 0.0, 0.0, -1.0, 0.0, TAU);
        assert!(!r.infinite_roots(), "{r:?}");
        let roots = r.roots();
        assert_eq!(roots.len(), 4, "{roots:?}");
        assert!(
            roots
                .iter()
                .all(|t| t.abs() < 1e-6 || (t - TAU / 2.0).abs() < 1e-6),
            "{roots:?}"
        );
    }

    #[test]
    fn second_degree_case() {
        // c·cos + d·sin + e = 0 with c=1, d=1, e=-1:
        // √2·cos(x-π/4) = 1 -> x-π/4 = ±π/4 -> x = 0, x = π/2
        let r = TrigonometricFunctionRoots::new(0.0, 0.0, 1.0, 1.0, -1.0, 0.0, TAU);
        let roots = r.roots();
        assert_eq!(roots.len(), 2, "{roots:?}");
        assert!(roots[0].abs() < 1e-6, "{roots:?}");
        assert!(
            (roots[1] - std::f64::consts::FRAC_PI_2).abs() < 1e-6,
            "{roots:?}"
        );
    }

    #[test]
    fn full_quartic_case_rotated_conic() {
        // Trig form cos²x + cos·sin x = 0 (the tan(x/2) quartic 1,-2,-2,2,1):
        // cos x = 0 -> x = π/2, 3π/2; cos x + sin x = 0 -> x = 3π/4, 7π/4.
        // (Unit circle against the conic 2x² + y² + xy = 1.)
        let r = TrigonometricFunctionRoots::new(1.0, 0.5, 0.0, 0.0, 0.0, 0.0, TAU);
        let roots = r.roots();
        assert_eq!(roots.len(), 4, "{roots:?}");
        assert!(
            (roots[0] - std::f64::consts::FRAC_PI_2).abs() < 1e-8,
            "{roots:?}"
        );
        assert!(
            (roots[1] - 3.0 * std::f64::consts::FRAC_PI_4).abs() < 1e-8,
            "{roots:?}"
        );
        assert!(
            (roots[2] - 3.0 * std::f64::consts::FRAC_PI_2).abs() < 1e-8,
            "{roots:?}"
        );
        assert!(
            (roots[3] - 7.0 * std::f64::consts::FRAC_PI_4).abs() < 1e-8,
            "{roots:?}"
        );
    }

    #[test]
    fn two_intersection_angles() {
        // cos x = 3/4 (circle at (2,0), r = sqrt(2) vs the unit circle):
        // a = b = 0 -> the acos branch.
        let r = TrigonometricFunctionRoots::new(0.0, 0.0, -4.0, 0.0, 3.0, 0.0, TAU);
        let roots = r.roots();
        assert_eq!(roots.len(), 2, "{roots:?}");
        let want = acos(0.75);
        assert!((roots[0] - want).abs() < 1e-8, "{roots:?}");
        assert!((roots[1] - (TAU - want)).abs() < 1e-8, "{roots:?}");
    }
}
