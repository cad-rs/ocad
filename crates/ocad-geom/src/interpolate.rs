//! Global curve interpolation through sample points (NURBS Book A9.1-A9.3):
//! a clamped non-rational B-spline of degree min(3, n-1) through `n`
//! points, with the interpolation parameters given by the caller.
//!
//! The reference's chord-length parameters (A9.1 first paragraph) are
//! replaced here by caller-supplied parameters: the pcurve builder
//! interpolates the (u, v) samples AS A FUNCTION of the 3D curve's own
//! parameter, which is the parametrization the projected curve keeps
//! (OCCT reparametrizes its approximation onto the 3D parameter range,
//! ProjLib_ComputeApprox.cxx L1372 BSplCLib::Reparametrize). Uniform
//! parameters over dense samples of a smooth path behave identically for
//! that use and keep the domain mapping trivial (docs/tech-selection.md
//! 14).

use nalgebra::Vector4;

use crate::{BSplineCurve, GeomError};

/// Interpolates a clamped B-spline through `points`, mapping the sample
/// parameters onto `[t0, t1]` uniformly. `points.len()` must be at least 2;
/// the degree is 3 once there are enough samples (2 or 3 samples fall back
/// to linear / quadratic — the A9.1 degree rule `p = min(3, n)`).
pub fn interpolate_curve(
    points: &[Vector4<f64>],
    domain: (f64, f64),
) -> Result<BSplineCurve, GeomError> {
    let n = points.len();
    if n < 2 {
        return Err(GeomError::CountsMismatch);
    }
    if !points.iter().all(|p| p.iter().all(|v| v.is_finite()))
        || !domain.0.is_finite()
        || !domain.1.is_finite()
        || domain.0 >= domain.1
    {
        return Err(GeomError::NonFinite);
    }
    let degree = 3.min(n - 1);
    let m = n + degree + 1; // flat knot count

    // Uniform parameters over the requested domain (the divergence above).
    let params: Vec<f64> = (0..n)
        .map(|k| {
            let t = k as f64 / (n - 1) as f64;
            domain.0 + (domain.1 - domain.0) * t
        })
        .collect();

    // A9.2 averaged knots: clamped ends, each interior knot the average of
    // `degree` consecutive parameters.
    let mut knots = vec![0.0; m];
    for j in 0..=degree {
        knots[j] = params[0];
        knots[m - 1 - j] = params[n - 1];
    }
    for j in (degree + 1)..=(n - 1) {
        let sum: f64 = params[j - degree..j].iter().sum();
        knots[j] = sum / degree as f64;
    }

    // A9.1: the first and last poles ARE the first and last points; the
    // interior poles solve the (n-2) x (n-2) banded system
    // sum_j N_j,p(params[k]) Q_j = P_k, k = 1..n-2. The reference solves
    // it with pivoting-free banded LU (its matrix is diagonally dominant);
    // here the same system goes through dense GEPP, which is the same
    // solution at the cost of an O(n^3) solve on systems that stay in the
    // dozens of rows for the pcurve use (docs/tech-selection.md 14).
    let mut controls = vec![Vector4::zeros(); n];
    controls[0] = points[0];
    controls[n - 1] = points[n - 1];
    if n > 2 {
        let size = n - 2;
        let mut matrix = vec![vec![0.0f64; size]; size];
        let mut rhs = vec![Vector4::<f64>::zeros(); size];
        for row in 1..(n - 1) {
            let r = row - 1;
            let table = basis_funs(degree, &knots, params[row]);
            let span = span_index(&knots, n, degree, params[row]);
            for (offset, &value) in table.iter().enumerate() {
                // Descending window: table[offset] is N_{span - offset}.
                let j = span - offset;
                if j == 0 {
                    rhs[r] -= value * points[0];
                } else if j == n - 1 {
                    rhs[r] -= value * points[n - 1];
                } else {
                    matrix[r][j - 1] = value;
                }
            }
            rhs[r] += points[row];
        }
        let solution = solve_dense(&mut matrix, &mut rhs);
        for (j, q) in solution.into_iter().enumerate() {
            controls[j + 1] = q;
        }
    }
    BSplineCurve::try_new(degree, knots, controls)
}

/// Largest `k` in `[degree, n-1]` with `knots[k] <= t`, clamped for `t` at
/// the upper domain end.
fn span_index(knots: &[f64], n: usize, degree: usize, t: f64) -> usize {
    if t >= knots[n] {
        return n - 1;
    }
    let mut k = degree;
    while k + 1 < n && knots[k + 1] <= t {
        k += 1;
    }
    k
}

/// Cox-de Boor basis of degree `degree` at `u`, returned in DESCENDING
/// window order: `values[offset]` is `N_{span - offset, degree}` for the
/// span of [`span_index`].
fn basis_funs(degree: usize, knots: &[f64], u: f64) -> Vec<f64> {
    let n = knots.len() - degree - 1;
    let k = span_index(knots, n, degree, u);
    let mut values = vec![0.0; degree + 1];
    values[0] = 1.0;
    for j in 1..=degree {
        let mut saved = 0.0;
        for r in 0..j {
            let denom = knots[k + 1 + r] - knots[k - j + 1 + r];
            let temp = if denom > 0.0 { values[r] / denom } else { 0.0 };
            values[r] = saved + (knots[k + 1 + r] - u) * temp;
            saved = (u - knots[k - j + 1 + r]) * temp;
        }
        values[j] = saved;
    }
    values.reverse();
    values
}

/// Gaussian elimination with partial pivoting over an identity-column
/// layout shared by the four rhs slots of each Vector4.
fn solve_dense(matrix: &mut [Vec<f64>], rhs: &mut [Vector4<f64>]) -> Vec<Vector4<f64>> {
    let size = rhs.len();
    // Forward elimination.
    for col in 0..size {
        let pivot = (col..size)
            .map(|r| (matrix[r][col].abs(), r))
            .max_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal))
            .map(|(_, r)| r)
            .unwrap_or(col);
        matrix.swap(col, pivot);
        rhs.swap(col, pivot);
        let inv = 1.0 / matrix[col][col];
        for r in (col + 1)..size {
            let factor = matrix[r][col] * inv;
            if factor == 0.0 {
                continue;
            }
            let (head, rest) = matrix.split_at_mut(col + 1);
            let pivot_row = head[col].as_slice();
            let row = rest[r - col - 1].as_mut_slice();
            for c in (col + 1)..size {
                row[c] -= factor * pivot_row[c];
            }
            rhs[r] -= factor * rhs[col];
        }
    }
    // Back substitution.
    let mut out = vec![Vector4::<f64>::zeros(); size];
    for r in (0..size).rev() {
        let mut acc = rhs[r];
        for c in (r + 1)..size {
            acc -= matrix[r][c] * out[c];
        }
        out[r] = acc / matrix[r][r];
    }
    out
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    fn v4(x: f64, y: f64, z: f64) -> Vector4<f64> {
        Vector4::new(x, y, z, 1.0)
    }

    /// A9.1's own contract: the interpolant passes through every sample.
    #[test]
    fn interpolant_passes_through_every_sample() {
        // A smooth arc of the sine curve, sampled densely.
        let points: Vec<Vector4<f64>> = (0..17)
            .map(|k| {
                let t = k as f64 / 16.0;
                v4(t * 4.0, (t * 4.0).sin(), 0.0)
            })
            .collect();
        let curve = interpolate_curve(&points, (0.0, 4.0)).unwrap();
        assert_eq!(curve.degree(), 3);
        assert_eq!(curve.domain(), (0.0, 4.0));
        for (k, p) in points.iter().enumerate() {
            let t = 4.0 * k as f64 / 16.0;
            let got = curve.point(t).unwrap();
            let want = p.xyz();
            assert!(
                (got.coords - want).norm() < 1e-9,
                "sample {k} at t={t}: {got:?} vs {want:?}"
            );
        }
    }

    /// Degenerate degrees: two points give a line, three a quadratic.
    #[test]
    fn small_sample_counts_fall_back_to_lower_degree() {
        let two = interpolate_curve(&[v4(0.0, 0.0, 0.0), v4(2.0, 0.0, 0.0)], (0.0, 1.0)).unwrap();
        assert_eq!(two.degree(), 1);
        assert_eq!(
            two.point(0.5).unwrap(),
            nalgebra::Point3::new(1.0, 0.0, 0.0)
        );
        let three = interpolate_curve(
            &[v4(0.0, 0.0, 0.0), v4(1.0, 1.0, 0.0), v4(2.0, 0.0, 0.0)],
            (0.0, 1.0),
        )
        .unwrap();
        assert_eq!(three.degree(), 2);
        for (t, want) in [(0.0, (0.0, 0.0)), (0.5, (1.0, 1.0)), (1.0, (2.0, 0.0))] {
            let p = three.point(t).unwrap();
            assert!(
                (p.x - want.0).abs() < 1e-12 && (p.y - want.1).abs() < 1e-12,
                "t={t}: {p:?}"
            );
        }
    }

    /// Between samples the cubic follows a smooth reference well below the
    /// corpus tolerance (the pcurve length check is 1% relative).
    #[test]
    fn dense_samples_track_a_smooth_path() {
        let points: Vec<Vector4<f64>> = (0..33)
            .map(|k| {
                let t = k as f64 / 32.0;
                v4(1.0 + 0.05 * t, 0.0 + 0.001 * t, 0.0)
            })
            .collect();
        let curve = interpolate_curve(&points, (0.0, 4.0)).unwrap();
        let mut worst = 0.0f64;
        for k in 0..=100 {
            let t = 4.0 * k as f64 / 100.0;
            let got = curve.point(t).unwrap();
            let s = t / 4.0;
            let want = nalgebra::Point3::new(1.0 + 0.05 * s, 0.001 * s, 0.0);
            worst = worst.max((got - want).norm());
        }
        assert!(worst < 1e-6, "worst deviation {worst}");
    }

    #[test]
    fn rejects_bad_input() {
        assert!(interpolate_curve(&[v4(0.0, 0.0, 0.0)], (0.0, 1.0)).is_err());
        assert!(
            interpolate_curve(&[v4(0.0, 0.0, 0.0), v4(f64::NAN, 0.0, 0.0)], (0.0, 1.0)).is_err()
        );
        assert!(interpolate_curve(&[v4(0.0, 0.0, 0.0), v4(1.0, 0.0, 0.0)], (1.0, 1.0)).is_err());
    }
}
