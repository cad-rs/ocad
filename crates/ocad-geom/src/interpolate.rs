//! Global curve interpolation through sample points (NURBS Book A9.1-A9.3):
//! a clamped non-rational B-spline of degree min(3, n-1) through `n`
//! points, with caller-supplied or chord-length interpolation parameters.
//!
//! The pcurve builder interpolates the (u, v) samples AS A FUNCTION of the
//! 3D curve's own parameter, which is the parametrization the projected
//! curve keeps; uniform parameters over dense samples of a smooth path
//! behave identically for that use and keep the domain mapping trivial
//! (docs/tech-selection.md 14). The walked-polyline fit uses the A9.1
//! chord-length parameters instead, because its vertices are unevenly
//! spaced on the carriers.

use nalgebra::Vector4;

use crate::spline::{basis_funs, span};
use crate::{BSplineCurve, GeomError};

/// Interpolates a clamped B-spline through `points`, mapping the sample
/// parameters onto `[t0, t1]` uniformly. `points.len()` must be at least 2;
/// the degree is 3 once there are enough samples (2 or 3 samples fall back
/// to linear / quadratic — the A9.1 degree rule `p = min(3, n)`).
pub fn interpolate_curve(
    points: &[Vector4<f64>],
    domain: (f64, f64),
) -> Result<BSplineCurve, GeomError> {
    validate(points, domain)?;
    let n = points.len();
    let params: Vec<f64> = (0..n)
        .map(|k| {
            let t = k as f64 / (n - 1) as f64;
            domain.0 + (domain.1 - domain.0) * t
        })
        .collect();
    interpolate_with_params(points, &params)
}

/// The A9.1 chord-length parameterization mapped onto `domain`: dense
/// samples on the carriers may have uneven spacing, which uniform
/// parameters turn into spline overshoot.
pub fn interpolate_curve_chord(
    points: &[Vector4<f64>],
    domain: (f64, f64),
) -> Result<BSplineCurve, GeomError> {
    validate(points, domain)?;
    let n = points.len();
    let mut lengths = Vec::with_capacity(n);
    let mut total = 0.0;
    let mut prev = points[0];
    for p in points {
        total += (p - prev).norm();
        lengths.push(total);
        prev = *p;
    }
    if total <= 1.0e-12 {
        return Err(GeomError::NonFinite);
    }
    let span_ = domain.1 - domain.0;
    let params: Vec<f64> = lengths
        .iter()
        .map(|&l| domain.0 + span_ * (l / total))
        .collect();
    interpolate_with_params(points, &params)
}

fn validate(points: &[Vector4<f64>], domain: (f64, f64)) -> Result<(), GeomError> {
    if points.len() < 2 {
        return Err(GeomError::CountsMismatch);
    }
    if !points.iter().all(|p| p.iter().all(|v| v.is_finite()))
        || !domain.0.is_finite()
        || !domain.1.is_finite()
        || domain.0 >= domain.1
    {
        return Err(GeomError::NonFinite);
    }
    Ok(())
}

/// A9.1-A9.3 at explicit strictly increasing parameters.
fn interpolate_with_params(
    points: &[Vector4<f64>],
    params: &[f64],
) -> Result<BSplineCurve, GeomError> {
    let n = points.len();
    let degree = 3.min(n - 1);
    let m = n + degree + 1; // flat knot count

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
    // interior poles solve the (n-2) x (n-2) collocation system
    // sum_j N_j,p(params[k]) Q_j = P_k, k = 1..n-2. Its bandwidth is the
    // degree (the basis of A9.2 knots is local), so the NURBS Book's
    // pivoting-free banded LU solves it in O(n) — the dense solve this
    // replaced limited the sample count and the curve accuracy with it.
    let mut controls = vec![Vector4::zeros(); n];
    controls[0] = points[0];
    controls[n - 1] = points[n - 1];
    if n > 2 {
        let size = n - 2;
        let width = degree;
        let mut matrix = vec![vec![0.0f64; 2 * width + 1]; size];
        let mut rhs = vec![Vector4::<f64>::zeros(); size];
        for row in 1..(n - 1) {
            let r = row - 1;
            let k = span(&knots, n, degree, params[row]);
            // Descending window: the shared ascending table reversed puts
            // the span anchor first.
            let table: Vec<f64> = basis_funs(degree, &knots, params[row], k)
                .into_iter()
                .rev()
                .collect();
            for (offset, &value) in table.iter().enumerate() {
                let j = k - offset;
                if j == 0 {
                    rhs[r] -= value * points[0];
                } else if j == n - 1 {
                    rhs[r] -= value * points[n - 1];
                } else {
                    let col = j - 1;
                    let idx = col + width - r;
                    debug_assert!(idx <= 2 * width);
                    matrix[r][idx] = value;
                }
            }
            rhs[r] += points[row];
        }
        let solution = solve_banded(&mut matrix, &mut rhs, width);
        for (j, q) in solution.into_iter().enumerate() {
            controls[j + 1] = q;
        }
    }
    BSplineCurve::try_new(degree, knots, controls)
}

/// Gaussian elimination without pivoting over a banded matrix stored as
/// rows of `2*width+1` entries, entry `(r, c)` at `c + width - r` (the
/// collocation matrix is banded and its banded LU is the A9.1 shape).
fn solve_banded(
    matrix: &mut [Vec<f64>],
    rhs: &mut [Vector4<f64>],
    width: usize,
) -> Vec<Vector4<f64>> {
    let size = rhs.len();
    for col in 0..size {
        let inv = 1.0 / matrix[col][width];
        let r_end = (col + width).min(size - 1);
        for r in (col + 1)..=r_end {
            let idx = col + width - r;
            let factor = matrix[r][idx] * inv;
            if factor == 0.0 {
                continue;
            }
            matrix[r][idx] = 0.0;
            let c_end = (col + width).min(size - 1);
            for c in (col + 1)..=c_end {
                let pidx = c + width - col;
                let ridx = c + width - r;
                matrix[r][ridx] -= factor * matrix[col][pidx];
            }
            rhs[r] -= factor * rhs[col];
        }
    }
    let mut out = vec![Vector4::<f64>::zeros(); size];
    for r in (0..size).rev() {
        let mut acc = rhs[r];
        let c_end = (r + width).min(size - 1);
        for c in (r + 1)..=c_end {
            acc -= matrix[r][c + width - r] * out[c];
        }
        out[r] = acc / matrix[r][width];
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

    /// Chord-length parameters follow unevenly spaced samples on a curved
    /// carrier: the interpolant passes through every walked vertex and
    /// tracks the circle between them (the walked-polyline fit).
    #[test]
    fn chord_parameters_track_uneven_samples() {
        let radius = 65.0f64;
        let n = 257usize;
        let points: Vec<Vector4<f64>> = (0..n)
            .map(|k| {
                let frac = k as f64 / (n - 1) as f64;
                let angle = std::f64::consts::TAU * (frac + 0.08 * (frac * 9.0).sin());
                v4(radius * angle.cos(), radius * angle.sin(), 0.0)
            })
            .collect();
        let curve = interpolate_curve_chord(&points, (0.0, 1.0)).unwrap();
        let mut total = 0.0f64;
        let mut lengths = Vec::with_capacity(n);
        let mut prev = points[0];
        for p in &points {
            total += (p - prev).norm();
            lengths.push(total);
            prev = *p;
        }
        for (p, &length) in points.iter().zip(lengths.iter()) {
            let got = curve.point(length / total).unwrap();
            let miss = (got - nalgebra::Point3::new(p.x, p.y, p.z)).norm();
            assert!(miss < 1e-9, "walked vertex missed by {miss}");
        }
        let mut worst = 0.0f64;
        for k in 0..=400 {
            let got = curve.point(k as f64 / 400.0).unwrap();
            worst = worst.max(((got.x * got.x + got.y * got.y).sqrt() - radius).abs());
        }
        assert!(worst < 1e-4, "circle deviation {worst}");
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
