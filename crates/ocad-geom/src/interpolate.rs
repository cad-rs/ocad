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

use nalgebra::{Matrix5, Matrix5x4, Vector3, Vector4, Vector5};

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
    let mut params: Vec<f64> = (0..n)
        .map(|k| {
            let t = k as f64 / (n - 1) as f64;
            domain.0 + (domain.1 - domain.0) * t
        })
        .collect();
    // Worked out, the last can round short of the domain asked for, whose end
    // the curve then has no point at.
    params[n - 1] = domain.1;
    interpolate_with_params(points, &params, 3)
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
    let mut params: Vec<f64> = lengths
        .iter()
        .map(|&l| domain.0 + span_ * (l / total))
        .collect();
    params[n - 1] = domain.1;
    // A cubic spline with clamped end tangents: the walked polyline's
    // vertices cluster near the ends (the walk shrinks its steps), and the
    // unconstrained averaged-knot interpolation swings inside the tiny end
    // spans. The clamped scheme is the reference repositories' shape
    // (springrep `interpolate_held`, cadrs `interpolate` with end `d0`/`d1`,
    // solidcore's Hermite): the end derivative follows the polyline's
    // local end tangent at the chord-length speed.
    if n >= 4 {
        if let Some(curve) = interpolate_clamped(points, &params, total, span_, [None; 2]) {
            return Ok(curve);
        }
    }
    interpolate_with_params(points, &params, 3)
}

/// A cubic through `points` at the increasing `params`, near their chord
/// lengths, that leaves and arrives along the unit directions of `ends`. An
/// end without one follows the points nearest it.
pub fn interpolate_curve_held(
    points: &[Vector4<f64>],
    params: &[f64],
    ends: [Option<Vector3<f64>>; 2],
) -> Result<BSplineCurve, GeomError> {
    if points.len() != params.len()
        || points.len() < 4
        || !params.windows(2).all(|pair| pair[0] < pair[1])
    {
        return Err(GeomError::CountsMismatch);
    }
    let span_ = params[params.len() - 1] - params[0];
    validate(points, (params[0], params[params.len() - 1]))?;
    let total = points
        .windows(2)
        .map(|pair| (pair[1] - pair[0]).norm())
        .sum();
    interpolate_clamped(points, params, total, span_, ends).ok_or(GeomError::NonFinite)
}

/// Cubic B-spline through `points` at chord-length `params` with clamped
/// end tangents: multiplicity one at every interior parameter, four at the
/// ends, and two derivative rows holding the polyline's end direction at
/// the chord-length speed.
fn interpolate_clamped(
    points: &[Vector4<f64>],
    params: &[f64],
    total: f64,
    span_: f64,
    ends: [Option<Vector3<f64>>; 2],
) -> Option<BSplineCurve> {
    const DEGREE: usize = 3;
    const WIDTH: usize = 3;
    // Coincident neighbours would give zero-length knot spans.
    let eps = 1.0e-12 * total.abs();
    let mut keep: Vec<usize> = Vec::with_capacity(points.len());
    for i in 0..points.len() {
        if keep
            .last()
            .is_none_or(|&j| (points[i] - points[j]).norm() > eps)
        {
            keep.push(i);
        }
    }
    if keep.len() < 4 {
        return None;
    }
    let n = keep.len();
    let n_ctrl = n + 2;
    let size = n_ctrl;
    let mut knots = Vec::with_capacity(n_ctrl + DEGREE + 1);
    for _ in 0..=DEGREE {
        knots.push(params[keep[0]]);
    }
    for &i in &keep[1..n - 1] {
        knots.push(params[i]);
    }
    for _ in 0..=DEGREE {
        knots.push(params[keep[n - 1]]);
    }
    if knots.len() != n_ctrl + DEGREE + 1 {
        return None;
    }
    // The outgoing end tangents: a local least-squares polynomial through
    // the points within 1% of the parameter span from each end. The
    // reference repositories hold the exact surface-normal tangents, which
    // the polyline fit does not see; a chord direction is biased by half
    // the end span's turn and noisy on clustered ends.
    let speed = total / span_;
    let unit_xyz = |d: Vector4<f64>| -> Option<Vector4<f64>> {
        let norm = (d.x * d.x + d.y * d.y + d.z * d.z).sqrt();
        (norm > 0.0 && norm.is_finite())
            .then(|| Vector4::new(d.x / norm, d.y / norm, d.z / norm, 0.0))
    };
    let end = |at_start: bool, held: Option<Vector3<f64>>| {
        let own = end_tangent(points, params, &keep, at_start);
        match held {
            Some(way) if own.xyz().dot(&way) > 0.0 => {
                let pace = own.xyz().dot(&way);
                Some(Vector4::new(way.x, way.y, way.z, 0.0) * pace)
            }
            _ => unit_xyz(own).map(|way| way * speed),
        }
    };
    let (d0, d1) = (end(true, ends[0])?, end(false, ends[1])?);

    let mut matrix = vec![vec![0.0f64; 2 * WIDTH + 1]; size];
    let mut rhs = vec![Vector4::<f64>::zeros(); size];
    let mut put = |r: usize, c: usize, value: f64| {
        let idx = c + WIDTH - r;
        matrix[r][idx] += value;
    };
    // Row 0: the first point is the first control point.
    put(0, 0, 1.0);
    rhs[0] = points[keep[0]];
    // Row 1: the start derivative.
    let h0 = knots[DEGREE + 1] - knots[1];
    if !h0.is_finite() || h0 <= 0.0 {
        return None;
    }
    put(1, 0, -(DEGREE as f64) / h0);
    put(1, 1, DEGREE as f64 / h0);
    rhs[1] = d0;
    // Interior interpolation rows.
    for i in 1..(n - 1) {
        let t = params[keep[i]];
        let k = span(&knots, n_ctrl, DEGREE, t);
        let table = basis_funs(DEGREE, &knots, t, k);
        for (offset, &value) in table.iter().enumerate() {
            put(1 + i, k - DEGREE + offset, value);
        }
        rhs[1 + i] = points[keep[i]];
    }
    // Row n: the end derivative; row n+1: the last point.
    let h_last = knots[(n_ctrl - 2) + DEGREE + 1] - knots[(n_ctrl - 2) + 1];
    if !h_last.is_finite() || h_last <= 0.0 {
        return None;
    }
    put(n, n_ctrl - 2, -(DEGREE as f64) / h_last);
    put(n, n_ctrl - 1, DEGREE as f64 / h_last);
    rhs[n] = d1;
    put(n + 1, n_ctrl - 1, 1.0);
    rhs[n + 1] = points[keep[n - 1]];

    let controls = solve_banded(&mut matrix, &mut rhs, WIDTH);
    if !controls.iter().all(|q| q.iter().all(|v| v.is_finite())) {
        return None;
    }
    BSplineCurve::try_new(DEGREE, knots, controls).ok()
}

/// Derivative at the first or last kept point, with respect to the
/// parameter, of a local least-squares polynomial through the points within
/// 1% of the parameter span: a quartic through at least the six nearest on
/// a dense polyline, a quadratic through at least the four nearest on a
/// coarse one. A quadratic's error grows with the square of the window and
/// throws the end spans of a dense, curved polyline much farther off than
/// the spline strays elsewhere.
fn end_tangent(
    points: &[Vector4<f64>],
    params: &[f64],
    keep: &[usize],
    at_start: bool,
) -> Vector4<f64> {
    const DENSE: usize = 32;
    let n = keep.len();
    let least = if n >= DENSE { 6 } else { 4 };
    let end = if at_start { 0 } else { n - 1 };
    let t_end = params[keep[end]];
    let window = 0.01 * (params[keep[n - 1]] - params[keep[0]]).abs();
    let mut idx: Vec<usize> = (0..n)
        .filter(|&k| (params[keep[k]] - t_end).abs() <= window)
        .collect();
    if idx.len() < least {
        idx = if at_start {
            (0..n.min(least)).collect()
        } else {
            (n.saturating_sub(least)..n).collect()
        };
    }
    let h = idx
        .iter()
        .map(|&k| (params[keep[k]] - t_end).abs())
        .fold(0.0f64, f64::max);
    if !h.is_finite() || h <= 0.0 {
        return Vector4::zeros();
    }
    if n >= DENSE {
        let mut normal = Matrix5::<f64>::zeros();
        let mut rhs = Matrix5x4::<f64>::zeros();
        for &k in &idx {
            let u = (params[keep[k]] - t_end) / h;
            let powers = Vector5::new(1.0, u, u * u, u * u * u, u * u * u * u);
            normal += powers * powers.transpose();
            rhs += powers * points[keep[k]].transpose();
        }
        if let Some(fit) = normal.lu().solve(&rhs) {
            let slope = fit.row(1).transpose() / h;
            if slope.iter().all(|x| x.is_finite()) {
                return slope;
            }
        }
    }
    let (mut s1, mut s2, mut s3, mut s4) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
    let (mut b0, mut b1, mut b2) = (Vector4::zeros(), Vector4::zeros(), Vector4::zeros());
    for &k in &idx {
        let u = (params[keep[k]] - t_end) / h;
        let p = points[keep[k]];
        s1 += u;
        s2 += u * u;
        s3 += u * u * u;
        s4 += u * u * u * u;
        b0 += p;
        b1 += p * u;
        b2 += p * (u * u);
    }
    let m = idx.len() as f64;
    // Normal equations [[m, s1, s2], [s1, s2, s3], [s2, s3, s4]] * c = b;
    // Cramer's rule for the linear coefficient c1, whose value is the
    // derivative with respect to the parameter at the end divided by h.
    let det = m * (s2 * s4 - s3 * s3) - s1 * (s1 * s4 - s3 * s2) + s2 * (s1 * s3 - s2 * s2);
    if !det.is_finite() || det.abs() <= 0.0 {
        return Vector4::zeros();
    }
    let num = b1 * (m * s4 - s2 * s2) + b0 * (s3 * s2 - s1 * s4) + b2 * (s1 * s2 - m * s3);
    num / (det * h)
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
    degree: usize,
) -> Result<BSplineCurve, GeomError> {
    let n = points.len();
    let degree = degree.min(n - 1);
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

/// Interpolates a clamped B-spline through homogeneous control points at
/// explicit strictly increasing parameters. The returned knots depend only
/// on the parameters, so several coordinate rows interpolated with the same
/// parameters share one knot vector and form a rational surface control grid.
pub fn interpolate_curve_with_params(
    points: &[Vector4<f64>],
    params: &[f64],
) -> Result<BSplineCurve, GeomError> {
    interpolate_curve_of_degree(points, params, 3)
}

/// [`interpolate_curve_with_params`] of another degree, lowered when there
/// are too few points for it. A smooth curve takes far fewer points at a
/// higher one.
pub fn interpolate_curve_of_degree(
    points: &[Vector4<f64>],
    params: &[f64],
    degree: usize,
) -> Result<BSplineCurve, GeomError> {
    if degree == 0
        || points.len() < 2
        || points.len() != params.len()
        || !points.iter().all(|p| p.iter().all(|v| v.is_finite()))
        || !params.iter().all(|v| v.is_finite())
        || !params.windows(2).all(|pair| pair[0] < pair[1])
    {
        return Err(GeomError::CountsMismatch);
    }
    interpolate_with_params(points, params, degree)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    fn v4(x: f64, y: f64, z: f64) -> Vector4<f64> {
        Vector4::new(x, y, z, 1.0)
    }

    #[test]
    fn the_curve_reaches_the_very_ends_of_its_domain() {
        let points = [
            v4(0.0, 0.0, 0.0),
            v4(1.0, 2.0, 0.0),
            v4(2.0, 1.0, 0.0),
            v4(3.0, 3.0, 0.0),
        ];
        let hi = 6.283_185_307_179_598;
        let mut rounded = 0;
        for k in 0..200 {
            let lo = 2.0 + f64::from(k) * 0.017;
            rounded += usize::from(lo + (hi - lo) != hi);
            for curve in [
                interpolate_curve(&points, (lo, hi)).unwrap(),
                interpolate_curve_chord(&points, (lo, hi)).unwrap(),
            ] {
                assert_eq!(curve.domain(), (lo, hi));
            }
        }
        assert!(rounded > 0, "no domain here puts the rounding to the test");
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

    /// The first spans of a closed, dense polyline follow the curve as
    /// closely as the spans between.
    #[test]
    fn end_spans_stray_no_farther_than_the_rest() {
        let at = |a: f64| (a.cos() * (2.0 + 0.5 * (2.0 * a + 1.0).cos()), a.sin());
        let points: Vec<Vector4<f64>> = (0..=400)
            .map(|k| {
                let (x, y) = at(std::f64::consts::TAU * f64::from(k) / 400.0);
                v4(x, y, 0.0)
            })
            .collect();
        let curve = interpolate_curve_chord(&points, (0.0, 1.0)).unwrap();
        // How far the curve strays from a fine chain of the true points.
        let stray = |from: f64| {
            let near = from * std::f64::consts::TAU;
            let truth: Vec<(f64, f64)> = (-4000..=4000)
                .map(|k| at(near + 0.5 * f64::from(k) / 4000.0))
                .collect();
            let mut worst = 0.0_f64;
            for k in 0..=40 {
                let p = curve.point(from + 0.004 * f64::from(k) / 40.0).unwrap();
                let gap = truth
                    .windows(2)
                    .map(|w| {
                        let (dx, dy) = (w[1].0 - w[0].0, w[1].1 - w[0].1);
                        let (px, py) = (p.x - w[0].0, p.y - w[0].1);
                        let along = ((px * dx + py * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
                        (px - along * dx).hypot(py - along * dy)
                    })
                    .fold(f64::INFINITY, f64::min);
                worst = worst.max(gap);
            }
            worst
        };
        let (ends, inside) = (stray(0.0), stray(0.5));
        assert!(ends < 1.0e-7, "ends {ends:e}, inside {inside:e}");
    }

    /// Clustered, slightly noisy end points (the walk shrinks its steps
    /// near a stop): the clamped end tangents keep the spline's length on
    /// the polyline, where the unconstrained averaged-knot interpolation
    /// swings inside the tiny end spans (i2005 read 2.8630 vs 2.8627).
    #[test]
    fn clamped_ends_keep_the_walked_length() {
        let radius = 23.0f64;
        let total_len = 2.862665f64;
        let n = 258usize;
        let shrink = [
            0.00565, 0.00424, 0.000795, 0.000596, 1.4e-5, 5.2e-6, 9.7e-7, 4.3e-7,
        ];
        let uniform_count = n - 1 - shrink.len();
        let uniform = total_len / 250.0;
        let base_len = uniform_count as f64 * uniform;
        let scale = (total_len - base_len) / shrink.iter().sum::<f64>();
        let mut steps: Vec<f64> = vec![uniform; uniform_count];
        steps.extend(shrink.iter().map(|s| s * scale));
        let mut angle = 0.0f64;
        let mut points: Vec<Vector4<f64>> = Vec::with_capacity(n);
        for (k, &step) in std::iter::once(&0.0).chain(steps.iter()).enumerate() {
            if k > 0 {
                angle += step / radius;
            }
            let mut y = radius * (1.0 - angle.cos());
            if k >= n - 6 {
                y += if k % 2 == 0 { 1.0e-8 } else { -1.0e-8 };
            }
            points.push(v4(radius * angle.sin(), y, 0.0));
        }
        let mut total = 0.0f64;
        let mut prev = points[0];
        for p in &points {
            total += (p - prev).norm();
            prev = *p;
        }
        let curve = interpolate_curve_chord(&points, (0.0, total)).unwrap();
        let mut sampled = 0.0f64;
        let mut last = curve.point(0.0).unwrap();
        let samples = 20000usize;
        for k in 1..=samples {
            let t = total * k as f64 / samples as f64;
            let p = curve.point(t).unwrap();
            sampled += (p - last).norm();
            last = p;
        }
        let excess = (sampled - total).abs();
        assert!(
            excess < 1.0e-5,
            "clamped spline length drifted by {excess} (polyline {total}, curve {sampled})"
        );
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
