//! Clamped B-spline curves and surfaces in rational form (K-03).
//!
//! One representation covers polynomial, rational, Bezier and NURBS cases
//! (TS-18): control points carry `(x, y, z)` plus a per-point weight `w`;
//! evaluation forms the homogeneous sum (`w*x, w*y, w*z, w`) internally.
//! All arithmetic is `+ - * /` on f64, so results are bit-identical across
//! native and wasm (5.3) without touching TS-11.

use nalgebra::{Point3, Vector3, Vector4};

use crate::GeomError;
use ocad_math::Rigid3;

/// A clamped B-spline curve: rational when any weight differs from 1.
#[derive(Debug, Clone, PartialEq)]
pub struct BSplineCurve {
    degree: usize,
    knots: Vec<f64>,
    controls: Vec<Vector4<f64>>,
}

impl BSplineCurve {
    /// Builds a clamped curve. `controls.len()` must equal
    /// `knots.len() - degree - 1`; knots must be non-decreasing, clamped at
    /// both ends, and span a non-degenerate domain; weights must be positive.
    /// The `Vector4` carries `(x, y, z, w)` with the raw control position and
    /// its weight — not pre-multiplied homogeneous coordinates.
    pub fn try_new(
        degree: usize,
        knots: Vec<f64>,
        controls: Vec<Vector4<f64>>,
    ) -> Result<Self, GeomError> {
        if degree == 0 {
            return Err(GeomError::DegreeTooSmall);
        }
        let finite_knots = knots.iter().all(|k| k.is_finite());
        let finite_controls = controls.iter().all(|c| c.iter().all(|v| v.is_finite()));
        if !finite_knots || !finite_controls {
            return Err(GeomError::NonFinite);
        }
        if knots.windows(2).any(|w| w[0] > w[1]) {
            return Err(GeomError::InvalidKnots);
        }
        let n = controls.len();
        if n < degree + 1 || knots.len() != n + degree + 1 {
            return Err(GeomError::CountsMismatch);
        }
        let clamped_start = knots[..=degree].iter().all(|k| *k == knots[0]);
        let clamped_end = knots[n..].iter().all(|k| *k == knots[n]);
        if !clamped_start || !clamped_end {
            return Err(GeomError::InvalidKnots);
        }
        if knots[degree] >= knots[n] {
            return Err(GeomError::DegenerateDomain);
        }
        if controls.iter().any(|c| c.w <= 0.0) {
            return Err(GeomError::NonPositiveWeight);
        }
        Ok(Self {
            degree,
            knots,
            controls,
        })
    }

    /// Degree of the polynomial pieces.
    pub fn degree(&self) -> usize {
        self.degree
    }

    /// Full knot vector, including the clamped ends.
    pub fn knots(&self) -> &[f64] {
        &self.knots
    }

    /// Control points in `(x, y, z, weight)` form (positions not pre-scaled).
    pub fn controls(&self) -> &[Vector4<f64>] {
        &self.controls
    }

    /// Valid parameter domain `[u_p, u_{n+1}]`.
    pub fn domain(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.controls.len()])
    }

    /// Evaluates the curve point at `t`.
    pub fn point(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        let (h, w) = self.homogeneous(t)?;
        Ok(Point3::new(h.x / w, h.y / w, h.z / w))
    }

    /// First derivative `dC/dt` via the quotient rule, exact for rational
    /// curves: with `A = W * C` in homogeneous form, `C' = (A' - W' C) / W`.
    pub fn derivative(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        let (_, w) = self.homogeneous(t)?;
        // The derivative spline's basis, degree one lower on the interior knots.
        let knots_d = &self.knots[1..self.knots.len() - 1];
        let n_d = self.controls.len() - 1;
        let k = span(knots_d, n_d, self.degree - 1, t);
        let basis = basis_funs(self.degree - 1, knots_d, t, k);
        // dA_i = degree * (H_{i+1} - H_i) / (knots[i+degree+1] - knots[i+1]).
        let mut da = Vector4::zeros();
        for (offset, &b) in basis.iter().enumerate() {
            let denom = self.knots[offset + self.degree + 1] - self.knots[offset + 1];
            let scale = if denom > 0.0 {
                b * self.degree as f64 / denom
            } else {
                0.0
            };
            da += scale
                * (homogeneous(&self.controls[offset + 1]) - homogeneous(&self.controls[offset]));
        }
        let c = self.point(t)?;
        Ok(Vector3::new(
            (da.x - da.w * c.x) / w,
            (da.y - da.w * c.y) / w,
            (da.z - da.w * c.z) / w,
        ))
    }

    fn homogeneous(&self, t: f64) -> Result<(Vector4<f64>, f64), GeomError> {
        let (t0, t1) = self.domain();
        if !(t0..=t1).contains(&t) {
            return Err(GeomError::OutOfDomain);
        }
        let k = span(&self.knots, self.controls.len(), self.degree, t);
        let h = homogeneous_at(self.degree, &self.knots, &self.controls, t, k);
        Ok((h, h.w))
    }

    /// The curve under a rigid transform: control positions move, weights
    /// and knots stay, so the parameter domain is unchanged.
    pub fn transformed(&self, t: &Rigid3) -> Self {
        Self {
            degree: self.degree,
            knots: self.knots.clone(),
            controls: self
                .controls
                .iter()
                .map(|c| {
                    let p = t.apply_point(Point3::from(c.xyz()));
                    Vector4::new(p.x, p.y, p.z, c.w)
                })
                .collect(),
        }
    }
}

/// A clamped tensor-product B-spline surface; controls form an `n_u * n_v`
/// grid in row-major order (`index = j * n_u + i`).
#[derive(Debug, Clone, PartialEq)]
pub struct BSplineSurface {
    degree_u: usize,
    degree_v: usize,
    knots_u: Vec<f64>,
    knots_v: Vec<f64>,
    n_u: usize,
    n_v: usize,
    controls: Vec<Vector4<f64>>,
}

impl BSplineSurface {
    /// Builds a clamped surface; both directions must satisfy the curve rules.
    pub fn try_new(
        degree_u: usize,
        degree_v: usize,
        knots_u: Vec<f64>,
        knots_v: Vec<f64>,
        controls: Vec<Vector4<f64>>,
    ) -> Result<Self, GeomError> {
        let n_u = match knots_u.len().checked_sub(degree_u + 1) {
            Some(v) if v > degree_u => v,
            _ => return Err(GeomError::CountsMismatch),
        };
        let n_v = match knots_v.len().checked_sub(degree_v + 1) {
            Some(v) if v > degree_v => v,
            _ => return Err(GeomError::CountsMismatch),
        };
        if controls.len() != n_u * n_v {
            return Err(GeomError::CountsMismatch);
        }
        // Reuse the curve validation per direction by splitting the grid.
        for j in 0..n_v {
            BSplineCurve::try_new(
                degree_u,
                knots_u.clone(),
                controls[j * n_u..(j + 1) * n_u].to_vec(),
            )?;
        }
        for i in 0..n_u {
            let column: Vec<Vector4<f64>> = (0..n_v).map(|j| controls[j * n_u + i]).collect();
            BSplineCurve::try_new(degree_v, knots_v.clone(), column)?;
        }
        Ok(Self {
            degree_u,
            degree_v,
            knots_u,
            knots_v,
            n_u,
            n_v,
            controls,
        })
    }

    /// Control-point grid in `(x, y, z, weight)` form (positions not
    /// pre-scaled), row-major `index = j * n_u + i` (M-04: raw data is
    /// directly readable).
    pub fn controls(&self) -> &[Vector4<f64>] {
        &self.controls
    }

    /// Valid `(u, v)` domain.
    pub fn domain(&self) -> ((f64, f64), (f64, f64)) {
        (
            (self.knots_u[self.degree_u], self.knots_u[self.n_u]),
            (self.knots_v[self.degree_v], self.knots_v[self.n_v]),
        )
    }

    /// Evaluates the surface point at `(u, v)` by collapsing the `u` direction
    /// first, then the `v` direction.
    pub fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, GeomError> {
        let ((u0, u1), (v0, v1)) = self.domain();
        if !(u0..=u1).contains(&u) || !(v0..=v1).contains(&v) {
            return Err(GeomError::OutOfDomain);
        }
        let ku = span(&self.knots_u, self.n_u, self.degree_u, u);
        let mut row = Vec::with_capacity(self.n_v);
        for j in 0..self.n_v {
            let cells = &self.controls[j * self.n_u..(j + 1) * self.n_u];
            row.push(homogeneous_at(self.degree_u, &self.knots_u, cells, u, ku));
        }
        let kv = span(&self.knots_v, self.n_v, self.degree_v, v);
        let h = homogeneous_at(self.degree_v, &self.knots_v, &row, v, kv);
        Ok(Point3::new(h.x / h.w, h.y / h.w, h.z / h.w))
    }

    /// The surface under a rigid transform: control positions move, weights
    /// and knots stay, so the parameter domain is unchanged.
    pub fn transformed(&self, t: &Rigid3) -> Self {
        Self {
            degree_u: self.degree_u,
            degree_v: self.degree_v,
            knots_u: self.knots_u.clone(),
            knots_v: self.knots_v.clone(),
            n_u: self.n_u,
            n_v: self.n_v,
            controls: self
                .controls
                .iter()
                .map(|c| {
                    let p = t.apply_point(Point3::from(c.xyz()));
                    Vector4::new(p.x, p.y, p.z, c.w)
                })
                .collect(),
        }
    }
}

/// Largest `k` in `[degree, n-1]` with `knots[k] <= t`, clamped for `t` at the
/// upper domain end.
fn span(knots: &[f64], n: usize, degree: usize, t: f64) -> usize {
    if t >= knots[n] {
        return n - 1;
    }
    let mut k = degree;
    while k + 1 < n && knots[k + 1] <= t {
        k += 1;
    }
    k
}

/// Homogeneous lift of a control point: `(w*x, w*y, w*z, w)`.
fn homogeneous(c: &Vector4<f64>) -> Vector4<f64> {
    Vector4::new(c.w * c.x, c.w * c.y, c.w * c.z, c.w)
}

/// Cox-de Boor basis functions of degree `degree` on the control window whose
/// last index is the span `k`.
///
/// Zero-width knot spans contribute nothing (their quotients are skipped),
/// and the half-open span convention with a closed last span comes from
/// [`span`], so the clamped ends evaluate to exactly the first/last control.
fn basis_funs(degree: usize, knots: &[f64], t: f64, k: usize) -> Vec<f64> {
    // NURBS Book A2.2: n[r] holds the degree-(j-1) basis during level j, and
    // zero-width knot spans make the quotient zero (their basis is zero).
    let mut n = vec![0.0; degree + 1];
    n[0] = 1.0;
    for j in 1..=degree {
        let mut saved = 0.0;
        for r in 0..j {
            let denom = knots[k + 1 + r] - knots[k - j + 1 + r];
            let temp = if denom > 0.0 { n[r] / denom } else { 0.0 };
            n[r] = saved + (knots[k + 1 + r] - t) * temp;
            saved = (t - knots[k - j + 1 + r]) * temp;
        }
        n[j] = saved;
    }
    n
}

/// Homogeneous point: basis values times the lifted control window, summed in
/// fixed ascending order (determinism, 5.3).
fn homogeneous_at(
    degree: usize,
    knots: &[f64],
    controls: &[Vector4<f64>],
    t: f64,
    k: usize,
) -> Vector4<f64> {
    let basis = basis_funs(degree, knots, t, k);
    let mut h = Vector4::zeros();
    for (offset, &coeff) in basis.iter().enumerate() {
        h += coeff * homogeneous(&controls[k - degree + offset]);
    }
    h
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    fn controls_xyz(points: &[(f64, f64, f64)]) -> Vec<Vector4<f64>> {
        points
            .iter()
            .map(|(x, y, z)| Vector4::new(*x, *y, *z, 1.0))
            .collect()
    }

    #[test]
    fn linear_curve_is_a_polyline() {
        let c = BSplineCurve::try_new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            controls_xyz(&[(0.0, 0.0, 0.0), (2.0, 0.0, 0.0)]),
        )
        .unwrap();
        assert_eq!(c.point(0.0).unwrap(), Point3::new(0.0, 0.0, 0.0));
        assert_eq!(c.point(0.5).unwrap(), Point3::new(1.0, 0.0, 0.0));
        assert_eq!(c.point(1.0).unwrap(), Point3::new(2.0, 0.0, 0.0));
        let d = c.derivative(0.5).unwrap();
        assert!(d.x > 0.0 && d.y == 0.0);
    }

    #[test]
    fn three_point_polyline_with_c0_break() {
        let c = BSplineCurve::try_new(
            1,
            vec![0.0, 0.0, 1.0, 2.0, 2.0],
            controls_xyz(&[(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (2.0, 2.0, 0.0)]),
        )
        .unwrap();
        assert_eq!(c.point(1.0).unwrap(), Point3::new(2.0, 0.0, 0.0));
        assert_eq!(c.point(2.0).unwrap(), Point3::new(2.0, 2.0, 0.0));
        assert_eq!(c.point(0.5).unwrap(), Point3::new(1.0, 0.0, 0.0));
    }

    #[test]
    fn cubic_bezier_matches_de_casteljau() {
        let c = BSplineCurve::try_new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            controls_xyz(&[
                (0.0, 0.0, 0.0),
                (1.0, 0.0, 0.0),
                (1.0, 1.0, 0.0),
                (0.0, 1.0, 0.0),
            ]),
        )
        .unwrap();
        let p = c.point(0.5).unwrap();
        let expected = Point3::new(0.75, 0.5, 0.0);
        let distance = (p - expected).norm();
        assert!(distance < 1e-12, "{p:?}");
    }

    #[test]
    fn rational_quarter_circle() {
        // The standard quadratic rational form of the quarter unit circle:
        // controls (1,0), (1,1), (0,1) with weights 1, sqrt(2)/2, 1.
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let controls = vec![
            Vector4::new(1.0, 0.0, 0.0, 1.0),
            Vector4::new(1.0, 1.0, 0.0, w),
            Vector4::new(0.0, 1.0, 0.0, 1.0),
        ];
        let c = BSplineCurve::try_new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], controls).unwrap();
        let p = c.point(0.5).unwrap();
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let distance = (p - Point3::new(s, s, 0.0)).norm();
        assert!(distance < 1e-12, "{p:?}");
        // Tangent at t=0 runs in +y direction (times the domain scaling).
        let d = c.derivative(0.0).unwrap();
        assert!(d.x.abs() < 1e-12 && d.y > 0.0);
    }

    #[test]
    fn surface_bilinear_grid() {
        let controls = controls_xyz(&[
            (0.0, 0.0, 0.0),
            (2.0, 0.0, 0.0),
            (0.0, 2.0, 1.0),
            (2.0, 2.0, 1.0),
        ]);
        let s = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let p = s.point(0.5, 0.5).unwrap();
        let distance = (p - Point3::new(1.0, 1.0, 0.5)).norm();
        assert!(distance < 1e-12, "{p:?}");
    }

    #[test]
    fn rejects_bad_constructions() {
        assert_eq!(
            BSplineCurve::try_new(1, vec![0.0, 1.0], controls_xyz(&[(0.0, 0.0, 0.0)])),
            Err(GeomError::CountsMismatch)
        );
        let bad_knots = vec![1.0, 0.0, 1.0, 1.0];
        assert_eq!(
            BSplineCurve::try_new(
                1,
                bad_knots,
                controls_xyz(&[(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)])
            ),
            Err(GeomError::InvalidKnots)
        );
        let zero_weight = vec![
            Vector4::new(0.0, 0.0, 0.0, 0.0),
            Vector4::new(1.0, 0.0, 0.0, 1.0),
        ];
        assert_eq!(
            BSplineCurve::try_new(1, vec![0.0, 0.0, 1.0, 1.0], zero_weight),
            Err(GeomError::NonPositiveWeight)
        );
    }

    #[test]
    fn transform_moves_points_and_keeps_domain() {
        let t = ocad_math::Rigid3::new(
            nalgebra::Matrix3::identity(),
            nalgebra::Vector3::new(1.0, 2.0, 3.0),
        );
        let c = BSplineCurve::try_new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            controls_xyz(&[(0.0, 0.0, 0.0), (2.0, 0.0, 0.0)]),
        )
        .unwrap();
        let moved = c.transformed(&t);
        assert_eq!(moved.domain(), c.domain());
        assert_eq!(moved.point(0.5).unwrap(), Point3::new(2.0, 2.0, 3.0));
        // Rational weights survive untouched.
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let quarter = BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                Vector4::new(1.0, 0.0, 0.0, 1.0),
                Vector4::new(1.0, 1.0, 0.0, w),
                Vector4::new(0.0, 1.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let moved = quarter.transformed(&t);
        let p = moved.point(1.0).unwrap();
        assert!((p - Point3::new(1.0, 3.0, 3.0)).norm() < 1e-12);
    }

    #[test]
    fn surface_transform_moves_grid() {
        let t = ocad_math::Rigid3::new(
            nalgebra::Matrix3::identity(),
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
        );
        let controls = controls_xyz(&[
            (0.0, 0.0, 0.0),
            (2.0, 0.0, 0.0),
            (0.0, 2.0, 1.0),
            (2.0, 2.0, 1.0),
        ]);
        let s = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let moved = s.transformed(&t);
        assert_eq!(moved.domain(), s.domain());
        let p = moved.point(0.25, 0.75).unwrap();
        assert!(p.z < 0.0, "{p:?}");
    }
}
