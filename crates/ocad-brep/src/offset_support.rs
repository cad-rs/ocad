//! Exact offset-surface derivatives and support for the offset carriers in
//! this crate.
//!
//! Offset derivatives come from the basis jet and its shape operator:
//! `O_u = S_u - d * W(S_u)` and `O_v = S_v - d * W(S_v)` (the sign follows
//! from the Weingarten convention in [`ocad_geom::shape_operator`]), never
//! from a finite difference. Rational B-spline second partials use the
//! exact quotient rule on homogeneous basis derivatives.

use nalgebra::{Point3, Vector3, Vector4};

use crate::{BodyError, OffsetSurface, Surface};
use ocad_geom::SurfaceJet;

/// Minimal surface-accuracy record aligned with the future certification
/// framework.
///
/// An offset definition is exact as a definition; approximation nets will
/// later carry their certified bound or measured error together with the
/// exact definition they approximate.
#[derive(Debug, Clone, PartialEq)]
pub enum SurfaceAccuracy {
    /// Exact representation.
    Exact,
    /// Approximation with a proven error bound and its definition.
    Certified {
        /// Proven upper bound on the approximation error.
        bound: f64,
        /// Exact definition the approximation represents.
        definition: Option<Box<Surface>>,
    },
    /// Approximation with a measured error and its definition.
    Uncertified {
        /// Measured maximum error on the evaluated sample set.
        measured: f64,
        /// Exact definition the approximation represents.
        definition: Option<Box<Surface>>,
    },
}

impl SurfaceAccuracy {
    /// Whether the record is exact.
    pub fn is_exact(&self) -> bool {
        matches!(self, Self::Exact)
    }

    /// The exact definition carried by the record, when present.
    pub fn definition(&self) -> Option<&Surface> {
        match self {
            Self::Exact => None,
            Self::Certified { definition, .. } | Self::Uncertified { definition, .. } => {
                definition.as_deref()
            }
        }
    }

    /// The proven error bound for a certified approximation.
    pub fn bound(&self) -> Option<f64> {
        match self {
            Self::Certified { bound, .. } => Some(*bound),
            _ => None,
        }
    }

    /// The measured error for an uncertified approximation.
    pub fn measured(&self) -> Option<f64> {
        match self {
            Self::Uncertified { measured, .. } => Some(*measured),
            _ => None,
        }
    }
}

/// Collapses nested offset carriers into the original basis and total
/// signed distance.
///
/// Distances add along the shared natural normal, which is exact for
/// same-direction nesting whose intermediate offsets stay regular.
pub(crate) fn flattened_offset(offset: &OffsetSurface) -> Result<(Surface, f64), BodyError> {
    let mut basis = &offset.basis;
    let mut distance = offset.distance;
    while let Surface::Offset(inner) = basis {
        distance += inner.distance;
        basis = &inner.basis;
    }
    if !distance.is_finite() {
        return Err(BodyError::Evaluation);
    }
    Ok((basis.clone(), distance))
}

/// Exact partial derivatives of an offset surface at `(u, v)`.
pub(crate) fn offset_derivatives(
    offset: &OffsetSurface,
    u: f64,
    v: f64,
) -> Result<(Vector3<f64>, Vector3<f64>), BodyError> {
    let (basis, distance) = flattened_offset(offset)?;
    let jet = surface_jet(&basis, u, v)?;
    ocad_geom::offset_first_derivatives(&jet, distance).map_err(|_| BodyError::Evaluation)
}

/// Position, first and second partials, and natural normal of a carried
/// surface.
/// Position, first and second partials, and natural normal at an
/// arbitrary parameter: analytic surfaces extend by their closed forms,
/// splines extend the end polynomial; the other carried surfaces have no
/// extension contract and stay in-domain (the in-domain jet errors
/// outside).
pub(crate) fn surface_jet_extended(
    surface: &Surface,
    u: f64,
    v: f64,
) -> Result<SurfaceJet, BodyError> {
    if let Some(analytic) = surface.analytic() {
        return ocad_geom::analytic_jet(&analytic, u, v).map_err(|_| BodyError::Evaluation);
    }
    match surface {
        Surface::Spline(s) => spline_jet_extended(s, u, v),
        // The extrusion's extension rides the basis curve's own extended
        // evaluation (the mitre pcurves sample the wall carrier past the
        // source trimming).
        Surface::Extrusion(s) => {
            let (basis_point, du) = s.basis_point_and_derivative(u)?;
            let point = basis_point + s.dir * v;
            let duu = s.basis.second_derivative_extended(u)?;
            finish_jet(point, du, s.dir, duu, Vector3::zeros(), Vector3::zeros())
        }
        _ => surface_jet(surface, u, v),
    }
}

pub(crate) fn surface_jet(surface: &Surface, u: f64, v: f64) -> Result<SurfaceJet, BodyError> {
    if let Some(analytic) = surface.analytic() {
        return ocad_geom::analytic_jet(&analytic, u, v).map_err(|_| BodyError::Evaluation);
    }
    match surface {
        Surface::Revolution(s) => {
            let point = s.point(u, v)?;
            let du = s.u_derivative(u, v)?;
            let dv = s.v_derivative(u, v)?;
            let duu = s.uu_derivative(u, v)?;
            let duv = s.uv_derivative(u, v)?;
            let dvv = s.vv_derivative(u, v)?;
            finish_jet(point, du, dv, duu, duv, dvv)
        }
        Surface::Extrusion(s) => {
            let (basis_point, du) = s.basis.point_and_derivative(u)?;
            let point = basis_point + s.dir * v;
            let dv = s.dir;
            let duu = s.uu_derivative(u)?;
            finish_jet(point, du, dv, duu, Vector3::zeros(), Vector3::zeros())
        }
        Surface::Spline(s) => spline_jet(s, u, v),
        _ => Err(BodyError::Evaluation),
    }
}

fn finish_jet(
    point: Point3<f64>,
    du: Vector3<f64>,
    dv: Vector3<f64>,
    duu: Vector3<f64>,
    duv: Vector3<f64>,
    dvv: Vector3<f64>,
) -> Result<SurfaceJet, BodyError> {
    let all_finite = point.iter().all(|value| value.is_finite())
        && [du, dv, duu, duv, dvv]
            .iter()
            .all(|v| v.iter().all(|value| value.is_finite()));
    if !all_finite {
        return Err(BodyError::Evaluation);
    }
    let cross = du.cross(&dv);
    let length = cross.norm();
    if !length.is_finite() || length <= 0.0 {
        return Err(BodyError::Evaluation);
    }
    let normal = cross / length;
    if !normal.iter().all(|value| value.is_finite()) {
        return Err(BodyError::Evaluation);
    }
    Ok(SurfaceJet {
        point,
        du,
        dv,
        duu,
        duv,
        dvv,
        normal,
    })
}

// ---------------------------------------------------------------------------
// Exact rational B-spline surface jet
// ---------------------------------------------------------------------------

/// Largest control span index for `t` over `n` controls, matching the
/// clamped-domain convention of the spline evaluator.
fn find_span(knots: &[f64], n: usize, degree: usize, t: f64) -> usize {
    if t >= knots[n] {
        return n - 1;
    }
    let mut k = degree;
    while k + 1 < n && knots[k + 1] <= t {
        k += 1;
    }
    k
}

fn basis_values(degree: usize, knots: &[f64], t: f64, k: usize) -> Vec<f64> {
    let mut values = vec![0.0; degree + 1];
    values[0] = 1.0;
    for j in 1..=degree {
        let mut saved = 0.0;
        for r in 0..j {
            let denom = knots[k + 1 + r] - knots[k - j + 1 + r];
            let temp = if denom > 0.0 { values[r] / denom } else { 0.0 };
            values[r] = saved + (knots[k + 1 + r] - t) * temp;
            saved = (t - knots[k - j + 1 + r]) * temp;
        }
        values[j] = saved;
    }
    if values.iter().all(|value| *value == 0.0) {
        values[degree] = 1.0;
    }
    values
}

/// Basis function derivatives up to order two on the control window ending
/// at span `k`.
fn basis_derivatives(
    degree: usize,
    knots: &[f64],
    t: f64,
    k: usize,
    max_order: usize,
) -> Vec<Vec<f64>> {
    let max = max_order.min(degree);
    let mut ders = vec![vec![0.0; degree + 1]; max_order + 1];
    let base = basis_values(degree, knots, t, k);
    ders[0].copy_from_slice(&base);
    if max == 0 {
        return ders;
    }
    let degree_one = degree - 1;
    let table1 = basis_values(degree_one, knots, t, k);
    let low1 = k + 1 - degree;
    let n1 = |index: usize| -> f64 {
        if index >= low1 && index < low1 + table1.len() {
            table1[index - low1]
        } else {
            0.0
        }
    };
    let table2 = if max >= 2 && degree >= 2 {
        Some(basis_values(degree - 2, knots, t, k))
    } else {
        None
    };
    let low2 = k + 2 - degree;
    let n2 = |index: usize| -> f64 {
        match &table2 {
            Some(table) if index >= low2 && index < low2 + table.len() => table[index - low2],
            _ => 0.0,
        }
    };
    let denom = |index: usize| -> f64 {
        if index + degree >= knots.len() {
            return 0.0;
        }
        let d = knots[index + degree] - knots[index];
        if d > 0.0 { d } else { 0.0 }
    };
    let t_value = |index: usize| -> f64 {
        let d = denom(index);
        if d > 0.0 { n1(index) / d } else { 0.0 }
    };
    let t_prime = |index: usize| -> f64 {
        if degree < 2 {
            return 0.0;
        }
        let d = denom(index);
        if d <= 0.0 {
            return 0.0;
        }
        let left = {
            let den = knots[index + degree - 1] - knots[index];
            if den > 0.0 { n2(index) / den } else { 0.0 }
        };
        let right = {
            let den = knots[index + degree] - knots[index + 1];
            if den > 0.0 { n2(index + 1) / den } else { 0.0 }
        };
        ((degree - 1) as f64 * (left - right)) / d
    };
    for (j, value) in ders[1].iter_mut().enumerate() {
        let i = k - degree + j;
        *value = degree as f64 * (t_value(i) - t_value(i + 1));
    }
    if max >= 2 {
        for (j, value) in ders[2].iter_mut().enumerate() {
            let i = k - degree + j;
            *value = degree as f64 * (t_prime(i) - t_prime(i + 1));
        }
    }
    ders
}

/// Exact position and partials through order two of a rational B-spline
/// surface, using homogeneous basis derivatives and the quotient rule.
fn spline_jet(
    surface: &ocad_geom::BSplineSurface,
    u: f64,
    v: f64,
) -> Result<SurfaceJet, BodyError> {
    let (u, v) = surface.wrap_parameters(u, v);
    let ((u0, u1), (v0, v1)) = surface.domain();
    if !(u0..=u1).contains(&u) || !(v0..=v1).contains(&v) {
        return Err(BodyError::OutOfDomain);
    }
    spline_jet_extended(surface, u, v)
}

/// The jet at an arbitrary parameter, extending the end polynomial past
/// the clamped domain: the span lookup clamps to the end span, so the
/// clamped-span polynomial evaluates naturally past the trimming (the
/// same extension the offset carriers' basis evaluation uses).
fn spline_jet_extended(
    surface: &ocad_geom::BSplineSurface,
    u: f64,
    v: f64,
) -> Result<SurfaceJet, BodyError> {
    let degree_u = surface.degree_u();
    let degree_v = surface.degree_v();
    let n_u = surface.n_u();
    let n_v = surface.n_v();
    let knots_u = surface.knots_u();
    let knots_v = surface.knots_v();
    let controls = surface.controls();
    let ku = find_span(knots_u, n_u, degree_u, u);
    let kv = find_span(knots_v, n_v, degree_v, v);
    let ders_u = basis_derivatives(degree_u, knots_u, u, ku, 2);
    let ders_v = basis_derivatives(degree_v, knots_v, v, kv, 2);
    let u_start = ku - degree_u;
    let v_start = kv - degree_v;
    let mut homogeneous = [[Vector4::zeros(); 3]; 3];
    for (order_u, row) in homogeneous.iter_mut().enumerate() {
        if order_u > 2.min(degree_u) {
            continue;
        }
        for (order_v, slot) in row.iter_mut().enumerate() {
            if order_u + order_v > 2 || order_v > 2.min(degree_v) {
                continue;
            }
            let mut sum = Vector4::zeros();
            for (ju, bu) in ders_u[order_u].iter().enumerate() {
                let i = u_start + ju;
                for (jv, bv) in ders_v[order_v].iter().enumerate() {
                    if i >= n_u {
                        continue;
                    }
                    let j = v_start + jv;
                    if j >= n_v {
                        continue;
                    }
                    let c = &controls[j * n_u + i];
                    let lift = Vector4::new(c.w * c.x, c.w * c.y, c.w * c.z, c.w);
                    sum += (bu * bv) * lift;
                }
            }
            *slot = sum;
        }
    }
    let h00 = homogeneous[0][0];
    let weight = h00.w;
    if !weight.is_finite() || weight <= 0.0 {
        return Err(BodyError::Evaluation);
    }
    let position = Vector3::new(h00.x, h00.y, h00.z) / weight;
    let point = Point3::from(position);
    let w_u = homogeneous[1][0].w;
    let w_v = homogeneous[0][1].w;
    let a_u = Vector3::new(
        homogeneous[1][0].x,
        homogeneous[1][0].y,
        homogeneous[1][0].z,
    );
    let a_v = Vector3::new(
        homogeneous[0][1].x,
        homogeneous[0][1].y,
        homogeneous[0][1].z,
    );
    let du = (a_u - position * w_u) / weight;
    let dv = (a_v - position * w_v) / weight;
    let w_uu = homogeneous[2][0].w;
    let w_uv = homogeneous[1][1].w;
    let w_vv = homogeneous[0][2].w;
    let a_uu = Vector3::new(
        homogeneous[2][0].x,
        homogeneous[2][0].y,
        homogeneous[2][0].z,
    );
    let a_uv = Vector3::new(
        homogeneous[1][1].x,
        homogeneous[1][1].y,
        homogeneous[1][1].z,
    );
    let a_vv = Vector3::new(
        homogeneous[0][2].x,
        homogeneous[0][2].y,
        homogeneous[0][2].z,
    );
    let duu = (a_uu - 2.0 * du * w_u - position * w_uu) / weight;
    let duv = (a_uv - du * w_v - dv * w_u - position * w_uv) / weight;
    let dvv = (a_vv - 2.0 * dv * w_v - position * w_vv) / weight;
    finish_jet(point, du, dv, duu, duv, dvv)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::Matrix3;
    use ocad_geom::{BSplineSurface, Circle3, Cone, Cylinder, Line3, Plane, Sphere, Torus};
    use ocad_math::Rigid3;

    fn cylinder(radius: f64) -> Surface {
        Surface::Cylinder(
            Cylinder::try_new(
                Point3::origin(),
                Vector3::new(0.0, 0.0, 1.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                radius,
            )
            .unwrap(),
        )
    }

    fn close_vector(a: Vector3<f64>, b: Vector3<f64>, tolerance: f64) -> bool {
        (a - b).norm() <= tolerance
    }

    #[test]
    fn analytic_offset_derivatives_match_geom_shape_operator() {
        let cases: [Surface; 5] = [
            Surface::Plane(
                Plane::try_new(
                    Point3::origin(),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                )
                .unwrap(),
            ),
            cylinder(2.0),
            Surface::Cone(
                Cone::try_new(
                    Point3::origin(),
                    Vector3::new(0.0, 0.0, 1.0),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                    std::f64::consts::FRAC_PI_4,
                )
                .unwrap(),
            ),
            Surface::Sphere(
                Sphere::try_new(
                    Point3::new(1.0, 0.0, 0.0),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                    Vector3::new(0.0, 0.0, 1.0),
                    2.5,
                )
                .unwrap(),
            ),
            Surface::Torus(
                Torus::try_new(
                    Point3::origin(),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                    Vector3::new(0.0, 0.0, 1.0),
                    5.0,
                    1.5,
                )
                .unwrap(),
            ),
        ];
        for surface in cases {
            let analytic = surface.analytic().unwrap();
            let distance = 0.75;
            let offset = Surface::Offset(Box::new(OffsetSurface {
                basis: surface.clone(),
                distance,
            }));
            for &(u, v) in &[(0.4, 0.7), (1.3, 2.1)] {
                let base_jet = ocad_geom::analytic_jet(&analytic, u, v).unwrap();
                let expected = ocad_geom::offset_first_derivatives(&base_jet, distance).unwrap();
                let got = offset.derivatives(u, v).unwrap();
                assert!(
                    close_vector(got.0, expected.0, 1e-12),
                    "du mismatch {got:?} vs {expected:?}"
                );
                assert!(
                    close_vector(got.1, expected.1, 1e-12),
                    "dv mismatch {got:?} vs {expected:?}"
                );
            }
        }
    }

    #[test]
    fn nested_offsets_collapse_to_the_summed_distance() {
        let base = Surface::Spline(
            BSplineSurface::try_new(
                2,
                2,
                vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                vec![
                    Vector4::new(0.0, 0.0, 0.0, 1.0),
                    Vector4::new(1.0, 0.0, 0.0, 1.0),
                    Vector4::new(2.0, 0.0, 0.0, 1.0),
                    Vector4::new(0.0, 1.0, 0.5, 1.0),
                    Vector4::new(1.0, 1.0, 1.0, 1.0),
                    Vector4::new(2.0, 1.0, 0.5, 1.0),
                    Vector4::new(0.0, 2.0, 1.0, 1.0),
                    Vector4::new(1.0, 2.0, 0.0, 1.0),
                    Vector4::new(2.0, 2.0, 1.0, 1.0),
                ],
            )
            .unwrap(),
        );
        let inner = Surface::Offset(Box::new(OffsetSurface {
            basis: base.clone(),
            distance: 0.4,
        }));
        let outer = Surface::Offset(Box::new(OffsetSurface {
            basis: inner.clone(),
            distance: -0.15,
        }));
        let flat = Surface::Offset(Box::new(OffsetSurface {
            basis: base,
            distance: 0.25,
        }));
        for &(u, v) in &[(0.2, 0.3), (0.8, 0.5)] {
            let outer_p = outer.point(u, v).unwrap();
            let flat_p = flat.point(u, v).unwrap();
            assert!(
                (outer_p - flat_p).norm() < 1e-11,
                "{outer_p:?} vs {flat_p:?}"
            );
            let outer_d = outer.derivatives(u, v).unwrap();
            let flat_d = flat.derivatives(u, v).unwrap();
            assert!(close_vector(outer_d.0, flat_d.0, 1e-11));
            assert!(close_vector(outer_d.1, flat_d.1, 1e-11));
        }
        let Surface::Offset(outer_payload) = &outer else {
            panic!("expected offset");
        };
        let normalized = outer_payload.flattened().unwrap();
        assert_eq!(normalized.distance, 0.25);
        assert_eq!(normalized.basis, flat_payload(&flat));
    }

    fn flat_payload(surface: &Surface) -> Surface {
        match surface {
            Surface::Offset(offset) => offset.basis.clone(),
            other => other.clone(),
        }
    }

    #[test]
    fn spline_jet_matches_first_derivatives_and_small_step_second_derivatives() {
        let surface = BSplineSurface::try_new(
            2,
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                Vector4::new(0.0, 0.0, 0.0, 1.0),
                Vector4::new(1.0, 0.0, 0.5, 1.2),
                Vector4::new(2.0, 0.0, 0.2, 1.0),
                Vector4::new(0.0, 1.0, 0.5, 1.0),
                Vector4::new(1.0, 1.0, 1.4, 0.8),
                Vector4::new(2.0, 1.0, 0.5, 1.3),
                Vector4::new(0.0, 2.0, 1.0, 1.1),
                Vector4::new(1.0, 2.0, 0.0, 1.0),
                Vector4::new(2.0, 2.0, 1.0, 0.9),
            ],
        )
        .unwrap();
        let step = 1e-5;
        for &(u, v) in &[(0.3, 0.4), (0.7, 0.2)] {
            let jet = spline_jet(&surface, u, v).unwrap();
            let (du, dv) = surface.derivatives(u, v).unwrap();
            assert!(close_vector(jet.du, du, 1e-11));
            assert!(close_vector(jet.dv, dv, 1e-11));
            let jet_up = spline_jet(&surface, u + step, v).unwrap();
            let jet_um = spline_jet(&surface, u - step, v).unwrap();
            let duu = (jet_up.du - jet_um.du) / (2.0 * step);
            let duv = (jet_up.dv - jet_um.dv) / (2.0 * step);
            assert!(
                close_vector(jet.duu, duu, 1e-5),
                "{:?} vs {:?}",
                jet.duu,
                duu
            );
            assert!(
                close_vector(jet.duv, duv, 1e-5),
                "{:?} vs {:?}",
                jet.duv,
                duv
            );
            let jet_vp = spline_jet(&surface, u, v + step).unwrap();
            let jet_vm = spline_jet(&surface, u, v - step).unwrap();
            let dvv = (jet_vp.dv - jet_vm.dv) / (2.0 * step);
            assert!(
                close_vector(jet.dvv, dvv, 1e-5),
                "{:?} vs {:?}",
                jet.dvv,
                dvv
            );
        }
    }

    #[test]
    fn revolution_extrusion_and_spline_offsets_match_small_step_points() {
        let circle = crate::Curve3::Circle(
            Circle3::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                2.0,
            )
            .unwrap(),
        );
        let revolution = Surface::Revolution(
            crate::RevolutionSurface::try_new(
                circle,
                Point3::origin(),
                Vector3::new(0.0, 0.0, 1.0),
            )
            .unwrap(),
        );
        let line = crate::Curve3::Line(
            Line3::try_new(Point3::origin(), Vector3::new(1.0, 0.0, 0.0)).unwrap(),
        );
        let extrusion = Surface::Extrusion(
            crate::ExtrusionSurface::try_new(line, Vector3::new(0.0, 0.0, 1.0)).unwrap(),
        );
        let spline = Surface::Spline(
            BSplineSurface::try_new(
                2,
                2,
                vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                vec![
                    Vector4::new(0.0, 0.0, 0.0, 1.0),
                    Vector4::new(1.0, 0.0, 0.0, 1.0),
                    Vector4::new(2.0, 0.0, 0.0, 1.0),
                    Vector4::new(0.0, 1.0, 0.5, 1.0),
                    Vector4::new(1.0, 1.0, 1.0, 1.0),
                    Vector4::new(2.0, 1.0, 0.5, 1.0),
                    Vector4::new(0.0, 2.0, 1.0, 1.0),
                    Vector4::new(1.0, 2.0, 0.0, 1.0),
                    Vector4::new(2.0, 2.0, 1.0, 1.0),
                ],
            )
            .unwrap(),
        );
        let distance = 0.3;
        let step = 1e-5;
        for (surface, u, v) in [
            (revolution, 0.7, 1.1),
            (extrusion, 1.3, 0.6),
            (spline.clone(), 0.4, 0.6),
        ] {
            let offset = Surface::Offset(Box::new(OffsetSurface {
                basis: surface,
                distance,
            }));
            let (du, dv) = offset.derivatives(u, v).unwrap();
            let p_up = offset.point(u + step, v).unwrap();
            let p_um = offset.point(u - step, v).unwrap();
            assert!(close_vector(du, (p_up - p_um) / (2.0 * step), 1e-6));
            let p_vp = offset.point(u, v + step).unwrap();
            let p_vm = offset.point(u, v - step).unwrap();
            assert!(close_vector(dv, (p_vp - p_vm) / (2.0 * step), 1e-6));
        }
        let moved = spline.transformed(&Rigid3::new(
            Matrix3::identity(),
            Vector3::new(1.0, 2.0, 3.0),
        ));
        let offset = Surface::Offset(Box::new(OffsetSurface {
            basis: moved,
            distance,
        }));
        let _ = offset.derivatives(0.5, 0.5).unwrap();
    }
}
