//! Offset working nets over B-spline surfaces (OS-B).
//!
//! The exact offset definition of a surface `S` by a signed distance `d` is
//! `O(u, v) = S(u, v) + d * normalize(S_u x S_v)`. Analytic B-spline forms
//! (plane, cylinder, cone, sphere, torus) are offset exactly in their own
//! rational B-spline space; general surfaces get a bicubic non-rational
//! B-spline working net `G` that interpolates exact offset points at the
//! Greville abscissae of its knot vectors and is refined adaptively.
//!
//! Fitting follows the reference Greville interpolation and Bernstein
//! Elber-Cohen bound design, and the base-basis fitting and regularity
//! classification of the reference implementations; provenance is recorded
//! in docs/offset-shell-design.md. The certificate here is a skeleton:
//! floating-point coefficients are padded with a conservative rounding
//! margin; M4 replaces it with a strict interval/running-error certificate.

use nalgebra::{Matrix3, Point3, Vector3, Vector4};
use ocad_geom::bspl_ops::{KnotInsertion, insert_knots};
use ocad_geom::{BSplineSurface, CurvatureClass, SurfaceJet, principal_curvatures};
use ocad_math::Tolerances;
use ocad_math::deterministic::atan;
use thiserror::Error;

/// Maximum refinement rounds after the initial Greville fit.
pub const MAX_ROUNDS: usize = 14;
/// Maximum spans per parameter direction.
pub const MAX_SPANS: usize = 2048;
/// Maximum Bernstein degree admitted by the certificate polynomials.
pub const MAX_BERNSTEIN_DEGREE: usize = 128;

/// Accuracy class of an offset working net.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OffsetAccuracy {
    /// Exact analytic same-family offset; the bound is zero to rounding.
    Exact,
    /// Approximation with a proven error bound (skeleton certificate).
    Certified,
    /// Approximation with a measured error bound only.
    Uncertified,
}

/// Exact offset definition carried beside the working net.
#[derive(Debug, Clone, PartialEq)]
pub struct OffsetDefinition {
    /// Base B-spline surface.
    pub basis: BSplineSurface,
    /// Signed offset distance along the base parametrization normal.
    pub distance: f64,
}

impl OffsetDefinition {
    /// Exact offset point and base parametrization unit normal at `(u, v)`.
    pub fn point_and_normal(
        &self,
        u: f64,
        v: f64,
    ) -> Result<(Point3<f64>, Vector3<f64>), OffsetNetError> {
        let jet = spline_jet(&self.basis, u, v)?;
        Ok((jet.point + jet.normal * self.distance, jet.normal))
    }
}

/// A fitted offset working net with its accuracy record and definition.
#[derive(Debug, Clone, PartialEq)]
pub struct OffsetNet {
    /// Working B-spline surface over the base parameter domain.
    pub surface: BSplineSurface,
    /// Certified upper bound or measured maximum error, depending on accuracy.
    pub bound: f64,
    /// Accuracy class of this net.
    pub accuracy: OffsetAccuracy,
    /// Exact offset definition the net approximates.
    pub definition: OffsetDefinition,
}

impl OffsetNet {
    /// Distance between the working net and the exact outline at `(u, v)`.
    pub fn error_at(&self, u: f64, v: f64) -> Result<f64, OffsetNetError> {
        let (exact, _) = self.definition.point_and_normal(u, v)?;
        let point = self
            .surface
            .point(u, v)
            .map_err(|_| OffsetNetError::Evaluation)?;
        Ok((point - exact).norm())
    }

    /// Maximum sampled error over a deterministic interior grid of `samples`
    /// points per direction.
    pub fn max_sampled_error(&self, samples: usize) -> Result<f64, OffsetNetError> {
        if samples == 0 {
            return Err(OffsetNetError::InvalidInput {
                reason: "sample count must be positive",
            });
        }
        let ((u0, u1), (v0, v1)) = self.surface.domain();
        if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite())
            || u1 <= u0
            || v1 <= v0
        {
            return Err(OffsetNetError::InvalidInput {
                reason: "degenerate surface domain",
            });
        }
        let mut maximum = 0.0f64;
        for iu in 0..samples {
            let u = u0 + (u1 - u0) * ((iu as f64 + 0.5) / samples as f64);
            for iv in 0..samples {
                let v = v0 + (v1 - v0) * ((iv as f64 + 0.5) / samples as f64);
                maximum = maximum.max(self.error_at(u, v)?);
            }
        }
        Ok(maximum)
    }
}

/// Options for [`offset_bspline_with_options`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OffsetNetOptions {
    /// Require a certified Bernstein bound instead of a measured error.
    pub certify: bool,
    /// Maximum adaptive refinement rounds after the initial fit.
    pub max_rounds: usize,
    /// Maximum spans per direction.
    pub max_spans: usize,
}

impl Default for OffsetNetOptions {
    fn default() -> Self {
        Self {
            certify: false,
            max_rounds: MAX_ROUNDS,
            max_spans: MAX_SPANS,
        }
    }
}

/// Typed failures of offset working-net construction.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum OffsetNetError {
    /// The input parameters or geometry cannot be evaluated.
    #[error("invalid offset-net input: {reason}")]
    InvalidInput {
        /// Short reason.
        reason: &'static str,
    },
    /// Geometry evaluation failed.
    #[error("geometry evaluation failed")]
    Evaluation,
    /// The offset folds inside the domain.
    #[error("offset at distance {distance} folds the surface; maximum safe distance is {max_safe}")]
    Folded {
        /// Requested signed distance.
        distance: f64,
        /// Estimated maximum safe distance magnitude.
        max_safe: f64,
    },
    /// The offset collapses to a spine or focal point inside the domain.
    #[error(
        "offset at distance {distance} collapses the surface; maximum safe distance is {max_safe}"
    )]
    Collapsed {
        /// Requested signed distance.
        distance: f64,
        /// Estimated maximum safe distance magnitude.
        max_safe: f64,
    },
    /// The fit or certificate could not finish inside its budget.
    #[error("offset net was not certified: {reason}")]
    NotCertified {
        /// Short reason.
        reason: &'static str,
        /// Maximum safe distance when known.
        max_safe: Option<f64>,
        /// Best measured approximation error from the last completed
        /// refinement round, when a fit and scan ran. Callers that carry the
        /// exact offset definition can downgrade to an uncertified record
        /// with this bound instead of rejecting the (regular) geometry.
        measured: Option<f64>,
    },
}

/// Builds an offset working net with the default options (`certify = false`).
pub fn offset_bspline(
    surface: &BSplineSurface,
    distance: f64,
    tolerance: &Tolerances,
    certify: bool,
) -> Result<OffsetNet, OffsetNetError> {
    let options = OffsetNetOptions {
        certify,
        ..OffsetNetOptions::default()
    };
    offset_bspline_with_options(surface, distance, tolerance, &options)
}

/// Builds an offset working net for `surface` at signed `distance`.
///
/// Analytic B-spline forms return an exact same-family net. General
/// surfaces get a bicubic Greville-interpolated net refined until the
/// measured error (or certified bound) is within `tolerance.linear`.
pub fn offset_bspline_with_options(
    surface: &BSplineSurface,
    distance: f64,
    tolerance: &Tolerances,
    options: &OffsetNetOptions,
) -> Result<OffsetNet, OffsetNetError> {
    if !distance.is_finite() || !tolerance.linear.is_finite() || tolerance.linear <= 0.0 {
        return Err(OffsetNetError::InvalidInput {
            reason: "offset distance and tolerance must be finite and tolerance positive",
        });
    }
    let ((u0, u1), (v0, v1)) = surface.domain();
    if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite())
        || u1 <= u0
        || v1 <= v0
    {
        return Err(OffsetNetError::InvalidInput {
            reason: "surface domain is not finite and non-degenerate",
        });
    }
    if options.max_spans == 0 {
        return Err(OffsetNetError::InvalidInput {
            reason: "span budget must be positive",
        });
    }
    let definition = OffsetDefinition {
        basis: surface.clone(),
        distance,
    };
    if distance == 0.0 {
        return Ok(OffsetNet {
            surface: surface.clone(),
            bound: 0.0,
            accuracy: OffsetAccuracy::Exact,
            definition,
        });
    }
    check_regularity(surface, distance, tolerance)?;
    if let Some(shape) = recognize_analytic(surface) {
        if let Some(exact) = exact_analytic_net(surface, &shape, distance) {
            return Ok(OffsetNet {
                surface: exact,
                bound: 0.0,
                accuracy: OffsetAccuracy::Exact,
                definition,
            });
        }
    }
    generic_offset_net(surface, distance, tolerance, options, definition)
}

// ---------------------------------------------------------------------------
// Local B-spline jet evaluation (exact rational basis derivatives)
// ---------------------------------------------------------------------------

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

fn basis_derivatives(
    degree: usize,
    knots: &[f64],
    t: f64,
    k: usize,
    max_order: usize,
) -> Vec<Vec<f64>> {
    let max = max_order.min(degree);
    let mut ders = vec![vec![0.0; degree + 1]; max_order + 1];
    ders[0] = basis_values(degree, knots, t, k);
    if max == 0 {
        return ders;
    }
    let table1 = basis_values(degree - 1, knots, t, k);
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

fn spline_jet(surface: &BSplineSurface, u: f64, v: f64) -> Result<SurfaceJet, OffsetNetError> {
    let (u, v) = surface.wrap_parameters(u, v);
    let ((u0, u1), (v0, v1)) = surface.domain();
    if !(u0..=u1).contains(&u) || !(v0..=v1).contains(&v) {
        return Err(OffsetNetError::Evaluation);
    }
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
    let mut homogeneous = [[Vector4::<f64>::zeros(); 3]; 3];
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
                if i >= n_u {
                    continue;
                }
                for (jv, bv) in ders_v[order_v].iter().enumerate() {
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
        return Err(OffsetNetError::Evaluation);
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
    let all_finite = point.iter().all(|value| value.is_finite())
        && [du, dv, duu, duv, dvv]
            .iter()
            .all(|v| v.iter().all(|value| value.is_finite()));
    if !all_finite {
        return Err(OffsetNetError::Evaluation);
    }
    let cross = du.cross(&dv);
    let length = cross.norm();
    if !length.is_finite() || length <= 0.0 {
        return Err(OffsetNetError::Evaluation);
    }
    let normal = cross / length;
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
// Fold and collapse sampling
// ---------------------------------------------------------------------------

fn check_regularity(
    surface: &BSplineSurface,
    distance: f64,
    tolerance: &Tolerances,
) -> Result<(), OffsetNetError> {
    const SAMPLES: usize = 17;
    let ((u0, u1), (v0, v1)) = surface.domain();
    let mut max_safe = f64::INFINITY;
    let mut regular = false;
    let mut inverted = false;
    let mut collapsed = false;
    let mut folded = false;
    for iu in 0..SAMPLES {
        let u = u0 + (u1 - u0) * ((iu as f64 + 0.5) / SAMPLES as f64);
        for iv in 0..SAMPLES {
            let v = v0 + (v1 - v0) * ((iv as f64 + 0.5) / SAMPLES as f64);
            let jet = spline_jet(surface, u, v)?;
            let curvatures = principal_curvatures(&jet).map_err(|_| OffsetNetError::Evaluation)?;
            let radius = curvatures.min_curvature_radius();
            if radius.is_finite() {
                max_safe = max_safe.min(radius);
            }
            match curvatures.classify_offset(distance, tolerance) {
                CurvatureClass::Regular => regular = true,
                CurvatureClass::Inverted => inverted = true,
                CurvatureClass::Spine => collapsed = true,
                CurvatureClass::Folds => folded = true,
            }
        }
    }
    let safe = if max_safe.is_finite() {
        max_safe
    } else {
        distance.abs()
    };
    if collapsed {
        return Err(OffsetNetError::Collapsed {
            distance,
            max_safe: safe,
        });
    }
    if folded || (regular && inverted) {
        return Err(OffsetNetError::Folded {
            distance,
            max_safe: safe,
        });
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Analytic recognition and exact same-family offsets
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy)]
struct Sample {
    point: Point3<f64>,
    normal: Vector3<f64>,
}

#[derive(Debug, Clone)]
enum AnalyticShape {
    Plane {
        normal: Vector3<f64>,
    },
    Cylinder {
        axis_origin: Point3<f64>,
        axis: Vector3<f64>,
        normal_sign: f64,
    },
    Cone {
        apex: Point3<f64>,
        axis: Vector3<f64>,
        semi_angle: f64,
        normal_sign: f64,
    },
    Sphere {
        center: Point3<f64>,
        normal_sign: f64,
    },
    Torus {
        center: Point3<f64>,
        axis: Vector3<f64>,
        major: f64,
        normal_sign: f64,
    },
}

impl AnalyticShape {
    fn normal_at(&self, point: Point3<f64>) -> Option<Vector3<f64>> {
        match self {
            Self::Plane { normal } => Some(*normal),
            Self::Cylinder {
                axis_origin,
                axis,
                normal_sign,
                ..
            } => {
                let vector = point - axis_origin;
                let radial = vector - axis * vector.dot(axis);
                let length = radial.norm();
                if !(length.is_finite() && length > 0.0) {
                    return None;
                }
                Some(radial / length * (*normal_sign))
            }
            Self::Cone {
                apex,
                axis,
                semi_angle,
                normal_sign,
            } => {
                let vector = point - apex;
                let axial = vector.dot(axis);
                let radial = vector - axis * axial;
                let length = radial.norm();
                if !(length.is_finite() && length > 0.0) {
                    return None;
                }
                let radial_unit = radial / length;
                let (sin_a, cos_a) = (
                    ocad_math::deterministic::sin(*semi_angle),
                    ocad_math::deterministic::cos(*semi_angle),
                );
                let canonical = radial_unit * cos_a - axis * sin_a;
                Some(canonical * (*normal_sign))
            }
            Self::Sphere {
                center,
                normal_sign,
                ..
            } => {
                let radial = point - center;
                let length = radial.norm();
                if !(length.is_finite() && length > 0.0) {
                    return None;
                }
                Some(radial / length * (*normal_sign))
            }
            Self::Torus {
                center,
                axis,
                major,
                normal_sign,
            } => {
                let vector = point - center;
                let axial = vector.dot(axis);
                let radial_vec = vector - axis * axial;
                let radial_length = radial_vec.norm();
                if !(radial_length.is_finite() && radial_length > 0.0) {
                    return None;
                }
                let radial_unit = radial_vec / radial_length;
                let tube_center = center + radial_unit * *major;
                let tube = point - tube_center;
                let tube_length = tube.norm();
                if !(tube_length.is_finite() && tube_length > 0.0) {
                    return None;
                }
                Some(tube / tube_length * (*normal_sign))
            }
        }
    }

    fn offset_point(&self, point: Point3<f64>, distance: f64) -> Option<Point3<f64>> {
        let normal = self.normal_at(point)?;
        Some(point + normal * distance)
    }
}

fn sample_surface(surface: &BSplineSurface, count: usize) -> Option<Vec<Sample>> {
    let ((u0, u1), (v0, v1)) = surface.domain();
    if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite())
        || u1 <= u0
        || v1 <= v0
        || count < 2
    {
        return None;
    }
    let mut samples = Vec::with_capacity(count * count);
    for iu in 0..count {
        let u = u0 + (u1 - u0) * ((iu as f64 + 0.5) / count as f64);
        for iv in 0..count {
            let v = v0 + (v1 - v0) * ((iv as f64 + 0.5) / count as f64);
            let jet = spline_jet(surface, u, v).ok()?;
            samples.push(Sample {
                point: jet.point,
                normal: jet.normal,
            });
        }
    }
    Some(samples)
}

fn recognize_analytic(surface: &BSplineSurface) -> Option<AnalyticShape> {
    let samples = sample_surface(surface, 11)?;
    let points: Vec<Point3<f64>> = samples.iter().map(|sample| sample.point).collect();
    let scale = samples
        .iter()
        .map(|sample| sample.point.coords.norm())
        .fold(0.0f64, f64::max)
        .max(1.0);
    let tolerance = 2048.0 * f64::EPSILON * scale;
    let angle_tolerance = (tolerance / scale).sqrt().max(256.0 * f64::EPSILON);

    if let Some((_origin, normal)) = fit_plane(&points, tolerance) {
        let signed = samples
            .iter()
            .map(|sample| sample.normal.dot(&normal))
            .fold(0.0f64, |sum, value| sum + value)
            .signum();
        if signed != 0.0 && normals_aligned(&samples, |_| normal * signed, angle_tolerance) {
            return Some(AnalyticShape::Plane {
                normal: normal * signed,
            });
        }
    }
    if let Some((center, _radius)) = fit_sphere(&points, tolerance) {
        let first = samples.first()?;
        let radial = (first.point - center).normalize();
        let signed = first.normal.dot(&radial).signum();
        if signed != 0.0
            && normals_aligned(
                &samples,
                |sample| (sample.point - center).normalize() * signed,
                angle_tolerance,
            )
        {
            return Some(AnalyticShape::Sphere {
                center,
                normal_sign: signed,
            });
        }
    }
    if let Some((axis_origin, axis, _radius)) = fit_cylinder(&samples, tolerance) {
        let first = samples.first()?;
        let moved = first.point - axis_origin;
        let radial = moved - axis * moved.dot(&axis);
        let radial = radial / radial.norm();
        let signed = first.normal.dot(&radial).signum();
        if signed != 0.0
            && normals_aligned(
                &samples,
                |sample| {
                    let vector = sample.point - axis_origin;
                    let radial = vector - axis * vector.dot(&axis);
                    radial / radial.norm() * signed
                },
                angle_tolerance,
            )
        {
            return Some(AnalyticShape::Cylinder {
                axis_origin,
                axis,
                normal_sign: signed,
            });
        }
    }
    if let Some((apex, axis, semi_angle)) = fit_cone(&samples, tolerance) {
        let first = samples.first()?;
        let canonical = cone_normal_at(apex, axis, semi_angle, first.point)?;
        let signed = first.normal.dot(&canonical).signum();
        if signed != 0.0
            && normals_aligned(
                &samples,
                |sample| {
                    cone_normal_at(apex, axis, semi_angle, sample.point)
                        .map(|normal| normal * signed)
                        .unwrap_or(Vector3::zeros())
                },
                angle_tolerance,
            )
        {
            return Some(AnalyticShape::Cone {
                apex,
                axis,
                semi_angle,
                normal_sign: signed,
            });
        }
    }
    if let Some((center, axis, major, minor)) = fit_torus(surface, &samples, tolerance) {
        let first = samples.first()?;
        let canonical = torus_normal_at(center, axis, major, minor, first.point)?;
        let signed = first.normal.dot(&canonical).signum();
        if signed != 0.0
            && normals_aligned(
                &samples,
                |sample| {
                    torus_normal_at(center, axis, major, minor, sample.point)
                        .map(|normal| normal * signed)
                        .unwrap_or(Vector3::zeros())
                },
                angle_tolerance,
            )
        {
            return Some(AnalyticShape::Torus {
                center,
                axis,
                major,
                normal_sign: signed,
            });
        }
    }
    None
}

fn normals_aligned(
    samples: &[Sample],
    expected: impl Fn(&Sample) -> Vector3<f64>,
    tolerance: f64,
) -> bool {
    samples.iter().all(|sample| {
        let wanted = expected(sample);
        wanted.iter().all(|value| value.is_finite()) && (wanted - sample.normal).norm() <= tolerance
    })
}

fn cone_normal_at(
    apex: Point3<f64>,
    axis: Vector3<f64>,
    semi_angle: f64,
    point: Point3<f64>,
) -> Option<Vector3<f64>> {
    let vector = point - apex;
    let axial = vector.dot(&axis);
    let radial = vector - axis * axial;
    let length = radial.norm();
    if !(length.is_finite() && length > 0.0) {
        return None;
    }
    let radial_unit = radial / length;
    let (sin_a, cos_a) = (
        ocad_math::deterministic::sin(semi_angle),
        ocad_math::deterministic::cos(semi_angle),
    );
    Some(radial_unit * cos_a - axis * sin_a)
}

fn torus_normal_at(
    center: Point3<f64>,
    axis: Vector3<f64>,
    major: f64,
    minor: f64,
    point: Point3<f64>,
) -> Option<Vector3<f64>> {
    let _ = minor;
    let vector = point - center;
    let axial = vector.dot(&axis);
    let radial_vec = vector - axis * axial;
    let radial_length = radial_vec.norm();
    if !(radial_length.is_finite() && radial_length > 0.0) {
        return None;
    }
    let radial_unit = radial_vec / radial_length;
    let tube_center = center + radial_unit * major;
    let tube = point - tube_center;
    let tube_length = tube.norm();
    if !(tube_length.is_finite() && tube_length > 0.0) {
        return None;
    }
    Some(tube / tube_length)
}

fn orthonormal_basis(axis: &Vector3<f64>) -> (Vector3<f64>, Vector3<f64>) {
    let trial = if axis.x.abs() < 0.9 {
        Vector3::new(1.0, 0.0, 0.0)
    } else {
        Vector3::new(0.0, 1.0, 0.0)
    };
    let projected = trial - axis * axis.dot(&trial);
    let first = projected / projected.norm();
    (first, axis.cross(&first))
}

fn fit_plane(points: &[Point3<f64>], tolerance: f64) -> Option<(Point3<f64>, Vector3<f64>)> {
    if points.len() < 3 {
        return None;
    }
    let p0 = points[0];
    let mut farthest = (0.0f64, 0usize);
    for (index, point) in points.iter().enumerate() {
        let distance = (point - p0).norm_squared();
        if distance > farthest.0 {
            farthest = (distance, index);
        }
    }
    let p1 = points[farthest.1];
    let base = (p1 - p0).norm();
    if !(base.is_finite() && base > tolerance) {
        return None;
    }
    let along = (p1 - p0) / base;
    let mut height = (0.0f64, 0usize);
    for (index, point) in points.iter().enumerate() {
        let vector = point - p0;
        let offset = vector - along * along.dot(&vector);
        let distance = offset.norm();
        if distance > height.0 {
            height = (distance, index);
        }
    }
    if !(height.0.is_finite() && height.0 > tolerance) {
        return None;
    }
    let p2 = points[height.1];
    let cross = (p1 - p0).cross(&(p2 - p0));
    let length = cross.norm();
    if !(length.is_finite() && length > 0.0) {
        return None;
    }
    let normal = cross / length;
    for point in points {
        let distance = normal.dot(&(point - p0)).abs();
        if !distance.is_finite() || distance > tolerance {
            return None;
        }
    }
    Some((p0, normal))
}

fn axis_from_normals(samples: &[Sample]) -> Option<Vector3<f64>> {
    if samples.len() < 3 {
        return None;
    }
    let mean = samples
        .iter()
        .fold(Vector3::zeros(), |sum, sample| sum + sample.normal)
        / samples.len() as f64;
    let spread = samples
        .iter()
        .map(|sample| (sample.normal - mean).norm())
        .fold(0.0f64, f64::max);
    if !(spread.is_finite() && spread > 1.0e-7) {
        return None;
    }
    let mut covariance = Matrix3::zeros();
    for sample in samples {
        let delta = sample.normal - mean;
        covariance += delta * delta.transpose();
    }
    let eigen = covariance.symmetric_eigen();
    let mut best = 0usize;
    let mut smallest = f64::INFINITY;
    for index in 0..3 {
        let value = eigen.eigenvalues[index];
        if value < smallest {
            smallest = value;
            best = index;
        }
    }
    if !smallest.is_finite() {
        return None;
    }
    let axis = eigen.eigenvectors.column(best).into_owned();
    let length = axis.norm();
    if !(length.is_finite() && length > 0.0) {
        return None;
    }
    Some(axis / length)
}

fn fit_cylinder(samples: &[Sample], tolerance: f64) -> Option<(Point3<f64>, Vector3<f64>, f64)> {
    let axis = axis_from_normals(samples)?;
    let (e1, e2) = orthonormal_basis(&axis);
    let reference = samples[0].point;
    let mut scale = 0.0f64;
    for sample in samples {
        let vector = sample.point - reference;
        scale = scale.max(vector.dot(&e1).abs()).max(vector.dot(&e2).abs());
    }
    if !(scale.is_finite() && scale > tolerance) {
        return None;
    }
    let mut matrix = Matrix3::zeros();
    let mut rhs = Vector3::zeros();
    for sample in samples {
        let vector = sample.point - reference;
        let x = vector.dot(&e1) / scale;
        let y = vector.dot(&e2) / scale;
        let value = x * x + y * y;
        let row = Vector3::new(2.0 * x, 2.0 * y, 1.0);
        matrix += row * row.transpose();
        rhs += row * value;
    }
    let determinant = matrix.determinant();
    if !determinant.is_finite() || determinant.abs() < 1.0e-18 {
        return None;
    }
    let solution = matrix.lu().solve(&rhs)?;
    if !solution.iter().all(|value| value.is_finite()) {
        return None;
    }
    let origin = reference + e1 * (solution.x * scale) + e2 * (solution.y * scale);
    let mut sum_radius = 0.0f64;
    for sample in samples {
        let vector = sample.point - origin;
        let radial = vector - axis * vector.dot(&axis);
        let radius = radial.norm();
        if !radius.is_finite() {
            return None;
        }
        sum_radius += radius;
    }
    let radius = sum_radius / samples.len() as f64;
    if !(radius.is_finite() && radius > tolerance) {
        return None;
    }
    for sample in samples {
        let vector = sample.point - origin;
        let radial = vector - axis * vector.dot(&axis);
        let deviation = (radial.norm() - radius).abs();
        if !deviation.is_finite() || deviation > tolerance {
            return None;
        }
    }
    Some((origin, axis, radius))
}

fn fit_sphere(points: &[Point3<f64>], tolerance: f64) -> Option<(Point3<f64>, f64)> {
    if points.len() < 4 {
        return None;
    }
    let p0 = points[0];
    let scale = points
        .iter()
        .map(|point| (point - p0).norm())
        .fold(0.0f64, f64::max);
    if !(scale.is_finite() && scale > tolerance) {
        return None;
    }
    let mut matrix = Matrix3::zeros();
    let mut rhs = Vector3::zeros();
    for point in points.iter().skip(1) {
        let q = (point - p0) / scale;
        let value = q.norm_squared();
        let row = q * 2.0;
        matrix += row * row.transpose();
        rhs += row * value;
    }
    let determinant = matrix.determinant();
    if !determinant.is_finite() || determinant.abs() < 1.0e-18 {
        return None;
    }
    let solution = matrix.lu().solve(&rhs)?;
    if !solution.iter().all(|value| value.is_finite()) {
        return None;
    }
    let center = p0 + solution * scale;
    let mut sum_radius = 0.0f64;
    for point in points {
        let radius = (point - center).norm();
        if !radius.is_finite() {
            return None;
        }
        sum_radius += radius;
    }
    let radius = sum_radius / points.len() as f64;
    if !(radius.is_finite() && radius > tolerance) {
        return None;
    }
    for point in points {
        let deviation = ((point - center).norm() - radius).abs();
        if !deviation.is_finite() || deviation > tolerance {
            return None;
        }
    }
    Some((center, radius))
}

fn fit_cone(samples: &[Sample], tolerance: f64) -> Option<(Point3<f64>, Vector3<f64>, f64)> {
    let axis_candidate = axis_from_normals(samples)?;
    let mut matrix = Matrix3::zeros();
    let mut rhs = Vector3::zeros();
    for sample in samples {
        let row = sample.normal;
        matrix += row * row.transpose();
        rhs += row * row.dot(&sample.point.coords);
    }
    let determinant = matrix.determinant();
    if !determinant.is_finite() || determinant.abs() < 1.0e-18 {
        return None;
    }
    let solution = matrix.lu().solve(&rhs)?;
    if !solution.iter().all(|value| value.is_finite()) {
        return None;
    }
    let apex = Point3::from(solution);
    let mut axis = axis_candidate;
    let mean_axial: f64 = samples
        .iter()
        .map(|sample| (sample.point - apex).dot(&axis))
        .sum();
    if mean_axial < 0.0 {
        axis = -axis;
    }
    let mut sum_along_radius = 0.0f64;
    let mut sum_along_sq = 0.0f64;
    let mut values = Vec::with_capacity(samples.len());
    for sample in samples {
        let vector = sample.point - apex;
        let along = vector.dot(&axis);
        let radial = vector - axis * along;
        let radius = radial.norm();
        if !(along.is_finite() && radius.is_finite()) || along < -tolerance {
            return None;
        }
        values.push((along, radius));
        sum_along_radius += along * radius;
        sum_along_sq += along * along;
    }
    if sum_along_sq <= 0.0 {
        return None;
    }
    let slope = sum_along_radius / sum_along_sq;
    if !(slope.is_finite() && slope > 0.0) {
        return None;
    }
    let semi_angle = atan(slope);
    if !(semi_angle > 1.0e-9 && semi_angle < std::f64::consts::FRAC_PI_2 - 1.0e-9) {
        return None;
    }
    for (along, radius) in values {
        let deviation = (radius - slope * along).abs();
        if !deviation.is_finite() || deviation > tolerance {
            return None;
        }
    }
    Some((apex, axis, semi_angle))
}

fn fit_torus(
    spline: &BSplineSurface,
    samples: &[Sample],
    tolerance: f64,
) -> Option<(Point3<f64>, Vector3<f64>, f64, f64)> {
    let axes = control_plane_axes(spline, tolerance)?;
    for axis in axes {
        if let Some(result) = fit_torus_with_axis(samples, &axis, tolerance) {
            return Some(result);
        }
    }
    None
}

fn control_plane_axes(spline: &BSplineSurface, tolerance: f64) -> Option<Vec<Vector3<f64>>> {
    let n_u = spline.n_u();
    let n_v = spline.n_v();
    let controls = spline.controls();
    if controls.len() != n_u.checked_mul(n_v)? {
        return None;
    }
    let mut axes: Vec<Vector3<f64>> = Vec::new();
    let row_points = |row: usize| -> Vec<Point3<f64>> {
        (0..n_u)
            .map(|column| {
                let control = controls[row * n_u + column];
                Point3::new(control.x, control.y, control.z)
            })
            .collect()
    };
    let column_points = |column: usize| -> Vec<Point3<f64>> {
        (0..n_v)
            .map(|row| {
                let control = controls[row * n_u + column];
                Point3::new(control.x, control.y, control.z)
            })
            .collect()
    };
    let mut consider = |points: &[Point3<f64>]| {
        if let Some((_, normal)) = fit_plane(points, tolerance)
            && !axes
                .iter()
                .any(|existing| existing.dot(&normal).abs() > 1.0 - 1.0e-9)
        {
            axes.push(normal);
        }
    };
    if n_u >= 3 {
        consider(&row_points(0));
        if n_v > 1 {
            consider(&row_points(n_v - 1));
        }
        if n_v > 2 {
            consider(&row_points(n_v / 2));
        }
    }
    if n_v >= 3 {
        consider(&column_points(0));
        if n_u > 1 {
            consider(&column_points(n_u - 1));
        }
        if n_u > 2 {
            consider(&column_points(n_u / 2));
        }
    }
    Some(axes)
}

fn fit_torus_with_axis(
    samples: &[Sample],
    axis: &Vector3<f64>,
    tolerance: f64,
) -> Option<(Point3<f64>, Vector3<f64>, f64, f64)> {
    let axis_length = axis.norm();
    if !(axis_length.is_finite() && axis_length > 0.0) {
        return None;
    }
    let axis = *axis / axis_length;
    let (e1, e2) = orthonormal_basis(&axis);
    let reference = samples[0].point;
    let mut matrix = [[0.0f64; 2]; 2];
    let mut rhs = [0.0f64; 2];
    let mut line_count = 0usize;
    for sample in samples {
        let radial_normal = sample.normal - axis * axis.dot(&sample.normal);
        let normal_length = radial_normal.norm();
        if !(normal_length.is_finite() && normal_length > 1.0e-3) {
            continue;
        }
        let vector = sample.point - reference;
        let px = vector.dot(&e1);
        let py = vector.dot(&e2);
        let dx = radial_normal.dot(&e1) / normal_length;
        let dy = radial_normal.dot(&e2) / normal_length;
        let qx = -dy;
        let qy = dx;
        let value = qx * px + qy * py;
        let row = [qx, qy];
        for i in 0..2 {
            for j in 0..2 {
                matrix[i][j] += row[i] * row[j];
            }
            rhs[i] += row[i] * value;
        }
        line_count += 1;
    }
    if line_count < 3 {
        return None;
    }
    let center_line = solve_dense_2(matrix, rhs)?;
    if !center_line.iter().all(|value| value.is_finite()) {
        return None;
    }
    let origin = reference + e1 * center_line[0] + e2 * center_line[1];
    let mut values = Vec::with_capacity(samples.len());
    let mut scale = 0.0f64;
    for sample in samples {
        let vector = sample.point - origin;
        let axial = vector.dot(&axis);
        let radial = (vector - axis * axial).norm();
        if !(axial.is_finite() && radial.is_finite()) {
            return None;
        }
        values.push((axial, radial));
        scale = scale.max(axial.abs()).max(radial.abs());
    }
    if !(scale.is_finite() && scale > tolerance) {
        return None;
    }
    let mut matrix = Matrix3::zeros();
    let mut rhs = Vector3::zeros();
    for &(axial, radial) in &values {
        let x = axial / scale;
        let y = radial / scale;
        let value = x * x + y * y;
        let row = Vector3::new(2.0 * x, 2.0 * y, 1.0);
        matrix += row * row.transpose();
        rhs += row * value;
    }
    let determinant = matrix.determinant();
    if !determinant.is_finite() || determinant.abs() < 1.0e-18 {
        return None;
    }
    let solution = matrix.lu().solve(&rhs)?;
    if !solution.iter().all(|value| value.is_finite()) {
        return None;
    }
    let center_axial = solution.x * scale;
    let major_radius = solution.y * scale;
    let constant = solution.z * scale * scale;
    let minor_sq = constant + center_axial * center_axial + major_radius * major_radius;
    if !(minor_sq.is_finite() && minor_sq > 0.0) {
        return None;
    }
    let minor_radius = minor_sq.sqrt();
    if !(major_radius.is_finite() && minor_radius.is_finite())
        || major_radius <= minor_radius + tolerance
        || major_radius <= tolerance
    {
        return None;
    }
    for &(axial, radial) in &values {
        let axial_offset = axial - center_axial;
        let radial_offset = radial - major_radius;
        let deviation = ((axial_offset * axial_offset + radial_offset * radial_offset).sqrt()
            - minor_radius)
            .abs();
        if !deviation.is_finite() || deviation > tolerance {
            return None;
        }
    }
    let center = origin + axis * center_axial;
    Some((center, axis, major_radius, minor_radius))
}

#[allow(clippy::needless_range_loop)]
fn solve_dense_2(mut matrix: [[f64; 2]; 2], mut rhs: [f64; 2]) -> Option<[f64; 2]> {
    for column in 0..2 {
        let mut pivot = column;
        let mut best = matrix[column][column].abs();
        for row in (column + 1)..2 {
            let value = matrix[row][column].abs();
            if value > best {
                best = value;
                pivot = row;
            }
        }
        if !best.is_finite() || best < 1.0e-24 {
            return None;
        }
        if pivot != column {
            matrix.swap(column, pivot);
            rhs.swap(column, pivot);
        }
        for row in (column + 1)..2 {
            let factor = matrix[row][column] / matrix[column][column];
            if factor == 0.0 {
                continue;
            }
            for index in column..2 {
                matrix[row][index] -= factor * matrix[column][index];
            }
            rhs[row] -= factor * rhs[column];
        }
    }
    let mut solution = [0.0f64; 2];
    for row in (0..2).rev() {
        let mut sum = rhs[row];
        for column in (row + 1)..2 {
            sum -= matrix[row][column] * solution[column];
        }
        let diagonal = matrix[row][row];
        if !diagonal.is_finite() || diagonal.abs() < 1.0e-24 {
            return None;
        }
        solution[row] = sum / diagonal;
    }
    solution
        .iter()
        .all(|value| value.is_finite())
        .then_some(solution)
}

fn exact_analytic_net(
    surface: &BSplineSurface,
    shape: &AnalyticShape,
    distance: f64,
) -> Option<BSplineSurface> {
    let degree_u = surface.degree_u();
    let degree_v = surface.degree_v();
    let n_u = surface.n_u();
    let n_v = surface.n_v();
    let knots_u = surface.knots_u();
    let knots_v = surface.knots_v();
    let controls = surface.controls();
    let gu = greville(knots_u, degree_u);
    let gv = greville(knots_v, degree_v);
    if gu.len() != n_u || gv.len() != n_v {
        return None;
    }
    let basis_u = basis_matrix(degree_u, knots_u, &gu, n_u)?;
    let basis_v = basis_matrix(degree_v, knots_v, &gv, n_v)?;
    let mut values = vec![vec![Vector3::zeros(); n_v]; n_u];
    for iu in 0..n_u {
        for iv in 0..n_v {
            let u = gu[iu];
            let v = gv[iv];
            let point = surface.point(u, v).ok()?;
            let offset = shape.offset_point(point, distance)?;
            let mut weight_sum = 0.0f64;
            for a in 0..n_u {
                let bu = basis_u[iu][a];
                if bu == 0.0 {
                    continue;
                }
                for b in 0..n_v {
                    let bv = basis_v[iv][b];
                    if bv == 0.0 {
                        continue;
                    }
                    weight_sum += bu * bv * controls[b * n_u + a].w;
                }
            }
            if !weight_sum.is_finite() || weight_sum <= 0.0 {
                return None;
            }
            values[iu][iv] = offset.coords * weight_sum;
        }
    }
    let mut columns = vec![vec![Vector3::zeros(); n_u]; n_v];
    for iv in 0..n_v {
        let column_values: Vec<Vector3<f64>> = (0..n_u).map(|iu| values[iu][iv]).collect();
        let solved = interpolate_1d(degree_u, knots_u, &gu, &column_values)?;
        columns[iv].copy_from_slice(&solved);
    }
    let mut result_controls = vec![Vector4::zeros(); n_u * n_v];
    for iu in 0..n_u {
        let row_values: Vec<Vector3<f64>> = (0..n_v).map(|iv| columns[iv][iu]).collect();
        let solved = interpolate_1d(degree_v, knots_v, &gv, &row_values)?;
        for iv in 0..n_v {
            let w = controls[iv * n_u + iu].w;
            if !w.is_finite() || w <= 0.0 {
                return None;
            }
            let p = solved[iv] / w;
            result_controls[iv * n_u + iu] = Vector4::new(p.x, p.y, p.z, w);
        }
    }
    let net = BSplineSurface::try_new(
        degree_u,
        degree_v,
        knots_u.to_vec(),
        knots_v.to_vec(),
        result_controls,
    )
    .ok()?;
    if exact_verification(surface, shape, distance, &net) {
        Some(net)
    } else {
        None
    }
}

fn basis_matrix(
    degree: usize,
    knots: &[f64],
    params: &[f64],
    n_controls: usize,
) -> Option<Vec<Vec<f64>>> {
    let mut matrix = vec![vec![0.0f64; n_controls]; params.len()];
    for (row, &t) in params.iter().enumerate() {
        let span = find_span(knots, n_controls, degree, t);
        let values = basis_values(degree, knots, t, span);
        let start = span.checked_sub(degree)?;
        for (offset, value) in values.into_iter().enumerate() {
            let column = start + offset;
            if column < n_controls {
                matrix[row][column] = value;
            }
        }
    }
    Some(matrix)
}

fn exact_verification(
    surface: &BSplineSurface,
    shape: &AnalyticShape,
    distance: f64,
    net: &BSplineSurface,
) -> bool {
    let ((u0, u1), (v0, v1)) = surface.domain();
    let scale = surface
        .controls()
        .iter()
        .map(|control| Vector3::new(control.x, control.y, control.z).norm())
        .fold(1.0f64, f64::max);
    let tolerance = 16384.0 * f64::EPSILON * scale;
    for iu in 0..9 {
        let u = u0 + (u1 - u0) * ((iu as f64 + 0.5) / 9.0);
        for iv in 0..9 {
            let v = v0 + (v1 - v0) * ((iv as f64 + 0.5) / 9.0);
            let Ok(point) = surface.point(u, v) else {
                return false;
            };
            let Some(offset) = shape.offset_point(point, distance) else {
                return false;
            };
            let Ok(net_point) = net.point(u, v) else {
                return false;
            };
            if (net_point - offset).norm() > tolerance {
                return false;
            }
        }
    }
    true
}

// ---------------------------------------------------------------------------
// Generic bicubic Greville offset fitting
// ---------------------------------------------------------------------------

fn greville(knots: &[f64], degree: usize) -> Vec<f64> {
    if degree == 0 || knots.len() < degree + 2 {
        return Vec::new();
    }
    knots
        .windows(degree + 2)
        .map(|window| window.iter().skip(1).take(degree).sum::<f64>() / degree as f64)
        .collect()
}

#[allow(clippy::needless_range_loop)]
fn interpolate_1d(
    degree: usize,
    knots: &[f64],
    params: &[f64],
    values: &[Vector3<f64>],
) -> Option<Vec<Vector3<f64>>> {
    let n = params.len();
    if n == 0 || values.len() != n || knots.len() != n + degree + 1 || degree == 0 {
        return None;
    }
    let width = 2 * degree + 1;
    let mut band = vec![0.0f64; n * width];
    for (row, &t) in params.iter().enumerate() {
        let span = find_span(knots, n, degree, t);
        let basis = basis_values(degree, knots, t, span);
        let start = span.checked_sub(degree)?;
        for (offset, &value) in basis.iter().enumerate() {
            let column = start + offset;
            if column >= n {
                continue;
            }
            let off = (column + degree).checked_sub(row).filter(|&o| o < width)?;
            band[row * width + off] = value;
        }
    }
    let at = |band: &[f64], row: usize, column: usize| -> f64 {
        (column + degree)
            .checked_sub(row)
            .filter(|&o| o < width)
            .and_then(|o| band.get(row * width + o))
            .copied()
            .unwrap_or(0.0)
    };
    let mut rhs = values.to_vec();
    for column in 0..n {
        let pivot = at(&band, column, column);
        if !pivot.is_finite() || pivot.abs() <= 0.0 {
            return None;
        }
        let pivot_rhs = rhs[column];
        for row in (column + 1)..n.min(column + degree + 1) {
            let factor = at(&band, row, column) / pivot;
            if factor == 0.0 {
                continue;
            }
            for cc in column..n.min(column + degree + 1) {
                let value = at(&band, row, cc) - factor * at(&band, column, cc);
                if let Some(off) = (cc + degree).checked_sub(row).filter(|&o| o < width) {
                    if let Some(slot) = band.get_mut(row * width + off) {
                        *slot = value;
                    }
                }
            }
            rhs[row] -= pivot_rhs * factor;
        }
    }
    let mut solved = vec![Vector3::zeros(); n];
    for row in (0..n).rev() {
        let mut value = rhs[row];
        for column in (row + 1)..n.min(row + degree + 1) {
            value -= solved[column] * at(&band, row, column);
        }
        let diagonal = at(&band, row, row);
        if !diagonal.is_finite() || diagonal.abs() <= 0.0 {
            return None;
        }
        solved[row] = value / diagonal;
    }
    solved
        .iter()
        .all(|value| value.iter().all(|c| c.is_finite()))
        .then_some(solved)
}

struct AxisBreaks {
    values: Vec<f64>,
    interior_mults: Vec<usize>,
}

fn compact_knots(flat: &[f64]) -> (Vec<f64>, Vec<i32>) {
    let mut knots = Vec::new();
    let mut mults = Vec::new();
    for &k in flat {
        match (knots.last(), mults.last_mut()) {
            (Some(&last), Some(mult)) if last == k => *mult += 1,
            _ => {
                knots.push(k);
                mults.push(1);
            }
        }
    }
    (knots, mults)
}

fn expand_knots(knots: &[f64], mults: &[i32]) -> Vec<f64> {
    let mut flat = Vec::new();
    for (&k, &m) in knots.iter().zip(mults.iter()) {
        for _ in 0..m.max(0) {
            flat.push(k);
        }
    }
    flat
}

fn axis_breaks(knots: &[f64], degree: usize) -> Option<AxisBreaks> {
    if degree == 0 || knots.len() <= degree + 1 {
        return None;
    }
    let n = knots.len().checked_sub(degree + 1)?;
    let lo = *knots.get(degree)?;
    let hi = *knots.get(n)?;
    if !(lo.is_finite() && hi.is_finite() && hi > lo) {
        return None;
    }
    let mut values = vec![lo];
    let mut interior_mults = Vec::new();
    let interior = knots.get(degree + 1..n)?;
    let mut index = 0usize;
    while index < interior.len() {
        let value = interior[index];
        let mut count = 0usize;
        while index + count < interior.len() && interior[index + count] == value {
            count += 1;
        }
        index += count;
        if value > lo && value < hi {
            values.push(value);
            interior_mults.push(count);
        }
    }
    values.push(hi);
    Some(AxisBreaks {
        values,
        interior_mults,
    })
}

fn build_g_knots(
    base_degree: usize,
    breaks: &AxisBreaks,
    extras: &[f64],
) -> Result<Vec<f64>, OffsetNetError> {
    let Some(&lo) = breaks.values.first() else {
        return Err(OffsetNetError::InvalidInput {
            reason: "surface has no breakpoints",
        });
    };
    let Some(&hi) = breaks.values.last() else {
        return Err(OffsetNetError::InvalidInput {
            reason: "surface has no breakpoints",
        });
    };
    let mut interior: Vec<(f64, usize)> = Vec::new();
    for (&value, &mult) in breaks
        .values
        .iter()
        .skip(1)
        .take(breaks.values.len().saturating_sub(2))
        .zip(breaks.interior_mults.iter())
    {
        let continuity = base_degree
            .checked_sub(mult + 1)
            .ok_or(OffsetNetError::InvalidInput {
                reason: "base surface has a C0 break",
            })?;
        let g_mult = 3usize.saturating_sub(continuity.min(2));
        interior.push((value, g_mult.max(1)));
    }
    let mut extra_values: Vec<f64> = extras
        .iter()
        .copied()
        .filter(|&x| x > lo && x < hi)
        .filter(|&x| !breaks.values.contains(&x))
        .collect();
    extra_values.sort_by(f64::total_cmp);
    extra_values.dedup_by(|a, b| *a == *b);
    for value in extra_values {
        interior.push((value, 1));
    }
    interior.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut knots = vec![lo; 4];
    for (value, mult) in interior {
        for _ in 0..mult {
            knots.push(value);
        }
    }
    knots.extend(std::iter::repeat_n(hi, 4));
    Ok(knots)
}

fn breaks_from_knots(knots: &[f64]) -> Vec<f64> {
    let mut breaks = Vec::new();
    for &value in knots {
        if breaks.last().is_none_or(|&last| last != value) {
            breaks.push(value);
        }
    }
    breaks
}

fn fit_cubic_net(
    surface: &BSplineSurface,
    distance: f64,
    knots_u: &[f64],
    knots_v: &[f64],
) -> Result<BSplineSurface, OffsetNetError> {
    let gu = greville(knots_u, 3);
    let gv = greville(knots_v, 3);
    let n_u = gu.len();
    let n_v = gv.len();
    if n_u < 4 || n_v < 4 || knots_u.len() != n_u + 4 || knots_v.len() != n_v + 4 {
        return Err(OffsetNetError::InvalidInput {
            reason: "invalid cubic fit knots",
        });
    }
    let mut grid = vec![vec![Vector3::zeros(); n_v]; n_u];
    for (iu, &u) in gu.iter().enumerate() {
        for (iv, &v) in gv.iter().enumerate() {
            let jet = spline_jet(surface, u, v)?;
            grid[iu][iv] = jet.point.coords + jet.normal * distance;
        }
    }
    let mut columns = vec![vec![Vector3::zeros(); n_u]; n_v];
    for iv in 0..n_v {
        let values: Vec<Vector3<f64>> = (0..n_u).map(|iu| grid[iu][iv]).collect();
        let solved =
            interpolate_1d(3, knots_u, &gu, &values).ok_or(OffsetNetError::NotCertified {
                reason: "Greville interpolation is singular",
                max_safe: None,
                measured: None,
            })?;
        columns[iv].copy_from_slice(&solved);
    }
    let mut controls = vec![Vector4::zeros(); n_u * n_v];
    for iu in 0..n_u {
        let values: Vec<Vector3<f64>> = (0..n_v).map(|iv| columns[iv][iu]).collect();
        let solved =
            interpolate_1d(3, knots_v, &gv, &values).ok_or(OffsetNetError::NotCertified {
                reason: "Greville interpolation is singular",
                max_safe: None,
                measured: None,
            })?;
        for (iv, value) in solved.into_iter().enumerate() {
            controls[iv * n_u + iu] = Vector4::new(value.x, value.y, value.z, 1.0);
        }
    }
    BSplineSurface::try_new(3, 3, knots_u.to_vec(), knots_v.to_vec(), controls).map_err(|_| {
        OffsetNetError::NotCertified {
            reason: "fitted B-spline could not be constructed",
            max_safe: None,
            measured: None,
        }
    })
}

struct ErrorScan {
    measured: f64,
    span_u: usize,
    span_v: usize,
}

fn scan_error(
    surface: &BSplineSurface,
    distance: f64,
    net: &BSplineSurface,
    breaks_u: &[f64],
    breaks_v: &[f64],
) -> Result<ErrorScan, OffsetNetError> {
    if breaks_u.len() < 2 || breaks_v.len() < 2 {
        return Err(OffsetNetError::InvalidInput {
            reason: "empty net span structure",
        });
    }
    let spans_u = breaks_u.len() - 1;
    let spans_v = breaks_v.len() - 1;
    let detailed = spans_u
        .checked_mul(spans_v)
        .and_then(|n| n.checked_mul(9))
        .is_some_and(|count| count <= 4096);
    let fractions: &[f64] = if detailed {
        &[1.0 / 6.0, 0.5, 5.0 / 6.0]
    } else {
        &[0.5]
    };
    let mut worst = ErrorScan {
        measured: 0.0,
        span_u: 0,
        span_v: 0,
    };
    for su in 0..spans_u {
        let ua = breaks_u[su];
        let ub = breaks_u[su + 1];
        for sv in 0..spans_v {
            let va = breaks_v[sv];
            let vb = breaks_v[sv + 1];
            for &fu in fractions {
                let u = ua + (ub - ua) * fu;
                for &fv in fractions {
                    let v = va + (vb - va) * fv;
                    let jet = spline_jet(surface, u, v)?;
                    let exact = jet.point.coords + jet.normal * distance;
                    let fitted = net
                        .point(u, v)
                        .map_err(|_| OffsetNetError::Evaluation)?
                        .coords;
                    let error = (fitted - exact).norm();
                    if !error.is_finite() {
                        return Err(OffsetNetError::Evaluation);
                    }
                    if error > worst.measured {
                        worst = ErrorScan {
                            measured: error,
                            span_u: su,
                            span_v: sv,
                        };
                    }
                }
            }
        }
    }
    Ok(worst)
}

fn add_midpoint(extras: &mut Vec<f64>, breaks: &[f64], span: usize) -> bool {
    let Some(&a) = breaks.get(span) else {
        return false;
    };
    let Some(&b) = breaks.get(span + 1) else {
        return false;
    };
    let mid = 0.5 * (a + b);
    if !(mid.is_finite() && mid > a && mid < b) || extras.contains(&mid) {
        return false;
    }
    extras.push(mid);
    extras.sort_by(f64::total_cmp);
    true
}

fn generic_offset_net(
    surface: &BSplineSurface,
    distance: f64,
    tolerance: &Tolerances,
    options: &OffsetNetOptions,
    definition: OffsetDefinition,
) -> Result<OffsetNet, OffsetNetError> {
    let degree_u = surface.degree_u();
    let degree_v = surface.degree_v();
    let breaks_u =
        axis_breaks(surface.knots_u(), degree_u).ok_or(OffsetNetError::InvalidInput {
            reason: "invalid base u knots",
        })?;
    let breaks_v =
        axis_breaks(surface.knots_v(), degree_v).ok_or(OffsetNetError::InvalidInput {
            reason: "invalid base v knots",
        })?;
    let mut extras_u: Vec<f64> = Vec::new();
    let mut extras_v: Vec<f64> = Vec::new();
    let binomials = Binomials::default();
    for round in 0..=options.max_rounds {
        let knots_u = build_g_knots(degree_u, &breaks_u, &extras_u)?;
        let knots_v = build_g_knots(degree_v, &breaks_v, &extras_v)?;
        let net_breaks_u = breaks_from_knots(&knots_u);
        let net_breaks_v = breaks_from_knots(&knots_v);
        if net_breaks_u.len().saturating_sub(1) > options.max_spans
            || net_breaks_v.len().saturating_sub(1) > options.max_spans
        {
            return Err(OffsetNetError::NotCertified {
                reason: "span budget exhausted",
                max_safe: None,
                measured: None,
            });
        }
        let fitted = fit_cubic_net(surface, distance, &knots_u, &knots_v)?;
        let scan = scan_error(surface, distance, &fitted, &net_breaks_u, &net_breaks_v)?;
        if options.certify {
            let report = certify_net(surface, distance, &fitted, &binomials)?;
            if report.bound.is_finite()
                && report.bound <= tolerance.linear
                && scan.measured <= tolerance.linear
            {
                return Ok(OffsetNet {
                    surface: fitted,
                    bound: report.bound,
                    accuracy: OffsetAccuracy::Certified,
                    definition,
                });
            }
            if round == options.max_rounds {
                return Err(OffsetNetError::NotCertified {
                    reason: "refinement budget exhausted",
                    max_safe: None,
                    measured: Some(scan.measured),
                });
            }
            let (su, sv) = report.worst_patch;
            let progressed_u = add_midpoint(&mut extras_u, &net_breaks_u, su);
            let progressed_v = add_midpoint(&mut extras_v, &net_breaks_v, sv);
            if !progressed_u && !progressed_v {
                return Err(OffsetNetError::NotCertified {
                    reason: "refinement stalled",
                    max_safe: None,
                    measured: Some(scan.measured),
                });
            }
        } else {
            if scan.measured <= tolerance.linear {
                return Ok(OffsetNet {
                    surface: fitted,
                    bound: scan.measured,
                    accuracy: OffsetAccuracy::Uncertified,
                    definition,
                });
            }
            if round == options.max_rounds {
                return Err(OffsetNetError::NotCertified {
                    reason: "refinement budget exhausted",
                    max_safe: None,
                    measured: Some(scan.measured),
                });
            }
            let progressed_u = add_midpoint(&mut extras_u, &net_breaks_u, scan.span_u);
            let progressed_v = add_midpoint(&mut extras_v, &net_breaks_v, scan.span_v);
            if !progressed_u && !progressed_v {
                return Err(OffsetNetError::NotCertified {
                    reason: "refinement stalled",
                    max_safe: None,
                    measured: Some(scan.measured),
                });
            }
        }
    }
    Err(OffsetNetError::NotCertified {
        reason: "refinement budget exhausted",
        max_safe: None,
        measured: None,
    })
}

// ---------------------------------------------------------------------------
// Bernstein polynomials and the Elber-Cohen offset bound
// ---------------------------------------------------------------------------

/// Tensor-product Bernstein polynomial scalar on `[0, 1]^2`.
#[derive(Debug, Clone, PartialEq)]
pub struct Bernstein2 {
    du: usize,
    dv: usize,
    coefficients: Vec<f64>,
}

impl Bernstein2 {
    /// Builds a polynomial of degrees `(du, dv)` from `(du+1)(dv+1)`
    /// row-major coefficients.
    pub fn try_new(du: usize, dv: usize, coefficients: Vec<f64>) -> Option<Self> {
        if du > MAX_BERNSTEIN_DEGREE
            || dv > MAX_BERNSTEIN_DEGREE
            || coefficients.len() != (du + 1) * (dv + 1)
        {
            return None;
        }
        Some(Self {
            du,
            dv,
            coefficients,
        })
    }

    /// The constant polynomial `value`.
    pub fn constant(value: f64) -> Self {
        Self {
            du: 0,
            dv: 0,
            coefficients: vec![value],
        }
    }

    /// The zero polynomial of degrees `(du, dv)`.
    pub fn zero(du: usize, dv: usize) -> Option<Self> {
        Self::try_new(du, dv, vec![0.0; (du + 1) * (dv + 1)])
    }

    /// Degrees `(du, dv)`.
    pub fn degrees(&self) -> (usize, usize) {
        (self.du, self.dv)
    }

    /// Row-major coefficients.
    pub fn coefficients(&self) -> &[f64] {
        &self.coefficients
    }

    /// Minimum coefficient (a lower bound on the polynomial).
    pub fn min_coefficient(&self) -> f64 {
        self.coefficients
            .iter()
            .copied()
            .fold(f64::INFINITY, f64::min)
    }

    /// Maximum coefficient (an upper bound on the polynomial).
    pub fn max_coefficient(&self) -> f64 {
        self.coefficients
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max)
    }

    /// Largest absolute coefficient (a bound on `|p|`).
    pub fn max_abs_coefficient(&self) -> f64 {
        self.coefficients
            .iter()
            .fold(0.0f64, |maximum, value| maximum.max(value.abs()))
    }

    /// Evaluates the polynomial at `(u, v)`.
    pub fn evaluate(&self, u: f64, v: f64) -> f64 {
        let bu = bernstein_univariate(self.du, u);
        let bv = bernstein_univariate(self.dv, v);
        let mut sum = 0.0f64;
        for (i, &value_u) in bu.iter().enumerate() {
            for (j, &value_v) in bv.iter().enumerate() {
                sum += self.coefficients[i * (self.dv + 1) + j] * value_u * value_v;
            }
        }
        sum
    }

    fn derivative_u(&self) -> Self {
        if self.du == 0 {
            return Self {
                du: 0,
                dv: self.dv,
                coefficients: vec![0.0; self.dv + 1],
            };
        }
        let du = self.du - 1;
        let mut coefficients = vec![0.0; (du + 1) * (self.dv + 1)];
        for i in 0..=du {
            for j in 0..=self.dv {
                let c1 = self.coefficients[(i + 1) * (self.dv + 1) + j];
                let c0 = self.coefficients[i * (self.dv + 1) + j];
                coefficients[i * (self.dv + 1) + j] = self.du as f64 * (c1 - c0);
            }
        }
        Self {
            du,
            dv: self.dv,
            coefficients,
        }
    }

    fn derivative_v(&self) -> Self {
        if self.dv == 0 {
            return Self {
                du: self.du,
                dv: 0,
                coefficients: vec![0.0; self.du + 1],
            };
        }
        let dv = self.dv - 1;
        let mut coefficients = vec![0.0; (self.du + 1) * (dv + 1)];
        for i in 0..=self.du {
            for j in 0..=dv {
                let c1 = self.coefficients[i * (self.dv + 1) + (j + 1)];
                let c0 = self.coefficients[i * (self.dv + 1) + j];
                coefficients[i * (dv + 1) + j] = self.dv as f64 * (c1 - c0);
            }
        }
        Self {
            du: self.du,
            dv,
            coefficients,
        }
    }

    fn elevate(&self, du: usize, dv: usize) -> Option<Self> {
        if du < self.du || dv < self.dv || du > MAX_BERNSTEIN_DEGREE || dv > MAX_BERNSTEIN_DEGREE {
            return None;
        }
        let mut current = self.clone();
        while current.du < du {
            let p = current.du;
            let next_p = p + 1;
            let mut coefficients = vec![0.0; (next_p + 1) * (current.dv + 1)];
            for i in 0..=next_p {
                for j in 0..=current.dv {
                    let mut value = 0.0f64;
                    if i <= p {
                        value += current.coefficients[i * (current.dv + 1) + j]
                            * ((next_p - i) as f64 / next_p as f64);
                    }
                    if i >= 1 {
                        value += current.coefficients[(i - 1) * (current.dv + 1) + j]
                            * (i as f64 / next_p as f64);
                    }
                    coefficients[i * (current.dv + 1) + j] = value;
                }
            }
            current = Self {
                du: next_p,
                dv: current.dv,
                coefficients,
            };
        }
        while current.dv < dv {
            let p = current.dv;
            let next_p = p + 1;
            let mut coefficients = vec![0.0; (current.du + 1) * (next_p + 1)];
            for i in 0..=current.du {
                for j in 0..=next_p {
                    let mut value = 0.0f64;
                    if j <= p {
                        value += current.coefficients[i * (p + 1) + j]
                            * ((next_p - j) as f64 / next_p as f64);
                    }
                    if j >= 1 {
                        value += current.coefficients[i * (p + 1) + (j - 1)]
                            * (j as f64 / next_p as f64);
                    }
                    coefficients[i * (next_p + 1) + j] = value;
                }
            }
            current = Self {
                du: current.du,
                dv: next_p,
                coefficients,
            };
        }
        Some(current)
    }

    fn multiply_with(&self, other: &Self, binomials: &Binomials) -> Option<Self> {
        let du = self.du + other.du;
        let dv = self.dv + other.dv;
        if du > MAX_BERNSTEIN_DEGREE || dv > MAX_BERNSTEIN_DEGREE {
            return None;
        }
        let mut coefficients = vec![0.0f64; (du + 1) * (dv + 1)];
        for ia in 0..=self.du {
            for ja in 0..=self.dv {
                let a = self.coefficients[ia * (self.dv + 1) + ja];
                if a == 0.0 {
                    continue;
                }
                let weight_a = binomials.get(self.du, ia) * binomials.get(self.dv, ja);
                for ib in 0..=other.du {
                    for jb in 0..=other.dv {
                        let b = other.coefficients[ib * (other.dv + 1) + jb];
                        if b == 0.0 {
                            continue;
                        }
                        let weight_b = binomials.get(other.du, ib) * binomials.get(other.dv, jb);
                        coefficients[(ia + ib) * (dv + 1) + (ja + jb)] +=
                            a * b * weight_a * weight_b;
                    }
                }
            }
        }
        for i in 0..=du {
            for j in 0..=dv {
                let denominator = binomials.get(du, i) * binomials.get(dv, j);
                if !denominator.is_finite() || denominator == 0.0 {
                    return None;
                }
                coefficients[i * (dv + 1) + j] /= denominator;
            }
        }
        Some(Self {
            du,
            dv,
            coefficients,
        })
    }

    /// Multiplies two Bernstein polynomials.
    pub fn multiply(&self, other: &Self) -> Option<Self> {
        self.multiply_with(other, &Binomials::default())
    }

    fn add_scaled_with(&self, other: &Self, scale: f64, _binomials: &Binomials) -> Option<Self> {
        let du = self.du.max(other.du);
        let dv = self.dv.max(other.dv);
        let left = self.elevate(du, dv)?;
        let right = other.elevate(du, dv)?;
        let coefficients = left
            .coefficients
            .iter()
            .zip(right.coefficients.iter())
            .map(|(&a, &b)| a + scale * b)
            .collect();
        Some(Self {
            du,
            dv,
            coefficients,
        })
    }

    fn scaled(&self, scale: f64) -> Self {
        Self {
            du: self.du,
            dv: self.dv,
            coefficients: self.coefficients.iter().map(|&c| c * scale).collect(),
        }
    }
}

fn bernstein_univariate(degree: usize, t: f64) -> Vec<f64> {
    let mut values = Vec::with_capacity(degree + 1);
    if degree == 0 {
        values.push(1.0);
        return values;
    }
    let binomials = Binomials::default();
    let mut i = 0usize;
    while i <= degree {
        let coeff = binomials.get(degree, i) * t.powi(i as i32);
        let rest = (1.0 - t).powi((degree - i) as i32);
        values.push(coeff * rest);
        i += 1;
    }
    values
}

struct Binomials {
    rows: Vec<Vec<f64>>,
}

impl Default for Binomials {
    fn default() -> Self {
        let mut rows = Vec::with_capacity(MAX_BERNSTEIN_DEGREE + 1);
        let mut row = vec![1.0f64];
        for _ in 0..=MAX_BERNSTEIN_DEGREE {
            let next: Vec<f64> = std::iter::once(1.0)
                .chain(row.windows(2).map(|window| window[0] + window[1]))
                .chain(std::iter::once(1.0))
                .collect();
            rows.push(row);
            row = next;
        }
        Self { rows }
    }
}

impl Binomials {
    fn get(&self, n: usize, k: usize) -> f64 {
        self.rows
            .get(n)
            .and_then(|row| row.get(k))
            .copied()
            .unwrap_or(0.0)
    }
}

/// Elber-Cohen offset error bound: for `|G - S|^2 - d^2` bounded by
/// `e_bound` and tangential component squared bounded by
/// `tau_squared_bound`, returns `|tau| + (|e| + |tau|^2) / |d|`.
///
/// Returns `None` for non-finite or negative inputs or a zero distance.
pub fn elber_cohen_bound(distance: f64, e_bound: f64, tau_squared_bound: f64) -> Option<f64> {
    if !distance.is_finite()
        || !e_bound.is_finite()
        || !tau_squared_bound.is_finite()
        || tau_squared_bound < 0.0
        || distance == 0.0
    {
        return None;
    }
    let tau = tau_squared_bound.sqrt();
    let bound = tau + (e_bound.abs() + tau_squared_bound) / distance.abs();
    (bound.is_finite() && bound >= 0.0).then_some(bound)
}

// ---------------------------------------------------------------------------
// Bernstein certificate over common Bezier patches
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct BernsteinVec3 {
    x: Bernstein2,
    y: Bernstein2,
    z: Bernstein2,
}

impl BernsteinVec3 {
    fn derivative_u(&self) -> Self {
        Self {
            x: self.x.derivative_u(),
            y: self.y.derivative_u(),
            z: self.z.derivative_u(),
        }
    }

    fn derivative_v(&self) -> Self {
        Self {
            x: self.x.derivative_v(),
            y: self.y.derivative_v(),
            z: self.z.derivative_v(),
        }
    }

    fn mul_scalar(&self, scalar: &Bernstein2, binomials: &Binomials) -> Option<Self> {
        Some(Self {
            x: self.x.multiply_with(scalar, binomials)?,
            y: self.y.multiply_with(scalar, binomials)?,
            z: self.z.multiply_with(scalar, binomials)?,
        })
    }

    fn add_scaled(&self, other: &Self, scale: f64, binomials: &Binomials) -> Option<Self> {
        Some(Self {
            x: self.x.add_scaled_with(&other.x, scale, binomials)?,
            y: self.y.add_scaled_with(&other.y, scale, binomials)?,
            z: self.z.add_scaled_with(&other.z, scale, binomials)?,
        })
    }

    fn dot(&self, other: &Self, binomials: &Binomials) -> Option<Bernstein2> {
        let xx = self.x.multiply_with(&other.x, binomials)?;
        let yy = self.y.multiply_with(&other.y, binomials)?;
        let zz = self.z.multiply_with(&other.z, binomials)?;
        xx.add_scaled_with(&yy, 1.0, binomials)?
            .add_scaled_with(&zz, 1.0, binomials)
    }

    fn cross(&self, other: &Self, binomials: &Binomials) -> Option<Self> {
        let yz = self.y.multiply_with(&other.z, binomials)?;
        let zy = self.z.multiply_with(&other.y, binomials)?;
        let zx = self.z.multiply_with(&other.x, binomials)?;
        let xz = self.x.multiply_with(&other.z, binomials)?;
        let xy = self.x.multiply_with(&other.y, binomials)?;
        let yx = self.y.multiply_with(&other.x, binomials)?;
        let cx = yz.add_scaled_with(&zy, -1.0, binomials)?;
        let cy = zx.add_scaled_with(&xz, -1.0, binomials)?;
        let cz = xy.add_scaled_with(&yx, -1.0, binomials)?;
        Some(Self {
            x: cx,
            y: cy,
            z: cz,
        })
    }

    fn max_abs(&self) -> f64 {
        self.x
            .max_abs_coefficient()
            .max(self.y.max_abs_coefficient())
            .max(self.z.max_abs_coefficient())
    }
}

struct RefinedSurface {
    breaks_u: Vec<f64>,
    breaks_v: Vec<f64>,
    degree_u: usize,
    degree_v: usize,
    n_u: usize,
    n_v: usize,
    grid: Vec<Vector4<f64>>,
}

fn homogeneous_controls(surface: &BSplineSurface) -> Vec<Vector4<f64>> {
    surface
        .controls()
        .iter()
        .map(|c| Vector4::new(c.w * c.x, c.w * c.y, c.w * c.z, c.w))
        .collect()
}

fn refine_homogeneous_surface(
    degree_u: usize,
    degree_v: usize,
    knots_u: &[f64],
    knots_v: &[f64],
    homogeneous: &[Vector4<f64>],
    extra_u: &[f64],
    extra_v: &[f64],
) -> Option<RefinedSurface> {
    let n_u = knots_u.len().checked_sub(degree_u + 1)?;
    let n_v = knots_v.len().checked_sub(degree_v + 1)?;
    if homogeneous.len() != n_u * n_v {
        return None;
    }
    let (compact_u0, mults_u0) = compact_knots(knots_u);
    let (compact_v0, mults_v0) = compact_knots(knots_v);
    let lo_u = *compact_u0.first()?;
    let hi_u = *compact_u0.last()?;
    let lo_v = *compact_v0.first()?;
    let hi_v = *compact_v0.last()?;
    let insertion_values_u = refinement_values(&compact_u0, extra_u, lo_u, hi_u);
    let insertion_values_v = refinement_values(&compact_v0, extra_v, lo_v, hi_v);
    let insertions_u: Vec<KnotInsertion> = insertion_values_u
        .iter()
        .map(|&value| KnotInsertion::new(value, degree_u as i32))
        .collect();
    let insertions_v: Vec<KnotInsertion> = insertion_values_v
        .iter()
        .map(|&value| KnotInsertion::new(value, degree_v as i32))
        .collect();
    let mut temp_grid: Vec<Vector4<f64>> = Vec::new();
    let mut new_n_u = 0usize;
    let mut new_knots_u_flat: Option<Vec<f64>> = None;
    for row in 0..n_v {
        let poles: Vec<Vector4<f64>> = (0..n_u)
            .map(|column| homogeneous[row * n_u + column])
            .collect();
        let (refined, compact, mults) = if insertions_u.is_empty() {
            (poles, compact_u0.clone(), mults_u0.clone())
        } else {
            insert_knots(degree_u, &poles, &compact_u0, &mults_u0, &insertions_u)
        };
        let flat = expand_knots(&compact, &mults);
        match &new_knots_u_flat {
            None => {
                new_knots_u_flat = Some(flat);
                new_n_u = refined.len();
            }
            Some(previous) if previous == &flat && refined.len() == new_n_u => {}
            Some(_) => return None,
        }
        temp_grid.extend(refined);
    }
    let knots_u_flat = new_knots_u_flat?;
    let expected_u_controls = knots_u_flat.len().checked_sub(degree_u + 1)?;
    if expected_u_controls != new_n_u {
        return None;
    }
    let mut final_grid: Vec<Vector4<f64>> = Vec::new();
    let mut new_n_v = 0usize;
    let mut new_knots_v_flat: Option<Vec<f64>> = None;
    for column in 0..new_n_u {
        let poles: Vec<Vector4<f64>> = (0..n_v)
            .map(|row| temp_grid[row * new_n_u + column])
            .collect();
        let (refined, compact, mults) = if insertions_v.is_empty() {
            (poles, compact_v0.clone(), mults_v0.clone())
        } else {
            insert_knots(degree_v, &poles, &compact_v0, &mults_v0, &insertions_v)
        };
        let flat = expand_knots(&compact, &mults);
        match &new_knots_v_flat {
            None => {
                new_knots_v_flat = Some(flat);
                new_n_v = refined.len();
            }
            Some(previous) if previous == &flat && refined.len() == new_n_v => {}
            Some(_) => return None,
        }
        for (row, value) in refined.into_iter().enumerate() {
            if final_grid.len() < (row + 1) * new_n_u {
                final_grid.resize((row + 1) * new_n_u, Vector4::zeros());
            }
            final_grid[row * new_n_u + column] = value;
        }
    }
    let knots_v_flat = new_knots_v_flat?;
    let expected_v_controls = knots_v_flat.len().checked_sub(degree_v + 1)?;
    if expected_v_controls != new_n_v {
        return None;
    }
    if full_multiplicity_interior(&knots_u_flat, degree_u).is_none()
        || full_multiplicity_interior(&knots_v_flat, degree_v).is_none()
    {
        return None;
    }
    Some(RefinedSurface {
        breaks_u: breaks_from_knots(&knots_u_flat),
        breaks_v: breaks_from_knots(&knots_v_flat),
        degree_u,
        degree_v,
        n_u: new_n_u,
        n_v: new_n_v,
        grid: final_grid,
    })
}

fn refinement_values(compact: &[f64], extras: &[f64], lo: f64, hi: f64) -> Vec<f64> {
    let mut values: Vec<f64> = compact
        .iter()
        .copied()
        .filter(|&value| value > lo && value < hi)
        .collect();
    for &value in extras {
        if value > lo && value < hi && !values.contains(&value) {
            values.push(value);
        }
    }
    values.sort_by(f64::total_cmp);
    values
}

fn full_multiplicity_interior(knots: &[f64], degree: usize) -> Option<()> {
    let breaks = breaks_from_knots(knots);
    if breaks.len() < 2 {
        return None;
    }
    let mut index = 0usize;
    while index < knots.len() {
        let value = knots[index];
        let mut count = 0usize;
        while index + count < knots.len() && knots[index + count] == value {
            count += 1;
        }
        let is_end = value == *breaks.first()? || value == *breaks.last()?;
        if !is_end && count != degree {
            return None;
        }
        if is_end && count != degree + 1 {
            return None;
        }
        index += count;
    }
    Some(())
}

struct CertifyReport {
    bound: f64,
    worst_patch: (usize, usize),
}

fn certify_net(
    surface: &BSplineSurface,
    distance: f64,
    net: &BSplineSurface,
    binomials: &Binomials,
) -> Result<CertifyReport, OffsetNetError> {
    let base_h = homogeneous_controls(surface);
    let net_h = homogeneous_controls(net);
    let net_breaks_u = breaks_from_knots(net.knots_u());
    let net_breaks_v = breaks_from_knots(net.knots_v());
    let extra_u: Vec<f64> = net_breaks_u
        .iter()
        .copied()
        .skip(1)
        .take(net_breaks_u.len().saturating_sub(2))
        .collect();
    let extra_v: Vec<f64> = net_breaks_v
        .iter()
        .copied()
        .skip(1)
        .take(net_breaks_v.len().saturating_sub(2))
        .collect();
    let base_refined = refine_homogeneous_surface(
        surface.degree_u(),
        surface.degree_v(),
        surface.knots_u(),
        surface.knots_v(),
        &base_h,
        &extra_u,
        &extra_v,
    )
    .ok_or(OffsetNetError::NotCertified {
        reason: "certificate refinement of the base failed",
        max_safe: None,
        measured: None,
    })?;
    let net_refined = refine_homogeneous_surface(
        net.degree_u(),
        net.degree_v(),
        net.knots_u(),
        net.knots_v(),
        &net_h,
        &[],
        &[],
    )
    .ok_or(OffsetNetError::NotCertified {
        reason: "certificate refinement of the net failed",
        max_safe: None,
        measured: None,
    })?;
    if base_refined.breaks_u.len() != net_refined.breaks_u.len()
        || base_refined.breaks_v.len() != net_refined.breaks_v.len()
    {
        return Err(OffsetNetError::NotCertified {
            reason: "base and net breakpoints do not align",
            max_safe: None,
            measured: None,
        });
    }
    let scale = base_refined
        .grid
        .iter()
        .chain(net_refined.grid.iter())
        .map(|c| Vector3::new(c.x, c.y, c.z).norm().max(c.w.abs()))
        .fold(1.0f64, f64::max);
    let knot_tolerance = 2048.0 * f64::EPSILON * scale;
    for (left, right) in base_refined
        .breaks_u
        .iter()
        .zip(net_refined.breaks_u.iter())
    {
        if (left - right).abs() > knot_tolerance {
            return Err(OffsetNetError::NotCertified {
                reason: "base and net breakpoints do not align",
                max_safe: None,
                measured: None,
            });
        }
    }
    for (left, right) in base_refined
        .breaks_v
        .iter()
        .zip(net_refined.breaks_v.iter())
    {
        if (left - right).abs() > knot_tolerance {
            return Err(OffsetNetError::NotCertified {
                reason: "base and net breakpoints do not align",
                max_safe: None,
                measured: None,
            });
        }
    }
    let spans_u = base_refined.breaks_u.len() - 1;
    let spans_v = base_refined.breaks_v.len() - 1;
    let mut worst_bound = 0.0f64;
    let mut worst_patch = (0usize, 0usize);
    let mut any_unbounded = false;
    for su in 0..spans_u {
        for sv in 0..spans_v {
            let base_patch =
                BasePatch::extract(&base_refined, su, sv).ok_or(OffsetNetError::NotCertified {
                    reason: "base Bezier patch extraction failed",
                    max_safe: None,
                    measured: None,
                })?;
            let net_patch =
                BasePatch::extract(&net_refined, su, sv).ok_or(OffsetNetError::NotCertified {
                    reason: "net Bezier patch extraction failed",
                    max_safe: None,
                    measured: None,
                })?;
            let bound = patch_bound(&base_patch, &net_patch, distance, binomials, scale);
            match bound {
                Some(value) if value.is_finite() => {
                    if value > worst_bound {
                        worst_bound = value;
                        worst_patch = (su, sv);
                    }
                }
                _ => {
                    if !any_unbounded {
                        any_unbounded = true;
                        worst_bound = f64::INFINITY;
                        worst_patch = (su, sv);
                    }
                }
            }
        }
    }
    Ok(CertifyReport {
        bound: worst_bound,
        worst_patch,
    })
}

struct BasePatch {
    numerator: BernsteinVec3,
    weight: Bernstein2,
}

impl BasePatch {
    fn extract(refined: &RefinedSurface, span_u: usize, span_v: usize) -> Option<Self> {
        let du = refined.degree_u;
        let dv = refined.degree_v;
        let col_start = span_u.checked_mul(du)?;
        let row_start = span_v.checked_mul(dv)?;
        let mut x = Vec::with_capacity((du + 1) * (dv + 1));
        let mut y = Vec::new();
        let mut z = Vec::new();
        let mut w = Vec::new();
        for i in 0..=du {
            for j in 0..=dv {
                let column = col_start.checked_add(i)?;
                let row = row_start.checked_add(j)?;
                if column >= refined.n_u || row >= refined.n_v {
                    return None;
                }
                let c = refined.grid.get(row * refined.n_u + column)?;
                x.push(c.w * c.x);
                y.push(c.w * c.y);
                z.push(c.w * c.z);
                w.push(c.w);
            }
        }
        Some(Self {
            numerator: BernsteinVec3 {
                x: Bernstein2::try_new(du, dv, x)?,
                y: Bernstein2::try_new(du, dv, y)?,
                z: Bernstein2::try_new(du, dv, z)?,
            },
            weight: Bernstein2::try_new(du, dv, w)?,
        })
    }
}

fn patch_bound(
    base: &BasePatch,
    net: &BasePatch,
    distance: f64,
    binomials: &Binomials,
    scale: f64,
) -> Option<f64> {
    let weight = &base.weight;
    let p = &base.numerator;
    let g = &net.numerator;
    let p_u = p.derivative_u();
    let p_v = p.derivative_v();
    let w_u = weight.derivative_u();
    let w_v = weight.derivative_v();
    let a_u = p_u.mul_scalar(weight, binomials)?.add_scaled(
        &p.mul_scalar(&w_u, binomials)?,
        -1.0,
        binomials,
    )?;
    let a_v = p_v.mul_scalar(weight, binomials)?.add_scaled(
        &p.mul_scalar(&w_v, binomials)?,
        -1.0,
        binomials,
    )?;
    let d_vec = g
        .mul_scalar(weight, binomials)?
        .add_scaled(p, -1.0, binomials)?;
    let ax = a_u.cross(&a_v, binomials)?;
    let dd = d_vec.dot(&d_vec, binomials)?;
    let w2 = weight.multiply_with(weight, binomials)?;
    let w2_elevated = w2.elevate(dd.degrees().0, dd.degrees().1)?;
    let e = dd.add_scaled_with(&w2_elevated, -(distance * distance), binomials)?;
    let ru = d_vec.dot(&a_u, binomials)?;
    let rv = d_vec.dot(&a_v, binomials)?;
    let ru2 = ru.multiply_with(&ru, binomials)?;
    let rv2 = rv.multiply_with(&rv, binomials)?;
    let rurv = ru.multiply_with(&rv, binomials)?;
    let au2 = a_u.dot(&a_u, binomials)?;
    let av2 = a_v.dot(&a_v, binomials)?;
    let auav = a_u.dot(&a_v, binomials)?;
    let term1 = av2.multiply_with(&ru2, binomials)?;
    let term2 = auav.multiply_with(&rurv, binomials)?;
    let term3 = au2.multiply_with(&rv2, binomials)?;
    let t = term1
        .add_scaled_with(&term2, -2.0, binomials)?
        .add_scaled_with(&term3, 1.0, binomials)?;
    let x2 = ax.dot(&ax, binomials)?;
    let side = d_vec.dot(&ax, binomials)?;
    let signed_side = if distance < 0.0 {
        side.scaled(-1.0)
    } else {
        side
    };
    let weight_min = weight.min_coefficient();
    let x2_min = x2.min_coefficient();
    let side_min = signed_side.min_coefficient();
    if !(weight_min.is_finite()
        && weight_min > 0.0
        && x2_min.is_finite()
        && x2_min > 0.0
        && side_min.is_finite()
        && side_min > 0.0)
    {
        return None;
    }
    let e_bound = e.max_abs_coefficient() / (weight_min * weight_min);
    let tau2_bound = t.max_coefficient().max(0.0) / (x2_min * weight_min * weight_min);
    let bound = elber_cohen_bound(distance, e_bound, tau2_bound)?;
    let coefficient_scale = p
        .max_abs()
        .max(g.max_abs())
        .max(weight.max_abs_coefficient())
        .max(scale)
        .max(distance.abs())
        .max(1.0);
    let padding = 4096.0 * f64::EPSILON * coefficient_scale;
    Some(bound + padding)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_geom::convert_surface::{
        cone_to_bspline, cylinder_to_bspline, plane_to_bspline, sphere_to_bspline, torus_to_bspline,
    };
    use ocad_geom::{Cone, Cylinder, Plane, Sphere, Torus};

    fn graph_surface(coefficient: f64, saddle: bool) -> BSplineSurface {
        let knots = vec![-1.0, -1.0, -1.0, 1.0, 1.0, 1.0];
        let axis = [-1.0f64, 0.0, 1.0];
        let square_controls = [1.0f64, -1.0, 1.0];
        let mut controls = Vec::with_capacity(9);
        for j in 0..3 {
            for i in 0..3 {
                let z = if saddle {
                    coefficient * (square_controls[i] - square_controls[j])
                } else {
                    coefficient * (square_controls[i] + square_controls[j])
                };
                controls.push(Vector4::new(axis[i], axis[j], z, 1.0));
            }
        }
        BSplineSurface::try_new(2, 2, knots.clone(), knots, controls).unwrap()
    }

    fn example_plane() -> BSplineSurface {
        let plane = Plane::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        plane_to_bspline(&plane, 0.0, 2.0, 0.0, 1.0).unwrap()
    }

    fn example_cylinder() -> BSplineSurface {
        let cylinder = Cylinder::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
        )
        .unwrap();
        cylinder_to_bspline(&cylinder, 0.0, 3.0).unwrap()
    }

    fn example_cone() -> BSplineSurface {
        let cone = Cone::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            std::f64::consts::FRAC_PI_6,
        )
        .unwrap();
        cone_to_bspline(&cone, 1.0, 3.0).unwrap()
    }

    fn example_sphere() -> BSplineSurface {
        let sphere = Sphere::try_new(
            Point3::new(1.0, -1.0, 2.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            3.0,
        )
        .unwrap();
        sphere_to_bspline(&sphere).unwrap()
    }

    fn example_torus() -> BSplineSurface {
        let torus = Torus::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            5.0,
            1.5,
        )
        .unwrap();
        torus_to_bspline(&torus).unwrap()
    }

    #[test]
    fn analytic_bspline_offsets_are_exact_to_rounding() {
        let tolerance = Tolerances::spike();
        let cases = [
            (example_plane(), 0.7, 3e-11),
            (example_cylinder(), 0.5, 3e-11),
            (example_cone(), 0.3, 3e-11),
            (example_sphere(), 0.5, 3e-11),
            (example_torus(), 0.3, 3e-11),
        ];
        for (surface, distance, expected) in cases {
            let net = offset_bspline(&surface, distance, &tolerance, false).unwrap();
            assert_eq!(net.accuracy, OffsetAccuracy::Exact);
            assert_eq!(net.bound, 0.0);
            let error = net.max_sampled_error(9).unwrap();
            assert!(
                error <= expected,
                "exact offset error {error} exceeds {expected}"
            );
        }
    }

    #[test]
    fn inverted_analytic_offsets_remain_exact() {
        let tolerance = Tolerances::spike();
        let cases = [(example_cylinder(), -3.5), (example_sphere(), -4.0)];
        for (surface, distance) in cases {
            let net = offset_bspline(&surface, distance, &tolerance, false).unwrap();
            assert_eq!(net.accuracy, OffsetAccuracy::Exact);
            assert_eq!(net.bound, 0.0);
            let error = net.max_sampled_error(7).unwrap();
            assert!(error <= 3e-10, "inverted exact offset error {error}");
        }
    }

    #[test]
    fn fitted_offset_error_decreases_with_tighter_tolerance_and_is_uncertified() {
        let surface = graph_surface(1.5, false);
        let tolerances = [5.0e-2, 1.0e-2, 2.0e-3, 5.0e-4];
        let mut previous = f64::INFINITY;
        for tolerance in tolerances {
            let options = OffsetNetOptions {
                certify: false,
                max_rounds: 12,
                max_spans: 128,
            };
            let net = offset_bspline_with_options(
                &surface,
                0.1,
                &Tolerances {
                    linear: tolerance,
                    angular: tolerance,
                },
                &options,
            )
            .unwrap();
            assert_eq!(net.accuracy, OffsetAccuracy::Uncertified);
            assert!(net.bound.is_finite());
            assert!(
                net.bound <= tolerance,
                "bound {} tolerance {tolerance}",
                net.bound
            );
            let sampled = net.max_sampled_error(9).unwrap();
            assert!(sampled <= tolerance * 2.0 + 1e-12);
            assert!(
                net.bound <= previous + 1e-12,
                "error increased: {} > {previous}",
                net.bound
            );
            previous = net.bound;
        }
    }

    #[test]
    fn certification_switch_produces_certified_and_uncertified_nets() {
        let surface = graph_surface(1.5, false);
        let tolerance = Tolerances {
            linear: 1.0e-2,
            angular: 1.0e-9,
        };
        let options_uncertified = OffsetNetOptions {
            certify: false,
            max_rounds: 8,
            max_spans: 64,
        };
        let uncertified =
            offset_bspline_with_options(&surface, 0.1, &tolerance, &options_uncertified).unwrap();
        assert_eq!(uncertified.accuracy, OffsetAccuracy::Uncertified);
        let options_certified = OffsetNetOptions {
            certify: true,
            max_rounds: 8,
            max_spans: 64,
        };
        let certified =
            offset_bspline_with_options(&surface, 0.1, &tolerance, &options_certified).unwrap();
        assert_eq!(certified.accuracy, OffsetAccuracy::Certified);
        assert!(certified.bound.is_finite());
        assert!(certified.bound <= tolerance.linear);
        let sampled = certified.max_sampled_error(7).unwrap();
        assert!(sampled <= certified.bound + 1e-10);
    }

    #[test]
    fn fold_is_rejected_with_max_safe_distance() {
        let surface = graph_surface(4.0, true);
        let error = offset_bspline(
            &surface,
            0.2,
            &Tolerances {
                linear: 1.0e-3,
                angular: 1.0e-9,
            },
            false,
        )
        .unwrap_err();
        match error {
            OffsetNetError::Folded { distance, max_safe } => {
                assert!((distance - 0.2).abs() < 1e-12);
                assert!(max_safe > 0.0 && max_safe < 0.2, "max_safe={max_safe}");
                assert!((max_safe - 0.125).abs() < 1.0e-2, "max_safe={max_safe}");
            }
            other => panic!("expected folded error, got {other:?}"),
        }
    }

    #[test]
    fn budget_exhaustion_returns_not_certified() {
        let surface = graph_surface(1.5, false);
        let tolerance = Tolerances {
            linear: 1.0e-10,
            angular: 1.0e-12,
        };
        let options = OffsetNetOptions {
            certify: false,
            max_rounds: 0,
            max_spans: 8,
        };
        let error = offset_bspline_with_options(&surface, 0.1, &tolerance, &options).unwrap_err();
        match error {
            OffsetNetError::NotCertified {
                measured: Some(bound),
                ..
            } => {
                assert!(
                    bound > tolerance.linear,
                    "measured {bound} must exceed the tolerance"
                );
            }
            other => panic!("expected a measured bound, got {other:?}"),
        }

        let options = OffsetNetOptions {
            certify: true,
            max_rounds: 0,
            max_spans: 8,
        };
        let error = offset_bspline_with_options(&surface, 0.1, &tolerance, &options).unwrap_err();
        assert!(
            matches!(error, OffsetNetError::NotCertified { .. }),
            "{error:?}"
        );

        let span_options = OffsetNetOptions {
            certify: false,
            max_rounds: 2,
            max_spans: 1,
        };
        let span_tolerance = Tolerances {
            linear: 1.0e-8,
            angular: 1.0e-12,
        };
        let error =
            offset_bspline_with_options(&surface, 0.1, &span_tolerance, &span_options).unwrap_err();
        assert!(
            matches!(error, OffsetNetError::NotCertified { .. }),
            "{error:?}"
        );
    }

    #[test]
    fn bernstein_polynomials_and_elber_cohen_bound() {
        let x = Bernstein2::try_new(1, 0, vec![0.0, 1.0]).unwrap();
        let y = Bernstein2::try_new(1, 0, vec![2.0, 3.0]).unwrap();
        let product = x.multiply(&y).unwrap();
        assert_eq!(product.degrees(), (2, 0));
        let expected = [0.0, 1.0, 3.0];
        for (got, want) in product.coefficients().iter().zip(expected.iter()) {
            assert!((got - want).abs() < 1e-12);
        }
        let elevated = y.elevate(2, 0).unwrap();
        for (got, want) in elevated.coefficients().iter().zip([2.0, 2.5, 3.0].iter()) {
            assert!((got - want).abs() < 1e-12);
        }
        assert!((product.evaluate(0.25, 0.5) - 0.25 * 2.25).abs() < 1e-12);
        assert!((product.min_coefficient() - 0.0).abs() < 1e-12);
        assert!((product.max_coefficient() - 3.0).abs() < 1e-12);

        let bound = elber_cohen_bound(2.0, 0.75, 1.0).unwrap();
        let expected_bound = 1.0 + (0.75 + 1.0) / 2.0;
        assert!((bound - expected_bound).abs() < 1e-12);
        assert!(elber_cohen_bound(0.0, 1.0, 1.0).is_none());
        assert!(elber_cohen_bound(1.0, 1.0, -1.0).is_none());
    }
}
