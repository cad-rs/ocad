//! Analytic surface offsets, exact differential geometry, and curvature
//! classification (O-501 analytic first slice).
//!
//! The mapping follows `O(u, v) = S(u, v) + d * N(u, v)` where `N` is the
//! unit normal of the surface's own `du x dv` parametrization. A positive
//! distance moves along that normal; a face's orientation is folded into
//! the signed distance by the caller. All five analytic families map back
//! to the same family (G-01), never through a spline approximation.
//!
//! The sign of the displacement is relative to the natural normal above,
//! not to a geometric notion of "outward". For a right-handed frame the
//! natural normal of a cylinder, sphere, or torus matches the familiar
//! outward radial field; a left-handed frame reverses it and is handled
//! through the frame orientation sign.

use nalgebra::{Matrix2, Point3, Vector3};
use ocad_math::Tolerances;
use ocad_math::deterministic::{cos, sin, tan};
use thiserror::Error;

use crate::{AnalyticSurface, Cone, Cylinder, Plane, Sphere, SurfacePoint, Torus};

/// Typed failures of analytic offset evaluation and classification.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum OffsetGeomError {
    /// A distance, parameter, or derived coordinate was NaN or infinite.
    #[error("non-finite offset parameter")]
    NonFinite,
    /// The surface normal vanished or became numerically degenerate.
    #[error("surface normal is degenerate")]
    DegenerateNormal,
    /// An analytic offset collapsed to a zero-radius spine.
    #[error("analytic offset collapses to a spine")]
    Spine,
    /// A spindle torus cannot be offset by a single same-family map.
    #[error("spindle torus input cannot be mapped to a single offset torus")]
    SpindleInput,
    /// Constructing the mapped analytic surface rejected its parameters.
    #[error("offset surface construction is invalid")]
    InvalidSurface,
}

/// Parameter mapping from base surface parameters to offset surface
/// parameters.
///
/// The mapped offset surface `S'` satisfies
/// `S'(map(u, v)) = S(u, v) + d * N(u, v)` for the base parameters `(u, v)`.
/// Only the cone produces a nonzero shift among the non-inverted cases; an
/// inverted torus shifts the tube angle by `pi`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SurfaceMap {
    /// The offset surface keeps the base parameters.
    Identity,
    /// The offset surface parameters are `(u + du, v + dv)`.
    Affine {
        /// Shift of the first parameter.
        du: f64,
        /// Shift of the second parameter.
        dv: f64,
    },
}

impl SurfaceMap {
    /// Builds the translation map `(u, v) -> (u + du, v + dv)`, collapsing
    /// to [`SurfaceMap::Identity`] when both shifts are zero.
    pub fn translation(du: f64, dv: f64) -> Self {
        if du == 0.0 && dv == 0.0 {
            Self::Identity
        } else {
            Self::Affine { du, dv }
        }
    }

    /// Maps base parameters to offset surface parameters.
    pub fn map(&self, u: f64, v: f64) -> (f64, f64) {
        match self {
            Self::Identity => (u, v),
            Self::Affine { du, dv } => (u + du, v + dv),
        }
    }

    /// Maps offset surface parameters back to base parameters.
    pub fn inverse(&self, u: f64, v: f64) -> (f64, f64) {
        match self {
            Self::Identity => (u, v),
            Self::Affine { du, dv } => (u - du, v - dv),
        }
    }

    /// Whether the mapping preserves parameters.
    pub fn is_identity(&self) -> bool {
        matches!(self, Self::Identity)
    }
}

/// Result of offsetting an analytic surface along its natural normal.
#[derive(Debug, Clone, PartialEq)]
pub enum AnalyticOffset {
    /// A same-family surface with the same orientation and a valid radius.
    Regular(AnalyticSurface),
    /// A same-family surface whose signed radius crossed zero; the surface
    /// is kept with its positive radius and reversed orientation, for the
    /// later winding stage to discard or resolve.
    Inverted(AnalyticSurface),
    /// The offset collapsed to an axis, point, or circle of zero radius.
    Spine,
}

impl AnalyticOffset {
    /// The mapped surface, when the offset is not a spine.
    pub fn surface(&self) -> Option<&AnalyticSurface> {
        match self {
            Self::Regular(surface) | Self::Inverted(surface) => Some(surface),
            Self::Spine => None,
        }
    }

    /// Consumes the result and returns the mapped surface.
    pub fn into_surface(self) -> Option<AnalyticSurface> {
        match self {
            Self::Regular(surface) | Self::Inverted(surface) => Some(surface),
            Self::Spine => None,
        }
    }

    /// Whether the result is a regular same-family surface.
    pub fn is_regular(&self) -> bool {
        matches!(self, Self::Regular(_))
    }

    /// Whether the result is an inverted same-family surface.
    pub fn is_inverted(&self) -> bool {
        matches!(self, Self::Inverted(_))
    }

    /// Whether the result collapsed to a spine.
    pub fn is_spine(&self) -> bool {
        matches!(self, Self::Spine)
    }

    /// Whether the mapped torus is self-intersecting (`minor >= major`).
    ///
    /// This flag is reported alongside the regular/inverted classification;
    /// a spindle torus is never silently treated as an ordinary torus.
    pub fn is_spindle(&self) -> bool {
        match self.surface() {
            Some(AnalyticSurface::Torus(torus)) => torus.minor_radius() >= torus.major_radius(),
            _ => false,
        }
    }
}

/// Offsets one analytic surface by `distance` along its natural normal.
///
/// `distance` is signed: positive moves along `normalize(du x dv)`. Zero
/// radius classification uses exact zero here; callers applying a model
/// tolerance should use [`offset_analytic_with_tolerance`].
pub fn offset_analytic(
    surface: &AnalyticSurface,
    distance: f64,
) -> Result<AnalyticOffset, OffsetGeomError> {
    if !distance.is_finite() {
        return Err(OffsetGeomError::NonFinite);
    }
    offset_analytic_inner(surface, distance, None)
}

/// Offsets one analytic surface with tolerance-aware zero classification.
///
/// A radius whose magnitude is within `tolerance.linear` of zero is
/// classified as [`AnalyticOffset::Spine`] instead of inverted.
pub fn offset_analytic_with_tolerance(
    surface: &AnalyticSurface,
    distance: f64,
    tolerance: &Tolerances,
) -> Result<AnalyticOffset, OffsetGeomError> {
    if !distance.is_finite() {
        return Err(OffsetGeomError::NonFinite);
    }
    offset_analytic_inner(surface, distance, Some(tolerance))
}

fn offset_analytic_inner(
    surface: &AnalyticSurface,
    distance: f64,
    tolerance: Option<&Tolerances>,
) -> Result<AnalyticOffset, OffsetGeomError> {
    match surface {
        AnalyticSurface::Plane(plane) => {
            let origin = plane.origin() + plane.normal() * distance;
            if !finite_point(origin) {
                return Err(OffsetGeomError::NonFinite);
            }
            let mapped = Plane::try_new(origin, plane.u_dir(), plane.v_dir())
                .map_err(|_| OffsetGeomError::InvalidSurface)?;
            Ok(AnalyticOffset::Regular(AnalyticSurface::Plane(mapped)))
        }
        AnalyticSurface::Cylinder(cylinder) => {
            let sigma = frame_sign(cylinder.x_dir(), cylinder.y_dir(), cylinder.axis());
            let signed = cylinder.radius() + distance * sigma;
            if !signed.is_finite() {
                return Err(OffsetGeomError::NonFinite);
            }
            if radius_is_zero(signed, tolerance) {
                return Ok(AnalyticOffset::Spine);
            }
            let radius = signed.abs();
            let (x_dir, y_dir) = if signed > 0.0 {
                (cylinder.x_dir(), cylinder.y_dir())
            } else {
                (-cylinder.x_dir(), -cylinder.y_dir())
            };
            let mapped =
                Cylinder::try_new(cylinder.origin(), cylinder.axis(), x_dir, y_dir, radius)
                    .map_err(|_| OffsetGeomError::InvalidSurface)?;
            let mapped = AnalyticSurface::Cylinder(mapped);
            Ok(if signed > 0.0 {
                AnalyticOffset::Regular(mapped)
            } else {
                AnalyticOffset::Inverted(mapped)
            })
        }
        AnalyticSurface::Cone(cone) => {
            let shift = cone_shift(cone, distance)?;
            let mapped = Cone::try_new(
                shift.apex,
                cone.axis(),
                cone.x_dir(),
                cone.y_dir(),
                cone.semi_angle(),
            )
            .map_err(|_| OffsetGeomError::InvalidSurface)?
            .with_v_zero(shift.v_zero);
            Ok(AnalyticOffset::Regular(AnalyticSurface::Cone(mapped)))
        }
        AnalyticSurface::Sphere(sphere) => {
            let sigma = frame_sign(sphere.x_dir(), sphere.y_dir(), sphere.z_dir());
            let signed = sphere.radius() + distance * sigma;
            if !signed.is_finite() {
                return Err(OffsetGeomError::NonFinite);
            }
            if radius_is_zero(signed, tolerance) {
                return Ok(AnalyticOffset::Spine);
            }
            let radius = signed.abs();
            let (x_dir, y_dir, z_dir) = if signed > 0.0 {
                (sphere.x_dir(), sphere.y_dir(), sphere.z_dir())
            } else {
                (-sphere.x_dir(), -sphere.y_dir(), -sphere.z_dir())
            };
            let mapped = Sphere::try_new(sphere.center(), x_dir, y_dir, z_dir, radius)
                .map_err(|_| OffsetGeomError::InvalidSurface)?;
            let mapped = AnalyticSurface::Sphere(mapped);
            Ok(if signed > 0.0 {
                AnalyticOffset::Regular(mapped)
            } else {
                AnalyticOffset::Inverted(mapped)
            })
        }
        AnalyticSurface::Torus(torus) => {
            let major = torus.major_radius();
            let minor = torus.minor_radius();
            if major < minor {
                return Err(OffsetGeomError::SpindleInput);
            }
            let sigma = frame_sign(torus.x_dir(), torus.y_dir(), torus.z_dir());
            let signed = minor + distance * sigma;
            if !signed.is_finite() {
                return Err(OffsetGeomError::NonFinite);
            }
            if radius_is_zero(signed, tolerance) {
                return Ok(AnalyticOffset::Spine);
            }
            let radius = signed.abs();
            let mapped = Torus::try_new(
                torus.center(),
                torus.x_dir(),
                torus.y_dir(),
                torus.z_dir(),
                major,
                radius,
            )
            .map_err(|_| OffsetGeomError::InvalidSurface)?;
            let mapped = AnalyticSurface::Torus(mapped);
            Ok(if signed > 0.0 {
                AnalyticOffset::Regular(mapped)
            } else {
                AnalyticOffset::Inverted(mapped)
            })
        }
    }
}

/// Parameter mapping from the base analytic surface to its offset surface.
///
/// The returned map is independent of the analytic offset classification
/// except that a collapsed spine has no usable mapping and returns
/// [`OffsetGeomError::Spine`].
pub fn offset_surface_map(
    surface: &AnalyticSurface,
    distance: f64,
) -> Result<SurfaceMap, OffsetGeomError> {
    if !distance.is_finite() {
        return Err(OffsetGeomError::NonFinite);
    }
    offset_surface_map_inner(surface, distance, None)
}

/// Parameter mapping with tolerance-aware spine classification.
pub fn offset_surface_map_with_tolerance(
    surface: &AnalyticSurface,
    distance: f64,
    tolerance: &Tolerances,
) -> Result<SurfaceMap, OffsetGeomError> {
    if !distance.is_finite() {
        return Err(OffsetGeomError::NonFinite);
    }
    offset_surface_map_inner(surface, distance, Some(tolerance))
}

fn offset_surface_map_inner(
    surface: &AnalyticSurface,
    distance: f64,
    tolerance: Option<&Tolerances>,
) -> Result<SurfaceMap, OffsetGeomError> {
    match surface {
        AnalyticSurface::Plane(_) => Ok(SurfaceMap::Identity),
        AnalyticSurface::Cylinder(cylinder) => {
            let sigma = frame_sign(cylinder.x_dir(), cylinder.y_dir(), cylinder.axis());
            let signed = cylinder.radius() + distance * sigma;
            if !signed.is_finite() {
                return Err(OffsetGeomError::NonFinite);
            }
            if radius_is_zero(signed, tolerance) {
                return Err(OffsetGeomError::Spine);
            }
            Ok(SurfaceMap::Identity)
        }
        AnalyticSurface::Sphere(sphere) => {
            let sigma = frame_sign(sphere.x_dir(), sphere.y_dir(), sphere.z_dir());
            let signed = sphere.radius() + distance * sigma;
            if !signed.is_finite() {
                return Err(OffsetGeomError::NonFinite);
            }
            if radius_is_zero(signed, tolerance) {
                return Err(OffsetGeomError::Spine);
            }
            Ok(SurfaceMap::Identity)
        }
        AnalyticSurface::Cone(cone) => {
            let shift = cone_shift(cone, distance)?;
            Ok(SurfaceMap::translation(0.0, shift.dv))
        }
        AnalyticSurface::Torus(torus) => {
            let major = torus.major_radius();
            let minor = torus.minor_radius();
            if major < minor {
                return Err(OffsetGeomError::SpindleInput);
            }
            let sigma = frame_sign(torus.x_dir(), torus.y_dir(), torus.z_dir());
            let signed = minor + distance * sigma;
            if !signed.is_finite() {
                return Err(OffsetGeomError::NonFinite);
            }
            if radius_is_zero(signed, tolerance) {
                return Err(OffsetGeomError::Spine);
            }
            if signed < 0.0 {
                Ok(SurfaceMap::Affine {
                    du: 0.0,
                    dv: std::f64::consts::PI,
                })
            } else {
                Ok(SurfaceMap::Identity)
            }
        }
    }
}

struct ConeShift {
    apex: Point3<f64>,
    dv: f64,
    v_zero: f64,
}

fn cone_shift(cone: &Cone, distance: f64) -> Result<ConeShift, OffsetGeomError> {
    let semi = cone.semi_angle();
    let sin_a = sin(semi);
    let abs_sin = sin_a.abs();
    if !abs_sin.is_finite() || abs_sin <= 0.0 {
        return Err(OffsetGeomError::InvalidSurface);
    }
    let cos_a = cos(semi);
    let sigma = frame_sign(cone.x_dir(), cone.y_dir(), cone.axis());
    let apex_shift = distance * sigma / abs_sin;
    let d_v = distance * sigma * cos_a * cos_a / abs_sin;
    let apex = cone.apex() - cone.axis() * apex_shift;
    let v_zero = cone.v_zero() + d_v;
    if !finite_point(apex) || !d_v.is_finite() || !v_zero.is_finite() {
        return Err(OffsetGeomError::NonFinite);
    }
    Ok(ConeShift {
        apex,
        dv: d_v,
        v_zero,
    })
}

fn radius_is_zero(radius: f64, tolerance: Option<&Tolerances>) -> bool {
    match tolerance {
        Some(tolerance) => tolerance.is_zero(radius),
        None => radius == 0.0,
    }
}

fn frame_sign(x: Vector3<f64>, y: Vector3<f64>, z: Vector3<f64>) -> f64 {
    if z.dot(&x.cross(&y)) < 0.0 { -1.0 } else { 1.0 }
}

fn finite_point(point: Point3<f64>) -> bool {
    point.iter().all(|coordinate| coordinate.is_finite())
}

fn finite_vector(vector: Vector3<f64>) -> bool {
    vector.iter().all(|coordinate| coordinate.is_finite())
}

/// Position, first and second partial derivatives, and the natural unit
/// normal of an analytic surface at `(u, v)`.
///
/// The normal is `normalize(du x dv)`, matching [`AnalyticSurface::evaluate`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceJet {
    /// Surface position.
    pub point: Point3<f64>,
    /// First partial derivative with respect to `u`.
    pub du: Vector3<f64>,
    /// First partial derivative with respect to `v`.
    pub dv: Vector3<f64>,
    /// Second partial derivative `d2S/du2`.
    pub duu: Vector3<f64>,
    /// Mixed second partial derivative `d2S/dudv`.
    pub duv: Vector3<f64>,
    /// Second partial derivative `d2S/dv2`.
    pub dvv: Vector3<f64>,
    /// Natural unit normal `normalize(du x dv)`.
    pub normal: Vector3<f64>,
}

impl SurfaceJet {
    /// Position and normal as a surface evaluation point.
    pub fn surface_point(&self) -> SurfacePoint {
        SurfacePoint {
            point: self.point,
            normal: self.normal,
        }
    }
}

/// Evaluates an analytic surface's exact jet; degenerate normals error.
pub fn analytic_jet(
    surface: &AnalyticSurface,
    u: f64,
    v: f64,
) -> Result<SurfaceJet, OffsetGeomError> {
    if !u.is_finite() || !v.is_finite() {
        return Err(OffsetGeomError::NonFinite);
    }
    analytic_jet_inner(surface, u, v, None)
}

/// Evaluates an analytic surface's exact jet, rejecting normals whose
/// magnitudes or directions degenerate within `tolerance`.
pub fn analytic_jet_with_tolerance(
    surface: &AnalyticSurface,
    u: f64,
    v: f64,
    tolerance: &Tolerances,
) -> Result<SurfaceJet, OffsetGeomError> {
    if !u.is_finite() || !v.is_finite() {
        return Err(OffsetGeomError::NonFinite);
    }
    analytic_jet_inner(surface, u, v, Some(tolerance))
}

fn analytic_jet_inner(
    surface: &AnalyticSurface,
    u: f64,
    v: f64,
    tolerance: Option<&Tolerances>,
) -> Result<SurfaceJet, OffsetGeomError> {
    let (point, du, dv, duu, duv, dvv) = match surface {
        AnalyticSurface::Plane(plane) => {
            let point = plane.point(u, v);
            (
                point,
                plane.u_dir(),
                plane.v_dir(),
                Vector3::zeros(),
                Vector3::zeros(),
                Vector3::zeros(),
            )
        }
        AnalyticSurface::Cylinder(cylinder) => {
            let (c, s) = (cos(u), sin(u));
            let radial = c * cylinder.x_dir() + s * cylinder.y_dir();
            let tangent = -s * cylinder.x_dir() + c * cylinder.y_dir();
            let radius = cylinder.radius();
            (
                cylinder.point(u, v),
                tangent * radius,
                cylinder.axis(),
                -radial * radius,
                Vector3::zeros(),
                Vector3::zeros(),
            )
        }
        AnalyticSurface::Cone(cone) => {
            let (c, s) = (cos(u), sin(u));
            let radial = c * cone.x_dir() + s * cone.y_dir();
            let tangent = -s * cone.x_dir() + c * cone.y_dir();
            let slope = tan(cone.semi_angle());
            let axial_derivative = v * slope;
            (
                cone.point(u, v),
                tangent * axial_derivative,
                cone.axis() + radial * slope,
                -radial * axial_derivative,
                tangent * slope,
                Vector3::zeros(),
            )
        }
        AnalyticSurface::Sphere(sphere) => {
            let (cu, su) = (cos(u), sin(u));
            let (cv, sv) = (cos(v), sin(v));
            let radial = cu * sphere.x_dir() + su * sphere.y_dir();
            let tangent = -su * sphere.x_dir() + cu * sphere.y_dir();
            let radius = sphere.radius();
            let meridian = -sv * radial + cv * sphere.z_dir();
            (
                sphere.point(u, v),
                tangent * (radius * cv),
                meridian * radius,
                radial * (-radius * cv),
                tangent * (-radius * sv),
                (cv * radial + sv * sphere.z_dir()) * (-radius),
            )
        }
        AnalyticSurface::Torus(torus) => {
            let (cu, su) = (cos(u), sin(u));
            let (cv, sv) = (cos(v), sin(v));
            let radial = cu * torus.x_dir() + su * torus.y_dir();
            let tangent = -su * torus.x_dir() + cu * torus.y_dir();
            let minor = torus.minor_radius();
            let ring = torus.major_radius() + minor * cv;
            let meridian = -sv * radial + cv * torus.z_dir();
            (
                torus.point(u, v),
                tangent * ring,
                meridian * minor,
                radial * (-ring),
                tangent * (-minor * sv),
                radial * (-minor * cv) + torus.z_dir() * (-minor * sv),
            )
        }
    };
    if !finite_point(point)
        || !finite_vector(du)
        || !finite_vector(dv)
        || !finite_vector(duu)
        || !finite_vector(duv)
        || !finite_vector(dvv)
    {
        return Err(OffsetGeomError::NonFinite);
    }
    let cross = du.cross(&dv);
    let area = cross.norm();
    let du_norm = du.norm();
    let dv_norm = dv.norm();
    if !area.is_finite() || !du_norm.is_finite() || !dv_norm.is_finite() {
        return Err(OffsetGeomError::NonFinite);
    }
    if area <= 0.0 || du_norm <= 0.0 || dv_norm <= 0.0 {
        return Err(OffsetGeomError::DegenerateNormal);
    }
    if let Some(tolerance) = tolerance {
        let max_norm = du_norm.max(dv_norm);
        let min_norm = du_norm.min(dv_norm);
        if min_norm <= tolerance.angular * max_norm || area <= tolerance.angular * du_norm * dv_norm
        {
            return Err(OffsetGeomError::DegenerateNormal);
        }
    }
    let normal = cross / area;
    if !finite_vector(normal) {
        return Err(OffsetGeomError::NonFinite);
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

/// Exact jet of an offset analytic surface with respect to the base
/// parameters `(u, v)`.
///
/// The returned derivatives are the base-parameter partials of
/// `O(u, v) = S(u, v) + d * N(u, v)`; a shifted parameter map does not
/// change them because it is a translation.
pub fn offset_jet(
    surface: &AnalyticSurface,
    distance: f64,
    u: f64,
    v: f64,
) -> Result<SurfaceJet, OffsetGeomError> {
    offset_jet_inner(surface, distance, u, v, None)
}

/// Exact offset jet with tolerance-aware classification and degeneracy
/// checks.
pub fn offset_jet_with_tolerance(
    surface: &AnalyticSurface,
    distance: f64,
    u: f64,
    v: f64,
    tolerance: &Tolerances,
) -> Result<SurfaceJet, OffsetGeomError> {
    offset_jet_inner(surface, distance, u, v, Some(tolerance))
}

fn offset_jet_inner(
    surface: &AnalyticSurface,
    distance: f64,
    u: f64,
    v: f64,
    tolerance: Option<&Tolerances>,
) -> Result<SurfaceJet, OffsetGeomError> {
    if !distance.is_finite() || !u.is_finite() || !v.is_finite() {
        return Err(OffsetGeomError::NonFinite);
    }
    let _base = match tolerance {
        Some(tolerance) => analytic_jet_with_tolerance(surface, u, v, tolerance)?,
        None => analytic_jet(surface, u, v)?,
    };
    let offset = match tolerance {
        Some(tolerance) => offset_analytic_with_tolerance(surface, distance, tolerance)?,
        None => offset_analytic(surface, distance)?,
    };
    let mapped_surface = match &offset {
        AnalyticOffset::Regular(mapped) | AnalyticOffset::Inverted(mapped) => mapped,
        AnalyticOffset::Spine => return Err(OffsetGeomError::Spine),
    };
    let map = match tolerance {
        Some(tolerance) => offset_surface_map_with_tolerance(surface, distance, tolerance)?,
        None => offset_surface_map(surface, distance)?,
    };
    let (mapped_u, mapped_v) = map.map(u, v);
    if !mapped_u.is_finite() || !mapped_v.is_finite() {
        return Err(OffsetGeomError::NonFinite);
    }
    match tolerance {
        Some(tolerance) => {
            analytic_jet_with_tolerance(mapped_surface, mapped_u, mapped_v, tolerance)
        }
        None => analytic_jet(mapped_surface, mapped_u, mapped_v),
    }
}

/// Offset surface position and natural normal at base parameters `(u, v)`.
pub fn offset_point(
    surface: &AnalyticSurface,
    distance: f64,
    u: f64,
    v: f64,
) -> Result<SurfacePoint, OffsetGeomError> {
    offset_jet(surface, distance, u, v).map(|jet| jet.surface_point())
}

/// Offset surface position and natural normal with tolerance-aware checks.
pub fn offset_point_with_tolerance(
    surface: &AnalyticSurface,
    distance: f64,
    u: f64,
    v: f64,
    tolerance: &Tolerances,
) -> Result<SurfacePoint, OffsetGeomError> {
    offset_jet_with_tolerance(surface, distance, u, v, tolerance).map(|jet| jet.surface_point())
}

/// Shape operator matrix of a surface jet in the `(du, dv)` coordinate
/// basis, using the convention `n_u = -W(du)`, `n_v = -W(dv)`.
///
/// The second fundamental form uses `n · S_ij`; convex surfaces with an
/// outward natural normal therefore have negative principal curvatures.
pub fn shape_operator(jet: &SurfaceJet) -> Result<Matrix2<f64>, OffsetGeomError> {
    let first_uu = jet.du.dot(&jet.du);
    let first_uv = jet.du.dot(&jet.dv);
    let first_vv = jet.dv.dot(&jet.dv);
    let determinant = first_uu * first_vv - first_uv * first_uv;
    if !determinant.is_finite() || determinant <= 0.0 {
        return Err(OffsetGeomError::DegenerateNormal);
    }
    let second_uu = jet.normal.dot(&jet.duu);
    let second_uv = jet.normal.dot(&jet.duv);
    let second_vv = jet.normal.dot(&jet.dvv);
    let w00 = (first_vv * second_uu - first_uv * second_uv) / determinant;
    let w01 = (first_vv * second_uv - first_uv * second_vv) / determinant;
    let w10 = (first_uu * second_uv - first_uv * second_uu) / determinant;
    let w11 = (first_uu * second_vv - first_uv * second_uv) / determinant;
    let matrix = Matrix2::new(w00, w01, w10, w11);
    if !matrix.iter().all(|value| value.is_finite()) {
        return Err(OffsetGeomError::NonFinite);
    }
    Ok(matrix)
}

/// Exact shape operator of an analytic surface at `(u, v)`.
pub fn analytic_shape_operator(
    surface: &AnalyticSurface,
    u: f64,
    v: f64,
) -> Result<Matrix2<f64>, OffsetGeomError> {
    let jet = analytic_jet(surface, u, v)?;
    shape_operator(&jet)
}

/// Shape operator with tolerance-aware normal degeneracy checks.
pub fn analytic_shape_operator_with_tolerance(
    surface: &AnalyticSurface,
    u: f64,
    v: f64,
    tolerance: &Tolerances,
) -> Result<Matrix2<f64>, OffsetGeomError> {
    let jet = analytic_jet_with_tolerance(surface, u, v, tolerance)?;
    shape_operator(&jet)
}

/// First partial derivatives of the offset `O = S + d * N` at `(u, v)`
/// from the base jet and the shape operator, without finite differences.
pub fn offset_first_derivatives(
    base: &SurfaceJet,
    distance: f64,
) -> Result<(Vector3<f64>, Vector3<f64>), OffsetGeomError> {
    if !distance.is_finite() {
        return Err(OffsetGeomError::NonFinite);
    }
    let shape = shape_operator(base)?;
    let normal_u = -(shape[(0, 0)] * base.du + shape[(1, 0)] * base.dv);
    let normal_v = -(shape[(0, 1)] * base.du + shape[(1, 1)] * base.dv);
    let du = base.du + distance * normal_u;
    let dv = base.dv + distance * normal_v;
    if !finite_vector(du) || !finite_vector(dv) {
        return Err(OffsetGeomError::NonFinite);
    }
    Ok((du, dv))
}

/// Principal curvatures at a point, ordered `k_min <= k_max`.
///
/// Curvatures follow the shape operator convention `II_ij = n · S_ij`:
/// a convex surface with its natural normal pointing outward has negative
/// principal curvatures.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrincipalCurvatures {
    /// Smaller principal curvature.
    pub k_min: f64,
    /// Larger principal curvature.
    pub k_max: f64,
}

impl PrincipalCurvatures {
    /// Mean curvature `(k_min + k_max) / 2`.
    pub fn mean(&self) -> f64 {
        0.5 * (self.k_min + self.k_max)
    }

    /// Gaussian curvature `k_min * k_max`.
    pub fn gaussian(&self) -> f64 {
        self.k_min * self.k_max
    }

    /// Signed principal radii of curvature `[1/k_min, 1/k_max]`, with
    /// positive infinity for zero curvature.
    pub fn principal_radii(&self) -> [f64; 2] {
        [curvature_radius(self.k_min), curvature_radius(self.k_max)]
    }

    /// Minimum absolute curvature radius `1 / max(|k_min|, |k_max|)`, or
    /// infinity for a planar point.
    pub fn min_curvature_radius(&self) -> f64 {
        let max_abs = self.k_min.abs().max(self.k_max.abs());
        if max_abs == 0.0 {
            f64::INFINITY
        } else {
            1.0 / max_abs
        }
    }

    /// Maximum safe offset distance magnitude `1 / max(|k_i|)`, the same
    /// value as [`Self::min_curvature_radius`].
    pub fn max_safe_offset(&self) -> f64 {
        self.min_curvature_radius()
    }

    /// Principal factors `[1 - d*k_min, 1 - d*k_max]` of the offset first
    /// fundamental form.
    pub fn offset_factors(&self, distance: f64) -> [f64; 2] {
        [1.0 - distance * self.k_min, 1.0 - distance * self.k_max]
    }

    /// Determinant of `I - d * W`, the product of the offset factors.
    pub fn determinant_offset_factor(&self, distance: f64) -> f64 {
        let factors = self.offset_factors(distance);
        factors[0] * factors[1]
    }

    /// Classifies an offset at this point.
    ///
    /// A principal factor zero within `tolerance.linear` (measured as an
    /// offset distance from the focal distance `1/k`) is a spine. Both
    /// factors positive is regular; both negative is a uniformly inverted
    /// sheet. Mixed signs fold when both curvatures are nonzero; a
    /// developable direction reports an inverted sheet.
    pub fn classify_offset(&self, distance: f64, tolerance: &Tolerances) -> CurvatureClass {
        let focal_min = focal_distance(self.k_min);
        let focal_max = focal_distance(self.k_max);
        if focal_min.is_some_and(|focal| tolerance.within(distance, focal)) {
            return CurvatureClass::Spine;
        }
        if focal_max.is_some_and(|focal| tolerance.within(distance, focal)) {
            return CurvatureClass::Spine;
        }
        let factors = self.offset_factors(distance);
        if factors[0] > 0.0 && factors[1] > 0.0 {
            CurvatureClass::Regular
        } else if (factors[0] < 0.0 && factors[1] < 0.0) || self.k_min == 0.0 || self.k_max == 0.0 {
            CurvatureClass::Inverted
        } else {
            CurvatureClass::Folds
        }
    }
}

fn curvature_radius(curvature: f64) -> f64 {
    if curvature == 0.0 {
        f64::INFINITY
    } else {
        1.0 / curvature
    }
}

fn focal_distance(curvature: f64) -> Option<f64> {
    if curvature == 0.0 {
        None
    } else {
        Some(1.0 / curvature)
    }
}

/// Classification of an offset's local regularity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CurvatureClass {
    /// Both principal factors are positive.
    Regular,
    /// The sheet is uniformly reversed or develops a reversed developable
    /// direction without folding.
    Inverted,
    /// A principal factor is zero within tolerance.
    Spine,
    /// The principal factors have mixed signs on a doubly-curved surface.
    Folds,
}

/// Principal curvatures of a jet.
pub fn principal_curvatures(jet: &SurfaceJet) -> Result<PrincipalCurvatures, OffsetGeomError> {
    let shape = shape_operator(jet)?;
    let w00 = shape[(0, 0)];
    let w01 = shape[(0, 1)];
    let w10 = shape[(1, 0)];
    let w11 = shape[(1, 1)];
    let trace = w00 + w11;
    // The difference-of-squares form avoids catastrophic cancellation near
    // a double eigenvalue (umbilic points) that trace^2 - 4*det suffers.
    let discriminant = ((w00 - w11) * (w00 - w11) + 4.0 * w01 * w10).max(0.0);
    let root = discriminant.sqrt();
    let k_min = 0.5 * (trace - root);
    let k_max = 0.5 * (trace + root);
    if !k_min.is_finite() || !k_max.is_finite() {
        return Err(OffsetGeomError::NonFinite);
    }
    Ok(PrincipalCurvatures { k_min, k_max })
}

/// Exact principal curvatures of an analytic surface at `(u, v)`.
pub fn analytic_principal_curvatures(
    surface: &AnalyticSurface,
    u: f64,
    v: f64,
) -> Result<PrincipalCurvatures, OffsetGeomError> {
    let jet = analytic_jet(surface, u, v)?;
    principal_curvatures(&jet)
}

/// Principal curvatures of an offset surface at base parameters `(u, v)`.
pub fn offset_principal_curvatures(
    surface: &AnalyticSurface,
    distance: f64,
    u: f64,
    v: f64,
) -> Result<PrincipalCurvatures, OffsetGeomError> {
    let jet = offset_jet(surface, distance, u, v)?;
    principal_curvatures(&jet)
}

/// Principal curvatures of an offset surface with tolerance-aware checks.
pub fn offset_principal_curvatures_with_tolerance(
    surface: &AnalyticSurface,
    distance: f64,
    u: f64,
    v: f64,
    tolerance: &Tolerances,
) -> Result<PrincipalCurvatures, OffsetGeomError> {
    let jet = offset_jet_with_tolerance(surface, distance, u, v, tolerance)?;
    principal_curvatures(&jet)
}

/// Curvature and fold verdict of an analytic offset at one parameter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OffsetCurvature {
    /// Principal curvatures of the base surface at the parameter.
    pub base: PrincipalCurvatures,
    /// Principal factors of `I - d * W`.
    pub factors: [f64; 2],
    /// Determinant of `I - d * W`.
    pub determinant_factor: f64,
    /// Curvature/fold classification, aligned with the analytic map.
    pub classification: CurvatureClass,
    /// Maximum safe offset magnitude at this point.
    pub max_safe: f64,
    /// Whether the mapped torus is self-intersecting.
    pub spindle: bool,
}

/// Computes the curvature quantities and fold classification of an
/// analytic offset at base parameters `(u, v)`.
pub fn offset_curvature(
    surface: &AnalyticSurface,
    distance: f64,
    u: f64,
    v: f64,
    tolerance: &Tolerances,
) -> Result<OffsetCurvature, OffsetGeomError> {
    if !distance.is_finite() {
        return Err(OffsetGeomError::NonFinite);
    }
    let jet = analytic_jet_with_tolerance(surface, u, v, tolerance)?;
    let base = principal_curvatures(&jet)?;
    let analytic = offset_analytic_with_tolerance(surface, distance, tolerance)?;
    let factors = base.offset_factors(distance);
    let determinant_factor = factors[0] * factors[1];
    let max_safe = base.min_curvature_radius();
    let spindle = analytic.is_spindle();
    let pointwise = base.classify_offset(distance, tolerance);
    let classification = if analytic.is_spine() || pointwise == CurvatureClass::Spine {
        CurvatureClass::Spine
    } else if matches!(analytic, AnalyticOffset::Inverted(_)) {
        CurvatureClass::Inverted
    } else if spindle {
        CurvatureClass::Regular
    } else {
        pointwise
    };
    Ok(OffsetCurvature {
        base,
        factors,
        determinant_factor,
        classification,
        max_safe,
        spindle,
    })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_math::Rigid3;

    const ORIGIN: Point3<f64> = Point3::new(0.0, 0.0, 0.0);
    const X: Vector3<f64> = Vector3::new(1.0, 0.0, 0.0);
    const Y: Vector3<f64> = Vector3::new(0.0, 1.0, 0.0);
    const Z: Vector3<f64> = Vector3::new(0.0, 0.0, 1.0);

    fn close(a: f64, b: f64, tolerance: f64) -> bool {
        (a - b).abs() <= tolerance
    }

    fn close_point(a: Point3<f64>, b: Point3<f64>, tolerance: f64) -> bool {
        (a - b).norm() <= tolerance
    }

    fn close_vector(a: Vector3<f64>, b: Vector3<f64>, tolerance: f64) -> bool {
        (a - b).norm() <= tolerance
    }

    fn cylinder() -> AnalyticSurface {
        AnalyticSurface::Cylinder(Cylinder::try_new(ORIGIN, Z, X, Y, 3.0).unwrap())
    }

    fn cone(semi_angle: f64) -> AnalyticSurface {
        AnalyticSurface::Cone(
            Cone::try_new(Point3::new(0.0, 0.0, 0.0), Z, X, Y, semi_angle)
                .unwrap()
                .with_v_zero(0.5),
        )
    }

    fn sphere() -> AnalyticSurface {
        AnalyticSurface::Sphere(Sphere::try_new(Point3::new(1.0, 2.0, -1.0), X, Y, Z, 2.5).unwrap())
    }

    fn torus() -> AnalyticSurface {
        AnalyticSurface::Torus(Torus::try_new(ORIGIN, X, Y, Z, 5.0, 1.5).unwrap())
    }

    fn plane() -> AnalyticSurface {
        AnalyticSurface::Plane(Plane::try_new(Point3::new(0.5, -1.0, 2.0), X, Y).unwrap())
    }

    fn assert_offset_point_identity(
        surface: &AnalyticSurface,
        distance: f64,
        samples: &[(f64, f64)],
    ) {
        let offset = offset_analytic(surface, distance).unwrap();
        let map = offset_surface_map(surface, distance).unwrap();
        let mapped = offset.surface().unwrap();
        for &(u, v) in samples {
            let base = surface.evaluate(u, v);
            let expected = base.point + distance * base.normal;
            let mapped_params = map.map(u, v);
            let actual = mapped.evaluate(mapped_params.0, mapped_params.1);
            assert!(
                close_point(actual.point, expected, 1e-11),
                "point mismatch at ({u},{v}): {:?} vs {:?}",
                actual.point,
                expected
            );
            let jet = offset_jet(surface, distance, u, v).unwrap();
            assert!(close_point(jet.point, expected, 1e-11));
            let offset_normal = jet.normal;
            assert!(close_vector(actual.normal, offset_normal, 1e-11));
        }
    }

    #[test]
    fn plane_offset_shifts_origin_and_keeps_derivatives() {
        let base = plane();
        let AnalyticSurface::Plane(base_plane) = &base else {
            panic!("expected plane");
        };
        let distance = 2.25;
        let offset = offset_analytic(&base, distance).unwrap();
        assert!(offset.is_regular());
        assert!(!offset.is_spindle());
        let AnalyticSurface::Plane(mapped) = offset.surface().unwrap() else {
            panic!("expected plane");
        };
        let expected_origin = base_plane.origin() + base_plane.normal() * distance;
        assert!(close_point(mapped.origin(), expected_origin, 1e-12));
        assert!(close_vector(mapped.u_dir(), base_plane.u_dir(), 1e-12));
        assert!(close_vector(mapped.v_dir(), base_plane.v_dir(), 1e-12));
        assert_eq!(
            offset_surface_map(&base, distance).unwrap(),
            SurfaceMap::Identity
        );
        assert_offset_point_identity(&base, distance, &[(0.0, 0.0), (1.25, -0.75)]);

        let base_jet = analytic_jet(&base, 0.3, -0.4).unwrap();
        let jet = offset_jet(&base, distance, 0.3, -0.4).unwrap();
        assert!(close_vector(jet.du, base_jet.du, 1e-12));
        assert!(close_vector(jet.dv, base_jet.dv, 1e-12));
        assert!(close_vector(jet.duu, Vector3::zeros(), 1e-12));
        assert!(close_vector(jet.duv, Vector3::zeros(), 1e-12));
        assert!(close_vector(jet.dvv, Vector3::zeros(), 1e-12));
        let curvatures = analytic_principal_curvatures(&base, 0.3, -0.4).unwrap();
        assert_eq!(curvatures.k_min, 0.0);
        assert_eq!(curvatures.k_max, 0.0);
        assert_eq!(curvatures.min_curvature_radius(), f64::INFINITY);
        assert_eq!(
            curvatures.classify_offset(3.0, &Tolerances::spike()),
            CurvatureClass::Regular
        );
    }

    #[test]
    fn cylinder_regular_offset_maps_identity_and_derivatives() {
        let base = cylinder();
        let distance = 1.5;
        assert_offset_point_identity(&base, distance, &[(0.0, 0.0), (0.7, 1.3), (2.4, -0.9)]);
        let offset = offset_analytic(&base, distance).unwrap();
        assert!(offset.is_regular());
        let AnalyticSurface::Cylinder(mapped) = offset.surface().unwrap() else {
            panic!("expected cylinder");
        };
        assert!(close(mapped.radius(), 4.5, 1e-12));
        assert_eq!(
            offset_surface_map(&base, distance).unwrap(),
            SurfaceMap::Identity
        );

        let curvatures = analytic_principal_curvatures(&base, 0.4, 1.1).unwrap();
        assert!(close(curvatures.k_min, -1.0 / 3.0, 1e-12));
        assert_eq!(curvatures.k_max, 0.0);
        assert!(close(curvatures.min_curvature_radius(), 3.0, 1e-12));
        assert!(close(curvatures.max_safe_offset(), 3.0, 1e-12));

        let base_jet = analytic_jet(&base, 0.4, 1.1).unwrap();
        let (shape_du, shape_dv) = offset_first_derivatives(&base_jet, distance).unwrap();
        let jet = offset_jet(&base, distance, 0.4, 1.1).unwrap();
        assert!(close_vector(shape_du, jet.du, 1e-12));
        assert!(close_vector(shape_dv, jet.dv, 1e-12));
        let tangent = -sin(0.4) * X + cos(0.4) * Y;
        assert!(close_vector(jet.du, tangent * 4.5, 1e-12));
        assert!(close_vector(jet.dv, Z, 1e-12));
        assert!(close_vector(
            jet.duu,
            -(cos(0.4) * X + sin(0.4) * Y) * 4.5,
            1e-12
        ));

        let offset_curvatures = offset_principal_curvatures(&base, distance, 0.4, 1.1).unwrap();
        assert!(close(offset_curvatures.k_min, -1.0 / 4.5, 1e-12));
        assert_eq!(offset_curvatures.k_max, 0.0);
    }

    #[test]
    fn cylinder_zero_radius_is_spine_with_exact_and_tolerance_checks() {
        let base = cylinder();
        let spine = offset_analytic(&base, -3.0).unwrap();
        assert!(spine.is_spine());
        assert!(spine.surface().is_none());
        assert_eq!(offset_surface_map(&base, -3.0), Err(OffsetGeomError::Spine));
        assert_eq!(
            offset_jet(&base, -3.0, 0.2, 0.4).map(|_| ()),
            Err(OffsetGeomError::Spine)
        );

        let tolerance = Tolerances::spike();
        let near = offset_analytic_with_tolerance(&base, -3.0 + 1e-10, &tolerance).unwrap();
        assert!(near.is_spine());
        let outside = offset_analytic_with_tolerance(&base, -3.0 - 1e-7, &tolerance).unwrap();
        assert!(outside.is_inverted());
    }

    #[test]
    fn cylinder_inverted_flips_radius_and_orientation() {
        let base = cylinder();
        let distance = -5.0;
        let offset = offset_analytic(&base, distance).unwrap();
        assert!(offset.is_inverted());
        let AnalyticSurface::Cylinder(mapped) = offset.surface().unwrap() else {
            panic!("expected cylinder");
        };
        assert!(close(mapped.radius(), 2.0, 1e-12));
        assert_eq!(mapped.x_dir(), -X);
        assert_eq!(mapped.y_dir(), -Y);
        assert_eq!(
            offset_surface_map(&base, distance).unwrap(),
            SurfaceMap::Identity
        );
        assert_offset_point_identity(&base, distance, &[(0.0, 0.0), (1.1, -0.6), (4.0, 2.0)]);

        let base_point = base.evaluate(0.8, 0.5);
        let mapped_surface = offset.surface().unwrap();
        let mapped_point = mapped_surface.evaluate(0.8, 0.5);
        assert!(close_vector(
            mapped_point.normal,
            -(base_point.normal),
            1e-12
        ));
        let jet = offset_jet(&base, distance, 0.8, 0.5).unwrap();
        assert!(close_vector(jet.normal, mapped_point.normal, 1e-12));

        let curvature = offset_curvature(&base, distance, 0.8, 0.5, &Tolerances::spike()).unwrap();
        assert_eq!(curvature.classification, CurvatureClass::Inverted);
        assert!(close(curvature.base.k_min, -1.0 / 3.0, 1e-12));
        assert!(close(curvature.factors[0], -2.0 / 3.0, 1e-12));
        assert!(close(curvature.determinant_factor, -2.0 / 3.0, 1e-12));
        assert!(close(curvature.max_safe, 3.0, 1e-12));
        let offset_curvatures = offset_principal_curvatures(&base, distance, 0.8, 0.5).unwrap();
        assert!(close(offset_curvatures.k_min, -0.5, 1e-12));
        assert_eq!(offset_curvatures.k_max, 0.0);
    }

    #[test]
    fn cone_positive_angle_shift_matches_point_and_map() {
        let base = cone(std::f64::consts::FRAC_PI_4);
        let distance = 1.25;
        let offset = offset_analytic(&base, distance).unwrap();
        assert!(offset.is_regular());
        let AnalyticSurface::Cone(mapped) = offset.surface().unwrap() else {
            panic!("expected cone");
        };
        let AnalyticSurface::Cone(base_cone) = &base else {
            panic!("expected cone");
        };
        let sin_alpha = sin(std::f64::consts::FRAC_PI_4).abs();
        let cos_alpha = cos(std::f64::consts::FRAC_PI_4);
        let expected_apex = base_cone.apex() - Z * (distance / sin_alpha);
        assert!(close_point(mapped.apex(), expected_apex, 1e-12));
        assert!(close(mapped.semi_angle(), base_cone.semi_angle(), 1e-15));
        let expected_dv = distance * cos_alpha * cos_alpha / sin_alpha;
        let map = offset_surface_map(&base, distance).unwrap();
        assert_eq!(
            map,
            SurfaceMap::Affine {
                du: 0.0,
                dv: expected_dv
            }
        );
        assert!(close(map.map(0.0, 2.0).1, 2.0 + expected_dv, 1e-12));
        assert!(close(
            mapped.v_zero(),
            base_cone.v_zero() + expected_dv,
            1e-12
        ));
        assert_offset_point_identity(&base, distance, &[(0.0, 1.0), (0.6, 2.0), (2.2, 0.7)]);

        let (mapped_u, mapped_v) = map.map(0.7, 1.4);
        let base_eval = base.evaluate(0.7, 1.4);
        let mapped_surface = offset.surface().unwrap();
        let mapped_eval = mapped_surface.evaluate(mapped_u, mapped_v);
        assert!(close_vector(mapped_eval.normal, base_eval.normal, 1e-12));

        let base_jet = analytic_jet(&base, 0.7, 1.4).unwrap();
        let (shape_du, shape_dv) = offset_first_derivatives(&base_jet, distance).unwrap();
        let jet = offset_jet(&base, distance, 0.7, 1.4).unwrap();
        assert!(close_vector(shape_du, jet.du, 1e-12));
        assert!(close_vector(shape_dv, jet.dv, 1e-12));

        let curvatures = analytic_principal_curvatures(&base, 0.7, 1.4).unwrap();
        let expected_k = -(cos_alpha * cos_alpha) / (1.4 * sin_alpha);
        assert!(close(curvatures.k_min, expected_k, 1e-12));
        assert_eq!(curvatures.k_max, 0.0);
        assert!(close(
            curvatures.min_curvature_radius(),
            -1.0 / expected_k,
            1e-12
        ));
    }

    #[test]
    fn cone_negative_angle_uses_signed_natural_normal() {
        let base = cone(-(std::f64::consts::PI / 5.0));
        let distance = 1.0;
        let offset = offset_analytic(&base, distance).unwrap();
        assert!(offset.is_regular());
        let AnalyticSurface::Cone(mapped) = offset.surface().unwrap() else {
            panic!("expected cone");
        };
        let AnalyticSurface::Cone(base_cone) = &base else {
            panic!("expected cone");
        };
        let sin_abs = sin(-(std::f64::consts::PI / 5.0)).abs();
        let cos_alpha = cos(-(std::f64::consts::PI / 5.0));
        assert!(close_point(
            mapped.apex(),
            base_cone.apex() - Z * (distance / sin_abs),
            1e-12
        ));
        assert!(close(mapped.semi_angle(), base_cone.semi_angle(), 1e-15));
        let expected_dv = distance * cos_alpha * cos_alpha / sin_abs;
        assert_eq!(
            offset_surface_map(&base, distance).unwrap(),
            SurfaceMap::Affine {
                du: 0.0,
                dv: expected_dv
            }
        );
        assert_offset_point_identity(&base, distance, &[(0.0, 1.2), (0.8, 2.5), (2.0, 0.9)]);
        let base_jet = analytic_jet(&base, 0.25, 1.8).unwrap();
        let (shape_du, shape_dv) = offset_first_derivatives(&base_jet, distance).unwrap();
        let jet = offset_jet(&base, distance, 0.25, 1.8).unwrap();
        assert!(close_vector(shape_du, jet.du, 1e-12));
        assert!(close_vector(shape_dv, jet.dv, 1e-12));
        let curvatures = analytic_principal_curvatures(&base, 0.25, 1.8).unwrap();
        let expected_k = -(cos_alpha * cos_alpha) / (1.8 * sin_abs);
        assert!(close(curvatures.k_min, expected_k, 1e-12));
        assert_eq!(curvatures.k_max, 0.0);
    }

    #[test]
    fn cone_zero_distance_is_identity_map_and_zero_shift() {
        let base = cone(std::f64::consts::FRAC_PI_6);
        assert_eq!(
            offset_surface_map(&base, 0.0).unwrap(),
            SurfaceMap::Identity
        );
        let AnalyticSurface::Cone(base_cone) = &base else {
            panic!("expected cone");
        };
        let offset = offset_analytic(&base, 0.0).unwrap();
        let AnalyticSurface::Cone(mapped) = offset.surface().unwrap() else {
            panic!("expected cone");
        };
        assert!(close_point(mapped.apex(), base_cone.apex(), 1e-15));
        assert!(close(mapped.v_zero(), base_cone.v_zero(), 1e-15));
    }

    #[test]
    fn sphere_regular_offset_and_curvatures() {
        let base = sphere();
        let distance = 0.75;
        assert_offset_point_identity(&base, distance, &[(0.0, 0.0), (0.5, 0.4), (2.1, -0.6)]);
        let offset = offset_analytic(&base, distance).unwrap();
        assert!(offset.is_regular());
        let AnalyticSurface::Sphere(mapped) = offset.surface().unwrap() else {
            panic!("expected sphere");
        };
        assert!(close(mapped.radius(), 3.25, 1e-12));
        assert_eq!(
            offset_surface_map(&base, distance).unwrap(),
            SurfaceMap::Identity
        );

        let curvatures = analytic_principal_curvatures(&base, 0.5, 0.4).unwrap();
        assert!(close(curvatures.k_min, -0.4, 1e-12));
        assert!(close(curvatures.k_max, -0.4, 1e-12));
        assert!(close(curvatures.mean(), -0.4, 1e-12));
        assert!(close(curvatures.gaussian(), 0.16, 1e-12));
        assert!(close(curvatures.min_curvature_radius(), 2.5, 1e-12));
        assert!(close(curvatures.max_safe_offset(), 2.5, 1e-12));
        assert_eq!(
            curvatures.classify_offset(distance, &Tolerances::spike()),
            CurvatureClass::Regular
        );

        let base_jet = analytic_jet(&base, 0.5, 0.4).unwrap();
        let (shape_du, shape_dv) = offset_first_derivatives(&base_jet, distance).unwrap();
        let jet = offset_jet(&base, distance, 0.5, 0.4).unwrap();
        assert!(close_vector(shape_du, jet.du, 1e-12));
        assert!(close_vector(shape_dv, jet.dv, 1e-12));

        let offset_curvatures = offset_principal_curvatures(&base, distance, 0.5, 0.4).unwrap();
        assert!(close(offset_curvatures.k_min, -1.0 / 3.25, 1e-12));
        assert!(close(offset_curvatures.k_max, -1.0 / 3.25, 1e-12));
    }

    #[test]
    fn sphere_spine_and_inverted_classification() {
        let base = sphere();
        assert!(offset_analytic(&base, -2.5).unwrap().is_spine());
        let tolerance = Tolerances::spike();
        assert!(
            offset_analytic_with_tolerance(&base, -2.5 + 1e-10, &tolerance)
                .unwrap()
                .is_spine()
        );
        assert!(
            offset_analytic_with_tolerance(&base, -2.5 - 1e-7, &tolerance)
                .unwrap()
                .is_inverted()
        );

        let distance = -4.0;
        let offset = offset_analytic(&base, distance).unwrap();
        assert!(offset.is_inverted());
        let AnalyticSurface::Sphere(mapped) = offset.surface().unwrap() else {
            panic!("expected sphere");
        };
        assert!(close(mapped.radius(), 1.5, 1e-12));
        assert_eq!(mapped.x_dir(), -X);
        assert_eq!(mapped.y_dir(), -Y);
        assert_eq!(mapped.z_dir(), -Z);
        assert_eq!(
            offset_surface_map(&base, distance).unwrap(),
            SurfaceMap::Identity
        );
        assert_offset_point_identity(&base, distance, &[(0.0, 0.0), (0.4, 0.3), (1.8, -0.5)]);

        let jet = offset_jet(&base, distance, 0.4, 0.3).unwrap();
        let base_eval = base.evaluate(0.4, 0.3);
        assert!(close_vector(jet.normal, base_eval.normal, 1e-12));
        let curvature = offset_curvature(&base, distance, 0.4, 0.0, &tolerance).unwrap();
        assert_eq!(curvature.classification, CurvatureClass::Inverted);
        assert!(close(curvature.factors[0], -0.6, 1e-12));
        assert!(close(curvature.factors[1], -0.6, 1e-12));
        assert!(close(curvature.determinant_factor, 0.36, 1e-12));
        let offset_curvatures = offset_principal_curvatures(&base, distance, 0.4, 0.0).unwrap();
        assert!(close(offset_curvatures.k_min, 1.0 / 1.5, 1e-12));
        assert!(close(offset_curvatures.k_max, 1.0 / 1.5, 1e-12));
    }

    #[test]
    fn torus_regular_offset_and_closed_form_curvatures() {
        let base = torus();
        let distance = 0.5;
        assert_offset_point_identity(&base, distance, &[(0.0, 0.0), (0.7, 0.9), (2.2, 2.8)]);
        let offset = offset_analytic(&base, distance).unwrap();
        assert!(offset.is_regular());
        assert!(!offset.is_spindle());
        let AnalyticSurface::Torus(mapped) = offset.surface().unwrap() else {
            panic!("expected torus");
        };
        assert!(close(mapped.major_radius(), 5.0, 1e-12));
        assert!(close(mapped.minor_radius(), 2.0, 1e-12));
        assert_eq!(
            offset_surface_map(&base, distance).unwrap(),
            SurfaceMap::Identity
        );

        let (u, v) = (0.7, 0.9);
        let curvatures = analytic_principal_curvatures(&base, u, v).unwrap();
        let cv = cos(v);
        let ring = 5.0 + 1.5 * cv;
        let expected_u = -cv / ring;
        let expected_v = -1.0 / 1.5;
        let mut expected = [expected_u, expected_v];
        expected.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert!(close(curvatures.k_min, expected[0], 1e-12));
        assert!(close(curvatures.k_max, expected[1], 1e-12));

        let base_jet = analytic_jet(&base, u, v).unwrap();
        let (shape_du, shape_dv) = offset_first_derivatives(&base_jet, distance).unwrap();
        let jet = offset_jet(&base, distance, u, v).unwrap();
        assert!(close_vector(shape_du, jet.du, 1e-12));
        assert!(close_vector(shape_dv, jet.dv, 1e-12));

        let offset_curvatures = offset_principal_curvatures(&base, distance, u, v).unwrap();
        let factor_u = 1.0 - distance * expected_u;
        let factor_v = 1.0 - distance * expected_v;
        let mut expected_offset = [expected_u / factor_u, expected_v / factor_v];
        expected_offset.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert!(close(offset_curvatures.k_min, expected_offset[0], 1e-12));
        assert!(close(offset_curvatures.k_max, expected_offset[1], 1e-12));
    }

    #[test]
    fn torus_spine_inverted_and_spindle_marker() {
        let base = torus();
        assert!(offset_analytic(&base, -1.5).unwrap().is_spine());

        let distance = -3.0;
        let offset = offset_analytic(&base, distance).unwrap();
        assert!(offset.is_inverted());
        assert!(!offset.is_spindle());
        let AnalyticSurface::Torus(mapped) = offset.surface().unwrap() else {
            panic!("expected torus");
        };
        assert!(close(mapped.major_radius(), 5.0, 1e-12));
        assert!(close(mapped.minor_radius(), 1.5, 1e-12));
        assert_eq!(
            offset_surface_map(&base, distance).unwrap(),
            SurfaceMap::Affine {
                du: 0.0,
                dv: std::f64::consts::PI
            }
        );
        assert_offset_point_identity(&base, distance, &[(0.0, 0.0), (0.7, 0.9), (2.2, 2.8)]);
        let jet = offset_jet(&base, distance, 0.7, 0.9).unwrap();
        let base_jet = analytic_jet(&base, 0.7, 0.9).unwrap();
        let (shape_du, shape_dv) = offset_first_derivatives(&base_jet, distance).unwrap();
        assert!(close_vector(shape_du, jet.du, 1e-12));
        assert!(close_vector(shape_dv, jet.dv, 1e-12));

        let curvature = offset_curvature(&base, distance, 0.7, 0.9, &Tolerances::spike()).unwrap();
        assert_eq!(curvature.classification, CurvatureClass::Inverted);
        assert!(curvature.max_safe > 0.0);

        let spindle_distance = 4.0;
        let spindle = offset_analytic(&base, spindle_distance).unwrap();
        assert!(spindle.is_regular());
        assert!(spindle.is_spindle());
        let AnalyticSurface::Torus(spindle_torus) = spindle.surface().unwrap() else {
            panic!("expected torus");
        };
        assert!(close(spindle_torus.minor_radius(), 5.5, 1e-12));
        let spindle_curvature =
            offset_curvature(&base, spindle_distance, 0.2, 0.3, &Tolerances::spike()).unwrap();
        assert!(spindle_curvature.spindle);
        assert_eq!(spindle_curvature.classification, CurvatureClass::Regular);

        let spindle_base =
            AnalyticSurface::Torus(Torus::try_new(ORIGIN, X, Y, Z, 2.0, 5.0).unwrap());
        assert_eq!(
            offset_analytic(&spindle_base, 1.0).map(|_| ()),
            Err(OffsetGeomError::SpindleInput)
        );
    }

    #[test]
    fn derivatives_match_small_step_differences_for_all_families() {
        let cases = [
            (plane(), 1.7_f64, 0.3_f64, -0.4_f64),
            (cylinder(), -1.2_f64, 0.7_f64, 1.3_f64),
            (cone(std::f64::consts::FRAC_PI_4), 0.9_f64, 0.4_f64, 1.8_f64),
            (
                cone(-(std::f64::consts::PI / 5.0)),
                0.6_f64,
                1.1_f64,
                2.2_f64,
            ),
            (sphere(), 0.8_f64, 0.5_f64, 0.4_f64),
            (torus(), -0.6_f64, 0.7_f64, 0.9_f64),
        ];
        let step = 1e-5;
        for (surface, distance, u, v) in cases {
            let jet = offset_jet(&surface, distance, u, v).unwrap();
            let point_plus_u = offset_point(&surface, distance, u + step, v).unwrap().point;
            let point_minus_u = offset_point(&surface, distance, u - step, v).unwrap().point;
            let expected_du = (point_plus_u - point_minus_u) / (2.0 * step);
            assert!(
                close_vector(jet.du, expected_du, 1e-6),
                "du mismatch {jet:?} vs {expected_du:?}"
            );
            let point_plus_v = offset_point(&surface, distance, u, v + step).unwrap().point;
            let point_minus_v = offset_point(&surface, distance, u, v - step).unwrap().point;
            let expected_dv = (point_plus_v - point_minus_v) / (2.0 * step);
            assert!(
                close_vector(jet.dv, expected_dv, 1e-6),
                "dv mismatch {jet:?} vs {expected_dv:?}"
            );

            let jet_plus_u = offset_jet(&surface, distance, u + step, v).unwrap();
            let jet_minus_u = offset_jet(&surface, distance, u - step, v).unwrap();
            let expected_duu = (jet_plus_u.du - jet_minus_u.du) / (2.0 * step);
            assert!(
                close_vector(jet.duu, expected_duu, 1e-6),
                "duu mismatch {jet:?} vs {expected_duu:?}"
            );
            let expected_duv = (jet_plus_u.dv - jet_minus_u.dv) / (2.0 * step);
            assert!(
                close_vector(jet.duv, expected_duv, 1e-6),
                "duv mismatch {jet:?} vs {expected_duv:?}"
            );
            let jet_plus_v = offset_jet(&surface, distance, u, v + step).unwrap();
            let jet_minus_v = offset_jet(&surface, distance, u, v - step).unwrap();
            let expected_dvv = (jet_plus_v.dv - jet_minus_v.dv) / (2.0 * step);
            assert!(
                close_vector(jet.dvv, expected_dvv, 1e-6),
                "dvv mismatch {jet:?} vs {expected_dvv:?}"
            );
        }
    }

    #[test]
    fn degenerate_normals_and_non_finite_inputs_are_typed() {
        let apex = cone(std::f64::consts::FRAC_PI_4);
        assert_eq!(
            analytic_jet(&apex, 0.0, 0.0).map(|_| ()),
            Err(OffsetGeomError::DegenerateNormal)
        );
        let sphere = sphere();
        assert_eq!(
            analytic_jet_with_tolerance(
                &sphere,
                0.0,
                std::f64::consts::FRAC_PI_2,
                &Tolerances::spike()
            )
            .map(|_| ()),
            Err(OffsetGeomError::DegenerateNormal)
        );
        let horn = AnalyticSurface::Torus(Torus::try_new(ORIGIN, X, Y, Z, 2.0, 2.0).unwrap());
        assert_eq!(
            analytic_jet_with_tolerance(&horn, 0.0, std::f64::consts::PI, &Tolerances::spike())
                .map(|_| ()),
            Err(OffsetGeomError::DegenerateNormal)
        );
        assert_eq!(
            offset_analytic(&plane(), f64::NAN).map(|_| ()),
            Err(OffsetGeomError::NonFinite)
        );
        assert_eq!(
            offset_jet(&plane(), 1.0, 0.0, f64::INFINITY).map(|_| ()),
            Err(OffsetGeomError::NonFinite)
        );
        assert_eq!(
            analytic_jet(&plane(), f64::NAN, 0.0).map(|_| ()),
            Err(OffsetGeomError::NonFinite)
        );
    }

    #[test]
    fn curvature_classification_covers_folds_and_tolerance_boundaries() {
        let tolerance = Tolerances::spike();
        let saddle = PrincipalCurvatures {
            k_min: -1.0,
            k_max: 1.0,
        };
        assert_eq!(
            saddle.classify_offset(2.0, &tolerance),
            CurvatureClass::Folds
        );
        assert_eq!(
            saddle.classify_offset(0.5, &tolerance),
            CurvatureClass::Regular
        );
        let sphere_curvature = PrincipalCurvatures {
            k_min: -0.5,
            k_max: -0.5,
        };
        assert_eq!(
            sphere_curvature.classify_offset(-2.0, &tolerance),
            CurvatureClass::Spine
        );
        assert_eq!(
            sphere_curvature.classify_offset(-2.0 + 1e-10, &tolerance),
            CurvatureClass::Spine
        );
        assert_eq!(
            sphere_curvature.classify_offset(-2.0 - 1e-7, &tolerance),
            CurvatureClass::Inverted
        );
        let cylinder_curvature = PrincipalCurvatures {
            k_min: -0.5,
            k_max: 0.0,
        };
        assert_eq!(
            cylinder_curvature.classify_offset(-3.0, &tolerance),
            CurvatureClass::Inverted
        );
        assert_eq!(sphere_curvature.principal_radii(), [-2.0, -2.0]);
        assert_eq!(cylinder_curvature.principal_radii(), [-2.0, f64::INFINITY]);
        assert!(close(sphere_curvature.min_curvature_radius(), 2.0, 1e-12));
        assert!(close(
            sphere_curvature.determinant_offset_factor(1.0),
            2.25,
            1e-12
        ));
    }

    #[test]
    fn surface_map_round_trips_and_offset_is_translation_equivariant() {
        let map = SurfaceMap::translation(0.0, 0.75);
        let (u, v) = map.map(1.5, -2.0);
        assert_eq!((u, v), (1.5, -1.25));
        assert_eq!(map.inverse(u, v), (1.5, -2.0));
        assert!(!map.is_identity());
        assert!(SurfaceMap::translation(0.0, 0.0).is_identity());

        let rigid = Rigid3::new(
            nalgebra::Matrix3::new(0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0),
            Vector3::new(3.0, -2.0, 4.0),
        );
        let base = torus();
        let moved = base.transformed(&rigid);
        let distance = 0.4;
        let original = offset_jet(&base, distance, 0.6, 0.8).unwrap();
        let moved_jet = offset_jet(&moved, distance, 0.6, 0.8).unwrap();
        assert!(close_point(
            moved_jet.point,
            rigid.apply_point(original.point),
            1e-11
        ));
        assert!(close_vector(
            moved_jet.normal,
            rigid.apply_vector(original.normal),
            1e-11
        ));
    }
}
