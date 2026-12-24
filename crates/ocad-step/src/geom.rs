//! Geometry mapping (TS-24 layer 4, geometry subset): STEP entities resolved
//! into [`ocad_geom`](ocad_geom) values through a two-phase typed instance
//! table with demand-driven, memoized translation.
//!
//! Phase 1 (streaming, via [`EntitySink`]): every DATA-section entity lands
//! in an instance table and the keyword counts fill; nothing is resolved yet,
//! so arbitrarily long forward references cost nothing (F-03 belongs to the
//! parser layers below; this sink may buffer).
//!
//! Phase 2 ([`GeometryMapper::finalize`]): entities are resolved in id order
//! with memoized, failure-cached, cycle-checked recursion. Semantics follow
//! the AP214 EXPRESS definitions (attribute order verified against the
//! AP214E3 schema) and ISO 10303-42 evaluation rules: directions are normalized, `axis2_placement_3d`
//! builds the frame `x = ref - (ref.z)z`, `y = z x x`, and the five
//! elementary surfaces plus (rational) B-spline curves/surfaces map onto the
//! ocad-geom types. The 2D forms carried by pcurve definitional
//! representations (`AXIS2_PLACEMENT_2D`, 2D lines/circles/ellipses and
//! B-splines) map onto `ocad_geom::Curve2` in the surface parameter space
//! without length conversion; `SURFACE_CURVE` subtypes resolve to their 3D
//! basis curve while keeping their pcurve references. Notable documented
//! behaviors: the conical `radius` is the radius at the placement plane with
//! the apex on the axis below it, and the B-spline surface control-point list
//! is outer = u, inner = v.
//!
//! Topological entities (`ADVANCED_FACE`, `CLOSED_SHELL`, ...) are recorded as
//! flat reference records only; the B-rep model belongs to ocad-brep and is
//! not built here.
//!
//! File units are resolved before geometry mapping: length values are
//! converted to millimetres and plane angles to radians according to the
//! representation context, and the stated distance uncertainty is exposed in
//! millimetres on [`MappedFile`].
//!
//! The mapper never fails on content: an entity that cannot be mapped is
//! counted under [`MappedFile::unsupported`] with a reason in
//! [`MappedFile::skip_reasons`] and resolution continues, so audits on real
//! files stay robust.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Matrix2, Point2, Point3, Vector2, Vector3, Vector4};

use ocad_geom::{
    BSplineCurve, BSplineSurface, Circle2, Circle3, Cone, Curve2, Cylinder, Ellipse2, Ellipse3,
    GeomError, Hyperbola2, Hyperbola3, Line2, Line3, OffsetCurve2, Parabola2, Parabola3, Plane,
    Sphere, Torus, TrimmedCurve2,
};

use crate::access::{collect_references, number_of, references_at, string_at};
use crate::annotation::AnnotationModel;
use crate::assembly::AssemblyModel;
use crate::entity_table::EntityTable;
use crate::error::StepError;
use crate::fea::FeaModel;
use crate::feature::FeatureModel;
use crate::kinematics::KinematicsModel;
use crate::mapping::MappingModel;
use crate::metadata::MetadataModel;
use crate::ordered_table::OrderedTable;
use crate::parser::{Entity, EntitySink, Param};
use crate::pmi::PmiModel;
use crate::units::FileUnits;

/// A mapped cartesian point (2D inside pcurve definitions, 3D otherwise).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MappedPoint {
    /// 2D point.
    P2(Point2<f64>),
    /// 3D point.
    P3(Point3<f64>),
}

/// A mapped direction, normalized to unit length.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MappedDirection {
    /// 2D direction.
    D2(Vector2<f64>),
    /// 3D direction.
    D3(Vector3<f64>),
}

/// A mapped `VECTOR`: unit orientation times `magnitude` (the STEP
/// parametrization speed of the referencing `LINE`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MappedVector {
    /// Unit orientation.
    pub orientation: MappedDirection,
    /// Magnitude, `>= 0` per the schema where-rule.
    pub magnitude: f64,
}

/// An `AXIS2_PLACEMENT_3D` frame: origin plus orthonormal `x`, `y`, `z`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AxisFrame {
    /// Location point.
    pub origin: Point3<f64>,
    /// Ref direction orthogonalized against `z`.
    pub x: Vector3<f64>,
    /// `z x x`.
    pub y: Vector3<f64>,
    /// Axis direction (unit).
    pub z: Vector3<f64>,
}

impl AxisFrame {
    /// Builds a frame from an origin, an axis direction and an optional
    /// reference direction, applying the orthogonalization and fallback rules.
    pub(crate) fn from_directions(
        origin: Point3<f64>,
        z: Vector3<f64>,
        x_hint: Option<Vector3<f64>>,
    ) -> Option<Self> {
        Self::try_new(origin, z, x_hint).ok()
    }

    /// Builds and validates the frame: unit vectors, pairwise orthogonal
    /// within `1e-9`.
    fn try_new(
        origin: Point3<f64>,
        z: Vector3<f64>,
        x_hint: Option<Vector3<f64>>,
    ) -> Result<Self, GeomError> {
        let x = match x_hint {
            Some(r) => {
                let cross = z.cross(&r);
                // ISO wr4 requires a non-degenerate cross product; below this
                // threshold the ref direction is effectively parallel to the
                // axis and the deterministic fallback applies.
                if cross.norm() < 1e-12 {
                    fallback_x(z)
                } else {
                    let x = r - r.dot(&z) * z;
                    x.normalize()
                }
            }
            None => fallback_x(z),
        };
        let y = z.cross(&x);
        let frame = Self { origin, x, y, z };
        let unit = |v: &Vector3<f64>| (v.norm() - 1.0).abs() < 1e-9;
        let ortho = |a: &Vector3<f64>, b: &Vector3<f64>| a.dot(b).abs() < 1e-9;
        if unit(&frame.x)
            && unit(&frame.y)
            && unit(&frame.z)
            && ortho(&frame.x, &frame.y)
            && ortho(&frame.x, &frame.z)
            && ortho(&frame.y, &frame.z)
        {
            Ok(frame)
        } else {
            Err(GeomError::NotOrthonormal)
        }
    }
}

/// An `AXIS2_PLACEMENT_2D` frame: origin plus the orthonormal in-plane
/// directions `x` (ref direction, default `(1, 0)`) and `y` (a +90 degree
/// turn of `x`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AxisFrame2 {
    /// Location point.
    pub origin: Point2<f64>,
    /// Ref direction (unit).
    pub x: Vector2<f64>,
    /// `x` rotated a quarter turn counter-clockwise.
    pub y: Vector2<f64>,
}

impl AxisFrame2 {
    fn try_new(origin: Point2<f64>, x_hint: Option<Vector2<f64>>) -> Result<Self, GeomError> {
        let x = match x_hint {
            Some(v) => {
                let norm = v.norm();
                if !norm.is_finite() || norm <= 1e-12 {
                    return Err(GeomError::NotOrthonormal);
                }
                v / norm
            }
            None => Vector2::new(1.0, 0.0),
        };
        let y = Vector2::new(-x.y, x.x);
        if !(x.iter().all(|v| v.is_finite()) && origin.iter().all(|v| v.is_finite())) {
            return Err(GeomError::NonFinite);
        }
        Ok(Self { origin, x, y })
    }
}

/// An `AXIS1_PLACEMENT`: location plus unit axis direction (default +Z).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Axis1Frame {
    /// Axis location point.
    pub origin: Point3<f64>,
    /// Unit axis direction.
    pub dir: Vector3<f64>,
}

/// In-plane `x` for placements without a usable ref direction: a placement
/// built from only a main direction zeroes the largest-magnitude component of
/// `z`. z = (0,0,1) gives x = (1,0,0); z = (1,0,0) gives x = (0,0,1).
fn fallback_x(z: Vector3<f64>) -> Vector3<f64> {
    let (a, b, c) = (z.x.abs(), z.y.abs(), z.z.abs());
    let d = if b <= a && b <= c {
        if a > c {
            [-z.z, 0.0, z.x]
        } else {
            [z.z, 0.0, -z.x]
        }
    } else if a <= b && a <= c {
        if b > c {
            [0.0, -z.z, z.y]
        } else {
            [0.0, z.z, -z.y]
        }
    } else if a > b {
        [-z.y, z.x, 0.0]
    } else {
        [z.y, -z.x, 0.0]
    };
    Vector3::new(d[0], d[1], d[2]).normalize()
}

/// A mapped curve.
#[derive(Debug, Clone)]
pub enum MappedCurve {
    /// `LINE`: infinite line through the anchor point; the second element is
    /// the magnitude of the defining `VECTOR` (STEP parameter `s` sits at
    /// `origin + s * param_scale * direction`).
    Line(Line3, f64),
    /// `CIRCLE` in its placement plane, angle in radians from the frame `x`.
    Circle(Circle3),
    /// `ELLIPSE` in its placement plane, eccentric angle in radians from the
    /// major-axis direction.
    Ellipse(Ellipse3),
    /// `PARABOLA` in its placement plane. The focal-form parametrization is
    /// `P(u) = vertex + (u²/(4·focal))·x + u·y`; the parameter is a length
    /// (millimetres after unit conversion), the focal length and vertex
    /// are converted, the placement frame is kept as mapped.
    Parabola(Parabola3),
    /// `HYPERBOLA` in its placement plane. The parametrization is
    /// `P(u) = center + semi_axis·cosh(u)·x + semi_imag_axis·sinh(u)·y`;
    /// the parameter is a dimensionless hyperbolic angle, the semi axes
    /// are converted to millimetres.
    Hyperbola(Hyperbola3),
    /// (Rational) B-spline curve, clamped.
    Spline(BSplineCurve),
    /// `TRIMMED_CURVE`: a basis curve restricted to `[u1, u2]` in the
    /// basis curve's own parameterization; `sense=false` marks traversal
    /// against increasing basis parameter.
    Trimmed {
        /// Mapped basis curve.
        basis: Box<MappedCurve>,
        /// Window start in basis parameters.
        u1: f64,
        /// Window end in basis parameters.
        u2: f64,
        /// Whether traversal follows increasing basis parameter.
        sense: bool,
    },
    /// `OFFSET_CURVE_3D`: basis shifted by `distance` along the normal
    /// `T × ref_dir` (millimetres, signed); the parameterization matches the
    /// basis curve.
    Offset {
        /// Mapped 3D basis curve.
        basis: Box<MappedCurve>,
        /// Basis curve entity id, kept for parameter-factor recursion.
        basis_id: u64,
        /// Offset distance in millimetres.
        distance: f64,
        /// Reference direction, normalized.
        ref_dir: Vector3<f64>,
    },
}

/// A mapped surface: the five analytic surfaces, a (rational) clamped
/// B-spline surface, a swept surface, or an offset over its basis surface.
#[derive(Debug, Clone)]
pub enum MappedSurface {
    /// `PLANE`.
    Plane(Plane),
    /// `CYLINDRICAL_SURFACE`.
    Cylinder(Cylinder),
    /// `CONICAL_SURFACE` (apex on the axis).
    Cone(Cone),
    /// `SPHERICAL_SURFACE`.
    Sphere(Sphere),
    /// `TOROIDAL_SURFACE`.
    Torus(Torus),
    /// (Rational) B-spline surface, clamped.
    Spline(BSplineSurface),
    /// `SURFACE_OF_REVOLUTION`: basis curve entity and axis placement.
    Revolution {
        /// Referenced 3D basis curve entity.
        basis: u64,
        /// Axis placement.
        axis: Axis1Frame,
    },
    /// `SURFACE_OF_LINEAR_EXTRUSION`: basis curve entity and unit
    /// extrusion direction.
    Extrusion {
        /// Referenced 3D basis curve entity.
        basis: u64,
        /// Unit extrusion direction.
        direction: Vector3<f64>,
        /// Length of the defining extrusion vector in millimetres.
        magnitude: f64,
    },
    /// `OFFSET_SURFACE`: the basis surface pushed by `distance` along its
    /// own parametrization normal (in millimetres). The `self_intersect`
    /// flag stays unread: it describes nothing the offset geometry does not
    /// already carry.
    Offset {
        /// Referenced basis surface entity.
        basis: u64,
        /// Offset distance (length units already applied).
        distance: f64,
    },
}

impl MappedSurface {
    /// The analytic half of this surface, if it is analytic.
    pub fn analytic(&self) -> Option<ocad_geom::AnalyticSurface> {
        match self {
            MappedSurface::Plane(s) => Some(ocad_geom::AnalyticSurface::Plane(s.clone())),
            MappedSurface::Cylinder(s) => Some(ocad_geom::AnalyticSurface::Cylinder(s.clone())),
            MappedSurface::Cone(s) => Some(ocad_geom::AnalyticSurface::Cone(s.clone())),
            MappedSurface::Sphere(s) => Some(ocad_geom::AnalyticSurface::Sphere(s.clone())),
            MappedSurface::Torus(s) => Some(ocad_geom::AnalyticSurface::Torus(s.clone())),
            MappedSurface::Spline(_)
            | MappedSurface::Revolution { .. }
            | MappedSurface::Extrusion { .. }
            | MappedSurface::Offset { .. } => None,
        }
    }
}

/// Whether a mapped curve's own parameterization is periodic (circle or
/// ellipse, or an offset/trimmed carrier over one). Clamped splines stay
/// open even when geometrically closed.
fn mapped_curve_periodic(curve: &MappedCurve, depth: usize) -> bool {
    if depth > 8 {
        return false;
    }
    match curve {
        MappedCurve::Circle(_) | MappedCurve::Ellipse(_) => true,
        MappedCurve::Offset { basis, .. } => mapped_curve_periodic(basis, depth + 1),
        MappedCurve::Trimmed { .. }
        | MappedCurve::Line(_, _)
        | MappedCurve::Parabola(_)
        | MappedCurve::Hyperbola(_)
        | MappedCurve::Spline(_) => false,
    }
}

/// The `(u, v)` parameter periodicities of a mapped surface's own
/// parameterization (planes open; cylinder/cone/sphere u-periodic; torus
/// both; revolution u-periodic and v from its basis curve; extrusion u from
/// its basis curve; offset inherits its basis).
#[allow(clippy::too_many_arguments)]
fn mapped_surface_periodicities_with(
    surface: &MappedSurface,
    depth: usize,
    curve_of: &mut dyn FnMut(u64) -> Option<MappedCurve>,
    surface_of: &mut dyn FnMut(u64) -> Option<MappedSurface>,
) -> (bool, bool) {
    if depth > 8 {
        return (false, false);
    }
    match surface {
        MappedSurface::Plane(_) | MappedSurface::Spline(_) => (false, false),
        MappedSurface::Cylinder(_) | MappedSurface::Cone(_) | MappedSurface::Sphere(_) => {
            (true, false)
        }
        MappedSurface::Torus(_) => (true, true),
        MappedSurface::Revolution { basis, .. } => (
            true,
            curve_of(*basis).is_some_and(|curve| mapped_curve_periodic(&curve, depth + 1)),
        ),
        MappedSurface::Extrusion { basis, .. } => (
            curve_of(*basis).is_some_and(|curve| mapped_curve_periodic(&curve, depth + 1)),
            false,
        ),
        MappedSurface::Offset { basis, .. } => surface_of(*basis).map_or((false, false), |basis| {
            mapped_surface_periodicities_with(&basis, depth + 1, curve_of, surface_of)
        }),
    }
}

/// Whether a rectangular trim reverses the surface's normal along one
/// parameter axis. A periodic axis follows the explicit sense flag; an
/// open axis encodes the direction in the bound order as well (`U2 < U1`
/// swaps the bounds and inverts the sense).
pub(crate) fn trimmed_axis_flip(periodic: bool, sense: bool, p1: f64, p2: f64) -> bool {
    if periodic { !sense } else { sense ^ (p2 > p1) }
}

/// The affine transform from one mapped curve's file parameter to its
/// kernel parameter: `kernel = shift + factor * file`, plus the shift for
/// the ellipse axis-order swap. Trimmed and offset carriers share their
/// basis parameterization, so they inherit its factor and the shift tracked
/// under their own id.
fn mapped_curve_parameter_affine_with(
    curve: &MappedCurve,
    id: u64,
    units: &FileUnits,
    shifts: &BTreeMap<u64, f64>,
    depth: usize,
) -> (f64, f64) {
    if depth > 16 {
        return (1.0, 0.0);
    }
    match curve {
        MappedCurve::Line(_, magnitude) => (*magnitude, 0.0),
        MappedCurve::Circle(_) => (units.angle_to_rad, 0.0),
        MappedCurve::Ellipse(_) => (units.angle_to_rad, shifts.get(&id).copied().unwrap_or(0.0)),
        MappedCurve::Parabola(_) => (units.length_to_mm, 0.0),
        MappedCurve::Hyperbola(_) => (1.0, 0.0),
        MappedCurve::Spline(_) => (1.0, 0.0),
        MappedCurve::Trimmed { basis, .. } | MappedCurve::Offset { basis, .. } => {
            mapped_curve_parameter_affine_with(basis, id, units, shifts, depth + 1)
        }
    }
}

/// The affine map from STEP surface parameters `(u, v)` to kernel surface
/// parameters: `kernel_u = u_shift + u_factor * file_u`,
/// `kernel_v = v_shift + v_factor * file_v`, using live mapper lookups for
/// basis curves and offset bases (the final model tables are only populated
/// once mapping finishes).
#[allow(clippy::too_many_arguments)]
fn surface_parameter_transform_with(
    surface: &MappedSurface,
    units: &FileUnits,
    shifts: &BTreeMap<u64, f64>,
    depth: usize,
    curve_of: &mut dyn FnMut(u64) -> Option<MappedCurve>,
    surface_of: &mut dyn FnMut(u64) -> Option<MappedSurface>,
) -> (f64, f64, f64, f64) {
    let length = units.length_to_mm;
    let angle = units.angle_to_rad;
    if depth > 16 {
        return (1.0, 0.0, 1.0, 0.0);
    }
    match surface {
        MappedSurface::Plane(_) => (length, 0.0, length, 0.0),
        MappedSurface::Cylinder(_) => (angle, 0.0, length, 0.0),
        MappedSurface::Cone(cone) => (angle, 0.0, length, cone.v_zero()),
        MappedSurface::Sphere(_) | MappedSurface::Torus(_) => (angle, 0.0, angle, 0.0),
        MappedSurface::Spline(_) => (1.0, 0.0, 1.0, 0.0),
        MappedSurface::Revolution { basis, .. } => {
            let (vf, vs) = curve_of(*basis).map_or((1.0, 0.0), |curve| {
                mapped_curve_parameter_affine_with(&curve, *basis, units, shifts, depth + 1)
            });
            (angle, 0.0, vf, vs)
        }
        MappedSurface::Extrusion {
            basis, magnitude, ..
        } => {
            let (uf, us) = curve_of(*basis).map_or((1.0, 0.0), |curve| {
                mapped_curve_parameter_affine_with(&curve, *basis, units, shifts, depth + 1)
            });
            (uf, us, *magnitude, 0.0)
        }
        MappedSurface::Offset { basis, .. } => {
            surface_of(*basis).map_or((1.0, 0.0, 1.0, 0.0), |basis_surface| {
                surface_parameter_transform_with(
                    &basis_surface,
                    units,
                    shifts,
                    depth + 1,
                    curve_of,
                    surface_of,
                )
            })
        }
    }
}

/// The affine STEP-to-kernel parameter transform of a finalized mapped
/// surface (`kernel = shift + factor * file` per axis).
pub(crate) fn surface_parameter_transform(
    model: &MappedModel,
    surface: &MappedSurface,
    units: &FileUnits,
    depth: usize,
) -> (f64, f64, f64, f64) {
    let mut curve_of = |id: u64| model.curve(id).cloned();
    let mut surface_of = |id: u64| model.surface(id).cloned();
    surface_parameter_transform_with(
        surface,
        units,
        &model.curve_shifts,
        depth,
        &mut curve_of,
        &mut surface_of,
    )
}

/// The constant `c` of a mapped curve's reversed-parameter relation
/// `t' = c - t` in the kernel parameterization (lines and parabolas negate
/// around zero, circles and ellipses mirror around one turn, splines mirror
/// their knot domain, and trimmed/offset carriers delegate to their basis).
fn mapped_curve_reversal_center_with(curve: &MappedCurve, depth: usize) -> Option<f64> {
    if depth > 16 {
        return None;
    }
    match curve {
        MappedCurve::Line(_, _) | MappedCurve::Parabola(_) | MappedCurve::Hyperbola(_) => Some(0.0),
        MappedCurve::Circle(_) | MappedCurve::Ellipse(_) => Some(std::f64::consts::TAU),
        MappedCurve::Spline(spline) => {
            let (a, b) = spline.domain();
            Some(a + b)
        }
        MappedCurve::Trimmed { basis, .. } | MappedCurve::Offset { basis, .. } => {
            mapped_curve_reversal_center_with(basis, depth + 1)
        }
    }
}

/// Reflects the affine surface-parameter transform `(uf, us, vf, vs)` on the
/// axes a rectangular trim reversed. Periodic angular parameters mirror
/// around one turn (`2pi - u`), open or negative axes around their
/// step-basis origin (`-v`), splines around their knot-domain midpoint, and
/// swept axes through their basis curve's reversed-parameter relation.
#[allow(clippy::too_many_arguments)]
fn surface_parameter_transform_reflected_with(
    surface: &MappedSurface,
    transform: (f64, f64, f64, f64),
    reverse_u: bool,
    reverse_v: bool,
    depth: usize,
    curve_of: &mut dyn FnMut(u64) -> Option<MappedCurve>,
    surface_of: &mut dyn FnMut(u64) -> Option<MappedSurface>,
) -> (f64, f64, f64, f64) {
    if depth > 16 || (!reverse_u && !reverse_v) {
        return transform;
    }
    let (mut uf, mut us, mut vf, mut vs) = transform;
    let centered = |factor: f64, shift: f64, center: f64| (-factor, center - shift);
    match surface {
        MappedSurface::Plane(_) => {
            if reverse_u {
                uf = -uf;
            }
            if reverse_v {
                vf = -vf;
            }
        }
        MappedSurface::Cylinder(_) | MappedSurface::Cone(_) | MappedSurface::Sphere(_) => {
            if reverse_u {
                (uf, us) = centered(uf, us, std::f64::consts::TAU);
            }
            if reverse_v {
                vf = -vf;
            }
        }
        MappedSurface::Torus(_) => {
            if reverse_u {
                (uf, us) = centered(uf, us, std::f64::consts::TAU);
            }
            if reverse_v {
                (vf, vs) = centered(vf, vs, std::f64::consts::TAU);
            }
        }
        MappedSurface::Spline(spline) => {
            let ((u0, u1), (v0, v1)) = spline.domain();
            if reverse_u {
                (uf, us) = centered(uf, us, u0 + u1);
            }
            if reverse_v {
                (vf, vs) = centered(vf, vs, v0 + v1);
            }
        }
        MappedSurface::Revolution { basis, .. } => {
            if reverse_u {
                (uf, us) = centered(uf, us, std::f64::consts::TAU);
            }
            if reverse_v {
                if let Some(center) = curve_of(*basis)
                    .and_then(|curve| mapped_curve_reversal_center_with(&curve, depth + 1))
                {
                    (vf, vs) = centered(vf, vs, center);
                }
            }
        }
        MappedSurface::Extrusion { basis, .. } => {
            if reverse_u {
                if let Some(center) = curve_of(*basis)
                    .and_then(|curve| mapped_curve_reversal_center_with(&curve, depth + 1))
                {
                    (uf, us) = centered(uf, us, center);
                }
            }
            if reverse_v {
                vf = -vf;
            }
        }
        MappedSurface::Offset { basis, .. } => {
            if let Some(inner) = surface_of(*basis) {
                return surface_parameter_transform_reflected_with(
                    &inner,
                    transform,
                    reverse_u,
                    reverse_v,
                    depth + 1,
                    curve_of,
                    surface_of,
                );
            }
        }
    }
    (uf, us, vf, vs)
}

/// The affine STEP-to-kernel parameter transform of a surface entity,
/// preferring the reflected transform recorded for a rectangular trimmed
/// surface over its basis transform.
pub(crate) fn surface_entity_parameter_transform(
    model: &MappedModel,
    id: u64,
    units: &FileUnits,
    depth: usize,
) -> (f64, f64, f64, f64) {
    if let Some(transform) = model.surface_transform(id) {
        return transform;
    }
    match model.surface(id) {
        Some(surface) => surface_parameter_transform(model, surface, units, depth),
        None => (1.0, 0.0, 1.0, 0.0),
    }
}

/// All geometry built from the DATA section, keyed by entity id.
#[derive(Debug, Default, Clone)]
pub struct MappedModel {
    points: OrderedTable<MappedPoint>,
    directions: OrderedTable<MappedDirection>,
    vectors: OrderedTable<MappedVector>,
    frames: OrderedTable<AxisFrame>,
    axes1: OrderedTable<Axis1Frame>,
    frames2d: OrderedTable<AxisFrame2>,
    curves: OrderedTable<MappedCurve>,
    curves2d: OrderedTable<Curve2>,
    surfaces: OrderedTable<MappedSurface>,
    /// Natural parameter windows of `RECTANGULAR_TRIMMED_SURFACE` records,
    /// keyed by the trimmed-surface entity id.
    surface_windows: BTreeMap<u64, (f64, f64, f64, f64)>,
    /// Surface entity ids whose parameterization normal is reversed by a
    /// rectangular trim or an oriented-surface complex wrapper (the kernel
    /// surface stays the basis).
    flipped_surfaces: BTreeSet<u64>,
    /// Parameter shifts of mapped curve ids whose kernel parameterization is
    /// rotated from the file one (the ellipse axis-order swap's pi/2).
    curve_shifts: BTreeMap<u64, f64>,
    /// Reflected affine parameter transforms of surfaces whose STEP
    /// parameterization reverses a basis axis (rectangular trimmed surfaces
    /// with a false sense, inherited by offsets and replicas).
    surface_transforms: BTreeMap<u64, (f64, f64, f64, f64)>,
}

impl MappedModel {
    pub(crate) fn insert_point(&mut self, id: u64, point: MappedPoint) {
        self.points.insert(id, point);
    }

    pub(crate) fn insert_direction(&mut self, id: u64, direction: MappedDirection) {
        self.directions.insert(id, direction);
    }

    pub(crate) fn insert_frame(&mut self, id: u64, frame: AxisFrame) {
        self.frames.insert(id, frame);
    }

    /// Point mapped for `id`, if any.
    pub fn point(&self, id: u64) -> Option<&MappedPoint> {
        self.points.get(&id)
    }

    /// Direction mapped for `id`, if any.
    pub fn direction(&self, id: u64) -> Option<&MappedDirection> {
        self.directions.get(&id)
    }

    /// Vector mapped for `id`, if any.
    pub fn vector(&self, id: u64) -> Option<&MappedVector> {
        self.vectors.get(&id)
    }

    /// Placement frame mapped for `id`, if any.
    pub fn frame(&self, id: u64) -> Option<&AxisFrame> {
        self.frames.get(&id)
    }

    /// 2D placement frame mapped for `id`, if any.
    pub fn frame2d(&self, id: u64) -> Option<&AxisFrame2> {
        self.frames2d.get(&id)
    }

    /// Axis1 placement mapped for `id`, if any.
    pub fn axis1(&self, id: u64) -> Option<&Axis1Frame> {
        self.axes1.get(&id)
    }

    /// Curve mapped for `id`, if any. A `SURFACE_CURVE` subtype resolves to
    /// its 3D basis curve under its own id.
    pub fn curve(&self, id: u64) -> Option<&MappedCurve> {
        self.curves.get(&id)
    }

    /// 2D curve mapped for `id`, if any (pcurve definitional content).
    pub fn curve2d(&self, id: u64) -> Option<&Curve2> {
        self.curves2d.get(&id)
    }

    /// Surface mapped for `id`, if any.
    pub fn surface(&self, id: u64) -> Option<&MappedSurface> {
        self.surfaces.get(&id)
    }

    /// The natural parameter window recorded for a
    /// `RECTANGULAR_TRIMMED_SURFACE`, in the basis surface's parameters.
    pub fn surface_window(&self, id: u64) -> Option<(f64, f64, f64, f64)> {
        self.surface_windows.get(&id).copied()
    }

    /// Whether the mapped surface's natural normal is reversed by a
    /// rectangular trim or an oriented-surface wrapper.
    pub fn surface_flipped(&self, id: u64) -> bool {
        self.flipped_surfaces.contains(&id)
    }

    /// The parameter shift of a mapped curve's kernel parameterization over
    /// its file parameterization (zero when there is none).
    pub(crate) fn curve_shift(&self, id: u64) -> f64 {
        self.curve_shifts.get(&id).copied().unwrap_or(0.0)
    }

    /// The reflected parameter transform recorded for a surface entity, if
    /// its STEP parameterization reverses an axis of the basis.
    pub(crate) fn surface_transform(&self, id: u64) -> Option<(f64, f64, f64, f64)> {
        self.surface_transforms.get(&id).copied()
    }

    /// Built value counts: `(points, directions, vectors, frames, curves,
    /// surfaces)`.
    pub fn sizes(&self) -> (usize, usize, usize, usize, usize, usize) {
        (
            self.points.len(),
            self.directions.len(),
            self.vectors.len(),
            self.frames.len(),
            self.curves.len(),
            self.surfaces.len(),
        )
    }

    /// Built 2D value counts: `(frames2d, curves2d)`.
    pub fn sizes2d(&self) -> (usize, usize) {
        (self.frames2d.len(), self.curves2d.len())
    }

    /// All built curves as `(entity id, curve)`, ordered by id.
    pub fn iter_curves(&self) -> impl Iterator<Item = (u64, &MappedCurve)> {
        self.curves.iter().map(|(id, c)| (*id, c))
    }

    /// All built 2D curves as `(entity id, curve)`, ordered by id.
    pub fn iter_curves2d(&self) -> impl Iterator<Item = (u64, &Curve2)> {
        self.curves2d.iter().map(|(id, c)| (*id, c))
    }

    /// All built surfaces as `(entity id, surface)`, ordered by id.
    pub fn iter_surfaces(&self) -> impl Iterator<Item = (u64, &MappedSurface)> {
        self.surfaces.iter().map(|(id, s)| (*id, s))
    }
}

/// Structure record for `ADVANCED_FACE` (topology is not built here).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FaceRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced surface entity; zero for a plain `FACE`, whose plane is
    /// derived from `polygon`.
    pub surface: u64,
    /// Referenced `FACE_BOUND` / `FACE_OUTER_BOUND` entities.
    pub bounds: Vec<u64>,
    /// `same_sense` flag: whether the face normal agrees with the surface's
    /// own parametrization normal.
    pub same_sense: bool,
    /// First polygon-loop points of a plain `FACE`, used to derive its plane.
    pub polygon: Option<Vec<u64>>,
}

/// Structure record for `ORIENTED_FACE` (a face wrapper with a flip flag).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OrientedFaceRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced face element.
    pub element: u64,
    /// Orientation flag relative to the element.
    pub orientation: bool,
}

/// Structure record for `CLOSED_SHELL` / `OPEN_SHELL`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ShellRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced face entities.
    pub faces: Vec<u64>,
    /// Whether this is a closed shell (`OPEN_SHELL` is open).
    pub closed: bool,
}

/// Structure record for `ORIENTED_CLOSED_SHELL` / `ORIENTED_OPEN_SHELL`
/// (the inherited face list is redefined and arrives as `*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OrientedShellRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced shell element.
    pub element: u64,
    /// Orientation flag relative to the element.
    pub orientation: bool,
}

/// Structure record for `SHELL_BASED_SURFACE_MODEL`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ShellModelRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced shell boundaries (open/closed/oriented shells).
    pub boundaries: Vec<u64>,
}

/// Structure record for `WIRE_SHELL`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WireShellRecord {
    /// Entity id.
    pub id: u64,
    /// Shell name.
    pub name: Option<String>,
    /// Referenced loops (`EDGE_LOOP` / `VERTEX_LOOP`).
    pub loops: Vec<u64>,
}

/// Structure record for `VERTEX_SHELL`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VertexShellRecord {
    /// Entity id.
    pub id: u64,
    /// Shell name.
    pub name: Option<String>,
    /// Referenced `VERTEX_LOOP`.
    pub vertex_loop: u64,
}

/// Structure record for `SHELL_BASED_WIREFRAME_MODEL`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ShellBasedWireframeModelRecord {
    /// Entity id.
    pub id: u64,
    /// Model name.
    pub name: Option<String>,
    /// Referenced `WIRE_SHELL` / `VERTEX_SHELL` boundaries.
    pub boundaries: Vec<u64>,
}

/// Structure record for `CONNECTED_FACE_SET` / `CONNECTED_FACE_SUB_SET`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConnectedFaceSetRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced face entities.
    pub faces: Vec<u64>,
    /// Parent face set for a `CONNECTED_FACE_SUB_SET`.
    pub parent: Option<u64>,
}

/// Structure record for `FACE_BASED_SURFACE_MODEL`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FaceBasedSurfaceModelRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced `CONNECTED_FACE_SET` entities.
    pub face_sets: Vec<u64>,
}

/// Structure record for `SOLID_REPLICA`: a transformed parent solid model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolidReplicaRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced parent solid model entity.
    pub parent_solid: u64,
    /// Resolved rigid transform from parent coordinates to replica coordinates,
    /// applied after the positive uniform scale.
    pub transform: crate::assembly::Rigid3,
    /// Positive uniform scale factor from parent coordinates to replica
    /// coordinates.
    pub scale: f64,
}

/// Structure record for `EXTRUDED_AREA_SOLID`: a planar curve-bounded area
/// swept along a direction by a depth.
#[derive(Debug, Clone, PartialEq)]
pub struct ExtrudedAreaSolidRecord {
    /// Entity id.
    pub id: u64,
    /// Solid name.
    pub name: Option<String>,
    /// Referenced planar `CURVE_BOUNDED_SURFACE` profile.
    pub swept_area: u64,
    /// Unit extrusion direction.
    pub direction: Vector3<f64>,
    /// Extrusion depth in millimetres.
    pub depth_mm: f64,
}

/// Structure record for `EXTRUDED_FACE_SOLID`: a planar `FACE_SURFACE`
/// swept along a direction by a depth.
#[derive(Debug, Clone, PartialEq)]
pub struct ExtrudedFaceSolidRecord {
    /// Entity id.
    pub id: u64,
    /// Solid name.
    pub name: Option<String>,
    /// Referenced planar `FACE_SURFACE` profile.
    pub swept_face: u64,
    /// Unit extrusion direction.
    pub direction: Vector3<f64>,
    /// Extrusion depth in millimetres.
    pub depth_mm: f64,
}

/// Structure record for `REVOLVED_AREA_SOLID`: a planar curve-bounded area
/// revolved around an axis by an angle.
#[derive(Debug, Clone, PartialEq)]
pub struct RevolvedAreaSolidRecord {
    /// Entity id.
    pub id: u64,
    /// Solid name.
    pub name: Option<String>,
    /// Referenced planar `CURVE_BOUNDED_SURFACE` profile.
    pub swept_area: u64,
    /// Rotation axis.
    pub axis: Axis1Frame,
    /// Signed rotation angle in radians.
    pub angle_rad: f64,
}

/// Structure record for `REVOLVED_FACE_SOLID`: a planar `FACE_SURFACE`
/// revolved around an axis by an angle.
#[derive(Debug, Clone, PartialEq)]
pub struct RevolvedFaceSolidRecord {
    /// Entity id.
    pub id: u64,
    /// Solid name.
    pub name: Option<String>,
    /// Referenced planar `FACE_SURFACE` profile.
    pub swept_face: u64,
    /// Rotation axis.
    pub axis: Axis1Frame,
    /// Signed rotation angle in radians.
    pub angle_rad: f64,
}

/// Structure record for `SURFACE_CURVE_SWEPT_AREA_SOLID`: a planar
/// curve-bounded area swept along a directrix on a reference surface.
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceCurveSweptAreaSolidRecord {
    /// Entity id.
    pub id: u64,
    /// Solid name.
    pub name: Option<String>,
    /// Referenced planar `CURVE_BOUNDED_SURFACE` profile.
    pub swept_area: u64,
    /// Referenced directrix curve.
    pub directrix: u64,
    /// Start parameter on the directrix (kernel curve units).
    pub start_param: f64,
    /// End parameter on the directrix (kernel curve units).
    pub end_param: f64,
    /// Referenced surface containing the directrix.
    pub reference_surface: u64,
}

/// Structure record for `SURFACE_CURVE_SWEPT_FACE_SOLID`: a planar
/// `FACE_SURFACE` swept along a directrix on a reference surface.
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceCurveSweptFaceSolidRecord {
    /// Entity id.
    pub id: u64,
    /// Solid name.
    pub name: Option<String>,
    /// Referenced planar `FACE_SURFACE` profile.
    pub swept_face: u64,
    /// Referenced directrix curve.
    pub directrix: u64,
    /// Start parameter on the directrix (kernel curve units).
    pub start_param: f64,
    /// End parameter on the directrix (kernel curve units).
    pub end_param: f64,
    /// Referenced surface containing the directrix.
    pub reference_surface: u64,
}

/// Structure record for `SWEPT_DISK_SOLID`: a circular disk (optionally
/// annular) swept along a three-dimensional directrix.
#[derive(Debug, Clone, PartialEq)]
pub struct SweptDiskSolidRecord {
    /// Entity id.
    pub id: u64,
    /// Solid name.
    pub name: Option<String>,
    /// Referenced directrix curve.
    pub directrix: u64,
    /// Outer disk radius in millimetres.
    pub radius_mm: f64,
    /// Optional inner hole radius in millimetres.
    pub inner_radius_mm: Option<f64>,
    /// Start parameter on the directrix (kernel curve units).
    pub start_param: f64,
    /// End parameter on the directrix (kernel curve units).
    pub end_param: f64,
}

/// Structure record for `GEOMETRIC_SET_REPLICA`: a transformed parent set.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeometricSetReplicaRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced parent geometric set entity.
    pub parent_set: u64,
    /// Resolved rigid transform from parent coordinates to replica coordinates,
    /// applied after the positive uniform scale.
    pub transform: crate::assembly::Rigid3,
    /// Positive uniform scale factor from parent coordinates to replica
    /// coordinates.
    pub scale: f64,
}

/// Structure record for `MANIFOLD_SOLID_BREP` and `BREP_WITH_VOIDS`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SolidRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced outer `CLOSED_SHELL`.
    pub shell: u64,
    /// Referenced void shells (`BREP_WITH_VOIDS`, usually oriented closed
    /// shells).
    pub voids: Vec<u64>,
}

/// Structure record for `EDGE_CURVE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EdgeCurveRecord {
    /// Entity id.
    pub id: u64,
    /// Start vertex.
    pub start: u64,
    /// End vertex.
    pub end: u64,
    /// Edge geometry curve.
    pub curve: u64,
    /// `same_sense` flag.
    pub same_sense: bool,
}

/// Structure record for `ORIENTED_EDGE` (its derived start/end arrive as `*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OrientedEdgeRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced `EDGE_CURVE`.
    pub element: u64,
    /// Orientation flag.
    pub orientation: bool,
}

/// Structure record for `VERTEX_POINT`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VertexPointRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced point entity.
    pub point: u64,
}

/// Subtype of a `SURFACE_CURVE` record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SurfaceCurveKind {
    /// Plain `SURFACE_CURVE`.
    Surface,
    /// `SEAM_CURVE`.
    Seam,
    /// `INTERSECTION_CURVE`.
    Intersection,
    /// `BOUNDED_SURFACE_CURVE`.
    BoundedSurface,
}

/// Structure record for `SURFACE_CURVE` (and its attribute-less subtypes).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SurfaceCurveRecord {
    /// Entity id.
    pub id: u64,
    /// Subtype.
    pub kind: SurfaceCurveKind,
    /// 3D basis curve.
    pub curve_3d: u64,
    /// Associated geometry: pcurve or surface references.
    pub associated: Vec<u64>,
}

/// Structure record for `PCURVE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PcurveRecord {
    /// Entity id.
    pub id: u64,
    /// Basis surface.
    pub basis_surface: u64,
    /// Definitional representation of the 2D curve.
    pub representation: u64,
}

/// Structure record for `DEGENERATE_PCURVE` / `EVALUATED_DEGENERATE_PCURVE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DegeneratePcurveRecord {
    /// Entity id.
    pub id: u64,
    /// Basis surface.
    pub basis_surface: u64,
    /// Definitional representation of the 2D curve.
    pub representation: u64,
    /// Equivalent 3D point (`EVALUATED_DEGENERATE_PCURVE` only).
    pub equivalent_point: Option<u64>,
    /// Whether the record is an `EVALUATED_DEGENERATE_PCURVE`.
    pub evaluated: bool,
}

/// Structure record for `DEFINITIONAL_REPRESENTATION` (the container holding
/// a pcurve's 2D curve items).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DefinitionalRepresentationRecord {
    /// Entity id.
    pub id: u64,
    /// Representation item references (2D curves).
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
}

/// Structure record for `FACE_BOUND` / `FACE_OUTER_BOUND`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoundRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced loop.
    pub bound: u64,
    /// Orientation flag.
    pub orientation: bool,
    /// Whether the bound is the face's outer boundary
    /// (`FACE_OUTER_BOUND`).
    pub outer: bool,
}

/// Structure record for `EDGE_LOOP`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LoopRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced oriented edges, in path order.
    pub edges: Vec<u64>,
}

/// Structure record for `POLY_LOOP`: a polygon of cartesian points.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PolyLoopRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced `CARTESIAN_POINT` entities in polygon order.
    pub points: Vec<u64>,
}

/// Structure record for `VERTEX_LOOP` (a face bound collapsed to one vertex,
/// such as a cone apex).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VertexLoopRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced vertex (`VERTEX_POINT`).
    pub vertex: u64,
}

/// Structure record for `POLYLINE`: an ordered chain of 3D points.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PolylineRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced `CARTESIAN_POINT` entities along the chain.
    pub points: Vec<u64>,
}

/// Structure record for `COMPOSITE_CURVE_SEGMENT` and
/// `REPARAMETRISED_COMPOSITE_CURVE_SEGMENT`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CompositeSegmentRecord {
    /// Entity id.
    pub id: u64,
    /// Continuity transition to the next segment.
    pub transition: TransitionCode,
    /// Whether the segment runs along the parent curve's own sense.
    pub same_sense: bool,
    /// Referenced parent curve (a curve, surface curve or pcurve).
    pub parent_curve: u64,
    /// Segment parameter length in millimetres for a reparametrised
    /// segment; `None` for a plain segment.
    pub param_length_mm: Option<f64>,
}

/// Structure record for `COMPOSITE_CURVE`, its boundary-curve subtypes and
/// `COMPOSITE_CURVE_ON_SURFACE`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CompositeCurveRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced `COMPOSITE_CURVE_SEGMENT` entities in path order.
    pub segments: Vec<u64>,
    /// Whether this record is a surface-boundary subtype (a boundary of a
    /// curve-bounded surface).
    pub boundary: bool,
    /// Whether this boundary is explicitly marked as the outer one.
    pub outer: bool,
}

/// Structure record for `CURVE_BOUNDED_SURFACE`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CurveBoundedSurfaceRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced basis surface.
    pub basis_surface: u64,
    /// Referenced boundary curves.
    pub boundaries: Vec<u64>,
    /// Whether an implicit natural outer bound should be added.
    pub implicit_outer: bool,
}

/// Continuity transition between adjacent surface patches.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransitionCode {
    /// No continuity across the patch boundary.
    Discontinuous,
    /// Position continuity.
    Continuous,
    /// Position and tangent continuity.
    ContSameGradient,
    /// Position, tangent and curvature continuity.
    ContSameGradientSameCurvature,
}

/// Structure record for `SURFACE_PATCH`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SurfacePatchRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced bounded parent surface.
    pub parent_surface: u64,
    /// Transition along the patch's u boundary.
    pub u_transition: TransitionCode,
    /// Transition along the patch's v boundary.
    pub v_transition: TransitionCode,
    /// Patch u-sense flag.
    pub u_sense: bool,
    /// Patch v-sense flag.
    pub v_sense: bool,
}

/// Structure record for `RECTANGULAR_COMPOSITE_SURFACE`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RectangularCompositeSurfaceRecord {
    /// Entity id.
    pub id: u64,
    /// Surface name.
    pub name: Option<String>,
    /// Rectangular grid of referenced `SURFACE_PATCH` ids, outer index u.
    pub segments: Vec<Vec<u64>>,
}

/// Structure record for `GEOMETRIC_SET` / `GEOMETRIC_CURVE_SET`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GeometricSetRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced point, curve or surface entities.
    pub elements: Vec<u64>,
    /// Whether the record is a `GEOMETRIC_CURVE_SET`.
    pub curve_set: bool,
}

/// Structure record for `COORDINATES_LIST`: the point table of one
/// tessellated face, converted to kernel millimetres.
#[derive(Debug, Clone, PartialEq)]
pub struct CoordinatesListRecord {
    /// Entity id.
    pub id: u64,
    /// Item name when non-blank.
    pub name: Option<String>,
    /// Points in order; triangle indices are zero-based into this table.
    pub points: Vec<Point3<f64>>,
}

/// Structure record for `TRIANGULATED_FACE` / `COMPLEX_TRIANGULATED_FACE` /
/// `CUBIC_BEZIER_TRIANGULATED_FACE`: flattened linear triangles and cubic
/// Bezier control triangles, as zero-based `COORDINATES_LIST` point indices.
#[derive(Debug, Clone, PartialEq)]
pub struct TessellatedFaceRecord {
    /// Entity id.
    pub id: u64,
    /// Item name when non-blank.
    pub name: Option<String>,
    /// Referenced `COORDINATES_LIST`.
    pub coordinates: u64,
    /// Declared point-normal bound (`pnmax`) when a non-negative integer.
    pub pnmax: Option<u32>,
    /// Triangles as `COORDINATES_LIST` point indices (zero-based).
    pub triangles: Vec<[u32; 3]>,
    /// Cubic Bezier triangles as ten `COORDINATES_LIST` control-point
    /// indices (zero-based): vertices, edge controls, interior control.
    pub cubic_triangles: Vec<[u32; 10]>,
    /// Supported surface normals: one normal for the whole face or one per
    /// mesh node; empty when absent or malformed.
    pub normals: Vec<[f64; 3]>,
    /// Point-index table mapping mesh nodes to zero-based `COORDINATES_LIST`
    /// points; empty when triangles reference coordinates directly.
    pub point_index: Vec<u32>,
    /// Linear triangles in zero-based mesh-node indices, parallel to
    /// `triangles` when `point_index` is non-empty; empty otherwise.
    pub node_triangles: Vec<[u32; 3]>,
    /// `COMPLEX_TRIANGULATED_FACE` triangle strips as zero-based mesh-node
    /// indices; empty for simple and cubic faces.
    pub strips: Vec<Vec<u32>>,
    /// `COMPLEX_TRIANGULATED_FACE` triangle fans as zero-based mesh-node
    /// indices; empty for simple and cubic faces.
    pub fans: Vec<Vec<u32>>,
    /// Optional linked face or surface entity.
    pub geometric_link: Option<u64>,
}

/// Structure record for `TESSELLATED_EDGE` subtypes: a point chain in a
/// coordinate list, either straight segments or piecewise cubic Bezier spans.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TessellatedEdgeRecord {
    /// Entity id.
    pub id: u64,
    /// Item name when non-blank.
    pub name: Option<String>,
    /// Referenced `COORDINATES_LIST`.
    pub coordinates: u64,
    /// Optional linked edge or curve entity.
    pub geometric_link: Option<u64>,
    /// Point indices into the coordinate list (zero-based).
    pub line_strip: Vec<u32>,
    /// Whether `line_strip` holds cubic Bezier control points (`3n + 1`).
    pub cubic: bool,
    /// `SMOOTH` flag of connecting edges, when present.
    pub smooth: Option<bool>,
    /// First connected tessellated face of connecting edges.
    pub face1: Option<u64>,
    /// Second connected tessellated face of connecting edges.
    pub face2: Option<u64>,
    /// Point indices along the first face's edge (zero-based).
    pub line_strip_face1: Vec<u32>,
    /// Point indices along the second face's edge (zero-based).
    pub line_strip_face2: Vec<u32>,
}

/// A `TESSELLATED_WIRE` container of tessellated edges and vertices.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TessellatedWireRecord {
    /// Entity id.
    pub id: u64,
    /// Item name when non-blank.
    pub name: Option<String>,
    /// Member `TESSELLATED_EDGE`/`TESSELLATED_VERTEX` ids.
    pub items: Vec<u64>,
    /// Optional link to a path or composite curve.
    pub geometric_model_link: Option<u64>,
}

/// A `TESSELLATED_VERTEX` point reference into a coordinates list.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TessellatedVertexRecord {
    /// Entity id.
    pub id: u64,
    /// Item name when non-blank.
    pub name: Option<String>,
    /// Referenced `COORDINATES_LIST`.
    pub coordinates: u64,
    /// Optional linked topology vertex (`VERTEX_POINT`).
    pub topological_link: Option<u64>,
    /// Point index into the coordinate list (zero-based).
    pub point_index: u32,
}

/// A `TESSELLATED_SHAPE_REPRESENTATION_WITH_ACCURACY_PARAMETERS` wrapper.
#[derive(Debug, Clone, PartialEq)]
pub struct TessellatedAccuracyRepresentationRecord {
    /// Entity id.
    pub id: u64,
    /// Representation name.
    pub name: Option<String>,
    /// Representation item references.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
    /// Written tessellation accuracy parameters in order.
    pub parameters: Vec<f64>,
}

/// A `TESSELLATED_POINT_SET` over a coordinates list.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TessellatedPointSetRecord {
    /// Entity id.
    pub id: u64,
    /// Item name when non-blank.
    pub name: Option<String>,
    /// Referenced `COORDINATES_LIST`.
    pub coordinates: u64,
    /// Point indices into the coordinate list (zero-based).
    pub point_list: Vec<u32>,
}

/// A `TRIANGULATED_SURFACE_SET` / `COMPLEX_TRIANGULATED_SURFACE_SET` over a
/// coordinates list.
#[derive(Debug, Clone, PartialEq)]
pub struct TriangulatedSurfaceSetRecord {
    /// Entity id.
    pub id: u64,
    /// Item name when non-blank.
    pub name: Option<String>,
    /// Whether the source is a `COMPLEX_TRIANGULATED_SURFACE_SET`.
    pub complex: bool,
    /// Referenced `COORDINATES_LIST`.
    pub coordinates: u64,
    /// Node count declared by the record.
    pub pnmax: u64,
    /// Optional per-node index remap (zero-based into the coordinates list).
    pub pnindex: Vec<u32>,
    /// Per-node normals, when present (one 3-vector per node or a single one).
    pub normals: Vec<[f64; 3]>,
    /// Simple-form triangles as three zero-based point indices each.
    pub triangles: Vec<[u32; 3]>,
    /// Complex-form triangle strips as zero-based point indices.
    pub strips: Vec<Vec<u32>>,
    /// Complex-form triangle fans as zero-based point indices.
    pub fans: Vec<Vec<u32>>,
}

/// A `SUBEDGE` referencing the edge it lies within.
#[derive(Debug, Clone)]
pub struct SubedgeRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced parent edge.
    pub parent_edge: u64,
}

/// A `SUBFACE` referencing the face it lies within.
#[derive(Debug, Clone)]
pub struct SubfaceRecord {
    /// Entity id.
    pub id: u64,
    /// Referenced parent face.
    pub parent_face: u64,
}

/// A `SEAM_EDGE`: an oriented edge on a seam curve with its pcurve.
#[derive(Debug, Clone)]
pub struct SeamEdgeRecord {
    /// Entity id.
    pub id: u64,
    /// The underlying edge curve.
    pub edge_element: u64,
    /// The pcurve reference on the seam surface.
    pub pcurve: u64,
}

/// An `ORIENTED_PATH` with its orientation flag.
#[derive(Debug, Clone)]
pub struct OrientedPathRecord {
    /// Entity id.
    pub id: u64,
    /// The underlying path.
    pub path_element: u64,
    /// Orientation flag.
    pub orientation: Option<bool>,
}

/// Structure record for `TESSELLATED_SOLID` / `TESSELLATED_SHELL`: a list
/// of tessellated face items and whether they close a solid.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TessellatedShapeRecord {
    /// Entity id.
    pub id: u64,
    /// Item name when non-blank.
    pub name: Option<String>,
    /// Referenced tessellated face items.
    pub items: Vec<u64>,
    /// Whether the record is a `TESSELLATED_SOLID`.
    pub solid: bool,
    /// Optional linked geometric or topological entity.
    pub geometric_link: Option<u64>,
}

/// Kind of a CSG primitive or half-space record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CsgPrimitiveKind {
    /// `RIGHT_CIRCULAR_CYLINDER`.
    RightCircularCylinder,
    /// `RIGHT_CIRCULAR_CONE`.
    RightCircularCone,
    /// `SPHERE`.
    Sphere,
    /// `BLOCK`.
    Block,
    /// `RIGHT_ANGULAR_WEDGE`.
    RightAngularWedge,
    /// `TORUS`.
    Torus,
    /// `HALF_SPACE_SOLID` or `BOXED_HALF_SPACE`.
    HalfSpace,
    /// `RECTANGULAR_PYRAMID`.
    RectangularPyramid,
    /// `TETRAHEDRON`.
    Tetrahedron,
    /// `CONVEX_HEXAHEDRON`.
    ConvexHexahedron,
    /// `ELLIPSOID`.
    Ellipsoid,
    /// `ECCENTRIC_CONE`.
    EccentricCone,
}

/// Referenced placement, centre or base entity of a CSG primitive.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CsgPrimitivePlacement {
    /// Referenced `AXIS1_PLACEMENT` (cylinder, cone, torus).
    Axis1(u64),
    /// Referenced `AXIS2_PLACEMENT_3D` (block, right angular wedge).
    Axis2(u64),
    /// Referenced centre `CARTESIAN_POINT` (sphere).
    Point(u64),
    /// Referenced base `SURFACE` (half-space solid).
    Surface(u64),
    /// No placement reference: faceted primitives carry world coordinates.
    World,
}

/// Enclosure box of a boxed half-space solid.
#[derive(Debug, Clone, PartialEq)]
pub struct CsgBoxDomain {
    /// `BOX_DOMAIN` entity id.
    pub id: u64,
    /// Referenced corner point.
    pub corner: u64,
    /// Side length along world x, in millimetres.
    pub x_mm: f64,
    /// Side length along world y, in millimetres.
    pub y_mm: f64,
    /// Side length along world z, in millimetres.
    pub z_mm: f64,
}

/// Geometry payload of a CSG primitive or half-space record.
#[derive(Debug, Clone, PartialEq)]
pub enum CsgPrimitiveShape {
    /// `RIGHT_CIRCULAR_CYLINDER`.
    RightCircularCylinder {
        /// Height in millimetres.
        height_mm: f64,
        /// Radius in millimetres.
        radius_mm: f64,
    },
    /// `RIGHT_CIRCULAR_CONE`.
    RightCircularCone {
        /// Height in millimetres.
        height_mm: f64,
        /// Radius at the placement plane, in millimetres.
        radius_mm: f64,
        /// Semi-angle in radians.
        semi_angle_rad: f64,
    },
    /// `SPHERE`.
    Sphere {
        /// Radius in millimetres.
        radius_mm: f64,
    },
    /// `BLOCK`.
    Block {
        /// Extent along local x, in millimetres.
        x_mm: f64,
        /// Extent along local y, in millimetres.
        y_mm: f64,
        /// Extent along local z, in millimetres.
        z_mm: f64,
    },
    /// `RIGHT_ANGULAR_WEDGE`.
    RightAngularWedge {
        /// Extent along local x, in millimetres.
        x_mm: f64,
        /// Extent along local y, in millimetres.
        y_mm: f64,
        /// Extent along local z, in millimetres.
        z_mm: f64,
        /// Apex-line x position in `[0, x)`, in millimetres.
        ltx_mm: f64,
    },
    /// `TORUS`.
    Torus {
        /// Major (ring) radius in millimetres.
        major_radius_mm: f64,
        /// Minor (tube) radius in millimetres.
        minor_radius_mm: f64,
    },
    /// `HALF_SPACE_SOLID` / `BOXED_HALF_SPACE`.
    HalfSpace {
        /// True when the base surface normal points away from the
        /// half-space material.
        agreement_flag: bool,
        /// Enclosure box of a boxed half-space solid.
        enclosure: Option<CsgBoxDomain>,
    },
    /// `RECTANGULAR_PYRAMID`.
    RectangularPyramid {
        /// Base extent along local x, in millimetres.
        x_mm: f64,
        /// Base extent along local y, in millimetres.
        y_mm: f64,
        /// Apex height above the base plane, in millimetres.
        height_mm: f64,
    },
    /// `TETRAHEDRON`.
    Tetrahedron {
        /// Four world-space corner points, in millimetres.
        points_mm: Vec<Point3<f64>>,
    },
    /// `CONVEX_HEXAHEDRON`.
    ConvexHexahedron {
        /// Eight world-space corner points, in millimetres.
        points_mm: Vec<Point3<f64>>,
    },
    /// `ELLIPSOID`.
    Ellipsoid {
        /// Semi-axis along local x, in millimetres.
        semi_axis_1_mm: f64,
        /// Semi-axis along local y, in millimetres.
        semi_axis_2_mm: f64,
        /// Semi-axis along local z, in millimetres.
        semi_axis_3_mm: f64,
    },
    /// `ECCENTRIC_CONE`.
    EccentricCone {
        /// Base semi-axis along local x, in millimetres.
        semi_axis_1_mm: f64,
        /// Base semi-axis along local y, in millimetres.
        semi_axis_2_mm: f64,
        /// Height along local z, in millimetres.
        height_mm: f64,
        /// Top-center x offset, in millimetres.
        x_offset_mm: f64,
        /// Top-center y offset, in millimetres.
        y_offset_mm: f64,
        /// Top-to-base section radius ratio.
        ratio: f64,
    },
}

/// Structure record for every CSG primitive and half-space entity.
#[derive(Debug, Clone, PartialEq)]
pub struct CsgPrimitiveRecord {
    /// Entity id.
    pub id: u64,
    /// Representation item name.
    pub name: Option<String>,
    /// Referenced placement, centre or base surface.
    pub placement: CsgPrimitivePlacement,
    /// Primitive geometry payload.
    pub shape: CsgPrimitiveShape,
}

impl CsgPrimitiveRecord {
    /// Primitive kind derived from the geometry payload.
    pub fn kind(&self) -> CsgPrimitiveKind {
        match self.shape {
            CsgPrimitiveShape::RightCircularCylinder { .. } => {
                CsgPrimitiveKind::RightCircularCylinder
            }
            CsgPrimitiveShape::RightCircularCone { .. } => CsgPrimitiveKind::RightCircularCone,
            CsgPrimitiveShape::Sphere { .. } => CsgPrimitiveKind::Sphere,
            CsgPrimitiveShape::Block { .. } => CsgPrimitiveKind::Block,
            CsgPrimitiveShape::RightAngularWedge { .. } => CsgPrimitiveKind::RightAngularWedge,
            CsgPrimitiveShape::Torus { .. } => CsgPrimitiveKind::Torus,
            CsgPrimitiveShape::HalfSpace { .. } => CsgPrimitiveKind::HalfSpace,
            CsgPrimitiveShape::RectangularPyramid { .. } => CsgPrimitiveKind::RectangularPyramid,
            CsgPrimitiveShape::Tetrahedron { .. } => CsgPrimitiveKind::Tetrahedron,
            CsgPrimitiveShape::ConvexHexahedron { .. } => CsgPrimitiveKind::ConvexHexahedron,
            CsgPrimitiveShape::Ellipsoid { .. } => CsgPrimitiveKind::Ellipsoid,
            CsgPrimitiveShape::EccentricCone { .. } => CsgPrimitiveKind::EccentricCone,
        }
    }
}

/// Boolean operator of a CSG boolean result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BooleanOperator {
    /// Union.
    Union,
    /// Intersection.
    Intersection,
    /// Difference.
    Difference,
}

/// Structure record for `BOOLEAN_RESULT`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BooleanResultRecord {
    /// Entity id.
    pub id: u64,
    /// Result name.
    pub name: Option<String>,
    /// Boolean operator.
    pub operator: BooleanOperator,
    /// First operand entity id.
    pub first_operand: u64,
    /// Second operand entity id.
    pub second_operand: u64,
}

/// Structure record for `CIRCULAR_CLOSED_PROFILE`, a shape-aspect subtype.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CircularClosedProfileRecord {
    /// Entity id.
    pub id: u64,
    /// Aspect name.
    pub name: Option<String>,
    /// Aspect description.
    pub description: Option<String>,
    /// Owning product-definition shape.
    pub of_shape: u64,
    /// Product-definitional flag.
    pub product_definitional: bool,
}

/// Structure record for `CONNECTED_EDGE_SET`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConnectedEdgeSetRecord {
    /// Entity id.
    pub id: u64,
    /// Set name.
    pub name: Option<String>,
    /// Referenced topological edge ids.
    pub edges: Vec<u64>,
}

/// Structure record for `EDGE_BASED_WIREFRAME_MODEL`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EdgeBasedWireframeModelRecord {
    /// Entity id.
    pub id: u64,
    /// Model name.
    pub name: Option<String>,
    /// Referenced connected-edge-set ids.
    pub boundaries: Vec<u64>,
}

/// Kind of wireframe representation record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireframeRepresentationKind {
    /// `GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION`.
    TwoD,
    /// `EDGE_BASED_WIREFRAME_SHAPE_REPRESENTATION`.
    EdgeBased,
    /// `SHELL_BASED_WIREFRAME_SHAPE_REPRESENTATION`.
    ShellBased,
}

/// Structure record for wireframe shape representations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WireframeRepresentationRecord {
    /// Entity id.
    pub id: u64,
    /// Representation name.
    pub name: Option<String>,
    /// Representation subtype.
    pub kind: WireframeRepresentationKind,
    /// Item references in representation order.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
}

/// Everything mapped from one file: geometry values, topology structure
/// records, keyword counts, and unmappable-entity counts.
#[derive(Debug, Default, Clone)]
pub struct MappedFile {
    /// Geometry by entity id.
    pub model: MappedModel,
    /// `ADVANCED_FACE`, `FACE_SURFACE` and plain `FACE` records.
    pub faces: Vec<FaceRecord>,
    /// `ORIENTED_FACE` records.
    pub oriented_faces: Vec<OrientedFaceRecord>,
    /// `CLOSED_SHELL` / `OPEN_SHELL` records.
    pub shells: Vec<ShellRecord>,
    /// `ORIENTED_CLOSED_SHELL` / `ORIENTED_OPEN_SHELL` records.
    pub oriented_shells: Vec<OrientedShellRecord>,
    /// `SHELL_BASED_SURFACE_MODEL` records.
    pub shell_models: Vec<ShellModelRecord>,
    /// `CONNECTED_FACE_SET` / `CONNECTED_FACE_SUB_SET` records.
    pub connected_face_sets: Vec<ConnectedFaceSetRecord>,
    /// `FACE_BASED_SURFACE_MODEL` records.
    pub face_based_surface_models: Vec<FaceBasedSurfaceModelRecord>,
    /// `MANIFOLD_SOLID_BREP` and `BREP_WITH_VOIDS` records.
    pub solids: Vec<SolidRecord>,
    /// `SOLID_REPLICA` records.
    pub solid_replicas: Vec<SolidReplicaRecord>,
    /// `EXTRUDED_AREA_SOLID` records.
    pub extruded_area_solids: Vec<ExtrudedAreaSolidRecord>,
    /// `EXTRUDED_FACE_SOLID` records.
    pub extruded_face_solids: Vec<ExtrudedFaceSolidRecord>,
    /// `REVOLVED_AREA_SOLID` records.
    pub revolved_area_solids: Vec<RevolvedAreaSolidRecord>,
    /// `REVOLVED_FACE_SOLID` records.
    pub revolved_face_solids: Vec<RevolvedFaceSolidRecord>,
    /// `SURFACE_CURVE_SWEPT_AREA_SOLID` records.
    pub surface_curve_swept_area_solids: Vec<SurfaceCurveSweptAreaSolidRecord>,
    /// `SURFACE_CURVE_SWEPT_FACE_SOLID` records.
    pub surface_curve_swept_face_solids: Vec<SurfaceCurveSweptFaceSolidRecord>,
    /// `SWEPT_DISK_SOLID` records.
    pub swept_disk_solids: Vec<SweptDiskSolidRecord>,
    /// `EDGE_CURVE` records.
    pub edge_curves: Vec<EdgeCurveRecord>,
    /// `ORIENTED_EDGE` records.
    pub oriented_edges: Vec<OrientedEdgeRecord>,
    /// `VERTEX_POINT` records.
    pub vertex_points: Vec<VertexPointRecord>,
    /// `SURFACE_CURVE` records (including its attribute-less subtypes).
    pub surface_curves: Vec<SurfaceCurveRecord>,
    /// `PCURVE` records.
    pub pcurves: Vec<PcurveRecord>,
    /// `DEGENERATE_PCURVE` / `EVALUATED_DEGENERATE_PCURVE` records.
    pub degenerate_pcurves: Vec<DegeneratePcurveRecord>,
    /// `DEFINITIONAL_REPRESENTATION` records.
    pub definitional_representations: Vec<DefinitionalRepresentationRecord>,
    /// `FACE_BOUND` / `FACE_OUTER_BOUND` records.
    pub bounds: Vec<BoundRecord>,
    /// `EDGE_LOOP` records.
    pub loops: Vec<LoopRecord>,
    /// `VERTEX_LOOP` records.
    pub vertex_loops: Vec<VertexLoopRecord>,
    /// `POLY_LOOP` records.
    pub poly_loops: Vec<PolyLoopRecord>,
    /// `POLYLINE` records.
    pub polylines: Vec<PolylineRecord>,
    /// `COMPOSITE_CURVE_SEGMENT` records.
    pub composite_segments: Vec<CompositeSegmentRecord>,
    /// `COMPOSITE_CURVE` / boundary-curve records.
    pub composite_curves: Vec<CompositeCurveRecord>,
    /// `CURVE_BOUNDED_SURFACE` records.
    pub curve_bounded_surfaces: Vec<CurveBoundedSurfaceRecord>,
    /// `SURFACE_PATCH` records.
    pub surface_patches: Vec<SurfacePatchRecord>,
    /// `RECTANGULAR_COMPOSITE_SURFACE` records.
    pub rectangular_composite_surfaces: Vec<RectangularCompositeSurfaceRecord>,
    /// `GEOMETRIC_SET` / `GEOMETRIC_CURVE_SET` records.
    pub geometric_sets: Vec<GeometricSetRecord>,
    /// `GEOMETRIC_SET_REPLICA` records.
    pub geometric_set_replicas: Vec<GeometricSetReplicaRecord>,
    /// `COORDINATES_LIST` records.
    pub coordinates_lists: Vec<CoordinatesListRecord>,
    /// Tessellated face records, including cubic Bezier faces.
    pub tessellated_faces: Vec<TessellatedFaceRecord>,
    /// Tessellated edge records, straight or piecewise cubic Bezier.
    pub tessellated_edges: Vec<TessellatedEdgeRecord>,
    /// `TESSELLATED_VERTEX` records.
    pub tessellated_vertices: Vec<TessellatedVertexRecord>,
    /// `TESSELLATED_WIRE` records.
    pub tessellated_wires: Vec<TessellatedWireRecord>,
    /// `TESSELLATED_POINT_SET` records.
    pub tessellated_point_sets: Vec<TessellatedPointSetRecord>,
    /// `TRIANGULATED_SURFACE_SET` / complex records.
    pub triangulated_surface_sets: Vec<TriangulatedSurfaceSetRecord>,
    /// Tessellated shape representations carrying accuracy parameters.
    pub tessellated_accuracy_representations: Vec<TessellatedAccuracyRepresentationRecord>,
    pub subedges: Vec<SubedgeRecord>,
    pub subfaces: Vec<SubfaceRecord>,
    pub seam_edges: Vec<SeamEdgeRecord>,
    pub oriented_paths: Vec<OrientedPathRecord>,
    /// `TESSELLATED_SOLID` / `TESSELLATED_SHELL` records.
    pub tessellated_shapes: Vec<TessellatedShapeRecord>,
    /// `RIGHT_CIRCULAR_CYLINDER` / `RIGHT_CIRCULAR_CONE` records.
    pub csg_primitives: Vec<CsgPrimitiveRecord>,
    /// `BOOLEAN_RESULT` records.
    pub boolean_results: Vec<BooleanResultRecord>,
    /// `CIRCULAR_CLOSED_PROFILE` records.
    pub circular_closed_profiles: Vec<CircularClosedProfileRecord>,
    /// `CONNECTED_EDGE_SET` records.
    pub connected_edge_sets: Vec<ConnectedEdgeSetRecord>,
    /// `EDGE_BASED_WIREFRAME_MODEL` records.
    pub edge_based_wireframe_models: Vec<EdgeBasedWireframeModelRecord>,
    /// `WIRE_SHELL` records.
    pub wire_shells: Vec<WireShellRecord>,
    /// `VERTEX_SHELL` records.
    pub vertex_shells: Vec<VertexShellRecord>,
    /// `SHELL_BASED_WIREFRAME_MODEL` records.
    pub shell_based_wireframe_models: Vec<ShellBasedWireframeModelRecord>,
    /// Wireframe representation records.
    pub wireframe_representations: Vec<WireframeRepresentationRecord>,
    /// Per-group parameters of complex instances, keyed by entity id.
    pub(crate) complex_groups: BTreeMap<u64, Vec<(String, Vec<Param>)>>,
    /// Length and plane-angle factors the geometry values were converted
    /// with (target units: millimetres and radians).
    pub units: FileUnits,
    /// Largest distance uncertainty stated by the file, converted to
    /// millimetres, when present.
    pub uncertainty_mm: Option<f64>,
    /// Assembly facts (products, occurrences, placements), extracted at
    /// finalize; see [`crate::assembly`].
    pub assembly: AssemblyModel,
    /// Presentation metadata (item names, colours, layers), extracted at
    /// finalize; see [`crate::metadata`].
    pub metadata: MetadataModel,
    /// Semantic PMI (dimensions, geometric tolerances, datums, annotation
    /// planes), extracted at finalize; see [`crate::pmi`].
    pub pmi: PmiModel,
    /// Annotation and drawing presentation records, extracted at finalize;
    /// see [`crate::annotation`].
    pub annotations: AnnotationModel,
    /// Representation mapping records (`REPRESENTATION_MAP` / `MAPPED_ITEM`),
    /// extracted at finalize; see [`crate::mapping`].
    pub mappings: MappingModel,
    /// AP242 feature and construction-history records, extracted at finalize;
    /// see [`crate::feature`].
    pub features: FeatureModel,
    /// Finite-element analysis records, extracted at finalize; see [`crate::fea`].
    pub fea: FeaModel,
    /// Kinematics schema records, extracted at finalize; see [`crate::kinematics`].
    pub kinematics: KinematicsModel,
    /// Geometric validation properties, extracted at finalize; see
    /// [`crate::validation`].
    pub validation: crate::validation::ValidationModel,
    /// Lazily built id indexes for repeated body construction over the
    /// same mapped file.
    pub(crate) brep_cache: std::sync::Arc<std::sync::OnceLock<crate::brep::BrepIndex>>,
    /// Every raw DATA-section entity by id, including unnamed/unmapped
    /// records and complex instances (flattened parameters; group slices
    /// stay in the complex-groups table).
    pub entities: EntityTable,
    /// Raw HEADER-section records in file order (lowercase keyword and
    /// parameters).
    pub header: Vec<(String, Vec<Param>)>,
    /// DATA-section entity count per (lowercase) keyword, complex instances
    /// under their `&`-joined keyword.
    pub counts: BTreeMap<String, u64>,
    /// Entities that arrived but could not be mapped, by keyword.
    pub unsupported: BTreeMap<String, u64>,
    /// Skip reasons with entity counts.
    pub skip_reasons: BTreeMap<&'static str, u64>,
}

impl MappedFile {
    /// Total DATA-section entities seen (equals the sum of `counts`).
    pub fn total(&self) -> u64 {
        self.counts.values().sum()
    }

    /// Names of one imported body's topology entities, resolved through
    /// `source` from the preserved STEP item names.
    pub fn body_labels(&self, source: &crate::source::BodySource) -> crate::source::BodyLabels {
        source.labels(&self.metadata.item_names)
    }

    /// The natural parameter window of a `RECTANGULAR_TRIMMED_SURFACE`
    /// record, in the basis surface's parameters.
    pub fn surface_window(&self, surface: u64) -> Option<(f64, f64, f64, f64)> {
        self.model.surface_window(surface)
    }

    /// Whether the surface's natural normal is reversed by a rectangular
    /// trim or an oriented-surface wrapper.
    pub fn surface_flipped(&self, surface: u64) -> bool {
        self.model.surface_flipped(surface)
    }

    /// Whether an `EDGE_CURVE` collapses to a single point: both vertex ends
    /// lie within precision of each other and its carrier curve lies within
    /// precision of that point.
    pub fn edge_curve_degenerated(&self, edge_curve_id: u64) -> bool {
        const TOL: f64 = 1.0e-6;
        let Some(edge) = self
            .edge_curves
            .iter()
            .find(|edge| edge.id == edge_curve_id)
        else {
            return false;
        };
        let vertex_point = |id: u64| {
            self.vertex_points
                .iter()
                .find(|vertex| vertex.id == id)
                .and_then(|vertex| match self.model.point(vertex.point) {
                    Some(MappedPoint::P3(point)) => Some(point),
                    _ => None,
                })
        };
        let (Some(target), Some(end)) = (vertex_point(edge.start), vertex_point(edge.end)) else {
            return false;
        };
        if (target - end).norm() > TOL {
            return false;
        }
        let Some(curve) = self.model.curve(edge.curve) else {
            return false;
        };
        fn collapses(curve: &MappedCurve, target: &Point3<f64>, depth: usize) -> bool {
            const TOL: f64 = 1.0e-6;
            if depth > 8 {
                return false;
            }
            match curve {
                MappedCurve::Line(_, magnitude) => *magnitude <= TOL,
                MappedCurve::Spline(spline) => {
                    let (start, end) = spline.domain();
                    spline.point(0.5 * (start + end)).is_ok()
                        && spline.controls().iter().all(|control| {
                            (Point3::new(control.x, control.y, control.z) - *target).norm() <= TOL
                        })
                }
                MappedCurve::Trimmed { basis, .. } => collapses(basis, target, depth + 1),
                MappedCurve::Offset {
                    basis, distance, ..
                } => distance.abs() <= TOL && collapses(basis, target, depth + 1),
                MappedCurve::Circle(_) | MappedCurve::Ellipse(_) => {
                    [0.0, std::f64::consts::FRAC_PI_2, std::f64::consts::PI]
                        .iter()
                        .all(|t| {
                            mapped_curve_point(curve, *t)
                                .is_some_and(|point| (point - *target).norm() <= TOL)
                        })
                }
                MappedCurve::Parabola(_) | MappedCurve::Hyperbola(_) => {
                    [0.0, 1.0, -1.0].iter().all(|t| {
                        mapped_curve_point(curve, *t)
                            .is_some_and(|point| (point - *target).norm() <= TOL)
                    })
                }
            }
        }
        collapses(curve, target, 0)
    }
}

enum Leaf {
    Point(MappedPoint),
    Direction(MappedDirection),
}

/// Outcome of resolving one entity id.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Res {
    /// Resolved (check the typed caches, including `Other`).
    Ready,
    /// Absent from the table, failed mapping, or dangling reference.
    Absent,
    /// Currently being resolved up-stack: a reference cycle.
    Cyclic,
}

/// Why an entity was not mapped. `UnsupportedGeometry` marks recognized
/// geometry forms this slice does not convert; `Bad` marks shape, value, or
/// reference problems (the `&'static str` is the recorded skip reason).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Skip {
    UnsupportedGeometry,
    Bad(&'static str),
}

/// A 2D similarity parsed from a `CARTESIAN_TRANSFORMATION_OPERATOR_2D`.
#[derive(Debug, Clone, Copy)]
struct Similarity2 {
    rotation: Matrix2<f64>,
    scale: f64,
    translation: Vector2<f64>,
}

/// A placement resolved as either the 2D or 3D frame form.
#[derive(Debug, Clone, Copy)]
enum Placement {
    Frame3(AxisFrame),
    Frame2(AxisFrame2),
}

impl From<ParamAccess> for Skip {
    fn from(_: ParamAccess) -> Self {
        Skip::Bad("parameter shape mismatch")
    }
}

/// Internal marker for parameter access failures.
pub(crate) struct ParamAccess;

/// Membership set for entity ids in the resolution memo tables. Dense id
/// ranges use a bitset; sparse tables fall back to an ordered set.
#[derive(Debug)]
enum IdSet {
    Sparse(BTreeSet<u64>),
    Dense(Vec<u64>),
}

impl Default for IdSet {
    fn default() -> Self {
        Self::Sparse(BTreeSet::new())
    }
}

impl IdSet {
    fn for_ids(ids: &[u64]) -> Self {
        let Some(&max_id) = ids.last() else {
            return Self::default();
        };
        let dense_bits = (max_id / 64).saturating_add(1);
        let count = ids.len() as u64;
        if max_id <= count.saturating_mul(16) && dense_bits <= 1 << 24 {
            Self::Dense(vec![0u64; dense_bits as usize])
        } else {
            Self::default()
        }
    }

    fn insert(&mut self, id: u64) -> bool {
        match self {
            Self::Sparse(set) => set.insert(id),
            Self::Dense(words) => {
                let word = (id / 64) as usize;
                let bit = 1u64 << (id % 64);
                let Some(slot) = words.get_mut(word) else {
                    return false;
                };
                let was_empty = *slot & bit == 0;
                *slot |= bit;
                was_empty
            }
        }
    }

    fn contains(&self, id: u64) -> bool {
        match self {
            Self::Sparse(set) => set.contains(&id),
            Self::Dense(words) => words
                .get((id / 64) as usize)
                .is_some_and(|slot| *slot & (1u64 << (id % 64)) != 0),
        }
    }
}

/// Entity sink that resolves STEP entities into ocad-geom geometry.
///
/// Feed it to a [`Driver`](crate::parser::Driver); call
/// [`GeometryMapper::finalize`] after the driver reports completion.
#[derive(Debug, Default)]
pub struct GeometryMapper {
    /// Phase 1: the raw instance table (id order = file definition order).
    instances: EntityTable,
    /// Output accumulator.
    file: MappedFile,
    /// Phase 2 memoization of entities already built or skipped.
    resolved: IdSet,
    /// Entities whose mapping failed; never retried (keeps diamonds cheap).
    failed: IdSet,
    /// Reference-cycle stack during resolution.
    in_progress: Vec<u64>,
    /// File unit factors resolved before geometry mapping.
    units: FileUnits,
    /// Next synthetic entity id for replicated swept-surface bases.
    next_synthetic: u64,
    /// Drop the raw entity table after extraction (geometry-only callers).
    discard_entities: bool,
}

/// Which parent reference a sub-topology record carries.
#[derive(Debug, Clone, Copy)]
enum TopologyRef {
    Subedge,
    Subface,
    SeamEdge,
    OrientedPath,
}

impl GeometryMapper {
    /// An empty mapper.
    pub fn new() -> Self {
        Self::default()
    }

    /// Drops the raw entity table after extraction instead of keeping it in
    /// [`MappedFile::entities`]. Geometry, topology, assembly and structured
    /// semantic models stay available; raw-document writing and semantic
    /// raw-reference rewriting are unavailable for the resulting file.
    pub fn discard_raw_entities(mut self) -> Self {
        self.discard_entities = true;
        self
    }

    /// Resolves every instance in id order and records topology structure.
    /// Content problems are counted, never fatal.
    pub fn finalize(mut self) -> Result<MappedFile, StepError> {
        let extracted = crate::units::extract(&self.instances);
        self.units = extracted.units;
        self.file.units = extracted.units;
        self.file.uncertainty_mm = extracted.uncertainty_mm;
        self.resolve_and_flush();
        let context = crate::assembly::extract_assembly(&self.instances, &mut self.file)?;
        self.file.metadata = crate::metadata::extract_metadata_with_context(
            &self.instances,
            &self.file.complex_groups,
            &self.file.assembly,
            &context,
        );
        crate::pmi::extract_pmi(&self.instances, &mut self.file);
        crate::annotation::extract_annotation(&self.instances, &mut self.file);
        crate::mapping::extract_mappings(&self.instances, &mut self.file);
        crate::feature::extract_features(&self.instances, &mut self.file);
        crate::fea::extract_fea(&self.instances, &mut self.file);
        crate::kinematics::extract_kinematics(&self.instances, &mut self.file);
        crate::validation::extract_validation(&self.instances, &mut self.file);
        self.finish_raw_table();
        Ok(self.file)
    }

    /// Resolves a selective geometry subset with units carried from the
    /// structure pass, extracting only the mapped geometry and mapping
    /// records needed for body construction.
    pub(crate) fn finalize_geometry(
        mut self,
        units: FileUnits,
        uncertainty_mm: Option<f64>,
    ) -> Result<MappedFile, StepError> {
        self.units = units;
        self.file.units = units;
        self.file.uncertainty_mm = uncertainty_mm;
        self.resolve_and_flush();
        crate::mapping::extract_mappings(&self.instances, &mut self.file);
        self.finish_raw_table();
        Ok(self.file)
    }

    fn reserve_record_vectors(&mut self) {
        let (faces, oriented_faces, shells, oriented_shells, connected_face_sets) = {
            let counts = &self.file.counts;
            let count = |names: &[&str]| -> usize {
                counts
                    .iter()
                    .filter(|(key, _)| key.split('&').any(|group| names.contains(&group)))
                    .map(|(_, count)| *count as usize)
                    .sum()
            };
            (
                count(&["advanced_face", "face_surface", "face"]),
                count(&["oriented_face"]),
                count(&["closed_shell", "open_shell"]),
                count(&["oriented_closed_shell", "oriented_open_shell"]),
                count(&["connected_face_set", "connected_face_sub_set"]),
            )
        };
        self.file.faces.reserve(faces);
        self.file.oriented_faces.reserve(oriented_faces);
        self.file.shells.reserve(shells);
        self.file.oriented_shells.reserve(oriented_shells);
        self.file.connected_face_sets.reserve(connected_face_sets);
        let (solids, edge_curves, oriented_edges, vertex_points, bounds, loops) = {
            let counts = &self.file.counts;
            let count = |names: &[&str]| -> usize {
                counts
                    .iter()
                    .filter(|(key, _)| key.split('&').any(|group| names.contains(&group)))
                    .map(|(_, count)| *count as usize)
                    .sum()
            };
            (
                count(&["manifold_solid_brep", "faceted_brep", "brep_with_voids"]),
                count(&["edge_curve"]),
                count(&["oriented_edge", "oriented_joint"]),
                count(&["vertex_point"]),
                count(&["face_bound", "face_outer_bound"]),
                count(&["edge_loop"]),
            )
        };
        self.file.solids.reserve(solids);
        self.file.edge_curves.reserve(edge_curves);
        self.file.oriented_edges.reserve(oriented_edges);
        self.file.vertex_points.reserve(vertex_points);
        self.file.bounds.reserve(bounds);
        self.file.loops.reserve(loops);
        let (surface_curves, pcurves, definitional, vertex_loops, poly_loops) = {
            let counts = &self.file.counts;
            let count = |names: &[&str]| -> usize {
                counts
                    .iter()
                    .filter(|(key, _)| key.split('&').any(|group| names.contains(&group)))
                    .map(|(_, count)| *count as usize)
                    .sum()
            };
            (
                count(&[
                    "surface_curve",
                    "seam_curve",
                    "intersection_curve",
                    "bounded_surface_curve",
                ]),
                count(&["pcurve"]),
                count(&["definitional_representation"]),
                count(&["vertex_loop"]),
                count(&["poly_loop"]),
            )
        };
        self.file.surface_curves.reserve(surface_curves);
        self.file.pcurves.reserve(pcurves);
        self.file.definitional_representations.reserve(definitional);
        self.file.vertex_loops.reserve(vertex_loops);
        self.file.poly_loops.reserve(poly_loops);
    }

    fn resolve_and_flush(&mut self) {
        self.reserve_record_vectors();
        self.next_synthetic = self.instances.last_key().unwrap_or(0).saturating_add(1);
        let ids: Vec<u64> = self.instances.keys().copied().collect();
        self.resolved = IdSet::for_ids(&ids);
        self.failed = IdSet::for_ids(&ids);
        let length_to_mm = self.units.length_to_mm;
        for id in ids {
            if self.resolved.contains(id) || self.failed.contains(id) {
                continue;
            }
            let leaf = self
                .instances
                .get(&id)
                .and_then(|entity| match entity.keyword {
                    "cartesian_point" => Some(
                        cartesian_point_from_params(&entity.params, length_to_mm).map(Leaf::Point),
                    ),
                    "direction" => Some(direction_from_params(&entity.params).map(Leaf::Direction)),
                    _ => None,
                });
            match leaf {
                Some(Ok(Leaf::Point(point))) => {
                    self.file.model.points.insert(id, point);
                }
                Some(Ok(Leaf::Direction(direction))) => {
                    self.file.model.directions.insert(id, direction);
                }
                Some(Err(_)) | None => {
                    self.resolve(id);
                }
            }
        }
    }

    fn finish_raw_table(&mut self) {
        if self.discard_entities {
            self.file.complex_groups.clear();
        } else {
            self.file.entities = std::mem::take(&mut self.instances);
        }
    }

    /// Pull-based resolution with memoization: built values are cached,
    /// failures are remembered, and an in-progress set turns reference cycles
    /// into skip reasons instead of non-termination.
    fn resolve(&mut self, id: u64) -> Res {
        if self.resolved.contains(id) {
            return Res::Ready;
        }
        if self.in_progress.contains(&id) {
            return Res::Cyclic;
        }
        if self.failed.contains(id) {
            return Res::Absent;
        }
        if let Some(entity) = self.instances.get(&id) {
            let already_mapped = match entity.keyword {
                "cartesian_point" => self.file.model.point(id).is_some(),
                "direction" => self.file.model.direction(id).is_some(),
                _ => false,
            };
            if already_mapped {
                self.resolved.insert(id);
                return Res::Ready;
            }
        }
        let Some((slot, entity)) = self.instances.take_entity(id) else {
            return Res::Absent;
        };
        self.in_progress.push(id);
        let outcome = self.build(id, &entity);
        self.instances.put_taken(slot, entity);
        self.in_progress.pop();
        match outcome {
            Ok(()) => {
                self.resolved.insert(id);
                Res::Ready
            }
            Err(Skip::UnsupportedGeometry) => {
                self.note_skip(id, "unsupported geometry form");
                Res::Absent
            }
            Err(Skip::Bad(reason)) => {
                self.note_skip(id, reason);
                Res::Absent
            }
        }
    }

    fn resolved<T>(
        &mut self,
        id: u64,
        wrong_kind: &'static str,
        get: impl FnOnce(&MappedModel) -> Option<T>,
    ) -> Result<T, Skip> {
        match self.resolve(id) {
            Res::Ready => get(&self.file.model).ok_or(Skip::Bad(wrong_kind)),
            Res::Absent => Err(Skip::Bad("unresolved reference")),
            Res::Cyclic => Err(Skip::Bad("reference cycle")),
        }
    }

    fn note_skip(&mut self, id: u64, reason: &'static str) {
        self.failed.insert(id);
        if let Some(entity) = self.instances.get(&id) {
            let keyword = entity.keyword.to_string();
            *self.file.unsupported.entry(keyword).or_insert(0) += 1;
        }
        *self.file.skip_reasons.entry(reason).or_insert(0) += 1;
    }

    /// Maps one entity: geometry into the caches, topology into the record
    /// lists, everything else marked `Other`.
    fn build(&mut self, id: u64, entity: &Entity) -> Result<(), Skip> {
        let params = entity.params.as_ref();
        let keyword = entity.keyword;
        let simple = !keyword.contains('&');
        let complex_groups: Vec<&str> = if simple {
            Vec::new()
        } else {
            keyword.split('&').collect()
        };
        let single = [keyword];
        let groups: &[&str] = if simple { &single } else { &complex_groups };
        let has = |name: &str| {
            if simple {
                keyword == name
            } else {
                groups.contains(&name)
            }
        };

        if has("cartesian_point") && simple {
            self.map_point(id, params)
        } else if (has("cylindrical_point") || has("spherical_point") || has("polar_point"))
            && simple
        {
            self.map_derived_point(id, params, entity.keyword)
        } else if has("point_replica") && simple {
            self.map_point_replica(id, params)
        } else if has("point_on_curve") && simple {
            self.map_point_on_curve(id, params)
        } else if has("point_on_surface") && simple {
            self.map_point_on_surface(id, params)
        } else if (has("degenerate_pcurve") || has("evaluated_degenerate_pcurve")) && simple {
            self.map_degenerate_pcurve(id, params, has("evaluated_degenerate_pcurve"))
        } else if has("direction") && simple {
            self.map_direction(id, params)
        } else if has("vector") && simple {
            self.map_vector(id, params)
        } else if has("axis2_placement_3d") && simple {
            self.map_frame(id, params)
        } else if has("axis2_placement_2d") && simple {
            self.map_frame2(id, params)
        } else if has("axis1_placement") && simple {
            self.map_axis1(id, params)
        } else if has("line") && simple {
            self.map_line(id, params)
        } else if has("circle") && simple {
            self.map_circle(id, params)
        } else if has("ellipse") && simple {
            self.map_ellipse(id, params)
        } else if has("parabola") && simple {
            self.map_parabola(id, params)
        } else if has("hyperbola") && simple {
            self.map_hyperbola(id, params)
        } else if has("oriented_surface") && !simple {
            self.map_oriented_surface(id, groups)
        } else if has("plane") && simple {
            self.map_plane(id, params)
        } else if has("cylindrical_surface") && simple {
            self.map_cylinder(id, params)
        } else if has("conical_surface") && simple {
            self.map_cone(id, params)
        } else if has("spherical_surface") && simple {
            self.map_sphere(id, params)
        } else if has("toroidal_surface") && simple {
            self.map_torus(id, params)
        } else if has("degenerate_toroidal_surface") && simple {
            self.map_degenerate_toroidal_surface(id, params)
        } else if has("rectangular_trimmed_surface") && simple {
            self.map_rectangular_trimmed_surface(id, params)
        } else if has("surface_of_revolution") && simple {
            self.map_revolution(id, params)
        } else if has("surface_of_linear_extrusion") && simple {
            self.map_extrusion(id, params)
        } else if has("offset_surface") && simple {
            self.map_offset_surface(id, params)
        } else if has("b_spline_curve_with_knots") {
            self.map_spline_curve(id, params, has("rational_b_spline_curve"))
        } else if has("b_spline_surface_with_knots") {
            self.map_spline_surface(id, params, has("rational_b_spline_surface"))
        } else if has("quasi_uniform_curve") || has("uniform_curve") || has("bezier_curve") {
            self.map_implicit_spline_curve(
                id,
                params,
                has("rational_b_spline_curve"),
                has("quasi_uniform_curve"),
                has("bezier_curve"),
            )
        } else if is_implicit_spline_surface(groups) {
            self.map_implicit_spline_surface_entity(id, params, groups)
        } else if has("trimmed_curve") && simple {
            self.map_trimmed_curve(id, params)
        } else if has("offset_curve_3d") && simple {
            self.map_offset_curve(id, params)
        } else if has("offset_curve_2d") && simple {
            self.map_offset_curve_2d(id, params)
        } else if has("polyline") && simple {
            self.record_polyline(id, params)
        } else if has("reparametrised_composite_curve_segment") && simple {
            self.record_composite_segment(id, params, true)
        } else if has("composite_curve_segment") && simple {
            self.record_composite_segment(id, params, false)
        } else if simple
            && (has("composite_curve")
                || has("boundary_curve")
                || has("outer_boundary_curve")
                || has("inner_boundary_curve")
                || has("composite_curve_on_surface"))
        {
            self.record_composite_curve(
                id,
                params,
                has("boundary_curve") || has("outer_boundary_curve") || has("inner_boundary_curve"),
                has("outer_boundary_curve"),
            )
        } else if has("curve_bounded_surface") && simple {
            self.record_curve_bounded_surface(id, params)
        } else if has("surface_patch") && simple {
            self.record_surface_patch(id, params)
        } else if has("rectangular_composite_surface") && simple {
            self.record_rectangular_composite_surface(id, params)
        } else if (has("geometric_set") || has("geometric_curve_set")) && simple {
            self.record_geometric_set(id, params, has("geometric_curve_set"))
        } else if has("geometric_set_replica") && simple {
            self.map_geometric_set_replica(id, params)
        } else if has("coordinates_list") && simple {
            self.record_coordinates_list(id, params)
        } else if has("tessellated_solid") && simple {
            self.record_tessellated_shape(id, params, true)
        } else if has("tessellated_shell") && simple {
            self.record_tessellated_shape(id, params, false)
        } else if (has("triangulated_face")
            || has("complex_triangulated_face")
            || has("cubic_bezier_triangulated_face"))
            && simple
        {
            self.record_tessellated_face(
                id,
                params,
                has("complex_triangulated_face"),
                has("cubic_bezier_triangulated_face"),
            )
        } else if (has("tessellated_edge")
            || has("cubic_bezier_tessellated_edge")
            || has("tessellated_connecting_edge")
            || has("cubic_tessellated_connecting_edge"))
            && simple
        {
            let cubic =
                has("cubic_bezier_tessellated_edge") || has("cubic_tessellated_connecting_edge");
            let connecting =
                has("tessellated_connecting_edge") || has("cubic_tessellated_connecting_edge");
            self.record_tessellated_edge(id, params, cubic, connecting)
        } else if has("tessellated_vertex") && simple {
            self.record_tessellated_vertex(id, params)
        } else if has("tessellated_wire") && simple {
            self.record_tessellated_wire(id, params)
        } else if has("tessellated_point_set") && simple {
            self.record_tessellated_point_set(id, params)
        } else if (has("triangulated_surface_set") || has("complex_triangulated_surface_set"))
            && simple
        {
            self.record_triangulated_surface_set(
                id,
                params,
                has("complex_triangulated_surface_set"),
            )
        } else if has("tessellated_shape_representation_with_accuracy_parameters") && simple {
            self.record_tessellated_accuracy_representation(id, params)
        } else if has("subedge") && simple {
            self.record_subtopology(id, params, TopologyRef::Subedge)
        } else if has("subface") && simple {
            self.record_subtopology(id, params, TopologyRef::Subface)
        } else if has("seam_edge") && simple {
            self.record_subtopology(id, params, TopologyRef::SeamEdge)
        } else if has("oriented_path") && simple {
            self.record_subtopology(id, params, TopologyRef::OrientedPath)
        } else if has("right_circular_cylinder") && simple {
            self.record_csg_primitive(id, params, CsgPrimitiveKind::RightCircularCylinder)
        } else if has("right_circular_cone") && simple {
            self.record_csg_primitive(id, params, CsgPrimitiveKind::RightCircularCone)
        } else if has("sphere") && simple {
            self.record_csg_sphere(id, params)
        } else if has("block") && simple {
            self.record_csg_block(id, params)
        } else if has("right_angular_wedge") && simple {
            self.record_csg_wedge(id, params)
        } else if has("rectangular_pyramid") && simple {
            self.record_csg_rectangular_pyramid(id, params)
        } else if has("tetrahedron") && simple {
            self.record_csg_faceted_primitive(id, params, 4, CsgPrimitiveKind::Tetrahedron)
        } else if has("convex_hexahedron") && simple {
            self.record_csg_faceted_primitive(id, params, 8, CsgPrimitiveKind::ConvexHexahedron)
        } else if has("torus") && simple {
            self.record_csg_torus(id, params)
        } else if has("ellipsoid") && simple {
            self.record_csg_ellipsoid(id, params)
        } else if has("eccentric_cone") && simple {
            self.record_csg_eccentric_cone(id, params)
        } else if has("boxed_half_space") && simple {
            self.record_csg_half_space(id, params, true)
        } else if has("half_space_solid") && simple {
            self.record_csg_half_space(id, params, false)
        } else if has("boolean_result") && simple {
            self.record_boolean_result(id, params)
        } else if has("circular_closed_profile") && simple {
            self.record_circular_closed_profile(id, params)
        } else if has("connected_edge_set") && simple {
            self.record_connected_edge_set(id, params)
        } else if has("edge_based_wireframe_model") && simple {
            self.record_edge_based_wireframe_model(id, params)
        } else if has("wire_shell") && simple {
            self.record_wire_shell(id, params)
        } else if has("vertex_shell") && simple {
            self.record_vertex_shell(id, params)
        } else if has("shell_based_wireframe_model") && simple {
            self.record_shell_based_wireframe_model(id, params)
        } else if simple
            && (has("geometrically_bounded_2d_wireframe_representation")
                || has("edge_based_wireframe_shape_representation")
                || has("shell_based_wireframe_shape_representation"))
        {
            let kind = if has("geometrically_bounded_2d_wireframe_representation") {
                WireframeRepresentationKind::TwoD
            } else if has("edge_based_wireframe_shape_representation") {
                WireframeRepresentationKind::EdgeBased
            } else {
                WireframeRepresentationKind::ShellBased
            };
            self.record_wireframe_representation(id, params, kind)
        } else if has("curve_replica") && simple {
            self.map_curve_replica(id, params)
        } else if has("surface_replica") && simple {
            self.map_surface_replica(id, params)
        } else if is_unsupported_geometry(groups) {
            Err(Skip::UnsupportedGeometry)
        } else if has("advanced_face") || has("face_surface") {
            self.record_face(id, params)
        } else if has("oriented_face") && simple {
            self.record_oriented_face(id, params)
        } else if has("poly_loop") && simple {
            self.record_poly_loop(id, params)
        } else if has("face") && simple {
            self.record_plain_face(id, params)
        } else if has("closed_shell") || has("open_shell") {
            self.record_shell(id, params, has("closed_shell"))
        } else if (has("oriented_closed_shell") || has("oriented_open_shell")) && simple {
            self.record_oriented_shell(id, params)
        } else if (has("manifold_solid_brep") || has("faceted_brep")) && simple {
            self.record_solid(id, params)
        } else if has("brep_with_voids") && simple {
            self.record_brep_with_voids(id, params)
        } else if has("solid_replica") && simple {
            self.map_solid_replica(id, params)
        } else if has("extruded_area_solid") && simple {
            self.record_extruded_area_solid(id, params)
        } else if has("extruded_face_solid") && simple {
            self.record_extruded_face_solid(id, params)
        } else if has("revolved_area_solid") && simple {
            self.record_revolved_area_solid(id, params)
        } else if has("revolved_face_solid") && simple {
            self.record_revolved_face_solid(id, params)
        } else if has("surface_curve_swept_area_solid") && simple {
            self.record_surface_curve_swept_area_solid(id, params)
        } else if has("surface_curve_swept_face_solid") && simple {
            self.record_surface_curve_swept_face_solid(id, params)
        } else if has("swept_disk_solid") && simple {
            self.record_swept_disk_solid(id, params)
        } else if has("shell_based_surface_model") && simple {
            self.record_shell_model(id, params)
        } else if has("connected_face_set") && simple {
            self.record_connected_face_set(id, params, false)
        } else if has("connected_face_sub_set") && simple {
            self.record_connected_face_set(id, params, true)
        } else if has("face_based_surface_model") && simple {
            self.record_face_based_surface_model(id, params)
        } else if has("edge_curve") && simple {
            self.record_edge_curve(id, params)
        } else if (has("oriented_edge") || has("oriented_joint")) && simple {
            self.record_oriented_edge(id, params)
        } else if has("vertex_point") && simple {
            self.record_vertex_point(id, params)
        } else if has("surface_curve")
            || has("seam_curve")
            || has("intersection_curve")
            || has("bounded_surface_curve")
        {
            let kind = if has("seam_curve") {
                SurfaceCurveKind::Seam
            } else if has("intersection_curve") {
                SurfaceCurveKind::Intersection
            } else if has("bounded_surface_curve") {
                SurfaceCurveKind::BoundedSurface
            } else {
                SurfaceCurveKind::Surface
            };
            self.record_surface_curve(id, params, kind)
        } else if has("pcurve") && simple {
            self.record_pcurve(id, params)
        } else if has("definitional_representation") && simple {
            self.record_definitional_representation(id, params)
        } else if has("face_outer_bound") {
            self.record_bound(id, params, true)
        } else if has("face_bound") {
            self.record_bound(id, params, false)
        } else if has("edge_loop") && simple {
            self.record_loop(id, params)
        } else if has("vertex_loop") && simple {
            self.record_vertex_loop(id, params)
        } else {
            // Products, units, styles, shape representations, ...: no
            // geometry, memoized so repeated references stay cheap.

            Ok(())
        }
    }

    fn record_polyline(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let points = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        self.file.polylines.push(PolylineRecord {
            id,
            points: points.clone(),
        });
        if points.len() < 2 {
            return Ok(());
        }
        let mapped = points
            .iter()
            .map(|point| self.point_of(*point))
            .collect::<Result<Vec<_>, _>>()?;
        let all_p3 = mapped
            .iter()
            .all(|point| matches!(point, MappedPoint::P3(_)));
        let all_p2 = mapped
            .iter()
            .all(|point| matches!(point, MappedPoint::P2(_)));
        let knots = polyline_knots(points.len());
        if all_p3 {
            let controls = mapped
                .into_iter()
                .map(|point| match point {
                    MappedPoint::P3(point) => Vector4::new(point.x, point.y, point.z, 1.0),
                    MappedPoint::P2(_) => unreachable!(),
                })
                .collect();
            let spline = BSplineCurve::try_new(1, knots, controls)
                .map_err(|_| Skip::Bad("3D polyline did not validate"))?;
            self.file
                .model
                .curves
                .insert(id, MappedCurve::Spline(spline));
        } else if all_p2 {
            let controls = mapped
                .into_iter()
                .map(|point| match point {
                    MappedPoint::P2(point) => Vector4::new(point.x, point.y, 0.0, 1.0),
                    MappedPoint::P3(_) => unreachable!(),
                })
                .collect();
            let spline = BSplineCurve::try_new(1, knots, controls)
                .map_err(|_| Skip::Bad("2D polyline did not validate"))?;
            self.file.model.curves2d.insert(id, Curve2::Spline(spline));
        } else {
            return Err(Skip::Bad("polyline mixes 2D and 3D points"));
        }
        Ok(())
    }

    fn record_composite_segment(
        &mut self,
        id: u64,
        params: &[Param],
        reparametrised: bool,
    ) -> Result<(), Skip> {
        // (transition, same_sense, parent_curve[, param_length])
        let transition = transition_code(params.first())?;
        let same_sense = boolean(params.get(1))?;
        let parent_curve = ref_id(params.get(2))?;
        let param_length_mm = if reparametrised {
            let raw = num(params
                .get(3)
                .ok_or(Skip::Bad("composite segment parameter length"))?)
            .map_err(|_| Skip::Bad("composite segment parameter length"))?;
            let converted = raw * self.units.length_to_mm;
            if !raw.is_finite() || raw <= 0.0 || !converted.is_finite() {
                return Err(Skip::Bad("composite segment parameter length"));
            }
            Some(converted)
        } else {
            None
        };
        self.file.composite_segments.push(CompositeSegmentRecord {
            id,
            transition,
            same_sense,
            parent_curve,
            param_length_mm,
        });

        Ok(())
    }

    fn record_composite_curve(
        &mut self,
        id: u64,
        params: &[Param],
        boundary: bool,
        outer: bool,
    ) -> Result<(), Skip> {
        // (name, segments, self_intersect)
        let segments = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        self.file.composite_curves.push(CompositeCurveRecord {
            id,
            segments,
            boundary,
            outer,
        });

        Ok(())
    }

    fn record_curve_bounded_surface(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        // (name, basis_surface, boundaries, implicit_outer)
        let basis_surface = ref_id(params.get(1))?;
        let boundaries = list(params.get(2))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        let implicit_outer = boolean(params.get(3))?;
        self.file
            .curve_bounded_surfaces
            .push(CurveBoundedSurfaceRecord {
                id,
                basis_surface,
                boundaries,
                implicit_outer,
            });

        Ok(())
    }

    fn record_surface_patch(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        // `SURFACE_PATCH` is a `FOUNDED_ITEM` with no name attribute:
        // (parent_surface, u_transition, v_transition, u_sense, v_sense).
        let parent_surface = ref_id(params.first())?;
        let u_transition = transition_code(params.get(1))?;
        let v_transition = transition_code(params.get(2))?;
        let u_sense = boolean(params.get(3))?;
        let v_sense = boolean(params.get(4))?;
        self.file.surface_patches.push(SurfacePatchRecord {
            id,
            parent_surface,
            u_transition,
            v_transition,
            u_sense,
            v_sense,
        });

        Ok(())
    }

    fn record_rectangular_composite_surface(
        &mut self,
        id: u64,
        params: &[Param],
    ) -> Result<(), Skip> {
        let rows = list(params.get(1))?;
        if rows.is_empty() {
            return Err(Skip::Bad("composite surface has no rows"));
        }
        let mut segments = Vec::with_capacity(rows.len());
        let mut width = None;
        for row in rows {
            let cells = list(Some(row))?;
            if cells.is_empty() {
                return Err(Skip::Bad("composite surface has an empty row"));
            }
            if let Some(expected) = width {
                if expected != cells.len() {
                    return Err(Skip::Bad("composite surface rows differ in length"));
                }
            } else {
                width = Some(cells.len());
            }
            let mut ids = Vec::with_capacity(cells.len());
            for cell in cells {
                ids.push(ref_id(Some(cell))?);
            }
            segments.push(ids);
        }
        self.file
            .rectangular_composite_surfaces
            .push(RectangularCompositeSurfaceRecord {
                id,
                name: text_at(params, 0),
                segments,
            });

        Ok(())
    }

    /// Resolves a replica's transformation operator as a rigid transform.
    fn map_solid_replica(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let parent_solid = ref_id(params.get(1))?;
        let operator_id = ref_id(params.get(2))?;
        let transform = self.replica_transform(operator_id)?;
        self.file.solid_replicas.push(SolidReplicaRecord {
            id,
            parent_solid,
            transform: crate::assembly::Rigid3 {
                rotation: transform.rotation,
                translation: transform.translation,
            },
            scale: transform.scale,
        });

        Ok(())
    }

    fn extruded_direction_and_depth(
        &mut self,
        params: &[Param],
    ) -> Result<(Vector3<f64>, f64), Skip> {
        let direction_id = ref_id(params.get(2))?;
        let direction = match self.direction_of(direction_id)? {
            MappedDirection::D3(direction) => direction,
            MappedDirection::D2(_) => return Err(Skip::Bad("extrusion direction is not 3D")),
        };
        let depth_mm = arg_num(params, 3)? * self.units.length_to_mm;
        if !depth_mm.is_finite() || depth_mm <= 0.0 {
            return Err(Skip::Bad("extrusion depth is not positive"));
        }
        Ok((direction, depth_mm))
    }

    fn record_extruded_area_solid(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let swept_area = ref_id(params.get(1))?;
        let (direction, depth_mm) = self.extruded_direction_and_depth(params)?;
        self.file
            .extruded_area_solids
            .push(ExtrudedAreaSolidRecord {
                id,
                name: text_at(params, 0),
                swept_area,
                direction,
                depth_mm,
            });

        Ok(())
    }

    fn record_extruded_face_solid(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let swept_face = ref_id(params.get(1))?;
        let (direction, depth_mm) = self.extruded_direction_and_depth(params)?;
        self.file
            .extruded_face_solids
            .push(ExtrudedFaceSolidRecord {
                id,
                name: text_at(params, 0),
                swept_face,
                direction,
                depth_mm,
            });

        Ok(())
    }

    fn revolved_axis_and_angle(&mut self, params: &[Param]) -> Result<(Axis1Frame, f64), Skip> {
        let axis_id = ref_id(params.get(2))?;
        let axis = self.axis1_of(axis_id)?;
        let angle_rad = arg_num(params, 3)? * self.units.angle_to_rad;
        if !angle_rad.is_finite() || angle_rad.abs() <= 1e-12 {
            return Err(Skip::Bad("revolution angle is zero"));
        }
        Ok((axis, angle_rad))
    }

    fn record_revolved_area_solid(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let swept_area = ref_id(params.get(1))?;
        let (axis, angle_rad) = self.revolved_axis_and_angle(params)?;
        self.file
            .revolved_area_solids
            .push(RevolvedAreaSolidRecord {
                id,
                name: text_at(params, 0),
                swept_area,
                axis,
                angle_rad,
            });

        Ok(())
    }

    fn record_revolved_face_solid(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let swept_face = ref_id(params.get(1))?;
        let (axis, angle_rad) = self.revolved_axis_and_angle(params)?;
        self.file
            .revolved_face_solids
            .push(RevolvedFaceSolidRecord {
                id,
                name: text_at(params, 0),
                swept_face,
                axis,
                angle_rad,
            });

        Ok(())
    }

    fn surface_curve_swept_fields(
        &mut self,
        params: &[Param],
    ) -> Result<(u64, u64, f64, f64, u64), Skip> {
        let swept = ref_id(params.get(1))?;
        let directrix = ref_id(params.get(2))?;
        let mapped = self.mapped_curve_of(directrix)?;
        let (factor, shift) = self.mapped_trim_factor(directrix, &mapped);
        let start_param = arg_num(params, 3)? * factor + shift;
        let end_param = arg_num(params, 4)? * factor + shift;
        if !start_param.is_finite()
            || !end_param.is_finite()
            || (end_param - start_param).abs() <= 1e-12
        {
            return Err(Skip::Bad("swept curve range is empty"));
        }
        let reference_surface = ref_id(params.get(5))?;
        Ok((swept, directrix, start_param, end_param, reference_surface))
    }

    fn record_surface_curve_swept_area_solid(
        &mut self,
        id: u64,
        params: &[Param],
    ) -> Result<(), Skip> {
        let (swept_area, directrix, start_param, end_param, reference_surface) =
            self.surface_curve_swept_fields(params)?;
        self.file
            .surface_curve_swept_area_solids
            .push(SurfaceCurveSweptAreaSolidRecord {
                id,
                name: text_at(params, 0),
                swept_area,
                directrix,
                start_param,
                end_param,
                reference_surface,
            });

        Ok(())
    }

    fn record_surface_curve_swept_face_solid(
        &mut self,
        id: u64,
        params: &[Param],
    ) -> Result<(), Skip> {
        let (swept_face, directrix, start_param, end_param, reference_surface) =
            self.surface_curve_swept_fields(params)?;
        self.file
            .surface_curve_swept_face_solids
            .push(SurfaceCurveSweptFaceSolidRecord {
                id,
                name: text_at(params, 0),
                swept_face,
                directrix,
                start_param,
                end_param,
                reference_surface,
            });

        Ok(())
    }

    fn record_swept_disk_solid(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let directrix = ref_id(params.get(1))?;
        let mapped = self.mapped_curve_of(directrix)?;
        let (factor, shift) = self.mapped_trim_factor(directrix, &mapped);
        let radius_mm = arg_num(params, 2)? * self.units.length_to_mm;
        let inner_radius_mm = match params.get(3) {
            None | Some(Param::Unset) => None,
            Some(_) => {
                let value = arg_num(params, 3)? * self.units.length_to_mm;
                if !value.is_finite() || value <= 0.0 {
                    return Err(Skip::Bad("swept disk inner radius is not positive"));
                }
                Some(value)
            }
        };
        if !radius_mm.is_finite() || radius_mm <= 0.0 {
            return Err(Skip::Bad("swept disk radius is not positive"));
        }
        if inner_radius_mm.is_some_and(|inner| inner >= radius_mm) {
            return Err(Skip::Bad(
                "swept disk inner radius is not smaller than radius",
            ));
        }
        let start_param = arg_num(params, 4)? * factor + shift;
        let end_param = arg_num(params, 5)? * factor + shift;
        if !start_param.is_finite()
            || !end_param.is_finite()
            || (end_param - start_param).abs() <= 1e-12
        {
            return Err(Skip::Bad("swept disk range is empty"));
        }
        self.file.swept_disk_solids.push(SweptDiskSolidRecord {
            id,
            name: text_at(params, 0),
            directrix,
            radius_mm,
            inner_radius_mm,
            start_param,
            end_param,
        });

        Ok(())
    }

    fn map_geometric_set_replica(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        // The subtype redeclares the inherited elements attribute as
        // derived (`*`); accept both three- and four-parameter instances.
        let (parent_set, operator_id) = if params.len() >= 4 {
            (ref_id(params.get(2))?, ref_id(params.get(3))?)
        } else {
            (ref_id(params.get(1))?, ref_id(params.get(2))?)
        };
        let transform = self.replica_transform(operator_id)?;
        self.file
            .geometric_set_replicas
            .push(GeometricSetReplicaRecord {
                id,
                parent_set,
                transform: crate::assembly::Rigid3 {
                    rotation: transform.rotation,
                    translation: transform.translation,
                },
                scale: transform.scale,
            });

        Ok(())
    }

    fn record_geometric_set(
        &mut self,
        id: u64,
        params: &[Param],
        curve_set: bool,
    ) -> Result<(), Skip> {
        let elements = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        self.file.geometric_sets.push(GeometricSetRecord {
            id,
            elements,
            curve_set,
        });

        Ok(())
    }

    fn record_coordinates_list(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        // (name, ncoord, coordinates)
        let raw = list(params.get(2)).map_err(|_| Skip::Bad("coordinates list points"))?;
        let scale = self.units.length_to_mm;
        let mut points = Vec::with_capacity(raw.len());
        for item in raw {
            let coords = list(Some(item)).map_err(|_| Skip::Bad("coordinate row"))?;
            if coords.len() < 2 || coords.len() > 3 {
                return Err(Skip::Bad("coordinate row dimension"));
            }
            let mut values = [0.0f64; 3];
            for (index, value) in coords.iter().enumerate() {
                let v = num(value).map_err(|_| Skip::Bad("coordinate value"))?;
                if !v.is_finite() {
                    return Err(Skip::Bad("non-finite coordinate"));
                }
                values[index] = v * scale;
            }
            points.push(Point3::new(values[0], values[1], values[2]));
        }
        self.file.coordinates_lists.push(CoordinatesListRecord {
            id,
            name: text_at(params, 0),
            points,
        });

        Ok(())
    }

    fn record_tessellated_shape(
        &mut self,
        id: u64,
        params: &[Param],
        solid: bool,
    ) -> Result<(), Skip> {
        // (name, items, geometric_link?)
        let items = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        let geometric_link = opt_ref(params.get(2))?;
        self.file.tessellated_shapes.push(TessellatedShapeRecord {
            id,
            name: text_at(params, 0),
            items,
            solid,
            geometric_link,
        });

        Ok(())
    }

    fn record_tessellated_face(
        &mut self,
        id: u64,
        params: &[Param],
        complex: bool,
        cubic: bool,
    ) -> Result<(), Skip> {
        // (name, coordinates, pnmax, normals, geometric_link?, pnindex,
        //  triangles | strips, fans) or, for cubic faces, (name, coordinates,
        //  pnmax, normals, geometric_link?, ctriangles).
        let coordinates = ref_id(params.get(1))?;
        let pnmax = tessellated_pnmax(params.get(2));
        let geometric_link = opt_ref(params.get(4))?;
        let mut triangles = Vec::new();
        let mut cubic_triangles = Vec::new();
        let mut normals = Vec::new();
        let mut point_index = Vec::new();
        let mut node_triangles = Vec::new();
        let mut strips_raw = Vec::new();
        let mut fans_raw = Vec::new();
        if cubic {
            for row in tessellated_rows(params.get(5))? {
                if row.len() != 10 {
                    continue;
                }
                let mut indices = [0u32; 10];
                let mut valid = true;
                for (slot, point) in row.iter().enumerate() {
                    let Some(zero) = point.checked_sub(1) else {
                        valid = false;
                        break;
                    };
                    let Ok(index) = u32::try_from(zero) else {
                        valid = false;
                        break;
                    };
                    indices[slot] = index;
                }
                if valid {
                    cubic_triangles.push(indices);
                }
            }
        } else {
            let pnindex = face_point_index(params.get(5))?;
            let strips = if complex {
                Some(tessellated_rows(params.get(6))?)
            } else {
                None
            };
            let fans = if complex {
                Some(tessellated_rows(params.get(7))?)
            } else {
                None
            };
            let rows = if complex {
                None
            } else {
                Some(tessellated_rows(params.get(6))?)
            };
            self.resolve(coordinates);
            let Some(coordinates_record) = self
                .file
                .coordinates_lists
                .iter()
                .find(|list| list.id == coordinates)
            else {
                return Err(Skip::Bad("tessellated face without coordinates"));
            };
            let points = &coordinates_record.points;
            if pnindex.iter().any(|&point| point >= points.len()) {
                return Err(Skip::Bad("tessellated point index"));
            }
            let node_count = if pnindex.is_empty() {
                points.len()
            } else {
                pnindex.len()
            };
            normals = tessellated_normals(params.get(3), node_count);
            point_index = pnindex
                .iter()
                .map(|&point| {
                    u32::try_from(point).map_err(|_| Skip::Bad("tessellated point index"))
                })
                .collect::<Result<Vec<u32>, _>>()?;
            let track_nodes = !point_index.is_empty();
            let mut push_triangle = |corners: [usize; 3]| -> Result<(), Skip> {
                let mut resolved = [0u32; 3];
                let mut nodes = [0u32; 3];
                for (slot, corner) in corners.iter().enumerate() {
                    let node = corner
                        .checked_sub(1)
                        .ok_or(Skip::Bad("tessellated corner index"))?;
                    let point = resolve_tessellated_corner(&pnindex, node_count, *corner)
                        .ok_or(Skip::Bad("tessellated corner index"))?;
                    nodes[slot] =
                        u32::try_from(node).map_err(|_| Skip::Bad("tessellated corner index"))?;
                    resolved[slot] =
                        u32::try_from(point).map_err(|_| Skip::Bad("tessellated point index"))?;
                }
                if resolved[0] == resolved[1]
                    || resolved[1] == resolved[2]
                    || resolved[0] == resolved[2]
                {
                    return Ok(());
                }
                let a = points[resolved[0] as usize];
                let b = points[resolved[1] as usize];
                let c = points[resolved[2] as usize];
                if tessellated_triangle_is_degenerate(a, b, c) {
                    return Ok(());
                }
                triangles.push(resolved);
                if track_nodes {
                    node_triangles.push(nodes);
                }
                Ok(())
            };
            if complex {
                let to_nodes = |rows: &[Vec<usize>]| -> Result<Vec<Vec<u32>>, Skip> {
                    let mut out = Vec::with_capacity(rows.len());
                    for row in rows {
                        let mut converted = Vec::with_capacity(row.len());
                        for &corner in row {
                            let zero = corner
                                .checked_sub(1)
                                .ok_or(Skip::Bad("tessellated corner index"))?;
                            converted.push(
                                u32::try_from(zero)
                                    .map_err(|_| Skip::Bad("tessellated corner index"))?,
                            );
                        }
                        out.push(converted);
                    }
                    Ok(out)
                };
                let strips = strips.unwrap_or_default();
                let fans = fans.unwrap_or_default();
                strips_raw = to_nodes(&strips)?;
                fans_raw = to_nodes(&fans)?;
                for strip in strips {
                    for triangle in triangle_strip_indices(&strip) {
                        push_triangle(triangle)?;
                    }
                }
                for fan in fans {
                    for k in 2..fan.len() {
                        push_triangle([fan[0], fan[k - 1], fan[k]])?;
                    }
                }
            } else {
                for row in rows.unwrap_or_default() {
                    if let [a, b, c] = row[..] {
                        push_triangle([a, b, c])?;
                    }
                }
            }
        }
        self.file.tessellated_faces.push(TessellatedFaceRecord {
            id,
            name: text_at(params, 0),
            coordinates,
            pnmax,
            triangles,
            cubic_triangles,
            normals,
            point_index,
            node_triangles,
            strips: strips_raw,
            fans: fans_raw,
            geometric_link,
        });

        Ok(())
    }

    fn record_tessellated_edge(
        &mut self,
        id: u64,
        params: &[Param],
        cubic: bool,
        connecting: bool,
    ) -> Result<(), Skip> {
        // (name, coordinates, geometric_link?, line_strip) or, for connecting
        // edges, plus (smooth, face1, face2, line_strip_face1, line_strip_face2).
        let coordinates = ref_id(params.get(1))?;
        let geometric_link = opt_ref(params.get(2))?;
        let line_strip = tessellated_index_list(params.get(3))?;
        let (smooth, face1, face2, line_strip_face1, line_strip_face2) = if connecting {
            (
                opt_logical(params.get(4)),
                opt_ref(params.get(5))?,
                opt_ref(params.get(6))?,
                tessellated_index_list(params.get(7))?,
                tessellated_index_list(params.get(8))?,
            )
        } else {
            (None, None, None, Vec::new(), Vec::new())
        };
        self.file.tessellated_edges.push(TessellatedEdgeRecord {
            id,
            name: text_at(params, 0),
            coordinates,
            geometric_link,
            line_strip,
            cubic,
            smooth,
            face1,
            face2,
            line_strip_face1,
            line_strip_face2,
        });

        Ok(())
    }

    fn record_tessellated_wire(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        // (name, items, geometric_model_link?)
        let mut items = Vec::new();
        if let Some(Param::List(members)) = params.get(1) {
            for member in members {
                if let Param::Reference(id) = member {
                    items.push(*id);
                }
            }
        }
        let geometric_model_link = opt_ref(params.get(2))?;
        self.file.tessellated_wires.push(TessellatedWireRecord {
            id,
            name: text_at(params, 0),
            items,
            geometric_model_link,
        });

        Ok(())
    }

    fn record_tessellated_point_set(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        // (name, coordinates, point_list)
        let coordinates = ref_id(params.get(1))?;
        let point_list = tessellated_index_list(params.get(2))?;
        self.file
            .tessellated_point_sets
            .push(TessellatedPointSetRecord {
                id,
                name: text_at(params, 0),
                coordinates,
                point_list,
            });

        Ok(())
    }

    fn record_tessellated_vertex(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        // (name, coordinates, topological_link?, point_index)
        let coordinates = ref_id(params.get(1))?;
        let topological_link = opt_ref(params.get(2))?;
        let raw = params
            .get(3)
            .and_then(number_of)
            .ok_or(Skip::Bad("tessellated vertex point index"))?;
        if !raw.is_finite() || raw < 1.0 || raw.fract().abs() > 1e-9 {
            return Err(Skip::Bad("tessellated vertex point index"));
        }
        let point_index = u32::try_from(raw as i64 - 1)
            .map_err(|_| Skip::Bad("tessellated vertex point index"))?;
        self.file
            .tessellated_vertices
            .push(TessellatedVertexRecord {
                id,
                name: text_at(params, 0),
                coordinates,
                topological_link,
                point_index,
            });

        Ok(())
    }

    fn record_tessellated_accuracy_representation(
        &mut self,
        id: u64,
        params: &[Param],
    ) -> Result<(), Skip> {
        // (name, items, context_of_items, tessellation_accuracy_parameters)
        let Some(Param::List(values)) = params.get(3) else {
            return Err(Skip::Bad("tessellated accuracy parameters"));
        };
        let mut parameters = Vec::with_capacity(values.len());
        for value in values {
            parameters.push(number_of(value).ok_or(Skip::Bad("tessellated accuracy parameter"))?);
        }
        if parameters.iter().any(|value| !value.is_finite()) {
            return Err(Skip::Bad("tessellated accuracy parameter"));
        }
        self.file.tessellated_accuracy_representations.push(
            TessellatedAccuracyRepresentationRecord {
                id,
                name: string_at(params, 0),
                items: references_at(params, 1),
                context: opt_ref(params.get(2))?,
                parameters,
            },
        );

        Ok(())
    }

    fn record_triangulated_surface_set(
        &mut self,
        id: u64,
        params: &[Param],
        complex: bool,
    ) -> Result<(), Skip> {
        // Simple: (name, coordinates, pnmax, normals, pnindex, triangles).
        // Complex: (name, coordinates, pnmax, normals, pnindex,
        //           triangle_strips, triangle_fans).
        let coordinates = ref_id(params.get(1))?;
        let pnmax = match params.get(2) {
            Some(Param::Int(value)) if *value >= 0 => *value as u64,
            _ => return Err(Skip::Bad("pnmax is not an integer")),
        };
        let normals = match params.get(3) {
            Some(Param::List(vectors)) => {
                let mut out = Vec::with_capacity(vectors.len());
                for vector in vectors {
                    if let Param::List(axis) = vector {
                        let mut xyz = [0.0f64; 3];
                        for (slot, axis) in xyz.iter_mut().zip(axis) {
                            *slot = number_of(axis).ok_or(Skip::Bad("normals component"))?;
                        }
                        out.push(xyz);
                    }
                }
                out
            }
            _ => Vec::new(),
        };
        let pnindex = tessellated_index_list(params.get(4))?;
        let mut triangles = Vec::new();
        let mut strips = Vec::new();
        let mut fans = Vec::new();
        if complex {
            let to_indices = |rows: Vec<Vec<usize>>| -> Result<Vec<Vec<u32>>, Skip> {
                rows.into_iter()
                    .map(|row| {
                        row.into_iter()
                            .map(|index| {
                                u32::try_from(
                                    index
                                        .checked_sub(1)
                                        .ok_or(Skip::Bad("triangle strip index"))?,
                                )
                                .map_err(|_| Skip::Bad("triangle strip index"))
                            })
                            .collect()
                    })
                    .collect()
            };
            strips = to_indices(tessellated_rows(params.get(5))?)?;
            fans = to_indices(tessellated_rows(params.get(6))?)?;
        } else {
            for row in tessellated_rows(params.get(5))? {
                if let [a, b, c] = row[..] {
                    let corner = |value: usize, reason: &'static str| -> Result<u32, Skip> {
                        u32::try_from(value.checked_sub(1).ok_or(Skip::Bad(reason))?)
                            .map_err(|_| Skip::Bad(reason))
                    };
                    triangles.push([
                        corner(a, "triangle index")?,
                        corner(b, "triangle index")?,
                        corner(c, "triangle index")?,
                    ]);
                }
            }
        }
        self.file
            .triangulated_surface_sets
            .push(TriangulatedSurfaceSetRecord {
                id,
                name: string_at(params, 0),
                complex,
                coordinates,
                pnmax,
                pnindex,
                normals,
                triangles,
                strips,
                fans,
            });

        Ok(())
    }

    fn record_subtopology(
        &mut self,
        id: u64,
        params: &[Param],
        kind: TopologyRef,
    ) -> Result<(), Skip> {
        // (name, parent reference); seam_edge carries its pcurve and
        // oriented_path its orientation flag.
        let parent = ref_id(params.get(1))?;
        match kind {
            TopologyRef::Subedge => self.file.subedges.push(SubedgeRecord {
                id,
                parent_edge: parent,
            }),
            TopologyRef::Subface => self.file.subfaces.push(SubfaceRecord {
                id,
                parent_face: parent,
            }),
            TopologyRef::SeamEdge => {
                let pcurve = ref_id(params.get(3))?;
                self.file.seam_edges.push(SeamEdgeRecord {
                    id,
                    edge_element: parent,
                    pcurve,
                });
            }
            TopologyRef::OrientedPath => {
                let orientation = opt_logical(params.get(2));
                self.file.oriented_paths.push(OrientedPathRecord {
                    id,
                    path_element: parent,
                    orientation,
                });
            }
        }

        Ok(())
    }

    fn record_csg_primitive(
        &mut self,
        id: u64,
        params: &[Param],
        kind: CsgPrimitiveKind,
    ) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let scale = self.units.length_to_mm;
        let height_mm = arg_num(params, 2)? * scale;
        let radius_mm = arg_num(params, 3)? * scale;
        let shape = match kind {
            CsgPrimitiveKind::RightCircularCylinder => {
                if !height_mm.is_finite() || !radius_mm.is_finite() {
                    return Err(Skip::Bad("csg primitive values are not finite"));
                }
                CsgPrimitiveShape::RightCircularCylinder {
                    height_mm,
                    radius_mm,
                }
            }
            CsgPrimitiveKind::RightCircularCone => {
                let semi_angle_rad = arg_num(params, 4)? * self.units.angle_to_rad;
                if !height_mm.is_finite() || !radius_mm.is_finite() || !semi_angle_rad.is_finite() {
                    return Err(Skip::Bad("csg primitive values are not finite"));
                }
                CsgPrimitiveShape::RightCircularCone {
                    height_mm,
                    radius_mm,
                    semi_angle_rad,
                }
            }
            _ => return Err(Skip::Bad("csg primitive kind mismatch")),
        };
        self.push_csg_primitive(
            id,
            text_at(params, 0),
            CsgPrimitivePlacement::Axis1(position),
            shape,
        )
    }

    fn record_csg_sphere(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let radius_mm = arg_num(params, 1)? * self.units.length_to_mm;
        let centre = ref_id(params.get(2))?;
        if !radius_mm.is_finite() {
            return Err(Skip::Bad("csg primitive values are not finite"));
        }
        self.push_csg_primitive(
            id,
            text_at(params, 0),
            CsgPrimitivePlacement::Point(centre),
            CsgPrimitiveShape::Sphere { radius_mm },
        )
    }

    fn record_csg_block(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let scale = self.units.length_to_mm;
        let x_mm = arg_num(params, 2)? * scale;
        let y_mm = arg_num(params, 3)? * scale;
        let z_mm = arg_num(params, 4)? * scale;
        if !x_mm.is_finite() || !y_mm.is_finite() || !z_mm.is_finite() {
            return Err(Skip::Bad("csg primitive values are not finite"));
        }
        self.push_csg_primitive(
            id,
            text_at(params, 0),
            CsgPrimitivePlacement::Axis2(position),
            CsgPrimitiveShape::Block { x_mm, y_mm, z_mm },
        )
    }

    fn record_csg_wedge(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let scale = self.units.length_to_mm;
        let x_mm = arg_num(params, 2)? * scale;
        let y_mm = arg_num(params, 3)? * scale;
        let z_mm = arg_num(params, 4)? * scale;
        let ltx_mm = arg_num(params, 5)? * scale;
        if !x_mm.is_finite() || !y_mm.is_finite() || !z_mm.is_finite() || !ltx_mm.is_finite() {
            return Err(Skip::Bad("csg primitive values are not finite"));
        }
        self.push_csg_primitive(
            id,
            text_at(params, 0),
            CsgPrimitivePlacement::Axis2(position),
            CsgPrimitiveShape::RightAngularWedge {
                x_mm,
                y_mm,
                z_mm,
                ltx_mm,
            },
        )
    }

    fn record_csg_rectangular_pyramid(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let scale = self.units.length_to_mm;
        let x_mm = arg_num(params, 2)? * scale;
        let y_mm = arg_num(params, 3)? * scale;
        let height_mm = arg_num(params, 4)? * scale;
        if !x_mm.is_finite() || !y_mm.is_finite() || !height_mm.is_finite() {
            return Err(Skip::Bad("csg primitive values are not finite"));
        }
        self.push_csg_primitive(
            id,
            text_at(params, 0),
            CsgPrimitivePlacement::Axis2(position),
            CsgPrimitiveShape::RectangularPyramid {
                x_mm,
                y_mm,
                height_mm,
            },
        )
    }

    fn record_csg_faceted_primitive(
        &mut self,
        id: u64,
        params: &[Param],
        expected: usize,
        kind: CsgPrimitiveKind,
    ) -> Result<(), Skip> {
        let items = list(params.get(1))?;
        if items.len() != expected {
            return Err(Skip::Bad("faceted primitive point count"));
        }
        let mut points_mm = Vec::with_capacity(expected);
        for item in items {
            let point_id = ref_id(Some(item))?;
            match self.point_of(point_id)? {
                MappedPoint::P3(point) => points_mm.push(point),
                MappedPoint::P2(_) => {
                    return Err(Skip::Bad("faceted primitive point is not 3D"));
                }
            }
        }
        let shape = match kind {
            CsgPrimitiveKind::Tetrahedron => CsgPrimitiveShape::Tetrahedron { points_mm },
            CsgPrimitiveKind::ConvexHexahedron => CsgPrimitiveShape::ConvexHexahedron { points_mm },
            _ => return Err(Skip::Bad("faceted primitive kind mismatch")),
        };
        self.push_csg_primitive(id, text_at(params, 0), CsgPrimitivePlacement::World, shape)
    }

    fn record_csg_torus(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let scale = self.units.length_to_mm;
        let major_radius_mm = arg_num(params, 2)? * scale;
        let minor_radius_mm = arg_num(params, 3)? * scale;
        if !major_radius_mm.is_finite() || !minor_radius_mm.is_finite() {
            return Err(Skip::Bad("csg primitive values are not finite"));
        }
        self.push_csg_primitive(
            id,
            text_at(params, 0),
            CsgPrimitivePlacement::Axis1(position),
            CsgPrimitiveShape::Torus {
                major_radius_mm,
                minor_radius_mm,
            },
        )
    }

    fn record_csg_ellipsoid(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let scale = self.units.length_to_mm;
        let semi_axis_1_mm = arg_num(params, 2)? * scale;
        let semi_axis_2_mm = arg_num(params, 3)? * scale;
        let semi_axis_3_mm = arg_num(params, 4)? * scale;
        if !semi_axis_1_mm.is_finite() || !semi_axis_2_mm.is_finite() || !semi_axis_3_mm.is_finite()
        {
            return Err(Skip::Bad("csg primitive values are not finite"));
        }
        self.push_csg_primitive(
            id,
            text_at(params, 0),
            CsgPrimitivePlacement::Axis2(position),
            CsgPrimitiveShape::Ellipsoid {
                semi_axis_1_mm,
                semi_axis_2_mm,
                semi_axis_3_mm,
            },
        )
    }

    fn record_csg_eccentric_cone(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let scale = self.units.length_to_mm;
        let semi_axis_1_mm = arg_num(params, 2)? * scale;
        let semi_axis_2_mm = arg_num(params, 3)? * scale;
        let height_mm = arg_num(params, 4)? * scale;
        let x_offset_mm = arg_num(params, 5)? * scale;
        let y_offset_mm = arg_num(params, 6)? * scale;
        let ratio = arg_num(params, 7)?;
        if !semi_axis_1_mm.is_finite()
            || !semi_axis_2_mm.is_finite()
            || !height_mm.is_finite()
            || !x_offset_mm.is_finite()
            || !y_offset_mm.is_finite()
            || !ratio.is_finite()
        {
            return Err(Skip::Bad("csg primitive values are not finite"));
        }
        self.push_csg_primitive(
            id,
            text_at(params, 0),
            CsgPrimitivePlacement::Axis2(position),
            CsgPrimitiveShape::EccentricCone {
                semi_axis_1_mm,
                semi_axis_2_mm,
                height_mm,
                x_offset_mm,
                y_offset_mm,
                ratio,
            },
        )
    }

    fn record_csg_half_space(
        &mut self,
        id: u64,
        params: &[Param],
        boxed: bool,
    ) -> Result<(), Skip> {
        let base_surface = ref_id(params.get(1))?;
        let agreement_flag = boolean(params.get(2))?;
        let enclosure = if boxed {
            let enclosure_id = ref_id(params.get(3))?;
            let entity = self
                .instances
                .get(&enclosure_id)
                .ok_or(Skip::Bad("boxed half-space enclosure"))?;
            if !entity.keyword.split('&').any(|group| group == "box_domain") {
                return Err(Skip::Bad("boxed half-space enclosure is not a box domain"));
            }
            let corner = ref_id(entity.params.first())?;
            let scale = self.units.length_to_mm;
            let x_mm = arg_num(&entity.params, 1)? * scale;
            let y_mm = arg_num(&entity.params, 2)? * scale;
            let z_mm = arg_num(&entity.params, 3)? * scale;
            if !x_mm.is_finite() || !y_mm.is_finite() || !z_mm.is_finite() {
                return Err(Skip::Bad(
                    "boxed half-space enclosure values are not finite",
                ));
            }
            Some(CsgBoxDomain {
                id: enclosure_id,
                corner,
                x_mm,
                y_mm,
                z_mm,
            })
        } else {
            None
        };
        self.push_csg_primitive(
            id,
            text_at(params, 0),
            CsgPrimitivePlacement::Surface(base_surface),
            CsgPrimitiveShape::HalfSpace {
                agreement_flag,
                enclosure,
            },
        )
    }

    fn push_csg_primitive(
        &mut self,
        id: u64,
        name: Option<String>,
        placement: CsgPrimitivePlacement,
        shape: CsgPrimitiveShape,
    ) -> Result<(), Skip> {
        self.file.csg_primitives.push(CsgPrimitiveRecord {
            id,
            name,
            placement,
            shape,
        });

        Ok(())
    }

    fn record_boolean_result(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let operator = match params.get(1) {
            Some(Param::Enumeration(token)) => match token.to_ascii_uppercase().as_str() {
                "UNION" => BooleanOperator::Union,
                "INTERSECTION" => BooleanOperator::Intersection,
                "DIFFERENCE" => BooleanOperator::Difference,
                _ => return Err(Skip::Bad("boolean operator is not recognized")),
            },
            _ => return Err(Skip::Bad("boolean operator is not an enumeration")),
        };
        let first = operand_ref(params.get(2))?;
        let second = operand_ref(params.get(3))?;
        self.file.boolean_results.push(BooleanResultRecord {
            id,
            name: text_at(params, 0),
            operator,
            first_operand: first,
            second_operand: second,
        });

        Ok(())
    }

    fn record_circular_closed_profile(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let of_shape = ref_id(params.get(2))?;
        let product_definitional = boolean(params.get(3))?;
        self.file
            .circular_closed_profiles
            .push(CircularClosedProfileRecord {
                id,
                name: text_at(params, 0),
                description: text_at(params, 1),
                of_shape,
                product_definitional,
            });

        Ok(())
    }

    fn record_connected_edge_set(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let edges = reference_list(params.get(1))?;
        self.file.connected_edge_sets.push(ConnectedEdgeSetRecord {
            id,
            name: text_at(params, 0),
            edges,
        });

        Ok(())
    }

    fn record_edge_based_wireframe_model(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let boundaries = reference_list(params.get(1))?;
        self.file
            .edge_based_wireframe_models
            .push(EdgeBasedWireframeModelRecord {
                id,
                name: text_at(params, 0),
                boundaries,
            });

        Ok(())
    }

    fn record_wire_shell(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let loops = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        self.file.wire_shells.push(WireShellRecord {
            id,
            name: text_at(params, 0),
            loops,
        });

        Ok(())
    }

    fn record_vertex_shell(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let vertex_loop = ref_id(params.get(1))?;
        self.file.vertex_shells.push(VertexShellRecord {
            id,
            name: text_at(params, 0),
            vertex_loop,
        });

        Ok(())
    }

    fn record_shell_based_wireframe_model(
        &mut self,
        id: u64,
        params: &[Param],
    ) -> Result<(), Skip> {
        let boundaries = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        self.file
            .shell_based_wireframe_models
            .push(ShellBasedWireframeModelRecord {
                id,
                name: text_at(params, 0),
                boundaries,
            });

        Ok(())
    }

    fn record_wireframe_representation(
        &mut self,
        id: u64,
        params: &[Param],
        kind: WireframeRepresentationKind,
    ) -> Result<(), Skip> {
        let items = reference_list(params.get(1))?;
        let context = opt_ref(params.get(2))?;
        self.file
            .wireframe_representations
            .push(WireframeRepresentationRecord {
                id,
                name: text_at(params, 0),
                kind,
                items,
                context,
            });

        Ok(())
    }

    fn map_point(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let point = cartesian_point_from_params(params, self.units.length_to_mm)?;
        self.file.model.points.insert(id, point);
        Ok(())
    }

    /// Maps the derived cartesian point subtypes (`CYLINDRICAL_POINT`,
    /// `SPHERICAL_POINT`, `POLAR_POINT`) from their polar coordinates.
    fn map_derived_point(&mut self, id: u64, params: &[Param], keyword: &str) -> Result<(), Skip> {
        use ocad_math::deterministic::{cos, sin};
        let length = self.units.length_to_mm;
        let angle = self.units.angle_to_rad;
        let raw_r = arg_num(params, 1)?;
        let raw_theta = arg_num(params, 2)?;
        if !raw_r.is_finite() || !raw_theta.is_finite() || raw_r < 0.0 {
            return Err(Skip::Bad("invalid derived point coordinates"));
        }
        let point = match keyword {
            "cylindrical_point" => {
                let raw_z = arg_num(params, 3)?;
                if !raw_z.is_finite() {
                    return Err(Skip::Bad("invalid cylindrical point height"));
                }
                let theta = raw_theta * angle;
                let r = raw_r * length;
                MappedPoint::P3(Point3::new(r * cos(theta), r * sin(theta), raw_z * length))
            }
            "spherical_point" => {
                let raw_phi = arg_num(params, 3)?;
                if !raw_phi.is_finite() {
                    return Err(Skip::Bad("invalid spherical point azimuth"));
                }
                let theta = raw_theta * angle;
                let phi = raw_phi * angle;
                let r = raw_r * length;
                let sin_theta = sin(theta);
                MappedPoint::P3(Point3::new(
                    r * sin_theta * cos(phi),
                    r * sin_theta * sin(phi),
                    r * cos(theta),
                ))
            }
            "polar_point" => {
                // A 2D point stays in the raw parameter space, like a
                // 2D cartesian point.
                let theta = raw_theta * angle;
                MappedPoint::P2(Point2::new(raw_r * cos(theta), raw_r * sin(theta)))
            }
            _ => return Err(Skip::Bad("unknown derived point type")),
        };
        self.file.model.points.insert(id, point);
        Ok(())
    }

    fn replica_axis_2d(&mut self, slot: Option<&Param>) -> Result<Option<Vector2<f64>>, Skip> {
        match slot {
            None | Some(Param::Unset) | Some(Param::Derived) => Ok(None),
            Some(Param::Reference(id)) => match self.resolved_direction(*id) {
                Some(MappedDirection::D2(direction)) => Ok(Some(direction)),
                _ => Err(Skip::Bad("unresolved 2D replica operator axis")),
            },
            _ => Err(Skip::Bad("invalid 2D replica operator axis")),
        }
    }

    fn replica_transform_2d(&mut self, operator_id: u64) -> Result<Similarity2, Skip> {
        let Some(operator) = self.instances.get(&operator_id).cloned() else {
            return Err(Skip::Bad("missing 2D point replica transformation"));
        };
        if !operator
            .keyword
            .split('&')
            .any(|group| group.eq_ignore_ascii_case("cartesian_transformation_operator_2d"))
        {
            return Err(Skip::Bad(
                "point replica transformation is not a 2D operator",
            ));
        }
        let attrs = crate::assembly::operator_attributes(&operator, &self.file, 2)
            .ok_or(Skip::Bad("invalid 2D operator attributes"))?;
        let axis1 = self.replica_axis_2d(attrs.axis1.as_ref())?;
        let axis2 = self.replica_axis_2d(attrs.axis2.as_ref())?;
        let origin_id = match attrs.origin.as_ref() {
            Some(Param::Reference(id)) => *id,
            _ => return Err(Skip::Bad("unresolved 2D operator origin")),
        };
        let origin = match self.point_of(origin_id)? {
            MappedPoint::P2(point) => point,
            MappedPoint::P3(_) => return Err(Skip::Bad("2D operator origin is not 2D")),
        };
        let scale = operator_scale(&attrs, "invalid 2D operator scale")?;
        let axes = crate::assembly::operator_axes_2d(axis1, axis2).map_err(Skip::Bad)?;
        Ok(Similarity2 {
            rotation: Matrix2::from_columns(&axes),
            scale,
            translation: origin.coords,
        })
    }

    fn map_point_replica(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let parent_id = ref_id(params.get(1))?;
        let operator_id = ref_id(params.get(2))?;
        let parent = self.point_of(parent_id)?;
        let point = match parent {
            MappedPoint::P3(point) => {
                let transform = self.replica_transform(operator_id)?;
                MappedPoint::P3(transform.apply_point(point))
            }
            MappedPoint::P2(point) => {
                let transform = self.replica_transform_2d(operator_id)?;
                MappedPoint::P2(Point2::from(
                    transform.translation + transform.rotation * (point.coords * transform.scale),
                ))
            }
        };
        self.file.model.points.insert(id, point);
        Ok(())
    }

    /// Maps a STEP curve parameter into the mapped curve's parameterization.
    fn kernel_surface_of(&mut self, id: u64, depth: usize) -> Result<ocad_brep::Surface, Skip> {
        if depth > 16 {
            return Err(Skip::Bad("surface nesting is too deep"));
        }
        let surface = self.surface_of(id)?;
        Ok(match surface {
            MappedSurface::Plane(surface) => ocad_brep::Surface::Plane(surface),
            MappedSurface::Cylinder(surface) => ocad_brep::Surface::Cylinder(surface),
            MappedSurface::Cone(surface) => ocad_brep::Surface::Cone(surface),
            MappedSurface::Sphere(surface) => ocad_brep::Surface::Sphere(surface),
            MappedSurface::Torus(surface) => ocad_brep::Surface::Torus(surface),
            MappedSurface::Spline(surface) => ocad_brep::Surface::Spline(surface),
            MappedSurface::Revolution { basis, axis } => {
                let mapped = self.mapped_curve_of(basis)?;
                let curve = crate::brep::mapped_curve_to_curve3(&mapped)
                    .ok_or(Skip::Bad("surface basis curve did not map"))?;
                let surface = ocad_brep::RevolutionSurface::try_new(curve, axis.origin, axis.dir)
                    .map_err(|_| Skip::Bad("revolution surface did not validate"))?;
                ocad_brep::Surface::Revolution(surface)
            }
            MappedSurface::Extrusion {
                basis, direction, ..
            } => {
                let mapped = self.mapped_curve_of(basis)?;
                let curve = crate::brep::mapped_curve_to_curve3(&mapped)
                    .ok_or(Skip::Bad("surface basis curve did not map"))?;
                let surface = ocad_brep::ExtrusionSurface::try_new(curve, direction)
                    .map_err(|_| Skip::Bad("extrusion surface did not validate"))?;
                ocad_brep::Surface::Extrusion(surface)
            }
            MappedSurface::Offset { basis, distance } => {
                let basis = self.kernel_surface_of(basis, depth + 1)?;
                ocad_brep::Surface::Offset(Box::new(ocad_brep::OffsetSurface { basis, distance }))
            }
        })
    }

    fn live_curve(&self, id: u64) -> Option<MappedCurve> {
        self.file.model.curve(id).cloned()
    }

    fn live_surface(&self, id: u64) -> Option<MappedSurface> {
        self.file.model.surface(id).cloned()
    }

    fn live_surface_parameter_transform(
        &self,
        surface: &MappedSurface,
        depth: usize,
    ) -> (f64, f64, f64, f64) {
        let mut curve_of = |id: u64| self.live_curve(id);
        let mut surface_of = |id: u64| self.live_surface(id);
        surface_parameter_transform_with(
            surface,
            &self.units,
            &self.file.model.curve_shifts,
            depth,
            &mut curve_of,
            &mut surface_of,
        )
    }

    fn live_surface_reflected_transform(
        &self,
        surface: &MappedSurface,
        transform: (f64, f64, f64, f64),
        reverse_u: bool,
        reverse_v: bool,
        depth: usize,
    ) -> (f64, f64, f64, f64) {
        let mut curve_of = |id: u64| self.live_curve(id);
        let mut surface_of = |id: u64| self.live_surface(id);
        surface_parameter_transform_reflected_with(
            surface,
            transform,
            reverse_u,
            reverse_v,
            depth,
            &mut curve_of,
            &mut surface_of,
        )
    }

    fn live_surface_entity_transform(
        &self,
        id: u64,
        surface: &MappedSurface,
        depth: usize,
    ) -> (f64, f64, f64, f64) {
        if let Some(transform) = self.file.model.surface_transform(id) {
            return transform;
        }
        self.live_surface_parameter_transform(surface, depth)
    }

    fn live_surface_periodicities(&self, surface: &MappedSurface, depth: usize) -> (bool, bool) {
        let mut curve_of = |id: u64| self.live_curve(id);
        let mut surface_of = |id: u64| self.live_surface(id);
        mapped_surface_periodicities_with(surface, depth, &mut curve_of, &mut surface_of)
    }

    fn surface_step_parameters(
        &mut self,
        surface_id: u64,
        raw_u: f64,
        raw_v: f64,
        depth: usize,
    ) -> Result<(f64, f64), Skip> {
        if depth > 16 {
            return Err(Skip::Bad("surface parameter nesting is too deep"));
        }
        if !raw_u.is_finite() || !raw_v.is_finite() {
            return Err(Skip::Bad("non-finite surface point parameters"));
        }
        let surface = self.surface_of(surface_id)?;
        let (uf, us, vf, vs) = self.live_surface_entity_transform(surface_id, &surface, depth);
        Ok((us + uf * raw_u, vs + vf * raw_v))
    }

    fn evaluate_surface_step(
        &mut self,
        surface_id: u64,
        raw_u: f64,
        raw_v: f64,
    ) -> Result<Point3<f64>, Skip> {
        let (u, v) = self.surface_step_parameters(surface_id, raw_u, raw_v, 0)?;
        let surface = self.kernel_surface_of(surface_id, 0)?;
        surface
            .point(u, v)
            .map_err(|_| Skip::Bad("surface evaluation failed"))
    }

    fn map_point_on_curve(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let curve_id = ref_id(params.get(1))?;
        let raw = arg_num(params, 2)?;
        if !raw.is_finite() {
            return Err(Skip::Bad("non-finite point-on-curve parameter"));
        }
        self.resolve(curve_id);
        let point = if let Some(curve) = self.file.model.curve(curve_id).cloned() {
            let (factor, shift) = self.mapped_trim_factor(curve_id, &curve);
            let t = shift + factor * raw;
            let point = mapped_curve_point(&curve, t)
                .ok_or(Skip::Bad("point-on-curve evaluation failed"))?;
            MappedPoint::P3(point)
        } else if let Some(curve) = self.file.model.curve2d(curve_id).cloned() {
            let (factor, shift) = self.curve2_trim_factor(curve_id, &curve);
            let t = shift + factor * raw;
            MappedPoint::P2(curve.point(t))
        } else {
            return Err(Skip::Bad("point-on-curve basis is not a curve"));
        };
        self.file.model.points.insert(id, point);
        Ok(())
    }

    fn map_point_on_surface(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let surface_id = ref_id(params.get(1))?;
        let raw_u = arg_num(params, 2)?;
        let raw_v = arg_num(params, 3)?;
        let point = self.evaluate_surface_step(surface_id, raw_u, raw_v)?;
        self.file.model.points.insert(id, MappedPoint::P3(point));
        Ok(())
    }

    fn representation_curve2(&mut self, representation: u64) -> Result<Curve2, Skip> {
        self.resolve(representation);
        let record = self
            .file
            .definitional_representations
            .iter()
            .find(|record| record.id == representation)
            .cloned()
            .ok_or(Skip::Bad("degenerate pcurve representation did not map"))?;
        let item = record
            .items
            .first()
            .copied()
            .ok_or(Skip::Bad("degenerate pcurve representation has no curve"))?;
        self.resolve(item);
        self.file
            .model
            .curve2d(item)
            .cloned()
            .ok_or(Skip::Bad("degenerate pcurve item is not a 2D curve"))
    }

    fn map_degenerate_pcurve(
        &mut self,
        id: u64,
        params: &[Param],
        evaluated: bool,
    ) -> Result<(), Skip> {
        let basis_surface = ref_id(params.get(1))?;
        let representation = ref_id(params.get(2))?;
        self.resolve(basis_surface);
        let _ = self.surface_of(basis_surface)?;
        let equivalent_point = if evaluated {
            Some(ref_id(params.get(3))?)
        } else {
            None
        };
        let point = if let Some(equivalent) = equivalent_point {
            match self.point_of(equivalent)? {
                MappedPoint::P3(point) => point,
                MappedPoint::P2(_) => {
                    return Err(Skip::Bad("degenerate pcurve equivalent point is not 3D"));
                }
            }
        } else {
            let curve = self.representation_curve2(representation)?;
            let (lo, hi) = curve.domain();
            let t = if lo.is_finite() {
                lo
            } else if hi.is_finite() {
                hi
            } else {
                0.0
            };
            let uv = curve.point(t);
            self.evaluate_surface_step(basis_surface, uv.x, uv.y)?
        };
        self.file.degenerate_pcurves.push(DegeneratePcurveRecord {
            id,
            basis_surface,
            representation,
            equivalent_point,
            evaluated,
        });
        self.file.model.points.insert(id, MappedPoint::P3(point));
        Ok(())
    }

    fn map_direction(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let direction = direction_from_params(params)?;
        self.file.model.directions.insert(id, direction);
        Ok(())
    }

    fn map_vector(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let orientation = ref_id(params.get(1))?;
        let magnitude = arg_num(params, 2)?;
        if !magnitude.is_finite() || magnitude < 0.0 {
            return Err(Skip::Bad("negative vector magnitude"));
        }
        let direction = self
            .resolved_direction(orientation)
            .ok_or(Skip::UnsupportedGeometry)?;
        // Only 3D vector magnitudes are lengths; 2D vectors live in a
        // surface's parameter space and keep their file values.
        let magnitude = match direction {
            MappedDirection::D3(_) => {
                let scaled = magnitude * self.units.length_to_mm;
                if !scaled.is_finite() {
                    return Err(Skip::Bad("non-finite vector magnitude"));
                }
                scaled
            }
            MappedDirection::D2(_) => magnitude,
        };
        self.file.model.vectors.insert(
            id,
            MappedVector {
                orientation: direction,
                magnitude,
            },
        );
        Ok(())
    }

    fn map_frame(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let location = ref_id(params.get(1))?;
        let axis = opt_ref(params.get(2))?;
        let ref_dir = opt_ref(params.get(3))?;
        let MappedPoint::P3(origin) = self.point_of(location)? else {
            return Err(Skip::Bad("placement location is not a 3D point"));
        };
        let mut z = Vector3::new(0.0, 0.0, 1.0);
        if let Some(axis) = axis {
            let d = self.direction_of(axis)?;
            let MappedDirection::D3(d3) = d else {
                return Err(Skip::Bad("placement axis is not a 3D direction"));
            };
            z = d3;
        }
        let x_hint = match ref_dir {
            Some(r) => {
                let d = self.direction_of(r)?;
                let MappedDirection::D3(d3) = d else {
                    return Err(Skip::Bad("placement ref direction is not 3D"));
                };
                Some(d3)
            }
            None => None,
        };
        let frame = AxisFrame::try_new(origin, z, x_hint)
            .map_err(|_| Skip::Bad("placement frame did not validate"))?;
        self.file.model.frames.insert(id, frame);
        Ok(())
    }

    fn map_frame2(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let location = ref_id(params.get(1))?;
        let ref_dir = opt_ref(params.get(2))?;
        let MappedPoint::P2(origin) = self.point_of(location)? else {
            return Err(Skip::Bad("2D placement location is not a 2D point"));
        };
        // The reference falls back to the +x direction when the ref
        // direction is absent or not a 2D direction.
        let x_hint = match ref_dir {
            Some(r) => match self.resolved_direction(r) {
                Some(MappedDirection::D2(v)) => Some(v),
                _ => None,
            },
            None => None,
        };
        let frame = AxisFrame2::try_new(origin, x_hint)
            .map_err(|_| Skip::Bad("2D placement frame did not validate"))?;
        self.file.model.frames2d.insert(id, frame);
        Ok(())
    }

    fn map_axis1(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let location = ref_id(params.get(1))?;
        let axis = opt_ref(params.get(2))?;
        let MappedPoint::P3(origin) = self.point_of(location)? else {
            return Err(Skip::Bad("axis1 placement location is not a 3D point"));
        };
        let mut dir = Vector3::new(0.0, 0.0, 1.0);
        if let Some(axis) = axis {
            if let Some(MappedDirection::D3(v)) = self.resolved_direction(axis) {
                dir = v;
            }
        }
        self.file.model.axes1.insert(id, Axis1Frame { origin, dir });
        Ok(())
    }

    fn axis1_of(&mut self, id: u64) -> Result<Axis1Frame, Skip> {
        self.resolved(
            id,
            "referenced position is not an axis1 placement",
            |model| model.axis1(id).copied(),
        )
    }

    /// Resolves a referenced 3D curve entity, cloning the mapped curve.
    fn mapped_curve_of(&mut self, id: u64) -> Result<MappedCurve, Skip> {
        self.resolved(id, "referenced entity is not a 3D curve", |model| {
            model.curve(id).cloned()
        })
    }

    /// Resolves a placement entity that may be either 2D or 3D.
    fn placement_of(&mut self, id: u64) -> Result<Placement, Skip> {
        self.resolved(id, "referenced position is not a placement", |model| {
            if let Some(frame) = model.frame(id) {
                Some(Placement::Frame3(*frame))
            } else {
                model.frame2d(id).map(|frame| Placement::Frame2(*frame))
            }
        })
    }

    fn map_line(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let pnt = ref_id(params.get(1))?;
        let dir = ref_id(params.get(2))?;
        match self.point_of(pnt)? {
            MappedPoint::P2(origin) => {
                let vector = self.vector_of(dir)?;
                let MappedDirection::D2(direction) = vector.orientation else {
                    return Err(Skip::Bad("2D line direction vector is not 2D"));
                };
                if vector.magnitude < 1e-12 {
                    return Err(Skip::Bad("line direction vector has zero magnitude"));
                }
                // A non-unit vector magnitude scales the parameter: p(t)
                // walks origin + unit_dir * magnitude * t, like the 3D
                // branch. The arc-length line carrier cannot hold that, so
                // such a line becomes its degree-1 segment over the unit
                // range (the same shape scale_pcurve builds for lines).
                if (vector.magnitude - 1.0).abs() <= 1e-12 {
                    let line = Line2::try_new(origin, direction)
                        .map_err(|_| Skip::Bad("2D line did not validate"))?;
                    self.file.model.curves2d.insert(id, Curve2::Line(line));
                    return Ok(());
                }
                let end = origin + direction * vector.magnitude;
                let controls = vec![
                    nalgebra::Vector4::new(origin.x, origin.y, 0.0, 1.0),
                    nalgebra::Vector4::new(end.x, end.y, 0.0, 1.0),
                ];
                let segment = BSplineCurve::try_new(1, vec![0.0, 0.0, 1.0, 1.0], controls)
                    .map_err(|_| Skip::Bad("2D line segment did not validate"))?;
                self.file.model.curves2d.insert(id, Curve2::Spline(segment));
                Ok(())
            }
            MappedPoint::P3(origin) => {
                let vector = self.vector_of(dir)?;
                let MappedDirection::D3(direction) = vector.orientation else {
                    return Err(Skip::Bad("3D line direction vector is not 3D"));
                };
                // A zero-magnitude vector still names a direction; keep it as
                // a collapsed line carrier so zero-length edges map.
                let line = Line3::try_new(origin, direction)
                    .map_err(|_| Skip::Bad("line did not validate"))?;
                self.file
                    .model
                    .curves
                    .insert(id, MappedCurve::Line(line, vector.magnitude));
                Ok(())
            }
        }
    }

    fn map_circle(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let raw_radius = arg_num(params, 2)?;
        match self.placement_of(position)? {
            Placement::Frame2(frame) => {
                let circle = Circle2::try_new(frame.origin, frame.x, Some(frame.y), raw_radius)
                    .map_err(|_| Skip::Bad("2D circle did not validate"))?;
                self.file.model.curves2d.insert(id, Curve2::Circle(circle));
            }
            Placement::Frame3(frame) => {
                let radius = raw_radius * self.units.length_to_mm;
                let circle = Circle3::try_new(frame.origin, frame.x, frame.y, radius)
                    .map_err(|_| Skip::Bad("circle did not validate"))?;
                self.file
                    .model
                    .curves
                    .insert(id, MappedCurve::Circle(circle));
            }
        }
        Ok(())
    }

    fn map_ellipse(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let raw_axis1 = arg_num(params, 2)?;
        let raw_axis2 = arg_num(params, 3)?;
        match self.placement_of(position)? {
            Placement::Frame2(frame) => {
                // The same in-plane -90 degree swap as the 3D branch keeps
                // the ellipse set while making semi-axis 2 the major axis.
                let (x_dir, y_dir, major, minor) = if raw_axis1 >= raw_axis2 {
                    (frame.x, frame.y, raw_axis1, raw_axis2)
                } else {
                    let x = -frame.y;
                    let y = frame.x;
                    (x, y, raw_axis2, raw_axis1)
                };
                let ellipse = Ellipse2::try_new(frame.origin, x_dir, Some(y_dir), major, minor)
                    .map_err(|_| Skip::Bad("2D ellipse did not validate"))?;
                if raw_axis1 < raw_axis2 {
                    self.file
                        .model
                        .curve_shifts
                        .insert(id, 0.5 * std::f64::consts::PI);
                }
                self.file
                    .model
                    .curves2d
                    .insert(id, Curve2::Ellipse(ellipse));
            }
            Placement::Frame3(frame) => {
                let axis1 = raw_axis1 * self.units.length_to_mm;
                let axis2 = raw_axis2 * self.units.length_to_mm;
                // The reference swaps the frame axes when the second semi-axis is
                // larger, making the first axis the major direction (its x becomes
                // the old -y and its y the old x, keeping the placement normal).
                let (x_dir, y_dir, major, minor) = if axis1 >= axis2 {
                    (frame.x, frame.y, axis1, axis2)
                } else {
                    let x = frame.x.cross(&frame.z);
                    let y = frame.z.cross(&x);
                    (x, y, axis2, axis1)
                };
                let ellipse = Ellipse3::try_new(frame.origin, x_dir, y_dir, major, minor)
                    .map_err(|_| Skip::Bad("ellipse did not validate"))?;
                if raw_axis1 < raw_axis2 {
                    self.file
                        .model
                        .curve_shifts
                        .insert(id, 0.5 * std::f64::consts::PI);
                }
                self.file
                    .model
                    .curves
                    .insert(id, MappedCurve::Ellipse(ellipse));
            }
        }
        Ok(())
    }

    /// A `PARABOLA(name, position, focal_dist)`: the placement origin is
    /// the vertex, the frame `x` the focal axis (the curve opens toward
    /// +x), the frame `z` the plane normal. The focal length carries the
    /// length unit in 3D; a 2D placement keeps the raw value (pcurve
    /// parameters stay in the surface's own space).
    fn map_parabola(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let raw_focal = arg_num(params, 2)?;
        if !(raw_focal.is_finite() && raw_focal > 0.0) {
            return Err(Skip::Bad("parabola focal distance is not positive"));
        }
        match self.placement_of(position)? {
            Placement::Frame2(frame) => {
                let parabola = Parabola2::try_new(frame.origin, frame.x, raw_focal)
                    .map_err(|_| Skip::Bad("2D parabola did not validate"))?;
                self.file
                    .model
                    .curves2d
                    .insert(id, Curve2::Parabola(parabola));
            }
            Placement::Frame3(frame) => {
                let focal = raw_focal * self.units.length_to_mm;
                let parabola = Parabola3::try_new_with_x(frame.origin, frame.z, frame.x, focal)
                    .map_err(|_| Skip::Bad("parabola did not validate"))?;
                self.file
                    .model
                    .curves
                    .insert(id, MappedCurve::Parabola(parabola));
            }
        }
        Ok(())
    }

    /// A `HYPERBOLA(name, position, semi_axis, semi_imag_axis)`: the
    /// placement origin is the center, the frame `x` the transverse axis,
    /// the frame `y` the conjugate axis; both semi axes carry the length
    /// unit in 3D and stay raw in 2D.
    fn map_hyperbola(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let raw_semi = arg_num(params, 2)?;
        let raw_imag = arg_num(params, 3)?;
        if !(raw_semi.is_finite() && raw_semi > 0.0) || !(raw_imag.is_finite() && raw_imag > 0.0) {
            return Err(Skip::Bad("hyperbola semi axes are not positive"));
        }
        match self.placement_of(position)? {
            Placement::Frame2(frame) => {
                let hyperbola =
                    Hyperbola2::try_new(frame.origin, frame.x, Some(frame.y), raw_semi, raw_imag)
                        .map_err(|_| Skip::Bad("2D hyperbola did not validate"))?;
                self.file
                    .model
                    .curves2d
                    .insert(id, Curve2::Hyperbola(hyperbola));
            }
            Placement::Frame3(frame) => {
                let semi = raw_semi * self.units.length_to_mm;
                let imag = raw_imag * self.units.length_to_mm;
                let hyperbola = Hyperbola3::try_new(frame.origin, frame.x, frame.y, semi, imag)
                    .map_err(|_| Skip::Bad("hyperbola did not validate"))?;
                self.file
                    .model
                    .curves
                    .insert(id, MappedCurve::Hyperbola(hyperbola));
            }
        }
        Ok(())
    }

    /// A complex instance combining `ORIENTED_SURFACE(orientation)` with one
    /// concrete surface subtype. The concrete group carries the geometry;
    /// the oriented group flips the parameterization normal when its
    /// orientation flag is false (the kernel surface keeps the basis, the
    /// reversal is carried by `flipped_surfaces` and applied to face senses
    /// and loose natural boundaries).
    fn map_oriented_surface(&mut self, id: u64, groups: &[&str]) -> Result<(), Skip> {
        let (orientation, params) = self.oriented_surface_parameters(id)?;
        let has = |name: &str| groups.contains(&name);
        if has("rectangular_trimmed_surface") {
            self.map_rectangular_trimmed_surface(id, &params)?;
        } else if has("plane") {
            self.map_plane(id, &params)?;
        } else if has("cylindrical_surface") {
            self.map_cylinder(id, &params)?;
        } else if has("conical_surface") {
            self.map_cone(id, &params)?;
        } else if has("spherical_surface") {
            self.map_sphere(id, &params)?;
        } else if has("degenerate_toroidal_surface") {
            self.map_degenerate_toroidal_surface(id, &params)?;
        } else if has("toroidal_surface") {
            self.map_torus(id, &params)?;
        } else if has("surface_of_revolution") {
            self.map_revolution(id, &params)?;
        } else if has("surface_of_linear_extrusion") {
            self.map_extrusion(id, &params)?;
        } else if has("offset_surface") {
            self.map_offset_surface(id, &params)?;
        } else if has("b_spline_surface_with_knots") {
            self.map_spline_surface(id, &params, has("rational_b_spline_surface"))?;
        } else if is_implicit_spline_surface(groups) {
            self.map_implicit_spline_surface_entity(id, &params, groups)?;
        } else if has("surface_replica") {
            self.map_surface_replica(id, &params)?;
        } else {
            return Err(Skip::Bad("oriented surface base is not recognized"));
        }
        if !orientation {
            if self.file.model.surface_flipped(id) {
                self.file.model.flipped_surfaces.remove(&id);
            } else {
                self.file.model.flipped_surfaces.insert(id);
            }
        }
        Ok(())
    }

    /// Reads an oriented-surface complex instance's boolean flag and
    /// rebuilds the base-surface parameter list in the simple-instance shape
    /// (`name` first, then the concrete groups' attributes in file order,
    /// excluding the oriented and representation_item groups).
    fn oriented_surface_parameters(&self, id: u64) -> Result<(bool, Vec<Param>), Skip> {
        let groups = self
            .file
            .complex_groups
            .get(&id)
            .ok_or(Skip::Bad("oriented surface groups missing"))?;
        let mut orientation = None;
        let mut name = Param::Str("".into());
        let mut base = Vec::new();
        for (group, params) in groups {
            if group.eq_ignore_ascii_case("oriented_surface") {
                orientation = Some(boolean(params.first())?);
            } else if group.eq_ignore_ascii_case("representation_item") {
                if let Some(first) = params.first() {
                    name = first.clone();
                }
            } else {
                base.extend(params.iter().cloned());
            }
        }
        let orientation = orientation.ok_or(Skip::Bad("oriented surface lacks orientation"))?;
        let mut params = Vec::with_capacity(base.len() + 1);
        params.push(name);
        params.extend(base);
        Ok((orientation, params))
    }

    fn map_plane(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let frame = self.frame_of(position)?;
        let plane = Plane::try_new(frame.origin, frame.x, frame.y)
            .map_err(|_| Skip::Bad("plane did not validate"))?;
        self.file
            .model
            .surfaces
            .insert(id, MappedSurface::Plane(plane));
        Ok(())
    }

    /// A `RECTANGULAR_TRIMMED_SURFACE`: the face's surface is the basis
    /// surface, the bounds become its natural parameter window, and the
    /// explicit sense flags (together with the bound order on open axes)
    /// decide whether the trimmed parameterization reverses the basis
    /// normal and parameter axes. The kernel surface keeps the basis, the
    /// normal reversal is carried as a face-sense flip, and the axis
    /// reversal is recorded as the reflected parameter transform applied to
    /// pcurves and `POINT_ON_SURFACE` coordinates in the trimmed surface's
    /// parameter space.
    fn map_rectangular_trimmed_surface(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let basis = ref_id(params.get(1))?;
        let surface = self.surface_of(basis)?;
        let raw = |at: usize| -> Result<f64, Skip> {
            let value = num(params.get(at).ok_or(Skip::Bad("trimmed surface bound"))?)?;
            if value.is_finite() {
                Ok(value)
            } else {
                Err(Skip::Bad("non-finite trimmed surface bound"))
            }
        };
        let raw_u1 = raw(2)?;
        let raw_u2 = raw(3)?;
        let raw_v1 = raw(4)?;
        let raw_v2 = raw(5)?;
        let basis_transform = self.live_surface_entity_transform(basis, &surface, 8);
        let (uf, us, vf, vs) = basis_transform;
        let u1 = us + uf * raw_u1;
        let u2 = us + uf * raw_u2;
        let v1 = vs + vf * raw_v1;
        let v2 = vs + vf * raw_v2;
        if ![u1, u2, v1, v2].iter().all(|value| value.is_finite()) {
            return Err(Skip::Bad("non-finite trimmed surface bound"));
        }
        if u1 == u2 || v1 == v2 {
            return Err(Skip::Bad("zero-width trimmed surface bounds"));
        }
        let u_sense = boolean(params.get(6))?;
        let v_sense = boolean(params.get(7))?;
        let (periodic_u, periodic_v) = self.live_surface_periodicities(&surface, 8);
        let reverse_u = trimmed_axis_flip(periodic_u, u_sense, u1, u2);
        let reverse_v = trimmed_axis_flip(periodic_v, v_sense, v1, v2);
        let own_flip = reverse_u ^ reverse_v;
        let flipped = self.file.model.surface_flipped(basis) ^ own_flip;
        if flipped {
            self.file.model.flipped_surfaces.insert(id);
        } else {
            self.file.model.flipped_surfaces.remove(&id);
        }
        let reflected = self.live_surface_reflected_transform(
            &surface,
            basis_transform,
            reverse_u,
            reverse_v,
            0,
        );
        self.file.model.surface_transforms.insert(id, reflected);
        self.file.model.surface_windows.insert(id, (u1, u2, v1, v2));
        self.file.model.surfaces.insert(id, surface);
        Ok(())
    }

    fn map_cylinder(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let radius = arg_num(params, 2)? * self.units.length_to_mm;
        let frame = self.frame_of(position)?;
        let cylinder = Cylinder::try_new(frame.origin, frame.z, frame.x, frame.y, radius)
            .map_err(|_| Skip::Bad("cylinder did not validate"))?;
        self.file
            .model
            .surfaces
            .insert(id, MappedSurface::Cylinder(cylinder));
        Ok(())
    }

    fn map_cone(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let radius = arg_num(params, 2)? * self.units.length_to_mm;
        let raw_semi_angle = arg_num(params, 3)?;
        if !raw_semi_angle.is_finite() {
            return Err(Skip::Bad("cone semi angle is not finite"));
        }
        let frame = self.frame_of(position)?;
        // Signed semi-angles are meaningful (a negative angle opens the cone
        // against its axis); only near-zero magnitudes are lifted to the
        // angular precision so the carrier stays a non-degenerate cone. The
        // upper bound stays strict.
        let radians = raw_semi_angle * self.units.angle_to_rad;
        let magnitude = radians.abs();
        if !(magnitude > 0.0 && magnitude < std::f64::consts::FRAC_PI_2) {
            return Err(Skip::Bad("cone semi angle outside (-pi/2, pi/2)"));
        }
        let semi_angle = if magnitude <= 1.0e-12 {
            1.000_001e-12
        } else {
            radians
        };
        // The AP214 `radius` is the radius at the placement plane; the apex
        // sits on the axis below it at radius / tan(semi_angle).
        let v_zero = radius / semi_angle.tan();
        let apex = frame.origin - v_zero * frame.z;
        let cone = Cone::try_new(apex, frame.z, frame.x, frame.y, semi_angle)
            .map_err(|_| Skip::Bad("cone did not validate"))?
            .with_v_zero(v_zero);
        self.file
            .model
            .surfaces
            .insert(id, MappedSurface::Cone(cone));
        Ok(())
    }

    fn map_sphere(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let radius = arg_num(params, 2)? * self.units.length_to_mm;
        let frame = self.frame_of(position)?;
        let sphere = Sphere::try_new(frame.origin, frame.x, frame.y, frame.z, radius)
            .map_err(|_| Skip::Bad("sphere did not validate"))?;
        self.file
            .model
            .surfaces
            .insert(id, MappedSurface::Sphere(sphere));
        Ok(())
    }

    fn map_torus(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        // Some writers push a spindle torus through a negative major radius
        // (outside the schema's positive-measure rule); both radii map through
        // their absolute value and the negative major radius reads as a
        // reversed face orientation, so keep the sign as a surface-normal
        // flip while the kernel carries the absolute radii.
        let raw_major = arg_num(params, 2)?;
        let major = raw_major.abs() * self.units.length_to_mm;
        let minor = arg_num(params, 3)?.abs() * self.units.length_to_mm;
        let frame = self.frame_of(position)?;
        let torus = Torus::try_new(frame.origin, frame.x, frame.y, frame.z, major, minor)
            .map_err(|_| Skip::Bad("torus did not validate"))?;
        if raw_major < 0.0 {
            self.file.model.flipped_surfaces.insert(id);
        } else {
            self.file.model.flipped_surfaces.remove(&id);
        }
        self.file
            .model
            .surfaces
            .insert(id, MappedSurface::Torus(torus));
        Ok(())
    }

    /// `DEGENERATE_TOROIDAL_SURFACE(name, position, major, minor,
    /// select_outer)`: valid only when the tube crosses the axis (`major <
    /// minor`). The outer sheet is the kernel torus patch whose radial
    /// coordinate stays positive; the inner sheet has a negative radial
    /// coordinate in the torus formula and its projection folds onto the
    /// wrong branch, so it is the same `(u, v)` parameterization carried by
    /// the surface of revolution of the tube circle centered at
    /// `origin + major * x` with x/z frame, whose natural normal runs
    /// opposite the STEP inner-sheet normal and is flipped accordingly.
    fn map_degenerate_toroidal_surface(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let position = ref_id(params.get(1))?;
        let raw_major = arg_num(params, 2)?;
        let raw_minor = arg_num(params, 3)?;
        let select_outer = boolean(params.get(4))?;
        let major = raw_major.abs() * self.units.length_to_mm;
        let minor = raw_minor.abs() * self.units.length_to_mm;
        if raw_major <= 0.0 || raw_minor <= 0.0 || major >= minor {
            return Err(Skip::Bad(
                "degenerate toroidal surface does not cross its axis",
            ));
        }
        let frame = self.frame_of(position)?;
        if select_outer {
            let torus = Torus::try_new(frame.origin, frame.x, frame.y, frame.z, major, minor)
                .map_err(|_| Skip::Bad("torus did not validate"))?;
            self.file.model.flipped_surfaces.remove(&id);
            self.file
                .model
                .surfaces
                .insert(id, MappedSurface::Torus(torus));
            return Ok(());
        }
        let profile = Circle3::try_new(frame.origin + frame.x * major, frame.x, frame.z, minor)
            .map_err(|_| Skip::Bad("degenerate torus profile did not validate"))?;
        let basis = self.synthetic_curve_id(MappedCurve::Circle(profile));
        self.file.model.flipped_surfaces.insert(id);
        self.file.model.surfaces.insert(
            id,
            MappedSurface::Revolution {
                basis,
                axis: Axis1Frame {
                    origin: frame.origin,
                    dir: frame.z,
                },
            },
        );
        Ok(())
    }

    fn map_revolution(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let basis = ref_id(params.get(1))?;
        let axis_position = ref_id(params.get(2))?;
        let _ = self.mapped_curve_of(basis)?;
        let axis = self.axis1_of(axis_position)?;
        self.file
            .model
            .surfaces
            .insert(id, MappedSurface::Revolution { basis, axis });
        Ok(())
    }

    fn map_extrusion(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let basis = ref_id(params.get(1))?;
        let axis_vector = ref_id(params.get(2))?;
        let curve = self.mapped_curve_of(basis)?;
        let vector = self.vector_of(axis_vector)?;
        let MappedDirection::D3(direction) = vector.orientation else {
            return Err(Skip::Bad("extrusion axis vector is not 3D"));
        };
        if vector.magnitude < 1e-12 {
            return Err(Skip::Bad("extrusion axis vector has zero magnitude"));
        }
        if let MappedCurve::Line(line, _) = &curve {
            if line.derivative().cross(&direction).norm() < 1e-12 {
                return Err(Skip::Bad(
                    "linear extrusion direction is parallel to its line basis",
                ));
            }
        }
        self.file.model.surfaces.insert(
            id,
            MappedSurface::Extrusion {
                basis,
                direction,
                magnitude: vector.magnitude,
            },
        );
        Ok(())
    }

    /// An `OFFSET_SURFACE(name, basis, distance, self_intersect)`: the
    /// basis maps first (forward references resolved through `resolve`,
    /// nested offsets recurse the same way), the distance converts from
    /// the file's length unit. The flag is not carried (see
    /// [`MappedSurface::Offset`]).
    fn map_offset_surface(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let basis = ref_id(params.get(1))?;
        // Force the basis through the mapper so a late-defined or
        // unmappable basis is reported here, at its reference site.
        self.surface_of(basis)?;
        let mut distance = arg_num(params, 2)? * self.units.length_to_mm;
        if !distance.is_finite() {
            return Err(Skip::Bad("offset distance is not finite"));
        }
        // An oriented basis reverses the normal the offset travels along:
        // negate the kernel distance so the geometry moves to the same side,
        // and carry the orientation flip onto the offset surface itself.
        let basis_flipped = self.file.model.surface_flipped(basis);
        if basis_flipped {
            distance = -distance;
            self.file.model.flipped_surfaces.insert(id);
        }
        if let Some(transform) = self.file.model.surface_transform(basis) {
            self.file.model.surface_transforms.insert(id, transform);
        }
        if let Some(window) = self.file.model.surface_window(basis) {
            self.file.model.surface_windows.insert(id, window);
        }
        self.file
            .model
            .surfaces
            .insert(id, MappedSurface::Offset { basis, distance });
        Ok(())
    }

    /// `B_SPLINE_CURVE_WITH_KNOTS` (+ optional `RATIONAL_B_SPLINE_CURVE`
    /// complex group). Curves with 2D control points (pcurve definitions)
    /// are skipped: ocad-geom has no 2D spline yet.
    fn map_spline_curve(&mut self, id: u64, params: &[Param], rational: bool) -> Result<(), Skip> {
        // A simple instance carries the inherited `name` first:
        // (name, degree, points, form, closed, self_intersect,
        //  mults, knots, spec) = 9 parameters. A complex instance carries the
        // groups in schema order with the name last:
        // (degree, points, form, closed, self_intersect, mults, knots, spec,
        //  [weights], name) = 10 parameters with the rational group.
        // Complex instances concatenate their groups verbatim, so the
        // inherited `name` may lead (simple instances), trail, or both;
        // normalize before reading the fixed layout.
        let params = strip_name_slots(params);
        let (degree_at, points_at, mults_at, knots_at, weights_at, expected) = if rational {
            (0, 1, 5, 6, Some(8), 9)
        } else {
            (0, 1, 5, 6, None, 8)
        };
        if params.len() != expected {
            return Err(Skip::Bad("curve parameter count"));
        }
        let degree = spline_degree(&params[degree_at])?;
        let points = list(params.get(points_at))?;
        let mults = mult_list(&params[mults_at])?;
        let knots = knot_list(&params[knots_at])?;
        let weights = weights_at.and_then(|at| params.get(at));
        self.build_spline_curve(id, degree, points, mults, knots, weights)
    }

    /// The shared B-spline curve builder: validates the knot vector against
    /// the control count, applies weights, and records the mapped curve.
    fn build_spline_curve(
        &mut self,
        id: u64,
        degree: usize,
        points: &[Param],
        mults: Vec<i64>,
        knots: Vec<f64>,
        weights: Option<&Param>,
    ) -> Result<(), Skip> {
        if degree == 0 {
            return Err(Skip::Bad("curve degree 0"));
        }
        let knot_vector = expand_knots(mults, knots)?;
        let mut controls = Vec::with_capacity(points.len());
        let mut is_2d = None;
        for point in points {
            let r = ref_id(Some(point))?;
            match self.point_of(r)? {
                MappedPoint::P3(p) => {
                    if is_2d == Some(true) {
                        return Err(Skip::Bad("mixed-dimension control points"));
                    }
                    is_2d = Some(false);
                    controls.push(Vector4::new(p.x, p.y, p.z, 1.0));
                }
                MappedPoint::P2(p) => {
                    if is_2d == Some(false) {
                        return Err(Skip::Bad("mixed-dimension control points"));
                    }
                    is_2d = Some(true);
                    controls.push(Vector4::new(p.x, p.y, 0.0, 1.0));
                }
            }
        }
        let weighted: Vec<Vector4<f64>> = match weights {
            None => controls,
            Some(weights_at) => {
                let weights = list(Some(weights_at))?;
                if weights.len() != controls.len() {
                    return Err(Skip::Bad("curve weight count"));
                }
                let mut out = Vec::with_capacity(controls.len());
                for (c, w) in controls.iter().zip(weights) {
                    let weight = num(w)?;
                    out.push(Vector4::new(c.x, c.y, c.z, weight));
                }
                out
            }
        };
        let (knot_vector, weighted) = clamp_bspline_knots(degree, knot_vector, weighted)
            .ok_or(Skip::Bad("curve did not validate"))?;
        let curve = BSplineCurve::try_new(degree, knot_vector, weighted)
            .map_err(|_| Skip::Bad("curve did not validate"))?;
        if is_2d == Some(true) {
            self.file.model.curves2d.insert(id, Curve2::Spline(curve));
        } else {
            self.file
                .model
                .curves
                .insert(id, MappedCurve::Spline(curve));
        }
        Ok(())
    }

    /// `B_SPLINE_SURFACE_WITH_KNOTS` (+ optional `RATIONAL_B_SPLINE_SURFACE`
    /// complex group). The control point list is outer = u, inner = v
    /// (matches the AP214E3 derive rules and the knot-multiplicity
    /// identities of real files).
    fn map_spline_surface(
        &mut self,
        id: u64,
        params: &[Param],
        rational: bool,
    ) -> Result<(), Skip> {
        // A simple instance carries the inherited `name` first:
        // (name, u_degree, v_degree, rows, form, u_closed, v_closed,
        //  self_intersect, u_mults, v_mults, u_knots, v_knots, spec) = 13.
        // A complex instance carries the groups in schema order, name last:
        // (u_degree, v_degree, rows, form, u_closed, v_closed, self_intersect,
        //  u_mults, v_mults, u_knots, v_knots, spec, [weights], name) = 14
        // with the rational group.
        let params = strip_name_slots(params);
        let (degrees_at, rows_at, mults_at, knots_at, weights_at, expected) = if rational {
            (0, 2, (7, 8), (9, 10), Some(12), 13)
        } else {
            (0, 2, (7, 8), (9, 10), None, 12)
        };
        if params.len() != expected {
            return Err(Skip::Bad("surface parameter count"));
        }
        let degree_u = spline_degree(&params[degrees_at])?;
        let degree_v = spline_degree(&params[degrees_at + 1])?;
        let rows = list(params.get(rows_at))?;
        let mults_u = mult_list(&params[mults_at.0])?;
        let mults_v = mult_list(&params[mults_at.1])?;
        let knots_u = knot_list(&params[knots_at.0])?;
        let knots_v = knot_list(&params[knots_at.1])?;
        let weight_rows = weights_at.and_then(|at| params.get(at));
        self.build_spline_surface(
            id,
            degree_u,
            degree_v,
            rows,
            mults_u,
            mults_v,
            knots_u,
            knots_v,
            weight_rows,
        )
    }

    /// The shared B-spline surface builder (see `build_spline_curve`).
    #[allow(clippy::too_many_arguments)]
    fn build_spline_surface(
        &mut self,
        id: u64,
        degree_u: usize,
        degree_v: usize,
        rows: &[Param],
        mults_u: Vec<i64>,
        mults_v: Vec<i64>,
        knots_u: Vec<f64>,
        knots_v: Vec<f64>,
        weight_rows: Option<&Param>,
    ) -> Result<(), Skip> {
        if degree_u == 0 || degree_v == 0 {
            return Err(Skip::Bad("surface degree 0"));
        }
        let n_u = rows.len();
        let n_v = match rows.first() {
            Some(row) => list(Some(row))?.len(),
            None => return Err(Skip::Bad("surface without control rows")),
        };
        if n_v == 0 {
            return Err(Skip::Bad("surface without control columns"));
        }
        // ocad-geom stores row-major index = j * n_u + i; the STEP outer list
        // is u, so the grid is transposed on the way in.
        let mut controls = Vec::with_capacity(n_u * n_v);
        for j in 0..n_v {
            for row in rows {
                let cell = list(Some(row))?
                    .get(j)
                    .ok_or(Skip::Bad("ragged control grid"))?;
                let r = ref_id(Some(cell))?;
                match self.point_of(r)? {
                    MappedPoint::P3(p) => controls.push(Vector4::new(p.x, p.y, p.z, 1.0)),
                    MappedPoint::P2(_) => return Err(Skip::UnsupportedGeometry),
                }
            }
        }
        if let Some(weight_rows_param) = weight_rows {
            let weight_rows = list(Some(weight_rows_param))?;
            if weight_rows.len() != n_u {
                return Err(Skip::Bad("surface weight row count"));
            }
            for (i, row) in weight_rows.iter().enumerate() {
                let weights = list(Some(row))?;
                if weights.len() != n_v {
                    return Err(Skip::Bad("surface weight column count"));
                }
                for (j, w) in weights.iter().enumerate() {
                    controls[j * n_u + i].w = num(w)?;
                }
            }
        }
        let (knots_u, knots_v, controls) = clamp_bspline_surface_knots(
            degree_u,
            degree_v,
            expand_knots(mults_u, knots_u)?,
            expand_knots(mults_v, knots_v)?,
            n_u,
            n_v,
            &controls,
        )
        .ok_or(Skip::Bad("surface did not validate"))?;
        let surface = BSplineSurface::try_new(degree_u, degree_v, knots_u, knots_v, controls)
            .map_err(|_| Skip::Bad("surface did not validate"))?;
        self.file
            .model
            .surfaces
            .insert(id, MappedSurface::Spline(surface));
        Ok(())
    }

    /// `QUASI_UNIFORM_CURVE`, `UNIFORM_CURVE`, `BEZIER_CURVE` (+ optional
    /// `RATIONAL_B_SPLINE_CURVE` complex group): B-spline subtypes whose
    /// knots are implied by the degree and the control count, so the
    /// multiplicities and knot values are synthesized here. Layouts are
    /// normalized by dropping the `name` slots (simple instances lead with
    /// one; complex instances may carry one at either end).
    fn map_implicit_spline_curve(
        &mut self,
        id: u64,
        params: &[Param],
        rational: bool,
        quasi: bool,
        bezier: bool,
    ) -> Result<(), Skip> {
        let params = strip_name_slots(params);
        let expected = if rational { 6 } else { 5 };
        if params.len() != expected {
            return Err(Skip::Bad("curve parameter count"));
        }
        let degree = spline_degree(&params[0])?;
        let points = list(params.get(1))?;
        let n = points.len();
        let (mults, knots) = implicit_spline_knots(
            degree,
            n,
            quasi,
            bezier,
            "curve degree above control count",
            "curve knot count overflow",
        )?;
        let weights = if rational { Some(&params[5]) } else { None };
        self.build_spline_curve(id, degree, points, mults, knots, weights)
    }

    /// `QUASI_UNIFORM_SURFACE`, `UNIFORM_SURFACE`, `BEZIER_SURFACE`, and
    /// their `*_B_SPLINE_*` spellings (+ the rational complex group): the
    /// curve rule per direction (see `map_implicit_spline_curve`).
    fn map_implicit_spline_surface(
        &mut self,
        id: u64,
        params: &[Param],
        rational: bool,
        quasi: bool,
        bezier: bool,
    ) -> Result<(), Skip> {
        let params = strip_name_slots(params);
        let expected = if rational { 8 } else { 7 };
        if params.len() != expected {
            return Err(Skip::Bad("surface parameter count"));
        }
        let degree_u = spline_degree(&params[0])?;
        let degree_v = spline_degree(&params[1])?;
        let rows = list(params.get(2))?;
        let n_u = rows.len();
        let n_v = match rows.first() {
            Some(row) => list(Some(row))?.len(),
            None => return Err(Skip::Bad("surface without control rows")),
        };
        let rule = |degree: usize, count: usize| {
            implicit_spline_knots(
                degree,
                count,
                quasi,
                bezier,
                "surface degree above control count",
                "surface knot count overflow",
            )
        };
        let (mults_u, knots_u) = rule(degree_u, n_u)?;
        let (mults_v, knots_v) = rule(degree_v, n_v)?;
        let weight_rows = if rational { Some(&params[7]) } else { None };
        self.build_spline_surface(
            id,
            degree_u,
            degree_v,
            rows,
            mults_u,
            mults_v,
            knots_u,
            knots_v,
            weight_rows,
        )
    }

    /// Maps an implicit B-spline surface from its entity groups, deriving
    /// the rational, quasi-uniform and Bezier flags from the group names.
    fn map_implicit_spline_surface_entity(
        &mut self,
        id: u64,
        params: &[Param],
        groups: &[&str],
    ) -> Result<(), Skip> {
        let has = |name: &str| groups.contains(&name);
        self.map_implicit_spline_surface(
            id,
            params,
            has("rational_b_spline_surface"),
            has("quasi_uniform_surface") || has("quasi_uniform_b_spline_surface"),
            has("bezier_surface"),
        )
    }

    fn point_of(&mut self, id: u64) -> Result<MappedPoint, Skip> {
        self.resolved(id, "referenced entity is not a point", |model| {
            model.point(id).copied()
        })
    }

    fn direction_of(&mut self, id: u64) -> Result<MappedDirection, Skip> {
        self.resolved(id, "referenced entity is not a direction", |model| {
            model.direction(id).copied()
        })
    }

    fn resolved_direction(&mut self, id: u64) -> Option<MappedDirection> {
        if !matches!(self.resolve(id), Res::Ready) {
            return None;
        }
        self.file.model.direction(id).copied()
    }

    fn vector_of(&mut self, id: u64) -> Result<MappedVector, Skip> {
        self.resolved(id, "referenced entity is not a vector", |model| {
            model.vector(id).copied()
        })
    }

    fn frame_of(&mut self, id: u64) -> Result<AxisFrame, Skip> {
        self.resolved(id, "referenced position is not a placement", |model| {
            model.frame(id).copied()
        })
    }

    fn surface_of(&mut self, id: u64) -> Result<MappedSurface, Skip> {
        self.resolved(id, "referenced entity is not a surface", |model| {
            model.surface(id).cloned()
        })
    }

    fn record_face(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let bounds = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        let surface = ref_id(params.get(2))?;
        let same_sense = match params.get(3) {
            Some(Param::Enumeration(v)) => &**v == "t",
            _ => return Err(Skip::Bad("advanced_face without same_sense")),
        };
        self.file.faces.push(FaceRecord {
            id,
            surface,
            bounds,
            same_sense,
            polygon: None,
        });

        Ok(())
    }

    fn record_oriented_face(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        // Params: name, derived bounds (*), face element, orientation.
        let element = ref_id(params.get(2))?;
        let orientation = boolean(params.get(3))?;
        self.file.oriented_faces.push(OrientedFaceRecord {
            id,
            element,
            orientation,
        });

        Ok(())
    }

    fn record_poly_loop(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let points = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        self.file.poly_loops.push(PolyLoopRecord { id, points });

        Ok(())
    }

    fn record_plain_face(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let bounds = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        let mut polygon = None;
        for &bound_id in &bounds {
            self.resolve(bound_id);
            let Some(bound) = self.file.bounds.iter().find(|b| b.id == bound_id).cloned() else {
                continue;
            };
            self.resolve(bound.bound);
            if let Some(loop_record) = self.file.poly_loops.iter().find(|p| p.id == bound.bound) {
                if loop_record.points.len() >= 3 {
                    polygon = Some(loop_record.points.clone());
                    break;
                }
            }
        }
        let Some(polygon) = polygon else {
            return Err(Skip::Bad("plain face without polygon loop"));
        };
        self.file.faces.push(FaceRecord {
            id,
            surface: 0,
            bounds,
            same_sense: true,
            polygon: Some(polygon),
        });

        Ok(())
    }

    fn record_shell(&mut self, id: u64, params: &[Param], closed: bool) -> Result<(), Skip> {
        let faces = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        self.file.shells.push(ShellRecord { id, faces, closed });

        Ok(())
    }

    fn record_oriented_shell(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        // Params: name, derived face list (*), shell element, orientation.
        let element = ref_id(params.get(2))?;
        let orientation = boolean(params.get(3))?;
        self.file.oriented_shells.push(OrientedShellRecord {
            id,
            element,
            orientation,
        });

        Ok(())
    }

    fn record_solid(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let shell = ref_id(params.get(1))?;
        self.file.solids.push(SolidRecord {
            id,
            shell,
            voids: Vec::new(),
        });

        Ok(())
    }

    fn record_brep_with_voids(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let shell = ref_id(params.get(1))?;
        let voids = list(params.get(2))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        self.file.solids.push(SolidRecord { id, shell, voids });

        Ok(())
    }

    fn record_shell_model(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let boundaries = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        self.file
            .shell_models
            .push(ShellModelRecord { id, boundaries });

        Ok(())
    }

    fn record_connected_face_set(
        &mut self,
        id: u64,
        params: &[Param],
        sub_set: bool,
    ) -> Result<(), Skip> {
        let faces = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        let parent = if sub_set {
            Some(ref_id(params.get(2))?)
        } else {
            None
        };
        self.file
            .connected_face_sets
            .push(ConnectedFaceSetRecord { id, faces, parent });

        Ok(())
    }

    fn record_face_based_surface_model(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let face_sets = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        self.file
            .face_based_surface_models
            .push(FaceBasedSurfaceModelRecord { id, face_sets });

        Ok(())
    }

    fn record_edge_curve(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let start = ref_id(params.get(1))?;
        let end = ref_id(params.get(2))?;
        let curve = ref_id(params.get(3))?;
        let same_sense = boolean(params.get(4))?;
        self.file.edge_curves.push(EdgeCurveRecord {
            id,
            start,
            end,
            curve,
            same_sense,
        });

        Ok(())
    }

    fn record_oriented_edge(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        // Params: name, derived edge_start (*), derived edge_end (*),
        // edge_element, orientation.
        let element = ref_id(params.get(3))?;
        let orientation = boolean(params.get(4))?;
        self.file.oriented_edges.push(OrientedEdgeRecord {
            id,
            element,
            orientation,
        });

        Ok(())
    }

    fn record_vertex_point(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let point = ref_id(params.get(1))?;
        self.file
            .vertex_points
            .push(VertexPointRecord { id, point });

        Ok(())
    }

    fn record_surface_curve(
        &mut self,
        id: u64,
        params: &[Param],
        kind: SurfaceCurveKind,
    ) -> Result<(), Skip> {
        let curve_3d = ref_id(params.get(1))?;
        let associated = list(params.get(2))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        if associated.len() > 2 {
            return Err(Skip::Bad("surface curve has too many associated items"));
        }
        self.file.surface_curves.push(SurfaceCurveRecord {
            id,
            kind,
            curve_3d,
            associated,
        });
        // An edge may name the surface curve directly; expose the mapped 3D
        // basis curve under the surface curve's id as well.
        if matches!(self.resolve(curve_3d), Res::Ready)
            && let Some(curve) = self.file.model.curve(curve_3d).cloned()
        {
            self.file.model.curves.insert(id, curve);
        }
        Ok(())
    }

    fn synthetic_curve_id(&mut self, curve: MappedCurve) -> u64 {
        let id = self.next_synthetic;
        self.next_synthetic = self.next_synthetic.saturating_add(1);
        self.file.model.curves.insert(id, curve);
        self.resolved.insert(id);
        id
    }

    fn synthetic_surface_id(&mut self, surface: MappedSurface) -> u64 {
        let id = self.next_synthetic;
        self.next_synthetic = self.next_synthetic.saturating_add(1);
        self.file.model.surfaces.insert(id, surface);
        self.resolved.insert(id);
        id
    }

    fn replica_operator_axis(
        &mut self,
        slot: Option<&Param>,
    ) -> Result<Option<Vector3<f64>>, Skip> {
        match slot {
            None | Some(Param::Unset) | Some(Param::Derived) => Ok(None),
            Some(Param::Reference(id)) => match self.resolved_direction(*id) {
                Some(MappedDirection::D3(direction)) => Ok(Some(direction)),
                _ => Err(Skip::Bad("unresolved replica operator axis")),
            },
            _ => Err(Skip::Bad("invalid replica operator axis")),
        }
    }

    fn replica_transform(
        &mut self,
        operator_id: u64,
    ) -> Result<crate::assembly::Similarity3, Skip> {
        let Some(operator) = self.instances.get(&operator_id).cloned() else {
            return Err(Skip::Bad("missing replica transformation"));
        };
        if !operator
            .keyword
            .split('&')
            .any(|group| group.eq_ignore_ascii_case("cartesian_transformation_operator_3d"))
        {
            return Err(Skip::Bad("replica transformation is not a 3D operator"));
        }
        let attrs = crate::assembly::operator_attributes(&operator, &self.file, 3)
            .ok_or(Skip::Bad("invalid replica operator attributes"))?;
        let axis1 = self.replica_operator_axis(attrs.axis1.as_ref())?;
        let axis2 = self.replica_operator_axis(attrs.axis2.as_ref())?;
        let axis3 = self.replica_operator_axis(attrs.axis3.as_ref())?;
        let origin_id = attrs.origin.as_ref().and_then(|param| match param {
            Param::Reference(id) => Some(*id),
            _ => None,
        });
        let Some(origin_id) = origin_id else {
            return Err(Skip::Bad("unresolved replica operator origin"));
        };
        let origin = match self.point_of(origin_id)? {
            MappedPoint::P3(point) => point,
            MappedPoint::P2(_) => return Err(Skip::Bad("replica operator origin is 2D")),
        };
        let unit = 1e-9;
        let scale = operator_scale(&attrs, "invalid replica operator scale")?;
        let axes = crate::assembly::operator_axes_3d(axis1, axis2, axis3).map_err(Skip::Bad)?;
        let rotation = nalgebra::Matrix3::from_columns(&axes);
        if (rotation.determinant() - 1.0).abs() > unit {
            return Err(Skip::Bad("left-handed replica operator"));
        }
        Ok(crate::assembly::Similarity3 {
            rotation,
            scale,
            translation: origin.coords,
        })
    }

    fn map_curve_replica(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let parent_id = ref_id(params.get(1))?;
        let operator_id = ref_id(params.get(2))?;
        self.resolve(parent_id);
        let parent = self
            .file
            .model
            .curve(parent_id)
            .cloned()
            .ok_or(Skip::Bad("curve replica parent is not a 3D curve"))?;
        let transform = self.replica_transform(operator_id)?;
        let replicated = replicate_curve(&parent, transform, 0)
            .ok_or(Skip::Bad("curve replica transform failed"))?;
        self.file.model.curves.insert(id, replicated);
        let shift = self.file.model.curve_shift(parent_id);
        if shift != 0.0 {
            self.file.model.curve_shifts.insert(id, shift);
        }
        Ok(())
    }

    fn map_surface_replica(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let parent_id = ref_id(params.get(1))?;
        let operator_id = ref_id(params.get(2))?;
        self.resolve(parent_id);
        let parent = self
            .file
            .model
            .surface(parent_id)
            .cloned()
            .ok_or(Skip::Bad("surface replica parent is not a surface"))?;
        let transform = self.replica_transform(operator_id)?;
        let replicated = self.replicate_surface(&parent, transform, 0)?;
        let scaling = self.surface_replica_parameter_scaling(&parent, transform.scale);
        if let Some((u1, u2, v1, v2)) = self.file.model.surface_window(parent_id) {
            self.file.model.surface_windows.insert(
                id,
                (
                    u1 * scaling.0,
                    u2 * scaling.0,
                    v1 * scaling.1,
                    v2 * scaling.1,
                ),
            );
        }
        if self.file.model.surface_flipped(parent_id) {
            self.file.model.flipped_surfaces.insert(id);
        }
        let parent_transform = self.file.model.surface_transform(parent_id).or_else(|| {
            let scales = (scaling.0 - 1.0).abs() > 1e-12 || (scaling.1 - 1.0).abs() > 1e-12;
            scales.then(|| self.live_surface_parameter_transform(&parent, 8))
        });
        if let Some((uf, us, vf, vs)) = parent_transform {
            self.file.model.surface_transforms.insert(
                id,
                (
                    uf * scaling.0,
                    us * scaling.0,
                    vf * scaling.1,
                    vs * scaling.1,
                ),
            );
        }
        self.file.model.surfaces.insert(id, replicated);
        Ok(())
    }

    /// Parameter factors of a positive uniform surface scaling: the scaled
    /// carrier satisfies `S'(du * u, dv * v) = scale(S(u, v))`. Planes scale
    /// both parameters, cylinders and cones only their axial parameter, and
    /// swept surfaces follow their basis curve.
    fn surface_replica_parameter_scaling(
        &mut self,
        surface: &MappedSurface,
        scale: f64,
    ) -> (f64, f64) {
        match surface {
            MappedSurface::Plane(_) => (scale, scale),
            MappedSurface::Cylinder(_) | MappedSurface::Cone(_) => (1.0, scale),
            MappedSurface::Sphere(_) | MappedSurface::Torus(_) | MappedSurface::Spline(_) => {
                (1.0, 1.0)
            }
            MappedSurface::Revolution { basis, .. } => (
                1.0,
                self.mapped_curve_of(*basis)
                    .map(|curve| mapped_curve_parameter_scale(&curve, scale))
                    .unwrap_or(1.0),
            ),
            MappedSurface::Extrusion { basis, .. } => (
                self.mapped_curve_of(*basis)
                    .map(|curve| mapped_curve_parameter_scale(&curve, scale))
                    .unwrap_or(1.0),
                scale,
            ),
            MappedSurface::Offset { basis, .. } => self
                .surface_of(*basis)
                .map(|basis_surface| self.surface_replica_parameter_scaling(&basis_surface, scale))
                .unwrap_or((1.0, 1.0)),
        }
    }

    fn replicate_basis_curve(
        &mut self,
        basis: u64,
        transform: crate::assembly::Similarity3,
        depth: usize,
        failure: &'static str,
    ) -> Result<u64, Skip> {
        let mapped = self.mapped_curve_of(basis)?;
        let replicated = replicate_curve(&mapped, transform, depth).ok_or(Skip::Bad(failure))?;
        let basis_id = self.synthetic_curve_id(replicated);
        let shift = self.file.model.curve_shift(basis);
        if shift != 0.0 {
            self.file.model.curve_shifts.insert(basis_id, shift);
        }
        Ok(basis_id)
    }

    fn replicate_surface(
        &mut self,
        surface: &MappedSurface,
        transform: crate::assembly::Similarity3,
        depth: usize,
    ) -> Result<MappedSurface, Skip> {
        if depth > 16 {
            return Err(Skip::Bad("surface replica nested too deeply"));
        }
        let scale = transform.scale;
        Ok(match surface {
            MappedSurface::Plane(plane) => MappedSurface::Plane(
                Plane::try_new(
                    transform.apply_point(plane.origin()),
                    direction_or_err(transform.apply_direction(plane.u_dir()))?,
                    direction_or_err(transform.apply_direction(plane.v_dir()))?,
                )
                .map_err(|_| Skip::Bad("replicated plane did not validate"))?,
            ),
            MappedSurface::Cylinder(cylinder) => MappedSurface::Cylinder(
                Cylinder::try_new(
                    transform.apply_point(cylinder.origin()),
                    direction_or_err(transform.apply_direction(cylinder.axis()))?,
                    direction_or_err(transform.apply_direction(cylinder.x_dir()))?,
                    direction_or_err(transform.apply_direction(cylinder.y_dir()))?,
                    cylinder.radius() * scale,
                )
                .map_err(|_| Skip::Bad("replicated cylinder did not validate"))?,
            ),
            MappedSurface::Cone(cone) => MappedSurface::Cone(
                Cone::try_new(
                    transform.apply_point(cone.apex()),
                    direction_or_err(transform.apply_direction(cone.axis()))?,
                    direction_or_err(transform.apply_direction(cone.x_dir()))?,
                    direction_or_err(transform.apply_direction(cone.y_dir()))?,
                    cone.semi_angle(),
                )
                .map_err(|_| Skip::Bad("replicated cone did not validate"))?
                .with_v_zero(cone.v_zero() * scale),
            ),
            MappedSurface::Sphere(sphere) => MappedSurface::Sphere(
                Sphere::try_new(
                    transform.apply_point(sphere.center()),
                    direction_or_err(transform.apply_direction(sphere.x_dir()))?,
                    direction_or_err(transform.apply_direction(sphere.y_dir()))?,
                    direction_or_err(transform.apply_direction(sphere.z_dir()))?,
                    sphere.radius() * scale,
                )
                .map_err(|_| Skip::Bad("replicated sphere did not validate"))?,
            ),
            MappedSurface::Torus(torus) => MappedSurface::Torus(
                Torus::try_new(
                    transform.apply_point(torus.center()),
                    direction_or_err(transform.apply_direction(torus.x_dir()))?,
                    direction_or_err(transform.apply_direction(torus.y_dir()))?,
                    direction_or_err(transform.apply_direction(torus.z_dir()))?,
                    torus.major_radius() * scale,
                    torus.minor_radius() * scale,
                )
                .map_err(|_| Skip::Bad("replicated torus did not validate"))?,
            ),
            MappedSurface::Spline(surface) => {
                let controls = surface
                    .controls()
                    .iter()
                    .map(|control| {
                        let point =
                            transform.apply_point(Point3::new(control.x, control.y, control.z));
                        Vector4::new(point.x, point.y, point.z, control.w)
                    })
                    .collect();
                MappedSurface::Spline(
                    BSplineSurface::try_new(
                        surface.degree_u(),
                        surface.degree_v(),
                        surface.knots_u().to_vec(),
                        surface.knots_v().to_vec(),
                        controls,
                    )
                    .map_err(|_| Skip::Bad("replicated spline surface did not validate"))?,
                )
            }
            MappedSurface::Revolution { basis, axis } => {
                let basis_id = self.replicate_basis_curve(
                    *basis,
                    transform,
                    depth + 1,
                    "replicated revolution basis failed",
                )?;
                MappedSurface::Revolution {
                    basis: basis_id,
                    axis: Axis1Frame {
                        origin: transform.apply_point(axis.origin),
                        dir: direction_or_err(transform.apply_direction(axis.dir))?,
                    },
                }
            }
            MappedSurface::Extrusion {
                basis,
                direction,
                magnitude,
            } => {
                let basis_id = self.replicate_basis_curve(
                    *basis,
                    transform,
                    depth + 1,
                    "replicated extrusion basis failed",
                )?;
                MappedSurface::Extrusion {
                    basis: basis_id,
                    direction: direction_or_err(transform.apply_direction(*direction))?,
                    magnitude: magnitude * scale,
                }
            }
            MappedSurface::Offset { basis, distance } => {
                let basis_surface = self.surface_of(*basis)?;
                let replicated_basis =
                    self.replicate_surface(&basis_surface, transform, depth + 1)?;
                let basis_id = self.synthetic_surface_id(replicated_basis);
                MappedSurface::Offset {
                    basis: basis_id,
                    distance: distance * scale,
                }
            }
        })
    }

    /// `OFFSET_CURVE_3D(name, basis_curve, distance, self_intersect,
    /// ref_direction)`: the distance converts from the file's length unit and
    /// is negated because ISO 10303-42 offsets along `ref_direction × T`
    /// while the kernel carrier offsets along `T × ref_direction`; the
    /// reference direction is normalized, and the self-intersection flag is
    /// not carried (the kernel offset curve does not depend on it).
    fn map_offset_curve(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let basis_id = ref_id(params.get(1))?;
        let distance = -arg_num(params, 2)? * self.units.length_to_mm;
        if !distance.is_finite() {
            return Err(Skip::Bad("offset distance is not finite"));
        }
        let direction_id = ref_id(params.get(4))?;
        self.resolve(basis_id);
        let basis = self
            .file
            .model
            .curve(basis_id)
            .cloned()
            .ok_or(Skip::Bad("offset curve basis is not a 3D curve"))?;
        let ref_dir = match self.resolved_direction(direction_id) {
            Some(MappedDirection::D3(direction)) => direction,
            _ => return Err(Skip::Bad("offset curve reference direction unresolved")),
        };
        let norm = ref_dir.norm();
        if !norm.is_finite() || norm <= 1e-12 {
            return Err(Skip::Bad("offset curve reference direction is zero"));
        }
        self.file.model.curves.insert(
            id,
            MappedCurve::Offset {
                basis: Box::new(basis),
                basis_id,
                distance,
                ref_dir: ref_dir / norm,
            },
        );
        let shift = self.file.model.curve_shift(basis_id);
        if shift != 0.0 {
            self.file.model.curve_shifts.insert(id, shift);
        }
        Ok(())
    }

    /// `OFFSET_CURVE_2D(name, basis_curve, distance, self_intersect)`: the
    /// 2D carrier keeps the raw parameter-space length unit (like every
    /// mapped 2D point and conic radius); the distance is negated because
    /// ISO 10303-42 offsets along the counter-clockwise orthogonal
    /// complement of the tangent while the kernel carrier uses the clockwise
    /// one. Pcurve scaling converts its factor with the surface units, and
    /// wireframe sampling scales its points.
    fn map_offset_curve_2d(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let basis_id = ref_id(params.get(1))?;
        let distance = -arg_num(params, 2)?;
        if !distance.is_finite() {
            return Err(Skip::Bad("2D offset distance is not finite"));
        }
        self.resolve(basis_id);
        let basis = self
            .file
            .model
            .curve2d(basis_id)
            .cloned()
            .ok_or(Skip::Bad("2D offset curve basis is not a 2D curve"))?;
        self.file.model.curves2d.insert(
            id,
            Curve2::Offset(Box::new(OffsetCurve2 { basis, distance })),
        );
        let shift = self.file.model.curve_shift(basis_id);
        if shift != 0.0 {
            self.file.model.curve_shifts.insert(id, shift);
        }
        Ok(())
    }

    fn map_trimmed_curve(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let basis_id = ref_id(params.get(1))?;
        let trim1 = params.get(2).ok_or(Skip::Bad("trimmed curve trim1"))?;
        let trim2 = params.get(3).ok_or(Skip::Bad("trimmed curve trim2"))?;
        let sense = boolean(params.get(4)).unwrap_or(true);
        let master = match params.get(5) {
            Some(Param::Enumeration(v)) => &**v,
            _ => "unspecified",
        };
        self.resolve(basis_id);
        let basis3 = self.file.model.curve(basis_id).cloned();
        let basis2 = self.file.model.curve2d(basis_id).cloned();
        if let Some(basis) = basis3 {
            let (factor, shift) = self.mapped_trim_factor(basis_id, &basis);
            let t1 = self.trim_value(trim1, master, factor, shift, |pt| match pt {
                MappedPoint::P3(p) => project_mapped_curve3(&basis, p),
                _ => None,
            })?;
            let t2 = self.trim_value(trim2, master, factor, shift, |pt| match pt {
                MappedPoint::P3(p) => project_mapped_curve3(&basis, p),
                _ => None,
            })?;
            let period = match &basis {
                MappedCurve::Circle(_) | MappedCurve::Ellipse(_) => Some(std::f64::consts::TAU),
                MappedCurve::Offset { basis, .. } => match basis.as_ref() {
                    MappedCurve::Circle(_) | MappedCurve::Ellipse(_) => Some(std::f64::consts::TAU),
                    _ => None,
                },
                _ => None,
            };
            let (t1, t2) = if period.is_none() {
                let domain = crate::brep::mapped_curve_to_curve3(&basis)
                    .map(|curve| curve.domain())
                    .unwrap_or((f64::NEG_INFINITY, f64::INFINITY));
                clamp_trim_domain(t1, t2, domain)
            } else {
                (t1, t2)
            };
            let (u1, u2, sense_out) = normalize_trim(t1, t2, sense, period);
            self.file.model.curves.insert(
                id,
                MappedCurve::Trimmed {
                    basis: Box::new(basis),
                    u1,
                    u2,
                    sense: sense_out,
                },
            );
            let shift = self.file.model.curve_shift(basis_id);
            if shift != 0.0 {
                self.file.model.curve_shifts.insert(id, shift);
            }
            Ok(())
        } else if let Some(basis) = basis2 {
            let (t1, t2, basis) = if matches!(basis, Curve2::Spline(_)) {
                if let Some((origin, direction, magnitude)) = self
                    .line2_geometry(basis_id)
                    .filter(|(_, _, magnitude)| (*magnitude - 1.0).abs() > 1e-12)
                {
                    let project = |pt: MappedPoint| match pt {
                        MappedPoint::P2(p) => Some((p - origin).dot(&direction) / magnitude),
                        _ => None,
                    };
                    let t1 = self.trim_value(trim1, master, 1.0, 0.0, project)?;
                    let t2 = self.trim_value(trim2, master, 1.0, 0.0, project)?;
                    if t1.is_finite() && t2.is_finite() && (t1 - t2).abs() > 1e-12 {
                        let lo = t1.min(t2);
                        let hi = t1.max(t2);
                        let p0 = origin + direction * (magnitude * lo);
                        let p1 = origin + direction * (magnitude * hi);
                        let controls = vec![
                            nalgebra::Vector4::new(p0.x, p0.y, 0.0, 1.0),
                            nalgebra::Vector4::new(p1.x, p1.y, 0.0, 1.0),
                        ];
                        let segment = BSplineCurve::try_new(1, vec![lo, lo, hi, hi], controls)
                            .map_err(|_| Skip::Bad("2D trimmed line segment did not validate"))?;
                        (t1, t2, Curve2::Spline(segment))
                    } else {
                        (t1, t2, basis)
                    }
                } else {
                    let (factor, shift) = self.curve2_trim_factor(basis_id, &basis);
                    let t1 = self.trim_value(trim1, master, factor, shift, |pt| match pt {
                        MappedPoint::P2(p) => project_curve2(&basis, p),
                        _ => None,
                    })?;
                    let t2 = self.trim_value(trim2, master, factor, shift, |pt| match pt {
                        MappedPoint::P2(p) => project_curve2(&basis, p),
                        _ => None,
                    })?;
                    (t1, t2, basis)
                }
            } else {
                let (factor, shift) = self.curve2_trim_factor(basis_id, &basis);
                let t1 = self.trim_value(trim1, master, factor, shift, |pt| match pt {
                    MappedPoint::P2(p) => project_curve2(&basis, p),
                    _ => None,
                })?;
                let t2 = self.trim_value(trim2, master, factor, shift, |pt| match pt {
                    MappedPoint::P2(p) => project_curve2(&basis, p),
                    _ => None,
                })?;
                (t1, t2, basis)
            };
            let period = match &basis {
                Curve2::Circle(_) | Curve2::Ellipse(_) => Some(std::f64::consts::TAU),
                _ => None,
            };
            let (u1, u2, sense_out) = normalize_trim(t1, t2, sense, period);
            self.file.model.curves2d.insert(
                id,
                Curve2::Trimmed(Box::new(TrimmedCurve2 {
                    basis,
                    u1,
                    u2,
                    sense: sense_out,
                })),
            );
            let shift = self.file.model.curve_shift(basis_id);
            if shift != 0.0 {
                self.file.model.curve_shifts.insert(id, shift);
            }
            Ok(())
        } else {
            Err(Skip::Bad("trimmed curve basis is not a curve"))
        }
    }

    fn trim_value(
        &mut self,
        select: &Param,
        master: &str,
        factor: f64,
        shift: f64,
        project: impl Fn(MappedPoint) -> Option<f64>,
    ) -> Result<f64, Skip> {
        let items = match select {
            Param::List(items) => items.as_ref(),
            other => std::slice::from_ref(other),
        };
        let mut param_value = None;
        let mut point_ref = None;
        for item in items {
            match item {
                Param::Typed(k, inner) if k.as_str() == "parameter_value" => {
                    if param_value.is_none() {
                        param_value = Some(num(inner)?);
                    }
                }
                // Some writers emit the parameter branch of the select as a
                // bare real (the schema's defined-type value) instead of the
                // typed `PARAMETER_VALUE(...)` form; both mean the same.
                Param::Real(value) => {
                    if param_value.is_none() {
                        param_value = Some(*value);
                    }
                }
                Param::Int(value) => {
                    if param_value.is_none() {
                        param_value = Some(*value as f64);
                    }
                }
                Param::Reference(pid) if point_ref.is_none() => {
                    point_ref = Some(*pid);
                }
                _ => {}
            }
        }
        let prefer_param = match master {
            "parameter" => param_value.is_some() || point_ref.is_none(),
            "cartesian" => point_ref.is_some(),
            _ => param_value.is_some(),
        };
        if prefer_param {
            if let Some(v) = param_value {
                return scaled_trim_parameter(shift, factor, v);
            }
        }
        if let Some(pid) = point_ref {
            let point = self.point_of(pid)?;
            if let Some(t) = project(point)
                && t.is_finite()
            {
                return Ok(t);
            }
            return Err(Skip::Bad("trim point projection failed"));
        }
        if let Some(v) = param_value {
            return scaled_trim_parameter(shift, factor, v);
        }
        Err(Skip::Bad("trim selection carries no value"))
    }

    fn mapped_trim_factor(&mut self, basis_id: u64, basis: &MappedCurve) -> (f64, f64) {
        match basis {
            MappedCurve::Line(_, magnitude) => (*magnitude, 0.0),
            MappedCurve::Circle(_) => (self.units.angle_to_rad, 0.0),
            MappedCurve::Ellipse(_) => (
                self.units.angle_to_rad,
                self.file.model.curve_shift(basis_id),
            ),
            // A parabola's parameter is a file length (the focal converts
            // with it); a hyperbola's is a dimensionless hyperbolic angle.
            MappedCurve::Parabola(_) => (self.units.length_to_mm, 0.0),
            MappedCurve::Hyperbola(_) => (1.0, 0.0),
            MappedCurve::Spline(_) => (1.0, 0.0),
            MappedCurve::Trimmed { basis, .. } => self.mapped_trim_factor(basis_id, basis),
            MappedCurve::Offset {
                basis, basis_id, ..
            } => self.mapped_trim_factor(*basis_id, basis),
        }
    }

    fn curve2_trim_factor(&mut self, basis_id: u64, basis: &Curve2) -> (f64, f64) {
        match basis {
            Curve2::Line(_) => (self.line2_magnitude(basis_id), 0.0),
            Curve2::Circle(_) => (self.units.angle_to_rad, 0.0),
            Curve2::Ellipse(_) => (
                self.units.angle_to_rad,
                self.file.model.curve_shift(basis_id),
            ),
            // The 2D conic records stay in the surface's own space: the
            // parabola parameter is a file length, the hyperbolic angle
            // dimensionless.
            Curve2::Parabola(_) => (self.units.length_to_mm, 0.0),
            Curve2::Hyperbola(_) => (1.0, 0.0),
            _ => (1.0, 0.0),
        }
    }

    fn line2_geometry(&mut self, line_id: u64) -> Option<(Point2<f64>, Vector2<f64>, f64)> {
        let entity = self.instances.get(&line_id)?.clone();
        if !entity.keyword.eq_ignore_ascii_case("line") {
            return None;
        }
        let pnt_id = ref_id(entity.params.get(1)).ok()?;
        let vec_id = ref_id(entity.params.get(2)).ok()?;
        let MappedPoint::P2(origin) = self.point_of(pnt_id).ok()? else {
            return None;
        };
        let vector = self.vector_of(vec_id).ok()?;
        let MappedDirection::D2(direction) = vector.orientation else {
            return None;
        };
        (vector.magnitude > 1e-12).then_some((origin, direction, vector.magnitude))
    }

    fn line2_magnitude(&mut self, line_id: u64) -> f64 {
        let Some(entity) = self.instances.get(&line_id).cloned() else {
            return 1.0;
        };
        let Some(vector_ref) = entity.params.get(2).and_then(|p| match p {
            Param::Reference(r) => Some(*r),
            _ => None,
        }) else {
            return 1.0;
        };
        match self.vector_of(vector_ref) {
            Ok(v) => v.magnitude.max(1e-12),
            Err(_) => 1.0,
        }
    }

    fn record_pcurve(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let basis_surface = ref_id(params.get(1))?;
        let representation = ref_id(params.get(2))?;
        self.file.pcurves.push(PcurveRecord {
            id,
            basis_surface,
            representation,
        });

        Ok(())
    }

    fn record_definitional_representation(
        &mut self,
        id: u64,
        params: &[Param],
    ) -> Result<(), Skip> {
        let items = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        let context = opt_ref(params.get(2))?;
        self.file
            .definitional_representations
            .push(DefinitionalRepresentationRecord { id, items, context });

        Ok(())
    }

    fn record_bound(&mut self, id: u64, params: &[Param], outer: bool) -> Result<(), Skip> {
        let bound = ref_id(params.get(1))?;
        let orientation = boolean(params.get(2))?;
        self.file.bounds.push(BoundRecord {
            id,
            bound,
            orientation,
            outer,
        });

        Ok(())
    }

    fn record_loop(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let edges = list(params.get(1))?
            .iter()
            .map(|p| ref_id(Some(p)))
            .collect::<Result<Vec<u64>, _>>()?;
        self.file.loops.push(LoopRecord { id, edges });

        Ok(())
    }

    fn record_vertex_loop(&mut self, id: u64, params: &[Param]) -> Result<(), Skip> {
        let vertex = ref_id(params.get(1))?;
        self.file.vertex_loops.push(VertexLoopRecord { id, vertex });

        Ok(())
    }
}

impl EntitySink for GeometryMapper {
    fn header(&mut self, keyword: &str, params: &[Param]) -> Result<(), StepError> {
        self.file
            .header
            .push((keyword.to_string(), params.to_vec()));
        Ok(())
    }

    fn entity(&mut self, entity: Entity) -> Result<(), StepError> {
        // Phase 1 only: buffer the instance and count it. Resolution happens
        // in `finalize`, so forward references are free during streaming.
        let keyword = entity.keyword;
        if let Some(count) = self.file.counts.get_mut(keyword) {
            *count += 1;
        } else {
            self.file.counts.insert(entity.keyword.to_string(), 1);
        }
        self.instances.insert(entity.id, entity);
        Ok(())
    }

    fn complex_entity(
        &mut self,
        id: u64,
        groups: &[(String, Vec<Param>)],
    ) -> Result<(), StepError> {
        self.file.complex_groups.insert(id, groups.to_vec());
        Ok(())
    }
}

/// Evaluates a mapped 3D curve at `t`, when the carrier supports it. The
/// trimmed wrapper evaluates its basis at the same basis parameter (the
/// window restricts the caller's domain).
pub(crate) fn mapped_curve_point(curve: &MappedCurve, t: f64) -> Option<Point3<f64>> {
    match curve {
        MappedCurve::Line(line, _) => Some(line.point(t)),
        MappedCurve::Circle(circle) => Some(circle.point(t)),
        MappedCurve::Ellipse(ellipse) => Some(ellipse.point(t)),
        MappedCurve::Parabola(parabola) => Some(parabola.point(t)),
        MappedCurve::Hyperbola(hyperbola) => Some(hyperbola.point(t)),
        MappedCurve::Spline(spline) => spline.point(t).ok(),
        MappedCurve::Trimmed { basis, .. } => mapped_curve_point(basis, t),
        MappedCurve::Offset { .. } => crate::brep::mapped_curve_to_curve3(curve)?.point(t).ok(),
    }
}

fn clamp_trim_domain(t1: f64, t2: f64, domain: (f64, f64)) -> (f64, f64) {
    let (lo, hi) = if domain.0 <= domain.1 {
        domain
    } else {
        (domain.1, domain.0)
    };
    if lo.is_finite() && hi.is_finite() {
        (t1.clamp(lo, hi), t2.clamp(lo, hi))
    } else {
        (t1, t2)
    }
}

fn scaled_trim_parameter(shift: f64, factor: f64, value: f64) -> Result<f64, Skip> {
    let t = shift + factor * value;
    if t.is_finite() {
        Ok(t)
    } else {
        Err(Skip::Bad("non-finite trimmed curve parameter"))
    }
}

/// Clamped degree-one knots for a polyline of `count` points at parameters
/// `0..=count-1`. End knots carry multiplicity two, interior knots
/// multiplicity one.
fn polyline_knots(count: usize) -> Vec<f64> {
    let mut knots = Vec::with_capacity(count + 2);
    knots.push(0.0);
    knots.push(0.0);
    for index in 1..count.saturating_sub(1) {
        knots.push(index as f64);
    }
    let last = count.saturating_sub(1) as f64;
    knots.push(last);
    knots.push(last);
    knots
}

fn normalize_trim(t1: f64, t2: f64, sense: bool, period: Option<f64>) -> (f64, f64, bool) {
    if let Some(p) = period
        && p.is_finite()
        && p > 0.0
        && t1.is_finite()
        && t2.is_finite()
    {
        let (start, end) = if sense { (t1, t2) } else { (t2, t1) };
        let start = start.rem_euclid(p);
        let mut end = end.rem_euclid(p);
        if end <= start + 1e-12 {
            end += p;
        }
        return (start, end, sense);
    }
    if t1 <= t2 {
        (t1, t2, sense)
    } else {
        (t2, t1, !sense)
    }
}

fn project_mapped_curve3(curve: &MappedCurve, p: Point3<f64>) -> Option<f64> {
    match curve {
        MappedCurve::Line(line, _) => Some((p - line.origin()).dot(&line.derivative())),
        MappedCurve::Circle(circle) => {
            let v = p - circle.center();
            Some(
                ocad_math::deterministic::atan2(v.dot(&circle.y_dir()), v.dot(&circle.x_dir()))
                    .rem_euclid(std::f64::consts::TAU),
            )
        }
        MappedCurve::Ellipse(ellipse) => {
            ocad_geom::project::curve_closest_point(ellipse, (0.0, std::f64::consts::TAU), p)
                .ok()
                .map(|(t, _)| t)
        }
        MappedCurve::Spline(spline) => {
            ocad_geom::project::curve_closest_point(spline, spline.domain(), p)
                .ok()
                .map(|(t, _)| t)
        }
        // Unbounded conics: closest parameter over a practical window (see
        // `project_curve2` for the window sizes).
        MappedCurve::Parabola(parabola) => {
            ocad_geom::project::curve_closest_point(parabola, (-1.0e3, 1.0e3), p)
                .ok()
                .map(|(t, _)| t)
        }
        MappedCurve::Hyperbola(hyperbola) => {
            ocad_geom::project::curve_closest_point(hyperbola, (-8.0, 8.0), p)
                .ok()
                .map(|(t, _)| t)
        }
        MappedCurve::Trimmed { basis, u1, u2, .. } => {
            let lo = u1.min(*u2);
            let hi = u1.max(*u2);
            project_mapped_curve3(basis, p).map(|t| t.clamp(lo, hi))
        }
        MappedCurve::Offset { basis, .. } => {
            let hint = project_mapped_curve3(basis, p);
            let curve = crate::brep::mapped_curve_to_curve3(curve)?;
            project_curve3(&curve, p, hint)
        }
    }
}

fn direction_or_err(direction: Vector3<f64>) -> Result<Vector3<f64>, Skip> {
    let norm = direction.norm();
    if !norm.is_finite() || norm <= 1e-12 {
        return Err(Skip::Bad("replica produced a zero direction"));
    }
    Ok(direction / norm)
}

fn mapped_curve_parameter_scale(curve: &MappedCurve, scale: f64) -> f64 {
    match curve {
        MappedCurve::Line(_, _) | MappedCurve::Parabola(_) => scale,
        MappedCurve::Trimmed { basis, .. } | MappedCurve::Offset { basis, .. } => {
            mapped_curve_parameter_scale(basis, scale)
        }
        _ => 1.0,
    }
}

fn replicate_curve(
    curve: &MappedCurve,
    transform: crate::assembly::Similarity3,
    depth: usize,
) -> Option<MappedCurve> {
    if depth > 16 {
        return None;
    }
    let scale = transform.scale;
    Some(match curve {
        MappedCurve::Line(line, magnitude) => MappedCurve::Line(
            Line3::try_new(
                transform.apply_point(line.origin()),
                direction_or_err(transform.apply_direction(line.derivative())).ok()?,
            )
            .ok()?,
            magnitude * scale,
        ),
        MappedCurve::Circle(circle) => MappedCurve::Circle(
            Circle3::try_new(
                transform.apply_point(circle.center()),
                direction_or_err(transform.apply_direction(circle.x_dir())).ok()?,
                direction_or_err(transform.apply_direction(circle.y_dir())).ok()?,
                circle.radius() * scale,
            )
            .ok()?,
        ),
        MappedCurve::Ellipse(ellipse) => MappedCurve::Ellipse(
            Ellipse3::try_new(
                transform.apply_point(ellipse.center()),
                direction_or_err(transform.apply_direction(ellipse.x_dir())).ok()?,
                direction_or_err(transform.apply_direction(ellipse.y_dir())).ok()?,
                ellipse.major_radius() * scale,
                ellipse.minor_radius() * scale,
            )
            .ok()?,
        ),
        MappedCurve::Parabola(parabola) => MappedCurve::Parabola(
            Parabola3::try_new_with_x(
                transform.apply_point(parabola.vertex()),
                direction_or_err(transform.apply_direction(parabola.normal())).ok()?,
                direction_or_err(transform.apply_direction(parabola.x_dir())).ok()?,
                parabola.focal() * scale,
            )
            .ok()?,
        ),
        MappedCurve::Hyperbola(hyperbola) => MappedCurve::Hyperbola(
            Hyperbola3::try_new(
                transform.apply_point(hyperbola.center()),
                direction_or_err(transform.apply_direction(hyperbola.x_dir())).ok()?,
                direction_or_err(transform.apply_direction(hyperbola.y_dir())).ok()?,
                hyperbola.major_radius() * scale,
                hyperbola.minor_radius() * scale,
            )
            .ok()?,
        ),
        MappedCurve::Spline(spline) => {
            let controls = spline
                .controls()
                .iter()
                .map(|control| {
                    let point = transform.apply_point(Point3::new(control.x, control.y, control.z));
                    Vector4::new(point.x, point.y, point.z, control.w)
                })
                .collect();
            MappedCurve::Spline(
                BSplineCurve::try_new(spline.degree(), spline.knots().to_vec(), controls).ok()?,
            )
        }
        MappedCurve::Trimmed {
            basis,
            u1,
            u2,
            sense,
        } => {
            let factor = mapped_curve_parameter_scale(basis, scale);
            MappedCurve::Trimmed {
                basis: Box::new(replicate_curve(basis, transform, depth + 1)?),
                u1: u1 * factor,
                u2: u2 * factor,
                sense: *sense,
            }
        }
        MappedCurve::Offset {
            basis,
            basis_id,
            distance,
            ref_dir,
        } => MappedCurve::Offset {
            basis: Box::new(replicate_curve(basis, transform, depth + 1)?),
            basis_id: *basis_id,
            distance: distance * scale,
            ref_dir: direction_or_err(transform.apply_direction(*ref_dir)).ok()?,
        },
    })
}

/// Closest parameter of `p` on a kernel curve. Bounded curves sweep and
/// refine with Newton on `(P - X) · P'`; unbounded curves refine from the
/// supplied basis parameter hint with the same root.
pub(crate) fn project_curve3(
    curve: &ocad_brep::Curve3,
    p: Point3<f64>,
    hint: Option<f64>,
) -> Option<f64> {
    let (lo, hi) = curve.domain();
    if lo.is_finite() && hi.is_finite() {
        return project_curve3_in_range(curve, p, lo, hi);
    }
    let hint = hint?;
    let (search_lo, search_hi) = (hint - 10.0, hint + 10.0);
    let best_distance = (curve.point(hint).ok()? - p).norm();
    refine_curve3_parameter(curve, p, search_lo, search_hi, hint, best_distance)
}

/// Closest parameter of `p` on `curve` restricted to `[lo, hi]`. Used when a
/// trimmed carrier's window lies outside the basis curve's own domain (for
/// example a circle window crossing the seam above one turn).
pub(crate) fn project_curve3_in_range(
    curve: &ocad_brep::Curve3,
    p: Point3<f64>,
    lo: f64,
    hi: f64,
) -> Option<f64> {
    if !(lo.is_finite() && hi.is_finite()) || hi < lo {
        return None;
    }
    let span = hi - lo;
    let mut best_t = lo;
    let mut best_distance = f64::INFINITY;
    if span > 0.0 {
        const STEPS: usize = 64;
        for index in 0..=STEPS {
            let t = lo + span * index as f64 / STEPS as f64;
            let distance = (curve.point(t).ok()? - p).norm();
            if distance < best_distance {
                best_distance = distance;
                best_t = t;
            }
        }
    } else {
        best_distance = (curve.point(lo).ok()? - p).norm();
    }
    refine_curve3_parameter(curve, p, lo, hi, best_t, best_distance)
}

fn refine_curve3_parameter(
    curve: &ocad_brep::Curve3,
    p: Point3<f64>,
    search_lo: f64,
    search_hi: f64,
    mut best_t: f64,
    mut best_distance: f64,
) -> Option<f64> {
    let span = search_hi - search_lo;
    let mut t = best_t;
    for _ in 0..24 {
        let point = curve.point(t).ok()?;
        let d1 = curve.derivative(t).ok()?;
        let d2 = curve.second_derivative(t).ok()?;
        let g = (point - p).dot(&d1);
        let slope = d1.dot(&d1) + (point - p).dot(&d2);
        if slope.abs() < 1e-30 {
            break;
        }
        let delta = if span > 0.0 {
            (g / slope).clamp(-span, span)
        } else {
            0.0
        };
        t = (t - delta).clamp(search_lo, search_hi);
        let distance = (curve.point(t).ok()? - p).norm();
        if distance <= best_distance {
            best_distance = distance;
            best_t = t;
        }
        if delta.abs() < 1e-14 * span.max(1.0) {
            break;
        }
    }
    Some(best_t)
}

fn project_curve2(curve: &Curve2, p: nalgebra::Point2<f64>) -> Option<f64> {
    match curve {
        Curve2::Line(line) => Some((p - line.origin()).dot(&line.derivative())),
        Curve2::Circle(circle) => {
            let v = p - circle.center();
            Some(
                ocad_math::deterministic::atan2(v.dot(&circle.y_dir()), v.dot(&circle.x_dir()))
                    .rem_euclid(std::f64::consts::TAU),
            )
        }
        Curve2::Ellipse(ellipse) => minimize_2d_parameter(0.0, std::f64::consts::TAU, |u| {
            let q = ellipse.point(u);
            (q - p).norm_squared()
        }),
        Curve2::Spline(spline) => {
            let (t0, t1) = spline.domain();
            minimize_2d_parameter(t0, t1, |u| {
                spline
                    .point(u)
                    .map(|q| (nalgebra::Point2::new(q.x, q.y) - p).norm_squared())
                    .unwrap_or(f64::INFINITY)
            })
        }
        Curve2::Trimmed(trimmed) => {
            let lo = trimmed.u1.min(trimmed.u2);
            let hi = trimmed.u1.max(trimmed.u2);
            project_curve2(&trimmed.basis, p).map(|t| t.clamp(lo, hi))
        }
        // Unbounded conics: closest parameter over a practical window (the
        // parabola parameter is a length, the hyperbolic angle dimensionless
        // with cosh(8) ~ 1.5e3 radii out).
        Curve2::Parabola(parabola) => minimize_2d_parameter(-1.0e3, 1.0e3, |u| {
            let q = parabola.point(u);
            (q - p).norm_squared()
        }),
        Curve2::Hyperbola(hyperbola) => minimize_2d_parameter(-8.0, 8.0, |u| {
            let q = hyperbola.point(u);
            (q - p).norm_squared()
        }),
        Curve2::Offset(_) => {
            let (t0, t1) = curve.domain();
            let (lo, hi) = if t0.is_finite() && t1.is_finite() && t1 > t0 {
                (t0, t1)
            } else {
                (-1.0e3, 1.0e3)
            };
            minimize_2d_parameter(lo, hi, |u| {
                let q = curve.point(u);
                (q - p).norm_squared()
            })
        }
    }
}

fn minimize_2d_parameter(lo: f64, hi: f64, cost: impl Fn(f64) -> f64) -> Option<f64> {
    if hi <= lo || !lo.is_finite() || !hi.is_finite() {
        return None;
    }
    const SAMPLES: usize = 128;
    let mut best_t = lo;
    let mut best_c = f64::INFINITY;
    let mut best_i = 0usize;
    let mut values = Vec::with_capacity(SAMPLES + 1);
    for i in 0..=SAMPLES {
        let t = lo + (hi - lo) * i as f64 / SAMPLES as f64;
        values.push(t);
        let c = cost(t);
        if c < best_c {
            best_c = c;
            best_i = i;
            best_t = t;
        }
    }
    let mut a = if best_i == 0 { lo } else { values[best_i - 1] };
    let mut b = if best_i == SAMPLES {
        hi
    } else {
        values[best_i + 1]
    };
    let phi = (5.0_f64.sqrt() - 1.0) / 2.0;
    let mut c = b - phi * (b - a);
    let mut d = a + phi * (b - a);
    let mut fc = cost(c);
    let mut fd = cost(d);
    for _ in 0..50 {
        if (b - a).abs() <= 1e-13 * (hi - lo).max(1.0) {
            break;
        }
        if fc < fd {
            b = d;
            d = c;
            fd = fc;
            c = b - phi * (b - a);
            fc = cost(c);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + phi * (b - a);
            fd = cost(d);
        }
    }
    let t = 0.5 * (a + b);
    Some(if cost(t) <= best_c { t } else { best_t })
}

/// Recognized geometry forms this slice does not convert (counted, not
/// mapped): other B-spline variants, swept-surface subtypes, replicas,
/// and trimmed curves.
/// Whether the entity groups name an implicit B-spline surface subtype.
fn is_implicit_spline_surface(groups: &[&str]) -> bool {
    groups.iter().any(|group| {
        matches!(
            *group,
            "quasi_uniform_surface"
                | "uniform_surface"
                | "quasi_uniform_b_spline_surface"
                | "uniform_b_spline_surface"
                | "bezier_surface"
        )
    })
}

fn is_unsupported_geometry(groups: &[&str]) -> bool {
    let has = |name: &str| groups.contains(&name);
    // Bare `b_spline_curve` / `b_spline_surface` stay unsupported: the
    // abstract groups carry no knots of their own (their subtypes
    // quasi-uniform, uniform and bezier map above).
    has("b_spline_curve") || has("b_spline_surface") || has("swept_surface")
}

/// Drops the `name` slots a record may carry around the schema
/// attributes: a leading string parameter and a trailing string parameter
/// (complex instances concatenate every group verbatim, and writers
/// disagree on where the inherited `name` lands). Used by the B-spline
/// curve and surface mappings, whose layouts are fixed once the names
/// are gone.
fn strip_name_slots(params: &[Param]) -> &[Param] {
    let is_name_slot = |p: &Param| matches!(p, Param::Str(_) | Param::Unset);
    let mut s = params;
    if s.first().is_some_and(is_name_slot) {
        s = &s[1..];
    }
    if s.last().is_some_and(is_name_slot) {
        s = &s[..s.len() - 1];
    }
    s
}

fn text_at(params: &[Param], index: usize) -> Option<String> {
    match params.get(index) {
        Some(Param::Str(value)) if !value.trim().is_empty() => Some(value.to_string()),
        _ => None,
    }
}

fn operand_ref(param: Option<&Param>) -> Result<u64, Skip> {
    match param.ok_or(ParamAccess)? {
        Param::Reference(id) => Ok(*id),
        Param::Typed(_, inner) => operand_ref(Some(inner)),
        _ => Err(ParamAccess.into()),
    }
}

fn reference_list(param: Option<&Param>) -> Result<Vec<u64>, ParamAccess> {
    let items = list(param)?;
    let mut out = Vec::new();
    for item in items {
        collect_references(item, &mut out);
    }
    Ok(out)
}

pub(crate) fn list(p: Option<&Param>) -> Result<&[Param], ParamAccess> {
    match p.ok_or(ParamAccess)? {
        Param::List(items) => Ok(items),
        _ => Err(ParamAccess),
    }
}

pub(crate) fn num(p: &Param) -> Result<f64, ParamAccess> {
    match p {
        Param::Real(v) => Ok(*v),
        Param::Int(v) => Ok(*v as f64),
        _ => Err(ParamAccess),
    }
}

fn cartesian_point_from_params(params: &[Param], length_to_mm: f64) -> Result<MappedPoint, Skip> {
    if let Some(param) = params.get(1) {
        match param {
            Param::Coords2(values) => {
                if !values.iter().all(|value| value.is_finite()) {
                    return Err(Skip::Bad("non-finite coordinate"));
                }
                return Ok(MappedPoint::P2(Point2::new(values[0], values[1])));
            }
            Param::Coords3(values) => {
                if !values.iter().all(|value| value.is_finite()) {
                    return Err(Skip::Bad("non-finite coordinate"));
                }
                let scaled = [
                    values[0] * length_to_mm,
                    values[1] * length_to_mm,
                    values[2] * length_to_mm,
                ];
                if scaled.iter().any(|value| !value.is_finite()) {
                    return Err(Skip::Bad("non-finite coordinate"));
                }
                return Ok(MappedPoint::P3(Point3::new(
                    scaled[0], scaled[1], scaled[2],
                )));
            }
            _ => {}
        }
    }
    let coords = list(params.get(1))?;
    let coordinate = |index: usize| -> Result<f64, Skip> {
        let value = num(&coords[index])?;
        if !value.is_finite() {
            return Err(Skip::Bad("non-finite coordinate"));
        }
        Ok(value)
    };
    match coords.len() {
        // 2D points are pcurve parameters, not lengths: they stay in the
        // surface's own parameter space.
        2 => Ok(MappedPoint::P2(Point2::new(coordinate(0)?, coordinate(1)?))),
        3 => {
            let scaled = [
                coordinate(0)? * length_to_mm,
                coordinate(1)? * length_to_mm,
                coordinate(2)? * length_to_mm,
            ];
            if scaled.iter().any(|value| !value.is_finite()) {
                return Err(Skip::Bad("non-finite coordinate"));
            }
            Ok(MappedPoint::P3(Point3::new(
                scaled[0], scaled[1], scaled[2],
            )))
        }
        _ => Err(Skip::Bad("point with unsupported dimension")),
    }
}

fn direction_from_ratios2(x: f64, y: f64) -> Result<MappedDirection, Skip> {
    let v = Vector2::new(x, y);
    if !v.iter().all(|value| value.is_finite()) {
        return Err(Skip::Bad("non-finite direction"));
    }
    let norm = v.norm();
    if !norm.is_finite() {
        return Err(Skip::Bad("non-finite direction"));
    }
    if norm < 1e-12 {
        return Err(Skip::Bad("zero-length direction"));
    }
    Ok(MappedDirection::D2(v / norm))
}

fn direction_from_ratios3(x: f64, y: f64, z: f64) -> Result<MappedDirection, Skip> {
    let v = Vector3::new(x, y, z);
    if !v.iter().all(|value| value.is_finite()) {
        return Err(Skip::Bad("non-finite direction"));
    }
    let norm = v.norm();
    if !norm.is_finite() {
        return Err(Skip::Bad("non-finite direction"));
    }
    if norm < 1e-12 {
        return Err(Skip::Bad("zero-length direction"));
    }
    Ok(MappedDirection::D3(v / norm))
}

fn direction_from_params(params: &[Param]) -> Result<MappedDirection, Skip> {
    if let Some(param) = params.get(1) {
        match param {
            Param::Coords2(values) => {
                return direction_from_ratios2(values[0], values[1]);
            }
            Param::Coords3(values) => {
                return direction_from_ratios3(values[0], values[1], values[2]);
            }
            _ => {}
        }
    }
    let ratios = list(params.get(1))?;
    // Check the magnitude before normalizing: a zero-length direction
    // normalizes to NaN, which would slip past the finite checks.
    match ratios.len() {
        2 => {
            let v = Vector2::new(num(&ratios[0])?, num(&ratios[1])?);
            if !v.iter().all(|value| value.is_finite()) {
                return Err(Skip::Bad("non-finite direction"));
            }
            let norm = v.norm();
            if !norm.is_finite() {
                return Err(Skip::Bad("non-finite direction"));
            }
            if norm < 1e-12 {
                return Err(Skip::Bad("zero-length direction"));
            }
            Ok(MappedDirection::D2(v / norm))
        }
        3 => {
            let v = Vector3::new(num(&ratios[0])?, num(&ratios[1])?, num(&ratios[2])?);
            if !v.iter().all(|value| value.is_finite()) {
                return Err(Skip::Bad("non-finite direction"));
            }
            let norm = v.norm();
            if !norm.is_finite() {
                return Err(Skip::Bad("non-finite direction"));
            }
            if norm < 1e-12 {
                return Err(Skip::Bad("zero-length direction"));
            }
            Ok(MappedDirection::D3(v / norm))
        }
        _ => Err(Skip::Bad("direction with unsupported dimension")),
    }
}

/// Positional numeric argument.
pub(crate) fn arg_num(params: &[Param], index: usize) -> Result<f64, ParamAccess> {
    num(params.get(index).ok_or(ParamAccess)?)
}

/// A B-spline degree attribute: a positive whole number.
/// Knot multiplicities and knot values synthesized for an implicit
/// B-spline subtype (`uniform`, `quasi-uniform` or Bezier) with `count`
/// control points and the given `degree`.
fn implicit_spline_knots(
    degree: usize,
    count: usize,
    quasi: bool,
    bezier: bool,
    degree_error: &'static str,
    overflow_error: &'static str,
) -> Result<(Vec<i64>, Vec<f64>), Skip> {
    if bezier {
        if degree.checked_add(1) != Some(count) {
            return Err(Skip::Bad("bezier control count"));
        }
        let mult = i64::try_from(count).map_err(|_| Skip::Bad("bezier control count"))?;
        return Ok((vec![mult, mult], vec![0.0, 1.0]));
    }
    if count <= degree {
        return Err(Skip::Bad(degree_error));
    }
    let (mults, nb_knots) = if quasi {
        // count - degree + 1 knots one apart, degree + 1 at the two ends.
        let nb_knots = count - degree + 1;
        let mut mults = vec![1i64; nb_knots];
        let mult = i64::try_from(degree + 1).map_err(|_| Skip::Bad("spline degree"))?;
        mults[0] = mult;
        mults[nb_knots - 1] = mult;
        (mults, nb_knots)
    } else {
        // count + degree + 1 knots one apart, multiplicity 1 each.
        let nb_knots = count
            .checked_add(degree)
            .and_then(|value| value.checked_add(1))
            .ok_or(Skip::Bad(overflow_error))?;
        (vec![1i64; nb_knots], nb_knots)
    };
    let knots = (0..nb_knots).map(|k| k as f64).collect();
    Ok((mults, knots))
}

/// Positive finite scale of a replica transformation operator.
fn operator_scale(
    attrs: &crate::assembly::OperatorAttributes,
    error: &'static str,
) -> Result<f64, Skip> {
    let scale = match attrs.scale.as_ref() {
        Some(Param::Real(value)) => *value,
        Some(Param::Int(value)) => *value as f64,
        _ => 1.0,
    };
    if !scale.is_finite() || scale <= 0.0 {
        return Err(Skip::Bad(error));
    }
    Ok(scale)
}

fn spline_degree(p: &Param) -> Result<usize, Skip> {
    let value = num(p).map_err(|_| Skip::Bad("spline degree"))?;
    if !value.is_finite() || value < 1.0 || value.fract().abs() > 1e-9 {
        return Err(Skip::Bad("spline degree"));
    }
    Ok(value as usize)
}

/// Parses the optional `pnindex` list of a tessellated face into zero-based
/// `COORDINATES_LIST` point indices; empty when the attribute is unset.
fn face_point_index(p: Option<&Param>) -> Result<Vec<usize>, Skip> {
    match p {
        None | Some(Param::Unset) | Some(Param::Derived) => Ok(Vec::new()),
        Some(Param::List(items)) => items
            .iter()
            .map(|item| {
                let value = num(item).map_err(|_| Skip::Bad("tessellated point index"))?;
                if !value.is_finite() || value < 1.0 || value.fract().abs() > 1e-9 {
                    return Err(Skip::Bad("tessellated point index"));
                }
                usize::try_from(value as u64)
                    .map_err(|_| Skip::Bad("tessellated point index"))
                    .map(|v| v - 1)
            })
            .collect(),
        Some(_) => Err(Skip::Bad("tessellated point index")),
    }
}

/// Parses a one-based tessellated point-index list into zero-based indices.
fn tessellated_index_list(p: Option<&Param>) -> Result<Vec<u32>, Skip> {
    face_point_index(p)?
        .into_iter()
        .map(|index| u32::try_from(index).map_err(|_| Skip::Bad("tessellated point index")))
        .collect()
}

/// Parses an optional `LOGICAL` attribute, mapping unknown to absent.
fn opt_logical(p: Option<&Param>) -> Option<bool> {
    match p {
        Some(Param::Enumeration(v)) if &**v == "t" => Some(true),
        Some(Param::Enumeration(v)) if &**v == "f" => Some(false),
        _ => None,
    }
}

/// Parses a list of integer index rows (triangles, strips or fans) from a
/// tessellated face attribute.
fn tessellated_rows(p: Option<&Param>) -> Result<Vec<Vec<usize>>, Skip> {
    let rows = match p {
        Some(Param::List(items)) => items,
        _ => return Ok(Vec::new()),
    };
    let mut out = Vec::with_capacity(rows.len());
    for row in rows {
        if matches!(row, Param::Unset | Param::Derived) {
            out.push(Vec::new());
            continue;
        }
        let row = list(Some(row)).map_err(|_| Skip::Bad("tessellated index row"))?;
        let mut values = Vec::with_capacity(row.len());
        for item in row {
            let value = num(item).map_err(|_| Skip::Bad("tessellated corner index"))?;
            if !value.is_finite() || value < 1.0 || value.fract().abs() > 1e-9 {
                return Err(Skip::Bad("tessellated corner index"));
            }
            values.push(
                usize::try_from(value as u64).map_err(|_| Skip::Bad("tessellated corner index"))?,
            );
        }
        out.push(values);
    }
    Ok(out)
}

/// Parses a tessellated face's declared `pnmax` bound, keeping only
/// non-negative integer values.
fn tessellated_pnmax(p: Option<&Param>) -> Option<u32> {
    let value = num(p?).ok()?;
    if !value.is_finite() || value < 0.0 || value.fract().abs() > 1e-9 {
        return None;
    }
    u32::try_from(value.round() as u64).ok()
}

/// Parses the normal table: one normal for the whole face or one per mesh
/// node, each with three finite components. Unsupported tables are ignored.
fn tessellated_normals(p: Option<&Param>, node_count: usize) -> Vec<[f64; 3]> {
    let Some(Param::List(rows)) = p else {
        return Vec::new();
    };
    if rows.is_empty() || (rows.len() != 1 && rows.len() != node_count) {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(rows.len());
    for row in rows {
        let Param::List(values) = row else {
            return Vec::new();
        };
        if values.len() != 3 {
            return Vec::new();
        }
        let mut normal = [0.0; 3];
        for (slot, item) in values.iter().enumerate() {
            let Ok(value) = num(item) else {
                return Vec::new();
            };
            if !value.is_finite() {
                return Vec::new();
            }
            normal[slot] = value;
        }
        out.push(normal);
    }
    out
}

/// Maps a one-based triangle corner index through the face's `pnindex`
/// (when present) to a zero-based coordinate-list point index.
/// Expands one triangulated-face strip into consistently wound triangles.
pub(crate) fn triangle_strip_indices<T: Copy>(strip: &[T]) -> Vec<[T; 3]> {
    let mut triangles = Vec::new();
    for k in 2..strip.len() {
        if k % 2 == 0 {
            triangles.push([strip[k - 2], strip[k - 1], strip[k]]);
        } else {
            triangles.push([strip[k - 1], strip[k - 2], strip[k]]);
        }
    }
    triangles
}

fn resolve_tessellated_corner(
    pnindex: &[usize],
    node_count: usize,
    corner: usize,
) -> Option<usize> {
    let node = corner.checked_sub(1)?;
    if node >= node_count {
        return None;
    }
    if pnindex.is_empty() {
        Some(node)
    } else {
        pnindex.get(node).copied()
    }
}

/// Exact geometric degeneracy: coincident corners or a zero cross product.
/// Tiny but nonzero triangles are preserved.
pub(crate) fn tessellated_triangle_is_degenerate(
    a: Point3<f64>,
    b: Point3<f64>,
    c: Point3<f64>,
) -> bool {
    if a == b || b == c || a == c {
        return true;
    }
    let cross = (b - a).cross(&(c - a));
    cross.x == 0.0 && cross.y == 0.0 && cross.z == 0.0
}

pub(crate) fn ref_id(p: Option<&Param>) -> Result<u64, ParamAccess> {
    match p.ok_or(ParamAccess)? {
        Param::Reference(id) => Ok(*id),
        _ => Err(ParamAccess),
    }
}

pub(crate) fn opt_ref(p: Option<&Param>) -> Result<Option<u64>, ParamAccess> {
    match p {
        None | Some(Param::Unset) | Some(Param::Derived) => Ok(None),
        Some(Param::Reference(id)) => Ok(Some(*id)),
        Some(_) => Err(ParamAccess),
    }
}

pub(crate) fn boolean(p: Option<&Param>) -> Result<bool, ParamAccess> {
    match p.ok_or(ParamAccess)? {
        Param::Enumeration(v) if &**v == "t" => Ok(true),
        Param::Enumeration(v) if &**v == "f" => Ok(false),
        _ => Err(ParamAccess),
    }
}

fn transition_code(p: Option<&Param>) -> Result<TransitionCode, Skip> {
    let token = match p {
        Some(Param::Enumeration(token)) => token.to_ascii_uppercase(),
        _ => return Err(Skip::Bad("transition code is not an enumeration")),
    };
    match token.as_str() {
        "DISCONTINUOUS" => Ok(TransitionCode::Discontinuous),
        "CONTINUOUS" => Ok(TransitionCode::Continuous),
        "CONT_SAME_GRADIENT" => Ok(TransitionCode::ContSameGradient),
        "CONT_SAME_GRADIENT_SAME_CURVATURE" => Ok(TransitionCode::ContSameGradientSameCurvature),
        _ => Err(Skip::Bad("transition code is not recognized")),
    }
}

/// Knot multiplicities (integers) and knot values, validated pairwise.
fn mult_list(p: &Param) -> Result<Vec<i64>, ParamAccess> {
    match p {
        Param::List(items) => items
            .iter()
            .map(|item| match item {
                Param::Int(v) => Ok(*v),
                _ => Err(ParamAccess),
            })
            .collect(),
        _ => Err(ParamAccess),
    }
}

fn knot_list(p: &Param) -> Result<Vec<f64>, ParamAccess> {
    match p {
        Param::List(items) => items.iter().map(num).collect(),
        _ => Err(ParamAccess),
    }
}

/// Expands multiplicities into the full knot vector; clamped-end excess
/// multiplicities fail later in `BSplineCurve::try_new` (tolerant
/// epsilon-merging remains an open question). The multiplicity bound guards
/// against pathological files allocating huge vectors.
fn expand_knots(mults: Vec<i64>, knots: Vec<f64>) -> Result<Vec<f64>, ParamAccess> {
    if mults.len() != knots.len() {
        return Err(ParamAccess);
    }
    let mut expanded = Vec::new();
    for (mult, knot) in mults.into_iter().zip(knots) {
        if !(0..=10000).contains(&mult) {
            return Err(ParamAccess);
        }
        for _ in 0..mult {
            expanded.push(knot);
        }
    }
    Ok(expanded)
}

/// One Boehm knot-insertion step on a flat knot vector and homogeneous
/// poles. Unlike interior insertion, clamping needs the endpoint
/// multiplicity to reach `degree + 1`, so the final step duplicates the
/// boundary pole instead of refusing at multiplicity `degree`.
fn insert_knot_copy(
    degree: usize,
    poles: &mut Vec<Vector4<f64>>,
    flat: &mut Vec<f64>,
    u: f64,
) -> bool {
    let p = degree;
    let Some(last) = flat.len().checked_sub(1) else {
        return false;
    };
    if last <= p || poles.len() < p + 1 {
        return false;
    }
    let k = if u >= flat[last] {
        last - 1
    } else {
        let mut k = 0usize;
        while k + 1 < last && flat.get(k + 1).is_some_and(|&x| x <= u) {
            k += 1;
        }
        k
    };
    if k < p {
        return false;
    }
    let Some(window) = flat.get(k + 1 - p..=k) else {
        return false;
    };
    let s = window.iter().filter(|&&x| x == u).count();
    if s > p {
        return false;
    }
    let Some(prefix) = poles.get(..=k - p) else {
        return false;
    };
    let mut q = Vec::with_capacity(poles.len() + 1);
    q.extend_from_slice(prefix);
    for i in (k - p + 1)..=(k - s) {
        let Some(&left_knot) = flat.get(i) else {
            return false;
        };
        let Some(&right_knot) = flat.get(i + p) else {
            return false;
        };
        let denom = right_knot - left_knot;
        let alpha = if denom != 0.0 {
            (u - left_knot) / denom
        } else {
            0.0
        };
        let Some(&left) = poles.get(i - 1) else {
            return false;
        };
        let Some(&right) = poles.get(i) else {
            return false;
        };
        q.push(left * (1.0 - alpha) + right * alpha);
    }
    let Some(suffix) = poles.get(k - s..) else {
        return false;
    };
    q.extend_from_slice(suffix);
    *poles = q;
    flat.insert(k + 1, u);
    true
}

/// Clamps an unclamped B-spline curve over its natural domain `[u_p, u_n]`
/// to the same curve with clamped ends (exact knot insertion: insert the
/// domain-end knots to multiplicity `degree + 1`, then drop the knots and
/// poles outside the domain). Already-clamped input is returned unchanged.
/// Controls are raw `(x, y, z, weight)` values.
fn clamp_bspline_knots(
    degree: usize,
    mut flat: Vec<f64>,
    controls: Vec<Vector4<f64>>,
) -> Option<(Vec<f64>, Vec<Vector4<f64>>)> {
    if flat.windows(2).any(|w| w[0] > w[1]) {
        return None;
    }
    let n = controls.len();
    let expected = n
        .checked_add(degree)
        .and_then(|value| value.checked_add(1))?;
    if degree == 0 || n == 0 || flat.len() != expected {
        return None;
    }
    let lo = *flat.get(degree)?;
    let hi = *flat.get(n)?;
    if !(lo.is_finite() && hi.is_finite() && lo < hi) {
        return None;
    }
    let clamped_start = flat
        .get(..=degree)
        .is_some_and(|head| head.iter().all(|&k| k == lo));
    let clamped_end = flat
        .get(n..)
        .is_some_and(|tail| tail.iter().all(|&k| k == hi));
    if clamped_start && clamped_end {
        return Some((flat, controls));
    }
    let mut poles: Vec<Vector4<f64>> = controls
        .iter()
        .map(|c| Vector4::new(c.w * c.x, c.w * c.y, c.w * c.z, c.w))
        .collect();
    let target = degree + 1;
    for boundary in [lo, hi] {
        let mut guard = 0usize;
        while flat.iter().filter(|&&k| k == boundary).count() < target {
            if guard > degree + 2 || !insert_knot_copy(degree, &mut poles, &mut flat, boundary) {
                return None;
            }
            guard += 1;
        }
    }
    let left = flat.iter().filter(|&&k| k < lo).count();
    let right = flat.iter().filter(|&&k| k > hi).count();
    let knots_end = flat.len().checked_sub(right)?;
    let poles_end = poles.len().checked_sub(right)?;
    if left > knots_end || left > poles_end {
        return None;
    }
    let knots = flat.get(left..knots_end)?.to_vec();
    let kept = poles.get(left..poles_end)?;
    if knots.len() != kept.len() + degree + 1 {
        return None;
    }
    let mut out = Vec::with_capacity(kept.len());
    for h in kept {
        if !(h.w.is_finite() && h.w > 0.0) {
            return None;
        }
        out.push(Vector4::new(h.x / h.w, h.y / h.w, h.z / h.w, h.w));
    }
    Some((knots, out))
}

/// Clamped tensor-product surface result: the two knot vectors and the
/// row-major control grid.
type ClampedSurface = (Vec<f64>, Vec<f64>, Vec<Vector4<f64>>);

/// Clamps both parameter directions of a tensor-product B-spline surface
/// (rows in ocad geometry order: each row is fixed v over u).
fn clamp_bspline_surface_knots(
    degree_u: usize,
    degree_v: usize,
    knots_u: Vec<f64>,
    knots_v: Vec<f64>,
    n_u: usize,
    n_v: usize,
    controls: &[Vector4<f64>],
) -> Option<ClampedSurface> {
    if n_u == 0 || n_v == 0 || controls.len() != n_u * n_v {
        return None;
    }
    let mut rows = Vec::with_capacity(n_v);
    let mut new_knots_u = None;
    for j in 0..n_v {
        let row = controls.get(j * n_u..(j + 1) * n_u)?.to_vec();
        let (knots, row) = clamp_bspline_knots(degree_u, knots_u.clone(), row)?;
        if let Some(expected) = &new_knots_u {
            if *expected != knots {
                return None;
            }
        } else {
            new_knots_u = Some(knots);
        }
        rows.push(row);
    }
    let new_n_u = rows.first()?.len();
    let mut columns = Vec::with_capacity(new_n_u);
    let mut new_knots_v = None;
    for i in 0..new_n_u {
        let column: Vec<Vector4<f64>> = rows
            .iter()
            .map(|row| row.get(i).copied())
            .collect::<Option<Vec<_>>>()?;
        let (knots, column) = clamp_bspline_knots(degree_v, knots_v.clone(), column)?;
        if let Some(expected) = &new_knots_v {
            if *expected != knots {
                return None;
            }
        } else {
            new_knots_v = Some(knots);
        }
        columns.push(column);
    }
    let new_n_v = columns.first()?.len();
    let mut output = Vec::with_capacity(new_n_u * new_n_v);
    for j in 0..new_n_v {
        for column in &columns {
            output.push(*column.get(j)?);
        }
    }
    Some((new_knots_u?, new_knots_v?, output))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::parser::Driver;
    use crate::test_support::{dir, i, parse_text_result as parse_text, placement, pt, r, rr};

    /// Builds a `Param::Real`.
    /// Builds a `Param::Int`.
    /// Builds a `Param::Reference`.
    fn pt2(id: u64, x: f64, y: f64) -> Entity {
        Entity {
            id,
            keyword: "cartesian_point",
            params: vec![Param::Str("".into()), Param::List(vec![r(x), r(y)].into())].into(),
        }
    }

    fn dir2(id: u64, x: f64, y: f64) -> Entity {
        Entity {
            id,
            keyword: "direction",
            params: vec![Param::Str("".into()), Param::List(vec![r(x), r(y)].into())].into(),
        }
    }

    fn placement2(id: u64, loc: u64, ref_dir: Option<u64>) -> Entity {
        Entity {
            id,
            keyword: "axis2_placement_2d",
            params: vec![
                Param::Str("".into()),
                rr(loc),
                ref_dir.map(rr).unwrap_or(Param::Unset),
            ]
            .into(),
        }
    }

    /// Feeds entities through the mapper directly, then finalizes.
    fn run(entities: &[Entity]) -> Result<MappedFile, StepError> {
        let mut mapper = GeometryMapper::new();
        for e in entities {
            mapper.entity(e.clone())?;
        }
        mapper.finalize()
    }

    #[test]
    fn two_d_geometry_maps_into_parameter_space() {
        let file = run(&[
            pt2(1, 1.0, 2.0),
            dir2(2, 0.0, -2.0),
            Entity {
                id: 3,
                keyword: "vector",
                params: vec![Param::Str("".into()), rr(2), r(3.0)].into(),
            },
            Entity {
                id: 4,
                keyword: "line",
                params: vec![Param::Str("".into()), rr(1), rr(3)].into(),
            },
            placement2(5, 1, Some(2)),
            Entity {
                id: 6,
                keyword: "circle",
                params: vec![Param::Str("".into()), rr(5), r(4.5)].into(),
            },
            Entity {
                id: 7,
                keyword: "ellipse",
                params: vec![Param::Str("".into()), rr(5), r(2.0), r(5.0)].into(),
            },
        ])
        .unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(file.model.sizes2d(), (1, 3));
        let frame = file.model.frame2d(5).unwrap();
        assert_eq!(frame.origin, Point2::new(1.0, 2.0));
        assert!((frame.x - Vector2::new(0.0, -1.0)).norm() < 1e-12);
        assert!((frame.y - Vector2::new(1.0, 0.0)).norm() < 1e-12);
        // The vector magnitude 3 scales the parameter, so the line is its
        // degree-1 segment over the unit range: p(t) = (1,2) + (0,-6) t.
        let Some(Curve2::Spline(line)) = file.model.curve2d(4) else {
            panic!("expected 2D line segment");
        };
        let p = |t: f64| {
            let q = line.point(t).unwrap();
            Point2::new(q.x, q.y)
        };
        assert_eq!(p(0.0), Point2::new(1.0, 2.0));
        assert_eq!(p(1.0), Point2::new(1.0, -1.0));
        let q = p(1.0 / 3.0);
        assert!((q.x - 1.0).abs() < 1e-12 && (q.y - 1.0).abs() < 1e-12);
        let Some(Curve2::Circle(circle)) = file.model.curve2d(6) else {
            panic!("expected 2D circle");
        };
        assert_eq!(circle.center(), Point2::new(1.0, 2.0));
        assert!((circle.radius() - 4.5).abs() < 1e-12);
        assert!((circle.x_dir() - Vector2::new(0.0, -1.0)).norm() < 1e-12);
        assert!((circle.y_dir() - Vector2::new(1.0, 0.0)).norm() < 1e-12);
        // Larger second semi-axis swaps the frame by a -90 degree turn so
        // the major axis is first; the point set stays the same.
        let Some(Curve2::Ellipse(ellipse)) = file.model.curve2d(7) else {
            panic!("expected 2D ellipse");
        };
        assert!((ellipse.major_radius() - 5.0).abs() < 1e-12);
        assert!((ellipse.minor_radius() - 2.0).abs() < 1e-12);
        assert!((ellipse.x_dir() - Vector2::new(-1.0, 0.0)).norm() < 1e-12);
        assert!((ellipse.y_dir() - Vector2::new(0.0, -1.0)).norm() < 1e-12);
        let p = ellipse.point(std::f64::consts::FRAC_PI_2);
        assert!((p - Point2::new(1.0, 0.0)).norm() < 1e-12, "{p:?}");
    }

    #[test]
    fn two_d_spline_keeps_parameter_values_and_units() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n\
#3=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);\n\
#4=( CONVERSION_BASED_UNIT('INCH',#3) LENGTH_UNIT() NAMED_UNIT(#2) );\n\
#5=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n\
#6=( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );\n\
#7=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#5,#6)) REPRESENTATION_CONTEXT('','3D') );\n\
#8=CARTESIAN_POINT('',(1.,2.,3.));\n\
#9=CARTESIAN_POINT('',(0.,0.));\n\
#10=CARTESIAN_POINT('',(1.,0.));\n\
#11=CARTESIAN_POINT('',(2.,0.));\n\
#12=CARTESIAN_POINT('',(3.,0.));\n\
#13=B_SPLINE_CURVE_WITH_KNOTS('',3,(#9,#10,#11,#12),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,1.),.UNSPECIFIED.);\n\
#14=CARTESIAN_POINT('',(0.,0.));\n\
#15=DIRECTION('',(1.,0.));\n\
#16=AXIS2_PLACEMENT_2D('',#14,#15);\n\
#17=CIRCLE('',#16,2.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        let Some(MappedPoint::P3(point)) = file.model.point(8) else {
            panic!("expected 3D point");
        };
        assert!((*point - Point3::new(25.4, 50.8, 76.2)).norm() < 1e-12);
        let Some(Curve2::Spline(spline)) = file.model.curve2d(13) else {
            panic!("expected 2D spline");
        };
        assert_eq!(spline.domain(), (0.0, 1.0));
        let p = spline.point(0.5).unwrap();
        assert_eq!(p, Point3::new(1.5, 0.0, 0.0));
        let Some(Curve2::Circle(circle)) = file.model.curve2d(17) else {
            panic!("expected 2D circle");
        };
        assert!((circle.radius() - 2.0).abs() < 1e-12);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
    }

    #[test]
    fn surface_curve_and_seam_curve_associate_pcurves_and_two_d_curves() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CIRCLE('',#4,10.);\n\
#6=CARTESIAN_POINT('',(2.,3.));\n\
#7=DIRECTION('',(1.,0.));\n\
#8=AXIS2_PLACEMENT_2D('',#6,#7);\n\
#9=CIRCLE('',#8,4.);\n\
#10=DEFINITIONAL_REPRESENTATION('',(#9),#11);\n\
#11=( GEOMETRIC_REPRESENTATION_CONTEXT(2) REPRESENTATION_CONTEXT('2D SPACE','') );\n\
#12=PLANE('',#4);\n\
#13=PCURVE('',#12,#10);\n\
#14=SURFACE_CURVE('',#5,(#13),.PCURVE_S1.);\n\
#15=SEAM_CURVE('',#5,(#13),.PCURVE_S1.);\n\
#16=BOUNDED_SURFACE_CURVE('',#5,(#13),.PCURVE_S1.);\n\
#17=INTERSECTION_CURVE('',#5,(#13),.PCURVE_S1.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(
            file.definitional_representations,
            vec![DefinitionalRepresentationRecord {
                id: 10,
                items: vec![9],
                context: Some(11),
            }]
        );
        assert_eq!(
            file.pcurves,
            vec![PcurveRecord {
                id: 13,
                basis_surface: 12,
                representation: 10,
            }]
        );
        assert_eq!(
            file.surface_curves,
            vec![
                SurfaceCurveRecord {
                    id: 14,
                    kind: SurfaceCurveKind::Surface,
                    curve_3d: 5,
                    associated: vec![13],
                },
                SurfaceCurveRecord {
                    id: 15,
                    kind: SurfaceCurveKind::Seam,
                    curve_3d: 5,
                    associated: vec![13],
                },
                SurfaceCurveRecord {
                    id: 16,
                    kind: SurfaceCurveKind::BoundedSurface,
                    curve_3d: 5,
                    associated: vec![13],
                },
                SurfaceCurveRecord {
                    id: 17,
                    kind: SurfaceCurveKind::Intersection,
                    curve_3d: 5,
                    associated: vec![13],
                },
            ]
        );
        // Every surface-curve subtype resolves to its 3D basis curve under
        // its own id, and the pcurve chain reaches the 2D circle.
        for id in [14u64, 15, 16, 17] {
            let Some(MappedCurve::Circle(circle)) = file.model.curve(id) else {
                panic!("surface curve #{id} did not resolve");
            };
            assert!((circle.radius() - 10.0).abs() < 1e-12);
        }
        let rep = file
            .definitional_representations
            .iter()
            .find(|r| r.id == file.pcurves[0].representation)
            .unwrap();
        let Some(Curve2::Circle(circle)) = file.model.curve2d(rep.items[0]) else {
            panic!("pcurve 2D curve did not map");
        };
        assert_eq!(circle.center(), Point2::new(2.0, 3.0));
        assert!((circle.radius() - 4.0).abs() < 1e-12);
    }

    #[test]
    fn composite_segments_keep_transitions_and_reparametrised_lengths() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CIRCLE('',#4,10.);\n\
#6=COMPOSITE_CURVE_SEGMENT(.DISCONTINUOUS.,.T.,#5);\n\
#7=COMPOSITE_CURVE_SEGMENT(.CONT_SAME_GRADIENT.,.F.,#5);\n\
#8=REPARAMETRISED_COMPOSITE_CURVE_SEGMENT(.CONT_SAME_GRADIENT_SAME_CURVATURE.,.T.,#5,2.5);\n\
#9=COMPOSITE_CURVE_SEGMENT(.BOGUS.,.T.,#5);\n\
#10=COMPOSITE_CURVE_SEGMENT(1,.T.,#5);\n\
#11=REPARAMETRISED_COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#5,0.);\n\
#12=REPARAMETRISED_COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#5,1.E400);\n\
#13=SURFACE_CURVE('',#5,(#90,#91,#92),.CURVE_3D.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.surface_curves.is_empty());
        assert_eq!(
            file.composite_segments,
            vec![
                CompositeSegmentRecord {
                    id: 6,
                    transition: TransitionCode::Discontinuous,
                    same_sense: true,
                    parent_curve: 5,
                    param_length_mm: None,
                },
                CompositeSegmentRecord {
                    id: 7,
                    transition: TransitionCode::ContSameGradient,
                    same_sense: false,
                    parent_curve: 5,
                    param_length_mm: None,
                },
                CompositeSegmentRecord {
                    id: 8,
                    transition: TransitionCode::ContSameGradientSameCurvature,
                    same_sense: true,
                    parent_curve: 5,
                    param_length_mm: Some(2.5),
                },
            ]
        );
        assert_eq!(
            file.skip_reasons.get("transition code is not recognized"),
            Some(&1)
        );
        assert_eq!(
            file.skip_reasons
                .get("transition code is not an enumeration"),
            Some(&1)
        );
        assert_eq!(
            file.skip_reasons.get("composite segment parameter length"),
            Some(&2)
        );
        assert_eq!(
            file.skip_reasons
                .get("surface curve has too many associated items"),
            Some(&1)
        );
    }

    #[test]
    fn axis1_revolution_and_extrusion_map() {
        let file = run(&[
            pt(1, 0.0, 0.0, 0.0),
            dir(2, 0.0, 0.0, 2.0),
            dir(3, 1.0, 0.0, 0.0),
            Entity {
                id: 4,
                keyword: "vector",
                params: vec![Param::Str("".into()), rr(3), r(1.0)].into(),
            },
            Entity {
                id: 5,
                keyword: "line",
                params: vec![Param::Str("".into()), rr(1), rr(4)].into(),
            },
            Entity {
                id: 6,
                keyword: "axis1_placement",
                params: vec![Param::Str("".into()), rr(1), rr(2)].into(),
            },
            Entity {
                id: 7,
                keyword: "surface_of_revolution",
                params: vec![Param::Str("".into()), rr(5), rr(6)].into(),
            },
            Entity {
                id: 8,
                keyword: "vector",
                params: vec![Param::Str("".into()), rr(2), r(2.0)].into(),
            },
            Entity {
                id: 9,
                keyword: "surface_of_linear_extrusion",
                params: vec![Param::Str("".into()), rr(5), rr(8)].into(),
            },
            Entity {
                id: 10,
                keyword: "surface_of_linear_extrusion",
                params: vec![Param::Str("".into()), rr(5), rr(4)].into(),
            },
        ])
        .unwrap();
        assert_eq!(
            file.unsupported.get("surface_of_linear_extrusion"),
            Some(&1)
        );
        let axis = file.model.axis1(6).unwrap();
        assert_eq!(axis.origin, Point3::new(0.0, 0.0, 0.0));
        assert!((axis.dir - Vector3::new(0.0, 0.0, 1.0)).norm() < 1e-12);
        let Some(MappedSurface::Revolution { basis, axis: a }) = file.model.surface(7) else {
            panic!("expected revolution surface");
        };
        assert_eq!(*basis, 5);
        assert!((a.dir - Vector3::new(0.0, 0.0, 1.0)).norm() < 1e-12);
        let Some(MappedSurface::Extrusion {
            basis,
            direction,
            magnitude,
        }) = file.model.surface(9)
        else {
            panic!("expected extrusion surface");
        };
        assert_eq!(*basis, 5);
        assert!((*direction - Vector3::new(0.0, 0.0, 1.0)).norm() < 1e-12);
        assert!((*magnitude - 2.0).abs() < 1e-12);
        // A direction parallel to a line basis is rejected.
        assert_eq!(
            file.skip_reasons
                .get("linear extrusion direction is parallel to its line basis"),
            Some(&1)
        );
    }

    #[test]
    fn point_direction_vector_dimensions() {
        let file = run(&[
            pt(1, 1.0, 2.0, 3.0),
            Entity {
                id: 2,
                keyword: "cartesian_point",
                params: vec![
                    Param::Str("".into()),
                    Param::List(vec![r(4.0), r(5.0)].into()),
                ]
                .into(),
            },
            dir(3, 0.0, 0.0, 2.0),
            Entity {
                id: 4,
                keyword: "direction",
                params: vec![
                    Param::Str("".into()),
                    Param::List(vec![r(3.0), r(4.0)].into()),
                ]
                .into(),
            },
            Entity {
                id: 5,
                keyword: "vector",
                params: vec![Param::Str("".into()), rr(3), r(7.5)].into(),
            },
        ])
        .unwrap();
        assert_eq!(
            file.model.point(1),
            Some(&MappedPoint::P3(Point3::new(1.0, 2.0, 3.0)))
        );
        assert_eq!(
            file.model.point(2),
            Some(&MappedPoint::P2(Point2::new(4.0, 5.0)))
        );
        assert_eq!(
            file.model.direction(3),
            Some(&MappedDirection::D3(Vector3::new(0.0, 0.0, 1.0)))
        );
        assert!(matches!(
            file.model.direction(4),
            Some(MappedDirection::D2(v)) if (v.norm() - 1.0).abs() < 1e-12
        ));
        assert_eq!(file.model.vector(5).map(|v| v.magnitude), Some(7.5));
    }

    #[test]
    fn zero_direction_is_counted_as_bad() {
        let file = run(&[dir(1, 0.0, 0.0, 0.0)]).unwrap();
        assert!(file.model.direction(1).is_none());
        assert_eq!(file.skip_reasons.get("zero-length direction"), Some(&1));
    }

    #[test]
    fn non_finite_coordinates_and_directions_are_rejected() {
        let point = |id: u64, values: Vec<f64>| Entity {
            id,
            keyword: "cartesian_point",
            params: vec![
                Param::Str("".into()),
                Param::List(values.into_iter().map(r).collect()),
            ]
            .into(),
        };
        let direction = |id: u64, values: Vec<f64>| Entity {
            id,
            keyword: "direction",
            params: vec![
                Param::Str("".into()),
                Param::List(values.into_iter().map(r).collect()),
            ]
            .into(),
        };
        let file = run(&[
            point(1, vec![f64::NAN, 0.0, 0.0]),
            point(2, vec![0.0, f64::INFINITY, 0.0]),
            point(3, vec![f64::NAN, 1.0]),
            direction(4, vec![f64::NAN, 0.0, 0.0]),
            direction(5, vec![0.0, f64::INFINITY, 1.0]),
            direction(6, vec![1.0e308, 1.0e308, 0.0]),
            dir(7, 0.0, 0.0, 1.0),
        ])
        .unwrap();
        for id in 1..=3 {
            assert!(file.model.point(id).is_none(), "point {id}");
        }
        for id in 4..=6 {
            assert!(file.model.direction(id).is_none(), "direction {id}");
        }
        assert!(file.model.direction(7).is_some());
        assert_eq!(file.skip_reasons.get("non-finite coordinate"), Some(&3));
        assert_eq!(file.skip_reasons.get("non-finite direction"), Some(&3));
    }

    #[test]
    fn frame_general_position_matches_build_axes() {
        // z = (0,1,0); the normalized ref (1,1,0)/sqrt(2) projects onto the
        // plane orthogonal to z as x = (1,0,0); y = z x x = (0,0,-1).
        let file = run(&[
            pt(1, 0.0, 5.0, 0.0),
            dir(2, 0.0, 1.0, 0.0),
            dir(3, 1.0, 1.0, 0.0),
            placement(4, 1, 2, 3),
        ])
        .unwrap();
        let f = file.model.frame(4).unwrap();
        assert_eq!(f.origin, Point3::new(0.0, 5.0, 0.0));
        assert!((f.x - Vector3::new(1.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((f.y - Vector3::new(0.0, 0.0, -1.0)).norm() < 1e-12);
    }

    #[test]
    fn frame_defaults_and_parallel_ref_fallback() {
        // Defaults: no axis -> z = (0,0,1); no ref -> x = (1,0,0). A ref
        // parallel to the axis falls back deterministically.
        let file = run(&[
            pt(1, 0.0, 0.0, 0.0),
            Entity {
                id: 2,
                keyword: "axis2_placement_3d",
                params: vec![Param::Str("".into()), rr(1), Param::Unset, Param::Unset].into(),
            },
            dir(3, 0.0, 0.0, 1.0),
            dir(4, 0.0, 0.0, -2.0),
            placement(5, 1, 3, 4),
        ])
        .unwrap();
        let f = file.model.frame(2).unwrap();
        assert_eq!(f.z, Vector3::new(0.0, 0.0, 1.0));
        assert!((f.x - Vector3::new(1.0, 0.0, 0.0)).norm() < 1e-12);
        let f = file.model.frame(5).unwrap();
        assert_eq!(f.z, Vector3::new(0.0, 0.0, 1.0));
        assert!((f.x - Vector3::new(1.0, 0.0, 0.0)).norm() < 1e-12);
    }

    #[test]
    fn plane_and_cylinder_semantics() {
        let file = run(&[
            pt(1, 2.0, 3.0, 4.0),
            dir(2, 0.0, 0.0, 1.0),
            dir(3, 1.0, 0.0, 0.0),
            placement(4, 1, 2, 3),
            Entity {
                id: 5,
                keyword: "plane",
                params: vec![Param::Str("".into()), rr(4)].into(),
            },
            Entity {
                id: 6,
                keyword: "cylindrical_surface",
                params: vec![Param::Str("".into()), rr(4), r(2.5)].into(),
            },
        ])
        .unwrap();
        let MappedSurface::Plane(plane) = file.model.surface(5).unwrap() else {
            panic!("expected plane");
        };
        assert_eq!(plane.point(0.0, 0.0), Point3::new(2.0, 3.0, 4.0));
        assert!((plane.normal() - Vector3::new(0.0, 0.0, 1.0)).norm() < 1e-12);
        let MappedSurface::Cylinder(cyl) = file.model.surface(6).unwrap() else {
            panic!("expected cylinder");
        };
        // v along the axis, u the angle: point(0, 1) sits radius above origin.
        assert_eq!(cyl.point(0.0, 1.0), Point3::new(4.5, 3.0, 5.0));
        assert!(file.model.surface(6).unwrap().analytic().is_some());
    }

    #[test]
    fn cone_radius_at_reference_plane() {
        // radius 2 at the placement plane, semi-angle pi/4: apex 2 below it.
        let file = run(&[
            pt(1, 0.0, 0.0, 5.0),
            dir(2, 0.0, 0.0, 1.0),
            dir(3, 1.0, 0.0, 0.0),
            placement(4, 1, 2, 3),
            Entity {
                id: 5,
                keyword: "conical_surface",
                params: vec![
                    Param::Str("".into()),
                    rr(4),
                    r(2.0),
                    r(std::f64::consts::FRAC_PI_4),
                ]
                .into(),
            },
        ])
        .unwrap();
        let MappedSurface::Cone(cone) = file.model.surface(5).unwrap() else {
            panic!("expected cone");
        };
        // STEP parameter w = 0 is the placement plane; ocad-geom measures v
        // from the apex, so v = radius / tan(semi_angle) there.
        let v_plane = 2.0 / std::f64::consts::FRAC_PI_4.tan();
        assert!((cone.point(0.0, v_plane) - Point3::new(2.0, 0.0, 5.0)).norm() < 1e-12);
        assert!((cone.point(0.0, 0.0) - Point3::new(0.0, 0.0, 3.0)).norm() < 1e-12);
    }

    #[test]
    fn sphere_and_torus_semantics() {
        let file = run(&[
            pt(1, 1.0, 2.0, 3.0),
            dir(2, 0.0, 0.0, 1.0),
            dir(3, 1.0, 0.0, 0.0),
            placement(4, 1, 2, 3),
            Entity {
                id: 5,
                keyword: "spherical_surface",
                params: vec![Param::Str("".into()), rr(4), r(3.0)].into(),
            },
            Entity {
                id: 6,
                keyword: "toroidal_surface",
                params: vec![Param::Str("".into()), rr(4), r(5.0), r(1.0)].into(),
            },
        ])
        .unwrap();
        let MappedSurface::Sphere(sphere) = file.model.surface(5).unwrap() else {
            panic!("expected sphere");
        };
        let p = sphere.point(0.0, std::f64::consts::FRAC_PI_2);
        assert!((p - Point3::new(1.0, 2.0, 6.0)).norm() < 1e-12, "{p:?}");
        let MappedSurface::Torus(torus) = file.model.surface(6).unwrap() else {
            panic!("expected torus");
        };
        assert_eq!(torus.point(0.0, 0.0), Point3::new(7.0, 2.0, 3.0));
    }

    #[test]
    fn degenerate_torus_and_negative_major_map_as_tori() {
        let file = run(&[
            pt(1, 1.0, 2.0, 3.0),
            dir(2, 0.0, 0.0, 1.0),
            dir(3, 1.0, 0.0, 0.0),
            placement(4, 1, 2, 3),
            // The degenerate subtype carries a trailing sheet-selection
            // flag; the parametric surface maps like a plain torus.
            Entity {
                id: 5,
                keyword: "degenerate_toroidal_surface",
                params: vec![
                    Param::Str("".into()),
                    rr(4),
                    r(2.3),
                    r(5.1),
                    Param::Enumeration("t"),
                ]
                .into(),
            },
            // A spindle torus written with a negative major radius (outside
            // the schema's positive-measure rule) maps through the absolute
            // value.
            Entity {
                id: 6,
                keyword: "toroidal_surface",
                params: vec![Param::Str("".into()), rr(4), r(-0.5), r(2.0)].into(),
            },
        ])
        .unwrap();
        let MappedSurface::Torus(degenerate) = file.model.surface(5).unwrap() else {
            panic!("expected degenerate torus");
        };
        assert!((degenerate.major_radius() - 2.3).abs() < 1e-12);
        assert!((degenerate.minor_radius() - 5.1).abs() < 1e-12);
        let outer = degenerate.point(0.0, 0.0);
        assert!(
            (outer - Point3::new(8.4, 2.0, 3.0)).norm() < 1e-12,
            "{outer:?}"
        );
        let MappedSurface::Torus(spindle) = file.model.surface(6).unwrap() else {
            panic!("expected spindle torus");
        };
        assert!((spindle.major_radius() - 0.5).abs() < 1e-12);
        let wrapped = spindle.point(0.0, 0.0);
        assert!(
            (wrapped - Point3::new(3.5, 2.0, 3.0)).norm() < 1e-12,
            "{wrapped:?}"
        );
    }

    #[test]
    fn degenerate_torus_inner_sheet_maps_as_a_revolution_sheet() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=DEGENERATE_TOROIDAL_SURFACE('',#4,2.,5.,.F.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        )
        .unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert!(file.surface_flipped(5));
        let MappedSurface::Revolution { basis, axis } = file.model.surface(5).unwrap() else {
            panic!("expected inner sheet revolution");
        };
        assert_eq!(axis.origin, Point3::origin());
        assert_eq!(axis.dir, Vector3::new(0.0, 0.0, 1.0));
        let MappedCurve::Circle(profile) = file.model.curve(*basis).unwrap() else {
            panic!("expected tube circle profile");
        };
        assert!((profile.center() - Point3::new(2.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((profile.radius() - 5.0).abs() < 1e-12);
    }

    #[test]
    fn degenerate_torus_requires_a_crossing_tube_and_a_sheet_flag() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=DEGENERATE_TOROIDAL_SURFACE('',#4,5.,2.,.T.);\n\
#6=DEGENERATE_TOROIDAL_SURFACE('',#4,2.,5.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        )
        .unwrap();
        assert!(file.model.surface(5).is_none());
        assert!(file.model.surface(6).is_none());
    }

    #[test]
    fn ellipse_maps_axes_and_swaps_when_second_axis_is_major() {
        let file = run(&[
            pt(1, 1.0, 2.0, 3.0),
            dir(2, 0.0, 0.0, 1.0),
            dir(3, 1.0, 0.0, 0.0),
            placement(4, 1, 2, 3),
            Entity {
                id: 5,
                keyword: "ellipse",
                params: vec![Param::Str("".into()), rr(4), r(2.0), r(1.0)].into(),
            },
            Entity {
                id: 6,
                keyword: "ellipse",
                params: vec![Param::Str("".into()), rr(4), r(1.0), r(2.0)].into(),
            },
        ])
        .unwrap();
        let MappedCurve::Ellipse(first) = file.model.curve(5).unwrap() else {
            panic!("expected ellipse");
        };
        assert_eq!(first.center(), Point3::new(1.0, 2.0, 3.0));
        assert!((first.major_radius() - 2.0).abs() < 1e-12);
        assert!((first.minor_radius() - 1.0).abs() < 1e-12);
        assert!((first.point(0.0) - Point3::new(3.0, 2.0, 3.0)).norm() < 1e-12);
        assert!(
            (first.point(std::f64::consts::FRAC_PI_2) - Point3::new(1.0, 3.0, 3.0)).norm() < 1e-12
        );
        let MappedCurve::Ellipse(swapped) = file.model.curve(6).unwrap() else {
            panic!("expected ellipse");
        };
        assert!((swapped.major_radius() - 2.0).abs() < 1e-12);
        assert!((swapped.minor_radius() - 1.0).abs() < 1e-12);
        // Second semi-axis is major: the frame x becomes old -y and y old x.
        assert!((swapped.point(0.0) - Point3::new(1.0, 0.0, 3.0)).norm() < 1e-12);
        assert!(
            (swapped.point(std::f64::consts::FRAC_PI_2) - Point3::new(2.0, 2.0, 3.0)).norm()
                < 1e-12
        );
    }

    #[test]
    fn simple_spline_curve_maps_with_expanded_knots() {
        let controls: Vec<Entity> = (0..4).map(|k| pt(10 + k, k as f64, 0.0, 0.0)).collect();
        let curve = Entity {
            id: 20,
            keyword: "b_spline_curve_with_knots",
            // Simple instance: name first, then degree, points, form,
            // closed, self_intersect, mults, knots, spec.
            params: vec![
                Param::Str("".into()),
                i(3),
                Param::List((0..4).map(|k| rr(10 + k)).collect()),
                Param::Enumeration("unspecified"),
                Param::Enumeration("f"),
                Param::Enumeration("f"),
                Param::List(vec![i(4), i(4)].into()),
                Param::List(vec![r(0.0), r(1.0)].into()),
                Param::Enumeration("piecewise_bezier_knots"),
            ]
            .into(),
        };
        let mut entities = controls;
        entities.push(curve);
        let file = run(&entities).unwrap();
        let MappedCurve::Spline(c) = file.model.curve(20).unwrap() else {
            panic!("expected spline");
        };
        assert_eq!(c.degree(), 3);
        assert_eq!(c.knots(), &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
        assert_eq!(c.point(0.5).unwrap(), Point3::new(1.5, 0.0, 0.0));
    }

    #[test]
    fn rational_complex_curve_splits_groups_and_applies_weights() {
        // ( B_SPLINE_CURVE(3,(pts),.UNSPECIFIED.,.F.,.F.)
        //   B_SPLINE_CURVE_WITH_KNOTS((4,4),(0.,1.),.PIECEWISE_BEZIER_KNOTS.)
        //   RATIONAL_B_SPLINE_CURVE((1.,0.5,0.5,1.)) REPRESENTATION_ITEM('') )
        let controls: Vec<Entity> = (0..4).map(|k| pt(10 + k, k as f64, 0.0, 0.0)).collect();
        let curve = Entity {
            id: 20,
            keyword: "bounded_curve&b_spline_curve&b_spline_curve_with_knots&curve&\
geometric_representation_item&rational_b_spline_curve&representation_item",
            params: vec![
                i(3),
                Param::List((0..4).map(|k| rr(10 + k)).collect()),
                Param::Enumeration("unspecified"),
                Param::Enumeration("f"),
                Param::Enumeration("f"),
                Param::List(vec![i(4), i(4)].into()),
                Param::List(vec![r(0.0), r(1.0)].into()),
                Param::Enumeration("piecewise_bezier_knots"),
                Param::List(vec![r(1.0), r(0.5), r(0.5), r(1.0)].into()),
                Param::Str("".into()),
            ]
            .into(),
        };
        let mut entities = controls;
        entities.push(curve);
        let file = run(&entities).unwrap();
        let MappedCurve::Spline(c) = file.model.curve(20).unwrap() else {
            panic!("expected spline");
        };
        let mid = c.point(0.5).unwrap();
        assert!((mid.x - 1.5).abs() < 1e-12, "{mid:?}");
        assert_eq!(c.controls().len(), 4);
        assert!((c.controls()[1].w - 0.5).abs() < 1e-12);
    }

    #[test]
    fn spline_curve_reader_rejects_malformed_knots_degrees_and_weights() {
        let controls: Vec<Entity> = (0..4).map(|k| pt(10 + k, k as f64, 0.0, 0.0)).collect();
        let simple =
            |id: u64, degree: Param, points: &[u64], mults: Vec<i64>, knots: Vec<f64>| -> Entity {
                Entity {
                    id,
                    keyword: "b_spline_curve_with_knots",
                    params: vec![
                        Param::Str("".into()),
                        degree,
                        Param::List(points.iter().map(|&p| rr(p)).collect()),
                        Param::Enumeration("unspecified"),
                        Param::Enumeration("f"),
                        Param::Enumeration("f"),
                        Param::List(mults.into_iter().map(i).collect()),
                        Param::List(knots.into_iter().map(r).collect()),
                        Param::Enumeration("piecewise_bezier_knots"),
                    ]
                    .into(),
                }
            };
        let rational = |id: u64,
                        degree: Param,
                        points: &[u64],
                        mults: Vec<i64>,
                        knots: Vec<f64>,
                        weights: Vec<f64>|
         -> Entity {
            Entity {
                id,
                keyword: "bounded_curve&b_spline_curve&b_spline_curve_with_knots&curve&\
geometric_representation_item&rational_b_spline_curve&representation_item",
                params: vec![
                    degree,
                    Param::List(points.iter().map(|&p| rr(p)).collect()),
                    Param::Enumeration("unspecified"),
                    Param::Enumeration("f"),
                    Param::Enumeration("f"),
                    Param::List(mults.into_iter().map(i).collect()),
                    Param::List(knots.into_iter().map(r).collect()),
                    Param::Enumeration("piecewise_bezier_knots"),
                    Param::List(weights.into_iter().map(r).collect()),
                    Param::Str("".into()),
                ]
                .into(),
            }
        };

        let mut entities = controls;
        entities.push(simple(20, i(1), &[10, 11], vec![2, 2], vec![0.0, 1.0]));
        entities.push(simple(21, i(1), &[10, 11], vec![2, 2], vec![0.0]));
        entities.push(Entity {
            id: 22,
            keyword: "b_spline_curve_with_knots",
            params: vec![Param::Str("".into()), i(1)].into(),
        });
        entities.push(simple(23, i(1), &[10, 11], vec![2, 2], vec![0.0, f64::NAN]));
        entities.push(simple(
            24,
            i(1),
            &[10, 11],
            vec![2_000_000_000, 2_000_000_000, 2],
            vec![0.0, 0.0, 1.0],
        ));
        entities.push(simple(
            25,
            i(1),
            &[10, 11, 12, 13],
            vec![2, 2, 2],
            vec![0.0, 1.0, 2.0],
        ));
        entities.push(simple(
            26,
            i(1),
            &[10, 11],
            vec![1, 1, 1, 1, 1],
            vec![0.0, 1.0, 2.0, 3.0, 4.0],
        ));
        entities.push(simple(27, r(1.5), &[10, 11], vec![2, 2], vec![0.0, 1.0]));
        entities.push(simple(28, i(0), &[10, 11], vec![2, 2], vec![0.0, 1.0]));
        entities.push(rational(
            29,
            i(1),
            &[10, 11],
            vec![2, 2],
            vec![0.0, 1.0],
            vec![1.0, 2.0],
        ));
        entities.push(rational(
            30,
            i(1),
            &[10, 11],
            vec![2, 2],
            vec![0.0, 1.0],
            vec![1.0, f64::NAN],
        ));
        entities.push(rational(
            31,
            i(1),
            &[10, 11],
            vec![2, 2],
            vec![0.0, 1.0],
            vec![1.0, 0.0],
        ));

        let file = run(&entities).unwrap();
        let MappedCurve::Spline(valid) = file.model.curve(20).unwrap() else {
            panic!("expected spline");
        };
        assert_eq!(valid.point(0.5).unwrap(), Point3::new(0.5, 0.0, 0.0));
        for id in 21..=28 {
            assert!(
                file.model.curve(id).is_none(),
                "curve {id} should be rejected"
            );
        }
        assert_eq!(file.skip_reasons.get("spline degree"), Some(&2));

        let MappedCurve::Spline(rational_valid) = file.model.curve(29).unwrap() else {
            panic!("expected spline");
        };
        assert_eq!(rational_valid.controls().len(), 2);
        assert!((rational_valid.point(0.5).unwrap().x - 2.0 / 3.0).abs() < 1e-12);
        for id in 30..=31 {
            assert!(
                file.model.curve(id).is_none(),
                "rational curve {id} should be rejected"
            );
        }
    }

    #[test]
    fn implicit_spline_with_huge_degree_is_rejected_without_allocation() {
        let controls: Vec<Entity> = (0..2).map(|k| pt(10 + k, k as f64, 0.0, 0.0)).collect();
        let curve = Entity {
            id: 20,
            keyword: "uniform_curve",
            params: vec![
                Param::Str("".into()),
                Param::Int(1_000_000_000),
                Param::List(vec![rr(10), rr(11)].into()),
                Param::Enumeration("unspecified"),
                Param::Enumeration("f"),
                Param::Enumeration("f"),
            ]
            .into(),
        };
        let mut entities = controls;
        entities.push(curve);
        let file = run(&entities).unwrap();
        assert!(file.model.curve(20).is_none());
        assert_eq!(
            file.skip_reasons.get("curve degree above control count"),
            Some(&1)
        );
    }

    #[test]
    fn rational_complex_surface_transposes_to_row_major_grid() {
        // 2 u-rows x 3 v-columns, degrees (1, 2), Bezier spans in both.
        let controls: Vec<Entity> = (0..6)
            .map(|k| pt(10 + k, (k % 3) as f64, (k / 3) as f64, 0.0))
            .collect();
        let rows = Param::List(
            vec![
                Param::List(vec![rr(10), rr(11), rr(12)].into()),
                Param::List(vec![rr(13), rr(14), rr(15)].into()),
            ]
            .into(),
        );
        let surface = Entity {
            id: 20,
            keyword: "bounded_surface&b_spline_surface&b_spline_surface_with_knots&\
geometric_representation_item&rational_b_spline_surface&representation_item&surface",
            params: vec![
                i(1),
                i(2),
                rows,
                Param::Enumeration("unspecified"),
                Param::Enumeration("f"),
                Param::Enumeration("f"),
                Param::Enumeration("f"),
                Param::List(vec![i(2), i(2)].into()),
                Param::List(vec![i(3), i(3)].into()),
                Param::List(vec![r(0.0), r(1.0)].into()),
                Param::List(vec![r(0.0), r(1.0)].into()),
                Param::Enumeration("bezier_knots"),
                Param::List(
                    vec![
                        Param::List(vec![r(1.0), r(1.0), r(1.0)].into()),
                        Param::List(vec![r(1.0), r(1.0), r(1.0)].into()),
                    ]
                    .into(),
                ),
                Param::Str("".into()),
            ]
            .into(),
        };
        let mut entities = controls;
        entities.push(surface);
        let file = run(&entities).unwrap();
        let MappedSurface::Spline(s) = file.model.surface(20).unwrap() else {
            panic!("expected spline surface");
        };
        // Clamped corners evaluate exactly to grid corners: u picks the outer
        // row, v the inner entry (the upper domain end picks the last one).
        assert_eq!(s.point(0.0, 0.0).unwrap(), Point3::new(0.0, 0.0, 0.0));
        assert_eq!(s.point(0.0, 1.0).unwrap(), Point3::new(2.0, 0.0, 0.0));
        assert_eq!(s.point(1.0, 0.0).unwrap(), Point3::new(0.0, 1.0, 0.0));
        assert_eq!(s.point(1.0, 1.0).unwrap(), Point3::new(2.0, 1.0, 0.0));
    }

    #[test]
    fn line_keeps_parametrization_scale() {
        let file = run(&[
            pt(1, 0.0, 0.0, 0.0),
            dir(2, 0.0, 2.0, 0.0),
            Entity {
                id: 3,
                keyword: "vector",
                params: vec![Param::Str("".into()), rr(2), r(5.0)].into(),
            },
            Entity {
                id: 4,
                keyword: "line",
                params: vec![Param::Str("".into()), rr(1), rr(3)].into(),
            },
        ])
        .unwrap();
        let MappedCurve::Line(line, param_scale) = file.model.curve(4).unwrap() else {
            panic!("expected line");
        };
        assert_eq!(line.point(0.0), Point3::new(0.0, 0.0, 0.0));
        assert!((line.derivative() - Vector3::new(0.0, 1.0, 0.0)).norm() < 1e-12);
        assert!((param_scale - 5.0).abs() < 1e-12);
    }

    #[test]
    fn zero_length_line_keeps_a_collapsed_carrier() {
        let file = run(&[
            pt(1, 2.0, 3.0, 4.0),
            dir(2, 0.0, 0.0, 1.0),
            Entity {
                id: 3,
                keyword: "vector",
                params: vec![Param::Str("".into()), rr(2), r(0.0)].into(),
            },
            Entity {
                id: 4,
                keyword: "line",
                params: vec![Param::Str("".into()), rr(1), rr(3)].into(),
            },
        ])
        .unwrap();
        let MappedCurve::Line(line, param_scale) = file.model.curve(4).unwrap() else {
            panic!("expected line");
        };
        assert!(param_scale.abs() <= 1e-12);
        assert_eq!(line.point(0.0), Point3::new(2.0, 3.0, 4.0));
    }

    #[test]
    fn uniform_b_spline_surface_spelling_maps_like_uniform_surface() {
        let controls: Vec<Entity> = (0..4)
            .map(|k| pt(10 + k, (k % 2) as f64, (k / 2) as f64, 0.0))
            .collect();
        let rows = Param::List(
            vec![
                Param::List(vec![rr(10), rr(11)].into()),
                Param::List(vec![rr(12), rr(13)].into()),
            ]
            .into(),
        );
        for keyword in ["uniform_surface", "uniform_b_spline_surface"] {
            let surface = Entity {
                id: 20,
                keyword,
                params: vec![
                    Param::Str("".into()),
                    i(1),
                    i(1),
                    rows.clone(),
                    Param::Enumeration("unspecified"),
                    Param::Enumeration("f"),
                    Param::Enumeration("f"),
                    Param::Enumeration("f"),
                ]
                .into(),
            };
            let mut entities = controls.clone();
            entities.push(surface);
            let file = run(&entities).unwrap();
            let MappedSurface::Spline(s) = file.model.surface(20).unwrap() else {
                panic!("expected spline surface");
            };
            let ((u0, u1), (v0, v1)) = s.domain();
            let mid = s.point(0.5 * (u0 + u1), 0.5 * (v0 + v1)).unwrap();
            assert_eq!(mid, Point3::new(0.5, 0.5, 0.0));
        }
        let quasi = Entity {
            id: 21,
            keyword: "quasi_uniform_b_spline_surface",
            params: vec![
                Param::Str("".into()),
                i(1),
                i(1),
                rows,
                Param::Enumeration("unspecified"),
                Param::Enumeration("f"),
                Param::Enumeration("f"),
                Param::Enumeration("f"),
            ]
            .into(),
        };
        let mut entities = controls;
        entities.push(quasi);
        let file = run(&entities).unwrap();
        let MappedSurface::Spline(s) = file.model.surface(21).unwrap() else {
            panic!("expected spline surface");
        };
        assert_eq!(s.point(0.0, 0.0).unwrap(), Point3::new(0.0, 0.0, 0.0));
        assert_eq!(s.point(1.0, 1.0).unwrap(), Point3::new(1.0, 1.0, 0.0));
    }

    #[test]
    fn forward_references_resolve() {
        // Placement first, points after (legal forward references).
        let file = run(&[
            placement(4, 1, 2, 3),
            pt(1, 0.0, 0.0, 0.0),
            dir(2, 0.0, 0.0, 1.0),
            dir(3, 1.0, 0.0, 0.0),
        ])
        .unwrap();
        assert!(file.model.frame(4).is_some());
        assert_eq!(file.total(), 4);
    }

    #[test]
    fn dangling_reference_is_counted_not_fatal() {
        // The placement references points that never appear; the entity is
        // skipped with a reason and finalize still succeeds.
        let file = run(&[placement(4, 1, 2, 3)]).unwrap();
        assert!(file.model.frame(4).is_none());
        assert_eq!(file.skip_reasons.get("unresolved reference"), Some(&1));
        assert_eq!(file.unsupported.get("axis2_placement_3d"), Some(&1));
        assert_eq!(file.total(), 1);
    }

    #[test]
    fn reference_cycle_is_counted_not_fatal() {
        // Two entities referencing each other: both skip, no hang.
        let a = Entity {
            id: 1,
            keyword: "axis2_placement_3d",
            params: vec![Param::Str("".into()), rr(2), rr(2), rr(2)].into(),
        };
        let b = Entity {
            id: 2,
            keyword: "vector",
            params: vec![Param::Str("".into()), rr(1), r(1.0)].into(),
        };
        let file = run(&[a, b]).unwrap();
        assert!(file.model.frame(1).is_none());
        assert!(file.model.vector(2).is_none());
        assert!(file.skip_reasons.values().sum::<u64>() >= 2);
    }

    #[test]
    fn unsupported_geometry_is_counted_not_fatal() {
        let swept = Entity {
            id: 1,
            keyword: "swept_surface",
            params: vec![Param::Str("".into()), Param::Unset].into(),
        };
        let file = run(&[swept]).unwrap();
        assert_eq!(file.unsupported.get("swept_surface"), Some(&1));
        assert_eq!(file.skip_reasons.get("unsupported geometry form"), Some(&1));
        assert_eq!(file.model.sizes(), (0, 0, 0, 0, 0, 0));
    }

    #[test]
    fn offset_curve_maps_and_evaluates() {
        let file = run(&[
            pt(1, 0.0, 0.0, 0.0),
            dir(2, 0.0, 0.0, 1.0),
            dir(3, 1.0, 0.0, 0.0),
            placement(4, 1, 2, 3),
            Entity {
                id: 5,
                keyword: "circle",
                params: vec![Param::Str("".into()), rr(4), r(1.0)].into(),
            },
            Entity {
                id: 6,
                keyword: "offset_curve_3d",
                params: vec![
                    Param::Str("".into()),
                    rr(5),
                    r(2.0),
                    Param::Enumeration("f"),
                    rr(2),
                ]
                .into(),
            },
        ])
        .unwrap();
        assert!(file.unsupported.is_empty());
        let MappedCurve::Offset {
            distance,
            ref_dir,
            basis,
            ..
        } = file.model.curve(6).unwrap()
        else {
            panic!("expected offset curve");
        };
        // ISO 10303-42 offsets along ref_direction x tangent: for the +Z
        // reference and a CCW circle that points inward, so the mapped
        // kernel distance is negative.
        assert_eq!(*distance, -2.0);
        assert!((*ref_dir - Vector3::new(0.0, 0.0, 1.0)).norm() < 1e-12);
        assert!(matches!(basis.as_ref(), MappedCurve::Circle(_)));
        let p0 = mapped_curve_point(file.model.curve(6).unwrap(), 0.0).unwrap();
        assert!((p0 - Point3::new(-1.0, 0.0, 0.0)).norm() < 1e-12);
        let p1 =
            mapped_curve_point(file.model.curve(6).unwrap(), std::f64::consts::FRAC_PI_2).unwrap();
        assert!((p1 - Point3::new(0.0, -1.0, 0.0)).norm() < 1e-12);
    }

    #[test]
    fn curve_and_surface_replicas_transform_geometry() {
        let file = run(&[
            pt(1, 0.0, 0.0, 0.0),
            dir(2, 0.0, 0.0, 1.0),
            dir(3, 1.0, 0.0, 0.0),
            placement(4, 1, 2, 3),
            Entity {
                id: 5,
                keyword: "circle",
                params: vec![Param::Str("".into()), rr(4), r(1.0)].into(),
            },
            Entity {
                id: 6,
                keyword: "spherical_surface",
                params: vec![Param::Str("".into()), rr(4), r(1.0)].into(),
            },
            pt(7, 10.0, 0.0, 0.0),
            Entity {
                id: 8,
                keyword: "cartesian_transformation_operator_3d",
                params: vec![
                    Param::Str("".into()),
                    Param::Unset,
                    Param::Unset,
                    rr(7),
                    r(2.0),
                    Param::Unset,
                ]
                .into(),
            },
            Entity {
                id: 9,
                keyword: "curve_replica",
                params: vec![Param::Str("".into()), rr(5), rr(8)].into(),
            },
            Entity {
                id: 10,
                keyword: "surface_replica",
                params: vec![Param::Str("".into()), rr(6), rr(8)].into(),
            },
        ])
        .unwrap();
        assert!(file.unsupported.is_empty());
        match file.model.curve(9).unwrap() {
            MappedCurve::Circle(circle) => {
                assert!((circle.center() - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
                assert!((circle.radius() - 2.0).abs() < 1e-12);
            }
            other => panic!("expected circle, got {other:?}"),
        }
        let point = mapped_curve_point(file.model.curve(9).unwrap(), 0.0).unwrap();
        assert!((point - Point3::new(12.0, 0.0, 0.0)).norm() < 1e-12);
        match file.model.surface(10).unwrap() {
            MappedSurface::Sphere(sphere) => {
                assert!((sphere.center() - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
                assert!((sphere.radius() - 2.0).abs() < 1e-12);
            }
            other => panic!("expected sphere, got {other:?}"),
        }
    }

    #[test]
    fn surface_replicas_propagate_and_scale_trim_windows() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=RECTANGULAR_TRIMMED_SURFACE('',#5,0.,2.,0.,1.,.T.,.T.);\n\
#7=CARTESIAN_POINT('',(10.,0.,0.));\n\
#8=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#7,*,*);\n\
#9=SURFACE_REPLICA('',#6,#8);\n\
#10=CARTESIAN_POINT('',(0.,0.,0.));\n\
#11=DIRECTION('',(1.,0.,0.));\n\
#12=VECTOR('',#11,1.);\n\
#13=LINE('',#10,#12);\n\
#14=AXIS1_PLACEMENT('',#10,#2);\n\
#15=SURFACE_OF_REVOLUTION('',#13,#14);\n\
#16=RECTANGULAR_TRIMMED_SURFACE('',#15,0.,1.5707963267948966,0.,3.,.T.,.T.);\n\
#17=CARTESIAN_POINT('',(5.,0.,0.));\n\
#18=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#17,2.,*);\n\
#19=SURFACE_REPLICA('',#16,#18);\n\
#20=DIRECTION('',(0.,1.,0.));\n\
#21=VECTOR('',#20,1.);\n\
#22=LINE('',#1,#21);\n\
#23=DIRECTION('',(0.,0.,1.));\n\
#24=VECTOR('',#23,2.);\n\
#25=SURFACE_OF_LINEAR_EXTRUSION('',#22,#24);\n\
#26=RECTANGULAR_TRIMMED_SURFACE('',#25,0.,1.,0.,1.5,.T.,.T.);\n\
#27=SURFACE_REPLICA('',#26,#18);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(file.surface_window(6), Some((0.0, 2.0, 0.0, 1.0)));
        assert_eq!(file.surface_window(9), Some((0.0, 2.0, 0.0, 1.0)));
        let Some(MappedSurface::Plane(plane)) = file.model.surface(9) else {
            panic!("expected replicated plane");
        };
        assert!((plane.origin() - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        let half_pi = std::f64::consts::FRAC_PI_2;
        let close = |value: f64, expected: f64| (value - expected).abs() < 1e-12;
        let (u1, u2, v1, v2) = file.surface_window(19).expect("revolution window");
        assert!(close(u1, 0.0) && close(u2, half_pi), "{u1} {u2}");
        assert!(close(v1, 0.0) && close(v2, 6.0), "{v1} {v2}");
        let (u1, u2, v1, v2) = file.surface_window(27).expect("extrusion window");
        assert!(close(u1, 0.0) && close(u2, 2.0), "{u1} {u2}");
        assert!(close(v1, 0.0) && close(v2, 6.0), "{v1} {v2}");
    }

    #[test]
    fn scaled_analytic_surface_replicas_scale_parameters() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CYLINDRICAL_SURFACE('',#4,2.);\n\
#7=CONICAL_SURFACE('',#4,1.,0.7853981633974483);\n\
#8=CARTESIAN_POINT('',(10.,0.,0.));\n\
#9=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#8,2.,*);\n\
#10=SURFACE_REPLICA('',#5,#9);\n\
#11=SURFACE_REPLICA('',#6,#9);\n\
#12=SURFACE_REPLICA('',#7,#9);\n\
#13=RECTANGULAR_TRIMMED_SURFACE('',#5,0.,2.,0.,1.,.F.,.T.);\n\
#14=SURFACE_REPLICA('',#13,#9);\n\
#15=RECTANGULAR_TRIMMED_SURFACE('',#6,0.,1.5707963267948966,0.,2.,.F.,.T.);\n\
#16=SURFACE_REPLICA('',#15,#9);\n\
#17=POINT_ON_SURFACE('',#11,0.,3.);\n\
#18=POINT_ON_SURFACE('',#12,0.,1.);\n\
#19=POINT_ON_SURFACE('',#10,1.5,0.25);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let tau = std::f64::consts::TAU;
        let half_pi = std::f64::consts::FRAC_PI_2;
        let close = |value: f64, expected: f64| (value - expected).abs() < 1e-12;
        let transform = |id: u64| file.model.surface_transform(id).unwrap();
        let (uf, us, vf, vs) = transform(10);
        assert!(close(uf, 2.0) && close(us, 0.0), "{uf} {us}");
        assert!(close(vf, 2.0) && close(vs, 0.0), "{vf} {vs}");
        let (uf, us, vf, vs) = transform(11);
        assert!(close(uf, 1.0) && close(us, 0.0), "{uf} {us}");
        assert!(close(vf, 2.0) && close(vs, 0.0), "{vf} {vs}");
        let (uf, us, vf, vs) = transform(12);
        assert!(close(uf, 1.0) && close(us, 0.0), "{uf} {us}");
        assert!(close(vf, 2.0) && close(vs, 2.0), "{vf} {vs}");
        let (uf, us, vf, vs) = transform(14);
        assert!(close(uf, -2.0) && close(us, 0.0), "{uf} {us}");
        assert!(close(vf, 2.0) && close(vs, 0.0), "{vf} {vs}");
        let (uf, us, vf, vs) = transform(16);
        assert!(close(uf, -1.0) && close(us, tau), "{uf} {us}");
        assert!(close(vf, 2.0) && close(vs, 0.0), "{vf} {vs}");
        let (u1, u2, v1, v2) = file.surface_window(14).expect("plane replica window");
        assert!(close(u1, 0.0) && close(u2, 4.0), "{u1} {u2}");
        assert!(close(v1, 0.0) && close(v2, 2.0), "{v1} {v2}");
        let (u1, u2, v1, v2) = file.surface_window(16).expect("cylinder replica window");
        assert!(close(u1, 0.0) && close(u2, half_pi), "{u1} {u2}");
        assert!(close(v1, 0.0) && close(v2, 4.0), "{v1} {v2}");
        let Some(MappedSurface::Plane(plane)) = file.model.surface(10) else {
            panic!("expected replicated plane");
        };
        assert!((plane.origin() - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        let Some(MappedSurface::Cylinder(cylinder)) = file.model.surface(11) else {
            panic!("expected replicated cylinder");
        };
        assert!((cylinder.origin() - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        assert!(close(cylinder.radius(), 4.0));
        let Some(MappedSurface::Cone(cone)) = file.model.surface(12) else {
            panic!("expected replicated cone");
        };
        assert!((cone.apex() - Point3::new(10.0, 0.0, -2.0)).norm() < 1e-12);
        assert!(close(cone.v_zero(), 2.0));
        let point = |id: u64| match file.model.point(id) {
            Some(MappedPoint::P3(point)) => *point,
            other => panic!("expected 3D point for #{id}, got {other:?}"),
        };
        assert!(
            (point(17) - Point3::new(14.0, 0.0, 6.0)).norm() < 1e-12,
            "{:?}",
            point(17)
        );
        assert!(
            (point(18) - Point3::new(14.0, 0.0, 2.0)).norm() < 1e-12,
            "{:?}",
            point(18)
        );
        assert!(
            (point(19) - Point3::new(13.0, 0.5, 0.0)).norm() < 1e-12,
            "{:?}",
            point(19)
        );
    }

    #[test]
    fn offset_surfaces_inherit_windows_and_replicate_their_bases() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=RECTANGULAR_TRIMMED_SURFACE('',#5,0.,2.,0.,1.,.F.,.T.);\n\
#7=OFFSET_SURFACE('',#6,0.5,.F.);\n\
#8=CARTESIAN_POINT('',(10.,0.,0.));\n\
#9=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#8,2.,*);\n\
#10=SURFACE_REPLICA('',#7,#9);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(file.surface_window(6), Some((0.0, 2.0, 0.0, 1.0)));
        assert_eq!(file.surface_window(7), Some((0.0, 2.0, 0.0, 1.0)));
        assert_eq!(file.surface_window(10), Some((0.0, 4.0, 0.0, 2.0)));
        let close = |value: f64, expected: f64| (value - expected).abs() < 1e-12;
        let transform = |id: u64| file.model.surface_transform(id).unwrap();
        let (uf, us, vf, vs) = transform(7);
        assert!(close(uf, -1.0) && close(us, 0.0), "{uf} {us}");
        assert!(close(vf, 1.0) && close(vs, 0.0), "{vf} {vs}");
        let (uf, us, vf, vs) = transform(10);
        assert!(close(uf, -2.0) && close(us, 0.0), "{uf} {us}");
        assert!(close(vf, 2.0) && close(vs, 0.0), "{vf} {vs}");
        for id in [6u64, 7, 10] {
            assert!(file.surface_flipped(id), "surface #{id} should be flipped");
        }
        let Some(MappedSurface::Offset { basis, distance }) = file.model.surface(7) else {
            panic!("expected offset surface");
        };
        assert_eq!(*basis, 6);
        assert!(close(*distance, -0.5), "distance {distance}");
        let Some(MappedSurface::Offset { basis, distance }) = file.model.surface(10) else {
            panic!("expected replicated offset surface");
        };
        assert!(close(*distance, -1.0), "replica distance {distance}");
        assert_ne!(*basis, 7);
        let Some(MappedSurface::Plane(plane)) = file.model.surface(*basis) else {
            panic!("expected replicated offset basis plane");
        };
        assert!((plane.origin() - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
    }

    #[test]
    fn replicas_accept_complex_transformation_operator_components() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,1.);\n\
#4=LINE('',#1,#3);\n\
#5=CARTESIAN_POINT('',(5.,0.,0.));\n\
#6=( CARTESIAN_TRANSFORMATION_OPERATOR($,$,#5,2.) CARTESIAN_TRANSFORMATION_OPERATOR_3D($) FUNCTIONALLY_DEFINED_TRANSFORMATION('','') GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM('') );\n\
#7=CURVE_REPLICA('',#4,#6);\n\
#8=CARTESIAN_POINT('',(1.,2.));\n\
#9=DIRECTION('',(0.,1.));\n\
#10=CARTESIAN_POINT('',(3.,0.));\n\
#11=( CARTESIAN_TRANSFORMATION_OPERATOR(#9,$,#10,2.) CARTESIAN_TRANSFORMATION_OPERATOR_2D() FUNCTIONALLY_DEFINED_TRANSFORMATION('','') GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM('') );\n\
#12=POINT_REPLICA('',#8,#11);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        match file.model.curve(7).unwrap() {
            MappedCurve::Line(line, magnitude) => {
                assert!((line.origin() - Point3::new(5.0, 0.0, 0.0)).norm() < 1e-12);
                assert!((*magnitude - 2.0).abs() < 1e-12);
            }
            other => panic!("expected line, got {other:?}"),
        }
        assert_eq!(
            file.model.point(12),
            Some(&MappedPoint::P2(Point2::new(-1.0, 2.0)))
        );
    }

    /// `PARABOLA` and `HYPERBOLA` map through their placements: the 3D
    /// branch converts the focal/semi axes to millimetres, the 2D branch
    /// keeps raw values in the surface's own space, and the conic
    /// parametrizations are the focal / cosh-sinh forms.
    #[test]
    fn parabola_and_hyperbola_map_through_placements() {
        let file = run(&[
            pt(1, 10.0, 0.0, 0.0),
            dir(2, 0.0, 0.0, 1.0),
            dir(3, 1.0, 0.0, 0.0),
            placement(4, 1, 2, 3),
            Entity {
                id: 5,
                keyword: "parabola",
                params: vec![Param::Str("".into()), rr(4), r(2.0)].into(),
            },
            Entity {
                id: 6,
                keyword: "hyperbola",
                params: vec![Param::Str("".into()), rr(4), r(3.0), r(1.0)].into(),
            },
        ])
        .unwrap();
        let MappedCurve::Parabola(parabola) = file.model.curve(5).unwrap() else {
            panic!("expected a mapped parabola");
        };
        assert_eq!(parabola.vertex(), nalgebra::Point3::new(10.0, 0.0, 0.0));
        assert_eq!(parabola.x_dir(), nalgebra::Vector3::new(1.0, 0.0, 0.0));
        assert!((parabola.focal() - 2.0).abs() < 1e-12);
        // Focal form: P(u) = V + u^2/(4f) X + u Y — at u = 4 the vertex
        // offset along the focal axis is u^2/(4f) = 2 and the Y offset is u.
        let p = parabola.point(4.0);
        assert!(
            (p.x - 12.0).abs() < 1e-12 && (p.y - 4.0).abs() < 1e-12,
            "{p}"
        );
        let MappedCurve::Hyperbola(hyperbola) = file.model.curve(6).unwrap() else {
            panic!("expected a mapped hyperbola");
        };
        let q = hyperbola.point(0.0);
        assert!((q.x - 13.0).abs() < 1e-12, "transverse vertex {q}");
        // sinh is the invertible component: u = asinh(y / r).
        let back = hyperbola.point(2.0_f64.asinh());
        assert!((back.y - 2.0).abs() < 1e-12, "{back}");
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
    }

    #[test]
    fn unclamped_spline_curve_is_clamped_without_moving_it() {
        let file = run(&[
            pt(1, 0.0, 0.0, 0.0),
            pt(2, 1.0, 0.0, 0.0),
            pt(3, 2.0, 0.0, 0.0),
            Entity {
                id: 4,
                keyword: "b_spline_curve_with_knots",
                params: vec![
                    Param::Str("".into()),
                    i(2),
                    Param::List(vec![rr(1), rr(2), rr(3)].into()),
                    Param::Enumeration("unspecified"),
                    Param::Enumeration("f"),
                    Param::Enumeration("f"),
                    Param::List(vec![i(1), i(1), i(1), i(1), i(1), i(1)].into()),
                    Param::List(vec![r(0.0), r(1.0), r(2.0), r(3.0), r(4.0), r(5.0)].into()),
                    Param::Enumeration("unspecified"),
                ]
                .into(),
            },
        ])
        .unwrap();
        let MappedCurve::Spline(curve) = file.model.curve(4).unwrap() else {
            panic!("expected spline");
        };
        assert_eq!(curve.domain(), (2.0, 3.0));
        assert_eq!(curve.knots().len(), 6);
        assert!(curve.knots()[..=2].iter().all(|&k| k == 2.0));
        assert!(curve.knots()[3..].iter().all(|&k| k == 3.0));
        assert_eq!(curve.controls().len(), 3);
        let p = curve.point(2.5).unwrap();
        assert!((p - Point3::new(1.0, 0.0, 0.0)).norm() < 1e-12, "{p:?}");
    }

    #[test]
    fn zero_length_edge_between_coincident_vertices_is_degenerated() {
        let entities = vec![
            pt(1, 1.0, 2.0, 3.0),
            pt(2, 1.0, 2.0, 3.0),
            Entity {
                id: 3,
                keyword: "vertex_point",
                params: vec![Param::Str("".into()), rr(1)].into(),
            },
            Entity {
                id: 4,
                keyword: "vertex_point",
                params: vec![Param::Str("".into()), rr(2)].into(),
            },
            dir(5, 0.0, 0.0, 1.0),
            Entity {
                id: 6,
                keyword: "vector",
                params: vec![Param::Str("".into()), rr(5), r(0.0)].into(),
            },
            Entity {
                id: 7,
                keyword: "line",
                params: vec![Param::Str("".into()), rr(1), rr(6)].into(),
            },
            Entity {
                id: 8,
                keyword: "edge_curve",
                params: vec![
                    Param::Str("".into()),
                    rr(3),
                    rr(4),
                    rr(7),
                    Param::Enumeration("t"),
                ]
                .into(),
            },
        ];
        let file = run(&entities).unwrap();
        assert!(file.edge_curve_degenerated(8));
    }

    #[test]
    fn topology_records_extract_references_and_flags() {
        let entities = vec![
            pt(1, 0.0, 0.0, 0.0),
            dir(2, 0.0, 0.0, 1.0),
            dir(3, 1.0, 0.0, 0.0),
            placement(4, 1, 2, 3),
            Entity {
                id: 5,
                keyword: "plane",
                params: vec![Param::Str("".into()), rr(4)].into(),
            },
            Entity {
                id: 6,
                keyword: "vertex_point",
                params: vec![Param::Str("".into()), rr(1)].into(),
            },
            Entity {
                id: 7,
                keyword: "edge_curve",
                params: vec![
                    Param::Str("".into()),
                    rr(6),
                    rr(6),
                    rr(9),
                    Param::Enumeration("t"),
                ]
                .into(),
            },
            Entity {
                id: 8,
                keyword: "oriented_edge",
                params: vec![
                    Param::Str("".into()),
                    Param::Derived,
                    Param::Derived,
                    rr(7),
                    Param::Enumeration("f"),
                ]
                .into(),
            },
            Entity {
                id: 9,
                keyword: "line",
                params: vec![Param::Str("".into()), rr(1), rr(10)].into(),
            },
            Entity {
                id: 10,
                keyword: "vector",
                params: vec![Param::Str("".into()), rr(3), r(1.0)].into(),
            },
            Entity {
                id: 11,
                keyword: "edge_loop",
                params: vec![Param::Str("".into()), Param::List(vec![rr(8)].into())].into(),
            },
            Entity {
                id: 12,
                keyword: "face_bound",
                params: vec![Param::Str("".into()), rr(11), Param::Enumeration("t")].into(),
            },
            Entity {
                id: 13,
                keyword: "surface_curve",
                params: vec![
                    Param::Str("".into()),
                    rr(9),
                    Param::List(vec![rr(14)].into()),
                    Param::Enumeration("pcurve_s1"),
                ]
                .into(),
            },
            Entity {
                id: 14,
                keyword: "pcurve",
                params: vec![Param::Str("".into()), rr(5), rr(15)].into(),
            },
            Entity {
                id: 15,
                keyword: "definitional_representation",
                params: vec![Param::Str("".into()), Param::List(vec![].into()), rr(4)].into(),
            },
            Entity {
                id: 16,
                keyword: "advanced_face",
                params: vec![
                    Param::Str("".into()),
                    Param::List(vec![rr(12)].into()),
                    rr(5),
                    Param::Enumeration("t"),
                ]
                .into(),
            },
            Entity {
                id: 17,
                keyword: "closed_shell",
                params: vec![Param::Str("".into()), Param::List(vec![rr(16)].into())].into(),
            },
            Entity {
                id: 18,
                keyword: "manifold_solid_brep",
                params: vec![Param::Str("".into()), rr(17)].into(),
            },
        ];
        let file = run(&entities).unwrap();
        assert_eq!(
            file.vertex_points,
            vec![VertexPointRecord { id: 6, point: 1 }]
        );
        assert_eq!(
            file.edge_curves,
            vec![EdgeCurveRecord {
                id: 7,
                start: 6,
                end: 6,
                curve: 9,
                same_sense: true
            }]
        );
        assert_eq!(
            file.oriented_edges,
            vec![OrientedEdgeRecord {
                id: 8,
                element: 7,
                orientation: false
            }]
        );
        assert_eq!(
            file.loops,
            vec![LoopRecord {
                id: 11,
                edges: vec![8]
            }]
        );
        assert_eq!(
            file.bounds,
            vec![BoundRecord {
                id: 12,
                bound: 11,
                orientation: true,
                outer: false
            }]
        );
        assert_eq!(
            file.surface_curves,
            vec![SurfaceCurveRecord {
                id: 13,
                kind: SurfaceCurveKind::Surface,
                curve_3d: 9,
                associated: vec![14]
            }]
        );
        assert_eq!(
            file.pcurves,
            vec![PcurveRecord {
                id: 14,
                basis_surface: 5,
                representation: 15
            }]
        );
        assert_eq!(
            file.faces,
            vec![FaceRecord {
                id: 16,
                surface: 5,
                bounds: vec![12],
                same_sense: true,
                polygon: None,
            }]
        );
        assert_eq!(
            file.shells,
            vec![ShellRecord {
                id: 17,
                faces: vec![16],
                closed: true
            }]
        );
        assert_eq!(
            file.solids,
            vec![SolidRecord {
                id: 18,
                shell: 17,
                voids: Vec::new()
            }]
        );
        assert_eq!(file.total(), 18);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
    }

    #[test]
    fn vertex_loop_record_is_extracted() {
        let file = run(&[
            pt(1, 0.0, 0.0, 1.0),
            Entity {
                id: 2,
                keyword: "vertex_point",
                params: vec![Param::Str("".into()), rr(1)].into(),
            },
            Entity {
                id: 3,
                keyword: "vertex_loop",
                params: vec![Param::Str("".into()), rr(2)].into(),
            },
        ])
        .unwrap();
        assert_eq!(
            file.vertex_loops,
            vec![VertexLoopRecord { id: 3, vertex: 2 }]
        );
        assert!(file.unsupported.is_empty());
    }

    #[test]
    fn shell_model_voids_and_oriented_shell_records_are_extracted() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=OPEN_SHELL('',());\n\
#2=CLOSED_SHELL('',());\n\
#3=ORIENTED_CLOSED_SHELL('',*,#2,.F.);\n\
#4=SHELL_BASED_SURFACE_MODEL('',(#1,#3));\n\
#5=BREP_WITH_VOIDS('',#2,(#3));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(
            file.shells,
            vec![
                ShellRecord {
                    id: 1,
                    faces: Vec::new(),
                    closed: false
                },
                ShellRecord {
                    id: 2,
                    faces: Vec::new(),
                    closed: true
                },
            ]
        );
        assert_eq!(
            file.oriented_shells,
            vec![OrientedShellRecord {
                id: 3,
                element: 2,
                orientation: false
            }]
        );
        assert_eq!(
            file.shell_models,
            vec![ShellModelRecord {
                id: 4,
                boundaries: vec![1, 3]
            }]
        );
        assert_eq!(
            file.solids,
            vec![SolidRecord {
                id: 5,
                shell: 2,
                voids: vec![3]
            }]
        );
    }

    #[test]
    fn connected_face_sets_and_face_based_surface_model_are_extracted() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CONNECTED_FACE_SET('',(#20,#21));\n\
#2=CONNECTED_FACE_SUB_SET('',(#20),#1);\n\
#3=FACE_BASED_SURFACE_MODEL('',(#1,#2));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(
            file.connected_face_sets,
            vec![
                ConnectedFaceSetRecord {
                    id: 1,
                    faces: vec![20, 21],
                    parent: None,
                },
                ConnectedFaceSetRecord {
                    id: 2,
                    faces: vec![20],
                    parent: Some(1),
                },
            ]
        );
        assert_eq!(
            file.face_based_surface_models,
            vec![FaceBasedSurfaceModelRecord {
                id: 3,
                face_sets: vec![1, 2],
            }]
        );
    }

    /// Streams a small Part 21 text through the real parser into the mapper.
    #[test]
    fn parses_a_full_model_from_text() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CYLINDRICAL_SURFACE('',#4,3.5);\n\
#6=ADVANCED_FACE('',(#7),#5,.T.);\n\
#7=FACE_OUTER_BOUND('',#8,.T.);\n\
#8=EDGE_LOOP('',(#9));\n\
#9=ORIENTED_EDGE('',*,*,#10,.T.);\n\
#10=EDGE_CURVE('',#11,#11,#12,.T.);\n\
#11=VERTEX_POINT('',#1);\n\
#12=LINE('',#1,#13);\n\
#13=VECTOR('',#3,1.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert_eq!(file.total(), 13);
        assert_eq!(file.faces.len(), 1);
        assert_eq!(file.faces[0].surface, 5);
        let MappedSurface::Cylinder(c) = file.model.surface(5).unwrap() else {
            panic!("expected cylinder");
        };
        assert_eq!(c.point(0.0, 0.0), Point3::new(3.5, 0.0, 0.0));
        assert_eq!(file.bounds.len(), 1);
        assert_eq!(file.loops.len(), 1);
        assert_eq!(file.oriented_edges.len(), 1);
        assert_eq!(file.edge_curves.len(), 1);
        assert_eq!(file.vertex_points.len(), 1);
    }

    #[test]
    fn complex_units_pass_through_counted() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#2=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert_eq!(file.total(), 1);
        assert!(file.unsupported.is_empty());
    }

    #[test]
    fn units_scale_mapped_geometry_into_mm_and_radians() {
        let file = run(&[
            Entity {
                id: 1,
                keyword: "length_unit&named_unit&si_unit",
                params: vec![
                    Param::Derived,
                    Param::Enumeration("milli"),
                    Param::Enumeration("metre"),
                ].into(),
            },
            Entity {
                id: 2,
                keyword: "named_unit&plane_angle_unit&si_unit",
                params: vec![
                    Param::Derived,
                    Param::Unset,
                    Param::Enumeration("radian"),
                ].into(),
            },
            Entity {
                id: 3,
                keyword: "length_measure_with_unit",
                params: vec![Param::Typed("length_measure".to_string().into(), Box::new(r(25.4))), rr(1)].into(),
            },
            Entity {
                id: 4,
                keyword: "conversion_based_unit&length_unit&named_unit",
                params: vec![Param::Str("INCH".into()), rr(3), Param::Derived].into(),
            },
            Entity {
                id: 5,
                keyword: "uncertainty_measure_with_unit",
                params: vec![
                    Param::Typed("length_measure".to_string().into(), Box::new(r(1e-6))),
                    rr(4),
                    Param::Str("".into()),
                    Param::Str("".into()),
                ].into(),
            },
            Entity {
                id: 6,
                keyword: "geometric_representation_context&global_uncertainty_assigned_context&global_unit_assigned_context&representation_context",
                params: vec![
                    Param::Int(3),
                    Param::List(vec![rr(5)].into()),
                    Param::List(vec![rr(4), rr(2)].into()),
                    Param::Str("".into()),
                    Param::Str("3D".into()),
                ].into(),
            },
            pt(10, 1.0, 2.0, 3.0),
            Entity {
                id: 11,
                keyword: "cartesian_point",
                params: vec![
                    Param::Str("".into()),
                    Param::List(vec![r(1.0), r(2.0)].into()),
                ].into(),
            },
            dir(12, 0.0, 0.0, 1.0),
            dir(13, 1.0, 0.0, 0.0),
            placement(14, 10, 12, 13),
            Entity {
                id: 15,
                keyword: "circle",
                params: vec![Param::Str("".into()), rr(14), r(0.5)].into(),
            },
            Entity {
                id: 16,
                keyword: "vector",
                params: vec![Param::Str("".into()), rr(13), r(2.0)].into(),
            },
            pt(20, 0.0, 0.0, 0.0),
            pt(21, 1.0, 0.0, 0.0),
            pt(22, 2.0, 0.0, 0.0),
            pt(23, 3.0, 0.0, 0.0),
            Entity {
                id: 24,
                keyword: "b_spline_curve_with_knots",
                params: vec![
                    Param::Str("".into()),
                    i(3),
                    Param::List(vec![rr(20), rr(21), rr(22), rr(23)].into()),
                    Param::Enumeration("unspecified"),
                    Param::Enumeration("f"),
                    Param::Enumeration("f"),
                    Param::List(vec![i(4), i(4)].into()),
                    Param::List(vec![r(0.0), r(1.0)].into()),
                    Param::Enumeration("unspecified"),
                ].into(),
            },
        ])
        .unwrap();
        assert!((file.units.length_to_mm - 25.4).abs() < 1e-12);
        assert!((file.units.angle_to_rad - 1.0).abs() < 1e-12);
        assert!((file.uncertainty_mm.unwrap() - 25.4e-6).abs() < 1e-12);
        let Some(MappedPoint::P3(scaled)) = file.model.point(10) else {
            panic!("expected 3D point");
        };
        assert!((*scaled - Point3::new(25.4, 50.8, 76.2)).norm() < 1e-12);
        // 2D pcurve points are parameter values, not lengths.
        assert_eq!(
            file.model.point(11),
            Some(&MappedPoint::P2(Point2::new(1.0, 2.0)))
        );
        assert!((file.model.vector(16).unwrap().magnitude - 50.8).abs() < 1e-12);
        let MappedCurve::Circle(circle) = file.model.curve(15).unwrap() else {
            panic!("expected circle");
        };
        assert!((circle.center() - Point3::new(25.4, 50.8, 76.2)).norm() < 1e-12);
        assert!((circle.radius() - 12.7).abs() < 1e-12);
        let MappedCurve::Spline(spline) = file.model.curve(24).unwrap() else {
            panic!("expected spline");
        };
        assert_eq!(spline.domain(), (0.0, 1.0));
        assert!((spline.controls()[3].x - 76.2).abs() < 1e-12);
    }

    #[test]
    fn parsed_inch_context_scales_geometry() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n\
#3=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);\n\
#4=( CONVERSION_BASED_UNIT('INCH',#3) LENGTH_UNIT() NAMED_UNIT(#2) );\n\
#5=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n\
#6=( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );\n\
#7=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-6),#4,'distance_accuracy_value','');\n\
#8=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#7)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#5,#6)) REPRESENTATION_CONTEXT('','3D') );\n\
#9=CARTESIAN_POINT('',(1.,2.,3.));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!((file.units.length_to_mm - 25.4).abs() < 1e-12);
        assert!((file.units.angle_to_rad - 1.0).abs() < 1e-12);
        assert!((file.uncertainty_mm.unwrap() - 25.4e-6).abs() < 1e-12);
        let Some(MappedPoint::P3(point)) = file.model.point(9) else {
            panic!("expected 3D point");
        };
        assert!((*point - Point3::new(25.4, 50.8, 76.2)).norm() < 1e-12);
    }

    #[test]
    fn degree_angle_unit_scales_cone_semi_angle() {
        let file = run(&[
            Entity {
                id: 1,
                keyword: "named_unit&plane_angle_unit&si_unit",
                params: vec![
                    Param::Derived,
                    Param::Unset,
                    Param::Enumeration("radian"),
                ].into(),
            },
            Entity {
                id: 2,
                keyword: "plane_angle_measure_with_unit",
                params: vec![
                    Param::Typed(
                        "plane_angle_measure".to_string().into(),
                        Box::new(r(std::f64::consts::PI / 180.0)),
                    ),
                    rr(1),
                ].into(),
            },
            Entity {
                id: 3,
                keyword: "conversion_based_unit&named_unit&plane_angle_unit",
                params: vec![Param::Str("DEGREE".into()), rr(2), Param::Derived].into(),
            },
            Entity {
                id: 4,
                keyword: "geometric_representation_context&global_unit_assigned_context&representation_context",
                params: vec![
                    Param::Int(3),
                    Param::List(vec![rr(3)].into()),
                    Param::Str("".into()),
                    Param::Str("".into()),
                ].into(),
            },
            pt(5, 0.0, 0.0, 0.0),
            dir(6, 0.0, 0.0, 1.0),
            dir(7, 1.0, 0.0, 0.0),
            placement(8, 5, 6, 7),
            Entity {
                id: 9,
                keyword: "conical_surface",
                params: vec![Param::Str("".into()), rr(8), r(1.0), r(45.0)].into(),
            },
        ])
        .unwrap();
        assert!((file.units.angle_to_rad - std::f64::consts::PI / 180.0).abs() < 1e-12);
        let MappedSurface::Cone(cone) = file.model.surface(9).unwrap() else {
            panic!("expected cone");
        };
        assert!((cone.semi_angle() - std::f64::consts::FRAC_PI_4).abs() < 1e-12);
        assert!((cone.apex() - Point3::new(0.0, 0.0, -1.0)).norm() < 1e-12);
    }

    #[test]
    fn negative_cone_semi_angle_maps_signed() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CONICAL_SURFACE('',#4,1.,-0.7853981633974483);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let Some(MappedSurface::Cone(cone)) = file.model.surface(5) else {
            panic!("expected a cone");
        };
        assert!(
            (cone.semi_angle() + std::f64::consts::FRAC_PI_4).abs() < 1e-12,
            "signed semi-angle {}",
            cone.semi_angle()
        );
        assert!(
            (cone.v_zero() + 1.0).abs() < 1e-12,
            "v_zero {}",
            cone.v_zero()
        );
        assert!((cone.apex() - Point3::new(0.0, 0.0, 1.0)).norm() < 1e-12);
        let (vf, vs) = {
            let (_, _, vf, vs) = surface_parameter_transform(
                &file.model,
                file.model.surface(5).unwrap(),
                &file.units,
                0,
            );
            (vf, vs)
        };
        assert!(
            (vf - 1.0).abs() < 1e-12 && (vs + 1.0).abs() < 1e-12,
            "{vf} {vs}"
        );
        let p = cone.point(0.0, -1.0);
        assert!((p - Point3::new(1.0, 0.0, 0.0)).norm() < 1e-12, "{p:?}");
    }

    #[test]
    fn chunked_feeding_does_not_change_results() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=SPHERICAL_SURFACE('',#4,2.0);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let mut reference = None;
        for chunk in [1usize, 7, 64, 4096] {
            let mut driver = Driver::new();
            let mut mapper = GeometryMapper::new();
            for piece in text.as_bytes().chunks(chunk) {
                driver.feed(piece, &mut mapper).unwrap();
            }
            driver.finish(&mut mapper).unwrap();
            let file = mapper.finalize().unwrap();
            let snapshot = (file.model.sizes(), file.faces.len(), file.total());
            match &reference {
                None => reference = Some(snapshot),
                Some(expected) => assert_eq!(&snapshot, expected, "chunk {chunk}"),
            }
        }
    }

    #[test]
    fn polylines_map_as_piecewise_linear_splines() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(2.,0.,0.));\n\
#3=CARTESIAN_POINT('',(2.,3.,0.));\n\
#4=POLYLINE('',(#1,#2,#3));\n\
#5=CARTESIAN_POINT('',(1.,2.));\n\
#6=CARTESIAN_POINT('',(4.,2.));\n\
#7=CARTESIAN_POINT('',(7.,2.));\n\
#8=POLYLINE('',(#5,#6,#7));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(file.polylines.len(), 2);
        let Some(MappedCurve::Spline(spline)) = file.model.curve(4) else {
            panic!("expected 3D polyline spline");
        };
        assert_eq!(spline.degree(), 1);
        assert_eq!(spline.controls().len(), 3);
        assert_eq!(spline.domain(), (0.0, 2.0));
        for (t, expected) in [
            (0.0, Point3::new(0.0, 0.0, 0.0)),
            (1.0, Point3::new(2.0, 0.0, 0.0)),
            (2.0, Point3::new(2.0, 3.0, 0.0)),
            (0.5, Point3::new(1.0, 0.0, 0.0)),
            (1.5, Point3::new(2.0, 1.5, 0.0)),
        ] {
            let p = spline.point(t).unwrap();
            assert!(
                (p - expected).norm() < 1e-12,
                "t={t}: {p:?} vs {expected:?}"
            );
        }
        let Some(Curve2::Spline(spline)) = file.model.curve2d(8) else {
            panic!("expected 2D polyline spline");
        };
        assert_eq!(spline.degree(), 1);
        assert_eq!(spline.controls().len(), 3);
        assert_eq!(spline.domain(), (0.0, 2.0));
        for (t, expected) in [
            (0.0, Point2::new(1.0, 2.0)),
            (1.0, Point2::new(4.0, 2.0)),
            (2.0, Point2::new(7.0, 2.0)),
        ] {
            let p = spline.point(t).unwrap();
            assert!(
                (p.x - expected.x).abs() < 1e-12 && (p.y - expected.y).abs() < 1e-12,
                "t={t}: ({}, {}) vs {expected:?}",
                p.x,
                p.y
            );
        }
    }

    #[test]
    fn geometric_set_records_and_bare_real_trims_map() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CARTESIAN_POINT('',(1.,0.,0.));\n\
#7=POLYLINE('',(#1,#6));\n\
#8=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.F.,#7);\n\
#9=OUTER_BOUNDARY_CURVE('',(#8),.F.);\n\
#10=CURVE_BOUNDED_SURFACE('',#5,(#9),.F.);\n\
#11=GEOMETRIC_SET('',(#10,#7));\n\
#12=GEOMETRIC_CURVE_SET('cs',(#6));\n\
#13=DIRECTION('',(1.,0.,0.));\n\
#14=VECTOR('',#13,2.);\n\
#15=LINE('',#1,#14);\n\
#16=TRIMMED_CURVE('',#15,(1.),(3.),.T.,.PARAMETER.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(
            file.polylines,
            vec![PolylineRecord {
                id: 7,
                points: vec![1, 6],
            }]
        );
        assert_eq!(
            file.composite_segments,
            vec![CompositeSegmentRecord {
                id: 8,
                transition: TransitionCode::Continuous,
                same_sense: false,
                parent_curve: 7,
                param_length_mm: None,
            }]
        );
        assert_eq!(
            file.composite_curves,
            vec![CompositeCurveRecord {
                id: 9,
                segments: vec![8],
                boundary: true,
                outer: true,
            }]
        );
        assert_eq!(
            file.curve_bounded_surfaces,
            vec![CurveBoundedSurfaceRecord {
                id: 10,
                basis_surface: 5,
                boundaries: vec![9],
                implicit_outer: false,
            }]
        );
        assert_eq!(
            file.geometric_sets,
            vec![
                GeometricSetRecord {
                    id: 11,
                    elements: vec![10, 7],
                    curve_set: false,
                },
                GeometricSetRecord {
                    id: 12,
                    elements: vec![6],
                    curve_set: true,
                },
            ]
        );
        let Some(MappedCurve::Trimmed {
            basis,
            u1,
            u2,
            sense,
        }) = file.model.curve(16)
        else {
            panic!("bare-real trimmed curve did not map");
        };
        assert!(matches!(basis.as_ref(), MappedCurve::Line(_, m) if (*m - 2.0).abs() < 1e-12));
        assert!((*u1 - 2.0).abs() < 1e-12 && (*u2 - 6.0).abs() < 1e-12 && *sense);
    }

    #[test]
    fn tessellated_faces_keep_declared_pnmax() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COORDINATES_LIST('',4,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(0.,0.,1.)));\n\
#2=TRIANGULATED_FACE('',#1,2,(),$,(),((1,2,3)));\n\
#3=COMPLEX_TRIANGULATED_FACE('',#1,$,(),$,(),((1,2,3,4)),());\n\
#4=TRIANGULATED_FACE('',#1,-1,(),$,(),((1,2,3)));\n\
#5=TRIANGULATED_FACE('',#1,3.5,(),$,(),((1,2,3)));\n\
#6=TRIANGULATED_FACE('',#1,0,(),$,(),((1,2,3)));\n\
#7=CUBIC_BEZIER_TRIANGULATED_FACE('',#1,7,(),$,((1,2,3,4,5,6,7,8,9,10)));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        let pnmax = |id: u64| {
            file.tessellated_faces
                .iter()
                .find(|face| face.id == id)
                .unwrap()
                .pnmax
        };
        assert_eq!(pnmax(2), Some(2));
        assert_eq!(pnmax(3), None);
        assert_eq!(pnmax(4), None);
        assert_eq!(pnmax(5), None);
        assert_eq!(pnmax(6), Some(0));
        assert_eq!(pnmax(7), Some(7));
    }

    #[test]
    fn tessellated_records_flatten_triangles_strips_and_fans() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COORDINATES_LIST('',4,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(0.,0.,1.)));\n\
#2=TRIANGULATED_FACE('',#1,4,(),$,(),((1,3,2),(1,2,4)));\n\
#3=COMPLEX_TRIANGULATED_FACE('',#1,4,(),$,(),((1,2,3,4)),((1,2,3)));\n\
#4=COMPLEX_TRIANGULATED_FACE('',#1,4,(),$,(4,3,2,1),((4,1,2,3)),());\n\
#5=TESSELLATED_SOLID('',(#2,#3),$);\n\
#6=TESSELLATED_SHELL('',(#2),$);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(file.coordinates_lists.len(), 1);
        assert_eq!(file.coordinates_lists[0].points.len(), 4);
        assert!((file.coordinates_lists[0].points[1] - Point3::new(1.0, 0.0, 0.0)).norm() <= 1e-12);
        let face = |id: u64| {
            file.tessellated_faces
                .iter()
                .find(|f| f.id == id)
                .unwrap()
                .triangles
                .clone()
        };
        assert_eq!(face(2), vec![[0, 2, 1], [0, 1, 3]]);
        assert_eq!(face(3), vec![[0, 1, 2], [2, 1, 3], [0, 1, 2]]);
        assert_eq!(face(4), vec![[0, 3, 2], [2, 3, 1]]);
        let record = |id: u64| {
            file.tessellated_faces
                .iter()
                .find(|face| face.id == id)
                .unwrap()
        };
        assert_eq!(record(3).strips, vec![vec![0, 1, 2, 3]]);
        assert_eq!(record(3).fans, vec![vec![0, 1, 2]]);
        assert_eq!(record(4).strips, vec![vec![3, 0, 1, 2]]);
        assert!(record(4).fans.is_empty());
        assert_eq!(
            file.tessellated_shapes,
            vec![
                crate::geom::TessellatedShapeRecord {
                    id: 5,
                    name: None,
                    items: vec![2, 3],
                    solid: true,
                    geometric_link: None,
                },
                crate::geom::TessellatedShapeRecord {
                    id: 6,
                    name: None,
                    items: vec![2],
                    solid: false,
                    geometric_link: None,
                },
            ]
        );
    }

    #[test]
    fn tessellated_face_validates_indices_and_accepts_empty_primitives() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#2=TRIANGULATED_FACE('valid',#10,4,(),$,(2,3,4),((1,2,3)));\n\
#3=COMPLEX_TRIANGULATED_FACE('bad corner',#10,4,(),$,(2,3,4),((1,2,4)),());\n\
#4=COMPLEX_TRIANGULATED_FACE('bad pnindex',#10,4,(),$,(1,5),((1,2,3)),());\n\
#5=COMPLEX_TRIANGULATED_FACE('null strip',#10,4,(),$,(),($),());\n\
#6=COMPLEX_TRIANGULATED_FACE('short strip',#10,4,(),$,(),((1,2)),());\n\
#7=COMPLEX_TRIANGULATED_FACE('zero corner',#10,4,(),$,(),((0,1,2)),());\n\
#8=TRIANGULATED_FACE('normals',#10,3,((0.,0.,1.),(0.,0.,1.),(0.,0.,1.)),$,(2,3,4),((1,2,3)));\n\
#9=TRIANGULATED_FACE('bad normals',#10,4,((0.,0.,1.),(0.,0.,1.)),$,(),((1,2,4)));\n\
#10=COORDINATES_LIST('',4,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(1.,1.,0.)));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        let face = |id: u64| file.tessellated_faces.iter().find(|face| face.id == id);
        assert_eq!(face(2).unwrap().triangles, vec![[1, 2, 3]]);
        assert_eq!(face(2).unwrap().point_index, vec![1, 2, 3]);
        assert_eq!(face(2).unwrap().node_triangles, vec![[0, 1, 2]]);
        assert!(face(2).unwrap().normals.is_empty());
        assert_eq!(face(8).unwrap().triangles, vec![[1, 2, 3]]);
        assert_eq!(face(8).unwrap().normals, vec![[0.0, 0.0, 1.0]; 3]);
        assert_eq!(face(9).unwrap().triangles, vec![[0, 1, 3]]);
        assert!(face(9).unwrap().normals.is_empty());
        assert!(face(3).is_none());
        assert!(face(4).is_none());
        assert!(face(5).unwrap().triangles.is_empty());
        assert!(face(6).unwrap().triangles.is_empty());
        assert!(face(7).is_none());
        assert_eq!(file.skip_reasons.get("tessellated corner index"), Some(&2));
        assert_eq!(file.skip_reasons.get("tessellated point index"), Some(&1));
    }

    #[test]
    fn tessellated_face_filters_exact_degenerates_and_keeps_small_triangles() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COORDINATES_LIST('',5,((0.,0.,0.),(1.,0.,0.),(2.,0.,0.),(1.E-100,0.,0.),(0.,1.E-100,0.)));\n\
#2=COMPLEX_TRIANGULATED_FACE('',#1,5,(),$,(),((1,2,3)),((1,4,5)));\n\
#3=COMPLEX_TRIANGULATED_FACE('',#1,5,(),$,(1,1,2,3),((1,2,3)),((1,2,3)));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        let face = |id: u64| {
            file.tessellated_faces
                .iter()
                .find(|face| face.id == id)
                .unwrap()
        };
        assert_eq!(face(2).triangles, vec![[0, 3, 4]]);
        assert!(face(3).triangles.is_empty());
    }

    #[test]
    fn tessellated_records_keep_geometric_links() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COORDINATES_LIST('',3,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
#2=CARTESIAN_POINT('',(0.,0.,0.));\n\
#3=DIRECTION('',(0.,0.,1.));\n\
#4=DIRECTION('',(1.,0.,0.));\n\
#5=AXIS2_PLACEMENT_3D('',#2,#3,#4);\n\
#6=PLANE('',#5);\n\
#7=TRIANGULATED_FACE('',#1,3,(),#6,(),((1,2,3)));\n\
#8=TESSELLATED_SHELL('',(#7),#6);\n\
#9=TRIANGULATED_FACE('',#1,3,(),$,(),((1,2,3)));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        let face = |id: u64| file.tessellated_faces.iter().find(|f| f.id == id).unwrap();
        assert_eq!(face(7).geometric_link, Some(6));
        assert_eq!(face(9).geometric_link, None);
        assert_eq!(file.tessellated_shapes[0].geometric_link, Some(6));
    }

    #[test]
    fn cubic_bezier_faces_and_tessellated_edges_record_schema_fields() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COORDINATES_LIST('',10,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(0.,0.,1.),(0.,0.,2.),(0.,0.,3.),(0.,0.,4.),(0.,0.,5.),(0.,0.,6.),(0.,0.,7.)));\n\
#2=CARTESIAN_POINT('',(0.,0.,0.));\n\
#3=DIRECTION('',(0.,0.,1.));\n\
#4=DIRECTION('',(1.,0.,0.));\n\
#5=AXIS2_PLACEMENT_3D('',#2,#3,#4);\n\
#6=PLANE('',#5);\n\
#7=CUBIC_BEZIER_TRIANGULATED_FACE('',#1,10,(),#6,((1,2,3,4,5,6,7,8,9,10),(1,2,3,4,5,6,7,8,9)));\n\
#8=CUBIC_BEZIER_TESSELLATED_EDGE('e',#1,#6,(1,2,3,4));\n\
#9=TESSELLATED_EDGE('line',#1,$,(1,10));\n\
#10=TESSELLATED_CONNECTING_EDGE('conn',#1,$,(1,2,3),.T.,#7,#7,(1,2,3),(4,5,6));\n\
#11=CUBIC_TESSELLATED_CONNECTING_EDGE('cconn',#1,$,(1,2,3,4),.F.,#7,#7,(1,2,3,4),(1,2,3,4));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let face = &file.tessellated_faces[0];
        assert_eq!(face.id, 7);
        assert_eq!(face.coordinates, 1);
        assert_eq!(face.geometric_link, Some(6));
        assert!(face.triangles.is_empty());
        assert_eq!(face.cubic_triangles, vec![[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]]);

        let edge = |id: u64| {
            file.tessellated_edges
                .iter()
                .find(|edge| edge.id == id)
                .unwrap()
        };
        assert_eq!(
            *edge(8),
            TessellatedEdgeRecord {
                id: 8,
                name: Some("e".to_string()),
                coordinates: 1,
                geometric_link: Some(6),
                line_strip: vec![0, 1, 2, 3],
                cubic: true,
                smooth: None,
                face1: None,
                face2: None,
                line_strip_face1: Vec::new(),
                line_strip_face2: Vec::new(),
            }
        );
        assert_eq!(edge(9).line_strip, vec![0, 9]);
        assert!(!edge(9).cubic);
        assert_eq!(edge(10).smooth, Some(true));
        assert_eq!(edge(10).face1, Some(7));
        assert_eq!(edge(10).face2, Some(7));
        assert_eq!(edge(10).line_strip_face1, vec![0, 1, 2]);
        assert_eq!(edge(10).line_strip_face2, vec![3, 4, 5]);
        assert!(edge(11).cubic);
        assert_eq!(edge(11).smooth, Some(false));
        assert_eq!(edge(11).line_strip, vec![0, 1, 2, 3]);
    }

    #[test]
    fn trimmed_curve_parameter_cartesian_and_two_d_forms_map() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,2.);\n\
#4=LINE('',#1,#3);\n\
#5=TRIMMED_CURVE('',#4,(PARAMETER_VALUE(1.)),(PARAMETER_VALUE(4.)),.T.,.PARAMETER.);\n\
#6=CARTESIAN_POINT('',(3.,0.,0.));\n\
#7=CARTESIAN_POINT('',(7.,0.,0.));\n\
#8=TRIMMED_CURVE('',#4,(#6),(#7),.T.,.CARTESIAN.);\n\
#9=CARTESIAN_POINT('',(0.,0.));\n\
#10=DIRECTION('',(1.,0.));\n\
#11=VECTOR('',#10,2.);\n\
#12=LINE('',#9,#11);\n\
#13=TRIMMED_CURVE('',#12,(PARAMETER_VALUE(0.5)),(PARAMETER_VALUE(2.)),.T.,.PARAMETER.);\n\
#14=CARTESIAN_POINT('',(4.,0.));\n\
#15=TRIMMED_CURVE('',#12,(#14),(#9),.T.,.CARTESIAN.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let Some(MappedCurve::Trimmed {
            basis,
            u1,
            u2,
            sense,
        }) = file.model.curve(5)
        else {
            panic!("parameter trimmed curve did not map");
        };
        assert!(matches!(basis.as_ref(), MappedCurve::Line(_, m) if (*m - 2.0).abs() < 1e-12));
        assert!((*u1 - 2.0).abs() < 1e-12 && (*u2 - 8.0).abs() < 1e-12 && *sense);
        let Some(MappedCurve::Trimmed { u1: c1, u2: c2, .. }) = file.model.curve(8) else {
            panic!("cartesian trimmed curve did not map");
        };
        assert!((*c1 - 3.0).abs() < 1e-12 && (*c2 - 7.0).abs() < 1e-12);
        let Some(Curve2::Trimmed(trim2)) = file.model.curve2d(13) else {
            panic!("2D trimmed curve did not map");
        };
        assert!((trim2.u1 - 0.5).abs() < 1e-12 && (trim2.u2 - 2.0).abs() < 1e-12);
        assert!((trim2.basis.point(0.5) - Point2::new(1.0, 0.0)).norm() < 1e-12);
        assert!((trim2.basis.point(2.0) - Point2::new(4.0, 0.0)).norm() < 1e-12);
        let Some(Curve2::Trimmed(cart)) = file.model.curve2d(15) else {
            panic!("2D cartesian trimmed line did not map");
        };
        assert!(cart.u1.abs() < 1e-12 && (cart.u2 - 2.0).abs() < 1e-12 && !cart.sense);
        assert!((cart.basis.point(0.0) - Point2::new(0.0, 0.0)).norm() < 1e-12);
        assert!((cart.basis.point(2.0) - Point2::new(4.0, 0.0)).norm() < 1e-12);
    }

    #[test]
    fn trimmed_curve_clamps_to_bounded_basis_domain() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#20=CARTESIAN_POINT('',(0.,0.,0.));\n\
#21=CARTESIAN_POINT('',(1.,0.,0.));\n\
#22=B_SPLINE_CURVE_WITH_KNOTS('',1,(#20,#21),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);\n\
#23=TRIMMED_CURVE('',#22,(PARAMETER_VALUE(-1.)),(PARAMETER_VALUE(2.)),.T.,.PARAMETER.);\n\
#24=TRIMMED_CURVE('',#22,(PARAMETER_VALUE(2.)),(PARAMETER_VALUE(-1.)),.T.,.PARAMETER.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let Some(MappedCurve::Trimmed { u1, u2, sense, .. }) = file.model.curve(23) else {
            panic!("expected trimmed curve");
        };
        assert!((*u1).abs() < 1e-12 && (*u2 - 1.0).abs() < 1e-12 && *sense);
        let Some(MappedCurve::Trimmed { u1, u2, sense, .. }) = file.model.curve(24) else {
            panic!("expected reversed trimmed curve");
        };
        assert!((*u1).abs() < 1e-12 && (*u2 - 1.0).abs() < 1e-12 && !*sense);
    }

    #[test]
    fn trim_boundaries_reject_non_finite_values_and_normalize_periodic_windows() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,10.);\n\
#4=LINE('',#1,#3);\n\
#5=TRIMMED_CURVE('',#4,(PARAMETER_VALUE(1.E308)),(PARAMETER_VALUE(2.)),.T.,.PARAMETER.);\n\
#6=TRIMMED_CURVE('',#4,(PARAMETER_VALUE(1.E400)),(PARAMETER_VALUE(2.)),.T.,.PARAMETER.);\n\
#7=CARTESIAN_POINT('',(0.,0.,0.));\n\
#8=DIRECTION('',(0.,0.,1.));\n\
#9=DIRECTION('',(1.,0.,0.));\n\
#10=AXIS2_PLACEMENT_3D('',#7,#8,#9);\n\
#11=CIRCLE('',#10,1.);\n\
#12=TRIMMED_CURVE('',#11,(PARAMETER_VALUE(1.)),(PARAMETER_VALUE(1.)),.T.,.PARAMETER.);\n\
#13=TRIMMED_CURVE('',#11,(PARAMETER_VALUE(-1.5707963267948966)),(PARAMETER_VALUE(4.71238898038469)),.T.,.PARAMETER.);\n\
#14=TRIMMED_CURVE('',#11,(PARAMETER_VALUE(1.E16)),(PARAMETER_VALUE(1.E16)),.T.,.PARAMETER.);\n\
#15=CARTESIAN_POINT('',(0.,0.,0.));\n\
#16=DIRECTION('',(0.,0.,1.));\n\
#17=DIRECTION('',(1.,0.,0.));\n\
#18=AXIS2_PLACEMENT_3D('',#15,#16,#17);\n\
#19=PLANE('',#18);\n\
#20=RECTANGULAR_TRIMMED_SURFACE('',#19,0.,1.E400,0.,1.,.T.,.T.);\n\
#21=RECTANGULAR_TRIMMED_SURFACE('',#19,1.,1.,0.,1.,.T.,.T.);\n\
#22=RECTANGULAR_TRIMMED_SURFACE('',#19,0.,2.,1.,1.,.T.,.T.);\n\
#23=CARTESIAN_POINT('',(0.,0.));\n\
#24=DIRECTION('',(1.,0.));\n\
#25=VECTOR('',#24,10.);\n\
#26=LINE('',#23,#25);\n\
#27=TRIMMED_CURVE('',#26,(PARAMETER_VALUE(1.E400)),(PARAMETER_VALUE(2.)),.T.,.PARAMETER.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.model.curve(5).is_none());
        assert!(file.model.curve(6).is_none());
        assert!(file.model.curve(27).is_none());
        assert_eq!(
            file.skip_reasons.get("non-finite trimmed curve parameter"),
            Some(&3)
        );
        let tau = std::f64::consts::TAU;
        for id in [12, 13, 14] {
            let Some(MappedCurve::Trimmed { u1, u2, sense, .. }) = file.model.curve(id) else {
                panic!("periodic trimmed curve {id} did not map");
            };
            assert!(u1.is_finite() && u2.is_finite());
            assert!((*u2 - *u1 - tau).abs() < 1e-9, "{id}: {u1} {u2}");
            assert!(*sense);
        }
        for id in 20..=22 {
            assert!(file.model.surface(id).is_none(), "surface {id}");
        }
        assert_eq!(
            file.skip_reasons.get("non-finite trimmed surface bound"),
            Some(&1)
        );
        assert_eq!(
            file.skip_reasons.get("zero-width trimmed surface bounds"),
            Some(&2)
        );
    }

    /// A quadratic quasi-uniform curve with four control points is the
    /// same B-spline as its explicit `B_SPLINE_CURVE_WITH_KNOTS` twin
    /// (knots 0,1,2 with end multiplicity 3), with or without the name
    /// slots a complex instance may carry.
    #[test]
    fn quasi_uniform_curve_matches_explicit_knots() {
        let body = |record: &str| {
            let text = format!(
                "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#10=CARTESIAN_POINT('',(0.,0.,0.));\n\
#11=CARTESIAN_POINT('',(1.,0.,0.));\n\
#12=CARTESIAN_POINT('',(2.,1.,0.));\n\
#13=CARTESIAN_POINT('',(3.,1.,0.));\n{record}\nENDSEC;\nEND-ISO-10303-21;\n"
            );
            let mut driver = Driver::new();
            let mut mapper = GeometryMapper::new();
            driver.feed(text.as_bytes(), &mut mapper).unwrap();
            driver.finish(&mut mapper).unwrap();
            let file = mapper.finalize().unwrap();
            assert!(
                file.unsupported.is_empty(),
                "unsupported: {:?}",
                file.unsupported
            );
            match file.model.curve(100).expect("curve mapped") {
                MappedCurve::Spline(s) => s.clone(),
                other => panic!("expected a spline, got {other:?}"),
            }
        };
        let quasi =
            body("#100=QUASI_UNIFORM_CURVE('cv',2,(#10,#11,#12,#13),.UNSPECIFIED.,.F.,.U.);");
        let quasi_complex = body(
            "#100=(BOUNDED_CURVE()B_SPLINE_CURVE('cv',2,(#10,#11,#12,#13),.UNSPECIFIED.,.F.,.U.)\
CURVE()GEOMETRIC_REPRESENTATION_ITEM()QUASI_UNIFORM_CURVE()REPRESENTATION_ITEM(''));",
        );
        let explicit = body(
            "#100=B_SPLINE_CURVE_WITH_KNOTS('cv',2,(#10,#11,#12,#13),.UNSPECIFIED.,.F.,.U.,\
(3,1,3),(0.,1.,2.),.UNSPECIFIED.);",
        );
        for t in [0.0, 0.5, 1.0, 1.5, 2.0] {
            let a = quasi.point(t).unwrap();
            let b = quasi_complex.point(t).unwrap();
            let c = explicit.point(t).unwrap();
            assert!(
                (a - b).norm() < 1e-12 && (a - c).norm() < 1e-12,
                "mismatch at {t}"
            );
        }
        let domain = quasi.domain();
        assert!((domain.0 - 0.0).abs() < 1e-12 && (domain.1 - 2.0).abs() < 1e-12);
    }

    /// A uniform cubic with multiplicity-1 ends (an unclamped knot
    /// vector) must clamp into the same geometry as its explicit
    /// `B_SPLINE_CURVE_WITH_KNOTS` twin: insert the boundary knots to
    /// multiplicity `degree`, cut the window at [3, 4] and force the end
    /// multiplicities to degree + 1 (the old trim degenerated the piece
    /// into two poles).
    #[test]
    fn uniform_curve_clamps_into_its_explicit_twin() {
        let build = |record: &str| {
            let text = format!(
                "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#10=CARTESIAN_POINT('',(0.,0.,0.));\n\
#11=CARTESIAN_POINT('',(1.,1.,0.));\n\
#12=CARTESIAN_POINT('',(2.,0.,0.));\n\
#13=CARTESIAN_POINT('',(3.,1.,0.));\n{record}\nENDSEC;\nEND-ISO-10303-21;\n"
            );
            let mut driver = Driver::new();
            let mut mapper = GeometryMapper::new();
            driver.feed(text.as_bytes(), &mut mapper).unwrap();
            driver.finish(&mut mapper).unwrap();
            let file = mapper.finalize().unwrap();
            assert!(
                file.unsupported.is_empty(),
                "unsupported: {:?}",
                file.unsupported
            );
            match file.model.curve(100).expect("curve mapped") {
                MappedCurve::Spline(s) => s.clone(),
                other => panic!("expected a spline, got {other:?}"),
            }
        };
        let uniform = build(
            "#100=(BOUNDED_CURVE()B_SPLINE_CURVE('cv',3,(#10,#11,#12,#13),.UNSPECIFIED.,.F.,.U.)\
CURVE()GEOMETRIC_REPRESENTATION_ITEM()UNIFORM_CURVE()RATIONAL_B_SPLINE_CURVE(\
(1.0,3.0,1.0,1.0))REPRESENTATION_ITEM(''));",
        );
        let explicit = build(
            "#100=(BOUNDED_CURVE()B_SPLINE_CURVE('cv',3,(#10,#11,#12,#13),.UNSPECIFIED.,.F.,.U.)\
B_SPLINE_CURVE_WITH_KNOTS((1,1,1,1,1,1,1,1),(0.,1.,2.,3.,4.,5.,6.,7.),.UNSPECIFIED.)\
CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((1.0,3.0,1.0,1.0))\
REPRESENTATION_ITEM(''));",
        );
        let udomain = uniform.domain();
        assert!((udomain.0 - 3.0).abs() < 1e-12 && (udomain.1 - 4.0).abs() < 1e-12);
        for step in 0..=8 {
            let t = 3.0 + (step as f64) / 8.0;
            let a = uniform.point(t).unwrap();
            let b = explicit.point(t).unwrap();
            assert!(
                (a - b).norm() < 1e-9,
                "clamped uniform drifts at {t}: {a:?} vs {b:?}"
            );
        }
        // The rational weights lift the span middle above the unweighted
        // 0.5 (knot 3 sits on a multiplicity-1 knot, so the half-open
        // evaluation takes the right limit there).
        let mid = uniform.point(3.5).unwrap();
        assert!(mid.y > 0.7, "weights should lift the middle: {mid:?}");
    }

    #[test]
    fn csg_boolean_wireframe_and_profile_records_extract() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#4=CARTESIAN_POINT('',(0.,0.,0.));\n\
#5=DIRECTION('',(0.,0.,1.));\n\
#6=AXIS1_PLACEMENT('',#4,#5);\n\
#7=RIGHT_CIRCULAR_CYLINDER('cyl',#6,2.,1.);\n\
#8=RIGHT_CIRCULAR_CONE('cone',#6,1.,0.5,0.7853981633974483);\n\
#9=BOOLEAN_RESULT('join',.UNION.,#7,#8);\n\
#10=BOOLEAN_RESULT('cut',.DIFFERENCE.,#7,#9);\n\
#20=CARTESIAN_POINT('',(0.,0.,0.));\n\
#21=CARTESIAN_POINT('',(10.,0.,0.));\n\
#22=VERTEX_POINT('',#20);\n\
#23=VERTEX_POINT('',#21);\n\
#24=DIRECTION('',(1.,0.,0.));\n\
#25=VECTOR('',#24,1.);\n\
#26=LINE('',#20,#25);\n\
#27=EDGE_CURVE('',#22,#23,#26,.T.);\n\
#28=CONNECTED_EDGE_SET('loop',(#27));\n\
#29=EDGE_BASED_WIREFRAME_MODEL('wire',(#28));\n\
#30=EDGE_BASED_WIREFRAME_SHAPE_REPRESENTATION('wire rep',(#29),#3);\n\
#31=CARTESIAN_POINT('',(0.,0.));\n\
#32=DIRECTION('',(1.,0.));\n\
#33=AXIS2_PLACEMENT_2D('',#31,#32);\n\
#34=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('2D',(#33),#3);\n\
#35=CIRCULAR_CLOSED_PROFILE('circular profile',' ',#4,.F.);\n\
#40=CARTESIAN_POINT('',(1.,2.,3.));\n\
#41=DIRECTION('',(0.,0.,1.));\n\
#42=DIRECTION('',(1.,0.,0.));\n\
#43=AXIS2_PLACEMENT_3D('',#40,#41,#42);\n\
#44=SPHERE('ball',2.5,#40);\n\
#45=BLOCK('block',#43,2.,3.,4.);\n\
#46=RIGHT_ANGULAR_WEDGE('wedge',#43,4.,3.,2.,1.);\n\
#47=TORUS('ring',#6,4.,1.);\n\
#48=PLANE('',#43);\n\
#49=HALF_SPACE_SOLID('hs',#48,.T.);\n\
#50=BOX_DOMAIN(#40,2.,3.,4.);\n\
#51=BOXED_HALF_SPACE('boxed',#48,.F.,#50);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();

        assert_eq!(file.csg_primitives.len(), 8);
        let cylinder = &file.csg_primitives[0];
        assert_eq!(cylinder.id, 7);
        assert_eq!(cylinder.name.as_deref(), Some("cyl"));
        assert_eq!(cylinder.kind(), CsgPrimitiveKind::RightCircularCylinder);
        assert_eq!(cylinder.placement, CsgPrimitivePlacement::Axis1(6));
        assert_eq!(
            cylinder.shape,
            CsgPrimitiveShape::RightCircularCylinder {
                height_mm: 2.0,
                radius_mm: 1.0,
            }
        );
        let cone = &file.csg_primitives[1];
        assert_eq!(cone.id, 8);
        assert_eq!(cone.kind(), CsgPrimitiveKind::RightCircularCone);
        assert_eq!(cone.placement, CsgPrimitivePlacement::Axis1(6));
        let CsgPrimitiveShape::RightCircularCone {
            height_mm,
            radius_mm,
            semi_angle_rad,
        } = cone.shape
        else {
            panic!("cone shape");
        };
        assert!((height_mm - 1.0).abs() < 1e-12);
        assert!((radius_mm - 0.5).abs() < 1e-12);
        assert!((semi_angle_rad - std::f64::consts::FRAC_PI_4).abs() < 1e-12);
        assert_eq!(
            file.csg_primitives[2].placement,
            CsgPrimitivePlacement::Point(40)
        );
        assert_eq!(
            file.csg_primitives[2].shape,
            CsgPrimitiveShape::Sphere { radius_mm: 2.5 }
        );
        assert_eq!(
            file.csg_primitives[3].placement,
            CsgPrimitivePlacement::Axis2(43)
        );
        assert_eq!(
            file.csg_primitives[3].shape,
            CsgPrimitiveShape::Block {
                x_mm: 2.0,
                y_mm: 3.0,
                z_mm: 4.0,
            }
        );
        assert_eq!(
            file.csg_primitives[4].shape,
            CsgPrimitiveShape::RightAngularWedge {
                x_mm: 4.0,
                y_mm: 3.0,
                z_mm: 2.0,
                ltx_mm: 1.0,
            }
        );
        assert_eq!(
            file.csg_primitives[5].placement,
            CsgPrimitivePlacement::Axis1(6)
        );
        assert_eq!(
            file.csg_primitives[5].shape,
            CsgPrimitiveShape::Torus {
                major_radius_mm: 4.0,
                minor_radius_mm: 1.0,
            }
        );
        assert_eq!(
            file.csg_primitives[6].placement,
            CsgPrimitivePlacement::Surface(48)
        );
        assert_eq!(
            file.csg_primitives[6].shape,
            CsgPrimitiveShape::HalfSpace {
                agreement_flag: true,
                enclosure: None,
            }
        );
        assert_eq!(
            file.csg_primitives[7].shape,
            CsgPrimitiveShape::HalfSpace {
                agreement_flag: false,
                enclosure: Some(CsgBoxDomain {
                    id: 50,
                    corner: 40,
                    x_mm: 2.0,
                    y_mm: 3.0,
                    z_mm: 4.0,
                }),
            }
        );

        assert_eq!(file.boolean_results.len(), 2);
        let join = &file.boolean_results[0];
        assert_eq!(join.id, 9);
        assert_eq!(join.name.as_deref(), Some("join"));
        assert_eq!(join.operator, BooleanOperator::Union);
        assert_eq!(join.first_operand, 7);
        assert_eq!(join.second_operand, 8);
        let cut = &file.boolean_results[1];
        assert_eq!(cut.operator, BooleanOperator::Difference);
        assert_eq!(cut.first_operand, 7);
        assert_eq!(cut.second_operand, 9);

        assert_eq!(file.connected_edge_sets.len(), 1);
        assert_eq!(file.connected_edge_sets[0].id, 28);
        assert_eq!(file.connected_edge_sets[0].name.as_deref(), Some("loop"));
        assert_eq!(file.connected_edge_sets[0].edges, vec![27]);

        assert_eq!(file.edge_based_wireframe_models.len(), 1);
        assert_eq!(file.edge_based_wireframe_models[0].id, 29);
        assert_eq!(
            file.edge_based_wireframe_models[0].name.as_deref(),
            Some("wire")
        );
        assert_eq!(file.edge_based_wireframe_models[0].boundaries, vec![28]);

        assert_eq!(file.wireframe_representations.len(), 2);
        let edge_rep = &file.wireframe_representations[0];
        assert_eq!(edge_rep.id, 30);
        assert_eq!(edge_rep.kind, WireframeRepresentationKind::EdgeBased);
        assert_eq!(edge_rep.name.as_deref(), Some("wire rep"));
        assert_eq!(edge_rep.items, vec![29]);
        assert_eq!(edge_rep.context, Some(3));
        let two_d = &file.wireframe_representations[1];
        assert_eq!(two_d.id, 34);
        assert_eq!(two_d.kind, WireframeRepresentationKind::TwoD);
        assert_eq!(two_d.name.as_deref(), Some("2D"));
        assert_eq!(two_d.items, vec![33]);
        assert_eq!(two_d.context, Some(3));

        assert_eq!(file.circular_closed_profiles.len(), 1);
        let profile = &file.circular_closed_profiles[0];
        assert_eq!(profile.id, 35);
        assert_eq!(profile.name.as_deref(), Some("circular profile"));
        assert!(profile.description.is_none());
        assert_eq!(profile.of_shape, 4);
        assert!(!profile.product_definitional);
    }

    #[test]
    fn shell_based_wireframe_records_extract() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=VERTEX_POINT('',#1);\n\
#3=VERTEX_LOOP('',#2);\n\
#4=WIRE_SHELL('wires',(#3));\n\
#5=VERTEX_SHELL('point',#3);\n\
#6=SHELL_BASED_WIREFRAME_MODEL('shell wire',(#4,#5));\n\
#7=SHELL_BASED_WIREFRAME_SHAPE_REPRESENTATION('shell rep',(#6),$);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(
            file.wire_shells,
            vec![WireShellRecord {
                id: 4,
                name: Some("wires".into()),
                loops: vec![3],
            }]
        );
        assert_eq!(
            file.vertex_shells,
            vec![VertexShellRecord {
                id: 5,
                name: Some("point".into()),
                vertex_loop: 3,
            }]
        );
        assert_eq!(
            file.shell_based_wireframe_models,
            vec![ShellBasedWireframeModelRecord {
                id: 6,
                name: Some("shell wire".into()),
                boundaries: vec![4, 5],
            }]
        );
        assert_eq!(file.wireframe_representations.len(), 1);
        let rep = &file.wireframe_representations[0];
        assert_eq!(rep.id, 7);
        assert_eq!(rep.kind, WireframeRepresentationKind::ShellBased);
        assert_eq!(rep.items, vec![6]);
        assert_eq!(rep.context, None);
    }

    #[test]
    fn rectangular_composite_surface_records_extract() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(0.,1.,0.));\n\
#3=CARTESIAN_POINT('',(1.,0.,0.));\n\
#4=CARTESIAN_POINT('',(1.,1.,0.));\n\
#5=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#2),(#3,#4)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);\n\
#6=SURFACE_PATCH(#5,.CONTINUOUS.,.CONT_SAME_GRADIENT.,.T.,.F.);\n\
#7=RECTANGULAR_COMPOSITE_SURFACE('grid',((#6)));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(
            file.surface_patches,
            vec![SurfacePatchRecord {
                id: 6,
                parent_surface: 5,
                u_transition: TransitionCode::Continuous,
                v_transition: TransitionCode::ContSameGradient,
                u_sense: true,
                v_sense: false,
            }]
        );
        assert_eq!(
            file.rectangular_composite_surfaces,
            vec![RectangularCompositeSurfaceRecord {
                id: 7,
                name: Some("grid".into()),
                segments: vec![vec![6]],
            }]
        );
    }

    #[test]
    fn extruded_solid_records_extract() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#4=DIRECTION('',(0.,0.,1.));\n\
#5=CURVE_BOUNDED_SURFACE('',#20,(#30),.F.);\n\
#6=FACE_SURFACE('',(),#20,.T.);\n\
#7=EXTRUDED_AREA_SOLID('area',#5,#4,4.);\n\
#8=EXTRUDED_FACE_SOLID('face',#6,#4,2.5);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(
            file.extruded_area_solids,
            vec![ExtrudedAreaSolidRecord {
                id: 7,
                name: Some("area".into()),
                swept_area: 5,
                direction: Vector3::new(0.0, 0.0, 1.0),
                depth_mm: 4.0,
            }]
        );
        assert_eq!(
            file.extruded_face_solids,
            vec![ExtrudedFaceSolidRecord {
                id: 8,
                name: Some("face".into()),
                swept_face: 6,
                direction: Vector3::new(0.0, 0.0, 1.0),
                depth_mm: 2.5,
            }]
        );
    }

    #[test]
    fn revolved_solid_records_extract() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#5=CURVE_BOUNDED_SURFACE('',#20,(#30),.F.);\n\
#6=FACE_SURFACE('',(),#20,.T.);\n\
#9=CARTESIAN_POINT('',(1.,2.,3.));\n\
#10=DIRECTION('',(0.,0.,1.));\n\
#11=AXIS1_PLACEMENT('',#9,#10);\n\
#12=REVOLVED_AREA_SOLID('rarea',#5,#11,1.5);\n\
#13=REVOLVED_FACE_SOLID('rface',#6,#11,6.283185307179586);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(
            file.revolved_area_solids,
            vec![RevolvedAreaSolidRecord {
                id: 12,
                name: Some("rarea".into()),
                swept_area: 5,
                axis: Axis1Frame {
                    origin: Point3::new(1.0, 2.0, 3.0),
                    dir: Vector3::new(0.0, 0.0, 1.0),
                },
                angle_rad: 1.5,
            }]
        );
        assert_eq!(
            file.revolved_face_solids,
            vec![RevolvedFaceSolidRecord {
                id: 13,
                name: Some("rface".into()),
                swept_face: 6,
                axis: Axis1Frame {
                    origin: Point3::new(1.0, 2.0, 3.0),
                    dir: Vector3::new(0.0, 0.0, 1.0),
                },
                angle_rad: std::f64::consts::TAU,
            }]
        );
    }

    #[test]
    fn tessellated_accuracy_representation_records_extract() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=TESSELLATED_SOLID('s',(),$);\n\
#2=TESSELLATED_SHAPE_REPRESENTATION_WITH_ACCURACY_PARAMETERS('',(#1),$,(0.1,0.5));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert_eq!(
            file.tessellated_accuracy_representations,
            vec![TessellatedAccuracyRepresentationRecord {
                id: 2,
                name: None,
                items: vec![1],
                context: None,
                parameters: vec![0.1, 0.5],
            }]
        );
        assert_eq!(file.assembly().rep_items.get(&2), Some(&vec![1]));
    }

    #[test]
    fn subtopology_records_extract() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
             #1=EDGE_CURVE('base',#10,#11,#12,.T.);\n\
             #2=SUBEDGE('',#1);\n\
             #3=PLANE('',#20);\n\
             #4=SUBFACE('',#3);\n\
             #5=PCURVE('',#3,#30);\n\
             #6=SEAM_EDGE('',#7,.T.,#5);\n\
             #7=EDGE_CURVE('seam',#10,#11,#12,.T.);\n\
             #8=PATH((#9));\n\
             #9=ORIENTED_EDGE('','',#7,.T.);\n\
             #11=ORIENTED_PATH('',#8,.F.);\n\
             #20=CARTESIAN_POINT('',(0.,0.,0.));\n\
             #30=DEFINITIONAL_REPRESENTATION('',(#31),$);\n\
             #31=CARTESIAN_POINT('',(0.,0.));\n\
             ENDSEC;\nEND-ISO-10303-21;\n",
        )
        .unwrap();
        assert_eq!(file.subedges.len(), 1);
        assert_eq!(file.subedges[0].parent_edge, 1);
        assert_eq!(file.subfaces.len(), 1);
        assert_eq!(file.subfaces[0].parent_face, 3);
        assert_eq!(file.seam_edges.len(), 1);
        assert_eq!(file.seam_edges[0].edge_element, 7);
        assert_eq!(file.seam_edges[0].pcurve, 5);
        assert_eq!(file.oriented_paths.len(), 1);
        assert_eq!(file.oriented_paths[0].path_element, 8);
        assert_eq!(file.oriented_paths[0].orientation, Some(false));
    }

    #[test]
    fn tessellated_wire_point_set_and_surface_set_records_extract() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));\n             ENDSEC;\nDATA;\n\
             #1=COORDINATES_LIST(3,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(0.,0.,1.),(1.,1.,1.)));\n\
             #2=TESSELLATED_POINT_SET('pts',#1,(1,2,5));\n\
             #3=TESSELLATED_WIRE('wire',(#4,#5),$);\n\
             #4=TESSELLATED_EDGE('e1',#1,$,(0,1));\n\
             #5=TESSELLATED_EDGE('e2',#1,$,(1,2));\n\
             #6=TRIANGULATED_SURFACE_SET('tri',#1,4,((0.,0.,1.)),(1,2,3,4),((1,2,3)));\n\
             #7=TESSELLATED_VERTEX('v',#1,$,4);\n\
             #8=COMPLEX_TRIANGULATED_SURFACE_SET('ctri',#1,5,((0.,0.,1.),(0.,1.,0.)),(1,2,3,4,5),((1,2,3,4)),((5,4,3)));\n\
             ENDSEC;\nEND-ISO-10303-21;\n",
        )
        .unwrap();
        assert_eq!(file.tessellated_point_sets.len(), 1);
        let points = &file.tessellated_point_sets[0];
        assert_eq!(points.coordinates, 1);
        assert_eq!(points.point_list, vec![0, 1, 4]);
        assert_eq!(file.tessellated_wires.len(), 1);
        assert_eq!(file.tessellated_wires[0].items, vec![4, 5]);
        assert_eq!(file.tessellated_wires[0].geometric_model_link, None);
        assert_eq!(
            file.tessellated_vertices,
            vec![TessellatedVertexRecord {
                id: 7,
                name: Some("v".to_string()),
                coordinates: 1,
                topological_link: None,
                point_index: 3,
            }]
        );
        assert_eq!(file.triangulated_surface_sets.len(), 2);
        let tri = &file.triangulated_surface_sets[0];
        assert_eq!(tri.coordinates, 1);
        assert_eq!(tri.pnmax, 4);
        assert_eq!(tri.normals, vec![[0.0, 0.0, 1.0]]);
        assert_eq!(tri.pnindex, vec![0, 1, 2, 3]);
        assert_eq!(tri.triangles, vec![[0, 1, 2]]);
        assert!(!tri.complex);
        assert!(file.triangulated_surface_sets[1].complex);
        assert_eq!(
            file.triangulated_surface_sets[1].pnindex,
            vec![0, 1, 2, 3, 4]
        );
        assert!(file.triangulated_surface_sets[1].triangles.is_empty());
        assert_eq!(
            file.triangulated_surface_sets[1].strips,
            vec![vec![0, 1, 2, 3]]
        );
        assert_eq!(file.triangulated_surface_sets[1].fans, vec![vec![4, 3, 2]]);
    }

    #[test]
    fn surface_curve_swept_solid_records_extract() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#5=CARTESIAN_POINT('',(0.,0.,0.));\n\
#6=DIRECTION('',(1.,0.,0.));\n\
#7=VECTOR('',#6,2.);\n\
#8=LINE('',#5,#7);\n\
#9=CARTESIAN_POINT('',(0.,0.,0.));\n\
#10=DIRECTION('',(0.,0.,1.));\n\
#11=DIRECTION('',(1.,0.,0.));\n\
#12=AXIS2_PLACEMENT_3D('',#9,#10,#11);\n\
#13=PLANE('',#12);\n\
#14=CIRCLE('',#12,5.);\n\
#15=CURVE_BOUNDED_SURFACE('',#13,(#20),.F.);\n\
#16=FACE_SURFACE('',(),#13,.T.);\n\
#30=SURFACE_CURVE_SWEPT_AREA_SOLID('sa',#15,#8,1.,2.5,#13);\n\
#31=SURFACE_CURVE_SWEPT_FACE_SOLID('sf',#16,#14,0.5,2.,#13);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(
            file.surface_curve_swept_area_solids,
            vec![SurfaceCurveSweptAreaSolidRecord {
                id: 30,
                name: Some("sa".into()),
                swept_area: 15,
                directrix: 8,
                start_param: 2.0,
                end_param: 5.0,
                reference_surface: 13,
            }]
        );
        assert_eq!(
            file.surface_curve_swept_face_solids,
            vec![SurfaceCurveSweptFaceSolidRecord {
                id: 31,
                name: Some("sf".into()),
                swept_face: 16,
                directrix: 14,
                start_param: 0.5,
                end_param: 2.0,
                reference_surface: 13,
            }]
        );
    }

    #[test]
    fn swept_disk_solid_record_extracts() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#5=CARTESIAN_POINT('',(0.,0.,0.));\n\
#6=DIRECTION('',(1.,0.,0.));\n\
#7=VECTOR('',#6,2.);\n\
#8=LINE('',#5,#7);\n\
#9=DIRECTION('',(0.,0.,1.));\n\
#10=DIRECTION('',(1.,0.,0.));\n\
#11=AXIS2_PLACEMENT_3D('',#5,#9,#10);\n\
#12=CIRCLE('',#11,5.);\n\
#20=SWEPT_DISK_SOLID('pipe',#8,2.,$,1.,2.5);\n\
#21=SWEPT_DISK_SOLID('shell',#12,1.,0.5,0.,6.283185307179586);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(
            file.swept_disk_solids,
            vec![
                SweptDiskSolidRecord {
                    id: 20,
                    name: Some("pipe".into()),
                    directrix: 8,
                    radius_mm: 2.0,
                    inner_radius_mm: None,
                    start_param: 2.0,
                    end_param: 5.0,
                },
                SweptDiskSolidRecord {
                    id: 21,
                    name: Some("shell".into()),
                    directrix: 12,
                    radius_mm: 1.0,
                    inner_radius_mm: Some(0.5),
                    start_param: 0.0,
                    end_param: std::f64::consts::TAU,
                },
            ]
        );
    }

    #[test]
    fn derived_cartesian_points_follow_schema_formulas() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CYLINDRICAL_POINT('',2.,1.5707963267948966,3.);\n\
#2=SPHERICAL_POINT('',2.,1.5707963267948966,0.);\n\
#3=POLAR_POINT('',2.,3.141592653589793);\n\
#4=CYLINDRICAL_POINT('',-1.,0.,0.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        )
        .unwrap();
        assert_eq!(file.unsupported.get("cylindrical_point"), Some(&1));
        let Some(MappedPoint::P3(cylindrical)) = file.model.point(1) else {
            panic!("cylindrical point did not map");
        };
        assert!((*cylindrical - Point3::new(0.0, 2.0, 3.0)).norm() < 1e-12);
        let Some(MappedPoint::P3(spherical)) = file.model.point(2) else {
            panic!("spherical point did not map");
        };
        assert!((*spherical - Point3::new(2.0, 0.0, 0.0)).norm() < 1e-12);
        let Some(MappedPoint::P2(polar)) = file.model.point(3) else {
            panic!("polar point did not map");
        };
        assert!((*polar - Point2::new(-2.0, 0.0)).norm() < 1e-12);
    }

    #[test]
    fn point_on_curve_and_surface_evaluate_step_parameters() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CIRCLE('',#4,2.);\n\
#6=POINT_ON_CURVE('',#5,1.5707963267948966);\n\
#7=PLANE('',#4);\n\
#8=POINT_ON_SURFACE('',#7,3.,-2.);\n\
#9=CONICAL_SURFACE('',#4,2.,0.7853981633974483);\n\
#10=POINT_ON_SURFACE('',#9,1.5707963267948966,1.);\n\
#11=CARTESIAN_POINT('',(1.,0.,0.));\n\
#12=DIRECTION('',(1.,0.,0.));\n\
#13=VECTOR('',#12,2.);\n\
#14=LINE('',#11,#13);\n\
#15=DIRECTION('',(0.,1.,0.));\n\
#16=VECTOR('',#15,3.);\n\
#17=SURFACE_OF_LINEAR_EXTRUSION('',#14,#16);\n\
#18=POINT_ON_SURFACE('',#17,0.5,2.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        )
        .unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let Some(MappedPoint::P3(on_curve)) = file.model.point(6) else {
            panic!("point on circle did not map");
        };
        assert!((*on_curve - Point3::new(0.0, 2.0, 0.0)).norm() < 1e-12);
        let Some(MappedPoint::P3(on_plane)) = file.model.point(8) else {
            panic!("point on plane did not map");
        };
        assert!((*on_plane - Point3::new(3.0, -2.0, 0.0)).norm() < 1e-12);
        let Some(MappedPoint::P3(on_cone)) = file.model.point(10) else {
            panic!("point on cone did not map");
        };
        assert!((*on_cone - Point3::new(0.0, 3.0, 1.0)).norm() < 1e-12);
        let Some(MappedPoint::P3(on_extrusion)) = file.model.point(18) else {
            panic!("point on extrusion did not map");
        };
        assert!(
            (*on_extrusion - Point3::new(2.0, 6.0, 0.0)).norm() < 1e-12,
            "{on_extrusion:?}"
        );
    }

    #[test]
    fn replica_operators_project_sparse_axes_per_base_axis() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(1.,0.,0.));\n\
#3=CARTESIAN_POINT('',(0.,1.,0.));\n\
#4=DIRECTION('',(0.,1.,0.));\n\
#5=DIRECTION('',(0.,0.,1.));\n\
#6=DIRECTION('',(1.,0.,0.));\n\
#7=DIRECTION('',(0.,0.,-1.));\n\
#8=DIRECTION('',(0.,-1.,0.));\n\
#9=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#4,$,#1,1.,$);\n\
#10=POINT_REPLICA('',#2,#9);\n\
#11=POINT_REPLICA('',#3,#9);\n\
#12=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1.,#6);\n\
#13=POINT_REPLICA('',#2,#12);\n\
#14=POINT_REPLICA('',#3,#12);\n\
#15=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,#8,#1,1.,#7);\n\
#16=POINT_REPLICA('',#2,#15);\n\
#17=POINT_REPLICA('',#3,#15);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        )
        .unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let close = |id: u64, want: Point3<f64>| {
            let Some(MappedPoint::P3(point)) = file.model.point(id) else {
                panic!("point replica #{id} did not map");
            };
            assert!(
                (*point - want).norm() < 1e-12,
                "#{id}: {point:?} vs {want:?}"
            );
        };
        close(10, Point3::new(0.0, 1.0, 0.0));
        close(11, Point3::new(-1.0, 0.0, 0.0));
        close(13, Point3::new(0.0, 1.0, 0.0));
        close(14, Point3::new(0.0, 0.0, 1.0));
        close(16, Point3::new(1.0, 0.0, 0.0));
        close(17, Point3::new(0.0, -1.0, 0.0));
    }

    #[test]
    fn point_replica_applies_2d_and_3d_operators() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(1.,2.,3.));\n\
#2=DIRECTION('',(0.,1.,0.));\n\
#3=DIRECTION('',(-1.,0.,0.));\n\
#4=CARTESIAN_POINT('',(10.,0.,0.));\n\
#5=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#2,#3,#4,2.,*);\n\
#6=POINT_REPLICA('',#1,#5);\n\
#7=CARTESIAN_POINT('',(2.,0.));\n\
#8=DIRECTION('',(0.,1.));\n\
#9=CARTESIAN_POINT('',(3.,0.));\n\
#10=CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#8,*,#9,0.5);\n\
#11=POINT_REPLICA('',#7,#10);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        )
        .unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let Some(MappedPoint::P3(point3)) = file.model.point(6) else {
            panic!("3D point replica did not map");
        };
        assert!((*point3 - Point3::new(6.0, 2.0, 6.0)).norm() < 1e-12);
        assert_eq!(
            file.model.point(11),
            Some(&MappedPoint::P2(Point2::new(3.0, 1.0)))
        );
    }

    #[test]
    fn point_replica_uses_2d_base_axis_projection() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(1.,1.));\n\
#2=DIRECTION('',(1.,0.));\n\
#3=DIRECTION('',(0.,1.));\n\
#4=DIRECTION('',(-1.,0.));\n\
#5=CARTESIAN_POINT('',(0.,0.));\n\
#6=CARTESIAN_TRANSFORMATION_OPERATOR_2D('',$,#2,#5,$);\n\
#7=CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#3,#2,#5,$);\n\
#8=CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#3,#4,#5,$);\n\
#9=POINT_REPLICA('',#1,#6);\n\
#10=POINT_REPLICA('',#1,#7);\n\
#11=POINT_REPLICA('',#1,#8);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        )
        .unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(
            file.model.point(9),
            Some(&MappedPoint::P2(Point2::new(1.0, -1.0))),
            "axis2-only operator uses the clockwise first axis"
        );
        assert_eq!(
            file.model.point(10),
            Some(&MappedPoint::P2(Point2::new(1.0, 1.0))),
            "axis2 flips the complement"
        );
        assert_eq!(
            file.model.point(11),
            Some(&MappedPoint::P2(Point2::new(-1.0, 1.0))),
            "axis2 keeps the complement orientation"
        );
    }

    #[test]
    fn degenerate_pcurve_maps_equivalent_and_2d_curve_points() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CARTESIAN_POINT('',(2.,3.));\n\
#7=DIRECTION('',(1.,0.));\n\
#8=AXIS2_PLACEMENT_2D('',#6,#7);\n\
#9=CIRCLE('',#8,4.);\n\
#10=DEFINITIONAL_REPRESENTATION('',(#9),#11);\n\
#11=( GEOMETRIC_REPRESENTATION_CONTEXT(2) REPRESENTATION_CONTEXT('2D SPACE','') );\n\
#12=DEGENERATE_PCURVE('',#5,#10);\n\
#13=CARTESIAN_POINT('',(5.,6.,7.));\n\
#14=EVALUATED_DEGENERATE_PCURVE('',#5,#10,#13);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        )
        .unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(
            file.degenerate_pcurves,
            vec![
                DegeneratePcurveRecord {
                    id: 12,
                    basis_surface: 5,
                    representation: 10,
                    equivalent_point: None,
                    evaluated: false,
                },
                DegeneratePcurveRecord {
                    id: 14,
                    basis_surface: 5,
                    representation: 10,
                    equivalent_point: Some(13),
                    evaluated: true,
                },
            ]
        );
        let Some(MappedPoint::P3(plain)) = file.model.point(12) else {
            panic!("plain degenerate pcurve did not map");
        };
        assert!((*plain - Point3::new(6.0, 3.0, 0.0)).norm() < 1e-12);
        let Some(MappedPoint::P3(evaluated)) = file.model.point(14) else {
            panic!("evaluated degenerate pcurve did not map");
        };
        assert!((*evaluated - Point3::new(5.0, 6.0, 7.0)).norm() < 1e-12);
    }

    #[test]
    fn offset_curve_2d_maps_and_evaluates() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.));\n\
#2=DIRECTION('',(1.,0.));\n\
#3=AXIS2_PLACEMENT_2D('',#1,#2);\n\
#4=CIRCLE('',#3,5.);\n\
#5=OFFSET_CURVE_2D('',#4,10.,.F.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        )
        .unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let Some(curve) = file.model.curve2d(5) else {
            panic!("2D offset curve did not map");
        };
        let Curve2::Offset(offset) = curve else {
            panic!("expected 2D offset curve");
        };
        // ISO 10303-42 offsets along the counter-clockwise left normal,
        // opposite the kernel carrier's clockwise normal.
        assert!((offset.distance + 10.0).abs() < 1e-12);
        let p0 = curve.point(0.0);
        assert!((p0.x + 5.0).abs() < 1e-9 && p0.y.abs() < 1e-9, "{p0:?}");
        let p1 = curve.point(std::f64::consts::FRAC_PI_2);
        assert!(p1.x.abs() < 1e-9 && (p1.y + 5.0).abs() < 1e-9, "{p1:?}");
    }

    #[test]
    fn polyhedral_csg_primitives_map_points_and_dimensions() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=CARTESIAN_POINT('',(0.,0.,0.));\n\
#11=DIRECTION('',(0.,0.,1.));\n\
#12=DIRECTION('',(1.,0.,0.));\n\
#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);\n\
#14=RECTANGULAR_PYRAMID('pyr',#13,2.,3.,6.);\n\
#20=CARTESIAN_POINT('',(0.,0.,0.));\n\
#21=CARTESIAN_POINT('',(2.,0.,0.));\n\
#22=CARTESIAN_POINT('',(0.,3.,0.));\n\
#23=CARTESIAN_POINT('',(0.,0.,4.));\n\
#24=TETRAHEDRON('tet',(#20,#21,#22,#23));\n\
#30=CARTESIAN_POINT('',(0.,0.,0.));\n\
#31=CARTESIAN_POINT('',(2.,0.,0.));\n\
#32=CARTESIAN_POINT('',(2.,3.,0.));\n\
#33=CARTESIAN_POINT('',(0.,3.,0.));\n\
#34=CARTESIAN_POINT('',(0.,0.,4.));\n\
#35=CARTESIAN_POINT('',(2.,0.,4.));\n\
#36=CARTESIAN_POINT('',(2.,3.,4.));\n\
#37=CARTESIAN_POINT('',(0.,3.,4.));\n\
#38=CONVEX_HEXAHEDRON('hex',(#30,#31,#32,#33,#34,#35,#36,#37));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(file.csg_primitives.len(), 3);
        let pyramid = &file.csg_primitives[0];
        assert_eq!(pyramid.id, 14);
        assert_eq!(pyramid.kind(), CsgPrimitiveKind::RectangularPyramid);
        assert_eq!(pyramid.placement, CsgPrimitivePlacement::Axis2(13));
        assert_eq!(
            pyramid.shape,
            CsgPrimitiveShape::RectangularPyramid {
                x_mm: 2.0,
                y_mm: 3.0,
                height_mm: 6.0,
            }
        );
        let tetra = &file.csg_primitives[1];
        assert_eq!(tetra.kind(), CsgPrimitiveKind::Tetrahedron);
        assert_eq!(tetra.placement, CsgPrimitivePlacement::World);
        assert_eq!(
            tetra.shape,
            CsgPrimitiveShape::Tetrahedron {
                points_mm: vec![
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(2.0, 0.0, 0.0),
                    Point3::new(0.0, 3.0, 0.0),
                    Point3::new(0.0, 0.0, 4.0),
                ],
            }
        );
        let hexa = &file.csg_primitives[2];
        assert_eq!(hexa.kind(), CsgPrimitiveKind::ConvexHexahedron);
        assert_eq!(hexa.placement, CsgPrimitivePlacement::World);
        let CsgPrimitiveShape::ConvexHexahedron { points_mm } = &hexa.shape else {
            panic!("expected convex hexahedron");
        };
        assert_eq!(points_mm.len(), 8);
        assert_eq!(points_mm[6], Point3::new(2.0, 3.0, 4.0));
    }

    #[test]
    fn ellipsoid_csg_primitive_maps_semi_axes() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=CARTESIAN_POINT('',(1.,2.,3.));\n\
#11=DIRECTION('',(0.,0.,1.));\n\
#12=DIRECTION('',(1.,0.,0.));\n\
#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);\n\
#14=ELLIPSOID('ell',#13,3.,4.,5.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(file.csg_primitives.len(), 1);
        let ellipsoid = &file.csg_primitives[0];
        assert_eq!(ellipsoid.kind(), CsgPrimitiveKind::Ellipsoid);
        assert_eq!(ellipsoid.placement, CsgPrimitivePlacement::Axis2(13));
        assert_eq!(
            ellipsoid.shape,
            CsgPrimitiveShape::Ellipsoid {
                semi_axis_1_mm: 3.0,
                semi_axis_2_mm: 4.0,
                semi_axis_3_mm: 5.0,
            }
        );
    }

    #[test]
    fn eccentric_cone_csg_primitive_maps_section_parameters() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=CARTESIAN_POINT('',(1.,2.,3.));\n\
#11=DIRECTION('',(0.,0.,1.));\n\
#12=DIRECTION('',(1.,0.,0.));\n\
#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);\n\
#14=ECCENTRIC_CONE('ecc',#13,3.,4.,5.,1.,2.,0.5);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert_eq!(file.csg_primitives.len(), 1);
        let cone = &file.csg_primitives[0];
        assert_eq!(cone.kind(), CsgPrimitiveKind::EccentricCone);
        assert_eq!(cone.placement, CsgPrimitivePlacement::Axis2(13));
        assert_eq!(
            cone.shape,
            CsgPrimitiveShape::EccentricCone {
                semi_axis_1_mm: 3.0,
                semi_axis_2_mm: 4.0,
                height_mm: 5.0,
                x_offset_mm: 1.0,
                y_offset_mm: 2.0,
                ratio: 0.5,
            }
        );
    }

    #[test]
    fn solid_and_geometric_set_replicas_map_rigid_transforms() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(10.,0.,0.));\n\
#2=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#1,*,*);\n\
#3=MANIFOLD_SOLID_BREP('',#99);\n\
#4=SOLID_REPLICA('',#3,#2);\n\
#5=GEOMETRIC_SET('',(#100));\n\
#6=GEOMETRIC_SET_REPLICA('',*,#5,#2);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        // The placeholder shell #99 and element #100 are unresolved record
        // references, but the replica records themselves must map.
        assert_eq!(file.solid_replicas.len(), 1);
        let solid = &file.solid_replicas[0];
        assert_eq!((solid.id, solid.parent_solid), (4, 3));
        assert!((solid.transform.translation - Vector3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        assert_eq!(file.geometric_set_replicas.len(), 1);
        let set = &file.geometric_set_replicas[0];
        assert_eq!((set.id, set.parent_set), (6, 5));
        assert!((set.transform.translation - Vector3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
    }

    #[test]
    fn solid_and_geometric_set_replicas_keep_scaled_transforms() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(10.,0.,0.));\n\
#2=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#1,2.,*);\n\
#3=MANIFOLD_SOLID_BREP('',#99);\n\
#4=SOLID_REPLICA('',#3,#2);\n\
#5=GEOMETRIC_SET('',(#100));\n\
#6=GEOMETRIC_SET_REPLICA('',*,#5,#2);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let solid = &file.solid_replicas[0];
        assert_eq!((solid.id, solid.parent_solid), (4, 3));
        assert!((solid.transform.translation - Vector3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((solid.scale - 2.0).abs() < 1e-12);
        let set = &file.geometric_set_replicas[0];
        assert_eq!((set.id, set.parent_set), (6, 5));
        assert!((set.transform.translation - Vector3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((set.scale - 2.0).abs() < 1e-12);
    }

    #[test]
    fn oriented_surface_complex_maps_base_and_flips_normal() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(1.,0.,0.));\n\
#3=CARTESIAN_POINT('',(0.,1.,0.));\n\
#4=CARTESIAN_POINT('',(1.,1.,0.));\n\
#5=(BOUNDED_SURFACE() B_SPLINE_SURFACE(1,1,((#1,#3),(#2,#4)),.UNSPECIFIED.,.F.,.F.,.F.) B_SPLINE_SURFACE_WITH_KNOTS((2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM() ORIENTED_SURFACE(.F.) REPRESENTATION_ITEM('') SURFACE());\n\
#6=(BOUNDED_SURFACE() B_SPLINE_SURFACE(1,1,((#1,#3),(#2,#4)),.UNSPECIFIED.,.F.,.F.,.F.) B_SPLINE_SURFACE_WITH_KNOTS((2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM() ORIENTED_SURFACE(.T.) REPRESENTATION_ITEM('') SURFACE());\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        for (id, flipped) in [(5u64, true), (6u64, false)] {
            let Some(MappedSurface::Spline(spline)) = file.model.surface(id) else {
                panic!("expected spline surface for #{id}");
            };
            assert!((spline.point(0.0, 0.0).unwrap() - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-12);
            assert_eq!(file.surface_flipped(id), flipped);
        }
    }

    #[test]
    fn oriented_surface_propagates_through_offset_trimmed_and_replica() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=(ORIENTED_SURFACE(.F.) PLANE(#4) SURFACE() GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM(''));\n\
#6=OFFSET_SURFACE('',#5,2.,.F.);\n\
#7=RECTANGULAR_TRIMMED_SURFACE('',#5,0.,1.,0.,1.,.T.,.T.);\n\
#8=CARTESIAN_POINT('',(10.,0.,0.));\n\
#9=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#8,*,*);\n\
#10=SURFACE_REPLICA('',#5,#9);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        for id in [5u64, 6, 7, 10] {
            assert!(file.surface_flipped(id), "surface #{id} should be flipped");
        }
        let Some(MappedSurface::Offset { basis, distance }) = file.model.surface(6) else {
            panic!("expected offset surface");
        };
        assert_eq!(*basis, 5);
        assert!(
            (*distance + 2.0).abs() < 1e-12,
            "offset distance {distance}"
        );
    }

    #[test]
    fn oriented_degenerate_torus_keeps_the_sheet_flag() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=(ORIENTED_SURFACE(.F.) DEGENERATE_TOROIDAL_SURFACE(#4,2.,5.,.F.) SURFACE() GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM(''));\n\
#6=(ORIENTED_SURFACE(.T.) DEGENERATE_TOROIDAL_SURFACE(#4,2.,5.,.F.) SURFACE() GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM(''));\n\
#7=(ORIENTED_SURFACE(.F.) DEGENERATE_TOROIDAL_SURFACE(#4,2.,5.,.T.) SURFACE() GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM(''));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        for id in [5u64, 6] {
            assert!(
                matches!(
                    file.model.surface(id),
                    Some(MappedSurface::Revolution { .. })
                ),
                "oriented inner sheet #{id} must map to the revolution carrier"
            );
        }
        assert!(
            matches!(file.model.surface(7), Some(MappedSurface::Torus(_))),
            "oriented outer sheet maps to the torus carrier"
        );
        assert!(!file.surface_flipped(5));
        assert!(file.surface_flipped(6));
        assert!(file.surface_flipped(7));
    }

    #[test]
    fn negative_major_torus_flips_surface_and_trimmed_orientation() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=TOROIDAL_SURFACE('',#4,2.,0.5);\n\
#6=TOROIDAL_SURFACE('',#4,-2.,0.5);\n\
#7=RECTANGULAR_TRIMMED_SURFACE('',#6,0.,1.,0.,1.,.T.,.T.);\n\
#8=(ORIENTED_SURFACE(.F.) TOROIDAL_SURFACE(#4,-2.,0.5) SURFACE() GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM(''));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert!(!file.surface_flipped(5));
        assert!(file.surface_flipped(6));
        assert!(file.surface_flipped(7));
        assert!(!file.surface_flipped(8));
    }
    #[test]
    fn rectangular_trimmed_surface_reversals_transform_parameter_space() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CYLINDRICAL_SURFACE('',#4,1.);\n\
#6=RECTANGULAR_TRIMMED_SURFACE('',#5,0.,1.5707963267948966,0.,2.,.F.,.T.);\n\
#7=TOROIDAL_SURFACE('',#4,2.,0.5);\n\
#8=RECTANGULAR_TRIMMED_SURFACE('',#7,0.,1.5707963267948966,0.,1.5707963267948966,.F.,.F.);\n\
#9=CONICAL_SURFACE('',#4,10.,0.7853981633974483);\n\
#10=RECTANGULAR_TRIMMED_SURFACE('',#9,0.,1.5707963267948966,0.,0.5,.T.,.F.);\n\
#11=CIRCLE('',#4,1.);\n\
#12=AXIS1_PLACEMENT('',#1,#2);\n\
#13=SURFACE_OF_REVOLUTION('',#11,#12);\n\
#14=RECTANGULAR_TRIMMED_SURFACE('',#13,0.,1.5707963267948966,0.,1.5707963267948966,.F.,.F.);\n\
#15=POINT_ON_SURFACE('',#6,0.25,0.5);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let tau = std::f64::consts::TAU;
        let close = |value: f64, expected: f64| (value - expected).abs() < 1e-12;
        let transform = |id: u64| file.model.surface_transform(id).unwrap();
        let (uf, us, vf, vs) = transform(6);
        assert!(close(uf, -1.0) && close(us, tau), "{uf} {us}");
        assert!(close(vf, 1.0) && close(vs, 0.0), "{vf} {vs}");
        let (uf, us, vf, vs) = transform(8);
        assert!(close(uf, -1.0) && close(us, tau), "{uf} {us}");
        assert!(close(vf, -1.0) && close(vs, tau), "{vf} {vs}");
        // The cone's axial origin (its ring at the placement plane) stays
        // fixed when the axial direction reverses.
        let (uf, us, vf, vs) = transform(10);
        assert!(close(uf, 1.0) && close(us, 0.0), "{uf} {us}");
        assert!(close(vf, -1.0) && close(vs, 10.0), "{vf} {vs}");
        let (uf, us, vf, vs) = transform(14);
        assert!(close(uf, -1.0) && close(us, tau), "{uf} {us}");
        assert!(close(vf, -1.0) && close(vs, tau), "{vf} {vs}");
        let Some(MappedPoint::P3(point)) = file.model.point(15) else {
            panic!("point on surface did not map");
        };
        let expected = Point3::new((tau - 0.25).cos(), (tau - 0.25).sin(), 0.5);
        assert!((*point - expected).norm() < 1e-12, "{point:?}");
    }

    #[test]
    fn surface_parameter_transforms_match_step_parameterizations() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CYLINDRICAL_SURFACE('',#4,2.);\n\
#7=CONICAL_SURFACE('',#4,1.,0.7853981633974483);\n\
#8=SPHERICAL_SURFACE('',#4,1.);\n\
#9=TOROIDAL_SURFACE('',#4,2.,0.5);\n\
#10=CIRCLE('',#4,1.);\n\
#11=AXIS1_PLACEMENT('',#1,#2);\n\
#12=SURFACE_OF_REVOLUTION('',#10,#11);\n\
#13=VECTOR('',#3,2.);\n\
#14=SURFACE_OF_LINEAR_EXTRUSION('',#10,#13);\n\
#15=OFFSET_SURFACE('',#5,3.,.F.);\n\
#16=RECTANGULAR_TRIMMED_SURFACE('',#7,0.,0.5,2.,4.,.T.,.T.);\n\
#17=LINE('',#1,#13);\n\
#18=SURFACE_OF_REVOLUTION('',#17,#11);\n\
#19=ELLIPSE('',#4,1.,2.);\n\
#20=SURFACE_OF_REVOLUTION('',#19,#11);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text).unwrap();
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let window = file.surface_window(16).unwrap();
        assert!((window.0 - 0.0).abs() < 1e-12, "{window:?}");
        assert!((window.1 - 0.5).abs() < 1e-12, "{window:?}");
        assert!((window.2 - 3.0).abs() < 1e-12, "{window:?}");
        assert!((window.3 - 5.0).abs() < 1e-12, "{window:?}");
        let units = FileUnits {
            length_to_mm: 25.4,
            angle_to_rad: std::f64::consts::PI / 180.0,
            ..FileUnits::default()
        };
        let transform = |id: u64| {
            surface_parameter_transform(&file.model, file.model.surface(id).unwrap(), &units, 8)
        };
        let deg = std::f64::consts::PI / 180.0;
        assert_eq!(transform(5), (25.4, 0.0, 25.4, 0.0));
        assert_eq!(transform(6), (deg, 0.0, 25.4, 0.0));
        let (uf, us, vf, vs) = transform(7);
        assert!((uf - deg).abs() < 1e-15 && us == 0.0);
        assert!((vf - 25.4).abs() < 1e-12 && (vs - 1.0).abs() < 1e-12);
        assert_eq!(transform(8), (deg, 0.0, deg, 0.0));
        assert_eq!(transform(9), (deg, 0.0, deg, 0.0));
        assert_eq!(transform(12), (deg, 0.0, deg, 0.0));
        assert_eq!(transform(14), (deg, 0.0, 2.0, 0.0));
        assert_eq!(transform(15), (25.4, 0.0, 25.4, 0.0));
        assert_eq!(transform(18), (deg, 0.0, 2.0, 0.0));
        let (uf, us, vf, vs) = transform(20);
        assert!((uf - deg).abs() < 1e-15 && us == 0.0);
        assert!((vf - deg).abs() < 1e-15);
        assert!((vs - std::f64::consts::FRAC_PI_2).abs() < 1e-12, "{vs}");
    }
}
