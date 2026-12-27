//! Solid offset, thickening and shelling (O-502, O-503, O-504).
//!
//! Closed analytic solids are offset by constructing the displaced faces
//! and solving the shared edge curves directly from the offset surfaces;
//! general solids and planar sharp solids reuse the S1/S2 builders and wrap
//! the closed result into a solid. Thickening connects two offset copies of
//! a sheet through side walls, and shelling removes the cavity tool from
//! the input solid.

use ocad_kernel::fast_path::{self, PathId};
use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, FaceGeometry, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Circle3, Line3, Plane};
use ocad_math::Tolerances;
use ocad_math::deterministic::{atan2, cos, log, sin, tan};
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, SolidId, VertexId};
use ocad_topoalgo::solid_volume;

use crate::boolean::{BoolOp, boolean as boolean_op};
use crate::builder::boolean_with_builder;

use super::{
    EntityRef, FacePlan, OffsetError, OffsetJoin, OffsetOptions, OffsetSheetRecord, SheetClass,
    SheetRole, plan_face,
};

/// Which side of a thickened sheet receives material.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThickenSide {
    /// Material from the sheet along its normal to `+thickness`.
    Along,
    /// Material from `-thickness` on the opposite side up to the sheet.
    Against,
    /// Material symmetric about the sheet: `[-thickness/2, +thickness/2]`.
    Both,
}

/// Policy when shelling cannot leave a cavity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NothingHollowed {
    /// Reject with [`OffsetError::NoCavity`].
    Refuse,
    /// Return the unchanged input solid.
    ReturnUnchanged,
}

/// Options controlling [`shell`].
#[derive(Debug, Clone, PartialEq)]
pub struct ShellOptions {
    /// Join style at sharp edges.
    pub join: OffsetJoin,
    /// Per-face thickness overrides along each face's material outward normal.
    pub per_face: BTreeMap<FaceId, f64>,
    /// Policy when no cavity remains.
    pub nothing_hollowed: NothingHollowed,
    /// Grow walls outward (the original solid becomes the cavity) when true.
    pub outward: bool,
}

impl Default for ShellOptions {
    fn default() -> Self {
        Self {
            join: OffsetJoin::Sharp,
            per_face: BTreeMap::new(),
            nothing_hollowed: NothingHollowed::Refuse,
            outward: false,
        }
    }
}

/// Unified operation request over one input body.
#[derive(Debug, Clone, PartialEq)]
pub enum OffsetSpec {
    /// Offset selected faces to an open sheet without closing side walls.
    Faces {
        /// Selected faces.
        faces: Vec<FaceId>,
        /// Signed distance along each face's material outward normal.
        distance: f64,
    },
    /// Offset every face of a closed solid.
    Solid {
        /// Signed distance along the material outward normal.
        distance: f64,
    },
    /// Thicken a sheet or selected faces into a solid.
    Thicken {
        /// Selected faces; empty means the whole sheet body.
        faces: Vec<FaceId>,
        /// Lower signed displacement along the face normal.
        d1: f64,
        /// Upper signed displacement along the face normal.
        d2: f64,
    },
    /// Shell a closed solid.
    Shell {
        /// Faces removed or opened; empty makes a closed cavity.
        open_faces: Vec<FaceId>,
        /// Wall thickness.
        thickness: f64,
        /// Per-face thickness overrides.
        per_face: BTreeMap<FaceId, f64>,
        /// Grow outward when true.
        outward: bool,
    },
    /// Independent per-face displacements.
    PerFace {
        /// Displacement per face; absent faces stay in place.
        displacements: BTreeMap<FaceId, f64>,
    },
}

fn revolved_face_plan(
    body: &Body,
    face: FaceId,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<FacePlan, OffsetError> {
    let geometry = body
        .face(face)
        .map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?
        .clone();
    let sign = match &geometry.surface {
        Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) => {
            outward_natural_sign(body, face, &geometry, tolerances)?
        }
        _ => return plan_face(body, face, distance, options, tolerances),
    };
    let analytic = match &geometry.surface {
        Surface::Plane(plane) => ocad_geom::AnalyticSurface::Plane(plane.clone()),
        Surface::Cylinder(cylinder) => ocad_geom::AnalyticSurface::Cylinder(cylinder.clone()),
        Surface::Cone(cone) => ocad_geom::AnalyticSurface::Cone(cone.clone()),
        _ => {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Face(face),
                kind: "unsupported revolved surface",
            });
        }
    };
    let face_use_sense = super::face_use_sense(body, face);
    super::plan_analytic(
        face,
        geometry,
        face_use_sense,
        distance * sign,
        distance,
        &analytic,
        tolerances,
    )
}

/// Returns `+1` when a face's natural surface normal points away from the
/// solid's interior and `-1` when it points inward.
fn outward_natural_sign(
    body: &Body,
    face: FaceId,
    geometry: &ocad_brep::FaceGeometry,
    tolerances: &Tolerances,
) -> Result<f64, OffsetError> {
    let mut centroid = Vector3::zeros();
    let count = body.topo().len_vertices() as f64;
    if count > 0.0 {
        for index in 0..body.topo().len_vertices() as u32 {
            let point = body
                .point(VertexId(index))
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Vertex(VertexId(index)),
                })?;
            centroid += point.coords;
        }
        centroid /= count;
    }
    let loops = body
        .topo()
        .face_loops(face)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
    let mut sample: Option<Point3<f64>> = None;
    for loop_ in loops {
        for use_ in &loop_.uses {
            let Ok(edge) = body.edge(use_.edge) else {
                continue;
            };
            if edge.degenerated {
                continue;
            }
            let mid = 0.5 * (edge.range.0 + edge.range.1);
            if let Ok(point) = edge.curve.point(mid) {
                sample = Some(point);
                break;
            }
        }
        if sample.is_some() {
            break;
        }
    }
    let sample = sample.ok_or(OffsetError::MissingGeometry {
        entity: EntityRef::Face(face),
    })?;
    let natural = super::base_surface_normal(&geometry.surface, sample, tolerances)?;
    let outward = match &geometry.surface {
        Surface::Plane(_) => {
            let vector = sample - Point3::from(centroid);
            vector.dot(&natural)
        }
        Surface::Cylinder(cylinder) => {
            let vector = sample - cylinder.origin();
            let axial = vector.dot(&cylinder.axis());
            let radial = vector - cylinder.axis() * axial;
            radial.dot(&natural)
        }
        Surface::Cone(cone) => {
            let vector = sample - cone.apex();
            let axial = vector.dot(&cone.axis());
            let radial = vector - cone.axis() * axial;
            radial.dot(&natural)
        }
        _ => 0.0,
    };
    if outward > 0.0 {
        Ok(1.0)
    } else if outward < 0.0 {
        Ok(-1.0)
    } else {
        Err(OffsetError::InvalidInput {
            reason: "could not orient face outward normal",
        })
    }
}

/// Direct analytic construction of offset cylinder/cone solids.
///
/// Returns `Ok(None)` when the input does not match the revolved layout so
/// the caller can fall back to the general sheet builder.
pub(super) fn offset_solid_direct(
    body: &Body,
    entries: &[(FaceId, f64)],
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Option<(Body, Vec<OffsetSheetRecord>)>, OffsetError> {
    let face_count = body.topo().len_faces() as u32;
    if entries.len() != face_count as usize {
        return Ok(None);
    }
    let mut plans = Vec::with_capacity(entries.len());
    for &(face, distance) in entries {
        plans.push(revolved_face_plan(
            body, face, distance, options, tolerances,
        )?);
    }
    if let Some(layout) = detect_revolved_layout(body, &plans) {
        for plan in &plans {
            if plan.class == SheetClass::Inverted {
                return Err(OffsetError::NoMaterial {
                    distance: plan.outward_displacement,
                });
            }
        }
        let result = build_revolved_offset(body, &plans, &layout, tolerances)?;
        return Ok(Some(result));
    }
    if let Some(layout) = detect_partial_revolved_layout(body, &plans, tolerances) {
        for plan in &plans {
            if plan.class == SheetClass::Inverted {
                return Err(OffsetError::NoMaterial {
                    distance: plan.outward_displacement,
                });
            }
        }
        let result = build_partial_revolved_offset(body, &plans, &layout, tolerances)?;
        return Ok(Some(result));
    }
    Ok(None)
}

struct PartialRevolvedLayout {
    wall_plan: usize,
    cap_plans: [usize; 2],
    side_plans: [usize; 2],
}

fn detect_partial_revolved_layout(
    body: &Body,
    plans: &[FacePlan],
    tolerances: &Tolerances,
) -> Option<PartialRevolvedLayout> {
    if body.topo().len_solids() != 1
        || body.topo().len_shells() != 1
        || body.topo().len_faces() != 5
        || plans.len() != 5
        || !body.solid(SolidId(0)).ok()?.voids.is_empty()
    {
        return None;
    }
    let mut wall = None;
    for (index, plan) in plans.iter().enumerate() {
        let axis = match &plan.source_geometry.surface {
            Surface::Cylinder(cylinder) => cylinder.axis(),
            Surface::Cone(cone) => cone.axis(),
            _ => continue,
        };
        if wall.is_some() {
            return None;
        }
        wall = Some((index, axis));
    }
    let (wall_plan, wall_axis) = wall?;
    let axis = wall_axis;
    let angular = tolerances.angular.max(1.0e-12);
    let mut caps = Vec::new();
    let mut sides = Vec::new();
    for (index, plan) in plans.iter().enumerate() {
        if index == wall_plan {
            continue;
        }
        let Surface::Plane(plane) = &plan.source_geometry.surface else {
            return None;
        };
        let cross = plane.normal().cross(&axis).norm();
        let dot = plane.normal().dot(&axis);
        if cross <= angular {
            caps.push(index);
        } else if dot.abs() <= angular {
            sides.push(index);
        } else {
            return None;
        }
    }
    if caps.len() != 2 || sides.len() != 2 {
        return None;
    }
    let side_surfaces = [
        plans[sides[0]].source_geometry.surface.clone(),
        plans[sides[1]].source_geometry.surface.clone(),
    ];
    let (Surface::Plane(first_side), Surface::Plane(second_side)) =
        (&side_surfaces[0], &side_surfaces[1])
    else {
        return None;
    };
    if first_side.normal().cross(&second_side.normal()).norm() <= angular {
        return None;
    }
    Some(PartialRevolvedLayout {
        wall_plan,
        cap_plans: [caps[0], caps[1]],
        side_plans: [sides[0], sides[1]],
    })
}

fn partial_revolved_offset_plane(
    body: &Body,
    plan: &FacePlan,
    tolerances: &Tolerances,
) -> Result<Option<Plane>, OffsetError> {
    let Surface::Plane(plane) = &plan.source_geometry.surface else {
        return Ok(None);
    };
    let outward = body.face_outward_normal(plan.source_face, plane.normal());
    let outward_length = outward.norm();
    if !(outward_length.is_finite() && outward_length > tolerances.linear) {
        return Err(OffsetError::InvalidInput {
            reason: "partial revolved face normal is degenerate",
        });
    }
    let outward = outward / outward_length;
    let origin = plane.origin() + outward * plan.outward_displacement;
    let mapped = Plane::try_new(origin, plane.u_dir(), plane.v_dir()).map_err(|_| {
        OffsetError::InvalidResult {
            reason: "partial revolved offset plane is invalid",
        }
    })?;
    Ok(Some(mapped))
}

fn intersect_three_planes(planes: [&Plane; 3], tolerances: &Tolerances) -> Option<Point3<f64>> {
    let (p0, p1, p2) = (planes[0], planes[1], planes[2]);
    let (n0, n1, n2) = (p0.normal(), p1.normal(), p2.normal());
    let det = n0.dot(&n1.cross(&n2));
    if !det.is_finite() || det.abs() <= tolerances.angular.max(1.0e-14) {
        return None;
    }
    let r0 = n0.dot(&p0.origin().coords);
    let r1 = n1.dot(&p1.origin().coords);
    let r2 = n2.dot(&p2.origin().coords);
    let point = (n1.cross(&n2) * r0 + n2.cross(&n0) * r1 + n0.cross(&n1) * r2) / det;
    if point.iter().all(|value| value.is_finite()) {
        Some(Point3::from(point))
    } else {
        None
    }
}

fn plane_line_circle_point(
    side: &Plane,
    cap: &Plane,
    circle: &Circle3,
    reference: Point3<f64>,
    tolerances: &Tolerances,
) -> Option<Point3<f64>> {
    let center = circle.center();
    let side_length = side.normal().norm();
    if !(side_length.is_finite() && side_length > tolerances.linear) {
        return None;
    }
    let side_normal = side.normal() / side_length;
    let distance = side_normal.dot(&(center - side.origin()));
    let radius = circle.radius();
    let remaining = radius * radius - distance * distance;
    let tol = tolerances.linear.max(1.0e-12);
    if !remaining.is_finite() || remaining <= tol * tol {
        return None;
    }
    let cap_normal = cap.normal();
    let cap_length = cap_normal.norm();
    if !(cap_length.is_finite() && cap_length > tolerances.linear) {
        return None;
    }
    let cap_normal = cap_normal / cap_length;
    let direction = side_normal.cross(&cap_normal);
    let direction_length = direction.norm();
    if !(direction_length.is_finite() && direction_length > tolerances.angular.max(1.0e-12)) {
        return None;
    }
    let direction = direction / direction_length;
    let closest = center - side_normal * distance;
    let offset = direction * remaining.sqrt();
    let first = closest + offset;
    let second = closest - offset;
    if (first - reference).norm_squared() <= (second - reference).norm_squared() {
        Some(first)
    } else {
        Some(second)
    }
}

fn section_curve_parameter(
    curve: &ocad_geomalgo::SectionCurve,
    point: Point3<f64>,
    tolerance: f64,
) -> Option<f64> {
    use ocad_geomalgo::SectionCurve;
    match curve {
        SectionCurve::Line(line) => {
            let derivative = line.derivative();
            let length_squared = derivative.norm_squared();
            if !(length_squared.is_finite() && length_squared > 0.0) {
                return None;
            }
            let parameter = (point - line.origin()).dot(&derivative) / length_squared;
            let mapped = line.origin() + derivative * parameter;
            ((mapped - point).norm() <= tolerance).then_some(parameter)
        }
        SectionCurve::Circle(circle) => {
            let relative = point - circle.center();
            let x = relative.dot(&circle.x_dir());
            let y = relative.dot(&circle.y_dir());
            let parameter = atan2(y, x);
            ((circle.point(parameter) - point).norm() <= tolerance).then_some(parameter)
        }
        SectionCurve::Parabola(parabola) => {
            let relative = point - parabola.vertex();
            let parameter = relative.dot(&parabola.y_dir());
            ((parabola.point(parameter) - point).norm() <= tolerance).then_some(parameter)
        }
        SectionCurve::Hyperbola(hyperbola) => {
            let relative = point - hyperbola.center();
            let sinh = relative.dot(&hyperbola.y_dir()) / hyperbola.minor_radius();
            let root = (sinh * sinh + 1.0).sqrt();
            let parameter = if sinh >= 0.0 {
                log(sinh + root)
            } else {
                -log(-sinh + root)
            };
            (parameter.is_finite() && (hyperbola.point(parameter) - point).norm() <= tolerance)
                .then_some(parameter)
        }
        _ => None,
    }
}

fn reverse_curve_parameter(curve: &Curve3) -> Option<Curve3> {
    match curve {
        Curve3::Line(line) => Line3::try_new(line.origin(), -line.derivative())
            .ok()
            .map(Curve3::Line),
        Curve3::Circle(circle) => Circle3::try_new(
            circle.center(),
            circle.x_dir(),
            -circle.y_dir(),
            circle.radius(),
        )
        .ok()
        .map(Curve3::Circle),
        Curve3::Ellipse(ellipse) => ocad_geom::Ellipse3::try_new(
            ellipse.center(),
            ellipse.x_dir(),
            -ellipse.y_dir(),
            ellipse.major_radius(),
            ellipse.minor_radius(),
        )
        .ok()
        .map(Curve3::Ellipse),
        Curve3::Hyperbola(hyperbola) => ocad_geom::Hyperbola3::try_new(
            hyperbola.center(),
            hyperbola.x_dir(),
            -hyperbola.y_dir(),
            hyperbola.major_radius(),
            hyperbola.minor_radius(),
        )
        .ok()
        .map(Curve3::Hyperbola),
        _ => None,
    }
}

fn conic_section_between(
    side: &Plane,
    cone: &ocad_geom::Cone,
    start: Point3<f64>,
    end: Point3<f64>,
    tolerances: &Tolerances,
) -> Option<(Curve3, (f64, f64))> {
    use ocad_geom::AnalyticSurface;
    use ocad_geomalgo::{SectionCurve, SurfacePairResult};
    let result = ocad_geomalgo::intersect_analytic(
        &AnalyticSurface::Plane(side.clone()),
        &AnalyticSurface::Cone(cone.clone()),
        tolerances,
    )
    .ok()?;
    let curves: Vec<SectionCurve> = match result {
        SurfacePairResult::Curves(curves) | SurfacePairResult::Tangent(curves) => curves,
        SurfacePairResult::Mixed { curves, .. } => curves,
        _ => Vec::new(),
    };
    let match_tolerance = (tolerances.linear.max(1.0e-7) * 256.0).max(tolerances.linear);
    let mut best: Option<(f64, Curve3, (f64, f64))> = None;
    for curve in curves {
        let Some(start_parameter) = section_curve_parameter(&curve, start, match_tolerance) else {
            continue;
        };
        let Some(end_parameter) = section_curve_parameter(&curve, end, match_tolerance) else {
            continue;
        };
        if (end_parameter - start_parameter).abs() <= tolerances.angular.max(1.0e-12) {
            continue;
        }
        let mapped = match &curve {
            SectionCurve::Line(line) => Curve3::Line(line.clone()),
            SectionCurve::Circle(circle) => Curve3::Circle(circle.clone()),
            SectionCurve::Ellipse(ellipse) => Curve3::Ellipse(ellipse.clone()),
            SectionCurve::Parabola(parabola) => Curve3::Parabola(parabola.clone()),
            SectionCurve::Hyperbola(hyperbola) => Curve3::Hyperbola(hyperbola.clone()),
            SectionCurve::Spline(spline) => Curve3::Spline(spline.clone()),
        };
        let (Ok(mapped_start), Ok(mapped_end)) =
            (mapped.point(start_parameter), mapped.point(end_parameter))
        else {
            continue;
        };
        let residual = (mapped_start - start).norm() + (mapped_end - end).norm();
        if residual > match_tolerance {
            continue;
        }
        let replace = best
            .as_ref()
            .is_none_or(|(best_residual, _, _)| residual < *best_residual);
        if replace {
            best = Some((residual, mapped, (start_parameter, end_parameter)));
        }
    }
    let (_, curve, range) = best?;
    if range.1 >= range.0 {
        return Some((curve, range));
    }
    let reversed = reverse_curve_parameter(&curve)?;
    Some((reversed, (-range.0, -range.1)))
}

fn build_partial_revolved_offset(
    body: &Body,
    plans: &[FacePlan],
    layout: &PartialRevolvedLayout,
    tolerances: &Tolerances,
) -> Result<(Body, Vec<OffsetSheetRecord>), OffsetError> {
    let wall_plan = &plans[layout.wall_plan];
    let source_wall = &wall_plan.source_geometry.surface;
    let offset_wall = &wall_plan.offset_surface;
    if !matches!(source_wall, Surface::Cylinder(_) | Surface::Cone(_))
        || !matches!(offset_wall, Surface::Cylinder(_) | Surface::Cone(_))
    {
        return Err(OffsetError::InvalidResult {
            reason: "partial revolved source wall missing",
        });
    }
    let offset_planes = plans
        .iter()
        .map(|plan| partial_revolved_offset_plane(body, plan, tolerances))
        .collect::<Result<Vec<_>, _>>()?;
    let cap_planes = [
        offset_planes[layout.cap_plans[0]]
            .as_ref()
            .ok_or(OffsetError::InvalidResult {
                reason: "partial revolved cap offset missing",
            })?,
        offset_planes[layout.cap_plans[1]]
            .as_ref()
            .ok_or(OffsetError::InvalidResult {
                reason: "partial revolved cap offset missing",
            })?,
    ];
    let side_planes = [
        offset_planes[layout.side_plans[0]]
            .as_ref()
            .ok_or(OffsetError::InvalidResult {
                reason: "partial revolved side offset missing",
            })?,
        offset_planes[layout.side_plans[1]]
            .as_ref()
            .ok_or(OffsetError::InvalidResult {
                reason: "partial revolved side offset missing",
            })?,
    ];
    let source_caps = [
        match &plans[layout.cap_plans[0]].source_geometry.surface {
            Surface::Plane(plane) => plane,
            _ => {
                return Err(OffsetError::InvalidResult {
                    reason: "partial revolved cap source missing",
                });
            }
        },
        match &plans[layout.cap_plans[1]].source_geometry.surface {
            Surface::Plane(plane) => plane,
            _ => {
                return Err(OffsetError::InvalidResult {
                    reason: "partial revolved cap source missing",
                });
            }
        },
    ];
    let source_sides = [
        match &plans[layout.side_plans[0]].source_geometry.surface {
            Surface::Plane(plane) => plane,
            _ => {
                return Err(OffsetError::InvalidResult {
                    reason: "partial revolved side source missing",
                });
            }
        },
        match &plans[layout.side_plans[1]].source_geometry.surface {
            Surface::Plane(plane) => plane,
            _ => {
                return Err(OffsetError::InvalidResult {
                    reason: "partial revolved side source missing",
                });
            }
        },
    ];
    let mut wall_vertices = BTreeSet::new();
    let wall_loops =
        body.topo()
            .face_loops(wall_plan.source_face)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Face(wall_plan.source_face),
            })?;
    for loop_ in wall_loops {
        for use_ in &loop_.uses {
            if let Some(vertex) = body.topo().edge_start(use_.edge) {
                wall_vertices.insert(vertex);
            }
            if let Some(vertex) = body.topo().edge_end(use_.edge) {
                wall_vertices.insert(vertex);
            }
        }
    }
    let point_tol = tolerances.linear * 16.0;
    let mut builder = BodyBuilder::new();
    let mut new_vertices: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    for index in 0..body.topo().len_vertices() as u32 {
        let vertex = VertexId(index);
        let point = body
            .point(vertex)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(vertex),
            })?;
        let wall_vertex = wall_vertices.contains(&vertex);
        if !wall_vertex
            && source_sides
                .iter()
                .any(|plane| (point - plane.origin()).dot(&plane.normal()).abs() > point_tol)
        {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Vertex(vertex),
                kind: "partial revolved offset vertex",
            });
        }
        let cap_index = source_caps
            .iter()
            .position(|plane| (point - plane.origin()).dot(&plane.normal()).abs() <= point_tol)
            .ok_or(OffsetError::UnresolvedVertex {
                vertex,
                faces: vec![
                    plans[layout.cap_plans[0]].source_face,
                    plans[layout.cap_plans[1]].source_face,
                ],
            })?;
        let new_point = if !wall_vertex {
            intersect_three_planes(
                [side_planes[0], side_planes[1], cap_planes[cap_index]],
                tolerances,
            )
            .ok_or(OffsetError::UnresolvedVertex {
                vertex,
                faces: vec![
                    plans[layout.side_plans[0]].source_face,
                    plans[layout.side_plans[1]].source_face,
                    plans[layout.cap_plans[cap_index]].source_face,
                ],
            })?
        } else {
            let side_index = source_sides
                .iter()
                .position(|plane| (point - plane.origin()).dot(&plane.normal()).abs() <= point_tol)
                .ok_or(OffsetError::UnresolvedVertex {
                    vertex,
                    faces: vec![plans[layout.cap_plans[cap_index]].source_face],
                })?;
            let circle =
                circle_from_wall_and_plane(offset_wall, cap_planes[cap_index], tolerances)?;
            plane_line_circle_point(
                side_planes[side_index],
                cap_planes[cap_index],
                &circle,
                point,
                tolerances,
            )
            .ok_or(OffsetError::UnresolvedVertex {
                vertex,
                faces: vec![
                    plans[layout.side_plans[side_index]].source_face,
                    plans[layout.cap_plans[cap_index]].source_face,
                    wall_plan.source_face,
                ],
            })?
        };
        let vertex_tol = body
            .vertex_tolerance(vertex)
            .unwrap_or(tolerances.linear)
            .max(tolerances.linear);
        let mapped = builder.add_vertex_with_tolerance(new_point, vertex_tol);
        new_vertices.insert(vertex, mapped);
    }
    let mut edge_plan_tol = tolerances.linear;
    for plan in plans {
        edge_plan_tol = edge_plan_tol
            .max(plan.tolerance)
            .max(plan.source_geometry.tolerance);
    }
    let edge_tolerances = Tolerances {
        linear: edge_plan_tol,
        angular: tolerances.angular,
    };
    let mut loop_uses_by_face: BTreeMap<FaceId, Vec<(EdgeId, Sense)>> = BTreeMap::new();
    for face_index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(face_index);
        let loops = body
            .topo()
            .face_loops(face)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
        let mut uses = Vec::new();
        for loop_ in loops {
            for use_ in &loop_.uses {
                uses.push((use_.edge, use_.sense));
            }
        }
        loop_uses_by_face.insert(face, uses);
    }
    let face_has_edge = |face: FaceId, edge: EdgeId| {
        loop_uses_by_face
            .get(&face)
            .is_some_and(|uses| uses.iter().any(|(used, _)| *used == edge))
    };
    let cap_face_indices = [layout.cap_plans[0], layout.cap_plans[1]];
    let mut new_edges: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    for edge_index in 0..body.topo().len_edges() as u32 {
        let edge = EdgeId(edge_index);
        let geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        if geometry.degenerated {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(edge),
                kind: "partial revolved offset degenerate edge",
            });
        }
        let start = body
            .topo()
            .edge_start(edge)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let end = body
            .topo()
            .edge_end(edge)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let new_start = *new_vertices
            .get(&start)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(start),
            })?;
        let new_end = *new_vertices.get(&end).ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Vertex(end),
        })?;
        let p_start = builder
            .peek()
            .point(new_start)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "partial revolved edge vertex missing",
            })?;
        let p_end = builder
            .peek()
            .point(new_end)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "partial revolved edge vertex missing",
            })?;
        match &geometry.curve {
            Curve3::Line(_) => {
                let side_position = layout
                    .side_plans
                    .iter()
                    .position(|&plan_index| face_has_edge(plans[plan_index].source_face, edge));
                let touches_wall = face_has_edge(wall_plan.source_face, edge);
                let conic_edge = matches!(source_wall, Surface::Cone(_))
                    && touches_wall
                    && side_position.is_some();
                if conic_edge {
                    let Some(side_position) = side_position else {
                        continue;
                    };
                    let Surface::Cone(offset_cone) = offset_wall else {
                        return Err(OffsetError::InvalidResult {
                            reason: "partial revolved offset cone missing",
                        });
                    };
                    let Some((curve, range)) = conic_section_between(
                        side_planes[side_position],
                        offset_cone,
                        p_start,
                        p_end,
                        tolerances,
                    ) else {
                        return Err(OffsetError::UnresolvedVertex {
                            vertex: start,
                            faces: vec![
                                wall_plan.source_face,
                                plans[layout.side_plans[side_position]].source_face,
                            ],
                        });
                    };
                    let new_edge = builder
                        .add_edge(curve, range, new_start, new_end, &edge_tolerances)
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "partial revolved conic edge construction failed",
                        })?;
                    new_edges.insert(edge, new_edge);
                } else {
                    let delta = p_end - p_start;
                    let length = delta.norm();
                    if !(length.is_finite() && length > tolerances.linear) {
                        return Err(OffsetError::UnresolvedVertex {
                            vertex: start,
                            faces: vec![],
                        });
                    }
                    let line = Line3::try_new(p_start, delta / length).map_err(|_| {
                        OffsetError::InvalidResult {
                            reason: "partial revolved line edge is invalid",
                        }
                    })?;
                    let new_edge = builder
                        .add_edge(
                            Curve3::Line(line),
                            (0.0, length),
                            new_start,
                            new_end,
                            &edge_tolerances,
                        )
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "partial revolved line edge construction failed",
                        })?;
                    new_edges.insert(edge, new_edge);
                }
            }
            Curve3::Circle(circle) => {
                let cap_plan = cap_face_indices
                    .iter()
                    .copied()
                    .find(|&cap_index| face_has_edge(plans[cap_index].source_face, edge))
                    .ok_or(OffsetError::MissingGeometry {
                        entity: EntityRef::Edge(edge),
                    })?;
                let cap_plane =
                    offset_planes[cap_plan]
                        .as_ref()
                        .ok_or(OffsetError::InvalidResult {
                            reason: "partial revolved arc cap missing",
                        })?;
                let raw_circle = circle_from_wall_and_plane(offset_wall, cap_plane, tolerances)?;
                let curve = Circle3::try_new(
                    raw_circle.center(),
                    circle.x_dir(),
                    circle.y_dir(),
                    raw_circle.radius(),
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "partial revolved arc circle is invalid",
                })?;
                let angle_of = |point: Point3<f64>| -> Result<f64, OffsetError> {
                    let relative = point - curve.center();
                    let x = relative.dot(&curve.x_dir());
                    let y = relative.dot(&curve.y_dir());
                    if x.abs() <= tolerances.linear && y.abs() <= tolerances.linear {
                        return Err(OffsetError::InvalidResult {
                            reason: "partial revolved arc point is degenerate",
                        });
                    }
                    Ok(atan2(y, x))
                };
                let start_angle = angle_of(p_start)?;
                let end_angle = angle_of(p_end)?;
                let direction = if geometry.range.1 >= geometry.range.0 {
                    1.0
                } else {
                    -1.0
                };
                let delta = if direction > 0.0 {
                    (end_angle - start_angle).rem_euclid(std::f64::consts::TAU)
                } else {
                    (start_angle - end_angle).rem_euclid(std::f64::consts::TAU)
                };
                if !(delta.is_finite() && delta > tolerances.angular) {
                    return Err(OffsetError::InvalidResult {
                        reason: "partial revolved arc span is degenerate",
                    });
                }
                let range = if direction > 0.0 {
                    (start_angle, start_angle + delta)
                } else {
                    (start_angle, start_angle - delta)
                };
                let new_edge = builder
                    .add_edge(
                        Curve3::Circle(curve),
                        range,
                        new_start,
                        new_end,
                        &edge_tolerances,
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "partial revolved arc edge construction failed",
                    })?;
                new_edges.insert(edge, new_edge);
            }
            _ => {
                return Err(OffsetError::UnsupportedGeometry {
                    entity: EntityRef::Edge(edge),
                    kind: "partial revolved curve kind",
                });
            }
        }
    }
    let mut output_faces: BTreeMap<FaceId, FaceId> = BTreeMap::new();
    let mut records = Vec::with_capacity(plans.len());
    for (plan_index, plan) in plans.iter().enumerate() {
        let source_loops = body
            .topo()
            .face_loops(plan.source_face)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Face(plan.source_face),
            })?
            .to_vec();
        let mut loops = Vec::with_capacity(source_loops.len());
        for loop_ in &source_loops {
            let mut uses = Vec::with_capacity(loop_.uses.len());
            for use_ in &loop_.uses {
                let new_edge = *new_edges
                    .get(&use_.edge)
                    .ok_or(OffsetError::MissingGeometry {
                        entity: EntityRef::Edge(use_.edge),
                    })?;
                uses.push(EdgeUse {
                    edge: new_edge,
                    sense: use_.sense,
                });
            }
            loops.push(Loop { uses });
        }
        let face_tol = plan
            .source_geometry
            .tolerance
            .max(plan.tolerance)
            .max(tolerances.linear);
        let face_tolerances = Tolerances {
            linear: face_tol,
            angular: tolerances.angular,
        };
        let face_surface = offset_planes[plan_index]
            .clone()
            .map(Surface::Plane)
            .unwrap_or_else(|| plan.offset_surface.clone());
        let output_face = builder
            .add_face(
                face_surface.clone(),
                plan.source_geometry.sense,
                loops,
                &face_tolerances,
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "partial revolved face construction failed",
            })?;
        if let Some((u1, u2, v1, v2)) = plan.source_geometry.window {
            let (a_u, a_v) = plan.surface_map.map(u1, v1);
            let (b_u, b_v) = plan.surface_map.map(u2, v2);
            let mapped = (a_u.min(b_u), a_u.max(b_u), a_v.min(b_v), a_v.max(b_v));
            builder
                .set_face_window(output_face, Some(mapped))
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "partial revolved window transfer failed",
                })?;
        }
        builder
            .set_face_outer(output_face, plan.source_geometry.outer.clone())
            .map_err(|_| OffsetError::InvalidResult {
                reason: "partial revolved outer transfer failed",
            })?;
        let mut attached = BTreeSet::new();
        for loop_ in &source_loops {
            for use_ in &loop_.uses {
                if !attached.insert(use_.edge) {
                    continue;
                }
                let new_edge = *new_edges
                    .get(&use_.edge)
                    .ok_or(OffsetError::MissingGeometry {
                        entity: EntityRef::Edge(use_.edge),
                    })?;
                let edge_geometry =
                    builder
                        .peek()
                        .edge(new_edge)
                        .map_err(|_| OffsetError::MissingGeometry {
                            entity: EntityRef::Edge(use_.edge),
                        })?;
                if edge_geometry.degenerated {
                    continue;
                }
                let image = ocad_topoalgo::project_curve(
                    &face_surface,
                    &edge_geometry.curve,
                    edge_geometry.range,
                    face_tol,
                )
                .ok_or(OffsetError::InvalidResult {
                    reason: "partial revolved pcurve projection failed",
                })?;
                builder
                    .add_face_pcurve(output_face, new_edge, image.curve, edge_geometry.range)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "partial revolved pcurve attachment failed",
                    })?;
            }
        }
        output_faces.insert(plan.source_face, output_face);
        records.push(OffsetSheetRecord {
            output_face,
            source_face: plan.source_face,
            role: SheetRole::OffsetFace {
                source: plan.source_face,
                displacement: plan.outward_displacement,
                class: plan.class,
            },
            accuracy: plan.accuracy,
            bound: plan.bound,
            tolerance: face_tol,
        });
    }
    let solid = body
        .solid(SolidId(0))
        .map_err(|_| OffsetError::InvalidInput {
            reason: "partial revolved solid missing",
        })?;
    let shell_faces = body
        .topo()
        .shell_faces(solid.shell)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Shell(solid.shell),
        })?;
    let uses = shell_faces
        .iter()
        .map(|use_| {
            output_faces
                .get(&use_.face)
                .copied()
                .map(|face| FaceUse {
                    face,
                    sense: use_.sense,
                })
                .ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(use_.face),
                })
        })
        .collect::<Result<Vec<_>, _>>()?;
    let shell_tol = body
        .shell_tolerance(solid.shell)
        .unwrap_or(tolerances.linear)
        .max(tolerances.linear);
    let shell_id = builder
        .add_shell(
            uses,
            &Tolerances {
                linear: shell_tol,
                angular: tolerances.angular,
            },
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "partial revolved shell construction failed",
        })?;
    builder
        .add_solid(shell_id)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "partial revolved solid construction failed",
        })?;
    let result = builder.build();
    super::validate_closed_result(&result, tolerances)?;
    Ok((result, records))
}

struct RevolvedLayout {
    side_plan: usize,
    caps: Vec<(usize, EdgeId)>,
    seam: EdgeId,
    apex: Option<EdgeId>,
}

fn detect_revolved_layout(body: &Body, plans: &[FacePlan]) -> Option<RevolvedLayout> {
    if body.topo().len_solids() != 1 || body.topo().len_shells() != 1 {
        return None;
    }
    let solid = body.solid(SolidId(0)).ok()?;
    if !solid.voids.is_empty() {
        return None;
    }
    let mut side_plan = None;
    for (index, plan) in plans.iter().enumerate() {
        if matches!(
            plan.source_geometry.surface,
            Surface::Cylinder(_) | Surface::Cone(_)
        ) {
            if side_plan.is_some() {
                return None;
            }
            side_plan = Some(index);
        }
    }
    let side_plan = side_plan?;
    for (index, plan) in plans.iter().enumerate() {
        if index == side_plan {
            continue;
        }
        if !matches!(plan.source_geometry.surface, Surface::Plane(_)) {
            return None;
        }
    }
    let mut caps = Vec::new();
    let mut cap_circle_edges = BTreeSet::new();
    for (index, plan) in plans.iter().enumerate() {
        if index == side_plan {
            continue;
        }
        let loops = body.topo().face_loops(plan.source_face)?;
        let mut circle_edges = Vec::new();
        for loop_ in loops {
            for use_ in &loop_.uses {
                let geometry = body.edge(use_.edge).ok()?;
                if geometry.degenerated {
                    continue;
                }
                if !matches!(geometry.curve, Curve3::Circle(_)) {
                    return None;
                }
                let start = body.topo().edge_start(use_.edge)?;
                let end = body.topo().edge_end(use_.edge)?;
                if start != end {
                    return None;
                }
                if !circle_edges.contains(&use_.edge) {
                    circle_edges.push(use_.edge);
                }
            }
        }
        if circle_edges.len() != 1 {
            return None;
        }
        let edge = circle_edges[0];
        caps.push((index, edge));
        cap_circle_edges.insert(edge);
    }
    if caps.is_empty() || caps.len() > 2 {
        return None;
    }
    let side_plan_data = &plans[side_plan];
    let side_loops = body.topo().face_loops(side_plan_data.source_face)?;
    let mut side_edges = BTreeSet::new();
    for loop_ in side_loops {
        for use_ in &loop_.uses {
            side_edges.insert(use_.edge);
        }
    }
    if !cap_circle_edges.is_subset(&side_edges) {
        return None;
    }
    let mut seam = None;
    let mut apex = None;
    for &edge in &side_edges {
        if cap_circle_edges.contains(&edge) {
            continue;
        }
        let geometry = body.edge(edge).ok()?;
        if geometry.degenerated {
            if apex.is_some() {
                return None;
            }
            apex = Some(edge);
            continue;
        }
        if !matches!(geometry.curve, Curve3::Line(_)) {
            return None;
        }
        if seam.is_some() {
            return None;
        }
        seam = Some(edge);
    }
    let seam = seam?;
    if apex.is_some() && caps.len() != 1 {
        return None;
    }
    // Every source edge must belong to this layout.
    if body.topo().len_edges() != side_edges.len() {
        return None;
    }
    Some(RevolvedLayout {
        side_plan,
        caps,
        seam,
        apex,
    })
}

fn build_revolved_offset(
    body: &Body,
    plans: &[FacePlan],
    layout: &RevolvedLayout,
    tolerances: &Tolerances,
) -> Result<(Body, Vec<OffsetSheetRecord>), OffsetError> {
    let side_plan = &plans[layout.side_plan];
    let wall_surface = &side_plan.offset_surface;
    if !matches!(wall_surface, Surface::Cylinder(_) | Surface::Cone(_)) {
        return Err(OffsetError::InvalidResult {
            reason: "revolved offset wall is not cylindrical or conical",
        });
    }
    let mut builder = BodyBuilder::new();
    let mut new_vertices: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    let mut new_edges: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();

    let vertex_tol = |body: &Body, vertex: VertexId| -> f64 {
        body.vertex_tolerance(vertex)
            .unwrap_or(tolerances.linear)
            .max(tolerances.linear)
    };

    // Cap circles: intersect each displaced cap plane with the displaced wall.
    for &(cap_plan_index, circle_edge) in &layout.caps {
        let plan = &plans[cap_plan_index];
        let Surface::Plane(plane) = &plan.offset_surface else {
            return Err(OffsetError::InvalidResult {
                reason: "offset cap is not planar",
            });
        };
        let circle = circle_from_wall_and_plane(wall_surface, plane, tolerances)?;
        let source_geometry = body
            .edge(circle_edge)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Edge(circle_edge),
            })?;
        let range = source_geometry.range;
        let start_vertex =
            body.topo()
                .edge_start(circle_edge)
                .ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Edge(circle_edge),
                })?;
        let end_vertex = body
            .topo()
            .edge_end(circle_edge)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(circle_edge),
            })?;
        let start_point = circle.point(range.0);
        let end_point = circle.point(range.1);
        let new_start = *new_vertices.entry(start_vertex).or_insert_with(|| {
            builder.add_vertex_with_tolerance(start_point, vertex_tol(body, start_vertex))
        });
        let new_end = if end_vertex == start_vertex {
            new_start
        } else {
            *new_vertices.entry(end_vertex).or_insert_with(|| {
                builder.add_vertex_with_tolerance(end_point, vertex_tol(body, end_vertex))
            })
        };
        let mut edge_tol = source_geometry.tolerance.max(tolerances.linear);
        edge_tol = edge_tol
            .max(plans[layout.side_plan].tolerance)
            .max(plan.tolerance);
        let curve = Curve3::Circle(circle);
        let new_edge = builder
            .add_edge(
                curve,
                range,
                new_start,
                new_end,
                &Tolerances {
                    linear: edge_tol,
                    angular: tolerances.angular,
                },
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "offset cap circle construction failed",
            })?;
        new_edges.insert(circle_edge, new_edge);
    }

    // Apex degenerate edge, if the source is an apex cone.
    if let Some(apex_edge) = layout.apex {
        let source_geometry = body
            .edge(apex_edge)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Edge(apex_edge),
            })?;
        let vertex = body
            .topo()
            .edge_start(apex_edge)
            .or_else(|| body.topo().edge_end(apex_edge))
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(apex_edge),
            })?;
        let Surface::Cone(cone) = wall_surface else {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Face(side_plan.source_face),
                kind: "apex cone offset",
            });
        };
        let new_point = cone.apex();
        let new_vertex = *new_vertices.entry(vertex).or_insert_with(|| {
            builder.add_vertex_with_tolerance(new_point, vertex_tol(body, vertex))
        });
        let edge_tol = source_geometry
            .tolerance
            .max(tolerances.linear)
            .max(side_plan.tolerance);
        let new_edge = builder
            .add_degenerated_edge(
                new_vertex,
                &Tolerances {
                    linear: edge_tol,
                    angular: tolerances.angular,
                },
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "offset apex edge construction failed",
            })?;
        new_edges.insert(apex_edge, new_edge);
    }

    // Seam line between the mapped endpoints.
    {
        let source_geometry = body
            .edge(layout.seam)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Edge(layout.seam),
            })?;
        let start_vertex =
            body.topo()
                .edge_start(layout.seam)
                .ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Edge(layout.seam),
                })?;
        let end_vertex = body
            .topo()
            .edge_end(layout.seam)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(layout.seam),
            })?;
        let new_start = *new_vertices
            .get(&start_vertex)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(start_vertex),
            })?;
        let new_end = *new_vertices
            .get(&end_vertex)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(end_vertex),
            })?;
        let start_point =
            builder
                .peek()
                .point(new_start)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Vertex(start_vertex),
                })?;
        let end_point =
            builder
                .peek()
                .point(new_end)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Vertex(end_vertex),
                })?;
        let delta = end_point - start_point;
        let length = delta.norm();
        if !(length.is_finite() && length > tolerances.linear) {
            return Err(OffsetError::NoMaterial {
                distance: side_plan.outward_displacement,
            });
        }
        let line = Line3::try_new(start_point, delta / length).map_err(|_| {
            OffsetError::InvalidResult {
                reason: "offset seam line is invalid",
            }
        })?;
        let mut edge_tol = source_geometry.tolerance.max(tolerances.linear);
        for plan in plans {
            edge_tol = edge_tol.max(plan.tolerance);
        }
        let range = (0.0, length);
        let new_edge = builder
            .add_edge(
                Curve3::Line(line),
                range,
                new_start,
                new_end,
                &Tolerances {
                    linear: edge_tol,
                    angular: tolerances.angular,
                },
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "offset seam edge construction failed",
            })?;
        new_edges.insert(layout.seam, new_edge);
    }

    // Every source edge must be mapped.
    if new_edges.len() != body.topo().len_edges() {
        return Err(OffsetError::InvalidResult {
            reason: "revolved offset edge mapping incomplete",
        });
    }

    // Build output faces with projected pcurves.
    let mut output_faces: BTreeMap<FaceId, FaceId> = BTreeMap::new();
    let mut records = Vec::with_capacity(plans.len());
    for plan in plans.iter() {
        let source_loops = body
            .topo()
            .face_loops(plan.source_face)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Face(plan.source_face),
            })?
            .to_vec();
        let mut loops = Vec::with_capacity(source_loops.len());
        for loop_ in &source_loops {
            let mut uses = Vec::with_capacity(loop_.uses.len());
            for use_ in &loop_.uses {
                let new_edge = *new_edges
                    .get(&use_.edge)
                    .ok_or(OffsetError::MissingGeometry {
                        entity: EntityRef::Edge(use_.edge),
                    })?;
                uses.push(EdgeUse {
                    edge: new_edge,
                    sense: use_.sense,
                });
            }
            loops.push(Loop { uses });
        }
        let face_tol = plan
            .source_geometry
            .tolerance
            .max(plan.tolerance)
            .max(tolerances.linear);
        let face_tolerances = Tolerances {
            linear: face_tol,
            angular: tolerances.angular,
        };
        let output_face = builder
            .add_face(
                plan.offset_surface.clone(),
                plan.source_geometry.sense,
                loops,
                &face_tolerances,
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "offset face construction failed",
            })?;
        if let Some((u1, u2, v1, v2)) = plan.source_geometry.window {
            let (a_u, a_v) = plan.surface_map.map(u1, v1);
            let (b_u, b_v) = plan.surface_map.map(u2, v2);
            let mapped = (a_u.min(b_u), a_u.max(b_u), a_v.min(b_v), a_v.max(b_v));
            builder
                .set_face_window(output_face, Some(mapped))
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "offset face window transfer failed",
                })?;
        }
        builder
            .set_face_outer(output_face, plan.source_geometry.outer.clone())
            .map_err(|_| OffsetError::InvalidResult {
                reason: "offset outer-loop transfer failed",
            })?;
        let mut attached = BTreeSet::new();
        for loop_ in &source_loops {
            for use_ in &loop_.uses {
                if !attached.insert(use_.edge) {
                    continue;
                }
                let new_edge = *new_edges
                    .get(&use_.edge)
                    .ok_or(OffsetError::MissingGeometry {
                        entity: EntityRef::Edge(use_.edge),
                    })?;
                let edge_geometry =
                    builder
                        .peek()
                        .edge(new_edge)
                        .map_err(|_| OffsetError::MissingGeometry {
                            entity: EntityRef::Edge(use_.edge),
                        })?;
                if edge_geometry.degenerated {
                    continue;
                }
                let image = ocad_topoalgo::project_curve(
                    &plan.offset_surface,
                    &edge_geometry.curve,
                    edge_geometry.range,
                    face_tol,
                )
                .ok_or(OffsetError::InvalidResult {
                    reason: "offset pcurve projection failed",
                })?;
                builder
                    .add_face_pcurve(output_face, new_edge, image.curve, edge_geometry.range)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "offset pcurve attachment failed",
                    })?;
            }
        }
        output_faces.insert(plan.source_face, output_face);
        records.push(OffsetSheetRecord {
            output_face,
            source_face: plan.source_face,
            role: SheetRole::OffsetFace {
                source: plan.source_face,
                displacement: plan.outward_displacement,
                class: plan.class,
            },
            accuracy: plan.accuracy,
            bound: plan.bound,
            tolerance: face_tol,
        });
    }

    let solid = body
        .solid(SolidId(0))
        .map_err(|_| OffsetError::InvalidInput {
            reason: "solid missing",
        })?;
    let shell_faces = body
        .topo()
        .shell_faces(solid.shell)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Shell(solid.shell),
        })?;
    let mut uses = Vec::with_capacity(shell_faces.len());
    for use_ in shell_faces {
        let new_face = *output_faces
            .get(&use_.face)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Face(use_.face),
            })?;
        uses.push(FaceUse {
            face: new_face,
            sense: use_.sense,
        });
    }
    let shell_tol = body
        .shell_tolerance(solid.shell)
        .unwrap_or(tolerances.linear)
        .max(tolerances.linear);
    let shell_id = builder
        .add_shell(
            uses,
            &Tolerances {
                linear: shell_tol,
                angular: tolerances.angular,
            },
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "offset solid shell construction failed",
        })?;
    builder
        .add_solid(shell_id)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "offset solid construction failed",
        })?;
    let result = builder.build();
    super::validate_closed_result(&result, tolerances)?;
    Ok((result, records))
}

fn circle_from_wall_and_plane(
    wall: &Surface,
    plane: &ocad_geom::Plane,
    tolerances: &Tolerances,
) -> Result<Circle3, OffsetError> {
    match wall {
        Surface::Cylinder(cylinder) => {
            let normal = plane.normal();
            let axis = cylinder.axis();
            let denom = axis.dot(&normal);
            if denom.abs() <= tolerances.angular.max(1.0e-14) {
                return Err(OffsetError::UnsupportedGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                    kind: "cap plane parallel to cylinder axis",
                });
            }
            let t = (plane.origin() - cylinder.origin()).dot(&normal) / denom;
            let center = cylinder.origin() + axis * t;
            Circle3::try_new(
                center,
                cylinder.x_dir(),
                cylinder.y_dir(),
                cylinder.radius(),
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "offset cylinder cap circle is invalid",
            })
        }
        Surface::Cone(cone) => {
            let normal = plane.normal();
            let axis = cone.axis();
            let denom = axis.dot(&normal);
            if denom.abs() <= tolerances.angular.max(1.0e-14) {
                return Err(OffsetError::UnsupportedGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                    kind: "cap plane parallel to cone axis",
                });
            }
            let t = (plane.origin() - cone.apex()).dot(&normal) / denom;
            let center = cone.apex() + axis * t;
            let signed_radius = t * tan(cone.semi_angle());
            let radius = signed_radius.abs();
            if !(radius.is_finite() && radius > tolerances.linear) {
                return Err(OffsetError::NoMaterial {
                    distance: signed_radius,
                });
            }
            let (x_dir, y_dir) = if signed_radius > 0.0 {
                (cone.x_dir(), cone.y_dir())
            } else {
                (-cone.x_dir(), -cone.y_dir())
            };
            Circle3::try_new(center, x_dir, y_dir, radius).map_err(|_| OffsetError::InvalidResult {
                reason: "offset cone cap circle is invalid",
            })
        }
        _ => Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(FaceId(0)),
            kind: "non-analytic wall surface",
        }),
    }
}

/// Thickens a sheet or selected faces into a closed solid.
///
/// The shell is built between `d1` and `d2` along the sheet face normal and
/// closed by side walls on the free boundaries.
pub fn thicken(
    body: &Body,
    faces: &[FaceId],
    thickness: f64,
    side: ThickenSide,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    if !thickness.is_finite() || thickness <= tolerances.linear {
        return Err(OffsetError::InvalidInput {
            reason: "thickness must be finite and positive",
        });
    }
    let targets: Vec<FaceId> = if faces.is_empty() {
        if body.topo().len_solids() != 0 {
            return Err(OffsetError::InvalidInput {
                reason: "thicken with empty face list expects a sheet body",
            });
        }
        let all: Vec<FaceId> = (0..body.topo().len_faces() as u32).map(FaceId).collect();
        if all.is_empty() {
            return Err(OffsetError::InvalidInput {
                reason: "thicken needs at least one face",
            });
        }
        all
    } else {
        let mut seen = BTreeSet::new();
        let mut list = Vec::new();
        for &face in faces {
            if body.face(face).is_err() {
                return Err(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(face),
                });
            }
            if seen.insert(face) {
                list.push(face);
            }
        }
        list
    };
    let (d1, d2) = match side {
        ThickenSide::Along => (0.0, thickness),
        ThickenSide::Against => (-thickness, 0.0),
        ThickenSide::Both => (-0.5 * thickness, 0.5 * thickness),
    };
    if targets.len() == 1 {
        thicken_single_face(body, targets[0], d1, d2, options, tolerances)
    } else {
        thicken_multiple_faces(body, &targets, d1, d2, options, tolerances)
    }
}

fn thicken_single_face(
    body: &Body,
    face: FaceId,
    d1: f64,
    d2: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    let thickness = d2 - d1;
    if !(thickness.is_finite() && thickness > tolerances.linear) {
        return Err(OffsetError::InvalidInput {
            reason: "thicken side offsets must have positive separation",
        });
    }
    let geometry = body
        .face(face)
        .map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?
        .clone();
    let source_surface = geometry.surface.clone();
    let plan_at = |distance: f64| -> Result<FacePlan, OffsetError> {
        let plan =
            plan_face(body, face, distance, options, tolerances).map_err(|error| match error {
                OffsetError::Collapsed { .. } => OffsetError::NoCavity { thickness },
                other => other,
            })?;
        if plan.class == SheetClass::Inverted {
            return Err(OffsetError::NoCavity { thickness });
        }
        Ok(plan)
    };
    let plan_lo = plan_at(d1)?;
    let plan_hi = plan_at(d2)?;
    match &source_surface {
        Surface::Plane(_) => thicken_planar_face(
            body, face, &geometry, &plan_lo, &plan_hi, thickness, tolerances,
        ),
        Surface::Cylinder(_) => thicken_cylinder_face(
            body, face, &geometry, &plan_lo, &plan_hi, thickness, tolerances,
        ),
        Surface::Sphere(_) => thicken_closed_face(
            body, face, &geometry, &plan_lo, &plan_hi, thickness, tolerances,
        ),
        Surface::Torus(_) => thicken_closed_face(
            body, face, &geometry, &plan_lo, &plan_hi, thickness, tolerances,
        ),
        _ => Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(face),
            kind: "thicken surface kind",
        }),
    }
}

fn prism_line_edge(
    builder: &mut BodyBuilder,
    start: Point3<f64>,
    end: Point3<f64>,
    start_vertex: VertexId,
    end_vertex: VertexId,
    tolerances: &Tolerances,
) -> Result<EdgeId, OffsetError> {
    let delta = end - start;
    let length = delta.norm();
    if !(length.is_finite() && length > tolerances.linear) {
        return Err(OffsetError::InvalidResult {
            reason: "thicken fill prism edge is degenerate",
        });
    }
    let line = Line3::try_new(start, delta / length).map_err(|_| OffsetError::InvalidResult {
        reason: "thicken fill prism line is invalid",
    })?;
    builder
        .add_edge(
            Curve3::Line(line),
            (0.0, length),
            start_vertex,
            end_vertex,
            tolerances,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken fill prism edge construction failed",
        })
}

fn polygon_prism(
    profile: &[Point3<f64>],
    direction: Vector3<f64>,
    length: f64,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    if profile.len() < 3 || !length.is_finite() || length <= tolerances.linear {
        return Err(OffsetError::InvalidResult {
            reason: "thicken fill polygon prism is degenerate",
        });
    }
    let direction_length = direction.norm();
    if !(direction_length.is_finite() && direction_length > tolerances.linear) {
        return Err(OffsetError::InvalidResult {
            reason: "thicken fill prism direction is degenerate",
        });
    }
    let direction = direction / direction_length;
    let mut points = profile.to_vec();
    let base = points[0];
    let mut area_normal = Vector3::zeros();
    for index in 0..points.len() {
        let next = (index + 1) % points.len();
        area_normal += (points[index] - base).cross(&(points[next] - base));
    }
    let orientation = area_normal.dot(&direction);
    if orientation.abs() <= tolerances.linear * tolerances.linear {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(FaceId(0)),
            kind: "degenerate thicken fill profile",
        });
    }
    if orientation < 0.0 {
        points.reverse();
    }
    for &point in &points {
        if (point - base).dot(&direction).abs() > tolerances.linear * 16.0 {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Face(FaceId(0)),
                kind: "non-planar thicken fill profile",
            });
        }
    }
    let mut builder = BodyBuilder::new();
    let bottom: Vec<VertexId> = points.iter().map(|&p| builder.add_vertex(p)).collect();
    let top: Vec<VertexId> = points
        .iter()
        .map(|&p| builder.add_vertex(p + direction * length))
        .collect();
    let count = points.len();
    let mut bottom_edges = Vec::with_capacity(count);
    let mut top_edges = Vec::with_capacity(count);
    let mut vertical_edges = Vec::with_capacity(count);
    for index in 0..count {
        let next = (index + 1) % count;
        bottom_edges.push(prism_line_edge(
            &mut builder,
            points[index],
            points[next],
            bottom[index],
            bottom[next],
            tolerances,
        )?);
        top_edges.push(prism_line_edge(
            &mut builder,
            points[index] + direction * length,
            points[next] + direction * length,
            top[index],
            top[next],
            tolerances,
        )?);
        vertical_edges.push(prism_line_edge(
            &mut builder,
            points[index],
            points[index] + direction * length,
            bottom[index],
            top[index],
            tolerances,
        )?);
    }
    let face_tol = Tolerances {
        linear: tolerances.linear,
        angular: tolerances.angular,
    };
    let mut faces = Vec::new();
    for index in 0..count {
        let next = (index + 1) % count;
        let edge_direction = (points[next] - points[index]).normalize();
        let normal = edge_direction.cross(&direction);
        if normal.norm() <= tolerances.linear {
            return Err(OffsetError::InvalidResult {
                reason: "thicken fill side normal is degenerate",
            });
        }
        let plane = plane_with_normal(points[index], normal, direction)?;
        let face = builder
            .add_face(
                Surface::Plane(plane),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: bottom_edges[index],
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: vertical_edges[next],
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: top_edges[index],
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: vertical_edges[index],
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &face_tol,
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "thicken fill side face construction failed",
            })?;
        faces.push(face);
    }
    let top_plane = plane_with_normal(
        points[0] + direction * length,
        direction,
        points[1] - points[0],
    )?;
    let top_face = builder
        .add_face(
            Surface::Plane(top_plane),
            true,
            vec![Loop {
                uses: top_edges
                    .iter()
                    .map(|&edge| EdgeUse {
                        edge,
                        sense: Sense::Forward,
                    })
                    .collect(),
            }],
            &face_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken fill top face construction failed",
        })?;
    faces.push(top_face);
    let bottom_plane = plane_with_normal(points[0], -direction, points[1] - points[0])?;
    let bottom_face = builder
        .add_face(
            Surface::Plane(bottom_plane),
            true,
            vec![Loop {
                uses: (0..count)
                    .rev()
                    .map(|index| EdgeUse {
                        edge: bottom_edges[index],
                        sense: Sense::Reversed,
                    })
                    .collect(),
            }],
            &face_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken fill bottom face construction failed",
        })?;
    faces.push(bottom_face);
    let shell = builder
        .add_shell(
            faces
                .iter()
                .map(|&face| FaceUse {
                    face,
                    sense: Sense::Forward,
                })
                .collect(),
            &face_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken fill shell construction failed",
        })?;
    builder
        .add_solid(shell)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken fill solid construction failed",
        })?;
    Ok(builder.build())
}

#[allow(clippy::too_many_arguments)]
fn sector_prism(
    center: Point3<f64>,
    direction: Vector3<f64>,
    first_normal: Vector3<f64>,
    second_normal: Vector3<f64>,
    radius: f64,
    length: f64,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    if !(radius.is_finite() && radius > tolerances.linear)
        || !(length.is_finite() && length > tolerances.linear)
    {
        return Err(OffsetError::InvalidResult {
            reason: "thicken round fill sector is degenerate",
        });
    }
    let direction_length = direction.norm();
    if !(direction_length.is_finite() && direction_length > tolerances.linear) {
        return Err(OffsetError::InvalidResult {
            reason: "thicken round fill axis is degenerate",
        });
    }
    let axis = direction / direction_length;
    let first_projected = first_normal - axis * first_normal.dot(&axis);
    let first_length = first_projected.norm();
    if !(first_length.is_finite() && first_length > tolerances.linear) {
        return Err(OffsetError::InvalidResult {
            reason: "thicken round fill first normal is degenerate",
        });
    }
    let x_vec = first_projected / first_length;
    let y_vec = axis.cross(&x_vec);
    let second_projected = second_normal - axis * second_normal.dot(&axis);
    let second_dot = first_projected.dot(&second_projected);
    let second_sin = second_projected.dot(&y_vec);
    let second_norm = second_projected.norm();
    if !(second_norm.is_finite() && second_norm > tolerances.linear)
        || second_sin.abs() <= tolerances.linear * tolerances.linear
    {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(FaceId(0)),
            kind: "degenerate thicken round crease",
        });
    }
    let cos_theta = second_dot / (first_length * second_norm);
    let sin_theta = second_sin / second_norm;
    let theta = atan2(sin_theta, cos_theta);
    let half_pi = std::f64::consts::FRAC_PI_2;
    let (low, high) = if sin_theta > 0.0 {
        (theta - half_pi, half_pi)
    } else {
        (-half_pi, theta + half_pi)
    };
    let width = high - low;
    if !(width.is_finite() && width > tolerances.angular && width < std::f64::consts::PI) {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(FaceId(0)),
            kind: "thicken round crease wedge is degenerate",
        });
    }
    let ray_low = x_vec * cos(low) + y_vec * sin(low);
    let ray_high = x_vec * cos(high) + y_vec * sin(high);
    let rise = axis * length;
    let mut builder = BodyBuilder::new();
    let o_b = builder.add_vertex(center);
    let a_b = builder.add_vertex(center + ray_low * radius);
    let b_b = builder.add_vertex(center + ray_high * radius);
    let o_t = builder.add_vertex(center + rise);
    let a_t = builder.add_vertex(center + rise + ray_low * radius);
    let b_t = builder.add_vertex(center + rise + ray_high * radius);
    let low_b = prism_line_edge(
        &mut builder,
        center,
        center + ray_low * radius,
        o_b,
        a_b,
        tolerances,
    )?;
    let low_t = prism_line_edge(
        &mut builder,
        center + rise,
        center + rise + ray_low * radius,
        o_t,
        a_t,
        tolerances,
    )?;
    let high_b = prism_line_edge(
        &mut builder,
        center + ray_high * radius,
        center,
        b_b,
        o_b,
        tolerances,
    )?;
    let high_t = prism_line_edge(
        &mut builder,
        center + rise + ray_high * radius,
        center + rise,
        b_t,
        o_t,
        tolerances,
    )?;
    let v_o = prism_line_edge(&mut builder, center, center + rise, o_b, o_t, tolerances)?;
    let v_a = prism_line_edge(
        &mut builder,
        center + ray_low * radius,
        center + rise + ray_low * radius,
        a_b,
        a_t,
        tolerances,
    )?;
    let v_b = prism_line_edge(
        &mut builder,
        center + ray_high * radius,
        center + rise + ray_high * radius,
        b_b,
        b_t,
        tolerances,
    )?;
    let arc_low_b =
        Circle3::try_new(center, ray_low, axis.cross(&ray_low), radius).map_err(|_| {
            OffsetError::InvalidResult {
                reason: "thicken round fill arc is invalid",
            }
        })?;
    let arc_low_t = Circle3::try_new(center + rise, ray_low, axis.cross(&ray_low), radius)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken round fill arc is invalid",
        })?;
    let arc_b = builder
        .add_edge(
            Curve3::Circle(arc_low_b),
            (0.0, width),
            a_b,
            b_b,
            tolerances,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken round fill lower arc construction failed",
        })?;
    let arc_t = builder
        .add_edge(
            Curve3::Circle(arc_low_t),
            (0.0, width),
            a_t,
            b_t,
            tolerances,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken round fill upper arc construction failed",
        })?;
    let face_tol = Tolerances {
        linear: tolerances.linear,
        angular: tolerances.angular,
    };
    let top_plane = plane_with_normal(center + rise, axis, ray_low)?;
    let top_face = builder
        .add_face(
            Surface::Plane(top_plane),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: low_t,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: arc_t,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: high_t,
                        sense: Sense::Forward,
                    },
                ],
            }],
            &face_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken round fill top face construction failed",
        })?;
    let bottom_plane = plane_with_normal(center, -axis, ray_low)?;
    let bottom_face = builder
        .add_face(
            Surface::Plane(bottom_plane),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: high_b,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: arc_b,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: low_b,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            &face_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken round fill bottom face construction failed",
        })?;
    let low_normal = ray_low.cross(&axis);
    let low_plane = plane_with_normal(center, low_normal, axis)?;
    let low_face = builder
        .add_face(
            Surface::Plane(low_plane),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: low_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: v_a,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: low_t,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: v_o,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            &face_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken round fill low face construction failed",
        })?;
    let high_normal = (-ray_high).cross(&axis);
    let high_plane = plane_with_normal(center, high_normal, axis)?;
    let high_face = builder
        .add_face(
            Surface::Plane(high_plane),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: high_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: v_o,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: high_t,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: v_b,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            &face_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken round fill high face construction failed",
        })?;
    let cylinder =
        ocad_geom::Cylinder::try_new(center, axis, ray_low, axis.cross(&ray_low), radius).map_err(
            |_| OffsetError::InvalidResult {
                reason: "thicken round fill cylinder is invalid",
            },
        )?;
    let arc_face = builder
        .add_face(
            Surface::Cylinder(cylinder),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: arc_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: v_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: arc_t,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: v_a,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            &face_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken round fill arc face construction failed",
        })?;
    let faces = [top_face, bottom_face, low_face, high_face, arc_face];
    let shell = builder
        .add_shell(
            faces
                .iter()
                .map(|&face| FaceUse {
                    face,
                    sense: Sense::Forward,
                })
                .collect(),
            &face_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken round fill shell construction failed",
        })?;
    builder
        .add_solid(shell)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken round fill solid construction failed",
        })?;
    Ok(builder.build())
}

fn face_vertex_average(body: &Body, face: FaceId) -> Result<Point3<f64>, OffsetError> {
    let loops = body
        .topo()
        .face_loops(face)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
    let mut vertices = BTreeSet::new();
    for loop_ in loops {
        for use_ in &loop_.uses {
            if let Some(vertex) = body.topo().edge_start(use_.edge) {
                vertices.insert(vertex);
            }
            if let Some(vertex) = body.topo().edge_end(use_.edge) {
                vertices.insert(vertex);
            }
        }
    }
    if vertices.is_empty() {
        return Err(OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        });
    }
    let mut sum = Vector3::zeros();
    let count = vertices.len() as f64;
    for vertex in vertices {
        let point = body
            .point(vertex)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(vertex),
            })?;
        sum += point.coords;
    }
    Ok(Point3::from(sum / count))
}

fn union_thicken_piece(
    first: &Body,
    second: &Body,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    if let Ok(body) = boolean_op(BoolOp::Fuse, first, second, tolerances) {
        return Ok(body);
    }
    boolean_with_builder(BoolOp::Fuse, first, second, tolerances).map_err(|_| {
        OffsetError::InvalidResult {
            reason: "multi-face thicken union failed",
        }
    })
}

fn thicken_closed_sheet(
    body: &Body,
    d1: f64,
    d2: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    let thickness = d2 - d1;
    let boundary = super::wrap_sheet_as_solid(body.clone(), tolerances, None)?;
    let outer = if d2 > tolerances.linear {
        super::offset_solid(&boundary, d2, options, tolerances).map_err(|error| match error {
            OffsetError::NoMaterial { .. }
            | OffsetError::Collapsed { .. }
            | OffsetError::Folded { .. } => OffsetError::NoCavity { thickness },
            other => other,
        })?
    } else {
        boundary.clone()
    };
    let cavity = if d1 < -tolerances.linear {
        super::offset_solid(&boundary, d1, options, tolerances).map_err(|error| match error {
            OffsetError::NoMaterial { .. }
            | OffsetError::Collapsed { .. }
            | OffsetError::Folded { .. } => OffsetError::NoCavity { thickness },
            other => other,
        })?
    } else {
        boundary.clone()
    };
    let result = combine_solid_with_void(&outer, &cavity, tolerances)?;
    let measured =
        solid_volume(&result, SolidId(0), tolerances).map_err(|_| OffsetError::InvalidResult {
            reason: "closed sheet thicken volume could not be measured",
        })?;
    if !(measured.is_finite() && measured > tolerances.linear) {
        return Err(OffsetError::NoCavity { thickness });
    }
    Ok(result)
}

fn thicken_multiple_faces(
    body: &Body,
    targets: &[FaceId],
    d1: f64,
    d2: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    if body.topo().len_solids() != 0 {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(*targets.first().unwrap_or(&FaceId(0))),
            kind: "multi-face thickening of a solid",
        });
    }
    if d1 > tolerances.linear || d2 < -tolerances.linear {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(*targets.first().unwrap_or(&FaceId(0))),
            kind: "same-side multi-face thicken interval",
        });
    }
    let selected: BTreeSet<FaceId> = targets.iter().copied().collect();
    let faces: Vec<FaceId> = selected.into_iter().collect();
    if faces.len() == 1 {
        return thicken_single_face(body, faces[0], d1, d2, options, tolerances);
    }
    let thickness = d2 - d1;
    let mut selected_edge_faces: BTreeMap<EdgeId, Vec<(FaceId, Sense)>> = BTreeMap::new();
    for &face in &faces {
        let loops = body
            .topo()
            .face_loops(face)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
        for loop_ in loops {
            for use_ in &loop_.uses {
                selected_edge_faces
                    .entry(use_.edge)
                    .or_default()
                    .push((face, use_.sense));
            }
        }
    }
    let closed_sheet = !selected_edge_faces.is_empty()
        && selected_edge_faces.values().all(|entries| {
            entries.len() == 2 && entries[0].0 != entries[1].0 && entries[0].1 != entries[1].1
        });
    if closed_sheet {
        if faces.len() != body.topo().len_faces() || body.topo().len_shells() != 1 {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Face(faces[0]),
                kind: "partial closed sheet in multi-face thicken",
            });
        }
        return thicken_closed_sheet(body, d1, d2, options, tolerances);
    }
    let mut face_normals: BTreeMap<FaceId, Vector3<f64>> = BTreeMap::new();
    for &face in &faces {
        let geometry = body.face(face).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
        let Surface::Plane(plane) = &geometry.surface else {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Face(face),
                kind: "non-planar multi-face thicken",
            });
        };
        let normal = body.face_outward_normal(face, plane.normal());
        let normal_length = normal.norm();
        if !(normal_length.is_finite() && normal_length > tolerances.linear) {
            return Err(OffsetError::InvalidResult {
                reason: "multi-face thicken normal is degenerate",
            });
        }
        face_normals.insert(face, normal / normal_length);
    }
    let angular_tol = tolerances.angular.max(1.0e-12);
    let mut crease_faces: BTreeMap<EdgeId, (FaceId, FaceId)> = BTreeMap::new();
    let mut crease_fills: BTreeMap<EdgeId, Vec<Body>> = BTreeMap::new();
    for (&edge, entries) in &selected_edge_faces {
        if entries.len() == 1 {
            continue;
        }
        if entries.len() != 2 || entries[0].0 == entries[1].0 {
            return Err(OffsetError::InvalidInput {
                reason: "non-manifold edge in multi-face thicken",
            });
        }
        let (first_face, first_sense) = entries[0];
        let (second_face, second_sense) = entries[1];
        if first_sense == second_sense {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(edge),
                kind: "inconsistent face orientation in multi-face thicken",
            });
        }
        crease_faces.insert(edge, (first_face, second_face));
        let edge_geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        if edge_geometry.degenerated {
            continue;
        }
        let Curve3::Line(_) = edge_geometry.curve else {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(edge),
                kind: "curved crease in planar multi-face thicken",
            });
        };
        let start = edge_geometry
            .curve
            .point(edge_geometry.range.0)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let end = edge_geometry
            .curve
            .point(edge_geometry.range.1)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let axis_delta = end - start;
        let length = axis_delta.norm();
        if !(length.is_finite() && length > tolerances.linear) {
            continue;
        }
        let direction = axis_delta / length;
        let midpoint = Point3::from(0.5 * (start.coords + end.coords));
        let first_normal = *face_normals
            .get(&first_face)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Face(first_face),
            })?;
        let second_normal =
            *face_normals
                .get(&second_face)
                .ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(second_face),
                })?;
        let first_center = face_vertex_average(body, first_face)?;
        let second_center = face_vertex_average(body, second_face)?;
        let orient_into =
            |normal: Vector3<f64>, center: Point3<f64>| -> Result<Vector3<f64>, OffsetError> {
                let mut tangent = direction.cross(&normal);
                let tangent_length = tangent.norm();
                if !(tangent_length.is_finite() && tangent_length > tolerances.linear) {
                    return Err(OffsetError::InvalidResult {
                        reason: "multi-face thicken crease tangent is degenerate",
                    });
                }
                tangent /= tangent_length;
                if tangent.dot(&(center - midpoint)) < 0.0 {
                    tangent = -tangent;
                }
                Ok(tangent)
            };
        let first_into = orient_into(first_normal, first_center)?;
        let second_into = orient_into(second_normal, second_center)?;
        let positive = if d2 > tolerances.linear { d2 } else { 0.0 };
        let negative = if d1 < -tolerances.linear { -d1 } else { 0.0 };
        for (extent, sign) in [(positive, 1.0), (negative, -1.0)] {
            if extent <= tolerances.linear {
                continue;
            }
            let first_moved = first_normal * sign;
            let second_moved = second_normal * sign;
            if first_moved.dot(&second_into) >= -angular_tol
                || second_moved.dot(&first_into) >= -angular_tol
            {
                continue;
            }
            let fill = if options.join == OffsetJoin::Sharp {
                let denominator = 1.0 + first_moved.dot(&second_moved);
                if !(denominator.is_finite() && denominator > tolerances.linear) {
                    return Err(OffsetError::UnsupportedGeometry {
                        entity: EntityRef::Edge(edge),
                        kind: "parallel crease in sharp multi-face thicken",
                    });
                }
                let corner = start + (first_moved + second_moved) * (extent / denominator);
                let profile = [
                    start,
                    start + first_moved * extent,
                    corner,
                    start + second_moved * extent,
                ];
                polygon_prism(&profile, direction, length, tolerances)?
            } else {
                sector_prism(
                    start,
                    direction,
                    first_moved,
                    second_moved,
                    extent,
                    length,
                    tolerances,
                )?
            };
            crease_fills.entry(edge).or_default().push(fill);
        }
    }
    let mut slabs: BTreeMap<FaceId, Body> = BTreeMap::new();
    for &face in &faces {
        let slab = thicken_single_face(body, face, d1, d2, options, tolerances)?;
        slabs.insert(face, slab);
    }
    let mut added = BTreeSet::new();
    let first_face = faces[0];
    let mut result = slabs[&first_face].clone();
    added.insert(first_face);
    while added.len() < faces.len() {
        let next_face = faces
            .iter()
            .copied()
            .find(|face| {
                !added.contains(face)
                    && crease_faces.iter().any(|(_, &(a, b))| {
                        (a == *face && added.contains(&b)) || (b == *face && added.contains(&a))
                    })
            })
            .ok_or(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Face(first_face),
                kind: "disconnected multi-face thicken",
            })?;
        for (&edge, &(a, b)) in &crease_faces {
            let connects =
                (a == next_face && added.contains(&b)) || (b == next_face && added.contains(&a));
            if !connects {
                continue;
            }
            if let Some(fills) = crease_fills.get(&edge) {
                for fill in fills {
                    result = union_thicken_piece(&result, fill, tolerances)?;
                }
            }
        }
        result = union_thicken_piece(&result, &slabs[&next_face], tolerances)?;
        added.insert(next_face);
    }
    let volume =
        solid_volume(&result, SolidId(0), tolerances).map_err(|_| OffsetError::InvalidResult {
            reason: "multi-face thicken volume could not be measured",
        })?;
    if !(volume.is_finite() && volume > tolerances.linear) {
        return Err(OffsetError::NoCavity { thickness });
    }
    super::validate_closed_result(&result, tolerances)?;
    Ok(result)
}

fn plane_with_normal(
    origin: Point3<f64>,
    normal: Vector3<f64>,
    x_hint: Vector3<f64>,
) -> Result<Plane, OffsetError> {
    let length = normal.norm();
    if !(length.is_finite() && length > 0.0) {
        return Err(OffsetError::InvalidResult {
            reason: "plane normal is degenerate",
        });
    }
    let normal = normal / length;
    let mut x = x_hint - normal * x_hint.dot(&normal);
    if x.norm() <= 1.0e-12 {
        let (a, _) = super::orthonormal_basis(&normal);
        x = a;
    }
    let u_dir = x / x.norm();
    let v_dir = normal.cross(&u_dir);
    Plane::try_new(origin, u_dir, v_dir).map_err(|_| OffsetError::InvalidResult {
        reason: "plane frame is invalid",
    })
}

fn reverse_loop_uses(uses: &[EdgeUse]) -> Vec<EdgeUse> {
    uses.iter()
        .rev()
        .map(|use_| EdgeUse {
            edge: use_.edge,
            sense: use_.sense.flipped(),
        })
        .collect()
}

fn loop_area_around(
    body: &Body,
    loop_: &Loop,
    origin: Point3<f64>,
    u_dir: Vector3<f64>,
    v_dir: Vector3<f64>,
) -> Result<f64, OffsetError> {
    let mut polygon: Vec<(f64, f64)> = Vec::new();
    for use_ in &loop_.uses {
        let geometry = body
            .edge(use_.edge)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Edge(use_.edge),
            })?;
        if geometry.degenerated {
            continue;
        }
        let steps = match &geometry.curve {
            Curve3::Line(_) => 1,
            _ => 32,
        };
        for step in 0..steps {
            let fraction = step as f64 / steps as f64;
            let param = if use_.sense.is_forward() {
                geometry.range.0 + (geometry.range.1 - geometry.range.0) * fraction
            } else {
                geometry.range.1 - (geometry.range.1 - geometry.range.0) * fraction
            };
            let point = geometry
                .curve
                .point(param)
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "loop curve evaluation failed",
                })?;
            let vector = point - origin;
            polygon.push((vector.dot(&u_dir), vector.dot(&v_dir)));
        }
    }
    if polygon.len() < 3 {
        return Ok(0.0);
    }
    let mut sum = 0.0;
    for index in 0..polygon.len() {
        let (x0, y0) = polygon[index];
        let (x1, y1) = polygon[(index + 1) % polygon.len()];
        sum += x0 * y1 - x1 * y0;
    }
    Ok(0.5 * sum)
}

struct PlanarEdgePair {
    lo_edge: EdgeId,
    hi_edge: EdgeId,
    kind: PlanarEdgeKind,
}

enum PlanarEdgeKind {
    Line {
        lo_start: ocad_topo::VertexId,
        lo_end: ocad_topo::VertexId,
        hi_start: ocad_topo::VertexId,
        hi_end: ocad_topo::VertexId,
    },
    Circle {
        lo_vertex: ocad_topo::VertexId,
        hi_vertex: ocad_topo::VertexId,
        radial: Vector3<f64>,
        y_dir: Vector3<f64>,
        axis_dir: Vector3<f64>,
        center: Point3<f64>,
        radius: f64,
        outer_positive: bool,
    },
}

fn thicken_planar_face(
    body: &Body,
    face: FaceId,
    geometry: &FaceGeometry,
    plan_lo: &FacePlan,
    plan_hi: &FacePlan,
    thickness: f64,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    let Surface::Plane(source_plane) = &geometry.surface else {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(face),
            kind: "non-planar thickening",
        });
    };
    let (Surface::Plane(lo_plane), Surface::Plane(hi_plane)) =
        (&plan_lo.offset_surface, &plan_hi.offset_surface)
    else {
        return Err(OffsetError::InvalidResult {
            reason: "planar offset did not produce planes",
        });
    };
    let delta = hi_plane.origin() - lo_plane.origin();
    let delta_len = delta.norm();
    if !(delta_len.is_finite() && delta_len > tolerances.linear) {
        return Err(OffsetError::NoCavity { thickness });
    }
    let n_out = delta / delta_len;
    let d1 = (lo_plane.origin() - source_plane.origin()).dot(&n_out);
    let d2 = (hi_plane.origin() - source_plane.origin()).dot(&n_out);
    let (u_hint, _) = super::orthonormal_basis(&n_out);
    let loops = body
        .topo()
        .face_loops(face)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?
        .to_vec();
    if loops.is_empty() {
        return Err(OffsetError::InvalidInput {
            reason: "planar thicken face has no loops",
        });
    }
    // Normalize loop orientations so outer loops run counter-clockwise
    // around n_out and holes run clockwise.
    let mut normalized_loops: Vec<Vec<EdgeUse>> = Vec::with_capacity(loops.len());
    let mut outer_flags: Vec<bool> = Vec::with_capacity(loops.len());
    for (index, loop_) in loops.iter().enumerate() {
        let area = loop_area_around(
            body,
            loop_,
            source_plane.origin(),
            u_hint,
            n_out.cross(&u_hint),
        )?;
        let is_outer = geometry.outer.get(index).copied().unwrap_or(index == 0);
        outer_flags.push(is_outer);
        let desired_positive = is_outer;
        let current_positive = area > 0.0;
        let uses = if area.abs() <= tolerances.linear {
            return Err(OffsetError::InvalidResult {
                reason: "planar face loop has zero area",
            });
        } else if current_positive == desired_positive {
            loop_.uses.clone()
        } else {
            reverse_loop_uses(&loop_.uses)
        };
        normalized_loops.push(uses);
    }

    let mut builder = BodyBuilder::new();
    let mut vertex_lo: BTreeMap<ocad_topo::VertexId, ocad_topo::VertexId> = BTreeMap::new();
    let mut vertex_hi: BTreeMap<ocad_topo::VertexId, ocad_topo::VertexId> = BTreeMap::new();
    let mut new_edge_by_source: BTreeMap<EdgeId, PlanarEdgePair> = BTreeMap::new();
    let mut source_edges = BTreeSet::new();
    let mut edge_senses: BTreeMap<EdgeId, Sense> = BTreeMap::new();
    for uses in &normalized_loops {
        for use_ in uses {
            source_edges.insert(use_.edge);
            edge_senses.entry(use_.edge).or_insert(use_.sense);
        }
    }
    let mut use_flip: BTreeMap<EdgeId, bool> = BTreeMap::new();
    for &edge in &source_edges {
        let edge_geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        let start_source = body
            .topo()
            .edge_start(edge)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let end_source = body
            .topo()
            .edge_end(edge)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let map_vertex = |builder: &mut BodyBuilder,
                          map: &mut BTreeMap<ocad_topo::VertexId, ocad_topo::VertexId>,
                          vertex: ocad_topo::VertexId,
                          offset: f64|
         -> Result<ocad_topo::VertexId, OffsetError> {
            if let Some(&existing) = map.get(&vertex) {
                return Ok(existing);
            }
            let point = body
                .point(vertex)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Vertex(vertex),
                })?;
            let shifted = point + n_out * offset;
            let tol = body
                .vertex_tolerance(vertex)
                .unwrap_or(tolerances.linear)
                .max(tolerances.linear);
            let id = builder.add_vertex_with_tolerance(shifted, tol);
            map.insert(vertex, id);
            Ok(id)
        };
        let edge_tol = edge_geometry
            .tolerance
            .max(tolerances.linear)
            .max(geometry.tolerance)
            .max(plan_lo.tolerance)
            .max(plan_hi.tolerance);
        let edge_tolerances = Tolerances {
            linear: edge_tol,
            angular: tolerances.angular,
        };
        match &edge_geometry.curve {
            Curve3::Line(line) => {
                let lo_start = map_vertex(&mut builder, &mut vertex_lo, start_source, d1)?;
                let lo_end = map_vertex(&mut builder, &mut vertex_lo, end_source, d1)?;
                let hi_start = map_vertex(&mut builder, &mut vertex_hi, start_source, d2)?;
                let hi_end = map_vertex(&mut builder, &mut vertex_hi, end_source, d2)?;
                let lo_curve = Line3::try_new(line.origin() + n_out * d1, line.derivative())
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "thicken line edge is invalid",
                    })?;
                let hi_curve = Line3::try_new(line.origin() + n_out * d2, line.derivative())
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "thicken line edge is invalid",
                    })?;
                let lo_edge = builder
                    .add_edge(
                        Curve3::Line(lo_curve),
                        edge_geometry.range,
                        lo_start,
                        lo_end,
                        &edge_tolerances,
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "thicken bottom edge construction failed",
                    })?;
                let hi_edge = builder
                    .add_edge(
                        Curve3::Line(hi_curve),
                        edge_geometry.range,
                        hi_start,
                        hi_end,
                        &edge_tolerances,
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "thicken top edge construction failed",
                    })?;
                new_edge_by_source.insert(
                    edge,
                    PlanarEdgePair {
                        lo_edge,
                        hi_edge,
                        kind: PlanarEdgeKind::Line {
                            lo_start,
                            lo_end,
                            hi_start,
                            hi_end,
                        },
                    },
                );
            }
            Curve3::Circle(circle) => {
                if start_source != end_source {
                    return Err(OffsetError::UnsupportedGeometry {
                        entity: EntityRef::Edge(edge),
                        kind: "open circular boundary in planar thicken",
                    });
                }
                let vertex_point =
                    body.point(start_source)
                        .map_err(|_| OffsetError::MissingGeometry {
                            entity: EntityRef::Vertex(start_source),
                        })?;
                let radial = vertex_point - circle.center();
                let radial_len = radial.norm();
                if !(radial_len.is_finite() && radial_len > tolerances.linear) {
                    return Err(OffsetError::InvalidResult {
                        reason: "thicken circle radial is degenerate",
                    });
                }
                let radial = radial / radial_len;
                let circle_normal = circle.normal();
                let use_sense = edge_senses.get(&edge).copied().unwrap_or(Sense::Forward);
                let orientation = if circle_normal.dot(&n_out) >= 0.0 {
                    if use_sense.is_forward() { 1.0 } else { -1.0 }
                } else if use_sense.is_forward() {
                    -1.0
                } else {
                    1.0
                };
                let outer_positive = orientation > 0.0;
                let axis_dir = circle_normal * orientation;
                let y_dir = axis_dir.cross(&radial);
                let span = edge_geometry.range.1 - edge_geometry.range.0;
                let lo_vertex = map_vertex(&mut builder, &mut vertex_lo, start_source, d1)?;
                let hi_vertex = map_vertex(&mut builder, &mut vertex_hi, start_source, d2)?;
                let lo_circle =
                    Circle3::try_new(circle.center() + n_out * d1, radial, y_dir, circle.radius())
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "thicken circle edge is invalid",
                        })?;
                let hi_circle =
                    Circle3::try_new(circle.center() + n_out * d2, radial, y_dir, circle.radius())
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "thicken circle edge is invalid",
                        })?;
                if !outer_positive {
                    use_flip.insert(edge, true);
                }
                let range = (0.0, span);
                let lo_edge = builder
                    .add_edge(
                        Curve3::Circle(lo_circle),
                        range,
                        lo_vertex,
                        lo_vertex,
                        &edge_tolerances,
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "thicken bottom circle construction failed",
                    })?;
                let hi_edge = builder
                    .add_edge(
                        Curve3::Circle(hi_circle),
                        range,
                        hi_vertex,
                        hi_vertex,
                        &edge_tolerances,
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "thicken top circle construction failed",
                    })?;
                new_edge_by_source.insert(
                    edge,
                    PlanarEdgePair {
                        lo_edge,
                        hi_edge,
                        kind: PlanarEdgeKind::Circle {
                            lo_vertex,
                            hi_vertex,
                            radial,
                            y_dir,
                            axis_dir,
                            center: circle.center(),
                            radius: circle.radius(),
                            outer_positive,
                        },
                    },
                );
            }
            _ => {
                return Err(OffsetError::UnsupportedGeometry {
                    entity: EntityRef::Edge(edge),
                    kind: "curved boundary in planar thicken",
                });
            }
        }
    }
    // Vertical side edges shared between adjacent line side faces.
    let mut vertical_edges: BTreeMap<(ocad_topo::VertexId, ocad_topo::VertexId), EdgeId> =
        BTreeMap::new();
    let mut vertical_edge = |builder: &mut BodyBuilder,
                             lo: ocad_topo::VertexId,
                             hi: ocad_topo::VertexId,
                             edge_tol: f64|
     -> Result<EdgeId, OffsetError> {
        let key = (lo, hi);
        if let Some(&existing) = vertical_edges.get(&key) {
            return Ok(existing);
        }
        let p_lo = builder
            .peek()
            .point(lo)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "thicken vertical vertex missing",
            })?;
        let p_hi = builder
            .peek()
            .point(hi)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "thicken vertical vertex missing",
            })?;
        let vector = p_hi - p_lo;
        let length = vector.norm();
        if !(length.is_finite() && length > tolerances.linear) {
            return Err(OffsetError::NoCavity { thickness });
        }
        let line =
            Line3::try_new(p_lo, vector / length).map_err(|_| OffsetError::InvalidResult {
                reason: "thicken vertical edge is invalid",
            })?;
        let edge = builder
            .add_edge(
                Curve3::Line(line),
                (0.0, length),
                lo,
                hi,
                &Tolerances {
                    linear: edge_tol,
                    angular: tolerances.angular,
                },
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "thicken vertical edge construction failed",
            })?;
        vertical_edges.insert(key, edge);
        Ok(edge)
    };

    let mut side_faces: Vec<FaceId> = Vec::new();
    let mut pcurve_requests: Vec<(FaceId, EdgeId, Surface, f64)> = Vec::new();
    let face_tol = geometry
        .tolerance
        .max(plan_lo.tolerance)
        .max(plan_hi.tolerance)
        .max(tolerances.linear);
    // Build planar caps first.
    let hi_origin = hi_plane.origin();
    let hi_surface = Surface::Plane(plane_with_normal(hi_origin, n_out, u_hint)?);
    let adjusted_sense = |edge: EdgeId, sense: Sense| -> Sense {
        if use_flip.get(&edge).copied().unwrap_or(false) {
            sense.flipped()
        } else {
            sense
        }
    };
    let hi_loops: Vec<Loop> = normalized_loops
        .iter()
        .map(|uses| Loop {
            uses: uses
                .iter()
                .map(|use_| EdgeUse {
                    edge: new_edge_by_source[&use_.edge].hi_edge,
                    sense: adjusted_sense(use_.edge, use_.sense),
                })
                .collect(),
        })
        .collect();
    let hi_face = builder
        .add_face(
            hi_surface.clone(),
            true,
            hi_loops,
            &Tolerances {
                linear: face_tol,
                angular: tolerances.angular,
            },
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken top face construction failed",
        })?;
    builder
        .set_face_outer(hi_face, outer_flags.clone())
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken top face outer loops transfer failed",
        })?;
    let lo_origin = lo_plane.origin();
    let lo_surface = Surface::Plane(plane_with_normal(lo_origin, -n_out, u_hint)?);
    let lo_loops: Vec<Loop> = normalized_loops
        .iter()
        .map(|uses| {
            let reversed: Vec<EdgeUse> = reverse_loop_uses(uses)
                .into_iter()
                .map(|use_| EdgeUse {
                    edge: use_.edge,
                    sense: adjusted_sense(use_.edge, use_.sense),
                })
                .collect();
            Loop {
                uses: reversed
                    .into_iter()
                    .map(|use_| EdgeUse {
                        edge: new_edge_by_source[&use_.edge].lo_edge,
                        sense: use_.sense,
                    })
                    .collect(),
            }
        })
        .collect();
    let lo_face = builder
        .add_face(
            lo_surface.clone(),
            true,
            lo_loops,
            &Tolerances {
                linear: face_tol,
                angular: tolerances.angular,
            },
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken bottom face construction failed",
        })?;
    builder
        .set_face_outer(lo_face, outer_flags)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken bottom face outer loops transfer failed",
        })?;
    for pair in new_edge_by_source.values() {
        pcurve_requests.push((hi_face, pair.hi_edge, hi_surface.clone(), face_tol));
        pcurve_requests.push((lo_face, pair.lo_edge, lo_surface.clone(), face_tol));
    }
    // Side walls for each boundary edge use.
    for uses in &normalized_loops {
        for use_ in uses {
            let pair = new_edge_by_source
                .get(&use_.edge)
                .ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Edge(use_.edge),
                })?;
            match &pair.kind {
                PlanarEdgeKind::Line {
                    lo_start,
                    lo_end,
                    hi_start,
                    hi_end,
                } => {
                    let (start_lo, end_lo, start_hi, end_hi) = if use_.sense.is_forward() {
                        (*lo_start, *lo_end, *hi_start, *hi_end)
                    } else {
                        (*lo_end, *lo_start, *hi_end, *hi_start)
                    };
                    let side_end = vertical_edge(&mut builder, end_lo, end_hi, face_tol)?;
                    let side_start = vertical_edge(&mut builder, start_lo, start_hi, face_tol)?;
                    let loop_uses = vec![
                        EdgeUse {
                            edge: pair.lo_edge,
                            sense: use_.sense,
                        },
                        EdgeUse {
                            edge: side_end,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: pair.hi_edge,
                            sense: use_.sense.flipped(),
                        },
                        EdgeUse {
                            edge: side_start,
                            sense: Sense::Reversed,
                        },
                    ];
                    let p0 =
                        builder
                            .peek()
                            .point(start_lo)
                            .map_err(|_| OffsetError::InvalidResult {
                                reason: "thicken side vertex missing",
                            })?;
                    let p1 =
                        builder
                            .peek()
                            .point(end_lo)
                            .map_err(|_| OffsetError::InvalidResult {
                                reason: "thicken side vertex missing",
                            })?;
                    let p2 =
                        builder
                            .peek()
                            .point(end_hi)
                            .map_err(|_| OffsetError::InvalidResult {
                                reason: "thicken side vertex missing",
                            })?;
                    let p3 =
                        builder
                            .peek()
                            .point(start_hi)
                            .map_err(|_| OffsetError::InvalidResult {
                                reason: "thicken side vertex missing",
                            })?;
                    let normal = (p1 - p0).cross(&(p2 - p1));
                    let normal_len = normal.norm();
                    if !(normal_len.is_finite() && normal_len > tolerances.linear) {
                        return Err(OffsetError::InvalidResult {
                            reason: "thicken side face is degenerate",
                        });
                    }
                    let side_u = (p1 - p0).normalize();
                    let side_surface = Surface::Plane(
                        Plane::try_new(p0, side_u, (normal / normal_len).cross(&side_u)).map_err(
                            |_| OffsetError::InvalidResult {
                                reason: "thicken side plane is invalid",
                            },
                        )?,
                    );
                    let check = (p3 - p0).dot(&(normal / normal_len)).abs();
                    if check > face_tol {
                        return Err(OffsetError::InvalidResult {
                            reason: "thicken side face is not planar",
                        });
                    }
                    let side_face = builder
                        .add_face(
                            side_surface.clone(),
                            true,
                            vec![Loop { uses: loop_uses }],
                            &Tolerances {
                                linear: face_tol,
                                angular: tolerances.angular,
                            },
                        )
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "thicken side face construction failed",
                        })?;
                    let mut seen = BTreeSet::new();
                    for edge in [pair.lo_edge, pair.hi_edge, side_end, side_start] {
                        if seen.insert(edge) {
                            pcurve_requests.push((side_face, edge, side_surface.clone(), face_tol));
                        }
                    }
                    side_faces.push(side_face);
                }
                PlanarEdgeKind::Circle {
                    lo_vertex,
                    hi_vertex,
                    radial,
                    y_dir,
                    axis_dir,
                    center,
                    radius,
                    outer_positive,
                } => {
                    let lo_center = *center + n_out * d1;
                    let hi_center = *center + n_out * d2;
                    let v_hi_from_lo = (hi_center - lo_center).dot(axis_dir);
                    let (origin, low_is_lo, _v_high) = if v_hi_from_lo > 0.0 {
                        (lo_center, true, v_hi_from_lo)
                    } else {
                        (hi_center, false, -v_hi_from_lo)
                    };
                    let cylinder =
                        ocad_geom::Cylinder::try_new(origin, *axis_dir, *radial, *y_dir, *radius)
                            .map_err(|_| OffsetError::InvalidResult {
                            reason: "thicken side cylinder is invalid",
                        })?;
                    let low_point = builder
                        .peek()
                        .point(if low_is_lo { *lo_vertex } else { *hi_vertex })
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "thicken circle vertex missing",
                        })?;
                    let high_point = builder
                        .peek()
                        .point(if low_is_lo { *hi_vertex } else { *lo_vertex })
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "thicken circle vertex missing",
                        })?;
                    let seam_vector = high_point - low_point;
                    let seam_len = seam_vector.norm();
                    if !(seam_len.is_finite() && seam_len > tolerances.linear) {
                        return Err(OffsetError::NoCavity { thickness });
                    }
                    let seam_line =
                        Line3::try_new(low_point, seam_vector / seam_len).map_err(|_| {
                            OffsetError::InvalidResult {
                                reason: "thicken circle seam is invalid",
                            }
                        })?;
                    let seam_edge = builder
                        .add_edge(
                            Curve3::Line(seam_line),
                            (0.0, seam_len),
                            if low_is_lo { *lo_vertex } else { *hi_vertex },
                            if low_is_lo { *hi_vertex } else { *lo_vertex },
                            &Tolerances {
                                linear: face_tol,
                                angular: tolerances.angular,
                            },
                        )
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "thicken circle seam construction failed",
                        })?;
                    let (low_edge, high_edge) = if low_is_lo {
                        (pair.lo_edge, pair.hi_edge)
                    } else {
                        (pair.hi_edge, pair.lo_edge)
                    };
                    let loop_uses = if *outer_positive {
                        vec![
                            EdgeUse {
                                edge: high_edge,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: seam_edge,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: low_edge,
                                sense: Sense::Forward,
                            },
                            EdgeUse {
                                edge: seam_edge,
                                sense: Sense::Forward,
                            },
                        ]
                    } else {
                        vec![
                            EdgeUse {
                                edge: seam_edge,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: low_edge,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: seam_edge,
                                sense: Sense::Forward,
                            },
                            EdgeUse {
                                edge: high_edge,
                                sense: Sense::Forward,
                            },
                        ]
                    };
                    let side_surface = Surface::Cylinder(cylinder);
                    let side_face = builder
                        .add_face(
                            side_surface.clone(),
                            true,
                            vec![Loop { uses: loop_uses }],
                            &Tolerances {
                                linear: face_tol,
                                angular: tolerances.angular,
                            },
                        )
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "thicken circular side face construction failed",
                        })?;
                    let mut seen = BTreeSet::new();
                    for edge in [pair.lo_edge, pair.hi_edge, seam_edge] {
                        if seen.insert(edge) {
                            pcurve_requests.push((side_face, edge, side_surface.clone(), face_tol));
                        }
                    }
                    side_faces.push(side_face);
                }
            }
        }
    }
    for (face_id, edge, surface, tolerance) in pcurve_requests {
        let edge_geometry = builder
            .peek()
            .edge(edge)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?
            .clone();
        if let Some(image) = ocad_topoalgo::project_curve(
            &surface,
            &edge_geometry.curve,
            edge_geometry.range,
            tolerance,
        ) {
            builder
                .add_face_pcurve(face_id, edge, image.curve, edge_geometry.range)
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "thicken pcurve attachment failed",
                })?;
        }
    }
    let mut faces = vec![hi_face, lo_face];
    faces.extend(side_faces);
    let uses = faces
        .into_iter()
        .map(|face| FaceUse {
            face,
            sense: Sense::Forward,
        })
        .collect();
    let shell = builder
        .add_shell(
            uses,
            &Tolerances {
                linear: face_tol,
                angular: tolerances.angular,
            },
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken shell construction failed",
        })?;
    builder
        .add_solid(shell)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken solid construction failed",
        })?;
    let result = builder.build();
    super::validate_closed_result(&result, tolerances)?;
    Ok(result)
}

fn thicken_cylinder_face(
    body: &Body,
    face: FaceId,
    geometry: &FaceGeometry,
    plan_lo: &FacePlan,
    plan_hi: &FacePlan,
    thickness: f64,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    let Surface::Cylinder(_) = &geometry.surface else {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(face),
            kind: "non-cylindrical wall",
        });
    };
    let (Surface::Cylinder(cyl_a), Surface::Cylinder(cyl_b)) =
        (&plan_lo.offset_surface, &plan_hi.offset_surface)
    else {
        return Err(OffsetError::InvalidResult {
            reason: "cylinder offset changed surface kind",
        });
    };
    if cyl_a.radius() <= tolerances.linear || cyl_b.radius() <= tolerances.linear {
        return Err(OffsetError::NoCavity { thickness });
    }
    let (outer_cyl, inner_cyl) = if cyl_a.radius() >= cyl_b.radius() {
        (cyl_a, cyl_b)
    } else {
        (cyl_b, cyl_a)
    };
    let axis = outer_cyl.axis();
    let origin = outer_cyl.origin();
    let loops = body
        .topo()
        .face_loops(face)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
    let mut circle_edges = BTreeSet::new();
    for loop_ in loops {
        for use_ in &loop_.uses {
            let Ok(edge) = body.edge(use_.edge) else {
                continue;
            };
            if matches!(edge.curve, Curve3::Circle(_)) && !edge.degenerated {
                circle_edges.insert(use_.edge);
            }
        }
    }
    if circle_edges.len() != 2 {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(face),
            kind: "partial cylinder wall thicken",
        });
    }
    let mut levels: Vec<f64> = Vec::new();
    for &edge in &circle_edges {
        let edge_geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        let Curve3::Circle(circle) = &edge_geometry.curve else {
            return Err(OffsetError::InvalidResult {
                reason: "cylinder boundary changed kind",
            });
        };
        let center = circle.center();
        levels.push((center - origin).dot(&axis));
    }
    let v_lo = levels.iter().copied().fold(f64::INFINITY, f64::min);
    let v_hi = levels.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if !(v_lo.is_finite() && v_hi.is_finite() && v_hi - v_lo > tolerances.linear) {
        return Err(OffsetError::NoCavity { thickness });
    }
    let center_lo = origin + axis * v_lo;
    let center_hi = origin + axis * v_hi;
    // Canonical radial directions for the outer and inner cylinders.
    let x_out = outer_cyl.x_dir();
    let mut y_out = outer_cyl.y_dir();
    if x_out.cross(&y_out).dot(&axis) < 0.0 {
        y_out = -y_out;
    }
    let outer_surface =
        ocad_geom::Cylinder::try_new(center_lo, axis, x_out, y_out, outer_cyl.radius()).map_err(
            |_| OffsetError::InvalidResult {
                reason: "thicken outer cylinder is invalid",
            },
        )?;
    // The inner wall points outward from the material into the bore.
    let x_in = x_out;
    let y_in = -y_out;
    let inner_surface =
        ocad_geom::Cylinder::try_new(center_hi, -axis, x_in, y_in, inner_cyl.radius()).map_err(
            |_| OffsetError::InvalidResult {
                reason: "thicken inner cylinder is invalid",
            },
        )?;
    let mut builder = BodyBuilder::new();
    let face_tol = geometry
        .tolerance
        .max(plan_lo.tolerance)
        .max(plan_hi.tolerance)
        .max(tolerances.linear);
    let tols = Tolerances {
        linear: face_tol,
        angular: tolerances.angular,
    };
    let add_circle = |builder: &mut BodyBuilder,
                      center: Point3<f64>,
                      x_dir: Vector3<f64>,
                      y_dir: Vector3<f64>,
                      radius: f64|
     -> Result<(ocad_topo::VertexId, EdgeId), OffsetError> {
        let circle = Circle3::try_new(center, x_dir, y_dir, radius).map_err(|_| {
            OffsetError::InvalidResult {
                reason: "thicken cylinder circle is invalid",
            }
        })?;
        let point = circle.point(0.0);
        let vertex = builder.add_vertex_with_tolerance(point, face_tol);
        let edge = builder
            .add_edge(
                Curve3::Circle(circle),
                (0.0, std::f64::consts::TAU),
                vertex,
                vertex,
                &tols,
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "thicken cylinder circle construction failed",
            })?;
        Ok((vertex, edge))
    };
    let (outer_lo_v, outer_lo_e) =
        add_circle(&mut builder, center_lo, x_out, y_out, outer_cyl.radius())?;
    let (outer_hi_v, outer_hi_e) =
        add_circle(&mut builder, center_hi, x_out, y_out, outer_cyl.radius())?;
    let (inner_lo_v, inner_lo_e) =
        add_circle(&mut builder, center_lo, x_in, y_in, inner_cyl.radius())?;
    let (inner_hi_v, inner_hi_e) =
        add_circle(&mut builder, center_hi, x_in, y_in, inner_cyl.radius())?;
    let make_seam = |builder: &mut BodyBuilder,
                     start: ocad_topo::VertexId,
                     end: ocad_topo::VertexId,
                     p_start: Point3<f64>,
                     p_end: Point3<f64>|
     -> Result<EdgeId, OffsetError> {
        let vector = p_end - p_start;
        let len = vector.norm();
        if !(len.is_finite() && len > tolerances.linear) {
            return Err(OffsetError::NoCavity { thickness });
        }
        let line =
            Line3::try_new(p_start, vector / len).map_err(|_| OffsetError::InvalidResult {
                reason: "thicken cylinder seam is invalid",
            })?;
        builder
            .add_edge(Curve3::Line(line), (0.0, len), start, end, &tols)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "thicken cylinder seam construction failed",
            })
    };
    let outer_low_p = builder
        .peek()
        .point(outer_lo_v)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken cylinder vertex missing",
        })?;
    let outer_high_p =
        builder
            .peek()
            .point(outer_hi_v)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "thicken cylinder vertex missing",
            })?;
    let inner_low_p = builder
        .peek()
        .point(inner_lo_v)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken cylinder vertex missing",
        })?;
    let inner_high_p =
        builder
            .peek()
            .point(inner_hi_v)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "thicken cylinder vertex missing",
            })?;
    let outer_seam = make_seam(
        &mut builder,
        outer_lo_v,
        outer_hi_v,
        outer_low_p,
        outer_high_p,
    )?;
    let inner_seam = make_seam(
        &mut builder,
        inner_hi_v,
        inner_lo_v,
        inner_high_p,
        inner_low_p,
    )?;
    let outer_cyl_surface = Surface::Cylinder(outer_surface);
    let outer_face = builder
        .add_face(
            outer_cyl_surface.clone(),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: outer_hi_e,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: outer_seam,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: outer_lo_e,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: outer_seam,
                        sense: Sense::Forward,
                    },
                ],
            }],
            &tols,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken outer cylinder face construction failed",
        })?;
    let inner_cyl_surface = Surface::Cylinder(inner_surface);
    // inner origin is center_hi with axis -axis, so v=0 is the hi circle and
    // v=height is the lo circle.
    let inner_face = builder
        .add_face(
            inner_cyl_surface.clone(),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: inner_seam,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: inner_hi_e,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: inner_seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: inner_lo_e,
                        sense: Sense::Forward,
                    },
                ],
            }],
            &tols,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken inner cylinder face construction failed",
        })?;
    let top_plane_surface = Surface::Plane(plane_with_normal(center_hi, axis, x_out)?);
    let top_face = builder
        .add_face(
            top_plane_surface.clone(),
            true,
            vec![
                Loop {
                    uses: vec![EdgeUse {
                        edge: outer_hi_e,
                        sense: Sense::Forward,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: inner_hi_e,
                        sense: Sense::Forward,
                    }],
                },
            ],
            &tols,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken top annulus construction failed",
        })?;
    let bottom_plane_surface = Surface::Plane(plane_with_normal(center_lo, -axis, x_out)?);
    let bottom_face = builder
        .add_face(
            bottom_plane_surface.clone(),
            true,
            vec![
                Loop {
                    uses: vec![EdgeUse {
                        edge: outer_lo_e,
                        sense: Sense::Reversed,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: inner_lo_e,
                        sense: Sense::Reversed,
                    }],
                },
            ],
            &tols,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken bottom annulus construction failed",
        })?;
    let requests = [
        (
            outer_face,
            outer_cyl_surface.clone(),
            vec![outer_lo_e, outer_hi_e, outer_seam],
        ),
        (
            inner_face,
            inner_cyl_surface.clone(),
            vec![inner_lo_e, inner_hi_e, inner_seam],
        ),
        (
            top_face,
            top_plane_surface.clone(),
            vec![outer_hi_e, inner_hi_e],
        ),
        (
            bottom_face,
            bottom_plane_surface.clone(),
            vec![outer_lo_e, inner_lo_e],
        ),
    ];
    for (face_id, surface, edges) in requests {
        for edge in edges {
            let edge_geometry = builder
                .peek()
                .edge(edge)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Edge(edge),
                })?
                .clone();
            if let Some(image) = ocad_topoalgo::project_curve(
                &surface,
                &edge_geometry.curve,
                edge_geometry.range,
                face_tol,
            ) {
                builder
                    .add_face_pcurve(face_id, edge, image.curve, edge_geometry.range)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "thicken cylinder pcurve attachment failed",
                    })?;
            }
        }
    }
    let shell = builder
        .add_shell(
            vec![
                FaceUse {
                    face: outer_face,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: inner_face,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: top_face,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: bottom_face,
                    sense: Sense::Forward,
                },
            ],
            &tols,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken cylinder shell construction failed",
        })?;
    builder
        .add_solid(shell)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken cylinder solid construction failed",
        })?;
    let result = builder.build();
    super::validate_closed_result(&result, tolerances)?;
    Ok(result)
}

fn thicken_closed_face(
    body: &Body,
    face: FaceId,
    geometry: &FaceGeometry,
    plan_lo: &FacePlan,
    plan_hi: &FacePlan,
    thickness: f64,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    let (outer_surface, inner_surface) = match (
        &geometry.surface,
        &plan_lo.offset_surface,
        &plan_hi.offset_surface,
    ) {
        (Surface::Sphere(_), Surface::Sphere(a), Surface::Sphere(b)) => {
            if a.radius() <= tolerances.linear || b.radius() <= tolerances.linear {
                return Err(OffsetError::NoCavity { thickness });
            }
            if a.radius() >= b.radius() {
                (
                    plan_lo.offset_surface.clone(),
                    plan_hi.offset_surface.clone(),
                )
            } else {
                (
                    plan_hi.offset_surface.clone(),
                    plan_lo.offset_surface.clone(),
                )
            }
        }
        (Surface::Torus(_), Surface::Torus(a), Surface::Torus(b)) => {
            if a.minor_radius() <= tolerances.linear || b.minor_radius() <= tolerances.linear {
                return Err(OffsetError::NoCavity { thickness });
            }
            if a.minor_radius() >= a.major_radius() || b.minor_radius() >= b.major_radius() {
                return Err(OffsetError::NoCavity { thickness });
            }
            if a.minor_radius() >= b.minor_radius() {
                (
                    plan_lo.offset_surface.clone(),
                    plan_hi.offset_surface.clone(),
                )
            } else {
                (
                    plan_hi.offset_surface.clone(),
                    plan_lo.offset_surface.clone(),
                )
            }
        }
        _ => {
            return Err(OffsetError::InvalidResult {
                reason: "closed thicken surface changed kind",
            });
        }
    };
    let face_tol = geometry
        .tolerance
        .max(plan_lo.tolerance)
        .max(plan_hi.tolerance)
        .max(tolerances.linear);
    let mut builder = BodyBuilder::new();
    let outer_face = map_single_face_to_surface(
        &mut builder,
        body,
        face,
        geometry,
        &outer_surface,
        false,
        face_tol,
        tolerances,
    )?;
    let inner_face = map_single_face_to_surface(
        &mut builder,
        body,
        face,
        geometry,
        &inner_surface,
        true,
        face_tol,
        tolerances,
    )?;
    let shell_tol = Tolerances {
        linear: face_tol,
        angular: tolerances.angular,
    };
    let outer_shell = builder
        .add_shell(
            vec![FaceUse {
                face: outer_face,
                sense: Sense::Forward,
            }],
            &shell_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken outer shell construction failed",
        })?;
    let void_shell = builder
        .add_shell(
            vec![FaceUse {
                face: inner_face,
                sense: Sense::Forward,
            }],
            &shell_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken void shell construction failed",
        })?;
    builder
        .add_solid_with_voids(outer_shell, vec![void_shell])
        .map_err(|_| OffsetError::InvalidResult {
            reason: "thicken voided solid construction failed",
        })?;
    let result = builder.build();
    super::validate_closed_result(&result, tolerances)?;
    Ok(result)
}

#[allow(clippy::too_many_arguments)]
fn map_single_face_to_surface(
    builder: &mut BodyBuilder,
    body: &Body,
    face: FaceId,
    geometry: &FaceGeometry,
    new_surface: &Surface,
    reverse_sense: bool,
    face_tol: f64,
    tolerances: &Tolerances,
) -> Result<FaceId, OffsetError> {
    let source_surface = &geometry.surface;
    let map_point = |point: Point3<f64>| -> Result<Point3<f64>, OffsetError> {
        match (source_surface, new_surface) {
            (Surface::Sphere(old), Surface::Sphere(new)) => {
                let vector = point - old.center();
                let len = vector.norm();
                if !(len.is_finite() && len > tolerances.linear) {
                    return Err(OffsetError::InvalidResult {
                        reason: "sphere vertex map is degenerate",
                    });
                }
                Ok(new.center() + vector * (new.radius() / len))
            }
            (Surface::Torus(old), Surface::Torus(new)) => {
                let vector = point - old.center();
                let axial = vector.dot(&new.z_dir());
                let planar = vector - new.z_dir() * axial;
                let ring_len = planar.norm();
                if !(ring_len.is_finite() && ring_len > tolerances.linear) {
                    return Err(OffsetError::InvalidResult {
                        reason: "torus vertex map is degenerate",
                    });
                }
                let radial_unit = planar / ring_len;
                let old_r = old.minor_radius();
                let cos_v = ((ring_len - old.major_radius()) / old_r).clamp(-1.0, 1.0);
                let sin_v = (axial / old_r).clamp(-1.0, 1.0);
                let new_r = new.minor_radius();
                let ring = new.major_radius() + new_r * cos_v;
                Ok(new.center() + radial_unit * ring + new.z_dir() * (new_r * sin_v))
            }
            _ => Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Face(face),
                kind: "closed face vertex map",
            }),
        }
    };
    let mut vertices: BTreeMap<ocad_topo::VertexId, ocad_topo::VertexId> = BTreeMap::new();
    for loop_ in body
        .topo()
        .face_loops(face)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?
    {
        for use_ in &loop_.uses {
            for vertex in [
                body.topo().edge_start(use_.edge),
                body.topo().edge_end(use_.edge),
            ]
            .into_iter()
            .flatten()
            {
                if vertices.contains_key(&vertex) {
                    continue;
                }
                let point = body
                    .point(vertex)
                    .map_err(|_| OffsetError::MissingGeometry {
                        entity: EntityRef::Vertex(vertex),
                    })?;
                let mapped = map_point(point)?;
                let tol = body
                    .vertex_tolerance(vertex)
                    .unwrap_or(tolerances.linear)
                    .max(tolerances.linear);
                vertices.insert(vertex, builder.add_vertex_with_tolerance(mapped, tol));
            }
        }
    }
    let mut edges: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    let loops = body
        .topo()
        .face_loops(face)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
    for loop_ in loops {
        for use_ in &loop_.uses {
            if edges.contains_key(&use_.edge) {
                continue;
            }
            let edge_geometry = body
                .edge(use_.edge)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Edge(use_.edge),
                })?;
            let start = body
                .topo()
                .edge_start(use_.edge)
                .ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Edge(use_.edge),
                })?;
            let end = body
                .topo()
                .edge_end(use_.edge)
                .ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Edge(use_.edge),
                })?;
            let new_start = *vertices.get(&start).ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(start),
            })?;
            let new_end = *vertices.get(&end).ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(end),
            })?;
            let edge_tol = edge_geometry.tolerance.max(face_tol).max(tolerances.linear);
            let edge_tolerances = Tolerances {
                linear: edge_tol,
                angular: tolerances.angular,
            };
            let new_edge = if edge_geometry.degenerated {
                builder
                    .add_degenerated_edge(new_start, &edge_tolerances)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "closed thicken degenerate edge failed",
                    })?
            } else {
                let Curve3::Circle(circle) = &edge_geometry.curve else {
                    return Err(OffsetError::UnsupportedGeometry {
                        entity: EntityRef::Edge(use_.edge),
                        kind: "closed face boundary curve",
                    });
                };
                let new_circle = match (source_surface, new_surface) {
                    (Surface::Sphere(old), Surface::Sphere(new)) => {
                        Circle3::try_new(old.center(), circle.x_dir(), circle.y_dir(), new.radius())
                    }
                    (Surface::Torus(old), Surface::Torus(new)) => {
                        let offset = (circle.center() - old.center()).norm();
                        let radius = if offset <= tolerances.linear.max(1.0e-9) {
                            new.major_radius() + new.minor_radius()
                        } else {
                            new.minor_radius()
                        };
                        Circle3::try_new(circle.center(), circle.x_dir(), circle.y_dir(), radius)
                    }
                    _ => {
                        return Err(OffsetError::UnsupportedGeometry {
                            entity: EntityRef::Edge(use_.edge),
                            kind: "closed face boundary circle map",
                        });
                    }
                }
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "closed thicken circle is invalid",
                })?;
                builder
                    .add_edge(
                        Curve3::Circle(new_circle),
                        edge_geometry.range,
                        new_start,
                        new_end,
                        &edge_tolerances,
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "closed thicken circle construction failed",
                    })?
            };
            edges.insert(use_.edge, new_edge);
        }
    }
    let mut new_loops: Vec<Loop> = Vec::with_capacity(loops.len());
    for loop_ in loops {
        let mut uses = Vec::with_capacity(loop_.uses.len());
        for use_ in &loop_.uses {
            let edge = *edges.get(&use_.edge).ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(use_.edge),
            })?;
            uses.push(EdgeUse {
                edge,
                sense: use_.sense,
            });
        }
        new_loops.push(Loop { uses });
    }
    let new_face = builder
        .add_face(
            new_surface.clone(),
            geometry.sense ^ reverse_sense,
            new_loops,
            &Tolerances {
                linear: face_tol,
                angular: tolerances.angular,
            },
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "closed thicken face construction failed",
        })?;
    if let Some((u1, u2, v1, v2)) = geometry.window {
        builder
            .set_face_window(new_face, Some((u1, u2, v1, v2)))
            .map_err(|_| OffsetError::InvalidResult {
                reason: "closed thicken window transfer failed",
            })?;
    }
    builder
        .set_face_outer(new_face, geometry.outer.clone())
        .map_err(|_| OffsetError::InvalidResult {
            reason: "closed thicken outer-loop transfer failed",
        })?;
    for pcurve in &geometry.pcurves {
        let Some(&new_edge) = edges.get(&pcurve.edge) else {
            continue;
        };
        builder
            .add_face_pcurve_with_sense(
                new_face,
                new_edge,
                pcurve.curve.clone(),
                pcurve.range,
                pcurve.sense,
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "closed thicken pcurve transfer failed",
            })?;
    }
    Ok(new_face)
}

/// Hollows a closed solid to a wall of `thickness`.
///
/// Faces in `open_faces` stay in place and open the cavity to the outside;
/// with no open faces the result keeps a closed cavity. `options.per_face`
/// overrides the wall thickness on individual faces.
pub fn shell(
    body: &Body,
    open_faces: &[FaceId],
    thickness: f64,
    options: &ShellOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    if !thickness.is_finite() || thickness <= tolerances.linear {
        return Err(OffsetError::InvalidInput {
            reason: "shell thickness must be finite and positive",
        });
    }
    let solid = body
        .solid(SolidId(0))
        .map_err(|_| OffsetError::InvalidInput {
            reason: "shell expects a closed solid body",
        })?;
    if body.topo().len_solids() != 1 || !solid.voids.is_empty() {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Solid(SolidId(0)),
            kind: "multiple solids or voids in shell",
        });
    }
    let shell_faces = body
        .topo()
        .shell_faces(solid.shell)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Shell(solid.shell),
        })?;
    let face_set: BTreeSet<FaceId> = shell_faces.iter().map(|use_| use_.face).collect();
    let mut opened = BTreeSet::new();
    for &face in open_faces {
        if !face_set.contains(&face) {
            return Err(OffsetError::InvalidInput {
                reason: "open face is not on the outer shell",
            });
        }
        opened.insert(face);
    }
    for (&face, &value) in &options.per_face {
        if !face_set.contains(&face) {
            return Err(OffsetError::InvalidInput {
                reason: "per-face thickness names an unknown face",
            });
        }
        if opened.contains(&face) {
            return Err(OffsetError::InvalidInput {
                reason: "per-face thickness cannot name an open face",
            });
        }
        if !value.is_finite() || value <= tolerances.linear {
            return Err(OffsetError::InvalidInput {
                reason: "per-face thickness must be finite and positive",
            });
        }
    }
    let result = shell_operation(body, &face_set, &opened, thickness, options, tolerances);
    match result {
        Err(OffsetError::NoCavity { .. })
            if options.nothing_hollowed == NothingHollowed::ReturnUnchanged =>
        {
            Ok(body.clone())
        }
        other => other,
    }
}

fn shell_operation(
    body: &Body,
    face_set: &BTreeSet<FaceId>,
    open_faces: &BTreeSet<FaceId>,
    thickness: f64,
    options: &ShellOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    let mut face_thickness: BTreeMap<FaceId, f64> = BTreeMap::new();
    for &face in face_set {
        let value = if let Some(&override_thickness) = options.per_face.get(&face) {
            override_thickness
        } else {
            thickness
        };
        face_thickness.insert(face, value);
    }
    if let ([open], false, true) = (
        &open_faces.iter().copied().collect::<Vec<_>>()[..],
        options.outward,
        options.per_face.is_empty(),
    ) {
        if let Some(result) = fast_path::attempt(PathId::OpenPrismShell, || {
            super::prism_shell::open_prism_shell(body, *open, thickness, tolerances)
        }) {
            return Ok(result);
        }
    }
    let outward_sign = if options.outward { 1.0 } else { -1.0 };
    let offset_options = OffsetOptions {
        join: OffsetJoin::Sharp,
        certify: false,
    };
    if options.join == OffsetJoin::Round {
        if !options.per_face.is_empty() {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Face(FaceId(0)),
                kind: "round shell with per-face thickness",
            });
        }
        let round_options = OffsetOptions {
            join: OffsetJoin::Round,
            certify: false,
        };
        let original_volume =
            ocad_topoalgo::solid_volume(body, SolidId(0), tolerances).map_err(|_| {
                OffsetError::InvalidResult {
                    reason: "shell input volume could not be measured",
                }
            })?;
        if open_faces.is_empty() {
            let (outer, cavity, result_volume) = if options.outward {
                let outer = super::offset_solid(body, thickness, &round_options, tolerances)?;
                let outer_volume = ocad_topoalgo::solid_volume(&outer, SolidId(0), tolerances)
                    .map_err(|_| OffsetError::NoCavity { thickness })?;
                (outer, body.clone(), outer_volume - original_volume)
            } else {
                // A solid of revolution shrinks in closed form; any other
                // by the general offset.
                let revolved = fast_path::attempt(PathId::RevolvedCavity, || {
                    super::revolved::grown_revolved(body, -thickness, tolerances)
                });
                let inner = match revolved {
                    Some((inner, _)) => Ok(inner),
                    None => super::offset_solid(body, -thickness, &round_options, tolerances),
                }
                .map_err(|error| match error {
                    OffsetError::NoMaterial { .. }
                    | OffsetError::Collapsed { .. }
                    | OffsetError::Folded { .. } => OffsetError::NoCavity { thickness },
                    other => other,
                })?;
                let inner_volume = ocad_topoalgo::solid_volume(&inner, SolidId(0), tolerances)
                    .map_err(|_| OffsetError::NoCavity { thickness })?;
                (body.clone(), inner, original_volume - inner_volume)
            };
            if !(result_volume.is_finite() && result_volume > tolerances.linear) {
                return Err(OffsetError::NoCavity { thickness });
            }
            let result = combine_solid_with_void(&outer, &cavity, tolerances)?;
            let measured =
                ocad_topoalgo::solid_volume(&result, SolidId(0), tolerances).map_err(|_| {
                    OffsetError::InvalidResult {
                        reason: "round shell result volume could not be measured",
                    }
                })?;
            if !(measured.is_finite() && measured > tolerances.linear) {
                return Err(OffsetError::NoCavity { thickness });
            }
            return Ok(result);
        }
        if options.outward {
            let mut open_planes = Vec::with_capacity(open_faces.len());
            for &face in open_faces {
                let geometry = body.face(face).map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Face(face),
                })?;
                let Surface::Plane(plane) = &geometry.surface else {
                    return Err(OffsetError::UnsupportedGeometry {
                        entity: EntityRef::Face(face),
                        kind: "round outward shell opening face is not planar",
                    });
                };
                let normal = body.face_outward_normal(face, plane.normal());
                let length = normal.norm();
                if !(length.is_finite() && length > tolerances.linear) {
                    return Err(OffsetError::InvalidResult {
                        reason: "round shell opening normal is degenerate",
                    });
                }
                open_planes.push((plane.origin(), normal / length));
            }
            let bbox_diagonal = body_bbox_diagonal(body);
            let extension = bbox_diagonal.max(thickness * 4.0) + thickness * 2.0;
            let mut outer_map = BTreeMap::new();
            let mut cavity_map = BTreeMap::new();
            for (&face, &value) in &face_thickness {
                if open_faces.contains(&face) {
                    outer_map.insert(face, 0.0);
                    cavity_map.insert(face, extension);
                } else {
                    outer_map.insert(face, value);
                    cavity_map.insert(face, 0.0);
                }
            }
            let shell = if let Some(direct) = try_open_cylinder_shell(
                body,
                &face_thickness,
                open_faces,
                thickness,
                true,
                tolerances,
            )?
            .or(try_open_cone_shell(
                body,
                &face_thickness,
                open_faces,
                thickness,
                true,
                tolerances,
            )?) {
                direct
            } else {
                let sharp_outer =
                    build_solid_with_displacements(body, &outer_map, &offset_options, tolerances)
                        .map_err(|error| map_shell_tool_error(error, thickness))?;
                let cavity =
                    build_solid_with_displacements(body, &cavity_map, &offset_options, tolerances)
                        .map_err(|error| map_shell_tool_error(error, thickness))?;
                finish_open_shell_cut(&sharp_outer, &cavity, thickness, tolerances)?
            };
            let mut fillet_edges = Vec::new();
            for edge in convex_edges(&shell, tolerances)? {
                let geometry = shell.edge(edge).map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Edge(edge),
                })?;
                let mid = 0.5 * (geometry.range.0 + geometry.range.1);
                let point =
                    geometry
                        .curve
                        .point(mid)
                        .map_err(|_| OffsetError::MissingGeometry {
                            entity: EntityRef::Edge(edge),
                        })?;
                if open_planes.iter().any(|(origin, normal)| {
                    (point - origin).dot(normal).abs() <= tolerances.linear * 16.0
                }) {
                    continue;
                }
                fillet_edges.push(edge);
            }
            if fillet_edges.is_empty() {
                return Ok(shell);
            }
            let rounded = crate::blend::fillet(&shell, &fillet_edges, thickness, tolerances)
                .map_err(map_blend_error)?;
            super::validate_closed_result(&rounded, tolerances)?;
            return Ok(rounded);
        }
        if has_concave_edge(body, tolerances)? {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Face(FaceId(0)),
                kind: "round inward shell with concave edges",
            });
        }
    }
    if open_faces.is_empty() {
        let mut displacements = BTreeMap::new();
        for (&face, &value) in &face_thickness {
            displacements.insert(face, outward_sign * value);
        }
        let collapses = inward_rounding_collapses(
            body,
            &face_thickness,
            open_faces,
            &offset_options,
            tolerances,
        )?;
        let envelope = if collapses {
            planar_envelope_inner_tool(body, &face_thickness, open_faces, thickness, tolerances)?
        } else {
            None
        };
        let tool = if let Some(envelope) = envelope {
            envelope
        } else {
            match build_solid_with_displacements(body, &displacements, &offset_options, tolerances)
            {
                Ok(tool) => tool,
                Err(error) => {
                    if let Some(fallback) = planar_envelope_inner_tool(
                        body,
                        &face_thickness,
                        open_faces,
                        thickness,
                        tolerances,
                    )? {
                        fallback
                    } else {
                        return Err(map_shell_tool_error(error, thickness));
                    }
                }
            }
        };
        let outer_volume =
            solid_volume(body, SolidId(0), tolerances).map_err(|_| OffsetError::InvalidResult {
                reason: "shell input volume could not be measured",
            })?;
        let tool_volume = solid_volume(&tool, SolidId(0), tolerances)
            .map_err(|_| OffsetError::NoCavity { thickness })?;
        if !tool_volume.is_finite() || tool_volume <= tolerances.linear {
            return Err(OffsetError::NoCavity { thickness });
        }
        let (outer, cavity, result_volume) = if options.outward {
            (&tool, body, tool_volume - outer_volume)
        } else {
            (body, &tool, outer_volume - tool_volume)
        };
        if !result_volume.is_finite() || result_volume <= tolerances.linear {
            return Err(OffsetError::NoCavity { thickness });
        }
        let result = combine_solid_with_void(outer, cavity, tolerances)?;
        let measured = solid_volume(&result, SolidId(0), tolerances).map_err(|_| {
            OffsetError::InvalidResult {
                reason: "shell result volume could not be measured",
            }
        })?;
        if !measured.is_finite() || measured <= tolerances.linear {
            return Err(OffsetError::NoCavity { thickness });
        }
        return Ok(result);
    }

    let bbox_diagonal = body_bbox_diagonal(body);
    let extension = bbox_diagonal.max(thickness * 4.0) + thickness * 2.0;
    if options.outward {
        if let Some(result) = try_open_cylinder_shell(
            body,
            &face_thickness,
            open_faces,
            thickness,
            true,
            tolerances,
        )?
        .or(try_open_cone_shell(
            body,
            &face_thickness,
            open_faces,
            thickness,
            true,
            tolerances,
        )?) {
            return Ok(result);
        }
        let mut outer_map = BTreeMap::new();
        let mut cavity_map = BTreeMap::new();
        for (&face, &value) in &face_thickness {
            if open_faces.contains(&face) {
                outer_map.insert(face, 0.0);
                cavity_map.insert(face, extension);
            } else {
                outer_map.insert(face, value);
                cavity_map.insert(face, 0.0);
            }
        }
        let outer = build_solid_with_displacements(body, &outer_map, &offset_options, tolerances)
            .map_err(|error| map_shell_tool_error(error, thickness))?;
        let cavity = build_solid_with_displacements(body, &cavity_map, &offset_options, tolerances)
            .map_err(|error| map_shell_tool_error(error, thickness))?;
        finish_open_shell_cut(&outer, &cavity, thickness, tolerances)
    } else {
        if let Some(result) = try_open_cylinder_shell(
            body,
            &face_thickness,
            open_faces,
            thickness,
            false,
            tolerances,
        )?
        .or(try_open_cone_shell(
            body,
            &face_thickness,
            open_faces,
            thickness,
            false,
            tolerances,
        )?) {
            return Ok(result);
        }
        let mut tool_map = BTreeMap::new();
        for (&face, &value) in &face_thickness {
            if open_faces.contains(&face) {
                tool_map.insert(face, extension);
            } else {
                tool_map.insert(face, -value);
            }
        }
        let collapses = inward_rounding_collapses(
            body,
            &face_thickness,
            open_faces,
            &offset_options,
            tolerances,
        )?;
        let envelope = if collapses {
            planar_envelope_inner_tool(body, &face_thickness, open_faces, thickness, tolerances)?
        } else {
            None
        };
        let tool = if let Some(envelope) = envelope {
            envelope
        } else {
            match build_solid_with_displacements(body, &tool_map, &offset_options, tolerances) {
                Ok(tool) => tool,
                Err(error) => {
                    if let Some(fallback) = planar_envelope_inner_tool(
                        body,
                        &face_thickness,
                        open_faces,
                        thickness,
                        tolerances,
                    )? {
                        fallback
                    } else {
                        return Err(map_shell_tool_error(error, thickness));
                    }
                }
            }
        };
        finish_open_shell_cut(body, &tool, thickness, tolerances)
    }
}

/// Direct open-tube shell for a coaxial cylinder with both caps open:
/// outer/inner walls and the two end rim annuli, all analytic.
#[allow(clippy::too_many_arguments)]
fn try_open_cylinder_tube(
    body: &Body,
    face_thickness: &BTreeMap<FaceId, f64>,
    open_faces: &BTreeSet<FaceId>,
    thickness: f64,
    outward: bool,
    tolerances: &Tolerances,
) -> Result<Option<Body>, OffsetError> {
    if open_faces.len() != 2 {
        return Ok(None);
    }
    let mut side_face = None;
    let mut plane_faces = Vec::new();
    for index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(index);
        let geometry = body.face(face).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
        match &geometry.surface {
            Surface::Cylinder(cylinder) => {
                if side_face.is_some() {
                    return Ok(None);
                }
                side_face = Some((face, cylinder.clone(), geometry.clone()));
            }
            Surface::Plane(_) => plane_faces.push(face),
            _ => return Ok(None),
        }
    }
    let Some((side_face, source_cylinder, _)) = side_face else {
        return Ok(None);
    };
    if plane_faces.len() != 2
        || !open_faces.contains(&plane_faces[0])
        || !open_faces.contains(&plane_faces[1])
    {
        return Ok(None);
    }
    let loops = body
        .topo()
        .face_loops(side_face)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Face(side_face),
        })?;
    let mut circle_edges = BTreeSet::new();
    for loop_ in loops {
        for use_ in &loop_.uses {
            let Ok(edge) = body.edge(use_.edge) else {
                continue;
            };
            if matches!(edge.curve, Curve3::Circle(_)) && !edge.degenerated {
                circle_edges.insert(use_.edge);
            }
        }
    }
    if circle_edges.len() != 2 {
        return Ok(None);
    }
    let axis = source_cylinder.axis();
    let origin = source_cylinder.origin();
    let mut levels = Vec::new();
    for &edge in &circle_edges {
        let edge_geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        let Curve3::Circle(circle) = &edge_geometry.curve else {
            return Ok(None);
        };
        levels.push((circle.center() - origin).dot(&axis));
    }
    let v_bottom = levels.iter().copied().fold(f64::INFINITY, f64::min);
    let v_top = levels.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if !(v_bottom.is_finite() && v_top.is_finite() && v_top - v_bottom > tolerances.linear) {
        return Ok(None);
    }
    let source_radius = source_cylinder.radius();
    let t_side = *face_thickness.get(&side_face).unwrap_or(&thickness);
    let (radius_outer, radius_inner) = if outward {
        (source_radius + t_side, source_radius)
    } else {
        (source_radius, source_radius - t_side)
    };
    if !(radius_inner.is_finite() && radius_inner > tolerances.linear) {
        return Err(OffsetError::NoCavity { thickness });
    }
    let x_out = source_cylinder.x_dir();
    let mut y_out = source_cylinder.y_dir();
    if x_out.cross(&y_out).dot(&axis) < 0.0 {
        y_out = -y_out;
    }
    let center_bottom = origin + axis * v_bottom;
    let center_top = origin + axis * v_top;
    let outer_surface =
        ocad_geom::Cylinder::try_new(center_bottom, axis, x_out, y_out, radius_outer).map_err(
            |_| OffsetError::InvalidResult {
                reason: "open tube outer surface is invalid",
            },
        )?;
    let x_in = x_out;
    let y_in = -y_out;
    let inner_surface = ocad_geom::Cylinder::try_new(center_top, -axis, x_in, y_in, radius_inner)
        .map_err(|_| OffsetError::InvalidResult {
        reason: "open tube inner surface is invalid",
    })?;
    let face_tol = body
        .face(side_face)
        .map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Face(side_face),
        })?
        .tolerance
        .max(tolerances.linear);
    let build_tol = Tolerances {
        linear: face_tol,
        angular: tolerances.angular,
    };
    let mut builder = BodyBuilder::new();
    let add_circle = |builder: &mut BodyBuilder,
                      center: Point3<f64>,
                      x_dir: Vector3<f64>,
                      y_dir: Vector3<f64>,
                      radius: f64|
     -> Result<(VertexId, EdgeId), OffsetError> {
        let circle = Circle3::try_new(center, x_dir, y_dir, radius).map_err(|_| {
            OffsetError::InvalidResult {
                reason: "open tube circle is invalid",
            }
        })?;
        let vertex = builder.add_vertex_with_tolerance(circle.point(0.0), face_tol);
        let edge = builder
            .add_edge(
                Curve3::Circle(circle),
                (0.0, std::f64::consts::TAU),
                vertex,
                vertex,
                &build_tol,
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "open tube circle construction failed",
            })?;
        Ok((vertex, edge))
    };
    let (outer_bottom_v, outer_bottom_e) =
        add_circle(&mut builder, center_bottom, x_out, y_out, radius_outer)?;
    let (outer_top_v, outer_top_e) =
        add_circle(&mut builder, center_top, x_out, y_out, radius_outer)?;
    let (inner_bottom_v, inner_bottom_e) =
        add_circle(&mut builder, center_bottom, x_in, y_in, radius_inner)?;
    let (inner_top_v, inner_top_e) =
        add_circle(&mut builder, center_top, x_in, y_in, radius_inner)?;
    let make_seam = |builder: &mut BodyBuilder,
                     start_v: VertexId,
                     end_v: VertexId|
     -> Result<EdgeId, OffsetError> {
        let p_start = builder
            .peek()
            .point(start_v)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "open tube seam vertex missing",
            })?;
        let p_end = builder
            .peek()
            .point(end_v)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "open tube seam vertex missing",
            })?;
        let delta = p_end - p_start;
        let len = delta.norm();
        if !(len.is_finite() && len > tolerances.linear) {
            return Err(OffsetError::NoCavity { thickness });
        }
        let line =
            Line3::try_new(p_start, delta / len).map_err(|_| OffsetError::InvalidResult {
                reason: "open tube seam is invalid",
            })?;
        builder
            .add_edge(Curve3::Line(line), (0.0, len), start_v, end_v, &build_tol)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "open tube seam construction failed",
            })
    };
    let outer_seam = make_seam(&mut builder, outer_bottom_v, outer_top_v)?;
    let inner_seam = make_seam(&mut builder, inner_top_v, inner_bottom_v)?;
    let outer_surface = Surface::Cylinder(outer_surface);
    let outer_face = builder
        .add_face(
            outer_surface.clone(),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: outer_top_e,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: outer_seam,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: outer_bottom_e,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: outer_seam,
                        sense: Sense::Forward,
                    },
                ],
            }],
            &build_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "open tube outer face construction failed",
        })?;
    // The inner wall faces the axis: its loop runs clockwise about the
    // cylinder's own normal.
    let inner_surface = Surface::Cylinder(inner_surface);
    let inner_face = builder
        .add_face(
            inner_surface.clone(),
            false,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: inner_seam,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: inner_top_e,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: inner_seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: inner_bottom_e,
                        sense: Sense::Forward,
                    },
                ],
            }],
            &build_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "open tube inner face construction failed",
        })?;
    let top_surface = Surface::Plane(plane_with_normal(center_top, axis, x_out)?);
    let top_face = builder
        .add_face(
            top_surface.clone(),
            true,
            vec![
                Loop {
                    uses: vec![EdgeUse {
                        edge: outer_top_e,
                        sense: Sense::Forward,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: inner_top_e,
                        sense: Sense::Forward,
                    }],
                },
            ],
            &build_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "open tube top rim construction failed",
        })?;
    let bottom_surface = Surface::Plane(plane_with_normal(center_bottom, -axis, x_out)?);
    let bottom_face = builder
        .add_face(
            bottom_surface.clone(),
            true,
            vec![
                Loop {
                    uses: vec![EdgeUse {
                        edge: outer_bottom_e,
                        sense: Sense::Reversed,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: inner_bottom_e,
                        sense: Sense::Reversed,
                    }],
                },
            ],
            &build_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "open tube bottom rim construction failed",
        })?;
    let requests = [
        (
            outer_face,
            outer_surface,
            vec![outer_bottom_e, outer_top_e, outer_seam],
        ),
        (
            inner_face,
            inner_surface,
            vec![inner_bottom_e, inner_top_e, inner_seam],
        ),
        (top_face, top_surface, vec![outer_top_e, inner_top_e]),
        (
            bottom_face,
            bottom_surface,
            vec![outer_bottom_e, inner_bottom_e],
        ),
    ];
    for (face_id, surface, edges) in requests {
        for edge in edges {
            let edge_geometry = builder
                .peek()
                .edge(edge)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Edge(edge),
                })?
                .clone();
            if let Some(image) = ocad_topoalgo::project_curve(
                &surface,
                &edge_geometry.curve,
                edge_geometry.range,
                face_tol,
            ) {
                builder
                    .add_face_pcurve(face_id, edge, image.curve, edge_geometry.range)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "open tube pcurve attachment failed",
                    })?;
            }
        }
    }
    let shell = builder
        .add_shell(
            vec![
                FaceUse {
                    face: outer_face,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: inner_face,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: top_face,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: bottom_face,
                    sense: Sense::Forward,
                },
            ],
            &build_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "open tube shell construction failed",
        })?;
    builder
        .add_solid(shell)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "open tube solid construction failed",
        })?;
    let result = builder.build();
    super::validate_closed_result(&result, tolerances)?;
    Ok(Some(result))
}

fn shell_offset_surface(
    body: &Body,
    face: FaceId,
    distance: f64,
    thickness: f64,
    tolerances: &Tolerances,
) -> Result<Surface, OffsetError> {
    if distance.abs() <= tolerances.linear {
        return Ok(body
            .face(face)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?
            .surface
            .clone());
    }
    let options = OffsetOptions {
        join: OffsetJoin::Sharp,
        certify: false,
    };
    let plan =
        revolved_face_plan(body, face, distance, &options, tolerances).map_err(
            |error| match error {
                OffsetError::NoMaterial { .. }
                | OffsetError::Collapsed { .. }
                | OffsetError::Folded { .. } => OffsetError::NoCavity { thickness },
                other => other,
            },
        )?;
    Ok(plan.offset_surface)
}

fn shell_offset_plane(
    body: &Body,
    face: FaceId,
    distance: f64,
    thickness: f64,
    tolerances: &Tolerances,
) -> Result<Plane, OffsetError> {
    match shell_offset_surface(body, face, distance, thickness, tolerances)? {
        Surface::Plane(plane) => Ok(plane),
        _ => Err(OffsetError::InvalidResult {
            reason: "cone shell cap is not planar",
        }),
    }
}

fn shell_wall_circle(
    wall: &Surface,
    plane: &Plane,
    thickness: f64,
    tolerances: &Tolerances,
) -> Result<Circle3, OffsetError> {
    circle_from_wall_and_plane(wall, plane, tolerances).map_err(|error| match error {
        OffsetError::NoMaterial { .. }
        | OffsetError::Collapsed { .. }
        | OffsetError::Folded { .. } => OffsetError::NoCavity { thickness },
        other => other,
    })
}

/// The cone through two coaxial circles.
fn cone_surface_from_circles(
    bottom: &Circle3,
    top: &Circle3,
    axis: Vector3<f64>,
    x_ref: Vector3<f64>,
    y_ref: Vector3<f64>,
    thickness: f64,
    tolerances: &Tolerances,
) -> Result<Surface, OffsetError> {
    let bottom_center = bottom.center();
    let top_center = top.center();
    let delta = top_center - bottom_center;
    let height = delta.dot(&axis);
    if !(height.is_finite() && height > tolerances.linear * 16.0) {
        return Err(OffsetError::NoCavity { thickness });
    }
    let lateral = delta - axis * height;
    if lateral.norm() > tolerances.linear * 16.0 {
        return Err(OffsetError::InvalidResult {
            reason: "cone shell circles are not coaxial",
        });
    }
    let r_bottom = bottom.radius();
    let r_top = top.radius();
    if !(r_bottom > tolerances.linear && r_top > tolerances.linear) {
        return Err(OffsetError::NoCavity { thickness });
    }
    let slope = (r_top - r_bottom) / height;
    if !slope.is_finite() || slope.abs() <= tolerances.angular.max(1.0e-12) {
        return Err(OffsetError::InvalidResult {
            reason: "cone shell wall degenerated to a cylinder",
        });
    }
    let (apex, cone_axis, semi_angle) = if slope < 0.0 {
        let rate = -slope;
        (
            bottom_center + axis * (r_bottom / rate),
            -axis,
            atan2(rate, 1.0),
        )
    } else {
        let rate = slope;
        (
            bottom_center - axis * (r_bottom / rate),
            axis,
            atan2(rate, 1.0),
        )
    };
    // A right-handed frame about the cone's own axis, which runs against
    // `axis` where the cone narrows along it: a file's placement carries no
    // other, and a left-handed one reads back with `u` turning the other way.
    let y_dir = if slope < 0.0 { -y_ref } else { y_ref };
    let cone =
        ocad_geom::Cone::try_new(apex, cone_axis, x_ref, y_dir, semi_angle).map_err(|_| {
            OffsetError::InvalidResult {
                reason: "cone shell surface is invalid",
            }
        })?;
    Ok(Surface::Cone(cone))
}

/// Direct open-cap shell for a coaxial cone frustum: analytic outer and
/// inner conical walls plus annular rims, or closed floor disks for a
/// single open cap.
#[allow(clippy::too_many_arguments)]
fn try_open_cone_shell(
    body: &Body,
    face_thickness: &BTreeMap<FaceId, f64>,
    open_faces: &BTreeSet<FaceId>,
    thickness: f64,
    outward: bool,
    tolerances: &Tolerances,
) -> Result<Option<Body>, OffsetError> {
    fast_path::attempt_result(
        PathId::OpenConeShell,
        || -> Result<Option<Body>, OffsetError> {
            if open_faces.is_empty() || open_faces.len() > 2 || body.topo().len_faces() != 3 {
                return Ok(None);
            }
            let mut cone_face = None;
            let mut cone_surface = None;
            let mut plane_faces = Vec::new();
            for index in 0..body.topo().len_faces() as u32 {
                let face = FaceId(index);
                let geometry = body.face(face).map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Face(face),
                })?;
                match &geometry.surface {
                    Surface::Cone(cone) => {
                        if cone_face.is_some() {
                            return Ok(None);
                        }
                        cone_face = Some(face);
                        cone_surface = Some(cone.clone());
                    }
                    Surface::Plane(_) => plane_faces.push(face),
                    _ => return Ok(None),
                }
            }
            let (Some(side_face), Some(source_cone)) = (cone_face, cone_surface) else {
                return Ok(None);
            };
            if plane_faces.len() != 2 || open_faces.iter().any(|face| !plane_faces.contains(face)) {
                return Ok(None);
            }
            let source_side = Surface::Cone(source_cone.clone());
            let physical_axis = source_cone.x_dir().cross(&source_cone.y_dir());
            let physical_length = physical_axis.norm();
            if !(physical_length.is_finite() && physical_length > tolerances.linear) {
                return Ok(None);
            }
            let physical_axis = physical_axis / physical_length;
            let single_open = open_faces.len() == 1;
            let mut axis = physical_axis;
            let mut open_plane = None;
            let mut closed_face = None;
            let mut bottom_face = None;
            let mut top_face = None;
            if single_open {
                let open_face = *open_faces
                    .iter()
                    .next()
                    .ok_or(OffsetError::MissingGeometry {
                        entity: EntityRef::Face(FaceId(0)),
                    })?;
                let open_face_geometry =
                    body.face(open_face)
                        .map_err(|_| OffsetError::MissingGeometry {
                            entity: EntityRef::Face(open_face),
                        })?;
                let Surface::Plane(open_face_plane) = &open_face_geometry.surface else {
                    return Ok(None);
                };
                let open_outward = body.face_outward_normal(open_face, open_face_plane.normal());
                let open_outward_length = open_outward.norm();
                if !(open_outward_length.is_finite() && open_outward_length > tolerances.linear) {
                    return Ok(None);
                }
                let open_outward = open_outward / open_outward_length;
                if open_outward.dot(&physical_axis).abs() < 1.0 - 1.0e-9 {
                    return Ok(None);
                }
                axis = open_outward;
                open_plane = Some(open_face_plane.clone());
                closed_face = plane_faces.iter().copied().find(|face| *face != open_face);
                if closed_face.is_none() {
                    return Ok(None);
                }
                let source_open =
                    shell_wall_circle(&source_side, open_face_plane, thickness, tolerances)?;
                let closed_plane = body
                    .face(closed_face.unwrap_or(FaceId(0)))
                    .map_err(|_| OffsetError::MissingGeometry {
                        entity: EntityRef::Face(FaceId(0)),
                    })?
                    .surface
                    .clone();
                let Surface::Plane(closed_plane) = closed_plane else {
                    return Ok(None);
                };
                let source_closed =
                    shell_wall_circle(&source_side, &closed_plane, thickness, tolerances)?;
                if (source_open.center() - source_closed.center()).dot(&axis) <= tolerances.linear {
                    return Ok(None);
                }
            } else {
                let plane_a = *plane_faces.first().ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                })?;
                let plane_b = *plane_faces.get(1).ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                })?;
                let geometry_a = body
                    .face(plane_a)
                    .map_err(|_| OffsetError::MissingGeometry {
                        entity: EntityRef::Face(plane_a),
                    })?;
                let geometry_b = body
                    .face(plane_b)
                    .map_err(|_| OffsetError::MissingGeometry {
                        entity: EntityRef::Face(plane_b),
                    })?;
                let (Surface::Plane(plane_a_surface), Surface::Plane(plane_b_surface)) =
                    (&geometry_a.surface, &geometry_b.surface)
                else {
                    return Ok(None);
                };
                let circle_a =
                    shell_wall_circle(&source_side, plane_a_surface, thickness, tolerances)?;
                let circle_b =
                    shell_wall_circle(&source_side, plane_b_surface, thickness, tolerances)?;
                let level_a = circle_a.center().coords.dot(&axis);
                let level_b = circle_b.center().coords.dot(&axis);
                if (level_a - level_b).abs() <= tolerances.linear {
                    return Ok(None);
                }
                if level_a < level_b {
                    bottom_face = Some(plane_a);
                    top_face = Some(plane_b);
                } else {
                    bottom_face = Some(plane_b);
                    top_face = Some(plane_a);
                }
            }
            let x_ref = source_cone.x_dir() - axis * source_cone.x_dir().dot(&axis);
            let x_length = x_ref.norm();
            if !(x_length.is_finite() && x_length > tolerances.linear) {
                return Ok(None);
            }
            let x_ref = x_ref / x_length;
            let y_ref = axis.cross(&x_ref);
            let t_side = *face_thickness.get(&side_face).unwrap_or(&thickness);
            let outer_side_surface = if outward {
                shell_offset_surface(body, side_face, t_side, thickness, tolerances)?
            } else {
                source_side.clone()
            };
            let inner_side_surface = if outward {
                source_side.clone()
            } else {
                shell_offset_surface(body, side_face, -t_side, thickness, tolerances)?
            };
            let (outer_bottom, outer_top, inner_bottom, inner_top, has_bottom_disk) = if single_open
            {
                let open_face = *open_faces
                    .iter()
                    .next()
                    .ok_or(OffsetError::MissingGeometry {
                        entity: EntityRef::Face(FaceId(0)),
                    })?;
                let closed_face = closed_face.ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                })?;
                let open_plane_value = open_plane.ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(open_face),
                })?;
                let t_closed = *face_thickness.get(&closed_face).unwrap_or(&thickness);
                let (outer_closed_plane, inner_closed_plane) = if outward {
                    (
                        shell_offset_plane(body, closed_face, t_closed, thickness, tolerances)?,
                        shell_offset_plane(body, closed_face, 0.0, thickness, tolerances)?,
                    )
                } else {
                    (
                        shell_offset_plane(body, closed_face, 0.0, thickness, tolerances)?,
                        shell_offset_plane(body, closed_face, -t_closed, thickness, tolerances)?,
                    )
                };
                let outer_top = shell_wall_circle(
                    &outer_side_surface,
                    &open_plane_value,
                    thickness,
                    tolerances,
                )?;
                let inner_top = shell_wall_circle(
                    &inner_side_surface,
                    &open_plane_value,
                    thickness,
                    tolerances,
                )?;
                let outer_bottom = shell_wall_circle(
                    &outer_side_surface,
                    &outer_closed_plane,
                    thickness,
                    tolerances,
                )?;
                let inner_bottom = shell_wall_circle(
                    &inner_side_surface,
                    &inner_closed_plane,
                    thickness,
                    tolerances,
                )?;
                (outer_bottom, outer_top, inner_bottom, inner_top, true)
            } else {
                let bottom_face = bottom_face.ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                })?;
                let top_face = top_face.ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                })?;
                let bottom_source = match body
                    .face(bottom_face)
                    .map_err(|_| OffsetError::MissingGeometry {
                        entity: EntityRef::Face(bottom_face),
                    })?
                    .surface
                    .clone()
                {
                    Surface::Plane(plane) => plane,
                    _ => return Ok(None),
                };
                let top_source = match body
                    .face(top_face)
                    .map_err(|_| OffsetError::MissingGeometry {
                        entity: EntityRef::Face(top_face),
                    })?
                    .surface
                    .clone()
                {
                    Surface::Plane(plane) => plane,
                    _ => return Ok(None),
                };
                let outer_bottom =
                    shell_wall_circle(&outer_side_surface, &bottom_source, thickness, tolerances)?;
                let inner_bottom =
                    shell_wall_circle(&inner_side_surface, &bottom_source, thickness, tolerances)?;
                let outer_top =
                    shell_wall_circle(&outer_side_surface, &top_source, thickness, tolerances)?;
                let inner_top =
                    shell_wall_circle(&inner_side_surface, &top_source, thickness, tolerances)?;
                (outer_bottom, outer_top, inner_bottom, inner_top, false)
            };
            if outer_top.radius() <= inner_top.radius() + tolerances.linear
                || outer_bottom.radius() <= inner_bottom.radius() + tolerances.linear
                || inner_top.radius() <= tolerances.linear
                || inner_bottom.radius() <= tolerances.linear
            {
                return Err(OffsetError::NoCavity { thickness });
            }
            let outer_cone = cone_surface_from_circles(
                &outer_bottom,
                &outer_top,
                axis,
                x_ref,
                y_ref,
                thickness,
                tolerances,
            )?;
            let inner_cone = cone_surface_from_circles(
                &inner_bottom,
                &inner_top,
                axis,
                x_ref,
                y_ref,
                thickness,
                tolerances,
            )?;
            let face_tol = body
                .face(side_face)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Face(side_face),
                })?
                .tolerance
                .max(tolerances.linear);
            let build_tol = Tolerances {
                linear: face_tol,
                angular: tolerances.angular,
            };
            let mut builder = BodyBuilder::new();
            let add_circle = |builder: &mut BodyBuilder,
                              circle: &Circle3|
             -> Result<(VertexId, EdgeId), OffsetError> {
                let new_circle = Circle3::try_new(circle.center(), x_ref, y_ref, circle.radius())
                    .map_err(|_| OffsetError::InvalidResult {
                    reason: "cone shell circle is invalid",
                })?;
                let vertex = builder
                    .add_vertex_with_tolerance(circle.center() + x_ref * circle.radius(), face_tol);
                let edge = builder
                    .add_edge(
                        Curve3::Circle(new_circle),
                        (0.0, std::f64::consts::TAU),
                        vertex,
                        vertex,
                        &build_tol,
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "cone shell circle construction failed",
                    })?;
                Ok((vertex, edge))
            };
            let (outer_bottom_v, outer_bottom_e) = add_circle(&mut builder, &outer_bottom)?;
            let (outer_top_v, outer_top_e) = add_circle(&mut builder, &outer_top)?;
            let (inner_bottom_v, inner_bottom_e) = add_circle(&mut builder, &inner_bottom)?;
            let (inner_top_v, inner_top_e) = add_circle(&mut builder, &inner_top)?;
            let make_seam = |builder: &mut BodyBuilder,
                             start_v: VertexId,
                             end_v: VertexId|
             -> Result<EdgeId, OffsetError> {
                let p_start =
                    builder
                        .peek()
                        .point(start_v)
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "cone shell seam vertex missing",
                        })?;
                let p_end =
                    builder
                        .peek()
                        .point(end_v)
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "cone shell seam vertex missing",
                        })?;
                let delta = p_end - p_start;
                let length = delta.norm();
                if !(length.is_finite() && length > tolerances.linear) {
                    return Err(OffsetError::NoCavity { thickness });
                }
                let line = Line3::try_new(p_start, delta / length).map_err(|_| {
                    OffsetError::InvalidResult {
                        reason: "cone shell seam is invalid",
                    }
                })?;
                builder
                    .add_edge(
                        Curve3::Line(line),
                        (0.0, length),
                        start_v,
                        end_v,
                        &build_tol,
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "cone shell seam construction failed",
                    })
            };
            let outer_seam = make_seam(&mut builder, outer_bottom_v, outer_top_v)?;
            let inner_seam = make_seam(&mut builder, inner_bottom_v, inner_top_v)?;
            let outer_face = builder
                .add_face(
                    outer_cone.clone(),
                    true,
                    vec![Loop {
                        uses: vec![
                            EdgeUse {
                                edge: outer_top_e,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: outer_seam,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: outer_bottom_e,
                                sense: Sense::Forward,
                            },
                            EdgeUse {
                                edge: outer_seam,
                                sense: Sense::Forward,
                            },
                        ],
                    }],
                    &build_tol,
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "cone shell outer face construction failed",
                })?;
            let inner_face = builder
                .add_face(
                    inner_cone.clone(),
                    false,
                    vec![Loop {
                        uses: vec![
                            EdgeUse {
                                edge: inner_seam,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: inner_bottom_e,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: inner_seam,
                                sense: Sense::Forward,
                            },
                            EdgeUse {
                                edge: inner_top_e,
                                sense: Sense::Forward,
                            },
                        ],
                    }],
                    &build_tol,
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "cone shell inner face construction failed",
                })?;
            let top_surface = Surface::Plane(plane_with_normal(outer_top.center(), axis, x_ref)?);
            let top_face = builder
                .add_face(
                    top_surface.clone(),
                    true,
                    vec![
                        Loop {
                            uses: vec![EdgeUse {
                                edge: outer_top_e,
                                sense: Sense::Forward,
                            }],
                        },
                        Loop {
                            uses: vec![EdgeUse {
                                edge: inner_top_e,
                                sense: Sense::Reversed,
                            }],
                        },
                    ],
                    &build_tol,
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "cone shell rim construction failed",
                })?;
            let mut faces = vec![outer_face, inner_face, top_face];
            let mut pcurve_requests = vec![
                (
                    outer_face,
                    outer_cone.clone(),
                    vec![outer_bottom_e, outer_top_e, outer_seam],
                ),
                (
                    inner_face,
                    inner_cone.clone(),
                    vec![inner_bottom_e, inner_top_e, inner_seam],
                ),
                (
                    top_face,
                    top_surface.clone(),
                    vec![outer_top_e, inner_top_e],
                ),
            ];
            if has_bottom_disk {
                let bottom_surface =
                    Surface::Plane(plane_with_normal(outer_bottom.center(), -axis, x_ref)?);
                let bottom_face = builder
                    .add_face(
                        bottom_surface.clone(),
                        true,
                        vec![Loop {
                            uses: vec![EdgeUse {
                                edge: outer_bottom_e,
                                sense: Sense::Reversed,
                            }],
                        }],
                        &build_tol,
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "cone shell bottom face construction failed",
                    })?;
                let floor_surface =
                    Surface::Plane(plane_with_normal(inner_bottom.center(), axis, x_ref)?);
                let floor_face = builder
                    .add_face(
                        floor_surface.clone(),
                        true,
                        vec![Loop {
                            uses: vec![EdgeUse {
                                edge: inner_bottom_e,
                                sense: Sense::Forward,
                            }],
                        }],
                        &build_tol,
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "cone shell floor face construction failed",
                    })?;
                faces.push(bottom_face);
                faces.push(floor_face);
                pcurve_requests.push((bottom_face, bottom_surface, vec![outer_bottom_e]));
                pcurve_requests.push((floor_face, floor_surface, vec![inner_bottom_e]));
            } else {
                let bottom_surface =
                    Surface::Plane(plane_with_normal(outer_bottom.center(), -axis, x_ref)?);
                let bottom_face = builder
                    .add_face(
                        bottom_surface.clone(),
                        true,
                        vec![
                            Loop {
                                uses: vec![EdgeUse {
                                    edge: outer_bottom_e,
                                    sense: Sense::Reversed,
                                }],
                            },
                            Loop {
                                uses: vec![EdgeUse {
                                    edge: inner_bottom_e,
                                    sense: Sense::Forward,
                                }],
                            },
                        ],
                        &build_tol,
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "cone shell bottom rim construction failed",
                    })?;
                faces.push(bottom_face);
                pcurve_requests.push((
                    bottom_face,
                    bottom_surface,
                    vec![outer_bottom_e, inner_bottom_e],
                ));
            }
            for (face_id, surface, edges) in pcurve_requests {
                for edge in edges {
                    let edge_geometry = builder
                        .peek()
                        .edge(edge)
                        .map_err(|_| OffsetError::MissingGeometry {
                            entity: EntityRef::Edge(edge),
                        })?
                        .clone();
                    if let Some(image) = ocad_topoalgo::project_curve(
                        &surface,
                        &edge_geometry.curve,
                        edge_geometry.range,
                        face_tol,
                    ) {
                        builder
                            .add_face_pcurve(face_id, edge, image.curve, edge_geometry.range)
                            .map_err(|_| OffsetError::InvalidResult {
                                reason: "cone shell pcurve attachment failed",
                            })?;
                    }
                }
            }
            let shell = builder
                .add_shell(
                    faces
                        .iter()
                        .map(|&face| FaceUse {
                            face,
                            sense: Sense::Forward,
                        })
                        .collect(),
                    &build_tol,
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "cone shell shell construction failed",
                })?;
            builder
                .add_solid(shell)
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "cone shell solid construction failed",
                })?;
            let result = builder.build();
            super::validate_closed_result(&result, tolerances)?;
            Ok(Some(result))
        },
    )
}

/// Direct single-open-cap shell for a coaxial cylinder: outer wall, inner
/// wall, kept floor, and the rim annulus at the open cap, all analytic.
#[allow(clippy::too_many_arguments)]
fn try_open_cylinder_shell(
    body: &Body,
    face_thickness: &BTreeMap<FaceId, f64>,
    open_faces: &BTreeSet<FaceId>,
    thickness: f64,
    outward: bool,
    tolerances: &Tolerances,
) -> Result<Option<Body>, OffsetError> {
    fast_path::attempt_result(
        PathId::OpenCylinderShell,
        || -> Result<Option<Body>, OffsetError> {
            if open_faces.len() == 2 {
                return try_open_cylinder_tube(
                    body,
                    face_thickness,
                    open_faces,
                    thickness,
                    outward,
                    tolerances,
                );
            }
            if open_faces.len() != 1 {
                return Ok(None);
            }
            let open_face = *open_faces
                .iter()
                .next()
                .ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                })?;
            let mut side_face = None;
            let mut plane_faces = Vec::new();
            for index in 0..body.topo().len_faces() as u32 {
                let face = FaceId(index);
                let geometry = body.face(face).map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Face(face),
                })?;
                match &geometry.surface {
                    Surface::Cylinder(cylinder) => {
                        if side_face.is_some() {
                            return Ok(None);
                        }
                        side_face = Some((face, cylinder.clone(), geometry.clone()));
                    }
                    Surface::Plane(_) => plane_faces.push(face),
                    _ => return Ok(None),
                }
            }
            let Some((side_face, source_cylinder, _side_geometry)) = side_face else {
                return Ok(None);
            };
            if plane_faces.len() != 2 || !plane_faces.contains(&open_face) {
                return Ok(None);
            }
            let open_plane = match &body
                .face(open_face)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Face(open_face),
                })?
                .surface
            {
                Surface::Plane(plane) => plane.clone(),
                _ => return Ok(None),
            };
            let source_axis = source_cylinder.axis();
            let open_outward = body.face_outward_normal(open_face, open_plane.normal());
            let alignment = open_outward.dot(&source_axis);
            if alignment.abs() <= 0.999 {
                return Ok(None);
            }
            let axis = if alignment > 0.0 {
                source_axis
            } else {
                -source_axis
            };
            let bottom_face = *plane_faces.iter().find(|&&face| face != open_face).ok_or(
                OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                },
            )?;
            // Axial bounds from the side face's boundary circles.
            let loops = body
                .topo()
                .face_loops(side_face)
                .ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(side_face),
                })?;
            let mut circle_edges = BTreeSet::new();
            for loop_ in loops {
                for use_ in &loop_.uses {
                    let Ok(edge) = body.edge(use_.edge) else {
                        continue;
                    };
                    if matches!(edge.curve, Curve3::Circle(_)) && !edge.degenerated {
                        circle_edges.insert(use_.edge);
                    }
                }
            }
            if circle_edges.len() != 2 {
                return Ok(None);
            }
            let mut levels = Vec::new();
            for &edge in &circle_edges {
                let edge_geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Edge(edge),
                })?;
                let Curve3::Circle(circle) = &edge_geometry.curve else {
                    return Ok(None);
                };
                levels.push((circle.center() - source_cylinder.origin()).dot(&axis));
            }
            let v_bottom = levels.iter().copied().fold(f64::INFINITY, f64::min);
            let v_top = levels.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            if !(v_bottom.is_finite() && v_top.is_finite() && v_top - v_bottom > tolerances.linear)
            {
                return Ok(None);
            }
            let source_radius = source_cylinder.radius();
            let t_side = *face_thickness.get(&side_face).unwrap_or(&thickness);
            let t_bottom = *face_thickness.get(&bottom_face).unwrap_or(&thickness);
            let (radius_outer, radius_inner, v_outer_bottom, v_inner_floor) = if outward {
                (
                    source_radius + t_side,
                    source_radius,
                    v_bottom - t_bottom,
                    v_bottom,
                )
            } else {
                (
                    source_radius,
                    source_radius - t_side,
                    v_bottom,
                    v_bottom + t_bottom,
                )
            };
            if !(radius_inner.is_finite() && radius_inner > tolerances.linear) {
                return Err(OffsetError::NoCavity { thickness });
            }
            if !(v_inner_floor.is_finite() && v_inner_floor < v_top - tolerances.linear) {
                return Err(OffsetError::NoCavity { thickness });
            }
            let x_out = source_cylinder.x_dir();
            let mut y_out = source_cylinder.y_dir();
            if x_out.cross(&y_out).dot(&axis) < 0.0 {
                y_out = -y_out;
            }
            let center_bottom = source_cylinder.origin() + axis * v_outer_bottom;
            let center_top = source_cylinder.origin() + axis * v_top;
            let center_floor = source_cylinder.origin() + axis * v_inner_floor;
            let outer_surface =
                ocad_geom::Cylinder::try_new(center_bottom, axis, x_out, y_out, radius_outer)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "open cylinder outer surface is invalid",
                    })?;
            let x_in = x_out;
            let y_in = -y_out;
            let inner_surface =
                ocad_geom::Cylinder::try_new(center_top, -axis, x_in, y_in, radius_inner).map_err(
                    |_| OffsetError::InvalidResult {
                        reason: "open cylinder inner surface is invalid",
                    },
                )?;
            let face_tol = body
                .face(side_face)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Face(side_face),
                })?
                .tolerance
                .max(tolerances.linear);
            let build_tol = Tolerances {
                linear: face_tol,
                angular: tolerances.angular,
            };
            let mut builder = BodyBuilder::new();
            let add_circle = |builder: &mut BodyBuilder,
                              center: Point3<f64>,
                              x_dir: Vector3<f64>,
                              y_dir: Vector3<f64>,
                              radius: f64|
             -> Result<(ocad_topo::VertexId, EdgeId), OffsetError> {
                let circle = Circle3::try_new(center, x_dir, y_dir, radius).map_err(|_| {
                    OffsetError::InvalidResult {
                        reason: "open cylinder circle is invalid",
                    }
                })?;
                let vertex = builder.add_vertex_with_tolerance(circle.point(0.0), face_tol);
                let edge = builder
                    .add_edge(
                        Curve3::Circle(circle),
                        (0.0, std::f64::consts::TAU),
                        vertex,
                        vertex,
                        &build_tol,
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "open cylinder circle construction failed",
                    })?;
                Ok((vertex, edge))
            };
            let (outer_bottom_v, outer_bottom_e) =
                add_circle(&mut builder, center_bottom, x_out, y_out, radius_outer)?;
            let (outer_top_v, outer_top_e) =
                add_circle(&mut builder, center_top, x_out, y_out, radius_outer)?;
            let (inner_bottom_v, inner_bottom_e) =
                add_circle(&mut builder, center_floor, x_in, y_in, radius_inner)?;
            let (inner_top_v, inner_top_e) =
                add_circle(&mut builder, center_top, x_in, y_in, radius_inner)?;
            let make_seam = |builder: &mut BodyBuilder,
                             start_v: ocad_topo::VertexId,
                             end_v: ocad_topo::VertexId|
             -> Result<EdgeId, OffsetError> {
                let p_start =
                    builder
                        .peek()
                        .point(start_v)
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "open cylinder seam vertex missing",
                        })?;
                let p_end =
                    builder
                        .peek()
                        .point(end_v)
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "open cylinder seam vertex missing",
                        })?;
                let delta = p_end - p_start;
                let len = delta.norm();
                if !(len.is_finite() && len > tolerances.linear) {
                    return Err(OffsetError::NoCavity { thickness });
                }
                let line = Line3::try_new(p_start, delta / len).map_err(|_| {
                    OffsetError::InvalidResult {
                        reason: "open cylinder seam is invalid",
                    }
                })?;
                builder
                    .add_edge(Curve3::Line(line), (0.0, len), start_v, end_v, &build_tol)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "open cylinder seam construction failed",
                    })
            };
            let outer_seam = make_seam(&mut builder, outer_bottom_v, outer_top_v)?;
            let inner_seam = make_seam(&mut builder, inner_top_v, inner_bottom_v)?;
            let outer_surface = Surface::Cylinder(outer_surface);
            let outer_face = builder
                .add_face(
                    outer_surface.clone(),
                    true,
                    vec![Loop {
                        uses: vec![
                            EdgeUse {
                                edge: outer_top_e,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: outer_seam,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: outer_bottom_e,
                                sense: Sense::Forward,
                            },
                            EdgeUse {
                                edge: outer_seam,
                                sense: Sense::Forward,
                            },
                        ],
                    }],
                    &build_tol,
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "open cylinder outer face construction failed",
                })?;
            // The inner wall faces the axis: its loop runs clockwise about the
            // cylinder's own normal.
            let inner_surface = Surface::Cylinder(inner_surface);
            let inner_face = builder
                .add_face(
                    inner_surface.clone(),
                    false,
                    vec![Loop {
                        uses: vec![
                            EdgeUse {
                                edge: inner_seam,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: inner_top_e,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: inner_seam,
                                sense: Sense::Forward,
                            },
                            EdgeUse {
                                edge: inner_bottom_e,
                                sense: Sense::Forward,
                            },
                        ],
                    }],
                    &build_tol,
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "open cylinder inner face construction failed",
                })?;
            let rim_surface = Surface::Plane(plane_with_normal(center_top, axis, x_out)?);
            let rim_face = builder
                .add_face(
                    rim_surface.clone(),
                    true,
                    vec![
                        Loop {
                            uses: vec![EdgeUse {
                                edge: outer_top_e,
                                sense: Sense::Forward,
                            }],
                        },
                        Loop {
                            uses: vec![EdgeUse {
                                edge: inner_top_e,
                                sense: Sense::Forward,
                            }],
                        },
                    ],
                    &build_tol,
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "open cylinder rim face construction failed",
                })?;
            let bottom_surface = Surface::Plane(plane_with_normal(center_bottom, -axis, x_out)?);
            let bottom_face = builder
                .add_face(
                    bottom_surface.clone(),
                    true,
                    vec![Loop {
                        uses: vec![EdgeUse {
                            edge: outer_bottom_e,
                            sense: Sense::Reversed,
                        }],
                    }],
                    &build_tol,
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "open cylinder bottom face construction failed",
                })?;
            let floor_surface = Surface::Plane(plane_with_normal(center_floor, axis, x_out)?);
            let floor_face = builder
                .add_face(
                    floor_surface.clone(),
                    true,
                    vec![Loop {
                        uses: vec![EdgeUse {
                            edge: inner_bottom_e,
                            sense: Sense::Reversed,
                        }],
                    }],
                    &build_tol,
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "open cylinder floor face construction failed",
                })?;
            let requests = [
                (
                    outer_face,
                    outer_surface,
                    vec![outer_bottom_e, outer_top_e, outer_seam],
                ),
                (
                    inner_face,
                    inner_surface,
                    vec![inner_bottom_e, inner_top_e, inner_seam],
                ),
                (rim_face, rim_surface, vec![outer_top_e, inner_top_e]),
                (bottom_face, bottom_surface, vec![outer_bottom_e]),
                (floor_face, floor_surface, vec![inner_bottom_e]),
            ];
            for (face_id, surface, edges) in requests {
                for edge in edges {
                    let edge_geometry = builder
                        .peek()
                        .edge(edge)
                        .map_err(|_| OffsetError::MissingGeometry {
                            entity: EntityRef::Edge(edge),
                        })?
                        .clone();
                    if let Some(image) = ocad_topoalgo::project_curve(
                        &surface,
                        &edge_geometry.curve,
                        edge_geometry.range,
                        face_tol,
                    ) {
                        builder
                            .add_face_pcurve(face_id, edge, image.curve, edge_geometry.range)
                            .map_err(|_| OffsetError::InvalidResult {
                                reason: "open cylinder pcurve attachment failed",
                            })?;
                    }
                }
            }
            let shell = builder
                .add_shell(
                    vec![
                        FaceUse {
                            face: outer_face,
                            sense: Sense::Forward,
                        },
                        FaceUse {
                            face: inner_face,
                            sense: Sense::Forward,
                        },
                        FaceUse {
                            face: rim_face,
                            sense: Sense::Forward,
                        },
                        FaceUse {
                            face: bottom_face,
                            sense: Sense::Forward,
                        },
                        FaceUse {
                            face: floor_face,
                            sense: Sense::Forward,
                        },
                    ],
                    &build_tol,
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "open cylinder shell construction failed",
                })?;
            builder
                .add_solid(shell)
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "open cylinder solid construction failed",
                })?;
            let result = builder.build();
            super::validate_closed_result(&result, tolerances)?;
            Ok(Some(result))
        },
    )
}

/// Inward solid offset of a convex planar-plus-fillet-network body whose
/// rounding patches collapse: the result is the shifted planar halfspace
/// intersection. Returns `Ok(None)` when the body does not match that class.
pub(super) fn offset_solid_planar_envelope(
    body: &Body,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Option<(Body, Vec<OffsetSheetRecord>)>, OffsetError> {
    if options.join != OffsetJoin::Sharp || distance >= -tolerances.linear {
        return Ok(None);
    }
    let thickness = -distance;
    let mut face_thickness = BTreeMap::new();
    for index in 0..body.topo().len_faces() as u32 {
        face_thickness.insert(FaceId(index), thickness);
    }
    let open = BTreeSet::new();
    if !inward_rounding_collapses(body, &face_thickness, &open, options, tolerances)? {
        return Ok(None);
    }
    let tool = match planar_envelope_inner_tool(body, &face_thickness, &open, thickness, tolerances)
    {
        Ok(Some(tool)) => tool,
        Ok(None) => return Ok(None),
        Err(OffsetError::NoCavity { .. }) => {
            return Err(OffsetError::NoMaterial { distance });
        }
        Err(other) => return Err(other),
    };
    let mut source_planes = Vec::new();
    for index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(index);
        let geometry = body.face(face).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
        if let Surface::Plane(plane) = &geometry.surface {
            let normal = body.face_outward_normal(face, plane.normal());
            source_planes.push((face, plane.origin(), normal));
        }
    }
    let mut records = Vec::new();
    for index in 0..tool.topo().len_faces() as u32 {
        let output_face = FaceId(index);
        let geometry = tool
            .face(output_face)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Face(output_face),
            })?;
        let Surface::Plane(plane) = &geometry.surface else {
            continue;
        };
        let normal = tool.face_outward_normal(output_face, plane.normal());
        let best = source_planes.iter().find(|(_, origin, source_normal)| {
            normal.cross(source_normal).norm() <= tolerances.angular.max(1.0e-9)
                && normal.dot(source_normal) > 0.0
                && ((plane.origin() - *origin).dot(&normal) + thickness).abs()
                    <= tolerances.linear.max(1.0e-5)
        });
        if let Some(&(source_face, _, _)) = best {
            let source_tol = body
                .face(source_face)
                .map(|face| face.tolerance)
                .unwrap_or(tolerances.linear);
            records.push(OffsetSheetRecord {
                output_face,
                source_face,
                role: SheetRole::OffsetFace {
                    source: source_face,
                    displacement: distance,
                    class: SheetClass::Regular,
                },
                accuracy: ocad_geomalgo::OffsetAccuracy::Exact,
                bound: 0.0,
                tolerance: source_tol.max(tolerances.linear),
            });
        }
    }
    Ok(Some((tool, records)))
}

/// Builds the sharp inner cavity for a convex solid whose non-planar faces
/// are smooth rounding patches between planar faces (a fillet network).
/// When the rounding radius is at most the wall thickness, those patches
/// collapse and the inner boundary is the intersection of the shifted
/// planar halfspaces.
fn inward_rounding_collapses(
    body: &Body,
    face_thickness: &BTreeMap<FaceId, f64>,
    open_faces: &BTreeSet<FaceId>,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<bool, OffsetError> {
    for (&face, &kept) in face_thickness {
        if open_faces.contains(&face) {
            continue;
        }
        let geometry = body.face(face).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
        if matches!(geometry.surface, Surface::Plane(_)) {
            continue;
        }
        match super::plan_face(body, face, -kept, options, tolerances) {
            Ok(plan) if plan.class == SheetClass::Inverted => return Ok(true),
            Err(OffsetError::Collapsed { .. }) | Err(OffsetError::Folded { .. }) => {
                return Ok(true);
            }
            _ => {}
        }
    }
    Ok(false)
}

fn planar_envelope_inner_tool(
    body: &Body,
    face_thickness: &BTreeMap<FaceId, f64>,
    open_faces: &BTreeSet<FaceId>,
    thickness: f64,
    tolerances: &Tolerances,
) -> Result<Option<Body>, OffsetError> {
    let mut planes: Vec<(FaceId, Point3<f64>, Vector3<f64>)> = Vec::new();
    let mut nonplanar = 0usize;
    for index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(index);
        let geometry = body.face(face).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
        match &geometry.surface {
            Surface::Plane(plane) => {
                let normal = body.face_outward_normal(face, plane.normal());
                let len = normal.norm();
                if !(len.is_finite() && len > tolerances.linear) {
                    return Ok(None);
                }
                planes.push((face, plane.origin(), normal / len));
            }
            _ => nonplanar += 1,
        }
    }
    if planes.len() < 4 || nonplanar == 0 {
        return Ok(None);
    }
    if !rounding_edges_are_smooth(body, tolerances)? {
        return Ok(None);
    }
    let points = input_vertex_points(body)?;
    if points.is_empty() {
        return Ok(None);
    }
    let mut min = points[0];
    let mut max = points[0];
    for &point in &points {
        min.x = min.x.min(point.x);
        min.y = min.y.min(point.y);
        min.z = min.z.min(point.z);
        max.x = max.x.max(point.x);
        max.y = max.y.max(point.y);
        max.z = max.z.max(point.z);
    }
    let diagonal = (max - min).norm().max(tolerances.linear * 16.0);
    let margin = 0.5 * diagonal + thickness * 2.0 + tolerances.linear * 16.0;
    let seed = ocad_build::prim::box_solid(
        [min.x - margin, min.y - margin, min.z - margin],
        (max.x - min.x) + 2.0 * margin,
        (max.y - min.y) + 2.0 * margin,
        (max.z - min.z) + 2.0 * margin,
    )
    .map_err(|_| OffsetError::InvalidResult {
        reason: "shell envelope seed box construction failed",
    })?;
    let extension = diagonal.max(thickness * 4.0) + thickness * 2.0;
    let mut current = seed;
    for (face, origin, normal) in planes {
        let kept = *face_thickness.get(&face).unwrap_or(&thickness);
        let shift = if open_faces.contains(&face) {
            extension
        } else {
            -kept
        };
        let plane_origin = origin + normal * shift;
        match clip_halfspace_behind(&current, plane_origin, normal, thickness, tolerances)? {
            Some(next) => current = next,
            None => return Err(OffsetError::NoCavity { thickness }),
        }
    }
    super::validate_closed_result(&current, tolerances)?;
    let volume = solid_volume(&current, SolidId(0), tolerances)
        .map_err(|_| OffsetError::NoCavity { thickness })?;
    if !(volume.is_finite() && volume > tolerances.linear) {
        return Err(OffsetError::NoCavity { thickness });
    }
    Ok(Some(current))
}

fn input_vertex_points(body: &Body) -> Result<Vec<Point3<f64>>, OffsetError> {
    let mut points = Vec::with_capacity(body.topo().len_vertices());
    for index in 0..body.topo().len_vertices() as u32 {
        let vertex = VertexId(index);
        points.push(
            body.point(vertex)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Vertex(vertex),
                })?,
        );
    }
    Ok(points)
}

/// Checks that every edge touching a non-planar face joins two faces
/// smoothly, which identifies the non-planar faces as rounding patches.
fn rounding_edges_are_smooth(body: &Body, tolerances: &Tolerances) -> Result<bool, OffsetError> {
    let mut uses: BTreeMap<EdgeId, Vec<(FaceId, Sense)>> = BTreeMap::new();
    let mut planar: BTreeSet<FaceId> = BTreeSet::new();
    for index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(index);
        let geometry = body.face(face).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
        if matches!(geometry.surface, Surface::Plane(_)) {
            planar.insert(face);
        }
        let loops = body
            .topo()
            .face_loops(face)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
        for loop_ in loops {
            for use_ in &loop_.uses {
                uses.entry(use_.edge).or_default().push((face, use_.sense));
            }
        }
    }
    for (edge, entries) in uses {
        let touches_nonplanar = entries.iter().any(|(face, _)| !planar.contains(face));
        if !touches_nonplanar {
            continue;
        }
        if entries.len() != 2 || entries[0].0 == entries[1].0 {
            continue;
        }
        let geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        if geometry.degenerated {
            continue;
        }
        let mid = 0.5 * (geometry.range.0 + geometry.range.1);
        let point = geometry
            .curve
            .point(mid)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let mut normals = Vec::with_capacity(2);
        for &(face, _) in &entries {
            let face_geometry = body.face(face).map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
            let natural = super::base_surface_normal(&face_geometry.surface, point, tolerances)?;
            let normal = body.face_outward_normal(face, natural);
            let len = normal.norm();
            if !(len.is_finite() && len > tolerances.linear) {
                return Ok(false);
            }
            normals.push(normal / len);
        }
        if normals[0].dot(&normals[1]) < 1.0 - 1.0e-6 {
            return Ok(false);
        }
    }
    Ok(true)
}

fn clip_halfspace_behind(
    body: &Body,
    origin: Point3<f64>,
    normal: Vector3<f64>,
    thickness: f64,
    tolerances: &Tolerances,
) -> Result<Option<Body>, OffsetError> {
    let points = input_vertex_points(body)?;
    if points.is_empty() {
        return Ok(None);
    }
    let axis_hint = if normal.x.abs() < 0.9 {
        Vector3::new(1.0, 0.0, 0.0)
    } else {
        Vector3::new(0.0, 1.0, 0.0)
    };
    let x_dir = (axis_hint - normal * axis_hint.dot(&normal)).normalize();
    let y_dir = normal.cross(&x_dir);
    let mut xmin = f64::INFINITY;
    let mut xmax = f64::NEG_INFINITY;
    let mut ymin = f64::INFINITY;
    let mut ymax = f64::NEG_INFINITY;
    let mut zmin = f64::INFINITY;
    let mut zmax = f64::NEG_INFINITY;
    for &point in &points {
        let relative = point - origin;
        let x = relative.dot(&x_dir);
        let y = relative.dot(&y_dir);
        let z = relative.dot(&normal);
        xmin = xmin.min(x);
        xmax = xmax.max(x);
        ymin = ymin.min(y);
        ymax = ymax.max(y);
        zmin = zmin.min(z);
        zmax = zmax.max(z);
    }
    if !(xmin.is_finite() && xmax.is_finite() && ymin.is_finite() && ymax.is_finite()) {
        return Ok(None);
    }
    if zmax <= tolerances.linear {
        return Ok(Some(body.clone()));
    }
    if zmin >= -tolerances.linear {
        return Ok(None);
    }
    let extent = (xmax - xmin)
        .max(ymax - ymin)
        .max(zmax - zmin)
        .max(tolerances.linear * 16.0);
    let margin = 0.25 * extent + tolerances.linear * 16.0;
    let width = (xmax - xmin) + 2.0 * margin;
    let depth = (ymax - ymin) + 2.0 * margin;
    let height = zmax + margin;
    if !(width.is_finite()
        && depth.is_finite()
        && height.is_finite()
        && width > 0.0
        && depth > 0.0
        && height > 0.0)
    {
        return Ok(None);
    }
    let world_corner = origin + x_dir * (xmin - margin) + y_dir * (ymin - margin);
    let local_box =
        ocad_build::prim::box_solid([0.0, 0.0, 0.0], width, depth, height).map_err(|_| {
            OffsetError::InvalidResult {
                reason: "shell envelope covering box failed",
            }
        })?;
    let rotation = nalgebra::Matrix3::from_columns(&[x_dir, y_dir, normal]);
    let motion = ocad_math::Rigid3::new(rotation, world_corner.coords);
    let box_body = ocad_build::transformed_body(&local_box, &motion);
    let clipped = boolean_with_builder(BoolOp::Cut, body, &box_body, tolerances)
        .map_err(|_| OffsetError::NoCavity { thickness })?;
    if clipped.topo().len_faces() == 0 || clipped.topo().len_solids() == 0 {
        return Ok(None);
    }
    Ok(Some(clipped))
}

fn map_shell_tool_error(error: OffsetError, thickness: f64) -> OffsetError {
    match error {
        // A tool that folded or left no material means the wall genuinely
        // has no cavity at this thickness; a construction failure keeps its
        // own diagnosis instead of being masked as a missing cavity.
        OffsetError::Collapsed { .. }
        | OffsetError::Folded { .. }
        | OffsetError::NoMaterial { .. }
        | OffsetError::NoCavity { .. }
        | OffsetError::SelfIntersects { .. }
        | OffsetError::WallsTouch { .. } => OffsetError::NoCavity { thickness },
        other => other,
    }
}

fn finish_open_shell_cut(
    outer: &Body,
    tool: &Body,
    thickness: f64,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    let result = boolean_op(BoolOp::Cut, outer, tool, tolerances).map_err(|_| {
        OffsetError::InvalidResult {
            reason: "open shell boolean cut failed",
        }
    })?;
    if result.topo().len_faces() == 0 {
        return Err(OffsetError::NoCavity { thickness });
    }
    if result.topo().len_solids() != 1 {
        if result.topo().len_solids() == 0 {
            return Err(OffsetError::NoCavity { thickness });
        }
        return Err(OffsetError::DisconnectedResult {
            components: result.topo().len_solids(),
        });
    }
    let volume = solid_volume(&result, SolidId(0), tolerances)
        .map_err(|_| OffsetError::NoCavity { thickness })?;
    if !volume.is_finite() || volume <= tolerances.linear {
        return Err(OffsetError::NoCavity { thickness });
    }
    // A cut that takes nothing away hollows nothing: the walls are too
    // thick for the part, and the inner tool turned inside out has missed
    // it.
    let outer_volume = solid_volume(outer, SolidId(0), tolerances)
        .map_err(|_| OffsetError::NoCavity { thickness })?;
    if volume >= outer_volume - 1.0e-9 * outer_volume.abs().max(1.0) {
        return Err(OffsetError::NoCavity { thickness });
    }
    super::validate_closed_result(&result, tolerances)?;
    Ok(result)
}

fn body_bbox_diagonal(body: &Body) -> f64 {
    let mut min = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut max = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for index in 0..body.topo().len_vertices() as u32 {
        if let Ok(point) = body.point(VertexId(index)) {
            min.x = min.x.min(point.x);
            min.y = min.y.min(point.y);
            min.z = min.z.min(point.z);
            max.x = max.x.max(point.x);
            max.y = max.y.max(point.y);
            max.z = max.z.max(point.z);
        }
    }
    (max - min).norm()
}

fn build_solid_with_displacements(
    body: &Body,
    displacements: &BTreeMap<FaceId, f64>,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    let mut entries = Vec::with_capacity(body.topo().len_faces());
    for index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(index);
        let distance = displacements.get(&face).copied().unwrap_or(0.0);
        entries.push((face, distance));
    }
    if let Some((result, _)) = offset_solid_direct(body, &entries, options, tolerances)? {
        return Ok(result);
    }
    super::offset_faces_impl(body, &entries, options, tolerances, true).map(|(body, _)| body)
}

/// A loop over copied `edges`, run backward where `reverse`.
fn copied_loop(loop_: &Loop, edges: &[EdgeId], reverse: bool) -> Loop {
    let mut uses: Vec<EdgeUse> = loop_
        .uses
        .iter()
        .map(|use_| EdgeUse {
            edge: edges[use_.edge.0 as usize],
            sense: if reverse {
                use_.sense.flipped()
            } else {
                use_.sense
            },
        })
        .collect();
    if reverse {
        uses.reverse();
    }
    Loop { uses }
}

fn copy_body_faces(
    builder: &mut BodyBuilder,
    source: &Body,
    reverse_sense: bool,
    tolerances: &Tolerances,
) -> Result<(Vec<FaceId>, Vec<FaceUse>), OffsetError> {
    let solid = source
        .solid(SolidId(0))
        .map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Solid(SolidId(0)),
        })?;
    if source.topo().len_solids() != 1 || !solid.voids.is_empty() {
        return Err(OffsetError::InvalidResult {
            reason: "copied shell source must have one simple solid",
        });
    }
    let mut vertices = Vec::with_capacity(source.topo().len_vertices());
    for index in 0..source.topo().len_vertices() as u32 {
        let vertex = VertexId(index);
        let point = source
            .point(vertex)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(vertex),
            })?;
        let tol = source.vertex_tolerance(vertex).unwrap_or(tolerances.linear);
        vertices.push(builder.add_vertex_with_tolerance(point, tol));
    }
    let mut edges = Vec::with_capacity(source.topo().len_edges());
    for index in 0..source.topo().len_edges() as u32 {
        let edge = EdgeId(index);
        let geometry = source
            .edge(edge)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let start = source
            .topo()
            .edge_start(edge)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let end = source
            .topo()
            .edge_end(edge)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let mapped_start = vertices[start.0 as usize];
        let mapped_end = vertices[end.0 as usize];
        let mapped = if geometry.degenerated {
            builder
                .add_degenerated_edge(
                    mapped_start,
                    &Tolerances {
                        linear: geometry.tolerance,
                        angular: tolerances.angular,
                    },
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "shell copy edge failed",
                })?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    mapped_start,
                    mapped_end,
                    geometry.tolerance,
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "shell copy edge failed",
                })?
        };
        edges.push(mapped);
    }
    let mut faces = Vec::with_capacity(source.topo().len_faces());
    for index in 0..source.topo().len_faces() as u32 {
        let face = FaceId(index);
        let geometry = source
            .face(face)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
        let loops = source
            .topo()
            .face_loops(face)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?
            .iter()
            .map(|loop_| copied_loop(loop_, &edges, reverse_sense))
            .collect();
        // `sense` states which way the loops run about the surface normal:
        // a face turned inside out turns its loops with it.
        let mapped = builder.add_face_unchecked(
            geometry.surface.clone(),
            geometry.sense ^ reverse_sense,
            loops,
            tolerances,
        );
        builder
            .set_face_window(mapped, geometry.window)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "shell copy window failed",
            })?;
        builder
            .set_face_outer(mapped, geometry.outer.clone())
            .map_err(|_| OffsetError::InvalidResult {
                reason: "shell copy outer failed",
            })?;
        if let Some(internal) = source.topo().face_internal_loops(face) {
            for loop_ in internal {
                let mapped_loop = copied_loop(loop_, &edges, reverse_sense);
                builder
                    .add_internal_loop(mapped, mapped_loop)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "shell copy internal loop failed",
                    })?;
            }
        }
        for pcurve in &geometry.pcurves {
            builder
                .add_face_pcurve_with_sense(
                    mapped,
                    edges[pcurve.edge.0 as usize],
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "shell copy pcurve failed",
                })?;
        }
        faces.push(mapped);
    }
    let face_uses = source
        .topo()
        .shell_faces(solid.shell)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Shell(solid.shell),
        })?
        .iter()
        .map(|use_| FaceUse {
            face: faces[use_.face.0 as usize],
            sense: use_.sense,
        })
        .collect();
    Ok((faces, face_uses))
}

fn combine_solid_with_void(
    outer: &Body,
    cavity: &Body,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    let mut builder = BodyBuilder::new();
    let (_outer_faces, outer_uses) = copy_body_faces(&mut builder, outer, false, tolerances)?;
    let (_cavity_faces, cavity_uses) = copy_body_faces(&mut builder, cavity, true, tolerances)?;
    let shell_tol = Tolerances {
        linear: tolerances.linear,
        angular: tolerances.angular,
    };
    let outer_shell =
        builder
            .add_shell(outer_uses, &shell_tol)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "outer shell construction failed",
            })?;
    let void_shell =
        builder
            .add_shell(cavity_uses, &shell_tol)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "void shell construction failed",
            })?;
    builder
        .add_solid_with_voids(outer_shell, vec![void_shell])
        .map_err(|_| OffsetError::InvalidResult {
            reason: "voided solid construction failed",
        })?;
    let result = builder.build();
    super::validate_closed_result(&result, tolerances)?;
    Ok(result)
}

/// Executes a unified offset specification with the given join/certification
/// options internally.
pub fn offset_by_spec(
    body: &Body,
    spec: &OffsetSpec,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    match spec {
        OffsetSpec::Faces { faces, distance } => {
            if faces.is_empty() {
                super::offset_sheet(body, *distance, options, tolerances)
            } else if faces.len() == 1 {
                super::offset_face(body, faces[0], *distance, options, tolerances)
            } else {
                super::offset_faces_impl(
                    body,
                    faces
                        .iter()
                        .map(|&f| (f, *distance))
                        .collect::<Vec<_>>()
                        .as_slice(),
                    options,
                    tolerances,
                    false,
                )
                .map(|(body, _)| body)
            }
        }
        OffsetSpec::Solid { distance } => super::offset_solid(body, *distance, options, tolerances),
        OffsetSpec::Thicken { faces, d1, d2 } => {
            if !d1.is_finite() || !d2.is_finite() || d2 <= d1 {
                return Err(OffsetError::InvalidInput {
                    reason: "thicken requires finite offsets with d1 < d2",
                });
            }
            thicken_between(body, faces, *d1, *d2, options, tolerances)
        }
        OffsetSpec::Shell {
            open_faces,
            thickness,
            per_face,
            outward,
        } => {
            let shell_options = ShellOptions {
                join: options.join,
                per_face: per_face.clone(),
                nothing_hollowed: NothingHollowed::Refuse,
                outward: *outward,
            };
            shell(body, open_faces, *thickness, &shell_options, tolerances)
        }
        OffsetSpec::PerFace { displacements } => {
            super::offset_per_face(body, displacements, options, tolerances)
        }
    }
}

fn thicken_between(
    body: &Body,
    faces: &[FaceId],
    d1: f64,
    d2: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    if !d1.is_finite() || !d2.is_finite() || d2 <= d1 {
        return Err(OffsetError::InvalidInput {
            reason: "thicken requires finite offsets with d1 < d2",
        });
    }
    let targets: Vec<FaceId> = if faces.is_empty() {
        if body.topo().len_solids() != 0 {
            return Err(OffsetError::InvalidInput {
                reason: "thicken with empty face list expects a sheet body",
            });
        }
        (0..body.topo().len_faces() as u32).map(FaceId).collect()
    } else {
        faces.to_vec()
    };
    if targets.len() == 1 {
        thicken_single_face(body, targets[0], d1, d2, options, tolerances)
    } else {
        thicken_multiple_faces(body, &targets, d1, d2, options, tolerances)
    }
}

struct ApexConeInfo {
    apex: Point3<f64>,
    axis: Vector3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    semi_angle: f64,
    v_base: f64,
    radius: f64,
    cone_face: FaceId,
    plane_face: FaceId,
    base_edge: EdgeId,
    apex_vertex: Option<VertexId>,
}

fn detect_apex_cone(body: &Body, tolerances: &Tolerances) -> Option<ApexConeInfo> {
    if body.topo().len_solids() != 1 || body.topo().len_shells() != 1 {
        return None;
    }
    let solid = body.solid(SolidId(0)).ok()?;
    if !solid.voids.is_empty() || body.topo().len_faces() != 2 {
        return None;
    }
    let mut cone_face = None;
    let mut plane_face = None;
    for index in 0..2u32 {
        let face = FaceId(index);
        let geometry = body.face(face).ok()?;
        match &geometry.surface {
            Surface::Cone(cone) => {
                if cone_face.is_some() {
                    return None;
                }
                cone_face = Some((face, cone.clone()));
            }
            Surface::Plane(plane) => {
                if plane_face.is_some() {
                    return None;
                }
                plane_face = Some((face, plane.clone()));
            }
            _ => return None,
        }
    }
    let (cone_face_id, cone) = cone_face?;
    let (plane_face_id, plane) = plane_face?;
    let semi = cone.semi_angle();
    if !(semi > tolerances.angular && semi < std::f64::consts::FRAC_PI_2 - tolerances.angular) {
        return None;
    }
    let axis = cone.axis();
    let x_dir = cone.x_dir();
    let y_dir = cone.y_dir();
    let z_dir = -axis;
    if x_dir.cross(&y_dir).dot(&z_dir) <= 1.0 - 1.0e-9 {
        return None;
    }
    let base_outward = body.face_outward_normal(plane_face_id, plane.normal());
    if base_outward.dot(&axis) <= 0.999 {
        return None;
    }
    let apex = cone.apex();
    let v_base = (plane.origin() - apex).dot(&axis);
    if !(v_base.is_finite() && v_base > tolerances.linear) {
        return None;
    }
    let radius = v_base * tan(semi);
    if !(radius.is_finite() && radius > tolerances.linear) {
        return None;
    }
    let mut base_edge = None;
    for loop_ in body.topo().face_loops(plane_face_id)? {
        for use_ in &loop_.uses {
            if !body.edge(use_.edge).ok()?.degenerated {
                base_edge = Some(use_.edge);
                break;
            }
        }
        if base_edge.is_some() {
            break;
        }
    }
    let mut apex_vertex = None;
    for loop_ in body.topo().face_loops(cone_face_id)? {
        for use_ in &loop_.uses {
            if let Ok(edge) = body.edge(use_.edge)
                && edge.degenerated
            {
                apex_vertex = body.topo().edge_start(use_.edge);
                break;
            }
        }
        if apex_vertex.is_some() {
            break;
        }
    }
    Some(ApexConeInfo {
        apex,
        axis,
        x_dir,
        y_dir,
        semi_angle: semi,
        v_base,
        radius,
        cone_face: cone_face_id,
        plane_face: plane_face_id,
        base_edge: base_edge?,
        apex_vertex,
    })
}

fn build_rounded_apex_cone(
    info: &ApexConeInfo,
    distance: f64,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    let half_pi = std::f64::consts::FRAC_PI_2;
    let alpha = info.semi_angle;
    let sin_a = sin(alpha);
    let cos_a = cos(alpha);
    let axis = info.axis;
    let z_dir = -axis;
    let x = info.x_dir;
    let y = info.y_dir;
    let base_center = info.apex + axis * info.v_base;
    let radius = info.radius;
    let center0 = base_center + axis * distance;
    let center1 = base_center - axis * (distance * sin_a);
    let radius1 = radius + distance * cos_a;
    let center2 = info.apex - axis * (distance * sin_a);
    let radius2 = distance * cos_a;
    let apex_offset = info.apex - axis * (distance / sin_a);
    let face_tol = tolerances.linear;
    let build_tol = Tolerances {
        linear: face_tol,
        angular: tolerances.angular,
    };
    let mut builder = BodyBuilder::new();
    let add_circle = |builder: &mut BodyBuilder,
                      center: Point3<f64>,
                      circle_x: Vector3<f64>,
                      circle_y: Vector3<f64>,
                      circle_radius: f64|
     -> Result<(VertexId, EdgeId), OffsetError> {
        let circle = Circle3::try_new(center, circle_x, circle_y, circle_radius).map_err(|_| {
            OffsetError::InvalidResult {
                reason: "rounded apex cone circle is invalid",
            }
        })?;
        let vertex = builder.add_vertex_with_tolerance(circle.point(0.0), face_tol);
        let edge = builder
            .add_edge(
                Curve3::Circle(circle),
                (0.0, std::f64::consts::TAU),
                vertex,
                vertex,
                &build_tol,
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "rounded apex cone circle construction failed",
            })?;
        Ok((vertex, edge))
    };
    let (v0, e0) = add_circle(&mut builder, center0, x, y, radius)?;
    let (v1, e1) = add_circle(&mut builder, center1, x, y, radius1)?;
    let (v2, e2) = add_circle(&mut builder, center2, x, y, radius2)?;
    // Base-rim torus seam arc in the meridian plane u = 0.
    let seam_center = base_center + x * radius;
    let torus_seam_circle = Circle3::try_new(seam_center, x, z_dir, distance).map_err(|_| {
        OffsetError::InvalidResult {
            reason: "rounded apex cone torus seam arc is invalid",
        }
    })?;
    let e_tseam = builder
        .add_edge(
            Curve3::Circle(torus_seam_circle),
            (-half_pi, alpha),
            v0,
            v1,
            &build_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "rounded apex cone torus seam construction failed",
        })?;
    // Lateral offset cone seam ruling from the torus tangent circle to the
    // spherical cap tangent circle.
    let p1 = builder
        .peek()
        .point(v1)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "rounded apex cone vertex missing",
        })?;
    let p2 = builder
        .peek()
        .point(v2)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "rounded apex cone vertex missing",
        })?;
    let ruling = p2 - p1;
    let ruling_len = ruling.norm();
    if !(ruling_len.is_finite() && ruling_len > tolerances.linear) {
        return Err(OffsetError::InvalidResult {
            reason: "rounded apex cone seam collapsed",
        });
    }
    let cone_seam_line =
        Line3::try_new(p1, ruling / ruling_len).map_err(|_| OffsetError::InvalidResult {
            reason: "rounded apex cone cone seam invalid",
        })?;
    let e_cseam = builder
        .add_edge(
            Curve3::Line(cone_seam_line),
            (0.0, ruling_len),
            v1,
            v2,
            &build_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "rounded apex cone cone seam construction failed",
        })?;
    // Faces: base disk, base rim torus band, offset cone band, apex sphere cap.
    let base_plane = Plane::try_new(center0, x, y).map_err(|_| OffsetError::InvalidResult {
        reason: "rounded apex cone base plane invalid",
    })?;
    let base_face = builder
        .add_face(
            Surface::Plane(base_plane.clone()),
            false,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: e0,
                    sense: Sense::Reversed,
                }],
            }],
            &build_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "rounded apex cone base face construction failed",
        })?;
    let torus =
        ocad_geom::Torus::try_new(base_center, x, y, z_dir, radius, distance).map_err(|_| {
            OffsetError::InvalidResult {
                reason: "rounded apex cone torus invalid",
            }
        })?;
    let torus_face = builder
        .add_face(
            Surface::Torus(torus),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: e0,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: e_tseam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: e1,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: e_tseam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            &build_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "rounded apex cone torus face construction failed",
        })?;
    let offset_cone =
        ocad_geom::Cone::try_new(apex_offset, axis, x, y, info.semi_angle).map_err(|_| {
            OffsetError::InvalidResult {
                reason: "rounded apex cone lateral cone invalid",
            }
        })?;
    let cone_face = builder
        .add_face(
            Surface::Cone(offset_cone),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: e2,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: e_cseam,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: e1,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: e_cseam,
                        sense: Sense::Forward,
                    },
                ],
            }],
            &build_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "rounded apex cone lateral face construction failed",
        })?;
    let sphere = ocad_geom::Sphere::try_new(info.apex, x, y, z_dir, distance).map_err(|_| {
        OffsetError::InvalidResult {
            reason: "rounded apex cone sphere cap invalid",
        }
    })?;
    let sphere_face = builder
        .add_face(
            Surface::Sphere(sphere),
            true,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: e2,
                    sense: Sense::Forward,
                }],
            }],
            &build_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "rounded apex cone sphere cap construction failed",
        })?;
    // Project edge curves onto the analytic faces so the result is usable
    // by later domain-based queries and booleans.
    let requests = [
        (base_face, Surface::Plane(base_plane), vec![e0]),
        (
            torus_face,
            builder
                .peek()
                .face(torus_face)
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "rounded apex cone torus face missing",
                })?
                .surface
                .clone(),
            vec![e0, e1, e_tseam],
        ),
        (
            cone_face,
            builder
                .peek()
                .face(cone_face)
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "rounded apex cone lateral face missing",
                })?
                .surface
                .clone(),
            vec![e1, e2, e_cseam],
        ),
        (
            sphere_face,
            builder
                .peek()
                .face(sphere_face)
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "rounded apex cone sphere face missing",
                })?
                .surface
                .clone(),
            vec![e2],
        ),
    ];
    for (face_id, surface, edges) in requests {
        for edge in edges {
            let geometry = builder
                .peek()
                .edge(edge)
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "rounded apex cone edge missing",
                })?
                .clone();
            if let Some(image) =
                ocad_topoalgo::project_curve(&surface, &geometry.curve, geometry.range, face_tol)
            {
                builder
                    .add_face_pcurve(face_id, edge, image.curve, geometry.range)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "rounded apex cone pcurve attachment failed",
                    })?;
            }
        }
    }
    let shell = builder
        .add_shell(
            vec![
                FaceUse {
                    face: base_face,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: torus_face,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: cone_face,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: sphere_face,
                    sense: Sense::Forward,
                },
            ],
            &build_tol,
        )
        .map_err(|_| OffsetError::InvalidResult {
            reason: "rounded apex cone shell construction failed",
        })?;
    builder
        .add_solid(shell)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "rounded apex cone solid construction failed",
        })?;
    let result = builder.build();
    super::validate_closed_result(&result, tolerances)?;
    Ok(result)
}

/// Outward rounded solid offset: the sharp offset followed by a constant
/// fillet of the same radius along every convex edge of that offset.
/// The round offset; where the general construction fails on a solid of
/// revolution, its meridian grown in closed form instead.
pub(super) fn offset_solid_round_with_records(
    body: &Body,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<(Body, Vec<OffsetSheetRecord>), OffsetError> {
    match offset_solid_round_general(body, distance, options, tolerances) {
        Err(error) if distance > tolerances.linear => {
            fast_path::attempt(PathId::RevolvedOffset, || {
                super::revolved::grown_revolved(body, distance, tolerances)
            })
            .ok_or(error)
        }
        other => other,
    }
}

fn offset_solid_round_general(
    body: &Body,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<(Body, Vec<OffsetSheetRecord>), OffsetError> {
    if !distance.is_finite() {
        return Err(OffsetError::InvalidInput {
            reason: "round offset distance must be finite",
        });
    }
    if distance < -tolerances.linear {
        if body
            .solid(SolidId(0))
            .is_ok_and(|solid| !solid.voids.is_empty())
        {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Solid(SolidId(0)),
                kind: "round inward join on a voided solid",
            });
        }
        if has_concave_edge(body, tolerances)? {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Solid(SolidId(0)),
                kind: "round inward join with concave edges",
            });
        }
        let sharp_options = OffsetOptions {
            join: OffsetJoin::Sharp,
            certify: options.certify,
        };
        return super::offset_solid_with_records(body, distance, &sharp_options, tolerances);
    }
    if distance <= tolerances.linear {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Solid(SolidId(0)),
            kind: "round join needs a non-zero distance",
        });
    }
    if body
        .solid(SolidId(0))
        .is_ok_and(|solid| !solid.voids.is_empty())
    {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Solid(SolidId(0)),
            kind: "round join on a voided solid",
        });
    }
    if let Some(result) = fast_path::attempt(PathId::DrilledBlockOffset, || {
        super::drilled::grown_drilled(body, distance, options, tolerances)
    }) {
        return Ok(result);
    }
    if let Some(info) = fast_path::attempt(PathId::ApexConeOffset, || {
        detect_apex_cone(body, tolerances)
    }) {
        let result = build_rounded_apex_cone(&info, distance, tolerances)?;
        let mut records = Vec::new();
        for index in 0..result.topo().len_faces() as u32 {
            let output_face = FaceId(index);
            let geometry = result
                .face(output_face)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Face(output_face),
                })?;
            let (source_face, role) = match &geometry.surface {
                Surface::Plane(_) => (
                    info.plane_face,
                    SheetRole::OffsetFace {
                        source: info.plane_face,
                        displacement: distance,
                        class: SheetClass::Regular,
                    },
                ),
                Surface::Torus(_) => (
                    info.cone_face,
                    SheetRole::RoundEdge {
                        edge: info.base_edge,
                    },
                ),
                Surface::Cone(_) => (
                    info.cone_face,
                    SheetRole::OffsetFace {
                        source: info.cone_face,
                        displacement: distance,
                        class: SheetClass::Regular,
                    },
                ),
                Surface::Sphere(_) => (
                    info.cone_face,
                    match info.apex_vertex {
                        Some(vertex) => SheetRole::ApexCap { vertex },
                        None => SheetRole::RoundVertex {
                            vertex: VertexId(0),
                        },
                    },
                ),
                _ => (
                    info.cone_face,
                    SheetRole::OffsetFace {
                        source: info.cone_face,
                        displacement: distance,
                        class: SheetClass::Regular,
                    },
                ),
            };
            records.push(OffsetSheetRecord {
                output_face,
                source_face,
                role,
                accuracy: ocad_geomalgo::OffsetAccuracy::Exact,
                bound: 0.0,
                tolerance: tolerances.linear.max(
                    body.face(source_face)
                        .map(|face| face.tolerance)
                        .unwrap_or(tolerances.linear),
                ),
            });
        }
        return Ok((result, records));
    }
    let sharp_options = OffsetOptions {
        join: OffsetJoin::Sharp,
        certify: options.certify,
    };
    let (sharp, sharp_records) =
        super::offset_solid_with_records(body, distance, &sharp_options, tolerances)?;
    let convex_edges = convex_edges(&sharp, tolerances)?;
    if convex_edges.is_empty() {
        return Ok((sharp, sharp_records));
    }
    if (0..sharp.topo().len_edges() as u32)
        .any(|index| sharp.edge(EdgeId(index)).is_ok_and(|edge| edge.degenerated))
    {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Solid(SolidId(0)),
            kind: "round join at apex or pole edges",
        });
    }
    let rounded = crate::blend::fillet(&sharp, &convex_edges, distance, tolerances)
        .map_err(map_blend_error)?;
    super::validate_closed_result(&rounded, tolerances)?;
    let records = map_round_records(body, &rounded, &sharp, &sharp_records, tolerances)?;
    Ok((rounded, records))
}

fn map_blend_error(error: crate::blend::BlendError) -> OffsetError {
    use crate::blend::BlendError;
    match error {
        BlendError::InvalidInput(_) => OffsetError::UnsupportedGeometry {
            entity: EntityRef::Solid(SolidId(0)),
            kind: "round join input",
        },
        BlendError::Unsupported(_) => OffsetError::UnsupportedGeometry {
            entity: EntityRef::Solid(SolidId(0)),
            kind: "round join geometry",
        },
        BlendError::Degenerate(_) => OffsetError::Collapsed {
            entity: Some(EntityRef::Solid(SolidId(0))),
            distance: 0.0,
            max_safe: 0.0,
        },
        BlendError::InvalidResult(_) => OffsetError::InvalidResult {
            reason: "round join blend failed validation",
        },
        BlendError::Missing => OffsetError::MissingGeometry {
            entity: EntityRef::Solid(SolidId(0)),
        },
    }
}

fn has_concave_edge(body: &Body, tolerances: &Tolerances) -> Result<bool, OffsetError> {
    let mut uses: BTreeMap<EdgeId, Vec<(FaceId, Sense)>> = BTreeMap::new();
    for face_index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(face_index);
        let loops = body
            .topo()
            .face_loops(face)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
        for loop_ in loops {
            for use_ in &loop_.uses {
                uses.entry(use_.edge).or_default().push((face, use_.sense));
            }
        }
    }
    for (edge, entries) in uses {
        if entries.len() != 2 || entries[0].0 == entries[1].0 {
            continue;
        }
        let geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        if geometry.degenerated {
            continue;
        }
        let mid = 0.5 * (geometry.range.0 + geometry.range.1);
        let point = geometry
            .curve
            .point(mid)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let tangent = geometry
            .curve
            .derivative(mid)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let tangent_len = tangent.norm();
        if !(tangent_len.is_finite() && tangent_len > tolerances.linear) {
            continue;
        }
        let tangent = tangent / tangent_len;
        let mut sides = Vec::new();
        for &(face, sense) in &entries {
            let face_geometry = body.face(face).map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
            let natural = super::base_surface_normal(&face_geometry.surface, point, tolerances)?;
            let normal = match &face_geometry.surface {
                Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) => {
                    natural * outward_natural_sign(body, face, face_geometry, tolerances)?
                }
                _ => body.face_outward_normal(face, natural),
            };
            let direction = if sense.is_forward() {
                tangent
            } else {
                -tangent
            };
            sides.push((normal, normal.cross(&direction)));
        }
        if sides.len() != 2 {
            continue;
        }
        let (n1, _) = sides[0];
        let (n2, interior2) = sides[1];
        if n1.cross(&n2).norm() <= tolerances.angular {
            continue;
        }
        if interior2.dot(&n1) >= 0.0 {
            return Ok(true);
        }
    }
    Ok(false)
}

fn convex_edges(body: &Body, tolerances: &Tolerances) -> Result<Vec<EdgeId>, OffsetError> {
    struct Side {
        face: FaceId,
        normal: Vector3<f64>,
        interior: Vector3<f64>,
    }
    let mut uses: BTreeMap<EdgeId, Vec<(FaceId, Sense)>> = BTreeMap::new();
    for face_index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(face_index);
        let loops = body
            .topo()
            .face_loops(face)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
        for loop_ in loops {
            for use_ in &loop_.uses {
                uses.entry(use_.edge).or_default().push((face, use_.sense));
            }
        }
    }
    let mut convex = Vec::new();
    for (edge, entries) in uses {
        if entries.len() != 2 || entries[0].0 == entries[1].0 {
            continue;
        }
        let geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        if geometry.degenerated {
            continue;
        }
        let mid = 0.5 * (geometry.range.0 + geometry.range.1);
        let point = geometry
            .curve
            .point(mid)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let tangent = geometry
            .curve
            .derivative(mid)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let tangent_len = tangent.norm();
        if !(tangent_len.is_finite() && tangent_len > tolerances.linear) {
            continue;
        }
        let tangent = tangent / tangent_len;
        let mut sides: Vec<Side> = Vec::new();
        for &(face, sense) in &entries {
            let face_geometry = body.face(face).map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
            let natural = super::base_surface_normal(&face_geometry.surface, point, tolerances)?;
            let normal = match &face_geometry.surface {
                Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) => {
                    let sign = outward_natural_sign(body, face, face_geometry, tolerances)?;
                    natural * sign
                }
                _ => body.face_outward_normal(face, natural),
            };
            let direction = if sense.is_forward() {
                tangent
            } else {
                -tangent
            };
            sides.push(Side {
                face,
                normal,
                interior: normal.cross(&direction),
            });
        }
        if sides.len() != 2 || sides[0].face == sides[1].face {
            continue;
        }
        let n1 = sides[0].normal;
        let n2 = sides[1].normal;
        if n1.cross(&n2).norm() <= tolerances.angular {
            continue;
        }
        if sides[1].interior.dot(&n1) < 0.0 {
            convex.push(edge);
        }
    }
    convex.sort();
    Ok(convex)
}

fn same_support_surface(a: &Surface, b: &Surface, tolerances: &Tolerances) -> bool {
    let linear = tolerances.linear * 16.0;
    let angular = tolerances.angular.max(1.0e-12);
    match (a, b) {
        (Surface::Plane(pa), Surface::Plane(pb)) => {
            pa.normal().cross(&pb.normal()).norm() <= angular
                && (pa.origin() - pb.origin()).dot(&pb.normal()).abs() <= linear
        }
        (Surface::Cylinder(ca), Surface::Cylinder(cb)) => {
            ca.axis().cross(&cb.axis()).norm() <= angular
                && {
                    let delta = cb.origin() - ca.origin();
                    let perpendicular = delta - ca.axis() * delta.dot(&ca.axis());
                    perpendicular.norm() <= linear
                }
                && (ca.radius() - cb.radius()).abs() <= linear
        }
        (Surface::Cone(a_cone), Surface::Cone(b_cone)) => {
            (a_cone.apex() - b_cone.apex()).norm() <= linear
                && a_cone.axis().cross(&b_cone.axis()).norm() <= angular
                && (a_cone.semi_angle() - b_cone.semi_angle()).abs() <= angular
        }
        (Surface::Sphere(sa), Surface::Sphere(sb)) => {
            (sa.center() - sb.center()).norm() <= linear
                && (sa.radius() - sb.radius()).abs() <= linear
        }
        (Surface::Torus(ta), Surface::Torus(tb)) => {
            (ta.center() - tb.center()).norm() <= linear
                && ta.z_dir().cross(&tb.z_dir()).norm() <= angular
                && (ta.major_radius() - tb.major_radius()).abs() <= linear
                && (ta.minor_radius() - tb.minor_radius()).abs() <= linear
        }
        _ => a == b,
    }
}

fn source_edges_between(
    edge_faces: &BTreeMap<EdgeId, BTreeSet<FaceId>>,
    first: FaceId,
    second: FaceId,
) -> Vec<EdgeId> {
    let mut edges = Vec::new();
    for (&edge, faces) in edge_faces {
        if faces.contains(&first) && faces.contains(&second) {
            edges.push(edge);
        }
    }
    edges
}

fn edge_faces_map(body: &Body) -> BTreeMap<EdgeId, BTreeSet<FaceId>> {
    let mut map: BTreeMap<EdgeId, BTreeSet<FaceId>> = BTreeMap::new();
    for face_index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(face_index);
        let Some(loops) = body.topo().face_loops(face) else {
            continue;
        };
        for loop_ in loops {
            for use_ in &loop_.uses {
                map.entry(use_.edge).or_default().insert(face);
            }
        }
    }
    map
}

fn face_neighbors(body: &Body) -> BTreeMap<FaceId, BTreeSet<FaceId>> {
    let edge_faces = edge_faces_map(body);
    let mut neighbors: BTreeMap<FaceId, BTreeSet<FaceId>> = BTreeMap::new();
    for faces in edge_faces.values() {
        let list: Vec<FaceId> = faces.iter().copied().collect();
        for &face in &list {
            let entry = neighbors.entry(face).or_default();
            for &other in &list {
                if other != face {
                    entry.insert(other);
                }
            }
        }
    }
    neighbors
}

fn edge_endpoints(body: &Body, edge: EdgeId) -> BTreeSet<VertexId> {
    let mut endpoints = BTreeSet::new();
    if let Some(start) = body.topo().edge_start(edge) {
        endpoints.insert(start);
    }
    if let Some(end) = body.topo().edge_end(edge) {
        endpoints.insert(end);
    }
    endpoints
}

fn source_face_tolerance(source: &Body, face: FaceId, tolerances: &Tolerances) -> f64 {
    source
        .face(face)
        .map(|geometry| geometry.tolerance)
        .unwrap_or(tolerances.linear)
        .max(tolerances.linear)
}

fn map_round_records(
    source: &Body,
    rounded: &Body,
    sharp: &Body,
    sharp_records: &[OffsetSheetRecord],
    tolerances: &Tolerances,
) -> Result<Vec<OffsetSheetRecord>, OffsetError> {
    let mut sharp_face_source: BTreeMap<FaceId, FaceId> = BTreeMap::new();
    for record in sharp_records {
        sharp_face_source
            .entry(record.output_face)
            .or_insert(record.source_face);
    }
    let source_edge_faces = edge_faces_map(source);
    let neighbors = face_neighbors(rounded);
    let mut preserved: Vec<Option<OffsetSheetRecord>> = vec![None; rounded.topo().len_faces()];
    let mut matched_sharp: Vec<Option<FaceId>> = vec![None; rounded.topo().len_faces()];
    for face_index in 0..rounded.topo().len_faces() as u32 {
        let face = FaceId(face_index);
        let geometry = rounded
            .face(face)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
        for record in sharp_records {
            let Ok(sharp_geometry) = sharp.face(record.output_face) else {
                continue;
            };
            if same_support_surface(&geometry.surface, &sharp_geometry.surface, tolerances) {
                let mut mapped = record.clone();
                mapped.output_face = face;
                preserved[face_index as usize] = Some(mapped);
                matched_sharp[face_index as usize] = Some(record.output_face);
                break;
            }
        }
    }

    let mut edge_round_faces: BTreeMap<FaceId, (EdgeId, FaceId)> = BTreeMap::new();
    for face_index in 0..rounded.topo().len_faces() as u32 {
        if preserved[face_index as usize].is_some() {
            continue;
        }
        let face = FaceId(face_index);
        let Some(neighbors) = neighbors.get(&face) else {
            continue;
        };
        let mut matched_sources = BTreeSet::new();
        for &neighbor in neighbors {
            if let Some(Some(sharp_face)) = matched_sharp.get(neighbor.0 as usize)
                && let Some(&source_face) = sharp_face_source.get(sharp_face)
            {
                matched_sources.insert(source_face);
            }
        }
        let source_list: Vec<FaceId> = matched_sources.iter().copied().collect();
        let mut candidate_edges = BTreeSet::new();
        for first in 0..source_list.len() {
            for second in (first + 1)..source_list.len() {
                for edge in source_edges_between(
                    &source_edge_faces,
                    source_list[first],
                    source_list[second],
                ) {
                    candidate_edges.insert(edge);
                }
            }
        }
        if candidate_edges.len() == 1
            && let Some(&edge) = candidate_edges.iter().next()
            && let Some(&source_face) = matched_sources.iter().next()
        {
            edge_round_faces.insert(face, (edge, source_face));
        }
    }

    let mut vertex_round_faces: BTreeMap<FaceId, (VertexId, FaceId)> = BTreeMap::new();
    for face_index in 0..rounded.topo().len_faces() as u32 {
        if preserved[face_index as usize].is_some()
            || edge_round_faces.contains_key(&FaceId(face_index))
        {
            continue;
        }
        let face = FaceId(face_index);
        let Some(neighbors) = neighbors.get(&face) else {
            continue;
        };
        let mut incident_edges = BTreeSet::new();
        let mut source_faces = BTreeSet::new();
        for &neighbor in neighbors {
            if let Some(&(edge, source_face)) = edge_round_faces.get(&neighbor) {
                incident_edges.insert(edge);
                source_faces.insert(source_face);
            }
        }
        if incident_edges.is_empty() {
            continue;
        }
        let mut common: Option<BTreeSet<VertexId>> = None;
        for edge in incident_edges {
            let endpoints = edge_endpoints(source, edge);
            common = Some(match common {
                None => endpoints,
                Some(mut current) => {
                    current.retain(|vertex| endpoints.contains(vertex));
                    current
                }
            });
        }
        if let Some(common) = common
            && common.len() == 1
            && let Some(&vertex) = common.iter().next()
            && let Some(&source_face) = source_faces.iter().next()
        {
            vertex_round_faces.insert(face, (vertex, source_face));
        }
    }

    let mut records = Vec::with_capacity(rounded.topo().len_faces());
    for face_index in 0..rounded.topo().len_faces() as u32 {
        let face = FaceId(face_index);
        if let Some(record) = preserved[face_index as usize].clone() {
            records.push(record);
            continue;
        }
        if let Some(&(edge, source_face)) = edge_round_faces.get(&face) {
            records.push(OffsetSheetRecord {
                output_face: face,
                source_face,
                role: SheetRole::RoundEdge { edge },
                accuracy: ocad_geomalgo::OffsetAccuracy::Exact,
                bound: 0.0,
                tolerance: source_face_tolerance(source, source_face, tolerances),
            });
            continue;
        }
        if let Some(&(vertex, source_face)) = vertex_round_faces.get(&face) {
            records.push(OffsetSheetRecord {
                output_face: face,
                source_face,
                role: SheetRole::RoundVertex { vertex },
                accuracy: ocad_geomalgo::OffsetAccuracy::Exact,
                bound: 0.0,
                tolerance: source_face_tolerance(source, source_face, tolerances),
            });
        }
    }
    Ok(records)
}
