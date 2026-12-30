//! Solid slicing by a directed plane, face, or sheet (O-601).
//!
//! Planar tools use a directed halfspace: the positive side of the normal
//! is intersected with the input solid and the negative side is cut away
//! from it, so both halves share the exact cutting plane as the new face.
//! Closed tools split the solid into the material inside and outside the
//! bounded tool volume through intersection and difference. Every result is
//! checked for closed-manifold topology, positive volume, and conservation
//! of the input volume before it is returned.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::{Body, Curve3, ExtrusionSurface, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::Line3;
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, SolidId, VertexId};
use ocad_topoalgo::{PointClass, classify_point, solid_volume};
use thiserror::Error;

use crate::boolean::{BoolError, BoolOp};
use crate::builder::boolean_with_builder;
use crate::offset::EntityRef;

/// How a directed tool surface splits a solid.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Keep {
    /// Keep the positive side of the tool's normal.
    Front,
    /// Keep the negative side of the tool's normal.
    Behind,
    /// Return both sides.
    Both,
}

/// Tool that divides a closed solid into two halves.
#[derive(Debug, Clone)]
pub enum SliceTool<'a> {
    /// An infinite plane through `origin` with the positive side on `normal`.
    Plane {
        /// Point on the cutting plane.
        origin: Point3<f64>,
        /// Positive-side normal.
        normal: Vector3<f64>,
    },
    /// A face of a body; its material outward normal defines the positive side.
    Face {
        /// Body owning the face.
        body: &'a Body,
        /// Cutting face.
        face: FaceId,
    },
    /// A consistently oriented sheet of faces.
    Sheet {
        /// Body owning the sheet faces.
        body: &'a Body,
        /// Selected faces of the sheet.
        faces: Vec<FaceId>,
    },
}

/// Result of slicing one solid.
#[derive(Debug, Clone)]
pub struct SliceResult {
    /// Material on the positive normal side, when requested and nonempty.
    pub front: Option<Body>,
    /// Material on the negative normal side, when requested and nonempty.
    pub behind: Option<Body>,
}

/// Typed slicing failures.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum SliceError {
    /// The input body is not a single closed solid.
    #[error("slice input is not a closed solid")]
    NotSolid,
    /// The tool itself is degenerate or unusable.
    #[error("slice tool is degenerate: {reason}")]
    DegenerateTool {
        /// Short reason.
        reason: &'static str,
    },
    /// The tool misses the solid, touches it only, or ends inside it.
    #[error("slice tool does not divide the solid")]
    ToolDoesNotDivide,
    /// An open wall or non-manifold result was encountered.
    #[error("slice wall is open or non-manifold: {reason}")]
    WallOpenOrNonManifold {
        /// Short reason.
        reason: &'static str,
    },
    /// A referenced geometric entity is missing or cannot be evaluated.
    #[error("slice geometry is missing: {entity:?}")]
    MissingGeometry {
        /// Offending entity.
        entity: EntityRef,
    },
    /// Rebuilt or validated result failed.
    #[error("slice result failed validation: {reason}")]
    InvalidResult {
        /// Short reason.
        reason: &'static str,
    },
}

enum ResolvedTool {
    Plane {
        origin: Point3<f64>,
        normal: Vector3<f64>,
    },
    ClosedSolid(Box<Body>),
    SweptBlock(Box<Body>),
}

/// Slices a closed solid with a directed tool and returns the requested side(s).
///
/// A plane also slices a body of several solids, each by itself.
pub fn slice(
    body: &Body,
    tool: SliceTool<'_>,
    keep: Keep,
    tolerances: &Tolerances,
) -> Result<SliceResult, SliceError> {
    if !tolerances.linear.is_finite()
        || tolerances.linear <= 0.0
        || !tolerances.angular.is_finite()
        || tolerances.angular < 0.0
    {
        return Err(SliceError::InvalidResult {
            reason: "invalid tolerances",
        });
    }
    if let (2.., SliceTool::Plane { origin, normal }) = (body.topo().len_solids(), &tool) {
        return slice_each(body, *origin, *normal, keep, tolerances);
    }
    validate_input_solid(body, tolerances)?;
    let original_volume = total_solid_volume(body, tolerances)?;
    if !(original_volume.is_finite() && original_volume > tolerances.linear) {
        return Err(SliceError::NotSolid);
    }
    let resolved = resolve_tool(body, tool, tolerances)?;
    let (front, behind) = match resolved {
        ResolvedTool::Plane { origin, normal } => plane_split(body, origin, normal, tolerances)?,
        ResolvedTool::ClosedSolid(tool_solid) => closed_tool_split(body, &tool_solid, tolerances)?,
        ResolvedTool::SweptBlock(block) => swept_block_split(body, &block, tolerances)?,
    };
    let scale = body_sample_extent(body, tolerances)?.max(1.0);
    let front_volume = validate_side_volume(&front, scale, tolerances)?;
    let behind_volume = validate_side_volume(&behind, scale, tolerances)?;
    if front_volume <= 0.0 || behind_volume <= 0.0 {
        return Err(SliceError::ToolDoesNotDivide);
    }
    let sum = front_volume + behind_volume;
    let volume_tolerance =
        (tolerances.linear * scale * scale * 16.0).max(original_volume.abs() * 1.0e-9);
    if (sum - original_volume).abs() > volume_tolerance {
        crate::trace!(
            "slice",
            "halves {front_volume} and {behind_volume} of {original_volume}"
        );
        return Err(SliceError::InvalidResult {
            reason: "slice halves do not conserve the input volume",
        });
    }
    let (front, behind) = match keep {
        Keep::Front => (Some(front), None),
        Keep::Behind => (None, Some(behind)),
        Keep::Both => (Some(front), Some(behind)),
    };
    Ok(SliceResult { front, behind })
}

/// Slices each solid of `body` by one plane; a solid the plane misses goes
/// whole to its side.
fn slice_each(
    body: &Body,
    origin: Point3<f64>,
    normal: Vector3<f64>,
    keep: Keep,
    tolerances: &Tolerances,
) -> Result<SliceResult, SliceError> {
    let (mut front, mut behind) = (Vec::new(), Vec::new());
    let mut divided = false;
    let solids = crate::solids::solids_of(body, tolerances).map_err(|_| SliceError::NotSolid)?;
    for solid in solids {
        let tool = SliceTool::Plane { origin, normal };
        match slice(&solid, tool, Keep::Both, tolerances) {
            Ok(halves) => {
                divided = true;
                front.extend(halves.front);
                behind.extend(halves.behind);
            }
            Err(SliceError::ToolDoesNotDivide) => {
                let bounds = ocad_topoalgo::body_bounds(&solid).ok_or(SliceError::NotSolid)?;
                let centre = nalgebra::center(&bounds.min, &bounds.max);
                if (centre - origin).dot(&normal) > 0.0 {
                    front.push(solid);
                } else {
                    behind.push(solid);
                }
            }
            Err(error) => return Err(error),
        }
    }
    if !divided && (front.is_empty() || behind.is_empty()) {
        return Err(SliceError::ToolDoesNotDivide);
    }
    let gathered = |parts: Vec<Body>| {
        if parts.is_empty() {
            return Ok(None);
        }
        crate::solids::gathered(&parts, tolerances)
            .map(Some)
            .map_err(|_| SliceError::InvalidResult {
                reason: "the halves of several solids cannot be put together",
            })
    };
    Ok(SliceResult {
        front: gathered(front)?.filter(|_| keep != Keep::Behind),
        behind: gathered(behind)?.filter(|_| keep != Keep::Front),
    })
}

fn validate_input_solid(body: &Body, _tolerances: &Tolerances) -> Result<(), SliceError> {
    if body.topo().len_solids() != 1 {
        return Err(SliceError::NotSolid);
    }
    if body.solid(SolidId(0)).is_err() || body.topo().len_faces() == 0 {
        return Err(SliceError::NotSolid);
    }
    validate_closed_faces(body)?;
    Ok(())
}

fn validate_closed_faces(body: &Body) -> Result<(), SliceError> {
    let mut uses: BTreeMap<EdgeId, Vec<bool>> = BTreeMap::new();
    for face_index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(face_index);
        for use_ in body.topo().iter_face_edge_uses(face) {
            uses.entry(use_.edge)
                .or_default()
                .push(use_.sense.is_forward());
        }
    }
    for (edge, senses) in uses {
        let geometry = body.edge(edge).map_err(|_| SliceError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        if geometry.degenerated {
            if senses.len() != 1 {
                return Err(SliceError::WallOpenOrNonManifold {
                    reason: "degenerate edge is used more than once",
                });
            }
            continue;
        }
        let forward = senses.iter().filter(|&&sense| sense).count();
        let backward = senses.len() - forward;
        if senses.len() != 2 || forward != 1 || backward != 1 {
            return Err(SliceError::WallOpenOrNonManifold {
                reason: "edge is not used twice with opposite senses",
            });
        }
    }
    Ok(())
}

fn total_solid_volume(body: &Body, tolerances: &Tolerances) -> Result<f64, SliceError> {
    let mut total = 0.0;
    for index in 0..body.topo().len_solids() as u32 {
        let volume = solid_volume(body, SolidId(index), tolerances).map_err(|_| {
            SliceError::InvalidResult {
                reason: "solid volume could not be measured",
            }
        })?;
        if !volume.is_finite() {
            return Err(SliceError::InvalidResult {
                reason: "solid volume is not finite",
            });
        }
        total += volume;
    }
    Ok(total)
}

fn validate_side_volume(
    body: &Body,
    scale: f64,
    tolerances: &Tolerances,
) -> Result<f64, SliceError> {
    if body.topo().len_solids() == 0 || body.topo().len_faces() == 0 {
        return Err(SliceError::ToolDoesNotDivide);
    }
    validate_closed_faces(body)?;
    let volume = total_solid_volume(body, tolerances)?;
    if !(volume.is_finite() && volume > 0.0) {
        return Err(SliceError::ToolDoesNotDivide);
    }
    if volume <= tolerances.linear * scale * scale {
        return Err(SliceError::ToolDoesNotDivide);
    }
    Ok(volume)
}

fn resolve_tool(
    body: &Body,
    tool: SliceTool<'_>,
    tolerances: &Tolerances,
) -> Result<ResolvedTool, SliceError> {
    match tool {
        SliceTool::Plane { origin, normal } => {
            let normal = normalize_plane_normal(normal, tolerances)?;
            if !origin.iter().all(|coordinate| coordinate.is_finite()) {
                return Err(SliceError::DegenerateTool {
                    reason: "plane origin is not finite",
                });
            }
            Ok(ResolvedTool::Plane { origin, normal })
        }
        SliceTool::Face {
            body: tool_body,
            face,
        } => {
            let geometry = tool_body
                .face(face)
                .map_err(|_| SliceError::MissingGeometry {
                    entity: EntityRef::Face(face),
                })?;
            match &geometry.surface {
                Surface::Plane(plane) => {
                    let normal = tool_body.face_outward_normal(face, plane.normal());
                    let normal = normalize_plane_normal(normal, tolerances)?;
                    if !plane
                        .origin()
                        .iter()
                        .all(|coordinate| coordinate.is_finite())
                    {
                        return Err(SliceError::DegenerateTool {
                            reason: "face plane origin is not finite",
                        });
                    }
                    Ok(ResolvedTool::Plane {
                        origin: plane.origin(),
                        normal,
                    })
                }
                _ => {
                    let faces = vec![face];
                    if faces_are_closed(tool_body, &faces) {
                        let solid = closed_tool_solid(tool_body, &faces, tolerances)?;
                        Ok(ResolvedTool::ClosedSolid(Box::new(solid)))
                    } else {
                        validate_sheet_crosses(body, tool_body, &faces, tolerances)?;
                        let block = sweep_sheet_block(body, tool_body, &faces, tolerances)?;
                        Ok(ResolvedTool::SweptBlock(Box::new(block)))
                    }
                }
            }
        }
        SliceTool::Sheet {
            body: tool_body,
            faces,
        } => {
            if faces.is_empty() {
                return Err(SliceError::DegenerateTool {
                    reason: "sheet tool has no faces",
                });
            }
            let mut unique = BTreeSet::new();
            let mut selected = Vec::new();
            for &face in &faces {
                if tool_body.face(face).is_err() {
                    return Err(SliceError::MissingGeometry {
                        entity: EntityRef::Face(face),
                    });
                }
                if unique.insert(face) {
                    selected.push(face);
                }
            }
            if let Some((origin, normal)) = planar_sheet_plane(tool_body, &selected, tolerances)? {
                validate_sheet_crosses(body, tool_body, &selected, tolerances)?;
                return Ok(ResolvedTool::Plane { origin, normal });
            }
            if faces_are_closed(tool_body, &selected) {
                let solid = closed_tool_solid(tool_body, &selected, tolerances)?;
                return Ok(ResolvedTool::ClosedSolid(Box::new(solid)));
            }
            validate_sheet_crosses(body, tool_body, &selected, tolerances)?;
            let block = sweep_sheet_block(body, tool_body, &selected, tolerances)?;
            Ok(ResolvedTool::SweptBlock(Box::new(block)))
        }
    }
}

fn normalize_plane_normal(
    normal: Vector3<f64>,
    tolerances: &Tolerances,
) -> Result<Vector3<f64>, SliceError> {
    if !normal.iter().all(|coordinate| coordinate.is_finite()) {
        return Err(SliceError::DegenerateTool {
            reason: "plane normal is not finite",
        });
    }
    let length = normal.norm();
    if !(length.is_finite() && length > tolerances.angular.max(1.0e-14)) {
        return Err(SliceError::DegenerateTool {
            reason: "plane normal is degenerate",
        });
    }
    Ok(normal / length)
}

type PlaneSpec = (Point3<f64>, Vector3<f64>);

fn planar_sheet_plane(
    tool_body: &Body,
    faces: &[FaceId],
    tolerances: &Tolerances,
) -> Result<Option<PlaneSpec>, SliceError> {
    let mut base_plane = None;
    let mut base_normal = None;
    for &face in faces {
        let geometry = tool_body
            .face(face)
            .map_err(|_| SliceError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
        let Surface::Plane(plane) = &geometry.surface else {
            return Ok(None);
        };
        let normal = normalize_plane_normal(
            tool_body.face_outward_normal(face, plane.normal()),
            tolerances,
        )?;
        match (&base_plane, &base_normal) {
            (None, None) => {
                base_plane = Some(plane.clone());
                base_normal = Some(normal);
            }
            (Some(base), Some(reference)) => {
                let angle_tolerance = tolerances.angular.max(1.0e-10);
                if reference.cross(&normal).norm() > angle_tolerance
                    || reference.dot(&normal) <= 0.0
                {
                    return Err(SliceError::WallOpenOrNonManifold {
                        reason: "sheet faces do not share one direction",
                    });
                }
                let distance = (plane.origin() - base.origin()).dot(reference).abs();
                let face_tol = geometry.tolerance.max(tolerances.linear);
                if distance > face_tol {
                    return Ok(None);
                }
            }
            _ => return Ok(None),
        }
    }
    match (base_plane, base_normal) {
        (Some(plane), Some(normal)) => Ok(Some((plane.origin(), normal))),
        _ => Ok(None),
    }
}

fn validate_sheet_crosses(
    body: &Body,
    tool_body: &Body,
    faces: &[FaceId],
    tolerances: &Tolerances,
) -> Result<(), SliceError> {
    let mut counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for &face in faces {
        let loops = tool_body
            .topo()
            .face_loops(face)
            .ok_or(SliceError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
        for loop_ in loops {
            for use_ in &loop_.uses {
                *counts.entry(use_.edge).or_insert(0) += 1;
            }
        }
    }
    for (edge, count) in counts {
        if count != 1 {
            continue;
        }
        let geometry = tool_body
            .edge(edge)
            .map_err(|_| SliceError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        if geometry.degenerated {
            continue;
        }
        for step in 0..=8 {
            let parameter =
                geometry.range.0 + (geometry.range.1 - geometry.range.0) * step as f64 / 8.0;
            let point = geometry
                .curve
                .point(parameter)
                .map_err(|_| SliceError::InvalidResult {
                    reason: "sheet boundary curve evaluation failed",
                })?;
            match classify_point(body, SolidId(0), point, tolerances) {
                Ok(PointClass::Inside) => return Err(SliceError::ToolDoesNotDivide),
                Ok(_) => {}
                Err(_) => {
                    return Err(SliceError::InvalidResult {
                        reason: "sheet boundary point classification failed",
                    });
                }
            }
        }
    }
    Ok(())
}

fn faces_are_closed(tool_body: &Body, faces: &[FaceId]) -> bool {
    let mut uses: BTreeMap<EdgeId, Vec<bool>> = BTreeMap::new();
    for &face in faces {
        let Some(loops) = tool_body.topo().face_loops(face) else {
            return false;
        };
        for loop_ in loops {
            for use_ in &loop_.uses {
                uses.entry(use_.edge)
                    .or_default()
                    .push(use_.sense.is_forward());
            }
        }
    }
    if uses.is_empty() {
        return false;
    }
    for (edge, senses) in uses {
        let Ok(geometry) = tool_body.edge(edge) else {
            return false;
        };
        if geometry.degenerated {
            if senses.len() != 1 {
                return false;
            }
            continue;
        }
        let forward = senses.iter().filter(|&&sense| sense).count();
        let backward = senses.len() - forward;
        if senses.len() != 2 || forward != 1 || backward != 1 {
            return false;
        }
    }
    true
}

fn closed_tool_solid(
    tool_body: &Body,
    faces: &[FaceId],
    tolerances: &Tolerances,
) -> Result<Body, SliceError> {
    if tool_body.topo().len_solids() == 1 {
        let solid = tool_body
            .solid(SolidId(0))
            .map_err(|_| SliceError::NotSolid)?;
        if !solid.voids.is_empty() {
            return Err(SliceError::NotSolid);
        }
        if let Some(shell_faces) = tool_body.topo().shell_faces(solid.shell) {
            let shell_ids: BTreeSet<FaceId> = shell_faces.iter().map(|use_| use_.face).collect();
            let selected: BTreeSet<FaceId> = faces.iter().copied().collect();
            if !shell_ids.is_empty() && shell_ids.is_subset(&selected) {
                return Ok(tool_body.clone());
            }
        }
    }
    let mut builder = BodyBuilder::new();
    let mut vertices: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    let mut edges: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    let mut new_faces = Vec::with_capacity(faces.len());
    for &face in faces {
        let geometry = tool_body
            .face(face)
            .map_err(|_| SliceError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?
            .clone();
        let loops = tool_body
            .topo()
            .face_loops(face)
            .ok_or(SliceError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?
            .to_vec();
        for loop_ in &loops {
            for use_ in &loop_.uses {
                let edge_geometry = tool_body
                    .edge(use_.edge)
                    .map_err(|_| SliceError::MissingGeometry {
                        entity: EntityRef::Edge(use_.edge),
                    })?
                    .clone();
                let start =
                    tool_body
                        .topo()
                        .edge_start(use_.edge)
                        .ok_or(SliceError::MissingGeometry {
                            entity: EntityRef::Edge(use_.edge),
                        })?;
                let end =
                    tool_body
                        .topo()
                        .edge_end(use_.edge)
                        .ok_or(SliceError::MissingGeometry {
                            entity: EntityRef::Edge(use_.edge),
                        })?;
                if let std::collections::btree_map::Entry::Vacant(slot) = vertices.entry(start) {
                    let point =
                        tool_body
                            .point(start)
                            .map_err(|_| SliceError::MissingGeometry {
                                entity: EntityRef::Vertex(start),
                            })?;
                    let tol = tool_body
                        .vertex_tolerance(start)
                        .unwrap_or(tolerances.linear);
                    slot.insert(builder.add_vertex_with_tolerance(point, tol));
                }
                if let std::collections::btree_map::Entry::Vacant(slot) = vertices.entry(end) {
                    let point = tool_body
                        .point(end)
                        .map_err(|_| SliceError::MissingGeometry {
                            entity: EntityRef::Vertex(end),
                        })?;
                    let tol = tool_body.vertex_tolerance(end).unwrap_or(tolerances.linear);
                    slot.insert(builder.add_vertex_with_tolerance(point, tol));
                }
                if edges.contains_key(&use_.edge) {
                    continue;
                }
                let new_start = vertices[&start];
                let new_end = vertices[&end];
                let edge_tol = edge_geometry
                    .tolerance
                    .max(geometry.tolerance)
                    .max(tolerances.linear);
                let new_edge = if edge_geometry.degenerated {
                    builder
                        .add_degenerated_edge(
                            new_start,
                            &Tolerances {
                                linear: edge_tol,
                                angular: tolerances.angular,
                            },
                        )
                        .map_err(|_| SliceError::InvalidResult {
                            reason: "closed tool degenerate edge failed",
                        })?
                } else {
                    builder
                        .add_edge_unchecked(
                            edge_geometry.curve.clone(),
                            edge_geometry.range,
                            new_start,
                            new_end,
                            edge_tol,
                        )
                        .map_err(|_| SliceError::InvalidResult {
                            reason: "closed tool edge copy failed",
                        })?
                };
                edges.insert(use_.edge, new_edge);
            }
        }
        let mut new_loops = Vec::with_capacity(loops.len());
        for loop_ in &loops {
            let mut uses = Vec::with_capacity(loop_.uses.len());
            for use_ in &loop_.uses {
                uses.push(EdgeUse {
                    edge: *edges.get(&use_.edge).ok_or(SliceError::MissingGeometry {
                        entity: EntityRef::Edge(use_.edge),
                    })?,
                    sense: use_.sense,
                });
            }
            new_loops.push(Loop { uses });
        }
        let face_tol = geometry.tolerance.max(tolerances.linear);
        let new_face = builder.add_face_unchecked(
            geometry.surface.clone(),
            geometry.sense,
            new_loops,
            &Tolerances {
                linear: face_tol,
                angular: tolerances.angular,
            },
        );
        builder
            .set_face_window(new_face, geometry.window)
            .map_err(|_| SliceError::InvalidResult {
                reason: "closed tool window transfer failed",
            })?;
        builder
            .set_face_outer(new_face, geometry.outer.clone())
            .map_err(|_| SliceError::InvalidResult {
                reason: "closed tool outer-loop transfer failed",
            })?;
        if let Some(internal) = tool_body.topo().face_internal_loops(face) {
            for loop_ in internal {
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for use_ in &loop_.uses {
                    uses.push(EdgeUse {
                        edge: *edges.get(&use_.edge).ok_or(SliceError::MissingGeometry {
                            entity: EntityRef::Edge(use_.edge),
                        })?,
                        sense: use_.sense,
                    });
                }
                builder
                    .add_internal_loop(new_face, Loop { uses })
                    .map_err(|_| SliceError::InvalidResult {
                        reason: "closed tool internal loop failed",
                    })?;
            }
        }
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
                .map_err(|_| SliceError::InvalidResult {
                    reason: "closed tool pcurve transfer failed",
                })?;
        }
        new_faces.push(new_face);
    }
    let shell = builder
        .add_shell(
            new_faces
                .into_iter()
                .map(|face| FaceUse {
                    face,
                    sense: Sense::Forward,
                })
                .collect(),
            &Tolerances {
                linear: tolerances.linear,
                angular: tolerances.angular,
            },
        )
        .map_err(|_| SliceError::InvalidResult {
            reason: "closed tool shell failed",
        })?;
    builder
        .add_solid(shell)
        .map_err(|_| SliceError::InvalidResult {
            reason: "closed tool solid failed",
        })?;
    let solid = builder.build();
    validate_closed_faces(&solid)?;
    let volume = total_solid_volume(&solid, tolerances)?;
    if !(volume.is_finite() && volume > 0.0) {
        return Err(SliceError::DegenerateTool {
            reason: "closed tool has no positive volume",
        });
    }
    Ok(solid)
}

fn plane_split(
    body: &Body,
    origin: Point3<f64>,
    normal: Vector3<f64>,
    tolerances: &Tolerances,
) -> Result<(Body, Body), SliceError> {
    let samples = body_sample_points(body, tolerances)?;
    if samples.is_empty() {
        return Err(SliceError::MissingGeometry {
            entity: EntityRef::Solid(SolidId(0)),
        });
    }
    let first = samples[0];
    let anchor = first - normal * (first - origin).dot(&normal);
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
    for &point in &samples {
        let relative = point - anchor;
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
        return Err(SliceError::InvalidResult {
            reason: "slice bounds are not finite",
        });
    }
    if zmax <= tolerances.linear || zmin >= -tolerances.linear {
        return Err(SliceError::ToolDoesNotDivide);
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
        return Err(SliceError::DegenerateTool {
            reason: "slice covering box is degenerate",
        });
    }
    let local_corner = Point3::new(xmin - margin, ymin - margin, 0.0);
    let world_corner = anchor + x_dir * local_corner.x + y_dir * local_corner.y;
    let local_box =
        ocad_build::prim::box_solid([0.0, 0.0, 0.0], width, depth, height).map_err(|_| {
            SliceError::InvalidResult {
                reason: "slice covering box construction failed",
            }
        })?;
    let rotation = Matrix3::from_columns(&[x_dir, y_dir, normal]);
    let motion = ocad_math::Rigid3::new(rotation, world_corner.coords);
    let box_body = ocad_build::transformed_body(&local_box, &motion);
    let front = boolean_with_builder(BoolOp::Common, body, &box_body, tolerances)
        .map_err(map_boolean_error)?;
    let behind = boolean_with_builder(BoolOp::Cut, body, &box_body, tolerances)
        .map_err(map_boolean_error)?;
    Ok((front, behind))
}

fn closed_tool_split(
    body: &Body,
    tool_solid: &Body,
    tolerances: &Tolerances,
) -> Result<(Body, Body), SliceError> {
    if tool_solid.topo().len_solids() != 1 {
        return Err(SliceError::NotSolid);
    }
    validate_closed_faces(tool_solid)?;
    let tool_volume = total_solid_volume(tool_solid, tolerances)?;
    if !(tool_volume.is_finite() && tool_volume > tolerances.linear) {
        return Err(SliceError::DegenerateTool {
            reason: "closed tool has no positive volume",
        });
    }
    let bevel = boolean_with_builder(BoolOp::Common, body, tool_solid, tolerances)
        .map_err(map_boolean_error)?;
    let front = boolean_with_builder(BoolOp::Cut, body, tool_solid, tolerances)
        .map_err(map_boolean_error)?;
    Ok((front, bevel))
}

fn swept_block_split(
    body: &Body,
    block: &Body,
    tolerances: &Tolerances,
) -> Result<(Body, Body), SliceError> {
    if block.topo().len_solids() != 1 {
        return Err(SliceError::DegenerateTool {
            reason: "swept sheet tool is not a closed solid",
        });
    }
    validate_closed_faces(block)?;
    let block_volume = total_solid_volume(block, tolerances)?;
    if !(block_volume.is_finite() && block_volume > tolerances.linear) {
        return Err(SliceError::DegenerateTool {
            reason: "swept sheet tool has no positive volume",
        });
    }
    let front =
        boolean_with_builder(BoolOp::Common, body, block, tolerances).map_err(map_boolean_error)?;
    let behind =
        boolean_with_builder(BoolOp::Cut, body, block, tolerances).map_err(map_boolean_error)?;
    Ok((front, behind))
}

fn sweep_sheet_block(
    input: &Body,
    tool_body: &Body,
    faces: &[FaceId],
    tolerances: &Tolerances,
) -> Result<Body, SliceError> {
    let front = sheet_average_normal(tool_body, faces, tolerances)?;
    let tool_points = selected_faces_sample_points(tool_body, faces, tolerances)?;
    if tool_points.is_empty() {
        return Err(SliceError::MissingGeometry {
            entity: EntityRef::Face(faces[0]),
        });
    }
    let solid_points = body_sample_points(input, tolerances)?;
    if solid_points.is_empty() {
        return Err(SliceError::MissingGeometry {
            entity: EntityRef::Solid(SolidId(0)),
        });
    }
    let mut min = tool_points[0];
    let mut max = tool_points[0];
    for &point in &tool_points {
        min.x = min.x.min(point.x);
        min.y = min.y.min(point.y);
        min.z = min.z.min(point.z);
        max.x = max.x.max(point.x);
        max.y = max.y.max(point.y);
        max.z = max.z.max(point.z);
    }
    let center = Point3::from((min.coords + max.coords) * 0.5);
    let extent = (max - min).norm().max(tolerances.linear * 16.0);
    let reach = solid_points
        .iter()
        .map(|&point| (point - center).norm())
        .fold(0.0_f64, f64::max);
    let margin = 0.25 * extent + tolerances.linear * 16.0;
    let far = reach + extent + margin;
    if !(far.is_finite() && far > tolerances.linear) {
        return Err(SliceError::DegenerateTool {
            reason: "swept sheet distance is degenerate",
        });
    }
    let shift = front * far;
    let motion = ocad_math::Rigid3::new(Matrix3::identity(), shift);
    let mut builder = BodyBuilder::new();
    let source_loops = collect_face_loops(tool_body, faces)?;
    let mut source_vertices = BTreeSet::new();
    let mut source_edges = BTreeSet::new();
    let mut edge_uses: BTreeMap<EdgeId, Vec<Sense>> = BTreeMap::new();
    for loops in &source_loops {
        for loop_ in loops {
            for use_ in &loop_.uses {
                source_edges.insert(use_.edge);
                edge_uses.entry(use_.edge).or_default().push(use_.sense);
                if let Some(start) = tool_body.topo().edge_start(use_.edge) {
                    source_vertices.insert(start);
                }
                if let Some(end) = tool_body.topo().edge_end(use_.edge) {
                    source_vertices.insert(end);
                }
            }
        }
    }
    for (edge, senses) in &edge_uses {
        if senses.len() > 2 {
            return Err(SliceError::WallOpenOrNonManifold {
                reason: "sheet edge is used more than twice",
            });
        }
        if senses.len() == 2 && senses[0] == senses[1] {
            return Err(SliceError::WallOpenOrNonManifold {
                reason: "sheet faces have inconsistent orientation",
            });
        }
        let _ = edge;
    }
    let mut orig_vertices = BTreeMap::new();
    let mut trans_vertices = BTreeMap::new();
    for &vertex in &source_vertices {
        let point = tool_body
            .point(vertex)
            .map_err(|_| SliceError::MissingGeometry {
                entity: EntityRef::Vertex(vertex),
            })?;
        let tol = tool_body
            .vertex_tolerance(vertex)
            .unwrap_or(tolerances.linear);
        orig_vertices.insert(vertex, builder.add_vertex_with_tolerance(point, tol));
        trans_vertices.insert(
            vertex,
            builder.add_vertex_with_tolerance(point + shift, tol),
        );
    }
    let mut orig_edges = BTreeMap::new();
    let mut trans_edges = BTreeMap::new();
    let mut source_edge_geometries = BTreeMap::new();
    for &edge in &source_edges {
        let geometry = tool_body
            .edge(edge)
            .map_err(|_| SliceError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?
            .clone();
        let start = tool_body
            .topo()
            .edge_start(edge)
            .ok_or(SliceError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let end = tool_body
            .topo()
            .edge_end(edge)
            .ok_or(SliceError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let edge_tol = geometry.tolerance.max(tolerances.linear);
        let orig_start = *orig_vertices
            .get(&start)
            .ok_or(SliceError::MissingGeometry {
                entity: EntityRef::Vertex(start),
            })?;
        let orig_end = *orig_vertices.get(&end).ok_or(SliceError::MissingGeometry {
            entity: EntityRef::Vertex(end),
        })?;
        let trans_start = *trans_vertices
            .get(&start)
            .ok_or(SliceError::MissingGeometry {
                entity: EntityRef::Vertex(start),
            })?;
        let trans_end = *trans_vertices
            .get(&end)
            .ok_or(SliceError::MissingGeometry {
                entity: EntityRef::Vertex(end),
            })?;
        let (orig_edge, trans_edge) = if geometry.degenerated {
            (
                builder
                    .add_degenerated_edge(
                        orig_start,
                        &Tolerances {
                            linear: edge_tol,
                            angular: tolerances.angular,
                        },
                    )
                    .map_err(|_| SliceError::InvalidResult {
                        reason: "swept sheet degenerate edge failed",
                    })?,
                builder
                    .add_degenerated_edge(
                        trans_start,
                        &Tolerances {
                            linear: edge_tol,
                            angular: tolerances.angular,
                        },
                    )
                    .map_err(|_| SliceError::InvalidResult {
                        reason: "swept sheet degenerate edge failed",
                    })?,
            )
        } else {
            (
                builder
                    .add_edge_unchecked(
                        geometry.curve.clone(),
                        geometry.range,
                        orig_start,
                        orig_end,
                        edge_tol,
                    )
                    .map_err(|_| SliceError::InvalidResult {
                        reason: "swept sheet edge copy failed",
                    })?,
                builder
                    .add_edge_unchecked(
                        geometry.curve.transformed(&motion),
                        geometry.range,
                        trans_start,
                        trans_end,
                        edge_tol,
                    )
                    .map_err(|_| SliceError::InvalidResult {
                        reason: "swept sheet edge copy failed",
                    })?,
            )
        };
        orig_edges.insert(edge, orig_edge);
        trans_edges.insert(edge, trans_edge);
        source_edge_geometries.insert(edge, geometry);
    }
    let mut block_faces = Vec::new();
    for (&face, loops) in faces.iter().zip(source_loops.iter()) {
        let geometry = tool_body
            .face(face)
            .map_err(|_| SliceError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?
            .clone();
        let effective = crate::boolean::effective_face_sense(tool_body, face);
        let face_tol = geometry.tolerance.max(tolerances.linear);
        let face_tolerances = Tolerances {
            linear: face_tol,
            angular: tolerances.angular,
        };
        let mut orig_loops = Vec::with_capacity(loops.len());
        let mut trans_loops = Vec::with_capacity(loops.len());
        for loop_ in loops {
            let mut orig_uses = Vec::with_capacity(loop_.uses.len());
            for use_ in loop_.uses.iter().rev() {
                orig_uses.push(EdgeUse {
                    edge: *orig_edges
                        .get(&use_.edge)
                        .ok_or(SliceError::MissingGeometry {
                            entity: EntityRef::Edge(use_.edge),
                        })?,
                    sense: use_.sense.flipped(),
                });
            }
            orig_loops.push(Loop { uses: orig_uses });
            let mut trans_uses = Vec::with_capacity(loop_.uses.len());
            for use_ in &loop_.uses {
                trans_uses.push(EdgeUse {
                    edge: *trans_edges
                        .get(&use_.edge)
                        .ok_or(SliceError::MissingGeometry {
                            entity: EntityRef::Edge(use_.edge),
                        })?,
                    sense: use_.sense,
                });
            }
            trans_loops.push(Loop { uses: trans_uses });
        }
        let orig_face = builder.add_face_unchecked(
            geometry.surface.clone(),
            !effective,
            orig_loops,
            &face_tolerances,
        );
        builder
            .set_face_outer(orig_face, geometry.outer.clone())
            .map_err(|_| SliceError::InvalidResult {
                reason: "swept sheet outer-loop transfer failed",
            })?;
        let trans_surface = geometry.surface.transformed(&motion);
        let trans_face =
            builder.add_face_unchecked(trans_surface, effective, trans_loops, &face_tolerances);
        builder
            .set_face_outer(trans_face, geometry.outer.clone())
            .map_err(|_| SliceError::InvalidResult {
                reason: "swept sheet outer-loop transfer failed",
            })?;
        block_faces.push(orig_face);
        block_faces.push(trans_face);
    }
    let mut vertical_edges: BTreeMap<VertexId, EdgeId> = BTreeMap::new();
    for (edge, senses) in &edge_uses {
        if senses.len() != 1 {
            continue;
        }
        let use_sense = senses[0];
        let source_geometry = source_edge_geometries
            .get(edge)
            .ok_or(SliceError::MissingGeometry {
                entity: EntityRef::Edge(*edge),
            })?
            .clone();
        if source_geometry.degenerated {
            continue;
        }
        let start_source =
            tool_body
                .topo()
                .edge_start(*edge)
                .ok_or(SliceError::MissingGeometry {
                    entity: EntityRef::Edge(*edge),
                })?;
        let end_source = tool_body
            .topo()
            .edge_end(*edge)
            .ok_or(SliceError::MissingGeometry {
                entity: EntityRef::Edge(*edge),
            })?;
        let orig_edge = *orig_edges.get(edge).ok_or(SliceError::MissingGeometry {
            entity: EntityRef::Edge(*edge),
        })?;
        let trans_edge = *trans_edges.get(edge).ok_or(SliceError::MissingGeometry {
            entity: EntityRef::Edge(*edge),
        })?;
        let edge_tol = source_geometry.tolerance.max(tolerances.linear);
        let build_tol = Tolerances {
            linear: edge_tol,
            angular: tolerances.angular,
        };
        let loop_uses = if start_source == end_source {
            let vertical = vertical_edge(
                &mut builder,
                tool_body,
                start_source,
                &orig_vertices,
                &trans_vertices,
                front,
                far,
                edge_tol,
                &mut vertical_edges,
            )?;
            vec![
                EdgeUse {
                    edge: orig_edge,
                    sense: use_sense,
                },
                EdgeUse {
                    edge: vertical,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: trans_edge,
                    sense: use_sense.flipped(),
                },
                EdgeUse {
                    edge: vertical,
                    sense: Sense::Reversed,
                },
            ]
        } else {
            let traversal_start = if use_sense.is_forward() {
                start_source
            } else {
                end_source
            };
            let traversal_end = if use_sense.is_forward() {
                end_source
            } else {
                start_source
            };
            let vertical_end = vertical_edge(
                &mut builder,
                tool_body,
                traversal_end,
                &orig_vertices,
                &trans_vertices,
                front,
                far,
                edge_tol,
                &mut vertical_edges,
            )?;
            let vertical_start = vertical_edge(
                &mut builder,
                tool_body,
                traversal_start,
                &orig_vertices,
                &trans_vertices,
                front,
                far,
                edge_tol,
                &mut vertical_edges,
            )?;
            vec![
                EdgeUse {
                    edge: orig_edge,
                    sense: use_sense,
                },
                EdgeUse {
                    edge: vertical_end,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: trans_edge,
                    sense: use_sense.flipped(),
                },
                EdgeUse {
                    edge: vertical_start,
                    sense: Sense::Reversed,
                },
            ]
        };
        let extrusion =
            ExtrusionSurface::try_new(source_geometry.curve.clone(), front).map_err(|_| {
                SliceError::DegenerateTool {
                    reason: "sheet boundary cannot be extruded",
                }
            })?;
        let surface = if let Curve3::Circle(circle) = &source_geometry.curve
            && circle.normal().dot(&front).abs() <= tolerances.angular.max(1.0e-10)
        {
            let plane = ocad_geom::Plane::try_new(circle.center(), circle.x_dir(), circle.y_dir())
                .map_err(|_| SliceError::InvalidResult {
                    reason: "swept sheet circular side plane failed",
                })?;
            Surface::Plane(plane)
        } else if let Some(cylinder) = extrusion.as_cylinder() {
            Surface::Cylinder(cylinder)
        } else if let Some(plane) = extrusion.as_plane() {
            Surface::Plane(plane)
        } else {
            Surface::Extrusion(extrusion)
        };
        let side_face = builder.add_face_unchecked(
            surface,
            use_sense.is_forward(),
            vec![Loop { uses: loop_uses }],
            &build_tol,
        );
        block_faces.push(side_face);
    }
    let shell = builder
        .add_shell(
            block_faces
                .into_iter()
                .map(|face| FaceUse {
                    face,
                    sense: Sense::Forward,
                })
                .collect(),
            &Tolerances {
                linear: tolerances.linear,
                angular: tolerances.angular,
            },
        )
        .map_err(|_| SliceError::InvalidResult {
            reason: "swept sheet block shell failed",
        })?;
    builder
        .add_solid(shell)
        .map_err(|_| SliceError::InvalidResult {
            reason: "swept sheet block solid failed",
        })?;
    let block = builder.build();
    validate_closed_faces(&block)?;
    let volume = total_solid_volume(&block, tolerances)?;
    if !(volume.is_finite() && volume > tolerances.linear) {
        return Err(SliceError::DegenerateTool {
            reason: "swept sheet block has no positive volume",
        });
    }
    Ok(block)
}

#[allow(clippy::too_many_arguments)]
fn vertical_edge(
    builder: &mut BodyBuilder,
    tool_body: &Body,
    source_vertex: VertexId,
    orig_vertices: &BTreeMap<VertexId, VertexId>,
    trans_vertices: &BTreeMap<VertexId, VertexId>,
    front: Vector3<f64>,
    far: f64,
    tolerance: f64,
    cache: &mut BTreeMap<VertexId, EdgeId>,
) -> Result<EdgeId, SliceError> {
    if let Some(&edge) = cache.get(&source_vertex) {
        return Ok(edge);
    }
    let point = tool_body
        .point(source_vertex)
        .map_err(|_| SliceError::MissingGeometry {
            entity: EntityRef::Vertex(source_vertex),
        })?;
    let start = *orig_vertices
        .get(&source_vertex)
        .ok_or(SliceError::MissingGeometry {
            entity: EntityRef::Vertex(source_vertex),
        })?;
    let end = *trans_vertices
        .get(&source_vertex)
        .ok_or(SliceError::MissingGeometry {
            entity: EntityRef::Vertex(source_vertex),
        })?;
    let line = Line3::try_new(point, front).map_err(|_| SliceError::DegenerateTool {
        reason: "sheet sweep direction is degenerate",
    })?;
    let edge = builder
        .add_edge(
            Curve3::Line(line),
            (0.0, far),
            start,
            end,
            &Tolerances {
                linear: tolerance,
                angular: 1.0e-12,
            },
        )
        .map_err(|_| SliceError::InvalidResult {
            reason: "swept sheet vertical edge failed",
        })?;
    cache.insert(source_vertex, edge);
    Ok(edge)
}

fn collect_face_loops(body: &Body, faces: &[FaceId]) -> Result<Vec<Vec<Loop>>, SliceError> {
    let mut all = Vec::with_capacity(faces.len());
    for &face in faces {
        let loops = body
            .topo()
            .face_loops(face)
            .ok_or(SliceError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?
            .to_vec();
        all.push(loops);
    }
    Ok(all)
}

fn selected_faces_sample_points(
    body: &Body,
    faces: &[FaceId],
    tolerances: &Tolerances,
) -> Result<Vec<Point3<f64>>, SliceError> {
    let mut points = Vec::new();
    let mut seen_vertices = BTreeSet::new();
    let mut seen_edges = BTreeSet::new();
    for &face in faces {
        let loops = body
            .topo()
            .face_loops(face)
            .ok_or(SliceError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
        for loop_ in loops {
            for use_ in &loop_.uses {
                if seen_edges.insert(use_.edge) {
                    let geometry =
                        body.edge(use_.edge)
                            .map_err(|_| SliceError::MissingGeometry {
                                entity: EntityRef::Edge(use_.edge),
                            })?;
                    if geometry.degenerated {
                        if let Ok(point) = geometry.curve.point(geometry.range.0) {
                            points.push(point);
                        }
                    } else {
                        for step in 0..=16 {
                            let parameter = geometry.range.0
                                + (geometry.range.1 - geometry.range.0) * step as f64 / 16.0;
                            if let Ok(point) = geometry.curve.point(parameter) {
                                points.push(point);
                            }
                        }
                    }
                }
                for vertex in [
                    body.topo().edge_start(use_.edge),
                    body.topo().edge_end(use_.edge),
                ]
                .into_iter()
                .flatten()
                {
                    if seen_vertices.insert(vertex)
                        && let Ok(point) = body.point(vertex)
                    {
                        points.push(point);
                    }
                }
            }
        }
        let geometry = body.face(face).map_err(|_| SliceError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
        append_face_samples(body, face, &geometry.surface, &mut points)?;
    }
    let _ = tolerances;
    Ok(points)
}

fn sheet_average_normal(
    body: &Body,
    faces: &[FaceId],
    tolerances: &Tolerances,
) -> Result<Vector3<f64>, SliceError> {
    let mut sum = Vector3::zeros();
    for &face in faces {
        let geometry = body.face(face).map_err(|_| SliceError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
        match &geometry.surface {
            Surface::Plane(plane) => {
                let normal = body.face_outward_normal(face, plane.normal());
                if normal.norm() > tolerances.linear {
                    sum += normal.normalize();
                }
            }
            surface => {
                let (u_range, v_range) = match surface {
                    Surface::Cylinder(_) | Surface::Cone(_) => {
                        if let Some((u_range, v_range)) =
                            boundary_uv_extent(body, face, surface, tolerances)
                        {
                            (u_range, v_range)
                        } else {
                            ((f64::NAN, f64::NAN), (f64::NAN, f64::NAN))
                        }
                    }
                    other => {
                        let (u0, u1, v0, v1) = other.uv_bounds();
                        ((u0, u1), (v0, v1))
                    }
                };
                let (u0, u1) = u_range;
                let (v0, v1) = v_range;
                let finite = u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite();
                let mut face_sum = Vector3::zeros();
                if finite {
                    for iu in 0..=5 {
                        let u = u0 + (u1 - u0) * iu as f64 / 5.0;
                        for iv in 0..=5 {
                            let v = v0 + (v1 - v0) * iv as f64 / 5.0;
                            if let Ok((du, dv)) = surface.derivatives(u, v) {
                                let normal = du.cross(&dv);
                                let len = normal.norm();
                                if len.is_finite() && len > tolerances.linear {
                                    let natural = normal / len;
                                    let outward = body.face_outward_normal(face, natural);
                                    if outward.norm() > 0.5 {
                                        face_sum += outward.normalize();
                                    }
                                }
                            }
                        }
                    }
                }
                if face_sum.norm() <= tolerances.linear {
                    let loops =
                        body.topo()
                            .face_loops(face)
                            .ok_or(SliceError::MissingGeometry {
                                entity: EntityRef::Face(face),
                            })?;
                    for loop_ in loops {
                        for use_ in &loop_.uses {
                            let edge =
                                body.edge(use_.edge)
                                    .map_err(|_| SliceError::MissingGeometry {
                                        entity: EntityRef::Edge(use_.edge),
                                    })?;
                            if edge.degenerated {
                                continue;
                            }
                            let mid = 0.5 * (edge.range.0 + edge.range.1);
                            if let Ok(point) = edge.curve.point(mid)
                                && let Ok((u, v)) = ocad_topoalgo::surface_to_uv(surface, point)
                                && let Ok((du, dv)) = surface.derivatives(u, v)
                            {
                                let normal = du.cross(&dv);
                                let len = normal.norm();
                                if len.is_finite() && len > tolerances.linear {
                                    let natural = normal / len;
                                    let outward = body.face_outward_normal(face, natural);
                                    if outward.norm() > 0.5 {
                                        face_sum += outward.normalize();
                                    }
                                }
                            }
                        }
                    }
                }
                sum += face_sum;
            }
        }
    }
    let length = sum.norm();
    if !length.is_finite() || length <= tolerances.angular.max(1.0e-12) {
        return Err(SliceError::DegenerateTool {
            reason: "sheet normals do not define one sweep direction",
        });
    }
    Ok(sum / length)
}

fn boundary_uv_extent(
    body: &Body,
    face: FaceId,
    surface: &Surface,
    tolerances: &Tolerances,
) -> Option<((f64, f64), (f64, f64))> {
    let loops = body.topo().face_loops(face)?;
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    for loop_ in loops {
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).ok()?;
            let samples = if edge.degenerated {
                vec![edge.range.0]
            } else {
                (0..=16)
                    .map(|step| edge.range.0 + (edge.range.1 - edge.range.0) * step as f64 / 16.0)
                    .collect()
            };
            for parameter in samples {
                let Ok(point) = edge.curve.point(parameter) else {
                    continue;
                };
                let Ok((u, v)) = ocad_topoalgo::surface_to_uv(surface, point) else {
                    continue;
                };
                if u.is_finite() && v.is_finite() {
                    u_min = u_min.min(u);
                    u_max = u_max.max(u);
                    v_min = v_min.min(v);
                    v_max = v_max.max(v);
                }
            }
        }
    }
    if !(u_min.is_finite() && u_max.is_finite() && v_min.is_finite() && v_max.is_finite()) {
        return None;
    }
    if (u_max - u_min).abs() <= tolerances.linear && (v_max - v_min).abs() <= tolerances.linear {
        return None;
    }
    Some(((u_min, u_max), (v_min, v_max)))
}

fn append_face_samples(
    body: &Body,
    face: FaceId,
    surface: &Surface,
    points: &mut Vec<Point3<f64>>,
) -> Result<(), SliceError> {
    match surface {
        Surface::Plane(_) => {}
        Surface::Sphere(_) | Surface::Torus(_) => {
            let (u0, u1, v0, v1) = surface.uv_bounds();
            sample_surface_grid(surface, (u0, u1), (v0, v1), (16, 12), points);
        }
        Surface::Cylinder(cylinder) => {
            let (vmin, vmax) = surface_axis_range(body, face, cylinder.axis(), cylinder.origin())?;
            if vmin.is_finite() && vmax.is_finite() {
                sample_surface_grid(
                    surface,
                    (0.0, std::f64::consts::TAU),
                    (vmin, vmax),
                    (16, 8),
                    points,
                );
            }
        }
        Surface::Cone(cone) => {
            let (vmin, vmax) = surface_axis_range(body, face, cone.axis(), cone.apex())?;
            if vmin.is_finite() && vmax.is_finite() {
                sample_surface_grid(
                    surface,
                    (0.0, std::f64::consts::TAU),
                    (vmin, vmax),
                    (16, 8),
                    points,
                );
            }
        }
        Surface::Spline(_) | Surface::Revolution(_) | Surface::Offset(_) => {
            let (u0, u1, v0, v1) = surface.uv_bounds();
            if u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite() {
                sample_surface_grid(surface, (u0, u1), (v0, v1), (8, 8), points);
            }
        }
        Surface::Extrusion(_) => {}
    }
    Ok(())
}

fn map_boolean_error(error: BoolError) -> SliceError {
    crate::trace!("slice", "{error}");
    match error {
        BoolError::Missing => SliceError::MissingGeometry {
            entity: EntityRef::Solid(SolidId(0)),
        },
        BoolError::DegenerateContact(_) => SliceError::ToolDoesNotDivide,
        BoolError::UnsupportedGeometry(_) => SliceError::InvalidResult {
            reason: "slice geometry is not supported by the boolean engine",
        },
        BoolError::Undecidable(_) => SliceError::InvalidResult {
            reason: "slice region classification failed",
        },
        BoolError::InvalidResult(_) => SliceError::InvalidResult {
            reason: "slice boolean rebuild failed",
        },
    }
}

fn body_sample_extent(body: &Body, tolerances: &Tolerances) -> Result<f64, SliceError> {
    let samples = body_sample_points(body, tolerances)?;
    if samples.is_empty() {
        return Ok(0.0);
    }
    let mut min = samples[0];
    let mut max = samples[0];
    for point in samples {
        min.x = min.x.min(point.x);
        min.y = min.y.min(point.y);
        min.z = min.z.min(point.z);
        max.x = max.x.max(point.x);
        max.y = max.y.max(point.y);
        max.z = max.z.max(point.z);
    }
    let diagonal = (max - min).norm();
    Ok(diagonal)
}

fn body_sample_points(
    body: &Body,
    _tolerances: &Tolerances,
) -> Result<Vec<Point3<f64>>, SliceError> {
    let mut points = Vec::new();
    for index in 0..body.topo().len_vertices() as u32 {
        let vertex = VertexId(index);
        points.push(
            body.point(vertex)
                .map_err(|_| SliceError::MissingGeometry {
                    entity: EntityRef::Vertex(vertex),
                })?,
        );
    }
    for index in 0..body.topo().len_edges() as u32 {
        let edge = EdgeId(index);
        let geometry = body.edge(edge).map_err(|_| SliceError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        if geometry.degenerated {
            if let Ok(point) = geometry.curve.point(geometry.range.0) {
                points.push(point);
            }
            continue;
        }
        for step in 0..=16 {
            let parameter =
                geometry.range.0 + (geometry.range.1 - geometry.range.0) * step as f64 / 16.0;
            if let Ok(point) = geometry.curve.point(parameter) {
                points.push(point);
            }
        }
    }
    for index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(index);
        let geometry = body.face(face).map_err(|_| SliceError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
        append_face_samples(body, face, &geometry.surface, &mut points)?;
    }
    Ok(points)
}

fn surface_axis_range(
    body: &Body,
    face: FaceId,
    axis: Vector3<f64>,
    origin: Point3<f64>,
) -> Result<(f64, f64), SliceError> {
    let mut vmin = f64::INFINITY;
    let mut vmax = f64::NEG_INFINITY;
    let loops = body
        .topo()
        .face_loops(face)
        .ok_or(SliceError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
    for loop_ in loops {
        for use_ in &loop_.uses {
            let geometry = body
                .edge(use_.edge)
                .map_err(|_| SliceError::MissingGeometry {
                    entity: EntityRef::Edge(use_.edge),
                })?;
            let samples: Vec<f64> = if geometry.degenerated {
                vec![geometry.range.0]
            } else {
                (0..=16)
                    .map(|step| {
                        geometry.range.0
                            + (geometry.range.1 - geometry.range.0) * step as f64 / 16.0
                    })
                    .collect()
            };
            for parameter in samples {
                if let Ok(point) = geometry.curve.point(parameter) {
                    let v = (point - origin).dot(&axis);
                    vmin = vmin.min(v);
                    vmax = vmax.max(v);
                }
            }
        }
    }
    Ok((vmin, vmax))
}

fn sample_surface_grid(
    surface: &Surface,
    u_range: (f64, f64),
    v_range: (f64, f64),
    steps: (usize, usize),
    points: &mut Vec<Point3<f64>>,
) {
    let (u0, u1) = u_range;
    let (v0, v1) = v_range;
    let (u_steps, v_steps) = steps;
    if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()) {
        return;
    }
    for iu in 0..=u_steps {
        let u = u0 + (u1 - u0) * iu as f64 / u_steps as f64;
        for iv in 0..=v_steps {
            let v = v0 + (v1 - v0) * iv as f64 / v_steps as f64;
            if let Ok(point) = surface.point(u, v) {
                points.push(point);
            }
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::{OffsetJoin, OffsetOptions, offset_face};
    use nalgebra::Matrix3;
    use ocad_build::prim::{box_solid, cone_solid, cylinder_solid, sphere_solid};
    use ocad_topo::{FaceId, SolidId};
    use std::f64::consts::PI;

    fn tols() -> Tolerances {
        Tolerances {
            linear: 1.0e-7,
            angular: 1.0e-12,
        }
    }

    fn volume(body: &Body) -> f64 {
        solid_volume(body, SolidId(0), &tols()).unwrap()
    }

    fn plane_face_with_normal(body: &Body, direction: Vector3<f64>) -> FaceId {
        for index in 0..body.topo().len_faces() as u32 {
            let face = FaceId(index);
            if let Ok(geometry) = body.face(face)
                && let Surface::Plane(plane) = &geometry.surface
            {
                let normal = body.face_outward_normal(face, plane.normal());
                if normal.dot(&direction) > 0.99 {
                    return face;
                }
            }
        }
        panic!("no planar face with the requested normal");
    }

    #[test]
    fn slice_box_by_plane_both_sides_and_keep_modes() {
        let body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let tool = SliceTool::Plane {
            origin: Point3::new(0.0, 0.0, 2.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
        };
        let result = slice(&body, tool.clone(), Keep::Both, &tols()).unwrap();
        let front = result.front.unwrap();
        let behind = result.behind.unwrap();
        let front_volume = volume(&front);
        let behind_volume = volume(&behind);
        assert!(
            (front_volume - 12.0).abs() < 1.0e-6,
            "front volume={front_volume}"
        );
        assert!(
            (behind_volume - 12.0).abs() < 1.0e-6,
            "behind volume={behind_volume}"
        );
        assert!((front_volume + behind_volume - 24.0).abs() < 1.0e-6);
        for index in 0..front.topo().len_vertices() as u32 {
            assert!(front.point(VertexId(index)).unwrap().z >= 2.0 - 1.0e-7);
        }
        for index in 0..behind.topo().len_vertices() as u32 {
            assert!(behind.point(VertexId(index)).unwrap().z <= 2.0 + 1.0e-7);
        }
        let front_has_cap = (0..front.topo().len_faces() as u32).any(|index| {
            let face = FaceId(index);
            let geometry = front.face(face).unwrap();
            if let Surface::Plane(plane) = &geometry.surface {
                let normal = front.face_outward_normal(face, plane.normal());
                (plane.origin().z - 2.0).abs() < 1.0e-7 && normal.z < -0.9
            } else {
                false
            }
        });
        assert!(front_has_cap, "front half needs its negative-normal cap");
        let behind_has_cap = (0..behind.topo().len_faces() as u32).any(|index| {
            let face = FaceId(index);
            let geometry = behind.face(face).unwrap();
            if let Surface::Plane(plane) = &geometry.surface {
                let normal = behind.face_outward_normal(face, plane.normal());
                (plane.origin().z - 2.0).abs() < 1.0e-7 && normal.z > 0.9
            } else {
                false
            }
        });
        assert!(behind_has_cap, "behind half needs its positive-normal cap");

        let only_front = slice(&body, tool.clone(), Keep::Front, &tols()).unwrap();
        assert!(only_front.front.is_some());
        assert!(only_front.behind.is_none());
        let only_behind = slice(&body, tool, Keep::Behind, &tols()).unwrap();
        assert!(only_behind.front.is_none());
        assert!(only_behind.behind.is_some());
    }

    #[test]
    fn slice_rejects_misses_tangencies_degenerate_normals_and_open_inputs() {
        let body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let miss = slice(
            &body,
            SliceTool::Plane {
                origin: Point3::new(0.0, 0.0, 5.0),
                normal: Vector3::new(0.0, 0.0, 1.0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap_err();
        assert!(matches!(miss, SliceError::ToolDoesNotDivide), "{miss:?}");
        let tangent = slice(
            &body,
            SliceTool::Plane {
                origin: Point3::new(0.0, 0.0, 0.0),
                normal: Vector3::new(0.0, 0.0, 1.0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap_err();
        assert!(
            matches!(tangent, SliceError::ToolDoesNotDivide),
            "{tangent:?}"
        );
        let degenerate = slice(
            &body,
            SliceTool::Plane {
                origin: Point3::new(0.0, 0.0, 0.0),
                normal: Vector3::new(0.0, 0.0, 0.0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap_err();
        assert!(
            matches!(degenerate, SliceError::DegenerateTool { .. }),
            "{degenerate:?}"
        );
        let face = plane_face_with_normal(&body, Vector3::new(0.0, 0.0, 1.0));
        let options = OffsetOptions {
            join: OffsetJoin::Sharp,
            certify: false,
        };
        let sheet = offset_face(&body, face, 0.0, &options, &tols()).unwrap();
        let not_solid = slice(
            &sheet,
            SliceTool::Plane {
                origin: Point3::new(0.0, 0.0, 2.0),
                normal: Vector3::new(0.0, 0.0, 1.0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap_err();
        assert!(matches!(not_solid, SliceError::NotSolid), "{not_solid:?}");
    }

    #[test]
    fn slice_analytic_cylinder_sphere_and_cone_preserve_kinds() {
        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        let result = slice(
            &cylinder,
            SliceTool::Plane {
                origin: Point3::new(0.0, 0.0, 2.5),
                normal: Vector3::new(0.0, 0.0, 1.0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap();
        let front = result.front.unwrap();
        let behind = result.behind.unwrap();
        let expected = 10.0 * PI;
        assert!((volume(&front) - expected).abs() < 1.0e-4);
        assert!((volume(&behind) - expected).abs() < 1.0e-4);
        assert!((0..front.topo().len_faces() as u32).any(|index| matches!(
            front.face(FaceId(index)).unwrap().surface,
            Surface::Cylinder(_)
        )));

        let sphere = sphere_solid(2.0).unwrap();
        let result = slice(
            &sphere,
            SliceTool::Plane {
                origin: Point3::new(0.5, 0.0, 0.0),
                normal: Vector3::new(1.0, 0.0, 0.0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap();
        let front = result.front.unwrap();
        let behind = result.behind.unwrap();
        let h = 1.5;
        let front_expected = PI * h * h * (3.0 * 2.0 - h) / 3.0;
        let total = 4.0 / 3.0 * PI * 8.0;
        assert!(
            (volume(&front) - front_expected).abs() < 1.0e-4,
            "front sphere cap volume={} expected={front_expected}",
            volume(&front)
        );
        assert!((volume(&behind) - (total - front_expected)).abs() < 1.0e-4);
        assert!((0..front.topo().len_faces() as u32).any(|index| matches!(
            front.face(FaceId(index)).unwrap().surface,
            Surface::Sphere(_)
        )));

        let cone = cone_solid(2.0, 1.0, 3.0).unwrap();
        let result = slice(
            &cone,
            SliceTool::Plane {
                origin: Point3::new(0.0, 0.0, 1.5),
                normal: Vector3::new(0.0, 0.0, 1.0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap();
        let front = result.front.unwrap();
        let behind = result.behind.unwrap();
        let front_expected = 2.375 * PI;
        assert!(
            (volume(&front) - front_expected).abs() < 1.0e-4,
            "front cone volume={} expected={front_expected}",
            volume(&front)
        );
        assert!((volume(&behind) - (7.0 * PI - front_expected)).abs() < 1.0e-4);
        assert!(
            (0..front.topo().len_faces() as u32).any(|index| matches!(
                front.face(FaceId(index)).unwrap().surface,
                Surface::Cone(_)
            ))
        );
    }

    #[test]
    fn slice_by_planar_face_and_sheet_checks_boundaries() {
        let body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let helper = box_solid([0.0, 0.0, 2.0], 10.0, 10.0, 1.0).unwrap();
        let bottom = plane_face_with_normal(&helper, Vector3::new(0.0, 0.0, -1.0));
        let face_result = slice(
            &body,
            SliceTool::Face {
                body: &helper,
                face: bottom,
            },
            Keep::Both,
            &tols(),
        )
        .unwrap();
        assert!((volume(face_result.front.as_ref().unwrap()) - 12.0).abs() < 1.0e-5);
        assert!((volume(face_result.behind.as_ref().unwrap()) - 12.0).abs() < 1.0e-5);

        let sheet_result = slice(
            &body,
            SliceTool::Sheet {
                body: &helper,
                faces: vec![bottom],
            },
            Keep::Both,
            &tols(),
        )
        .unwrap();
        assert!((volume(sheet_result.front.as_ref().unwrap()) - 12.0).abs() < 1.0e-5);
        assert!((volume(sheet_result.behind.as_ref().unwrap()) - 12.0).abs() < 1.0e-5);

        let small = box_solid([0.5, 1.0, 2.0], 1.0, 1.0, 1.0).unwrap();
        let small_bottom = plane_face_with_normal(&small, Vector3::new(0.0, 0.0, -1.0));
        let error = slice(
            &body,
            SliceTool::Sheet {
                body: &small,
                faces: vec![small_bottom],
            },
            Keep::Both,
            &tols(),
        )
        .unwrap_err();
        assert!(matches!(error, SliceError::ToolDoesNotDivide), "{error:?}");
    }

    #[test]
    fn slice_divides_the_common_part_of_crossing_cylinders() {
        // Solids walled by the spline sections of two cylinders. The first
        // had an edge loose enough (1.4e-3) to misjudge the cut; in the
        // second a face's sampled window fell short of its boundary, and the
        // cut's section loop stayed open there; in the
        // third and fourth a wall's boundary crosses its seam, and its loops
        // were turned the wrong way.
        let turned = |radius: f64, origin: [f64; 3], axes: [[f64; 3]; 3]| {
            let rotation = Matrix3::from_columns(&axes.map(Vector3::from));
            ocad_build::transformed_body(
                &cylinder_solid(radius, 30.0).unwrap(),
                &ocad_math::Rigid3::new(rotation, Vector3::from(origin)),
            )
        };
        let upright = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let cases = [
            (
                2.1607168148032927,
                turned(
                    2.916114924931594,
                    [3.1260475644894816, -5.425303293542028, -16.32875582448873],
                    [
                        [0.9524707535676055, 0.11424812727882626, 0.28239481052533394],
                        [0.0, 0.9270090598526406, -0.3750389352468938],
                        [-0.3046300438209569, 0.3572136172718012, 0.8829490178018418],
                    ],
                ),
                Point3::new(0.0, 0.0, -1.461566466116702),
                Vector3::new(
                    -0.7053738110720449,
                    0.7086065394265626,
                    0.018015519298961558,
                ),
            ),
            (
                3.221728302293296,
                turned(
                    6.718318859715576,
                    [-8.189274338636164, 6.119688626349151, -7.033863475838443],
                    [
                        [0.7234698058744318, 0.4965390966062459, -0.47962523445859806],
                        [0.0, 0.6947505601845384, 0.7192507623376359],
                        [0.6903560240832348, -0.5203562094034465, 0.5026310529078608],
                    ],
                ),
                Point3::origin(),
                Vector3::new(0.9365045566662573, 0.06393210174557194, 0.34477804702406833),
            ),
            (
                4.761326608440553,
                turned(
                    4.3725719246166594,
                    [-2.3231060756156037, -6.2967787115538725, -7.710722226146077],
                    [
                        [
                            0.9562115329871309,
                            -0.18833204946957807,
                            -0.22403246042703187,
                        ],
                        [0.0, 0.7654611797138063, -0.6434820761692963],
                        [0.2926764496545651, 0.6153049825035845, 0.7319428080962764],
                    ],
                ),
                Point3::new(0.0, 0.0, 1.7480040334679936),
                Vector3::new(0.8832472499046806, 0.2366433182859597, 0.40481382813143707),
            ),
            (
                3.87342458604984,
                turned(
                    5.130826554264793,
                    [-1.6980147210202488, 16.914278553551988, -5.831646427192121],
                    [
                        [
                            0.9999167521986173,
                            0.012068252561533281,
                            -0.004565736816764478,
                        ],
                        [
                            -8.673617379884035e-19,
                            0.35384945290698777,
                            0.9353023921050483,
                        ],
                        [
                            0.012903048964059355,
                            -0.9352245302372776,
                            0.3538199957180128,
                        ],
                    ],
                ),
                Point3::new(-0.02697420695671693, 0.0, -0.5243464914219294),
                Vector3::new(
                    -0.022900504133033905,
                    0.7764299704039652,
                    -0.629787319631755,
                ),
            ),
        ];
        for (radius, other, origin, normal) in cases {
            let first = turned(radius, [0.0, 0.0, -15.0], upright);
            let common = boolean_with_builder(BoolOp::Common, &first, &other, &tols()).unwrap();
            // Refused while one quadrature rule spanned a whole wall edge.
            assert!(ocad_topoalgo::centroid(&common, &tols()).is_ok());
            let halves = slice(
                &common,
                SliceTool::Plane { origin, normal },
                Keep::Both,
                &tols(),
            )
            .unwrap();
            let sum = volume(&halves.front.unwrap()) + volume(&halves.behind.unwrap());
            assert!((sum - volume(&common)).abs() < 1.0e-6, "sum {sum}");
        }
    }

    #[test]
    fn slice_oblique_planes_preserve_analytic_surfaces() {
        let box_body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let box_result = slice(
            &box_body,
            SliceTool::Plane {
                origin: Point3::new(1.0, 1.5, 2.0),
                normal: Vector3::new(1.0, 1.0, 1.0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap();
        let front = box_result.front.unwrap();
        let behind = box_result.behind.unwrap();
        assert!((volume(&front) - 12.0).abs() < 1.0e-5);
        assert!((volume(&behind) - 12.0).abs() < 1.0e-5);
        assert!((0..front.topo().len_faces() as u32).all(|index| matches!(
            front.face(FaceId(index)).unwrap().surface,
            Surface::Plane(_)
        )));

        let sphere = sphere_solid(2.0).unwrap();
        let sphere_result = slice(
            &sphere,
            SliceTool::Plane {
                origin: Point3::origin(),
                normal: Vector3::new(1.0, 2.0, 3.0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap();
        let expected = 0.5 * 4.0 / 3.0 * PI * 8.0;
        assert!((volume(&sphere_result.front.unwrap()) - expected).abs() < 1.0e-4);
        assert!((volume(&sphere_result.behind.unwrap()) - expected).abs() < 1.0e-4);

        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        let cylinder_result = slice(
            &cylinder,
            SliceTool::Plane {
                origin: Point3::new(0.0, 0.0, 2.5),
                normal: Vector3::new(1.0, 0.0, 1.0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap();
        let front = cylinder_result.front.unwrap();
        let behind = cylinder_result.behind.unwrap();
        let sum = volume(&front) + volume(&behind);
        assert!(
            (sum - 20.0 * PI).abs() < 1.0e-4,
            "oblique cylinder volume sum={sum}"
        );
        assert!((0..front.topo().len_faces() as u32).any(|index| matches!(
            front.face(FaceId(index)).unwrap().surface,
            Surface::Cylinder(_)
        )));
        assert!((0..behind.topo().len_faces() as u32).any(|index| matches!(
            behind.face(FaceId(index)).unwrap().surface,
            Surface::Cylinder(_)
        )));

        let cone = cone_solid(2.0, 1.0, 3.0).unwrap();
        let cone_result = slice(
            &cone,
            SliceTool::Plane {
                origin: Point3::new(0.0, 0.0, 1.5),
                normal: Vector3::new(0.2, 0.0, 1.0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap();
        let front = cone_result.front.unwrap();
        let behind = cone_result.behind.unwrap();
        let sum = volume(&front) + volume(&behind);
        assert!(
            (sum - 7.0 * PI).abs() < 1.0e-4,
            "oblique cone volume sum={sum}"
        );
        assert!(
            (0..front.topo().len_faces() as u32).any(|index| matches!(
                front.face(FaceId(index)).unwrap().surface,
                Surface::Cone(_)
            ))
        );
    }

    #[test]
    fn slice_closed_tool_inside_box_leaves_a_cavity() {
        let body = box_solid([0.0, 0.0, 0.0], 2.0, 2.0, 2.0).unwrap();
        let sphere = sphere_solid(0.4).unwrap();
        let moved = ocad_build::transformed_body(
            &sphere,
            &ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(1.0, 1.0, 1.0)),
        );
        let result = slice(
            &body,
            SliceTool::Face {
                body: &moved,
                face: FaceId(0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap();
        let front = result.front.unwrap();
        let behind = result.behind.unwrap();
        let inside_expected = 4.0 / 3.0 * PI * 0.4_f64.powi(3);
        assert!(
            (volume(&behind) - inside_expected).abs() < 1.0e-4,
            "inside volume={} expected={inside_expected}",
            volume(&behind)
        );
        assert!(
            (volume(&front) - (8.0 - inside_expected)).abs() < 1.0e-4,
            "outside volume={} expected={}",
            volume(&front),
            8.0 - inside_expected
        );
        assert_eq!(front.solid(SolidId(0)).unwrap().voids.len(), 1);

        let big = sphere_solid(3.0).unwrap();
        let big = ocad_build::transformed_body(
            &big,
            &ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(1.0, 1.0, 1.0)),
        );
        let error = slice(
            &body,
            SliceTool::Face {
                body: &big,
                face: FaceId(0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap_err();
        assert!(matches!(error, SliceError::ToolDoesNotDivide), "{error:?}");
    }

    #[test]
    fn slice_by_nonplanar_cylindrical_sheet_sweeps_a_block() {
        let tolerances = tols();
        let cylinder = ocad_geom::Cylinder::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let surface = Surface::Cylinder(cylinder);
        let half_turn = PI;
        let mut builder = BodyBuilder::new();
        let bl = builder.add_vertex(Point3::new(1.0, 0.0, -2.0));
        let br = builder.add_vertex(Point3::new(-1.0, 0.0, -2.0));
        let tl = builder.add_vertex(Point3::new(1.0, 0.0, 2.0));
        let tr = builder.add_vertex(Point3::new(-1.0, 0.0, 2.0));
        let circle_at = |z: f64| {
            ocad_geom::Circle3::try_new(
                Point3::new(0.0, 0.0, z),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                1.0,
            )
            .unwrap()
        };
        let e_bottom = builder
            .add_edge(
                Curve3::Circle(circle_at(-2.0)),
                (0.0, half_turn),
                bl,
                br,
                &tolerances,
            )
            .unwrap();
        let e_left = builder
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(-1.0, 0.0, -2.0), Vector3::new(0.0, 0.0, 1.0))
                        .unwrap(),
                ),
                (0.0, 4.0),
                br,
                tr,
                &tolerances,
            )
            .unwrap();
        let e_top = builder
            .add_edge(
                Curve3::Circle(circle_at(2.0)),
                (0.0, half_turn),
                tl,
                tr,
                &tolerances,
            )
            .unwrap();
        let e_right = builder
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(1.0, 0.0, -2.0), Vector3::new(0.0, 0.0, 1.0))
                        .unwrap(),
                ),
                (0.0, 4.0),
                bl,
                tl,
                &tolerances,
            )
            .unwrap();
        let face = builder
            .add_face(
                surface.clone(),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_bottom,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_left,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_top,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_right,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tolerances,
            )
            .unwrap();
        for edge in [e_bottom, e_left, e_top, e_right] {
            let geometry = builder.peek().edge(edge).unwrap().clone();
            let image = ocad_topoalgo::project_curve(
                &surface,
                &geometry.curve,
                geometry.range,
                tolerances.linear,
            )
            .unwrap();
            builder
                .add_face_pcurve(face, edge, image.curve, geometry.range)
                .unwrap();
        }
        builder
            .add_shell(
                vec![FaceUse {
                    face,
                    sense: Sense::Forward,
                }],
                &tolerances,
            )
            .unwrap();
        let sheet = builder.build();
        let body = box_solid([-0.5, 0.5, -0.5], 1.0, 1.0, 1.0).unwrap();
        let result = slice(
            &body,
            SliceTool::Sheet {
                body: &sheet,
                faces: vec![face],
            },
            Keep::Both,
            &tols(),
        )
        .unwrap();
        let front = result.front.unwrap();
        let behind = result.behind.unwrap();
        let front_volume = volume(&front);
        let behind_volume = volume(&behind);
        let expected_front = 1.5 - (3.0_f64.sqrt() / 4.0 + PI / 6.0);
        if (front_volume - expected_front).abs() >= 1.0e-4 {
            let direction = sheet_average_normal(&sheet, &[face], &tols()).unwrap();
            let block = sweep_sheet_block(&body, &sheet, &[face], &tols()).unwrap();
            let block_volume = volume(&block);
            panic!(
                "direction={direction:?} front={front_volume} behind={behind_volume} sum={} block={block_volume} block_faces={}",
                front_volume + behind_volume,
                block.topo().len_faces()
            );
        }
        assert!((behind_volume - (1.0 - expected_front)).abs() < 1.0e-4);
        assert!((front_volume + behind_volume - 1.0).abs() < 1.0e-4);
    }

    #[test]
    fn slice_by_closed_sphere_tool_splits_inside_and_outside() {
        let body = box_solid([0.0, 0.0, 0.0], 2.0, 2.0, 2.0).unwrap();
        let sphere = sphere_solid(0.5).unwrap();
        let moved = ocad_build::transformed_body(
            &sphere,
            &ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(2.0, 1.2, 1.3)),
        );
        let result = slice(
            &body,
            SliceTool::Face {
                body: &moved,
                face: FaceId(0),
            },
            Keep::Both,
            &tols(),
        )
        .unwrap();
        let front = result.front.unwrap();
        let behind = result.behind.unwrap();
        let inside_expected = 0.5 * 4.0 / 3.0 * PI * 0.5_f64.powi(3);
        assert!(
            (volume(&behind) - inside_expected).abs() < 1.0e-4,
            "inside volume={} expected={inside_expected}",
            volume(&behind)
        );
        assert!((volume(&front) - (8.0 - inside_expected)).abs() < 1.0e-4);
        assert!((0..behind.topo().len_faces() as u32).any(|index| matches!(
            behind.face(FaceId(index)).unwrap().surface,
            Surface::Sphere(_)
        )));
    }
}
