//! Surface and sheet offsets (O-501): analytic exact offsets, spline working
//! net/sheet construction, and the first sharp-join mitre subset.
//!
//! The first slice maps each selected face through S1 (analytic families keep
//! their surface kind; free-form B-spline faces carry the offset definition
//! with the working-net accuracy record), classifies shared edges as tangent
//! or sharp, and builds the open offset sheet. Planar sharp joins extend and
//! trim both offset planes to their mitre line and solve the boundary vertices
//! from the offset carrier lines; tangent edges keep one shared edge image;
//! free boundaries stay open. All errors are typed and inputs stay untouched.

use ocad_kernel::fast_path::{self, PathId};
use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Matrix3, Point3, Vector3, Vector4};
use ocad_brep::{Body, Curve3, FaceGeometry, OffsetSurface, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{
    AnalyticSurface, BSplineCurve, BSplineSurface, Circle3, Curve2, CurveKind, GeomError, Line3,
    ParamCurve3, Plane, SurfaceMap,
};
use ocad_geomalgo::extrema::{
    CurveCarrier, PairExtrema, SurfaceCarrier, curve_curve as curve_curve_extrema,
};
use ocad_geomalgo::{OffsetAccuracy, OffsetNetError, ParamSurface, offset_bspline};
use ocad_math::Tolerances;
use ocad_math::deterministic::{atan2, cos, sin};
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, ShellId, SolidId, VertexId};
use thiserror::Error;

mod closing;
mod drilled;
mod pipeline;
mod prism_shell;
mod revolved;
mod solid;
pub use solid::{
    NothingHollowed, OffsetSpec, ShellOptions, ThickenSide, offset_by_spec, shell, thicken,
};

/// Join style between offset faces meeting at an edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OffsetJoin {
    /// Extend and trim adjacent offset surfaces to their intersection.
    Sharp,
    /// Rolling-ball connection (not in this slice).
    Round,
}

/// Options for the offset operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OffsetOptions {
    /// Join style used at shared edges.
    pub join: OffsetJoin,
    /// Request certified working nets for free-form faces.
    pub certify: bool,
}

/// Operation kind for [`max_safe_offset`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OffsetKind {
    /// Single-face offset.
    Face,
    /// Whole-sheet offset.
    Sheet,
    /// Solid offset.
    Solid,
    /// Sheet thickening.
    Thicken,
    /// Solid shelling.
    Shell,
}

/// Reference to one geometric entity for typed errors and bindings.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum EntityRef {
    /// Vertex entity.
    Vertex(VertexId),
    /// Edge entity.
    Edge(EdgeId),
    /// Face entity.
    Face(FaceId),
    /// Shell entity.
    Shell(ShellId),
    /// Solid entity.
    Solid(SolidId),
}

/// Regularity class of an analytic offset sheet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SheetClass {
    /// The offset stays regular.
    Regular,
    /// The signed radius crossed zero and the sheet orientation is reversed.
    Inverted,
    /// The offset collapsed to a spine and has no sheet.
    Spine,
}

/// Provenance role of one offset sheet.
#[derive(Debug, Clone, PartialEq)]
pub enum SheetRole {
    /// An input face displaced along its face normal.
    OffsetFace {
        /// Source face.
        source: FaceId,
        /// Signed displacement requested along the face normal.
        displacement: f64,
        /// S1 regularity class.
        class: SheetClass,
    },
    /// Step wall along an input edge.
    StepWall {
        /// Source edge.
        edge: EdgeId,
    },
    /// Spherical cap at an input apex vertex.
    ApexCap {
        /// Source vertex.
        vertex: VertexId,
    },
    /// Rolling-ball edge connection.
    RoundEdge {
        /// Source edge.
        edge: EdgeId,
    },
    /// Rolling-ball vertex connection.
    RoundVertex {
        /// Source vertex.
        vertex: VertexId,
    },
}

/// Source and accuracy record for one output offset face.
#[derive(Debug, Clone, PartialEq)]
pub struct OffsetSheetRecord {
    /// Output face in the result body.
    pub output_face: FaceId,
    /// Source face in the input body.
    pub source_face: FaceId,
    /// S1 role of the sheet.
    pub role: SheetRole,
    /// Accuracy class of the surface representation.
    pub accuracy: OffsetAccuracy,
    /// Certified bound or measured error (zero for exact analytic offsets).
    pub bound: f64,
    /// Result face tolerance.
    pub tolerance: f64,
}

/// Maximum safe offset query result.
#[derive(Debug, Clone, PartialEq)]
pub struct SafeOffset {
    /// Maximum safe distance magnitude along the queried direction.
    pub max_distance: f64,
    /// Entity binding the minimum, when finite.
    pub binding: Option<EntityRef>,
}

/// Typed offset failures.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum OffsetError {
    /// Invalid input argument or unsupported configuration.
    #[error("invalid offset input: {reason}")]
    InvalidInput {
        /// Short reason.
        reason: &'static str,
    },
    /// A geometry family or operation not covered by this slice.
    #[error("offset does not support {kind} on {entity:?}")]
    UnsupportedGeometry {
        /// Offending entity.
        entity: EntityRef,
        /// Geometry/feature kind.
        kind: &'static str,
    },
    /// The offset folds inside the face domain.
    #[error("offset folds at distance {distance}; maximum safe distance is {max_safe}")]
    Folded {
        /// Offending entity, when known.
        entity: Option<EntityRef>,
        /// Signed distance requested.
        distance: f64,
        /// Estimated maximum safe distance.
        max_safe: f64,
    },
    /// The offset collapses to a spine/focal point.
    #[error("offset collapses at distance {distance}; maximum safe distance is {max_safe}")]
    Collapsed {
        /// Offending entity, when known.
        entity: Option<EntityRef>,
        /// Signed distance requested.
        distance: f64,
        /// Estimated maximum safe distance.
        max_safe: f64,
    },
    /// Walls or sheets touch non-manifoldly.
    #[error("offset walls touch")]
    WallsTouch {
        /// Optional face.
        face: Option<FaceId>,
        /// Optional edge.
        edge: Option<EdgeId>,
    },
    /// Shelling left no cavity.
    #[error("shell leaves no cavity at thickness {thickness}")]
    NoCavity {
        /// Requested thickness.
        thickness: f64,
    },
    /// Offset left no material.
    #[error("offset leaves no material at distance {distance}")]
    NoMaterial {
        /// Requested distance.
        distance: f64,
    },
    /// Result broke into multiple components.
    #[error("offset result is disconnected into {components} components")]
    DisconnectedResult {
        /// Component count.
        components: usize,
    },
    /// Vertex could not be resolved consistently.
    #[error("offset vertex {vertex:?} could not be resolved across faces {faces:?}")]
    UnresolvedVertex {
        /// Input vertex.
        vertex: VertexId,
        /// Incident faces with disagreeing solutions.
        faces: Vec<FaceId>,
    },
    /// The offset sheet self-intersects.
    #[error("offset sheet self-intersects")]
    SelfIntersects {
        /// Involved faces.
        faces: [Option<FaceId>; 2],
        /// Optional maximum safe distance.
        max_safe: Option<f64>,
    },
    /// Approximation error exceeds the allowed tolerance.
    #[error("offset approximation bound {bound} on face {face:?} exceeds tolerance {tolerance}")]
    ApproximationExceeded {
        /// Face.
        face: FaceId,
        /// Bound.
        bound: f64,
        /// Allowed tolerance.
        tolerance: f64,
    },
    /// The working net could not be certified.
    #[error("offset on face {face:?} was not certified: {reason}")]
    NotCertified {
        /// Face.
        face: FaceId,
        /// Reason.
        reason: &'static str,
        /// Optional maximum safe distance.
        max_safe: Option<f64>,
    },
    /// Rebuilt result failed validation.
    #[error("offset result failed validation: {reason}")]
    InvalidResult {
        /// Reason.
        reason: &'static str,
    },
    /// Referenced geometry is missing or cannot be evaluated.
    #[error("offset geometry is missing: {entity:?}")]
    MissingGeometry {
        /// Offending entity.
        entity: EntityRef,
    },
}

/// Offsets one face of `body` into an open sheet body.
pub fn offset_face(
    body: &Body,
    face: FaceId,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    offset_face_with_records(body, face, distance, options, tolerances).map(|(body, _)| body)
}

/// Faces of one offset face with their source and accuracy records.
pub fn offset_face_with_records(
    body: &Body,
    face: FaceId,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<(Body, Vec<OffsetSheetRecord>), OffsetError> {
    if (face.0 as usize) >= body.topo().len_faces() {
        return Err(OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        });
    }
    offset_faces_with_records(body, &[face], distance, options, tolerances)
}

/// Offsets every face of a sheet body into an open offset sheet body.
pub fn offset_sheet(
    body: &Body,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    offset_sheet_with_records(body, distance, options, tolerances).map(|(body, _)| body)
}

/// Faces of one sheet offset with their source and accuracy records.
pub fn offset_sheet_with_records(
    body: &Body,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<(Body, Vec<OffsetSheetRecord>), OffsetError> {
    if body.topo().len_solids() != 0 {
        return Err(OffsetError::InvalidInput {
            reason: "offset_sheet expects a sheet body without solids",
        });
    }
    let faces: Vec<FaceId> = (0..body.topo().len_faces() as u32).map(FaceId).collect();
    if faces.is_empty() {
        return Err(OffsetError::InvalidInput {
            reason: "offset_sheet needs at least one face",
        });
    }
    offset_faces_with_records(body, &faces, distance, options, tolerances)
}

/// Offsets every face of a closed analytic solid along its outward normal.
pub fn offset_solid(
    body: &Body,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    if options.join == OffsetJoin::Round {
        return solid::offset_solid_round_with_records(body, distance, options, tolerances)
            .map(|(body, _)| body);
    }
    offset_solid_with_records(body, distance, options, tolerances).map(|(body, _)| body)
}

/// Faces of one solid offset with their source and accuracy records.
pub fn offset_solid_with_records(
    body: &Body,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<(Body, Vec<OffsetSheetRecord>), OffsetError> {
    if options.join == OffsetJoin::Round {
        return solid::offset_solid_round_with_records(body, distance, options, tolerances);
    }
    let data = body
        .solid(SolidId(0))
        .map_err(|_| OffsetError::InvalidInput {
            reason: "offset_solid expects a closed solid body",
        })?;
    if body.topo().len_solids() != 1 {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Solid(SolidId(0)),
            kind: "multiple solids in solid offset",
        });
    }
    let faces = body
        .solid_all_faces(SolidId(0))
        .map_err(|_| OffsetError::InvalidInput {
            reason: "solid has no faces",
        })?
        .iter()
        .map(|use_| use_.face)
        .collect::<Vec<_>>();
    if data.voids.is_empty()
        && let Some(result) =
            solid::offset_solid_planar_envelope(body, distance, options, tolerances)?
    {
        return Ok(result);
    }
    let entries: Vec<(FaceId, f64)> = faces.into_iter().map(|face| (face, distance)).collect();
    if data.voids.is_empty()
        && let Some(result) = solid::offset_solid_direct(body, &entries, options, tolerances)?
    {
        return Ok(result);
    }
    offset_faces_impl(body, &entries, options, tolerances, true)
}

/// Offsets each face independently by its mapped displacement (`0` for absent
/// faces), returning a sheet body or a solid when the input carries a solid.
pub fn offset_per_face(
    body: &Body,
    displacements: &BTreeMap<FaceId, f64>,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    let made = offset_per_face_with_records(body, displacements, options, tolerances);
    // One face that runs into others changes which faces there are.
    let moved: Vec<_> = displacements.iter().filter(|(_, d)| **d != 0.0).collect();
    if let (Err(OffsetError::WallsTouch { .. }), [(face, distance)], OffsetJoin::Sharp) =
        (&made, moved.as_slice(), options.join)
        && let Some(pushed) = crate::push::pushed(body, **face, **distance, tolerances)
    {
        return Ok(pushed);
    }
    if made.is_err()
        && options.join == OffsetJoin::Sharp
        && let Some(closed) = fast_path::attempt(PathId::ClosingOffset, || {
            closing::offset_closing(body, displacements, options, tolerances)
        })
    {
        return Ok(closed);
    }
    made.map(|(body, _)| body)
}

/// Per-face offset with the source-face and generated-entity records of the
/// result faces.
pub fn offset_per_face_with_records(
    body: &Body,
    displacements: &BTreeMap<FaceId, f64>,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<(Body, Vec<OffsetSheetRecord>), OffsetError> {
    let entries: Vec<(FaceId, f64)> = (0..body.topo().len_faces() as u32)
        .map(FaceId)
        .map(|face| (face, displacements.get(&face).copied().unwrap_or(0.0)))
        .collect();
    let make_solid = body.topo().len_solids() != 0;
    if make_solid
        && let Some(result) = solid::offset_solid_direct(body, &entries, options, tolerances)?
    {
        return Ok(result);
    }
    let result = offset_faces_impl(body, &entries, options, tolerances, make_solid);
    // Where a face closes up as all move alike, the faces round it meet.
    let distance = entries.first().map_or(0.0, |&(_, d)| d);
    if result.is_err()
        && body.topo().len_solids() == 1
        && options.join == OffsetJoin::Sharp
        && entries.iter().all(|&(_, d)| d == distance)
    {
        if distance < 0.0
            && let Ok(Some(shrunk)) = pipeline::sharp_shrink(body, -distance, tolerances)
        {
            return Ok(shrunk);
        }
        let turned = fast_path::attempt(PathId::RevolvedOffset, || {
            revolved::grown_revolved(body, distance, tolerances)
        });
        if let Some((turned, records)) = turned
            && records
                .iter()
                .all(|r| matches!(r.role, SheetRole::OffsetFace { .. }))
        {
            return Ok((turned, records));
        }
    }
    result
}

/// Refuses an offset solid with a flat face turned over: its sides passed
/// each other as they moved.
fn check_flat_faces(solid: &Body) -> Result<(), OffsetError> {
    for face in (0..solid.topo().len_faces() as u32).map(FaceId) {
        let geometry = solid.face(face).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
        let Surface::Plane(plane) = &geometry.surface else {
            continue;
        };
        let normal = solid.face_outward_normal(face, plane.normal());
        let loops = solid.topo().face_loops(face).map_or(0, <[_]>::len);
        let area: Option<f64> = (0..loops)
            .map(|k| ocad_topoalgo::domain::planar_loop_area_along(solid, face, k, normal).ok())
            .sum();
        if area.is_some_and(|area| area <= 0.0) {
            return Err(OffsetError::SelfIntersects {
                faces: [Some(face), None],
                max_safe: None,
            });
        }
    }
    Ok(())
}

/// Returns the largest safe offset distance magnitude over the body's faces.
pub fn max_safe_offset(
    body: &Body,
    kind: OffsetKind,
    tolerances: &Tolerances,
) -> Result<SafeOffset, OffsetError> {
    if matches!(kind, OffsetKind::Face | OffsetKind::Sheet) && body.topo().len_solids() != 0 {
        return Err(OffsetError::InvalidInput {
            reason: "face/sheet safe offset expects a sheet body",
        });
    }
    let mut best = f64::INFINITY;
    let mut binding = None;
    for index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(index);
        let Ok(geometry) = body.face(face) else {
            continue;
        };
        let distance = face_surface_safe_distance(&geometry.surface, tolerances);
        if distance.is_finite() && distance < best {
            best = distance;
            binding = Some(EntityRef::Face(face));
        }
    }
    Ok(SafeOffset {
        max_distance: best,
        binding,
    })
}

// ---------------------------------------------------------------------------
// S1 planning
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub(crate) struct FacePlan {
    source_face: FaceId,
    source_geometry: FaceGeometry,
    face_use_sense: Sense,
    surface_distance: f64,
    outward_displacement: f64,
    offset_surface: Surface,
    surface_map: SurfaceMap,
    class: SheetClass,
    tolerance: f64,
    bound: f64,
    accuracy: OffsetAccuracy,
}

fn offset_faces_with_records(
    body: &Body,
    faces: &[FaceId],
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<(Body, Vec<OffsetSheetRecord>), OffsetError> {
    let entries: Vec<(FaceId, f64)> = faces.iter().map(|&face| (face, distance)).collect();
    offset_faces_impl(body, &entries, options, tolerances, false)
}

#[allow(clippy::too_many_arguments)]
pub(super) fn offset_faces_impl(
    body: &Body,
    entries_in: &[(FaceId, f64)],
    options: &OffsetOptions,
    tolerances: &Tolerances,
    make_solid: bool,
) -> Result<(Body, Vec<OffsetSheetRecord>), OffsetError> {
    let faces: Vec<FaceId> = entries_in.iter().map(|&(face, _)| face).collect();
    let distance = entries_in
        .first()
        .map(|&(_, distance)| distance)
        .unwrap_or(0.0);
    if !distance.is_finite() || !tolerances.linear.is_finite() || tolerances.linear <= 0.0 {
        return Err(OffsetError::InvalidInput {
            reason: "distance and tolerance must be finite and tolerance positive",
        });
    }
    if options.join != OffsetJoin::Sharp && !(options.join == OffsetJoin::Round && faces.len() == 1)
    {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(faces[0]),
            kind: "round join",
        });
    }
    let mut unique = BTreeSet::new();
    let mut selected = Vec::new();
    for face in faces {
        if unique.insert(face) {
            selected.push(face);
        }
    }
    let mut distances: BTreeMap<FaceId, f64> = BTreeMap::new();
    for &(face, entry_distance) in entries_in {
        if !entry_distance.is_finite() {
            return Err(OffsetError::InvalidInput {
                reason: "distance and tolerance must be finite and tolerance positive",
            });
        }
        distances.insert(face, entry_distance);
    }
    let plans = selected
        .iter()
        .map(|&face| {
            let entry_distance = *distances.get(&face).ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?;
            plan_face(body, face, entry_distance, options, tolerances)
        })
        .collect::<Result<Vec<_>, _>>()?;
    if make_solid && let Some(plan) = plans.iter().find(|p| p.class == SheetClass::Inverted) {
        return Err(OffsetError::SelfIntersects {
            faces: [Some(plan.source_face), None],
            max_safe: None,
        });
    }
    let (sheet, records) = if plans
        .iter()
        .any(|plan| !matches!(plan.source_geometry.surface, Surface::Plane(_)))
    {
        build_generic_sheet(body, &plans, tolerances)?
    } else {
        let incidences = collect_incidences(body, &plans)?;
        let has_sharp = has_sharp_internal_edge(body, &plans, &incidences, tolerances);
        if has_sharp {
            build_planar_sharp_sheet(body, &plans, tolerances)?
        } else {
            build_generic_sheet(body, &plans, tolerances)?
        }
    };
    if make_solid {
        let outer_output = body
            .solid(SolidId(0))
            .ok()
            .and_then(|data| body.topo().shell_faces(data.shell))
            .and_then(|uses| uses.first())
            .and_then(|use_| {
                records
                    .iter()
                    .find(|record| record.source_face == use_.face)
                    .map(|record| record.output_face)
            });
        let solid = wrap_sheet_as_solid(sheet, tolerances, outer_output)?;
        check_flat_faces(&solid)?;
        Ok((solid, records))
    } else {
        Ok((sheet, records))
    }
}

fn wrap_sheet_as_solid(
    sheet: Body,
    tolerances: &Tolerances,
    outer_face_hint: Option<FaceId>,
) -> Result<Body, OffsetError> {
    if sheet.topo().len_solids() != 0 {
        return Err(OffsetError::InvalidResult {
            reason: "expected a sheet before solid wrapping",
        });
    }
    if sheet.topo().len_shells() == 0 {
        return Err(OffsetError::InvalidResult {
            reason: "offset sheet has no shells",
        });
    }
    let mut builder = BodyBuilder::new();
    let mut vertices = Vec::with_capacity(sheet.topo().len_vertices());
    for index in 0..sheet.topo().len_vertices() as u32 {
        let vertex = VertexId(index);
        let point = sheet
            .point(vertex)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(vertex),
            })?;
        let tol = sheet.vertex_tolerance(vertex).unwrap_or(tolerances.linear);
        vertices.push(builder.add_vertex_with_tolerance(point, tol));
    }
    let mut edges = Vec::with_capacity(sheet.topo().len_edges());
    for index in 0..sheet.topo().len_edges() as u32 {
        let edge = EdgeId(index);
        let geometry = sheet.edge(edge).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        let start = sheet
            .topo()
            .edge_start(edge)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let end = sheet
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
                    reason: "solid edge copy failed",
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
                    reason: "solid edge copy failed",
                })?
        };
        edges.push(mapped);
    }
    let mut faces = Vec::with_capacity(sheet.topo().len_faces());
    for index in 0..sheet.topo().len_faces() as u32 {
        let face = FaceId(index);
        let geometry = sheet.face(face).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?;
        let loops = sheet
            .topo()
            .face_loops(face)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Face(face),
            })?
            .iter()
            .map(|loop_| Loop {
                uses: loop_
                    .uses
                    .iter()
                    .map(|use_| EdgeUse {
                        edge: edges[use_.edge.0 as usize],
                        sense: use_.sense,
                    })
                    .collect(),
            })
            .collect();
        let mapped =
            builder.add_face_unchecked(geometry.surface.clone(), geometry.sense, loops, tolerances);
        builder
            .set_face_window(mapped, geometry.window)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "solid face copy failed",
            })?;
        builder
            .set_face_outer(mapped, geometry.outer.clone())
            .map_err(|_| OffsetError::InvalidResult {
                reason: "solid face copy failed",
            })?;
        if let Some(internal) = sheet.topo().face_internal_loops(face) {
            for loop_ in internal {
                let mapped_loop = Loop {
                    uses: loop_
                        .uses
                        .iter()
                        .map(|use_| EdgeUse {
                            edge: edges[use_.edge.0 as usize],
                            sense: use_.sense,
                        })
                        .collect(),
                };
                builder
                    .add_internal_loop(mapped, mapped_loop)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "solid internal loop copy failed",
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
                    reason: "solid pcurve copy failed",
                })?;
        }
        faces.push(mapped);
    }
    let all_shells: Vec<ShellId> = (0..sheet.topo().len_shells() as u32).map(ShellId).collect();
    let hinted_outer = outer_face_hint.and_then(|face| {
        all_shells.iter().copied().find(|shell| {
            sheet
                .topo()
                .shell_faces(*shell)
                .is_some_and(|uses| uses.iter().any(|use_| use_.face == face))
        })
    });
    let outer_source = if let Some(shell) = hinted_outer {
        shell
    } else {
        let mut shell_volumes: Vec<(ShellId, f64)> = Vec::new();
        for &shell in &all_shells {
            let uses = sheet
                .topo()
                .shell_faces(shell)
                .ok_or(OffsetError::InvalidResult {
                    reason: "sheet shell missing",
                })?;
            let mut volume = 0.0;
            for use_ in uses {
                let contribution = ocad_topoalgo::face_volume(
                    &sheet,
                    &FaceUse {
                        face: use_.face,
                        sense: use_.sense,
                    },
                    tolerances,
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "offset shell volume could not be measured",
                })?;
                volume += contribution;
            }
            shell_volumes.push((shell, volume));
        }
        let (outer, outer_volume) = shell_volumes
            .iter()
            .copied()
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .ok_or(OffsetError::InvalidResult {
                reason: "offset sheet has no shells",
            })?;
        if !outer_volume.is_finite() || outer_volume <= tolerances.linear {
            return Err(OffsetError::DisconnectedResult {
                components: shell_volumes.len(),
            });
        }
        let positive_shells = shell_volumes
            .iter()
            .filter(|(_, volume)| *volume > tolerances.linear)
            .count();
        if positive_shells > 1 {
            return Err(OffsetError::DisconnectedResult {
                components: positive_shells,
            });
        }
        outer
    };
    let mut mapped_shells: BTreeMap<ShellId, ShellId> = BTreeMap::new();
    for &shell in &all_shells {
        let uses = sheet
            .topo()
            .shell_faces(shell)
            .ok_or(OffsetError::InvalidResult {
                reason: "sheet shell missing",
            })?
            .iter()
            .map(|use_| FaceUse {
                face: faces[use_.face.0 as usize],
                sense: use_.sense,
            })
            .collect();
        let shell_tolerance = sheet.shell_tolerance(shell).unwrap_or(tolerances.linear);
        let mapped = builder
            .add_shell(
                uses,
                &Tolerances {
                    linear: shell_tolerance,
                    angular: tolerances.angular,
                },
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "solid shell copy failed",
            })?;
        mapped_shells.insert(shell, mapped);
    }
    let outer_mapped = *mapped_shells
        .get(&outer_source)
        .ok_or(OffsetError::InvalidResult {
            reason: "outer offset shell missing",
        })?;
    let voids: Vec<ShellId> = all_shells
        .iter()
        .filter(|shell| **shell != outer_source)
        .filter_map(|shell| mapped_shells.get(shell).copied())
        .collect();
    builder
        .add_solid_with_voids(outer_mapped, voids)
        .map_err(|_| OffsetError::InvalidResult {
            reason: "solid construction failed",
        })?;
    let body = builder.build();
    validate_closed_result(&body, tolerances)?;
    Ok(body)
}

fn validate_closed_result(body: &Body, tolerances: &Tolerances) -> Result<f64, OffsetError> {
    if body.topo().len_solids() != 1 || body.topo().len_faces() == 0 {
        return Err(OffsetError::InvalidResult {
            reason: "offset solid has no solid or faces",
        });
    }
    let mut uses: BTreeMap<EdgeId, Vec<(FaceId, bool)>> = BTreeMap::new();
    for face_index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(face_index);
        for use_ in body.topo().iter_face_edge_uses(face) {
            uses.entry(use_.edge)
                .or_default()
                .push((face, use_.sense.is_forward()));
        }
    }
    for (edge, entries) in &uses {
        let geometry = body.edge(*edge).map_err(|_| OffsetError::InvalidResult {
            reason: "solid result edge missing",
        })?;
        if geometry.degenerated {
            if entries.len() != 1 {
                return Err(OffsetError::WallsTouch {
                    face: entries.first().map(|(face, _)| *face),
                    edge: Some(*edge),
                });
            }
            continue;
        }
        let forward = entries.iter().filter(|(_, sense)| *sense).count();
        let backward = entries.len() - forward;
        if entries.len() != 2 || forward != 1 || backward != 1 {
            return Err(OffsetError::WallsTouch {
                face: entries.first().map(|(face, _)| *face),
                edge: Some(*edge),
            });
        }
    }
    let volume = ocad_topoalgo::solid_volume(body, SolidId(0), tolerances).map_err(|_| {
        OffsetError::InvalidResult {
            reason: "solid volume could not be measured",
        }
    })?;
    if !volume.is_finite() || volume <= 0.0 {
        return Err(OffsetError::InvalidResult {
            reason: "solid volume is not positive",
        });
    }
    Ok(volume)
}

/// Builds the plan for a swept carrier (an extrusion wall, for example):
/// its offset keeps the exact composition definition, with the fold gate
/// sampled over the profile curvature.
#[allow(clippy::too_many_arguments)]
fn plan_swept_carrier(
    face: FaceId,
    source_geometry: FaceGeometry,
    face_use_sense: Sense,
    surface_distance: f64,
    outward_displacement: f64,
    carrier: Surface,
    tolerances: &Tolerances,
) -> Result<FacePlan, OffsetError> {
    let min_radius = swept_min_curvature_radius(&carrier, tolerances);
    if let Some(radius) = min_radius
        && surface_distance.abs() >= radius - tolerances.linear
    {
        return Err(OffsetError::Folded {
            entity: Some(EntityRef::Face(face)),
            distance: surface_distance,
            max_safe: radius,
        });
    }
    Ok(FacePlan {
        source_face: face,
        tolerance: source_geometry.tolerance,
        source_geometry,
        face_use_sense,
        surface_distance,
        outward_displacement,
        offset_surface: Surface::Offset(Box::new(OffsetSurface {
            basis: carrier,
            distance: surface_distance,
        })),
        surface_map: SurfaceMap::Identity,
        class: SheetClass::Regular,
        bound: 0.0,
        accuracy: OffsetAccuracy::Exact,
    })
}

/// The smallest profile curvature radius of a swept carrier, sampled
/// deterministically over the profile parameter (an estimate for the fold
/// gate; `None` when the profile stays straight or cannot be evaluated).
fn swept_min_curvature_radius(carrier: &Surface, tolerances: &Tolerances) -> Option<f64> {
    // The offset of a swept carrier folds where its profile curvature
    // radius crosses the distance. For an extrusion the profile is the
    // basis curve's perpendicular component; for a revolution it is the
    // meridian (the basis curve itself, rotated — same curvature).
    match carrier {
        Surface::Extrusion(swept) => {
            let dir = swept.dir.try_normalize(1.0e-12)?;
            let (lo, hi) = swept.basis.domain();
            if !(lo.is_finite() && hi.is_finite() && hi > lo) {
                return None;
            }
            swept_profile_radius(&swept.basis, Some(dir), lo, hi, tolerances)
        }
        Surface::Revolution(swept) => {
            let (lo, hi) = swept.basis.domain();
            if !(lo.is_finite() && hi.is_finite() && hi > lo) {
                return None;
            }
            swept_profile_radius(&swept.basis, None, lo, hi, tolerances)
        }
        _ => None,
    }
}

/// The smallest curvature radius of the swept profile over `[lo, hi]`,
/// sampled deterministically. `perpendicular` removes the sweep direction's
/// component (an extrusion profile; a revolution meridian passes `None`).
fn swept_profile_radius(
    basis: &Curve3,
    perpendicular: Option<nalgebra::Vector3<f64>>,
    lo: f64,
    hi: f64,
    tolerances: &Tolerances,
) -> Option<f64> {
    let samples = 65usize;
    let mut min_radius = f64::INFINITY;
    for index in 0..samples {
        let t = lo + (hi - lo) * (index as f64 / (samples - 1) as f64);
        let derivative = basis.derivative(t).ok()?;
        let second = basis.second_derivative(t).ok()?;
        let (d_perp, dd_perp) = match perpendicular {
            Some(dir) => (
                derivative - dir * derivative.dot(&dir),
                second - dir * second.dot(&dir),
            ),
            None => (derivative, second),
        };
        let speed = d_perp.norm();
        if speed <= tolerances.linear {
            // A ruling-parallel profile segment carries no profile curvature.
            continue;
        }
        let curvature = d_perp.cross(&dd_perp).norm() / (speed * speed * speed);
        if !curvature.is_finite() {
            continue;
        }
        if curvature > tolerances.angular {
            min_radius = min_radius.min(1.0 / curvature);
        }
    }
    min_radius.is_finite().then_some(min_radius)
}

/// Builds the spline-face plan over the exact composition carrier with the
/// working net's accuracy record.
#[allow(clippy::too_many_arguments)]
fn spline_face_plan(
    face: FaceId,
    source_geometry: FaceGeometry,
    face_use_sense: Sense,
    surface_distance: f64,
    outward_displacement: f64,
    spline: BSplineSurface,
    bound: f64,
    accuracy: OffsetAccuracy,
) -> FacePlan {
    let tolerance = source_geometry.tolerance.max(bound);
    let offset_surface = Surface::Offset(Box::new(OffsetSurface {
        basis: Surface::Spline(spline),
        distance: surface_distance,
    }));
    FacePlan {
        source_face: face,
        source_geometry,
        face_use_sense,
        surface_distance,
        outward_displacement,
        offset_surface,
        surface_map: SurfaceMap::Identity,
        class: SheetClass::Regular,
        tolerance,
        bound,
        accuracy,
    }
}

fn plan_face(
    body: &Body,
    face: FaceId,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<FacePlan, OffsetError> {
    let source_geometry = body
        .face(face)
        .map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        })?
        .clone();
    let effective_forward = crate::boolean::effective_face_sense(body, face);
    let face_use_sense = face_use_sense(body, face);
    let surface_distance = if effective_forward {
        distance
    } else {
        -distance
    };
    let outward_displacement = distance;
    let source_surface = source_geometry.surface.clone();
    match source_surface {
        Surface::Plane(plane) => plan_analytic(
            face,
            source_geometry,
            face_use_sense,
            surface_distance,
            outward_displacement,
            &AnalyticSurface::Plane(plane),
            tolerances,
        ),
        Surface::Cylinder(surface) => plan_analytic(
            face,
            source_geometry,
            face_use_sense,
            surface_distance,
            outward_displacement,
            &AnalyticSurface::Cylinder(surface),
            tolerances,
        ),
        Surface::Cone(surface) => plan_analytic(
            face,
            source_geometry,
            face_use_sense,
            surface_distance,
            outward_displacement,
            &AnalyticSurface::Cone(surface),
            tolerances,
        ),
        Surface::Sphere(surface) => plan_analytic(
            face,
            source_geometry,
            face_use_sense,
            surface_distance,
            outward_displacement,
            &AnalyticSurface::Sphere(surface),
            tolerances,
        ),
        Surface::Torus(surface) => plan_analytic(
            face,
            source_geometry,
            face_use_sense,
            surface_distance,
            outward_displacement,
            &AnalyticSurface::Torus(surface),
            tolerances,
        ),
        Surface::Extrusion(surface) => {
            let carrier = Surface::Extrusion(surface);
            plan_swept_carrier(
                face,
                source_geometry,
                face_use_sense,
                surface_distance,
                outward_displacement,
                carrier,
                tolerances,
            )
        }
        Surface::Revolution(surface) => {
            let carrier = Surface::Revolution(surface);
            plan_swept_carrier(
                face,
                source_geometry,
                face_use_sense,
                surface_distance,
                outward_displacement,
                carrier,
                tolerances,
            )
        }
        Surface::Spline(spline) => {
            // The exact offset definition is the composition carrier; the
            // working net only produces the accuracy record. A net that ran
            // out of its refinement budget on an otherwise regular surface
            // (regularity was checked before fitting) downgrades the record
            // instead of rejecting the geometry — the reference keeps the
            // offset surface as a carrier and defers approximation.
            match offset_bspline(&spline, surface_distance, tolerances, options.certify) {
                Ok(net) => Ok(spline_face_plan(
                    face,
                    source_geometry,
                    face_use_sense,
                    surface_distance,
                    outward_displacement,
                    spline,
                    net.bound,
                    net.accuracy,
                )),
                Err(OffsetNetError::NotCertified {
                    measured: Some(bound),
                    ..
                }) if !options.certify => Ok(spline_face_plan(
                    face,
                    source_geometry,
                    face_use_sense,
                    surface_distance,
                    outward_displacement,
                    spline,
                    bound,
                    OffsetAccuracy::Uncertified,
                )),
                Err(error) => Err(map_net_error(error, face)),
            }
        }
        _ => Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(face),
            kind: "surface kind",
        }),
    }
}

#[allow(clippy::too_many_arguments)]
fn plan_analytic(
    face: FaceId,
    source_geometry: FaceGeometry,
    face_use_sense: Sense,
    surface_distance: f64,
    outward_displacement: f64,
    analytic: &AnalyticSurface,
    tolerances: &Tolerances,
) -> Result<FacePlan, OffsetError> {
    let offset = ocad_geom::offset_analytic_with_tolerance(analytic, surface_distance, tolerances)
        .map_err(|error| match error {
            ocad_geom::OffsetGeomError::Spine => OffsetError::Collapsed {
                entity: Some(EntityRef::Face(face)),
                distance: surface_distance,
                max_safe: analytic_safe_distance(analytic),
            },
            ocad_geom::OffsetGeomError::SpindleInput => OffsetError::UnsupportedGeometry {
                entity: EntityRef::Face(face),
                kind: "spindle torus",
            },
            _ => OffsetError::InvalidInput {
                reason: "analytic offset evaluation failed",
            },
        })?;
    if offset.is_spine() {
        return Err(OffsetError::Collapsed {
            entity: Some(EntityRef::Face(face)),
            distance: surface_distance,
            max_safe: analytic_safe_distance(analytic),
        });
    }
    if offset.is_spindle() {
        return Err(OffsetError::SelfIntersects {
            faces: [Some(face), None],
            max_safe: Some(analytic_safe_distance(analytic)),
        });
    }
    let class = if offset.is_inverted() {
        SheetClass::Inverted
    } else {
        SheetClass::Regular
    };
    let surface_map =
        ocad_geom::offset_surface_map_with_tolerance(analytic, surface_distance, tolerances)
            .map_err(|_| OffsetError::InvalidInput {
                reason: "analytic offset parameter map failed",
            })?;
    let mapped = offset.into_surface().ok_or(OffsetError::Collapsed {
        entity: Some(EntityRef::Face(face)),
        distance: surface_distance,
        max_safe: analytic_safe_distance(analytic),
    })?;
    let offset_surface = match mapped {
        AnalyticSurface::Plane(p) => Surface::Plane(p),
        AnalyticSurface::Cylinder(c) => Surface::Cylinder(c),
        AnalyticSurface::Cone(c) => Surface::Cone(c),
        AnalyticSurface::Sphere(s) => Surface::Sphere(s),
        AnalyticSurface::Torus(t) => Surface::Torus(t),
    };
    Ok(FacePlan {
        source_face: face,
        tolerance: source_geometry.tolerance,
        source_geometry,
        face_use_sense,
        surface_distance,
        outward_displacement,
        offset_surface,
        surface_map,
        class,
        bound: 0.0,
        accuracy: OffsetAccuracy::Exact,
    })
}

fn map_net_error(error: OffsetNetError, face: FaceId) -> OffsetError {
    match error {
        OffsetNetError::Folded { distance, max_safe } => OffsetError::Folded {
            entity: Some(EntityRef::Face(face)),
            distance,
            max_safe,
        },
        OffsetNetError::Collapsed { distance, max_safe } => OffsetError::Collapsed {
            entity: Some(EntityRef::Face(face)),
            distance,
            max_safe,
        },
        OffsetNetError::NotCertified {
            reason, max_safe, ..
        } => OffsetError::NotCertified {
            face,
            reason,
            max_safe,
        },
        OffsetNetError::InvalidInput { reason } => OffsetError::InvalidInput { reason },
        OffsetNetError::Evaluation => OffsetError::MissingGeometry {
            entity: EntityRef::Face(face),
        },
    }
}

fn face_use_sense(body: &Body, face: FaceId) -> Sense {
    for shell_index in 0..body.topo().len_shells() as u32 {
        let shell = ShellId(shell_index);
        if let Some(uses) = body.topo().shell_faces(shell)
            && let Some(use_) = uses.iter().find(|use_| use_.face == face)
        {
            return use_.sense;
        }
    }
    Sense::Forward
}

fn analytic_safe_distance(surface: &AnalyticSurface) -> f64 {
    match surface {
        AnalyticSurface::Plane(_) => f64::INFINITY,
        AnalyticSurface::Cylinder(c) => c.radius(),
        AnalyticSurface::Sphere(s) => s.radius(),
        AnalyticSurface::Torus(t) => {
            let major = t.major_radius();
            let minor = t.minor_radius();
            if major > minor {
                minor.min(major - minor)
            } else {
                minor
            }
        }
        AnalyticSurface::Cone(_) => ocad_geom::analytic_principal_curvatures(surface, 0.0, 1.0)
            .map(|curvatures| curvatures.min_curvature_radius())
            .unwrap_or(f64::INFINITY),
    }
}

fn face_surface_safe_distance(surface: &Surface, tolerances: &Tolerances) -> f64 {
    match surface {
        Surface::Plane(_) => f64::INFINITY,
        Surface::Cylinder(c) => c.radius(),
        Surface::Sphere(s) => s.radius(),
        Surface::Torus(t) => {
            let major = t.major_radius();
            let minor = t.minor_radius();
            if major > minor {
                minor.min(major - minor)
            } else {
                minor
            }
        }
        Surface::Cone(cone) => {
            let analytic = AnalyticSurface::Cone(cone.clone());
            let mut best = f64::INFINITY;
            for (u, v) in [(0.0, 1.0), (0.0, 2.0)] {
                if let Ok(curvatures) = ocad_geom::analytic_principal_curvatures(&analytic, u, v) {
                    let radius = curvatures.min_curvature_radius();
                    if radius.is_finite() {
                        best = best.min(radius);
                    }
                }
            }
            best
        }
        // Swept carriers: the sampled profile curvature radius (the same
        // deterministic estimate the fold gate uses). Spline and offset
        // carriers keep the unbounded answer until their own curvature
        // sampling slice lands.
        Surface::Extrusion(_) | Surface::Revolution(_) => {
            swept_min_curvature_radius(surface, tolerances).unwrap_or(f64::INFINITY)
        }
        Surface::Spline(_) | Surface::Offset(_) => f64::INFINITY,
    }
    .max(tolerances.linear)
}

// ---------------------------------------------------------------------------
// Incidence and edge classification
// ---------------------------------------------------------------------------

type PcurveCache = BTreeMap<(usize, EdgeId), (Curve2, (f64, f64))>;

#[derive(Debug, Clone, Copy)]
pub(crate) struct Incidence {
    plan_index: usize,
    use_sense: Sense,
}

fn collect_incidences(
    body: &Body,
    plans: &[FacePlan],
) -> Result<BTreeMap<EdgeId, Vec<Incidence>>, OffsetError> {
    let mut map: BTreeMap<EdgeId, Vec<Incidence>> = BTreeMap::new();
    for (plan_index, plan) in plans.iter().enumerate() {
        let loops =
            body.topo()
                .face_loops(plan.source_face)
                .ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(plan.source_face),
                })?;
        for loop_ in loops {
            for use_ in &loop_.uses {
                map.entry(use_.edge).or_default().push(Incidence {
                    plan_index,
                    use_sense: use_.sense,
                });
            }
        }
    }
    for (edge, entries) in &map {
        let distinct_faces: BTreeSet<usize> =
            entries.iter().map(|entry| entry.plan_index).collect();
        if distinct_faces.len() > 2 {
            return Err(OffsetError::InvalidInput {
                reason: "edge is shared by more than two selected faces",
            });
        }
        if entries.len() == 2 && entries[0].use_sense == entries[1].use_sense {
            let _ = edge;
            return Err(OffsetError::InvalidInput {
                reason: "sheet faces have inconsistent orientation",
            });
        }
        if entries.iter().any(|entry| entry.plan_index >= plans.len()) {
            return Err(OffsetError::InvalidInput {
                reason: "internal incidence mismatch",
            });
        }
    }
    for entries in map.values() {
        if entries.len() > 2 {
            let is_same_face_seam = entries
                .iter()
                .all(|entry| entry.plan_index == entries[0].plan_index);
            if !is_same_face_seam {
                return Err(OffsetError::InvalidInput {
                    reason: "non-manifold edge use in sheet",
                });
            }
        }
    }
    Ok(map)
}

fn has_sharp_internal_edge(
    body: &Body,
    plans: &[FacePlan],
    incidences: &BTreeMap<EdgeId, Vec<Incidence>>,
    tolerances: &Tolerances,
) -> bool {
    for (edge, entries) in incidences {
        let faces: BTreeSet<usize> = entries.iter().map(|entry| entry.plan_index).collect();
        if faces.len() != 2 {
            continue;
        }
        let indices: Vec<usize> = faces.into_iter().collect();
        let a = &plans[indices[0]];
        let b = &plans[indices[1]];
        let Some((normal_a, normal_b)) = face_normals_at_edge(body, a, b, *edge, tolerances) else {
            return true;
        };
        if normal_a.cross(&normal_b).norm() > tolerances.angular || normal_a.dot(&normal_b) <= 0.0 {
            return true;
        }
        let gap_tolerance = tolerances.linear.max(a.tolerance).max(b.tolerance);
        if (a.surface_distance - b.surface_distance).abs() > gap_tolerance {
            return true;
        }
    }
    false
}

fn face_normals_at_edge(
    body: &Body,
    a: &FacePlan,
    b: &FacePlan,
    edge: EdgeId,
    tolerances: &Tolerances,
) -> Option<(Vector3<f64>, Vector3<f64>)> {
    let geometry = body.edge(edge).ok()?;
    if geometry.degenerated {
        return None;
    }
    let (t0, t1) = geometry.range;
    let mut first: Option<(Vector3<f64>, Vector3<f64>)> = None;
    for step in 0..=4 {
        let t = t0 + (t1 - t0) * step as f64 / 4.0;
        let point = geometry.curve.point(t).ok()?;
        let na = face_outward_at_point(body, a, point, tolerances).ok()?;
        let nb = face_outward_at_point(body, b, point, tolerances).ok()?;
        match first {
            None => first = Some((na, nb)),
            Some((fa, fb)) => {
                if (na - fa).norm() > tolerances.angular || (nb - fb).norm() > tolerances.angular {
                    return None;
                }
            }
        }
    }
    first
}

fn face_outward_at_point(
    body: &Body,
    plan: &FacePlan,
    point: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<Vector3<f64>, OffsetError> {
    let base = base_surface_normal(&plan.source_geometry.surface, point, tolerances)?;
    Ok(body.face_outward_normal(plan.source_face, base))
}

fn base_surface_normal(
    surface: &Surface,
    point: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<Vector3<f64>, OffsetError> {
    match surface {
        Surface::Plane(plane) => Ok(plane.normal()),
        Surface::Cylinder(cylinder) => {
            let vector = point - cylinder.origin();
            let radial = vector - cylinder.axis() * vector.dot(&cylinder.axis());
            let length = radial.norm();
            if length <= tolerances.linear {
                return Err(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                });
            }
            let sigma = frame_sign(cylinder.x_dir(), cylinder.y_dir(), cylinder.axis());
            Ok(radial / length * sigma)
        }
        Surface::Sphere(sphere) => {
            let radial = point - sphere.center();
            let length = radial.norm();
            if length <= tolerances.linear {
                return Err(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                });
            }
            let sigma = frame_sign(sphere.x_dir(), sphere.y_dir(), sphere.z_dir());
            Ok(radial / length * sigma)
        }
        Surface::Torus(torus) => {
            let vector = point - torus.center();
            let axial = vector.dot(&torus.z_dir());
            let radial = vector - torus.z_dir() * axial;
            let radial_length = radial.norm();
            if radial_length <= tolerances.linear {
                return Err(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                });
            }
            let radial_unit = radial / radial_length;
            let tube_center = torus.center() + radial_unit * torus.major_radius();
            let tube = point - tube_center;
            let tube_length = tube.norm();
            if tube_length <= tolerances.linear {
                return Err(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                });
            }
            let sigma = frame_sign(torus.x_dir(), torus.y_dir(), torus.z_dir());
            let cos_v = (tube / tube_length).dot(&radial_unit);
            let ring = torus.major_radius() + torus.minor_radius() * cos_v;
            let ring_sign = if ring < 0.0 { -1.0 } else { 1.0 };
            Ok(tube / tube_length * sigma * ring_sign)
        }
        Surface::Cone(cone) => {
            let vector = point - cone.apex();
            let axial = vector.dot(&cone.axis());
            let radial = vector - cone.axis() * axial;
            let length = radial.norm();
            if length <= tolerances.linear {
                return Err(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                });
            }
            let radial_unit = radial / length;
            let beta = cone.semi_angle().abs();
            let sigma = frame_sign(cone.x_dir(), cone.y_dir(), cone.axis());
            Ok((radial_unit * cos(beta) - cone.axis() * sin(beta)) * sigma)
        }
        Surface::Spline(spline) => {
            let (u, v) = ocad_topoalgo::surface_to_uv(surface, point).map_err(|_| {
                OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                }
            })?;
            let (du, dv) = spline
                .derivatives(u, v)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                })?;
            let cross = du.cross(&dv);
            let length = cross.norm();
            if length <= 0.0 || !length.is_finite() {
                return Err(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                });
            }
            Ok(cross / length)
        }
        Surface::Offset(_) => {
            // The composition carrier evaluates its normal through the
            // basis (the offset direction rides along).
            let (u, v) = ocad_topoalgo::surface_to_uv(surface, point).map_err(|_| {
                OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                }
            })?;
            let (du, dv) = surface
                .derivatives(u, v)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                })?;
            let cross = du.cross(&dv);
            let length = cross.norm();
            if length <= 0.0 || !length.is_finite() {
                return Err(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                });
            }
            Ok(cross / length)
        }
        Surface::Extrusion(_) | Surface::Revolution(_) => {
            let (u, v) = ocad_topoalgo::surface_to_uv(surface, point).map_err(|_| {
                OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                }
            })?;
            let (du, dv) = surface
                .derivatives(u, v)
                .map_err(|_| OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                })?;
            let cross = du.cross(&dv);
            let length = cross.norm();
            if length <= 0.0 || !length.is_finite() {
                return Err(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(FaceId(0)),
                });
            }
            Ok(cross / length)
        }
    }
}

fn frame_sign(x: Vector3<f64>, y: Vector3<f64>, z: Vector3<f64>) -> f64 {
    if z.dot(&x.cross(&y)) < 0.0 { -1.0 } else { 1.0 }
}

// ---------------------------------------------------------------------------
// Generic S1 sheet path (single face, curved, tangent sheets)
// ---------------------------------------------------------------------------

fn build_generic_sheet(
    body: &Body,
    plans: &[FacePlan],
    tolerances: &Tolerances,
) -> Result<(Body, Vec<OffsetSheetRecord>), OffsetError> {
    let incidences = collect_incidences(body, plans)?;
    let mut builder = BodyBuilder::new();

    // Output vertices: map each source vertex through the incident face(s).
    let mut vertex_faces: BTreeMap<VertexId, BTreeSet<usize>> = BTreeMap::new();
    for (plan_index, plan) in plans.iter().enumerate() {
        let loops =
            body.topo()
                .face_loops(plan.source_face)
                .ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(plan.source_face),
                })?;
        for loop_ in loops {
            for use_ in &loop_.uses {
                if body.edge(use_.edge).is_ok() {
                    for vertex in [
                        body.topo().edge_start(use_.edge),
                        body.topo().edge_end(use_.edge),
                    ]
                    .into_iter()
                    .flatten()
                    {
                        vertex_faces.entry(vertex).or_default().insert(plan_index);
                    }
                }
            }
        }
    }
    let mut new_vertices: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    // Per-(wall plan, source vertex) mitre parameters recorded by the
    // corner resolutions; the boundary edges ride them to the corners.
    let mut mitre_params: BTreeMap<(usize, VertexId), f64> = BTreeMap::new();
    // The mitre corners' own resolved points: the authoritative endpoint
    // for every mitre edge arm meeting that corner.
    let mut resolved_points: BTreeMap<VertexId, Point3<f64>> = BTreeMap::new();
    for (vertex, face_indices) in &vertex_faces {
        let source_point = body
            .point(*vertex)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(*vertex),
            })?;
        let source_tolerance = body.vertex_tolerance(*vertex).unwrap_or(tolerances.linear);
        let vertex_tolerance = source_tolerance.max(tolerances.linear);
        let proposals: Vec<Point3<f64>> = face_indices
            .iter()
            .map(|&plan_index| face_offset_point(&plans[plan_index], source_point, tolerances))
            .collect::<Result<Vec<_>, _>>()?;
        let point = match proposals.first() {
            Some(first)
                if proposals
                    .iter()
                    .all(|point| (*point - *first).norm() <= vertex_tolerance) =>
            {
                *first
            }
            // Tangent-discontinuous corner: the reference resolves it
            // through offset-face intersection. Same-direction sweep pairs
            // meet in a profile-plane crossing, lifted onto incident caps
            // where present; other carrier pairs stay honest rejections
            // until their intersection arms land.
            _ => match resolve_corner_mitre(body, plans, face_indices, source_point, tolerances) {
                Some((point, params)) => {
                    for (plan_index, param) in params {
                        mitre_params.insert((plan_index, *vertex), param);
                    }
                    resolved_points.insert(*vertex, point);
                    point
                }
                None => {
                    return Err(OffsetError::UnresolvedVertex {
                        vertex: *vertex,
                        faces: face_indices
                            .iter()
                            .map(|&index| plans[index].source_face)
                            .collect(),
                    });
                }
            },
        };
        let id = builder.add_vertex_with_tolerance(point, vertex_tolerance);
        new_vertices.insert(*vertex, id);
    }

    // Output edges: one per source edge; degenerate edges stay degenerate.
    let mut new_edges: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    let mut edge_cache: PcurveCache = BTreeMap::new();
    // Per-(face, edge) pcurve replacements for the mitre arms: each wall's
    // pcurve rides the crossing iso (rulings) or the extended section
    // (boundary edges), with the parameter range each override is built for.
    let mut mitre_pcurves: BTreeMap<(usize, EdgeId), (Curve2, (f64, f64))> = BTreeMap::new();
    let mut all_edges: BTreeSet<EdgeId> = BTreeSet::new();
    for edge in incidences.keys() {
        all_edges.insert(*edge);
    }
    for edge in all_edges {
        let edge_geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        let entries = &incidences[&edge];
        let distinct_faces: BTreeSet<usize> =
            entries.iter().map(|entry| entry.plan_index).collect();
        let first_face = *distinct_faces
            .iter()
            .next()
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let start_vertex = body
            .topo()
            .edge_start(edge)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let end_vertex = body
            .topo()
            .edge_end(edge)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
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
        if edge_geometry.degenerated {
            let mut edge_tolerance = edge_geometry.tolerance.max(tolerances.linear);
            for &plan_index in &distinct_faces {
                edge_tolerance = edge_tolerance.max(plans[plan_index].tolerance);
            }
            let new_edge = builder
                .add_degenerated_edge(
                    new_start,
                    &Tolerances {
                        linear: edge_tolerance,
                        angular: tolerances.angular,
                    },
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "degenerate offset edge construction failed",
                })?;
            new_edges.insert(edge, new_edge);
            continue;
        }
        if edge_geometry.range.1 <= edge_geometry.range.0 {
            return Err(OffsetError::InvalidInput {
                reason: "edge range is not increasing",
            });
        }
        let use_sense = entries
            .iter()
            .find(|entry| entry.plan_index == first_face)
            .map(|entry| entry.use_sense)
            .unwrap_or(Sense::Forward);
        let range = edge_geometry.range;
        // The intersection join's edge arms: a wall's boundary profile edge
        // extends to its mitre-resolved corners, and a sharp ruling between
        // two same-direction swept walls shares the walls' mitre ruling
        // (the reference's enlarged-face intersection network). Other sharp
        // pairs keep the typed rejection until their arms land.
        let boundary = resolve_boundary_mitre_extension(
            body,
            plans,
            edge,
            entries,
            &mitre_params,
            &resolved_points,
            tolerances,
            &mut edge_cache,
        )?;
        let ruling = if boundary.is_none() {
            resolve_ruling_by_extrusion_pair(
                body,
                plans,
                edge,
                entries,
                &resolved_points,
                tolerances,
                &mut edge_cache,
            )?
        } else {
            None
        };
        let wall_cap = if boundary.is_none() && ruling.is_none() {
            resolve_wall_cap_edge(
                body,
                plans,
                edge,
                entries,
                &mitre_params,
                &resolved_points,
                tolerances,
                &mut edge_cache,
            )?
        } else {
            None
        };
        let (shared_curve, edge_range, edge_tolerance) = if let Some(extension) = boundary {
            mitre_pcurves.insert(
                (extension.plan_index, edge),
                (extension.pcurve, extension.range),
            );
            let tolerance = edge_geometry
                .tolerance
                .max(tolerances.linear)
                .max(extension.error)
                .max(plans[extension.plan_index].tolerance);
            (extension.curve, extension.range, tolerance)
        } else if let Some(mitre) = ruling {
            for (plan_index, pcurve) in mitre.pcurves {
                mitre_pcurves.insert((plan_index, edge), pcurve);
            }
            let tolerance = {
                let mut tolerance = edge_geometry.tolerance.max(tolerances.linear);
                for &plan_index in &distinct_faces {
                    tolerance = tolerance.max(plans[plan_index].tolerance);
                }
                tolerance
            };
            (mitre.curve, mitre.range, tolerance)
        } else if let Some(wall_cap) = wall_cap {
            let mut tolerance = edge_geometry
                .tolerance
                .max(tolerances.linear)
                .max(wall_cap.error);
            for plan_index in &wall_cap.involved {
                tolerance = tolerance.max(plans[*plan_index].tolerance);
            }
            for (plan_index, pcurve) in wall_cap.pcurves {
                mitre_pcurves.insert((plan_index, edge), pcurve);
            }
            (wall_cap.curve, wall_cap.range, tolerance)
        } else {
            let (mapped_curve, base_range) = mapped_pcurve_for_edge(
                body,
                first_face,
                &plans[first_face],
                edge,
                use_sense,
                tolerances,
                &mut edge_cache,
            )?;
            let _ = base_range;
            let fitted = fit_curve_on_surface(
                &plans[first_face].offset_surface,
                &mapped_curve,
                range,
                tolerances,
            )?;
            let mut edge_tolerance = edge_geometry
                .tolerance
                .max(tolerances.linear)
                .max(fitted.error)
                .max(plans[first_face].tolerance);
            for &plan_index in &distinct_faces {
                if plan_index == first_face {
                    continue;
                }
                let other_use_sense = entries
                    .iter()
                    .find(|entry| entry.plan_index == plan_index)
                    .map(|entry| entry.use_sense)
                    .unwrap_or(Sense::Forward);
                let (other_curve, _) = mapped_pcurve_for_edge(
                    body,
                    plan_index,
                    &plans[plan_index],
                    edge,
                    other_use_sense,
                    tolerances,
                    &mut edge_cache,
                )?;
                let tolerance = tolerances
                    .linear
                    .max(edge_geometry.tolerance)
                    .max(plans[plan_index].tolerance);
                // A sharp edge between non-tangent carriers: the shared image
                // is the carriers' intersection curve (the reference's
                // Inter3d/Inter2d machinery), not the source-uv image. Typed
                // rejection until the intersection slice lands.
                if !mapped_images_agree(
                    &plans[first_face].offset_surface,
                    &mapped_curve,
                    &plans[plan_index].offset_surface,
                    &other_curve,
                    range,
                    tolerance,
                ) {
                    return Err(OffsetError::UnsupportedGeometry {
                        entity: EntityRef::Edge(edge),
                        kind: "sharp edge between non-planar or non-tangent sheets",
                    });
                }
                edge_tolerance = edge_tolerance.max(plans[plan_index].tolerance);
            }
            (fitted.curve.clone(), range, edge_tolerance)
        };
        let new_edge = builder
            .add_edge(
                shared_curve,
                edge_range,
                new_start,
                new_end,
                &Tolerances {
                    linear: edge_tolerance,
                    angular: tolerances.angular,
                },
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "offset edge construction failed",
            })?;
        new_edges.insert(edge, new_edge);
    }

    // Output faces and pcurves.
    let mut records = Vec::with_capacity(plans.len());
    let mut output_faces: Vec<(usize, FaceId)> = Vec::new();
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
        let face_tolerances = Tolerances {
            linear: plan.tolerance.max(tolerances.linear),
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
        let mut attached_edges: BTreeSet<EdgeId> = BTreeSet::new();
        for loop_ in &source_loops {
            for use_ in &loop_.uses {
                if !attached_edges.insert(use_.edge) {
                    continue;
                }
                let Some(&new_edge) = new_edges.get(&use_.edge) else {
                    continue;
                };
                let Ok(edge_geometry) = body.edge(use_.edge) else {
                    continue;
                };
                if edge_geometry.degenerated {
                    continue;
                }
                if let Some((shifted, override_range)) = mitre_pcurves.get(&(plan_index, use_.edge))
                {
                    builder
                        .add_face_pcurve(output_face, new_edge, shifted.clone(), *override_range)
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "offset pcurve attachment failed",
                        })?;
                    continue;
                }
                let (mapped_curve, _) = mapped_pcurve_for_edge(
                    body,
                    plan_index,
                    plan,
                    use_.edge,
                    use_.sense,
                    tolerances,
                    &mut edge_cache,
                )?;
                let range = edge_geometry.range;
                builder
                    .add_face_pcurve(output_face, new_edge, mapped_curve, range)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "offset pcurve attachment failed",
                    })?;
            }
        }
        output_faces.push((plan_index, output_face));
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
            tolerance: plan.tolerance,
        });
    }

    let _shells = add_output_shells(body, plans, &output_faces, tolerances, &mut builder)?;
    let result = builder.build();
    validate_sheet_result(&result, tolerances)?;
    Ok((result, records))
}

// ---------------------------------------------------------------------------
// Same-direction swept mitres (the intersection join's profile-plane arm)
// ---------------------------------------------------------------------------

/// One incident offset wall swept along a straight direction, extracted
/// from a face plan for the profile-plane mitre.
struct ExtrusionWall {
    plan_index: usize,
    /// Unit sweep direction of the wall's carrier.
    dir: Vector3<f64>,
    /// Signed offset distance along the carrier normal.
    distance: f64,
    /// The swept basis curve in its own parametrization.
    basis: Curve3,
    /// The wall face's own u extent on the carrier (the carrier's natural
    /// u-domain is unbounded for straight bases).
    u_window: (f64, f64),
}

impl ExtrusionWall {
    /// Extracts the wall and its face's u extent from the boundary pcurves
    /// (attached curves, or a projection of each boundary edge).
    fn of_plan(
        body: &Body,
        plan_index: usize,
        plan: &FacePlan,
        tolerances: &Tolerances,
    ) -> Option<Self> {
        let Surface::Offset(offset) = &plan.offset_surface else {
            return None;
        };
        let Surface::Extrusion(swept) = &offset.basis else {
            return None;
        };
        let mut u_lo = f64::INFINITY;
        let mut u_hi = f64::NEG_INFINITY;
        let mut sample_uv = |curve: &Curve2, range: (f64, f64)| {
            for index in 0..=8 {
                let t = range.0 + (range.1 - range.0) * (index as f64 / 8.0);
                let uv = curve.point(t);
                u_lo = u_lo.min(uv.x);
                u_hi = u_hi.max(uv.x);
            }
        };
        for loop_ in body.topo().face_loops(plan.source_face)? {
            for use_ in &loop_.uses {
                let Ok(edge_geometry) = body.edge(use_.edge) else {
                    return None;
                };
                if edge_geometry.degenerated {
                    continue;
                }
                let curve = if let Some(pcurve) = body
                    .face_pcurve_for_use(plan.source_face, use_.edge, use_.sense)
                    .or_else(|| body.face_pcurve(plan.source_face, use_.edge))
                {
                    pcurve.curve.clone()
                } else {
                    ocad_topoalgo::project_curve(
                        &plan.source_geometry.surface,
                        &edge_geometry.curve,
                        edge_geometry.range,
                        tolerances.linear,
                    )?
                    .curve
                };
                sample_uv(&curve, edge_geometry.range);
            }
        }
        if !(u_lo.is_finite() && u_hi.is_finite() && u_hi > u_lo) {
            return None;
        }
        Some(Self {
            plan_index,
            dir: swept.dir,
            distance: offset.distance,
            basis: swept.basis.clone(),
            u_window: (u_lo, u_hi),
        })
    }

    /// Whether both walls sweep along the same line, either sense.
    fn sweeps_parallel(&self, other: &Self, angular: f64) -> bool {
        (1.0 - self.dir.dot(&other.dir).abs()) <= angular
    }

    /// The wall's offset plane for a straight-iso wall: the extrusion of a
    /// straight basis is a plane, and its offset shifts the origin along
    /// the carrier normal (the same normal the offset displacement uses).
    /// `None` for curved-iso walls (their offset is not a plane).
    fn offset_plane(&self) -> Option<Plane> {
        let Curve3::Line(line) = &self.basis else {
            return None;
        };
        let plane = Plane::try_new(line.origin(), line.derivative(), self.dir).ok()?;
        let normal = plane.normal();
        Plane::try_new(
            plane.origin() + normal * self.distance,
            plane.u_dir(),
            plane.v_dir(),
        )
        .ok()
    }

    /// The face's u extent extended past each end: the mitre corners sit
    /// outside the source trimming, and the reference intersects enlarged
    /// offset faces.
    fn profile_window(&self) -> (f64, f64) {
        let (lo, hi) = self.u_window;
        let span = (hi - lo).max(f64::EPSILON);
        (lo - 0.25 * span, hi + 0.25 * span)
    }
}

/// One wall's cross-section through `anchor` as a parametric curve: the
/// profile the profile-plane mitre intersects.
struct WallProfile<'a> {
    wall: &'a ExtrusionWall,
    /// A point of the section plane; the section height is its component
    /// along the wall's own sweep direction.
    anchor: Point3<f64>,
    window: (f64, f64),
}

impl WallProfile<'_> {
    /// The section point at basis parameter `u`: the basis point lifted to
    /// the section plane and pushed along the carrier normal by the offset
    /// distance (the same displacement the carrier's own evaluation uses).
    fn point_at(&self, u: f64) -> Result<Point3<f64>, GeomError> {
        let dir = self.wall.dir;
        let (b, db) = self
            .wall
            .basis
            .point_and_derivative_extended(u)
            .map_err(|_| GeomError::OutOfDomain)?;
        let height = self.anchor.coords.dot(&dir);
        let lifted = b + dir * (height - b.coords.dot(&dir));
        let normal = db.cross(&dir);
        let length = normal.norm();
        if length <= 1.0e-300 {
            return Err(GeomError::DegenerateDomain);
        }
        Ok(lifted + (normal / length) * self.wall.distance)
    }
}

impl ParamCurve3 for WallProfile<'_> {
    fn value(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        self.point_at(t)
    }

    // Closed form: the sweep direction is fixed, so the section lift's
    // derivative keeps the in-plane part of the basis tangent, and the
    // unit-normal rotation term follows the offset-curve chain rule (the
    // same shape the offset curve's second derivative arm carries).
    fn d1(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        let dir = self.wall.dir;
        let (_, db) = self
            .wall
            .basis
            .point_and_derivative_extended(t)
            .map_err(|_| GeomError::OutOfDomain)?;
        let d2b = self
            .wall
            .basis
            .second_derivative_extended(t)
            .map_err(|_| GeomError::OutOfDomain)?;
        let lifted = db - dir * db.dot(&dir);
        let w = db.cross(&dir);
        let m = w.norm();
        if m <= 1.0e-300 {
            return Err(GeomError::DegenerateDomain);
        }
        let w1 = d2b.cross(&dir);
        let normal_d = w1 / m - w * (w.dot(&w1) / (m * m * m));
        Ok(lifted + normal_d * self.wall.distance)
    }

    fn bounds(&self) -> (f64, f64) {
        self.window
    }

    fn kind(&self) -> CurveKind {
        CurveKind::Offset
    }
}

/// Whether the wall's offset displacement stays perpendicular to the sweep
/// over the profile: the profile-plane reduction moves the whole section
/// in-plane, which holds exactly when the carrier normal does not lean
/// along the sweep direction.
fn displacement_perpendicular_to_sweep(wall: &ExtrusionWall, angular: f64) -> bool {
    let samples = 9usize;
    for index in 0..samples {
        let (lo, hi) = wall.u_window;
        let u = lo + (hi - lo) * (index as f64 / (samples - 1) as f64);
        let (_, db) = match wall.basis.point_and_derivative(u) {
            Ok(eval) => eval,
            Err(_) => return false,
        };
        let normal = db.cross(&wall.dir);
        let length = normal.norm();
        if length <= 1.0e-300 {
            return false;
        }
        if (normal / length).dot(&wall.dir).abs() > angular {
            return false;
        }
    }
    true
}

/// The mitre between two same-direction offset walls near a source point:
/// the walls meet in a ruling parallel to the sweep, and the ruling's
/// position is the crossing of the two wall sections. Returns the ruling
/// point at the source point's height and the crossing parameter on each
/// wall's section, or `None` when the sections do not cross near the
/// source point.
fn solve_parallel_extrusion_mitre(
    first: &ExtrusionWall,
    second: &ExtrusionWall,
    anchor: Point3<f64>,
    tolerances: &Tolerances,
) -> Option<(Point3<f64>, [f64; 2])> {
    if !displacement_perpendicular_to_sweep(first, tolerances.angular)
        || !displacement_perpendicular_to_sweep(second, tolerances.angular)
    {
        return None;
    }
    let section_a = WallProfile {
        wall: first,
        anchor,
        window: first.profile_window(),
    };
    let section_b = WallProfile {
        wall: second,
        anchor,
        window: second.profile_window(),
    };
    let PairExtrema::Points(solutions) = curve_curve_extrema(
        &CurveCarrier::Generic(&section_a),
        &CurveCarrier::Generic(&section_b),
    ) else {
        return None;
    };
    // The reference keeps the intersection nearest the shared source
    // topology; the section-plane analog is the crossing nearest the
    // source point.
    let best = solutions.into_iter().min_by(|x, y| {
        let dx = (x.point_a - anchor).norm_squared();
        let dy = (y.point_a - anchor).norm_squared();
        dx.total_cmp(&dy)
    })?;
    // A true crossing refines to vanishing distance; anything looser is a
    // near-touch the sections do not actually share.
    if best.sq_dist > (tolerances.linear * 256.0).powi(2) {
        return None;
    }
    Some((best.point_a, [best.param_a(), best.param_b()]))
}

/// The parametric port over a cap's composition carrier: extended
/// evaluation (the mitre uv reach sits past the source trimming) with the
/// carrier's natural window extended a quarter span per finite axis.
struct CapPort<'a> {
    surface: &'a Surface,
    window: ((f64, f64), (f64, f64)),
}

impl ParamSurface for CapPort<'_> {
    fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, GeomError> {
        self.surface
            .point_and_derivatives_extended(u, v)
            .map(|(point, _, _)| point)
            .map_err(|_| GeomError::OutOfDomain)
    }

    fn derivatives(&self, u: f64, v: f64) -> Result<(Vector3<f64>, Vector3<f64>), GeomError> {
        self.surface
            .point_and_derivatives_extended(u, v)
            .map(|(_, du, dv)| (du, dv))
            .map_err(|_| GeomError::OutOfDomain)
    }

    fn window(&self) -> ((f64, f64), (f64, f64)) {
        self.window
    }

    fn window_near(&self, target: Point3<f64>, scale: f64) -> ((f64, f64), (f64, f64)) {
        // Ruled axes clip around the target; finite axes keep their span.
        let clip = |axis: (f64, f64), at: f64| -> (f64, f64) {
            if axis.0.is_finite() && axis.1.is_finite() {
                axis
            } else {
                (at - scale, at + scale)
            }
        };
        let Ok((tu, tv)) = ocad_topoalgo::surface_to_uv(self.surface, target) else {
            return self.window;
        };
        (clip(self.window.0, tu), clip(self.window.1, tv))
    }

    fn anchor(&self) -> Point3<f64> {
        let mid = |axis: (f64, f64)| -> f64 {
            if axis.0.is_finite() && axis.1.is_finite() {
                0.5 * (axis.0 + axis.1)
            } else {
                0.0
            }
        };
        self.point(mid(self.window.0), mid(self.window.1))
            .unwrap_or_else(|_| Point3::origin())
    }

    fn extent_hint(&self) -> f64 {
        let anchor = self.anchor();
        let ((u0, u1), (v0, v1)) = self.window;
        let at = |t: f64, lo: f64, hi: f64| {
            if lo.is_finite() && hi.is_finite() {
                lo + (hi - lo) * t
            } else {
                0.0
            }
        };
        let mut reach = 1.0f64;
        for i in 0..=4 {
            for j in 0..=4 {
                if let Ok(p) = self.point(at(i as f64 / 4.0, u0, u1), at(j as f64 / 4.0, v0, v1)) {
                    reach = reach.max((p - anchor).norm());
                }
            }
        }
        reach
    }

    fn is_spline(&self) -> bool {
        matches!(self.surface, Surface::Spline(_) | Surface::Offset(_))
    }

    fn has_caller_window(&self) -> bool {
        true
    }
}

/// One incident cap's offset carrier: the analytic plane fast path, or the
/// composition carrier through the parametric port (spline and swept
/// bases; the reference intersects offset faces whose bases carry no
/// density table through their own parameterizations).
#[derive(Debug)]
enum OffsetCapCarrier {
    Plane(Plane),
    Composition {
        surface: Surface,
        window: ((f64, f64), (f64, f64)),
    },
}

struct OffsetCap {
    plan_index: usize,
    carrier: OffsetCapCarrier,
}

impl OffsetCap {
    /// The cap uv of a nearby point.
    fn uv_of(&self, point: Point3<f64>) -> Option<(f64, f64)> {
        match &self.carrier {
            OffsetCapCarrier::Plane(plane) => SurfaceCarrier::Plane(plane).parameters_of(point),
            OffsetCapCarrier::Composition { surface, window } => {
                let (_, uv, _) = SurfaceCarrier::Param(&CapPort {
                    surface,
                    window: *window,
                })
                .point_surface(point)?;
                Some(uv)
            }
        }
    }

    /// The cap's own point at `(u, v)`.
    fn point_at(&self, u: f64, v: f64) -> Option<Point3<f64>> {
        match &self.carrier {
            OffsetCapCarrier::Plane(plane) => Some(plane.point(u, v)),
            OffsetCapCarrier::Composition { surface, .. } => surface
                .point_and_derivatives_extended(u, v)
                .ok()
                .map(|(point, _, _)| point),
        }
    }

    /// The cap's first partials `(dS/du, dS/dv)` at `(u, v)`.
    fn derivatives_at(&self, u: f64, v: f64) -> Option<(Vector3<f64>, Vector3<f64>)> {
        match &self.carrier {
            OffsetCapCarrier::Plane(plane) => Some((plane.u_dir(), plane.v_dir())),
            OffsetCapCarrier::Composition { surface, .. } => surface
                .point_and_derivatives_extended(u, v)
                .ok()
                .map(|(_, du, dv)| (du, dv)),
        }
    }

    /// The cap's uv window.
    fn window(&self) -> ((f64, f64), (f64, f64)) {
        match &self.carrier {
            // The analytic plane's parameters are unbounded; the callers
            // seed from the search, so an unbounded window is fine here.
            OffsetCapCarrier::Plane(_) => (
                (f64::NEG_INFINITY, f64::INFINITY),
                (f64::NEG_INFINITY, f64::INFINITY),
            ),
            OffsetCapCarrier::Composition { window, .. } => *window,
        }
    }

    /// Refines the ruling-carrier crossing by Newton on the three-equation
    /// system `ruling(t) = carrier(u, v)`, seeded from the search's
    /// candidate (the reference's line-face intersection). The search's
    /// distance is only grid-accurate on composition carriers, so this
    /// convergence is what makes the crossing gate meaningful. Returns the
    /// converged point and uv.
    fn crossing_with_ruling(
        &self,
        ruling: &Line3,
        seed_point: Point3<f64>,
        seed_uv: (f64, f64),
        gate: f64,
    ) -> Option<(Point3<f64>, (f64, f64))> {
        let mut t = (seed_point - ruling.origin()).dot(&ruling.derivative());
        let (mut u, mut v) = seed_uv;
        let ((u_lo, u_hi), (v_lo, v_hi)) = self.window();
        let mut residual = Vector3::zeros();
        for _ in 0..24 {
            let on_ruling = ruling.point(t);
            let on_cap = self.point_at(u, v)?;
            residual = on_ruling - on_cap;
            if residual.norm() <= gate * 1.0e-3 {
                break;
            }
            let (du, dv) = self.derivatives_at(u, v)?;
            let mut jacobian = nalgebra::Matrix3::zeros();
            jacobian.set_column(0, &-ruling.derivative());
            jacobian.set_column(1, &du);
            jacobian.set_column(2, &dv);
            let delta = jacobian
                .lu()
                .solve(&residual)
                .filter(|delta| delta.iter().all(|value| value.is_finite()))?;
            t += delta.x;
            u = (u + delta.y).clamp(u_lo, u_hi);
            v = (v + delta.z).clamp(v_lo, v_hi);
        }
        if residual.norm() > gate {
            return None;
        }
        let point = self.point_at(u, v)?;
        Some((point, (u, v)))
    }
}

fn offset_cap_of_plan(plan_index: usize, plan: &FacePlan) -> Option<OffsetCap> {
    match &plan.offset_surface {
        Surface::Plane(plane) => Some(OffsetCap {
            plan_index,
            carrier: OffsetCapCarrier::Plane(plane.clone()),
        }),
        Surface::Offset(offset) => match &offset.basis {
            // The composition path covers spline and swept bases; the
            // analytic bases canonicalized to bare planes at plan time.
            Surface::Spline(_) | Surface::Extrusion(_) => {
                let bounds = offset.basis.uv_bounds();
                let extend = |lo: f64, hi: f64| -> (f64, f64) {
                    if lo.is_finite() && hi.is_finite() && hi > lo {
                        let span = hi - lo;
                        (lo - 0.25 * span, hi + 0.25 * span)
                    } else {
                        (lo, hi)
                    }
                };
                Some(OffsetCap {
                    plan_index,
                    carrier: OffsetCapCarrier::Composition {
                        surface: plan.offset_surface.clone(),
                        window: (extend(bounds.0, bounds.1), extend(bounds.2, bounds.3)),
                    },
                })
            }
            _ => None,
        },
        _ => None,
    }
}

/// Resolves a tangent-discontinuous corner through a same-direction sweep
/// pair among the incident faces (the intersection join's profile-plane
/// arm). Without incident caps the corner sits at the source height on
/// the walls' crossing; with caps, the corner is where the walls' mitre
/// ruling crosses each cap carrier — the reference extracts the vertex
/// from the section network on the cap face, and the profile-plane
/// reduction makes the ruling-cap crossing and the cap edges' endpoints
/// one shared solve. Returns the corner point and each resolved wall's
/// mitre parameter. `None` leaves the corner to the caller's typed
/// rejection.
/// The sector of an edge between its two faces at the offset distance:
/// tangent faces keep tangent offsets; a convex sector mitres, a concave
/// one self-intersects (the reference's pre-analysis).
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum EdgeSector {
    Tangent,
    Convex,
    Concave,
}

/// Classifies every manifold edge of the source body by the sector its
/// two faces make: the outward normals sampled at the edge midpoint give
/// the angle between the faces; the tangent band is where that sector
/// angle moves the offsets by no more than the tolerance (sin of half the
/// sector times the distance), and convexity reads whether the faces'
/// material interior sits under both normals.
#[allow(dead_code)]
pub(crate) fn classify_edges(
    body: &Body,
    plans: &[FacePlan],
    entries_of: &BTreeMap<EdgeId, Vec<Incidence>>,
    distance: f64,
    tolerances: &Tolerances,
) -> Result<BTreeMap<EdgeId, EdgeSector>, OffsetError> {
    let mut sectors = BTreeMap::new();
    for (edge, entries) in entries_of {
        let distinct: BTreeSet<usize> = entries.iter().map(|e| e.plan_index).collect();
        if distinct.len() != 2 {
            continue;
        }
        let Some(first) = distinct.iter().next() else {
            continue;
        };
        let second = distinct.iter().nth(1).unwrap_or(first);
        let geometry = body.edge(*edge).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(*edge),
        })?;
        if geometry.degenerated {
            continue;
        }
        let (t0, t1) = geometry.range;
        let Some(mid) = geometry.curve.point(0.5 * (t0 + t1)).ok() else {
            continue;
        };
        // The outward normal rides the plan's own offset displacement:
        // the offset point minus the source point is the outward shift by
        // construction (no orientation bookkeeping).
        let outward = |plan_index: &usize| -> Option<Vector3<f64>> {
            let shifted = face_offset_point(&plans[*plan_index], mid, tolerances).ok()?;
            (shifted.coords - mid.coords).try_normalize(1.0e-12)
        };
        let (Some(n_a), Some(n_b)) = (outward(first), outward(second)) else {
            continue;
        };
        // The tangent band: the sector angle whose offsets shift the
        // normals' meeting by no more than the tolerance.
        let dot = (n_a.dot(&n_b)).clamp(-1.0, 1.0);
        let angle = (n_a.cross(&n_b).norm()).atan2(dot);
        let band = 2.0
            * (tolerances.linear / distance.abs().max(tolerances.linear))
                .min(1.0)
                .asin();
        if angle <= band || angle >= std::f64::consts::PI - band {
            sectors.insert(*edge, EdgeSector::Tangent);
            continue;
        }
        // Convexity: a material point of one face (its outer loop's
        // vertex centroid) against the other face's outward normal —
        // convex means that point sits under the neighbour's normal.
        let face_centroid = |plan_index: &usize| -> Option<Vector3<f64>> {
            let plan = &plans[*plan_index];
            let mut sum = Vector3::zeros();
            let mut count = 0.0f64;
            for loop_ in body
                .topo()
                .face_loops(plan.source_face)
                .into_iter()
                .flatten()
            {
                for use_ in &loop_.uses {
                    if let Some(vertex) = body.topo().edge_start(use_.edge)
                        && let Ok(v) = body.point(vertex)
                    {
                        sum += v.coords;
                        count += 1.0;
                    }
                }
            }
            (count > 0.0).then_some(sum / count)
        };
        let Some(centroid_a) = face_centroid(first) else {
            continue;
        };
        let Some(centroid_b) = face_centroid(second) else {
            continue;
        };
        let side_a = (centroid_a - mid.coords).dot(&n_b);
        let side_b = (centroid_b - mid.coords).dot(&n_a);
        // Both faces' material points must sit under each other's normal
        // for a convex sector; a disagreement reads concave (one face's
        // material wraps past the neighbour).
        sectors.insert(
            *edge,
            if side_a < 0.0 && side_b < 0.0 {
                EdgeSector::Convex
            } else {
                EdgeSector::Concave
            },
        );
    }
    Ok(sectors)
}

fn resolve_corner_mitre(
    body: &Body,
    plans: &[FacePlan],
    face_indices: &BTreeSet<usize>,
    source_point: Point3<f64>,
    tolerances: &Tolerances,
) -> Option<(Point3<f64>, BTreeMap<usize, f64>)> {
    let walls: Vec<ExtrusionWall> = face_indices
        .iter()
        .filter_map(|&index| ExtrusionWall::of_plan(body, index, &plans[index], tolerances))
        .collect();
    let wall_plans: BTreeSet<usize> = walls.iter().map(|wall| wall.plan_index).collect();
    let caps: Vec<OffsetCap> = face_indices
        .iter()
        .filter(|&&index| !wall_plans.contains(&index))
        .filter_map(|&index| offset_cap_of_plan(index, &plans[index]))
        .collect();
    for first in 0..walls.len() {
        for second in (first + 1)..walls.len() {
            if !walls[first].sweeps_parallel(&walls[second], tolerances.angular) {
                continue;
            }
            let Some((crossing, params)) = solve_parallel_extrusion_mitre(
                &walls[first],
                &walls[second],
                source_point,
                tolerances,
            ) else {
                continue;
            };
            let per_wall: BTreeMap<usize, f64> = BTreeMap::from([
                (walls[first].plan_index, params[0]),
                (walls[second].plan_index, params[1]),
            ]);
            if caps.is_empty() {
                return Some((crossing, per_wall));
            }
            // The corner is where the walls' mitre ruling crosses each
            // incident cap; every cap must agree on it.
            let Ok(ruling) = Line3::try_new(crossing, walls[first].dir) else {
                return None;
            };
            let mut resolved: Option<Point3<f64>> = None;
            for cap in &caps {
                // The ruling crosses the cap once within O(distance) of the
                // source corner: seed from the source corner's own carrier
                // projection (the reference seeds the vertex from the
                // shared vertex's data) and refine the crossing by Newton —
                // the same discipline as the wall-cap edge sections.
                let Some(uv) = cap.uv_of(source_point) else {
                    eprintln!("debug: seed uv_of failed");
                    return None;
                };
                let Some((foot, _)) =
                    cap.crossing_with_ruling(&ruling, source_point, uv, tolerances.linear * 256.0)
                else {
                    eprintln!("debug: seed crossing failed");
                    return None;
                };
                // Every incident cap must agree on the vertex (the
                // section network's connexity gate).
                match resolved {
                    Some(previous) => {
                        if (previous - foot).norm() > tolerances.linear * 256.0 {
                            return None;
                        }
                    }
                    None => resolved = Some(foot),
                }
            }
            return Some((resolved?, per_wall));
        }
    }
    None
}

fn resolve_ruling_by_extrusion_pair(
    body: &Body,
    plans: &[FacePlan],
    edge: EdgeId,
    entries: &[Incidence],
    resolved_points: &BTreeMap<VertexId, Point3<f64>>,
    tolerances: &Tolerances,
    cache: &mut PcurveCache,
) -> Result<Option<RulingMitre>, OffsetError> {
    let mut walls: Vec<ExtrusionWall> = Vec::new();
    for entry in entries {
        let plan_index = entry.plan_index;
        if walls.iter().any(|wall| wall.plan_index == plan_index) {
            continue;
        }
        if let Some(wall) = ExtrusionWall::of_plan(body, plan_index, &plans[plan_index], tolerances)
        {
            walls.push(wall);
        }
    }
    if walls.len() != 2 || !walls[0].sweeps_parallel(&walls[1], tolerances.angular) {
        return Ok(None);
    }
    let edge_geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
        entity: EntityRef::Edge(edge),
    })?;
    let Curve3::Line(line) = &edge_geometry.curve else {
        return Ok(None);
    };
    let dir = walls[0].dir;
    if line.derivative().cross(&dir).norm() > tolerances.angular {
        return Ok(None);
    }
    let speed = line.derivative().dot(&dir);
    if speed.abs() <= tolerances.angular {
        return Ok(None);
    }
    let range = edge_geometry.range;
    let mid_t = 0.5 * (range.0 + range.1);
    let Some((mid_point, params)) =
        solve_parallel_extrusion_mitre(&walls[0], &walls[1], line.point(mid_t), tolerances)
    else {
        return Ok(None);
    };
    // The shared image sweeps the mitre section point along the source
    // edge's own parametrization: the mitre's in-plane position with the
    // height riding the source edge's parameter.
    let in_plane = mid_point.coords - dir * mid_point.coords.dot(&dir);
    let origin = in_plane + dir * line.origin().coords.dot(&dir);
    let curve = Curve3::Line(Line3::try_new(origin.into(), dir * speed).map_err(|_| {
        OffsetError::InvalidResult {
            reason: "mitre ruling construction failed",
        }
    })?);
    // The mitre corners' own resolves are authoritative at the endpoints:
    // with caps, the ruling edge spans the cap-shifted heights, so the
    // edge's parameter range extends to them (the ruling's height rides
    // its own parameter linearly).
    let height_origin = line.origin().coords.dot(&dir);
    let start_vertex = body
        .topo()
        .edge_start(edge)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
    let end_vertex = body
        .topo()
        .edge_end(edge)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
    let t_start = resolved_points
        .get(&start_vertex)
        .map(|point| (point.coords.dot(&dir) - height_origin) / speed)
        .unwrap_or(range.0);
    let t_end = resolved_points
        .get(&end_vertex)
        .map(|point| (point.coords.dot(&dir) - height_origin) / speed)
        .unwrap_or(range.1);
    let mitre_range = (t_start.min(t_end), t_start.max(t_end));
    let mut pcurves = BTreeMap::new();
    for wall in &walls {
        let Some(entry) = entries
            .iter()
            .find(|entry| entry.plan_index == wall.plan_index)
        else {
            continue;
        };
        let (mapped, base_range) = mapped_pcurve_for_edge(
            body,
            wall.plan_index,
            &plans[wall.plan_index],
            edge,
            entry.use_sense,
            tolerances,
            cache,
        )?;
        let source_u = mapped.point(base_range.0).x;
        let index = if wall.plan_index == walls[0].plan_index {
            0
        } else {
            1
        };
        let shifted = translate_curve2_any(&mapped, params[index] - source_u, 0.0, base_range)?;
        pcurves.insert(wall.plan_index, (shifted, mitre_range));
    }
    Ok(Some(RulingMitre {
        curve,
        range: mitre_range,
        pcurves,
    }))
}

/// The mitre ruling image for a sharp source edge between two
/// same-direction swept walls: the shared 3D ruling over the source edge's
/// parameter range plus each wall's pcurve shifted to the crossing iso.
struct RulingMitre {
    curve: Curve3,
    range: (f64, f64),
    pcurves: BTreeMap<usize, (Curve2, (f64, f64))>,
}

/// The extended image of a wall's boundary profile edge with at least one
/// mitre-resolved endpoint corner: the offset section spanned from each
/// endpoint's own position (the corner's mitre parameter at a resolved
/// corner, the source position at a free one), fitted over a fresh
/// parameter range. The reference trims its enlarged offset faces against
/// the same mitre network.
struct BoundaryExtension {
    plan_index: usize,
    curve: Curve3,
    range: (f64, f64),
    pcurve: Curve2,
    error: f64,
}

/// A source edge's profile-iso span on one wall: the edge's mapped
/// pcurve, its constant v, and the u at each endpoint (the corner's
/// mitre parameter at a resolved corner, the source position otherwise).
struct WallProfileSpan {
    mapped: Curve2,
    v_iso: f64,
    u_start: f64,
    u_end: f64,
}

#[allow(clippy::too_many_arguments)]
fn wall_profile_span(
    body: &Body,
    plan_index: usize,
    plan: &FacePlan,
    edge: EdgeId,
    use_sense: Sense,
    start_vertex: VertexId,
    end_vertex: VertexId,
    mitre_params: &BTreeMap<(usize, VertexId), f64>,
    tolerances: &Tolerances,
    cache: &mut PcurveCache,
) -> Option<WallProfileSpan> {
    let (mapped, _) =
        mapped_pcurve_for_edge(body, plan_index, plan, edge, use_sense, tolerances, cache).ok()?;
    let range = body.edge(edge).ok()?.range;
    // The span rides a profile iso: v stays constant along the edge.
    let v0 = mapped.point(range.0).y;
    let v1 = mapped.point(range.1).y;
    if (v1 - v0).abs() > tolerances.linear * 64.0 {
        return None;
    }
    let u_start = mitre_params
        .get(&(plan_index, start_vertex))
        .copied()
        .unwrap_or_else(|| mapped.point(range.0).x);
    let u_end = mitre_params
        .get(&(plan_index, end_vertex))
        .copied()
        .unwrap_or_else(|| mapped.point(range.1).x);
    Some(WallProfileSpan {
        v_iso: 0.5 * (v0 + v1),
        u_start,
        u_end,
        mapped,
    })
}

#[allow(clippy::too_many_arguments)]
fn resolve_boundary_mitre_extension(
    body: &Body,
    plans: &[FacePlan],
    edge: EdgeId,
    entries: &[Incidence],
    mitre_params: &BTreeMap<(usize, VertexId), f64>,
    resolved_points: &BTreeMap<VertexId, Point3<f64>>,
    tolerances: &Tolerances,
    cache: &mut PcurveCache,
) -> Result<Option<BoundaryExtension>, OffsetError> {
    let Some(entry) = entries.first() else {
        return Ok(None);
    };
    let plan_index = entry.plan_index;
    if entries.iter().any(|other| other.plan_index != plan_index) {
        return Ok(None);
    }
    let Some(wall) = ExtrusionWall::of_plan(body, plan_index, &plans[plan_index], tolerances)
    else {
        return Ok(None);
    };
    let edge_geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
        entity: EntityRef::Edge(edge),
    })?;
    if edge_geometry.degenerated {
        return Ok(None);
    }
    let range = edge_geometry.range;
    let start_vertex = body
        .topo()
        .edge_start(edge)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
    let end_vertex = body
        .topo()
        .edge_end(edge)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
    let span = wall_profile_span(
        body,
        plan_index,
        &plans[plan_index],
        edge,
        entry.use_sense,
        start_vertex,
        end_vertex,
        mitre_params,
        tolerances,
        cache,
    );
    let Some(span) = span else {
        return Ok(None);
    };
    let mapped = &span.mapped;
    let v_iso = span.v_iso;
    let u_start = span.u_start;
    let u_end = span.u_end;
    if (u_start - mapped.point(range.0).x).abs() <= tolerances.linear
        && (u_end - mapped.point(range.1).x).abs() <= tolerances.linear
    {
        return Ok(None);
    }
    if (u_end - u_start).abs() <= f64::EPSILON {
        return Ok(None);
    }
    let mid_t = 0.5 * (range.0 + range.1);
    let anchor = edge_geometry
        .curve
        .point(mid_t)
        .map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
    let profile = WallProfile {
        wall: &wall,
        anchor,
        window: wall.profile_window(),
    };
    let samples = 33usize;
    let mut points = Vec::with_capacity(samples);
    let mut uvs = Vec::with_capacity(samples);
    for index in 0..samples {
        let t = index as f64 / (samples - 1) as f64;
        let u = u_start + (u_end - u_start) * t;
        let point = profile
            .point_at(u)
            .map_err(|_| OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(edge),
                kind: "mitre section evaluation on a boundary profile edge",
            })?;
        points.push(Vector4::new(point.x, point.y, point.z, 1.0));
        uvs.push(Vector4::new(u, v_iso, 0.0, 1.0));
    }
    // The mitre corners' own resolves are authoritative at the endpoints:
    // the endpoint sample and its pcurve uv ride the resolved vertex.
    for (slot, (vertex, u)) in [
        (0usize, (start_vertex, u_start)),
        (samples - 1, (end_vertex, u_end)),
    ] {
        let Some(&vertex_point) = resolved_points.get(&vertex) else {
            continue;
        };
        let section = profile
            .point_at(u)
            .map_err(|_| OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(edge),
                kind: "mitre section evaluation on a boundary profile edge",
            })?;
        let ride = (vertex_point - section).dot(&wall.dir);
        points[slot] = Vector4::new(vertex_point.x, vertex_point.y, vertex_point.z, 1.0);
        uvs[slot] = Vector4::new(u, v_iso + ride, 0.0, 1.0);
    }
    let spline = ocad_geom::interpolate::interpolate_curve(&points, (0.0, 1.0)).map_err(|_| {
        OffsetError::InvalidResult {
            reason: "mitre boundary interpolation failed",
        }
    })?;
    let pcurve_spline =
        ocad_geom::interpolate::interpolate_curve(&uvs, (0.0, 1.0)).map_err(|_| {
            OffsetError::InvalidResult {
                reason: "mitre boundary pcurve interpolation failed",
            }
        })?;
    let mut error = 0.0f64;
    for index in 0..(samples - 1) {
        let t = (index as f64 + 0.5) / (samples - 1) as f64;
        let u = u_start + (u_end - u_start) * t;
        let wanted = profile
            .point_at(u)
            .map_err(|_| OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(edge),
                kind: "mitre section evaluation on a boundary profile edge",
            })?;
        let uv = Curve2::Spline(pcurve_spline.clone()).point(t);
        let got = plans[plan_index]
            .offset_surface
            .point(uv.x, uv.y)
            .map_err(|_| OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(edge),
                kind: "mitre boundary pcurve evaluation off the carrier",
            })?;
        error = error.max((got - wanted).norm());
    }
    if error > tolerances.linear * 64.0 {
        return Ok(None);
    }
    Ok(Some(BoundaryExtension {
        plan_index,
        curve: Curve3::Spline(spline),
        range: (0.0, 1.0),
        pcurve: Curve2::Spline(pcurve_spline),
        error,
    }))
}

/// The shared image of the source edge between an extrusion wall and a
/// plane cap: the wall's offset section over the endpoints' parameters,
/// each section point swept along the wall's own ruling onto the cap
/// (the reference's enlarged-face intersection reduced to the profile
/// plane; the wall and cap pcurves ride the same samples, so the edge
/// meets the mitre rulings exactly at the resolved corners).
struct WallCapEdge {
    involved: BTreeSet<usize>,
    curve: Curve3,
    range: (f64, f64),
    pcurves: BTreeMap<usize, (Curve2, (f64, f64))>,
    error: f64,
}

#[allow(clippy::too_many_arguments)]
fn resolve_wall_cap_edge(
    body: &Body,
    plans: &[FacePlan],
    edge: EdgeId,
    entries: &[Incidence],
    mitre_params: &BTreeMap<(usize, VertexId), f64>,
    resolved_points: &BTreeMap<VertexId, Point3<f64>>,
    tolerances: &Tolerances,
    cache: &mut PcurveCache,
) -> Result<Option<WallCapEdge>, OffsetError> {
    if entries.len() != 2 {
        return Ok(None);
    }
    let mut wall: Option<ExtrusionWall> = None;
    let mut wall_entry: Option<&Incidence> = None;
    let mut cap: Option<OffsetCap> = None;
    for entry in entries {
        if let Some(found) =
            ExtrusionWall::of_plan(body, entry.plan_index, &plans[entry.plan_index], tolerances)
        {
            if wall.is_some() {
                // Two walls: the ruling arm owns the pair.
                return Ok(None);
            }
            wall = Some(found);
            wall_entry = Some(entry);
        } else if let Some(found) = offset_cap_of_plan(entry.plan_index, &plans[entry.plan_index]) {
            if cap.is_some() {
                return Ok(None);
            }
            cap = Some(found);
        } else {
            return Ok(None);
        }
    }
    let (Some(wall), Some(wall_entry), Some(cap)) = (wall, wall_entry, cap) else {
        return Ok(None);
    };
    let edge_geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
        entity: EntityRef::Edge(edge),
    })?;
    if edge_geometry.degenerated {
        return Ok(None);
    }
    let range = edge_geometry.range;
    let start_vertex = body
        .topo()
        .edge_start(edge)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
    let end_vertex = body
        .topo()
        .edge_end(edge)
        .ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
    let Some(span) = wall_profile_span(
        body,
        wall.plan_index,
        &plans[wall.plan_index],
        edge,
        wall_entry.use_sense,
        start_vertex,
        end_vertex,
        mitre_params,
        tolerances,
        cache,
    ) else {
        return Ok(None);
    };
    // No mitre endpoint on this wall: the source-uv image still agrees
    // with the cap through the ordinary path.
    if (span.u_start - span.mapped.point(range.0).x).abs() <= tolerances.linear
        && (span.u_end - span.mapped.point(range.1).x).abs() <= tolerances.linear
    {
        return Ok(None);
    }
    if (span.u_end - span.u_start).abs() <= f64::EPSILON {
        return Ok(None);
    }
    let offset_plane = wall.offset_plane();
    // The plane-cap fast path: the wall's offset plane meets the cap's
    // offset plane in one exact line shared by both faces (the
    // reference's plane-plane fast path). Each endpoint's ride is one
    // linear solve of the cap-plane equation; both pcurves are the
    // line's affine images, so the section carries no sampling error.
    if let (Some(wall_plane), OffsetCapCarrier::Plane(cap_plane)) = (&offset_plane, &cap.carrier) {
        let cap_normal = cap_plane.normal();
        let denom = wall.dir.dot(&cap_normal);
        if denom.abs() <= 1.0e-300 {
            return Ok(None);
        }
        let mut endpoints = Vec::with_capacity(2);
        for u in [span.u_start, span.u_end] {
            let (basis_point, _) = wall.basis.point_and_derivative_extended(u).map_err(|_| {
                OffsetError::UnsupportedGeometry {
                    entity: EntityRef::Edge(edge),
                    kind: "wall basis evaluation on a wall-cap edge",
                }
            })?;
            let lifted = basis_point.coords + wall_plane.normal() * wall.distance;
            let ride = -(lifted - cap_plane.origin().coords).dot(&cap_normal) / denom;
            let point = lifted + wall.dir * ride;
            let ride_v = (point - basis_point.coords).dot(&wall.dir);
            endpoints.push((u, ride_v, Point3::from(point)));
        }
        let (u_start, v_start, start) = endpoints[0];
        let (u_end, v_end, end) = endpoints[1];
        let delta = end.coords - start.coords;
        // The line carriers ride arc length: the shared range runs 0..L
        // and the pcurve directions scale by 1/L to match.
        let length = delta.norm();
        if length <= tolerances.linear {
            return Ok(None);
        }
        let line =
            Line3::try_new(start, delta / length).map_err(|_| OffsetError::InvalidResult {
                reason: "plane-cap section line construction failed",
            })?;
        let wall_pcurve = Curve2::Line(
            ocad_geom::Line2::try_new(
                nalgebra::Point2::new(u_start, v_start),
                nalgebra::Vector2::new((u_end - u_start) / length, (v_end - v_start) / length),
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "plane-cap wall pcurve construction failed",
            })?,
        );
        let start_uv = cap.uv_of(start).ok_or(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Edge(edge),
            kind: "cap uv projection on a wall-cap edge",
        })?;
        let end_uv = cap.uv_of(end).ok_or(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Edge(edge),
            kind: "cap uv projection on a wall-cap edge",
        })?;
        let cap_pcurve = Curve2::Line(
            ocad_geom::Line2::try_new(
                nalgebra::Point2::new(start_uv.0, start_uv.1),
                nalgebra::Vector2::new(
                    (end_uv.0 - start_uv.0) / length,
                    (end_uv.1 - start_uv.1) / length,
                ),
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "plane-cap cap pcurve construction failed",
            })?,
        );
        return Ok(Some(WallCapEdge {
            involved: BTreeSet::from([wall.plan_index, cap.plan_index]),
            curve: Curve3::Line(line),
            range: (0.0, length),
            pcurves: BTreeMap::from([
                (wall.plan_index, (wall_pcurve, (0.0, length))),
                (cap.plan_index, (cap_pcurve, (0.0, length))),
            ]),
            error: 0.0,
        }));
    }
    let mid_t = 0.5 * (range.0 + range.1);
    let anchor = edge_geometry
        .curve
        .point(mid_t)
        .map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
    let profile = WallProfile {
        wall: &wall,
        anchor,
        window: wall.profile_window(),
    };
    // The section curve samples: seed each sample's cap uv from the
    // source edge's own uv on the cap (the section sits within
    // O(distance) of the boundary), then refine the constrained
    // parameter against the wall's offset plane by scalar Newton.
    let corner_uvs: Vec<(f64, f64)> = (0..2)
        .filter_map(|index| {
            let vertex = if index == 0 { start_vertex } else { end_vertex };
            let corner = resolved_points.get(&vertex)?;
            cap.uv_of(*corner)
        })
        .collect();
    if corner_uvs.len() != 2 {
        return Ok(None);
    }
    // The section samples ride the wall carrier's own iso: each sample's
    // ruling runs through the wall carrier's point at the profile
    // position and crosses the cap carrier once (the reference's
    // line-face intersection, seeded from the shared vertex side), so the
    // wall-side pcurve data stays exact in the carrier's own
    // parameterization.
    // Dense sampling: the section rides across the carrier's spline
    // segment breaks (only C2 there), so the interpolant's deviation runs
    // like the fourth power of the sample pitch.
    let samples = 129usize;
    let mut points = Vec::with_capacity(samples);
    let mut wall_uvs = Vec::with_capacity(samples);
    let mut cap_uvs = Vec::with_capacity(samples);
    for index in 0..samples {
        let t = index as f64 / (samples - 1) as f64;
        let u = span.u_start + (span.u_end - span.u_start) * t;
        let (cap_uv, section_point) = {
            let section = profile
                .point_at(u)
                .map_err(|_| OffsetError::UnsupportedGeometry {
                    entity: EntityRef::Edge(edge),
                    kind: "wall section evaluation on a wall-cap edge",
                })?;
            let ruling =
                Line3::try_new(section, wall.dir).map_err(|_| OffsetError::InvalidResult {
                    reason: "wall-cap ruling construction failed",
                })?;
            let seed = cap.uv_of(section).ok_or(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(edge),
                kind: "cap uv projection on a wall-cap edge",
            })?;
            cap.crossing_with_ruling(&ruling, section, seed, tolerances.linear * 256.0)
                .map(|(point, uv)| (uv, point))
                .ok_or(OffsetError::UnsupportedGeometry {
                    entity: EntityRef::Edge(edge),
                    kind: "cap crossing refinement on a wall-cap edge",
                })?
        };
        // Wall uv: the ride from the section point back to the wall's
        // basis (the offset displacement is perpendicular to the sweep,
        // so the ride is the wall's own v).
        let (basis_point, _) = wall.basis.point_and_derivative_extended(u).map_err(|_| {
            OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(edge),
                kind: "wall basis evaluation on a wall-cap edge",
            }
        })?;
        let wall_v = (section_point - basis_point).dot(&wall.dir);
        points.push(Vector4::new(
            section_point.x,
            section_point.y,
            section_point.z,
            1.0,
        ));
        wall_uvs.push(Vector4::new(u, wall_v, 0.0, 1.0));
        cap_uvs.push(Vector4::new(cap_uv.0, cap_uv.1, 0.0, 1.0));
    }
    let spline = ocad_geom::interpolate::interpolate_curve(&points, (0.0, 1.0)).map_err(|_| {
        OffsetError::InvalidResult {
            reason: "wall-cap edge interpolation failed",
        }
    })?;
    let wall_pcurve =
        ocad_geom::interpolate::interpolate_curve(&wall_uvs, (0.0, 1.0)).map_err(|_| {
            OffsetError::InvalidResult {
                reason: "wall-cap wall pcurve interpolation failed",
            }
        })?;
    let cap_pcurve =
        ocad_geom::interpolate::interpolate_curve(&cap_uvs, (0.0, 1.0)).map_err(|_| {
            OffsetError::InvalidResult {
                reason: "wall-cap cap pcurve interpolation failed",
            }
        })?;
    // The section's own solve gate is the edge's declared accuracy: the
    // samples are converged onto the section and both pcurve fits
    // reproduce them, so no separate fit-validation pass (the reference
    // declares the intersection's accuracy from its own solve).
    let error = tolerances.linear * 256.0;
    Ok(Some(WallCapEdge {
        involved: BTreeSet::from([wall.plan_index, cap.plan_index]),
        curve: Curve3::Spline(spline),
        range: (0.0, 1.0),
        pcurves: BTreeMap::from([
            (wall.plan_index, (Curve2::Spline(wall_pcurve), (0.0, 1.0))),
            (cap.plan_index, (Curve2::Spline(cap_pcurve), (0.0, 1.0))),
        ]),
        error,
    }))
}
fn face_offset_point(
    plan: &FacePlan,
    point: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<Point3<f64>, OffsetError> {
    if let (Surface::Cone(cone), Surface::Cone(_)) =
        (&plan.source_geometry.surface, &plan.offset_surface)
    {
        let vector = point - cone.apex();
        let axial = vector.dot(&cone.axis());
        let radial = vector - cone.axis() * axial;
        let scale = point.coords.norm().max(1.0);
        if radial.norm() <= tolerances.linear * scale {
            if let Surface::Cone(mapped) = &plan.offset_surface {
                return Ok(mapped.apex());
            }
        }
    }
    let normal = base_surface_normal(&plan.source_geometry.surface, point, tolerances)?;
    Ok(point + normal * plan.surface_distance)
}

fn mapped_pcurve_for_edge(
    body: &Body,
    plan_index: usize,
    plan: &FacePlan,
    edge: EdgeId,
    use_sense: Sense,
    tolerances: &Tolerances,
    cache: &mut PcurveCache,
) -> Result<(Curve2, (f64, f64)), OffsetError> {
    let key = (plan_index, edge);
    if let Some(cached) = cache.get(&key) {
        return Ok(cached.clone());
    }
    let edge_geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
        entity: EntityRef::Edge(edge),
    })?;
    let (base_curve, base_range) =
        if let Some(pcurve) = body.face_pcurve_for_use(plan.source_face, edge, use_sense) {
            (pcurve.curve.clone(), pcurve.range)
        } else if let Some(pcurve) = body.face_pcurve(plan.source_face, edge) {
            (pcurve.curve.clone(), pcurve.range)
        } else {
            let image = ocad_topoalgo::project_curve(
                &plan.source_geometry.surface,
                &edge_geometry.curve,
                edge_geometry.range,
                tolerances.linear,
            )
            .ok_or(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(edge),
                kind: "edge image on source surface",
            })?;
            (image.curve, edge_geometry.range)
        };
    let mapped = map_curve2(&base_curve, plan.surface_map, base_range)?;
    let mapped = clamp_curve2_to_domain(&mapped, &plan.offset_surface);
    let value = (mapped, base_range);
    cache.insert(key, value.clone());
    Ok(value)
}

fn clamp_curve2_to_domain(curve: &Curve2, surface: &Surface) -> Curve2 {
    if !matches!(surface, Surface::Spline(_) | Surface::Offset(_)) {
        return curve.clone();
    }
    let (u0, u1, v0, v1) = surface.uv_bounds();
    if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()) {
        return curve.clone();
    }
    match curve {
        Curve2::Spline(spline) => {
            let controls: Vec<Vector4<f64>> = spline
                .controls()
                .iter()
                .map(|control| {
                    Vector4::new(
                        control.x.clamp(u0, u1),
                        control.y.clamp(v0, v1),
                        control.z,
                        control.w,
                    )
                })
                .collect();
            BSplineCurve::try_new(spline.degree(), spline.knots().to_vec(), controls)
                .map(Curve2::Spline)
                .unwrap_or_else(|_| curve.clone())
        }
        _ => curve.clone(),
    }
}

fn map_curve2(curve: &Curve2, map: SurfaceMap, range: (f64, f64)) -> Result<Curve2, OffsetError> {
    match map {
        SurfaceMap::Identity => Ok(curve.clone()),
        SurfaceMap::Affine { du, dv } => translate_curve2_any(curve, du, dv, range),
    }
}

fn translate_curve2_any(
    curve: &Curve2,
    du: f64,
    dv: f64,
    range: (f64, f64),
) -> Result<Curve2, OffsetError> {
    if let Some(translated) = ocad_topoalgo::projection::translate_curve2(curve, du, dv) {
        return Ok(translated);
    }
    match curve {
        Curve2::Trimmed(trimmed) => {
            let basis = translate_curve2_any(&trimmed.basis, du, dv, range)?;
            Ok(Curve2::Trimmed(Box::new(ocad_geom::TrimmedCurve2 {
                basis,
                u1: trimmed.u1,
                u2: trimmed.u2,
                sense: trimmed.sense,
            })))
        }
        Curve2::Offset(offset) => {
            let basis = translate_curve2_any(&offset.basis, du, dv, range)?;
            Ok(Curve2::Offset(Box::new(ocad_geom::OffsetCurve2 {
                basis,
                distance: offset.distance,
            })))
        }
        _ => {
            let mut points = Vec::with_capacity(17);
            for index in 0..17 {
                let t = range.0 + (range.1 - range.0) * index as f64 / 16.0;
                let p = curve.point(t);
                points.push(Vector4::new(p.x + du, p.y + dv, 0.0, 1.0));
            }
            let spline =
                ocad_geom::interpolate::interpolate_curve(&points, range).map_err(|_| {
                    OffsetError::InvalidInput {
                        reason: "pcurve parameter translation failed",
                    }
                })?;
            Ok(Curve2::Spline(spline))
        }
    }
}

fn mapped_images_agree(
    surface_a: &Surface,
    curve_a: &Curve2,
    surface_b: &Surface,
    curve_b: &Curve2,
    range: (f64, f64),
    tolerance: f64,
) -> bool {
    for index in 0..=8 {
        let t = range.0 + (range.1 - range.0) * index as f64 / 8.0;
        let uva = curve_a.point(t);
        let uvb = curve_b.point(t);
        let (Ok(pa), Ok(pb)) = (surface_a.point(uva.x, uva.y), surface_b.point(uvb.x, uvb.y))
        else {
            return false;
        };
        if (pa - pb).norm() > tolerance {
            return false;
        }
    }
    true
}

struct FittedCurve {
    curve: Curve3,
    error: f64,
}

fn fit_curve_on_surface(
    surface: &Surface,
    pcurve: &Curve2,
    range: (f64, f64),
    tolerances: &Tolerances,
) -> Result<FittedCurve, OffsetError> {
    if range.1 <= range.0 {
        return Err(OffsetError::InvalidInput {
            reason: "edge range is not increasing",
        });
    }
    let tolerance = tolerances.linear.max(f64::MIN_POSITIVE);
    let sample_points = |count: usize| -> Result<Vec<(f64, Point3<f64>)>, OffsetError> {
        let mut points = Vec::with_capacity(count);
        for index in 0..count {
            let t = range.0 + (range.1 - range.0) * index as f64 / (count - 1) as f64;
            let uv = pcurve.point(t);
            let point = surface
                .point(uv.x, uv.y)
                .map_err(|_| OffsetError::InvalidInput {
                    reason: "offset surface evaluation failed",
                })?;
            points.push((t, point));
        }
        Ok(points)
    };
    let points = sample_points(17)?;
    if let Some(fitted) = fit_line(&points, range, tolerance)? {
        return Ok(fitted);
    }
    if let Some(fitted) = fit_circle(&points, range, tolerance, tolerances)? {
        return Ok(fitted);
    }
    let mut best: Option<FittedCurve> = None;
    for count in [17usize, 33, 65, 129, 257] {
        let points = sample_points(count)?;
        let control_points: Vec<Vector4<f64>> = points
            .iter()
            .map(|(_, p)| Vector4::new(p.x, p.y, p.z, 1.0))
            .collect();
        let Ok(spline) = ocad_geom::interpolate::interpolate_curve(&control_points, range) else {
            return Err(OffsetError::InvalidInput {
                reason: "offset edge interpolation failed",
            });
        };
        let mut max_error = 0.0f64;
        for pair in points.windows(2) {
            let t = 0.5 * (pair[0].0 + pair[1].0);
            let uv = pcurve.point(t);
            let wanted = surface
                .point(uv.x, uv.y)
                .map_err(|_| OffsetError::InvalidInput {
                    reason: "offset surface evaluation failed",
                })?;
            let got = spline.point(t).map_err(|_| OffsetError::InvalidInput {
                reason: "offset edge evaluation failed",
            })?;
            max_error = max_error.max((got - wanted).norm());
        }
        let fitted = FittedCurve {
            curve: Curve3::Spline(spline),
            error: max_error,
        };
        let done = max_error <= tolerance;
        if best
            .as_ref()
            .is_none_or(|current| fitted.error < current.error)
        {
            best = Some(fitted);
        }
        if done {
            break;
        }
    }
    best.ok_or(OffsetError::InvalidInput {
        reason: "offset edge fit failed",
    })
}

fn fit_line(
    points: &[(f64, Point3<f64>)],
    range: (f64, f64),
    tolerance: f64,
) -> Result<Option<FittedCurve>, OffsetError> {
    let Some(&(t0, p0)) = points.first() else {
        return Ok(None);
    };
    let Some(&(t1, p1)) = points.last() else {
        return Ok(None);
    };
    let chord = p1 - p0;
    let length = chord.norm();
    if length <= tolerance {
        return Ok(None);
    }
    let direction = chord / length;
    let mut max_error = 0.0f64;
    let speed = length / (t1 - t0);
    for &(t, point) in points {
        let vector = point - p0;
        let along = vector.dot(&direction);
        let perpendicular = (vector - direction * along).norm();
        let linear = (along - speed * (t - t0)).abs();
        max_error = max_error.max(perpendicular).max(linear);
        if max_error > tolerance {
            return Ok(None);
        }
    }
    if (speed - 1.0).abs() * (t1 - t0).abs() <= tolerance {
        let origin = p0 - direction * t0;
        if let Ok(line) = Line3::try_new(origin, direction) {
            return Ok(Some(FittedCurve {
                curve: Curve3::Line(line),
                error: max_error,
            }));
        }
    }
    let spline = BSplineCurve::try_new(
        1,
        vec![range.0, range.0, range.1, range.1],
        vec![
            Vector4::new(p0.x, p0.y, p0.z, 1.0),
            Vector4::new(p1.x, p1.y, p1.z, 1.0),
        ],
    )
    .map_err(|_| OffsetError::InvalidInput {
        reason: "linear edge spline construction failed",
    })?;
    Ok(Some(FittedCurve {
        curve: Curve3::Spline(spline),
        error: max_error,
    }))
}

fn fit_circle(
    points: &[(f64, Point3<f64>)],
    range: (f64, f64),
    tolerance: f64,
    tolerances: &Tolerances,
) -> Result<Option<FittedCurve>, OffsetError> {
    if points.len() < 5 {
        return Ok(None);
    }
    let scale = points
        .iter()
        .map(|(_, p)| (p - points[0].1).norm())
        .fold(0.0f64, f64::max);
    if scale <= tolerance {
        return Ok(None);
    }
    let mut normal = Vector3::zeros();
    let origin = points[0].1;
    for index in 0..points.len() {
        let a = points[index].1 - origin;
        let b = points[(index + 1) % points.len()].1 - origin;
        normal += a.cross(&b);
    }
    let normal_length = normal.norm();
    if !normal_length.is_finite() || normal_length <= tolerance * scale {
        return Ok(None);
    }
    let normal = normal / normal_length;
    let (e1, e2) = orthonormal_basis(&normal);
    let reference = points[0].1;
    let mut matrix = Matrix3::zeros();
    let mut rhs = Vector3::zeros();
    for &(_, point) in points {
        let vector = point - reference;
        let x = vector.dot(&e1) / scale;
        let y = vector.dot(&e2) / scale;
        let value = x * x + y * y;
        let row = Vector3::new(2.0 * x, 2.0 * y, 1.0);
        matrix += row * row.transpose();
        rhs += row * value;
    }
    let determinant = matrix.determinant();
    if !determinant.is_finite() || determinant.abs() <= f64::MIN_POSITIVE {
        return Ok(None);
    }
    let Some(solution) = matrix.lu().solve(&rhs) else {
        return Ok(None);
    };
    if !solution.iter().all(|value| value.is_finite()) {
        return Ok(None);
    }
    let center = reference + e1 * (solution.x * scale) + e2 * (solution.y * scale);
    let radii: Vec<f64> = points
        .iter()
        .map(|(_, point)| (point - center).norm())
        .collect();
    let radius = radii.iter().sum::<f64>() / radii.len() as f64;
    if !(radius.is_finite() && radius > tolerance) {
        return Ok(None);
    }
    let mut max_error = 0.0f64;
    for value in &radii {
        max_error = max_error.max((value - radius).abs());
    }
    if max_error > tolerance {
        return Ok(None);
    }
    let mut angles = Vec::with_capacity(points.len());
    let mut previous: Option<f64> = None;
    for &(_, point) in points {
        let vector = point - center;
        let angle = atan2(vector.dot(&e2), vector.dot(&e1));
        let unwrapped = match previous {
            None => angle,
            Some(prev) => {
                let mut value = angle;
                while value - prev > std::f64::consts::PI {
                    value -= std::f64::consts::TAU;
                }
                while prev - value > std::f64::consts::PI {
                    value += std::f64::consts::TAU;
                }
                value
            }
        };
        previous = Some(unwrapped);
        angles.push(unwrapped);
    }
    let theta0 = angles[0];
    let t0 = points[0].0;
    let slope = (angles[angles.len() - 1] - theta0) / (range.1 - range.0);
    let angle_tolerance = (tolerance / radius).max(tolerances.angular);
    if (slope.abs() - 1.0).abs() > angle_tolerance {
        return Ok(None);
    }
    for (index, &(t, _)) in points.iter().enumerate() {
        let expected = theta0 + slope * (t - t0);
        if (angles[index] - expected).abs() > angle_tolerance {
            return Ok(None);
        }
    }
    let phase = theta0 - slope * t0;
    let x_dir = e1 * cos(phase) + e2 * sin(phase);
    let y_base = e1 * (-sin(phase)) + e2 * cos(phase);
    let y_dir = y_base * slope.signum();
    let circle =
        Circle3::try_new(center, x_dir, y_dir, radius).map_err(|_| OffsetError::InvalidInput {
            reason: "fitted circle frame is invalid",
        })?;
    Ok(Some(FittedCurve {
        curve: Curve3::Circle(circle),
        error: max_error,
    }))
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

fn add_output_shells(
    body: &Body,
    plans: &[FacePlan],
    output_faces: &[(usize, FaceId)],
    tolerances: &Tolerances,
    builder: &mut BodyBuilder,
) -> Result<Vec<ShellId>, OffsetError> {
    let mut faces_by_plan: BTreeMap<usize, Vec<FaceId>> = BTreeMap::new();
    for &(plan_index, face) in output_faces {
        faces_by_plan.entry(plan_index).or_default().push(face);
    }
    let mut used: BTreeSet<usize> = BTreeSet::new();
    let mut shell_ids = Vec::new();
    for shell_index in 0..body.topo().len_shells() as u32 {
        let shell = ShellId(shell_index);
        let Some(uses) = body.topo().shell_faces(shell) else {
            continue;
        };
        let mut out_uses = Vec::new();
        for use_ in uses {
            if let Some(plan_index) = plans.iter().position(|plan| plan.source_face == use_.face)
                && used.insert(plan_index)
            {
                if let Some(output_list) = faces_by_plan.get(&plan_index) {
                    for &output_face in output_list {
                        out_uses.push(FaceUse {
                            face: output_face,
                            sense: use_.sense,
                        });
                    }
                }
            }
        }
        if !out_uses.is_empty() {
            let shell_tol = body
                .shell_tolerance(shell)
                .unwrap_or(tolerances.linear)
                .max(tolerances.linear);
            shell_ids.push(
                builder
                    .add_shell(
                        out_uses,
                        &Tolerances {
                            linear: shell_tol,
                            angular: tolerances.angular,
                        },
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "offset shell construction failed",
                    })?,
            );
        }
    }
    let leftovers: Vec<FaceUse> = plans
        .iter()
        .enumerate()
        .filter(|(index, _)| !used.contains(index))
        .flat_map(|(index, plan)| {
            faces_by_plan
                .get(&index)
                .into_iter()
                .flatten()
                .map(move |&face| FaceUse {
                    face,
                    sense: plan.face_use_sense,
                })
        })
        .collect();
    if !leftovers.is_empty() {
        shell_ids.push(
            builder
                .add_shell(
                    leftovers,
                    &Tolerances {
                        linear: tolerances.linear,
                        angular: tolerances.angular,
                    },
                )
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "offset shell construction failed",
                })?,
        );
    }
    Ok(shell_ids)
}

// ---------------------------------------------------------------------------
// Planar sharp join path
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct PlanarFace {
    plan_index: usize,
    source_face: FaceId,
    loops: Vec<Loop>,
    output_plane: ocad_geom::Plane,
    offset_vector: Vector3<f64>,
    face_sense: bool,
    tolerance: f64,
}

fn build_planar_sharp_sheet(
    body: &Body,
    plans: &[FacePlan],
    tolerances: &Tolerances,
) -> Result<(Body, Vec<OffsetSheetRecord>), OffsetError> {
    let incidences = collect_incidences(body, plans)?;
    let mut planar_faces = Vec::with_capacity(plans.len());
    for (plan_index, plan) in plans.iter().enumerate() {
        let Surface::Plane(source_plane) = &plan.source_geometry.surface else {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Face(plan.source_face),
                kind: "non-planar sharp sheet",
            });
        };
        let Surface::Plane(output_plane) = &plan.offset_surface else {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Face(plan.source_face),
                kind: "non-planar sharp sheet",
            });
        };
        let offset_vector = output_plane.origin() - source_plane.origin();
        planar_faces.push(PlanarFace {
            plan_index,
            source_face: plan.source_face,
            loops: body
                .topo()
                .face_loops(plan.source_face)
                .ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Face(plan.source_face),
                })?
                .to_vec(),
            output_plane: output_plane.clone(),
            offset_vector,
            face_sense: plan.source_geometry.sense,
            tolerance: plan.tolerance,
        });
    }

    #[derive(Clone, Copy, PartialEq, Eq)]
    enum EdgeKind {
        Shared,
        Sharp,
        Step,
    }
    let mut edge_kinds: BTreeMap<EdgeId, EdgeKind> = BTreeMap::new();
    let mut mitre_lines: BTreeMap<EdgeId, Line3> = BTreeMap::new();
    let mut step_anchor_usage: BTreeMap<EdgeId, Vec<(usize, Sense)>> = BTreeMap::new();
    for (edge, entries) in &incidences {
        let faces: BTreeSet<usize> = entries.iter().map(|entry| entry.plan_index).collect();
        if faces.len() != 2 {
            edge_kinds.insert(*edge, EdgeKind::Shared);
            continue;
        }
        let indices: Vec<usize> = faces.into_iter().collect();
        let face_a = &planar_faces[indices[0]];
        let face_b = &planar_faces[indices[1]];
        let plan_a = &plans[face_a.plan_index];
        let plan_b = &plans[face_b.plan_index];
        let Some((normal_a, normal_b)) =
            face_normals_at_edge(body, plan_a, plan_b, *edge, tolerances)
        else {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(*edge),
                kind: "sharp edge classification",
            });
        };
        if normal_a.cross(&normal_b).norm() <= tolerances.angular && normal_a.dot(&normal_b) > 0.0 {
            let offset_gap = (face_a.offset_vector - face_b.offset_vector).norm();
            let gap_tolerance = tolerances
                .linear
                .max(face_a.tolerance)
                .max(face_b.tolerance);
            if offset_gap > gap_tolerance {
                edge_kinds.insert(*edge, EdgeKind::Step);
                let mut usage = Vec::new();
                for entry in entries {
                    usage.push((entry.plan_index, entry.use_sense));
                }
                step_anchor_usage.insert(*edge, usage);
            } else {
                edge_kinds.insert(*edge, EdgeKind::Shared);
            }
            continue;
        }
        let anchor = edge_anchor(body, *edge)?;
        let line = plane_intersection_line(
            face_a.output_plane.origin(),
            face_a.output_plane.normal(),
            face_b.output_plane.origin(),
            face_b.output_plane.normal(),
            anchor,
            tolerances,
        )
        .ok_or(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Edge(*edge),
            kind: "parallel offset planes at sharp edge",
        })?;
        mitre_lines.insert(*edge, line);
        edge_kinds.insert(*edge, EdgeKind::Sharp);
    }

    let carrier_line = |face: &PlanarFace, edge: EdgeId| -> Result<Line3, OffsetError> {
        if let Some(line) = mitre_lines.get(&edge) {
            return Ok(line.clone());
        }
        let edge_geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        let Curve3::Line(line) = &edge_geometry.curve else {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(edge),
                kind: "curved boundary in sharp planar sheet",
            });
        };
        let origin = line.origin() + face.offset_vector;
        Line3::try_new(origin, line.derivative()).map_err(|_| OffsetError::InvalidResult {
            reason: "offset carrier line is invalid",
        })
    };

    // Solve per-face-face corner candidates, then cluster coincident corners.
    let mut candidate_map: BTreeMap<VertexId, Vec<(usize, Point3<f64>)>> = BTreeMap::new();
    for (face_index, face) in planar_faces.iter().enumerate() {
        let face_tol = face.tolerance.max(tolerances.linear);
        for loop_ in &face.loops {
            let count = loop_.uses.len();
            if count == 0 {
                continue;
            }
            for index in 0..count {
                let current = loop_.uses[index];
                let previous = loop_.uses[(index + count - 1) % count];
                let vertex = traversal_start_vertex(body, current)?;
                let prev_line = carrier_line(face, previous.edge)?;
                let cur_line = carrier_line(face, current.edge)?;
                let point = match intersect_lines_in_plane(
                    &prev_line,
                    &cur_line,
                    face.output_plane.origin(),
                    face.output_plane.normal(),
                    face_tol,
                    tolerances.angular,
                ) {
                    Some(point) => point,
                    None => {
                        let da = prev_line.derivative();
                        let db = cur_line.derivative();
                        let parallel = da.cross(&db).norm() <= tolerances.angular;
                        let collinear = parallel
                            && point_to_line_distance(prev_line.origin(), &cur_line) <= face_tol;
                        if !collinear {
                            return Err(OffsetError::UnresolvedVertex {
                                vertex,
                                faces: vec![face.source_face],
                            });
                        }
                        let source_point =
                            body.point(vertex)
                                .map_err(|_| OffsetError::MissingGeometry {
                                    entity: EntityRef::Vertex(vertex),
                                })?;
                        let target = source_point + face.offset_vector;
                        let direction = prev_line.derivative();
                        let along = (target - prev_line.origin()).dot(&direction);
                        let projected = prev_line.point(along);
                        if plane_projection_distance(
                            projected,
                            face.output_plane.origin(),
                            face.output_plane.normal(),
                        ) > face_tol
                        {
                            return Err(OffsetError::UnresolvedVertex {
                                vertex,
                                faces: vec![face.source_face],
                            });
                        }
                        projected
                    }
                };
                candidate_map
                    .entry(vertex)
                    .or_default()
                    .push((face_index, point));
            }
        }
    }
    let mut builder = BodyBuilder::new();
    let mut face_vertex: BTreeMap<(usize, VertexId), VertexId> = BTreeMap::new();
    for (vertex, entries) in &candidate_map {
        let source_tolerance = body.vertex_tolerance(*vertex).unwrap_or(tolerances.linear);
        let vertex_tolerance = source_tolerance.max(tolerances.linear);
        let mut cluster_points: Vec<Point3<f64>> = Vec::new();
        let mut assigned: Vec<(usize, usize)> = Vec::new();
        for &(face_index, point) in entries {
            if let Some(cluster_index) = cluster_points
                .iter()
                .position(|reference| (point - reference).norm() <= vertex_tolerance)
            {
                if assigned.iter().any(|&(existing_face, existing_cluster)| {
                    existing_face == face_index && existing_cluster != cluster_index
                }) {
                    return Err(OffsetError::UnresolvedVertex {
                        vertex: *vertex,
                        faces: vec![planar_faces[face_index].source_face],
                    });
                }
                assigned.push((face_index, cluster_index));
            } else {
                cluster_points.push(point);
                assigned.push((face_index, cluster_points.len() - 1));
            }
        }
        let mut cluster_ids = Vec::with_capacity(cluster_points.len());
        for point in &cluster_points {
            cluster_ids.push(builder.add_vertex_with_tolerance(*point, vertex_tolerance));
        }
        for (face_index, cluster_index) in assigned {
            face_vertex.insert((face_index, *vertex), cluster_ids[cluster_index]);
        }
    }
    // Non-step shared edges require both incident faces to land on one cluster.
    for (edge, entries) in &incidences {
        if edge_kinds.get(edge) == Some(&EdgeKind::Step) {
            continue;
        }
        let faces: BTreeSet<usize> = entries.iter().map(|entry| entry.plan_index).collect();
        if faces.len() != 2 {
            continue;
        }
        let indices: Vec<usize> = faces.into_iter().collect();
        for endpoint in [body.topo().edge_start(*edge), body.topo().edge_end(*edge)]
            .into_iter()
            .flatten()
        {
            let va = face_vertex.get(&(indices[0], endpoint));
            let vb = face_vertex.get(&(indices[1], endpoint));
            if let (Some(&va), Some(&vb)) = (va, vb)
                && va != vb
            {
                return Err(OffsetError::UnresolvedVertex {
                    vertex: endpoint,
                    faces: vec![
                        planar_faces[indices[0]].source_face,
                        planar_faces[indices[1]].source_face,
                    ],
                });
            }
        }
    }

    let mut new_edge_by_face: BTreeMap<(usize, EdgeId), EdgeId> = BTreeMap::new();
    let mut new_edge_geometry: BTreeMap<EdgeId, (Curve3, (f64, f64))> = BTreeMap::new();
    let mut side_edges: BTreeMap<(VertexId, VertexId), EdgeId> = BTreeMap::new();
    let mut output_faces: Vec<(usize, FaceId)> = Vec::new();
    let mut records: Vec<OffsetSheetRecord> = Vec::new();

    let vertex_point =
        |builder: &BodyBuilder, vertex: VertexId| -> Result<Point3<f64>, OffsetError> {
            builder
                .peek()
                .point(vertex)
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "offset vertex missing",
                })
        };
    let mut sorted_edges: Vec<EdgeId> = incidences.keys().copied().collect();
    sorted_edges.sort();
    for edge in sorted_edges {
        let edge_geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })?;
        if edge_geometry.degenerated {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(edge),
                kind: "degenerate edge in sharp planar sheet",
            });
        }
        if !matches!(edge_geometry.curve, Curve3::Line(_)) {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(edge),
                kind: "curved boundary in sharp planar sheet",
            });
        }
        let start_vertex = body
            .topo()
            .edge_start(edge)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let end_vertex = body
            .topo()
            .edge_end(edge)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let entries = &incidences[&edge];
        let distinct_faces: Vec<usize> = entries
            .iter()
            .map(|entry| entry.plan_index)
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        let kind = edge_kinds.get(&edge).copied().unwrap_or(EdgeKind::Shared);
        let mut edge_tolerance = edge_geometry.tolerance.max(tolerances.linear);
        for &plan_index in &distinct_faces {
            edge_tolerance = edge_tolerance.max(plans[plan_index].tolerance);
        }
        if kind == EdgeKind::Step {
            let mut face_edges: Vec<(usize, EdgeId)> = Vec::new();
            for &plan_index in &distinct_faces {
                let face_index = planar_faces
                    .iter()
                    .position(|face| face.plan_index == plan_index)
                    .ok_or(OffsetError::InvalidResult {
                        reason: "planar face mapping missing",
                    })?;
                let face = &planar_faces[face_index];
                let start_id = *face_vertex.get(&(face_index, start_vertex)).ok_or(
                    OffsetError::MissingGeometry {
                        entity: EntityRef::Vertex(start_vertex),
                    },
                )?;
                let end_id = *face_vertex.get(&(face_index, end_vertex)).ok_or(
                    OffsetError::MissingGeometry {
                        entity: EntityRef::Vertex(end_vertex),
                    },
                )?;
                let start_point = vertex_point(&builder, start_id)?;
                let end_point = vertex_point(&builder, end_id)?;
                let carrier = carrier_line(face, edge)?;
                if point_to_line_distance(start_point, &carrier) > edge_tolerance
                    || point_to_line_distance(end_point, &carrier) > edge_tolerance
                {
                    return Err(OffsetError::InvalidResult {
                        reason: "offset rail leaves its carrier",
                    });
                }
                let delta = end_point - start_point;
                let length = delta.norm();
                if length <= edge_tolerance {
                    // The adjacent offset rails crossed: the walls touch.
                    return Err(OffsetError::WallsTouch {
                        face: Some(face.source_face),
                        edge: Some(edge),
                    });
                }
                let line = Line3::try_new(start_point, delta / length).map_err(|_| {
                    OffsetError::InvalidResult {
                        reason: "offset rail line is invalid",
                    }
                })?;
                let curve = Curve3::Line(line);
                let range = (0.0, length);
                let new_edge = builder
                    .add_edge(
                        curve.clone(),
                        range,
                        start_id,
                        end_id,
                        &Tolerances {
                            linear: edge_tolerance,
                            angular: tolerances.angular,
                        },
                    )
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "offset edge construction failed",
                    })?;
                new_edge_by_face.insert((face_index, edge), new_edge);
                new_edge_geometry.insert(new_edge, (curve, range));
                face_edges.push((face_index, new_edge));
            }
            if face_edges.len() != 2 {
                return Err(OffsetError::UnsupportedGeometry {
                    entity: EntityRef::Edge(edge),
                    kind: "step wall with non-manifold edge",
                });
            }
            let usage = &step_anchor_usage[&edge];
            let sense_for = |plan_index: usize| -> Sense {
                usage
                    .iter()
                    .find(|&&(idx, _)| idx == plan_index)
                    .map(|&(_, sense)| sense)
                    .unwrap_or(Sense::Forward)
            };
            let face_a = planar_faces
                .iter()
                .position(|face| face.plan_index == face_edges[0].0)
                .ok_or(OffsetError::InvalidResult {
                    reason: "step face mapping missing",
                })?;
            let face_b = planar_faces
                .iter()
                .position(|face| face.plan_index == face_edges[1].0)
                .ok_or(OffsetError::InvalidResult {
                    reason: "step face mapping missing",
                })?;
            let a_start =
                *face_vertex
                    .get(&(face_a, start_vertex))
                    .ok_or(OffsetError::MissingGeometry {
                        entity: EntityRef::Vertex(start_vertex),
                    })?;
            let a_end =
                *face_vertex
                    .get(&(face_a, end_vertex))
                    .ok_or(OffsetError::MissingGeometry {
                        entity: EntityRef::Vertex(end_vertex),
                    })?;
            let b_start =
                *face_vertex
                    .get(&(face_b, start_vertex))
                    .ok_or(OffsetError::MissingGeometry {
                        entity: EntityRef::Vertex(start_vertex),
                    })?;
            let b_end =
                *face_vertex
                    .get(&(face_b, end_vertex))
                    .ok_or(OffsetError::MissingGeometry {
                        entity: EntityRef::Vertex(end_vertex),
                    })?;
            let sense_a = sense_for(face_edges[0].0).flipped();
            let sense_b = sense_for(face_edges[1].0).flipped();
            let (a_from, a_to) = if sense_a.is_forward() {
                (a_start, a_end)
            } else {
                (a_end, a_start)
            };
            let (b_from, b_to) = if sense_b.is_forward() {
                (b_start, b_end)
            } else {
                (b_end, b_start)
            };
            let a_to_matches_start = a_to == a_start;
            let b_from_expected = if a_to_matches_start { b_start } else { b_end };
            if b_from != b_from_expected {
                return Err(OffsetError::InvalidResult {
                    reason: "step wall orientation mismatch",
                });
            }
            let b_to_matches_start = b_to == b_start;
            let a_from_expected = if b_to_matches_start { a_start } else { a_end };
            if a_from != a_from_expected {
                return Err(OffsetError::InvalidResult {
                    reason: "step wall orientation mismatch",
                });
            }
            let mut side_edge = |builder: &mut BodyBuilder,
                                 from: VertexId,
                                 to: VertexId|
             -> Result<EdgeUse, OffsetError> {
                if from == to {
                    return Err(OffsetError::InvalidResult {
                        reason: "step wall side edge collapsed",
                    });
                }
                let key = if from < to { (from, to) } else { (to, from) };
                let edge_id = if let Some(&existing) = side_edges.get(&key) {
                    existing
                } else {
                    let p_from = vertex_point(builder, key.0)?;
                    let p_to = vertex_point(builder, key.1)?;
                    let delta = p_to - p_from;
                    let length = delta.norm();
                    if length <= edge_tolerance {
                        return Err(OffsetError::InvalidResult {
                            reason: "step wall side edge collapsed",
                        });
                    }
                    let line = Line3::try_new(p_from, delta / length).map_err(|_| {
                        OffsetError::InvalidResult {
                            reason: "step wall side line is invalid",
                        }
                    })?;
                    let curve = Curve3::Line(line);
                    let range = (0.0, length);
                    let created = builder
                        .add_edge(
                            curve.clone(),
                            range,
                            key.0,
                            key.1,
                            &Tolerances {
                                linear: edge_tolerance,
                                angular: tolerances.angular,
                            },
                        )
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "step wall side edge construction failed",
                        })?;
                    side_edges.insert(key, created);
                    new_edge_geometry.insert(created, (curve, range));
                    created
                };
                let sense = if from == key.0 {
                    Sense::Forward
                } else {
                    Sense::Reversed
                };
                Ok(EdgeUse {
                    edge: edge_id,
                    sense,
                })
            };
            let use_a = EdgeUse {
                edge: face_edges[0].1,
                sense: sense_a,
            };
            let use_b = EdgeUse {
                edge: face_edges[1].1,
                sense: sense_b,
            };
            let side1 = side_edge(&mut builder, a_to, b_from)?;
            let side2 = side_edge(&mut builder, b_to, a_from)?;
            let loop_uses = vec![use_a, side1, use_b, side2];
            // Build the planar step wall from the four vertex points in loop order.
            let mut points = [Point3::origin(); 4];
            // The traversal order is: a_from -> a_to -> b_from -> b_to -> a_from.
            let traversal = [a_from, a_to, b_from, b_to];
            for (slot, vertex) in traversal.iter().enumerate() {
                points[slot] = vertex_point(&builder, *vertex)?;
            }
            let e1 = points[1] - points[0];
            let e2 = points[2] - points[1];
            let normal = e1.cross(&e2);
            let normal_len = normal.norm();
            if !(normal_len.is_finite() && normal_len > tolerances.linear) {
                return Err(OffsetError::InvalidResult {
                    reason: "step wall is degenerate",
                });
            }
            let normal = normal / normal_len;
            if normal.dot(&(points[3] - points[0])).abs() > edge_tolerance {
                return Err(OffsetError::InvalidResult {
                    reason: "step wall corners are not coplanar",
                });
            }
            let u_dir = e1 / e1.norm();
            let v_dir = normal.cross(&u_dir);
            let plane = ocad_geom::Plane::try_new(points[0], u_dir, v_dir).map_err(|_| {
                OffsetError::InvalidResult {
                    reason: "step wall plane frame is invalid",
                }
            })?;
            let step_surface = Surface::Plane(plane);
            let step_tolerance = face_edges
                .iter()
                .map(|&(face_index, _)| planar_faces[face_index].tolerance)
                .fold(edge_tolerance, f64::max);
            let step_loop = Loop { uses: loop_uses };
            let step_face = builder.add_face_unchecked(
                step_surface.clone(),
                true,
                vec![step_loop],
                &Tolerances {
                    linear: step_tolerance,
                    angular: tolerances.angular,
                },
            );
            let step_anchor = face_edges[0].0;
            output_faces.push((step_anchor, step_face));
            records.push(OffsetSheetRecord {
                output_face: step_face,
                source_face: planar_faces[face_a].source_face,
                role: SheetRole::StepWall { edge },
                accuracy: OffsetAccuracy::Exact,
                bound: 0.0,
                tolerance: step_tolerance,
            });
            continue;
        }

        // Shared edge (free, tangent, or sharp mitre).
        let primary_face = distinct_faces
            .iter()
            .copied()
            .find_map(|plan_index| {
                planar_faces
                    .iter()
                    .position(|face| face.plan_index == plan_index)
            })
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Edge(edge),
            })?;
        let face = &planar_faces[primary_face];
        let start_id = *face_vertex.get(&(primary_face, start_vertex)).ok_or(
            OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(start_vertex),
            },
        )?;
        let end_id =
            *face_vertex
                .get(&(primary_face, end_vertex))
                .ok_or(OffsetError::MissingGeometry {
                    entity: EntityRef::Vertex(end_vertex),
                })?;
        let start_point = vertex_point(&builder, start_id)?;
        let end_point = vertex_point(&builder, end_id)?;
        let delta = end_point - start_point;
        let length = delta.norm();
        if length <= edge_tolerance {
            // The adjacent offset rails crossed: the walls touch.
            return Err(OffsetError::WallsTouch {
                face: Some(face.source_face),
                edge: Some(edge),
            });
        }
        let direction = delta / length;
        let carrier = carrier_line(face, edge)?;
        if point_to_line_distance(start_point, &carrier) > edge_tolerance
            || point_to_line_distance(end_point, &carrier) > edge_tolerance
        {
            return Err(OffsetError::InvalidResult {
                reason: "offset edge leaves its carrier",
            });
        }
        let line =
            Line3::try_new(start_point, direction).map_err(|_| OffsetError::InvalidResult {
                reason: "offset edge line is invalid",
            })?;
        let curve = Curve3::Line(line);
        let range = (0.0, length);
        let new_edge = builder
            .add_edge(
                curve.clone(),
                range,
                start_id,
                end_id,
                &Tolerances {
                    linear: edge_tolerance,
                    angular: tolerances.angular,
                },
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "offset edge construction failed",
            })?;
        new_edge_geometry.insert(new_edge, (curve, range));
        for &plan_index in &distinct_faces {
            if let Some(face_index) = planar_faces
                .iter()
                .position(|face| face.plan_index == plan_index)
            {
                new_edge_by_face.insert((face_index, edge), new_edge);
            }
        }
    }

    // Output faces and pcurves for the planar faces themselves.
    for (face_index, face) in planar_faces.iter().enumerate() {
        let plan = &plans[face.plan_index];
        let mut loops = Vec::with_capacity(face.loops.len());
        for loop_ in &face.loops {
            let mut uses = Vec::with_capacity(loop_.uses.len());
            for use_ in &loop_.uses {
                let new_edge = *new_edge_by_face.get(&(face_index, use_.edge)).ok_or(
                    OffsetError::MissingGeometry {
                        entity: EntityRef::Edge(use_.edge),
                    },
                )?;
                uses.push(EdgeUse {
                    edge: new_edge,
                    sense: use_.sense,
                });
            }
            loops.push(Loop { uses });
        }
        let face_tolerances = Tolerances {
            linear: face.tolerance.max(tolerances.linear),
            angular: tolerances.angular,
        };
        let output_face = builder
            .add_face(
                plan.offset_surface.clone(),
                face.face_sense,
                loops,
                &face_tolerances,
            )
            .map_err(|_| OffsetError::InvalidResult {
                reason: "offset face construction failed",
            })?;
        let mut attached = BTreeSet::new();
        for loop_ in &face.loops {
            for use_ in &loop_.uses {
                if !attached.insert(use_.edge) {
                    continue;
                }
                let new_edge = *new_edge_by_face.get(&(face_index, use_.edge)).ok_or(
                    OffsetError::MissingGeometry {
                        entity: EntityRef::Edge(use_.edge),
                    },
                )?;
                let (curve, range) = new_edge_geometry
                    .get(&new_edge)
                    .ok_or(OffsetError::InvalidResult {
                        reason: "offset edge geometry missing",
                    })?
                    .clone();
                let image = ocad_topoalgo::project_curve(
                    &plan.offset_surface,
                    &curve,
                    range,
                    face_tolerances.linear,
                )
                .ok_or(OffsetError::InvalidResult {
                    reason: "offset pcurve projection failed",
                })?;
                builder
                    .add_face_pcurve(output_face, new_edge, image.curve, range)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "offset pcurve attachment failed",
                    })?;
            }
        }
        output_faces.push((face.plan_index, output_face));
        records.push(OffsetSheetRecord {
            output_face,
            source_face: face.source_face,
            role: SheetRole::OffsetFace {
                source: face.source_face,
                displacement: plan.outward_displacement,
                class: plan.class,
            },
            accuracy: plan.accuracy,
            bound: plan.bound,
            tolerance: plan.tolerance,
        });
    }
    // Attach pcurves to the already-created step wall faces.
    for record in records.iter_mut() {
        if !matches!(record.role, SheetRole::StepWall { .. }) {
            continue;
        }
        let step_face = record.output_face;
        let geometry = builder
            .peek()
            .face(step_face)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "step wall face missing",
            })?
            .clone();
        let loops = builder
            .peek()
            .topo()
            .face_loops(step_face)
            .ok_or(OffsetError::InvalidResult {
                reason: "step wall loops missing",
            })?
            .to_vec();
        let mut attached = BTreeSet::new();
        for loop_ in loops {
            for use_ in loop_.uses {
                if !attached.insert(use_.edge) {
                    continue;
                }
                let (curve, range) = new_edge_geometry
                    .get(&use_.edge)
                    .ok_or(OffsetError::InvalidResult {
                        reason: "step wall edge geometry missing",
                    })?
                    .clone();
                let image = ocad_topoalgo::project_curve(
                    &geometry.surface,
                    &curve,
                    range,
                    geometry.tolerance.max(tolerances.linear),
                )
                .ok_or(OffsetError::InvalidResult {
                    reason: "step wall pcurve projection failed",
                })?;
                builder
                    .add_face_pcurve(step_face, use_.edge, image.curve, range)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "step wall pcurve attachment failed",
                    })?;
            }
        }
    }
    add_output_shells(body, plans, &output_faces, tolerances, &mut builder)?;
    let result = builder.build();
    validate_sheet_result(&result, tolerances)?;
    Ok((result, records))
}

fn traversal_start_vertex(body: &Body, use_: EdgeUse) -> Result<VertexId, OffsetError> {
    if use_.sense.is_forward() {
        body.topo().edge_start(use_.edge)
    } else {
        body.topo().edge_end(use_.edge)
    }
    .ok_or(OffsetError::MissingGeometry {
        entity: EntityRef::Edge(use_.edge),
    })
}

fn edge_anchor(body: &Body, edge: EdgeId) -> Result<Point3<f64>, OffsetError> {
    let geometry = body.edge(edge).map_err(|_| OffsetError::MissingGeometry {
        entity: EntityRef::Edge(edge),
    })?;
    let mid = 0.5 * (geometry.range.0 + geometry.range.1);
    geometry
        .curve
        .point(mid)
        .map_err(|_| OffsetError::MissingGeometry {
            entity: EntityRef::Edge(edge),
        })
}

fn plane_intersection_line(
    p1: Point3<f64>,
    n1: Vector3<f64>,
    p2: Point3<f64>,
    n2: Vector3<f64>,
    anchor: Point3<f64>,
    tolerances: &Tolerances,
) -> Option<Line3> {
    let n1 = n1.normalize();
    let n2 = n2.normalize();
    let direction = n1.cross(&n2);
    let length = direction.norm();
    if !length.is_finite() || length <= tolerances.angular {
        return None;
    }
    let direction = direction / length;
    let matrix = Matrix3::new(
        n1.x,
        n1.y,
        n1.z,
        n2.x,
        n2.y,
        n2.z,
        direction.x,
        direction.y,
        direction.z,
    );
    let rhs = Vector3::new(
        n1.dot(&p1.coords),
        n2.dot(&p2.coords),
        direction.dot(&anchor.coords),
    );
    let solution = matrix.lu().solve(&rhs)?;
    if !solution.iter().all(|value| value.is_finite()) {
        return None;
    }
    Line3::try_new(Point3::from(solution), direction).ok()
}

fn intersect_lines_in_plane(
    a: &Line3,
    b: &Line3,
    plane_origin: Point3<f64>,
    plane_normal: Vector3<f64>,
    tolerance: f64,
    angular: f64,
) -> Option<Point3<f64>> {
    let da = a.derivative();
    let db = b.derivative();
    let cross = da.cross(&db);
    let length = cross.norm();
    if !length.is_finite() || length <= angular.max(f64::MIN_POSITIVE) {
        return None;
    }
    let delta = b.origin() - a.origin();
    let scalar = delta.cross(&db).dot(&cross) / (length * length);
    let point = a.point(scalar);
    if point_to_line_distance(point, b) > tolerance {
        return None;
    }
    if plane_normal.dot(&(point - plane_origin)).abs() > tolerance {
        return None;
    }
    let _ = plane_origin;
    Some(point)
}

fn point_to_line_distance(point: Point3<f64>, line: &Line3) -> f64 {
    let delta = point - line.origin();
    let direction = line.derivative();
    let along = delta.dot(&direction);
    (delta - direction * along).norm()
}

fn plane_projection_distance(point: Point3<f64>, origin: Point3<f64>, normal: Vector3<f64>) -> f64 {
    ((point - origin).dot(&normal)).abs()
}

// ---------------------------------------------------------------------------
// Result validation
// ---------------------------------------------------------------------------

fn validate_sheet_result(body: &Body, tolerances: &Tolerances) -> Result<(), OffsetError> {
    if body.topo().len_solids() != 0 {
        return Err(OffsetError::InvalidResult {
            reason: "sheet offset produced solids",
        });
    }
    if body.topo().len_faces() == 0 || body.topo().len_shells() == 0 {
        return Err(OffsetError::InvalidResult {
            reason: "sheet offset produced no faces or shells",
        });
    }
    let mut uses: BTreeMap<EdgeId, Vec<(FaceId, bool)>> = BTreeMap::new();
    for face_index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(face_index);
        for use_ in body.topo().iter_face_edge_uses(face) {
            uses.entry(use_.edge)
                .or_default()
                .push((face, use_.sense.is_forward()));
        }
    }
    for (edge, entries) in &uses {
        let edge_geometry = body.edge(*edge).map_err(|_| OffsetError::InvalidResult {
            reason: "result edge has no geometry",
        })?;
        if edge_geometry.degenerated {
            if entries.len() > 2 {
                return Err(OffsetError::InvalidResult {
                    reason: "degenerate edge overused",
                });
            }
            continue;
        }
        let forward = entries.iter().filter(|(_, sense)| *sense).count();
        let backward = entries.len() - forward;
        let valid = entries.len() == 1 || (entries.len() == 2 && forward == 1 && backward == 1);
        if !valid {
            return Err(OffsetError::InvalidResult {
                reason: "edge is not used once or twice with opposite senses",
            });
        }
    }
    for face_index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(face_index);
        let geometry = body.face(face).map_err(|_| OffsetError::InvalidResult {
            reason: "result face has no geometry",
        })?;
        let Some(loops) = body.topo().face_loops(face) else {
            return Err(OffsetError::InvalidResult {
                reason: "result face has no loops",
            });
        };
        for loop_ in loops {
            for use_ in &loop_.uses {
                let edge_geometry =
                    body.edge(use_.edge)
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "result loop edge missing",
                        })?;
                if edge_geometry.degenerated {
                    continue;
                }
                let pcurve =
                    body.face_pcurve(face, use_.edge)
                        .ok_or(OffsetError::InvalidResult {
                            reason: "result face edge has no pcurve",
                        })?;
                let (t0, t1) = edge_geometry.range;
                for index in 0..=8 {
                    let t = t0 + (t1 - t0) * index as f64 / 8.0;
                    let uv = pcurve.curve.point(t);
                    // The mitre pcurves ride past the source trimming;
                    // the carrier evaluates there by its own extension.
                    let surface_point = geometry
                        .surface
                        .point_and_derivatives_extended(uv.x, uv.y)
                        .map(|(point, _, _)| point)
                        .map_err(|_| OffsetError::InvalidResult {
                            reason: "result surface evaluation failed",
                        })?;
                    let edge_point =
                        edge_geometry
                            .curve
                            .point(t)
                            .map_err(|_| OffsetError::InvalidResult {
                                reason: "result edge evaluation failed",
                            })?;
                    let allowed = face_allowed(geometry, edge_geometry, tolerances);
                    if (surface_point - edge_point).norm() > allowed {
                        return Err(OffsetError::InvalidResult {
                            reason: "result pcurve and edge disagree",
                        });
                    }
                }
            }
        }
    }
    Ok(())
}

fn face_allowed(
    face: &FaceGeometry,
    edge: &ocad_brep::EdgeGeometry,
    tolerances: &Tolerances,
) -> f64 {
    face.tolerance + edge.tolerance + tolerances.linear
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_build::prim::{box_solid, cone_solid, cylinder_solid, sphere_solid, torus_solid};
    use ocad_geom::{BSplineSurface, Line2};
    use ocad_topo::SolidId;

    fn tols() -> Tolerances {
        Tolerances {
            linear: 1.0e-7,
            angular: 1.0e-12,
        }
    }

    fn sharp() -> OffsetOptions {
        OffsetOptions {
            join: OffsetJoin::Sharp,
            certify: false,
        }
    }

    fn assert_pcurve_edge_consistent(body: &Body, tolerances: &Tolerances) {
        for face_index in 0..body.topo().len_faces() as u32 {
            let face = FaceId(face_index);
            let geometry = body.face(face).unwrap();
            for loop_ in body.topo().face_loops(face).unwrap() {
                for use_ in &loop_.uses {
                    let edge = body.edge(use_.edge).unwrap();
                    if edge.degenerated {
                        continue;
                    }
                    let pcurve = body
                        .face_pcurve_for_use(face, use_.edge, use_.sense)
                        .or_else(|| body.face_pcurve(face, use_.edge))
                        .expect("output face must carry a pcurve");
                    let (t0, t1) = edge.range;
                    for index in 0..=8 {
                        let t = t0 + (t1 - t0) * index as f64 / 8.0;
                        let uv = pcurve.curve.point(t);
                        let surface_point = geometry
                            .surface
                            .point_and_derivatives_extended(uv.x, uv.y)
                            .unwrap()
                            .0;
                        let edge_point = edge.curve.point(t).unwrap();
                        let allowed = geometry.tolerance + edge.tolerance + tolerances.linear;
                        assert!(
                            (surface_point - edge_point).norm() <= allowed,
                            "pcurve/edge mismatch on {face:?}/{edge:?}: {} > {allowed}",
                            (surface_point - edge_point).norm()
                        );
                    }
                }
            }
        }
    }

    fn assert_open_sheet(body: &Body) {
        assert_eq!(body.topo().len_solids(), 0);
        assert!(body.topo().len_shells() >= 1);
        assert!(body.topo().len_faces() >= 1);
    }

    #[test]
    fn analytic_primitive_faces_offset_exactly_and_keep_types() {
        let tolerances = tols();
        // Plane face (x-min of a box).
        let box_body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let plane_face = FaceId(0);
        let original_face = box_body.face(plane_face).unwrap().clone();
        let result = offset_face(&box_body, plane_face, 0.5, &sharp(), &tolerances).unwrap();
        assert_open_sheet(&result);
        assert_eq!(result.topo().len_faces(), 1);
        assert_eq!(result.topo().len_shells(), 1);
        let Surface::Plane(base_plane) = &original_face.surface else {
            panic!("expected plane");
        };
        let Surface::Plane(offset_plane) = &result.face(FaceId(0)).unwrap().surface else {
            panic!("expected plane");
        };
        let outward = box_body.face_outward_normal(plane_face, base_plane.normal());
        assert!((offset_plane.origin() - (base_plane.origin() + outward * 0.5)).norm() < 1.0e-12);
        assert_pcurve_edge_consistent(&result, &tolerances);
        assert_eq!(
            format!("{:?}", box_body.face(plane_face).unwrap().surface),
            format!("{:?}", original_face.surface)
        );

        // Cylinder wall.
        let cylinder = cylinder_solid(2.0, 3.0).unwrap();
        let saved_surface = cylinder.face(FaceId(0)).unwrap().surface.clone();
        let result = offset_face(&cylinder, FaceId(0), 0.5, &sharp(), &tolerances).unwrap();
        assert_open_sheet(&result);
        let Surface::Cylinder(offset) = &result.face(FaceId(0)).unwrap().surface else {
            panic!("expected cylinder");
        };
        assert!((offset.radius() - 2.5).abs() < 1.0e-12);
        assert_pcurve_edge_consistent(&result, &tolerances);
        assert_eq!(
            format!("{:?}", cylinder.face(FaceId(0)).unwrap().surface),
            format!("{:?}", saved_surface)
        );

        // Cone wall (frustum).
        let cone = cone_solid(2.0, 1.0, 3.0).unwrap();
        let result = offset_face(&cone, FaceId(0), 0.25, &sharp(), &tolerances).unwrap();
        assert_open_sheet(&result);
        assert!(matches!(
            result.face(FaceId(0)).unwrap().surface,
            Surface::Cone(_)
        ));
        assert_pcurve_edge_consistent(&result, &tolerances);

        // Sphere face with degenerate pole edges and seam edge.
        let sphere = sphere_solid(2.0).unwrap();
        let result = offset_face(&sphere, FaceId(0), 0.5, &sharp(), &tolerances).unwrap();
        assert_open_sheet(&result);
        let Surface::Sphere(offset) = &result.face(FaceId(0)).unwrap().surface else {
            panic!("expected sphere");
        };
        assert!((offset.radius() - 2.5).abs() < 1.0e-12);
        assert_pcurve_edge_consistent(&result, &tolerances);

        // Torus face with both seam circles.
        let torus = torus_solid(3.0, 1.0).unwrap();
        let result = offset_face(&torus, FaceId(0), 0.25, &sharp(), &tolerances).unwrap();
        assert_open_sheet(&result);
        let Surface::Torus(offset) = &result.face(FaceId(0)).unwrap().surface else {
            panic!("expected torus");
        };
        assert!((offset.major_radius() - 3.0).abs() < 1.0e-12);
        assert!((offset.minor_radius() - 1.25).abs() < 1.0e-12);
        assert_pcurve_edge_consistent(&result, &tolerances);
    }

    #[test]
    fn max_safe_offset_binds_the_face_with_smallest_radius() {
        let tolerances = tols();
        let cylinder = cylinder_solid(2.0, 3.0).unwrap();
        let offset = offset_face(&cylinder, FaceId(0), 0.5, &sharp(), &tolerances).unwrap();
        let safe = max_safe_offset(&offset, OffsetKind::Sheet, &tolerances).unwrap();
        assert!((safe.max_distance - 2.5).abs() < 1.0e-12);
        assert_eq!(safe.binding, Some(EntityRef::Face(FaceId(0))));
    }

    #[test]
    fn offset_errors_leave_input_unchanged() {
        let tolerances = Tolerances {
            linear: 1.0e-7,
            angular: 1.0e-12,
        };
        let cylinder = cylinder_solid(2.0, 3.0).unwrap();
        let before_surface = cylinder.face(FaceId(0)).unwrap().surface.clone();
        let before_faces = cylinder.topo().len_faces();
        let before_edges = cylinder.topo().len_edges();
        let before_vertices = cylinder.topo().len_vertices();
        let error = offset_face(&cylinder, FaceId(0), -2.0, &sharp(), &tolerances).unwrap_err();
        assert!(
            matches!(
                error,
                OffsetError::Collapsed {
                    entity: Some(EntityRef::Face(_)),
                    ..
                }
            ),
            "{error:?}"
        );
        assert_eq!(cylinder.topo().len_faces(), before_faces);
        assert_eq!(cylinder.topo().len_edges(), before_edges);
        assert_eq!(cylinder.topo().len_vertices(), before_vertices);
        assert_eq!(
            format!("{:?}", cylinder.face(FaceId(0)).unwrap().surface),
            format!("{:?}", before_surface)
        );

        let empty = Body::new();
        let error = max_safe_offset(&empty, OffsetKind::Sheet, &tolerances).unwrap();
        assert_eq!(error.max_distance, f64::INFINITY);
        assert!(error.binding.is_none());
    }

    fn graph_spline_patch(coefficient: f64, saddle: bool) -> (Body, FaceId) {
        let knots = vec![-1.0, -1.0, -1.0, 1.0, 1.0, 1.0];
        let axis = [-1.0f64, 0.0, 1.0];
        let square = [1.0f64, -1.0, 1.0];
        let mut controls = Vec::new();
        for j in 0..3 {
            for i in 0..3 {
                let z = if saddle {
                    coefficient * (square[i] - square[j])
                } else {
                    coefficient * (square[i] + square[j])
                };
                controls.push(Vector4::new(axis[i], axis[j], z, 1.0));
            }
        }
        let surface = BSplineSurface::try_new(2, 2, knots.clone(), knots, controls).unwrap();
        let point_at = |u: f64, v: f64| surface.point(u, v).unwrap();
        let mut builder = BodyBuilder::new();
        let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
        let vertices: Vec<VertexId> = corners
            .iter()
            .map(|&(u, v)| builder.add_vertex(point_at(u, v)))
            .collect();
        let sample_curve = |fixed_u: Option<f64>, fixed_v: Option<f64>| -> Curve3 {
            let mut points = Vec::new();
            for index in 0..=8 {
                let t = -1.0 + 2.0 * index as f64 / 8.0;
                let p = match (fixed_u, fixed_v) {
                    (None, Some(v)) => point_at(t, v),
                    (Some(u), None) => point_at(u, t),
                    _ => panic!("single fixed coordinate required"),
                };
                points.push(Vector4::new(p.x, p.y, p.z, 1.0));
            }
            let spline = ocad_geom::interpolate::interpolate_curve(&points, (-1.0, 1.0)).unwrap();
            Curve3::Spline(spline)
        };
        let edges = [
            (sample_curve(None, Some(-1.0)), vertices[0], vertices[1]),
            (sample_curve(Some(1.0), None), vertices[1], vertices[2]),
            (sample_curve(None, Some(1.0)), vertices[3], vertices[2]),
            (sample_curve(Some(-1.0), None), vertices[0], vertices[3]),
        ];
        let mut edge_ids = Vec::new();
        for (curve, start, end) in edges {
            edge_ids.push(
                builder
                    .add_edge(curve, (-1.0, 1.0), start, end, &tolerances())
                    .unwrap(),
            );
        }
        let loop_ = Loop {
            uses: vec![
                EdgeUse {
                    edge: edge_ids[0],
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: edge_ids[1],
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: edge_ids[2],
                    sense: Sense::Reversed,
                },
                EdgeUse {
                    edge: edge_ids[3],
                    sense: Sense::Reversed,
                },
            ],
        };
        let face = builder
            .add_face(Surface::Spline(surface), true, vec![loop_], &tolerances())
            .unwrap();
        let shell = builder
            .add_shell(
                vec![FaceUse {
                    face,
                    sense: Sense::Forward,
                }],
                &tolerances(),
            )
            .unwrap();
        let _ = shell;
        (builder.build(), face)
    }

    fn tolerances() -> Tolerances {
        Tolerances {
            linear: 1.0e-7,
            angular: 1.0e-12,
        }
    }

    #[test]
    fn spline_face_offset_is_uncertified_and_tracks_accuracy() {
        let (body, face) = graph_spline_patch(1.5, false);
        let options = sharp();
        let tolerances = Tolerances {
            linear: 1.0e-3,
            angular: 1.0e-9,
        };
        let (result, records) =
            offset_face_with_records(&body, face, 0.1, &options, &tolerances).unwrap();
        assert_open_sheet(&result);
        assert_eq!(records.len(), 1);
        let record = &records[0];
        assert_eq!(record.source_face, face);
        assert_eq!(record.accuracy, OffsetAccuracy::Uncertified);
        assert!(record.bound <= tolerances.linear);
        assert!(record.tolerance >= record.bound);
        let geometry = result.face(record.output_face).unwrap();
        assert!(matches!(geometry.surface, Surface::Offset(_)));
        assert!(geometry.tolerance >= record.bound);
        assert_pcurve_edge_consistent(&result, &tolerances);
    }

    /// The ruled Bezier patch of the offset corpus (a quadratic-in-u,
    /// linear-in-v pole grid): its offset working net cannot reach the
    /// 1e-7 bound inside the refinement budget, and the offset surface
    /// stays as the exact definition carrier with an uncertified record.
    fn ruled_bezier_patch_face() -> (Body, FaceId) {
        let row0 = [(0.0, 0.0, 0.0), (0.0, 5.0, 5.0), (2.0, 14.0, 3.0)];
        let row1 = [(10.0, -5.0, -3.0), (13.0, 3.0, 0.0), (12.0, 10.0, 5.0)];
        let mut controls = Vec::new();
        for row in [row0, row1] {
            for (x, y, z) in row {
                controls.push(Vector4::new(x, y, z, 1.0));
            }
        }
        let surface = BSplineSurface::try_new(
            2,
            1,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let point_at = |u: f64, v: f64| surface.point(u, v).unwrap();
        let mut builder = BodyBuilder::new();
        let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
        let vertices: Vec<VertexId> = corners
            .iter()
            .map(|&(u, v)| builder.add_vertex(point_at(u, v)))
            .collect();
        let sample_curve = |fixed_u: Option<f64>, fixed_v: Option<f64>| -> Curve3 {
            let mut points = Vec::new();
            for index in 0..=8 {
                let t = index as f64 / 8.0;
                let p = match (fixed_u, fixed_v) {
                    (None, Some(v)) => point_at(t, v),
                    (Some(u), None) => point_at(u, t),
                    _ => panic!("single fixed coordinate required"),
                };
                points.push(Vector4::new(p.x, p.y, p.z, 1.0));
            }
            Curve3::Spline(ocad_geom::interpolate::interpolate_curve(&points, (0.0, 1.0)).unwrap())
        };
        let edges = [
            (sample_curve(None, Some(0.0)), vertices[0], vertices[1]),
            (sample_curve(Some(1.0), None), vertices[1], vertices[2]),
            (sample_curve(None, Some(1.0)), vertices[3], vertices[2]),
            (sample_curve(Some(0.0), None), vertices[0], vertices[3]),
        ];
        let mut edge_ids = Vec::new();
        for (curve, start, end) in edges {
            edge_ids.push(
                builder
                    .add_edge(curve, (0.0, 1.0), start, end, &tols())
                    .unwrap(),
            );
        }
        // The v=1 and u=0 iso geometries run against the traversal; their
        // loop uses reverse them so the chain closes around the patch.
        let loop_ = Loop {
            uses: vec![
                EdgeUse {
                    edge: edge_ids[0],
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: edge_ids[1],
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: edge_ids[2],
                    sense: Sense::Reversed,
                },
                EdgeUse {
                    edge: edge_ids[3],
                    sense: Sense::Reversed,
                },
            ],
        };
        builder
            .add_face(Surface::Spline(surface), true, vec![loop_], &tols())
            .unwrap();
        (builder.build(), FaceId(0))
    }

    #[test]
    fn ruled_bezier_offset_keeps_the_exact_carrier_when_the_net_budget_runs_out() {
        let (body, face) = ruled_bezier_patch_face();
        let before = format!("{:?}", body.face(face).unwrap().surface);
        let tolerances = tols();
        let (result, records) =
            offset_face_with_records(&body, face, 1.0, &sharp(), &tolerances).unwrap();
        assert_open_sheet(&result);
        assert_eq!(records.len(), 1);
        let record = &records[0];
        assert_eq!(record.source_face, face);
        assert_eq!(record.accuracy, OffsetAccuracy::Uncertified);
        assert!(
            record.bound > tolerances.linear,
            "measured bound {} must exceed the tolerance",
            record.bound
        );
        let geometry = result.face(record.output_face).unwrap();
        assert!(matches!(geometry.surface, Surface::Offset(_)));
        assert!(geometry.tolerance >= record.bound);
        assert_pcurve_edge_consistent(&result, &tolerances);
        assert_eq!(format!("{:?}", body.face(face).unwrap().surface), before);
    }

    #[test]
    fn ruled_bezier_offset_still_rejects_when_certification_is_demanded() {
        let (body, face) = ruled_bezier_patch_face();
        let options = OffsetOptions {
            join: OffsetJoin::Sharp,
            certify: true,
        };
        let error = offset_face(&body, face, 1.0, &options, &tols()).unwrap_err();
        assert!(
            matches!(error, OffsetError::NotCertified { .. }),
            "{error:?}"
        );
        assert!(matches!(
            body.face(face).unwrap().surface,
            Surface::Spline(_)
        ));
    }

    #[test]
    fn revolution_face_offset_keeps_the_exact_carrier_and_folds_beyond_the_meridian() {
        // A circular-arc meridian revolved about +Z: the surface folds at
        // the arc radius; offsets inside it stay exact carriers.
        let arc = ocad_geom::Circle3::try_new(
            nalgebra::Point3::new(2.0, 0.0, 0.0),
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap();
        let basis = Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
            basis: Curve3::Circle(arc),
            u1: 0.0,
            u2: std::f64::consts::FRAC_PI_2,
            sense: true,
        }));
        let surface = ocad_brep::RevolutionSurface::try_new(
            basis,
            nalgebra::Point3::origin(),
            nalgebra::Vector3::new(0.0, 0.0, 1.0),
        )
        .unwrap();
        let mut builder = BodyBuilder::new();
        let point_at = |u: f64, v: f64| Surface::Revolution(surface.clone()).point(u, v).unwrap();
        let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
        let vertices: Vec<VertexId> = corners
            .iter()
            .map(|&(u, v)| builder.add_vertex(point_at(u, v)))
            .collect();
        let sample = |fixed_u: Option<f64>, fixed_v: Option<f64>| -> Curve3 {
            let mut points = Vec::new();
            for index in 0..=8 {
                let t = index as f64 / 8.0;
                let p = match (fixed_u, fixed_v) {
                    (None, Some(v)) => point_at(t, v),
                    (Some(u), None) => point_at(u, t),
                    _ => panic!("single fixed coordinate required"),
                };
                points.push(Vector4::new(p.x, p.y, p.z, 1.0));
            }
            Curve3::Spline(ocad_geom::interpolate::interpolate_curve(&points, (0.0, 1.0)).unwrap())
        };
        let edges = [
            (sample(None, Some(0.0)), vertices[0], vertices[1]),
            (sample(Some(1.0), None), vertices[1], vertices[2]),
            (sample(None, Some(1.0)), vertices[3], vertices[2]),
            (sample(Some(0.0), None), vertices[0], vertices[3]),
        ];
        let mut edge_ids = Vec::new();
        for (curve, start, end) in edges {
            edge_ids.push(
                builder
                    .add_edge(curve, (0.0, 1.0), start, end, &tols())
                    .unwrap(),
            );
        }
        let loop_ = Loop {
            uses: vec![
                EdgeUse {
                    edge: edge_ids[0],
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: edge_ids[1],
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: edge_ids[2],
                    sense: Sense::Reversed,
                },
                EdgeUse {
                    edge: edge_ids[3],
                    sense: Sense::Reversed,
                },
            ],
        };
        builder
            .add_face(
                Surface::Revolution(surface.clone()),
                true,
                vec![loop_],
                &tols(),
            )
            .unwrap();
        let body = builder.build();
        let face = FaceId(0);

        // Inside the meridian radius: the offset keeps the exact definition.
        let (result, records) =
            offset_face_with_records(&body, face, 0.2, &sharp(), &tols()).unwrap();
        assert_open_sheet(&result);
        assert_eq!(records.len(), 1);
        assert_eq!(records[0].accuracy, OffsetAccuracy::Exact);
        assert_eq!(records[0].bound, 0.0);
        assert!(matches!(
            result.face(records[0].output_face).unwrap().surface,
            Surface::Offset(_)
        ));
        assert_pcurve_edge_consistent(&result, &tols());

        // The safe-offset query answers the sampled meridian minimum (the
        // arc radius 1.0), not an unbounded guess.
        let safe = max_safe_offset(&body, OffsetKind::Face, &tols()).unwrap();
        assert!(
            (safe.max_distance - 1.0).abs() <= 1.0e-3,
            "max_safe {}",
            safe.max_distance
        );
        assert_eq!(safe.binding, Some(EntityRef::Face(face)));

        // At the meridian radius the surface folds: typed rejection with a
        // maximum safe distance at the sampled radius.
        let error = offset_face(&body, face, 1.0, &sharp(), &tols()).unwrap_err();
        match error {
            OffsetError::Folded {
                entity: Some(EntityRef::Face(found)),
                max_safe,
                ..
            } => {
                assert_eq!(found, face);
                assert!(max_safe > 0.9 && max_safe <= 1.0 + 1.0e-6, "{max_safe}");
            }
            other => panic!("expected folded, got {other:?}"),
        }
    }

    #[test]
    fn self_intersecting_spindle_torus_offset_is_rejected() {
        let tolerances = tols();
        let torus = torus_solid(3.0, 1.0).unwrap();
        let before = format!("{:?}", torus.face(FaceId(0)).unwrap().surface);
        let error = offset_face(&torus, FaceId(0), 2.0, &sharp(), &tolerances).unwrap_err();
        assert!(
            matches!(
                error,
                OffsetError::SelfIntersects {
                    faces: [Some(_), None],
                    ..
                }
            ),
            "{error:?}"
        );
        assert_eq!(
            format!("{:?}", torus.face(FaceId(0)).unwrap().surface),
            before
        );
    }

    #[test]
    fn folded_spline_face_is_rejected() {
        let (body, face) = graph_spline_patch(4.0, true);
        let tolerances = Tolerances {
            linear: 1.0e-3,
            angular: 1.0e-9,
        };
        let error = offset_face(&body, face, 0.2, &sharp(), &tolerances).unwrap_err();
        match error {
            OffsetError::Folded {
                entity: Some(EntityRef::Face(found)),
                max_safe,
                ..
            } => {
                assert_eq!(found, face);
                assert!(max_safe > 0.0 && max_safe < 0.2);
            }
            other => panic!("expected folded error, got {other:?}"),
        }
        assert_eq!(body.topo().len_faces(), 1);
    }

    #[test]
    fn two_face_planar_sharp_sheet_meets_on_the_mitre_line() {
        let tolerances = tols();
        let height = 2.0;
        let width = 2.5;
        let angle = std::f64::consts::FRAC_PI_3;
        let u2 = Vector3::new(angle.cos(), angle.sin(), 0.0);
        let a = Point3::origin();
        let b = Point3::new(0.0, 0.0, height);
        let c = Point3::new(width, 0.0, 0.0);
        let d = Point3::new(width, 0.0, height);
        let e = Point3::from(u2 * width);
        let f = Point3::from(u2 * width + Vector3::new(0.0, 0.0, height));
        let mut builder = BodyBuilder::new();
        let va = builder.add_vertex(a);
        let vb = builder.add_vertex(b);
        let vc = builder.add_vertex(c);
        let vd = builder.add_vertex(d);
        let ve = builder.add_vertex(e);
        let vf = builder.add_vertex(f);
        let line = |p: Point3<f64>, q: Point3<f64>| {
            let delta = q - p;
            let length = delta.norm();
            Curve3::Line(Line3::try_new(p, delta / length).unwrap())
        };
        let make_edge = |builder: &mut BodyBuilder,
                         p: Point3<f64>,
                         q: Point3<f64>,
                         start: VertexId,
                         end: VertexId| {
            let delta = q - p;
            let length = delta.norm();
            builder
                .add_edge(line(p, q), (0.0, length), start, end, &tolerances)
                .unwrap()
        };
        let e_hinge = make_edge(&mut builder, a, b, va, vb);
        let e_f1_bottom = make_edge(&mut builder, a, c, va, vc);
        let e_f1_outer = make_edge(&mut builder, c, d, vc, vd);
        let e_f1_top = make_edge(&mut builder, d, b, vd, vb);
        let e_f2_bottom = make_edge(&mut builder, a, e, va, ve);
        let e_f2_outer = make_edge(&mut builder, e, f, ve, vf);
        let e_f2_top = make_edge(&mut builder, f, b, vf, vb);
        // Face 1: plane y = 0, normal +y, CCW loop A->B->D->C.
        let plane1 =
            ocad_geom::Plane::try_new(a, Vector3::new(0.0, 0.0, 1.0), Vector3::new(1.0, 0.0, 0.0))
                .unwrap();
        let f1 = builder
            .add_face(
                Surface::Plane(plane1),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_hinge,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_f1_top,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_f1_outer,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_f1_bottom,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tolerances,
            )
            .unwrap();
        // Face 2: plane spanned by z and u2, clockwise loop around its
        // natural normal (sense=false) with the hinge traversed reversed:
        // the consistent sheet orientation.
        let plane2 = ocad_geom::Plane::try_new(a, Vector3::new(0.0, 0.0, 1.0), u2).unwrap();
        let f2 = builder
            .add_face(
                Surface::Plane(plane2),
                false,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_hinge,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_f2_bottom,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_f2_outer,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_f2_top,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tolerances,
            )
            .unwrap();
        let shell = builder
            .add_shell(
                vec![
                    FaceUse {
                        face: f1,
                        sense: Sense::Forward,
                    },
                    FaceUse {
                        face: f2,
                        sense: Sense::Forward,
                    },
                ],
                &tolerances,
            )
            .unwrap();
        let _ = shell;
        let sheet = builder.build();
        let distance = 0.25;
        let result = offset_sheet(&sheet, distance, &sharp(), &tolerances).unwrap();
        assert_open_sheet(&result);
        assert_eq!(result.topo().len_faces(), 2);
        assert_eq!(result.topo().len_shells(), 1);
        assert_pcurve_edge_consistent(&result, &tolerances);
        // The mitre line lies at the intersection of the two offset planes.
        let x_m = distance * (1.0 + angle.cos()) / angle.sin();
        let y_m = distance;
        let mut mitre_edges = 0usize;
        for face_index in 0..2 {
            let face = FaceId(face_index);
            for loop_ in result.topo().face_loops(face).unwrap() {
                for use_ in &loop_.uses {
                    let edge = result.edge(use_.edge).unwrap();
                    let p0 = edge.curve.point(edge.range.0).unwrap();
                    let p1 = edge.curve.point(edge.range.1).unwrap();
                    let on_mitre = (p0.x - x_m).abs() < 1.0e-9
                        && (p0.y - y_m).abs() < 1.0e-9
                        && (p1.x - x_m).abs() < 1.0e-9
                        && (p1.y - y_m).abs() < 1.0e-9;
                    if on_mitre {
                        mitre_edges += 1;
                    }
                }
            }
        }
        assert_eq!(mitre_edges, 2, "mitre edge must be shared by both faces");
    }

    #[test]
    fn tangent_coplanar_faces_share_the_offset_edge() {
        let tolerances = tols();
        let z = 0.0;
        let a = Point3::new(0.0, 0.0, z);
        let b = Point3::new(0.0, 1.0, z);
        let c = Point3::new(1.0, 1.0, z);
        let d = Point3::new(1.0, 0.0, z);
        let e = Point3::new(2.0, 0.0, z);
        let f = Point3::new(2.0, 1.0, z);
        let mut builder = BodyBuilder::new();
        let va = builder.add_vertex(a);
        let vb = builder.add_vertex(b);
        let vc = builder.add_vertex(c);
        let vd = builder.add_vertex(d);
        let ve = builder.add_vertex(e);
        let vf = builder.add_vertex(f);
        let add_line = |builder: &mut BodyBuilder,
                        p: Point3<f64>,
                        q: Point3<f64>,
                        start: VertexId,
                        end: VertexId| {
            let delta = q - p;
            let length = delta.norm();
            builder
                .add_edge(
                    Curve3::Line(Line3::try_new(p, delta / length).unwrap()),
                    (0.0, length),
                    start,
                    end,
                    &tolerances,
                )
                .unwrap()
        };
        let e_left_outer = add_line(&mut builder, a, b, va, vb);
        let e_top_left = add_line(&mut builder, b, c, vb, vc);
        let e_shared = add_line(&mut builder, d, c, vd, vc);
        let e_bottom_left = add_line(&mut builder, a, d, va, vd);
        let e_bottom_right = add_line(&mut builder, d, e, vd, ve);
        let e_right_outer = add_line(&mut builder, e, f, ve, vf);
        let e_top_right = add_line(&mut builder, f, c, vf, vc);
        let plane =
            ocad_geom::Plane::try_new(a, Vector3::new(1.0, 0.0, 0.0), Vector3::new(0.0, 1.0, 0.0))
                .unwrap();
        let left = builder
            .add_face(
                Surface::Plane(plane.clone()),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_left_outer,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_top_left,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_shared,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_bottom_left,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tolerances,
            )
            .unwrap();
        let right = builder
            .add_face(
                Surface::Plane(plane),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_shared,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_top_right,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_right_outer,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_bottom_right,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tolerances,
            )
            .unwrap();
        builder
            .add_shell(
                vec![
                    FaceUse {
                        face: left,
                        sense: Sense::Forward,
                    },
                    FaceUse {
                        face: right,
                        sense: Sense::Forward,
                    },
                ],
                &tolerances,
            )
            .unwrap();
        let sheet = builder.build();
        let result = offset_sheet(&sheet, 0.3, &sharp(), &tolerances).unwrap();
        assert_open_sheet(&result);
        assert_eq!(result.topo().len_faces(), 2);
        assert_pcurve_edge_consistent(&result, &tolerances);
        let mut shared = 0usize;
        for face_index in 0..2 {
            let face = FaceId(face_index);
            for use_ in result.topo().iter_face_edge_uses(face) {
                let edge = result.edge(use_.edge).unwrap();
                let p0 = edge.curve.point(edge.range.0).unwrap();
                let p1 = edge.curve.point(edge.range.1).unwrap();
                if (p0.z - 0.3).abs() < 1.0e-9
                    && (p1.z - 0.3).abs() < 1.0e-9
                    && (p0.x - 1.0).abs() < 1.0e-9
                    && (p1.x - 1.0).abs() < 1.0e-9
                {
                    shared += 1;
                }
            }
        }
        assert_eq!(shared, 2, "shared tangent edge must be used once per face");
        let _ = SolidId(0);
    }

    /// An open square tube: four extrusion walls over the unit square
    /// profile, z in [0, 1], outward senses, no caps.
    fn square_tube_sheet() -> Body {
        let tolerances = tols();
        let profile = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ];
        let mut builder = BodyBuilder::new();
        let mut ids = Vec::new();
        for corner in &profile {
            for z in [0.0, 1.0] {
                let point = *corner + Vector3::new(0.0, 0.0, z);
                ids.push(builder.add_vertex(point));
            }
        }
        let bottom = |corner: usize| ids[2 * corner];
        let top = |corner: usize| ids[2 * corner + 1];
        let mut profile_edges = Vec::new();
        let mut top_edges = Vec::new();
        let mut rulings = Vec::new();
        for corner in 0..4 {
            let next = (corner + 1) % 4;
            let start = profile[corner];
            let delta = profile[next] - start;
            let length = delta.norm();
            profile_edges.push(
                builder
                    .add_edge(
                        Curve3::Line(Line3::try_new(start, delta / length).unwrap()),
                        (0.0, length),
                        bottom(corner),
                        bottom(next),
                        &tolerances,
                    )
                    .unwrap(),
            );
            let top_start = start + Vector3::new(0.0, 0.0, 1.0);
            top_edges.push(
                builder
                    .add_edge(
                        Curve3::Line(Line3::try_new(top_start, delta / length).unwrap()),
                        (0.0, length),
                        top(corner),
                        top(next),
                        &tolerances,
                    )
                    .unwrap(),
            );
            rulings.push(
                builder
                    .add_edge(
                        Curve3::Line(Line3::try_new(start, Vector3::new(0.0, 0.0, 1.0)).unwrap()),
                        (0.0, 1.0),
                        bottom(corner),
                        top(corner),
                        &tolerances,
                    )
                    .unwrap(),
            );
        }
        let mut faces = Vec::new();
        for corner in 0..4 {
            let next = (corner + 1) % 4;
            let start = profile[corner];
            let delta = profile[next] - start;
            let length = delta.norm();
            let surface = Surface::Extrusion(ocad_brep::ExtrusionSurface {
                basis: Curve3::Line(Line3::try_new(start, delta / length).unwrap()),
                dir: Vector3::new(0.0, 0.0, 1.0),
            });
            faces.push(
                builder
                    .add_face(
                        surface,
                        true,
                        vec![Loop {
                            uses: vec![
                                EdgeUse {
                                    edge: profile_edges[corner],
                                    sense: Sense::Forward,
                                },
                                EdgeUse {
                                    edge: rulings[next],
                                    sense: Sense::Forward,
                                },
                                EdgeUse {
                                    edge: top_edges[corner],
                                    sense: Sense::Reversed,
                                },
                                EdgeUse {
                                    edge: rulings[corner],
                                    sense: Sense::Reversed,
                                },
                            ],
                        }],
                        &tolerances,
                    )
                    .unwrap(),
            );
            let wall = faces.last().copied().unwrap();
            let iso_v = |v: f64| {
                Curve2::Line(
                    Line2::try_new(
                        nalgebra::Point2::new(0.0, v),
                        nalgebra::Vector2::new(1.0, 0.0),
                    )
                    .unwrap(),
                )
            };
            let iso_u = |u: f64| {
                Curve2::Line(
                    Line2::try_new(
                        nalgebra::Point2::new(u, 0.0),
                        nalgebra::Vector2::new(0.0, 1.0),
                    )
                    .unwrap(),
                )
            };
            builder
                .add_face_pcurve_with_sense(
                    wall,
                    profile_edges[corner],
                    iso_v(0.0),
                    (0.0, length),
                    Some(Sense::Forward),
                )
                .unwrap();
            builder
                .add_face_pcurve_with_sense(
                    wall,
                    rulings[next],
                    iso_u(length),
                    (0.0, 1.0),
                    Some(Sense::Forward),
                )
                .unwrap();
            builder
                .add_face_pcurve_with_sense(
                    wall,
                    top_edges[corner],
                    iso_v(1.0),
                    (0.0, length),
                    Some(Sense::Reversed),
                )
                .unwrap();
            builder
                .add_face_pcurve_with_sense(
                    wall,
                    rulings[corner],
                    iso_u(0.0),
                    (0.0, 1.0),
                    Some(Sense::Reversed),
                )
                .unwrap();
        }
        builder
            .add_shell(
                faces
                    .iter()
                    .map(|&face| FaceUse {
                        face,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &tolerances,
            )
            .unwrap();
        builder.build()
    }

    #[test]
    fn sharp_offset_of_extrusion_walls_mitres_the_rulings() {
        let tolerances = tols();
        let sheet = square_tube_sheet();
        let spec = OffsetSpec::Faces {
            faces: vec![FaceId(0), FaceId(1), FaceId(2), FaceId(3)],
            distance: 0.1,
        };
        let result = offset_by_spec(&sheet, &spec, &sharp(), &tolerances).unwrap();
        assert_open_sheet(&result);
        assert_eq!(result.topo().len_faces(), 4);
        // The sharp offset of the tube grows each wall outward; the mitre
        // rulings run along the sweep at the offset square's corners.
        let corners = [
            Point3::new(-0.1, -0.1, 0.0),
            Point3::new(-0.1, -0.1, 1.0),
            Point3::new(1.1, -0.1, 0.0),
            Point3::new(1.1, -0.1, 1.0),
            Point3::new(1.1, 1.1, 0.0),
            Point3::new(1.1, 1.1, 1.0),
            Point3::new(-0.1, 1.1, 0.0),
            Point3::new(-0.1, 1.1, 1.0),
        ];
        assert_eq!(result.topo().len_vertices(), 8);
        for index in 0..result.topo().len_vertices() as u32 {
            let point = result.point(VertexId(index)).unwrap();
            let nearest = corners
                .iter()
                .map(|corner| (point - *corner).norm())
                .fold(f64::INFINITY, f64::min);
            assert!(
                nearest <= tolerances.linear * 8.0,
                "vertex {index} at {point:?} is not a mitre corner"
            );
        }
        // Every wall keeps its full profile length: the total sheet area
        // stays 4 * 1.2 * 1.
        let mut area = 0.0;
        for index in 0..result.topo().len_faces() as u32 {
            let face = FaceId(index);
            let use_ = FaceUse {
                face,
                sense: Sense::Forward,
            };
            area += ocad_topoalgo::face_area(&result, &use_, &tolerances).unwrap();
        }
        assert!((area - 4.8).abs() < 1.0e-4, "sheet area {area}");
        assert_pcurve_edge_consistent(&result, &tolerances);
    }

    #[test]
    fn parallel_extrusion_sections_cross_at_the_corner() {
        let tolerances = tols();
        let wall_a = ExtrusionWall {
            plan_index: 0,
            dir: Vector3::new(0.0, 0.0, 1.0),
            distance: 0.1,
            basis: Curve3::Line(
                Line3::try_new(Point3::new(0.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0)).unwrap(),
            ),
            u_window: (0.0, 1.0),
        };
        let wall_b = ExtrusionWall {
            plan_index: 3,
            dir: Vector3::new(0.0, 0.0, 1.0),
            distance: 0.1,
            basis: Curve3::Line(
                Line3::try_new(Point3::new(0.0, 1.0, 0.0), Vector3::new(0.0, -1.0, 0.0)).unwrap(),
            ),
            u_window: (0.0, 1.0),
        };
        let (point, params) = solve_parallel_extrusion_mitre(
            &wall_a,
            &wall_b,
            Point3::new(0.0, 0.0, 0.0),
            &tolerances,
        )
        .expect("the two sections cross at the offset corner");
        assert!(
            (point.x + 0.1).abs() < 1.0e-6
                && (point.y + 0.1).abs() < 1.0e-6
                && point.z.abs() < 1.0e-9,
            "crossing at {point:?}, expected the offset corner (-0.1, -0.1, 0)"
        );
        assert!(
            (params[0] + 0.1).abs() < 1.0e-6,
            "wall a param {}",
            params[0]
        );
        assert!(
            (params[1] - 1.1).abs() < 1.0e-6,
            "wall b param {}",
            params[1]
        );
    }

    #[test]
    fn line_and_offset_bezier_sections_cross_past_the_domain() {
        let tolerances = tols();
        let wall_a = ExtrusionWall {
            plan_index: 0,
            dir: Vector3::new(0.0, 0.0, 1.0),
            distance: 0.1,
            basis: Curve3::Line(
                Line3::try_new(Point3::new(0.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0)).unwrap(),
            ),
            u_window: (0.0, 2.0),
        };
        let bezier = ocad_geom::BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                Vector4::new(2.0, 0.0, 0.0, 1.0),
                Vector4::new(2.7, 0.3, 0.0, 1.0),
                Vector4::new(3.0, 1.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let wall_b = ExtrusionWall {
            plan_index: 1,
            dir: Vector3::new(0.0, 0.0, 1.0),
            distance: 0.1,
            basis: Curve3::Spline(bezier),
            u_window: (0.0, 1.0),
        };
        let solution = solve_parallel_extrusion_mitre(
            &wall_a,
            &wall_b,
            Point3::new(2.0, 0.0, 0.0),
            &tolerances,
        );
        match solution {
            Some((_, params)) => {
                assert!(params[0] > 1.5, "wall a param {}", params[0]);
                assert!(params[1] < 0.25, "wall b param {}", params[1]);
            }
            None => panic!("the line and offset bezier sections do not cross"),
        }
    }

    /// An open roof: two line walls and one quadratic-bezier wall over the
    /// profile (0,0) → (2,0) → (3,1) → (0,1), z in [0, 1], outward senses,
    /// no caps. The mitre corners sit past the bezier wall's natural
    /// domain, exercising the extended section evaluation.
    fn bezier_roof_sheet() -> Body {
        let tolerances = tols();
        let profile: [Point3<f64>; 4] = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(3.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ];
        let mut builder = BodyBuilder::new();
        let mut ids = Vec::new();
        for corner in &profile {
            for z in [0.0, 1.0] {
                let point = *corner + Vector3::new(0.0, 0.0, z);
                ids.push(builder.add_vertex(point));
            }
        }
        let bottom = |corner: usize| ids[2 * corner];
        let top = |corner: usize| ids[2 * corner + 1];
        let bezier = ocad_geom::BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                Vector4::new(2.0, 0.0, 0.0, 1.0),
                Vector4::new(2.7, 0.3, 0.0, 1.0),
                Vector4::new(3.0, 1.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let profile_curves: [Curve3; 3] = [
            Curve3::Line(Line3::try_new(profile[0], Vector3::new(1.0, 0.0, 0.0)).unwrap()),
            Curve3::Spline(bezier),
            Curve3::Line(Line3::try_new(profile[2], Vector3::new(-1.0, 0.0, 0.0)).unwrap()),
        ];
        let profile_ranges: [(f64, f64); 3] = [(0.0, 2.0), (0.0, 1.0), (0.0, 3.0)];
        let mut profile_edges = Vec::new();
        let mut top_edges = Vec::new();
        let mut rulings = Vec::new();
        for segment in 0..3 {
            let range = profile_ranges[segment];
            profile_edges.push(
                builder
                    .add_edge(
                        profile_curves[segment].clone(),
                        range,
                        bottom(segment),
                        bottom(segment + 1),
                        &tolerances,
                    )
                    .unwrap(),
            );
            let shifted = match &profile_curves[segment] {
                Curve3::Line(line) => Curve3::Line(
                    Line3::try_new(
                        line.origin() + Vector3::new(0.0, 0.0, 1.0),
                        line.derivative(),
                    )
                    .unwrap(),
                ),
                Curve3::Spline(spline) => Curve3::Spline(
                    ocad_geom::BSplineCurve::try_new(
                        spline.degree(),
                        spline.knots().to_vec(),
                        spline
                            .controls()
                            .iter()
                            .map(|control| {
                                Vector4::new(control.x, control.y, control.z + 1.0, control.w)
                            })
                            .collect(),
                    )
                    .unwrap(),
                ),
                _ => unreachable!(),
            };
            top_edges.push(
                builder
                    .add_edge(shifted, range, top(segment), top(segment + 1), &tolerances)
                    .unwrap(),
            );
        }
        for (corner, point) in profile.iter().enumerate() {
            rulings.push(
                builder
                    .add_edge(
                        Curve3::Line(Line3::try_new(*point, Vector3::new(0.0, 0.0, 1.0)).unwrap()),
                        (0.0, 1.0),
                        bottom(corner),
                        top(corner),
                        &tolerances,
                    )
                    .unwrap(),
            );
        }
        let mut faces = Vec::new();
        for segment in 0..3 {
            let dir = Vector3::new(0.0, 0.0, 1.0);
            let surface = Surface::Extrusion(ocad_brep::ExtrusionSurface {
                basis: profile_curves[segment].clone(),
                dir,
            });
            faces.push(
                builder
                    .add_face(
                        surface,
                        true,
                        vec![Loop {
                            uses: vec![
                                EdgeUse {
                                    edge: profile_edges[segment],
                                    sense: Sense::Forward,
                                },
                                EdgeUse {
                                    edge: rulings[segment + 1],
                                    sense: Sense::Forward,
                                },
                                EdgeUse {
                                    edge: top_edges[segment],
                                    sense: Sense::Reversed,
                                },
                                EdgeUse {
                                    edge: rulings[segment],
                                    sense: Sense::Reversed,
                                },
                            ],
                        }],
                        &tolerances,
                    )
                    .unwrap(),
            );
            let wall = faces.last().copied().unwrap();
            let iso_v = |v: f64| {
                Curve2::Line(
                    Line2::try_new(
                        nalgebra::Point2::new(0.0, v),
                        nalgebra::Vector2::new(1.0, 0.0),
                    )
                    .unwrap(),
                )
            };
            let iso_u = |u: f64| {
                Curve2::Line(
                    Line2::try_new(
                        nalgebra::Point2::new(u, 0.0),
                        nalgebra::Vector2::new(0.0, 1.0),
                    )
                    .unwrap(),
                )
            };
            let length = profile_ranges[segment].1;
            builder
                .add_face_pcurve_with_sense(
                    wall,
                    profile_edges[segment],
                    iso_v(0.0),
                    profile_ranges[segment],
                    Some(Sense::Forward),
                )
                .unwrap();
            builder
                .add_face_pcurve_with_sense(
                    wall,
                    rulings[segment + 1],
                    iso_u(length),
                    (0.0, 1.0),
                    Some(Sense::Forward),
                )
                .unwrap();
            builder
                .add_face_pcurve_with_sense(
                    wall,
                    top_edges[segment],
                    iso_v(1.0),
                    profile_ranges[segment],
                    Some(Sense::Reversed),
                )
                .unwrap();
            builder
                .add_face_pcurve_with_sense(
                    wall,
                    rulings[segment],
                    iso_u(0.0),
                    (0.0, 1.0),
                    Some(Sense::Reversed),
                )
                .unwrap();
        }
        builder
            .add_shell(
                faces
                    .iter()
                    .map(|&face| FaceUse {
                        face,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &tolerances,
            )
            .unwrap();
        builder.build()
    }

    /// The smallest distance from `point` to a wall's offset section
    /// through the point's own sweep height, sampled over the extended
    /// profile window.
    fn wall_section_distance(wall: &ExtrusionWall, point: Point3<f64>) -> f64 {
        let profile = WallProfile {
            wall,
            anchor: point,
            window: wall.profile_window(),
        };
        let (lo, hi) = profile.bounds();
        let mut best = f64::INFINITY;
        let mut best_t = lo;
        for index in 0..=128 {
            let t = lo + (hi - lo) * (index as f64 / 128.0);
            if let Ok(section) = profile.point_at(t) {
                let distance = (section - point).norm();
                if distance < best {
                    best = distance;
                    best_t = t;
                }
            }
        }
        // Ternary refinement around the best sample: the grid spacing alone
        // stays far above the acceptance gate.
        let step = (hi - lo) / 128.0;
        let mut a = (best_t - step).max(lo);
        let mut b = (best_t + step).min(hi);
        for _ in 0..60 {
            let m1 = a + (b - a) / 3.0;
            let m2 = b - (b - a) / 3.0;
            let d1 = profile
                .point_at(m1)
                .map(|section| (section - point).norm())
                .unwrap_or(f64::INFINITY);
            let d2 = profile
                .point_at(m2)
                .map(|section| (section - point).norm())
                .unwrap_or(f64::INFINITY);
            best = best.min(d1).min(d2);
            if d1 < d2 {
                b = m2;
            } else {
                a = m1;
            }
        }
        best
    }

    #[test]
    fn sharp_offset_of_bezier_roof_mitres_past_the_natural_domain() {
        let tolerances = tols();
        let sheet = bezier_roof_sheet();
        let spec = OffsetSpec::Faces {
            faces: vec![FaceId(0), FaceId(1), FaceId(2)],
            distance: 0.1,
        };
        let result = offset_by_spec(&sheet, &spec, &sharp(), &tolerances).unwrap();
        assert_open_sheet(&result);
        assert_eq!(result.topo().len_faces(), 3);
        assert_eq!(result.topo().len_vertices(), 8);
        assert_pcurve_edge_consistent(&result, &tolerances);
        // Each mitre corner (x > 0.5) lies on the offset sections of both
        // incident walls; the free boundary corners (x = 0) ride one wall.
        let u_windows = [(0.0, 2.0), (0.0, 1.0), (0.0, 3.0)];
        let walls: Vec<ExtrusionWall> = (0..3)
            .map(|segment| {
                let geometry = sheet.face(FaceId(segment)).unwrap();
                let Surface::Extrusion(swept) = &geometry.surface else {
                    panic!("roof walls are extrusions");
                };
                let Surface::Offset(offset) = &result.face(FaceId(segment)).unwrap().surface else {
                    panic!("offset walls carry offset carriers");
                };
                ExtrusionWall {
                    plan_index: segment as usize,
                    dir: swept.dir,
                    distance: offset.distance,
                    basis: swept.basis.clone(),
                    u_window: u_windows[segment as usize],
                }
            })
            .collect();
        for index in 0..result.topo().len_vertices() as u32 {
            let vertex = VertexId(index);
            let point = result.point(vertex).unwrap();
            let crossings = walls
                .iter()
                .filter(|wall| wall_section_distance(wall, point) <= tolerances.linear * 64.0)
                .count();
            let expected = if point.x > 0.5 { 2 } else { 1 };
            assert_eq!(
                crossings, expected,
                "vertex {vertex:?} at {point:?} rides {crossings} wall sections"
            );
        }
    }

    /// A closed prism over a counter-clockwise profile: extrusion walls
    /// with attached pcurves and plane caps in the box's own face walk,
    /// z in [0, height].
    fn profile_prism_solid(
        corners: &[Point3<f64>],
        profile_curves: &[Curve3],
        profile_ranges: &[(f64, f64)],
        height: f64,
    ) -> Body {
        let zmin = Plane::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
        )
        .unwrap();
        let zmax = Plane::try_new(
            Point3::new(0.0, 0.0, height),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        profile_prism_solid_with_caps(
            corners,
            profile_curves,
            profile_ranges,
            height,
            Surface::Plane(zmin),
            true,
            Surface::Plane(zmax),
            true,
            false,
        )
    }

    /// The prism builder with caller-supplied caps, each carrying whether
    /// its loops run counter-clockwise around the carrier's own normal.
    #[allow(clippy::too_many_arguments)]
    fn profile_prism_solid_with_caps(
        corners: &[Point3<f64>],
        profile_curves: &[Curve3],
        profile_ranges: &[(f64, f64)],
        height: f64,
        bottom_cap: Surface,
        bottom_sense: bool,
        top_cap: Surface,
        top_sense: bool,
        walls_as_ruled_splines: bool,
    ) -> Body {
        let tolerances = tols();
        let count = corners.len();
        let mut builder = BodyBuilder::new();
        let mut ids = Vec::new();
        for corner in corners {
            for z in [0.0, height] {
                let point = *corner + Vector3::new(0.0, 0.0, z);
                ids.push(builder.add_vertex(point));
            }
        }
        let bottom = |index: usize| ids[2 * index];
        let top = |index: usize| ids[2 * index + 1];
        let iso_v = |v: f64| {
            Curve2::Line(
                Line2::try_new(
                    nalgebra::Point2::new(0.0, v),
                    nalgebra::Vector2::new(1.0, 0.0),
                )
                .unwrap(),
            )
        };
        let iso_u = |u: f64| {
            Curve2::Line(
                Line2::try_new(
                    nalgebra::Point2::new(u, 0.0),
                    nalgebra::Vector2::new(0.0, 1.0),
                )
                .unwrap(),
            )
        };
        let translate = |curve: &Curve3| match curve {
            Curve3::Line(line) => Curve3::Line(
                Line3::try_new(
                    line.origin() + Vector3::new(0.0, 0.0, height),
                    line.derivative(),
                )
                .unwrap(),
            ),
            Curve3::Spline(spline) => Curve3::Spline(
                ocad_geom::BSplineCurve::try_new(
                    spline.degree(),
                    spline.knots().to_vec(),
                    spline
                        .controls()
                        .iter()
                        .map(|control| {
                            Vector4::new(control.x, control.y, control.z + height, control.w)
                        })
                        .collect(),
                )
                .unwrap(),
            ),
            _ => unreachable!("prism profiles are lines or splines"),
        };
        let mut bottom_edges = Vec::new();
        let mut top_edges = Vec::new();
        let mut rulings = Vec::new();
        for index in 0..count {
            let next = (index + 1) % count;
            bottom_edges.push(
                builder
                    .add_edge(
                        profile_curves[index].clone(),
                        profile_ranges[index],
                        bottom(index),
                        bottom(next),
                        &tolerances,
                    )
                    .unwrap(),
            );
            top_edges.push(
                builder
                    .add_edge(
                        translate(&profile_curves[index]),
                        profile_ranges[index],
                        top(index),
                        top(next),
                        &tolerances,
                    )
                    .unwrap(),
            );
            rulings.push(
                builder
                    .add_edge(
                        Curve3::Line(
                            Line3::try_new(corners[index], Vector3::new(0.0, 0.0, 1.0)).unwrap(),
                        ),
                        (0.0, height),
                        bottom(index),
                        top(index),
                        &tolerances,
                    )
                    .unwrap(),
            );
        }
        let mut faces = Vec::new();
        for index in 0..count {
            let next = (index + 1) % count;
            let surface = if walls_as_ruled_splines {
                // The loft's side: a ruled spline between the profile and
                // its lifted copy (the reference's section surface; the
                // v-major grid stacks the lifted row over the profile row).
                let (degree_u, knots_u, row) = match &profile_curves[index] {
                    Curve3::Spline(spline) => (
                        spline.degree(),
                        spline.knots().to_vec(),
                        spline.controls().to_vec(),
                    ),
                    Curve3::Line(line) => {
                        let length = profile_ranges[index].1;
                        (
                            1,
                            vec![0.0, 0.0, length, length],
                            vec![
                                Vector4::new(
                                    line.origin().x,
                                    line.origin().y,
                                    line.origin().z,
                                    1.0,
                                ),
                                Vector4::new(
                                    line.origin().x + length * line.derivative().x,
                                    line.origin().y + length * line.derivative().y,
                                    line.origin().z + length * line.derivative().z,
                                    1.0,
                                ),
                            ],
                        )
                    }
                    _ => unreachable!("prism profiles are lines or splines"),
                };
                let n_u = row.len();
                let mut controls = Vec::with_capacity(2 * n_u);
                controls.extend(row.iter().copied());
                controls.extend(row.iter().map(|control| {
                    Vector4::new(control.x, control.y, control.z + height, control.w)
                }));
                Surface::Spline(
                    ocad_geom::BSplineSurface::try_new(
                        degree_u,
                        1,
                        knots_u,
                        vec![0.0, 0.0, 1.0, 1.0],
                        controls,
                    )
                    .unwrap(),
                )
            } else {
                Surface::Extrusion(ocad_brep::ExtrusionSurface {
                    basis: profile_curves[index].clone(),
                    dir: Vector3::new(0.0, 0.0, 1.0),
                })
            };
            let wall = builder
                .add_face(
                    surface,
                    true,
                    vec![Loop {
                        uses: vec![
                            EdgeUse {
                                edge: bottom_edges[index],
                                sense: Sense::Forward,
                            },
                            EdgeUse {
                                edge: rulings[next],
                                sense: Sense::Forward,
                            },
                            EdgeUse {
                                edge: top_edges[index],
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: rulings[index],
                                sense: Sense::Reversed,
                            },
                        ],
                    }],
                    &tolerances,
                )
                .unwrap();
            let length = profile_ranges[index].1;
            builder
                .add_face_pcurve_with_sense(
                    wall,
                    bottom_edges[index],
                    iso_v(0.0),
                    profile_ranges[index],
                    Some(Sense::Forward),
                )
                .unwrap();
            builder
                .add_face_pcurve_with_sense(
                    wall,
                    rulings[next],
                    iso_u(length),
                    (0.0, height),
                    Some(Sense::Forward),
                )
                .unwrap();
            builder
                .add_face_pcurve_with_sense(
                    wall,
                    top_edges[index],
                    iso_v(height),
                    profile_ranges[index],
                    Some(Sense::Reversed),
                )
                .unwrap();
            builder
                .add_face_pcurve_with_sense(
                    wall,
                    rulings[index],
                    iso_u(0.0),
                    (0.0, height),
                    Some(Sense::Reversed),
                )
                .unwrap();
            faces.push(wall);
        }
        // Bottom cap (outward -z): the profile walked backwards; top cap
        // (+z): the profile walked forward.
        let zmin_uses: Vec<EdgeUse> = (0..count)
            .rev()
            .map(|index| EdgeUse {
                edge: bottom_edges[index],
                sense: Sense::Reversed,
            })
            .collect();
        faces.push(
            builder
                .add_face(
                    bottom_cap,
                    bottom_sense,
                    vec![Loop { uses: zmin_uses }],
                    &tolerances,
                )
                .unwrap(),
        );
        let zmax_uses: Vec<EdgeUse> = (0..count)
            .map(|index| EdgeUse {
                edge: top_edges[index],
                sense: Sense::Forward,
            })
            .collect();
        faces.push(
            builder
                .add_face(
                    top_cap,
                    top_sense,
                    vec![Loop { uses: zmax_uses }],
                    &tolerances,
                )
                .unwrap(),
        );
        let shell = builder
            .add_shell(
                faces
                    .iter()
                    .map(|&face| FaceUse {
                        face,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &tolerances,
            )
            .unwrap();
        builder.add_solid(shell).unwrap();
        builder.build()
    }

    #[test]
    fn sharp_offset_of_square_prism_solid_closes_with_caps() {
        let tolerances = tols();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ];
        let profile_curves: Vec<Curve3> = (0..4)
            .map(|index| {
                let next = (index + 1) % 4;
                let start = corners[index];
                let delta = corners[next] - start;
                let length = delta.norm();
                Curve3::Line(Line3::try_new(start, delta / length).unwrap())
            })
            .collect();
        let prism = profile_prism_solid(&corners, &profile_curves, &[(0.0, 1.0); 4], 1.0);
        let spec = OffsetSpec::Solid { distance: 0.1 };
        let result = offset_by_spec(&prism, &spec, &sharp(), &tolerances).unwrap();
        assert_eq!(result.topo().len_solids(), 1);
        assert_eq!(result.topo().len_faces(), 6);
        assert_eq!(result.topo().len_vertices(), 8);
        // Closed form: the sharp offset grows the square to [-0.1, 1.1]^2
        // and the caps shift to z = -0.1 / 1.1.
        let measured = ocad_topoalgo::solid_volume(&result, SolidId(0), &tolerances).unwrap();
        assert!(
            (measured - 1.2 * 1.2 * 1.2).abs() < 1.0e-4,
            "volume {measured}"
        );
        let mitre_corners = [
            (-0.1f64, -0.1f64, -0.1f64),
            (-0.1, -0.1, 1.1),
            (1.1, -0.1, -0.1),
            (1.1, -0.1, 1.1),
            (1.1, 1.1, -0.1),
            (1.1, 1.1, 1.1),
            (-0.1, 1.1, -0.1),
            (-0.1, 1.1, 1.1),
        ];
        for index in 0..result.topo().len_vertices() as u32 {
            let point = result.point(VertexId(index)).unwrap();
            let nearest = mitre_corners
                .iter()
                .map(|c| (point - Point3::new(c.0, c.1, c.2)).norm())
                .fold(f64::INFINITY, f64::min);
            assert!(
                nearest <= tolerances.linear * 8.0,
                "vertex {index} at {point:?} is not an offset mitre corner"
            );
        }
        assert_pcurve_edge_consistent(&result, &tolerances);
    }

    #[test]
    fn sharp_offset_of_bezier_prism_mitres_with_caps() {
        let tolerances = tols();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 2.0, 0.0),
            Point3::new(0.0, 2.0, 0.0),
        ];
        let bezier = ocad_geom::BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                Vector4::new(2.0, 0.0, 0.0, 1.0),
                Vector4::new(3.0, 1.0, 0.0, 1.0),
                Vector4::new(2.0, 2.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let line = |start: Point3<f64>, end: Point3<f64>| {
            let delta = end - start;
            let length = delta.norm();
            Curve3::Line(Line3::try_new(start, delta / length).unwrap())
        };
        let profile_curves = [
            line(corners[0], corners[1]),
            Curve3::Spline(bezier),
            line(corners[2], corners[3]),
            line(corners[3], corners[0]),
        ];
        let profile_ranges = [(0.0, 2.0), (0.0, 1.0), (0.0, 2.0), (0.0, 2.0)];
        let prism = profile_prism_solid(&corners, &profile_curves, &profile_ranges, 1.0);
        let spec = OffsetSpec::Solid { distance: 0.1 };
        let result = offset_by_spec(&prism, &spec, &sharp(), &tolerances).unwrap();
        assert_eq!(result.topo().len_solids(), 1);
        assert_eq!(result.topo().len_faces(), 6);
        assert_eq!(result.topo().len_vertices(), 8);
        // Every vertex sits exactly on an offset cap plane and on at least
        // both incident walls' offset sections; the mitre crossings sit
        // past the bezier wall's natural domain, and the wall's volume
        // runs on to them along the carrier's continuation.
        let measured = ocad_topoalgo::solid_volume(&result, SolidId(0), &tolerances).unwrap();
        // The bezier is x = 2 + 2u(1 - u), y = 2u; its offset is followed
        // between the offset side walls y = -0.1 and y = 2.1.
        let section = |u: f64| {
            let slope = 1.0 - 2.0 * u;
            let speed = slope.hypot(1.0);
            (
                2.0 + 2.0 * u * (1.0 - u) + 0.1 / speed,
                2.0 * u - 0.1 * slope / speed,
            )
        };
        let (mut low, mut high) = (-0.5, 0.5);
        for _ in 0..60 {
            let mid = 0.5 * (low + high);
            if section(mid).1 < -0.1 {
                low = mid;
            } else {
                high = mid;
            }
        }
        const STEPS: u32 = 20_000;
        let step = (1.0 - 2.0 * low) / f64::from(STEPS);
        let area: f64 = (0..STEPS)
            .map(|k| {
                let (from, to) = (
                    section(low + step * f64::from(k)),
                    section(low + step * f64::from(k + 1)),
                );
                (0.5 * (from.0 + to.0) + 0.1) * (to.1 - from.1)
            })
            .sum();
        assert!(
            (measured - 1.2 * area).abs() < 1.0e-6,
            "volume {measured}, expected {}",
            1.2 * area
        );
        let u_windows = [(0.0, 2.0), (0.0, 1.0), (0.0, 2.0), (0.0, 2.0)];
        let walls: Vec<ExtrusionWall> = (0..4)
            .map(|segment| {
                let geometry = prism.face(FaceId(segment)).unwrap();
                let Surface::Extrusion(swept) = &geometry.surface else {
                    panic!("prism walls are extrusions");
                };
                let Surface::Offset(offset) = &result.face(FaceId(segment)).unwrap().surface else {
                    panic!("offset walls carry offset carriers");
                };
                ExtrusionWall {
                    plan_index: segment as usize,
                    dir: swept.dir,
                    distance: offset.distance,
                    basis: swept.basis.clone(),
                    u_window: u_windows[segment as usize],
                }
            })
            .collect();
        for index in 0..result.topo().len_vertices() as u32 {
            let vertex = VertexId(index);
            let point = result.point(vertex).unwrap();
            assert!(
                (point.z + 0.1).abs() < 1.0e-6 || (point.z - 1.1).abs() < 1.0e-6,
                "vertex {vertex:?} at {point:?} misses both offset caps"
            );
            let crossings = walls
                .iter()
                .filter(|wall| wall_section_distance(wall, point) <= tolerances.linear * 64.0)
                .count();
            assert!(
                crossings >= 2,
                "vertex {vertex:?} at {point:?} rides {crossings} wall sections"
            );
        }
        assert_pcurve_edge_consistent(&result, &tolerances);
    }

    /// A closed slab over a curved cubic-bezier patch: the patch itself as
    /// both caps (the top translated by the height) and extrusion walls
    /// over the four straight boundary isos, oriented along the profile
    /// cycle. The caps offset as composition carriers (Offset(Spline)).
    fn bezier_slab_solid() -> Body {
        let bump = [0.0f64, 0.7, 0.7, 0.0];
        let knots: Vec<f64> = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        // The surface's control grid is v-major (controls[v * n_u + u]).
        let mut base_controls = Vec::new();
        let mut top_controls = Vec::new();
        for j in 0..4 {
            for i in 0..4 {
                let z = 0.2 * bump[i] * bump[j];
                base_controls.push(Vector4::new(
                    i as f64 * 2.0 / 3.0,
                    j as f64 * 2.0 / 3.0,
                    z,
                    1.0,
                ));
                top_controls.push(Vector4::new(
                    i as f64 * 2.0 / 3.0,
                    j as f64 * 2.0 / 3.0,
                    z + 1.0,
                    1.0,
                ));
            }
        }
        let bottom_patch =
            ocad_geom::BSplineSurface::try_new(3, 3, knots.clone(), knots.clone(), base_controls)
                .unwrap();
        let top_patch =
            ocad_geom::BSplineSurface::try_new(3, 3, knots.clone(), knots.clone(), top_controls)
                .unwrap();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 2.0, 0.0),
            Point3::new(0.0, 2.0, 0.0),
        ];
        let line = |start: Point3<f64>, end: Point3<f64>| {
            let delta = end - start;
            let length = delta.norm();
            Curve3::Line(Line3::try_new(start, delta / length).unwrap())
        };
        let profile_curves = [
            line(corners[0], corners[1]),
            line(corners[1], corners[2]),
            line(corners[2], corners[3]),
            line(corners[3], corners[0]),
        ];
        let profile_ranges = [(0.0, 2.0); 4];
        profile_prism_solid_with_caps(
            &corners,
            &profile_curves,
            &profile_ranges,
            1.0,
            Surface::Spline(bottom_patch),
            false,
            Surface::Spline(top_patch),
            true,
            false,
        )
    }

    #[test]
    fn edge_sectors_classify_the_box_and_tangent_joins() {
        let tolerances = tols();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 2.0, 0.0),
            Point3::new(0.0, 2.0, 0.0),
        ];
        let line = |start: Point3<f64>, end: Point3<f64>| {
            let delta = end - start;
            let length = delta.norm();
            Curve3::Line(Line3::try_new(start, delta / length).unwrap())
        };
        let profile_curves = [
            line(corners[0], corners[1]),
            line(corners[1], corners[2]),
            line(corners[2], corners[3]),
            line(corners[3], corners[0]),
        ];
        let profile_ranges = [(0.0, 2.0); 4];
        let prism = profile_prism_solid(&corners, &profile_curves, &profile_ranges, 1.0);
        // The incidence map the offset builder keeps.
        let mut entries_of: BTreeMap<EdgeId, Vec<Incidence>> = BTreeMap::new();
        let plans: Vec<FacePlan> = (0..prism.topo().len_faces() as u32)
            .map(|index| plan_face(&prism, FaceId(index), 0.1, &sharp(), &tolerances))
            .collect::<Result<Vec<_>, _>>()
            .unwrap();
        for (plan_index, plan) in plans.iter().enumerate() {
            for loop_ in prism.topo().face_loops(plan.source_face).unwrap() {
                for use_ in &loop_.uses {
                    entries_of.entry(use_.edge).or_default().push(Incidence {
                        plan_index,
                        use_sense: use_.sense,
                    });
                }
            }
        }
        let sectors = classify_edges(&prism, &plans, &entries_of, 0.1, &tolerances).unwrap();
        assert_eq!(sectors.len(), 12, "the box has twelve manifold edges");
        assert!(
            sectors.values().all(|sector| *sector == EdgeSector::Convex),
            "a box's edges are all convex: {sectors:?}"
        );
    }

    #[test]
    fn sharp_offset_of_loft_prism_resolves_general_corners() {
        // The bug-class fixture: the sides are ruled splines (the loft's
        // own carriers, not extrusions), the caps are planes — every
        // corner meets two spline sides and one plane cap, the class the
        // reference resolves through its section network (the sections'
        // 2D crossing on one face, with the vertex tolerance covering the
        // carriers' mutual distances).
        let tolerances = tols();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 2.0, 0.0),
            Point3::new(0.0, 2.0, 0.0),
        ];
        let bezier = ocad_geom::BSplineCurve::try_new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![
                Vector4::new(2.0, 0.0, 0.0, 1.0),
                Vector4::new(2.5, 0.7, 0.0, 1.0),
                Vector4::new(1.5, 1.3, 0.0, 1.0),
                Vector4::new(2.0, 2.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let line = |start: Point3<f64>, end: Point3<f64>| {
            let delta = end - start;
            let length = delta.norm();
            Curve3::Line(Line3::try_new(start, delta / length).unwrap())
        };
        let profile_curves = [
            line(corners[0], corners[1]),
            Curve3::Spline(bezier),
            line(corners[2], corners[3]),
            line(corners[3], corners[0]),
        ];
        let profile_ranges = [(0.0, 2.0), (0.0, 1.0), (0.0, 2.0), (0.0, 2.0)];
        let zmin = Plane::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
        )
        .unwrap();
        let zmax = Plane::try_new(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let prism = profile_prism_solid_with_caps(
            &corners,
            &profile_curves,
            &profile_ranges,
            1.0,
            Surface::Plane(zmin),
            true,
            Surface::Plane(zmax),
            true,
            true,
        );
        let spec = OffsetSpec::Solid { distance: 0.1 };
        // The reference resolves these corners through its section network:
        // every adjacent pair's section carries pcurves on both faces, and
        // the vertices are the sections' two-dimensional crossings on each
        // face with a tolerance covering the carriers' mutual distances.
        // Until that network lands, the mixed-carrier corners stay an
        // honest typed rejection — this fixture is its entry point.
        let error = offset_by_spec(&prism, &spec, &sharp(), &tolerances).unwrap_err();
        assert!(
            matches!(error, OffsetError::UnresolvedVertex { .. }),
            "unexpected error {error:?}"
        );
    }

    #[test]
    fn sharp_offset_of_bezier_slab_resolves_spline_caps() {
        let tolerances = tols();
        let slab = bezier_slab_solid();
        let spec = OffsetSpec::Solid { distance: 0.1 };
        let result = offset_by_spec(&slab, &spec, &sharp(), &tolerances).unwrap();
        assert_eq!(result.topo().len_solids(), 1);
        assert_eq!(result.topo().len_faces(), 6);
        assert_eq!(result.topo().len_vertices(), 8);
        // The caps offset as composition carriers (Offset(Spline)); every
        // vertex projects onto its incident offset cap and rides at least
        // both incident walls' offset sections.
        let measured = ocad_topoalgo::solid_volume(&result, SolidId(0), &tolerances).unwrap();
        assert!(measured.is_finite() && measured > 0.0, "volume {measured}");
        // Faces that close up enclose the same volume wherever they stand.
        let moved = ocad_build::transformed_body(
            &result,
            &ocad_math::Rigid3::new(nalgebra::Matrix3::identity(), Vector3::new(5.0, -3.0, 7.0)),
        );
        let again = ocad_topoalgo::solid_volume(&moved, SolidId(0), &tolerances).unwrap();
        assert!((again - measured).abs() < 1.0e-6, "{again} for {measured}");
        let u_windows = [(0.0, 2.0); 4];
        let walls: Vec<ExtrusionWall> = (0..4)
            .map(|segment| {
                let geometry = slab.face(FaceId(segment)).unwrap();
                let Surface::Extrusion(swept) = &geometry.surface else {
                    panic!("slab walls are extrusions");
                };
                let Surface::Offset(offset) = &result.face(FaceId(segment)).unwrap().surface else {
                    panic!("offset walls carry offset carriers");
                };
                ExtrusionWall {
                    plan_index: segment as usize,
                    dir: swept.dir,
                    distance: offset.distance,
                    basis: swept.basis.clone(),
                    u_window: u_windows[segment as usize],
                }
            })
            .collect();
        let caps = [
            result.face(FaceId(4)).unwrap().surface.clone(),
            result.face(FaceId(5)).unwrap().surface.clone(),
        ];
        for index in 0..result.topo().len_vertices() as u32 {
            let vertex = VertexId(index);
            let point = result.point(vertex).unwrap();
            let crossings = walls
                .iter()
                .filter(|wall| wall_section_distance(wall, point) <= tolerances.linear * 64.0)
                .count();
            assert!(
                crossings >= 2,
                "vertex {vertex:?} at {point:?} rides {crossings} wall sections"
            );
            // The vertex projects onto at least one offset cap carrier and
            // the foot lands on it.
            let on_caps = caps
                .iter()
                .filter(|cap| {
                    ocad_topoalgo::surface_to_uv(cap, point)
                        .ok()
                        .and_then(|(u, v)| cap.point_and_derivatives_extended(u, v).ok())
                        .map(|(foot, _, _)| (foot - point).norm())
                        .map(|distance| distance <= tolerances.linear * 64.0)
                        .unwrap_or(false)
                })
                .count();
            assert!(
                on_caps >= 1,
                "vertex {vertex:?} at {point:?} misses both offset caps"
            );
        }
        assert_pcurve_edge_consistent(&result, &tolerances);
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod solid_tests {
    use super::*;
    use ocad_build::prim::{box_solid, cylinder_solid, sphere_solid, torus_solid};
    use std::f64::consts::PI;

    fn tols() -> Tolerances {
        Tolerances {
            linear: 1.0e-7,
            angular: 1.0e-12,
        }
    }

    fn opts() -> OffsetOptions {
        OffsetOptions {
            join: OffsetJoin::Sharp,
            certify: false,
        }
    }

    fn volume(body: &Body) -> f64 {
        ocad_topoalgo::solid_volume(body, SolidId(0), &tols()).unwrap()
    }

    fn round() -> OffsetOptions {
        OffsetOptions {
            join: OffsetJoin::Round,
            certify: false,
        }
    }

    #[test]
    fn round_offset_box_and_cylinder_match_steiner() {
        let box_body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let result = offset_solid(&box_body, 0.5, &round(), &tols()).unwrap();
        assert_eq!(result.topo().len_solids(), 1);
        let measured = volume(&result);
        let expected = 24.0 + 52.0 * 0.5 + PI * 9.0 * 0.25 + 4.0 / 3.0 * PI * 0.125;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "round box volume={measured} expected={expected}"
        );

        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        let result = offset_solid(&cylinder, 0.5, &round(), &tols()).unwrap();
        let measured = volume(&result);
        let d = 0.5;
        let expected = PI * 4.0 * 5.0
            + (2.0 * PI * 2.0 * 5.0 + 2.0 * PI * 4.0) * d
            + PI * (5.0 + PI * 2.0) * d * d
            + 4.0 / 3.0 * PI * d * d * d;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "round cylinder volume={measured} expected={expected}"
        );

        let inward_box = offset_solid(&box_body, -0.5, &round(), &tols()).unwrap();
        let measured = volume(&inward_box);
        assert!(
            (measured - 1.0 * 2.0 * 3.0).abs() < 1.0e-5,
            "inward round box volume={measured}"
        );
        let inward_cyl = offset_solid(&cylinder, -0.25, &round(), &tols()).unwrap();
        let measured = volume(&inward_cyl);
        let expected = PI * 1.75_f64.powi(2) * 4.5;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "inward round cylinder volume={measured} expected={expected}"
        );
    }

    #[test]
    fn round_shell_box_closed_cavity_volumes() {
        let box_body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let mut radius_options = shell_options();
        radius_options.join = OffsetJoin::Round;
        let inward = shell(&box_body, &[], 0.5, &radius_options, &tols()).unwrap();
        let measured = volume(&inward);
        assert!(
            (measured - 18.0).abs() < 1.0e-4,
            "inward round shell volume={measured}"
        );
        let mut outward_options = radius_options.clone();
        outward_options.outward = true;
        let outward = shell(&box_body, &[], 0.5, &outward_options, &tols()).unwrap();
        let measured = volume(&outward);
        let expected = (24.0 + 52.0 * 0.5 + PI * 9.0 * 0.25 + 4.0 / 3.0 * PI * 0.125) - 24.0;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "outward round shell volume={measured} expected={expected}"
        );

        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        let inward = shell(&cylinder, &[], 0.5, &radius_options, &tols()).unwrap();
        let measured = volume(&inward);
        assert!(
            (measured - 11.0 * PI).abs() < 1.0e-4,
            "inward round cylinder shell volume={measured}"
        );
        let outward = shell(&cylinder, &[], 0.5, &outward_options, &tols()).unwrap();
        let measured = volume(&outward);
        let outer = PI * 4.0 * 5.0
            + (2.0 * PI * 2.0 * 5.0 + 2.0 * PI * 4.0) * 0.5
            + PI * (5.0 + PI * 2.0) * 0.25
            + 4.0 / 3.0 * PI * 0.125;
        let expected = outer - PI * 4.0 * 5.0;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "outward round cylinder shell volume={measured} expected={expected}"
        );
    }

    #[test]
    fn round_shell_open_faces_and_thicken_join() {
        let box_body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let top = top_face(&box_body);
        let mut options = shell_options();
        options.join = OffsetJoin::Round;
        let inward = shell(&box_body, &[top], 0.5, &options, &tols()).unwrap();
        let measured = volume(&inward);
        assert!(
            (measured - 17.0).abs() < 1.0e-4,
            "inward round open box shell volume={measured}"
        );
        options.outward = true;
        let outward = shell(&box_body, &[top], 0.5, &options, &tols()).unwrap();
        let measured = volume(&outward);
        let expected = 23.0 + 41.0 * PI / 24.0;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "outward round open box shell volume={measured} expected={expected}"
        );

        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        let top = top_face(&cylinder);
        options.outward = false;
        let inward = shell(&cylinder, &[top], 0.5, &options, &tols()).unwrap();
        let measured = volume(&inward);
        let expected = PI * 4.0 * 5.0 - PI * 2.25 * 4.5;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "inward round open cylinder shell volume={measured}"
        );
        options.outward = true;
        let outward = shell(&cylinder, &[top], 0.5, &options, &tols()).unwrap();
        let measured = volume(&outward);
        let d = 0.5;
        let grown = PI * 4.0 * 5.0
            + (2.0 * PI * 2.0 * 5.0 + 2.0 * PI * 4.0) * d
            + PI * (5.0 + PI * 2.0) * d * d
            + 4.0 / 3.0 * PI * d * d * d;
        let above = PI * 4.0 * d + PI * PI * 2.0 * d * d / 2.0 + 2.0 * PI * d * d * d / 3.0;
        let expected = grown - above - PI * 4.0 * 5.0;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "outward round open cylinder shell volume={measured} expected={expected}"
        );

        let sheet = single_face_sheet(&box_body, top_face(&box_body));
        let sharp = thicken(&sheet, &[], 0.5, ThickenSide::Both, &opts(), &tols()).unwrap();
        let rounded = thicken(&sheet, &[], 0.5, ThickenSide::Both, &round(), &tols()).unwrap();
        assert!((volume(&rounded) - volume(&sharp)).abs() < 1.0e-9);
        assert!((volume(&rounded) - 3.0).abs() < 1.0e-6);
    }

    #[test]
    fn round_records_cover_edge_and_vertex_faces() {
        let box_body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let (rounded, records) =
            offset_solid_with_records(&box_body, 0.5, &round(), &tols()).unwrap();
        assert_eq!(records.len(), rounded.topo().len_faces());
        assert_eq!(records.len(), 26);
        let mut offset_faces = 0;
        let mut round_edges = BTreeSet::new();
        let mut round_vertices = BTreeSet::new();
        for (index, record) in records.iter().enumerate() {
            assert_eq!(record.output_face, FaceId(index as u32));
            assert!(record.source_face.0 < box_body.topo().len_faces() as u32);
            assert_eq!(record.accuracy, ocad_geomalgo::OffsetAccuracy::Exact);
            assert_eq!(record.bound, 0.0);
            assert!(record.tolerance >= tols().linear);
            match &record.role {
                SheetRole::OffsetFace { .. } => offset_faces += 1,
                SheetRole::RoundEdge { edge } => {
                    assert!(edge.0 < box_body.topo().len_edges() as u32);
                    round_edges.insert(*edge);
                }
                SheetRole::RoundVertex { vertex } => {
                    assert!(vertex.0 < box_body.topo().len_vertices() as u32);
                    round_vertices.insert(*vertex);
                }
                other => panic!("unexpected box round role {other:?}"),
            }
        }
        assert_eq!(offset_faces, 6);
        assert_eq!(round_edges.len(), 12);
        assert_eq!(round_vertices.len(), 8);

        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        let (rounded, records) =
            offset_solid_with_records(&cylinder, 0.5, &round(), &tols()).unwrap();
        assert_eq!(records.len(), rounded.topo().len_faces());
        assert_eq!(records.len(), 5);
        let edges: Vec<_> = records
            .iter()
            .filter_map(|record| match &record.role {
                SheetRole::RoundEdge { edge } => Some(*edge),
                _ => None,
            })
            .collect();
        assert_eq!(edges.len(), 2);
        assert_eq!(edges.iter().copied().collect::<BTreeSet<_>>().len(), 2);
        assert_eq!(
            records
                .iter()
                .filter(|record| matches!(&record.role, SheetRole::OffsetFace { .. }))
                .count(),
            3
        );

        let cone = ocad_build::prim::cone_solid(2.0, 1.0, 3.0).unwrap();
        let (rounded, records) = offset_solid_with_records(&cone, 0.2, &round(), &tols()).unwrap();
        assert_eq!(records.len(), rounded.topo().len_faces());
        assert_eq!(records.len(), 5);
        assert_eq!(
            records
                .iter()
                .filter(|record| matches!(&record.role, SheetRole::RoundEdge { .. }))
                .count(),
            2
        );
        assert_eq!(
            records
                .iter()
                .filter(|record| matches!(&record.role, SheetRole::OffsetFace { .. }))
                .count(),
            3
        );
    }

    #[test]
    fn reference_draw_primitive_offset_volumes() {
        let cases: Vec<(Body, Vec<f64>, Vec<f64>)> = vec![
            (
                cylinder_solid(5.0, 15.0).unwrap(),
                vec![1922.65, 653.451],
                vec![1.0, -1.0],
            ),
            (
                ocad_build::prim::cone_solid(10.0, 5.0, 20.0).unwrap(),
                vec![5204.02, 2462.04],
                vec![1.0, -1.0],
            ),
            (
                ocad_build::prim::cone_solid(5.0, 0.0, 12.0).unwrap(),
                vec![690.208, 107.757],
                vec![1.0, -1.0],
            ),
            (
                sphere_solid(15.0).unwrap(),
                vec![17157.3, 11494.0],
                vec![1.0, -1.0],
            ),
            (
                torus_solid(20.0, 5.0).unwrap(),
                vec![14212.2, 6316.55],
                vec![1.0, -1.0],
            ),
            (
                box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap(),
                vec![1728.0, 512.0],
                vec![1.0, -1.0],
            ),
        ];
        for (body, expected, distances) in cases {
            for (value, distance) in expected.into_iter().zip(distances) {
                let result = offset_solid(&body, distance, &opts(), &tols()).unwrap();
                let measured = volume(&result);
                let tolerance = (value * 2.0e-5).max(0.02);
                assert!(
                    (measured - value).abs() <= tolerance,
                    "distance={distance} volume={measured} expected={value}"
                );
            }
        }
    }

    #[test]
    fn reference_thick_solid_baselines() {
        let box_body = box_solid([0.0, 0.0, 0.0], 20.0, 20.0, 20.0).unwrap();
        let open = top_face(&box_body);
        let mut options = shell_options();
        options.join = OffsetJoin::Round;
        let hollow = shell(&box_body, &[open], 1.0, &options, &tols()).unwrap();
        let measured = volume(&hollow);
        assert!(
            (measured - 1844.0).abs() < 1.0e-4,
            "hollow box volume={measured}"
        );
        let cylinder = cylinder_solid(5.0, 15.0).unwrap();
        let cylinder_top = top_face(&cylinder);
        let cylinder_bottom = bottom_face(&cylinder);
        for (outward, open_faces, expected) in [
            (true, vec![cylinder_top], 631.46),
            (false, vec![cylinder_top], 474.38),
            (true, vec![cylinder_top, cylinder_bottom], 518.363),
            (false, vec![cylinder_top, cylinder_bottom], 424.115),
        ] {
            let mut options = shell_options();
            options.outward = outward;
            let result = shell(&cylinder, &open_faces, 1.0, &options, &tols()).unwrap();
            let measured = volume(&result);
            assert!(
                (measured - expected).abs() <= 0.02,
                "outward={outward} open={open_faces:?} volume={measured} expected={expected}"
            );
        }
        let cone = ocad_build::prim::cone_solid(10.0, 5.0, 20.0).unwrap();
        let cone_top = top_face(&cone);
        let cone_bottom = bottom_face(&cone);
        for (outward, open_faces, expected) in [
            (true, vec![cone_bottom], 1147.83),
            (false, vec![cone_bottom], 957.403),
            (true, vec![cone_top, cone_bottom], 1038.24),
            (false, vec![cone_top, cone_bottom], 904.725),
        ] {
            let mut options = shell_options();
            options.outward = outward;
            let result = shell(&cone, &open_faces, 1.0, &options, &tols()).unwrap();
            let measured = volume(&result);
            assert!(
                (measured - expected).abs() <= 0.15,
                "outward={outward} open={open_faces:?} volume={measured} expected={expected}"
            );
        }
        let small_box = box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let face = top_face(&small_box);
        let sheet = single_face_sheet(&small_box, face);
        let thickened = thicken(&sheet, &[], 2.0, ThickenSide::Along, &opts(), &tols()).unwrap();
        let measured = volume(&thickened);
        assert!(
            (measured - 200.0).abs() < 1.0e-5,
            "face thicken volume={measured}"
        );
        assert!(measured > 100.0 * 2.0 * 0.5);
    }

    #[test]
    fn reference_partial_angle_sector_offsets() {
        let tolerances = tols();
        let quarter = std::f64::consts::FRAC_PI_2;
        let three_quarters = 1.5 * std::f64::consts::PI;
        for (body, outward, expected) in [
            (
                crate::blend::test_sector_wall(5.0, 5.0, 10.0, quarter, &tolerances).unwrap(),
                1.0,
                494.623f64,
            ),
            (
                crate::blend::test_sector_wall(5.0, 5.0, 10.0, quarter, &tolerances).unwrap(),
                -1.0,
                45.204f64,
            ),
            (
                crate::blend::test_sector_wall(5.0, 5.0, 10.0, three_quarters, &tolerances)
                    .unwrap(),
                -1.0,
                230.266f64,
            ),
            (
                crate::blend::test_sector_wall(9.0, 4.0, 15.0, quarter, &tolerances).unwrap(),
                1.0,
                1070.66f64,
            ),
            (
                crate::blend::test_sector_wall(9.0, 4.0, 15.0, quarter, &tolerances).unwrap(),
                -1.0,
                191.044f64,
            ),
        ] {
            let result = match offset_solid(&body, outward, &opts(), &tolerances) {
                Ok(result) => result,
                Err(error) => panic!("outward={outward} error={error:?}"),
            };
            let measured = volume(&result);
            let tolerance = (expected * 5.0e-5).max(0.05);
            assert!(
                (measured - expected).abs() <= tolerance,
                "outward={outward} volume={measured} expected={expected}"
            );
        }
    }

    #[test]
    fn round_offset_sphere_torus_and_cone_are_consistent() {
        let sphere = sphere_solid(2.0).unwrap();
        let round_sphere = offset_solid(&sphere, 0.5, &round(), &tols()).unwrap();
        let measured = volume(&round_sphere);
        let expected = 4.0 / 3.0 * PI * 2.5_f64.powi(3);
        assert!((measured - expected).abs() < 1.0e-5);
        assert!(matches!(
            round_sphere.face(FaceId(0)).unwrap().surface,
            Surface::Sphere(_)
        ));

        let torus = torus_solid(3.0, 1.0).unwrap();
        let round_torus = offset_solid(&torus, 0.25, &round(), &tols()).unwrap();
        let measured = volume(&round_torus);
        let expected = 2.0 * PI * PI * 3.0 * 1.25_f64.powi(2);
        assert!((measured - expected).abs() < 1.0e-4);
        assert!(matches!(
            round_torus.face(FaceId(0)).unwrap().surface,
            Surface::Torus(_)
        ));

        let cone = ocad_build::prim::cone_solid(2.0, 1.0, 3.0).unwrap();
        let original = volume(&cone);
        let sharp = offset_solid(&cone, 0.2, &opts(), &tols()).unwrap();
        let sharp_volume = volume(&sharp);
        let round_cone = offset_solid(&cone, 0.2, &round(), &tols()).unwrap();
        let measured = volume(&round_cone);
        assert!(
            measured > original && measured < sharp_volume,
            "round cone volume={measured} original={original} sharp={sharp_volume}"
        );
        assert!(
            (0..round_cone.topo().len_faces() as u32).any(|index| matches!(
                round_cone.face(FaceId(index)).unwrap().surface,
                Surface::Cone(_)
            ))
        );

        let apex = ocad_build::prim::cone_solid(1.0, 0.0, 2.0).unwrap();
        let d = 0.2_f64;
        let round_apex = offset_solid(&apex, d, &round(), &tols()).unwrap();
        let measured = volume(&round_apex);
        let (r, h) = (1.0_f64, 2.0_f64);
        let slant = (r * r + h * h).sqrt();
        let alpha = (r / h).atan();
        let base_volume = PI * r * r * h / 3.0;
        let area = PI * r * r + PI * r * slant;
        let mean = PI * h + PI * r * (PI / 2.0 + alpha);
        let expected = base_volume + area * d + mean * d * d + 4.0 / 3.0 * PI * d * d * d;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "round apex cone volume={measured} expected={expected}"
        );
        let surfaces: Vec<String> = (0..round_apex.topo().len_faces() as u32)
            .map(
                |index| match round_apex.face(FaceId(index)).unwrap().surface {
                    Surface::Plane(_) => "plane".to_string(),
                    Surface::Torus(_) => "torus".to_string(),
                    Surface::Cone(_) => "cone".to_string(),
                    Surface::Sphere(_) => "sphere".to_string(),
                    _ => "other".to_string(),
                },
            )
            .collect();
        assert_eq!(surfaces.len(), 4);
        for expected_kind in ["plane", "torus", "cone", "sphere"] {
            assert!(
                surfaces.iter().any(|kind| kind == expected_kind),
                "missing {expected_kind} face in {surfaces:?}"
            );
        }
    }

    #[test]
    fn offset_solid_box_is_the_grown_box() {
        let body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let result = offset_solid(&body, 0.5, &opts(), &tols()).unwrap();
        assert_eq!(result.topo().len_solids(), 1);
        let measured = volume(&result);
        assert!(
            (measured - 3.0 * 4.0 * 5.0).abs() < 1.0e-6,
            "volume={measured}"
        );
        let inner = offset_solid(&body, -0.25, &opts(), &tols()).unwrap();
        let measured = volume(&inner);
        assert!(
            (measured - 1.5 * 2.5 * 3.5).abs() < 1.0e-6,
            "volume={measured}"
        );
    }

    #[test]
    fn offset_solid_sphere_and_torus_keep_types_and_volume() {
        let sphere = sphere_solid(2.0).unwrap();
        let result = offset_solid(&sphere, 0.5, &opts(), &tols()).unwrap();
        let measured = volume(&result);
        let expected = 4.0 / 3.0 * PI * 2.5_f64.powi(3);
        assert!(
            (measured - expected).abs() < 1.0e-5,
            "volume={measured} expected={expected}"
        );
        assert!(matches!(
            result.face(FaceId(0)).unwrap().surface,
            Surface::Sphere(_)
        ));

        let torus = torus_solid(3.0, 1.0).unwrap();
        let result = offset_solid(&torus, 0.25, &opts(), &tols()).unwrap();
        let measured = volume(&result);
        let expected = 2.0 * PI * PI * 3.0 * 1.25_f64.powi(2);
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "volume={measured} expected={expected}"
        );
        assert!(matches!(
            result.face(FaceId(0)).unwrap().surface,
            Surface::Torus(_)
        ));
    }

    #[test]
    fn offset_solid_cylinder_and_cone_keep_analytic_surfaces() {
        let cylinder = ocad_build::prim::cylinder_solid(2.0, 5.0).unwrap();
        let result = offset_solid(&cylinder, 0.5, &opts(), &tols()).unwrap();
        let measured = volume(&result);
        let expected = PI * 2.5 * 2.5 * 6.0;
        assert!(
            (measured - expected).abs() < 1.0e-5,
            "cylinder volume={measured} expected={expected}"
        );
        let inward = offset_solid(&cylinder, -0.5, &opts(), &tols()).unwrap();
        let measured_in = volume(&inward);
        let expected_in = PI * 1.5 * 1.5 * 4.0;
        assert!(
            (measured_in - expected_in).abs() < 1.0e-5,
            "cylinder inward volume={measured_in} expected={expected_in}"
        );
        assert!(matches!(
            result.face(FaceId(0)).unwrap().surface,
            Surface::Cylinder(_)
        ));

        let cone = ocad_build::prim::cone_solid(2.0, 1.0, 3.0).unwrap();
        let result = offset_solid(&cone, 0.2, &opts(), &tols()).unwrap();
        let measured = volume(&result);
        let shift = 0.2 * 10.0_f64.sqrt() / 3.0;
        let z_bottom = -0.2;
        let z_top = 3.2;
        let r_bottom = 2.0 + shift - z_bottom / 3.0;
        let r_top = 2.0 + shift - z_top / 3.0;
        let height = z_top - z_bottom;
        let expected = PI * height / 3.0 * (r_bottom * r_bottom + r_bottom * r_top + r_top * r_top);
        assert!(
            (measured - expected).abs() < 1.0e-5,
            "cone volume={measured} expected={expected}"
        );
        assert!((0..result.topo().len_faces() as u32).any(|index| {
            matches!(
                result.face(FaceId(index)).unwrap().surface,
                Surface::Cone(_)
            )
        }));
    }

    fn top_face(body: &Body) -> FaceId {
        for index in 0..body.topo().len_faces() as u32 {
            let face = FaceId(index);
            if let Ok(geometry) = body.face(face)
                && let Surface::Plane(plane) = &geometry.surface
            {
                let normal = body.face_outward_normal(face, plane.normal());
                if normal.z > 0.9 {
                    return face;
                }
            }
        }
        panic!("top face not found");
    }

    fn single_face_sheet(solid: &Body, face: FaceId) -> Body {
        offset_face(solid, face, 0.0, &opts(), &tols()).unwrap()
    }

    fn l_shaped_planar_sheet() -> Body {
        let tolerances = tols();
        let a = Point3::new(0.0, 0.0, 0.0);
        let b = Point3::new(0.0, 1.0, 0.0);
        let c = Point3::new(1.0, 1.0, 0.0);
        let d = Point3::new(1.0, 0.0, 0.0);
        let e = Point3::new(0.0, 1.0, 1.0);
        let f = Point3::new(0.0, 0.0, 1.0);
        let mut builder = BodyBuilder::new();
        let va = builder.add_vertex(a);
        let vb = builder.add_vertex(b);
        let vc = builder.add_vertex(c);
        let vd = builder.add_vertex(d);
        let ve = builder.add_vertex(e);
        let vf = builder.add_vertex(f);
        let mut edge = |p: Point3<f64>, q: Point3<f64>, start: VertexId, end: VertexId| {
            let delta = q - p;
            let length = delta.norm();
            builder
                .add_edge(
                    Curve3::Line(Line3::try_new(p, delta / length).unwrap()),
                    (0.0, length),
                    start,
                    end,
                    &tolerances,
                )
                .unwrap()
        };
        let hinge = edge(a, b, va, vb);
        let bottom_a = edge(a, d, va, vd);
        let right_a = edge(d, c, vd, vc);
        let top_a = edge(c, b, vc, vb);
        let up_b = edge(b, e, vb, ve);
        let top_b = edge(e, f, ve, vf);
        let down_b = edge(f, a, vf, va);
        let plane_a =
            ocad_geom::Plane::try_new(a, Vector3::new(1.0, 0.0, 0.0), Vector3::new(0.0, 1.0, 0.0))
                .unwrap();
        let face_a = builder
            .add_face(
                Surface::Plane(plane_a),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: bottom_a,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: right_a,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: top_a,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: hinge,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tolerances,
            )
            .unwrap();
        let plane_b =
            ocad_geom::Plane::try_new(a, Vector3::new(0.0, 1.0, 0.0), Vector3::new(0.0, 0.0, 1.0))
                .unwrap();
        let face_b = builder
            .add_face(
                Surface::Plane(plane_b),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: hinge,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: up_b,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: top_b,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: down_b,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tolerances,
            )
            .unwrap();
        builder
            .add_shell(
                vec![
                    FaceUse {
                        face: face_a,
                        sense: Sense::Forward,
                    },
                    FaceUse {
                        face: face_b,
                        sense: Sense::Forward,
                    },
                ],
                &tolerances,
            )
            .unwrap();
        builder.build()
    }

    fn closed_box_sheet(w: f64, d: f64, h: f64) -> Body {
        let tolerances = tols();
        let solid = box_solid([0.0, 0.0, 0.0], w, d, h).unwrap();
        let mut builder = BodyBuilder::new();
        let mut vertices = Vec::new();
        for index in 0..solid.topo().len_vertices() as u32 {
            let vertex = VertexId(index);
            let point = solid.point(vertex).unwrap();
            let tol = solid.vertex_tolerance(vertex).unwrap_or(tolerances.linear);
            vertices.push(builder.add_vertex_with_tolerance(point, tol));
        }
        let mut edges = Vec::new();
        for index in 0..solid.topo().len_edges() as u32 {
            let edge = EdgeId(index);
            let geometry = solid.edge(edge).unwrap();
            let start = solid.topo().edge_start(edge).unwrap();
            let end = solid.topo().edge_end(edge).unwrap();
            let mapped = if geometry.degenerated {
                builder
                    .add_degenerated_edge(vertices[start.0 as usize], &tolerances)
                    .unwrap()
            } else {
                builder
                    .add_edge_unchecked(
                        geometry.curve.clone(),
                        geometry.range,
                        vertices[start.0 as usize],
                        vertices[end.0 as usize],
                        geometry.tolerance,
                    )
                    .unwrap()
            };
            edges.push(mapped);
        }
        let mut faces = Vec::new();
        for index in 0..solid.topo().len_faces() as u32 {
            let face = FaceId(index);
            let geometry = solid.face(face).unwrap();
            let loops = solid
                .topo()
                .face_loops(face)
                .unwrap()
                .iter()
                .map(|loop_| Loop {
                    uses: loop_
                        .uses
                        .iter()
                        .map(|use_| EdgeUse {
                            edge: edges[use_.edge.0 as usize],
                            sense: use_.sense,
                        })
                        .collect(),
                })
                .collect();
            let mapped = builder.add_face_unchecked(
                geometry.surface.clone(),
                geometry.sense,
                loops,
                &tolerances,
            );
            builder.set_face_window(mapped, geometry.window).unwrap();
            builder
                .set_face_outer(mapped, geometry.outer.clone())
                .unwrap();
            for pcurve in &geometry.pcurves {
                builder
                    .add_face_pcurve_with_sense(
                        mapped,
                        edges[pcurve.edge.0 as usize],
                        pcurve.curve.clone(),
                        pcurve.range,
                        pcurve.sense,
                    )
                    .unwrap();
            }
            faces.push(mapped);
        }
        builder
            .add_shell(
                faces
                    .iter()
                    .map(|&face| FaceUse {
                        face,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &tolerances,
            )
            .unwrap();
        builder.build()
    }

    #[test]
    fn thicken_closed_box_sheet_makes_voided_shell() {
        let sheet = closed_box_sheet(2.0, 3.0, 4.0);
        assert_eq!(sheet.topo().len_solids(), 0);
        assert_eq!(sheet.topo().len_faces(), 6);
        let thickness = 0.5;
        let half = 0.5 * thickness;
        let inner_box = (2.0 - thickness) * (3.0 - thickness) * (4.0 - thickness);
        let inner_against =
            (2.0 - 2.0 * thickness) * (3.0 - 2.0 * thickness) * (4.0 - 2.0 * thickness);
        for join in [OffsetJoin::Sharp, OffsetJoin::Round] {
            let options = OffsetOptions {
                join,
                certify: false,
            };
            let sharp_outer = (2.0 + thickness) * (3.0 + thickness) * (4.0 + thickness);
            let round_outer =
                24.0 + 52.0 * half + PI * 9.0 * half * half + 4.0 / 3.0 * PI * half * half * half;
            let grown_outer = if join == OffsetJoin::Sharp {
                sharp_outer
            } else {
                round_outer
            };
            let both =
                thicken(&sheet, &[], thickness, ThickenSide::Both, &options, &tols()).unwrap();
            assert_eq!(both.solid(SolidId(0)).unwrap().voids.len(), 1);
            let measured = volume(&both);
            assert!(
                (measured - (grown_outer - inner_box)).abs() < 1.0e-4,
                "join={join:?} both volume={measured} expected={}",
                grown_outer - inner_box
            );
            let sharp_along_outer =
                (2.0 + 2.0 * thickness) * (3.0 + 2.0 * thickness) * (4.0 + 2.0 * thickness);
            let along_outer = if join == OffsetJoin::Sharp {
                sharp_along_outer
            } else {
                24.0 + 52.0 * thickness
                    + PI * 9.0 * thickness * thickness
                    + 4.0 / 3.0 * PI * thickness * thickness * thickness
            };
            let along = thicken(
                &sheet,
                &[],
                thickness,
                ThickenSide::Along,
                &options,
                &tols(),
            )
            .unwrap();
            assert_eq!(along.solid(SolidId(0)).unwrap().voids.len(), 1);
            let measured = volume(&along);
            assert!(
                (measured - (along_outer - 24.0)).abs() < 1.0e-4,
                "join={join:?} along volume={measured} expected={}",
                along_outer - 24.0
            );
            let against = thicken(
                &sheet,
                &[],
                thickness,
                ThickenSide::Against,
                &options,
                &tols(),
            )
            .unwrap();
            assert_eq!(against.solid(SolidId(0)).unwrap().voids.len(), 1);
            let measured = volume(&against);
            assert!(
                (measured - (24.0 - inner_against)).abs() < 1.0e-4,
                "join={join:?} against volume={measured} expected={}",
                24.0 - inner_against
            );
        }
    }

    #[test]
    fn thicken_l_shaped_planar_sheet_sharp_and_round_creases() {
        let sheet = l_shaped_planar_sheet();
        let thickness = 0.5;
        let expected_along = 2.0 * thickness - thickness * thickness;
        for (join, against, both) in [
            (
                OffsetJoin::Sharp,
                2.0 * thickness + thickness * thickness,
                2.0 * thickness,
            ),
            (
                OffsetJoin::Round,
                2.0 * thickness + PI * thickness * thickness / 4.0,
                2.0 * thickness - (1.0 - PI / 4.0) * thickness * thickness / 4.0,
            ),
        ] {
            let options = OffsetOptions {
                join,
                certify: false,
            };
            let along = thicken(
                &sheet,
                &[],
                thickness,
                ThickenSide::Along,
                &options,
                &tols(),
            )
            .unwrap();
            assert_eq!(along.topo().len_solids(), 1);
            let measured = volume(&along);
            assert!(
                (measured - expected_along).abs() < 1.0e-5,
                "join={join:?} along volume={measured} expected={expected_along}"
            );
            let against_solid = thicken(
                &sheet,
                &[],
                thickness,
                ThickenSide::Against,
                &options,
                &tols(),
            )
            .unwrap();
            let measured = volume(&against_solid);
            assert!(
                (measured - against).abs() < 1.0e-4,
                "join={join:?} against volume={measured} expected={against}"
            );
            let both_solid = thicken(
                &sheet,
                &[FaceId(0), FaceId(1)],
                thickness,
                ThickenSide::Both,
                &options,
                &tols(),
            )
            .unwrap();
            let measured = volume(&both_solid);
            assert!(
                (measured - both).abs() < 1.0e-4,
                "join={join:?} both volume={measured} expected={both}"
            );
        }
        let spec = OffsetSpec::Thicken {
            faces: vec![FaceId(0), FaceId(1)],
            d1: -0.25,
            d2: 0.25,
        };
        let via_spec = offset_by_spec(&sheet, &spec, &opts(), &tols()).unwrap();
        let measured = volume(&via_spec);
        assert!(
            (measured - 1.0).abs() < 1.0e-4,
            "OffsetSpec multi-face thicken volume={measured}"
        );
    }

    fn split_coplanar_sheet() -> Body {
        let tolerances = tols();
        let vertices = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 1.0, 0.0),
        ];
        let mut builder = BodyBuilder::new();
        let ids: Vec<VertexId> = vertices.iter().map(|&p| builder.add_vertex(p)).collect();
        let mut edge = |i: usize, j: usize| {
            let start = vertices[i];
            let end = vertices[j];
            let delta = end - start;
            let length = delta.norm();
            builder
                .add_edge(
                    Curve3::Line(Line3::try_new(start, delta / length).unwrap()),
                    (0.0, length),
                    ids[i],
                    ids[j],
                    &tolerances,
                )
                .unwrap()
        };
        let bottom_a = edge(0, 1);
        let shared_a = edge(1, 2);
        let top_a = edge(2, 3);
        let outer_a = edge(3, 0);
        let bottom_b = edge(1, 4);
        let outer_b = edge(4, 5);
        let top_b = edge(5, 2);
        let plane = ocad_geom::Plane::try_new(
            vertices[0],
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let face_a = builder
            .add_face(
                Surface::Plane(plane.clone()),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: bottom_a,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: shared_a,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: top_a,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: outer_a,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tolerances,
            )
            .unwrap();
        let face_b = builder
            .add_face(
                Surface::Plane(plane),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: bottom_b,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: outer_b,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: top_b,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: shared_a,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tolerances,
            )
            .unwrap();
        builder
            .add_shell(
                vec![
                    FaceUse {
                        face: face_a,
                        sense: Sense::Forward,
                    },
                    FaceUse {
                        face: face_b,
                        sense: Sense::Forward,
                    },
                ],
                &tolerances,
            )
            .unwrap();
        builder.build()
    }

    #[test]
    fn thicken_coplanar_split_sheet_merges_into_one_prism() {
        let sheet = split_coplanar_sheet();
        for join in [OffsetJoin::Sharp, OffsetJoin::Round] {
            let options = OffsetOptions {
                join,
                certify: false,
            };
            let solid = thicken(&sheet, &[], 0.5, ThickenSide::Along, &options, &tols()).unwrap();
            assert_eq!(solid.topo().len_solids(), 1);
            let measured = volume(&solid);
            assert!(
                (measured - 1.0).abs() < 1.0e-5,
                "join={join:?} coplanar split volume={measured}"
            );
        }
    }

    #[test]
    fn thicken_planar_sheet_volume_and_sides() {
        let box_body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 1.0).unwrap();
        let face = top_face(&box_body);
        let sheet = single_face_sheet(&box_body, face);
        for side in [ThickenSide::Along, ThickenSide::Against, ThickenSide::Both] {
            let solid = thicken(&sheet, &[], 0.5, side, &opts(), &tols()).unwrap();
            assert_eq!(solid.topo().len_solids(), 1);
            let measured = volume(&solid);
            assert!(
                (measured - 3.0).abs() < 1.0e-6,
                "side={side:?} volume={measured}"
            );
        }
        // A circular boundary produces a cylindrical side wall.
        let cylinder = cylinder_solid(2.0, 1.0).unwrap();
        let cap = top_face(&cylinder);
        let disk = single_face_sheet(&cylinder, cap);
        let solid = thicken(&disk, &[], 0.5, ThickenSide::Along, &opts(), &tols()).unwrap();
        let measured = volume(&solid);
        let expected = PI * 4.0 * 0.5;
        assert!(
            (measured - expected).abs() < 1.0e-5,
            "disk volume={measured} expected={expected}"
        );
        assert!((0..solid.topo().len_faces() as u32).any(|index| {
            matches!(
                solid.face(FaceId(index)).unwrap().surface,
                Surface::Cylinder(_)
            )
        }));
    }

    #[test]
    fn thicken_cylinder_sheet_is_an_annulus() {
        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        let solid = thicken(
            &cylinder,
            &[FaceId(0)],
            0.5,
            ThickenSide::Along,
            &opts(),
            &tols(),
        )
        .unwrap();
        assert_eq!(solid.topo().len_solids(), 1);
        let measured = volume(&solid);
        let expected = PI * (2.5_f64.powi(2) - 4.0) * 5.0;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "volume={measured} expected={expected}"
        );
        assert!((0..solid.topo().len_faces() as u32).any(|index| {
            matches!(
                solid.face(FaceId(index)).unwrap().surface,
                Surface::Cylinder(_)
            )
        }));
    }

    #[test]
    fn thicken_closed_sphere_and_torus_have_voided_volumes() {
        let sphere = sphere_solid(2.0).unwrap();
        let solid = thicken(
            &sphere,
            &[FaceId(0)],
            0.5,
            ThickenSide::Along,
            &opts(),
            &tols(),
        )
        .unwrap();
        assert_eq!(solid.topo().len_solids(), 1);
        let measured = volume(&solid);
        let expected = 4.0 / 3.0 * PI * (2.5_f64.powi(3) - 2.0_f64.powi(3));
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "sphere volume={measured} expected={expected}"
        );

        let torus = torus_solid(3.0, 1.0).unwrap();
        let solid = thicken(
            &torus,
            &[FaceId(0)],
            0.5,
            ThickenSide::Along,
            &opts(),
            &tols(),
        )
        .unwrap();
        assert_eq!(solid.topo().len_solids(), 1);
        let measured = volume(&solid);
        let expected = 2.0 * PI * PI * 3.0 * (1.5_f64.powi(2) - 1.0);
        assert!(
            (measured - expected).abs() < 1.0e-3,
            "torus volume={measured} expected={expected}"
        );
    }

    fn shell_options() -> ShellOptions {
        ShellOptions {
            join: OffsetJoin::Sharp,
            per_face: BTreeMap::new(),
            nothing_hollowed: NothingHollowed::Refuse,
            outward: false,
        }
    }

    #[test]
    fn shell_box_closed_and_open_cavity_volumes() {
        let box_body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let closed = shell(&box_body, &[], 0.5, &shell_options(), &tols()).unwrap();
        let measured = volume(&closed);
        let expected = 24.0 - 1.0 * 2.0 * 3.0;
        assert!(
            (measured - expected).abs() < 1.0e-5,
            "closed volume={measured} expected={expected}"
        );
        assert_eq!(closed.solid(SolidId(0)).unwrap().voids.len(), 1);

        let mut outward = shell_options();
        outward.outward = true;
        let grown = shell(&box_body, &[], 0.5, &outward, &tols()).unwrap();
        let measured = volume(&grown);
        let expected = 3.0 * 4.0 * 5.0 - 24.0;
        assert!(
            (measured - expected).abs() < 1.0e-5,
            "outward volume={measured} expected={expected}"
        );

        let top = top_face(&box_body);
        let open = shell(&box_body, &[top], 0.5, &shell_options(), &tols()).unwrap();
        let measured = volume(&open);
        let expected = 24.0 - 1.0 * 2.0 * 3.5;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "open volume={measured} expected={expected}"
        );
    }

    #[test]
    fn shell_analytic_solids_keep_closed_cavity_volumes() {
        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        let result = shell(&cylinder, &[], 0.5, &shell_options(), &tols()).unwrap();
        let measured = volume(&result);
        let expected = PI * 4.0 * 5.0 - PI * 2.25 * 4.0;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "cylinder shell volume={measured} expected={expected}"
        );

        let sphere = sphere_solid(2.0).unwrap();
        let result = shell(&sphere, &[], 0.5, &shell_options(), &tols()).unwrap();
        let measured = volume(&result);
        let expected = 4.0 / 3.0 * PI * (8.0 - 3.375);
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "sphere shell volume={measured} expected={expected}"
        );

        let torus = torus_solid(3.0, 1.0).unwrap();
        let result = shell(&torus, &[], 0.3, &shell_options(), &tols()).unwrap();
        let measured = volume(&result);
        let expected = 2.0 * PI * PI * 3.0 * (1.0 - 0.49);
        assert!(
            (measured - expected).abs() < 1.0e-3,
            "torus shell volume={measured} expected={expected}"
        );
    }

    #[test]
    fn shell_crosses_small_fillet_into_sharp_inner_corner() {
        let box_body = box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let edges: Vec<EdgeId> = (0..box_body.topo().len_edges() as u32)
            .map(EdgeId)
            .filter(|&edge| !box_body.edge(edge).unwrap().degenerated)
            .collect();
        let rounded = crate::blend::fillet(&box_body, &edges, 2.0, &tols()).unwrap();
        let original = volume(&rounded);
        let result = shell(&rounded, &[], 3.0, &shell_options(), &tols()).unwrap();
        let measured = volume(&result);
        let expected = original - 4.0_f64.powi(3);
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "rounded shell volume={measured} expected={expected} original={original}"
        );
        let solid = result.solid(SolidId(0)).unwrap();
        assert_eq!(solid.voids.len(), 1);
        let void_faces = result.topo().shell_faces(solid.voids[0]).unwrap();
        assert!(
            void_faces
                .iter()
                .all(|use_| matches!(result.face(use_.face).unwrap().surface, Surface::Plane(_))),
            "the collapsed fillet network must leave a sharp planar inner cavity"
        );
    }

    #[test]
    fn offset_solid_with_cavity_grows_outer_and_shrinks_void() {
        let box_body = box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let hollow = shell(&box_body, &[], 2.0, &shell_options(), &tols()).unwrap();
        assert_eq!(hollow.solid(SolidId(0)).unwrap().voids.len(), 1);
        let grown = offset_solid(&hollow, 0.5, &opts(), &tols()).unwrap();
        assert_eq!(grown.topo().len_solids(), 1);
        assert_eq!(grown.solid(SolidId(0)).unwrap().voids.len(), 1);
        let measured = volume(&grown);
        let expected = 11.0_f64.powi(3) - 5.0_f64.powi(3);
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "grown voided volume={measured} expected={expected}"
        );
        let shrunk = offset_solid(&hollow, -0.5, &opts(), &tols()).unwrap();
        assert_eq!(shrunk.topo().len_solids(), 1);
        assert_eq!(shrunk.solid(SolidId(0)).unwrap().voids.len(), 1);
        let measured = volume(&shrunk);
        let expected = 9.0_f64.powi(3) - 7.0_f64.powi(3);
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "shrunk voided volume={measured} expected={expected}"
        );
    }

    #[test]
    fn offset_solid_inward_crosses_collapsed_fillet_network() {
        let box_body = box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let edges: Vec<EdgeId> = (0..box_body.topo().len_edges() as u32)
            .map(EdgeId)
            .filter(|&edge| !box_body.edge(edge).unwrap().degenerated)
            .collect();
        let rounded = crate::blend::fillet(&box_body, &edges, 2.0, &tols()).unwrap();
        let (result, records) =
            offset_solid_with_records(&rounded, -3.0, &opts(), &tols()).unwrap();
        let measured = volume(&result);
        let expected = 4.0_f64.powi(3);
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "inward rounded offset volume={measured} expected={expected}"
        );
        assert_eq!(result.topo().len_solids(), 1);
        assert_eq!(result.solid(SolidId(0)).unwrap().voids.len(), 0);
        assert!((0..result.topo().len_faces() as u32).all(|index| matches!(
            result.face(FaceId(index)).unwrap().surface,
            Surface::Plane(_)
        )));
        assert_eq!(records.len(), 6);
    }

    #[test]
    fn shell_no_cavity_and_return_unchanged_policy() {
        let box_body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let error = shell(&box_body, &[], 1.5, &shell_options(), &tols()).unwrap_err();
        assert!(matches!(error, OffsetError::NoCavity { .. }), "{error:?}");
        let mut options = shell_options();
        options.nothing_hollowed = NothingHollowed::ReturnUnchanged;
        let unchanged = shell(&box_body, &[], 1.5, &options, &tols()).unwrap();
        assert_eq!(unchanged.topo().len_faces(), box_body.topo().len_faces());
        assert!((volume(&unchanged) - 24.0).abs() < 1.0e-6);
    }

    #[test]
    fn open_shell_thicker_than_the_part_leaves_no_cavity() {
        // Walls of 5 inside a 4 x 3 x 2 box open at its top: the inward
        // offsets cross over and the turned-out tool misses the box.
        let box_body = box_solid([0.0, 0.0, 0.0], 4.0, 3.0, 2.0).unwrap();
        let top = (0..box_body.topo().len_faces() as u32)
            .map(FaceId)
            .find(|&face| {
                matches!(&box_body.face(face).unwrap().surface,
                    Surface::Plane(plane) if (plane.origin().z - 2.0).abs() < 1e-12
                        && plane.normal().z.abs() > 0.5)
            })
            .unwrap();
        for thickness in [1.5, 5.0] {
            let error = shell(&box_body, &[top], thickness, &shell_options(), &tols()).unwrap_err();
            assert!(
                matches!(error, OffsetError::NoCavity { .. }),
                "{thickness}: {error:?}"
            );
        }
        let hollowed = shell(&box_body, &[top], 0.25, &shell_options(), &tols()).unwrap();
        assert!((volume(&hollowed) - (24.0 - 3.5 * 2.5 * 1.75)).abs() < 1.0e-6);
    }

    #[test]
    fn offset_per_face_coplanar_sheet_builds_a_step_wall() {
        let tolerances = tols();
        let a = Point3::new(0.0, 0.0, 0.0);
        let b = Point3::new(0.0, 1.0, 0.0);
        let c = Point3::new(1.0, 1.0, 0.0);
        let d = Point3::new(1.0, 0.0, 0.0);
        let e = Point3::new(2.0, 0.0, 0.0);
        let f = Point3::new(2.0, 1.0, 0.0);
        let mut builder = BodyBuilder::new();
        let va = builder.add_vertex(a);
        let vb = builder.add_vertex(b);
        let vc = builder.add_vertex(c);
        let vd = builder.add_vertex(d);
        let ve = builder.add_vertex(e);
        let vf = builder.add_vertex(f);
        let add_line = |builder: &mut BodyBuilder,
                        p: Point3<f64>,
                        q: Point3<f64>,
                        start: VertexId,
                        end: VertexId| {
            let delta = q - p;
            let length = delta.norm();
            builder
                .add_edge(
                    Curve3::Line(Line3::try_new(p, delta / length).unwrap()),
                    (0.0, length),
                    start,
                    end,
                    &tolerances,
                )
                .unwrap()
        };
        let e_ab = add_line(&mut builder, a, b, va, vb);
        let e_bc = add_line(&mut builder, b, c, vb, vc);
        let e_shared = add_line(&mut builder, d, c, vd, vc);
        let e_da = add_line(&mut builder, a, d, va, vd);
        let e_de = add_line(&mut builder, d, e, vd, ve);
        let e_ef = add_line(&mut builder, e, f, ve, vf);
        let e_fc = add_line(&mut builder, f, c, vf, vc);
        let plane =
            ocad_geom::Plane::try_new(a, Vector3::new(1.0, 0.0, 0.0), Vector3::new(0.0, 1.0, 0.0))
                .unwrap();
        let left = builder
            .add_face(
                Surface::Plane(plane.clone()),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_ab,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_bc,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_shared,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_da,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tolerances,
            )
            .unwrap();
        let right = builder
            .add_face(
                Surface::Plane(plane),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_shared,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_fc,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_ef,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_de,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tolerances,
            )
            .unwrap();
        builder
            .add_shell(
                vec![
                    FaceUse {
                        face: left,
                        sense: Sense::Forward,
                    },
                    FaceUse {
                        face: right,
                        sense: Sense::Forward,
                    },
                ],
                &tolerances,
            )
            .unwrap();
        let sheet = builder.build();
        let mut displacements = BTreeMap::new();
        displacements.insert(left, 0.3);
        displacements.insert(right, 0.1);
        let result = offset_per_face(&sheet, &displacements, &opts(), &tols()).unwrap();
        assert_eq!(result.topo().len_faces(), 3);
        assert_eq!(result.topo().len_shells(), 1);
        let mut has_step = false;
        for index in 0..result.topo().len_faces() as u32 {
            let geometry = result.face(FaceId(index)).unwrap();
            if let Surface::Plane(plane) = &geometry.surface {
                let n = plane.normal();
                if n.z.abs() < 1.0e-6 && n.x.abs() > 0.9 {
                    has_step = true;
                }
            }
        }
        assert!(has_step, "expected a vertical step wall face");
    }

    #[test]
    fn thicken_planar_face_with_a_circular_hole() {
        let tolerances = tols();
        let plane = ocad_geom::Plane::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let mut builder = BodyBuilder::new();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 2.0, 0.0),
            Point3::new(0.0, 2.0, 0.0),
        ];
        let vertices: Vec<VertexId> = corners.iter().map(|&p| builder.add_vertex(p)).collect();
        let mut edges = Vec::new();
        for index in 0..4 {
            let start = corners[index];
            let end = corners[(index + 1) % 4];
            let delta = end - start;
            let length = delta.norm();
            edges.push(
                builder
                    .add_edge(
                        Curve3::Line(Line3::try_new(start, delta / length).unwrap()),
                        (0.0, length),
                        vertices[index],
                        vertices[(index + 1) % 4],
                        &tolerances,
                    )
                    .unwrap(),
            );
        }
        let hole_circle = Circle3::try_new(
            Point3::new(1.0, 1.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            0.5,
        )
        .unwrap();
        let hole_vertex = builder.add_vertex(Point3::new(1.5, 1.0, 0.0));
        let hole_edge = builder
            .add_edge(
                Curve3::Circle(hole_circle),
                (0.0, std::f64::consts::TAU),
                hole_vertex,
                hole_vertex,
                &tolerances,
            )
            .unwrap();
        builder
            .add_face(
                Surface::Plane(plane),
                true,
                vec![
                    Loop {
                        uses: edges
                            .iter()
                            .map(|&edge| EdgeUse {
                                edge,
                                sense: Sense::Forward,
                            })
                            .collect(),
                    },
                    Loop {
                        uses: vec![EdgeUse {
                            edge: hole_edge,
                            sense: Sense::Reversed,
                        }],
                    },
                ],
                &tolerances,
            )
            .unwrap();
        let sheet = builder.build();
        let solid = thicken(&sheet, &[], 0.5, ThickenSide::Along, &opts(), &tols()).unwrap();
        let measured = volume(&solid);
        let expected = (4.0 - PI * 0.25) * 0.5;
        assert!(
            (measured - expected).abs() < 1.0e-5,
            "holed plate volume={measured} expected={expected}"
        );
    }

    fn bottom_face(body: &Body) -> FaceId {
        for index in 0..body.topo().len_faces() as u32 {
            let face = FaceId(index);
            if let Ok(geometry) = body.face(face)
                && let Surface::Plane(plane) = &geometry.surface
            {
                let normal = body.face_outward_normal(face, plane.normal());
                if normal.z < -0.9 {
                    return face;
                }
            }
        }
        panic!("bottom face not found");
    }

    #[test]
    fn shell_cylinder_bottom_open_and_tube_volumes() {
        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        let top = top_face(&cylinder);
        let bottom = bottom_face(&cylinder);
        let bottom_open = shell(&cylinder, &[bottom], 0.5, &shell_options(), &tols()).unwrap();
        let measured = volume(&bottom_open);
        let expected = PI * 4.0 * 5.0 - PI * 2.25 * 4.5;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "bottom-open cylinder volume={measured} expected={expected}"
        );

        let tube = shell(&cylinder, &[top, bottom], 0.5, &shell_options(), &tols()).unwrap();
        let measured = volume(&tube);
        let expected = PI * (4.0 - 2.25) * 5.0;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "inward tube volume={measured} expected={expected}"
        );

        let mut outward = shell_options();
        outward.outward = true;
        let tube = shell(&cylinder, &[top, bottom], 0.5, &outward, &tols()).unwrap();
        let measured = volume(&tube);
        let expected = PI * (6.25 - 4.0) * 5.0;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "outward tube volume={measured} expected={expected}"
        );
    }

    #[test]
    fn shell_per_face_thickness_and_open_cylinder() {
        let box_body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let top = top_face(&box_body);
        let mut options = shell_options();
        options.per_face.insert(top, 1.0);
        let result = shell(&box_body, &[], 0.5, &options, &tols()).unwrap();
        let measured = volume(&result);
        let expected = 24.0 - 1.0 * 2.0 * 2.5;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "per-face shell volume={measured} expected={expected}"
        );

        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        let top = top_face(&cylinder);
        let result = shell(&cylinder, &[top], 0.5, &shell_options(), &tols()).unwrap();
        let measured = volume(&result);
        let expected = PI * 4.0 * 5.0 - PI * 2.25 * 4.5;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "open cylinder shell volume={measured} expected={expected}"
        );
    }

    #[test]
    fn shell_open_outward_box_and_cylinder() {
        let box_body = box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let top = top_face(&box_body);
        let mut options = shell_options();
        options.outward = true;
        let result = shell(&box_body, &[top], 0.5, &options, &tols()).unwrap();
        let measured = volume(&result);
        let expected = 3.0 * 4.0 * 4.5 - 24.0;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "outward open box volume={measured} expected={expected}"
        );

        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        let top = top_face(&cylinder);
        let result = shell(&cylinder, &[top], 0.5, &options, &tols()).unwrap();
        let measured = volume(&result);
        let expected = PI * 6.25 * 5.5 - PI * 4.0 * 5.0;
        assert!(
            (measured - expected).abs() < 1.0e-4,
            "outward open cylinder volume={measured} expected={expected}"
        );
    }

    /// `body` written to STEP and read back.
    fn through_step(body: &Body) -> Body {
        let text = ocad_step::write_step(&[body], &ocad_step::StepWriteOptions::default()).unwrap();
        let mut driver = ocad_step::Driver::new();
        let mut mapper = ocad_step::GeometryMapper::new();
        driver.feed(text.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        let file = mapper.finalize().unwrap();
        file.instantiated_bodies(&tols()).unwrap().remove(0)
    }

    /// The largest gap between an edge and any pcurve of it.
    fn worst_pcurve_gap(body: &Body) -> f64 {
        let mut worst = 0.0f64;
        for f in 0..body.topo().len_faces() as u32 {
            let geometry = body.face(FaceId(f)).unwrap();
            for pcurve in &geometry.pcurves {
                let edge = body.edge(pcurve.edge).unwrap();
                if edge.degenerated {
                    continue;
                }
                let (lo, hi) = (
                    pcurve.range.0.min(pcurve.range.1),
                    pcurve.range.0.max(pcurve.range.1),
                );
                for k in 0..=8 {
                    let at = edge.range.0 + (edge.range.1 - edge.range.0) * k as f64 / 8.0;
                    let uv = pcurve.curve.point(at.clamp(lo, hi));
                    let on = geometry.surface.point(uv.x, uv.y).unwrap();
                    worst = worst.max((on - edge.curve.point(at).unwrap()).norm());
                }
            }
        }
        worst
    }

    /// Every plane, cylinder and cone face's loops run counter-clockwise
    /// about its surface's normal where its sense says so: outer loops
    /// positive and holes negative, read along the face's own normal.
    fn loops_agree_with_senses(body: &Body) {
        for index in 0..body.topo().len_faces() as u32 {
            let face = FaceId(index);
            let geometry = body.face(face).unwrap();
            for (k, &outer) in geometry.outer.iter().enumerate() {
                let area = match &geometry.surface {
                    Surface::Plane(plane) => ocad_topoalgo::domain::planar_loop_area_along(
                        body,
                        face,
                        k,
                        body.face_outward_normal(face, plane.normal()),
                    )
                    .unwrap(),
                    Surface::Cylinder(_) | Surface::Cone(_) => {
                        let uv = ocad_topoalgo::domain::loop_uv_signed_area(body, face, k).unwrap();
                        if geometry.sense { uv } else { -uv }
                    }
                    _ => continue,
                };
                assert_eq!(area > 0.0, outer, "face {index} loop {k}: area {area}");
            }
        }
    }

    #[test]
    fn closed_round_shells_keep_the_cavity_their_inner_offset_leaves() {
        let mut options = shell_options();
        options.join = OffsetJoin::Round;
        let sharp = OffsetOptions {
            join: OffsetJoin::Sharp,
            certify: false,
        };
        let t = 0.25;
        for solid in [
            ocad_build::prim::cone_solid(4.2, 2.3, 3.3).unwrap(),
            ocad_build::prim::cone_solid(2.3, 4.2, 3.3).unwrap(),
            cylinder_solid(3.0, 4.0).unwrap(),
            box_solid([0.0, 0.0, 0.0], 3.0, 2.0, 2.5).unwrap(),
        ] {
            let inner = offset_solid(&solid, -t, &sharp, &tols()).unwrap();
            let shelled = shell(&solid, &[], t, &options, &tols()).unwrap();
            loops_agree_with_senses(&shelled);
            let want = volume(&solid) - volume(&inner);
            let got = volume(&shelled);
            assert!(
                (got - want).abs() <= 1.0e-8 * want,
                "volume {got}, want {want}"
            );
            // Left-handed carriers (a narrowing cone's) read back alike.
            for body in [&solid, &shelled] {
                let back = through_step(body);
                loops_agree_with_senses(&back);
                let gap = worst_pcurve_gap(&back);
                assert!(gap <= 1.0e-7, "pcurve gap {gap} after STEP");
                let (before, after) = (volume(body), volume(&back));
                assert!(
                    (before - after).abs() <= 1.0e-8 * before,
                    "volume {before} -> {after}"
                );
            }
        }
    }

    #[test]
    fn open_round_shells_pass_through_step() {
        let mut options = shell_options();
        options.join = OffsetJoin::Round;
        let cylinder = cylinder_solid(3.0, 5.0).unwrap();
        let cone = ocad_build::prim::cone_solid(4.0, 2.5, 5.0).unwrap();
        let widening = ocad_build::prim::cone_solid(2.5, 4.0, 5.0).unwrap();
        let mut cases = Vec::new();
        for solid in [&cylinder, &cone, &widening] {
            cases.push((solid, vec![top_face(solid)]));
        }
        // Open at both ends: a tube.
        let caps: Vec<FaceId> = (0..cylinder.topo().len_faces() as u32)
            .map(FaceId)
            .filter(|&f| matches!(cylinder.face(f).unwrap().surface, Surface::Plane(_)))
            .collect();
        cases.push((&cylinder, caps));
        for (solid, open) in cases {
            let shelled = shell(solid, &open, 0.6, &options, &tols()).unwrap();
            loops_agree_with_senses(&shelled);
            assert!(worst_pcurve_gap(&shelled) <= 1.0e-7);
            let back = through_step(&shelled);
            loops_agree_with_senses(&back);
            let gap = worst_pcurve_gap(&back);
            assert!(gap <= 1.0e-7, "pcurve gap {gap} after STEP");
            let (before, after) = (volume(&shelled), volume(&back));
            assert!(
                (before - after).abs() <= 1.0e-8 * before,
                "volume {before} -> {after}"
            );
        }
    }

    #[test]
    fn offset_solid_apex_cone_stays_analytic() {
        let cone = ocad_build::prim::cone_solid(1.0, 0.0, 2.0).unwrap();
        let original = volume(&cone);
        let result = offset_solid(&cone, 0.2, &opts(), &tols()).unwrap();
        let measured = volume(&result);
        assert!(measured > original, "volume={measured} original={original}");
        assert!((0..result.topo().len_faces() as u32).any(|index| {
            matches!(
                result.face(FaceId(index)).unwrap().surface,
                Surface::Cone(_)
            )
        }));
    }

    #[test]
    fn thicken_too_thick_is_rejected() {
        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        let error = thicken(
            &cylinder,
            &[FaceId(0)],
            3.0,
            ThickenSide::Against,
            &opts(),
            &tols(),
        )
        .unwrap_err();
        assert!(
            matches!(
                error,
                OffsetError::NoCavity { .. } | OffsetError::Collapsed { .. }
            ),
            "{error:?}"
        );
    }
}
