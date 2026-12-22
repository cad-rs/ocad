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

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Matrix3, Point3, Vector3, Vector4};
use ocad_brep::{Body, Curve3, FaceGeometry, OffsetSurface, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{
    AnalyticSurface, BSplineCurve, BSplineSurface, Circle3, Curve2, Line3, SurfaceMap,
};
use ocad_geomalgo::{OffsetAccuracy, OffsetNetError, offset_bspline};
use ocad_math::Tolerances;
use ocad_math::deterministic::{atan2, cos, sin};
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, ShellId, SolidId, VertexId};
use thiserror::Error;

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
    offset_per_face_with_records(body, displacements, options, tolerances).map(|(body, _)| body)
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
    offset_faces_impl(body, &entries, options, tolerances, make_solid)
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
struct FacePlan {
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
struct Incidence {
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
    // Sharp two-carrier edges whose per-face images disagree carry the true
    // mitre curve plus the Newton uv pcurves per carrier.
    let mut mitre_edges: BTreeMap<EdgeId, (Curve3, BTreeMap<usize, Curve2>)> = BTreeMap::new();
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
            // Tangent-discontinuous corner: the vertex sits on the
            // intersection of the incident offset carriers (the reference's
            // vertex network), not on any single per-face proposal.
            _ => resolve_offset_corner(body, *vertex, plans, face_indices, tolerances).ok_or(
                OffsetError::UnresolvedVertex {
                    vertex: *vertex,
                    faces: face_indices
                        .iter()
                        .map(|&index| plans[index].source_face)
                        .collect(),
                },
            )?,
        };
        let id = builder.add_vertex_with_tolerance(point, vertex_tolerance);
        new_vertices.insert(*vertex, id);
    }

    // Output edges: one per source edge; degenerate edges stay degenerate.
    let mut new_edges: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    let mut edge_cache: PcurveCache = BTreeMap::new();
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
        let (mapped_curve, base_range) = mapped_pcurve_for_edge(
            body,
            first_face,
            &plans[first_face],
            edge,
            use_sense,
            tolerances,
            &mut edge_cache,
        )?;
        let range = edge_geometry.range;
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
            if !mapped_images_agree(
                &plans[first_face].offset_surface,
                &mapped_curve,
                &plans[plan_index].offset_surface,
                &other_curve,
                range,
                tolerance,
            ) {
                // A sharp edge between carriers: the shared image is the
                // carriers' mitre curve (the reference's offset-edge image),
                // not the source-uv image either carrier proposes alone.
                let faces: [usize; 2] = if plan_index > first_face {
                    [first_face, plan_index]
                } else {
                    [plan_index, first_face]
                };
                let Some((curve3, curve_a, curve_b)) =
                    build_mitre_edge(body, plans, edge, faces, tolerances)
                else {
                    return Err(OffsetError::UnsupportedGeometry {
                        entity: EntityRef::Edge(edge),
                        kind: "sharp edge between non-planar or non-tangent sheets",
                    });
                };
                let mut pcurves = BTreeMap::new();
                pcurves.insert(faces[0], curve_a);
                pcurves.insert(faces[1], curve_b);
                mitre_edges.insert(edge, (curve3.clone(), pcurves));
                let new_edge = builder
                    .add_edge(
                        curve3,
                        range,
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
                continue;
            }
            edge_tolerance = edge_tolerance.max(plans[plan_index].tolerance);
        }
        let new_edge = builder
            .add_edge(
                fitted.curve.clone(),
                range,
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
                let mapped_curve = if let Some((_, pcurves)) = mitre_edges.get(&use_.edge) {
                    pcurves.get(&plan_index).cloned()
                } else {
                    None
                };
                let mapped_curve = match mapped_curve {
                    Some(curve) => curve,
                    None => {
                        let (curve, _) = mapped_pcurve_for_edge(
                            body,
                            plan_index,
                            plan,
                            use_.edge,
                            use_.sense,
                            tolerances,
                            &mut edge_cache,
                        )?;
                        curve
                    }
                };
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

/// One sharp mitre solve: the world point sits on every incident offset
/// carrier (`x = S_i'(u_i, v_i)`, the carriers bake in their offsets), with
/// an optional mitre-plane constraint `(x - q) . t = 0` that pins the
/// remaining freedom of a two-carrier edge. Square Newton system over the
/// packed unknowns `(x, uv_1, .., uv_k)` with a numeric Jacobian.
/// One mitre solve's outcome: the world point plus one uv pair per carrier.
type MitreSolution = (Point3<f64>, Vec<(f64, f64)>);

#[allow(clippy::too_many_arguments)]
fn solve_mitre_point(
    carriers: &[&Surface],
    seed: Point3<f64>,
    seed_uvs: &[(f64, f64)],
    plane: Option<(Point3<f64>, Vector3<f64>)>,
    tolerance: f64,
) -> Option<MitreSolution> {
    let count = carriers.len();
    let n = 3 + 2 * count;
    if seed_uvs.len() != count {
        return None;
    }
    let residuals = |unknowns: &[f64]| -> Option<Vec<f64>> {
        let x = Point3::new(unknowns[0], unknowns[1], unknowns[2]);
        let mut residuals = Vec::with_capacity(3 * count + usize::from(plane.is_some()));
        for (index, carrier) in carriers.iter().enumerate() {
            // Extended evaluation: the mitre corner lives outside the source
            // trimming, and the end-span de Boor evaluation extends the end
            // polynomial exactly.
            let point = carrier
                .point_and_derivatives_extended(unknowns[3 + 2 * index], unknowns[4 + 2 * index])
                .ok()?
                .0;
            residuals.push(x.x - point.x);
            residuals.push(x.y - point.y);
            residuals.push(x.z - point.z);
        }
        if let Some((origin, direction)) = plane {
            residuals.push((x - origin).dot(&direction));
        }
        Some(residuals)
    };
    let mut unknowns = vec![0.0f64; n];
    unknowns[0] = seed.x;
    unknowns[1] = seed.y;
    unknowns[2] = seed.z;
    for (index, &(u, v)) in seed_uvs.iter().enumerate() {
        unknowns[3 + 2 * index] = u;
        unknowns[4 + 2 * index] = v;
    }
    let eps = 1.0e-6;
    for _iteration in 0..64 {
        let current = residuals(&unknowns)?;
        if current
            .iter()
            .fold(0.0f64, |worst, value| worst.max(value.abs()))
            <= tolerance
        {
            break;
        }
        let mut jacobian = nalgebra::DMatrix::zeros(n, n);
        for column in 0..n {
            let mut plus = unknowns.clone();
            plus[column] += eps;
            let mut minus = unknowns.clone();
            minus[column] -= eps;
            let plus_residuals = residuals(&plus)?;
            let minus_residuals = residuals(&minus)?;
            for row in 0..current.len() {
                jacobian[(row, column)] =
                    (plus_residuals[row] - minus_residuals[row]) / (2.0 * eps);
            }
        }
        let delta = jacobian.lu().solve(&nalgebra::DVector::from_iterator(
            current.len(),
            current.iter().map(|value| -value),
        ))?;
        if !delta.iter().all(|value| value.is_finite()) {
            return None;
        }
        // Full Newton step (the isolation test converges with full steps;
        // damping can reject the descending direction when the numeric
        // Jacobian is slightly off from the clamp boundary).
        for (index, value) in delta.iter().enumerate() {
            unknowns[index] += value;
        }
    }
    let residuals = residuals(&unknowns)?;
    let worst = residuals
        .iter()
        .fold(0.0f64, |worst, value| worst.max(value.abs()));
    let x = Point3::new(unknowns[0], unknowns[1], unknowns[2]);
    if worst > tolerance {
        return None;
    }
    let uvs = (0..count)
        .map(|index| (unknowns[3 + 2 * index], unknowns[4 + 2 * index]))
        .collect();
    Some((x, uvs))
}

/// Seed uv pairs: each carrier's own projection of the seed point.
type UvPair = (f64, f64);

fn carrier_uvs_at(carriers: &[&Surface], seed: Point3<f64>) -> Option<Vec<UvPair>> {
    carriers
        .iter()
        .map(|carrier| {
            // Scan over the extended band, then Newton on the point-carrier
            // residual (the seeding the corner-Newton isolation test
            // converges from; the carrier projections picked branches that
            // broke the descent).
            let (u0, u1, v0, v1) = carrier.uv_bounds();
            let grid = 12usize;
            let span_u = if u1.is_finite() && u0.is_finite() {
                u1 - u0
            } else {
                1.0
            };
            let span_v = if v1.is_finite() && v0.is_finite() {
                v1 - v0
            } else {
                1.0
            };
            let mut best = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
            let mut best_distance = f64::INFINITY;
            for i in 0..=grid {
                for j in 0..=grid {
                    let u = if u1.is_finite() && u0.is_finite() {
                        u0 + span_u * (i as f64 / grid as f64)
                    } else {
                        0.0
                    };
                    let v = if v1.is_finite() && v0.is_finite() {
                        v0 + span_v * (j as f64 / grid as f64)
                    } else {
                        0.0
                    };
                    if let Ok((q, _, _)) = carrier.point_and_derivatives_extended(u, v) {
                        let distance = (q - seed).norm_squared();
                        if distance < best_distance {
                            best_distance = distance;
                            best = (u, v);
                        }
                    }
                }
            }
            let mut uv = best;
            for _ in 0..24 {
                let Ok((q, du, dv)) = carrier.point_and_derivatives_extended(uv.0, uv.1) else {
                    break;
                };
                let residual = seed - q;
                let a = du.dot(&du);
                let b = du.dot(&dv);
                let c = dv.dot(&dv);
                let det = a * c - b * b;
                if det.abs() <= 1.0e-30 {
                    break;
                }
                let step_u = (c * residual.dot(&du) - b * residual.dot(&dv)) / det;
                let step_v = (a * residual.dot(&dv) - b * residual.dot(&du)) / det;
                if !(step_u.is_finite() && step_v.is_finite()) {
                    break;
                }
                uv = (uv.0 + step_u, uv.1 + step_v);
            }
            Some(uv)
        })
        .collect()
}

/// The mitre seed for a two-carrier sharp edge: the exact corner of two
/// offset half-planes `q + d (n_a + n_b) / (1 + n_a . n_b)`, good enough as
/// a Newton seed for curved carriers.
fn mitre_seed(
    source: Point3<f64>,
    proposals: &[Point3<f64>],
    distances: &[f64],
    tolerance: f64,
) -> Option<Point3<f64>> {
    if proposals.len() != 2 || distances.len() != 2 {
        return None;
    }
    let normal_of = |proposal: Point3<f64>, distance: f64| -> Option<Vector3<f64>> {
        let vector = proposal - source;
        let length = vector.norm();
        if distance.abs() <= tolerance || length <= tolerance {
            return None;
        }
        (vector / distance).try_normalize(1.0e-12)
    };
    let (Some(n_a), Some(n_b)) = (
        normal_of(proposals[0], distances[0]),
        normal_of(proposals[1], distances[1]),
    ) else {
        return Some(Point3::from(
            0.5 * (proposals[0].coords + proposals[1].coords),
        ));
    };
    let denominator = 1.0 + n_a.dot(&n_b);
    if denominator.abs() <= 1.0e-9 {
        return Some(Point3::from(
            0.5 * (proposals[0].coords + proposals[1].coords),
        ));
    }
    let distance = 0.5 * (distances[0] + distances[1]);
    Some(source + (n_a + n_b) * (distance / denominator))
}

/// The tangent of the source edge the two faces share at `vertex` (either
/// end; the mitre-plane constraint is direction-blind).
fn shared_edge_tangent_at_vertex(
    body: &Body,
    first_face: FaceId,
    second_face: FaceId,
    vertex: VertexId,
) -> Option<Vector3<f64>> {
    let topo = body.topo();
    for index in 0..topo.len_edges() as u32 {
        let edge = EdgeId(index);
        let touches = topo.edge_start(edge) == Some(vertex) || topo.edge_end(edge) == Some(vertex);
        if !touches {
            continue;
        }
        let used_by = [first_face, second_face]
            .iter()
            .filter(|face| {
                topo.face_loops(**face)
                    .unwrap_or(&[])
                    .iter()
                    .any(|loop_| loop_.uses.iter().any(|use_| use_.edge == edge))
            })
            .count();
        if used_by == 2
            && let Ok(geometry) = body.edge(edge)
            && let Ok(derivative) = geometry.curve.derivative(geometry.range.0)
            && let Some(tangent) = derivative.try_normalize(1.0e-12)
        {
            return Some(tangent);
        }
    }
    None
}

/// Resolves one sharp corner onto the intersection of its incident offset
/// carriers. Three carriers square directly; two carriers square through
/// their shared edge's mitre plane.
fn resolve_offset_corner(
    body: &Body,
    vertex: VertexId,
    plans: &[FacePlan],
    face_indices: &BTreeSet<usize>,
    tolerances: &Tolerances,
) -> Option<Point3<f64>> {
    let source = body.point(vertex).ok()?;
    let indices: Vec<usize> = face_indices.iter().copied().collect();
    let carriers: Vec<&Surface> = indices.iter().map(|&i| &plans[i].offset_surface).collect();
    // Seeds: the extended-carrier images of the source corner, in the same
    // shape the corner-Newton isolation test converges from — the single
    // offset image (carrier point at the source uv) and its double-offset
    // push (the same image advanced one more distance along its normal).
    let distances: Vec<f64> = indices.iter().map(|&i| plans[i].surface_distance).collect();
    let vertex_tolerance = body
        .vertex_tolerance(vertex)
        .unwrap_or(tolerances.linear)
        .max(tolerances.linear);
    let proposals: Vec<Point3<f64>> = {
        let mut out = Vec::new();
        for (&index, carrier) in indices.iter().zip(carriers.iter()) {
            let uvs = carrier_uvs_at(std::slice::from_ref(carrier), source);
            let Some(&(u, v)) = uvs.as_deref().and_then(|pairs| pairs.first()) else {
                continue;
            };
            let Ok((point, du, dv)) = carrier.point_and_derivatives_extended(u, v) else {
                continue;
            };
            let Some(normal) = du.cross(&dv).try_normalize(1.0e-12) else {
                continue;
            };
            // The carrier point already carries its offset; the push variant
            // rides one more distance along the normal (both proved to be
            // inside the Newton basin in the isolation test).
            out.push(point);
            // The push variant rides |d| along the normal regardless of the
            // carrier's own signed distance (the isolation test converges
            // from this seed shape; a signed push can invert the direction).
            out.push(Point3::from(
                point.coords + normal * plans[index].surface_distance.abs(),
            ));
        }
        out
    };
    match indices.len() {
        3 => {
            // Trial 1 (the isolation test's converging configuration):
            // x from the first proposal, each carrier's uv from its OWN
            // proposal's projection. Trials 2+: each proposal as x with all
            // uvs from that proposal.
            if proposals.len() == 2 * carriers.len() {
                let mut uvs = Vec::with_capacity(carriers.len());
                let mut ok = true;
                for (index, carrier) in carriers.iter().enumerate() {
                    match carrier_uvs_at(std::slice::from_ref(carrier), proposals[2 * index + 1]) {
                        Some(mut pair) => uvs.append(&mut pair),
                        None => {
                            ok = false;
                            break;
                        }
                    }
                }
                if ok
                    && let Some((x, _)) =
                        solve_mitre_point(&carriers, proposals[1], &uvs, None, vertex_tolerance)
                {
                    return Some(x);
                }
            }
            for seed in &proposals {
                let Some(uvs) = carrier_uvs_at(&carriers, *seed) else {
                    continue;
                };
                if let Some((x, _)) =
                    solve_mitre_point(&carriers, *seed, &uvs, None, vertex_tolerance)
                {
                    return Some(x);
                }
            }
            None
        }
        2 => {
            let tangent = shared_edge_tangent_at_vertex(
                body,
                plans[indices[0]].source_face,
                plans[indices[1]].source_face,
                vertex,
            )?;
            let plane = (source, tangent);
            let mut seeds = Vec::new();
            if let Some(seed) = mitre_seed(source, &proposals, &distances, vertex_tolerance) {
                seeds.push(seed);
            }
            seeds.extend(proposals.iter().copied());
            for seed in &seeds {
                let Some(uvs) = carrier_uvs_at(&carriers, *seed) else {
                    continue;
                };
                if let Some((x, _)) =
                    solve_mitre_point(&carriers, *seed, &uvs, Some(plane), vertex_tolerance)
                {
                    return Some(x);
                }
            }
            None
        }
        _ => None,
    }
}

/// Builds the true sharp-edge image of one source edge between two offset
/// carriers: for each source parameter, the mitre Newton solve with the
/// edge-tangent plane constraint. Returns the 3D image curve plus one 2D
/// pcurve per carrier (the Newton uv paths, which the carriers satisfy
/// exactly).
fn build_mitre_edge(
    body: &Body,
    plans: &[FacePlan],
    edge: EdgeId,
    faces: [usize; 2],
    tolerances: &Tolerances,
) -> Option<(Curve3, Curve2, Curve2)> {
    let geometry = body.edge(edge).ok()?;
    if geometry.degenerated {
        return None;
    }
    let (start, end) = geometry.range;
    if end <= start {
        return None;
    }
    let carriers = [
        &plans[faces[0]].offset_surface,
        &plans[faces[1]].offset_surface,
    ];
    let distances = [
        plans[faces[0]].surface_distance,
        plans[faces[1]].surface_distance,
    ];
    let tolerance = tolerances
        .linear
        .max(geometry.tolerance)
        .max(plans[faces[0]].tolerance)
        .max(plans[faces[1]].tolerance);
    let samples = 17usize;
    let mut points = Vec::with_capacity(samples);
    let mut uvs_a = Vec::with_capacity(samples);
    let mut uvs_b = Vec::with_capacity(samples);
    let mut params = Vec::with_capacity(samples);
    let mut previous: Option<MitreSolution> = None;
    for index in 0..samples {
        let t = start + (end - start) * (index as f64 / (samples - 1) as f64);
        let q = geometry.curve.point(t).ok()?;
        let tangent = geometry.curve.derivative(t).ok()?.try_normalize(1.0e-12)?;
        let plane = (q, tangent);
        let mut seeds: Vec<MitreSolution> = Vec::new();
        if let Some(previous) = &previous {
            seeds.push(previous.clone());
        }
        let proposals: Vec<Point3<f64>> = faces
            .iter()
            .map(|&plan_index| face_offset_point(&plans[plan_index], q, tolerances).ok())
            .collect::<Option<Vec<_>>>()?;
        if let Some(seed) = mitre_seed(q, &proposals, &distances, tolerance) {
            if let Some(uvs) = carrier_uvs_at(&carriers, seed) {
                seeds.push((seed, uvs));
            }
        }
        for proposal in &proposals {
            if let Some(uvs) = carrier_uvs_at(&carriers, *proposal) {
                seeds.push((*proposal, uvs));
            }
        }
        let mut solved = None;
        for (seed, uvs) in &seeds {
            if let Some(solution) = solve_mitre_point(&carriers, *seed, uvs, Some(plane), tolerance)
            {
                solved = Some(solution);
                break;
            }
        }
        let (x, uvs) = solved?;
        if uvs.len() != 2 {
            return None;
        }
        points.push(Vector4::new(x.x, x.y, x.z, 1.0));
        uvs_a.push(Vector4::new(uvs[0].0, uvs[0].1, 0.0, 1.0));
        uvs_b.push(Vector4::new(uvs[1].0, uvs[1].1, 0.0, 1.0));
        params.push(t);
        previous = Some((x, uvs));
    }
    let curve3 = ocad_geom::interpolate::interpolate_curve_with_params(&points, &params)
        .ok()
        .map(Curve3::Spline)?;
    let curve_a = ocad_geom::interpolate::interpolate_curve_with_params(&uvs_a, &params)
        .ok()
        .map(Curve2::Spline)?;
    let curve_b = ocad_geom::interpolate::interpolate_curve_with_params(&uvs_b, &params)
        .ok()
        .map(Curve2::Spline)?;
    Some((curve3, curve_a, curve_b))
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
                    let surface_point = geometry.surface.point(uv.x, uv.y).map_err(|_| {
                        OffsetError::InvalidResult {
                            reason: "result surface evaluation failed",
                        }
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
    use ocad_geom::BSplineSurface;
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
                        let surface_point = geometry.surface.point(uv.x, uv.y).unwrap();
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
    /// The N1 corner Newton in isolation (the same carriers as the ocad-brep
    /// test that converges): three offset carriers for the beziersurf prism's
    /// (0,0) corner — two extrusion walls and the cap — must solve the 9×9
    /// system from the per-carrier pushed proposals.
    #[test]
    fn mitre_corner_newton_converges_for_prism_carriers() {
        use ocad_geom::BSplineSurface;
        let row0 = [(0.0f64, 0.0, 0.0), (0.0, 5.0, 5.0), (2.0, 14.0, 3.0)];
        let row1 = [(10.0, -5.0, -3.0), (13.0, 3.0, 0.0), (12.0, 10.0, 5.0)];
        let mut controls = Vec::new();
        for row in [row0, row1] {
            for (x, y, z) in row {
                controls.push(Vector4::new(x, y, z, 1.0));
            }
        }
        let cap = BSplineSurface::try_new(
            2,
            1,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let dir = Vector3::new(0.0, 0.0, 1.0);
        let iso_v0 = Curve3::Spline(cap.iso_curve_v(0.0).unwrap());
        let iso_u0 = Curve3::Spline(cap.iso_curve_u(0.0).unwrap());
        let carriers: Vec<Surface> = vec![
            Surface::Offset(Box::new(ocad_brep::OffsetSurface {
                basis: Surface::Extrusion(
                    ocad_brep::ExtrusionSurface::try_new(iso_v0, dir).unwrap(),
                ),
                distance: -1.0,
            })),
            Surface::Offset(Box::new(ocad_brep::OffsetSurface {
                basis: Surface::Extrusion(
                    ocad_brep::ExtrusionSurface::try_new(iso_u0, dir).unwrap(),
                ),
                distance: 1.0,
            })),
            Surface::Offset(Box::new(ocad_brep::OffsetSurface {
                basis: Surface::Spline(cap.clone()),
                distance: 1.0,
            })),
        ];
        let source = cap.point(0.0, 0.0).unwrap();
        let carrier_refs: Vec<&Surface> = carriers.iter().collect();

        // Proposals: extended image + |d|·n push (the same shape
        // resolve_offset_corner generates).
        let mut proposals = Vec::new();
        for (index, carrier) in carrier_refs.iter().enumerate() {
            let Some(uvs) = carrier_uvs_at(std::slice::from_ref(carrier), source) else {
                panic!("uv fail for carrier {index}");
            };
            let Some(&(u, v)) = uvs.first() else {
                panic!("empty uvs for carrier {index}");
            };
            let Ok((point, du, dv)) = carrier.point_and_derivatives_extended(u, v) else {
                panic!("extended eval fail for carrier {index}");
            };
            let Some(normal) = du.cross(&dv).try_normalize(1.0e-12) else {
                panic!("normal fail for carrier {index}");
            };
            let d: f64 = [-1.0, 1.0, 1.0][index];
            proposals.push(point);
            proposals.push(Point3::from(point.coords + normal * d.abs()));
        }

        // Trial 1 (own-proposal uvs): x = proposals[1], uv_i from
        // proposals[2i+1] projected onto carrier i.
        let mut uvs = Vec::with_capacity(3);
        for index in 0..3 {
            let Some(pair) = carrier_uvs_at(
                std::slice::from_ref(&carrier_refs[index]),
                proposals[2 * index + 1],
            ) else {
                panic!("own uv fail for carrier {index}");
            };
            uvs.extend(pair);
        }
        let result = solve_mitre_point(&carrier_refs, proposals[1], &uvs, None, 1.0e-7);
        assert!(
            result.is_some(),
            "corner Newton must converge from own-proposal seeds"
        );
    }
}
