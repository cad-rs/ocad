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
use ocad_geom::{AnalyticSurface, BSplineCurve, Circle3, Curve2, Line3, SurfaceMap};
use ocad_geomalgo::{OffsetAccuracy, OffsetNetError, offset_bspline};
use ocad_math::Tolerances;
use ocad_math::deterministic::{atan2, cos, sin};
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, ShellId, SolidId, VertexId};
use thiserror::Error;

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
    effective_forward: bool,
    surface_distance: f64,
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
    if !distance.is_finite() || !tolerances.linear.is_finite() || tolerances.linear <= 0.0 {
        return Err(OffsetError::InvalidInput {
            reason: "distance and tolerance must be finite and tolerance positive",
        });
    }
    if options.join != OffsetJoin::Sharp {
        return Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(faces[0]),
            kind: "round join",
        });
    }
    let mut unique = BTreeSet::new();
    let mut selected = Vec::new();
    for &face in faces {
        if unique.insert(face) {
            selected.push(face);
        }
    }
    let plans = selected
        .iter()
        .map(|&face| plan_face(body, face, distance, options, tolerances))
        .collect::<Result<Vec<_>, _>>()?;
    if plans
        .iter()
        .any(|plan| !matches!(plan.source_geometry.surface, Surface::Plane(_)))
    {
        return build_generic_sheet(body, &plans, distance, tolerances);
    }
    let incidences = collect_incidences(body, &plans)?;
    let has_sharp = has_sharp_internal_edge(body, &plans, &incidences, tolerances);
    if has_sharp {
        build_planar_sharp_sheet(body, &plans, distance, tolerances)
    } else {
        build_generic_sheet(body, &plans, distance, tolerances)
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
    let source_surface = source_geometry.surface.clone();
    match source_surface {
        Surface::Plane(plane) => plan_analytic(
            face,
            source_geometry,
            face_use_sense,
            effective_forward,
            surface_distance,
            &AnalyticSurface::Plane(plane),
            tolerances,
        ),
        Surface::Cylinder(surface) => plan_analytic(
            face,
            source_geometry,
            face_use_sense,
            effective_forward,
            surface_distance,
            &AnalyticSurface::Cylinder(surface),
            tolerances,
        ),
        Surface::Cone(surface) => plan_analytic(
            face,
            source_geometry,
            face_use_sense,
            effective_forward,
            surface_distance,
            &AnalyticSurface::Cone(surface),
            tolerances,
        ),
        Surface::Sphere(surface) => plan_analytic(
            face,
            source_geometry,
            face_use_sense,
            effective_forward,
            surface_distance,
            &AnalyticSurface::Sphere(surface),
            tolerances,
        ),
        Surface::Torus(surface) => plan_analytic(
            face,
            source_geometry,
            face_use_sense,
            effective_forward,
            surface_distance,
            &AnalyticSurface::Torus(surface),
            tolerances,
        ),
        Surface::Spline(spline) => {
            let net = offset_bspline(&spline, surface_distance, tolerances, options.certify)
                .map_err(|error| map_net_error(error, face))?;
            let tolerance = source_geometry.tolerance.max(net.bound);
            let offset_surface = Surface::Offset(Box::new(OffsetSurface {
                basis: Surface::Spline(spline),
                distance: surface_distance,
            }));
            Ok(FacePlan {
                source_face: face,
                source_geometry,
                face_use_sense,
                effective_forward,
                surface_distance,
                offset_surface,
                surface_map: SurfaceMap::Identity,
                class: SheetClass::Regular,
                tolerance,
                bound: net.bound,
                accuracy: net.accuracy,
            })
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
    effective_forward: bool,
    surface_distance: f64,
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
        effective_forward,
        surface_distance,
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
        OffsetNetError::NotCertified { reason, max_safe } => OffsetError::NotCertified {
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
        Surface::Spline(_)
        | Surface::Extrusion(_)
        | Surface::Revolution(_)
        | Surface::Offset(_) => f64::INFINITY,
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
        _ => Err(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Face(FaceId(0)),
            kind: "surface normal",
        }),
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
    distance: f64,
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
    for (vertex, face_indices) in &vertex_faces {
        let source_point = body
            .point(*vertex)
            .map_err(|_| OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(*vertex),
            })?;
        let source_tolerance = body.vertex_tolerance(*vertex).unwrap_or(tolerances.linear);
        let vertex_tolerance = source_tolerance.max(tolerances.linear);
        let mut candidate: Option<Point3<f64>> = None;
        let mut chosen: Option<Point3<f64>> = None;
        for &plan_index in face_indices {
            let point = face_offset_point(&plans[plan_index], source_point, tolerances)?;
            match candidate {
                None => {
                    candidate = Some(point);
                    chosen = Some(point);
                }
                Some(first) if (point - first).norm() <= vertex_tolerance => {}
                Some(_) => {
                    let faces = face_indices
                        .iter()
                        .map(|&index| plans[index].source_face)
                        .collect();
                    return Err(OffsetError::UnresolvedVertex {
                        vertex: *vertex,
                        faces,
                    });
                }
            }
        }
        let point = chosen.ok_or(OffsetError::MissingGeometry {
            entity: EntityRef::Vertex(*vertex),
        })?;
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
                return Err(OffsetError::UnsupportedGeometry {
                    entity: EntityRef::Edge(edge),
                    kind: "sharp edge between non-planar or non-tangent sheets",
                });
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
                displacement: if plan.effective_forward {
                    distance
                } else {
                    -distance
                },
                class: plan.class,
            },
            accuracy: plan.accuracy,
            bound: plan.bound,
            tolerance: plan.tolerance,
        });
    }

    add_output_shells(body, plans, &output_faces, tolerances, &mut builder)?;
    let result = builder.build();
    validate_sheet_result(&result, tolerances)?;
    Ok((result, records))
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
) -> Result<(), OffsetError> {
    let mut face_by_plan: BTreeMap<usize, FaceId> = BTreeMap::new();
    for &(plan_index, face) in output_faces {
        face_by_plan.insert(plan_index, face);
    }
    let mut used: BTreeSet<usize> = BTreeSet::new();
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
                if let Some(&output_face) = face_by_plan.get(&plan_index) {
                    out_uses.push(FaceUse {
                        face: output_face,
                        sense: use_.sense,
                    });
                }
            }
        }
        if !out_uses.is_empty() {
            let shell_tol = body
                .shell_tolerance(shell)
                .unwrap_or(tolerances.linear)
                .max(tolerances.linear);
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
                })?;
        }
    }
    let leftovers: Vec<FaceUse> = plans
        .iter()
        .enumerate()
        .filter(|(index, _)| !used.contains(index))
        .filter_map(|(index, plan)| {
            face_by_plan.get(&index).map(|&face| FaceUse {
                face,
                sense: plan.face_use_sense,
            })
        })
        .collect();
    if !leftovers.is_empty() {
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
            })?;
    }
    Ok(())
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
    distance: f64,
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
        let outward = body.face_outward_normal(plan.source_face, source_plane.normal());
        let offset_vector = outward * distance;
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

    // Mitre lines for sharp internal edges.
    let mut mitre_lines: BTreeMap<EdgeId, Line3> = BTreeMap::new();
    let mut tangent_edges: BTreeSet<EdgeId> = BTreeSet::new();
    for (edge, entries) in &incidences {
        let faces: BTreeSet<usize> = entries.iter().map(|entry| entry.plan_index).collect();
        if faces.len() != 2 {
            continue;
        }
        let indices: Vec<usize> = faces.into_iter().collect();
        let plan_a = &plans[indices[0]];
        let plan_b = &plans[indices[1]];
        let Some((normal_a, normal_b)) =
            face_normals_at_edge(body, plan_a, plan_b, *edge, tolerances)
        else {
            return Err(OffsetError::UnsupportedGeometry {
                entity: EntityRef::Edge(*edge),
                kind: "sharp edge classification",
            });
        };
        if normal_a.cross(&normal_b).norm() <= tolerances.angular && normal_a.dot(&normal_b) > 0.0 {
            tangent_edges.insert(*edge);
            continue;
        }
        let face_a = &planar_faces[indices[0]];
        let face_b = &planar_faces[indices[1]];
        let anchor = edge_anchor(body, *edge)?;
        let n1 = face_a.output_plane.normal();
        let n2 = face_b.output_plane.normal();
        let line = plane_intersection_line(
            face_a.output_plane.origin(),
            n1,
            face_b.output_plane.origin(),
            n2,
            anchor,
            tolerances,
        )
        .ok_or(OffsetError::UnsupportedGeometry {
            entity: EntityRef::Edge(*edge),
            kind: "parallel offset planes at sharp edge",
        })?;
        mitre_lines.insert(*edge, line);
    }

    // Carrier line of one boundary edge on one offset face.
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

    // Candidate vertices per source vertex from face-loop corners.
    let mut candidates: BTreeMap<VertexId, Vec<(usize, Point3<f64>)>> = BTreeMap::new();
    for face in &planar_faces {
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
                let point = intersect_lines_in_plane(
                    &prev_line,
                    &cur_line,
                    face.output_plane.origin(),
                    face.output_plane.normal(),
                    face_tol,
                    tolerances.angular,
                )
                .ok_or(OffsetError::UnresolvedVertex {
                    vertex,
                    faces: vec![face.source_face],
                })?;
                candidates
                    .entry(vertex)
                    .or_default()
                    .push((face.plan_index, point));
            }
        }
    }
    let mut builder = BodyBuilder::new();
    let mut new_vertices: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    for (vertex, entries) in &candidates {
        let source_tolerance = body.vertex_tolerance(*vertex).unwrap_or(tolerances.linear);
        let mut vertex_tolerance = source_tolerance.max(tolerances.linear);
        for entry in entries {
            vertex_tolerance = vertex_tolerance.max(planar_faces[entry.0].tolerance);
        }
        let reference = entries[0].1;
        let mut faces = BTreeSet::new();
        for &(plan_index, point) in entries {
            if (point - reference).norm() > vertex_tolerance {
                faces.insert(planar_faces[plan_index].source_face);
            }
        }
        if !faces.is_empty() {
            let mut all_faces: Vec<FaceId> = entries
                .iter()
                .map(|&(plan_index, _)| planar_faces[plan_index].source_face)
                .collect();
            all_faces.sort();
            all_faces.dedup();
            return Err(OffsetError::UnresolvedVertex {
                vertex: *vertex,
                faces: if all_faces.is_empty() {
                    faces.into_iter().collect()
                } else {
                    all_faces
                },
            });
        }
        let id = builder.add_vertex_with_tolerance(reference, vertex_tolerance);
        new_vertices.insert(*vertex, id);
    }

    // Output edges.
    let mut new_edges: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    let mut all_edges: BTreeSet<EdgeId> = BTreeSet::new();
    for edge in incidences.keys() {
        all_edges.insert(*edge);
    }
    for edge in all_edges {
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
        let start_id = *new_vertices
            .get(&start_vertex)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(start_vertex),
            })?;
        let end_id = *new_vertices
            .get(&end_vertex)
            .ok_or(OffsetError::MissingGeometry {
                entity: EntityRef::Vertex(end_vertex),
            })?;
        let start_point =
            builder
                .peek()
                .point(start_id)
                .map_err(|_| OffsetError::InvalidResult {
                    reason: "offset vertex missing",
                })?;
        let end_point = builder
            .peek()
            .point(end_id)
            .map_err(|_| OffsetError::InvalidResult {
                reason: "offset vertex missing",
            })?;
        let delta = end_point - start_point;
        let length = delta.norm();
        let entries = &incidences[&edge];
        let mut edge_tolerance = edge_geometry.tolerance.max(tolerances.linear);
        for entry in entries {
            edge_tolerance = edge_tolerance.max(plans[entry.plan_index].tolerance);
        }
        if length <= edge_tolerance {
            return Err(OffsetError::InvalidResult {
                reason: "offset edge collapsed",
            });
        }
        let direction = delta / length;
        let check_tolerance = edge_tolerance.max(tolerances.linear);
        let line_ok = if let Some(mitre) = mitre_lines.get(&edge) {
            point_to_line_distance(start_point, mitre) <= check_tolerance
                && point_to_line_distance(end_point, mitre) <= check_tolerance
        } else {
            let incident = &incidences[&edge];
            let face = &planar_faces[incident[0].plan_index];
            let translated = carrier_line(face, edge)?;
            point_to_line_distance(start_point, &translated) <= check_tolerance
                && point_to_line_distance(end_point, &translated) <= check_tolerance
                && (tangent_edges.contains(&edge)
                    || incidents_are_free(entries, &tangent_edges, edge))
        };
        if !line_ok {
            return Err(OffsetError::InvalidResult {
                reason: "offset edge leaves its carrier",
            });
        }
        let line =
            Line3::try_new(start_point, direction).map_err(|_| OffsetError::InvalidResult {
                reason: "offset edge line is invalid",
            })?;
        let new_edge = builder
            .add_edge(
                Curve3::Line(line),
                (0.0, length),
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
        new_edges.insert(edge, new_edge);
    }

    // Output faces with pcurves projected from the rebuilt edge lines.
    let mut records = Vec::with_capacity(plans.len());
    let mut output_faces = Vec::new();
    for face in &planar_faces {
        let plan = &plans[face.plan_index];
        let mut loops = Vec::with_capacity(face.loops.len());
        for loop_ in &face.loops {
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
                let new_edge = *new_edges
                    .get(&use_.edge)
                    .ok_or(OffsetError::MissingGeometry {
                        entity: EntityRef::Edge(use_.edge),
                    })?;
                let edge_geometry = builder
                    .peek()
                    .edge(new_edge)
                    .map_err(|_| OffsetError::InvalidResult {
                        reason: "offset edge missing",
                    })?
                    .clone();
                let image = ocad_topoalgo::project_curve(
                    &plan.offset_surface,
                    &edge_geometry.curve,
                    edge_geometry.range,
                    face_tolerances.linear,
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
        output_faces.push((face.plan_index, output_face));
        records.push(OffsetSheetRecord {
            output_face,
            source_face: face.source_face,
            role: SheetRole::OffsetFace {
                source: face.source_face,
                displacement: if plan.effective_forward {
                    distance
                } else {
                    -distance
                },
                class: plan.class,
            },
            accuracy: plan.accuracy,
            bound: plan.bound,
            tolerance: plan.tolerance,
        });
    }
    add_output_shells(body, plans, &output_faces, tolerances, &mut builder)?;
    let result = builder.build();
    validate_sheet_result(&result, tolerances)?;
    Ok((result, records))
}

fn incidents_are_free(
    entries: &[Incidence],
    tangent_edges: &BTreeSet<EdgeId>,
    edge: EdgeId,
) -> bool {
    let distinct: BTreeSet<usize> = entries.iter().map(|entry| entry.plan_index).collect();
    distinct.len() == 1 || tangent_edges.contains(&edge)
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
