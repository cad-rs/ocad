//! Healing chain: defect analysis (H-01), sewing (H-02), tolerance repair
//! (H-03), structured reports (H-08) and post-repair validation (H-10).
//!
//! The first slice works on [`ocad_brep::Body`] values: analysis reports
//! free/non-manifold edges, edge orientation pairing, endpoint gaps, short
//! edges, small faces, coincident vertices and inverted solids; sewing
//! clusters vertices and coincident edges within a tolerance, builds the
//! connected shells and wraps closed shells into solids; tolerance repair
//! recomputes edge, face and shell tolerances from the measured endpoint,
//! boundary and pcurve deviations. Repairs never mutate their input.
//!
//! See docs/requirements.md 4.3 for the full healing catalogue; deeper
//! repairs (small-face merging, trimming rebuilds, gap fitting, feature
//! removal) build on this slice.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::Point3;
use ocad_brep::{Body, Curve3, Surface};
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, FaceId, FaceUse, Loop, Sense, ShellId, SolidId, VertexId};

/// Thresholds and tolerances for healing passes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HealingOptions {
    /// Working geometric tolerances (linear in model units, angular in radians).
    pub tolerances: Tolerances,
    /// Distance within which sewing welds vertices and merges coincident edges.
    pub sew_tolerance: f64,
    /// Edges shorter than this are reported as short edges.
    pub short_edge_length: f64,
    /// Faces smaller than this area are reported as small faces.
    pub small_face_area: f64,
    /// Largest tolerance a repair may assign before refusing with an error.
    pub max_tolerance: f64,
}

impl HealingOptions {
    /// Builds options from tolerances with scale-appropriate defaults.
    pub fn new(tolerances: Tolerances) -> Self {
        Self {
            tolerances,
            sew_tolerance: tolerances.linear,
            short_edge_length: 1e-6,
            small_face_area: 1e-12,
            max_tolerance: 1e-2,
        }
    }
}

/// A diagnostic finding on one body.
#[derive(Debug, Clone, PartialEq)]
pub enum Defect {
    /// Edge used by at most one face use (or unused).
    FreeEdge {
        /// The edge.
        edge: EdgeId,
        /// Number of face uses found.
        uses: usize,
    },
    /// Edge used more than twice.
    NonManifoldEdge {
        /// The edge.
        edge: EdgeId,
        /// Number of face uses found.
        uses: usize,
    },
    /// Two edge uses do not run in opposite directions.
    UnmatchedEdgeOrientation {
        /// The edge.
        edge: EdgeId,
    },
    /// An edge curve endpoint misses its topological vertex beyond tolerance.
    EdgeGap {
        /// The edge.
        edge: EdgeId,
        /// Measured largest endpoint gap.
        gap: f64,
    },
    /// A face boundary curve misses the face surface beyond tolerance.
    FaceBoundaryGap {
        /// The face.
        face: FaceId,
        /// Measured largest boundary deviation.
        gap: f64,
    },
    /// Edge shorter than the configured short-edge limit.
    ShortEdge {
        /// The edge.
        edge: EdgeId,
        /// Sampled polyline length.
        length: f64,
    },
    /// Face area below the configured small-face limit.
    SmallFace {
        /// The face.
        face: FaceId,
        /// Measured area.
        area: f64,
    },
    /// Two distinct vertices coincide within tolerance.
    CoincidentVertices {
        /// First vertex (lower index).
        first: VertexId,
        /// Second vertex (higher index).
        second: VertexId,
        /// Point distance.
        distance: f64,
    },
    /// Solid with non-positive exact volume.
    InvertedSolid {
        /// The solid.
        solid: SolidId,
        /// Signed volume.
        volume: f64,
    },
}

impl Defect {
    /// Whether the defect breaks B-rep validity (quality warnings such as
    /// short edges and small faces are not validity failures).
    pub fn is_validity_failure(&self) -> bool {
        !matches!(self, Self::ShortEdge { .. } | Self::SmallFace { .. })
    }
}

/// Result of an analysis pass.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HealingAnalysis {
    /// Findings in deterministic traversal order.
    pub defects: Vec<Defect>,
}

impl HealingAnalysis {
    /// Whether no validity failure was found.
    pub fn is_valid(&self) -> bool {
        !self.defects.iter().any(Defect::is_validity_failure)
    }
}

/// One repair action recorded in a report.
#[derive(Debug, Clone, PartialEq)]
pub enum HealAction {
    /// Edge, face and shell tolerances were recomputed.
    TolerancesRecomputed {
        /// Number of edges processed.
        edges: usize,
        /// Number of faces processed.
        faces: usize,
        /// Number of shells processed.
        shells: usize,
        /// Largest deviation covered by the new tolerances.
        max_deviation: f64,
    },
    /// Bodies were sewn into shells and solids.
    Sewn {
        /// Vertices welded into clusters.
        merged_vertices: usize,
        /// Coincident edges merged.
        merged_edges: usize,
        /// Faces carried into the result.
        faces: usize,
        /// Shells created.
        shells: usize,
        /// Closed shells wrapped into solids.
        solids: usize,
        /// Pcurves dropped because their edge parameterization changed.
        dropped_pcurves: usize,
        /// Largest deviation accepted while clamping vertices.
        max_deviation: f64,
    },
}

/// Structured healing report (H-08): findings, actions, residual findings
/// and the largest geometric deviation accepted.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HealingReport {
    /// Defects found on the input.
    pub defects: Vec<Defect>,
    /// Repairs performed.
    pub actions: Vec<HealAction>,
    /// Defects remaining on the result.
    pub residual: Vec<Defect>,
    /// Largest deviation accepted or corrected.
    pub max_deviation: f64,
}

/// A body after tolerance repair plus its report.
#[derive(Debug, Clone)]
pub struct ToleranceRepair {
    /// Repaired body (input unchanged).
    pub body: Body,
    /// Findings and actions.
    pub report: HealingReport,
}

/// A body after sewing plus its report.
#[derive(Debug, Clone)]
pub struct SewResult {
    /// Sewn body (inputs unchanged).
    pub body: Body,
    /// Findings and actions.
    pub report: HealingReport,
}

/// Healing failure, all typed.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum HealError {
    /// No input bodies were supplied.
    #[error("no bodies to sew")]
    NoBodies,
    /// A healing option is not finite or positive.
    #[error("invalid healing option: {0}")]
    InvalidOption(&'static str),
    /// A required tolerance exceeds the configured healing limit.
    #[error("required tolerance {tolerance} exceeds the limit {limit}")]
    ToleranceTooLarge {
        /// Required tolerance.
        tolerance: f64,
        /// Configured upper limit.
        limit: f64,
    },
    /// A referenced entity lacks geometry.
    #[error("missing geometry during healing: {0}")]
    Missing(&'static str),
    /// Rebuilding the topology failed.
    #[error("healing rebuild failed: {0}")]
    Rebuild(&'static str),
}

fn validate_options(options: &HealingOptions) -> Result<(), HealError> {
    let t = options.tolerances;
    if !(t.linear.is_finite() && t.linear > 0.0 && t.angular.is_finite() && t.angular > 0.0) {
        return Err(HealError::InvalidOption("tolerances"));
    }
    if !(options.sew_tolerance.is_finite() && options.sew_tolerance > 0.0) {
        return Err(HealError::InvalidOption("sew_tolerance"));
    }
    if !(options.short_edge_length.is_finite() && options.short_edge_length >= 0.0) {
        return Err(HealError::InvalidOption("short_edge_length"));
    }
    if !(options.small_face_area.is_finite() && options.small_face_area >= 0.0) {
        return Err(HealError::InvalidOption("small_face_area"));
    }
    if !(options.max_tolerance.is_finite() && options.max_tolerance > 0.0) {
        return Err(HealError::InvalidOption("max_tolerance"));
    }
    Ok(())
}

fn edge_usage(body: &Body) -> BTreeMap<EdgeId, Vec<(FaceId, Sense)>> {
    let topo = body.topo();
    let mut usage: BTreeMap<EdgeId, Vec<(FaceId, Sense)>> = (0..topo.len_edges())
        .map(|index| (EdgeId(index as u32), Vec::new()))
        .collect();
    for index in 0..topo.len_faces() {
        let face = FaceId(index as u32);
        let Some(loops) = topo.face_loops(face) else {
            continue;
        };
        for lp in loops {
            for use_ in &lp.uses {
                usage.entry(use_.edge).or_default().push((face, use_.sense));
            }
        }
    }
    usage
}

fn edge_endpoint_gap(body: &Body, edge: EdgeId) -> Option<f64> {
    let geometry = body.edge(edge).ok()?;
    if geometry.degenerated {
        return Some(0.0);
    }
    let topo = body.topo();
    let start = body.point(topo.edge_start(edge)?).ok()?;
    let end = body.point(topo.edge_end(edge)?).ok()?;
    let p0 = geometry.curve.point(geometry.range.0).ok()?;
    let p1 = geometry.curve.point(geometry.range.1).ok()?;
    let forward = (p0 - start).norm().max((p1 - end).norm());
    let reversed = (p0 - end).norm().max((p1 - start).norm());
    Some(forward.min(reversed))
}

fn edge_length(geometry: &ocad_brep::EdgeGeometry) -> Option<f64> {
    if geometry.degenerated {
        return Some(0.0);
    }
    const SEGMENTS: usize = 8;
    let mut previous = geometry.curve.point(geometry.range.0).ok()?;
    let mut total = 0.0;
    for step in 1..=SEGMENTS {
        let fraction = step as f64 / SEGMENTS as f64;
        let t = geometry.range.0 + (geometry.range.1 - geometry.range.0) * fraction;
        let point = geometry.curve.point(t).ok()?;
        total += (point - previous).norm();
        previous = point;
    }
    Some(total)
}

fn boundary_points(body: &Body, face: FaceId) -> Vec<Point3<f64>> {
    let topo = body.topo();
    let mut points = Vec::new();
    let Some(loops) = topo.face_loops(face) else {
        return points;
    };
    for lp in loops {
        for use_ in &lp.uses {
            let Ok(geometry) = body.edge(use_.edge) else {
                continue;
            };
            if geometry.degenerated {
                if let Some(point) = topo
                    .edge_start(use_.edge)
                    .and_then(|vertex| body.point(vertex).ok())
                {
                    points.push(point);
                }
                continue;
            }
            const SAMPLES: usize = 4;
            for step in 0..=SAMPLES {
                let fraction = step as f64 / SAMPLES as f64;
                let t = geometry.range.0 + (geometry.range.1 - geometry.range.0) * fraction;
                if let Ok(point) = geometry.curve.point(t) {
                    points.push(point);
                }
            }
        }
    }
    points
}

fn surface_distance(surface: &Surface, point: Point3<f64>) -> Option<f64> {
    match surface {
        Surface::Plane(_)
        | Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Extrusion(_)
        | Surface::Revolution(_) => {
            let (u, v) = ocad_topoalgo::surface_to_uv(surface, point).ok()?;
            let on_surface = surface.point(u, v).ok()?;
            Some((on_surface - point).norm())
        }
        Surface::Torus(torus) => {
            let delta = point - torus.center();
            let x = delta.dot(&torus.x_dir());
            let y = delta.dot(&torus.y_dir());
            let z = delta.dot(&torus.z_dir());
            let radius = x.hypot(y);
            let u = ocad_math::deterministic::atan2(y, x);
            let v = ocad_math::deterministic::atan2(z, radius - torus.major_radius());
            let on_surface = surface.point(u, v).ok()?;
            Some((on_surface - point).norm())
        }
        Surface::Spline(_) | Surface::Offset(_) => None,
    }
}

fn face_boundary_gap(body: &Body, face: FaceId) -> Option<f64> {
    let geometry = body.face(face).ok()?;
    let points = boundary_points(body, face);
    let mut max_gap: Option<f64> = None;
    for point in points {
        if let Some(distance) = surface_distance(&geometry.surface, point) {
            if distance.is_finite() {
                max_gap = Some(max_gap.map_or(distance, |old: f64| old.max(distance)));
            }
        }
    }
    max_gap
}

fn pcurve_deviation(body: &Body, face: FaceId) -> Option<f64> {
    let geometry = body.face(face).ok()?;
    let mut max_gap: Option<f64> = None;
    for pcurve in &geometry.pcurves {
        let Ok(edge) = body.edge(pcurve.edge) else {
            continue;
        };
        if edge.degenerated {
            continue;
        }
        const SAMPLES: usize = 4;
        for step in 0..=SAMPLES {
            let fraction = step as f64 / SAMPLES as f64;
            let t = pcurve.range.0 + (pcurve.range.1 - pcurve.range.0) * fraction;
            let uv = pcurve.curve.point(t);
            let Ok(on_surface) = geometry.surface.point(uv.x, uv.y) else {
                continue;
            };
            let Ok(on_edge) = edge.curve.point(t) else {
                continue;
            };
            let gap = (on_surface - on_edge).norm();
            if gap.is_finite() {
                max_gap = Some(max_gap.map_or(gap, |old: f64| old.max(gap)));
            }
        }
    }
    max_gap
}

fn coincident_vertices(body: &Body, tolerance: f64) -> Vec<Defect> {
    if !(tolerance.is_finite() && tolerance > 0.0) {
        return Vec::new();
    }
    let mut grid: BTreeMap<(i64, i64, i64), Vec<usize>> = BTreeMap::new();
    let mut defects = Vec::new();
    for index in 0..body.topo().len_vertices() {
        let Ok(point) = body.point(VertexId(index as u32)) else {
            continue;
        };
        let cell = |value: f64| -> i64 { (value / tolerance).floor() as i64 };
        let (kx, ky, kz) = (cell(point.x), cell(point.y), cell(point.z));
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(neighbors) = grid.get(&(kx + dx, ky + dy, kz + dz)) {
                        for &other in neighbors {
                            let Ok(other_point) = body.point(VertexId(other as u32)) else {
                                continue;
                            };
                            let distance = (other_point - point).norm();
                            if distance <= tolerance {
                                defects.push(Defect::CoincidentVertices {
                                    first: VertexId(other as u32),
                                    second: VertexId(index as u32),
                                    distance,
                                });
                            }
                        }
                    }
                }
            }
        }
        grid.entry((kx, ky, kz)).or_default().push(index);
    }
    defects
}

/// Analyzes one body for topological and geometric defects (H-01).
pub fn analyze(body: &Body, options: &HealingOptions) -> HealingAnalysis {
    let topo = body.topo();
    let t = options.tolerances;
    let usage = edge_usage(body);
    let mut defects = Vec::new();
    for index in 0..topo.len_edges() {
        let edge = EdgeId(index as u32);
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            continue;
        }
        let uses = usage.get(&edge).map(Vec::as_slice).unwrap_or(&[]);
        if uses.len() <= 1 {
            defects.push(Defect::FreeEdge {
                edge,
                uses: uses.len(),
            });
        } else if uses.len() > 2 {
            defects.push(Defect::NonManifoldEdge {
                edge,
                uses: uses.len(),
            });
        } else if uses[0].1 == uses[1].1 {
            defects.push(Defect::UnmatchedEdgeOrientation { edge });
        }
        if let Some(gap) = edge_endpoint_gap(body, edge) {
            if gap > t.linear.max(geometry.tolerance) {
                defects.push(Defect::EdgeGap { edge, gap });
            }
        }
        if let Some(length) = edge_length(geometry) {
            if length <= options.short_edge_length {
                defects.push(Defect::ShortEdge { edge, length });
            }
        }
    }
    for index in 0..topo.len_faces() {
        let face = FaceId(index as u32);
        let Ok(geometry) = body.face(face) else {
            continue;
        };
        if let Some(gap) = face_boundary_gap(body, face) {
            if gap > t.linear.max(geometry.tolerance) {
                defects.push(Defect::FaceBoundaryGap { face, gap });
            }
        }
        if let Ok(area) = ocad_topoalgo::face_area(
            body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &t,
        ) {
            if area.is_finite() && area <= options.small_face_area {
                defects.push(Defect::SmallFace { face, area });
            }
        }
    }
    defects.extend(coincident_vertices(body, t.linear));
    for index in 0..topo.len_solids() {
        let solid = SolidId(index as u32);
        if let Ok(volume) = ocad_topoalgo::solid_volume(body, solid, &t) {
            if volume < 0.0 {
                defects.push(Defect::InvertedSolid { solid, volume });
            }
        }
    }
    HealingAnalysis { defects }
}

/// Validates a body (H-10): returns `Ok` when no validity failure is found.
pub fn validate(body: &Body, options: &HealingOptions) -> Result<(), HealingAnalysis> {
    let analysis = analyze(body, options);
    if analysis.is_valid() {
        Ok(())
    } else {
        Err(analysis)
    }
}

fn rebuild_body(
    body: &Body,
    edge_tolerances: &[f64],
    face_tolerances: &[f64],
    shell_tolerances: &[f64],
) -> Result<Body, HealError> {
    let topo = body.topo();
    let mut rebuilt = Body::new();
    for index in 0..topo.len_vertices() {
        let point = body
            .point(VertexId(index as u32))
            .map_err(|_| HealError::Missing("vertex point"))?;
        rebuilt.add_vertex(point);
    }
    for index in 0..topo.len_edges() {
        let edge = EdgeId(index as u32);
        let geometry = body
            .edge(edge)
            .map_err(|_| HealError::Missing("edge geometry"))?;
        let start = topo
            .edge_start(edge)
            .ok_or(HealError::Missing("edge start"))?;
        let end = topo.edge_end(edge).ok_or(HealError::Missing("edge end"))?;
        let tolerance = edge_tolerances
            .get(index)
            .copied()
            .ok_or(HealError::Rebuild("edge tolerance table"))?;
        if geometry.degenerated {
            rebuilt
                .add_degenerated_edge(start, tolerance)
                .ok_or(HealError::Rebuild("degenerated edge"))?;
        } else {
            rebuilt
                .add_edge(
                    start,
                    end,
                    geometry.curve.clone(),
                    geometry.range,
                    tolerance,
                )
                .ok_or(HealError::Rebuild("edge"))?;
        }
    }
    for index in 0..topo.len_faces() {
        let face = FaceId(index as u32);
        let geometry = body
            .face(face)
            .map_err(|_| HealError::Missing("face geometry"))?;
        let loops = topo
            .face_loops(face)
            .ok_or(HealError::Missing("face loops"))?
            .to_vec();
        let tolerance = face_tolerances
            .get(index)
            .copied()
            .ok_or(HealError::Rebuild("face tolerance table"))?;
        let new_face = rebuilt.add_face(loops, geometry.surface.clone(), geometry.sense, tolerance);
        rebuilt
            .set_face_window(new_face, geometry.window)
            .map_err(|_| HealError::Rebuild("face window"))?;
        rebuilt
            .set_face_outer(new_face, geometry.outer.clone())
            .map_err(|_| HealError::Rebuild("face outer bounds"))?;
        for pcurve in &geometry.pcurves {
            rebuilt
                .add_face_pcurve(new_face, pcurve.clone())
                .map_err(|_| HealError::Rebuild("face pcurve"))?;
        }
    }
    for index in 0..topo.len_shells() {
        let shell = ShellId(index as u32);
        let faces = topo
            .shell_faces(shell)
            .ok_or(HealError::Missing("shell faces"))?
            .to_vec();
        let tolerance = shell_tolerances
            .get(index)
            .copied()
            .ok_or(HealError::Rebuild("shell tolerance table"))?;
        rebuilt.add_shell(faces, tolerance);
    }
    for index in 0..topo.len_solids() {
        let solid = SolidId(index as u32);
        let data = body.solid(solid).map_err(|_| HealError::Missing("solid"))?;
        rebuilt
            .add_solid_with_voids(data.shell, data.voids)
            .ok_or(HealError::Rebuild("solid"))?;
    }
    rebuilt.orientation = body.orientation;
    Ok(rebuilt)
}

/// Recomputes vertex-adjacent edge tolerances, face tolerances and shell
/// tolerances from measured endpoint, boundary and pcurve deviations (H-03).
pub fn repair_tolerances(
    body: &Body,
    options: &HealingOptions,
) -> Result<ToleranceRepair, HealError> {
    validate_options(options)?;
    let t = options.tolerances;
    let topo = body.topo();
    let mut edge_tolerances = vec![t.linear; topo.len_edges()];
    let mut face_tolerances = vec![t.linear; topo.len_faces()];
    let mut shell_tolerances = vec![t.linear; topo.len_shells()];
    let mut max_deviation = 0.0f64;
    for (index, slot) in edge_tolerances.iter_mut().enumerate() {
        let edge = EdgeId(index as u32);
        let geometry = body
            .edge(edge)
            .map_err(|_| HealError::Missing("edge geometry"))?;
        let tolerance = if geometry.degenerated {
            t.linear
        } else if let Some(gap) = edge_endpoint_gap(body, edge) {
            max_deviation = max_deviation.max(gap);
            t.linear.max(gap)
        } else {
            t.linear
        };
        if tolerance > options.max_tolerance {
            return Err(HealError::ToleranceTooLarge {
                tolerance,
                limit: options.max_tolerance,
            });
        }
        *slot = tolerance;
    }
    for (index, slot) in face_tolerances.iter_mut().enumerate() {
        let face = FaceId(index as u32);
        let geometry = body
            .face(face)
            .map_err(|_| HealError::Missing("face geometry"))?;
        let mut tolerance = t.linear;
        if let Some(gap) = face_boundary_gap(body, face) {
            max_deviation = max_deviation.max(gap);
            tolerance = tolerance.max(gap);
        }
        if let Some(gap) = pcurve_deviation(body, face) {
            max_deviation = max_deviation.max(gap);
            tolerance = tolerance.max(gap);
            for pcurve in &geometry.pcurves {
                if let Ok(edge) = body.edge(pcurve.edge) {
                    if !edge.degenerated {
                        let edge_slot = pcurve.edge.0 as usize;
                        if let Some(entry) = edge_tolerances.get_mut(edge_slot) {
                            *entry = entry.max(gap).max(t.linear);
                        }
                    }
                }
            }
        }
        if tolerance > options.max_tolerance {
            return Err(HealError::ToleranceTooLarge {
                tolerance,
                limit: options.max_tolerance,
            });
        }
        *slot = tolerance;
    }
    if let Some(&tolerance) = edge_tolerances
        .iter()
        .find(|&&tolerance| tolerance > options.max_tolerance)
    {
        return Err(HealError::ToleranceTooLarge {
            tolerance,
            limit: options.max_tolerance,
        });
    }
    for (index, slot) in shell_tolerances.iter_mut().enumerate() {
        let shell = ShellId(index as u32);
        let Some(faces) = topo.shell_faces(shell) else {
            continue;
        };
        let mut tolerance = t.linear;
        for use_ in faces {
            if let Some(&face_tol) = face_tolerances.get(use_.face.0 as usize) {
                tolerance = tolerance.max(face_tol);
            }
        }
        *slot = tolerance;
    }
    let rebuilt = rebuild_body(body, &edge_tolerances, &face_tolerances, &shell_tolerances)?;
    let before = analyze(body, options);
    let after = analyze(&rebuilt, options);
    let report = HealingReport {
        defects: before.defects,
        actions: vec![HealAction::TolerancesRecomputed {
            edges: topo.len_edges(),
            faces: topo.len_faces(),
            shells: topo.len_shells(),
            max_deviation,
        }],
        residual: after.defects,
        max_deviation,
    };
    Ok(ToleranceRepair {
        body: rebuilt,
        report,
    })
}

struct Dsu {
    parent: Vec<usize>,
}

impl Dsu {
    fn new(count: usize) -> Self {
        Self {
            parent: (0..count).collect(),
        }
    }

    fn find(&mut self, mut index: usize) -> usize {
        while self.parent[index] != index {
            let parent = self.parent[index];
            self.parent[index] = self.parent[parent];
            index = self.parent[index];
        }
        index
    }

    fn union(&mut self, left: usize, right: usize) {
        let a = self.find(left);
        let b = self.find(right);
        if a != b {
            let (low, high) = if a < b { (a, b) } else { (b, a) };
            self.parent[high] = low;
        }
    }
}

struct MergedEdge {
    edge: EdgeId,
    start: VertexId,
    end: VertexId,
    curve: Curve3,
    range: (f64, f64),
}

#[derive(Clone, Copy)]
struct EdgeMap {
    edge: EdgeId,
    reversed: bool,
    copy_pcurves: bool,
}

fn ranges_close(a: (f64, f64), b: (f64, f64), linear: f64) -> bool {
    let scale =
        a.0.abs()
            .max(a.1.abs())
            .max(b.0.abs())
            .max(b.1.abs())
            .max(1.0);
    (a.0 - b.0).abs() <= linear * scale && (a.1 - b.1).abs() <= linear * scale
}

fn curve_deviation(
    source: &Curve3,
    source_range: (f64, f64),
    candidate: &Curve3,
    candidate_range: (f64, f64),
    reversed: bool,
) -> Option<f64> {
    const SAMPLES: usize = 6;
    let mut max = 0.0f64;
    for step in 0..=SAMPLES {
        let fraction = step as f64 / SAMPLES as f64;
        let ts = source_range.0 + (source_range.1 - source_range.0) * fraction;
        let tc = if reversed {
            candidate_range.1 + (candidate_range.0 - candidate_range.1) * fraction
        } else {
            candidate_range.0 + (candidate_range.1 - candidate_range.0) * fraction
        };
        let ps = source.point(ts).ok()?;
        let pc = candidate.point(tc).ok()?;
        max = max.max((ps - pc).norm());
    }
    Some(max)
}

fn weld_vertices(
    bodies: &[&Body],
    tolerance: f64,
) -> (Dsu, Vec<Vec<usize>>, Vec<Point3<f64>>, f64) {
    let mut points: Vec<Point3<f64>> = Vec::new();
    let mut vertex_indices: Vec<Vec<usize>> = Vec::with_capacity(bodies.len());
    for body in bodies {
        let mut indices = Vec::with_capacity(body.topo().len_vertices());
        for index in 0..body.topo().len_vertices() {
            let point = body
                .point(VertexId(index as u32))
                .unwrap_or(Point3::origin());
            indices.push(points.len());
            points.push(point);
        }
        vertex_indices.push(indices);
    }
    let mut dsu = Dsu::new(points.len());
    let mut grid: BTreeMap<(i64, i64, i64), Vec<usize>> = BTreeMap::new();
    let cell = |value: f64| -> i64 { (value / tolerance).floor() as i64 };
    for (index, point) in points.iter().enumerate() {
        let (kx, ky, kz) = (cell(point.x), cell(point.y), cell(point.z));
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(neighbors) = grid.get(&(kx + dx, ky + dy, kz + dz)) {
                        for &other in neighbors {
                            if (points[other] - point).norm() <= tolerance {
                                dsu.union(other, index);
                            }
                        }
                    }
                }
            }
        }
        grid.entry((kx, ky, kz)).or_default().push(index);
    }
    let mut max_deviation = 0.0f64;
    for index in 0..points.len() {
        let root = dsu.find(index);
        let distance = (points[index] - points[root]).norm();
        if distance.is_finite() {
            max_deviation = max_deviation.max(distance);
        }
    }
    (dsu, vertex_indices, points, max_deviation)
}

/// Sews bodies together within the configured tolerance (H-02): welds
/// vertices, merges coincident edges, rebuilds faces and connected shells
/// and wraps closed shells into solids.
pub fn sew(bodies: &[&Body], options: &HealingOptions) -> Result<SewResult, HealError> {
    validate_options(options)?;
    if bodies.is_empty() {
        return Err(HealError::NoBodies);
    }
    let t = options.tolerances;
    let tolerance = options.sew_tolerance;
    let (mut dsu, vertex_indices, points, mut max_deviation) = weld_vertices(bodies, tolerance);
    let mut out = Body::new();
    let mut root_to_vertex: BTreeMap<usize, VertexId> = BTreeMap::new();
    let mut source_vertex_map: Vec<Vec<VertexId>> = Vec::with_capacity(bodies.len());
    let total_vertices = points.len();
    for indices in &vertex_indices {
        let mut map = Vec::with_capacity(indices.len());
        for &index in indices {
            let root = dsu.find(index);
            let vertex = if let Some(&existing) = root_to_vertex.get(&root) {
                existing
            } else {
                let id = out.add_vertex(points[root]);
                root_to_vertex.insert(root, id);
                id
            };
            map.push(vertex);
        }
        source_vertex_map.push(map);
    }
    let merged_vertices = total_vertices.saturating_sub(root_to_vertex.len());
    let mut edge_base: Vec<usize> = Vec::with_capacity(bodies.len());
    let mut edge_maps: Vec<EdgeMap> = Vec::new();
    let mut merged_edges: Vec<MergedEdge> = Vec::new();
    let mut edge_candidates: BTreeMap<(VertexId, VertexId), Vec<usize>> = BTreeMap::new();
    let mut merged_edge_count = 0usize;
    for (body_index, body) in bodies.iter().enumerate() {
        edge_base.push(edge_maps.len());
        let topo = body.topo();
        for index in 0..topo.len_edges() {
            let edge = EdgeId(index as u32);
            let geometry = body
                .edge(edge)
                .map_err(|_| HealError::Missing("edge geometry"))?;
            let start_source = topo
                .edge_start(edge)
                .ok_or(HealError::Missing("edge start"))?;
            let end_source = topo.edge_end(edge).ok_or(HealError::Missing("edge end"))?;
            let start = source_vertex_map[body_index][start_source.0 as usize];
            let end = source_vertex_map[body_index][end_source.0 as usize];
            if geometry.degenerated {
                let id = out
                    .add_degenerated_edge(start, geometry.tolerance.max(t.linear))
                    .ok_or(HealError::Rebuild("degenerated edge"))?;
                edge_maps.push(EdgeMap {
                    edge: id,
                    reversed: false,
                    copy_pcurves: true,
                });
                continue;
            }
            let key = if start.0 <= end.0 {
                (start, end)
            } else {
                (end, start)
            };
            let mut chosen: Option<(usize, bool, f64)> = None;
            if let Some(candidates) = edge_candidates.get(&key) {
                for &candidate_index in candidates {
                    let candidate = &merged_edges[candidate_index];
                    let same_direction = candidate.start == start && candidate.end == end;
                    let reverse_direction = candidate.start == end && candidate.end == start;
                    let mut options_for_candidate = Vec::new();
                    if same_direction {
                        options_for_candidate.push(false);
                    }
                    if reverse_direction && (!same_direction || start == end) {
                        options_for_candidate.push(true);
                    }
                    for reversed in options_for_candidate {
                        if let Some(deviation) = curve_deviation(
                            &geometry.curve,
                            geometry.range,
                            &candidate.curve,
                            candidate.range,
                            reversed,
                        ) {
                            if deviation <= tolerance
                                && chosen.is_none_or(|(_, _, best)| deviation < best)
                            {
                                chosen = Some((candidate_index, reversed, deviation));
                            }
                        }
                    }
                }
            }
            if let Some((candidate_index, reversed, deviation)) = chosen {
                let candidate = &merged_edges[candidate_index];
                max_deviation = max_deviation.max(deviation);
                let copy_pcurves =
                    !reversed && ranges_close(geometry.range, candidate.range, t.linear);
                edge_maps.push(EdgeMap {
                    edge: candidate.edge,
                    reversed,
                    copy_pcurves,
                });
                merged_edge_count += 1;
                continue;
            }
            let start_point = out
                .point(start)
                .map_err(|_| HealError::Missing("sewn vertex"))?;
            let end_point = out
                .point(end)
                .map_err(|_| HealError::Missing("sewn vertex"))?;
            let p0 = geometry.curve.point(geometry.range.0).ok();
            let p1 = geometry.curve.point(geometry.range.1).ok();
            let endpoint_gap = match (p0, p1) {
                (Some(p0), Some(p1)) => {
                    let forward = (p0 - start_point).norm().max((p1 - end_point).norm());
                    let reversed = (p0 - end_point).norm().max((p1 - start_point).norm());
                    forward.min(reversed)
                }
                _ => 0.0,
            };
            max_deviation = max_deviation.max(endpoint_gap);
            let edge_tolerance = geometry.tolerance.max(t.linear).max(endpoint_gap);
            let new_edge = out
                .add_edge(
                    start,
                    end,
                    geometry.curve.clone(),
                    geometry.range,
                    edge_tolerance,
                )
                .ok_or(HealError::Rebuild("sewn edge"))?;
            let merged_index = merged_edges.len();
            merged_edges.push(MergedEdge {
                edge: new_edge,
                start,
                end,
                curve: geometry.curve.clone(),
                range: geometry.range,
            });
            edge_candidates.entry(key).or_default().push(merged_index);
            edge_maps.push(EdgeMap {
                edge: new_edge,
                reversed: false,
                copy_pcurves: true,
            });
        }
    }
    let mut new_faces = Vec::new();
    let mut face_tolerances = Vec::new();
    let mut dropped_pcurves = 0usize;
    for (body_index, body) in bodies.iter().enumerate() {
        let topo = body.topo();
        for index in 0..topo.len_faces() {
            let face = FaceId(index as u32);
            let geometry = body
                .face(face)
                .map_err(|_| HealError::Missing("face geometry"))?;
            let loops = topo
                .face_loops(face)
                .ok_or(HealError::Missing("face loops"))?;
            let mut new_loops = Vec::with_capacity(loops.len());
            for lp in loops {
                let mut uses = Vec::with_capacity(lp.uses.len());
                for use_ in &lp.uses {
                    let entry = edge_maps
                        .get(edge_base[body_index] + use_.edge.0 as usize)
                        .ok_or(HealError::Missing("sewn edge map"))?;
                    let sense = if entry.reversed {
                        use_.sense.flipped()
                    } else {
                        use_.sense
                    };
                    uses.push(ocad_topo::EdgeUse {
                        edge: entry.edge,
                        sense,
                    });
                }
                new_loops.push(Loop { uses });
            }
            let face_tolerance = geometry.tolerance.max(t.linear);
            let new_face = out.add_face(
                new_loops,
                geometry.surface.clone(),
                geometry.sense,
                face_tolerance,
            );
            out.set_face_window(new_face, geometry.window)
                .map_err(|_| HealError::Rebuild("sewn face window"))?;
            out.set_face_outer(new_face, geometry.outer.clone())
                .map_err(|_| HealError::Rebuild("sewn face outer bounds"))?;
            for pcurve in &geometry.pcurves {
                let Some(entry) = edge_maps.get(edge_base[body_index] + pcurve.edge.0 as usize)
                else {
                    dropped_pcurves += 1;
                    continue;
                };
                if entry.copy_pcurves {
                    let mut cloned = pcurve.clone();
                    cloned.edge = entry.edge;
                    out.add_face_pcurve(new_face, cloned)
                        .map_err(|_| HealError::Rebuild("sewn face pcurve"))?;
                } else {
                    dropped_pcurves += 1;
                }
            }
            new_faces.push(new_face);
            face_tolerances.push(face_tolerance);
        }
    }
    // Adjacency over shared non-degenerate edges.
    let mut face_dsu = Dsu::new(new_faces.len());
    let mut edge_uses: BTreeMap<EdgeId, Vec<(usize, Sense)>> = BTreeMap::new();
    for (face_index, &face) in new_faces.iter().enumerate() {
        let Some(loops) = out.topo().face_loops(face) else {
            continue;
        };
        for lp in loops {
            for use_ in &lp.uses {
                let degenerate = out
                    .edge(use_.edge)
                    .map(|geometry| geometry.degenerated)
                    .unwrap_or(false);
                if !degenerate {
                    edge_uses
                        .entry(use_.edge)
                        .or_default()
                        .push((face_index, use_.sense));
                }
            }
        }
    }
    for uses in edge_uses.values() {
        if let Some(&(first, _)) = uses.first() {
            for &(other, _) in uses.iter().skip(1) {
                face_dsu.union(first, other);
            }
        }
    }
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for face_index in 0..new_faces.len() {
        let root = face_dsu.find(face_index);
        groups.entry(root).or_default().push(face_index);
    }
    let mut components: Vec<Vec<usize>> = groups.into_values().collect();
    components.sort_by_key(|component| component.first().copied().unwrap_or(usize::MAX));
    let mut shells_created = 0usize;
    let mut solids_created = 0usize;
    for component in components {
        let faces: Vec<FaceUse> = component
            .iter()
            .map(|&index| FaceUse {
                face: new_faces[index],
                sense: Sense::Forward,
            })
            .collect();
        let shell_tolerance = component
            .iter()
            .filter_map(|&index| face_tolerances.get(index).copied())
            .fold(t.linear, f64::max);
        let shell = out.add_shell(faces, shell_tolerance);
        shells_created += 1;
        let component_faces: BTreeSet<usize> = component.iter().copied().collect();
        let component_edges: BTreeSet<EdgeId> = edge_uses
            .iter()
            .filter(|(_, uses)| {
                uses.iter()
                    .any(|(face_index, _)| component_faces.contains(face_index))
            })
            .map(|(edge, _)| *edge)
            .collect();
        let closed = !component_edges.is_empty()
            && component_edges.iter().all(|edge| {
                edge_uses
                    .get(edge)
                    .is_some_and(|uses| uses.len() == 2 && uses[0].1 != uses[1].1)
            });
        if closed && out.add_solid(shell).is_some() {
            solids_created += 1;
        }
    }
    let mut defects = Vec::new();
    for body in bodies {
        defects.extend(analyze(body, options).defects);
    }
    let residual = analyze(&out, options).defects;
    let report = HealingReport {
        defects,
        actions: vec![HealAction::Sewn {
            merged_vertices,
            merged_edges: merged_edge_count,
            faces: new_faces.len(),
            shells: shells_created,
            solids: solids_created,
            dropped_pcurves,
            max_deviation,
        }],
        residual,
        max_deviation,
    };
    Ok(SewResult { body: out, report })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use nalgebra::Vector3;
    use ocad_brep::Curve3;
    use ocad_geom::{Line3, Plane};
    use ocad_topo::EdgeUse;

    fn quad_sheet(
        corners: [Point3<f64>; 4],
        plane_shift: Vector3<f64>,
        jitter: Option<(usize, Vector3<f64>)>,
    ) -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let mut vertices = Vec::with_capacity(4);
        for (index, corner) in corners.iter().enumerate() {
            let point = match jitter {
                Some((at, delta)) if at == index => *corner + delta,
                _ => *corner,
            };
            vertices.push(body.add_vertex(point));
        }
        let mut uses = Vec::with_capacity(4);
        for index in 0..4 {
            let from = corners[index];
            let to = corners[(index + 1) % 4];
            let delta = to - from;
            let length = delta.norm();
            let line = Line3::try_new(from, delta / length).unwrap();
            let edge = body
                .add_edge(
                    vertices[index],
                    vertices[(index + 1) % 4],
                    Curve3::Line(line),
                    (0.0, length),
                    t.linear,
                )
                .unwrap();
            uses.push(EdgeUse {
                edge,
                sense: Sense::Forward,
            });
        }
        let u = (corners[1] - corners[0]).normalize();
        let v = (corners[3] - corners[0]).normalize();
        let plane = Plane::try_new(corners[0] + plane_shift, u, v).unwrap();
        let face = body.add_face(vec![Loop { uses }], Surface::Plane(plane), true, t.linear);
        body.add_shell(
            vec![FaceUse {
                face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        body
    }

    fn unit_square() -> [Point3<f64>; 4] {
        [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ]
    }

    fn cube_faces() -> Vec<[Point3<f64>; 4]> {
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        vec![
            // z = 0, outward -z
            [p(0., 0., 0.), p(0., 2., 0.), p(2., 2., 0.), p(2., 0., 0.)],
            // z = 2, outward +z
            [p(0., 0., 2.), p(2., 0., 2.), p(2., 2., 2.), p(0., 2., 2.)],
            // y = 0, outward -y
            [p(0., 0., 0.), p(2., 0., 0.), p(2., 0., 2.), p(0., 0., 2.)],
            // y = 2, outward +y
            [p(0., 2., 0.), p(0., 2., 2.), p(2., 2., 2.), p(2., 2., 0.)],
            // x = 0, outward -x
            [p(0., 0., 0.), p(0., 0., 2.), p(0., 2., 2.), p(0., 2., 0.)],
            // x = 2, outward +x
            [p(2., 0., 0.), p(2., 2., 0.), p(2., 2., 2.), p(2., 0., 2.)],
        ]
    }

    #[test]
    fn analysis_reports_free_edges_gaps_and_quality_limits() {
        let options = HealingOptions::new(Tolerances::spike());
        let clean = quad_sheet(unit_square(), Vector3::zeros(), None);
        let analysis = analyze(&clean, &options);
        let free = analysis
            .defects
            .iter()
            .filter(|defect| matches!(defect, Defect::FreeEdge { .. }))
            .count();
        assert_eq!(free, 4);
        assert!(!analysis.is_valid());
        assert!(validate(&clean, &options).is_err());

        let jittered = quad_sheet(
            unit_square(),
            Vector3::zeros(),
            Some((1, Vector3::new(0.0, 0.0, 5.0e-4))),
        );
        let analysis = analyze(&jittered, &options);
        let gaps: Vec<f64> = analysis
            .defects
            .iter()
            .filter_map(|defect| match defect {
                Defect::EdgeGap { gap, .. } => Some(*gap),
                _ => None,
            })
            .collect();
        assert_eq!(gaps.len(), 2);
        assert!(gaps.iter().all(|&gap| (gap - 5.0e-4).abs() < 1e-9));

        let shifted = quad_sheet(unit_square(), Vector3::new(0.0, 0.0, 2.0e-3), None);
        let analysis = analyze(&shifted, &options);
        assert!(analysis.defects.iter().any(|defect| matches!(
            defect,
            Defect::FaceBoundaryGap { gap, .. } if (*gap - 2.0e-3).abs() < 1e-9
        )));

        let tiny = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0e-8, 0.0, 0.0),
            Point3::new(1.0e-8, 1.0e-8, 0.0),
            Point3::new(0.0, 1.0e-8, 0.0),
        ];
        let small = quad_sheet(tiny, Vector3::zeros(), None);
        let analysis = analyze(&small, &options);
        assert!(
            analysis
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::ShortEdge { .. }))
        );
        assert!(
            analysis
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::SmallFace { .. }))
        );
    }

    #[test]
    fn repair_tolerances_covers_measured_deviations() {
        let options = HealingOptions::new(Tolerances::spike());
        let body = quad_sheet(
            unit_square(),
            Vector3::new(0.0, 0.0, 2.0e-3),
            Some((1, Vector3::new(0.0, 0.0, 5.0e-4))),
        );
        let before = analyze(&body, &options);
        assert!(
            before
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::EdgeGap { .. }))
        );
        assert!(
            before
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::FaceBoundaryGap { .. }))
        );
        let repair = repair_tolerances(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_vertices(), 4);
        assert_eq!(repair.body.topo().len_edges(), 4);
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert!(repair.body.face(FaceId(0)).unwrap().tolerance >= 2.0e-3);
        for index in 0..repair.body.topo().len_edges() {
            assert!(
                repair.body.edge(EdgeId(index as u32)).unwrap().tolerance
                    >= Tolerances::spike().linear
            );
        }
        let after = analyze(&repair.body, &options);
        assert!(
            !after
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::EdgeGap { .. }))
        );
        assert!(
            !after
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::FaceBoundaryGap { .. }))
        );
        assert!(repair.report.max_deviation >= 2.0e-3);

        let strict = HealingOptions {
            max_tolerance: 1.0e-4,
            ..options
        };
        assert!(matches!(
            repair_tolerances(&body, &strict),
            Err(HealError::ToleranceTooLarge { .. })
        ));
    }

    #[test]
    fn sewing_six_faces_builds_a_closed_solid() {
        let faces = cube_faces();
        let bodies: Vec<Body> = faces
            .into_iter()
            .map(|corners| quad_sheet(corners, Vector3::zeros(), None))
            .collect();
        let refs: Vec<&Body> = bodies.iter().collect();
        let options = HealingOptions::new(Tolerances::spike());
        let sewn = sew(&refs, &options).unwrap();
        assert_eq!(sewn.body.topo().len_vertices(), 8);
        assert_eq!(sewn.body.topo().len_edges(), 12);
        assert_eq!(sewn.body.topo().len_faces(), 6);
        assert_eq!(sewn.body.topo().len_shells(), 1);
        assert_eq!(sewn.body.topo().len_solids(), 1);
        let volume =
            ocad_topoalgo::solid_volume(&sewn.body, SolidId(0), &Tolerances::spike()).unwrap();
        assert!((volume - 8.0).abs() < 1e-9, "volume {volume}");
        let residual = analyze(&sewn.body, &options);
        assert!(residual.is_valid(), "{:?}", residual.defects);
        assert!(validate(&sewn.body, &options).is_ok());
        assert!(sewn.report.actions.iter().any(|action| matches!(
            action,
            HealAction::Sewn {
                merged_vertices: 16,
                merged_edges: 12,
                faces: 6,
                shells: 1,
                solids: 1,
                ..
            }
        )));

        let open_refs: Vec<&Body> = bodies[..5].iter().collect();
        let open = sew(&open_refs, &options).unwrap();
        assert_eq!(open.body.topo().len_shells(), 1);
        assert_eq!(open.body.topo().len_solids(), 0);
        let residual = analyze(&open.body, &options);
        let free = residual
            .defects
            .iter()
            .filter(|defect| matches!(defect, Defect::FreeEdge { .. }))
            .count();
        assert_eq!(free, 4, "{:?}", residual.defects);
        assert!(validate(&open.body, &options).is_err());
    }

    #[test]
    fn sewing_welds_small_gaps_within_tolerance() {
        let faces = cube_faces();
        let mut bodies: Vec<Body> = faces
            .into_iter()
            .map(|corners| quad_sheet(corners, Vector3::zeros(), None))
            .collect();
        // Shift the +z face upward by 1e-4 and sew with a 1e-3 tolerance.
        let shifted = faces_shifted_top();
        bodies[1] = quad_sheet(shifted, Vector3::zeros(), None);
        let refs: Vec<&Body> = bodies.iter().collect();
        let options = HealingOptions {
            sew_tolerance: 1.0e-3,
            ..HealingOptions::new(Tolerances::spike())
        };
        let sewn = sew(&refs, &options).unwrap();
        assert_eq!(sewn.body.topo().len_vertices(), 8);
        assert_eq!(sewn.body.topo().len_solids(), 1);
        assert!(sewn.report.max_deviation > 0.0);
    }

    fn faces_shifted_top() -> [Point3<f64>; 4] {
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        [
            p(0., 0., 2.0 + 1.0e-4),
            p(2., 0., 2.0 + 1.0e-4),
            p(2., 2., 2.0 + 1.0e-4),
            p(0., 2., 2.0 + 1.0e-4),
        ]
    }
}
