//! Healing chain: defect analysis (H-01), sewing (H-02), tolerance repair
//! (H-03), small-feature removal (H-04), orientation repair (H-05), pcurve
//! rebuild (H-06), gap closing (H-07), structured reports (H-08), the
//! one-shot heal pipeline (H-09) and post-repair validation (H-10).
//!
//! All passes work on [`ocad_brep::Body`] values: analysis reports
//! free/non-manifold edges, edge orientation pairing, endpoint gaps, short
//! edges, small faces, pcurve deviations, coincident vertices and inverted
//! solids; sewing clusters vertices and coincident edges within a
//! tolerance, builds the connected shells and wraps closed shells into
//! solids; tolerance repair recomputes edge, face and shell tolerances from
//! the measured endpoint, boundary (including spline and offset carriers)
//! and pcurve deviations; orientation repair propagates consistent loop
//! winding across shared edges and turns closed shells outward;
//! small-feature removal collapses short edges, removes point-sized spot
//! faces and merges strip/sliver faces into their neighbours (the two
//! near-coincident long edges become one shared edge); gap closing moves
//! vertices onto the mean of their incident edge endpoints; pcurve rebuild
//! projects the 3D edge onto the face surface and fits a B-spline
//! co-parameterized with the edge. Repairs never mutate their input.
//!
//! See docs/requirements.md 4.3 for the full healing catalogue; deeper
//! repairs (degenerate-edge trimming, feature removal, geometry
//! normalization) build on this slice.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{DMatrix, DVector, Point3, Vector4};
use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::{BSplineCurve, Curve2};
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, ShellId, SolidId, VertexId};

mod meet;
mod recognize;
mod same_domain;
mod seams;
pub use same_domain::{SameDomainRepair, unify_planar_faces, unify_same_domain};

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
    /// A face pcurve misses its 3D edge beyond tolerance.
    PcurveDeviation {
        /// The face.
        face: FaceId,
        /// The edge the pcurve belongs to.
        edge: EdgeId,
        /// Measured largest deviation.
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
    /// A void shell reaches outside its solid's outer shell.
    VoidOutsideOuter {
        /// The solid.
        solid: SolidId,
        /// The offending void shell.
        void: ShellId,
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
    /// Faces and shells were re-oriented (H-05).
    OrientationRepaired {
        /// Faces whose loops were reversed and sense toggled.
        flipped_faces: usize,
        /// Shells re-oriented as a whole for their solid's outward side.
        flipped_shells: usize,
    },
    /// Short edges were collapsed and small faces removed (H-04).
    SmallFeaturesRemoved {
        /// Edges dropped by vertex collapse.
        collapsed_edges: usize,
        /// Faces dropped with them.
        removed_faces: usize,
        /// Vertex pairs merged.
        merged_vertices: usize,
    },
    /// Strip/sliver faces were merged into their neighbours (H-04).
    StripFacesMerged {
        /// Strip faces removed by merging.
        faces: usize,
        /// Vertex pairs merged into one vertex.
        merged_vertices: usize,
    },
    /// Face pcurves were rebuilt from their 3D edge curves (H-06).
    PcurvesRebuilt {
        /// Pcurves rebuilt or added.
        rebuilt: usize,
        /// Existing pcurves dropped because they deviated.
        dropped: usize,
        /// Largest deviation of a rebuilt pcurve from its 3D edge.
        max_deviation: f64,
    },
    /// Vertices were moved to close edge endpoint gaps (H-07).
    GapsClosed {
        /// Vertices moved.
        moved_vertices: usize,
        /// Largest vertex move.
        max_move: f64,
    },
    /// Adjacent same-domain faces were merged (H-11).
    SameDomainUnified {
        /// Faces removed by merging.
        faces_merged: usize,
        /// Shared internal edges removed with them.
        edges_removed: usize,
    },
    /// Edges meeting at a redundant valence-two vertex were merged (H-11).
    RedundantEdgesMerged {
        /// Edges removed by merging their pairs into one.
        edges_merged: usize,
        /// Vertices dissolved with them.
        vertices_removed: usize,
    },
    /// Recognizable B-spline faces and edges were converted to analytic
    /// carriers (H-11).
    AnalyticRecognized {
        /// Faces whose spline surface was replaced by an analytic one.
        surfaces: usize,
        /// Edges whose spline curve was replaced by an analytic one.
        curves: usize,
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

/// A body after orientation repair plus its report.
#[derive(Debug, Clone)]
pub struct OrientationRepair {
    /// Repaired body (input unchanged).
    pub body: Body,
    /// Findings and actions.
    pub report: HealingReport,
}

/// A body after small-feature removal plus its report.
#[derive(Debug, Clone)]
pub struct SmallRepair {
    /// Repaired body (input unchanged).
    pub body: Body,
    /// Findings and actions.
    pub report: HealingReport,
}

/// A body after pcurve rebuild plus its report.
#[derive(Debug, Clone)]
pub struct PcurveRepair {
    /// Repaired body (input unchanged).
    pub body: Body,
    /// Findings and actions.
    pub report: HealingReport,
}

/// A body after gap closing plus its report.
#[derive(Debug, Clone)]
pub struct GapRepair {
    /// Repaired body (input unchanged).
    pub body: Body,
    /// Findings and actions.
    pub report: HealingReport,
}

/// A body after the one-shot heal pipeline plus its report (H-09).
#[derive(Debug, Clone)]
pub struct HealResult {
    /// Healed body (input unchanged).
    pub body: Body,
    /// Findings and actions across every step.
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

pub(crate) fn validate_options(options: &HealingOptions) -> Result<(), HealError> {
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

/// For each face, whether every shell it bounds stays one connected set of
/// faces through the shell's two-use edges alone. OCCT's shell check splits
/// a shell at its edges of three or more faces the same way
/// (`BRepCheck_Shell::Closed`, `NbConnectedSet`) and finds it invalid only
/// when that leaves more than one set: then the multi-use edges join
/// separate pieces that belong in separate shells.
fn shells_whole_through_simple_edges(
    body: &Body,
    usage: &BTreeMap<EdgeId, Vec<(FaceId, Sense)>>,
) -> BTreeMap<FaceId, bool> {
    let topo = body.topo();
    let mut whole: BTreeMap<FaceId, bool> = BTreeMap::new();
    for index in 0..topo.len_shells() {
        let Some(uses) = topo.shell_faces(ocad_topo::ShellId(index as u32)) else {
            continue;
        };
        let faces: Vec<FaceId> = uses.iter().map(|use_| use_.face).collect();
        let slot: BTreeMap<FaceId, usize> = faces
            .iter()
            .enumerate()
            .map(|(i, &face)| (face, i))
            .collect();
        let mut parent: Vec<usize> = (0..faces.len()).collect();
        fn root(parent: &mut [usize], mut i: usize) -> usize {
            while parent[i] != i {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            i
        }
        for edge_uses in usage.values() {
            let [(a, _), (b, _)] = edge_uses[..] else {
                continue;
            };
            if let (Some(&i), Some(&j)) = (slot.get(&a), slot.get(&b)) {
                let (ri, rj) = (root(&mut parent, i), root(&mut parent, j));
                parent[ri] = rj;
            }
        }
        let first = (!faces.is_empty()).then(|| root(&mut parent, 0));
        let connected = (0..faces.len()).all(|i| Some(root(&mut parent, i)) == first);
        for &face in &faces {
            let entry = whole.entry(face).or_insert(true);
            *entry &= connected;
        }
    }
    whole
}

/// Whether an edge of three or more face uses is where a solid touches
/// itself: as many uses run along the edge as against it (each pair of
/// faces meeting there closes as a two-use edge would), and every shell
/// its faces bound is whole without it (see
/// [`shells_whole_through_simple_edges`]). The protocol's solid sets touch
/// themselves along curves this way, four faces meeting at the edge.
fn touching_edge(uses: &[(FaceId, Sense)], whole: &BTreeMap<FaceId, bool>) -> bool {
    let forward = uses.iter().filter(|(_, sense)| sense.is_forward()).count();
    uses.len().is_multiple_of(2)
        && 2 * forward == uses.len()
        && uses
            .iter()
            .all(|(face, _)| whole.get(face).copied().unwrap_or(false))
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
        Surface::Spline(_) | Surface::Offset(_) => {
            let (_, on_surface) = closest_on_surface(surface, point)?;
            Some((on_surface - point).norm())
        }
    }
}

/// Closest point on a spline or offset carrier: a coarse parameter grid
/// finds the basin, Gauss-Newton with backtracking refines it. The
/// analytic `surface_to_uv` table has no inverse for these carriers.
fn closest_on_surface(surface: &Surface, point: Point3<f64>) -> Option<((f64, f64), Point3<f64>)> {
    match surface {
        Surface::Spline(spline) => {
            let ((u0, u1), (v0, v1)) = spline.domain();
            project_on_grid(surface, point, (u0, u1), (v0, v1))
        }
        Surface::Offset(offset) => match &offset.basis {
            Surface::Spline(basis) => {
                let ((u0, u1), (v0, v1)) = basis.domain();
                project_on_grid(surface, point, (u0, u1), (v0, v1))
            }
            // The analytic normal field is shared with the offset, so the
            // basis foot carries the closest offset point.
            _ => {
                let (u, v) = ocad_topoalgo::surface_to_uv(&offset.basis, point).ok()?;
                let on_surface = surface.point(u, v).ok()?;
                Some(((u, v), on_surface))
            }
        },
        _ => None,
    }
}

fn project_on_grid(
    surface: &Surface,
    point: Point3<f64>,
    domain_u: (f64, f64),
    domain_v: (f64, f64),
) -> Option<((f64, f64), Point3<f64>)> {
    if !(domain_u.0.is_finite()
        && domain_u.1.is_finite()
        && domain_v.0.is_finite()
        && domain_v.1.is_finite())
    {
        return None;
    }
    const GRID: usize = 8;
    let sample = |u: f64, v: f64| -> Option<f64> {
        let q = surface.point(u, v).ok()?;
        let d = (q - point).norm_squared();
        d.is_finite().then_some(d)
    };
    let near = match surface {
        Surface::Spline(spline) => spline.samples_near(&point),
        _ => None,
    };
    let even = near.is_none();
    let mut nodes = near.unwrap_or_default();
    for iu in (0..=GRID).filter(|_| even) {
        let u = domain_u.0 + (domain_u.1 - domain_u.0) * iu as f64 / GRID as f64;
        for iv in 0..=GRID {
            let v = domain_v.0 + (domain_v.1 - domain_v.0) * iv as f64 / GRID as f64;
            if let Some(d) = sample(u, v) {
                nodes.push((u, v, d));
            }
        }
    }
    // A carrier closed on itself has the nearest node twice, on either side
    // of its seam, and only one of them has the point's basin beside it.
    let nearest = nodes
        .iter()
        .map(|node| node.2)
        .fold(f64::INFINITY, f64::min);
    let off = |foot: &((f64, f64), Point3<f64>)| (foot.1 - point).norm();
    let nearer = |a: &_, b: &_| off(a).total_cmp(&off(b));
    let reached = nodes
        .iter()
        .filter(|node| node.2 <= nearest * (1.0 + 1.0e-9))
        .filter_map(|&node| descend(surface, point, domain_u, domain_v, node))
        .min_by(nearer);
    if reached.as_ref().is_some_and(|foot| off(foot) <= 1.0e-9) {
        return reached;
    }
    // In a sharp corner the nearest node may be on the wrong one of two borders.
    let along = |on: &dyn Fn(&(f64, f64, f64)) -> bool| {
        let nodes = nodes.iter().copied().filter(|node| on(node));
        let node = nodes.min_by(|a, b| a.2.total_cmp(&b.2))?;
        descend(surface, point, domain_u, domain_v, node)
    };
    let others = [
        along(&|node| node.0 == domain_u.0),
        along(&|node| node.0 == domain_u.1),
        along(&|node| node.1 == domain_v.0),
        along(&|node| node.1 == domain_v.1),
    ];
    reached
        .into_iter()
        .chain(others.into_iter().flatten())
        .min_by(nearer)
}

/// Gauss-Newton with backtracking on the squared distance, from a parameter
/// pair and its squared distance.
fn descend(
    surface: &Surface,
    point: Point3<f64>,
    domain_u: (f64, f64),
    domain_v: (f64, f64),
    from: (f64, f64, f64),
) -> Option<((f64, f64), Point3<f64>)> {
    let (mut u, mut v, mut current) = from;
    for _ in 0..64 {
        let q = surface.point(u, v).ok()?;
        let (du, dv) = surface.derivatives(u, v).ok()?;
        let r = q - point;
        let a = du.dot(&du);
        let b = du.dot(&dv);
        let c = dv.dot(&dv);
        let gu = du.dot(&r);
        let gv = dv.dot(&r);
        let det = a * c - b * b;
        // At a border the point lies past, only the way along it is left.
        let held = |x: f64, slope: f64, (low, high): (f64, f64)| {
            (x <= low && slope > 0.0) || (x >= high && slope < 0.0)
        };
        let held = (held(u, gu, domain_u), held(v, gv, domain_v));
        let alone = |slope: f64, square: f64| -slope / square.max(1e-30);
        let (step_u, step_v) = if held != (false, false) {
            (
                if held.0 { 0.0 } else { alone(gu, a) },
                if held.1 { 0.0 } else { alone(gv, c) },
            )
        } else if det.abs() > 1e-18 * (a * c).max(1e-30) {
            ((-gu * c + gv * b) / det, (-gv * a + gu * b) / det)
        } else {
            let scale = a.max(c).max(1e-30);
            (-gu / scale, -gv / scale)
        };
        // Backtracking line search on the squared distance.
        let mut alpha = 1.0;
        let mut accepted = None;
        for _ in 0..12 {
            let next_u = (u + alpha * step_u).clamp(domain_u.0, domain_u.1);
            let next_v = (v + alpha * step_v).clamp(domain_v.0, domain_v.1);
            if let Ok(q) = surface.point(next_u, next_v) {
                let d = (q - point).norm_squared();
                if d < current {
                    accepted = Some((next_u, next_v, d));
                    break;
                }
            }
            alpha *= 0.5;
        }
        let Some((next_u, next_v, next_d)) = accepted else {
            break;
        };
        let moved = (next_u - u).abs() + (next_v - v).abs();
        u = next_u;
        v = next_v;
        current = next_d;
        if moved < 1e-13 || current <= 1e-30 {
            break;
        }
    }
    let on_surface = surface.point(u, v).ok()?;
    Some(((u, v), on_surface))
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

/// Largest deviation of one pcurve from its 3D edge, sampled over the edge
/// range at the edge parameters the tessellator consumes.
fn pcurve_edge_deviation(
    edge: &ocad_brep::EdgeGeometry,
    surface: &Surface,
    pcurve: &ocad_brep::Pcurve,
) -> f64 {
    const SAMPLES: usize = 8;
    let (t0, t1) = edge.range;
    let (lo, hi) = (
        pcurve.range.0.min(pcurve.range.1),
        pcurve.range.0.max(pcurve.range.1),
    );
    let mut worst = 0.0f64;
    for step in 0..=SAMPLES {
        let fraction = step as f64 / SAMPLES as f64;
        let t = t0 + (t1 - t0) * fraction;
        let Ok(on_edge) = edge.curve.point(t) else {
            return f64::INFINITY;
        };
        let tt = if hi > lo { t.clamp(lo, hi) } else { t };
        let uv = pcurve.curve.point(tt);
        let Some(on_surface) = surface_point_near(surface, uv.x, uv.y) else {
            return f64::INFINITY;
        };
        let gap = (on_surface - on_edge).norm();
        if !gap.is_finite() {
            return f64::INFINITY;
        }
        worst = worst.max(gap);
    }
    worst
}

/// The solids each vertex of `body` belongs to.
fn solids_at_vertices(body: &Body) -> Vec<BTreeSet<SolidId>> {
    let topo = body.topo();
    let mut at = vec![BTreeSet::new(); topo.len_vertices()];
    for solid in (0..topo.len_solids() as u32).map(SolidId) {
        for face in body.solid_all_faces(solid).unwrap_or_default() {
            for use_ in topo
                .face_loops(face.face)
                .unwrap_or(&[])
                .iter()
                .flat_map(|l| &l.uses)
            {
                let ends = [topo.edge_start(use_.edge), topo.edge_end(use_.edge)];
                for vertex in ends.into_iter().flatten() {
                    at[vertex.0 as usize].insert(solid);
                }
            }
        }
    }
    at
}

/// Distinct vertices at one place. Solids that share neither merely touch
/// there, which is no defect of either.
fn coincident_vertices(body: &Body, tolerance: f64) -> Vec<Defect> {
    if !(tolerance.is_finite() && tolerance > 0.0) {
        return Vec::new();
    }
    let solids = solids_at_vertices(body);
    let touching = |a: usize, b: usize| {
        !solids[a].is_empty() && !solids[b].is_empty() && solids[a].is_disjoint(&solids[b])
    };
    let mut zero_edge_pairs: BTreeSet<(u32, u32)> = BTreeSet::new();
    for index in 0..body.topo().len_edges() {
        let edge = EdgeId(index as u32);
        let (Some(start), Some(end)) = (body.topo().edge_start(edge), body.topo().edge_end(edge))
        else {
            continue;
        };
        if start == end {
            continue;
        }
        if let (Ok(a), Ok(b)) = (body.point(start), body.point(end))
            && (a - b).norm() <= tolerance
        {
            let pair = if start.0 < end.0 {
                (start.0, end.0)
            } else {
                (end.0, start.0)
            };
            zero_edge_pairs.insert(pair);
        }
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
                            let pair = if (other as u32) < (index as u32) {
                                (other as u32, index as u32)
                            } else {
                                (index as u32, other as u32)
                            };
                            if distance <= tolerance
                                && !zero_edge_pairs.contains(&pair)
                                && !touching(other, index)
                            {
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
    let whole = shells_whole_through_simple_edges(body, &usage);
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
            if !touching_edge(uses, &whole) {
                defects.push(Defect::NonManifoldEdge {
                    edge,
                    uses: uses.len(),
                });
            }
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
        for pcurve in &geometry.pcurves {
            let Ok(edge) = body.edge(pcurve.edge) else {
                continue;
            };
            if edge.degenerated {
                continue;
            }
            let gap = pcurve_edge_deviation(edge, &geometry.surface, pcurve);
            if gap > t.linear.max(geometry.tolerance) {
                defects.push(Defect::PcurveDeviation {
                    face,
                    edge: pcurve.edge,
                    gap,
                });
            }
        }
    }
    defects.extend(coincident_vertices(body, t.linear));
    for index in 0..topo.len_solids() {
        let solid = SolidId(index as u32);
        if let Ok(volume) = ocad_topoalgo::solid_volume(body, solid, &t) {
            if volume <= 0.0 {
                defects.push(Defect::InvertedSolid { solid, volume });
            }
        }
        let Ok(data) = body.solid(solid) else {
            continue;
        };
        let Some((outer_min, outer_max)) = shell_bounds(body, data.shell, true) else {
            continue;
        };
        let tol = t.linear.max(1.0e-12);
        for void in data.voids {
            let Some((void_min, void_max)) = shell_bounds(body, void, false) else {
                continue;
            };
            if (0..3).any(|k| void_min[k] < outer_min[k] - tol || void_max[k] > outer_max[k] + tol)
            {
                defects.push(Defect::VoidOutsideOuter { solid, void });
            }
        }
    }
    HealingAnalysis { defects }
}

/// Bounding box of every edge a shell's face loops reach: lines by their
/// ends, circle and ellipse arcs by their ends and the turning points they
/// pass, other curves by samples along them. A curved shell's vertices
/// alone (a cylinder's sit on its seam) bound only a sliver of it.
/// With `bulges`, the whole of a ball, ring or spline a face lies on counts
/// too: such a face stands out past its edges.
fn shell_bounds(body: &Body, shell: ShellId, bulges: bool) -> Option<([f64; 3], [f64; 3])> {
    let faces = body.topo().shell_faces(shell)?;
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    let mut any = false;
    let mut seen = BTreeSet::new();
    let mut add = |point: Point3<f64>| {
        any = true;
        for k in 0..3 {
            min[k] = min[k].min(point[k]);
            max[k] = max[k].max(point[k]);
        }
    };
    for use_ in faces {
        match body.face(use_.face).ok().map(|g| &g.surface) {
            Some(Surface::Sphere(ball)) if bulges => {
                let reach = nalgebra::Vector3::repeat(ball.radius());
                add(ball.center() - reach);
                add(ball.center() + reach);
            }
            Some(Surface::Torus(ring)) if bulges => {
                let reach = nalgebra::Vector3::repeat(ring.major_radius() + ring.minor_radius());
                add(ring.center() - reach);
                add(ring.center() + reach);
            }
            Some(Surface::Spline(spline)) if bulges => {
                spline
                    .controls()
                    .iter()
                    .for_each(|c| add(Point3::new(c.x, c.y, c.z)));
            }
            _ => {}
        }
        let loops = body.topo().face_loops(use_.face)?;
        for loop_ in loops {
            for edge in &loop_.uses {
                if !seen.insert(edge.edge) {
                    continue;
                }
                for vertex in [
                    body.topo().edge_start(edge.edge),
                    body.topo().edge_end(edge.edge),
                ]
                .into_iter()
                .flatten()
                {
                    if let Ok(point) = body.point(vertex) {
                        add(point);
                    }
                }
                let Ok(geometry) = body.edge(edge.edge) else {
                    continue;
                };
                if geometry.degenerated {
                    continue;
                }
                for point in edge_extremes(&geometry.curve, geometry.range) {
                    add(point);
                }
            }
        }
    }
    any.then_some((min, max))
}

/// The points of a curve over `range` that reach its bounding box beyond
/// its ends.
fn edge_extremes(curve: &Curve3, range: (f64, f64)) -> Vec<Point3<f64>> {
    let (lo, hi) = (range.0.min(range.1), range.0.max(range.1));
    // `center + a cos t · x + b sin t · y` turns along each axis where
    // `t` is the phase of `(a x_k, b y_k)`, or half a turn on.
    let conic = |center: Point3<f64>,
                 x: nalgebra::Vector3<f64>,
                 y: nalgebra::Vector3<f64>,
                 a: f64,
                 b: f64| {
        let mut points = Vec::new();
        for k in 0..3 {
            let phase = ocad_math::deterministic::atan2(b * y[k], a * x[k]);
            for base in [phase, phase + std::f64::consts::PI] {
                let turn = std::f64::consts::TAU;
                let t = base + turn * ((lo - base) / turn).ceil();
                if t <= hi {
                    let (c, s) = (
                        ocad_math::deterministic::cos(t),
                        ocad_math::deterministic::sin(t),
                    );
                    points.push(center + x * (a * c) + y * (b * s));
                }
            }
        }
        points
    };
    match curve {
        Curve3::Line(_) => Vec::new(),
        Curve3::Circle(circle) => conic(
            circle.center(),
            circle.x_dir(),
            circle.y_dir(),
            circle.radius(),
            circle.radius(),
        ),
        Curve3::Ellipse(ellipse) => conic(
            ellipse.center(),
            ellipse.x_dir(),
            ellipse.y_dir(),
            ellipse.major_radius(),
            ellipse.minor_radius(),
        ),
        _ => {
            const SAMPLES: usize = 16;
            (1..SAMPLES)
                .filter_map(|k| curve.point(lo + (hi - lo) * k as f64 / SAMPLES as f64).ok())
                .collect()
        }
    }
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
    flips: &[bool],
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
        let flipped = flips.get(index).copied().unwrap_or(false);
        let (loops, sense) = if flipped {
            (
                loops
                    .into_iter()
                    .map(|lp| Loop {
                        uses: lp
                            .uses
                            .into_iter()
                            .rev()
                            .map(|use_| EdgeUse {
                                edge: use_.edge,
                                sense: use_.sense.flipped(),
                            })
                            .collect(),
                    })
                    .collect(),
                !geometry.sense,
            )
        } else {
            (loops, geometry.sense)
        };
        let new_face = rebuilt.add_face(loops, geometry.surface.clone(), sense, tolerance);
        rebuilt
            .set_face_window(new_face, geometry.window)
            .map_err(|_| HealError::Rebuild("face window"))?;
        rebuilt
            .set_face_outer(new_face, geometry.outer.clone())
            .map_err(|_| HealError::Rebuild("face outer bounds"))?;
        for pcurve in &geometry.pcurves {
            let mut pcurve = pcurve.clone();
            if flipped {
                pcurve.sense = pcurve.sense.map(|sense| sense.flipped());
            }
            rebuilt
                .add_face_pcurve(new_face, pcurve)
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
    let rebuilt = rebuild_body(
        body,
        &edge_tolerances,
        &face_tolerances,
        &shell_tolerances,
        &[],
    )?;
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

/// Signed volume contribution of one shell when the listed faces are flipped.
fn shell_volume(body: &Body, faces: &[FaceUse], flips: &[bool], t: &Tolerances) -> Option<f64> {
    let mut total = 0.0f64;
    for use_ in faces {
        let value = ocad_topoalgo::face_volume(
            body,
            &FaceUse {
                face: use_.face,
                sense: Sense::Forward,
            },
            t,
        )
        .ok()?;
        if !value.is_finite() {
            return None;
        }
        let flipped = flips.get(use_.face.0 as usize).copied().unwrap_or(false);
        total += if flipped { -value } else { value };
    }
    Some(total)
}

/// Repairs face and shell orientation (H-05): faces sharing an edge must
/// traverse it in opposite directions, and closed shells must face outwards
/// (outer shells) or inwards (void shells). The input is never mutated.
pub fn repair_orientation(
    body: &Body,
    options: &HealingOptions,
) -> Result<OrientationRepair, HealError> {
    validate_options(options)?;
    let t = options.tolerances;
    let topo = body.topo();
    let defects = analyze(body, options).defects;
    let mut flips = vec![false; topo.len_faces()];
    // Face adjacency over manifold edges: `same` means both uses run the
    // same way, so exactly one of the two faces must flip.
    let mut edge_uses: BTreeMap<EdgeId, Vec<(usize, Sense)>> = BTreeMap::new();
    for face_index in 0..topo.len_faces() {
        let face = FaceId(face_index as u32);
        let Some(loops) = topo.face_loops(face) else {
            continue;
        };
        for lp in loops {
            for use_ in &lp.uses {
                edge_uses
                    .entry(use_.edge)
                    .or_default()
                    .push((face_index, use_.sense));
            }
        }
    }
    let mut adjacency: Vec<Vec<(usize, bool)>> = vec![Vec::new(); topo.len_faces()];
    for uses in edge_uses.values() {
        if uses.len() != 2 {
            continue;
        }
        let (a, sense_a) = uses[0];
        let (b, sense_b) = uses[1];
        if a == b {
            continue;
        }
        let same = sense_a == sense_b;
        adjacency[a].push((b, same));
        adjacency[b].push((a, same));
    }
    let mut visited = vec![false; topo.len_faces()];
    for seed in 0..topo.len_faces() {
        if visited[seed] {
            continue;
        }
        visited[seed] = true;
        let mut queue = vec![seed];
        while let Some(current) = queue.pop() {
            for &(next, same) in &adjacency[current] {
                if visited[next] {
                    continue;
                }
                visited[next] = true;
                flips[next] = flips[current] ^ same;
                queue.push(next);
            }
        }
    }
    // Closed shells: the outer shell must contribute positive volume and a
    // void shell negative; flip the whole shell when the seeded component
    // landed the other way.
    let mut roles: BTreeMap<ShellId, bool> = BTreeMap::new();
    for solid_index in 0..topo.len_solids() {
        let solid = SolidId(solid_index as u32);
        let Ok(data) = body.solid(solid) else {
            continue;
        };
        roles.entry(data.shell).or_insert(true);
        for &void in &data.voids {
            roles.entry(void).or_insert(false);
        }
    }
    let mut flipped_shells = 0usize;
    for (shell, want_positive) in roles {
        let Some(faces) = topo.shell_faces(shell) else {
            continue;
        };
        let Some(volume) = shell_volume(body, faces, &flips, &t) else {
            continue;
        };
        if (volume > 0.0) != want_positive {
            for use_ in faces {
                flips[use_.face.0 as usize] ^= true;
            }
            flipped_shells += 1;
        }
    }
    let flipped_faces = flips.iter().filter(|&&flip| flip).count();
    let edge_tolerances: Vec<f64> = (0..topo.len_edges())
        .map(|index| {
            body.edge(EdgeId(index as u32))
                .map(|geometry| geometry.tolerance)
                .unwrap_or(t.linear)
        })
        .collect();
    let face_tolerances: Vec<f64> = (0..topo.len_faces())
        .map(|index| {
            body.face(FaceId(index as u32))
                .map(|geometry| geometry.tolerance)
                .unwrap_or(t.linear)
        })
        .collect();
    let shell_tolerances: Vec<f64> = (0..topo.len_shells())
        .map(|index| {
            body.shell_tolerance(ShellId(index as u32))
                .unwrap_or(t.linear)
        })
        .collect();
    let rebuilt = rebuild_body(
        body,
        &edge_tolerances,
        &face_tolerances,
        &shell_tolerances,
        &flips,
    )?;
    let residual = analyze(&rebuilt, options).defects;
    let actions = if flipped_faces > 0 {
        vec![HealAction::OrientationRepaired {
            flipped_faces,
            flipped_shells,
        }]
    } else {
        Vec::new()
    };
    Ok(OrientationRepair {
        body: rebuilt,
        report: HealingReport {
            defects,
            actions,
            residual,
            max_deviation: 0.0,
        },
    })
}

/// Removes small features (H-04): collapses edges shorter than
/// `short_edge_length` by merging their endpoint vertices, drops the
/// collapsed edges from every loop, and drops faces whose boundary emptied
/// with them. The input is never mutated.
pub fn remove_small_features(
    body: &Body,
    options: &HealingOptions,
) -> Result<SmallRepair, HealError> {
    validate_options(options)?;
    let t = options.tolerances;
    let topo = body.topo();
    let defects = analyze(body, options).defects;
    let mut dropped_edge = vec![false; topo.len_edges()];
    let mut dsu = Dsu::new(topo.len_vertices());
    let mut merged_vertices = 0usize;
    let mut max_deviation = 0.0f64;
    for (index, dropped) in dropped_edge.iter_mut().enumerate() {
        let edge = EdgeId(index as u32);
        let geometry = body
            .edge(edge)
            .map_err(|_| HealError::Missing("edge geometry"))?;
        if geometry.degenerated {
            continue;
        }
        let Some(length) = edge_length(geometry) else {
            continue;
        };
        if length > options.short_edge_length {
            continue;
        }
        let start = topo
            .edge_start(edge)
            .ok_or(HealError::Missing("edge start"))?;
        let end = topo.edge_end(edge).ok_or(HealError::Missing("edge end"))?;
        let p_start = body
            .point(start)
            .map_err(|_| HealError::Missing("vertex point"))?;
        let p_end = body
            .point(end)
            .map_err(|_| HealError::Missing("vertex point"))?;
        let gap = (p_start - p_end).norm();
        if gap > options.max_tolerance {
            continue;
        }
        if dsu.find(start.0 as usize) != dsu.find(end.0 as usize) {
            dsu.union(start.0 as usize, end.0 as usize);
            merged_vertices += 1;
        }
        *dropped = true;
        max_deviation = max_deviation.max(gap);
    }
    if !dropped_edge.iter().any(|&dropped| dropped) {
        let reduced = reduce_small_faces(body, options)?;
        let mut actions = Vec::new();
        if reduced.spot_faces > 0 {
            actions.push(HealAction::SmallFeaturesRemoved {
                collapsed_edges: reduced.spot_edges,
                removed_faces: reduced.spot_faces,
                merged_vertices: reduced.spot_vertices,
            });
        }
        if reduced.strip_faces > 0 {
            actions.push(HealAction::StripFacesMerged {
                faces: reduced.strip_faces,
                merged_vertices: reduced.strip_vertices,
            });
        }
        let residual = analyze(&reduced.body, options).defects;
        return Ok(SmallRepair {
            body: reduced.body,
            report: HealingReport {
                defects,
                actions,
                residual,
                max_deviation: reduced.max_deviation,
            },
        });
    }
    let mut out = Body::new();
    let mut vertex_map = vec![VertexId(0); topo.len_vertices()];
    let mut root_vertices: BTreeMap<usize, VertexId> = BTreeMap::new();
    for (index, slot) in vertex_map.iter_mut().enumerate() {
        let root = dsu.find(index);
        let mapped = if let Some(&existing) = root_vertices.get(&root) {
            existing
        } else {
            let point = body
                .point(VertexId(root as u32))
                .map_err(|_| HealError::Missing("vertex point"))?;
            let id = out.add_vertex(point);
            root_vertices.insert(root, id);
            id
        };
        *slot = mapped;
    }
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; topo.len_edges()];
    for (index, &dropped) in dropped_edge.iter().enumerate() {
        if dropped {
            continue;
        }
        let edge = EdgeId(index as u32);
        let geometry = body
            .edge(edge)
            .map_err(|_| HealError::Missing("edge geometry"))?;
        let start_old = topo
            .edge_start(edge)
            .ok_or(HealError::Missing("edge start"))?;
        let end_old = topo.edge_end(edge).ok_or(HealError::Missing("edge end"))?;
        let start = vertex_map[start_old.0 as usize];
        let end = vertex_map[end_old.0 as usize];
        if geometry.degenerated {
            let id = out
                .add_degenerated_edge(start, geometry.tolerance)
                .ok_or(HealError::Rebuild("degenerated edge"))?;
            edge_map[index] = Some(id);
            continue;
        }
        let p0 = geometry.curve.point(geometry.range.0).ok();
        let p1 = geometry.curve.point(geometry.range.1).ok();
        let q0 = out
            .point(start)
            .map_err(|_| HealError::Missing("vertex point"))?;
        let q1 = out
            .point(end)
            .map_err(|_| HealError::Missing("vertex point"))?;
        let gap = match (p0, p1) {
            (Some(p0), Some(p1)) => (p0 - q0)
                .norm()
                .max((p1 - q1).norm())
                .min((p0 - q1).norm().max((p1 - q0).norm())),
            _ => 0.0,
        };
        if gap > options.max_tolerance {
            return Err(HealError::ToleranceTooLarge {
                tolerance: gap,
                limit: options.max_tolerance,
            });
        }
        max_deviation = max_deviation.max(gap);
        let id = out
            .add_edge(
                start,
                end,
                geometry.curve.clone(),
                geometry.range,
                geometry.tolerance.max(gap).max(t.linear),
            )
            .ok_or(HealError::Rebuild("edge"))?;
        edge_map[index] = Some(id);
    }
    let mut face_map: Vec<Option<FaceId>> = vec![None; topo.len_faces()];
    let mut removed_faces = 0usize;
    for (index, face_slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(index as u32);
        let geometry = body
            .face(face)
            .map_err(|_| HealError::Missing("face geometry"))?;
        let source_loops = topo
            .face_loops(face)
            .ok_or(HealError::Missing("face loops"))?;
        let mut loops = Vec::with_capacity(source_loops.len());
        let mut outer = Vec::with_capacity(source_loops.len());
        for (loop_index, lp) in source_loops.iter().enumerate() {
            let mut uses = Vec::with_capacity(lp.uses.len());
            for use_ in &lp.uses {
                if let Some(new_edge) = edge_map.get(use_.edge.0 as usize).copied().flatten() {
                    uses.push(EdgeUse {
                        edge: new_edge,
                        sense: use_.sense,
                    });
                }
            }
            if !uses.is_empty() {
                loops.push(Loop { uses });
                outer.push(
                    geometry
                        .outer
                        .get(loop_index)
                        .copied()
                        .unwrap_or(loop_index == 0),
                );
            }
        }
        if loops.is_empty() {
            removed_faces += 1;
            continue;
        }
        let new_face = out.add_face(
            loops,
            geometry.surface.clone(),
            geometry.sense,
            geometry.tolerance,
        );
        out.set_face_window(new_face, geometry.window)
            .map_err(|_| HealError::Rebuild("face window"))?;
        out.set_face_outer(new_face, outer)
            .map_err(|_| HealError::Rebuild("face outer bounds"))?;
        for pcurve in &geometry.pcurves {
            if let Some(new_edge) = edge_map.get(pcurve.edge.0 as usize).copied().flatten() {
                let mut mapped = pcurve.clone();
                mapped.edge = new_edge;
                out.add_face_pcurve(new_face, mapped)
                    .map_err(|_| HealError::Rebuild("face pcurve"))?;
            }
        }
        *face_slot = Some(new_face);
    }
    for index in 0..topo.len_shells() {
        let shell = ShellId(index as u32);
        let faces = topo
            .shell_faces(shell)
            .ok_or(HealError::Missing("shell faces"))?;
        let mut mapped = Vec::new();
        for use_ in faces {
            if let Some(new_face) = face_map.get(use_.face.0 as usize).copied().flatten() {
                mapped.push(FaceUse {
                    face: new_face,
                    sense: use_.sense,
                });
            }
        }
        let tolerance = body.shell_tolerance(shell).unwrap_or(t.linear);
        out.add_shell(mapped, tolerance);
    }
    for index in 0..topo.len_solids() {
        let solid = SolidId(index as u32);
        let data = body.solid(solid).map_err(|_| HealError::Missing("solid"))?;
        out.add_solid_with_voids(data.shell, data.voids)
            .ok_or(HealError::Rebuild("solid"))?;
    }
    out.orientation = body.orientation;
    let reduced = reduce_small_faces(&out, options)?;
    max_deviation = max_deviation.max(reduced.max_deviation);
    let collapsed_edges =
        dropped_edge.iter().filter(|&&dropped| dropped).count() + reduced.spot_edges;
    let residual = analyze(&reduced.body, options).defects;
    let mut actions = vec![HealAction::SmallFeaturesRemoved {
        collapsed_edges,
        removed_faces: removed_faces + reduced.spot_faces,
        merged_vertices: merged_vertices + reduced.spot_vertices,
    }];
    if reduced.strip_faces > 0 {
        actions.push(HealAction::StripFacesMerged {
            faces: reduced.strip_faces,
            merged_vertices: reduced.strip_vertices,
        });
    }
    Ok(SmallRepair {
        body: reduced.body,
        report: HealingReport {
            defects,
            actions,
            residual,
            max_deviation,
        },
    })
}

struct SmallFaceReduction {
    body: Body,
    spot_faces: usize,
    spot_edges: usize,
    spot_vertices: usize,
    strip_faces: usize,
    strip_vertices: usize,
    max_deviation: f64,
}

fn spot_plans(body: &Body, options: &HealingOptions) -> Vec<FaceId> {
    let topo = body.topo();
    let t = options.tolerances;
    let mut plans = Vec::new();
    for face_index in 0..topo.len_faces() {
        let face = FaceId(face_index as u32);
        let Some(loops) = topo.face_loops(face) else {
            continue;
        };
        let face_tolerance = t.linear.max(
            body.face(face)
                .map(|geometry| geometry.tolerance)
                .unwrap_or(0.0),
        );
        let mut vertices: Vec<VertexId> = Vec::new();
        let mut edges: Vec<EdgeId> = Vec::new();
        for lp in loops {
            for use_ in &lp.uses {
                for vertex in [topo.edge_start(use_.edge), topo.edge_end(use_.edge)]
                    .into_iter()
                    .flatten()
                {
                    if !vertices.contains(&vertex) {
                        vertices.push(vertex);
                    }
                }
                if !edges.contains(&use_.edge) {
                    edges.push(use_.edge);
                }
            }
        }
        if vertices.is_empty() {
            continue;
        }
        let Ok(points): Result<Vec<Point3<f64>>, _> =
            vertices.iter().map(|vertex| body.point(*vertex)).collect()
        else {
            continue;
        };
        let mut lo = points[0];
        let mut hi = points[0];
        for point in &points {
            lo = lo.inf(point);
            hi = hi.sup(point);
        }
        let extent = (hi - lo).max();
        if extent > face_tolerance {
            continue;
        }
        let mut spot = true;
        for &edge in &edges {
            let Ok(geometry) = body.edge(edge) else {
                spot = false;
                break;
            };
            if geometry.degenerated {
                continue;
            }
            let (r0, r1) = geometry.range;
            let (Ok(p0), Ok(p1), Ok(mid)) = (
                geometry.curve.point(r0),
                geometry.curve.point(r1),
                geometry.curve.point(0.5 * (r0 + r1)),
            ) else {
                spot = false;
                break;
            };
            let tolerance = face_tolerance.max(geometry.tolerance);
            if (mid - p0).norm() > tolerance || (mid - p1).norm() > tolerance {
                spot = false;
                break;
            }
        }
        if spot {
            plans.push(face);
        }
    }
    plans
}

/// Removes one spot (degenerate point-sized) face: merges all its vertices
/// into one vertex at their mean and drops the face with its edges.
fn remove_spot_face(
    body: &Body,
    face: FaceId,
    options: &HealingOptions,
) -> Option<(Body, usize, usize, usize)> {
    let topo = body.topo();
    let t = options.tolerances;
    let loops = topo.face_loops(face)?;
    let mut vertices: Vec<VertexId> = Vec::new();
    let mut face_edges: Vec<EdgeId> = Vec::new();
    for lp in loops {
        for use_ in &lp.uses {
            for vertex in [topo.edge_start(use_.edge), topo.edge_end(use_.edge)]
                .into_iter()
                .flatten()
            {
                if !vertices.contains(&vertex) {
                    vertices.push(vertex);
                }
            }
            if !face_edges.contains(&use_.edge) {
                face_edges.push(use_.edge);
            }
        }
    }
    if vertices.is_empty() {
        return None;
    }
    for face_index in 0..topo.len_faces() {
        let other = FaceId(face_index as u32);
        if other == face {
            continue;
        }
        let other_loops = topo.face_loops(other)?;
        for lp in other_loops {
            for use_ in &lp.uses {
                if face_edges.contains(&use_.edge) {
                    return None;
                }
            }
        }
    }
    let points: Vec<Point3<f64>> = vertices
        .iter()
        .map(|vertex| body.point(*vertex).ok())
        .collect::<Option<_>>()?;
    let mut sum = nalgebra::Vector3::zeros();
    for point in &points {
        sum += point.coords;
    }
    let mean = Point3::from(sum / points.len() as f64);
    let face_tolerance = t.linear.max(
        body.face(face)
            .map(|geometry| geometry.tolerance)
            .unwrap_or(0.0),
    );
    let max_deviation = points
        .iter()
        .map(|point| (*point - mean).norm())
        .fold(0.0f64, f64::max);
    if max_deviation > face_tolerance {
        return None;
    }
    let mut dsu = Dsu::new(topo.len_vertices());
    let mut merged_vertices = 0usize;
    let first = vertices[0].0 as usize;
    for vertex in vertices.iter().skip(1) {
        let index = vertex.0 as usize;
        if dsu.find(first) != dsu.find(index) {
            dsu.union(first, index);
            merged_vertices += 1;
        }
    }
    let mut kept_faces: Vec<(FaceId, Vec<Loop>)> = Vec::new();
    for face_index in 0..topo.len_faces() {
        let other = FaceId(face_index as u32);
        if other == face {
            continue;
        }
        kept_faces.push((other, topo.face_loops(other)?.to_vec()));
    }
    let mut referenced: BTreeSet<EdgeId> = BTreeSet::new();
    for (_, loops) in &kept_faces {
        for lp in loops {
            for use_ in &lp.uses {
                referenced.insert(use_.edge);
            }
        }
    }
    let mut used_vertices: BTreeSet<VertexId> = BTreeSet::new();
    for edge in &referenced {
        if let Some(start) = topo.edge_start(*edge) {
            used_vertices.insert(start);
        }
        if let Some(end) = topo.edge_end(*edge) {
            used_vertices.insert(end);
        }
    }
    let mut sums: BTreeMap<usize, (nalgebra::Vector3<f64>, usize)> = BTreeMap::new();
    for index in 0..topo.len_vertices() {
        let root = dsu.find(index);
        let point = body.point(VertexId(index as u32)).ok()?;
        let entry = sums.entry(root).or_insert((nalgebra::Vector3::zeros(), 0));
        entry.0 += point.coords;
        entry.1 += 1;
    }
    let spot_root = dsu.find(first);
    let mut out = Body::new();
    let mut cluster_vertex: BTreeMap<usize, VertexId> = BTreeMap::new();
    for index in 0..topo.len_vertices() {
        let vertex = VertexId(index as u32);
        if !used_vertices.contains(&vertex) {
            continue;
        }
        let root = dsu.find(index);
        if cluster_vertex.contains_key(&root) {
            continue;
        }
        let point = if root == spot_root {
            mean
        } else {
            let (sum, count) = sums.get(&root)?;
            Point3::from(*sum / *count as f64)
        };
        cluster_vertex.insert(root, out.add_vertex(point));
    }
    let mut vertex_map = vec![None; topo.len_vertices()];
    for (index, slot) in vertex_map.iter_mut().enumerate() {
        let root = dsu.find(index);
        *slot = cluster_vertex.get(&root).copied();
    }
    let mut edge_map: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    for edge in &referenced {
        let geometry = body.edge(*edge).ok()?;
        let start_old = topo.edge_start(*edge)?;
        let end_old = topo.edge_end(*edge)?;
        let start = vertex_map[start_old.0 as usize]?;
        let end = vertex_map[end_old.0 as usize]?;
        if geometry.degenerated {
            let id = out.add_degenerated_edge(start, geometry.tolerance)?;
            edge_map.insert(*edge, id);
        } else {
            let p0 = geometry.curve.point(geometry.range.0).ok();
            let p1 = geometry.curve.point(geometry.range.1).ok();
            let q0 = out.point(start).ok()?;
            let q1 = out.point(end).ok()?;
            let gap = match (p0, p1) {
                (Some(p0), Some(p1)) => (p0 - q0)
                    .norm()
                    .max((p1 - q1).norm())
                    .min((p0 - q1).norm().max((p1 - q0).norm())),
                _ => 0.0,
            };
            if gap > options.max_tolerance {
                return None;
            }
            let id = out.add_edge(
                start,
                end,
                geometry.curve.clone(),
                geometry.range,
                geometry.tolerance.max(gap),
            )?;
            edge_map.insert(*edge, id);
        }
    }
    let mut face_map: Vec<Option<FaceId>> = vec![None; topo.len_faces()];
    for (old_face, loops) in &kept_faces {
        let geometry = body.face(*old_face).ok()?;
        let mut mapped_loops = Vec::with_capacity(loops.len());
        for lp in loops {
            let mut uses = Vec::with_capacity(lp.uses.len());
            for use_ in &lp.uses {
                uses.push(EdgeUse {
                    edge: *edge_map.get(&use_.edge)?,
                    sense: use_.sense,
                });
            }
            mapped_loops.push(Loop { uses });
        }
        let new_face = out.add_face(
            mapped_loops,
            geometry.surface.clone(),
            geometry.sense,
            geometry.tolerance,
        );
        out.set_face_window(new_face, geometry.window).ok()?;
        out.set_face_outer(new_face, geometry.outer.clone()).ok()?;
        for pcurve in &geometry.pcurves {
            if let Some(&new_edge) = edge_map.get(&pcurve.edge) {
                let mut mapped = pcurve.clone();
                mapped.edge = new_edge;
                out.add_face_pcurve(new_face, mapped).ok()?;
            }
        }
        face_map[old_face.0 as usize] = Some(new_face);
    }
    for index in 0..topo.len_shells() {
        let shell = ShellId(index as u32);
        let faces = topo.shell_faces(shell)?;
        let mut mapped = Vec::new();
        for use_ in faces {
            if let Some(new_face) = face_map[use_.face.0 as usize] {
                mapped.push(FaceUse {
                    face: new_face,
                    sense: use_.sense,
                });
            }
        }
        let shell_tolerance = body.shell_tolerance(shell).unwrap_or(t.linear);
        out.add_shell(mapped, shell_tolerance);
    }
    for index in 0..topo.len_solids() {
        let solid = SolidId(index as u32);
        let data = body.solid(solid).ok()?;
        out.add_solid_with_voids(data.shell, data.voids)?;
    }
    out.orientation = body.orientation;
    let dropped_edges = face_edges
        .iter()
        .filter(|edge| !referenced.contains(edge))
        .count();
    Some((out, 1, dropped_edges, merged_vertices))
}

fn reduce_small_faces(
    body: &Body,
    options: &HealingOptions,
) -> Result<SmallFaceReduction, HealError> {
    let mut current = body.clone();
    let mut spot_faces = 0usize;
    let mut spot_edges = 0usize;
    let mut spot_vertices = 0usize;
    for _ in 0..64 {
        let plans = spot_plans(&current, options);
        let mut progressed = false;
        for face in plans {
            if let Some((next, faces, edges, vertices)) = remove_spot_face(&current, face, options)
            {
                current = next;
                spot_faces += faces;
                spot_edges += edges;
                spot_vertices += vertices;
                progressed = true;
                break;
            }
        }
        if !progressed {
            break;
        }
    }
    let (after_strip, strip_faces, strip_vertices, max_deviation) =
        merge_strip_faces(&current, options)?;
    Ok(SmallFaceReduction {
        body: after_strip,
        spot_faces,
        spot_edges,
        spot_vertices,
        strip_faces,
        strip_vertices,
        max_deviation,
    })
}

/// Closest point of a 3D curve over a parameter range: a uniform sweep
/// picks the basin and a ternary search refines it.
fn closest_param_on_curve3(
    curve: &Curve3,
    domain: (f64, f64),
    point: Point3<f64>,
) -> Option<(f64, f64)> {
    let (lo, hi) = domain;
    if !(lo.is_finite() && hi.is_finite()) || hi <= lo {
        return None;
    }
    const SAMPLES: usize = 32;
    let mut best_t = lo;
    let mut best_d = f64::INFINITY;
    for step in 0..=SAMPLES {
        let t = lo + (hi - lo) * step as f64 / SAMPLES as f64;
        let p = curve.point(t).ok()?;
        let d = (p - point).norm_squared();
        if d < best_d {
            best_d = d;
            best_t = t;
        }
    }
    let pitch = (hi - lo) / SAMPLES as f64;
    let mut a = (best_t - pitch).max(lo);
    let mut b = (best_t + pitch).min(hi);
    for _ in 0..60 {
        let m1 = a + (b - a) / 3.0;
        let m2 = b - (b - a) / 3.0;
        let d1 = (curve.point(m1).ok()? - point).norm_squared();
        let d2 = (curve.point(m2).ok()? - point).norm_squared();
        if d1 <= d2 {
            b = m2;
        } else {
            a = m1;
        }
    }
    let t = 0.5 * (a + b);
    let p = curve.point(t).ok()?;
    Some((t, (p - point).norm()))
}

/// Whether every sampled point of `from` projects onto `to` within
/// tolerance (the strip check: the two long edges are near-coincident).
fn curves_cover_along(
    from: &ocad_brep::EdgeGeometry,
    to: &ocad_brep::EdgeGeometry,
    tolerance: f64,
) -> bool {
    const SAMPLES: usize = 10;
    let (f0, f1) = from.range;
    let (t0, t1) = to.range;
    if !(f0.is_finite() && f1.is_finite() && t0.is_finite() && t1.is_finite())
        || f1 <= f0
        || t1 <= t0
    {
        return false;
    }
    for step in 0..=SAMPLES {
        let fraction = step as f64 / SAMPLES as f64;
        let parameter = f0 + (f1 - f0) * fraction;
        let Ok(point) = from.curve.point(parameter) else {
            return false;
        };
        let Some((_, distance)) = closest_param_on_curve3(&to.curve, (t0, t1), point) else {
            return false;
        };
        if distance > tolerance {
            return false;
        }
    }
    true
}

struct StripPlan {
    face: FaceId,
    first: EdgeId,
    second: EdgeId,
    straight: bool,
}

fn strip_plans(body: &Body, options: &HealingOptions) -> Vec<StripPlan> {
    let topo = body.topo();
    let t = options.tolerances;
    let mut plans = Vec::new();
    for face_index in 0..topo.len_faces() {
        let face = FaceId(face_index as u32);
        let Some(loops) = topo.face_loops(face) else {
            continue;
        };
        let mut counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
        let mut order: Vec<EdgeId> = Vec::new();
        for lp in loops {
            for use_ in &lp.uses {
                if !counts.contains_key(&use_.edge) {
                    order.push(use_.edge);
                }
                *counts.entry(use_.edge).or_insert(0) += 1;
            }
        }
        let mut long_edges = Vec::new();
        for edge in order {
            if counts.get(&edge).copied().unwrap_or(0) != 1 {
                continue;
            }
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            if geometry.degenerated {
                continue;
            }
            let (t0, t1) = geometry.range;
            let (Ok(p0), Ok(p1), Ok(mid)) = (
                geometry.curve.point(t0),
                geometry.curve.point(t1),
                geometry.curve.point(0.5 * (t0 + t1)),
            ) else {
                continue;
            };
            let tolerance = t.linear.max(geometry.tolerance);
            if (mid - p0).norm() <= tolerance && (mid - p1).norm() <= tolerance {
                continue;
            }
            long_edges.push(edge);
        }
        if long_edges.len() != 2 {
            continue;
        }
        let (first, second) = (long_edges[0], long_edges[1]);
        let (Ok(g1), Ok(g2)) = (body.edge(first), body.edge(second)) else {
            continue;
        };
        let tolerance = t.linear.max(g1.tolerance).max(g2.tolerance);
        if !curves_cover_along(g1, g2, tolerance) || !curves_cover_along(g2, g1, tolerance) {
            continue;
        }
        let (Some(s1), Some(e1), Some(s2), Some(e2)) = (
            topo.edge_start(first),
            topo.edge_end(first),
            topo.edge_start(second),
            topo.edge_end(second),
        ) else {
            continue;
        };
        let (Ok(ps1), Ok(pe1), Ok(ps2), Ok(pe2)) = (
            body.point(s1),
            body.point(e1),
            body.point(s2),
            body.point(e2),
        ) else {
            continue;
        };
        let straight_dev = (ps1 - ps2).norm().max((pe1 - pe2).norm());
        let crossed_dev = (ps1 - pe2).norm().max((pe1 - ps2).norm());
        let (straight, dev) = if straight_dev <= crossed_dev {
            (true, straight_dev)
        } else {
            (false, crossed_dev)
        };
        if dev > tolerance {
            continue;
        }
        plans.push(StripPlan {
            face,
            first,
            second,
            straight,
        });
    }
    plans
}

/// Merges one strip/sliver face into its neighbours: the two long edges are
/// replaced by one shared edge carrying the first edge's curve, their paired
/// endpoint vertices are merged, and the strip face (with any unreferenced
/// short edges) is dropped. Returns `None` when the merge would be unsafe.
fn merge_strip_face(
    body: &Body,
    plan: &StripPlan,
    options: &HealingOptions,
) -> Option<(Body, f64, usize)> {
    let topo = body.topo();
    let t = options.tolerances;
    let first = body.edge(plan.first).ok()?;
    let second = body.edge(plan.second).ok()?;
    let tolerance = t.linear.max(first.tolerance).max(second.tolerance);
    let s1 = topo.edge_start(plan.first)?;
    let e1 = topo.edge_end(plan.first)?;
    let s2 = topo.edge_start(plan.second)?;
    let e2 = topo.edge_end(plan.second)?;
    let (pair_a, pair_b) = if plan.straight {
        ((s1, s2), (e1, e2))
    } else {
        ((s1, e2), (e1, s2))
    };
    for face_index in 0..topo.len_faces() {
        if face_index as u32 == plan.face.0 {
            continue;
        }
        let Some(loops) = topo.face_loops(FaceId(face_index as u32)) else {
            continue;
        };
        let mut has_first = false;
        let mut has_second = false;
        for lp in loops {
            for use_ in &lp.uses {
                has_first |= use_.edge == plan.first;
                has_second |= use_.edge == plan.second;
            }
        }
        if has_first && has_second {
            return None;
        }
    }
    let mut dsu = Dsu::new(topo.len_vertices());
    let mut pair_deviation = 0.0f64;
    let mut merged_vertices = 0usize;
    for (a, b) in [pair_a, pair_b] {
        if a == b {
            continue;
        }
        let pa = body.point(a).ok()?;
        let pb = body.point(b).ok()?;
        let dev = (pa - pb).norm();
        if dev > tolerance {
            return None;
        }
        if dsu.find(a.0 as usize) != dsu.find(b.0 as usize) {
            dsu.union(a.0 as usize, b.0 as usize);
            merged_vertices += 1;
            pair_deviation = pair_deviation.max(dev);
        }
    }
    let mut sums: BTreeMap<usize, (nalgebra::Vector3<f64>, usize)> = BTreeMap::new();
    for index in 0..topo.len_vertices() {
        let root = dsu.find(index);
        let point = body.point(VertexId(index as u32)).ok()?;
        let entry = sums.entry(root).or_insert((nalgebra::Vector3::zeros(), 0));
        entry.0 += point.coords;
        entry.1 += 1;
    }
    let mut out = Body::new();
    let mut cluster_vertex: BTreeMap<usize, VertexId> = BTreeMap::new();
    for (root, (sum, count)) in &sums {
        let point = Point3::from(*sum / *count as f64);
        cluster_vertex.insert(*root, out.add_vertex(point));
    }
    let mut vertex_map = Vec::with_capacity(topo.len_vertices());
    for index in 0..topo.len_vertices() {
        let root = dsu.find(index);
        vertex_map.push(*cluster_vertex.get(&root)?);
    }
    let mut kept_faces: Vec<(FaceId, Vec<Loop>)> = Vec::with_capacity(topo.len_faces());
    for face_index in 0..topo.len_faces() {
        let face = FaceId(face_index as u32);
        if face == plan.face {
            continue;
        }
        let loops = topo.face_loops(face)?;
        let mut mapped_loops = Vec::with_capacity(loops.len());
        for lp in loops {
            let mut uses = Vec::with_capacity(lp.uses.len());
            for use_ in &lp.uses {
                let (edge, sense) = if use_.edge == plan.first {
                    (plan.first, use_.sense)
                } else if use_.edge == plan.second {
                    (
                        plan.first,
                        if plan.straight {
                            use_.sense
                        } else {
                            use_.sense.flipped()
                        },
                    )
                } else {
                    (use_.edge, use_.sense)
                };
                uses.push(EdgeUse { edge, sense });
            }
            mapped_loops.push(Loop { uses });
        }
        kept_faces.push((face, mapped_loops));
    }
    let mut referenced: BTreeSet<EdgeId> = BTreeSet::new();
    for (_, loops) in &kept_faces {
        for lp in loops {
            for use_ in &lp.uses {
                referenced.insert(use_.edge);
            }
        }
    }
    let shared_start = vertex_map[s1.0 as usize];
    let shared_end = vertex_map[e1.0 as usize];
    let shared_tolerance = first.tolerance.max(second.tolerance).max(pair_deviation);
    let shared = out.add_edge(
        shared_start,
        shared_end,
        first.curve.clone(),
        first.range,
        shared_tolerance,
    )?;
    let mut edge_map: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    edge_map.insert(plan.first, shared);
    for index in 0..topo.len_edges() {
        let edge = EdgeId(index as u32);
        if edge == plan.first || edge == plan.second || !referenced.contains(&edge) {
            continue;
        }
        let geometry = body.edge(edge).ok()?;
        let start_old = topo.edge_start(edge)?;
        let end_old = topo.edge_end(edge)?;
        let start = vertex_map[start_old.0 as usize];
        let end = vertex_map[end_old.0 as usize];
        if geometry.degenerated {
            let id = out.add_degenerated_edge(start, geometry.tolerance)?;
            edge_map.insert(edge, id);
        } else {
            let id = out.add_edge(
                start,
                end,
                geometry.curve.clone(),
                geometry.range,
                geometry.tolerance,
            )?;
            edge_map.insert(edge, id);
        }
    }
    let mut face_map: Vec<Option<FaceId>> = vec![None; topo.len_faces()];
    for (old_face, loops) in &kept_faces {
        let geometry = body.face(*old_face).ok()?;
        let mut mapped_loops = Vec::with_capacity(loops.len());
        for lp in loops {
            let mut uses = Vec::with_capacity(lp.uses.len());
            for use_ in &lp.uses {
                uses.push(EdgeUse {
                    edge: *edge_map.get(&use_.edge)?,
                    sense: use_.sense,
                });
            }
            mapped_loops.push(Loop { uses });
        }
        let new_face = out.add_face(
            mapped_loops,
            geometry.surface.clone(),
            geometry.sense,
            geometry.tolerance,
        );
        out.set_face_window(new_face, geometry.window).ok()?;
        out.set_face_outer(new_face, geometry.outer.clone()).ok()?;
        for pcurve in &geometry.pcurves {
            if pcurve.edge == plan.second {
                continue;
            }
            if let Some(&new_edge) = edge_map.get(&pcurve.edge) {
                let mut mapped = pcurve.clone();
                mapped.edge = new_edge;
                out.add_face_pcurve(new_face, mapped).ok()?;
            }
        }
        face_map[old_face.0 as usize] = Some(new_face);
    }
    for index in 0..topo.len_shells() {
        let shell = ShellId(index as u32);
        let faces = topo.shell_faces(shell)?;
        let mut mapped = Vec::new();
        for use_ in faces {
            if let Some(new_face) = face_map[use_.face.0 as usize] {
                mapped.push(FaceUse {
                    face: new_face,
                    sense: use_.sense,
                });
            }
        }
        let shell_tolerance = body.shell_tolerance(shell).unwrap_or(t.linear);
        out.add_shell(mapped, shell_tolerance);
    }
    for index in 0..topo.len_solids() {
        let solid = SolidId(index as u32);
        let data = body.solid(solid).ok()?;
        out.add_solid_with_voids(data.shell, data.voids)?;
    }
    out.orientation = body.orientation;
    Some((out, pair_deviation, merged_vertices))
}

fn merge_strip_faces(
    body: &Body,
    options: &HealingOptions,
) -> Result<(Body, usize, usize, f64), HealError> {
    let mut current = body.clone();
    let mut merged_faces = 0usize;
    let mut merged_vertices = 0usize;
    let mut max_deviation = 0.0f64;
    for _ in 0..64 {
        let plans = strip_plans(&current, options);
        let mut progressed = false;
        for plan in plans {
            if let Some((next, deviation, merged)) = merge_strip_face(&current, &plan, options) {
                current = next;
                merged_faces += 1;
                merged_vertices += merged;
                max_deviation = max_deviation.max(deviation);
                progressed = true;
                break;
            }
        }
        if !progressed {
            break;
        }
    }
    Ok((current, merged_faces, merged_vertices, max_deviation))
}

/// Projects a 3D point onto a carrier surface and returns its `(u, v)`
/// parameters: the analytic table for the analytic kinds, the torus closed
/// form, and the closest-point search for spline and offset carriers.
pub(crate) fn project_point_to_surface(
    surface: &Surface,
    point: Point3<f64>,
) -> Option<(f64, f64)> {
    match surface {
        Surface::Torus(torus) => {
            let delta = point - torus.center();
            let x = delta.dot(&torus.x_dir());
            let y = delta.dot(&torus.y_dir());
            let z = delta.dot(&torus.z_dir());
            let radius = x.hypot(y);
            let u = ocad_math::deterministic::atan2(y, x);
            let v = ocad_math::deterministic::atan2(z, radius - torus.major_radius());
            Some((u, v))
        }
        Surface::Spline(_) | Surface::Offset(_) => {
            closest_on_surface(surface, point).map(|(uv, _)| uv)
        }
        _ => ocad_topoalgo::surface_to_uv(surface, point).ok(),
    }
}

/// Evaluates a carrier at a pcurve parameter, tolerating a parameter that
/// sits a rounding step outside a finite domain: the exact evaluation runs
/// first, then the parameter is clamped only within a tiny slack.
fn surface_point_near(surface: &Surface, u: f64, v: f64) -> Option<Point3<f64>> {
    if let Ok(point) = surface.point(u, v) {
        return Some(point);
    }
    let (u0, u1, v0, v1) = surface.uv_bounds();
    let clamp = |value: f64, lo: f64, hi: f64| -> Option<f64> {
        if !(lo.is_finite() && hi.is_finite()) {
            return None;
        }
        let slack = 1e-9 * (1.0 + (hi - lo).abs());
        if value < lo - slack || value > hi + slack {
            return None;
        }
        Some(value.clamp(lo, hi))
    };
    let u = clamp(u, u0, u1)?;
    let v = clamp(v, v0, v1)?;
    surface.point(u, v).ok()
}

/// The period of the carrier's `u` parameter, or `0` when it is not
/// periodic.
pub(crate) fn u_period(surface: &Surface) -> f64 {
    match surface {
        Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Torus(_)
        | Surface::Revolution(_) => std::f64::consts::TAU,
        Surface::Extrusion(extrusion) => {
            let (lo, hi) = extrusion.u_domain();
            let span = hi - lo;
            if (span - std::f64::consts::TAU).abs() <= 1e-9 * std::f64::consts::TAU {
                std::f64::consts::TAU
            } else {
                0.0
            }
        }
        _ => 0.0,
    }
}

/// Unwraps `current` to the representative nearest `previous`.
pub(crate) fn unwrap_u(previous: f64, current: f64, period: f64) -> f64 {
    if period <= 0.0 {
        return current;
    }
    let mut value = current;
    while value - previous > 0.5 * period {
        value -= period;
    }
    while previous - value > 0.5 * period {
        value += period;
    }
    value
}

/// B-spline knot span for `t` (the clamped-end convention places the last
/// parameter on the last span).
fn find_span(control_count: usize, degree: usize, t: f64, knots: &[f64]) -> usize {
    if t >= knots[control_count] {
        return control_count - 1;
    }
    if t <= knots[degree] {
        return degree;
    }
    let mut low = degree;
    let mut high = control_count;
    while high - low > 1 {
        let mid = (low + high) / 2;
        if t < knots[mid] {
            high = mid;
        } else {
            low = mid;
        }
    }
    low
}

/// The `degree + 1` nonzero B-spline basis values at span `span`.
fn basis_funs(span: usize, degree: usize, t: f64, knots: &[f64]) -> Vec<f64> {
    let mut values = vec![0.0; degree + 1];
    let mut left = vec![0.0; degree + 1];
    let mut right = vec![0.0; degree + 1];
    values[0] = 1.0;
    for j in 1..=degree {
        left[j] = t - knots[span + 1 - j];
        right[j] = knots[span + j] - t;
        let mut saved = 0.0;
        for r in 0..j {
            let denominator = right[r + 1] + left[j - r];
            let temp = if denominator.abs() > 1e-30 {
                values[r] / denominator
            } else {
                0.0
            };
            values[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        values[j] = saved;
    }
    values
}

/// Interpolates a clamped B-spline (degree up to three) through `points`
/// at `parameters`, so the curve shares the edge's parameterization.
fn interpolate_pcurve(parameters: &[f64], points: &[(f64, f64)]) -> Option<Curve2> {
    let count = parameters.len();
    if count < 2 || count != points.len() {
        return None;
    }
    let degree = 3.min(count - 1);
    let mut knots = Vec::with_capacity(count + degree + 1);
    knots.extend(std::iter::repeat_n(parameters[0], degree + 1));
    let interior = count - degree - 1;
    for j in 1..=interior {
        let sum: f64 = parameters[j..j + degree].iter().sum();
        let knot = sum / degree as f64;
        if knot < *knots.last().unwrap_or(&parameters[0]) {
            return None;
        }
        knots.push(knot);
    }
    knots.extend(std::iter::repeat_n(parameters[count - 1], degree + 1));
    let mut matrix = DMatrix::<f64>::zeros(count, count);
    for (row, &t) in parameters.iter().enumerate() {
        let span = find_span(count, degree, t, &knots);
        let values = basis_funs(span, degree, t, &knots);
        for (r, &value) in values.iter().enumerate() {
            let col = span - degree + r;
            if col < count {
                matrix[(row, col)] = value;
            }
        }
    }
    let lu = matrix.lu();
    let rhs_u = DVector::from_iterator(count, points.iter().map(|p| p.0));
    let rhs_v = DVector::from_iterator(count, points.iter().map(|p| p.1));
    let cu = lu.solve(&rhs_u)?;
    let cv = lu.solve(&rhs_v)?;
    if !cu.iter().all(|v| v.is_finite()) || !cv.iter().all(|v| v.is_finite()) {
        return None;
    }
    let controls: Vec<Vector4<f64>> = (0..count)
        .map(|index| Vector4::new(cu[index], cv[index], 0.0, 1.0))
        .collect();
    BSplineCurve::try_new(degree, knots, controls)
        .ok()
        .map(Curve2::Spline)
}

/// Largest distance between the fitted 2D curve lifted through the surface
/// and the 3D edge over the edge range.
pub(crate) fn pcurve_fit_deviation(
    curve: &Curve2,
    edge: &ocad_brep::EdgeGeometry,
    surface: &Surface,
    samples: usize,
) -> f64 {
    let (t0, t1) = edge.range;
    let mut worst = 0.0f64;
    for step in 0..=samples {
        let fraction = step as f64 / samples as f64;
        let t = t0 + (t1 - t0) * fraction;
        let Ok(on_edge) = edge.curve.point(t) else {
            return f64::INFINITY;
        };
        let uv = curve.point(t);
        let Some(on_surface) = surface_point_near(surface, uv.x, uv.y) else {
            return f64::INFINITY;
        };
        let gap = (on_surface - on_edge).norm();
        if !gap.is_finite() {
            return f64::INFINITY;
        }
        worst = worst.max(gap);
    }
    worst
}

pub(crate) struct FittedPcurve {
    pub(crate) curve: Curve2,
    pub(crate) deviation: f64,
}

/// Fits one pcurve to the 3D edge by projecting uniformly spaced samples
/// and refining the sample count until the worst deviation meets `target`.
pub(crate) fn fit_edge_pcurve(
    edge: &ocad_brep::EdgeGeometry,
    surface: &Surface,
    target: f64,
) -> Option<FittedPcurve> {
    let (t0, t1) = edge.range;
    if !(t0.is_finite() && t1.is_finite()) || t1 <= t0 {
        return None;
    }
    let period = u_period(surface);
    let mut samples = 16usize;
    let mut best: Option<FittedPcurve> = None;
    for _ in 0..4 {
        let count = samples;
        let mut parameters = Vec::with_capacity(count + 1);
        let mut points = Vec::with_capacity(count + 1);
        let mut previous_u: Option<f64> = None;
        let mut failed = false;
        for step in 0..=count {
            let fraction = step as f64 / count as f64;
            let t = t0 + (t1 - t0) * fraction;
            let Ok(point) = edge.curve.point(t) else {
                failed = true;
                break;
            };
            let Some((u_raw, v)) = project_point_to_surface(surface, point) else {
                failed = true;
                break;
            };
            let u = match previous_u {
                Some(previous) => unwrap_u(previous, u_raw, period),
                None => u_raw,
            };
            previous_u = Some(u);
            parameters.push(t);
            points.push((u, v));
        }
        if failed || parameters.len() < 2 {
            return best;
        }
        let Some(curve) = interpolate_pcurve(&parameters, &points) else {
            return best;
        };
        let deviation = pcurve_fit_deviation(&curve, edge, surface, 2 * count);
        if !deviation.is_finite() {
            return best;
        }
        let improved = best
            .as_ref()
            .is_none_or(|current| deviation < current.deviation);
        if improved {
            best = Some(FittedPcurve {
                curve: curve.clone(),
                deviation,
            });
        }
        if deviation <= target || !improved {
            return best;
        }
        samples *= 2;
    }
    best
}

/// Rebuilds face pcurves (H-06): for every loop edge of every face, a
/// missing pcurve or one whose surface evaluation deviates from its 3D
/// edge beyond tolerance is replaced by a B-spline fitted through projected
/// edge samples and co-parameterized with the edge. Existing pcurves that
/// agree with their edges are kept; degenerate pole edges carry none.
pub fn rebuild_pcurves(body: &Body, options: &HealingOptions) -> Result<PcurveRepair, HealError> {
    validate_options(options)?;
    let t = options.tolerances;
    let topo = body.topo();
    let defects = analyze(body, options).defects;
    let mut face_pcurves: Vec<Vec<ocad_brep::Pcurve>> = Vec::with_capacity(topo.len_faces());
    let mut rebuilt = 0usize;
    let mut dropped = 0usize;
    let mut max_deviation = 0.0f64;
    for face_index in 0..topo.len_faces() {
        let face = FaceId(face_index as u32);
        let geometry = body
            .face(face)
            .map_err(|_| HealError::Missing("face geometry"))?;
        let mut used_edges: Vec<EdgeId> = Vec::new();
        if let Some(loops) = topo.face_loops(face) {
            for lp in loops {
                for use_ in &lp.uses {
                    if !used_edges.contains(&use_.edge) {
                        used_edges.push(use_.edge);
                    }
                }
            }
        }
        let mut pcurves: Vec<ocad_brep::Pcurve> = Vec::new();
        for &edge in &used_edges {
            let edge_geometry = body
                .edge(edge)
                .map_err(|_| HealError::Missing("edge geometry"))?;
            let existing: Vec<&ocad_brep::Pcurve> = geometry
                .pcurves
                .iter()
                .filter(|pcurve| pcurve.edge == edge)
                .collect();
            if edge_geometry.degenerated {
                pcurves.extend(existing.into_iter().cloned());
                continue;
            }
            let tolerance = t.linear.max(edge_geometry.tolerance);
            let existing_ok = !existing.is_empty()
                && existing.iter().all(|pcurve| {
                    pcurve_edge_deviation(edge_geometry, &geometry.surface, pcurve) <= tolerance
                });
            if existing_ok {
                pcurves.extend(existing.into_iter().cloned());
                continue;
            }
            let Some(fit) = fit_edge_pcurve(edge_geometry, &geometry.surface, t.linear) else {
                pcurves.extend(existing.into_iter().cloned());
                continue;
            };
            dropped += existing.len();
            rebuilt += 1;
            max_deviation = max_deviation.max(fit.deviation);
            pcurves.push(ocad_brep::Pcurve {
                edge,
                curve: fit.curve,
                range: edge_geometry.range,
                sense: None,
            });
        }
        for pcurve in &geometry.pcurves {
            if !used_edges.contains(&pcurve.edge) {
                pcurves.push(pcurve.clone());
            }
        }
        face_pcurves.push(pcurves);
    }
    let mut out = Body::new();
    for index in 0..topo.len_vertices() {
        let point = body
            .point(VertexId(index as u32))
            .map_err(|_| HealError::Missing("vertex point"))?;
        out.add_vertex(point);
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
        if geometry.degenerated {
            out.add_degenerated_edge(start, geometry.tolerance)
                .ok_or(HealError::Rebuild("degenerated edge"))?;
        } else {
            out.add_edge(
                start,
                end,
                geometry.curve.clone(),
                geometry.range,
                geometry.tolerance,
            )
            .ok_or(HealError::Rebuild("edge"))?;
        }
    }
    for (index, pcurves) in face_pcurves.iter().enumerate() {
        let face = FaceId(index as u32);
        let geometry = body
            .face(face)
            .map_err(|_| HealError::Missing("face geometry"))?;
        let loops = topo
            .face_loops(face)
            .ok_or(HealError::Missing("face loops"))?
            .to_vec();
        let new_face = out.add_face(
            loops,
            geometry.surface.clone(),
            geometry.sense,
            geometry.tolerance,
        );
        out.set_face_window(new_face, geometry.window)
            .map_err(|_| HealError::Rebuild("face window"))?;
        out.set_face_outer(new_face, geometry.outer.clone())
            .map_err(|_| HealError::Rebuild("face outer bounds"))?;
        for pcurve in pcurves {
            out.add_face_pcurve(new_face, pcurve.clone())
                .map_err(|_| HealError::Rebuild("face pcurve"))?;
        }
    }
    for index in 0..topo.len_shells() {
        let shell = ShellId(index as u32);
        let faces = topo
            .shell_faces(shell)
            .ok_or(HealError::Missing("shell faces"))?
            .to_vec();
        let tolerance = body.shell_tolerance(shell).unwrap_or(t.linear);
        out.add_shell(faces, tolerance);
    }
    for index in 0..topo.len_solids() {
        let solid = SolidId(index as u32);
        let data = body.solid(solid).map_err(|_| HealError::Missing("solid"))?;
        out.add_solid_with_voids(data.shell, data.voids)
            .ok_or(HealError::Rebuild("solid"))?;
    }
    out.orientation = body.orientation;
    let residual = analyze(&out, options).defects;
    let actions = if rebuilt > 0 {
        vec![HealAction::PcurvesRebuilt {
            rebuilt,
            dropped,
            max_deviation,
        }]
    } else {
        Vec::new()
    };
    Ok(PcurveRepair {
        body: out,
        report: HealingReport {
            defects,
            actions,
            residual,
            max_deviation,
        },
    })
}

/// Closes edge endpoint gaps by moving vertices onto the mean of their
/// incident edge endpoints (H-07), bounded by `max_tolerance` and a quarter
/// of the shortest incident edge so topology cannot collapse.
pub fn close_gaps(body: &Body, options: &HealingOptions) -> Result<GapRepair, HealError> {
    validate_options(options)?;
    let t = options.tolerances;
    let topo = body.topo();
    let defects = analyze(body, options).defects;
    let mut targets: Vec<Vec<Point3<f64>>> = vec![Vec::new(); topo.len_vertices()];
    let mut shortest: Vec<f64> = vec![f64::INFINITY; topo.len_vertices()];
    let mut needs_fix: Vec<bool> = vec![false; topo.len_vertices()];
    for index in 0..topo.len_edges() {
        let edge = EdgeId(index as u32);
        let geometry = body
            .edge(edge)
            .map_err(|_| HealError::Missing("edge geometry"))?;
        if geometry.degenerated {
            continue;
        }
        let start = topo
            .edge_start(edge)
            .ok_or(HealError::Missing("edge start"))?;
        let end = topo.edge_end(edge).ok_or(HealError::Missing("edge end"))?;
        let Ok(p0) = geometry.curve.point(geometry.range.0) else {
            continue;
        };
        let Ok(p1) = geometry.curve.point(geometry.range.1) else {
            continue;
        };
        let ps = body
            .point(start)
            .map_err(|_| HealError::Missing("vertex point"))?;
        let pe = body
            .point(end)
            .map_err(|_| HealError::Missing("vertex point"))?;
        let forward = (p0 - ps).norm() + (p1 - pe).norm();
        let reversed = (p0 - pe).norm() + (p1 - ps).norm();
        let (gap, start_point, end_point) = if forward <= reversed {
            ((p0 - ps).norm().max((p1 - pe).norm()), p0, p1)
        } else {
            ((p0 - pe).norm().max((p1 - ps).norm()), p1, p0)
        };
        targets[start.0 as usize].push(start_point);
        targets[end.0 as usize].push(end_point);
        if gap > geometry.tolerance.max(t.linear) {
            needs_fix[start.0 as usize] = true;
            needs_fix[end.0 as usize] = true;
        }
        if let Some(length) = edge_length(geometry) {
            shortest[start.0 as usize] = shortest[start.0 as usize].min(length);
            shortest[end.0 as usize] = shortest[end.0 as usize].min(length);
        }
    }
    let mut moved_vertices = 0usize;
    let mut max_move = 0.0f64;
    let mut points = Vec::with_capacity(topo.len_vertices());
    for index in 0..topo.len_vertices() {
        let current = body
            .point(VertexId(index as u32))
            .map_err(|_| HealError::Missing("vertex point"))?;
        let incident = &targets[index];
        if incident.is_empty() {
            points.push(current);
            continue;
        }
        let mut sum = nalgebra::Vector3::zeros();
        for &point in incident {
            sum += point.coords;
        }
        let mean = Point3::from(sum / incident.len() as f64);
        let distance = (mean - current).norm();
        let limit = options.max_tolerance.min(0.25 * shortest[index].max(0.0));
        let threshold = t.linear * 1e-3;
        if needs_fix[index] && distance > threshold && distance <= limit {
            points.push(mean);
            moved_vertices += 1;
            max_move = max_move.max(distance);
        } else {
            points.push(current);
        }
    }
    let mut out = Body::new();
    for point in points {
        out.add_vertex(point);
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
        if geometry.degenerated {
            out.add_degenerated_edge(start, geometry.tolerance)
                .ok_or(HealError::Rebuild("degenerated edge"))?;
        } else {
            out.add_edge(
                start,
                end,
                geometry.curve.clone(),
                geometry.range,
                geometry.tolerance,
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
        let new_face = out.add_face(
            loops,
            geometry.surface.clone(),
            geometry.sense,
            geometry.tolerance,
        );
        out.set_face_window(new_face, geometry.window)
            .map_err(|_| HealError::Rebuild("face window"))?;
        out.set_face_outer(new_face, geometry.outer.clone())
            .map_err(|_| HealError::Rebuild("face outer bounds"))?;
        for pcurve in &geometry.pcurves {
            out.add_face_pcurve(new_face, pcurve.clone())
                .map_err(|_| HealError::Rebuild("face pcurve"))?;
        }
    }
    for index in 0..topo.len_shells() {
        let shell = ShellId(index as u32);
        let faces = topo
            .shell_faces(shell)
            .ok_or(HealError::Missing("shell faces"))?
            .to_vec();
        let tolerance = body.shell_tolerance(shell).unwrap_or(t.linear);
        out.add_shell(faces, tolerance);
    }
    for index in 0..topo.len_solids() {
        let solid = SolidId(index as u32);
        let data = body.solid(solid).map_err(|_| HealError::Missing("solid"))?;
        out.add_solid_with_voids(data.shell, data.voids)
            .ok_or(HealError::Rebuild("solid"))?;
    }
    out.orientation = body.orientation;
    let residual = analyze(&out, options).defects;
    let actions = if moved_vertices > 0 {
        vec![HealAction::GapsClosed {
            moved_vertices,
            max_move,
        }]
    } else {
        Vec::new()
    };
    Ok(GapRepair {
        body: out,
        report: HealingReport {
            defects,
            actions,
            residual,
            max_deviation: max_move,
        },
    })
}

/// One-shot heal pipeline (H-09): orientation repair, small-feature removal,
/// gap closing, pcurve rebuild and tolerance recomputation, in that order,
/// with a combined report.
pub fn heal(body: &Body, options: &HealingOptions) -> Result<HealResult, HealError> {
    validate_options(options)?;
    let defects = analyze(body, options).defects;
    let mut actions = Vec::new();
    let mut max_deviation = 0.0f64;
    let oriented = repair_orientation(body, options)?;
    actions.extend(oriented.report.actions);
    max_deviation = max_deviation.max(oriented.report.max_deviation);
    let small = remove_small_features(&oriented.body, options)?;
    actions.extend(small.report.actions);
    max_deviation = max_deviation.max(small.report.max_deviation);
    let unified = unify_same_domain(&small.body, options)?;
    actions.extend(unified.report.actions);
    max_deviation = max_deviation.max(unified.report.max_deviation);
    let gaps = close_gaps(&unified.body, options)?;
    actions.extend(gaps.report.actions);
    max_deviation = max_deviation.max(gaps.report.max_deviation);
    let pcurves = rebuild_pcurves(&gaps.body, options)?;
    actions.extend(pcurves.report.actions);
    max_deviation = max_deviation.max(pcurves.report.max_deviation);
    let tolerances = repair_tolerances(&pcurves.body, options);
    let final_body = match tolerances {
        Ok(repair) => {
            actions.extend(repair.report.actions);
            max_deviation = max_deviation.max(repair.report.max_deviation);
            repair.body
        }
        Err(HealError::ToleranceTooLarge { .. }) => pcurves.body,
        Err(error) => return Err(error),
    };
    let residual = analyze(&final_body, options).defects;
    Ok(HealResult {
        body: final_body,
        report: HealingReport {
            defects,
            actions,
            residual,
            max_deviation,
        },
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
/// and wraps closed shells into solids. Faces facing against their
/// neighbours are turned, and the corners and edges of a solid of planes
/// joined across gaps go where the planes meet.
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
    let result_points: Vec<(VertexId, Point3<f64>)> = root_to_vertex
        .iter()
        .map(|(&root, &vertex)| (vertex, points[root]))
        .collect();
    let mut edge_base: Vec<usize> = Vec::with_capacity(bodies.len());
    let mut edge_maps: Vec<Vec<EdgeMap>> = Vec::new();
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
                edge_maps.push(vec![EdgeMap {
                    edge: id,
                    reversed: false,
                    copy_pcurves: true,
                }]);
                continue;
            }
            // Split the edge at every sewn vertex lying on its curve, as the
            // reference cutting pass does before edge merging.
            let (lo, hi) = if geometry.range.0 <= geometry.range.1 {
                (geometry.range.0, geometry.range.1)
            } else {
                (geometry.range.1, geometry.range.0)
            };
            let span = hi - lo;
            let mut cuts: Vec<(f64, VertexId)> = Vec::new();
            if span > 1.0e-12
                && let (Ok(start_point), Ok(end_point)) = (out.point(start), out.point(end))
            {
                let split_tol = tolerance.max(geometry.tolerance);
                for &(vid, pt) in &result_points {
                    if vid == start || vid == end {
                        continue;
                    }
                    if (pt - start_point).norm() <= tolerance
                        || (pt - end_point).norm() <= tolerance
                    {
                        continue;
                    }
                    if let Ok((param, dist)) =
                        ocad_geom::project::curve_closest_point(&geometry.curve, (lo, hi), pt)
                        && dist <= split_tol
                        && param > lo + span * 1.0e-9
                        && param < hi - span * 1.0e-9
                    {
                        cuts.push((param, vid));
                    }
                }
                cuts.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
                cuts.dedup_by(|a, b| (a.0 - b.0).abs() <= span * 1.0e-9);
            }
            let mut chain: Vec<(f64, VertexId)> = Vec::with_capacity(cuts.len() + 2);
            chain.push((geometry.range.0, start));
            if geometry.range.0 <= geometry.range.1 {
                chain.extend(cuts.iter().copied());
            } else {
                chain.extend(cuts.iter().rev().copied());
            }
            chain.push((geometry.range.1, end));
            let mut piece_maps = Vec::with_capacity(chain.len().saturating_sub(1));
            for pair in chain.windows(2) {
                let (ta, va) = pair[0];
                let (tb, vb) = pair[1];
                if (tb - ta).abs() <= 1.0e-12 {
                    continue;
                }
                let key = if va.0 <= vb.0 { (va, vb) } else { (vb, va) };
                let mut chosen: Option<(usize, bool, f64)> = None;
                if let Some(candidates) = edge_candidates.get(&key) {
                    for &candidate_index in candidates {
                        let candidate = &merged_edges[candidate_index];
                        let same_direction = candidate.start == va && candidate.end == vb;
                        let reverse_direction = candidate.start == vb && candidate.end == va;
                        let mut options_for_candidate = Vec::new();
                        if same_direction {
                            options_for_candidate.push(false);
                        }
                        if reverse_direction && (!same_direction || va == vb) {
                            options_for_candidate.push(true);
                        }
                        for reversed in options_for_candidate {
                            if let Some(deviation) = curve_deviation(
                                &geometry.curve,
                                (ta, tb),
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
                        !reversed && ranges_close((ta, tb), candidate.range, t.linear);
                    piece_maps.push(EdgeMap {
                        edge: candidate.edge,
                        reversed,
                        copy_pcurves,
                    });
                    merged_edge_count += 1;
                    continue;
                }
                let start_point = out
                    .point(va)
                    .map_err(|_| HealError::Missing("sewn vertex"))?;
                let end_point = out
                    .point(vb)
                    .map_err(|_| HealError::Missing("sewn vertex"))?;
                let p0 = geometry.curve.point(ta).ok();
                let p1 = geometry.curve.point(tb).ok();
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
                    .add_edge(va, vb, geometry.curve.clone(), (ta, tb), edge_tolerance)
                    .ok_or(HealError::Rebuild("sewn edge"))?;
                let merged_index = merged_edges.len();
                merged_edges.push(MergedEdge {
                    edge: new_edge,
                    start: va,
                    end: vb,
                    curve: geometry.curve.clone(),
                    range: (ta, tb),
                });
                edge_candidates.entry(key).or_default().push(merged_index);
                piece_maps.push(EdgeMap {
                    edge: new_edge,
                    reversed: false,
                    copy_pcurves: true,
                });
            }
            edge_maps.push(piece_maps);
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
                    let entries = edge_maps
                        .get(edge_base[body_index] + use_.edge.0 as usize)
                        .ok_or(HealError::Missing("sewn edge map"))?;
                    let mut push_piece = |entry: &EdgeMap| {
                        let sense = if entry.reversed {
                            use_.sense.flipped()
                        } else {
                            use_.sense
                        };
                        uses.push(ocad_topo::EdgeUse {
                            edge: entry.edge,
                            sense,
                        });
                    };
                    if use_.sense.is_forward() {
                        for entry in entries {
                            push_piece(entry);
                        }
                    } else {
                        for entry in entries.iter().rev() {
                            push_piece(entry);
                        }
                    }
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
                let Some(entries) = edge_maps.get(edge_base[body_index] + pcurve.edge.0 as usize)
                else {
                    dropped_pcurves += 1;
                    continue;
                };
                let Some(entry) = (entries.len() == 1).then(|| &entries[0]) else {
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
            && component_edges
                .iter()
                .all(|edge| edge_uses.get(edge).is_some_and(|uses| uses.len() == 2));
        if closed && out.add_solid(shell).is_some() {
            solids_created += 1;
        }
    }
    let mut defects = Vec::new();
    for body in bodies {
        defects.extend(analyze(body, options).defects);
    }
    let mut actions = vec![HealAction::Sewn {
        merged_vertices,
        merged_edges: merged_edge_count,
        faces: new_faces.len(),
        shells: shells_created,
        solids: solids_created,
        dropped_pcurves,
        max_deviation,
    }];
    let mut residual = analyze(&out, options).defects;
    let turned = |defect: &Defect| {
        matches!(
            defect,
            Defect::UnmatchedEdgeOrientation { .. } | Defect::InvertedSolid { .. }
        )
    };
    if solids_created > 0 && residual.iter().any(turned) {
        let oriented = repair_orientation(&out, options)?;
        actions.extend(oriented.report.actions);
        out = oriented.body;
        residual = oriented.report.residual;
    }
    // Once closed, what was joined across a gap goes where its faces meet.
    if solids_created == shells_created
        && let Some((met, max_move)) = meet::met(&out, t.linear, tolerance)
    {
        actions.push(HealAction::GapsClosed {
            moved_vertices: met.topo().len_vertices(),
            max_move,
        });
        max_deviation = max_deviation.max(max_move);
        out = met;
        residual = analyze(&out, options).defects;
    }
    let report = HealingReport {
        defects,
        actions,
        residual,
        max_deviation,
    };
    Ok(SewResult { body: out, report })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Vector3, Vector4};
    use ocad_brep::Curve3;
    use ocad_geom::{Circle3, Cone, Line3, Plane, Sphere, interpolate::interpolate_curve_chord};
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

    /// A body of planar polygons over `points`: each face's indices run
    /// counter-clockwise about its outward normal, faces sharing a pair of
    /// points share that edge, and all faces form one shell and one solid.
    fn polyhedron(points: &[[f64; 3]], faces: &[Vec<usize>]) -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let vertices: Vec<_> = points
            .iter()
            .map(|p| body.add_vertex(Point3::from(*p)))
            .collect();
        let mut edges: BTreeMap<(usize, usize), EdgeId> = BTreeMap::new();
        let mut face_uses = Vec::new();
        for face in faces {
            let n = face.len();
            let mut uses = Vec::with_capacity(n);
            let mut normal = Vector3::zeros();
            for k in 0..n {
                let (i, j) = (face[k], face[(k + 1) % n]);
                let (a, b) = (Point3::from(points[i]), Point3::from(points[j]));
                normal += a.coords.cross(&b.coords);
                let forward = !edges.contains_key(&(j, i));
                let edge = *edges
                    .entry(if forward { (i, j) } else { (j, i) })
                    .or_insert_with(|| {
                        let line = Line3::try_new(a, (b - a).normalize()).unwrap();
                        body.add_edge(
                            vertices[i],
                            vertices[j],
                            Curve3::Line(line),
                            (0.0, (b - a).norm()),
                            t.linear,
                        )
                        .unwrap()
                    });
                uses.push(EdgeUse {
                    edge,
                    sense: if forward {
                        Sense::Forward
                    } else {
                        Sense::Reversed
                    },
                });
            }
            let origin = Point3::from(points[face[0]]);
            let u = (Point3::from(points[face[1]]) - origin).normalize();
            let v = normal.normalize().cross(&u);
            let plane = Plane::try_new(origin, u, v).unwrap();
            let id = body.add_face(vec![Loop { uses }], Surface::Plane(plane), true, t.linear);
            face_uses.push(FaceUse {
                face: id,
                sense: Sense::Forward,
            });
        }
        let shell = body.add_shell(face_uses, t.linear);
        body.add_solid(shell);
        body
    }

    /// The prism of height 1 over a closed outline of `points.len()` corners
    /// `loop_` (indices into the outline, counter-clockwise; a corner may
    /// recur where the outline passes it twice).
    fn prism(outline: &[[f64; 2]], loop_: &[usize]) -> Body {
        let m = outline.len();
        let mut points: Vec<[f64; 3]> = outline.iter().map(|p| [p[0], p[1], 0.0]).collect();
        points.extend(outline.iter().map(|p| [p[0], p[1], 1.0]));
        let mut faces = vec![
            loop_.iter().rev().copied().collect::<Vec<_>>(),
            loop_.iter().map(|&i| i + m).collect(),
        ];
        for k in 0..loop_.len() {
            let (i, j) = (loop_[k], loop_[(k + 1) % loop_.len()]);
            faces.push(vec![i, j, j + m, i + m]);
        }
        polyhedron(&points, &faces)
    }

    fn non_manifold(body: &Body) -> usize {
        analyze(body, &HealingOptions::new(Tolerances::spike()))
            .defects
            .iter()
            .filter(|d| matches!(d, Defect::NonManifoldEdge { .. }))
            .count()
    }

    /// Two unit cubes meeting only along the upright edge `x = y = 1`. As
    /// one prism the solid touches itself there, four walls meeting at one
    /// edge, and is valid (the protocol's solid sets touch themselves along
    /// curves; OCCT's shell check accepts it, the shell staying connected
    /// through its other edges). As two cubes in one shell, joined by that
    /// edge alone, the shell falls apart without it, and is not valid.
    #[test]
    fn an_edge_where_a_solid_touches_itself_is_valid_and_one_joining_two_pieces_is_not() {
        let outline = [
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 1.0],
            [2.0, 1.0],
            [2.0, 2.0],
            [1.0, 2.0],
            [0.0, 1.0],
        ];
        let pinched = prism(&outline, &[0, 1, 2, 3, 4, 5, 2, 6]);
        assert_eq!(non_manifold(&pinched), 0);
        assert!(analyze(&pinched, &HealingOptions::new(Tolerances::spike())).is_valid());
        let cube = |x: f64, y: f64| -> (Vec<[f64; 3]>, Vec<Vec<usize>>) {
            let p: Vec<[f64; 3]> = (0..8)
                .map(|k| {
                    [
                        x + (k & 1) as f64,
                        y + ((k >> 1) & 1) as f64,
                        ((k >> 2) & 1) as f64,
                    ]
                })
                .collect();
            let f = vec![
                vec![0, 2, 3, 1],
                vec![4, 5, 7, 6],
                vec![0, 1, 5, 4],
                vec![2, 6, 7, 3],
                vec![0, 4, 6, 2],
                vec![1, 3, 7, 5],
            ];
            (p, f)
        };
        let (mut points, mut faces) = cube(0.0, 0.0);
        let (other_points, other_faces) = cube(1.0, 1.0);
        // The second cube's corners at x = y = 1 are the first's at (1, 1).
        let mut index = Vec::new();
        for p in &other_points {
            match points.iter().position(|q| q == p) {
                Some(i) => index.push(i),
                None => {
                    points.push(*p);
                    index.push(points.len() - 1);
                }
            }
        }
        faces.extend(
            other_faces
                .iter()
                .map(|f| f.iter().map(|&i| index[i]).collect()),
        );
        let joined = polyhedron(&points, &faces);
        assert_eq!(non_manifold(&joined), 1);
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
    fn curved_edges_bound_their_shell_by_their_turning_points() {
        let circle =
            Circle3::try_new(Point3::new(1.0, 2.0, 3.0), Vector3::x(), Vector3::y(), 2.0).unwrap();
        let bounds = |range: (f64, f64)| {
            let curve = Curve3::Circle(circle.clone());
            let mut points = edge_extremes(&curve, range);
            points.push(curve.point(range.0).unwrap());
            points.push(curve.point(range.1).unwrap());
            let mut min = [f64::INFINITY; 3];
            let mut max = [f64::NEG_INFINITY; 3];
            for p in points {
                for k in 0..3 {
                    min[k] = min[k].min(p[k]);
                    max[k] = max[k].max(p[k]);
                }
            }
            (min, max)
        };
        let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1.0e-12);
        // A whole turn spans the circle's box, whatever its start.
        let (min, max) = bounds((0.0, std::f64::consts::TAU));
        assert!(
            near(min, [-1.0, 0.0, 3.0]) && near(max, [3.0, 4.0, 3.0]),
            "{min:?} {max:?}"
        );
        let (min, max) = bounds((1.0, 1.0 + std::f64::consts::TAU));
        assert!(
            near(min, [-1.0, 0.0, 3.0]) && near(max, [3.0, 4.0, 3.0]),
            "{min:?} {max:?}"
        );
        // A quarter turn from +x to +y passes no turning point inside.
        let (min, max) = bounds((0.0, std::f64::consts::FRAC_PI_2));
        assert!(
            near(min, [1.0, 2.0, 3.0]) && near(max, [3.0, 4.0, 3.0]),
            "{min:?} {max:?}"
        );
        // Half a turn from +y over -x passes the leftmost point.
        let (min, max) = bounds((std::f64::consts::FRAC_PI_2, 1.5 * std::f64::consts::PI));
        assert!(
            near(min, [-1.0, 0.0, 3.0]) && near(max, [1.0, 4.0, 3.0]),
            "{min:?} {max:?}"
        );
    }

    #[test]
    fn zero_length_edge_endpoints_are_not_coincident_defects() {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let origin = Point3::new(0.0, 0.0, 0.0);
        let v0 = body.add_vertex(origin);
        let v1 = body.add_vertex(origin);
        let v2 = body.add_vertex(origin);
        let line = Line3::try_new(origin, Vector3::new(1.0, 0.0, 0.0)).unwrap();
        body.add_edge(v0, v1, Curve3::Line(line), (0.0, 0.0), t.linear)
            .unwrap();
        let defects = coincident_vertices(&body, t.linear);
        assert!(!defects.iter().any(|defect| matches!(
            defect,
            Defect::CoincidentVertices { first, second, .. }
                if (*first == v0 && *second == v1) || (*first == v1 && *second == v0)
        )));
        assert!(defects.iter().any(|defect| matches!(
            defect,
            Defect::CoincidentVertices { first, second, .. }
                if *first == v2 || *second == v2
        )));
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
    fn spline_and_offset_faces_report_their_boundary_gaps() {
        let options = HealingOptions::new(Tolerances::spike());
        let t = Tolerances::spike();
        let build = |surface: Surface| -> Body {
            let corners = unit_square();
            let mut body = Body::new();
            let mut vertices = Vec::with_capacity(4);
            for &corner in &corners {
                vertices.push(body.add_vertex(corner));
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
            body.add_face(vec![Loop { uses }], surface, true, t.linear);
            body
        };
        let shift = 2.0e-3;
        let spline_at = |z: f64| {
            let controls = vec![
                nalgebra::Vector4::new(0.0, 0.0, z, 1.0),
                nalgebra::Vector4::new(1.0, 0.0, z, 1.0),
                nalgebra::Vector4::new(0.0, 1.0, z, 1.0),
                nalgebra::Vector4::new(1.0, 1.0, z, 1.0),
            ];
            ocad_geom::BSplineSurface::try_new(
                1,
                1,
                vec![0.0, 0.0, 1.0, 1.0],
                vec![0.0, 0.0, 1.0, 1.0],
                controls,
            )
            .unwrap()
        };
        let spline_body = build(Surface::Spline(spline_at(shift)));
        let analysis = analyze(&spline_body, &options);
        let gap = analysis
            .defects
            .iter()
            .find_map(|defect| match defect {
                Defect::FaceBoundaryGap { gap, .. } => Some(*gap),
                _ => None,
            })
            .expect("spline boundary gap missing");
        assert!((gap - shift).abs() < 1e-6, "spline gap {gap}");

        let offset_body = build(Surface::Offset(Box::new(ocad_brep::OffsetSurface {
            basis: Surface::Spline(spline_at(0.0)),
            distance: shift,
        })));
        let analysis = analyze(&offset_body, &options);
        let gap = analysis
            .defects
            .iter()
            .find_map(|defect| match defect {
                Defect::FaceBoundaryGap { gap, .. } => Some(*gap),
                _ => None,
            })
            .expect("offset boundary gap missing");
        assert!((gap - shift).abs() < 1e-6, "offset gap {gap}");
    }

    #[test]
    fn orientation_repair_fixes_inverted_solids_and_mismatched_uses() {
        let options = HealingOptions::new(Tolerances::spike());
        let t = Tolerances::spike();
        let faces = cube_faces();
        let bodies: Vec<Body> = faces
            .into_iter()
            .map(|corners| quad_sheet(corners, Vector3::zeros(), None))
            .collect();
        let refs: Vec<&Body> = bodies.iter().collect();
        let sewn = sew(&refs, &options).unwrap();
        let cube = sewn.body;
        let face_count = cube.topo().len_faces();
        let edge_tol = vec![t.linear; cube.topo().len_edges()];
        let face_tol = vec![t.linear; face_count];
        let shell_tol = vec![t.linear; cube.topo().len_shells()];

        // Inverted solid: every face reversed -> volume negative.
        let inverted = rebuild_body(
            &cube,
            &edge_tol,
            &face_tol,
            &shell_tol,
            &vec![true; face_count],
        )
        .unwrap();
        let volume = ocad_topoalgo::solid_volume(&inverted, SolidId(0), &t).unwrap();
        assert!((volume + 8.0).abs() < 1e-9, "inverted volume {volume}");
        assert!(
            analyze(&inverted, &options)
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::InvertedSolid { .. }))
        );
        let repaired = repair_orientation(&inverted, &options).unwrap();
        let volume = ocad_topoalgo::solid_volume(&repaired.body, SolidId(0), &t).unwrap();
        assert!((volume - 8.0).abs() < 1e-9, "repaired volume {volume}");
        assert!(analyze(&repaired.body, &options).is_valid());
        assert!(repaired.report.actions.iter().any(|action| matches!(
            action,
            HealAction::OrientationRepaired {
                flipped_faces: 6,
                ..
            }
        )));

        // One face flipped: edge uses agree on its four edges, so the
        // repair flips that face back and restores the volume.
        let mut flips = vec![false; face_count];
        flips[0] = true;
        let mismatched = rebuild_body(&cube, &edge_tol, &face_tol, &shell_tol, &flips).unwrap();
        assert!(
            analyze(&mismatched, &options)
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::UnmatchedEdgeOrientation { .. }))
        );
        let repaired = repair_orientation(&mismatched, &options).unwrap();
        let volume = ocad_topoalgo::solid_volume(&repaired.body, SolidId(0), &t).unwrap();
        assert!((volume - 8.0).abs() < 1e-9, "repaired volume {volume}");
        let residual = analyze(&repaired.body, &options);
        assert!(
            !residual
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::UnmatchedEdgeOrientation { .. })),
            "{:?}",
            residual.defects
        );
    }

    #[test]
    fn small_feature_removal_collapses_short_edges_and_drops_emptied_faces() {
        let options = HealingOptions::new(Tolerances::spike());
        let t = Tolerances::spike();
        let build = |corners: &[Point3<f64>]| -> Body {
            let mut body = Body::new();
            let mut vertices = Vec::with_capacity(corners.len());
            for &corner in corners {
                vertices.push(body.add_vertex(corner));
            }
            let mut uses = Vec::with_capacity(corners.len());
            for index in 0..corners.len() {
                let from = corners[index];
                let to = corners[(index + 1) % corners.len()];
                let delta = to - from;
                let length = delta.norm();
                let line = Line3::try_new(from, delta / length).unwrap();
                let edge = body
                    .add_edge(
                        vertices[index],
                        vertices[(index + 1) % corners.len()],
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
            let plane = Plane::try_new(
                corners[0],
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
            )
            .unwrap();
            let face = body.add_face(vec![Loop { uses }], Surface::Plane(plane), true, t.linear);
            body.add_shell(
                vec![FaceUse {
                    face,
                    sense: Sense::Forward,
                }],
                t.linear,
            );
            body
        };
        let pentagon = build(&[
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0 + 1.0e-8, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ]);
        let repair = remove_small_features(&pentagon, &options).unwrap();
        assert_eq!(repair.body.topo().len_edges(), 4);
        assert_eq!(repair.body.topo().len_vertices(), 4);
        assert_eq!(repair.body.topo().len_faces(), 1);
        let loops = repair.body.topo().face_loops(FaceId(0)).unwrap();
        assert_eq!(loops[0].uses.len(), 4);
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SmallFeaturesRemoved {
                collapsed_edges: 1,
                removed_faces: 0,
                merged_vertices: 1,
            }
        )));
        let residual = analyze(&repair.body, &options);
        assert!(
            !residual
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::ShortEdge { .. })),
            "{:?}",
            residual.defects
        );

        let tiny = build(&[
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0e-8, 0.0, 0.0),
            Point3::new(1.0e-8, 1.0e-8, 0.0),
            Point3::new(0.0, 1.0e-8, 0.0),
        ]);
        let repair = remove_small_features(&tiny, &options).unwrap();
        assert_eq!(repair.body.topo().len_edges(), 0);
        assert_eq!(repair.body.topo().len_faces(), 0);
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SmallFeaturesRemoved {
                collapsed_edges: 4,
                removed_faces: 1,
                ..
            }
        )));
    }

    #[test]
    fn one_shot_heal_repairs_orientation_and_tolerances() {
        let options = HealingOptions::new(Tolerances::spike());
        let t = Tolerances::spike();
        let faces = cube_faces();
        let bodies: Vec<Body> = faces
            .into_iter()
            .map(|corners| quad_sheet(corners, Vector3::zeros(), None))
            .collect();
        let refs: Vec<&Body> = bodies.iter().collect();
        let sewn = sew(&refs, &options).unwrap();
        let cube = sewn.body;
        let inverted = rebuild_body(
            &cube,
            &vec![t.linear; cube.topo().len_edges()],
            &vec![t.linear; cube.topo().len_faces()],
            &vec![t.linear; cube.topo().len_shells()],
            &vec![true; cube.topo().len_faces()],
        )
        .unwrap();
        let healed = heal(&inverted, &options).unwrap();
        let volume = ocad_topoalgo::solid_volume(&healed.body, SolidId(0), &t).unwrap();
        assert!((volume - 8.0).abs() < 1e-9, "healed volume {volume}");
        assert!(
            healed
                .report
                .actions
                .iter()
                .any(|action| matches!(action, HealAction::OrientationRepaired { .. }))
        );
        assert!(
            healed
                .report
                .actions
                .iter()
                .any(|action| matches!(action, HealAction::TolerancesRecomputed { .. }))
        );
        assert!(analyze(&healed.body, &options).is_valid());

        // A body with a small boundary gap gets its tolerances raised.
        let gapped = quad_sheet(
            unit_square(),
            Vector3::new(0.0, 0.0, 2.0e-3),
            Some((1, Vector3::new(0.0, 0.0, 5.0e-4))),
        );
        let healed = heal(&gapped, &options).unwrap();
        assert!(
            !healed
                .report
                .residual
                .iter()
                .any(|defect| matches!(defect, Defect::FaceBoundaryGap { .. }))
        );
        assert!(healed.report.max_deviation >= 2.0e-3);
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
        let volume =
            ocad_topoalgo::solid_volume(&sewn.body, SolidId(0), &Tolerances::spike()).unwrap();
        assert!((volume - 4.0 * (2.0 + 1.0e-4)).abs() < 1e-9, "{volume}");
        assert!(sewn.report.residual.is_empty(), "{:?}", sewn.report);
    }

    #[test]
    fn solids_touching_at_corners_are_sound_and_a_split_corner_is_not() {
        let options = HealingOptions::new(Tolerances::spike());
        let cube = |x: f64| -> Vec<[f64; 3]> {
            (0..8)
                .map(|k| {
                    [
                        x + f64::from(k & 1),
                        f64::from(k >> 1 & 1),
                        f64::from(k >> 2),
                    ]
                })
                .collect()
        };
        let faces = |base: usize| -> Vec<Vec<usize>> {
            [
                [0, 2, 3, 1],
                [4, 5, 7, 6],
                [0, 1, 5, 4],
                [2, 6, 7, 3],
                [0, 4, 6, 2],
                [1, 3, 7, 5],
            ]
            .iter()
            .map(|face| face.iter().map(|k| k + base).collect())
            .collect()
        };
        let corners = [cube(0.0), cube(1.0)].concat();
        let both = polyhedron(&corners, &[faces(0), faces(8)].concat());
        let split = |body: &Body| coincident_vertices(body, options.tolerances.linear).len();
        // One solid holding both boxes, then each a solid of its own.
        assert_eq!(split(&both), 4);
        let mut apart = both.clone();
        let shells = [0, 6].map(|first| {
            let uses = (first..first + 6)
                .map(|face| FaceUse {
                    face: FaceId(face),
                    sense: Sense::Forward,
                })
                .collect();
            apart.add_shell(uses, options.tolerances.linear)
        });
        let mut two = Body::new();
        for vertex in 0..16 {
            two.add_vertex(apart.point(VertexId(vertex)).unwrap());
        }
        for edge in (0..apart.topo().len_edges() as u32).map(EdgeId) {
            let g = apart.edge(edge).unwrap().clone();
            let ends = (apart.topo().edge_start(edge), apart.topo().edge_end(edge));
            two.add_edge(
                ends.0.unwrap(),
                ends.1.unwrap(),
                g.curve,
                g.range,
                g.tolerance,
            )
            .unwrap();
        }
        for face in (0..12).map(FaceId) {
            let g = apart.face(face).unwrap().clone();
            let loops = apart.topo().face_loops(face).unwrap().to_vec();
            two.add_face(loops, g.surface, g.sense, g.tolerance);
        }
        for shell in shells {
            let uses = apart.topo().shell_faces(shell).unwrap().to_vec();
            let shell = two.add_shell(uses, options.tolerances.linear);
            two.add_solid(shell).unwrap();
        }
        assert_eq!(split(&two), 0);
    }

    #[test]
    fn sewing_turns_faces_that_face_inwards() {
        let options = HealingOptions::new(Tolerances::spike());
        for inwards in [vec![1], vec![0, 2, 5], (0..6).collect::<Vec<_>>()] {
            let mut faces = cube_faces();
            for &face in &inwards {
                faces[face].reverse();
            }
            let bodies: Vec<Body> = faces
                .into_iter()
                .map(|corners| quad_sheet(corners, Vector3::zeros(), None))
                .collect();
            let refs: Vec<&Body> = bodies.iter().collect();
            let sewn = sew(&refs, &options).unwrap();
            assert_eq!(sewn.body.topo().len_solids(), 1);
            let volume =
                ocad_topoalgo::solid_volume(&sewn.body, SolidId(0), &Tolerances::spike()).unwrap();
            assert!((volume - 8.0).abs() < 1e-9, "{inwards:?}: {volume}");
            assert!(sewn.report.residual.is_empty(), "{:?}", sewn.report);
        }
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
    #[test]
    fn pcurve_rebuild_adds_missing_replaces_deviant_and_keeps_valid() {
        let options = HealingOptions::new(Tolerances::spike());
        // A clean planar sheet carries no pcurves; rebuild adds one per edge.
        let clean = quad_sheet(unit_square(), Vector3::zeros(), None);
        let repair = rebuild_pcurves(&clean, &options).unwrap();
        assert_eq!(repair.body.face(FaceId(0)).unwrap().pcurves.len(), 4);
        assert!(
            repair
                .report
                .actions
                .iter()
                .any(|action| matches!(action, HealAction::PcurvesRebuilt { rebuilt: 4, .. }))
        );
        let residual = analyze(&repair.body, &options);
        assert!(
            !residual
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::PcurveDeviation { .. })),
            "{:?}",
            residual.defects
        );
        // The rebuilt curve is co-parameterized with the edge: at the edge
        // parameter the uv lifts back onto the 3D edge.
        let edge = EdgeId(0);
        let geometry = repair.body.edge(edge).unwrap();
        let pcurve = repair.body.face_pcurve(FaceId(0), edge).unwrap();
        let surface = &repair.body.face(FaceId(0)).unwrap().surface;
        for fraction in [0.0, 0.25, 0.5, 0.75, 1.0] {
            let t = geometry.range.0 + (geometry.range.1 - geometry.range.0) * fraction;
            let uv = pcurve.curve.point(t);
            let on_surface = surface_point_near(surface, uv.x, uv.y).unwrap();
            let on_edge = geometry.curve.point(t).unwrap();
            assert!(
                (on_surface - on_edge).norm() < 1e-9,
                "pcurve drift at {t}: {on_surface:?} vs {on_edge:?}"
            );
        }
        // A second pass keeps every rebuilt pcurve.
        let again = rebuild_pcurves(&repair.body, &options).unwrap();
        assert!(again.report.actions.is_empty());
        assert_eq!(again.body.face(FaceId(0)).unwrap().pcurves.len(), 4);

        // A deviant pcurve is reported and replaced.
        let mut deviant = Body::new();
        for index in 0..clean.topo().len_vertices() {
            deviant.add_vertex(clean.point(VertexId(index as u32)).unwrap());
        }
        for index in 0..clean.topo().len_edges() {
            let edge = EdgeId(index as u32);
            let geometry = clean.edge(edge).unwrap();
            deviant
                .add_edge(
                    clean.topo().edge_start(edge).unwrap(),
                    clean.topo().edge_end(edge).unwrap(),
                    geometry.curve.clone(),
                    geometry.range,
                    geometry.tolerance,
                )
                .unwrap();
        }
        let face = FaceId(0);
        let loops = clean.topo().face_loops(face).unwrap().to_vec();
        let face_geometry = clean.face(face).unwrap();
        let new_face = deviant.add_face(
            loops,
            face_geometry.surface.clone(),
            face_geometry.sense,
            face_geometry.tolerance,
        );
        let bogus = ocad_geom::Line2::try_new(
            nalgebra::Point2::new(0.0, 5.0),
            nalgebra::Vector2::new(1.0, 0.0),
        )
        .unwrap();
        deviant
            .add_face_pcurve(
                new_face,
                ocad_brep::Pcurve {
                    edge: EdgeId(0),
                    curve: Curve2::Line(bogus),
                    range: deviant.edge(EdgeId(0)).unwrap().range,
                    sense: None,
                },
            )
            .unwrap();
        let _ = new_face;
        for index in 0..clean.topo().len_shells() {
            let shell = ShellId(index as u32);
            let faces = clean.topo().shell_faces(shell).unwrap().to_vec();
            deviant.add_shell(faces, clean.shell_tolerance(shell).unwrap_or(0.0));
        }
        let reported = analyze(&deviant, &options);
        assert!(
            reported.defects.iter().any(|defect| matches!(
                defect,
                Defect::PcurveDeviation {
                    face: FaceId(0),
                    edge: EdgeId(0),
                    ..
                }
            )),
            "{:?}",
            reported.defects
        );
        let repair = rebuild_pcurves(&deviant, &options).unwrap();
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::PcurvesRebuilt {
                rebuilt: 4,
                dropped: 1,
                ..
            }
        )));
        assert_eq!(repair.body.face(FaceId(0)).unwrap().pcurves.len(), 4);
        let residual = analyze(&repair.body, &options);
        assert!(
            !residual
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::PcurveDeviation { .. })),
            "{:?}",
            residual.defects
        );
    }

    #[test]
    fn pcurve_rebuild_unwraps_a_closed_latitude_across_the_cylinder_seam() {
        let options = HealingOptions::new(Tolerances::spike());
        let t = Tolerances::spike();
        let mut body = Body::new();
        let seam = body.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let circle = ocad_geom::Circle3::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
        )
        .unwrap();
        let edge = body
            .add_edge(
                seam,
                seam,
                Curve3::Circle(circle),
                (0.0, std::f64::consts::TAU),
                t.linear,
            )
            .unwrap();
        let cylinder = ocad_geom::Cylinder::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
        )
        .unwrap();
        let face = body.add_face(
            vec![Loop {
                uses: vec![EdgeUse {
                    edge,
                    sense: Sense::Forward,
                }],
            }],
            Surface::Cylinder(cylinder),
            true,
            t.linear,
        );
        body.add_shell(
            vec![FaceUse {
                face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        let repair = rebuild_pcurves(&body, &options).unwrap();
        let pcurve = repair
            .body
            .face_pcurve(face, edge)
            .expect("closed latitude pcurve missing");
        let tau = std::f64::consts::TAU;
        let start = pcurve.curve.point(0.0);
        let mid = pcurve.curve.point(std::f64::consts::PI);
        let end = pcurve.curve.point(tau);
        assert!((start.x - 0.0).abs() < 1e-6, "{start:?}");
        assert!((start.y).abs() < 1e-9, "{start:?}");
        assert!((mid.x - std::f64::consts::PI).abs() < 1e-6, "{mid:?}");
        assert!((end.x - tau).abs() < 1e-6, "{end:?}");
    }

    #[test]
    fn gap_closing_moves_vertices_within_the_tolerance_budget() {
        let options = HealingOptions::new(Tolerances::spike());
        let jitter = Vector3::new(0.0, 0.0, 5.0e-4);
        let jittered = quad_sheet(unit_square(), Vector3::zeros(), Some((1, jitter)));
        assert!(
            analyze(&jittered, &options)
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::EdgeGap { .. }))
        );
        let repair = close_gaps(&jittered, &options).unwrap();
        let moved = repair.body.point(VertexId(1)).unwrap();
        assert!(
            (moved - Point3::new(1.0, 0.0, 0.0)).norm() < 1e-12,
            "moved vertex {moved:?}"
        );
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::GapsClosed {
                moved_vertices: 1,
                ..
            }
        )));
        assert!(
            !analyze(&repair.body, &options)
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::EdgeGap { .. }))
        );

        // A gap larger than the budget is left untouched for tolerance
        // repair instead of dragging the vertex.
        let far = quad_sheet(
            unit_square(),
            Vector3::zeros(),
            Some((1, Vector3::new(0.0, 0.0, 5.0))),
        );
        let repair = close_gaps(&far, &options).unwrap();
        assert!(repair.report.actions.is_empty());
        assert_eq!(
            repair.body.point(VertexId(1)).unwrap(),
            Point3::new(1.0, 0.0, 5.0)
        );
    }

    #[test]
    fn gap_closing_skips_deviations_within_edge_tolerance() {
        let options = HealingOptions::new(Tolerances::spike());
        let jitter = Vector3::new(0.0, 0.0, 5.0e-4);
        let jittered = quad_sheet(unit_square(), Vector3::zeros(), Some((1, jitter)));
        let edge_count = jittered.topo().len_edges();
        let face_count = jittered.topo().len_faces();
        let shell_count = jittered.topo().len_shells();
        let covered = rebuild_body(
            &jittered,
            &vec![1.0e-3; edge_count],
            &vec![1.0e-3; face_count],
            &vec![1.0e-3; shell_count],
            &[],
        )
        .unwrap();
        let repair = close_gaps(&covered, &options).unwrap();
        assert!(repair.report.actions.is_empty());
        let moved = repair.body.point(VertexId(1)).unwrap();
        let expected = Point3::new(1.0, 0.0, 0.0) + jitter;
        assert!((moved - expected).norm() < 1e-12, "moved vertex {moved:?}");
    }

    #[test]
    fn pcurve_rebuild_projects_spline_and_offset_carriers() {
        let options = HealingOptions::new(Tolerances::spike());
        let t = Tolerances::spike();
        let shift = 2.0e-3;
        let spline_at = |z: f64| {
            let controls = vec![
                nalgebra::Vector4::new(0.0, 0.0, z, 1.0),
                nalgebra::Vector4::new(1.0, 0.0, z, 1.0),
                nalgebra::Vector4::new(0.0, 1.0, z, 1.0),
                nalgebra::Vector4::new(1.0, 1.0, z, 1.0),
            ];
            ocad_geom::BSplineSurface::try_new(
                1,
                1,
                vec![0.0, 0.0, 1.0, 1.0],
                vec![0.0, 0.0, 1.0, 1.0],
                controls,
            )
            .unwrap()
        };
        let surfaces = [
            ("spline", Surface::Spline(spline_at(shift))),
            (
                "offset",
                Surface::Offset(Box::new(ocad_brep::OffsetSurface {
                    basis: Surface::Spline(spline_at(0.0)),
                    distance: shift,
                })),
            ),
        ];
        let corners = [
            Point3::new(0.0, 0.0, shift),
            Point3::new(1.0, 0.0, shift),
            Point3::new(1.0, 1.0, shift),
            Point3::new(0.0, 1.0, shift),
        ];
        for (name, surface) in surfaces {
            let mut body = Body::new();
            let mut vertices = Vec::with_capacity(4);
            for &corner in &corners {
                vertices.push(body.add_vertex(corner));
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
            let face = body.add_face(vec![Loop { uses }], surface.clone(), true, t.linear);
            body.add_shell(
                vec![FaceUse {
                    face,
                    sense: Sense::Forward,
                }],
                t.linear,
            );
            let repair = rebuild_pcurves(&body, &options).unwrap();
            assert_eq!(
                repair.body.face(face).unwrap().pcurves.len(),
                4,
                "{name}: pcurves"
            );
            let residual = analyze(&repair.body, &options);
            assert!(
                !residual
                    .defects
                    .iter()
                    .any(|defect| matches!(defect, Defect::PcurveDeviation { .. })),
                "{name}: {:?}",
                residual.defects
            );
            for edge_index in 0..4 {
                let edge = EdgeId(edge_index);
                let geometry = repair.body.edge(edge).unwrap();
                let pcurve = repair.body.face_pcurve(face, edge).unwrap();
                for fraction in [0.0, 0.5, 1.0] {
                    let parameter =
                        geometry.range.0 + (geometry.range.1 - geometry.range.0) * fraction;
                    let uv = pcurve.curve.point(parameter);
                    let on_surface = surface_point_near(&surface, uv.x, uv.y).unwrap();
                    let on_edge = geometry.curve.point(parameter).unwrap();
                    assert!(
                        (on_surface - on_edge).norm() < 1e-6,
                        "{name}: drift at {fraction}: {on_surface:?} vs {on_edge:?}"
                    );
                }
            }
        }
    }
    /// Two planar squares on either side of a thin strip face (width
    /// `epsilon`); the strip's long edges are `e1` (at y = 0) and `e2`
    /// (at y = epsilon).
    fn strip_fixture(epsilon: f64) -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let a = body.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let b = body.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let a2 = body.add_vertex(Point3::new(0.0, epsilon, 0.0));
        let b2 = body.add_vertex(Point3::new(1.0, epsilon, 0.0));
        let c = body.add_vertex(Point3::new(1.0, -1.0, 0.0));
        let d = body.add_vertex(Point3::new(0.0, -1.0, 0.0));
        let c2 = body.add_vertex(Point3::new(1.0, 1.0 + epsilon, 0.0));
        let d2 = body.add_vertex(Point3::new(0.0, 1.0 + epsilon, 0.0));
        let mut edge = |from: Point3<f64>, to: Point3<f64>, start: VertexId, end: VertexId| {
            let delta = to - from;
            let length = delta.norm();
            let line = Line3::try_new(from, delta / length).unwrap();
            body.add_edge(start, end, Curve3::Line(line), (0.0, length), t.linear)
                .unwrap()
        };
        let e1 = edge(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0), a, b);
        let e2 = edge(
            Point3::new(0.0, epsilon, 0.0),
            Point3::new(1.0, epsilon, 0.0),
            a2,
            b2,
        );
        let short_b = edge(
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, epsilon, 0.0),
            b,
            b2,
        );
        let short_a = edge(
            Point3::new(0.0, epsilon, 0.0),
            Point3::new(0.0, 0.0, 0.0),
            a2,
            a,
        );
        let dc = edge(
            Point3::new(0.0, -1.0, 0.0),
            Point3::new(1.0, -1.0, 0.0),
            d,
            c,
        );
        let cb = edge(
            Point3::new(1.0, -1.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            c,
            b,
        );
        let ad = edge(
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.0, -1.0, 0.0),
            a,
            d,
        );
        let b2c2 = edge(
            Point3::new(1.0, epsilon, 0.0),
            Point3::new(1.0, 1.0 + epsilon, 0.0),
            b2,
            c2,
        );
        let c2d2 = edge(
            Point3::new(1.0, 1.0 + epsilon, 0.0),
            Point3::new(0.0, 1.0 + epsilon, 0.0),
            c2,
            d2,
        );
        let d2a2 = edge(
            Point3::new(0.0, 1.0 + epsilon, 0.0),
            Point3::new(0.0, epsilon, 0.0),
            d2,
            a2,
        );
        let plane = Plane::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let mut face = |uses: Vec<EdgeUse>| {
            body.add_face(
                vec![Loop { uses }],
                Surface::Plane(plane.clone()),
                true,
                t.linear,
            )
        };
        let lower = face(vec![
            EdgeUse {
                edge: dc,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: cb,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: e1,
                sense: Sense::Reversed,
            },
            EdgeUse {
                edge: ad,
                sense: Sense::Forward,
            },
        ]);
        let upper = face(vec![
            EdgeUse {
                edge: e2,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: b2c2,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: c2d2,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: d2a2,
                sense: Sense::Forward,
            },
        ]);
        let strip = face(vec![
            EdgeUse {
                edge: e1,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: short_b,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: e2,
                sense: Sense::Reversed,
            },
            EdgeUse {
                edge: short_a,
                sense: Sense::Forward,
            },
        ]);
        body.add_shell(
            vec![
                FaceUse {
                    face: lower,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: upper,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: strip,
                    sense: Sense::Forward,
                },
            ],
            t.linear,
        );
        body
    }

    #[test]
    fn strip_face_merge_joins_neighbours_after_short_collapse() {
        let options = HealingOptions::new(Tolerances::spike());
        let body = strip_fixture(5.0e-10);
        let repair = remove_small_features(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 2);
        assert_eq!(repair.body.topo().len_edges(), 7);
        assert_eq!(repair.body.topo().len_vertices(), 6);
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SmallFeaturesRemoved {
                collapsed_edges: 2,
                removed_faces: 0,
                merged_vertices: 2,
            }
        )));
        assert!(
            repair
                .report
                .actions
                .iter()
                .any(|action| matches!(action, HealAction::StripFacesMerged { faces: 1, .. }))
        );
        let residual = analyze(&repair.body, &options);
        assert!(
            !residual
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::UnmatchedEdgeOrientation { .. })),
            "{:?}",
            residual.defects
        );
        // The shared edge has two uses (it is no longer a free boundary).
        let shared_free = residual
            .defects
            .iter()
            .filter(|defect| matches!(defect, Defect::FreeEdge { .. }))
            .count();
        assert_eq!(shared_free, 6, "{:?}", residual.defects);
    }

    #[test]
    fn strip_face_merge_works_before_short_edge_collapse() {
        let options = HealingOptions {
            short_edge_length: 0.0,
            ..HealingOptions::new(Tolerances::spike())
        };
        let body = strip_fixture(5.0e-10);
        let repair = remove_small_features(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 2);
        assert_eq!(repair.body.topo().len_edges(), 7);
        assert_eq!(repair.body.topo().len_vertices(), 6);
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::StripFacesMerged {
                faces: 1,
                merged_vertices: 2,
            }
        )));
        assert!(
            !repair
                .report
                .actions
                .iter()
                .any(|action| matches!(action, HealAction::SmallFeaturesRemoved { .. }))
        );
        let residual = analyze(&repair.body, &options);
        assert!(
            !residual
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::UnmatchedEdgeOrientation { .. })),
            "{:?}",
            residual.defects
        );
        // The merged endpoints sit at the midpoints of the paired vertices.
        let mut ys: Vec<f64> = (0..repair.body.topo().len_vertices())
            .filter_map(|index| repair.body.point(VertexId(index as u32)).ok().map(|p| p.y))
            .filter(|y| y.abs() < 0.5)
            .collect();
        ys.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert_eq!(ys.len(), 2);
        assert!((ys[0] - 2.5e-10).abs() < 1e-12, "{ys:?}");
        assert!((ys[1] - 2.5e-10).abs() < 1e-12, "{ys:?}");
    }

    #[test]
    fn small_feature_removal_leaves_plain_sheets_alone() {
        let options = HealingOptions::new(Tolerances::spike());
        let sheet = quad_sheet(unit_square(), Vector3::zeros(), None);
        let repair = remove_small_features(&sheet, &options).unwrap();
        assert!(repair.report.actions.is_empty());
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 4);
    }

    #[test]
    fn spot_face_removal_merges_its_vertices_and_drops_the_face() {
        let t = Tolerances::spike();
        let options = HealingOptions {
            short_edge_length: 0.0,
            ..HealingOptions::new(t)
        };
        let sheet = quad_sheet(unit_square(), Vector3::zeros(), None);
        // Copy the sheet into a fresh body and add an isolated point-sized
        // triangular face near (2, 2, 0).
        let mut body = Body::new();
        for index in 0..sheet.topo().len_vertices() {
            body.add_vertex(sheet.point(VertexId(index as u32)).unwrap());
        }
        for index in 0..sheet.topo().len_edges() {
            let edge = EdgeId(index as u32);
            let geometry = sheet.edge(edge).unwrap();
            body.add_edge(
                sheet.topo().edge_start(edge).unwrap(),
                sheet.topo().edge_end(edge).unwrap(),
                geometry.curve.clone(),
                geometry.range,
                geometry.tolerance,
            )
            .unwrap();
        }
        let face = sheet.face(FaceId(0)).unwrap();
        let sheet_face = body.add_face(
            sheet.topo().face_loops(FaceId(0)).unwrap().to_vec(),
            face.surface.clone(),
            face.sense,
            face.tolerance,
        );
        let spot_point = |dx: f64, dy: f64| Point3::new(2.0 + dx, 2.0 + dy, 0.0);
        let corners = [
            spot_point(0.0, 0.0),
            spot_point(5.0e-10, 0.0),
            spot_point(0.0, 5.0e-10),
        ];
        let spot_vertices: Vec<VertexId> = corners
            .iter()
            .map(|point| body.add_vertex(*point))
            .collect();
        let mut spot_uses = Vec::new();
        for index in 0..3 {
            let from = corners[index];
            let to = corners[(index + 1) % 3];
            let delta = to - from;
            let length = delta.norm();
            let line = Line3::try_new(from, delta / length).unwrap();
            let edge = body
                .add_edge(
                    spot_vertices[index],
                    spot_vertices[(index + 1) % 3],
                    Curve3::Line(line),
                    (0.0, length),
                    t.linear,
                )
                .unwrap();
            spot_uses.push(EdgeUse {
                edge,
                sense: Sense::Forward,
            });
        }
        let spot_plane = Plane::try_new(
            Point3::new(2.0, 2.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let spot_face = body.add_face(
            vec![Loop { uses: spot_uses }],
            Surface::Plane(spot_plane),
            true,
            t.linear,
        );
        body.add_shell(
            vec![
                FaceUse {
                    face: sheet_face,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: spot_face,
                    sense: Sense::Forward,
                },
            ],
            t.linear,
        );
        let repair = remove_small_features(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 4);
        assert_eq!(repair.body.topo().len_vertices(), 4);
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SmallFeaturesRemoved {
                collapsed_edges: 3,
                removed_faces: 1,
                merged_vertices: 2,
            }
        )));
        let residual = analyze(&repair.body, &options);
        assert!(
            !residual
                .defects
                .iter()
                .any(|defect| matches!(defect, Defect::SmallFace { .. })),
            "{:?}",
            residual.defects
        );
    }

    // The next five tests port the reference's own GoogleTest scenarios
    // (its healing gtest suite, 2025-2026): the repeated-heal stability
    // regression, the bowtie-wire termination guard, the degenerated
    // pole-edge same-parameter invariant, the near-pole latitude
    // projection, and the disjoint-sheets split-wire crash regression.

    /// Healing the same healthy body repeatedly must not multiply (or
    /// lose) sub-shapes: five rounds keep the sewn cube's counts bit
    /// for bit (the reference's RepeatedPerformDoesNotMultiplyEdges).
    #[test]
    fn repeated_heal_keeps_a_healthy_body_unchanged() {
        let options = HealingOptions::new(Tolerances::spike());
        let faces = cube_faces();
        let sheets: Vec<Body> = faces
            .into_iter()
            .map(|corners| quad_sheet(corners, Vector3::zeros(), None))
            .collect();
        let refs: Vec<&Body> = sheets.iter().collect();
        let cube = sew(&refs, &options).unwrap().body;
        let (faces0, edges0, vertices0) = (
            cube.topo().len_faces(),
            cube.topo().len_edges(),
            cube.topo().len_vertices(),
        );
        assert_eq!((faces0, edges0, vertices0), (6, 12, 8));
        let mut current = cube;
        for iteration in 0..5 {
            let healed = heal(&current, &options).unwrap();
            assert_eq!(
                healed.body.topo().len_faces(),
                faces0,
                "faces at iteration {iteration}"
            );
            assert_eq!(
                healed.body.topo().len_edges(),
                edges0,
                "edges at iteration {iteration}"
            );
            assert_eq!(
                healed.body.topo().len_vertices(),
                vertices0,
                "vertices at iteration {iteration}"
            );
            current = healed.body;
        }
    }

    /// A wire that crosses itself (the bowtie quad the reference heals as
    /// a prism cap) must flow through the chain without hanging or
    /// crashing, and nothing may be dropped: the sheet keeps its one face.
    #[test]
    fn heal_terminates_on_a_self_intersecting_wire_sheet() {
        let options = HealingOptions::new(Tolerances::spike());
        let t = Tolerances::spike();
        // The bowtie order makes the corner-difference frame non
        // orthogonal, so the plane frame is built explicitly.
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ];
        let plane = Plane::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let mut body = Body::new();
        let vertices: Vec<_> = corners
            .iter()
            .map(|corner| body.add_vertex(*corner))
            .collect();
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
        let face = body.add_face(vec![Loop { uses }], Surface::Plane(plane), true, t.linear);
        body.add_shell(
            vec![FaceUse {
                face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        let healed = heal(&body, &options).unwrap();
        assert_eq!(healed.body.topo().len_faces(), 1);
        assert_eq!(healed.body.topo().len_edges(), 4);
        assert_eq!(healed.body.topo().len_vertices(), 4);
    }

    /// A healed sphere keeps its pole edges degenerated (no geometry, one
    /// vertex carrying both ends) and the face's crown volume exact: the
    /// reference's degenerated-edge same-parameter invariant in our terms.
    #[test]
    fn sphere_heal_keeps_pole_edges_degenerated_and_volume_exact() {
        let options = HealingOptions::new(Tolerances::spike());
        let t = Tolerances::spike();
        let sphere = Sphere::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap();
        let mut b = Body::new();
        let north = b.add_vertex(Point3::new(0.0, 0.0, 1.0));
        let south = b.add_vertex(Point3::new(0.0, 0.0, -1.0));
        let e_north = b
            .add_degenerated_edge(north, t.linear)
            .expect("north pole edge");
        let e_south = b
            .add_degenerated_edge(south, t.linear)
            .expect("south pole edge");
        let meridian_a = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let meridian_b = Circle3::try_new(
            Point3::origin(),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(-1.0, 0.0, 0.0),
            1.0,
        )
        .unwrap();
        let seam_up = b
            .add_edge(
                south,
                north,
                Curve3::Circle(meridian_a),
                (0.0, std::f64::consts::PI),
                t.linear,
            )
            .unwrap();
        let seam_down = b
            .add_edge(
                north,
                south,
                Curve3::Circle(meridian_b),
                (0.0, std::f64::consts::PI),
                t.linear,
            )
            .unwrap();
        let face = b.add_face(
            vec![
                Loop {
                    uses: vec![
                        EdgeUse {
                            edge: seam_up,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: seam_down,
                            sense: Sense::Reversed,
                        },
                    ],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: e_north,
                        sense: Sense::Forward,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: e_south,
                        sense: Sense::Forward,
                    }],
                },
            ],
            Surface::Sphere(sphere),
            true,
            t.linear,
        );
        b.add_shell(
            vec![FaceUse {
                face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        let healed = heal(&b, &options).unwrap();
        let body = &healed.body;
        assert_eq!(body.topo().len_faces(), 1);
        assert_eq!(body.topo().len_edges(), 4);
        assert_eq!(body.topo().len_vertices(), 2);
        for index in 0..body.topo().len_edges() {
            let geometry = body.edge(EdgeId(index as u32)).unwrap();
            if geometry.degenerated {
                let (t0, t1) = geometry.range;
                assert_eq!(t0, t1, "degenerated edge {index} keeps a zero range");
                let point = geometry.curve.point(t0).unwrap();
                assert!(
                    ((point.z - 1.0).abs() < 1e-9 || (point.z + 1.0).abs() < 1e-9),
                    "degenerated edge {index} sits on a pole: {point:?}"
                );
            }
        }
        let volume = ocad_topoalgo::face_volume(
            body,
            &FaceUse {
                face: FaceId(0),
                sense: Sense::Forward,
            },
            &t,
        )
        .unwrap();
        assert!(
            (volume - 4.0 * std::f64::consts::PI / 3.0).abs() < 1e-9,
            "{volume}"
        );
    }

    /// A latitude circle one degree from the pole still gains a pcurve
    /// whose samples land on the sphere (the reference's
    /// NearPoleOnSphere projection regression).
    #[test]
    fn pcurve_rebuild_fits_a_latitude_near_the_sphere_pole() {
        let options = HealingOptions::new(Tolerances::spike());
        let t = Tolerances::spike();
        let radius = 10.0;
        let sphere = Sphere::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            radius,
        )
        .unwrap();
        let latitude = std::f64::consts::FRAC_PI_2 - 0.01;
        let center = Point3::new(0.0, 0.0, radius * latitude.sin());
        let circle = Circle3::try_new(
            center,
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            radius * latitude.cos(),
        )
        .unwrap();
        let mut b = Body::new();
        let vertex = b.add_vertex(Point3::new(circle.radius(), 0.0, center.z));
        let edge = b
            .add_edge(
                vertex,
                vertex,
                Curve3::Circle(circle.clone()),
                (0.0, std::f64::consts::TAU),
                t.linear,
            )
            .unwrap();
        let face = b.add_face(
            vec![Loop {
                uses: vec![EdgeUse {
                    edge,
                    sense: Sense::Forward,
                }],
            }],
            Surface::Sphere(sphere.clone()),
            true,
            t.linear,
        );
        b.add_shell(
            vec![FaceUse {
                face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        let repair = rebuild_pcurves(&b, &options).unwrap();
        assert!(
            repair
                .report
                .actions
                .iter()
                .any(|action| matches!(action, HealAction::PcurvesRebuilt { rebuilt: 1, .. })),
            "actions {:?}",
            repair.report.actions
        );
        for step in 0..=8 {
            let angle = std::f64::consts::TAU * step as f64 / 8.0;
            let on_edge = circle.point(angle);
            for pcurve in repair.body.face_pcurves(face, edge) {
                let uv = pcurve.curve.point(angle);
                let on_surface = repair
                    .body
                    .face(face)
                    .unwrap()
                    .surface
                    .point(uv.x, uv.y)
                    .unwrap();
                assert!(
                    (on_edge - on_surface).norm() < 1e-6,
                    "sample {angle}: {on_edge:?} vs {on_surface:?}"
                );
            }
        }
    }

    /// Sewing two disjoint sheets must not crash or weld anything: both
    /// sheets survive apart with all their free edges (the reference's
    /// TwoDisjointFaces split-wire crash regression).
    #[test]
    fn sew_keeps_disjoint_sheets_apart() {
        let options = HealingOptions::new(Tolerances::spike());
        let offset = Vector3::new(5.0, 5.0, 0.0);
        let first = quad_sheet(unit_square(), Vector3::zeros(), None);
        let second = quad_sheet(
            unit_square().map(|corner| corner + offset),
            Vector3::zeros(),
            None,
        );
        let sewn = sew(&[&first, &second], &options).unwrap();
        assert_eq!(sewn.body.topo().len_faces(), 2);
        assert_eq!(sewn.body.topo().len_shells(), 2);
        assert_eq!(sewn.body.topo().len_edges(), 8);
        assert_eq!(sewn.body.topo().len_vertices(), 8);
    }

    /// A periodic cone face bounded by a single closed interpolated wire
    /// (no seam edge) flows through the chain and heals to a valid face:
    /// the reference's NoCrashOnPeriodicConicalSingleWire pair.
    #[test]
    fn periodic_cone_face_with_one_closed_spline_wire_heals_valid() {
        let options = HealingOptions::new(Tolerances::spike());
        let t = Tolerances::spike();
        // The reference's tilted cone: apex (0, 4, -9.1), axis (0, 0.09, -1),
        // semi-angle 0.35 rad, sampled at axial height 0.5.
        let apex = Point3::new(0.0, 4.0, -9.1);
        let axis = Vector3::new(0.0, 0.09, -1.0).normalize();
        let seed = Vector3::new(1.0, 0.0, 0.0);
        let x_dir = (seed - axis * seed.dot(&axis)).normalize();
        let y_dir = axis.cross(&x_dir);
        let cone = Cone::try_new(apex, axis, x_dir, y_dir, 0.35).unwrap();
        let samples: Vec<Vector4<f64>> = (0..8)
            .map(|i| {
                let u = std::f64::consts::TAU * i as f64 / 8.0;
                let p = cone.point(u, 0.5);
                Vector4::new(p.x, p.y, p.z, 1.0)
            })
            .collect();
        // Close the wire: repeat the first sample so the interpolated
        // clamped spline starts and ends at the same point.
        let mut closed = samples.clone();
        closed.push(samples[0]);
        let spline = interpolate_curve_chord(&closed, (0.0, 1.0)).unwrap();
        let start = spline.point(0.0).unwrap();
        let end = spline.point(1.0).unwrap();
        assert!(
            (start - end).norm() < 1e-9,
            "closed wire endpoints {start:?} vs {end:?}"
        );
        let mut b = Body::new();
        let vertex = b.add_vertex(start);
        let edge = b
            .add_edge(
                vertex,
                vertex,
                Curve3::Spline(spline.clone()),
                (0.0, 1.0),
                t.linear,
            )
            .unwrap();
        let face = b.add_face(
            vec![Loop {
                uses: vec![EdgeUse {
                    edge,
                    sense: Sense::Forward,
                }],
            }],
            Surface::Cone(cone.clone()),
            true,
            t.linear,
        );
        b.add_shell(
            vec![FaceUse {
                face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        let healed = heal(&b, &options).unwrap();
        assert_eq!(healed.body.topo().len_faces(), 1);
        // The sheet's one closed boundary edge is a free edge by
        // construction; no other defect may survive the heal.
        let residual = analyze(&healed.body, &options);
        assert!(
            residual
                .defects
                .iter()
                .all(|defect| matches!(defect, Defect::FreeEdge { .. })),
            "{:?}",
            residual.defects
        );
        // The wire keeps its interpolated-spline carrier (the fit's
        // deviation from the exact cone is an interpolation artifact, not
        // a defect) and its closed range.
        let geometry = healed.body.edge(EdgeId(0)).unwrap();
        let Curve3::Spline(_) = &geometry.curve else {
            panic!("the closed wire keeps its spline carrier");
        };
        assert!((geometry.range.1 - geometry.range.0 - 1.0).abs() < 1e-9);
    }
    #[test]
    fn same_domain_rebuild_keeps_loose_edges_and_isolated_vertices() {
        let t = Tolerances::spike();
        let options = HealingOptions::new(t);
        let mut body = quad_sheet(unit_square(), Vector3::zeros(), None);
        let a = body.add_vertex(Point3::new(3.0, 0.0, 0.0));
        let b = body.add_vertex(Point3::new(4.0, 0.0, 0.0));
        let _ = body.add_vertex(Point3::new(5.0, 1.0, 0.0));
        let line = Line3::try_new(Point3::new(3.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0)).unwrap();
        body.add_edge(a, b, Curve3::Line(line), (0.0, 1.0), t.linear)
            .unwrap();
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 5);
        assert_eq!(repair.body.topo().len_vertices(), 7);
        let points: Vec<Point3<f64>> = (0..repair.body.topo().len_vertices())
            .map(|index| {
                repair
                    .body
                    .point(ocad_topo::VertexId(index as u32))
                    .unwrap()
            })
            .collect();
        assert!(
            points
                .iter()
                .any(|point| (point - Point3::new(5.0, 1.0, 0.0)).norm() <= 1e-12)
        );
    }
}
