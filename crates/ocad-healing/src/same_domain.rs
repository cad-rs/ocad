//! Same-domain face and edge unification (H-11): adjacent faces lying on
//! one surface are merged into a single face, cancelling the shared
//! interior edges and rebuilding the boundary loops and pcurves; a merged
//! face that winds around a periodic direction keeps or rebuilds a seam
//! path with one pcurve branch per loop direction, and faces closing a whole
//! spherical or toroidal surface rebuild one seam-bounded fundamental loop —
//! two hemispheres that only share equator rings synthesize the missing
//! meridian seam and keep their pole loops, and torus pieces split along
//! the major angle reuse one shared tube circle as the seam, and cone
//! halves that share generatrices down to the apex reuse one generatrix
//! with the rim chain and the apex pole loops; then edges
//! meeting at a redundant valence-two vertex are merged into one collinear
//! line, co-circular or co-elliptical arc, or a shared spline carrier.
//!
//! Every merge candidate is checked against the surface geometry and the
//! outward normals at the shared edge before the faces are grouped. A group
//! containing degenerated edges other than sphere pole loops, a UV window,
//! a non-manifold boundary or a periodic winding without a valid seam path
//! is left untouched; a partial merge is never committed. Edge merges
//! require the two edges to carry the same faces, lie on one line or
//! circle, continue tangentially through the vertex and have a valid pcurve
//! on every face that carried one.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Point2, Point3, Vector2, Vector3, Vector4};
use ocad_brep::{Body, Curve3, EdgeGeometry, Pcurve, Surface};
use ocad_geom::{Circle2, Circle3, Curve2, Ellipse2, Hyperbola2, Line2, Parabola2};
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, ShellId, SolidId, VertexId};

use crate::{
    HealAction, HealError, HealingOptions, HealingReport, analyze, fit_edge_pcurve,
    pcurve_fit_deviation, project_point_to_surface, u_period, unwrap_u, validate_options,
};

/// A body after same-domain face merging plus its report (H-11).
#[derive(Debug, Clone)]
pub struct SameDomainRepair {
    /// Repaired body (input unchanged).
    pub body: Body,
    /// Findings and actions.
    pub report: HealingReport,
}

struct FaceMeta {
    eligible: bool,
    shells: Vec<(ShellId, Sense)>,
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

struct SourceUse {
    edge: EdgeId,
    sense: Sense,
    face: FaceId,
    outer: bool,
}

struct MergedFace {
    surface: Surface,
    sense: bool,
    tolerance: f64,
    loops: Vec<Loop>,
    outer: Vec<bool>,
    pcurves: Vec<Pcurve>,
    max_deviation: f64,
    /// Topology synthesized by the plan (the whole-sphere meridian seam):
    /// ids live beyond the source body's ranges and resolve during the
    /// rebuild.
    new_vertices: Vec<(VertexId, Point3<f64>)>,
    new_edges: Vec<NewEdgeSpec>,
}

/// One edge a plan synthesized: geometry plus the endpoints (either source
/// vertices reused from pole loops, or ids from the same synthesized batch).
struct NewEdgeSpec {
    edge: EdgeId,
    start: VertexId,
    end: VertexId,
    curve: Curve3,
    range: (f64, f64),
    tolerance: f64,
}

/// Allocates ids beyond the source body's ranges for topology a plan
/// synthesizes; the rebuild turns them into real ids through the maps.
struct SyntheticIds {
    vertex: u32,
    edge: u32,
}

impl SyntheticIds {
    fn take_vertex(&mut self) -> VertexId {
        let id = VertexId(self.vertex);
        self.vertex += 1;
        id
    }

    fn take_edge(&mut self) -> EdgeId {
        let id = EdgeId(self.edge);
        self.edge += 1;
        id
    }
}

struct MergedGroup {
    representative: FaceId,
    members: Vec<FaceId>,
    face: MergedFace,
    internal_edges: BTreeSet<EdgeId>,
}

struct CycleMeasure {
    outer: bool,
    wraps: bool,
    winding: i64,
    total_u: f64,
    samples: Vec<Point2<f64>>,
}

struct PeriodicSeamPlan {
    loops: Vec<Loop>,
    outer: Vec<bool>,
    pcurves: Vec<Pcurve>,
    kept_edges: BTreeSet<EdgeId>,
    max_deviation: f64,
    new_vertices: Vec<(VertexId, Point3<f64>)>,
    new_edges: Vec<NewEdgeSpec>,
}

/// Merges adjacent faces lying on the same underlying surface (H-11).
///
/// Two faces are same-domain when they share an edge, carry geometrically
/// equivalent surfaces and have the same outward normal along that edge.
/// Merging removes the shared interior edges, reassembles the remaining
/// boundary into loops, classifies outer loops against holes, and keeps or
/// rebuilds the pcurves on the merged surface. A merged face winding around
/// a periodic analytic surface reconstructs a seam path through internal or
/// existing seam edges and attaches one pcurve branch per loop direction; a
/// group closing a whole sphere or torus rebuilds a single seam-bounded
/// fundamental loop instead of an empty boundary — hemispheres that only
/// share equator rings get a synthesized meridian seam with reused pole
/// vertices. Faces with degenerated edges other than sphere pole loops, a
/// rectangular UV window or non-manifold boundaries are left as they are; a
/// group is merged only when its result is topologically valid.
pub fn unify_same_domain(
    body: &Body,
    options: &HealingOptions,
) -> Result<SameDomainRepair, HealError> {
    unify(body, options, None)
}

/// [`unify_same_domain`] for planes and straight edges alone: nothing is
/// recognized, and curved faces and edges stay as they are. Only a wall that
/// the start of its closed profile cuts in two is made one again.
pub fn unify_planar_faces(
    body: &Body,
    options: &HealingOptions,
) -> Result<SameDomainRepair, HealError> {
    match crate::seams::begun_elsewhere(body) {
        Some((body, walls)) => unify(&body, options, Some(&walls)),
        None => unify(body, options, Some(&BTreeSet::new())),
    }
}

/// Merges every kind of face, or only planes and `walls`.
fn unify(
    body: &Body,
    options: &HealingOptions,
    walls: Option<&BTreeSet<FaceId>>,
) -> Result<SameDomainRepair, HealError> {
    let planar = walls.is_some();
    validate_options(options)?;
    let straight_but_at = walls.map(|walls| seam_ends(body, walls));
    let t = options.tolerances;
    let defects = analyze(body, options).defects;
    let recognized = if planar {
        None
    } else {
        Some(crate::recognize::recognize_analytic(body, options)?)
    };
    let recognized_surfaces = recognized.as_ref().map_or(0, |r| r.surfaces);
    let recognized_curves = recognized.as_ref().map_or(0, |r| r.curves);
    let recognized_deviation = recognized.as_ref().map_or(0.0, |r| r.max_deviation);
    let body = recognized.as_ref().map_or(body, |r| &r.body);
    let topo = body.topo();
    let face_count = topo.len_faces();

    let mut shell_uses: Vec<Vec<(ShellId, Sense)>> = vec![Vec::new(); face_count];
    for shell_index in 0..topo.len_shells() {
        let shell = ShellId(shell_index as u32);
        let Some(uses) = topo.shell_faces(shell) else {
            continue;
        };
        for use_ in uses {
            if let Some(entry) = shell_uses.get_mut(use_.face.0 as usize) {
                entry.push((shell, use_.sense));
            }
        }
    }
    for uses in &mut shell_uses {
        uses.sort_by_key(|(shell, _)| shell.0);
    }

    let mut meta: Vec<FaceMeta> = Vec::with_capacity(face_count);
    for (index, shells) in shell_uses.iter().enumerate() {
        let face = FaceId(index as u32);
        let geometry = body.face(face);
        let loops = topo.face_loops(face);
        let mut eligible = geometry.is_ok() && loops.is_some_and(|lp| !lp.is_empty());
        if let (Ok(geometry), Some(loops)) = (geometry, loops) {
            if geometry.window.is_some()
                || walls.is_some_and(|walls| {
                    !matches!(geometry.surface, Surface::Plane(_)) && !walls.contains(&face)
                })
            {
                eligible = false;
            }
            let periodic = u_period(&geometry.surface) > 0.0;
            let mut loop_edges: BTreeMap<EdgeId, Vec<(usize, Sense)>> = BTreeMap::new();
            for (loop_index, lp) in loops.iter().enumerate() {
                for use_ in &lp.uses {
                    loop_edges
                        .entry(use_.edge)
                        .or_default()
                        .push((loop_index, use_.sense));
                    let Ok(edge_geometry) = body.edge(use_.edge) else {
                        eligible = false;
                        continue;
                    };
                    // A degenerated edge only joins a group as a pole loop
                    // (a sphere's latitude end or a cone's apex); any other
                    // collapse keeps the face out.
                    if edge_geometry.degenerated
                        && !surface_pole_vertex(body, use_.edge, &geometry.surface, t)
                    {
                        eligible = false;
                    }
                }
            }
            for uses in loop_edges.values() {
                match uses.as_slice() {
                    [_] => {}
                    [(first_loop, first_sense), (second_loop, second_sense)]
                        if periodic && first_loop == second_loop && first_sense != second_sense => {
                    }
                    _ => eligible = false,
                }
            }
        }
        let duplicate_shell = shells.windows(2).any(|pair| pair[0].0 == pair[1].0);
        if duplicate_shell {
            eligible = false;
        }
        meta.push(FaceMeta {
            eligible,
            shells: shells.clone(),
        });
    }

    let mut edge_uses: BTreeMap<EdgeId, Vec<(FaceId, Sense)>> = BTreeMap::new();
    for index in 0..face_count {
        let face = FaceId(index as u32);
        let Some(loops) = topo.face_loops(face) else {
            continue;
        };
        for lp in loops {
            for use_ in &lp.uses {
                edge_uses
                    .entry(use_.edge)
                    .or_default()
                    .push((face, use_.sense));
            }
        }
    }

    let mut dsu = Dsu::new(face_count);
    let normal_cos = 1.0 - t.angular.max(1.0e-9);
    for (&edge, uses) in &edge_uses {
        if uses.len() != 2 {
            continue;
        }
        let (first, second) = (uses[0], uses[1]);
        if first.0 == second.0 || first.1 == second.1 {
            continue;
        }
        let (fa, fb) = (first.0.0 as usize, second.0.0 as usize);
        if !meta[fa].eligible || !meta[fb].eligible {
            continue;
        }
        if meta[fa].shells != meta[fb].shells {
            continue;
        }
        let (ga, gb) = match (body.face(first.0), body.face(second.0)) {
            (Ok(a), Ok(b)) => (a, b),
            _ => continue,
        };
        if !surfaces_same_domain(&ga.surface, &gb.surface, &t) {
            continue;
        }
        let Ok(edge_geometry) = body.edge(edge) else {
            continue;
        };
        if edge_geometry.degenerated {
            continue;
        }
        let mid = 0.5 * (edge_geometry.range.0 + edge_geometry.range.1);
        let Ok(point) = edge_geometry.curve.point(mid) else {
            continue;
        };
        let (Some(na), Some(nb)) = (
            outward_normal_at(body, first.0, point),
            outward_normal_at(body, second.0, point),
        ) else {
            continue;
        };
        if na.dot(&nb) < normal_cos {
            continue;
        }
        dsu.union(fa, fb);
    }

    let mut grouped: BTreeMap<usize, Vec<FaceId>> = BTreeMap::new();
    for index in 0..face_count {
        let root = dsu.find(index);
        grouped.entry(root).or_default().push(FaceId(index as u32));
    }
    let groups: Vec<Vec<FaceId>> = grouped
        .into_values()
        .filter(|members| members.len() > 1)
        .collect();

    let mut merged_at: BTreeMap<FaceId, MergedFace> = BTreeMap::new();
    let mut group_rep: Vec<Option<FaceId>> = vec![None; face_count];
    let mut removed_edges: BTreeSet<EdgeId> = BTreeSet::new();
    let mut faces_merged = 0usize;
    let mut max_deviation = recognized_deviation;
    let mut synthetic = SyntheticIds {
        vertex: topo.len_vertices() as u32,
        edge: topo.len_edges() as u32,
    };
    for members in &groups {
        let Some(group) = merge_group(body, members, &edge_uses, &mut synthetic, options)? else {
            continue;
        };
        faces_merged += group.members.len() - 1;
        max_deviation = max_deviation.max(group.face.max_deviation);
        removed_edges.extend(group.internal_edges.iter().copied());
        for &member in &group.members {
            group_rep[member.0 as usize] = Some(group.representative);
        }
        merged_at.insert(group.representative, group.face);
    }

    let merged_members: BTreeSet<FaceId> = group_rep
        .iter()
        .enumerate()
        .filter_map(|(index, rep)| {
            rep.and_then(|repo| (repo != FaceId(index as u32)).then_some(FaceId(index as u32)))
        })
        .collect();

    let mut face_edges: BTreeSet<EdgeId> = BTreeSet::new();
    for index in 0..face_count {
        let face = FaceId(index as u32);
        if let Some(loops) = topo.face_loops(face) {
            for lp in loops {
                for use_ in &lp.uses {
                    face_edges.insert(use_.edge);
                }
            }
        }
    }
    let mut used_edges: BTreeSet<EdgeId> = BTreeSet::new();
    for index in 0..face_count {
        let face = FaceId(index as u32);
        if merged_members.contains(&face) {
            continue;
        }
        if let Some(merged) = merged_at.get(&face) {
            for lp in &merged.loops {
                for use_ in &lp.uses {
                    used_edges.insert(use_.edge);
                }
            }
            continue;
        }
        if let Some(loops) = topo.face_loops(face) {
            for lp in loops {
                for use_ in &lp.uses {
                    used_edges.insert(use_.edge);
                }
            }
        }
    }
    // Edges no face references (loose wireframe geometry carried in the
    // same body) survive the face rebuild untouched.
    for index in 0..topo.len_edges() {
        let edge = EdgeId(index as u32);
        if !face_edges.contains(&edge) {
            used_edges.insert(edge);
        }
    }

    let mut used_vertices: BTreeSet<VertexId> = BTreeSet::new();
    for &edge in &used_edges {
        // Plan-synthesized edges carry no source topology; their endpoints
        // come from the plans below.
        if edge.0 as usize >= topo.len_edges() {
            continue;
        }
        let start = topo
            .edge_start(edge)
            .ok_or(HealError::Missing("edge start"))?;
        let end = topo.edge_end(edge).ok_or(HealError::Missing("edge end"))?;
        used_vertices.insert(start);
        used_vertices.insert(end);
    }
    // Isolated vertices (loose point geometry) have no edge to pull them
    // into the rebuild; keep them explicitly.
    let mut edge_endpoints: BTreeSet<VertexId> = BTreeSet::new();
    for index in 0..topo.len_edges() {
        let edge = EdgeId(index as u32);
        if let Some(start) = topo.edge_start(edge) {
            edge_endpoints.insert(start);
        }
        if let Some(end) = topo.edge_end(edge) {
            edge_endpoints.insert(end);
        }
    }
    for index in 0..topo.len_vertices() {
        let vertex = VertexId(index as u32);
        if !edge_endpoints.contains(&vertex) {
            used_vertices.insert(vertex);
        }
    }

    let mut out = Body::new();
    let mut vertex_map: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    for &vertex in &used_vertices {
        let point = body
            .point(vertex)
            .map_err(|_| HealError::Missing("vertex point"))?;
        let tolerance = body.vertex_tolerance(vertex).unwrap_or(0.0);
        vertex_map.insert(vertex, out.add_vertex_with_tolerance(point, tolerance));
    }
    for merged in merged_at.values() {
        for &(vertex, point) in &merged.new_vertices {
            if vertex_map.contains_key(&vertex) {
                continue;
            }
            vertex_map.insert(vertex, out.add_vertex(point));
        }
    }
    let mut edge_map: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    for &edge in &used_edges {
        if edge.0 as usize >= topo.len_edges() {
            continue;
        }
        let geometry = body
            .edge(edge)
            .map_err(|_| HealError::Missing("edge geometry"))?;
        let start_old = topo
            .edge_start(edge)
            .ok_or(HealError::Missing("edge start"))?;
        let end_old = topo.edge_end(edge).ok_or(HealError::Missing("edge end"))?;
        let start = *vertex_map
            .get(&start_old)
            .ok_or(HealError::Rebuild("vertex map"))?;
        let end = *vertex_map
            .get(&end_old)
            .ok_or(HealError::Rebuild("vertex map"))?;
        let new_edge = if geometry.degenerated {
            out.add_degenerated_edge(start, geometry.tolerance)
                .ok_or(HealError::Rebuild("degenerated edge"))?
        } else {
            out.add_edge(
                start,
                end,
                geometry.curve.clone(),
                geometry.range,
                geometry.tolerance,
            )
            .ok_or(HealError::Rebuild("edge"))?
        };
        edge_map.insert(edge, new_edge);
    }
    for merged in merged_at.values() {
        for spec in &merged.new_edges {
            let start = *vertex_map
                .get(&spec.start)
                .ok_or(HealError::Rebuild("synthesized edge start"))?;
            let end = *vertex_map
                .get(&spec.end)
                .ok_or(HealError::Rebuild("synthesized edge end"))?;
            let new_edge = out
                .add_edge(start, end, spec.curve.clone(), spec.range, spec.tolerance)
                .ok_or(HealError::Rebuild("synthesized edge"))?;
            edge_map.insert(spec.edge, new_edge);
        }
    }

    let mut face_map: Vec<Option<FaceId>> = vec![None; face_count];
    for index in 0..face_count {
        let face = FaceId(index as u32);
        if merged_members.contains(&face) {
            let rep = group_rep[index].ok_or(HealError::Rebuild("merged group"))?;
            face_map[index] = face_map[rep.0 as usize];
            continue;
        }
        if let Some(merged) = merged_at.get(&face) {
            let mut loops = Vec::with_capacity(merged.loops.len());
            for lp in &merged.loops {
                let mut uses = Vec::with_capacity(lp.uses.len());
                for use_ in &lp.uses {
                    let edge = *edge_map
                        .get(&use_.edge)
                        .ok_or(HealError::Rebuild("merged edge map"))?;
                    uses.push(EdgeUse {
                        edge,
                        sense: use_.sense,
                    });
                }
                loops.push(Loop { uses });
            }
            let new_face = out.add_face(
                loops,
                merged.surface.clone(),
                merged.sense,
                merged.tolerance,
            );
            out.set_face_window(new_face, None)
                .map_err(|_| HealError::Rebuild("face window"))?;
            out.set_face_outer(new_face, merged.outer.clone())
                .map_err(|_| HealError::Rebuild("face outer bounds"))?;
            for pcurve in &merged.pcurves {
                let edge = *edge_map
                    .get(&pcurve.edge)
                    .ok_or(HealError::Rebuild("merged pcurve edge map"))?;
                let mut mapped = pcurve.clone();
                mapped.edge = edge;
                out.add_face_pcurve(new_face, mapped)
                    .map_err(|_| HealError::Rebuild("merged face pcurve"))?;
            }
            face_map[index] = Some(new_face);
            continue;
        }
        let geometry = body
            .face(face)
            .map_err(|_| HealError::Missing("face geometry"))?;
        let loops = topo
            .face_loops(face)
            .ok_or(HealError::Missing("face loops"))?;
        let mut mapped_loops = Vec::with_capacity(loops.len());
        for lp in loops {
            let mut uses = Vec::with_capacity(lp.uses.len());
            for use_ in &lp.uses {
                let edge = *edge_map
                    .get(&use_.edge)
                    .ok_or(HealError::Rebuild("edge map"))?;
                uses.push(EdgeUse {
                    edge,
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
        out.set_face_window(new_face, geometry.window)
            .map_err(|_| HealError::Rebuild("face window"))?;
        out.set_face_outer(new_face, geometry.outer.clone())
            .map_err(|_| HealError::Rebuild("face outer bounds"))?;
        for pcurve in &geometry.pcurves {
            if let Some(&edge) = edge_map.get(&pcurve.edge) {
                let mut mapped = pcurve.clone();
                mapped.edge = edge;
                out.add_face_pcurve(new_face, mapped)
                    .map_err(|_| HealError::Rebuild("face pcurve"))?;
            }
        }
        face_map[index] = Some(new_face);
    }

    for shell_index in 0..topo.len_shells() {
        let shell = ShellId(shell_index as u32);
        let faces = topo
            .shell_faces(shell)
            .ok_or(HealError::Missing("shell faces"))?;
        let mut mapped: Vec<FaceUse> = Vec::with_capacity(faces.len());
        for use_ in faces {
            let new_face = face_map
                .get(use_.face.0 as usize)
                .copied()
                .flatten()
                .ok_or(HealError::Rebuild("shell face map"))?;
            let mapped_use = FaceUse {
                face: new_face,
                sense: use_.sense,
            };
            if !mapped.contains(&mapped_use) {
                mapped.push(mapped_use);
            }
        }
        let tolerance = body.shell_tolerance(shell).unwrap_or(t.linear);
        out.add_shell(mapped, tolerance);
    }
    for solid_index in 0..topo.len_solids() {
        let solid = SolidId(solid_index as u32);
        let data = body.solid(solid).map_err(|_| HealError::Missing("solid"))?;
        out.add_solid_with_voids(data.shell, data.voids)
            .ok_or(HealError::Rebuild("solid"))?;
    }
    out.orientation = body.orientation;

    let (out, edge_stats) = merge_redundant_edges(&out, options, straight_but_at.as_deref())?;
    max_deviation = max_deviation.max(edge_stats.max_deviation);
    let residual = analyze(&out, options).defects;
    let mut actions = Vec::new();
    if faces_merged > 0 || !removed_edges.is_empty() {
        actions.push(HealAction::SameDomainUnified {
            faces_merged,
            edges_removed: removed_edges.len(),
        });
    }
    if edge_stats.edges_merged > 0 {
        actions.push(HealAction::RedundantEdgesMerged {
            edges_merged: edge_stats.edges_merged,
            vertices_removed: edge_stats.vertices_removed,
        });
    }
    if recognized_surfaces > 0 || recognized_curves > 0 {
        actions.push(HealAction::AnalyticRecognized {
            surfaces: recognized_surfaces,
            curves: recognized_curves,
        });
    }
    Ok(SameDomainRepair {
        body: out,
        report: HealingReport {
            defects,
            actions,
            residual,
            max_deviation,
        },
    })
}

fn merge_group(
    body: &Body,
    members: &[FaceId],
    edge_uses: &BTreeMap<EdgeId, Vec<(FaceId, Sense)>>,
    synthetic: &mut SyntheticIds,
    options: &HealingOptions,
) -> Result<Option<MergedGroup>, HealError> {
    let t = options.tolerances;
    let topo = body.topo();
    let representative = members[0];
    let rep_geometry = body
        .face(representative)
        .map_err(|_| HealError::Missing("face geometry"))?;
    let rep_surface = rep_geometry.surface.clone();

    let mut counts: BTreeMap<EdgeId, Vec<(FaceId, Sense)>> = BTreeMap::new();
    let mut records: Vec<SourceUse> = Vec::new();
    let mut tolerance = rep_geometry.tolerance;
    for &face in members {
        let geometry = body
            .face(face)
            .map_err(|_| HealError::Missing("face geometry"))?;
        tolerance = tolerance.max(geometry.tolerance);
        let loops = topo
            .face_loops(face)
            .ok_or(HealError::Missing("face loops"))?;
        for (loop_index, lp) in loops.iter().enumerate() {
            let outer = geometry
                .outer
                .get(loop_index)
                .copied()
                .unwrap_or(loop_index == 0);
            for use_ in &lp.uses {
                counts
                    .entry(use_.edge)
                    .or_default()
                    .push((face, use_.sense));
                records.push(SourceUse {
                    edge: use_.edge,
                    sense: use_.sense,
                    face,
                    outer,
                });
            }
        }
    }

    let mut internal: BTreeSet<EdgeId> = BTreeSet::new();
    let mut member_seams: BTreeSet<EdgeId> = BTreeSet::new();
    for (&edge, uses) in &counts {
        match uses.len() {
            1 => {}
            2 => {
                if uses[0].0 == uses[1].0 {
                    if uses[0].1 == uses[1].1 {
                        return Ok(None);
                    }
                    member_seams.insert(edge);
                } else {
                    if uses[0].1 == uses[1].1 {
                        return Ok(None);
                    }
                    internal.insert(edge);
                }
            }
            _ => return Ok(None),
        }
    }
    if internal.is_empty() {
        return Ok(None);
    }

    let surviving: Vec<usize> = (0..records.len())
        .filter(|index| {
            let edge = records[*index].edge;
            !internal.contains(&edge) && !member_seams.contains(&edge)
        })
        .collect();
    let surviving_poles: Vec<EdgeId> = surviving
        .iter()
        .filter(|&index| {
            body.edge(records[*index].edge)
                .is_ok_and(|geometry| geometry.degenerated)
        })
        .map(|&index| records[index].edge)
        .collect();
    let survivors_are_poles = !surviving.is_empty() && surviving_poles.len() == surviving.len();
    if surviving.is_empty() || survivors_are_poles {
        let Some(plan) = closed_surface_plan(
            body,
            &rep_surface,
            &internal,
            &member_seams,
            &surviving_poles,
            edge_uses,
            synthetic,
            options,
        ) else {
            return Ok(None);
        };
        let mut remaining = internal.clone();
        for edge in &plan.kept_edges {
            remaining.remove(edge);
        }
        return Ok(Some(MergedGroup {
            representative,
            members: members.to_vec(),
            face: MergedFace {
                surface: rep_surface,
                sense: rep_geometry.sense,
                tolerance,
                loops: plan.loops,
                outer: plan.outer,
                pcurves: plan.pcurves,
                max_deviation: plan.max_deviation,
                new_vertices: plan.new_vertices,
                new_edges: plan.new_edges,
            },
            internal_edges: remaining,
        }));
    }
    // A cone group whose surviving boundary is one rim chain plus optional
    // apex pole loops closes into a single seam-bounded cone face; other
    // cone shapes keep the generic paths below.
    if let Surface::Cone(_) = rep_surface {
        if !surviving.is_empty() {
            if let Some(plan) = closed_cone_plan(
                body,
                &rep_surface,
                &internal,
                &surviving,
                &records,
                edge_uses,
                options,
            ) {
                let mut remaining = internal.clone();
                for edge in &plan.kept_edges {
                    remaining.remove(edge);
                }
                return Ok(Some(MergedGroup {
                    representative,
                    members: members.to_vec(),
                    face: MergedFace {
                        surface: rep_surface,
                        sense: rep_geometry.sense,
                        tolerance,
                        loops: plan.loops,
                        outer: plan.outer,
                        pcurves: plan.pcurves,
                        max_deviation: plan.max_deviation,
                        new_vertices: plan.new_vertices,
                        new_edges: plan.new_edges,
                    },
                    internal_edges: remaining,
                }));
            }
        }
    }
    // A boundary mixing pole loops with real edges never chains into valid
    // cycles; leave the group alone.
    if !surviving_poles.is_empty() {
        return Ok(None);
    }

    let mut ends: BTreeMap<usize, (VertexId, VertexId)> = BTreeMap::new();
    let mut closed: BTreeSet<usize> = BTreeSet::new();
    for &index in &surviving {
        let edge = records[index].edge;
        let start = topo
            .edge_start(edge)
            .ok_or(HealError::Missing("edge start"))?;
        let end = topo.edge_end(edge).ok_or(HealError::Missing("edge end"))?;
        let (from, to) = if records[index].sense.is_forward() {
            (start, end)
        } else {
            (end, start)
        };
        ends.insert(index, (from, to));
        if from == to {
            closed.insert(index);
        }
    }

    for &index in &closed {
        let (vertex, _) = ends[&index];
        let touches_other = surviving.iter().any(|&other| {
            other != index && {
                let (from, to) = ends[&other];
                from == vertex || to == vertex
            }
        });
        if touches_other {
            return Ok(None);
        }
    }

    let mut outgoing: BTreeMap<VertexId, Vec<usize>> = BTreeMap::new();
    let mut incoming: BTreeMap<VertexId, usize> = BTreeMap::new();
    for &index in &surviving {
        if closed.contains(&index) {
            continue;
        }
        let (from, to) = ends[&index];
        outgoing.entry(from).or_default().push(index);
        *incoming.entry(to).or_insert(0) += 1;
    }
    let mut vertices: BTreeSet<VertexId> = BTreeSet::new();
    vertices.extend(outgoing.keys().copied());
    vertices.extend(incoming.keys().copied());
    let mut next_at: BTreeMap<VertexId, usize> = BTreeMap::new();
    for vertex in vertices {
        let outs = outgoing.get(&vertex).map(Vec::as_slice).unwrap_or(&[]);
        let ins = incoming.get(&vertex).copied().unwrap_or(0);
        if outs.len() != 1 || ins != 1 {
            return Ok(None);
        }
        next_at.insert(vertex, outs[0]);
    }

    let mut visited: BTreeSet<usize> = BTreeSet::new();
    let mut cycles: Vec<Vec<usize>> = Vec::new();
    for &index in &closed {
        visited.insert(index);
        cycles.push(vec![index]);
    }
    for &seed in &surviving {
        if visited.contains(&seed) {
            continue;
        }
        let mut cycle: Vec<usize> = Vec::new();
        let mut current = seed;
        loop {
            if !visited.insert(current) {
                return Ok(None);
            }
            cycle.push(current);
            let (_, to) = ends[&current];
            let Some(&next) = next_at.get(&to) else {
                return Ok(None);
            };
            if next == seed {
                break;
            }
            if visited.contains(&next) {
                return Ok(None);
            }
            current = next;
        }
        cycles.push(cycle);
    }
    if visited.len() != surviving.len() {
        return Ok(None);
    }
    cycles.sort_by_key(|cycle| cycle.iter().copied().min().unwrap_or(usize::MAX));

    let mut measures = Vec::with_capacity(cycles.len());
    for cycle in &cycles {
        let source_outer = cycle.iter().any(|&index| records[index].outer);
        measures.push(measure_cycle(
            body,
            &rep_surface,
            rep_geometry.sense,
            cycle,
            &records,
            source_outer,
        ));
    }
    let wrapping: Vec<usize> = measures
        .iter()
        .enumerate()
        .filter_map(|(index, measure)| measure.wraps.then_some(index))
        .collect();
    let (loops, outer_flags, seam_pcurves, seam_deviation, internal_edges) = if wrapping.is_empty()
    {
        let mut loops = Vec::with_capacity(cycles.len());
        let mut outer_flags = Vec::with_capacity(cycles.len());
        for (cycle, measure) in cycles.iter().zip(&measures) {
            let uses = cycle
                .iter()
                .map(|&index| EdgeUse {
                    edge: records[index].edge,
                    sense: records[index].sense,
                })
                .collect();
            loops.push(Loop { uses });
            outer_flags.push(measure.outer);
        }
        if !outer_flags.iter().any(|&outer| outer) {
            if let Some(first) = outer_flags.first_mut() {
                *first = true;
            }
        }
        (loops, outer_flags, Vec::new(), 0.0f64, internal)
    } else {
        let Some(plan) = periodic_seam_plan(
            body,
            &rep_surface,
            &cycles,
            &records,
            &ends,
            &measures,
            &internal,
            &member_seams,
            edge_uses,
            options,
        ) else {
            // A boundary loop winding around a periodic direction needs a
            // reconstructed seam; leave the group unmerged when no valid
            // seam path exists.
            return Ok(None);
        };
        let mut remaining = internal.clone();
        for edge in &plan.kept_edges {
            remaining.remove(edge);
        }
        (
            plan.loops,
            plan.outer,
            plan.pcurves,
            plan.max_deviation,
            remaining,
        )
    };

    let mut pcurves: Vec<Pcurve> = seam_pcurves;
    let mut max_deviation = seam_deviation;
    for &index in &surviving {
        let record = &records[index];
        let geometry = body
            .face(record.face)
            .map_err(|_| HealError::Missing("face geometry"))?;
        let existing: Vec<&Pcurve> = geometry
            .pcurves
            .iter()
            .filter(|pcurve| pcurve.edge == record.edge)
            .collect();
        if existing.is_empty() {
            continue;
        }
        if geometry.surface == rep_surface {
            pcurves.extend(existing.into_iter().cloned());
            continue;
        }
        let edge_geometry = body
            .edge(record.edge)
            .map_err(|_| HealError::Missing("edge geometry"))?;
        let Some(fit) = fit_edge_pcurve(edge_geometry, &rep_surface, t.linear) else {
            return Ok(None);
        };
        let allowed = t.linear.max(edge_geometry.tolerance);
        if !fit.deviation.is_finite() || fit.deviation > allowed {
            return Ok(None);
        }
        max_deviation = max_deviation.max(fit.deviation);
        pcurves.push(Pcurve {
            edge: record.edge,
            curve: fit.curve,
            range: edge_geometry.range,
            sense: None,
        });
    }

    Ok(Some(MergedGroup {
        representative,
        members: members.to_vec(),
        face: MergedFace {
            surface: rep_surface,
            sense: rep_geometry.sense,
            tolerance,
            loops,
            outer: outer_flags,
            pcurves,
            max_deviation,
            new_vertices: Vec::new(),
            new_edges: Vec::new(),
        },
        internal_edges,
    }))
}

struct EdgeMergeStats {
    edges_merged: usize,
    vertices_removed: usize,
    max_deviation: f64,
}

struct MergedEdgeSpec {
    curve: Curve3,
    range: (f64, f64),
    start: VertexId,
    end: VertexId,
    tolerance: f64,
    deviation: f64,
}

struct EdgePair {
    vertex: VertexId,
    first: EdgeId,
    second: EdgeId,
    spec: MergedEdgeSpec,
}

struct FaceUpdate {
    loops: Vec<Loop>,
    new_pcurve: Option<(Curve2, f64)>,
}

fn edge_face_uses(body: &Body) -> BTreeMap<EdgeId, Vec<(FaceId, Sense)>> {
    let topo = body.topo();
    let mut uses: BTreeMap<EdgeId, Vec<(FaceId, Sense)>> = BTreeMap::new();
    for face_index in 0..topo.len_faces() {
        let face = FaceId(face_index as u32);
        let Some(loops) = topo.face_loops(face) else {
            continue;
        };
        for lp in loops {
            for use_ in &lp.uses {
                uses.entry(use_.edge).or_default().push((face, use_.sense));
            }
        }
    }
    uses
}

fn oriented_use_ends(
    body: &Body,
    edge: EdgeId,
    sense: Sense,
) -> Result<(VertexId, VertexId), HealError> {
    let topo = body.topo();
    let start = topo
        .edge_start(edge)
        .ok_or(HealError::Missing("edge start"))?;
    let end = topo.edge_end(edge).ok_or(HealError::Missing("edge end"))?;
    Ok(if sense.is_forward() {
        (start, end)
    } else {
        (end, start)
    })
}

/// Where the seams between two of the walls end: the edges that go on past
/// them there were parted by nothing else.
fn seam_ends(body: &Body, walls: &BTreeSet<FaceId>) -> Vec<Point3<f64>> {
    let topo = body.topo();
    edge_face_uses(body)
        .iter()
        .filter(|(_, uses)| match uses.as_slice() {
            [(a, _), (b, _)] => a != b && walls.contains(a) && walls.contains(b),
            _ => false,
        })
        .flat_map(|(&edge, _)| [topo.edge_start(edge), topo.edge_end(edge)])
        .flatten()
        .filter_map(|vertex| body.point(vertex).ok())
        .collect()
}

/// Joins edges that go on as one curve at a vertex nothing else meets: all of
/// them, or straight ones only but for the vertices at the points given.
fn merge_redundant_edges(
    body: &Body,
    options: &HealingOptions,
    straight_but_at: Option<&[Point3<f64>]>,
) -> Result<(Body, EdgeMergeStats), HealError> {
    let mut current = body.clone();
    let mut stats = EdgeMergeStats {
        edges_merged: 0,
        vertices_removed: 0,
        max_deviation: 0.0,
    };
    loop {
        let uses = edge_face_uses(&current);
        let vertex_count = current.topo().len_vertices();
        let mut progressed = false;
        for index in 0..vertex_count {
            let vertex = VertexId(index as u32);
            let bent = |&edge: &EdgeId| {
                let geometry = current.edge(edge);
                !geometry.is_ok_and(|g| matches!(g.curve, Curve3::Line(_)))
            };
            let excepted = |points: &[Point3<f64>]| {
                current.point(vertex).is_ok_and(|at| {
                    points
                        .iter()
                        .any(|p| (p - at).norm() <= options.tolerances.linear)
                })
            };
            if straight_but_at.is_some_and(|points| !excepted(points))
                && current
                    .topo()
                    .vertex_edges(vertex)
                    .is_none_or(|edges| edges.iter().any(bent))
            {
                continue;
            }
            let Some(pair) = edge_pair_at(&current, vertex, &uses, options)? else {
                continue;
            };
            if let Some((next, deviation)) = apply_edge_pair(&current, &pair, &uses, options)? {
                current = next;
                stats.edges_merged += 1;
                stats.vertices_removed += 1;
                if deviation.is_finite() {
                    stats.max_deviation = stats.max_deviation.max(deviation);
                }
                progressed = true;
                break;
            }
        }
        if !progressed {
            break;
        }
    }
    Ok((current, stats))
}

fn edge_pair_at(
    body: &Body,
    vertex: VertexId,
    uses: &BTreeMap<EdgeId, Vec<(FaceId, Sense)>>,
    options: &HealingOptions,
) -> Result<Option<EdgePair>, HealError> {
    let topo = body.topo();
    let Some(incident) = topo.vertex_edges(vertex) else {
        return Ok(None);
    };
    if incident.len() != 2 {
        return Ok(None);
    }
    let (mut e1, mut e2) = (incident[0], incident[1]);
    if e1 == e2 {
        return Ok(None);
    }
    if e1 > e2 {
        std::mem::swap(&mut e1, &mut e2);
    }
    let g1 = body
        .edge(e1)
        .map_err(|_| HealError::Missing("edge geometry"))?;
    let g2 = body
        .edge(e2)
        .map_err(|_| HealError::Missing("edge geometry"))?;
    if g1.degenerated || g2.degenerated {
        return Ok(None);
    }
    if g1.range.1 <= g1.range.0 || g2.range.1 <= g2.range.0 {
        return Ok(None);
    }
    let (s1, t1) = (
        topo.edge_start(e1)
            .ok_or(HealError::Missing("edge start"))?,
        topo.edge_end(e1).ok_or(HealError::Missing("edge end"))?,
    );
    let (s2, t2) = (
        topo.edge_start(e2)
            .ok_or(HealError::Missing("edge start"))?,
        topo.edge_end(e2).ok_or(HealError::Missing("edge end"))?,
    );
    if s1 == t1 || s2 == t2 {
        return Ok(None);
    }
    let v_at_end1 = if t1 == vertex {
        true
    } else if s1 == vertex {
        false
    } else {
        return Ok(None);
    };
    let e2_v_at_start = if s2 == vertex {
        true
    } else if t2 == vertex {
        false
    } else {
        return Ok(None);
    };
    let far1 = if v_at_end1 { s1 } else { t1 };
    let far2 = if e2_v_at_start { t2 } else { s2 };

    let (Some(u1), Some(u2)) = (uses.get(&e1), uses.get(&e2)) else {
        return Ok(None);
    };
    if u1.is_empty() || u1.len() > 2 || u1.len() != u2.len() {
        return Ok(None);
    }
    let mut faces1: Vec<FaceId> = u1.iter().map(|(face, _)| *face).collect();
    let mut faces2: Vec<FaceId> = u2.iter().map(|(face, _)| *face).collect();
    faces1.sort_by_key(|face| face.0);
    faces2.sort_by_key(|face| face.0);
    if faces1.windows(2).any(|pair| pair[0] == pair[1])
        || faces2.windows(2).any(|pair| pair[0] == pair[1])
        || faces1 != faces2
    {
        return Ok(None);
    }
    for &face in &faces1 {
        let geometry = body
            .face(face)
            .map_err(|_| HealError::Missing("face geometry"))?;
        if geometry
            .pcurves
            .iter()
            .any(|pcurve| (pcurve.edge == e1 || pcurve.edge == e2) && pcurve.sense.is_some())
        {
            return Ok(None);
        }
    }

    let t = options.tolerances;
    let allowed = t.linear.max(g1.tolerance).max(g2.tolerance);
    let angular = t.angular.max(1.0e-9);
    let cos_min = 1.0 - angular;
    let p_v = body
        .point(vertex)
        .map_err(|_| HealError::Missing("vertex point"))?;
    let p_far1 = body
        .point(far1)
        .map_err(|_| HealError::Missing("vertex point"))?;
    let p_far2 = body
        .point(far2)
        .map_err(|_| HealError::Missing("vertex point"))?;
    let tv1 = if v_at_end1 { g1.range.1 } else { g1.range.0 };
    let tv2 = if e2_v_at_start {
        g2.range.0
    } else {
        g2.range.1
    };
    let tangent1 = g1
        .curve
        .derivative(tv1)
        .map_err(|_| HealError::Missing("edge derivative"))?
        * if v_at_end1 { 1.0 } else { -1.0 };
    let tangent2 = g2
        .curve
        .derivative(tv2)
        .map_err(|_| HealError::Missing("edge derivative"))?
        * if e2_v_at_start { 1.0 } else { -1.0 };
    let n1 = tangent1.norm();
    let n2 = tangent2.norm();
    if !(n1.is_finite() && n2.is_finite() && n1 > 1.0e-12 && n2 > 1.0e-12) {
        return Ok(None);
    }
    if tangent1.dot(&tangent2) / (n1 * n2) < cos_min {
        return Ok(None);
    }
    let sgn1 = if v_at_end1 { 1.0 } else { -1.0 };
    let spec = match (&g1.curve, &g2.curve) {
        (Curve3::Line(line), Curve3::Line(_)) => merged_line_spec(
            line,
            g1,
            g2,
            p_v,
            p_far1,
            p_far2,
            far1,
            far2,
            v_at_end1,
            e2_v_at_start,
            tv1,
            tv2,
            sgn1,
            allowed,
            t.linear,
        ),
        (Curve3::Circle(circle), Curve3::Circle(_)) => merged_circle_spec(
            circle,
            g1,
            g2,
            p_v,
            p_far1,
            p_far2,
            far1,
            far2,
            v_at_end1,
            e2_v_at_start,
            tv1,
            tv2,
            sgn1,
            allowed,
            angular,
            t.linear,
        ),
        (Curve3::Ellipse(ellipse), Curve3::Ellipse(_)) => merged_ellipse_spec(
            ellipse,
            g1,
            g2,
            p_v,
            p_far1,
            p_far2,
            far1,
            far2,
            v_at_end1,
            e2_v_at_start,
            tv1,
            tv2,
            sgn1,
            allowed,
            angular,
            t.linear,
        ),
        (Curve3::Spline(spline), Curve3::Spline(_)) => merged_spline_spec(
            spline,
            g1,
            g2,
            p_v,
            p_far1,
            p_far2,
            far1,
            far2,
            v_at_end1,
            e2_v_at_start,
            tv1,
            tv2,
            sgn1,
            allowed,
            t.linear,
        ),
        _ => None,
    };
    Ok(spec.map(|spec| EdgePair {
        vertex,
        first: e1,
        second: e2,
        spec,
    }))
}

#[allow(clippy::too_many_arguments)]
fn merged_line_spec(
    line: &ocad_geom::Line3,
    g1: &EdgeGeometry,
    g2: &EdgeGeometry,
    p_v: Point3<f64>,
    p_far1: Point3<f64>,
    p_far2: Point3<f64>,
    far1: VertexId,
    far2: VertexId,
    v_at_end1: bool,
    e2_v_at_start: bool,
    tv1: f64,
    tv2: f64,
    sgn1: f64,
    allowed: f64,
    linear: f64,
) -> Option<MergedEdgeSpec> {
    let direction = line.derivative();
    let t_far2 = (p_far2 - line.origin()).dot(&direction);
    let g1_t_far = if v_at_end1 { g1.range.0 } else { g1.range.1 };
    let g2_t_far = if e2_v_at_start {
        g2.range.1
    } else {
        g2.range.0
    };
    let p_g2_v = g2.curve.point(tv2).ok()?;
    let p_g2_far = g2.curve.point(g2_t_far).ok()?;
    let gaps = [
        (line.point(tv1) - p_v).norm(),
        (line.point(g1_t_far) - p_far1).norm(),
        (line.point(t_far2) - p_far2).norm(),
        (p_g2_v - p_v).norm(),
        (p_g2_far - p_far2).norm(),
    ];
    let gap = gaps.iter().copied().fold(0.0f64, f64::max);
    if !gap.is_finite() || gap > allowed {
        return None;
    }
    if (t_far2 - tv1) * sgn1 <= 0.0 {
        return None;
    }
    let (range, start, end) = if v_at_end1 {
        ((g1.range.0, t_far2), far1, far2)
    } else {
        ((t_far2, g1.range.1), far2, far1)
    };
    if start == end || range.1 <= range.0 {
        return None;
    }
    let p_start = if start == far1 { p_far1 } else { p_far2 };
    let p_end = if end == far1 { p_far1 } else { p_far2 };
    let endpoint_gap = (line.point(range.0) - p_start)
        .norm()
        .max((line.point(range.1) - p_end).norm());
    if !endpoint_gap.is_finite() || endpoint_gap > allowed {
        return None;
    }
    let deviation = gap.max(endpoint_gap);
    Some(MergedEdgeSpec {
        curve: Curve3::Line(line.clone()),
        range,
        start,
        end,
        tolerance: g1.tolerance.max(g2.tolerance).max(linear).max(deviation),
        deviation,
    })
}

#[allow(clippy::too_many_arguments)]
fn merged_circle_spec(
    circle: &ocad_geom::Circle3,
    g1: &EdgeGeometry,
    g2: &EdgeGeometry,
    p_v: Point3<f64>,
    p_far1: Point3<f64>,
    p_far2: Point3<f64>,
    far1: VertexId,
    far2: VertexId,
    v_at_end1: bool,
    e2_v_at_start: bool,
    tv1: f64,
    tv2: f64,
    sgn1: f64,
    allowed: f64,
    angular: f64,
    linear: f64,
) -> Option<MergedEdgeSpec> {
    let Curve3::Circle(circle2) = &g2.curve else {
        return None;
    };
    if (circle2.center() - circle.center()).norm() > allowed
        || (circle2.radius() - circle.radius()).abs() > allowed
        || circle.normal().dot(&circle2.normal()).abs() < 1.0 - angular
    {
        return None;
    }
    let g1_t_far = if v_at_end1 { g1.range.0 } else { g1.range.1 };
    let g2_t_far = if e2_v_at_start {
        g2.range.1
    } else {
        g2.range.0
    };
    let p_g2_v = g2.curve.point(tv2).ok()?;
    let p_g2_far = g2.curve.point(g2_t_far).ok()?;
    let radial_v = (p_v - circle.center()).norm();
    let radial_far = (p_far2 - circle.center()).norm();
    let gaps = [
        (circle.point(tv1) - p_v).norm(),
        (circle.point(g1_t_far) - p_far1).norm(),
        (p_g2_v - p_v).norm(),
        (p_g2_far - p_far2).norm(),
        (circle2.center() - circle.center()).norm(),
        (circle2.radius() - circle.radius()).abs(),
        (radial_v - circle.radius()).abs(),
        (radial_far - circle.radius()).abs(),
    ];
    let gap = gaps.iter().copied().fold(0.0f64, f64::max);
    if !gap.is_finite() || gap > allowed {
        return None;
    }
    let rel = p_far2 - circle.center();
    let raw = ocad_math::deterministic::atan2(rel.dot(&circle.y_dir()), rel.dot(&circle.x_dir()));
    let tau = std::f64::consts::TAU;
    let delta = if sgn1 > 0.0 {
        (raw - tv1).rem_euclid(tau)
    } else {
        -((tv1 - raw).rem_euclid(tau))
    };
    if delta.abs() <= 1.0e-12 {
        return None;
    }
    let span2 = g2.range.1 - g2.range.0;
    if (delta.abs() - span2).abs() > angular.max(allowed / circle.radius()) {
        return None;
    }
    let t_far2 = tv1 + delta;
    let mut range = if v_at_end1 {
        (g1.range.0, t_far2)
    } else {
        (t_far2, g1.range.1)
    };
    let mut span = range.1 - range.0;
    if span > tau {
        if span - tau <= angular {
            range.1 = range.0 + tau;
            span = tau;
        } else {
            return None;
        }
    }
    if span <= 0.0 {
        return None;
    }
    let (start, end) = if v_at_end1 {
        (far1, far2)
    } else {
        (far2, far1)
    };
    if start == end && (span - tau).abs() > angular {
        return None;
    }
    if start != end && (p_far1 - p_far2).norm() <= allowed {
        return None;
    }
    let p_start = if start == far1 { p_far1 } else { p_far2 };
    let p_end = if end == far1 { p_far1 } else { p_far2 };
    let endpoint_gap = (circle.point(range.0) - p_start)
        .norm()
        .max((circle.point(range.1) - p_end).norm());
    if !endpoint_gap.is_finite() || endpoint_gap > allowed {
        return None;
    }
    let deviation = gap.max(endpoint_gap);
    Some(MergedEdgeSpec {
        curve: Curve3::Circle(circle.clone()),
        range,
        start,
        end,
        tolerance: g1.tolerance.max(g2.tolerance).max(linear).max(deviation),
        deviation,
    })
}

fn ellipse_angle(ellipse: &ocad_geom::Ellipse3, point: Point3<f64>) -> f64 {
    let rel = point - ellipse.center();
    let cos_component = rel.dot(&ellipse.x_dir()) / ellipse.major_radius();
    let sin_component = rel.dot(&ellipse.y_dir()) / ellipse.minor_radius();
    ocad_math::deterministic::atan2(sin_component, cos_component)
}

#[allow(clippy::too_many_arguments)]
fn merged_ellipse_spec(
    ellipse: &ocad_geom::Ellipse3,
    g1: &EdgeGeometry,
    g2: &EdgeGeometry,
    p_v: Point3<f64>,
    p_far1: Point3<f64>,
    p_far2: Point3<f64>,
    far1: VertexId,
    far2: VertexId,
    v_at_end1: bool,
    e2_v_at_start: bool,
    tv1: f64,
    tv2: f64,
    sgn1: f64,
    allowed: f64,
    angular: f64,
    linear: f64,
) -> Option<MergedEdgeSpec> {
    let Curve3::Ellipse(ellipse2) = &g2.curve else {
        return None;
    };
    let axes_match = ellipse.x_dir().dot(&ellipse2.x_dir()).abs() >= 1.0 - angular
        && ellipse.y_dir().dot(&ellipse2.y_dir()).abs() >= 1.0 - angular
        && ellipse.normal().dot(&ellipse2.normal()).abs() >= 1.0 - angular;
    let g1_t_far = if v_at_end1 { g1.range.0 } else { g1.range.1 };
    let g2_t_far = if e2_v_at_start {
        g2.range.1
    } else {
        g2.range.0
    };
    let p_g2_v = g2.curve.point(tv2).ok()?;
    let p_g2_far = g2.curve.point(g2_t_far).ok()?;
    let raw_v = ellipse_angle(ellipse, p_v);
    let raw_far = ellipse_angle(ellipse, p_far2);
    let gaps = [
        (ellipse.point(tv1) - p_v).norm(),
        (ellipse.point(g1_t_far) - p_far1).norm(),
        (p_g2_v - p_v).norm(),
        (p_g2_far - p_far2).norm(),
        (ellipse2.center() - ellipse.center()).norm(),
        (ellipse2.major_radius() - ellipse.major_radius()).abs(),
        (ellipse2.minor_radius() - ellipse.minor_radius()).abs(),
        (ellipse.point(raw_v) - p_v).norm(),
        (ellipse.point(raw_far) - p_far2).norm(),
    ];
    let gap = gaps.iter().copied().fold(0.0f64, f64::max);
    if !axes_match || !gap.is_finite() || gap > allowed {
        return None;
    }
    let tau = std::f64::consts::TAU;
    let delta = if sgn1 > 0.0 {
        (raw_far - tv1).rem_euclid(tau)
    } else {
        -((tv1 - raw_far).rem_euclid(tau))
    };
    if delta.abs() <= 1.0e-12 {
        return None;
    }
    let span2 = g2.range.1 - g2.range.0;
    if (delta.abs() - span2).abs() > angular.max(allowed / ellipse.major_radius()) {
        return None;
    }
    let t_far2 = tv1 + delta;
    let mut range = if v_at_end1 {
        (g1.range.0, t_far2)
    } else {
        (t_far2, g1.range.1)
    };
    let mut span = range.1 - range.0;
    if span > tau {
        if span - tau <= angular {
            range.1 = range.0 + tau;
            span = tau;
        } else {
            return None;
        }
    }
    if span <= 0.0 {
        return None;
    }
    let (start, end) = if v_at_end1 {
        (far1, far2)
    } else {
        (far2, far1)
    };
    if start == end && (span - tau).abs() > angular {
        return None;
    }
    if start != end && (p_far1 - p_far2).norm() <= allowed {
        return None;
    }
    let p_start = if start == far1 { p_far1 } else { p_far2 };
    let p_end = if end == far1 { p_far1 } else { p_far2 };
    let endpoint_gap = (ellipse.point(range.0) - p_start)
        .norm()
        .max((ellipse.point(range.1) - p_end).norm());
    if !endpoint_gap.is_finite() || endpoint_gap > allowed {
        return None;
    }
    let deviation = gap.max(endpoint_gap);
    Some(MergedEdgeSpec {
        curve: Curve3::Ellipse(ellipse.clone()),
        range,
        start,
        end,
        tolerance: g1.tolerance.max(g2.tolerance).max(linear).max(deviation),
        deviation,
    })
}

#[allow(clippy::too_many_arguments)]
fn merged_spline_spec(
    spline: &ocad_geom::BSplineCurve,
    g1: &EdgeGeometry,
    g2: &EdgeGeometry,
    p_v: Point3<f64>,
    p_far1: Point3<f64>,
    p_far2: Point3<f64>,
    far1: VertexId,
    far2: VertexId,
    v_at_end1: bool,
    e2_v_at_start: bool,
    tv1: f64,
    tv2: f64,
    sgn1: f64,
    allowed: f64,
    linear: f64,
) -> Option<MergedEdgeSpec> {
    let Curve3::Spline(spline2) = &g2.curve else {
        return None;
    };
    if spline != spline2 {
        return None;
    }
    let parameter_tolerance = 1.0e-8 * (1.0 + tv1.abs().max(tv2.abs()));
    if (tv1 - tv2).abs() > parameter_tolerance {
        return None;
    }
    let g1_t_far = if v_at_end1 { g1.range.0 } else { g1.range.1 };
    let g2_t_far = if e2_v_at_start {
        g2.range.1
    } else {
        g2.range.0
    };
    let p_g2_v = g2.curve.point(tv2).ok()?;
    let p_g2_far = g2.curve.point(g2_t_far).ok()?;
    let gaps = [
        (spline.point(tv1).ok()? - p_v).norm(),
        (spline.point(g1_t_far).ok()? - p_far1).norm(),
        (spline.point(g2_t_far).ok()? - p_far2).norm(),
        (p_g2_v - p_v).norm(),
        (p_g2_far - p_far2).norm(),
    ];
    let gap = gaps.iter().copied().fold(0.0f64, f64::max);
    if !gap.is_finite() || gap > allowed {
        return None;
    }
    if (g2_t_far - tv1) * sgn1 <= 0.0 || (g1_t_far - tv1) * sgn1 >= 0.0 {
        return None;
    }
    let (range, start, end) = if v_at_end1 {
        ((g1_t_far, g2_t_far), far1, far2)
    } else {
        ((g2_t_far, g1_t_far), far2, far1)
    };
    if !(range.0.is_finite() && range.1.is_finite() && range.1 > range.0) {
        return None;
    }
    let p_start = if start == far1 { p_far1 } else { p_far2 };
    let p_end = if end == far1 { p_far1 } else { p_far2 };
    let endpoint_gap = (spline.point(range.0).ok()? - p_start)
        .norm()
        .max((spline.point(range.1).ok()? - p_end).norm());
    if !endpoint_gap.is_finite() || endpoint_gap > allowed {
        return None;
    }
    let deviation = gap.max(endpoint_gap);
    Some(MergedEdgeSpec {
        curve: Curve3::Spline(spline.clone()),
        range,
        start,
        end,
        tolerance: g1.tolerance.max(g2.tolerance).max(linear).max(deviation),
        deviation,
    })
}

fn apply_edge_pair(
    body: &Body,
    pair: &EdgePair,
    uses: &BTreeMap<EdgeId, Vec<(FaceId, Sense)>>,
    options: &HealingOptions,
) -> Result<Option<(Body, f64)>, HealError> {
    let topo = body.topo();
    let (e1, e2) = (pair.first, pair.second);
    let Some(edge_uses) = uses.get(&e1) else {
        return Ok(None);
    };
    let faces: Vec<FaceId> = edge_uses.iter().map(|(face, _)| *face).collect();
    let merged_geometry = EdgeGeometry {
        curve: pair.spec.curve.clone(),
        range: pair.spec.range,
        tolerance: pair.spec.tolerance,
        degenerated: false,
    };
    let mut updates: BTreeMap<FaceId, FaceUpdate> = BTreeMap::new();
    let mut total_deviation = pair.spec.deviation;
    for &face in &faces {
        let geometry = body
            .face(face)
            .map_err(|_| HealError::Missing("face geometry"))?;
        let loops = topo
            .face_loops(face)
            .ok_or(HealError::Missing("face loops"))?;
        let mut new_loops = Vec::with_capacity(loops.len());
        let mut found_e1 = false;
        let mut found_e2 = false;
        for lp in loops {
            let n = lp.uses.len();
            let i1 = lp.uses.iter().position(|use_| use_.edge == e1);
            let i2 = lp.uses.iter().position(|use_| use_.edge == e2);
            let (Some(i1), Some(i2)) = (i1, i2) else {
                new_loops.push(lp.clone());
                continue;
            };
            if found_e1 || found_e2 || n < 2 {
                return Ok(None);
            }
            found_e1 = true;
            found_e2 = true;
            let use1 = lp.uses[i1];
            let use2 = lp.uses[i2];
            let (start1, end1) = oriented_use_ends(body, e1, use1.sense)?;
            let (start2, end2) = oriented_use_ends(body, e2, use2.sense)?;
            let vertex = pair.vertex;
            let (first_pos, second_pos) =
                if end1 == vertex && start2 == vertex && (i1 + 1) % n == i2 {
                    (i1, i2)
                } else if end2 == vertex && start1 == vertex && (i2 + 1) % n == i1 {
                    (i2, i1)
                } else {
                    return Ok(None);
                };
            let mut uses_new = lp.uses.clone();
            uses_new[first_pos] = EdgeUse {
                edge: e1,
                sense: use1.sense,
            };
            uses_new.remove(second_pos);
            new_loops.push(Loop { uses: uses_new });
        }
        if !found_e1 || !found_e2 {
            return Ok(None);
        }
        let had_pcurve = geometry
            .pcurves
            .iter()
            .any(|pcurve| pcurve.edge == e1 || pcurve.edge == e2);
        let new_pcurve = if had_pcurve {
            let Some((curve, deviation)) = build_face_pcurve(
                &geometry.surface,
                geometry.tolerance,
                &merged_geometry,
                options,
            ) else {
                return Ok(None);
            };
            total_deviation = total_deviation.max(deviation);
            Some((curve, deviation))
        } else {
            None
        };
        updates.insert(
            face,
            FaceUpdate {
                loops: new_loops,
                new_pcurve,
            },
        );
    }

    let mut out = Body::new();
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; topo.len_vertices()];
    for (index, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(index as u32);
        if vertex == pair.vertex {
            continue;
        }
        let point = body
            .point(vertex)
            .map_err(|_| HealError::Missing("vertex point"))?;
        let tolerance = body.vertex_tolerance(vertex).unwrap_or(0.0);
        *slot = Some(out.add_vertex_with_tolerance(point, tolerance));
    }
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; topo.len_edges()];
    for (index, slot) in edge_map.iter_mut().enumerate() {
        let edge = EdgeId(index as u32);
        if edge == e2 {
            continue;
        }
        let geometry = body
            .edge(edge)
            .map_err(|_| HealError::Missing("edge geometry"))?;
        if edge == e1 {
            let start = vertex_map
                .get(pair.spec.start.0 as usize)
                .copied()
                .flatten()
                .ok_or(HealError::Rebuild("vertex map"))?;
            let end = vertex_map
                .get(pair.spec.end.0 as usize)
                .copied()
                .flatten()
                .ok_or(HealError::Rebuild("vertex map"))?;
            let new_edge = out
                .add_edge(
                    start,
                    end,
                    pair.spec.curve.clone(),
                    pair.spec.range,
                    pair.spec.tolerance,
                )
                .ok_or(HealError::Rebuild("merged edge"))?;
            *slot = Some(new_edge);
            continue;
        }
        let start_old = topo
            .edge_start(edge)
            .ok_or(HealError::Missing("edge start"))?;
        let end_old = topo.edge_end(edge).ok_or(HealError::Missing("edge end"))?;
        let start = vertex_map
            .get(start_old.0 as usize)
            .copied()
            .flatten()
            .ok_or(HealError::Rebuild("vertex map"))?;
        let end = vertex_map
            .get(end_old.0 as usize)
            .copied()
            .flatten()
            .ok_or(HealError::Rebuild("vertex map"))?;
        let new_edge = if geometry.degenerated {
            out.add_degenerated_edge(start, geometry.tolerance)
                .ok_or(HealError::Rebuild("degenerated edge"))?
        } else {
            out.add_edge(
                start,
                end,
                geometry.curve.clone(),
                geometry.range,
                geometry.tolerance,
            )
            .ok_or(HealError::Rebuild("edge"))?
        };
        *slot = Some(new_edge);
    }

    for face_index in 0..topo.len_faces() {
        let face = FaceId(face_index as u32);
        let geometry = body
            .face(face)
            .map_err(|_| HealError::Missing("face geometry"))?;
        let old_loops = topo
            .face_loops(face)
            .ok_or(HealError::Missing("face loops"))?;
        let (loops, pcurves) = if let Some(update) = updates.get(&face) {
            let mut mapped_loops = Vec::with_capacity(update.loops.len());
            for lp in &update.loops {
                let mut uses = Vec::with_capacity(lp.uses.len());
                for use_ in &lp.uses {
                    let new_edge = edge_map
                        .get(use_.edge.0 as usize)
                        .copied()
                        .flatten()
                        .ok_or(HealError::Rebuild("edge map"))?;
                    uses.push(EdgeUse {
                        edge: new_edge,
                        sense: use_.sense,
                    });
                }
                mapped_loops.push(Loop { uses });
            }
            let mut pcurves = Vec::new();
            for pcurve in &geometry.pcurves {
                if pcurve.edge == e1 || pcurve.edge == e2 {
                    continue;
                }
                if let Some(new_edge) = edge_map.get(pcurve.edge.0 as usize).copied().flatten() {
                    let mut mapped = pcurve.clone();
                    mapped.edge = new_edge;
                    pcurves.push(mapped);
                }
            }
            if let Some((curve, _)) = &update.new_pcurve {
                let new_edge = edge_map
                    .get(e1.0 as usize)
                    .copied()
                    .flatten()
                    .ok_or(HealError::Rebuild("merged edge map"))?;
                pcurves.push(Pcurve {
                    edge: new_edge,
                    curve: curve.clone(),
                    range: pair.spec.range,
                    sense: None,
                });
            }
            (mapped_loops, pcurves)
        } else {
            let mut mapped_loops = Vec::with_capacity(old_loops.len());
            for lp in old_loops {
                let mut uses = Vec::with_capacity(lp.uses.len());
                for use_ in &lp.uses {
                    let new_edge = edge_map
                        .get(use_.edge.0 as usize)
                        .copied()
                        .flatten()
                        .ok_or(HealError::Rebuild("edge map"))?;
                    uses.push(EdgeUse {
                        edge: new_edge,
                        sense: use_.sense,
                    });
                }
                mapped_loops.push(Loop { uses });
            }
            let mut pcurves = Vec::new();
            for pcurve in &geometry.pcurves {
                if let Some(new_edge) = edge_map.get(pcurve.edge.0 as usize).copied().flatten() {
                    let mut mapped = pcurve.clone();
                    mapped.edge = new_edge;
                    pcurves.push(mapped);
                }
            }
            (mapped_loops, pcurves)
        };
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
            out.add_face_pcurve(new_face, pcurve)
                .map_err(|_| HealError::Rebuild("face pcurve"))?;
        }
    }
    for shell_index in 0..topo.len_shells() {
        let shell = ShellId(shell_index as u32);
        let faces = topo
            .shell_faces(shell)
            .ok_or(HealError::Missing("shell faces"))?;
        let tolerance = body
            .shell_tolerance(shell)
            .unwrap_or(options.tolerances.linear);
        out.add_shell(faces.to_vec(), tolerance);
    }
    for solid_index in 0..topo.len_solids() {
        let solid = SolidId(solid_index as u32);
        let data = body.solid(solid).map_err(|_| HealError::Missing("solid"))?;
        out.add_solid_with_voids(data.shell, data.voids)
            .ok_or(HealError::Rebuild("solid"))?;
    }
    out.orientation = body.orientation;
    Ok(Some((out, total_deviation)))
}

pub(crate) fn build_face_pcurve(
    surface: &Surface,
    face_tolerance: f64,
    merged: &EdgeGeometry,
    options: &HealingOptions,
) -> Option<(Curve2, f64)> {
    let t = options.tolerances;
    let allowed = t.linear.max(merged.tolerance).max(face_tolerance);
    let analytic = match (surface, &merged.curve) {
        (Surface::Plane(_), Curve3::Line(line)) => {
            let a = project_point_to_surface(surface, line.point(0.0))?;
            let b = project_point_to_surface(surface, line.point(1.0))?;
            let d = Vector2::new(b.0 - a.0, b.1 - a.1);
            if (d.norm() - 1.0).abs() <= 1.0e-9 {
                Line2::try_new(Point2::new(a.0, a.1), d)
                    .ok()
                    .map(Curve2::Line)
            } else {
                None
            }
        }
        (Surface::Plane(_), Curve3::Circle(circle)) => {
            let center = project_point_to_surface(surface, circle.center())?;
            let cx = project_point_to_surface(surface, circle.center() + circle.x_dir())?;
            let cy = project_point_to_surface(surface, circle.center() + circle.y_dir())?;
            let x2 = Vector2::new(cx.0 - center.0, cx.1 - center.1);
            let y2 = Vector2::new(cy.0 - center.0, cy.1 - center.1);
            let orthonormal = (x2.norm() - 1.0).abs() <= 1.0e-9
                && (y2.norm() - 1.0).abs() <= 1.0e-9
                && x2.dot(&y2).abs() <= 1.0e-9;
            if orthonormal {
                Circle2::try_new(
                    Point2::new(center.0, center.1),
                    x2,
                    Some(y2),
                    circle.radius(),
                )
                .ok()
                .map(Curve2::Circle)
            } else {
                None
            }
        }
        (Surface::Plane(_), Curve3::Ellipse(ellipse)) => {
            let center = project_point_to_surface(surface, ellipse.center())?;
            let cx = project_point_to_surface(surface, ellipse.center() + ellipse.x_dir())?;
            let cy = project_point_to_surface(surface, ellipse.center() + ellipse.y_dir())?;
            let x2 = Vector2::new(cx.0 - center.0, cx.1 - center.1);
            let y2 = Vector2::new(cy.0 - center.0, cy.1 - center.1);
            let orthonormal = (x2.norm() - 1.0).abs() <= 1.0e-9
                && (y2.norm() - 1.0).abs() <= 1.0e-9
                && x2.dot(&y2).abs() <= 1.0e-9;
            if orthonormal {
                Ellipse2::try_new(
                    Point2::new(center.0, center.1),
                    x2,
                    Some(y2),
                    ellipse.major_radius(),
                    ellipse.minor_radius(),
                )
                .ok()
                .map(Curve2::Ellipse)
            } else {
                None
            }
        }
        (Surface::Plane(_), Curve3::Parabola(parabola)) => {
            let vertex = project_point_to_surface(surface, parabola.vertex())?;
            let vx = project_point_to_surface(surface, parabola.vertex() + parabola.x_dir())?;
            let vy = project_point_to_surface(surface, parabola.vertex() + parabola.y_dir())?;
            let x2 = Vector2::new(vx.0 - vertex.0, vx.1 - vertex.1);
            let y2 = Vector2::new(vy.0 - vertex.0, vy.1 - vertex.1);
            let orthonormal = (x2.norm() - 1.0).abs() <= 1.0e-9
                && (y2.norm() - 1.0).abs() <= 1.0e-9
                && x2.dot(&y2).abs() <= 1.0e-9;
            if orthonormal {
                Parabola2::try_new_with_y(Point2::new(vertex.0, vertex.1), x2, y2, parabola.focal())
                    .ok()
                    .map(Curve2::Parabola)
            } else {
                None
            }
        }
        (Surface::Plane(plane), Curve3::Spline(spline)) => {
            let controls: Vec<Vector4<f64>> = spline
                .controls()
                .iter()
                .map(|control| {
                    let rel = Point3::new(control.x, control.y, control.z) - plane.origin();
                    Vector4::new(
                        rel.dot(&plane.u_dir()),
                        rel.dot(&plane.v_dir()),
                        0.0,
                        control.w,
                    )
                })
                .collect();
            ocad_geom::BSplineCurve::try_new(spline.degree(), spline.knots().to_vec(), controls)
                .ok()
                .map(Curve2::Spline)
        }
        (Surface::Plane(_), Curve3::Hyperbola(hyperbola)) => {
            let center = project_point_to_surface(surface, hyperbola.center())?;
            let cx = project_point_to_surface(surface, hyperbola.center() + hyperbola.x_dir())?;
            let cy = project_point_to_surface(surface, hyperbola.center() + hyperbola.y_dir())?;
            let x2 = Vector2::new(cx.0 - center.0, cx.1 - center.1);
            let y2 = Vector2::new(cy.0 - center.0, cy.1 - center.1);
            let orthonormal = (x2.norm() - 1.0).abs() <= 1.0e-9
                && (y2.norm() - 1.0).abs() <= 1.0e-9
                && x2.dot(&y2).abs() <= 1.0e-9;
            if orthonormal {
                Hyperbola2::try_new(
                    Point2::new(center.0, center.1),
                    x2,
                    Some(y2),
                    hyperbola.major_radius(),
                    hyperbola.minor_radius(),
                )
                .ok()
                .map(Curve2::Hyperbola)
            } else {
                None
            }
        }
        _ => None,
    };
    if let Some(curve) = analytic {
        let deviation = pcurve_fit_deviation(&curve, merged, surface, 8);
        if deviation.is_finite() && deviation <= allowed {
            return Some((curve, deviation));
        }
    }
    let fit = fit_edge_pcurve(merged, surface, t.linear)?;
    if !fit.deviation.is_finite() || fit.deviation > allowed {
        return None;
    }
    Some((fit.curve, fit.deviation))
}

fn surfaces_same_domain(a: &Surface, b: &Surface, tol: &Tolerances) -> bool {
    let lin = tol.linear;
    let angular = tol.angular.max(1.0e-12);
    let cos_tol = 1.0 - angular;
    match (a, b) {
        (Surface::Plane(first), Surface::Plane(second)) => {
            let n1 = first.normal();
            let n2 = second.normal();
            n1.dot(&n2).abs() >= cos_tol && (second.origin() - first.origin()).dot(&n1).abs() <= lin
        }
        (Surface::Cylinder(first), Surface::Cylinder(second)) => {
            (first.radius() - second.radius()).abs() <= lin
                && first.axis().dot(&second.axis()).abs() >= cos_tol
                && (second.origin() - first.origin())
                    .cross(&first.axis())
                    .norm()
                    <= lin
        }
        (Surface::Cone(first), Surface::Cone(second)) => {
            (first.apex() - second.apex()).norm() <= lin
                && first.axis().dot(&second.axis()).abs() >= cos_tol
                && (first.semi_angle().abs() - second.semi_angle().abs()).abs()
                    <= tol.angular.max(1.0e-9)
        }
        (Surface::Sphere(first), Surface::Sphere(second)) => {
            (first.center() - second.center()).norm() <= lin
                && (first.radius() - second.radius()).abs() <= lin
        }
        (Surface::Torus(first), Surface::Torus(second)) => {
            (first.center() - second.center()).norm() <= lin
                && (first.major_radius() - second.major_radius()).abs() <= lin
                && (first.minor_radius() - second.minor_radius()).abs() <= lin
                && first.z_dir().dot(&second.z_dir()).abs() >= cos_tol
        }
        _ => a == b,
    }
}

fn outward_normal_at(body: &Body, face: FaceId, point: Point3<f64>) -> Option<Vector3<f64>> {
    let geometry = body.face(face).ok()?;
    let (u, v) = project_point_to_surface(&geometry.surface, point)?;
    let (du, dv) = geometry.surface.derivatives(u, v).ok()?;
    let normal = du.cross(&dv) * ocad_topoalgo::frame_sign(&geometry.surface);
    let length = normal.norm();
    if !(length.is_finite() && length > 1.0e-12) {
        return None;
    }
    Some(body.face_outward_normal(face, normal / length))
}

fn measure_cycle(
    body: &Body,
    surface: &Surface,
    sense: bool,
    cycle: &[usize],
    records: &[SourceUse],
    fallback: bool,
) -> CycleMeasure {
    let period = u_period(surface);
    let mut previous_u: Option<f64> = None;
    let mut first_u: Option<f64> = None;
    let mut samples: Vec<Point2<f64>> = Vec::new();
    let mut total_u = 0.0f64;
    for &index in cycle {
        let record = &records[index];
        let Ok(edge) = body.edge(record.edge) else {
            return CycleMeasure {
                outer: fallback,
                wraps: false,
                winding: 0,
                total_u: 0.0,
                samples,
            };
        };
        let (t0, t1) = edge.range;
        const SAMPLES: usize = 4;
        for step in 0..=SAMPLES {
            let fraction = step as f64 / SAMPLES as f64;
            let t = if record.sense.is_forward() {
                t0 + (t1 - t0) * fraction
            } else {
                t1 + (t0 - t1) * fraction
            };
            let Ok(point) = edge.curve.point(t) else {
                return CycleMeasure {
                    outer: fallback,
                    wraps: false,
                    winding: 0,
                    total_u: 0.0,
                    samples,
                };
            };
            let Some((u_raw, v)) = project_point_to_surface(surface, point) else {
                return CycleMeasure {
                    outer: fallback,
                    wraps: false,
                    winding: 0,
                    total_u: 0.0,
                    samples,
                };
            };
            let u = match previous_u {
                Some(previous) => {
                    let unwrapped = unwrap_u(previous, u_raw, period);
                    total_u += unwrapped - previous;
                    unwrapped
                }
                None => {
                    first_u = Some(u_raw);
                    u_raw
                }
            };
            previous_u = Some(u);
            samples.push(Point2::new(u, v));
        }
    }
    if samples.len() < 3 {
        return CycleMeasure {
            outer: fallback,
            wraps: false,
            winding: 0,
            total_u,
            samples,
        };
    }
    let mut wraps = false;
    if period > 0.0 {
        if let (Some(previous), Some(first)) = (previous_u, first_u) {
            total_u += unwrap_u(previous, first, period) - previous;
        }
        wraps = total_u.abs() > 0.5 * period;
    }
    let winding = if wraps {
        (total_u / period).round() as i64
    } else {
        0
    };
    let mut area = 0.0f64;
    for index in 0..samples.len() {
        let a = samples[index];
        let b = samples[(index + 1) % samples.len()];
        area += a.x * b.y - b.x * a.y;
    }
    area *= 0.5;
    if !area.is_finite() || area.abs() <= 1.0e-12 {
        return CycleMeasure {
            outer: fallback,
            wraps,
            winding,
            total_u,
            samples,
        };
    }
    let outer = if sense { area > 0.0 } else { area < 0.0 };
    CycleMeasure {
        outer,
        wraps,
        winding,
        total_u,
        samples,
    }
}

fn wrap_abs_diff(a: f64, b: f64, period: f64) -> f64 {
    if period <= 0.0 {
        return (a - b).abs();
    }
    let d = (a - b).rem_euclid(period);
    d.min(period - d)
}

/// Projects samples of `geometry` onto `surface` and verifies they lie on
/// one constant-u line; returns the line's u and the (u, v) samples.
fn edge_iso_u_line(
    geometry: &EdgeGeometry,
    surface: &Surface,
    period: f64,
    tolerance: f64,
) -> Option<(f64, Vec<Point2<f64>>)> {
    if geometry.degenerated || period <= 0.0 {
        return None;
    }
    let (t0, t1) = geometry.range;
    if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
        return None;
    }
    let mut samples: Vec<(Point3<f64>, f64, f64)> = Vec::with_capacity(9);
    for step in 0..=8 {
        let fraction = step as f64 / 8.0;
        let t = t0 + (t1 - t0) * fraction;
        let point = geometry.curve.point(t).ok()?;
        let (u_raw, v) = project_point_to_surface(surface, point)?;
        samples.push((point, u_raw, v));
    }
    for &(_, candidate, _) in &samples {
        let fits = samples.iter().all(|&(point, _, v)| {
            surface
                .point(candidate, v)
                .ok()
                .is_some_and(|on| (on - point).norm() <= tolerance)
        });
        if !fits {
            continue;
        }
        let mut unwrapped = Vec::with_capacity(samples.len());
        let mut previous = candidate;
        for &(_, u_raw, v) in &samples {
            let u = unwrap_u(previous, u_raw, period);
            unwrapped.push(Point2::new(u, v));
            previous = u;
        }
        return Some((candidate, unwrapped));
    }
    None
}

fn edge_is_iso_u(body: &Body, surface: &Surface, edge: EdgeId, period: f64) -> bool {
    let Ok(geometry) = body.edge(edge) else {
        return false;
    };
    if geometry.degenerated || period <= 0.0 {
        return false;
    }
    let (t0, t1) = geometry.range;
    if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
        return false;
    }
    let mut previous: Option<f64> = None;
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for step in 0..=4 {
        let fraction = step as f64 / 4.0;
        let t = t0 + (t1 - t0) * fraction;
        let Ok(point) = geometry.curve.point(t) else {
            return false;
        };
        let Some((u_raw, _)) = project_point_to_surface(surface, point) else {
            return false;
        };
        let u = match previous {
            Some(prev) => unwrap_u(prev, u_raw, period),
            None => u_raw,
        };
        previous = Some(u);
        lo = lo.min(u);
        hi = hi.max(u);
    }
    hi - lo <= 1.0e-6
}

fn linear_uv_curve(start: Point2<f64>, end: Point2<f64>, range: (f64, f64)) -> Option<Curve2> {
    let span = range.1 - range.0;
    if !(span.is_finite() && span > 0.0) {
        return None;
    }
    let delta = end - start;
    let length = delta.norm();
    if length <= 1.0e-15 {
        return None;
    }
    if (length - span).abs() <= 1.0e-9 * span.max(1.0) {
        let direction = delta / length;
        let origin = start - direction * range.0;
        if let Ok(line) = Line2::try_new(origin, direction) {
            return Some(Curve2::Line(line));
        }
    }
    crate::interpolate_pcurve(&[range.0, range.1], &[(start.x, start.y), (end.x, end.y)])
}

fn cycle_position(
    cycle: &[usize],
    ends: &BTreeMap<usize, (VertexId, VertexId)>,
    vertex: VertexId,
) -> Option<usize> {
    cycle
        .iter()
        .position(|index| ends.get(index).is_some_and(|(from, _)| *from == vertex))
}

fn cycle_adjacent_iso_u(
    body: &Body,
    surface: &Surface,
    period: f64,
    cycle: &[usize],
    position: usize,
    records: &[SourceUse],
) -> bool {
    if cycle.is_empty() {
        return true;
    }
    let len = cycle.len();
    let leaving = records[cycle[position % len]].edge;
    let arriving = records[cycle[(position + len - 1) % len]].edge;
    edge_is_iso_u(body, surface, leaving, period) || edge_is_iso_u(body, surface, arriving, period)
}

#[allow(clippy::too_many_arguments)]
fn closed_surface_plan(
    body: &Body,
    surface: &Surface,
    internal: &BTreeSet<EdgeId>,
    member_seams: &BTreeSet<EdgeId>,
    pole_edges: &[EdgeId],
    edge_uses: &BTreeMap<EdgeId, Vec<(FaceId, Sense)>>,
    synthetic: &mut SyntheticIds,
    options: &HealingOptions,
) -> Option<PeriodicSeamPlan> {
    match surface {
        Surface::Sphere(_) => {
            if member_seams.is_empty() && pole_edges.is_empty() {
                if let Some(plan) = closed_sphere_plan(body, surface, internal, edge_uses, options)
                {
                    return Some(plan);
                }
            }
            closed_sphere_cap_plan(
                body, surface, internal, pole_edges, edge_uses, synthetic, options,
            )
        }
        Surface::Torus(_) => {
            if !pole_edges.is_empty() {
                return None;
            }
            if member_seams.is_empty() {
                return closed_torus_usplit_plan(body, surface, internal, edge_uses, options);
            }
            closed_torus_plan(body, surface, internal, member_seams, edge_uses, options)
        }
        _ => None,
    }
}

/// Whether the edge is degenerated onto a pole of its surface (one of the
/// sphere's latitude ends or a cone's apex): such pole loops may join a
/// merge group (they survive into the whole-surface plans); any other
/// degenerated edge keeps its face out of every group.
fn surface_pole_vertex(body: &Body, edge: EdgeId, surface: &Surface, t: Tolerances) -> bool {
    let Some(vertex) = body.topo().edge_start(edge) else {
        return false;
    };
    let Ok(point) = body.point(vertex) else {
        return false;
    };
    let Ok(geometry) = body.edge(edge) else {
        return false;
    };
    let allowed = t.linear.max(geometry.tolerance).max(1.0e-9);
    match surface {
        Surface::Sphere(sphere) => {
            let poles = sphere.z_dir() * sphere.radius();
            let center = sphere.center();
            (point - (center + poles)).norm() <= allowed
                || (point - (center - poles)).norm() <= allowed
        }
        Surface::Cone(cone) => (point - cone.apex()).norm() <= allowed,
        _ => false,
    }
}

/// The unwrapped u span an edge covers on the surface plus its latitude
/// band: samples the curve, unwrapping each projection onto the branch
/// nearest the previous sample.
fn edge_u_span(geometry: &EdgeGeometry, surface: &Surface, period: f64) -> Option<(f64, f64, f64)> {
    if geometry.degenerated || period <= 0.0 {
        return None;
    }
    let (t0, t1) = geometry.range;
    if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
        return None;
    }
    const SAMPLES: usize = 16;
    let mut previous: Option<f64> = None;
    let mut first_u = 0.0;
    let mut last_u = 0.0;
    let (mut v_lo, mut v_hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for step in 0..=SAMPLES {
        let fraction = step as f64 / SAMPLES as f64;
        let t = t0 + (t1 - t0) * fraction;
        let point = geometry.curve.point(t).ok()?;
        let (u_raw, v) = project_point_to_surface(surface, point)?;
        let u = match previous {
            Some(before) => unwrap_u(before, u_raw, period),
            None => u_raw,
        };
        if previous.is_none() {
            first_u = u;
        }
        last_u = u;
        previous = Some(u);
        v_lo = v_lo.min(v);
        v_hi = v_hi.max(v);
    }
    Some((last_u - first_u, v_lo, v_hi))
}

/// Whole-sphere merge for faces that only share latitude rings (two
/// hemispheres on one equator, or caps joined by full-width bands): no
/// group edge runs pole to pole, so the fundamental loop cannot reuse an
/// existing seam. The plan synthesizes one meridian edge between the
/// poles (reusing pole-loop vertices where present), keeps the input
/// pole loops, and drops the shared rings. The reference kernel refuses
/// this shape outright and leaves the halves split; the reference sweep
/// kernel's STEP importer instead manufactures exactly this seam for a
/// sphere bounded by pole loops only, and its general merge path
/// manufactures fresh iso-u seams the same way.
fn closed_sphere_cap_plan(
    body: &Body,
    surface: &Surface,
    internal: &BTreeSet<EdgeId>,
    pole_edges: &[EdgeId],
    edge_uses: &BTreeMap<EdgeId, Vec<(FaceId, Sense)>>,
    synthetic: &mut SyntheticIds,
    options: &HealingOptions,
) -> Option<PeriodicSeamPlan> {
    let Surface::Sphere(sphere) = surface else {
        return None;
    };
    let period = u_period(surface);
    if !period.is_finite() || period <= 0.0 {
        return None;
    }
    let t = options.tolerances;
    // Every shared ring must close the full turn in u at one latitude away
    // from the poles; the pieces between them tile the whole sphere (the
    // group's boundary is only the pole loops), so no cross-ring check is
    // needed.
    if internal.is_empty() {
        return None;
    }
    for &ring in internal {
        let ring_geometry = body.edge(ring).ok()?;
        if ring_geometry.degenerated {
            return None;
        }
        let (span, v_lo, v_hi) = edge_u_span(ring_geometry, surface, period)?;
        let ring_allowed = t.linear.max(ring_geometry.tolerance).max(1.0e-9);
        let angular = ring_allowed / sphere.radius();
        let v_mean = 0.5 * (v_lo + v_hi);
        // The ring stays at one latitude and covers the whole turn (a
        // tolerance for the sampled unwrap).
        if v_hi - v_lo > angular
            || 0.5 * std::f64::consts::PI - v_mean.abs() <= angular
            || (span - period).abs() > 0.05 * period
        {
            return None;
        }
    }
    let center = sphere.center();
    let radius = sphere.radius();
    let z = sphere.z_dir();
    let north_point = center + z * radius;
    let south_point = center - z * radius;
    let mut north_vertex = None;
    let mut south_vertex = None;
    let mut pole_loops = Vec::with_capacity(pole_edges.len());
    for &edge in pole_edges {
        let geometry = body.edge(edge).ok()?;
        if !geometry.degenerated {
            return None;
        }
        // A pole belongs to one loop use across the body.
        if edge_uses.get(&edge).is_none_or(|uses| uses.len() != 1) {
            return None;
        }
        let vertex = body.topo().edge_start(edge)?;
        let Ok(point) = body.point(vertex) else {
            return None;
        };
        let pole_allowed = t.linear.max(geometry.tolerance).max(1.0e-9);
        if (point - north_point).norm() <= pole_allowed {
            north_vertex.get_or_insert(vertex);
        } else if (point - south_point).norm() <= pole_allowed {
            south_vertex.get_or_insert(vertex);
        } else {
            return None;
        }
        pole_loops.push(Loop {
            uses: vec![EdgeUse {
                edge,
                sense: Sense::Forward,
            }],
        });
    }
    let mut new_vertices = Vec::new();
    let south = match south_vertex {
        Some(vertex) => vertex,
        None => {
            let vertex = synthetic.take_vertex();
            new_vertices.push((vertex, south_point));
            vertex
        }
    };
    let north = match north_vertex {
        Some(vertex) => vertex,
        None => {
            let vertex = synthetic.take_vertex();
            new_vertices.push((vertex, north_point));
            vertex
        }
    };
    let seam = synthetic.take_edge();
    let meridian = Curve3::Circle(Circle3::try_new(center, sphere.x_dir(), z, radius).ok()?);
    let range = (-0.5 * std::f64::consts::PI, 0.5 * std::f64::consts::PI);
    let tolerance = t.linear.max(1.0e-9);
    let (_, v_south) = project_point_to_surface(surface, south_point)?;
    let (_, v_north) = project_point_to_surface(surface, north_point)?;
    let curve_forward =
        linear_uv_curve(Point2::new(0.0, v_south), Point2::new(0.0, v_north), range)?;
    let curve_reversed = linear_uv_curve(
        Point2::new(period, v_south),
        Point2::new(period, v_north),
        range,
    )?;
    let seam_geometry = EdgeGeometry {
        curve: meridian.clone(),
        range,
        tolerance,
        degenerated: false,
    };
    let deviation_forward = pcurve_fit_deviation(&curve_forward, &seam_geometry, surface, 8);
    let deviation_reversed = pcurve_fit_deviation(&curve_reversed, &seam_geometry, surface, 8);
    if !deviation_forward.is_finite()
        || deviation_forward > tolerance
        || !deviation_reversed.is_finite()
        || deviation_reversed > tolerance
    {
        return None;
    }
    let mut loops = vec![Loop {
        uses: vec![
            EdgeUse {
                edge: seam,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: seam,
                sense: Sense::Reversed,
            },
        ],
    }];
    loops.extend(pole_loops);
    let mut outer = vec![true];
    outer.extend(std::iter::repeat_n(false, loops.len() - 1));
    Some(PeriodicSeamPlan {
        loops,
        outer,
        pcurves: vec![
            Pcurve {
                edge: seam,
                curve: curve_forward,
                range,
                sense: Some(Sense::Forward),
            },
            Pcurve {
                edge: seam,
                curve: curve_reversed,
                range,
                sense: Some(Sense::Reversed),
            },
        ],
        kept_edges: BTreeSet::new(),
        max_deviation: deviation_forward.max(deviation_reversed),
        new_vertices,
        new_edges: vec![NewEdgeSpec {
            edge: seam,
            start: south,
            end: north,
            curve: meridian,
            range,
            tolerance,
        }],
    })
}

fn closed_sphere_plan(
    body: &Body,
    surface: &Surface,
    internal: &BTreeSet<EdgeId>,
    edge_uses: &BTreeMap<EdgeId, Vec<(FaceId, Sense)>>,
    options: &HealingOptions,
) -> Option<PeriodicSeamPlan> {
    let Surface::Sphere(sphere) = surface else {
        return None;
    };
    let period = u_period(surface);
    if !period.is_finite() || period <= 0.0 {
        return None;
    }
    let t = options.tolerances;
    let north = sphere.center() + sphere.z_dir() * sphere.radius();
    let south = sphere.center() - sphere.z_dir() * sphere.radius();
    for &edge in internal {
        if edge_uses.get(&edge).is_none_or(|uses| uses.len() != 2) {
            continue;
        }
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            continue;
        }
        let (Some(start), Some(end)) = (body.topo().edge_start(edge), body.topo().edge_end(edge))
        else {
            continue;
        };
        if start == end {
            continue;
        }
        let (Ok(p_start), Ok(p_end)) = (body.point(start), body.point(end)) else {
            continue;
        };
        let allowed = t.linear.max(geometry.tolerance).max(1.0e-9);
        let pole_tolerance = 4.0 * allowed;
        let at_poles = ((p_start - south).norm() <= pole_tolerance
            && (p_end - north).norm() <= pole_tolerance)
            || ((p_start - north).norm() <= pole_tolerance
                && (p_end - south).norm() <= pole_tolerance);
        if !at_poles {
            continue;
        }
        let (t0, t1) = geometry.range;
        if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
            continue;
        }
        let (Ok(c0), Ok(c1)) = (geometry.curve.point(t0), geometry.curve.point(t1)) else {
            continue;
        };
        if (c0 - p_start).norm() > pole_tolerance || (c1 - p_end).norm() > pole_tolerance {
            continue;
        }
        let Some((u_ref, _)) = edge_iso_u_line(geometry, surface, period, 4.0 * allowed) else {
            continue;
        };
        let (Some((_, v0)), Some((_, v1))) = (
            project_point_to_surface(surface, c0),
            project_point_to_surface(surface, c1),
        ) else {
            continue;
        };
        let range = (t0, t1);
        let Some(curve_forward) =
            linear_uv_curve(Point2::new(u_ref, v0), Point2::new(u_ref, v1), range)
        else {
            continue;
        };
        let Some(curve_reversed) = linear_uv_curve(
            Point2::new(u_ref + period, v0),
            Point2::new(u_ref + period, v1),
            range,
        ) else {
            continue;
        };
        let deviation_forward = pcurve_fit_deviation(&curve_forward, geometry, surface, 8);
        let deviation_reversed = pcurve_fit_deviation(&curve_reversed, geometry, surface, 8);
        if !deviation_forward.is_finite()
            || deviation_forward > allowed
            || !deviation_reversed.is_finite()
            || deviation_reversed > allowed
        {
            continue;
        }
        let loops = vec![Loop {
            uses: vec![
                EdgeUse {
                    edge,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge,
                    sense: Sense::Reversed,
                },
            ],
        }];
        let pcurves = vec![
            Pcurve {
                edge,
                curve: curve_forward,
                range,
                sense: Some(Sense::Forward),
            },
            Pcurve {
                edge,
                curve: curve_reversed,
                range,
                sense: Some(Sense::Reversed),
            },
        ];
        let mut kept_edges = BTreeSet::new();
        kept_edges.insert(edge);
        return Some(PeriodicSeamPlan {
            loops,
            outer: vec![true],
            pcurves,
            kept_edges,
            max_deviation: deviation_forward.max(deviation_reversed),
            new_vertices: Vec::new(),
            new_edges: Vec::new(),
        });
    }
    None
}

struct TorusPathEdge {
    edge: EdgeId,
    sense: Sense,
    delta_v: f64,
    range: (f64, f64),
}

fn traversal_uv(
    geometry: &EdgeGeometry,
    surface: &Surface,
    u_period: f64,
    v_period: f64,
    forward: bool,
) -> Option<(Point2<f64>, Point2<f64>)> {
    if geometry.degenerated {
        return None;
    }
    let (t0, t1) = geometry.range;
    if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
        return None;
    }
    let (t_start, t_end) = if forward { (t0, t1) } else { (t1, t0) };
    let p0 = geometry.curve.point(t_start).ok()?;
    let (u0, v0) = project_point_to_surface(surface, p0)?;
    let start = Point2::new(u0, v0);
    let mut previous = start;
    const SAMPLES: usize = 16;
    for step in 1..=SAMPLES {
        let fraction = step as f64 / SAMPLES as f64;
        let t = t_start + (t_end - t_start) * fraction;
        let point = geometry.curve.point(t).ok()?;
        let (u_raw, v_raw) = project_point_to_surface(surface, point)?;
        let u = unwrap_u(previous.x, u_raw, u_period);
        let v = unwrap_u(previous.y, v_raw, v_period);
        previous = Point2::new(u, v);
    }
    Some((start, previous))
}

fn seam_chain(
    body: &Body,
    start: VertexId,
    seams: &BTreeSet<EdgeId>,
) -> Option<Vec<(EdgeId, VertexId, VertexId)>> {
    let mut remaining: Vec<EdgeId> = seams.iter().copied().collect();
    let mut at = start;
    let mut chain = Vec::with_capacity(remaining.len());
    while !remaining.is_empty() {
        let index = remaining.iter().position(|&edge| {
            let (Some(end_start), Some(end_end)) =
                (body.topo().edge_start(edge), body.topo().edge_end(edge))
            else {
                return false;
            };
            end_start == at || end_end == at
        })?;
        let edge = remaining.remove(index);
        let start_vertex = body.topo().edge_start(edge)?;
        let end_vertex = body.topo().edge_end(edge)?;
        if start_vertex == end_vertex {
            return None;
        }
        let (from, to) = if start_vertex == at {
            (start_vertex, end_vertex)
        } else if end_vertex == at {
            (end_vertex, start_vertex)
        } else {
            return None;
        };
        chain.push((edge, from, to));
        at = to;
        if at == start && !remaining.is_empty() {
            return None;
        }
    }
    if at != start {
        return None;
    }
    Some(chain)
}

fn torus_path_edges(
    body: &Body,
    surface: &Surface,
    u_period: f64,
    v_period: f64,
    chain: &[(EdgeId, VertexId, VertexId)],
) -> Option<Vec<TorusPathEdge>> {
    let mut path = Vec::with_capacity(chain.len());
    for &(edge, from, to) in chain {
        let geometry = body.edge(edge).ok()?;
        let start_vertex = body.topo().edge_start(edge)?;
        let end_vertex = body.topo().edge_end(edge)?;
        let sense = if start_vertex == from && end_vertex == to {
            Sense::Forward
        } else if end_vertex == from && start_vertex == to {
            Sense::Reversed
        } else {
            return None;
        };
        let (traversal_start, traversal_end) =
            traversal_uv(geometry, surface, u_period, v_period, sense.is_forward())?;
        let delta_u = traversal_end.x - traversal_start.x;
        if delta_u.abs() > 1.0e-6 * u_period.max(1.0) {
            return None;
        }
        path.push(TorusPathEdge {
            edge,
            sense,
            delta_v: traversal_end.y - traversal_start.y,
            range: geometry.range,
        });
    }
    Some(path)
}

#[allow(clippy::too_many_arguments)]
fn closed_torus_plan(
    body: &Body,
    surface: &Surface,
    internal: &BTreeSet<EdgeId>,
    member_seams: &BTreeSet<EdgeId>,
    edge_uses: &BTreeMap<EdgeId, Vec<(FaceId, Sense)>>,
    options: &HealingOptions,
) -> Option<PeriodicSeamPlan> {
    let Surface::Torus(_) = surface else {
        return None;
    };
    let u_period = u_period(surface);
    let v_period = std::f64::consts::TAU;
    if !u_period.is_finite() || u_period <= 0.0 {
        return None;
    }
    for &edge in member_seams {
        let geometry = body.edge(edge).ok()?;
        if geometry.degenerated || edge_uses.get(&edge).is_none_or(|uses| uses.len() != 2) {
            return None;
        }
    }
    let t = options.tolerances;
    for &seam_edge in internal {
        if edge_uses.get(&seam_edge).is_none_or(|uses| uses.len() != 2) {
            continue;
        }
        let Ok(geometry) = body.edge(seam_edge) else {
            continue;
        };
        if geometry.degenerated {
            continue;
        }
        let (Some(cycle_start), Some(cycle_end)) = (
            body.topo().edge_start(seam_edge),
            body.topo().edge_end(seam_edge),
        ) else {
            continue;
        };
        if cycle_start != cycle_end {
            continue;
        }
        let (t0, t1) = geometry.range;
        if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
            continue;
        }
        let allowed = t.linear.max(geometry.tolerance).max(1.0e-9);
        let Some((vertex_point, first_point)) = body
            .point(cycle_start)
            .ok()
            .zip(geometry.curve.point(t0).ok())
        else {
            continue;
        };
        if (first_point - vertex_point).norm() > 4.0 * allowed {
            continue;
        }
        let Some((uv_start, uv_end)) = traversal_uv(geometry, surface, u_period, v_period, true)
        else {
            continue;
        };
        let delta_u = uv_end.x - uv_start.x;
        if delta_u < 0.0 || (delta_u - u_period).abs() > 0.05 * u_period {
            continue;
        }
        let v_base = uv_start.y;
        let u_start = uv_start.x;
        let Some(chain) = seam_chain(body, cycle_start, member_seams) else {
            continue;
        };
        let Some(mut path) = torus_path_edges(body, surface, u_period, v_period, &chain) else {
            continue;
        };
        let mut total_v: f64 = path.iter().map(|edge| edge.delta_v).sum();
        if (total_v.abs() - v_period).abs() > 0.05 * v_period {
            continue;
        }
        if total_v < 0.0 {
            let reversed_chain: Vec<(EdgeId, VertexId, VertexId)> = chain
                .iter()
                .rev()
                .map(|&(edge, from, to)| (edge, to, from))
                .collect();
            let Some(reversed_path) =
                torus_path_edges(body, surface, u_period, v_period, &reversed_chain)
            else {
                continue;
            };
            total_v = reversed_path.iter().map(|edge| edge.delta_v).sum();
            if (total_v - v_period).abs() > 0.05 * v_period {
                continue;
            }
            path = reversed_path;
        }
        let u_after = u_start + delta_u;
        let range = (t0, t1);
        let Some(cycle_curve_low) = linear_uv_curve(
            Point2::new(u_start, v_base),
            Point2::new(u_start + delta_u, v_base),
            range,
        ) else {
            continue;
        };
        let v_top = v_base + total_v;
        let Some(cycle_curve_high) = linear_uv_curve(
            Point2::new(u_start, v_top),
            Point2::new(u_start + delta_u, v_top),
            range,
        ) else {
            continue;
        };
        let cycle_dev_low = pcurve_fit_deviation(&cycle_curve_low, geometry, surface, 8);
        let cycle_dev_high = pcurve_fit_deviation(&cycle_curve_high, geometry, surface, 8);
        if !cycle_dev_low.is_finite()
            || cycle_dev_low > allowed
            || !cycle_dev_high.is_finite()
            || cycle_dev_high > allowed
        {
            continue;
        }
        let mut max_deviation = cycle_dev_low.max(cycle_dev_high);
        let mut pcurves = vec![
            Pcurve {
                edge: seam_edge,
                curve: cycle_curve_low,
                range,
                sense: Some(Sense::Forward),
            },
            Pcurve {
                edge: seam_edge,
                curve: cycle_curve_high,
                range,
                sense: Some(Sense::Reversed),
            },
        ];
        let mut kept_edges: BTreeSet<EdgeId> = BTreeSet::new();
        kept_edges.insert(seam_edge);
        let mut loop_uses = vec![EdgeUse {
            edge: seam_edge,
            sense: Sense::Forward,
        }];
        let mut current_v = v_base;
        let mut path_ok = true;
        for edge in &path {
            let Ok(edge_geometry) = body.edge(edge.edge) else {
                path_ok = false;
                break;
            };
            let edge_allowed = t.linear.max(edge_geometry.tolerance);
            let v_from = current_v;
            let v_to = current_v + edge.delta_v;
            let (low_start, low_end) = (Point2::new(u_after, v_from), Point2::new(u_after, v_to));
            let (start_uv, end_uv) = if edge.sense.is_forward() {
                (low_start, low_end)
            } else {
                (low_end, low_start)
            };
            let Some(curve_after) = linear_uv_curve(start_uv, end_uv, edge.range) else {
                path_ok = false;
                break;
            };
            let (back_start, back_end) = (Point2::new(u_start, v_from), Point2::new(u_start, v_to));
            let (start_back, end_back) = if edge.sense.is_forward() {
                (back_start, back_end)
            } else {
                (back_end, back_start)
            };
            let Some(curve_at) = linear_uv_curve(start_back, end_back, edge.range) else {
                path_ok = false;
                break;
            };
            let dev_after = pcurve_fit_deviation(&curve_after, edge_geometry, surface, 8);
            let dev_at = pcurve_fit_deviation(&curve_at, edge_geometry, surface, 8);
            if !dev_after.is_finite()
                || dev_after > edge_allowed
                || !dev_at.is_finite()
                || dev_at > edge_allowed
            {
                path_ok = false;
                break;
            }
            max_deviation = max_deviation.max(dev_after.max(dev_at));
            pcurves.push(Pcurve {
                edge: edge.edge,
                curve: curve_after,
                range: edge.range,
                sense: Some(edge.sense),
            });
            pcurves.push(Pcurve {
                edge: edge.edge,
                curve: curve_at,
                range: edge.range,
                sense: Some(edge.sense.flipped()),
            });
            loop_uses.push(EdgeUse {
                edge: edge.edge,
                sense: edge.sense,
            });
            kept_edges.insert(edge.edge);
            current_v = v_to;
        }
        if !path_ok || (current_v - v_top).abs() > 1.0e-6 * v_period.max(1.0) {
            continue;
        }
        loop_uses.push(EdgeUse {
            edge: seam_edge,
            sense: Sense::Reversed,
        });
        for edge in path.iter().rev() {
            loop_uses.push(EdgeUse {
                edge: edge.edge,
                sense: edge.sense.flipped(),
            });
        }
        let loops = vec![Loop { uses: loop_uses }];
        return Some(PeriodicSeamPlan {
            loops,
            outer: vec![true],
            pcurves,
            kept_edges,
            max_deviation,
            new_vertices: Vec::new(),
            new_edges: Vec::new(),
        });
    }
    None
}

/// Whole-torus merge for pieces split along the major angle: every piece
/// spans a u window with the full v turn and its boundary is tube circles
/// (constant u, full v) shared with the neighboring pieces; no piece
/// carries a seam of its own. One shared circle is reused as the merged
/// seam with two pcurve branches a whole u period apart; the other shared
/// circles vanish. Because the group's boundary is empty and every shared
/// circle is crossed within the group, the pieces tile the whole torus, so
/// no separate coverage check is needed.
fn closed_torus_usplit_plan(
    body: &Body,
    surface: &Surface,
    internal: &BTreeSet<EdgeId>,
    edge_uses: &BTreeMap<EdgeId, Vec<(FaceId, Sense)>>,
    options: &HealingOptions,
) -> Option<PeriodicSeamPlan> {
    let Surface::Torus(_) = surface else {
        return None;
    };
    let period = u_period(surface);
    let v_period = std::f64::consts::TAU;
    if !period.is_finite() || period <= 0.0 || internal.is_empty() {
        return None;
    }
    let t = options.tolerances;
    for &edge in internal {
        let geometry = body.edge(edge).ok()?;
        if geometry.degenerated {
            return None;
        }
        if edge_uses.get(&edge).is_none_or(|uses| uses.len() != 2) {
            return None;
        }
        let (Some(start), Some(end)) = (body.topo().edge_start(edge), body.topo().edge_end(edge))
        else {
            return None;
        };
        if start != end {
            return None;
        }
        let (t0, t1) = geometry.range;
        if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
            return None;
        }
        let allowed = t.linear.max(geometry.tolerance).max(1.0e-9);
        let (_, samples) = edge_iso_u_line(geometry, surface, period, allowed)?;
        // The circle must sweep the whole turn in v, not an arc of the
        // tube; the unwrapped samples also carry the closed edge's v
        // travel (its endpoints coincide in 3d, so the raw projections
        // alone cannot tell the turn).
        let (v_start, v_end) = unwrap_samples(&samples, v_period)?;
        if ((v_end - v_start).abs() - v_period).abs() > 0.05 * v_period {
            return None;
        }
    }
    // Deterministic seam: the first qualifying circle by edge id.
    let seam_edge = *internal.iter().next()?;
    let geometry = body.edge(seam_edge).ok()?;
    let allowed = t.linear.max(geometry.tolerance).max(1.0e-9);
    let (u_ref, samples) = edge_iso_u_line(geometry, surface, period, allowed)?;
    let (v_start, v_end) = unwrap_samples(&samples, v_period)?;
    let range = geometry.range;
    let curve_forward = linear_uv_curve(
        Point2::new(u_ref, v_start),
        Point2::new(u_ref, v_end),
        range,
    )?;
    let curve_reversed = linear_uv_curve(
        Point2::new(u_ref + period, v_start),
        Point2::new(u_ref + period, v_end),
        range,
    )?;
    let deviation_forward = pcurve_fit_deviation(&curve_forward, geometry, surface, 8);
    let deviation_reversed = pcurve_fit_deviation(&curve_reversed, geometry, surface, 8);
    if !deviation_forward.is_finite()
        || deviation_forward > allowed
        || !deviation_reversed.is_finite()
        || deviation_reversed > allowed
    {
        return None;
    }
    let loops = vec![Loop {
        uses: vec![
            EdgeUse {
                edge: seam_edge,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: seam_edge,
                sense: Sense::Reversed,
            },
        ],
    }];
    let pcurves = vec![
        Pcurve {
            edge: seam_edge,
            curve: curve_forward,
            range,
            sense: Some(Sense::Forward),
        },
        Pcurve {
            edge: seam_edge,
            curve: curve_reversed,
            range,
            sense: Some(Sense::Reversed),
        },
    ];
    let mut kept_edges = BTreeSet::new();
    kept_edges.insert(seam_edge);
    Some(PeriodicSeamPlan {
        loops,
        outer: vec![true],
        pcurves,
        kept_edges,
        max_deviation: deviation_forward.max(deviation_reversed),
        new_vertices: Vec::new(),
        new_edges: Vec::new(),
    })
}

/// The first and last v of an iso-u sample walk, unwrapping each raw
/// projection onto the branch nearest the previous one.
fn unwrap_samples(samples: &[Point2<f64>], v_period: f64) -> Option<(f64, f64)> {
    let first = samples.first()?.y;
    let mut previous = first;
    let mut last = first;
    for sample in &samples[1..] {
        last = unwrap_u(previous, sample.y, v_period);
        previous = last;
    }
    Some((first, last))
}

/// Whole-cone merge for pieces split along the major angle down to the
/// apex: the pieces share their generatrices (iso-u open lines ending at
/// the apex), the surviving boundary is the rim — one closed chain
/// winding the full turn at one height — plus optional apex pole loops.
/// One shared generatrix is reused as the seam with two pcurve branches a
/// whole turn apart; the other generatrices vanish; the rim chain and the
/// pole loops carry into the merged face.
#[allow(clippy::too_many_arguments)]
fn closed_cone_plan(
    body: &Body,
    surface: &Surface,
    internal: &BTreeSet<EdgeId>,
    surviving: &[usize],
    records: &[SourceUse],
    edge_uses: &BTreeMap<EdgeId, Vec<(FaceId, Sense)>>,
    options: &HealingOptions,
) -> Option<PeriodicSeamPlan> {
    let Surface::Cone(cone) = surface else {
        return None;
    };
    let period = u_period(surface);
    if !period.is_finite() || period <= 0.0 || internal.is_empty() {
        return None;
    }
    let t = options.tolerances;
    let apex = cone.apex();

    // Split the surviving uses into rim pieces and apex pole loops.
    let mut rim_uses: Vec<(EdgeId, Sense)> = Vec::new();
    let mut pole_edges: Vec<EdgeId> = Vec::new();
    for &index in surviving {
        let record = &records[index];
        let Ok(geometry) = body.edge(record.edge) else {
            return None;
        };
        if geometry.degenerated {
            pole_edges.push(record.edge);
        } else {
            rim_uses.push((record.edge, record.sense));
        }
    }
    if rim_uses.is_empty() {
        return None;
    }

    // Every shared edge must be a generatrix: one constant u, one end at
    // the apex.
    for &edge in internal {
        let geometry = body.edge(edge).ok()?;
        if geometry.degenerated {
            return None;
        }
        let (t0, t1) = geometry.range;
        if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
            return None;
        }
        let allowed = t.linear.max(geometry.tolerance).max(1.0e-9);
        edge_iso_u_line(geometry, surface, period, allowed)?;
        let (Ok(p0), Ok(p1)) = (geometry.curve.point(t0), geometry.curve.point(t1)) else {
            return None;
        };
        if (p0 - apex).norm() > 4.0 * allowed && (p1 - apex).norm() > 4.0 * allowed {
            return None;
        }
    }

    // Deterministic seam: the lowest-id shared generatrix.
    let seam = *internal.iter().next()?;
    let seam_geometry = body.edge(seam).ok()?;
    let seam_allowed = t.linear.max(seam_geometry.tolerance).max(1.0e-9);
    let (u_ref, _) = edge_iso_u_line(seam_geometry, surface, period, seam_allowed)?;
    let (s0, s1) = seam_geometry.range;
    let (Ok(sp0), Ok(sp1)) = (seam_geometry.curve.point(s0), seam_geometry.curve.point(s1)) else {
        return None;
    };
    let apex_at_start = (sp0 - apex).norm() <= 4.0 * seam_allowed;
    let apex_vertex = if apex_at_start {
        body.topo().edge_start(seam)?
    } else {
        body.topo().edge_end(seam)?
    };
    let rim_vertex = if apex_at_start {
        body.topo().edge_end(seam)?
    } else {
        body.topo().edge_start(seam)?
    };

    // The rim pieces must link into exactly one closed cycle that starts
    // and ends at the seam's rim vertex.
    let mut ends: BTreeMap<usize, (VertexId, VertexId)> = BTreeMap::new();
    for (index, &(edge, sense)) in rim_uses.iter().enumerate() {
        let (Some(start), Some(end)) = (body.topo().edge_start(edge), body.topo().edge_end(edge))
        else {
            return None;
        };
        let (from, to) = if sense.is_forward() {
            (start, end)
        } else {
            (end, start)
        };
        ends.insert(index, (from, to));
    }
    let mut outgoing: BTreeMap<VertexId, Vec<usize>> = BTreeMap::new();
    for (&index, &(from, _)) in &ends {
        outgoing.entry(from).or_default().push(index);
    }
    let mut chain: Vec<usize> = Vec::new();
    let mut used = vec![false; rim_uses.len()];
    let mut at = rim_vertex;
    loop {
        let list = outgoing.get(&at)?;
        let cursor = list.iter().copied().find(|&k| !used[k])?;
        used[cursor] = true;
        chain.push(cursor);
        at = ends[&cursor].1;
        if at == rim_vertex {
            break;
        }
    }
    if used.iter().any(|flag| !flag) {
        return None;
    }

    // The pole loops only survive when they collapse onto the seam's apex
    // vertex and belong to this group alone.
    let mut pole_loops: Vec<Loop> = Vec::new();
    for &edge in &pole_edges {
        if edge_uses.get(&edge).is_none_or(|uses| uses.len() != 1) {
            return None;
        }
        let vertex = body.topo().edge_start(edge)?;
        if vertex != apex_vertex {
            return None;
        }
        pole_loops.push(Loop {
            uses: vec![EdgeUse {
                edge,
                sense: Sense::Forward,
            }],
        });
    }

    // Walk the rim chain from the seam's longitude, unwrapping u as the
    // pieces connect; each piece gets a horizontal pcurve, and together
    // they must wind the full turn.
    let mut cursor_u = u_ref;
    let mut max_deviation = 0.0f64;
    let mut rim_pcurves: Vec<Pcurve> = Vec::with_capacity(chain.len());
    for &index in &chain {
        let (edge, sense) = rim_uses[index];
        let geometry = body.edge(edge).ok()?;
        let allowed = t.linear.max(geometry.tolerance).max(1.0e-9);
        let (t0, t1) = geometry.range;
        if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
            return None;
        }
        const SAMPLES: usize = 8;
        let mut walked: Vec<(f64, Point2<f64>)> = Vec::with_capacity(SAMPLES + 1);
        for step in 0..=SAMPLES {
            let fraction = step as f64 / SAMPLES as f64;
            let raw = if sense.is_forward() {
                t0 + (t1 - t0) * fraction
            } else {
                t1 - (t1 - t0) * fraction
            };
            let Ok(point) = geometry.curve.point(raw) else {
                return None;
            };
            let (u_raw, v) = project_point_to_surface(surface, point)?;
            let u = unwrap_u(cursor_u, u_raw, period);
            cursor_u = u;
            walked.push((raw, Point2::new(u, v)));
        }
        // The pcurve rides the edge's own parameter order, not the
        // traversal order.
        let &(_, first_uv) = walked.first()?;
        let &(_, last_uv) = walked.last()?;
        let (start_uv, end_uv) = if sense.is_forward() {
            (first_uv, last_uv)
        } else {
            (last_uv, first_uv)
        };
        let curve = linear_uv_curve(start_uv, end_uv, (t0, t1))?;
        let deviation = pcurve_fit_deviation(&curve, geometry, surface, 8);
        if !deviation.is_finite() || deviation > allowed {
            return None;
        }
        max_deviation = max_deviation.max(deviation);
        rim_pcurves.push(Pcurve {
            edge,
            curve,
            range: (t0, t1),
            sense: None,
        });
    }
    if ((cursor_u - u_ref).abs() - period).abs() > 0.05 * period {
        return None;
    }

    // Seam pcurves: vertical lines at the seam's longitude and a whole
    // turn away, spanning apex to rim.
    let (_, v_start) = project_point_to_surface(surface, sp0)?;
    let (_, v_end) = project_point_to_surface(surface, sp1)?;
    let seam_range = (s0, s1);
    let seam_forward = linear_uv_curve(
        Point2::new(u_ref, v_start),
        Point2::new(u_ref, v_end),
        seam_range,
    )?;
    let seam_reversed = linear_uv_curve(
        Point2::new(u_ref + period, v_start),
        Point2::new(u_ref + period, v_end),
        seam_range,
    )?;
    let deviation_forward = pcurve_fit_deviation(&seam_forward, seam_geometry, surface, 8);
    let deviation_reversed = pcurve_fit_deviation(&seam_reversed, seam_geometry, surface, 8);
    if !deviation_forward.is_finite()
        || deviation_forward > seam_allowed
        || !deviation_reversed.is_finite()
        || deviation_reversed > seam_allowed
    {
        return None;
    }
    max_deviation = max_deviation.max(deviation_forward.max(deviation_reversed));

    // The loop: seam down from the apex, the rim chain round the full
    // turn, seam back up; the pole loops trail as their own bounds.
    let seam_in = if apex_at_start {
        Sense::Forward
    } else {
        Sense::Reversed
    };
    let mut loop_uses = vec![EdgeUse {
        edge: seam,
        sense: seam_in,
    }];
    for &index in &chain {
        let (edge, sense) = rim_uses[index];
        loop_uses.push(EdgeUse { edge, sense });
    }
    loop_uses.push(EdgeUse {
        edge: seam,
        sense: seam_in.flipped(),
    });
    let mut loops = vec![Loop { uses: loop_uses }];
    loops.extend(pole_loops);
    let mut outer = vec![true];
    outer.extend(std::iter::repeat_n(false, loops.len() - 1));
    let mut pcurves = rim_pcurves;
    pcurves.push(Pcurve {
        edge: seam,
        curve: seam_forward,
        range: seam_range,
        sense: Some(Sense::Forward),
    });
    pcurves.push(Pcurve {
        edge: seam,
        curve: seam_reversed,
        range: seam_range,
        sense: Some(Sense::Reversed),
    });
    let mut kept_edges = BTreeSet::new();
    kept_edges.insert(seam);
    Some(PeriodicSeamPlan {
        loops,
        outer,
        pcurves,
        kept_edges,
        max_deviation,
        new_vertices: Vec::new(),
        new_edges: Vec::new(),
    })
}

#[allow(clippy::too_many_arguments)]
fn periodic_seam_plan(
    body: &Body,
    surface: &Surface,
    cycles: &[Vec<usize>],
    records: &[SourceUse],
    ends: &BTreeMap<usize, (VertexId, VertexId)>,
    measures: &[CycleMeasure],
    internal: &BTreeSet<EdgeId>,
    member_seams: &BTreeSet<EdgeId>,
    edge_uses: &BTreeMap<EdgeId, Vec<(FaceId, Sense)>>,
    options: &HealingOptions,
) -> Option<PeriodicSeamPlan> {
    let t = options.tolerances;
    let period = u_period(surface);
    if !period.is_finite() || period <= 0.0 {
        return None;
    }
    if !matches!(
        surface,
        Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_)
    ) {
        return None;
    }
    let wrapping: Vec<usize> = measures
        .iter()
        .enumerate()
        .filter_map(|(index, measure)| measure.wraps.then_some(index))
        .collect();
    if wrapping.len() != 2 {
        return None;
    }
    let (first, second) = (wrapping[0], wrapping[1]);
    let (m1, m2) = (measures.get(first)?, measures.get(second)?);
    if m1.winding.abs() != 1 || m2.winding.abs() != 1 || m1.winding + m2.winding != 0 {
        return None;
    }
    if (m1.total_u - m1.winding as f64 * period).abs() > 0.05 * period
        || (m2.total_u - m2.winding as f64 * period).abs() > 0.05 * period
    {
        return None;
    }
    let (p_index, n_index) = if m1.winding == 1 {
        (first, second)
    } else {
        (second, first)
    };
    let cycle_vertices = |cycle: &[usize]| -> Option<BTreeMap<VertexId, Point2<f64>>> {
        let mut map: BTreeMap<VertexId, Point2<f64>> = BTreeMap::new();
        for &index in cycle {
            let (from, to) = ends.get(&index)?;
            for vertex in [*from, *to] {
                if map.contains_key(&vertex) {
                    continue;
                }
                let point = body.point(vertex).ok()?;
                let (u, v) = project_point_to_surface(surface, point)?;
                map.insert(vertex, Point2::new(u, v));
            }
        }
        Some(map)
    };
    let p_vertices = cycle_vertices(cycles.get(p_index)?)?;
    let n_vertices = cycle_vertices(cycles.get(n_index)?)?;
    let mut hole_vertices: BTreeSet<VertexId> = BTreeSet::new();
    let mut hole_spans: Vec<(f64, f64)> = Vec::new();
    for (index, (cycle, measure)) in cycles.iter().zip(measures).enumerate() {
        if index == p_index || index == n_index {
            continue;
        }
        if measure.wraps {
            return None;
        }
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for sample in &measure.samples {
            lo = lo.min(sample.x);
            hi = hi.max(sample.x);
        }
        if !(lo.is_finite() && hi.is_finite()) {
            return None;
        }
        if hi - lo >= period - 1.0e-9 * period {
            return None;
        }
        hole_spans.push((lo, hi));
        for &rec_index in cycle {
            let (from, to) = ends.get(&rec_index)?;
            hole_vertices.insert(*from);
            hole_vertices.insert(*to);
        }
    }
    let eps = 1.0e-9 * period;
    let clear = |u: f64| -> bool {
        hole_spans.iter().all(|&(lo, hi)| {
            let center = 0.5 * (lo + hi);
            let w = unwrap_u(center, u, period);
            !(w > lo + eps && w < hi - eps)
        })
    };
    let angle_tol = 1.0e-6f64;

    struct SeamEdge {
        edge: EdgeId,
        u: f64,
        start: VertexId,
        end: VertexId,
    }
    let candidate_edges: BTreeSet<EdgeId> = internal
        .iter()
        .chain(member_seams.iter())
        .copied()
        .collect();
    let mut seam_edges: Vec<SeamEdge> = Vec::new();
    for &edge in &candidate_edges {
        let Some(global) = edge_uses.get(&edge) else {
            continue;
        };
        if global.len() != 2 {
            continue;
        }
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            continue;
        }
        let tolerance = 4.0 * t.linear.max(geometry.tolerance).max(1.0e-9);
        let Some((u_ref, _)) = edge_iso_u_line(geometry, surface, period, tolerance) else {
            continue;
        };
        let (Some(start), Some(end)) = (body.topo().edge_start(edge), body.topo().edge_end(edge))
        else {
            continue;
        };
        if start == end {
            continue;
        }
        seam_edges.push(SeamEdge {
            edge,
            u: u_ref,
            start,
            end,
        });
    }
    seam_edges.sort_by_key(|item| item.edge);

    struct SeamChoice {
        path: Vec<(EdgeId, VertexId, VertexId)>,
        p_pos: usize,
        n_pos: usize,
        u_start: f64,
    }
    let mut tried: BTreeSet<EdgeId> = BTreeSet::new();
    let mut chosen: Option<SeamChoice> = None;
    for candidate in &seam_edges {
        if tried.contains(&candidate.edge) {
            continue;
        }
        let mut group_edges: Vec<&SeamEdge> = Vec::new();
        for other in &seam_edges {
            if wrap_abs_diff(other.u, candidate.u, period) <= angle_tol {
                group_edges.push(other);
                tried.insert(other.edge);
            }
        }
        let mut adjacency: BTreeMap<VertexId, Vec<(EdgeId, VertexId)>> = BTreeMap::new();
        for item in &group_edges {
            adjacency
                .entry(item.start)
                .or_default()
                .push((item.edge, item.end));
            adjacency
                .entry(item.end)
                .or_default()
                .push((item.edge, item.start));
        }
        for list in adjacency.values_mut() {
            list.sort_by_key(|(edge, _)| *edge);
        }
        for (&start_vertex, start_uv) in &p_vertices {
            if !clear(start_uv.x) {
                continue;
            }
            let Some(p_pos) = cycle_position(&cycles[p_index], ends, start_vertex) else {
                continue;
            };
            if cycle_adjacent_iso_u(body, surface, period, &cycles[p_index], p_pos, records) {
                continue;
            }
            let mut visited: BTreeSet<VertexId> = BTreeSet::new();
            let mut parent: BTreeMap<VertexId, (VertexId, EdgeId)> = BTreeMap::new();
            let mut queue: Vec<VertexId> = vec![start_vertex];
            visited.insert(start_vertex);
            let mut reach: Option<VertexId> = None;
            let mut head = 0usize;
            while head < queue.len() {
                let at = queue[head];
                head += 1;
                if at != start_vertex && n_vertices.contains_key(&at) {
                    reach = Some(at);
                    break;
                }
                if let Some(neighbors) = adjacency.get(&at) {
                    for &(edge, next) in neighbors {
                        if visited.insert(next) {
                            parent.insert(next, (at, edge));
                            queue.push(next);
                        }
                    }
                }
            }
            let Some(end_vertex) = reach else {
                continue;
            };
            let Some(n_pos) = cycle_position(&cycles[n_index], ends, end_vertex) else {
                continue;
            };
            if cycle_adjacent_iso_u(body, surface, period, &cycles[n_index], n_pos, records) {
                continue;
            }
            let Some(end_uv) = n_vertices.get(&end_vertex) else {
                continue;
            };
            if wrap_abs_diff(end_uv.x, start_uv.x, period) > angle_tol {
                continue;
            }
            let mut path: Vec<(EdgeId, VertexId, VertexId)> = Vec::new();
            let mut current = end_vertex;
            let mut path_ok = true;
            while current != start_vertex {
                let Some(&(prev, edge)) = parent.get(&current) else {
                    path_ok = false;
                    break;
                };
                path.push((edge, prev, current));
                current = prev;
            }
            if !path_ok {
                continue;
            }
            path.reverse();
            if path.is_empty() {
                continue;
            }
            let mut intermediate_ok = true;
            for &(_, from, to) in &path {
                for vertex in [from, to] {
                    if vertex == start_vertex || vertex == end_vertex {
                        continue;
                    }
                    if p_vertices.contains_key(&vertex)
                        || n_vertices.contains_key(&vertex)
                        || hole_vertices.contains(&vertex)
                    {
                        intermediate_ok = false;
                        break;
                    }
                }
                if !intermediate_ok {
                    break;
                }
            }
            if !intermediate_ok {
                continue;
            }
            chosen = Some(SeamChoice {
                path,
                p_pos,
                n_pos,
                u_start: start_uv.x,
            });
            break;
        }
        if chosen.is_some() {
            break;
        }
    }
    let SeamChoice {
        path,
        p_pos,
        n_pos,
        u_start,
    } = chosen?;
    let u_after = u_start + period;

    let mut seam_pcurves: Vec<Pcurve> = Vec::new();
    let mut path_senses: Vec<Sense> = Vec::with_capacity(path.len());
    let mut max_deviation = 0.0f64;
    let mut kept_edges: BTreeSet<EdgeId> = BTreeSet::new();
    for &(edge, from_vertex, to_vertex) in &path {
        let geometry = body.edge(edge).ok()?;
        let (t0, t1) = geometry.range;
        let p0 = geometry.curve.point(t0).ok()?;
        let p1 = geometry.curve.point(t1).ok()?;
        let (_, v0) = project_point_to_surface(surface, p0)?;
        let (_, v1) = project_point_to_surface(surface, p1)?;
        let range = (t0, t1);
        let curve_at = linear_uv_curve(Point2::new(u_start, v0), Point2::new(u_start, v1), range)?;
        let curve_after =
            linear_uv_curve(Point2::new(u_after, v0), Point2::new(u_after, v1), range)?;
        let allowed = t.linear.max(geometry.tolerance);
        let deviation = pcurve_fit_deviation(&curve_at, geometry, surface, 8);
        let deviation_after = pcurve_fit_deviation(&curve_after, geometry, surface, 8);
        if !deviation.is_finite()
            || deviation > allowed
            || !deviation_after.is_finite()
            || deviation_after > allowed
        {
            return None;
        }
        max_deviation = max_deviation.max(deviation.max(deviation_after));
        let edge_start = body.topo().edge_start(edge)?;
        let edge_end = body.topo().edge_end(edge)?;
        let sense = if edge_start == from_vertex && edge_end == to_vertex {
            Sense::Forward
        } else if edge_end == from_vertex && edge_start == to_vertex {
            Sense::Reversed
        } else {
            return None;
        };
        seam_pcurves.push(Pcurve {
            edge,
            curve: curve_after,
            range,
            sense: Some(sense),
        });
        seam_pcurves.push(Pcurve {
            edge,
            curve: curve_at,
            range,
            sense: Some(sense.flipped()),
        });
        path_senses.push(sense);
        kept_edges.insert(edge);
    }

    let rotate_cycle = |cycle: &[usize], position: usize| -> Vec<EdgeUse> {
        (0..cycle.len())
            .map(|offset| {
                let index = cycle[(position + offset) % cycle.len()];
                EdgeUse {
                    edge: records[index].edge,
                    sense: records[index].sense,
                }
            })
            .collect()
    };
    let mut loop_uses = rotate_cycle(&cycles[p_index], p_pos);
    for (index, &(edge, _, _)) in path.iter().enumerate() {
        loop_uses.push(EdgeUse {
            edge,
            sense: path_senses[index],
        });
    }
    loop_uses.extend(rotate_cycle(&cycles[n_index], n_pos));
    for (index, &(edge, _, _)) in path.iter().enumerate().rev() {
        loop_uses.push(EdgeUse {
            edge,
            sense: path_senses[index].flipped(),
        });
    }
    let mut loops = vec![Loop { uses: loop_uses }];
    let mut outer = vec![true];
    for (index, cycle) in cycles.iter().enumerate() {
        if index == p_index || index == n_index {
            continue;
        }
        let uses = cycle
            .iter()
            .map(|&record| EdgeUse {
                edge: records[record].edge,
                sense: records[record].sense,
            })
            .collect();
        loops.push(Loop { uses });
        outer.push(false);
    }
    Some(PeriodicSeamPlan {
        loops,
        outer,
        pcurves: seam_pcurves,
        kept_edges,
        max_deviation,
        new_vertices: Vec::new(),
        new_edges: Vec::new(),
    })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Vector2, Vector3, Vector4};
    use ocad_brep::Curve3;
    use ocad_geom::{
        BSplineCurve, Circle3, Cone, Curve2, Cylinder, Ellipse3, Line2, Line3, Plane, Sphere, Torus,
    };
    use ocad_math::Tolerances;

    fn plane_z0() -> Plane {
        Plane::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap()
    }

    fn add_line_edge(
        body: &mut Body,
        from: VertexId,
        to: VertexId,
        p0: Point3<f64>,
        p1: Point3<f64>,
        t: &Tolerances,
    ) -> EdgeId {
        let delta = p1 - p0;
        let length = delta.norm();
        let line = Line3::try_new(p0, delta / length).unwrap();
        body.add_edge(from, to, Curve3::Line(line), (0.0, length), t.linear)
            .unwrap()
    }

    fn two_adjacent_faces() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let p00 = body.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let p10 = body.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let p20 = body.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let p21 = body.add_vertex(Point3::new(2.0, 1.0, 0.0));
        let p11 = body.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let p01 = body.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let bottom_a = add_line_edge(
            &mut body,
            p00,
            p10,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            &t,
        );
        let shared = add_line_edge(
            &mut body,
            p10,
            p11,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            &t,
        );
        let top_a = add_line_edge(
            &mut body,
            p11,
            p01,
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            &t,
        );
        let left_a = add_line_edge(
            &mut body,
            p01,
            p00,
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(0.0, 0.0, 0.0),
            &t,
        );
        let bottom_b = add_line_edge(
            &mut body,
            p10,
            p20,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            &t,
        );
        let right_b = add_line_edge(
            &mut body,
            p20,
            p21,
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 1.0, 0.0),
            &t,
        );
        let top_b = add_line_edge(
            &mut body,
            p21,
            p11,
            Point3::new(2.0, 1.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            &t,
        );
        let plane = plane_z0();
        let face_a = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom_a,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: shared,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: top_a,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: left_a,
                        sense: Sense::Forward,
                    },
                ],
            }],
            Surface::Plane(plane.clone()),
            true,
            t.linear,
        );
        let face_b = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: right_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: top_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: shared,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Plane(plane),
            true,
            t.linear,
        );
        let pcurve = Pcurve {
            edge: bottom_a,
            curve: Curve2::Line(
                Line2::try_new(Point2::new(0.0, 0.0), Vector2::new(1.0, 0.0)).unwrap(),
            ),
            range: (0.0, 1.0),
            sense: None,
        };
        body.add_face_pcurve(face_a, pcurve).unwrap();
        body.add_shell(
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
            t.linear,
        );
        body
    }

    #[test]
    fn adjacent_planar_faces_merge_and_drop_the_shared_edge() {
        let body = two_adjacent_faces();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 4);
        assert_eq!(repair.body.topo().len_vertices(), 4);
        let face = FaceId(0);
        let geometry = repair.body.face(face).unwrap();
        assert_eq!(geometry.surface, Surface::Plane(plane_z0()));
        assert!(geometry.sense);
        assert_eq!(geometry.outer, vec![true]);
        assert_eq!(geometry.pcurves.len(), 1);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 4);
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
            }
        )));
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::RedundantEdgesMerged {
                edges_merged: 2,
                vertices_removed: 2,
            }
        )));
        assert!(
            !repair
                .report
                .residual
                .iter()
                .any(|defect| matches!(defect, crate::Defect::UnmatchedEdgeOrientation { .. }))
        );
        let area = ocad_topoalgo::face_area(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        assert!((area - 2.0).abs() < 1.0e-9, "area {area}");
    }

    fn frame_faces() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let coords = [
            (0.0, 0.0),
            (3.0, 0.0),
            (3.0, 3.0),
            (0.0, 3.0),
            (1.0, 1.0),
            (2.0, 1.0),
            (1.0, 2.0),
            (2.0, 2.0),
        ];
        let mut vertices = Vec::new();
        for &(x, y) in &coords {
            vertices.push(body.add_vertex(Point3::new(x, y, 0.0)));
        }
        let mut edges: BTreeMap<(usize, usize), EdgeId> = BTreeMap::new();
        let mut edge = |body: &mut Body, a: usize, b: usize| -> EdgeId {
            let key = (a.min(b), a.max(b));
            if let Some(&existing) = edges.get(&key) {
                return existing;
            }
            let (lo, hi) = key;
            let from = Point3::new(coords[lo].0, coords[lo].1, 0.0);
            let to = Point3::new(coords[hi].0, coords[hi].1, 0.0);
            let id = add_line_edge(body, vertices[lo], vertices[hi], from, to, &t);
            edges.insert(key, id);
            id
        };
        // Four quads around the central hole, each loop oriented CCW.
        let quads: [[usize; 4]; 4] = [[0, 1, 5, 4], [1, 2, 7, 5], [2, 3, 6, 7], [3, 0, 4, 6]];
        let plane = plane_z0();
        let mut faces = Vec::new();
        for quad in quads {
            let mut uses = Vec::new();
            for index in 0..4 {
                let a = quad[index];
                let b = quad[(index + 1) % 4];
                let id = edge(&mut body, a, b);
                let sense = if a < b {
                    Sense::Forward
                } else {
                    Sense::Reversed
                };
                uses.push(EdgeUse { edge: id, sense });
            }
            faces.push(body.add_face(
                vec![Loop { uses }],
                Surface::Plane(plane.clone()),
                true,
                t.linear,
            ));
        }
        body.add_shell(
            faces
                .into_iter()
                .map(|face| FaceUse {
                    face,
                    sense: Sense::Forward,
                })
                .collect(),
            t.linear,
        );
        body
    }

    #[test]
    fn frame_faces_merge_into_one_face_with_an_outer_loop_and_a_hole() {
        let body = frame_faces();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 8);
        let face = FaceId(0);
        let geometry = repair.body.face(face).unwrap();
        assert_eq!(geometry.outer, vec![true, false]);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 2);
        assert_eq!(loops.iter().map(|lp| lp.uses.len()).sum::<usize>(), 8);
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 3,
                edges_removed: 4,
            }
        )));
        let area = ocad_topoalgo::face_area(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        assert!((area - 8.0).abs() < 1.0e-9, "area {area}");
    }

    fn rebuilt_with_second_plane(
        body: &Body,
        face_a_surface: Surface,
        face_a_sense: bool,
        face_b_surface: Surface,
        face_b_sense: bool,
        reverse_b_loop: bool,
    ) -> Body {
        let t = Tolerances::spike();
        let mut rebuilt = Body::new();
        for index in 0..body.topo().len_vertices() {
            rebuilt.add_vertex(body.point(VertexId(index as u32)).unwrap());
        }
        for index in 0..body.topo().len_edges() {
            let edge = EdgeId(index as u32);
            let geometry = body.edge(edge).unwrap();
            let start = body.topo().edge_start(edge).unwrap();
            let end = body.topo().edge_end(edge).unwrap();
            rebuilt
                .add_edge(
                    start,
                    end,
                    geometry.curve.clone(),
                    geometry.range,
                    geometry.tolerance,
                )
                .unwrap();
        }
        let face_a = rebuilt.add_face(
            body.topo().face_loops(FaceId(0)).unwrap().to_vec(),
            face_a_surface,
            face_a_sense,
            t.linear,
        );
        let loops_b: Vec<Loop> = body
            .topo()
            .face_loops(FaceId(1))
            .unwrap()
            .iter()
            .map(|lp| {
                if !reverse_b_loop {
                    return lp.clone();
                }
                Loop {
                    uses: lp
                        .uses
                        .iter()
                        .rev()
                        .map(|use_| EdgeUse {
                            edge: use_.edge,
                            sense: use_.sense.flipped(),
                        })
                        .collect(),
                }
            })
            .collect();
        let face_b = rebuilt.add_face(loops_b, face_b_surface, face_b_sense, t.linear);
        rebuilt.add_shell(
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
            t.linear,
        );
        rebuilt
    }

    fn two_cylinder_patches() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let bottom = |angle: f64| Point3::new(angle.cos(), angle.sin(), 0.0);
        let top = |angle: f64| Point3::new(angle.cos(), angle.sin(), 2.0);
        let half_pi = std::f64::consts::FRAC_PI_2;
        let pi = std::f64::consts::PI;
        let v00 = body.add_vertex(bottom(0.0));
        let v10 = body.add_vertex(bottom(half_pi));
        let v20 = body.add_vertex(bottom(pi));
        let v01 = body.add_vertex(top(0.0));
        let v11 = body.add_vertex(top(half_pi));
        let v21 = body.add_vertex(top(pi));
        let bottom_circle = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let top_circle = Circle3::try_new(
            Point3::new(0.0, 0.0, 2.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let arc =
            |body: &mut Body, circle: &Circle3, range: (f64, f64), from: VertexId, to: VertexId| {
                body.add_edge(from, to, Curve3::Circle(circle.clone()), range, t.linear)
                    .unwrap()
            };
        let bottom_a = arc(&mut body, &bottom_circle, (0.0, half_pi), v00, v10);
        let bottom_b = arc(&mut body, &bottom_circle, (half_pi, pi), v10, v20);
        let top_a = arc(&mut body, &top_circle, (0.0, half_pi), v01, v11);
        let top_b = arc(&mut body, &top_circle, (half_pi, pi), v11, v21);
        let gen_left = add_line_edge(
            &mut body,
            v00,
            v01,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 2.0),
            &t,
        );
        let gen_mid = add_line_edge(
            &mut body,
            v10,
            v11,
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 2.0),
            &t,
        );
        let gen_right = add_line_edge(
            &mut body,
            v20,
            v21,
            Point3::new(-1.0, 0.0, 0.0),
            Point3::new(-1.0, 0.0, 2.0),
            &t,
        );
        let cylinder = Cylinder::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let face_a = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom_a,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: gen_mid,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: top_a,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: gen_left,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Cylinder(cylinder.clone()),
            true,
            t.linear,
        );
        let face_b = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: gen_right,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: top_b,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: gen_mid,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Cylinder(cylinder),
            true,
            t.linear,
        );
        body.add_face_pcurve(
            face_b,
            Pcurve {
                edge: gen_right,
                curve: Curve2::Line(
                    Line2::try_new(Point2::new(pi, 0.0), Vector2::new(0.0, 1.0)).unwrap(),
                ),
                range: (0.0, 2.0),
                sense: None,
            },
        )
        .unwrap();
        body.add_shell(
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
            t.linear,
        );
        body
    }

    #[test]
    fn adjacent_cylindrical_patches_merge_and_keep_their_pcurve() {
        let body = two_cylinder_patches();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 4);
        assert_eq!(repair.body.topo().len_vertices(), 4);
        let face = FaceId(0);
        let geometry = repair.body.face(face).unwrap();
        assert_eq!(geometry.outer, vec![true]);
        assert_eq!(geometry.pcurves.len(), 1);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 4);
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
            }
        )));
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::RedundantEdgesMerged {
                edges_merged: 2,
                vertices_removed: 2,
            }
        )));
        let area = ocad_topoalgo::face_area(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        assert!(
            (area - 2.0 * std::f64::consts::PI).abs() < 1.0e-9,
            "area {area}"
        );
    }

    fn full_cylinder_halves() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let pi = std::f64::consts::PI;
        let tau = std::f64::consts::TAU;
        let v00 = body.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v10 = body.add_vertex(Point3::new(-1.0, 0.0, 0.0));
        let v01 = body.add_vertex(Point3::new(1.0, 0.0, 2.0));
        let v11 = body.add_vertex(Point3::new(-1.0, 0.0, 2.0));
        let bottom_circle = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let top_circle = Circle3::try_new(
            Point3::new(0.0, 0.0, 2.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let arc =
            |body: &mut Body, circle: &Circle3, range: (f64, f64), from: VertexId, to: VertexId| {
                body.add_edge(from, to, Curve3::Circle(circle.clone()), range, t.linear)
                    .unwrap()
            };
        let bottom_a = arc(&mut body, &bottom_circle, (0.0, pi), v00, v10);
        let bottom_b = arc(&mut body, &bottom_circle, (pi, tau), v10, v00);
        let top_a = arc(&mut body, &top_circle, (0.0, pi), v01, v11);
        let top_b = arc(&mut body, &top_circle, (pi, tau), v11, v01);
        let gen0 = add_line_edge(
            &mut body,
            v00,
            v01,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 2.0),
            &t,
        );
        let gen_pi = add_line_edge(
            &mut body,
            v10,
            v11,
            Point3::new(-1.0, 0.0, 0.0),
            Point3::new(-1.0, 0.0, 2.0),
            &t,
        );
        let cylinder = Cylinder::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let face_a = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom_a,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: gen_pi,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: top_a,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: gen0,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Cylinder(cylinder.clone()),
            true,
            t.linear,
        );
        let face_b = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: gen0,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: top_b,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: gen_pi,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Cylinder(cylinder),
            true,
            t.linear,
        );
        body.add_shell(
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
            t.linear,
        );
        body
    }

    #[test]
    fn full_cylinder_halves_merge_with_a_reconstructed_seam() {
        let body = full_cylinder_halves();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 3);
        assert_eq!(repair.body.topo().len_vertices(), 2);
        let face = FaceId(0);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 4);
        let seam = loops[0]
            .uses
            .iter()
            .find(|use_| matches!(repair.body.edge(use_.edge).unwrap().curve, Curve3::Line(_)))
            .map(|use_| use_.edge)
            .unwrap();
        let seam_uses: Vec<Sense> = loops[0]
            .uses
            .iter()
            .filter(|use_| use_.edge == seam)
            .map(|use_| use_.sense)
            .collect();
        assert_eq!(seam_uses.len(), 2);
        assert_ne!(seam_uses[0], seam_uses[1]);
        let branches: Vec<&Pcurve> = repair.body.face_pcurves(face, seam).collect();
        assert_eq!(branches.len(), 2);
        assert!(branches.iter().any(|p| p.sense == Some(Sense::Forward)));
        assert!(branches.iter().any(|p| p.sense == Some(Sense::Reversed)));
        let tau = std::f64::consts::TAU;
        let geometry = repair.body.edge(seam).unwrap();
        let mid = 0.5 * (geometry.range.0 + geometry.range.1);
        let forward = repair
            .body
            .edge_parameter_to_uv_for_use(face, seam, Sense::Forward, mid)
            .unwrap();
        let reversed = repair
            .body
            .edge_parameter_to_uv_for_use(face, seam, Sense::Reversed, mid)
            .unwrap();
        assert!(
            ((forward.x - reversed.x).abs() - tau).abs() < 1.0e-9,
            "seam branches {forward:?} {reversed:?}"
        );
        assert!((forward.y - 1.0).abs() < 1.0e-9);
        assert!((reversed.y - 1.0).abs() < 1.0e-9);
        let surface = &repair.body.face(face).unwrap().surface;
        for branch in &branches {
            for step in 0..=4 {
                let t = branch.range.0 + (branch.range.1 - branch.range.0) * step as f64 / 4.0;
                let uv = branch.curve.point(t);
                let on_surface = surface.point(uv.x, uv.y).unwrap();
                let on_edge = geometry.curve.point(t).unwrap();
                assert!(
                    (on_surface - on_edge).norm() < 1.0e-9,
                    "seam pcurve deviation at {t}: {uv:?}"
                );
            }
        }
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
            }
        )));
        let area = ocad_topoalgo::face_area(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        assert!(
            (area - 2.0 * std::f64::consts::PI * 2.0).abs() < 1.0e-9,
            "area {area}"
        );
    }

    fn full_cone_halves() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let pi = std::f64::consts::PI;
        let tau = std::f64::consts::TAU;
        let angle = std::f64::consts::FRAC_PI_4;
        let v00 = body.add_vertex(Point3::new(1.0, 0.0, 1.0));
        let v10 = body.add_vertex(Point3::new(-1.0, 0.0, 1.0));
        let v01 = body.add_vertex(Point3::new(3.0, 0.0, 3.0));
        let v11 = body.add_vertex(Point3::new(-3.0, 0.0, 3.0));
        let bottom_circle = Circle3::try_new(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let top_circle = Circle3::try_new(
            Point3::new(0.0, 0.0, 3.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            3.0,
        )
        .unwrap();
        let arc =
            |body: &mut Body, circle: &Circle3, range: (f64, f64), from: VertexId, to: VertexId| {
                body.add_edge(from, to, Curve3::Circle(circle.clone()), range, t.linear)
                    .unwrap()
            };
        let bottom_a = arc(&mut body, &bottom_circle, (0.0, pi), v00, v10);
        let bottom_b = arc(&mut body, &bottom_circle, (pi, tau), v10, v00);
        let top_a = arc(&mut body, &top_circle, (0.0, pi), v01, v11);
        let top_b = arc(&mut body, &top_circle, (pi, tau), v11, v01);
        let gen0 = add_line_edge(
            &mut body,
            v00,
            v01,
            Point3::new(1.0, 0.0, 1.0),
            Point3::new(3.0, 0.0, 3.0),
            &t,
        );
        let gen_pi = add_line_edge(
            &mut body,
            v10,
            v11,
            Point3::new(-1.0, 0.0, 1.0),
            Point3::new(-3.0, 0.0, 3.0),
            &t,
        );
        let cone = Cone::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            angle,
        )
        .unwrap();
        let face_a = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom_a,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: gen_pi,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: top_a,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: gen0,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Cone(cone.clone()),
            true,
            t.linear,
        );
        let face_b = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: gen0,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: top_b,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: gen_pi,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Cone(cone),
            true,
            t.linear,
        );
        body.add_shell(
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
            t.linear,
        );
        body
    }

    #[test]
    fn full_cone_halves_merge_with_a_reconstructed_seam() {
        let body = full_cone_halves();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 3);
        assert_eq!(repair.body.topo().len_vertices(), 2);
        let face = FaceId(0);
        let seam = repair
            .body
            .topo()
            .face_loops(face)
            .unwrap()
            .iter()
            .flat_map(|lp| &lp.uses)
            .map(|use_| use_.edge)
            .find(|&edge| matches!(repair.body.edge(edge).unwrap().curve, Curve3::Line(_)))
            .unwrap();
        let branches: Vec<&Pcurve> = repair.body.face_pcurves(face, seam).collect();
        assert_eq!(branches.len(), 2);
        let geometry = repair.body.edge(seam).unwrap();
        let surface = &repair.body.face(face).unwrap().surface;
        for branch in &branches {
            assert!(
                matches!(branch.curve, Curve2::Spline(_)),
                "cone seam pcurve stays a linear spline: {:?}",
                branch.curve
            );
            for step in 0..=4 {
                let t = branch.range.0 + (branch.range.1 - branch.range.0) * step as f64 / 4.0;
                let uv = branch.curve.point(t);
                let on_surface = surface.point(uv.x, uv.y).unwrap();
                let on_edge = geometry.curve.point(t).unwrap();
                assert!(
                    (on_surface - on_edge).norm() < 1.0e-9,
                    "cone seam pcurve deviation at {t}: {uv:?}"
                );
            }
        }
        let area = ocad_topoalgo::face_area(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        let expected = 8.0 * std::f64::consts::PI * 2.0f64.sqrt();
        assert!((area - expected).abs() < 1.0e-9, "area {area}");
    }

    fn full_cone_apex_halves() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let pi = std::f64::consts::PI;
        let tau = std::f64::consts::TAU;
        let apex_vertex = body.add_vertex(Point3::origin());
        let v00 = body.add_vertex(Point3::new(1.0, 0.0, 1.0));
        let v10 = body.add_vertex(Point3::new(-1.0, 0.0, 1.0));
        let bottom_circle = Circle3::try_new(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let arc =
            |body: &mut Body, circle: &Circle3, range: (f64, f64), from: VertexId, to: VertexId| {
                body.add_edge(from, to, Curve3::Circle(circle.clone()), range, t.linear)
                    .unwrap()
            };
        let bottom_a = arc(&mut body, &bottom_circle, (0.0, pi), v00, v10);
        let bottom_b = arc(&mut body, &bottom_circle, (pi, tau), v10, v00);
        let gen0 = add_line_edge(
            &mut body,
            v00,
            apex_vertex,
            Point3::new(1.0, 0.0, 1.0),
            Point3::origin(),
            &t,
        );
        let gen_pi = add_line_edge(
            &mut body,
            v10,
            apex_vertex,
            Point3::new(-1.0, 0.0, 1.0),
            Point3::origin(),
            &t,
        );
        let apex_a = body.add_degenerated_edge(apex_vertex, t.linear).unwrap();
        let apex_b = body.add_degenerated_edge(apex_vertex, t.linear).unwrap();
        let cone = Cone::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            std::f64::consts::FRAC_PI_4,
        )
        .unwrap();
        let face_a = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom_a,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: gen_pi,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: apex_a,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: gen0,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Cone(cone.clone()),
            true,
            t.linear,
        );
        let face_b = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: gen0,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: apex_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: gen_pi,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Cone(cone),
            true,
            t.linear,
        );
        body.add_shell(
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
            t.linear,
        );
        body
    }

    #[test]
    fn full_cone_apex_halves_merge_keeping_the_pole_loops() {
        let body = full_cone_apex_halves();
        let options = HealingOptions::new(Tolerances::spike());
        let input_defects = analyze(&body, &options).defects.len();
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        // The seam generatrix, the rim (the two arcs merge into one whole
        // circle in the redundant-edge pass), and both apex pole edges.
        assert_eq!(repair.body.topo().len_edges(), 4);
        assert_eq!(repair.body.topo().len_vertices(), 2);
        let face = FaceId(0);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 3);
        assert_eq!(loops[0].uses.len(), 3);
        let seam = loops[0]
            .uses
            .iter()
            .map(|use_| use_.edge)
            .find(|&edge| matches!(repair.body.edge(edge).unwrap().curve, Curve3::Line(_)))
            .unwrap();
        let seam_uses: Vec<Sense> = loops[0]
            .uses
            .iter()
            .filter(|use_| use_.edge == seam)
            .map(|use_| use_.sense)
            .collect();
        assert_eq!(seam_uses.len(), 2);
        assert_ne!(seam_uses[0], seam_uses[1]);
        for pole_loop in &loops[1..] {
            assert_eq!(pole_loop.uses.len(), 1);
            assert!(
                repair
                    .body
                    .edge(pole_loop.uses[0].edge)
                    .unwrap()
                    .degenerated
            );
        }
        let branches: Vec<&Pcurve> = repair.body.face_pcurves(face, seam).collect();
        assert_eq!(branches.len(), 2);
        let tau = std::f64::consts::TAU;
        let geometry = repair.body.edge(seam).unwrap();
        let mid = 0.5 * (geometry.range.0 + geometry.range.1);
        let forward = repair
            .body
            .edge_parameter_to_uv_for_use(face, seam, Sense::Forward, mid)
            .unwrap();
        let reversed = repair
            .body
            .edge_parameter_to_uv_for_use(face, seam, Sense::Reversed, mid)
            .unwrap();
        assert!(
            ((forward.x - reversed.x).abs() - tau).abs() < 1.0e-9,
            "seam branches {forward:?} {reversed:?}"
        );
        let surface = &repair.body.face(face).unwrap().surface;
        for branch in &branches {
            for step in 0..=4 {
                let t = branch.range.0 + (branch.range.1 - branch.range.0) * step as f64 / 4.0;
                let uv = branch.curve.point(t);
                let on_surface = surface.point(uv.x, uv.y).unwrap();
                let on_edge = geometry.curve.point(t).unwrap();
                assert!(
                    (on_surface - on_edge).norm() < 1.0e-9,
                    "cone seam pcurve deviation at {t}: {uv:?}"
                );
            }
        }
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
            }
        )));
        let area = ocad_topoalgo::face_area(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        let expected = std::f64::consts::PI * std::f64::consts::SQRT_2;
        assert!((area - expected).abs() < 1.0e-9, "area {area}");
        // The rim stays a free edge exactly as before the merge and the
        // merge introduces no new defect (the redundant-edge pass can only
        // lower the count).
        let output_defects = analyze(&repair.body, &options).defects;
        assert!(output_defects.len() <= input_defects, "defect count rose");
        assert!(
            output_defects
                .iter()
                .all(|defect| matches!(defect, crate::Defect::FreeEdge { .. })),
            "unexpected defects: {output_defects:?}"
        );
    }

    fn sphere_ring_bands() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let tau = std::f64::consts::TAU;
        let pi = std::f64::consts::PI;
        let radius = 1.0f64;
        let ring_z = 0.5f64;
        let ring_r = (radius * radius - ring_z * ring_z).sqrt();
        let north = body.add_vertex(Point3::new(0.0, 0.0, radius));
        let south = body.add_vertex(Point3::new(0.0, 0.0, -radius));
        let ring_north_vertex = body.add_vertex(Point3::new(ring_r, 0.0, ring_z));
        let ring_south_vertex = body.add_vertex(Point3::new(ring_r, 0.0, -ring_z));
        let ring_north_circle = Circle3::try_new(
            Point3::new(0.0, 0.0, ring_z),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            ring_r,
        )
        .unwrap();
        let ring_south_circle = Circle3::try_new(
            Point3::new(0.0, 0.0, -ring_z),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            ring_r,
        )
        .unwrap();
        let ring_north = body
            .add_edge(
                ring_north_vertex,
                ring_north_vertex,
                Curve3::Circle(ring_north_circle),
                (0.0, tau),
                t.linear,
            )
            .unwrap();
        let ring_south = body
            .add_edge(
                ring_south_vertex,
                ring_south_vertex,
                Curve3::Circle(ring_south_circle),
                (0.0, tau),
                t.linear,
            )
            .unwrap();
        let pole_north = body.add_degenerated_edge(north, t.linear).unwrap();
        let pole_south = body.add_degenerated_edge(south, t.linear).unwrap();
        let sphere = Sphere::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            radius,
        )
        .unwrap();
        let face_north_cap = body.add_face(
            vec![
                Loop {
                    uses: vec![EdgeUse {
                        edge: ring_north,
                        sense: Sense::Forward,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: pole_north,
                        sense: Sense::Forward,
                    }],
                },
            ],
            Surface::Sphere(sphere.clone()),
            true,
            t.linear,
        );
        let face_band = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: ring_north,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: ring_south,
                        sense: Sense::Forward,
                    },
                ],
            }],
            Surface::Sphere(sphere.clone()),
            true,
            t.linear,
        );
        let face_south_cap = body.add_face(
            vec![
                Loop {
                    uses: vec![EdgeUse {
                        edge: ring_south,
                        sense: Sense::Reversed,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: pole_south,
                        sense: Sense::Forward,
                    }],
                },
            ],
            Surface::Sphere(sphere),
            true,
            t.linear,
        );
        let latitude = (pi / 6.0).sin();
        assert!((latitude - ring_z).abs() < 1.0e-12);
        body.add_shell(
            vec![
                FaceUse {
                    face: face_north_cap,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: face_band,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: face_south_cap,
                    sense: Sense::Forward,
                },
            ],
            t.linear,
        );
        body
    }

    #[test]
    fn sphere_cap_band_cap_with_poles_merge_into_a_seam_bounded_ball() {
        let body = sphere_ring_bands();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        // The synthesized seam plus the two kept pole loops.
        assert_eq!(repair.body.topo().len_edges(), 3);
        assert_eq!(repair.body.topo().len_vertices(), 2);
        let face = FaceId(0);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 3);
        assert_eq!(loops[0].uses.len(), 2);
        let seam = loops[0].uses[0].edge;
        assert_eq!(loops[0].uses[1].edge, seam);
        for pole_loop in &loops[1..] {
            assert_eq!(pole_loop.uses.len(), 1);
            assert!(
                repair
                    .body
                    .edge(pole_loop.uses[0].edge)
                    .unwrap()
                    .degenerated
            );
        }
        let branches: Vec<&Pcurve> = repair.body.face_pcurves(face, seam).collect();
        assert_eq!(branches.len(), 2);
        assert!(analyze(&repair.body, &options).is_valid());
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 2,
                edges_removed: 2,
            }
        )));
        let volume = ocad_topoalgo::face_volume(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        let expected = 4.0 * std::f64::consts::PI / 3.0;
        assert!((volume - expected).abs() < 1.0e-9, "volume {volume}");
    }

    fn stacked_full_cylinder_bands() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let tau = std::f64::consts::TAU;
        let v0 = body.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v1 = body.add_vertex(Point3::new(1.0, 0.0, 1.0));
        let v2 = body.add_vertex(Point3::new(1.0, 0.0, 2.0));
        let ring = |z: f64| {
            Circle3::try_new(
                Point3::new(0.0, 0.0, z),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                1.0,
            )
            .unwrap()
        };
        let bottom = body
            .add_edge(v0, v0, Curve3::Circle(ring(0.0)), (0.0, tau), t.linear)
            .unwrap();
        let middle = body
            .add_edge(v1, v1, Curve3::Circle(ring(1.0)), (0.0, tau), t.linear)
            .unwrap();
        let top = body
            .add_edge(v2, v2, Curve3::Circle(ring(2.0)), (0.0, tau), t.linear)
            .unwrap();
        let seam_a = add_line_edge(
            &mut body,
            v0,
            v1,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 1.0),
            &t,
        );
        let seam_b = add_line_edge(
            &mut body,
            v1,
            v2,
            Point3::new(1.0, 0.0, 1.0),
            Point3::new(1.0, 0.0, 2.0),
            &t,
        );
        let cylinder = Cylinder::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let face_a = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: seam_a,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: middle,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: seam_a,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Cylinder(cylinder.clone()),
            true,
            t.linear,
        );
        let face_b = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: middle,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: seam_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: top,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: seam_b,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Cylinder(cylinder),
            true,
            t.linear,
        );
        body.add_shell(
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
            t.linear,
        );
        body
    }

    #[test]
    fn stacked_seamed_cylinder_bands_merge_and_join_their_seams() {
        let body = stacked_full_cylinder_bands();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 4);
        assert_eq!(repair.body.topo().len_vertices(), 3);
        let face = FaceId(0);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 6);
        let mut seam_edges: BTreeSet<EdgeId> = BTreeSet::new();
        for use_ in &loops[0].uses {
            let geometry = repair.body.edge(use_.edge).unwrap();
            if matches!(geometry.curve, Curve3::Line(_)) {
                seam_edges.insert(use_.edge);
            }
        }
        assert_eq!(seam_edges.len(), 2);
        let tau = std::f64::consts::TAU;
        for &seam in &seam_edges {
            assert_eq!(repair.body.face_pcurves(face, seam).count(), 2);
            let geometry = repair.body.edge(seam).unwrap();
            let mid = 0.5 * (geometry.range.0 + geometry.range.1);
            let forward = repair
                .body
                .edge_parameter_to_uv_for_use(face, seam, Sense::Forward, mid)
                .unwrap();
            let reversed = repair
                .body
                .edge_parameter_to_uv_for_use(face, seam, Sense::Reversed, mid)
                .unwrap();
            assert!(
                ((forward.x - reversed.x).abs() - tau).abs() < 1.0e-9,
                "seam branches {forward:?} {reversed:?}"
            );
        }
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
            }
        )));
        let area = ocad_topoalgo::face_area(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        assert!(
            (area - 4.0 * std::f64::consts::PI).abs() < 1.0e-9,
            "area {area}"
        );
    }

    fn sphere_meridian_halves() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let pi = std::f64::consts::PI;
        let south = body.add_vertex(Point3::new(0.0, 0.0, -1.0));
        let north = body.add_vertex(Point3::new(0.0, 0.0, 1.0));
        let meridian_a = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap();
        let meridian_b = Circle3::try_new(
            Point3::origin(),
            Vector3::new(-1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap();
        let edge_b = body
            .add_edge(
                south,
                north,
                Curve3::Circle(meridian_b),
                (-0.5 * pi, 0.5 * pi),
                t.linear,
            )
            .unwrap();
        let edge_a = body
            .add_edge(
                south,
                north,
                Curve3::Circle(meridian_a),
                (-0.5 * pi, 0.5 * pi),
                t.linear,
            )
            .unwrap();
        let sphere = Sphere::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap();
        let face_a = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: edge_a,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: edge_b,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Sphere(sphere.clone()),
            true,
            t.linear,
        );
        let face_b = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: edge_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: edge_a,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Sphere(sphere),
            true,
            t.linear,
        );
        body.add_shell(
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
            t.linear,
        );
        body
    }

    #[test]
    fn sphere_meridian_halves_merge_into_a_seam_bounded_ball() {
        let body = sphere_meridian_halves();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 1);
        assert_eq!(repair.body.topo().len_vertices(), 2);
        let face = FaceId(0);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 2);
        assert_ne!(loops[0].uses[0].sense, loops[0].uses[1].sense);
        let seam = loops[0].uses[0].edge;
        assert_eq!(loops[0].uses[1].edge, seam);
        let branches: Vec<&Pcurve> = repair.body.face_pcurves(face, seam).collect();
        assert_eq!(branches.len(), 2);
        let tau = std::f64::consts::TAU;
        let geometry = repair.body.edge(seam).unwrap();
        let mid = 0.5 * (geometry.range.0 + geometry.range.1);
        let forward = repair
            .body
            .edge_parameter_to_uv_for_use(face, seam, Sense::Forward, mid)
            .unwrap();
        let reversed = repair
            .body
            .edge_parameter_to_uv_for_use(face, seam, Sense::Reversed, mid)
            .unwrap();
        assert!(
            ((forward.x - reversed.x).abs() - tau).abs() < 1.0e-9,
            "seam branches {forward:?} {reversed:?}"
        );
        assert!((forward.y - reversed.y).abs() < 1.0e-9);
        let surface = &repair.body.face(face).unwrap().surface;
        for branch in &branches {
            for step in 0..=4 {
                let t = branch.range.0 + (branch.range.1 - branch.range.0) * step as f64 / 4.0;
                let uv = branch.curve.point(t);
                let on_surface = surface.point(uv.x, uv.y).unwrap();
                let on_edge = geometry.curve.point(t).unwrap();
                assert!(
                    (on_surface - on_edge).norm() < 1.0e-9,
                    "sphere seam pcurve deviation at {t}: {uv:?}"
                );
            }
        }
        assert!(analyze(&repair.body, &options).is_valid());
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
            }
        )));
        let volume = ocad_topoalgo::face_volume(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        let expected = 4.0 * std::f64::consts::PI / 3.0;
        assert!((volume - expected).abs() < 1.0e-9, "volume {volume}");
    }

    fn sphere_equator_caps_with_poles() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let tau = std::f64::consts::TAU;
        let equator_vertex = body.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let equator = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let equator_edge = body
            .add_edge(
                equator_vertex,
                equator_vertex,
                Curve3::Circle(equator),
                (0.0, tau),
                t.linear,
            )
            .unwrap();
        let north = body.add_vertex(Point3::new(0.0, 0.0, 1.0));
        let south = body.add_vertex(Point3::new(0.0, 0.0, -1.0));
        let pole_north = body.add_degenerated_edge(north, t.linear).unwrap();
        let pole_south = body.add_degenerated_edge(south, t.linear).unwrap();
        let sphere = Sphere::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap();
        let face_north = body.add_face(
            vec![
                Loop {
                    uses: vec![EdgeUse {
                        edge: equator_edge,
                        sense: Sense::Forward,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: pole_north,
                        sense: Sense::Forward,
                    }],
                },
            ],
            Surface::Sphere(sphere.clone()),
            true,
            t.linear,
        );
        let face_south = body.add_face(
            vec![
                Loop {
                    uses: vec![EdgeUse {
                        edge: equator_edge,
                        sense: Sense::Reversed,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: pole_south,
                        sense: Sense::Forward,
                    }],
                },
            ],
            Surface::Sphere(sphere),
            true,
            t.linear,
        );
        body.add_shell(
            vec![
                FaceUse {
                    face: face_north,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: face_south,
                    sense: Sense::Forward,
                },
            ],
            t.linear,
        );
        body
    }

    #[test]
    fn sphere_equator_caps_with_pole_loops_merge_into_a_seam_bounded_ball() {
        let body = sphere_equator_caps_with_poles();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        // The synthesized seam plus the two kept pole loops.
        assert_eq!(repair.body.topo().len_edges(), 3);
        assert_eq!(repair.body.topo().len_vertices(), 2);
        let face = FaceId(0);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 3);
        assert_eq!(loops[0].uses.len(), 2);
        let seam = loops[0].uses[0].edge;
        assert_eq!(loops[0].uses[1].edge, seam);
        assert_ne!(loops[0].uses[0].sense, loops[0].uses[1].sense);
        for pole_loop in &loops[1..] {
            assert_eq!(pole_loop.uses.len(), 1);
            let geometry = repair.body.edge(pole_loop.uses[0].edge).unwrap();
            assert!(geometry.degenerated);
            assert_ne!(pole_loop.uses[0].edge, seam);
        }
        let branches: Vec<&Pcurve> = repair.body.face_pcurves(face, seam).collect();
        assert_eq!(branches.len(), 2);
        let tau = std::f64::consts::TAU;
        let geometry = repair.body.edge(seam).unwrap();
        let mid = 0.5 * (geometry.range.0 + geometry.range.1);
        let forward = repair
            .body
            .edge_parameter_to_uv_for_use(face, seam, Sense::Forward, mid)
            .unwrap();
        let reversed = repair
            .body
            .edge_parameter_to_uv_for_use(face, seam, Sense::Reversed, mid)
            .unwrap();
        assert!(
            ((forward.x - reversed.x).abs() - tau).abs() < 1.0e-9,
            "seam branches {forward:?} {reversed:?}"
        );
        assert!((forward.y - reversed.y).abs() < 1.0e-9);
        let surface = &repair.body.face(face).unwrap().surface;
        for branch in &branches {
            for step in 0..=4 {
                let t = branch.range.0 + (branch.range.1 - branch.range.0) * step as f64 / 4.0;
                let uv = branch.curve.point(t);
                let on_surface = surface.point(uv.x, uv.y).unwrap();
                let on_edge = geometry.curve.point(t).unwrap();
                assert!(
                    (on_surface - on_edge).norm() < 1.0e-9,
                    "sphere seam pcurve deviation at {t}: {uv:?}"
                );
            }
        }
        assert!(analyze(&repair.body, &options).is_valid());
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
            }
        )));
        let volume = ocad_topoalgo::face_volume(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        let expected = 4.0 * std::f64::consts::PI / 3.0;
        assert!((volume - expected).abs() < 1.0e-9, "volume {volume}");
    }

    fn sphere_equator_caps_with_own_seams() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let tau = std::f64::consts::TAU;
        let pi = std::f64::consts::PI;
        let equator_vertex = body.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let north = body.add_vertex(Point3::new(0.0, 0.0, 1.0));
        let south = body.add_vertex(Point3::new(0.0, 0.0, -1.0));
        let equator = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let equator_edge = body
            .add_edge(
                equator_vertex,
                equator_vertex,
                Curve3::Circle(equator),
                (0.0, tau),
                t.linear,
            )
            .unwrap();
        // Each cap carries its own quarter meridian seam (equator to pole),
        // used twice inside the face's single wire like a swept half-ball.
        let meridian = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap();
        let seam_north = body
            .add_edge(
                equator_vertex,
                north,
                Curve3::Circle(meridian.clone()),
                (0.0, 0.5 * pi),
                t.linear,
            )
            .unwrap();
        let seam_south = body
            .add_edge(
                south,
                equator_vertex,
                Curve3::Circle(meridian),
                (-0.5 * pi, 0.0),
                t.linear,
            )
            .unwrap();
        let pole_north = body.add_degenerated_edge(north, t.linear).unwrap();
        let pole_south = body.add_degenerated_edge(south, t.linear).unwrap();
        let sphere = Sphere::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap();
        let face_north = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: seam_north,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: pole_north,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: seam_north,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: equator_edge,
                        sense: Sense::Forward,
                    },
                ],
            }],
            Surface::Sphere(sphere.clone()),
            true,
            t.linear,
        );
        let face_south = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: seam_south,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: pole_south,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: seam_south,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: equator_edge,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Sphere(sphere),
            true,
            t.linear,
        );
        body.add_shell(
            vec![
                FaceUse {
                    face: face_north,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: face_south,
                    sense: Sense::Forward,
                },
            ],
            t.linear,
        );
        body
    }

    #[test]
    fn sphere_equator_caps_with_own_seams_and_poles_merge() {
        let body = sphere_equator_caps_with_own_seams();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        // The own quarter meridians and the shared equator all vanish; only
        // the synthesized seam and the two pole edges survive.
        assert_eq!(repair.body.topo().len_edges(), 3);
        assert_eq!(repair.body.topo().len_vertices(), 2);
        let face = FaceId(0);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 3);
        assert_eq!(loops[0].uses.len(), 2);
        assert_eq!(loops[0].uses[0].edge, loops[0].uses[1].edge);
        for pole_loop in &loops[1..] {
            assert_eq!(pole_loop.uses.len(), 1);
            assert!(
                repair
                    .body
                    .edge(pole_loop.uses[0].edge)
                    .unwrap()
                    .degenerated
            );
        }
        assert!(analyze(&repair.body, &options).is_valid());
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
            }
        )));
        let volume = ocad_topoalgo::face_volume(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        let expected = 4.0 * std::f64::consts::PI / 3.0;
        assert!((volume - expected).abs() < 1.0e-9, "volume {volume}");
    }

    fn sphere_equator_caps_without_poles() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let tau = std::f64::consts::TAU;
        let equator_vertex = body.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let equator = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let equator_edge = body
            .add_edge(
                equator_vertex,
                equator_vertex,
                Curve3::Circle(equator),
                (0.0, tau),
                t.linear,
            )
            .unwrap();
        let sphere = Sphere::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap();
        let face_north = body.add_face(
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: equator_edge,
                    sense: Sense::Forward,
                }],
            }],
            Surface::Sphere(sphere.clone()),
            true,
            t.linear,
        );
        let face_south = body.add_face(
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: equator_edge,
                    sense: Sense::Reversed,
                }],
            }],
            Surface::Sphere(sphere),
            true,
            t.linear,
        );
        body.add_shell(
            vec![
                FaceUse {
                    face: face_north,
                    sense: Sense::Forward,
                },
                FaceUse {
                    face: face_south,
                    sense: Sense::Forward,
                },
            ],
            t.linear,
        );
        body
    }

    #[test]
    fn sphere_equator_caps_without_poles_synthesize_seam_and_poles() {
        let body = sphere_equator_caps_without_poles();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 1);
        // Both pole vertices come from the synthesized seam.
        assert_eq!(repair.body.topo().len_vertices(), 2);
        let face = FaceId(0);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 2);
        let seam = loops[0].uses[0].edge;
        assert_eq!(loops[0].uses[1].edge, seam);
        let topo = repair.body.topo();
        let start = topo.edge_start(seam).unwrap();
        let end = topo.edge_end(seam).unwrap();
        assert!(
            (repair.body.point(start).unwrap() - Point3::new(0.0, 0.0, -1.0)).norm() < 1.0e-9,
            "seam starts at the south pole"
        );
        assert!(
            (repair.body.point(end).unwrap() - Point3::new(0.0, 0.0, 1.0)).norm() < 1.0e-9,
            "seam ends at the north pole"
        );
        assert!(analyze(&repair.body, &options).is_valid());
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
            }
        )));
        let volume = ocad_topoalgo::face_volume(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        let expected = 4.0 * std::f64::consts::PI / 3.0;
        assert!((volume - expected).abs() < 1.0e-9, "volume {volume}");
    }

    fn torus_band_halves() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let tau = std::f64::consts::TAU;
        let pi = std::f64::consts::PI;
        let major = 2.0;
        let minor = 1.0;
        let outer_vertex = body.add_vertex(Point3::new(major + minor, 0.0, 0.0));
        let inner_vertex = body.add_vertex(Point3::new(major - minor, 0.0, 0.0));
        let outer_circle = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            major + minor,
        )
        .unwrap();
        let inner_circle = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            major - minor,
        )
        .unwrap();
        let outer = body
            .add_edge(
                outer_vertex,
                outer_vertex,
                Curve3::Circle(outer_circle),
                (0.0, tau),
                t.linear,
            )
            .unwrap();
        let inner = body
            .add_edge(
                inner_vertex,
                inner_vertex,
                Curve3::Circle(inner_circle),
                (0.0, tau),
                t.linear,
            )
            .unwrap();
        let meridian = Circle3::try_new(
            Point3::new(major, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            minor,
        )
        .unwrap();
        let seam_bottom = body
            .add_edge(
                inner_vertex,
                outer_vertex,
                Curve3::Circle(meridian.clone()),
                (pi, tau),
                t.linear,
            )
            .unwrap();
        let seam_top = body
            .add_edge(
                outer_vertex,
                inner_vertex,
                Curve3::Circle(meridian),
                (0.0, pi),
                t.linear,
            )
            .unwrap();
        let torus = Torus::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            major,
            minor,
        )
        .unwrap();
        let face_a = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: outer,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: seam_top,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: inner,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: seam_top,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Torus(torus.clone()),
            true,
            t.linear,
        );
        let face_b = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: inner,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: seam_bottom,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: outer,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: seam_bottom,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Torus(torus),
            true,
            t.linear,
        );
        body.add_shell(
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
            t.linear,
        );
        body
    }

    #[test]
    fn torus_band_halves_merge_into_one_fundamental_polygon_face() {
        let body = torus_band_halves();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 3);
        assert_eq!(repair.body.topo().len_vertices(), 2);
        let face = FaceId(0);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 6);
        let mut seam_edges: BTreeSet<EdgeId> = BTreeSet::new();
        for use_ in &loops[0].uses {
            seam_edges.insert(use_.edge);
        }
        assert_eq!(seam_edges.len(), 3);
        for &seam in &seam_edges {
            assert_eq!(repair.body.face_pcurves(face, seam).count(), 2);
            let geometry = repair.body.edge(seam).unwrap();
            let mid = 0.5 * (geometry.range.0 + geometry.range.1);
            let forward = repair
                .body
                .edge_parameter_to_uv_for_use(face, seam, Sense::Forward, mid)
                .unwrap();
            let reversed = repair
                .body
                .edge_parameter_to_uv_for_use(face, seam, Sense::Reversed, mid)
                .unwrap();
            let delta = (forward - reversed).norm();
            let tau = std::f64::consts::TAU;
            assert!(
                (delta - tau).abs() < 1.0e-9,
                "torus seam branches {forward:?} {reversed:?}"
            );
        }
        assert!(analyze(&repair.body, &options).is_valid());
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
            }
        )));
        let volume = ocad_topoalgo::face_volume(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        let expected = 2.0 * std::f64::consts::PI * std::f64::consts::PI * 2.0;
        assert!((volume - expected).abs() < 1.0e-9, "volume {volume}");
    }

    /// Tube circles (constant u, full v turn) at the given major angles;
    /// each circle carries its own vertex at the parameter-zero point.
    fn torus_tube_circle(body: &mut Body, torus: &Torus, u: f64, minor: f64, t: f64) -> EdgeId {
        let tau = std::f64::consts::TAU;
        let radial = torus.x_dir() * u.cos() + torus.y_dir() * u.sin();
        let center = torus.center() + torus.z_dir() * 0.0 + radial * torus.major_radius();
        let circle = Circle3::try_new(center, radial, torus.z_dir(), minor).unwrap();
        let vertex = body.add_vertex(center + radial * minor);
        body.add_edge(vertex, vertex, Curve3::Circle(circle), (0.0, tau), t)
            .unwrap()
    }

    fn torus_u_halves() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let pi = std::f64::consts::PI;
        let torus = Torus::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            2.0,
            1.0,
        )
        .unwrap();
        let c0 = torus_tube_circle(&mut body, &torus, 0.0, 1.0, t.linear);
        let chalf = torus_tube_circle(&mut body, &torus, pi, 1.0, t.linear);
        let face_a = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: chalf,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: c0,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Torus(torus.clone()),
            true,
            t.linear,
        );
        let face_b = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: c0,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: chalf,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Torus(torus),
            true,
            t.linear,
        );
        body.add_shell(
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
            t.linear,
        );
        body
    }

    #[test]
    fn torus_u_halves_without_seams_merge_into_a_seam_bounded_whole_torus() {
        let body = torus_u_halves();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        // One shared tube circle survives as the seam; the other vanishes.
        assert_eq!(repair.body.topo().len_edges(), 1);
        assert_eq!(repair.body.topo().len_vertices(), 1);
        let face = FaceId(0);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 2);
        let seam = loops[0].uses[0].edge;
        assert_eq!(loops[0].uses[1].edge, seam);
        assert_ne!(loops[0].uses[0].sense, loops[0].uses[1].sense);
        let branches: Vec<&Pcurve> = repair.body.face_pcurves(face, seam).collect();
        assert_eq!(branches.len(), 2);
        let geometry = repair.body.edge(seam).unwrap();
        let mid = 0.5 * (geometry.range.0 + geometry.range.1);
        let forward = repair
            .body
            .edge_parameter_to_uv_for_use(face, seam, Sense::Forward, mid)
            .unwrap();
        let reversed = repair
            .body
            .edge_parameter_to_uv_for_use(face, seam, Sense::Reversed, mid)
            .unwrap();
        let tau = std::f64::consts::TAU;
        assert!(
            ((forward.x - reversed.x).abs() - tau).abs() < 1.0e-9,
            "seam branches {forward:?} {reversed:?}"
        );
        let surface = &repair.body.face(face).unwrap().surface;
        for branch in &branches {
            for step in 0..=4 {
                let t = branch.range.0 + (branch.range.1 - branch.range.0) * step as f64 / 4.0;
                let uv = branch.curve.point(t);
                let on_surface = surface.point(uv.x, uv.y).unwrap();
                let on_edge = geometry.curve.point(t).unwrap();
                assert!(
                    (on_surface - on_edge).norm() < 1.0e-9,
                    "torus seam pcurve deviation at {t}: {uv:?}"
                );
            }
        }
        assert!(analyze(&repair.body, &options).is_valid());
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
            }
        )));
        let volume = ocad_topoalgo::face_volume(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        let expected = 2.0 * std::f64::consts::PI * std::f64::consts::PI * 2.0;
        assert!((volume - expected).abs() < 1.0e-9, "volume {volume}");
    }

    fn torus_u_quarters() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let half_pi = std::f64::consts::FRAC_PI_2;
        let torus = Torus::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            2.0,
            1.0,
        )
        .unwrap();
        let circles: Vec<EdgeId> = (0..4)
            .map(|k| torus_tube_circle(&mut body, &torus, half_pi * k as f64, 1.0, t.linear))
            .collect();
        let mut faces = Vec::new();
        for k in 0..4 {
            let next = circles[(k + 1) % 4];
            let face = body.add_face(
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: next,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: circles[k],
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                Surface::Torus(torus.clone()),
                true,
                t.linear,
            );
            faces.push(face);
        }
        let uses: Vec<FaceUse> = faces
            .into_iter()
            .map(|face| FaceUse {
                face,
                sense: Sense::Forward,
            })
            .collect();
        body.add_shell(uses, t.linear);
        body
    }

    #[test]
    fn torus_u_quarters_without_seams_merge_into_a_seam_bounded_whole_torus() {
        let body = torus_u_quarters();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        // One shared tube circle survives as the seam; three vanish.
        assert_eq!(repair.body.topo().len_edges(), 1);
        assert_eq!(repair.body.topo().len_vertices(), 1);
        let face = FaceId(0);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 2);
        assert!(analyze(&repair.body, &options).is_valid());
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 3,
                edges_removed: 3,
            }
        )));
        let volume = ocad_topoalgo::face_volume(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        let expected = 2.0 * std::f64::consts::PI * std::f64::consts::PI * 2.0;
        assert!((volume - expected).abs() < 1.0e-9, "volume {volume}");
    }

    #[test]
    fn torus_v_bands_without_seams_stay_split() {
        // Two pieces spanning v halves share full-u circles (constant v);
        // they lack any iso-u seam circle, so the whole-torus plan refuses
        // and the group stays untouched.
        let t = Tolerances::spike();
        let mut body = Body::new();
        let tau = std::f64::consts::TAU;
        let major = 2.0;
        let minor = 1.0;
        let torus = Torus::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            major,
            minor,
        )
        .unwrap();
        let outer_vertex = body.add_vertex(Point3::new(major + minor, 0.0, 0.0));
        let inner_vertex = body.add_vertex(Point3::new(major - minor, 0.0, 0.0));
        let outer = body
            .add_edge(
                outer_vertex,
                outer_vertex,
                Curve3::Circle(
                    Circle3::try_new(
                        Point3::origin(),
                        Vector3::new(1.0, 0.0, 0.0),
                        Vector3::new(0.0, 1.0, 0.0),
                        major + minor,
                    )
                    .unwrap(),
                ),
                (0.0, tau),
                t.linear,
            )
            .unwrap();
        let inner = body
            .add_edge(
                inner_vertex,
                inner_vertex,
                Curve3::Circle(
                    Circle3::try_new(
                        Point3::origin(),
                        Vector3::new(1.0, 0.0, 0.0),
                        Vector3::new(0.0, 1.0, 0.0),
                        major - minor,
                    )
                    .unwrap(),
                ),
                (0.0, tau),
                t.linear,
            )
            .unwrap();
        let face_a = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: outer,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: inner,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Torus(torus.clone()),
            true,
            t.linear,
        );
        let face_b = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: inner,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: outer,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            Surface::Torus(torus),
            true,
            t.linear,
        );
        body.add_shell(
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
            t.linear,
        );
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 2);
        assert_eq!(repair.body.topo().len_edges(), 2);
        assert!(
            repair
                .report
                .actions
                .iter()
                .all(|action| !matches!(action, HealAction::SameDomainUnified { .. }))
        );
    }

    #[test]
    fn ellipse_arcs_merge_on_shared_ellipse_and_rebuild_plane_pcurve() {
        let t = Tolerances::spike();
        let pi = std::f64::consts::PI;
        let tau = std::f64::consts::TAU;
        let ellipse = Ellipse3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
            1.0,
        )
        .unwrap();
        let rotated = Ellipse3::try_new(
            Point3::origin(),
            Vector3::new(-1.0, 0.0, 0.0),
            Vector3::new(0.0, -1.0, 0.0),
            2.0,
            1.0,
        )
        .unwrap();
        let mut body = Body::new();
        let v0 = body.add_vertex(ellipse.point(0.0));
        let v1 = body.add_vertex(ellipse.point(pi));
        let upper = body
            .add_edge(
                v0,
                v1,
                Curve3::Ellipse(ellipse.clone()),
                (0.0, pi),
                t.linear,
            )
            .unwrap();
        let lower = body
            .add_edge(
                v1,
                v0,
                Curve3::Ellipse(rotated.clone()),
                (0.0, pi),
                t.linear,
            )
            .unwrap();
        let face = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: upper,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: lower,
                        sense: Sense::Forward,
                    },
                ],
            }],
            Surface::Plane(plane_z0()),
            true,
            t.linear,
        );
        body.add_face_pcurve(
            face,
            Pcurve {
                edge: upper,
                curve: Curve2::Ellipse(
                    Ellipse2::try_new(
                        Point2::origin(),
                        Vector2::new(1.0, 0.0),
                        Some(Vector2::new(0.0, 1.0)),
                        2.0,
                        1.0,
                    )
                    .unwrap(),
                ),
                range: (0.0, pi),
                sense: None,
            },
        )
        .unwrap();
        body.add_shell(
            vec![FaceUse {
                face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        let options = HealingOptions::new(t);
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 1);
        assert_eq!(repair.body.topo().len_vertices(), 1);
        let edge = EdgeId(0);
        let geometry = repair.body.edge(edge).unwrap();
        assert!(matches!(geometry.curve, Curve3::Ellipse(_)));
        assert_eq!(
            repair.body.topo().edge_start(edge),
            repair.body.topo().edge_end(edge)
        );
        let span = geometry.range.1 - geometry.range.0;
        assert!((span - tau).abs() < 1.0e-9, "span {span}");
        let face_geometry = repair.body.face(face).unwrap();
        assert_eq!(face_geometry.pcurves.len(), 1);
        let pcurve = &face_geometry.pcurves[0];
        assert!(matches!(pcurve.curve, Curve2::Ellipse(_)));
        assert!((pcurve.range.1 - pcurve.range.0 - tau).abs() < 1.0e-9);
        for step in 0..=8 {
            let parameter = pcurve.range.0 + (pcurve.range.1 - pcurve.range.0) * step as f64 / 8.0;
            let uv = pcurve.curve.point(parameter);
            let on_surface = face_geometry.surface.point(uv.x, uv.y).unwrap();
            let on_edge = geometry.curve.point(parameter).unwrap();
            assert!(
                (on_surface - on_edge).norm() < 1.0e-9,
                "ellipse pcurve deviation at {parameter}"
            );
        }
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::RedundantEdgesMerged {
                edges_merged: 1,
                vertices_removed: 1,
            }
        )));

        // Two quarter arcs on a half ellipse merge with the diameter kept.
        let mut half = Body::new();
        let h0 = half.add_vertex(ellipse.point(0.0));
        let h1 = half.add_vertex(ellipse.point(std::f64::consts::FRAC_PI_2));
        let h2 = half.add_vertex(ellipse.point(pi));
        let arc_a = half
            .add_edge(
                h0,
                h1,
                Curve3::Ellipse(ellipse.clone()),
                (0.0, std::f64::consts::FRAC_PI_2),
                t.linear,
            )
            .unwrap();
        let arc_b = half
            .add_edge(
                h1,
                h2,
                Curve3::Ellipse(ellipse.clone()),
                (std::f64::consts::FRAC_PI_2, pi),
                t.linear,
            )
            .unwrap();
        let chord = add_line_edge(&mut half, h2, h0, ellipse.point(pi), ellipse.point(0.0), &t);
        let half_face = half.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: arc_a,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: arc_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: chord,
                        sense: Sense::Forward,
                    },
                ],
            }],
            Surface::Plane(plane_z0()),
            true,
            t.linear,
        );
        half.add_shell(
            vec![FaceUse {
                face: half_face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        let half_repair = unify_same_domain(&half, &options).unwrap();
        assert_eq!(half_repair.body.topo().len_faces(), 1);
        assert_eq!(half_repair.body.topo().len_edges(), 2);
        assert_eq!(half_repair.body.topo().len_vertices(), 2);
        let arc = (0..2u32)
            .map(EdgeId)
            .find(|&candidate| {
                matches!(
                    half_repair.body.edge(candidate).unwrap().curve,
                    Curve3::Ellipse(_)
                )
            })
            .unwrap();
        let arc_geometry = half_repair.body.edge(arc).unwrap();
        assert!((arc_geometry.range.1 - arc_geometry.range.0 - pi).abs() < 1.0e-9);
        let arc_start = half_repair
            .body
            .point(half_repair.body.topo().edge_start(arc).unwrap())
            .unwrap();
        let arc_end = half_repair
            .body
            .point(half_repair.body.topo().edge_end(arc).unwrap())
            .unwrap();
        assert!((arc_start - ellipse.point(0.0)).norm() < 1.0e-9);
        assert!((arc_end - ellipse.point(pi)).norm() < 1.0e-9);
        assert!(half_repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::RedundantEdgesMerged {
                edges_merged: 1,
                vertices_removed: 1,
            }
        )));
    }

    #[test]
    fn spline_edges_on_one_carrier_merge_and_rebuild_plane_pcurve() {
        let t = Tolerances::spike();
        let spline = BSplineCurve::try_new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![
                Vector4::new(0.0, 0.0, 0.0, 1.0),
                Vector4::new(1.0, 1.0, 0.0, 1.0),
                Vector4::new(2.0, -1.0, 0.0, 1.0),
                Vector4::new(3.0, 0.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let p0 = spline.point(0.0).unwrap();
        let pm = spline.point(0.5).unwrap();
        let p2 = spline.point(1.0).unwrap();
        let mut body = Body::new();
        let v0 = body.add_vertex(p0);
        let vm = body.add_vertex(pm);
        let v2 = body.add_vertex(p2);
        let first = body
            .add_edge(v0, vm, Curve3::Spline(spline.clone()), (0.0, 0.5), t.linear)
            .unwrap();
        let second = body
            .add_edge(vm, v2, Curve3::Spline(spline.clone()), (0.5, 1.0), t.linear)
            .unwrap();
        let chord = add_line_edge(&mut body, v2, v0, p2, p0, &t);
        let face = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: first,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: second,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: chord,
                        sense: Sense::Forward,
                    },
                ],
            }],
            Surface::Plane(plane_z0()),
            true,
            t.linear,
        );
        let controls: Vec<Vector4<f64>> = spline
            .controls()
            .iter()
            .map(|control| Vector4::new(control.x, control.y, 0.0, control.w))
            .collect();
        let planar =
            BSplineCurve::try_new(spline.degree(), spline.knots().to_vec(), controls).unwrap();
        body.add_face_pcurve(
            face,
            Pcurve {
                edge: first,
                curve: Curve2::Spline(planar),
                range: (0.0, 0.5),
                sense: None,
            },
        )
        .unwrap();
        body.add_shell(
            vec![FaceUse {
                face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        let options = HealingOptions::new(t);
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 2);
        assert_eq!(repair.body.topo().len_vertices(), 2);
        let edge = (0..2u32)
            .map(EdgeId)
            .find(|&candidate| {
                matches!(
                    repair.body.edge(candidate).unwrap().curve,
                    Curve3::Spline(_)
                )
            })
            .unwrap();
        let geometry = repair.body.edge(edge).unwrap();
        assert!((geometry.range.1 - geometry.range.0 - 1.0).abs() < 1.0e-9);
        let start = repair
            .body
            .point(repair.body.topo().edge_start(edge).unwrap())
            .unwrap();
        let end = repair
            .body
            .point(repair.body.topo().edge_end(edge).unwrap())
            .unwrap();
        assert!((start - p0).norm() < 1.0e-9);
        assert!((end - p2).norm() < 1.0e-9);
        let face_geometry = repair.body.face(face).unwrap();
        assert_eq!(face_geometry.pcurves.len(), 1);
        let pcurve = &face_geometry.pcurves[0];
        let pcurve_spline = match &pcurve.curve {
            Curve2::Spline(spline) => spline,
            other => {
                assert!(
                    matches!(other, Curve2::Spline(_)),
                    "expected planar spline pcurve, got {other:?}"
                );
                return;
            }
        };
        assert_eq!(pcurve_spline.degree(), spline.degree());
        assert_eq!(pcurve_spline.knots(), spline.knots());
        assert!((pcurve.range.1 - pcurve.range.0 - 1.0).abs() < 1.0e-9);
        for step in 0..=8 {
            let parameter = pcurve.range.0 + (pcurve.range.1 - pcurve.range.0) * step as f64 / 8.0;
            let uv = pcurve.curve.point(parameter);
            let on_surface = face_geometry.surface.point(uv.x, uv.y).unwrap();
            let on_edge = geometry.curve.point(parameter).unwrap();
            assert!(
                (on_surface - on_edge).norm() < 1.0e-9,
                "spline pcurve deviation at {parameter}"
            );
        }
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::RedundantEdgesMerged {
                edges_merged: 1,
                vertices_removed: 1,
            }
        )));
    }

    fn split_square() -> Body {
        let t = Tolerances::spike();
        let mut body = Body::new();
        let p00 = body.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let p10 = body.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let p20 = body.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let p21 = body.add_vertex(Point3::new(2.0, 1.0, 0.0));
        let p01 = body.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let bottom_a = add_line_edge(
            &mut body,
            p00,
            p10,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            &t,
        );
        let bottom_b = add_line_edge(
            &mut body,
            p10,
            p20,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            &t,
        );
        let right = add_line_edge(
            &mut body,
            p20,
            p21,
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 1.0, 0.0),
            &t,
        );
        let top = add_line_edge(
            &mut body,
            p21,
            p01,
            Point3::new(2.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            &t,
        );
        let left = add_line_edge(
            &mut body,
            p01,
            p00,
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(0.0, 0.0, 0.0),
            &t,
        );
        let face = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom_a,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: bottom_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: right,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: top,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: left,
                        sense: Sense::Forward,
                    },
                ],
            }],
            Surface::Plane(plane_z0()),
            true,
            t.linear,
        );
        body.add_face_pcurve(
            face,
            Pcurve {
                edge: bottom_a,
                curve: Curve2::Line(
                    Line2::try_new(Point2::new(0.0, 0.0), Vector2::new(1.0, 0.0)).unwrap(),
                ),
                range: (0.0, 1.0),
                sense: None,
            },
        )
        .unwrap();
        body.add_shell(
            vec![FaceUse {
                face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        body
    }

    #[test]
    fn collinear_split_edges_merge_through_a_redundant_vertex() {
        let body = split_square();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 4);
        assert_eq!(repair.body.topo().len_vertices(), 4);
        let face = FaceId(0);
        let geometry = repair.body.face(face).unwrap();
        assert_eq!(geometry.pcurves.len(), 1);
        let pcurve = &geometry.pcurves[0];
        assert!(matches!(pcurve.curve, Curve2::Line(_)));
        assert!((pcurve.range.0 - 0.0).abs() < 1.0e-12);
        assert!((pcurve.range.1 - 2.0).abs() < 1.0e-12);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 4);
        assert!(
            !repair
                .report
                .actions
                .iter()
                .any(|action| matches!(action, HealAction::SameDomainUnified { .. }))
        );
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::RedundantEdgesMerged {
                edges_merged: 1,
                vertices_removed: 1,
            }
        )));
        let merged = body_merged_bottom_edge(&repair.body, face);
        let start = repair.body.topo().edge_start(merged).unwrap();
        let end = repair.body.topo().edge_end(merged).unwrap();
        assert!((repair.body.point(start).unwrap() - Point3::new(0.0, 0.0, 0.0)).norm() < 1.0e-12);
        assert!((repair.body.point(end).unwrap() - Point3::new(2.0, 0.0, 0.0)).norm() < 1.0e-12);
        let area = ocad_topoalgo::face_area(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        assert!((area - 2.0).abs() < 1.0e-9, "area {area}");
    }

    fn body_merged_bottom_edge(body: &Body, face: FaceId) -> EdgeId {
        let loops = body.topo().face_loops(face).unwrap();
        loops[0]
            .uses
            .iter()
            .map(|use_| use_.edge)
            .find(|&edge| {
                let start = body.topo().edge_start(edge).unwrap();
                let end = body.topo().edge_end(edge).unwrap();
                let a = body.point(start).unwrap();
                let b = body.point(end).unwrap();
                (a.y.abs() < 1.0e-12 && b.y.abs() < 1.0e-12 && a.x.abs() < 1.0e-12)
                    || (a.y.abs() < 1.0e-12 && b.y.abs() < 1.0e-12 && b.x - a.x > 1.5)
            })
            .unwrap()
    }

    #[test]
    fn co_circular_arcs_merge_into_a_closed_circle_and_a_semicircle() {
        let t = Tolerances::spike();
        let circle = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let mut body = Body::new();
        let v0 = body.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v1 = body.add_vertex(Point3::new(-1.0, 0.0, 0.0));
        let upper = body
            .add_edge(
                v0,
                v1,
                Curve3::Circle(circle.clone()),
                (0.0, std::f64::consts::PI),
                t.linear,
            )
            .unwrap();
        // The second arc carries the same geometric circle through a
        // quarter-turned frame: its parameters differ from the first arc's.
        let rotated = Circle3::try_new(
            Point3::origin(),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(-1.0, 0.0, 0.0),
            1.0,
        )
        .unwrap();
        let lower = body
            .add_edge(
                v1,
                v0,
                Curve3::Circle(rotated),
                (std::f64::consts::FRAC_PI_2, 1.5 * std::f64::consts::PI),
                t.linear,
            )
            .unwrap();
        let face = body.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: upper,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: lower,
                        sense: Sense::Forward,
                    },
                ],
            }],
            Surface::Plane(plane_z0()),
            true,
            t.linear,
        );
        body.add_face_pcurve(
            face,
            Pcurve {
                edge: upper,
                curve: Curve2::Circle(
                    Circle2::try_new(
                        Point2::origin(),
                        Vector2::new(1.0, 0.0),
                        Some(Vector2::new(0.0, 1.0)),
                        1.0,
                    )
                    .unwrap(),
                ),
                range: (0.0, std::f64::consts::PI),
                sense: None,
            },
        )
        .unwrap();
        body.add_shell(
            vec![FaceUse {
                face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        let options = HealingOptions::new(t);
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 1);
        assert_eq!(repair.body.topo().len_vertices(), 1);
        let edge = EdgeId(0);
        let geometry = repair.body.edge(edge).unwrap();
        assert!(matches!(geometry.curve, Curve3::Circle(_)));
        assert_eq!(
            repair.body.topo().edge_start(edge),
            repair.body.topo().edge_end(edge)
        );
        let span = geometry.range.1 - geometry.range.0;
        assert!((span - std::f64::consts::TAU).abs() < 1.0e-9, "span {span}");
        let face_geometry = repair.body.face(face).unwrap();
        assert_eq!(face_geometry.pcurves.len(), 1);
        assert!(matches!(face_geometry.pcurves[0].curve, Curve2::Circle(_)));
        assert!(
            (face_geometry.pcurves[0].range.1
                - face_geometry.pcurves[0].range.0
                - std::f64::consts::TAU)
                .abs()
                < 1.0e-9
        );
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 1);
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::RedundantEdgesMerged {
                edges_merged: 1,
                vertices_removed: 1,
            }
        )));
        let area = ocad_topoalgo::face_area(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        assert!((area - std::f64::consts::PI).abs() < 1.0e-9, "area {area}");

        // Two quarter arcs on a half-disk merge with the diameter edge kept.
        let mut half = Body::new();
        let h0 = half.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let h1 = half.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let h2 = half.add_vertex(Point3::new(-1.0, 0.0, 0.0));
        let arc_a = half
            .add_edge(
                h0,
                h1,
                Curve3::Circle(circle.clone()),
                (0.0, std::f64::consts::FRAC_PI_2),
                t.linear,
            )
            .unwrap();
        let arc_b = half
            .add_edge(
                h1,
                h2,
                Curve3::Circle(circle),
                (std::f64::consts::FRAC_PI_2, std::f64::consts::PI),
                t.linear,
            )
            .unwrap();
        let diameter = add_line_edge(
            &mut half,
            h2,
            h0,
            Point3::new(-1.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            &t,
        );
        let half_face = half.add_face(
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: arc_a,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: arc_b,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: diameter,
                        sense: Sense::Forward,
                    },
                ],
            }],
            Surface::Plane(plane_z0()),
            true,
            t.linear,
        );
        half.add_shell(
            vec![FaceUse {
                face: half_face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        let repair = unify_same_domain(&half, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 2);
        assert_eq!(repair.body.topo().len_vertices(), 2);
        let loops = repair.body.topo().face_loops(half_face).unwrap();
        assert_eq!(loops[0].uses.len(), 2);
        let area = ocad_topoalgo::face_area(
            &repair.body,
            &FaceUse {
                face: half_face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        assert!(
            (area - 0.5 * std::f64::consts::PI).abs() < 1.0e-9,
            "area {area}"
        );
    }

    #[test]
    fn perpendicular_corner_edges_stay_unmerged() {
        let mut body = Body::new();
        let t = Tolerances::spike();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ];
        let vertices: Vec<VertexId> = corners
            .iter()
            .map(|&point| body.add_vertex(point))
            .collect();
        let mut edges = Vec::new();
        for index in 0..4 {
            let next = (index + 1) % 4;
            edges.push(add_line_edge(
                &mut body,
                vertices[index],
                vertices[next],
                corners[index],
                corners[next],
                &t,
            ));
        }
        let face = body.add_face(
            vec![Loop {
                uses: edges
                    .iter()
                    .map(|&edge| EdgeUse {
                        edge,
                        sense: Sense::Forward,
                    })
                    .collect(),
            }],
            Surface::Plane(plane_z0()),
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
        let options = HealingOptions::new(t);
        let repair = unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_edges(), 4);
        assert_eq!(repair.body.topo().len_vertices(), 4);
        assert!(repair.report.actions.is_empty());
    }

    #[test]
    fn heal_pipeline_runs_same_domain_merge() {
        let body = two_adjacent_faces();
        let options = HealingOptions::new(Tolerances::spike());
        let healed = crate::heal(&body, &options).unwrap();
        assert_eq!(healed.body.topo().len_faces(), 1);
        assert!(healed.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
            }
        )));
    }

    #[test]
    fn opposite_outward_normals_prevent_merging() {
        let body = two_adjacent_faces();
        let options = HealingOptions::new(Tolerances::spike());
        let flipped_plane = Plane::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, -1.0, 0.0),
        )
        .unwrap();
        // Same geometric plane with the opposite frame and face sense: the
        // surface normal flips with the frame and the face sense flips with
        // it, so the outward normal stays +z and the faces merge. The
        // member surface frame differs from the representative's, so its
        // pcurves have to be refitted on the representative surface.
        let mut same_outward = rebuilt_with_second_plane(
            &body,
            Surface::Plane(plane_z0()),
            true,
            Surface::Plane(flipped_plane.clone()),
            false,
            false,
        );
        same_outward
            .add_face_pcurve(
                FaceId(1),
                Pcurve {
                    edge: EdgeId(5),
                    curve: Curve2::Line(
                        Line2::try_new(Point2::new(0.0, 0.0), Vector2::new(0.0, 1.0)).unwrap(),
                    ),
                    range: (0.0, 1.0),
                    sense: None,
                },
            )
            .unwrap();
        let repair = unify_same_domain(&same_outward, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert!(!repair.body.face(FaceId(0)).unwrap().pcurves.is_empty());

        // The opposite frame with the original sense points the outward
        // normal -z on face B: the faces must not merge.
        let opposite = rebuilt_with_second_plane(
            &body,
            Surface::Plane(plane_z0()),
            true,
            Surface::Plane(flipped_plane),
            true,
            false,
        );
        let repair = unify_same_domain(&opposite, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 2);
        assert!(repair.report.actions.is_empty());
    }

    // The next two tests port the reference's own GoogleTest scenarios
    // (its healing gtest suite, 2025-2026): a shell whose one group
    // carries an edge that cannot be re-fit must not abort the unrelated
    // groups, and four converted-spline cylinder quadrants recognize
    // back to the analytic carrier and unify into one face.

    /// Two cylinder halves whose second generatrix sits far off the
    /// carrier (the fit's deviation gate must reject the group) share a
    /// body with an unrelated planar pair: the planar pair still merges
    /// and nothing aborts (the reference's MissingPCurve robustness
    /// invariant, adapted to our fit-gate rejection path).
    #[test]
    fn failed_group_does_not_abort_the_unrelated_groups() {
        let t = Tolerances::spike();
        let options = HealingOptions::new(t);
        let mut body = Body::new();
        let pi = std::f64::consts::PI;
        let tau = std::f64::consts::TAU;
        // Cylinder halves (R=1, z 0..2) with the second generatrix pushed
        // out to radius 3: its samples cannot re-fit on the carrier.
        let v00 = body.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v10 = body.add_vertex(Point3::new(-3.0, 0.0, 0.0));
        let v01 = body.add_vertex(Point3::new(1.0, 0.0, 2.0));
        let v11 = body.add_vertex(Point3::new(-3.0, 0.0, 2.0));
        let bottom_circle = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let top_circle = Circle3::try_new(
            Point3::new(0.0, 0.0, 2.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let arc =
            |body: &mut Body, circle: &Circle3, range: (f64, f64), from: VertexId, to: VertexId| {
                body.add_edge(from, to, Curve3::Circle(circle.clone()), range, t.linear)
                    .unwrap()
            };
        let bottom_a = arc(&mut body, &bottom_circle, (0.0, pi), v00, v10);
        let bottom_b = arc(&mut body, &bottom_circle, (pi, tau), v10, v00);
        let top_a = arc(&mut body, &top_circle, (0.0, pi), v01, v11);
        let top_b = arc(&mut body, &top_circle, (pi, tau), v11, v01);
        let gen0 = add_line_edge(
            &mut body,
            v00,
            v01,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 2.0),
            &t,
        );
        let gen_off = add_line_edge(
            &mut body,
            v10,
            v11,
            Point3::new(-3.0, 0.0, 0.0),
            Point3::new(-3.0, 0.0, 2.0),
            &t,
        );
        let cylinder = Cylinder::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let mut face_uses = Vec::new();
        for (bottom, top, first_gen, second_gen) in [
            (bottom_a, top_a, gen0, gen_off),
            (bottom_b, top_b, gen_off, gen0),
        ] {
            let face = body.add_face(
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: bottom,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: second_gen,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: top,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: first_gen,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                Surface::Cylinder(cylinder.clone()),
                true,
                t.linear,
            );
            face_uses.push(FaceUse {
                face,
                sense: Sense::Forward,
            });
        }
        // The unrelated planar pair: two unit squares sharing the x=1
        // edge, both on the z=0 plane.
        let plane = Plane::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let p00 = body.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let p10 = body.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let p11 = body.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let p01 = body.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let q10 = body.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let q11 = body.add_vertex(Point3::new(2.0, 1.0, 0.0));
        let quad =
            |body: &mut Body, corners: [(VertexId, Point3<f64>); 4], reversed: Option<usize>| {
                let mut uses = Vec::with_capacity(4);
                for index in 0..4 {
                    let (from, from_point) = corners[index];
                    let (_, to_point) = corners[(index + 1) % 4];
                    let edge = add_line_edge(
                        body,
                        from,
                        corners[(index + 1) % 4].0,
                        from_point,
                        to_point,
                        &t,
                    );
                    let sense = if reversed == Some(index) {
                        Sense::Reversed
                    } else {
                        Sense::Forward
                    };
                    uses.push(EdgeUse { edge, sense });
                }
                body.add_face(
                    vec![Loop { uses }],
                    Surface::Plane(plane.clone()),
                    true,
                    t.linear,
                )
            };
        let left = quad(
            &mut body,
            [
                (p00, Point3::new(0.0, 0.0, 0.0)),
                (p10, Point3::new(1.0, 0.0, 0.0)),
                (p11, Point3::new(1.0, 1.0, 0.0)),
                (p01, Point3::new(0.0, 1.0, 0.0)),
            ],
            // The shared edge enters one loop reversed so the pair winds
            // consistently around the union.
            Some(1),
        );
        let right = quad(
            &mut body,
            [
                (p11, Point3::new(1.0, 1.0, 0.0)),
                (q11, Point3::new(2.0, 1.0, 0.0)),
                (q10, Point3::new(2.0, 0.0, 0.0)),
                (p10, Point3::new(1.0, 0.0, 0.0)),
            ],
            None,
        );
        face_uses.push(FaceUse {
            face: left,
            sense: Sense::Forward,
        });
        face_uses.push(FaceUse {
            face: right,
            sense: Sense::Forward,
        });
        body.add_shell(face_uses, t.linear);

        let repair = unify_same_domain(&body, &options).unwrap();
        // The planar pair merges; the cylinder group stays split because
        // its off-carrier edge cannot supply a valid seam.
        assert_eq!(repair.body.topo().len_faces(), 3);
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
            }
        )));
    }

    /// Four cylinder quadrant patches carried by one converted spline
    /// surface recognize back to the analytic cylinder and unify into a
    /// single seam-bounded face (the reference's sewn cylinder
    /// recognition scenario, with our convert-then-recognize pre-pass).
    #[test]
    fn converted_spline_cylinder_quadrants_recognize_and_unify() {
        let t = Tolerances::spike();
        let options = HealingOptions::new(t);
        let cylinder = Cylinder::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let carrier = Surface::Spline(
            ocad_geom::convert_surface::cylinder_to_bspline(&cylinder, -1.0, 1.0).unwrap(),
        );
        let quadrant = |k: usize| std::f64::consts::FRAC_PI_2 * k as f64;
        let mut body = Body::new();
        let ring = |body: &mut Body, z: f64| {
            let circle = Circle3::try_new(
                Point3::new(0.0, 0.0, z),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                1.0,
            )
            .unwrap();
            let vertices: Vec<VertexId> = (0..4)
                .map(|k| {
                    let theta = quadrant(k);
                    body.add_vertex(Point3::new(theta.cos(), theta.sin(), z))
                })
                .collect();
            let mut edges = Vec::new();
            for k in 0..4 {
                let theta = quadrant(k);
                let next = quadrant((k + 1) % 4);
                let from = vertices[k];
                let to = vertices[(k + 1) % 4];
                let edge = if k == 3 {
                    // The last arc crosses the carrier's seam at 2 pi;
                    // its unwrapped range runs past one turn.
                    body.add_edge(
                        from,
                        to,
                        Curve3::Circle(circle.clone()),
                        (theta, next + std::f64::consts::TAU),
                        t.linear,
                    )
                } else {
                    body.add_edge(
                        from,
                        to,
                        Curve3::Circle(circle.clone()),
                        (theta, next),
                        t.linear,
                    )
                };
                edges.push(edge.unwrap());
            }
            (vertices, edges)
        };
        let (bottom_vertices, bottom) = ring(&mut body, -1.0);
        let (top_vertices, top) = ring(&mut body, 1.0);
        let mut gens = Vec::new();
        for k in 0..4 {
            let theta = quadrant(k);
            gens.push(add_line_edge(
                &mut body,
                bottom_vertices[k],
                top_vertices[k],
                Point3::new(theta.cos(), theta.sin(), -1.0),
                Point3::new(theta.cos(), theta.sin(), 1.0),
                &t,
            ));
        }
        let mut face_uses = Vec::new();
        for k in 0..4 {
            let next = (k + 1) % 4;
            let face = body.add_face(
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: bottom[k],
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: gens[next],
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: top[k],
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: gens[k],
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                carrier.clone(),
                true,
                t.linear,
            );
            face_uses.push(FaceUse {
                face,
                sense: Sense::Forward,
            });
        }
        body.add_shell(face_uses, t.linear);

        let repair = unify_same_domain(&body, &options).unwrap();
        // Recognition converts all four spline carriers back to the
        // analytic cylinder before the same-domain groups form.
        assert!(
            repair
                .report
                .actions
                .iter()
                .any(|action| matches!(action, HealAction::AnalyticRecognized { surfaces: 4, .. })),
            "actions {:?}",
            repair.report.actions
        );
        assert_eq!(repair.body.topo().len_faces(), 1);
        let Surface::Cylinder(found) = repair.body.face(FaceId(0)).unwrap().surface.clone() else {
            panic!("unified face must carry the analytic cylinder");
        };
        assert!((found.radius() - 1.0).abs() < 1e-9, "{:?}", found.radius());
        // The open sheet's rim stays a set of free edges; nothing else
        // may be reported.
        let residual = analyze(&repair.body, &options);
        assert!(
            residual
                .defects
                .iter()
                .all(|defect| matches!(defect, crate::Defect::FreeEdge { .. })),
            "{:?}",
            residual.defects
        );
    }
}
