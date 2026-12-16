//! Same-domain face merging (H-11): adjacent faces lying on one surface
//! are merged into a single face, cancelling the shared interior edges and
//! rebuilding the boundary loops and pcurves.
//!
//! Every merge candidate is checked against the surface geometry and the
//! outward normals at the shared edge before the faces are grouped. A group
//! containing seam/duplicated edges, degenerated edges, a UV window or a
//! non-manifold boundary is left untouched; a partial merge is never
//! committed.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Point2, Point3, Vector3};
use ocad_brep::{Body, Pcurve, Surface};
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, ShellId, SolidId, VertexId};

use crate::{
    HealAction, HealError, HealingOptions, HealingReport, analyze, fit_edge_pcurve,
    project_point_to_surface, u_period, unwrap_u, validate_options,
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
}

struct MergedGroup {
    representative: FaceId,
    members: Vec<FaceId>,
    face: MergedFace,
    internal_edges: BTreeSet<EdgeId>,
}

/// Merges adjacent faces lying on the same underlying surface (H-11).
///
/// Two faces are same-domain when they share an edge, carry geometrically
/// equivalent surfaces and have the same outward normal along that edge.
/// Merging removes the shared interior edges, reassembles the remaining
/// boundary into loops, classifies outer loops against holes, and keeps or
/// rebuilds the pcurves on the merged surface. Faces with seam edges,
/// degenerated edges, a rectangular UV window or non-manifold boundaries
/// are left as they are; a group is merged only when its result is
/// topologically valid.
pub fn unify_same_domain(
    body: &Body,
    options: &HealingOptions,
) -> Result<SameDomainRepair, HealError> {
    validate_options(options)?;
    let t = options.tolerances;
    let topo = body.topo();
    let defects = analyze(body, options).defects;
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
            if geometry.window.is_some() {
                eligible = false;
            }
            let mut seen_edges: BTreeSet<EdgeId> = BTreeSet::new();
            for lp in loops {
                for use_ in &lp.uses {
                    if !seen_edges.insert(use_.edge) {
                        eligible = false;
                    }
                    if body.edge(use_.edge).is_err()
                        || body.edge(use_.edge).is_ok_and(|edge| edge.degenerated)
                    {
                        eligible = false;
                    }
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
    let mut max_deviation = 0.0f64;
    for members in &groups {
        let Some(group) = merge_group(body, members, options)? else {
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

    let mut used_vertices: BTreeSet<VertexId> = BTreeSet::new();
    for &edge in &used_edges {
        let start = topo
            .edge_start(edge)
            .ok_or(HealError::Missing("edge start"))?;
        let end = topo.edge_end(edge).ok_or(HealError::Missing("edge end"))?;
        used_vertices.insert(start);
        used_vertices.insert(end);
    }

    let mut out = Body::new();
    let mut vertex_map: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    for &vertex in &used_vertices {
        let point = body
            .point(vertex)
            .map_err(|_| HealError::Missing("vertex point"))?;
        vertex_map.insert(vertex, out.add_vertex(point));
    }
    let mut edge_map: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    for &edge in &used_edges {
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

    let residual = analyze(&out, options).defects;
    let actions = if faces_merged > 0 || !removed_edges.is_empty() {
        vec![HealAction::SameDomainUnified {
            faces_merged,
            edges_removed: removed_edges.len(),
        }]
    } else {
        Vec::new()
    };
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
    for (&edge, uses) in &counts {
        match uses.len() {
            1 => {}
            2 => {
                if uses[0].0 == uses[1].0 || uses[0].1 == uses[1].1 {
                    return Ok(None);
                }
                internal.insert(edge);
            }
            _ => return Ok(None),
        }
    }
    if internal.is_empty() {
        return Ok(None);
    }

    let surviving: Vec<usize> = (0..records.len())
        .filter(|index| !internal.contains(&records[*index].edge))
        .collect();
    if surviving.is_empty() {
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

    let mut loops = Vec::with_capacity(cycles.len());
    let mut outer_flags = Vec::with_capacity(cycles.len());
    for cycle in &cycles {
        let uses = cycle
            .iter()
            .map(|&index| EdgeUse {
                edge: records[index].edge,
                sense: records[index].sense,
            })
            .collect();
        loops.push(Loop { uses });
        let source_outer = cycle.iter().any(|&index| records[index].outer);
        let (classified, wraps_period) = loop_outer_flag(
            body,
            &rep_surface,
            rep_geometry.sense,
            cycle,
            &records,
            source_outer,
        );
        if wraps_period {
            // A boundary loop winding around a periodic direction needs a
            // seam edge, which the merged face no longer has: leave the
            // group unmerged rather than build a non-representable domain.
            return Ok(None);
        }
        outer_flags.push(classified);
    }
    if !outer_flags.iter().any(|&outer| outer) {
        if let Some(first) = outer_flags.first_mut() {
            *first = true;
        }
    }

    let mut pcurves: Vec<Pcurve> = Vec::new();
    let mut max_deviation = 0.0f64;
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
        },
        internal_edges: internal,
    }))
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
    let normal = du.cross(&dv);
    let length = normal.norm();
    if !(length.is_finite() && length > 1.0e-12) {
        return None;
    }
    Some(body.face_outward_normal(face, normal / length))
}

fn loop_outer_flag(
    body: &Body,
    surface: &Surface,
    sense: bool,
    cycle: &[usize],
    records: &[SourceUse],
    fallback: bool,
) -> (bool, bool) {
    let period = u_period(surface);
    let mut previous_u: Option<f64> = None;
    let mut first_u: Option<f64> = None;
    let mut points: Vec<Point2<f64>> = Vec::new();
    let mut total_u = 0.0f64;
    for &index in cycle {
        let record = &records[index];
        let Ok(edge) = body.edge(record.edge) else {
            return (fallback, false);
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
                return (fallback, false);
            };
            let Some((u_raw, v)) = project_point_to_surface(surface, point) else {
                return (fallback, false);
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
            points.push(Point2::new(u, v));
        }
    }
    if points.len() < 3 {
        return (fallback, false);
    }
    let mut wraps_period = false;
    if period > 0.0 {
        if let (Some(previous), Some(first)) = (previous_u, first_u) {
            total_u += unwrap_u(previous, first, period) - previous;
        }
        wraps_period = total_u.abs() > 0.5 * period;
    }
    let mut area = 0.0f64;
    for index in 0..points.len() {
        let a = points[index];
        let b = points[(index + 1) % points.len()];
        area += a.x * b.y - b.x * a.y;
    }
    area *= 0.5;
    if !area.is_finite() || area.abs() <= 1.0e-12 {
        return (fallback, wraps_period);
    }
    let outer = if sense { area > 0.0 } else { area < 0.0 };
    (outer, wraps_period)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use nalgebra::{Vector2, Vector3};
    use ocad_brep::Curve3;
    use ocad_geom::{Circle3, Curve2, Cylinder, Line2, Line3, Plane};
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
        assert_eq!(repair.body.topo().len_edges(), 6);
        assert_eq!(repair.body.topo().len_vertices(), 6);
        let face = FaceId(0);
        let geometry = repair.body.face(face).unwrap();
        assert_eq!(geometry.surface, Surface::Plane(plane_z0()));
        assert!(geometry.sense);
        assert_eq!(geometry.outer, vec![true]);
        assert_eq!(geometry.pcurves.len(), 1);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 6);
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            HealAction::SameDomainUnified {
                faces_merged: 1,
                edges_removed: 1,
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
        assert_eq!(repair.body.topo().len_edges(), 6);
        assert_eq!(repair.body.topo().len_vertices(), 6);
        let face = FaceId(0);
        let geometry = repair.body.face(face).unwrap();
        assert_eq!(geometry.outer, vec![true]);
        assert_eq!(geometry.pcurves.len(), 1);
        let loops = repair.body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 6);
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
            (area - 2.0 * std::f64::consts::PI).abs() < 1.0e-9,
            "area {area}"
        );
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
}
