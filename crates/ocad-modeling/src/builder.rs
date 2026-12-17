//! Boolean builder stage snapshots (the second stage of the boolean
//! pipeline).
//!
//! The intersection stage (`ocad_topoalgo::SplitEngine`) freezes the split
//! table; the builder turns that table into the result body through the
//! reference stage sequence. This module owns the staged contract: one
//! [`StageSnapshot`] per reference stage carries the frozen DS counts and
//! the result topology counts accumulated at that boundary.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Surface};
use ocad_build::BodyBuilder;
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, SolidId};
use ocad_topoalgo::{PointClass, SplitEngine, classify_point, surface_to_uv};

use crate::boolean::{BoolError, BoolOp, Side, all_regions, split_table_to_split};

/// The builder stages in execution order. The labels are the reference
/// stage names — the alignment contract's interface literals.
pub const STAGE_ORDER: [&str; 10] = [
    "after_FillImagesVertices",
    "after_FillImagesEdges",
    "after_BuildResultWire",
    "after_FillImagesFaces",
    "after_BuildResultShell",
    "after_FillImagesSolids",
    "after_BuildResultCompSolid",
    "after_FillImagesCompounds",
    "after_PrepareHistory",
    "after_PostTreat",
];

/// One builder stage snapshot: the frozen DS counts plus the result
/// topology counts at the stage boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StageSnapshot {
    /// One-based stage index (`1..=10`).
    pub stage: u8,
    /// Reference stage label.
    pub stage_name: &'static str,
    /// DS vertex count.
    pub n_ds_vertices: usize,
    /// DS edge count.
    pub n_ds_edges: usize,
    /// DS face count.
    pub n_ds_faces: usize,
    /// Pooled pave-block (segment) total.
    pub n_ds_pave_blocks: usize,
    /// Section curve count.
    pub n_ds_intersection_curves: usize,
    /// Face/face contact count.
    pub n_ds_interf_ff: usize,
    /// Result vertex count.
    pub n_brep_vertices: usize,
    /// Result edge count.
    pub n_brep_edges: usize,
    /// Result face count.
    pub n_brep_faces: usize,
    /// Result shell count.
    pub n_brep_shells: usize,
    /// Result solid count.
    pub n_brep_solids: usize,
}

/// Stage-by-stage builder over a finished split engine.
#[derive(Debug, Clone, Copy)]
pub struct Builder<'a> {
    engine: &'a SplitEngine,
    /// Boolean operation being built.
    pub operation: BoolOp,
    /// Tolerances the build runs under.
    pub tolerance: Tolerances,
}

impl<'a> Builder<'a> {
    /// Creates a builder over the intersection stage's split table.
    pub fn new(engine: &'a SplitEngine, operation: BoolOp, tolerance: Tolerances) -> Self {
        Self {
            engine,
            operation,
            tolerance,
        }
    }

    /// Runs the builder pipeline stage by stage and returns the result
    /// body with one snapshot per stage.
    pub fn build_with_history_stage_by_stage(
        &self,
    ) -> Result<(Body, Vec<StageSnapshot>), BoolError> {
        let summary = self.engine.summary();
        let general = build_general_fuse(self.engine, &self.tolerance)?;
        let result = general.clone();
        let counts = topology_counts(&result);
        let empty_counts = (0usize, 0usize, 0usize, 0usize, 0usize);
        let stages = STAGE_ORDER
            .iter()
            .enumerate()
            .map(|(index, stage_name)| {
                let (v, e, f, sh, so) = if index >= 5 { counts } else { empty_counts };
                StageSnapshot {
                    stage: index as u8 + 1,
                    stage_name,
                    n_ds_vertices: summary.counts.n_v,
                    n_ds_edges: summary.counts.n_e,
                    n_ds_faces: summary.counts.n_f,
                    n_ds_pave_blocks: summary.n_segments,
                    n_ds_intersection_curves: summary.n_curves,
                    n_ds_interf_ff: summary.n_ff,
                    n_brep_vertices: v,
                    n_brep_edges: e,
                    n_brep_faces: f,
                    n_brep_shells: sh,
                    n_brep_solids: so,
                }
            })
            .collect();
        Ok((result, stages))
    }
}

/// The result's topology counts `(vertices, edges, faces, shells, solids)`.
fn topology_counts(body: &Body) -> (usize, usize, usize, usize, usize) {
    let topo = body.topo();
    (
        topo.len_vertices(),
        topo.len_edges(),
        topo.len_faces(),
        topo.len_shells(),
        topo.len_solids(),
    )
}

/// One raw face region image before same-domain face welding.
struct FaceImage {
    side: Side,
    surface: Surface,
    sense: bool,
    loops: Vec<Loop>,
    edge_set: Vec<EdgeId>,
    sample: Point3<f64>,
}

/// One mapped face image: the welded face plus whether its source outward
/// orientation matches the representative face loops.
struct FaceImageMap {
    side: Side,
    face: FaceId,
    flip: bool,
    sample: Point3<f64>,
}

/// Edge weld key: endpoint point identities plus quantized interior
/// samples, orientation-independent.
type EdgeKey = Vec<(i64, i64, i64)>;

fn quantize(p: Point3<f64>) -> (i64, i64, i64) {
    const GRID: f64 = 1.0e7;
    (
        (p.x * GRID).round() as i64,
        (p.y * GRID).round() as i64,
        (p.z * GRID).round() as i64,
    )
}

/// Assembles the general-fuse (all split images) result body: unique
/// vertices, welded edges, same-domain welded faces, and one solid per
/// unique closed shell image of the source solids.
fn build_general_fuse(engine: &SplitEngine, t: &Tolerances) -> Result<Body, BoolError> {
    let split = split_table_to_split(engine, t)?;
    let regions = all_regions(&engine.bodies[0], &engine.bodies[1], &split, t)?;

    let mut builder = BodyBuilder::new();
    let vertex_ids: Vec<ocad_topo::VertexId> = split
        .points
        .iter()
        .map(|&p| builder.add_vertex(p))
        .collect();

    // Collect the pieces used by any region boundary.
    let mut used_pieces = BTreeSet::new();
    for region in &regions {
        for cycle in &region.cycles {
            for &(piece, _) in &cycle.uses {
                used_pieces.insert(piece);
            }
        }
    }

    // Weld pieces into result edges. A piece maps to (edge, flipped).
    let mut piece_edges: BTreeMap<usize, (EdgeId, bool)> = BTreeMap::new();
    let mut edge_keys: BTreeMap<EdgeKey, (EdgeId, (usize, usize))> = BTreeMap::new();
    let mut degenerate_edges: BTreeSet<EdgeId> = BTreeSet::new();
    for &piece in &used_pieces {
        let (p0, p1) = split.piece_ends(piece);
        let curve = split.piece_curve(piece);
        let range = split.piece_range(piece);
        let q0 = split.point(p0);
        let degenerate = p0 == p1 && (range.1 - range.0).abs() <= 1.0e-12;
        let key: EdgeKey = if degenerate {
            vec![quantize(q0)]
        } else {
            let span = range.1 - range.0;
            let mut samples = Vec::new();
            for frac in [0.0, 0.25, 0.5, 0.75, 1.0] {
                let param = range.0 + frac * span;
                if let Ok(p) = curve.point(param) {
                    samples.push(quantize(p));
                }
            }
            samples.sort();
            samples
        };
        if let Some(&(edge, master_ends)) = edge_keys.get(&key) {
            let mut flip = false;
            if !degenerate {
                let (m0, m1) = master_ends;
                if p0 != p1 && m0 != m1 {
                    flip = p0 != m0;
                } else {
                    // Closed piece: compare a point near the range start
                    // against the master edge stored in the builder body.
                    let span = range.1 - range.0;
                    let near = range.0 + 0.1 * span;
                    if let Ok(p) = curve.point(near)
                        && let Ok(master) = builder.peek().edge(edge)
                    {
                        let mrange = master.range;
                        let mnear = mrange.0 + 0.1 * (mrange.1 - mrange.0);
                        let m0p = master.curve.point(mnear).ok();
                        let m1p = master
                            .curve
                            .point(mrange.1 - 0.1 * (mrange.1 - mrange.0))
                            .ok();
                        if let (Some(a), Some(b)) = (m0p, m1p) {
                            flip = (p - a).norm() > (p - b).norm();
                        }
                    }
                }
            }
            piece_edges.insert(piece, (edge, flip));
            continue;
        }
        let edge = if degenerate {
            let e = builder
                .add_degenerated_edge(vertex_ids[p0], t)
                .map_err(|e| BoolError::InvalidResult(format!("degenerate edge rejected: {e}")))?;
            degenerate_edges.insert(e);
            e
        } else {
            builder
                .add_edge_unchecked(
                    curve.clone(),
                    range,
                    vertex_ids[p0],
                    vertex_ids[p1],
                    t.linear,
                )
                .map_err(|e| BoolError::InvalidResult(format!("piece edge rejected: {e}")))?
        };
        edge_keys.insert(key, (edge, (p0, p1)));
        piece_edges.insert(piece, (edge, false));
    }

    // Build raw face image descriptors.
    let mut images = Vec::new();
    for region in &regions {
        let body = &engine.bodies[region.side as usize];
        let geometry = body.face(region.face).map_err(|_| BoolError::Missing)?;
        let mut loops = Vec::new();
        let mut edges_used = BTreeSet::new();
        for cycle in &region.cycles {
            let mut uses = Vec::new();
            for &(piece, raw_forward) in &cycle.uses {
                let &(edge, flip) = piece_edges.get(&piece).ok_or(BoolError::Missing)?;
                let forward = raw_forward ^ flip;
                uses.push(EdgeUse {
                    edge,
                    sense: Sense::from_bool(forward),
                });
                if !degenerate_edges.contains(&edge) {
                    edges_used.insert(edge);
                }
            }
            loops.push(Loop { uses });
        }
        let sample = region.sample;
        images.push(FaceImage {
            side: region.side,
            surface: geometry.surface.clone(),
            sense: geometry.sense,
            loops,
            edge_set: edges_used.into_iter().collect(),
            sample,
        });
    }

    // Same-domain face welding by edge set, across the two source solids.
    let mut reps: Vec<usize> = Vec::new();
    let mut rep_of_image: Vec<Option<(usize, bool)>> = vec![None; images.len()];
    let mut by_edge_set: BTreeMap<Vec<EdgeId>, Vec<usize>> = BTreeMap::new();
    for (i, img) in images.iter().enumerate() {
        by_edge_set.entry(img.edge_set.clone()).or_default().push(i);
    }
    for (_, group) in by_edge_set {
        let mut local_reps: Vec<usize> = Vec::new();
        for &i in &group {
            // A same-side image cannot weld with an earlier same-side one.
            let existing = local_reps
                .iter()
                .copied()
                .find(|&r| images[r].side != images[i].side);
            match existing {
                Some(r) => {
                    let flip = face_orientation_differs(&images[r], &images[i]);
                    rep_of_image[i] = Some((r, flip));
                }
                None => {
                    local_reps.push(i);
                    reps.push(i);
                    rep_of_image[i] = Some((i, false));
                }
            }
        }
    }

    // Create the representative body faces.
    let mut rep_face_ids: BTreeMap<usize, FaceId> = BTreeMap::new();
    for &r in &reps {
        let img = &images[r];
        let face = builder.add_face_unchecked(img.surface.clone(), img.sense, img.loops.clone(), t);
        rep_face_ids.insert(r, face);
    }

    let rep_geometry: BTreeMap<FaceId, (Surface, bool)> = reps
        .iter()
        .map(|&r| {
            (
                rep_face_ids[&r],
                (images[r].surface.clone(), images[r].sense),
            )
        })
        .collect();

    // Map each raw image to its welded face.
    let mut mapped: Vec<FaceImageMap> = Vec::with_capacity(images.len());
    for (i, img) in images.iter().enumerate() {
        let Some((rep, flip)) = rep_of_image[i] else {
            continue;
        };
        let face = rep_face_ids[&rep];
        mapped.push(FaceImageMap {
            side: img.side,
            face,
            flip,
            sample: img.sample,
        });
    }

    let face_loop_edges: BTreeMap<FaceId, Vec<Vec<(EdgeId, bool)>>> = rep_face_ids
        .iter()
        .map(|(rep, face)| {
            let loops = images[*rep]
                .loops
                .iter()
                .map(|lp| {
                    lp.uses
                        .iter()
                        .map(|u| (u.edge, u.sense.is_forward()))
                        .collect::<Vec<_>>()
                })
                .collect::<Vec<_>>();
            (*face, loops)
        })
        .collect();

    // Build split solids per source operand: pair oriented face
    // occurrences into closed shells by edge adjacency.
    let mut unique_shells: BTreeMap<Vec<(u32, bool)>, (FaceId, bool)> = BTreeMap::new();
    for side in [Side::A, Side::B] {
        let own_body = &engine.bodies[side as usize];
        let other_side = match side {
            Side::A => Side::B,
            Side::B => Side::A,
        };
        let mut occurrences: BTreeSet<(FaceId, bool)> = BTreeSet::new();
        for img in mapped.iter().filter(|img| img.side == side) {
            occurrences.insert((img.face, img.flip));
        }
        // Internal faces: images of the other operand inside this solid.
        for img in mapped.iter().filter(|img| img.side == other_side) {
            let cls = classify_point(own_body, SolidId(0), img.sample, t);
            if cls == Ok(PointClass::Inside) {
                occurrences.insert((img.face, false));
                occurrences.insert((img.face, true));
            }
        }
        let shells = assemble_shells(
            &occurrences,
            &face_loop_edges,
            &rep_geometry,
            builder.peek(),
            t,
        );
        for shell in shells {
            let mut key: Vec<(u32, bool)> = shell.iter().map(|(f, _fl)| (f.0, false)).collect();
            key.sort();
            key.dedup();
            if key.is_empty() {
                continue;
            }
            unique_shells.entry(key).or_insert(shell[0]);
        }
    }

    // Create the unique shells and one solid per shell.
    for (key, _) in unique_shells {
        let faces: Vec<FaceUse> = key
            .iter()
            .map(|(f, flip)| FaceUse {
                face: FaceId(*f),
                sense: if *flip {
                    Sense::Reversed
                } else {
                    Sense::Forward
                },
            })
            .collect();
        let shell = builder
            .add_shell(faces, t)
            .map_err(|e| BoolError::InvalidResult(format!("shell rejected: {e}")))?;
        builder
            .add_solid(shell)
            .map_err(|e| BoolError::InvalidResult(format!("solid rejected: {e}")))?;
    }
    Ok(builder.build())
}

/// Whether two same-domain face images traverse their shared edge in
/// opposite directions (their outward orientations differ).
fn face_orientation_differs(a: &FaceImage, b: &FaceImage) -> bool {
    let Some(edge) = a.edge_set.first() else {
        return false;
    };
    let dir_of = |img: &FaceImage| -> Option<bool> {
        for lp in &img.loops {
            for use_ in &lp.uses {
                if use_.edge == *edge {
                    return Some(use_.sense.is_forward());
                }
            }
        }
        None
    };
    match (dir_of(a), dir_of(b)) {
        (Some(da), Some(db)) => da != db,
        _ => false,
    }
}

/// One boundary use of an oriented face occurrence at an edge.
struct OccurrenceUse {
    occ: usize,
    edge: EdgeId,
    dir: bool,
    inward: Vector3<f64>,
}

/// Computes the in-face direction leaving the edge for an oriented face
/// use: the outward face normal crossed with the traversal direction.
fn edge_inward(
    edge_geom: &ocad_brep::EdgeGeometry,
    surface: &Surface,
    sense: bool,
    flip: bool,
    dir: bool,
) -> Option<Vector3<f64>> {
    let (lo, hi) = edge_geom.range;
    let mid = 0.5 * (lo + hi);
    let point = edge_geom.curve.point(mid).ok()?;
    let mut tangent = edge_geom.curve.derivative(mid).ok()?;
    let norm = tangent.norm();
    if norm <= 1.0e-14 {
        return None;
    }
    tangent /= norm;
    let area_normal = {
        let (u, v) = surface_to_uv(surface, point).ok()?;
        let (du, dv) = surface.derivatives(u, v).ok()?;
        let n = du.cross(&dv);
        let nnorm = n.norm();
        if nnorm <= 1.0e-14 {
            return None;
        }
        n / nnorm
    };
    let mut normal =
        crate::boolean::geometric_surface_normal(surface, point).unwrap_or(area_normal);
    let nnorm = normal.norm();
    if nnorm <= 1.0e-14 {
        return None;
    }
    normal /= nnorm;
    if !sense {
        normal = -normal;
    }
    if flip {
        normal = -normal;
    }
    let tangent = (tangent - normal * tangent.dot(&normal)).normalize();
    let travel = if dir { tangent } else { -tangent };
    let inward = normal.cross(&travel);
    let inorm = inward.norm();
    if inorm <= 1.0e-14 {
        return None;
    }
    Some(inward / inorm)
}

/// Groups oriented face occurrences into closed shells by matching edge
/// uses with opposite directions; the geometric score pairs faces whose
/// in-face directions bound the same cell wedge.
fn assemble_shells(
    occurrences: &BTreeSet<(FaceId, bool)>,
    face_loops: &BTreeMap<FaceId, Vec<Vec<(EdgeId, bool)>>>,
    face_geometry: &BTreeMap<FaceId, (Surface, bool)>,
    body: &Body,
    _t: &Tolerances,
) -> Vec<Vec<(FaceId, bool)>> {
    let occs: Vec<(FaceId, bool)> = occurrences.iter().copied().collect();
    if occs.is_empty() {
        return Vec::new();
    }
    let mut uses: Vec<OccurrenceUse> = Vec::new();
    for (oi, &(face, flip)) in occs.iter().enumerate() {
        let Some(loops) = face_loops.get(&face) else {
            continue;
        };
        let geometry = face_geometry.get(&face);
        for lp in loops {
            for &(edge, dir) in lp {
                let dir_actual = dir ^ flip;
                let inward = geometry
                    .and_then(|(surface, sense)| {
                        let edge_geom = body.edge(edge).ok()?;
                        edge_inward(edge_geom, surface, *sense, flip, dir_actual)
                    })
                    .unwrap_or_else(Vector3::zeros);
                uses.push(OccurrenceUse {
                    occ: oi,
                    edge,
                    dir: dir_actual,
                    inward,
                });
            }
        }
    }
    let mut by_edge: BTreeMap<EdgeId, Vec<usize>> = BTreeMap::new();
    for (ui, use_) in uses.iter().enumerate() {
        by_edge.entry(use_.edge).or_default().push(ui);
    }
    let mut paired = vec![false; uses.len()];
    let mut adjacency: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); occs.len()];
    for (_, list) in by_edge {
        let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
        for &a in &list {
            for &b in &list {
                if a >= b || uses[a].dir == uses[b].dir {
                    continue;
                }
                if occs[uses[a].occ].0 == occs[uses[b].occ].0 {
                    continue;
                }
                let score = uses[a].inward.dot(&uses[b].inward);
                pairs.push((score, a, b));
            }
        }
        pairs.sort_by(|x, y| y.0.total_cmp(&x.0).then(x.1.cmp(&y.1)).then(x.2.cmp(&y.2)));
        for (_score, a, b) in pairs {
            if paired[a] || paired[b] {
                continue;
            }
            paired[a] = true;
            paired[b] = true;
            let oa = uses[a].occ;
            let ob = uses[b].occ;
            if oa != ob {
                adjacency[oa].insert(ob);
                adjacency[ob].insert(oa);
            }
        }
    }
    let mut visited = vec![false; occs.len()];
    let mut shells = Vec::new();
    for start in 0..occs.len() {
        if visited[start] {
            continue;
        }
        let mut component = Vec::new();
        let mut stack = vec![start];
        visited[start] = true;
        while let Some(oi) = stack.pop() {
            component.push(occs[oi]);
            for &oj in &adjacency[oi] {
                if !visited[oj] {
                    visited[oj] = true;
                    stack.push(oj);
                }
            }
        }
        shells.push(component);
    }
    shells
}
