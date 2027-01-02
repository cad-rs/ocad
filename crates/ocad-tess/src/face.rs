//! One face's mesh: boundary loops in the surface parameter plane, a
//! constrained Delaunay triangulation of the boundary and interior samples,
//! and deflection-driven refinement of the curved triangles.
//!
//! Periodic faces without a seam edge arrive as winding loops; they are
//! planarised into a rectangular domain by cutting along an artificial seam
//! that is itself sampled at the deflection limits. Faces with a seam edge
//! close directly in the parameter plane.

use std::collections::BTreeMap;

use nalgebra::{Point3, Vector2};

use ocad_brep::{Body, Surface};
use ocad_math::Rigid3;
use ocad_math::deterministic;
use ocad_topo::{EdgeId, FaceId};

use crate::TessError;
use crate::TessellationParams;
use crate::cancel::CancelToken;
use crate::cdt::{BOX, Cdt, Located, Measure, NONE};
use crate::mapping::{SurfaceEval, pcurve_uv, unwrap_periodic};
use crate::predicates::distance3;
use crate::predicates::{Vec2, circumcenter, orient, point_segment_distance, segments_cross};
use crate::scatter::scattered;

/// Sample parameters and global vertex ids of one edge polyline.
#[derive(Debug, Clone, Default)]
pub(crate) struct EdgeSamples {
    pub(crate) parameters: Vec<f64>,
    pub(crate) gids: Vec<u32>,
}

/// One local mesh node of a face.
#[derive(Debug, Clone)]
pub(crate) struct FaceNode {
    /// Parameter-space position.
    pub(crate) uv: Vector2<f64>,
    /// Global vertex id.
    pub(crate) gid: u32,
    /// 3D position.
    pub(crate) pos: Point3<f64>,
    /// Source edge and curve parameter for boundary refinement, when the
    /// node came from an edge sample.
    pub(crate) source: Option<(u32, f64)>,
    /// Cached parametrization normal, filled when the node is assessed.
    pub(crate) normal: Option<nalgebra::Vector3<f64>>,
}

/// The nodes and triangles of one face mesh.
pub(crate) struct FaceMeshResult {
    pub(crate) nodes: Vec<FaceNode>,
    pub(crate) triangles: Vec<[u32; 3]>,
    /// Number of leading nodes that are boundary nodes (the ones inserted
    /// before any interior point).
    pub(crate) boundary_nodes: usize,
    /// Local node pairs that are boundary chords (fixed constraint edges);
    /// an interior chord between two boundary nodes is not one of them.
    pub(crate) boundary_edges: Vec<(u32, u32)>,
    /// The face ran on the transposed view: the nodes' uv sit in swapped
    /// parameters, so callers evaluating on the raw surface must transpose.
    pub(crate) transposed: bool,
}

/// A face mesh reduced to what can be reused on another body whose face
/// has identical inputs: the boundary node signatures that must match before
/// reuse, the interior nodes in insertion order, the triangles over both,
/// and the boundary chord pairs. Local node ids are reassigned when the
/// template is applied to the target face's own boundary nodes.
#[derive(Debug, Clone)]
pub(crate) struct FaceTemplate {
    pub(crate) transposed: bool,
    pub(crate) boundary_nodes: usize,
    pub(crate) boundary_sig: Vec<[u64; 5]>,
    pub(crate) boundary_edges: Vec<(u32, u32)>,
    pub(crate) interior: Vec<FaceNode>,
    pub(crate) triangles: Vec<[u32; 3]>,
}

#[cfg(test)]
pub(crate) static MOVED_FACE_REUSES: std::sync::atomic::AtomicU64 =
    std::sync::atomic::AtomicU64::new(0);

fn node_signature(node: &FaceNode) -> [u64; 5] {
    [
        node.uv.x.to_bits(),
        node.uv.y.to_bits(),
        node.pos.x.to_bits(),
        node.pos.y.to_bits(),
        node.pos.z.to_bits(),
    ]
}

/// One face task's result, including the points the face added before a
/// failure so the sequential assembly keeps the same vertex order.
pub(crate) struct FaceAttempt {
    pub(crate) outcome: Result<FaceMeshResult, TessError>,
    pub(crate) local_points: Vec<Point3<f64>>,
}

/// Per-face point pool: reads the shared topology/edge-sample base and
/// records the face's own added points in creation order. Independent per
/// face, so face tasks can run concurrently without sharing a mutable pool.
pub(crate) struct FacePoints<'a> {
    base: &'a [Point3<f64>],
    local: Vec<Point3<f64>>,
}

impl<'a> FacePoints<'a> {
    pub(crate) fn new(base: &'a [Point3<f64>]) -> Self {
        Self {
            base,
            local: Vec::new(),
        }
    }

    pub(crate) fn base(&self) -> &'a [Point3<f64>] {
        self.base
    }

    pub(crate) fn add(&mut self, p: Point3<f64>) -> u32 {
        let gid = self.base.len() + self.local.len();
        self.local.push(p);
        gid as u32
    }

    pub(crate) fn into_local(self) -> Vec<Point3<f64>> {
        self.local
    }
}

struct WindingLoop {
    nodes: Vec<FaceNode>,
    winding: i64,
}

struct CdtBuilder {
    cdt: Cdt,
    nodes: Vec<FaceNode>,
    local_of_cdt: Vec<Option<u32>>,
    scale: Vec2,
    inside: Vec<bool>,
    /// How far the surface strays from each interior side's midpoint,
    /// keyed by the side's CDT endpoints, lower first: side deviation is
    /// symmetric in its endpoints and does not change as the CDT evolves.
    side_strays: std::collections::HashMap<(u32, u32), f64>,
}

impl CdtBuilder {
    fn new(lo: Vec2, hi: Vec2, scale: Vec2) -> Self {
        Self {
            cdt: Cdt::new(lo, hi),
            nodes: Vec::new(),
            local_of_cdt: vec![None; 4],
            scale,
            inside: Vec::new(),
            side_strays: std::collections::HashMap::new(),
        }
    }

    fn cached_normal(
        &mut self,
        eval: &SurfaceEval<'_>,
        cdt_v: u32,
    ) -> Option<nalgebra::Vector3<f64>> {
        let local = self.local_of_cdt.get(cdt_v as usize).and_then(|x| *x)? as usize;
        let node = self.nodes.get(local)?;
        if let Some(normal) = node.normal {
            return Some(normal);
        }
        let normal = eval.normal(node.uv.x, node.uv.y).ok();
        if let Some(node) = self.nodes.get_mut(local) {
            node.normal = normal;
        }
        normal
    }

    fn to_scaled(&self, uv: Vec2) -> Vec2 {
        Vec2::new(uv.x * self.scale.x, uv.y * self.scale.y)
    }

    fn to_uv(&self, p: Vec2) -> Vec2 {
        Vec2::new(p.x / self.scale.x, p.y / self.scale.y)
    }

    fn insert_boundary(&mut self, nodes: &[FaceNode]) -> Result<Vec<u32>, TessError> {
        let mut cdt_ids = Vec::with_capacity(nodes.len());
        for node in nodes {
            let q = self.to_scaled(node.uv);
            match self.cdt.insert(q, self.cdt.hint()) {
                Ok(v) => {
                    self.local_of_cdt.resize(self.cdt.p.len(), None);
                    let local = self.nodes.len() as u32;
                    self.nodes.push(node.clone());
                    if let Some(slot) = self.local_of_cdt.get_mut(v as usize) {
                        *slot = Some(local);
                    }
                    cdt_ids.push(v);
                }
                Err(existing)
                    if existing != NONE
                        && self
                            .local_of_cdt
                            .get(existing as usize)
                            .and_then(|x| *x)
                            .is_some() =>
                {
                    self.local_of_cdt
                        .get(existing as usize)
                        .and_then(|x| *x)
                        .ok_or(TessError::Triangulation)?;
                    cdt_ids.push(existing);
                }
                Err(_) => {
                    return Err(TessError::Triangulation);
                }
            }
        }
        Ok(cdt_ids)
    }

    fn add_interior_point(
        &mut self,
        pool: &mut FacePoints<'_>,
        eval: &SurfaceEval<'_>,
        start_tri: u32,
        uv: Vec2,
    ) -> Option<u32> {
        if !uv.x.is_finite() || !uv.y.is_finite() {
            return None;
        }
        let q = self.to_scaled(uv);
        let loc = self.cdt.locate(start_tri, q);
        let target_tri = match loc {
            Located::Inside(t) => {
                if !self.inside.get(t as usize).copied().unwrap_or(false) {
                    return None;
                }
                t
            }
            Located::OnEdge(t, k) => {
                if !self.inside.get(t as usize).copied().unwrap_or(false) {
                    return None;
                }
                let fixed = self.cdt.fixed.get(t as usize).is_none_or(|r| r[k]);
                let nbr = self.cdt.nbr.get(t as usize).map_or(NONE, |r| r[k]);
                if fixed || nbr == NONE {
                    return None;
                }
                t
            }
            Located::Vertex(_) | Located::Blocked => return None,
        };
        let split_side = match loc {
            Located::OnEdge(_, k) => Some(k),
            _ => None,
        };
        // Reject crowded insertions that would make slivers in the scaled plane.
        let tri = *self.cdt.tri.get(target_tri as usize)?;
        let pts = tri.map(|v| self.cdt.at(v));
        let longest = pts[0]
            .metric_distance(&pts[1])
            .max(pts[1].metric_distance(&pts[2]))
            .max(pts[2].metric_distance(&pts[0]));
        let nearest = pts
            .iter()
            .map(|p| p.metric_distance(&q))
            .fold(f64::INFINITY, f64::min);
        let area2 = orient(pts[0], pts[1], pts[2]).abs();
        let height = if longest > 0.0 { area2 / longest } else { 0.0 };
        if !(longest > 0.0 && height > 0.0) || nearest < 1e-3 * longest || height < 1e-3 * longest {
            return None;
        }
        let pos = eval.point(uv.x, uv.y).ok()?;
        // Reject a point on the line of any side in space: it would make a
        // flat triangle that no flip can mend (a pole's narrowing spline
        // face past the stretch the scaled plane sees).
        if let (Some(pa), Some(pb), Some(pc)) = (
            self.node_pos(tri[0]),
            self.node_pos(tri[1]),
            self.node_pos(tri[2]),
        ) {
            for (side_index, (a, b)) in [(pa, pb), (pb, pc), (pc, pa)].into_iter().enumerate() {
                if split_side == Some(side_index) {
                    continue;
                }
                let edge = b - a;
                let len = edge.norm();
                if len > 0.0 && edge.cross(&(pos - a)).norm() <= 1e-7 * len {
                    return None;
                }
            }
        }
        let v = match self.cdt.insert_at(q, loc) {
            Ok(v) => v,
            Err(_) => return None,
        };
        let gid = pool.add(pos);
        let local = self.nodes.len() as u32;
        self.nodes.push(FaceNode {
            uv,
            gid,
            pos,
            source: None,
            normal: None,
        });
        self.local_of_cdt.resize(self.cdt.p.len(), None);
        if let Some(slot) = self.local_of_cdt.get_mut(v as usize) {
            *slot = Some(local);
        }
        let old_len = self.inside.len();
        if self.cdt.tri.len() > old_len {
            self.inside.resize(self.cdt.tri.len(), true);
        }
        Some(v)
    }

    fn local_node(&self, cdt_v: u32) -> Option<&FaceNode> {
        let local = self.local_of_cdt.get(cdt_v as usize).and_then(|x| *x)?;
        self.nodes.get(local as usize)
    }

    fn node_uv(&self, cdt_v: u32) -> Option<Vec2> {
        self.local_node(cdt_v).map(|n| n.uv)
    }

    fn node_pos(&self, cdt_v: u32) -> Option<Point3<f64>> {
        self.local_node(cdt_v).map(|n| n.pos)
    }

    fn node_gid(&self, cdt_v: u32) -> Option<u32> {
        self.local_node(cdt_v).map(|n| n.gid)
    }

    fn classify_inside(&mut self, constraints: &[(u32, u32)]) -> Result<(), TessError> {
        self.inside = vec![false; self.cdt.tri.len()];
        let mut stack = Vec::new();
        for &(a, b) in constraints {
            if a == b {
                continue;
            }
            let Some((t, _)) = self.cdt.find_edge(a, b) else {
                debug_line(&format!("classify: constraint {a}->{b} missing"));
                return Err(TessError::Triangulation);
            };
            if !self.inside[t as usize] {
                self.inside[t as usize] = true;
                stack.push(t);
            }
        }
        while let Some(t) = stack.pop() {
            for k in 0..3 {
                if self.cdt.tri.get(t as usize).is_none() {
                    continue;
                }
                let nbr = self.cdt.nbr.get(t as usize).map_or(NONE, |r| r[k]);
                let fixed = self.cdt.fixed.get(t as usize).is_none_or(|r| r[k]);
                if nbr != NONE && !fixed && !self.inside[nbr as usize] {
                    self.inside[nbr as usize] = true;
                    stack.push(nbr);
                }
            }
        }
        for (t, &is_inside) in self.inside.iter().enumerate() {
            if is_inside {
                if let Some(tri) = self.cdt.tri.get(t) {
                    if tri.iter().any(|&v| v < BOX) {
                        debug_line(&format!(
                            "classify: inside triangle {t} touches box {:?}",
                            *tri
                        ));
                        return Err(TessError::Triangulation);
                    }
                }
            }
        }
        Ok(())
    }

    fn refine(
        &mut self,
        eval: &SurfaceEval<'_>,
        pool: &mut FacePoints<'_>,
        params: &TessellationParams,
        cancel: &CancelToken,
    ) -> Result<(), TessError> {
        if eval.is_plane() {
            return Ok(());
        }
        if let Some(measure) = self.cdt.measure() {
            self.sow(measure, eval, pool, cancel)?;
        }
        // What the middle of the parameters strays by along the surface is no
        // deflection, and far from a ball's equator most of it.
        let measured = self.cdt.measure().is_some();
        let shared = pool.base.len() as u32;
        let stray = |chord: Point3<f64>, uv: Vec2| match eval.height(chord) {
            Some(height) if measured => Some(height),
            _ => Some(distance3(eval.point(uv.x, uv.y).ok()?, chord)),
        };
        let mut queued = self.inside.clone();
        let mut queue: Vec<u32> = (0..self.cdt.tri.len() as u32)
            .filter(|&t| self.inside.get(t as usize).copied().unwrap_or(false))
            .collect();
        let mut pops = 0usize;
        let max_points = 4_000_000usize;
        let max_pops = 120 * max_points;
        while let Some(t) = queue.pop() {
            if pops.is_multiple_of(256) {
                cancel.check()?;
            }
            queued[t as usize] = false;
            pops += 1;
            if self.nodes.len() > max_points || pops > max_pops {
                debug_line(&format!(
                    "refine limit: nodes={} cap={max_points} pops={pops} pop_cap={max_pops}",
                    self.nodes.len()
                ));
                return Err(TessError::RefinementLimit);
            }
            let Some(tri) = self.cdt.tri.get(t as usize).copied() else {
                continue;
            };
            if !self.inside.get(t as usize).copied().unwrap_or(false) {
                continue;
            }
            if tri.iter().any(|&v| v < BOX) {
                continue;
            }
            let gids = [
                self.node_gid(tri[0]),
                self.node_gid(tri[1]),
                self.node_gid(tri[2]),
            ];
            let (Some(g0), Some(g1), Some(g2)) = (gids[0], gids[1], gids[2]) else {
                continue;
            };
            if g0 == g1 || g1 == g2 || g2 == g0 {
                continue;
            }
            let (Some(p0), Some(p1), Some(p2)) = (
                self.node_pos(tri[0]),
                self.node_pos(tri[1]),
                self.node_pos(tri[2]),
            ) else {
                continue;
            };
            let (Some(uv0), Some(uv1), Some(uv2)) = (
                self.node_uv(tri[0]),
                self.node_uv(tri[1]),
                self.node_uv(tri[2]),
            ) else {
                continue;
            };
            // Degenerate triangles carry no deflection to refine: a collapsed
            // pole fan or a numerically zero-area sliver would only feed the
            // angular test rounding-noise normals and split forever. Skip
            // triangles with a tiny three-dimensional link or zero
            // parameter-plane area, and score normals only where one exists.
            if (p0 - p1).norm_squared() <= 1e-12
                || (p1 - p2).norm_squared() <= 1e-12
                || (p2 - p0).norm_squared() <= 1e-12
            {
                continue;
            }
            let scaled = [
                self.to_scaled(uv0),
                self.to_scaled(uv1),
                self.to_scaled(uv2),
            ];
            if orient(scaled[0], scaled[1], scaled[2]).abs() <= 1e-9 {
                continue;
            }
            let mut worst_score = 0.0f64;
            let mut worst_uv = (uv0 + uv1 + uv2) / 3.0;
            let normals = [
                self.cached_normal(eval, tri[0]),
                self.cached_normal(eval, tri[1]),
                self.cached_normal(eval, tri[2]),
            ];
            // A triangle across which the surface turns more than a right
            // angle stands for none of it, however small the face: a ball
            // narrower than the deflection would otherwise become triangles
            // from pole to pole that fold flat.
            for (i, j) in [(0usize, 1usize), (1, 2), (2, 0)] {
                if let (Some(ni), Some(nj)) = (normals[i], normals[j])
                    && ni.dot(&nj) < 0.0
                {
                    worst_score = 2.0;
                    worst_uv = (uv0 + uv1 + uv2) / 3.0;
                }
            }
            let uvs = [uv0, uv1, uv2];
            let gid_of = [g0, g1, g2];
            let poss = [p0, p1, p2];
            // Sides.
            for k in 0..3 {
                let j = (k + 1) % 3;
                let fixed = self.cdt.fixed.get(t as usize).is_none_or(|r| r[k]);
                if fixed {
                    continue;
                }
                let mid = (uvs[k] + uvs[j]) * 0.5;
                let key = if tri[k] < tri[j] {
                    (tri[k], tri[j])
                } else {
                    (tri[j], tri[k])
                };
                let dev = match self.side_strays.get(&key) {
                    Some(&dev) => dev,
                    None => {
                        let chord_mid = Point3::from((poss[k].coords + poss[j].coords) * 0.5);
                        let Some(dev) = stray(chord_mid, mid) else {
                            continue;
                        };
                        self.side_strays.insert(key, dev);
                        dev
                    }
                };
                let mut score = dev / params.linear_deflection;
                // The face beyond may join the same two points of the edges.
                // Parting them afterwards would mesh all of a large face anew.
                if measured && gid_of[k].max(gid_of[j]) < shared {
                    score = score.max(2.0);
                }
                if let (Some(n_k), Some(n_j)) = (normals[k], normals[j]) {
                    // The normal turn is taken across the step between the
                    // corners: a step no longer than the deflection cannot
                    // stray from the triangle by more, whatever the turn.
                    let diff = n_j - n_k;
                    let diff_len = diff.norm();
                    let across = if diff_len > 1e-300 {
                        ((poss[j] - poss[k]).dot(&diff) / diff_len).abs()
                    } else {
                        0.0
                    };
                    if across > params.linear_deflection {
                        let d = n_k.dot(&n_j).clamp(-1.0, 1.0);
                        let angle = deterministic::acos(d);
                        score = score.max(angle / params.angular_deflection);
                    }
                }
                if score > worst_score {
                    worst_score = score;
                    worst_uv = mid;
                }
            }
            // Centroid.
            let cuv = (uv0 + uv1 + uv2) / 3.0;
            let centroid = Point3::from((p0.coords + p1.coords + p2.coords) / 3.0);
            if let Some(dev) = stray(centroid, cuv) {
                let score = dev / params.linear_deflection;
                if score > worst_score {
                    worst_score = score;
                    worst_uv = cuv;
                }
            }

            if worst_score <= 1.0 {
                continue;
            }
            let mut inserted = self
                .measured_center(tri)
                .and_then(|uv| self.add_interior_point(pool, eval, t, uv));
            if inserted.is_none() {
                inserted = self.add_interior_point(pool, eval, t, worst_uv);
            }
            if inserted.is_none() {
                inserted = self.add_interior_point(pool, eval, t, cuv);
            }
            if inserted.is_none() {
                let scaled = [
                    self.to_scaled(uv0),
                    self.to_scaled(uv1),
                    self.to_scaled(uv2),
                ];
                if let Some(center) = circumcenter(scaled[0], scaled[1], scaled[2]) {
                    inserted = self.add_interior_point(pool, eval, t, self.to_uv(center));
                }
            }
            let Some(v) = inserted else {
                continue;
            };
            let new_tri_len = self.cdt.tri.len();
            if queued.len() < new_tri_len {
                queued.resize(new_tri_len, false);
            }
            for (x, _) in self.cdt.around(v) {
                if self.inside.get(x as usize).copied().unwrap_or(false)
                    && queued.get_mut(x as usize).is_some_and(|q| {
                        if *q {
                            false
                        } else {
                            *q = true;
                            true
                        }
                    })
                {
                    queue.push(x);
                }
            }
        }
        self.unflatten();
        Ok(())
    }

    /// Lays rows of points a triangle's side apart over a face whose plane has a
    /// measure of its own, which takes far fewer than triangles halved until
    /// they fit, and far less time.
    fn sow(
        &mut self,
        measure: Measure,
        eval: &SurfaceEval<'_>,
        pool: &mut FacePoints<'_>,
        cancel: &CancelToken,
    ) -> Result<(), TessError> {
        /// From a row to the next, of a side.
        const ROWS: f64 = 0.866;
        /// The closest a point comes to one there already, of a side.
        const CLEAR: f64 = 0.55;
        let corners = self.cdt.p.iter().skip(BOX as usize);
        let (lo, hi) = corners.fold(
            (Vec2::repeat(f64::INFINITY), Vec2::repeat(f64::NEG_INFINITY)),
            |(lo, hi), p| (lo.inf(p), hi.sup(p)),
        );
        let mut places = Vec::new();
        let mut y = lo.y;
        for row in 0u32.. {
            let weight = measure.weight(Vec2::new(lo.x, y)).map(f64::sqrt);
            y += ROWS / weight.y;
            if y.is_nan() || y >= hi.y || places.len() > 4_000_000 {
                break;
            }
            let round = measure.weight(Vec2::new(lo.x, y)).x.sqrt();
            let count = ((hi.x - lo.x) * round).ceil().max(1.0);
            let first = if row % 2 == 0 { 0.25 } else { 0.75 };
            places.extend((0..count as u32).map(|k| {
                let x = (f64::from(k) + first) / count;
                Vec2::new(lo.x + (hi.x - lo.x) * x, y)
            }));
        }
        let mut near = self.cdt.hint();
        for (k, place) in scattered(places, lo, hi).into_iter().enumerate() {
            if k.is_multiple_of(256) {
                cancel.check()?;
            }
            // Places off the face come one after another as well.
            let (found, end) = self.cdt.walk(near, place);
            near = end;
            let (Located::Inside(t) | Located::OnEdge(t, _)) = found else {
                continue;
            };
            let drawn = measure.weight(place).map(f64::sqrt);
            let clear = self.cdt.tri[t as usize].iter().all(|&v| {
                let away = (self.cdt.at(v) - place).component_mul(&drawn);
                v < BOX || away.norm() >= CLEAR
            });
            if clear {
                self.add_interior_point(pool, eval, t, self.to_uv(place));
            }
        }
        Ok(())
    }

    /// As far from a triangle's corners as can be, where the plane has a
    /// measure of its own.
    fn measured_center(&self, tri: [u32; 3]) -> Option<Vec2> {
        let drawn = self.cdt.drawn(tri)?;
        let [a, b, c] = tri.map(|v| self.cdt.at(v).component_mul(&drawn));
        Some(self.to_uv(circumcenter(a, b, c)?.component_div(&drawn)))
    }

    /// A triangle's height over its longest side in space, and that side.
    fn triangle_height3(&self, tri: [u32; 3]) -> (f64, usize) {
        let p = tri.map(|v| {
            self.node_pos(v)
                .unwrap_or_else(|| Point3::new(0.0, 0.0, 0.0))
        });
        let side = |k: usize| (p[k] - p[(k + 1) % 3]).norm();
        let k = (0..3)
            .max_by(|&a, &b| side(a).total_cmp(&side(b)))
            .unwrap_or(0);
        let area2 = (p[1] - p[0]).cross(&(p[2] - p[0])).norm();
        (area2 / side(k).max(1e-300), k)
    }

    /// Flips the longest side of each triangle that is flat in space, within
    /// the linear tolerance, where the flip leaves both triangles taller. On
    /// a face far narrower one way than the other the scaled plane stretches
    /// the narrow way, so a triangle well shaped there can still have a corner
    /// within the linear tolerance of its opposite side in space.
    fn unflatten(&mut self) {
        for _ in 0..4 {
            let mut flipped = false;
            for t in 0..self.cdt.tri.len() as u32 {
                let c = match self.cdt.tri.get(t as usize) {
                    Some(&c) => c,
                    None => continue,
                };
                if c.iter().any(|&v| v < BOX)
                    || !self.inside.get(t as usize).copied().unwrap_or(false)
                {
                    continue;
                }
                let (h, k) = self.triangle_height3(c);
                if h > 1e-7 {
                    continue;
                }
                let u = self.cdt.nbr.get(t as usize).map_or(NONE, |r| r[k]);
                let fixed = self.cdt.fixed.get(t as usize).is_none_or(|r| r[k]);
                if u == NONE || fixed || !self.inside.get(u as usize).copied().unwrap_or(false) {
                    continue;
                }
                let Some(d) = self.cdt.tri.get(u as usize).copied() else {
                    continue;
                };
                if d.iter().any(|&v| v < BOX) {
                    continue;
                }
                let before = h.min(self.triangle_height3(d).0);
                let (a, b, x) = (c[k], c[(k + 1) % 3], c[(k + 2) % 3]);
                let Some(&y) = d.iter().find(|&&v| v != a && v != b) else {
                    continue;
                };
                let after = self
                    .triangle_height3([x, a, y])
                    .0
                    .min(self.triangle_height3([y, b, x]).0);
                if after > before && self.cdt.flip(t, k).is_some() {
                    flipped = true;
                }
            }
            if !flipped {
                break;
            }
        }
    }
}

/// The whole-period drift of one uv axis between a chain's endpoints, or
/// `Err` when the axis drifts without the period to explain it.
fn axis_drift(raw: f64, first: f64, last: f64, period: Option<f64>) -> Result<i64, ()> {
    let tol = 1e-5 * (1.0 + first.abs() + last.abs());
    match period {
        Some(p) => {
            let k = (raw / p).round();
            if (raw - k * p).abs() > tol {
                Err(())
            } else {
                Ok(k as i64)
            }
        }
        None => {
            if raw.abs() > tol {
                Err(())
            } else {
                Ok(0)
            }
        }
    }
}

/// The uv bounding box of a node run.
fn uv_bbox(nodes: &[FaceNode]) -> (Vec2, Vec2) {
    let mut lo = Vec2::new(f64::INFINITY, f64::INFINITY);
    let mut hi = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    for node in nodes {
        lo.x = lo.x.min(node.uv.x);
        lo.y = lo.y.min(node.uv.y);
        hi.x = hi.x.max(node.uv.x);
        hi.y = hi.y.max(node.uv.y);
    }
    (lo, hi)
}

pub(crate) fn uv_close(a: Vec2, b: Vec2) -> bool {
    (a - b).norm() <= 1e-7 * (1.0 + a.norm().max(b.norm()))
}

/// Cached parameter-plane projections of boundary samples. Keyed by face,
/// edge and the sample parameter's exact bits, holding the raw (pre-unwrapped)
/// projection: a sample keeps the projection it first got, so uncross rounds
/// and the final meshing pass pay only for the samples the refinement added.
#[derive(Clone, Default)]
pub(crate) struct UvCache {
    raw: std::collections::HashMap<(u32, u32, u64), Vec2>,
}

impl UvCache {
    /// Splits the cached projections by face so each face task owns its
    /// mutable cache; keys already carry the face id, so values stay exact.
    pub(crate) fn split_by_face(&mut self, face_count: usize) -> Vec<UvCache> {
        let mut out: Vec<UvCache> = (0..face_count).map(|_| UvCache::default()).collect();
        for ((face, edge, bits), uv) in self.raw.drain() {
            if let Some(cache) = out.get_mut(face as usize) {
                cache.raw.insert((face, edge, bits), uv);
            }
        }
        out
    }
}

/// Walks a face's boundary loops in the surface parameter plane: every loop
/// use's edge samples, placed by their pcurve when the face carries one and
/// projected onto the surface otherwise (with the previous node as the
/// projection hint), unwrapped along periodic axes so a boundary continues
/// across a seam, and deduplicated where consecutive samples meet. Also
/// returns the poles of degenerated edge uses with their global vertices.
/// Emits one face-debugging line when `OCAD_FACE_DEBUG` is set (walk and
/// triangulation diagnostics for the corpus boundary cases; quiet otherwise).
fn debug_enabled() -> bool {
    static ENABLED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ENABLED.get_or_init(|| std::env::var_os("OCAD_FACE_DEBUG").is_some())
}

fn face_debug(face: FaceId, what: &str) {
    if debug_enabled() {
        eprintln!("FACE{} {what}", face.0);
    }
}

/// Emits a context-free face-debugging line when `OCAD_FACE_DEBUG` is set.
fn debug_line(what: &str) {
    if debug_enabled() {
        eprintln!("DBG {what}");
    }
}

pub(crate) type WalkedFace = (Vec<Vec<FaceNode>>, Vec<(u32, Point3<f64>)>);

pub(crate) fn walk_face_loops(
    body: &Body,
    face: FaceId,
    edge_samples: &[EdgeSamples],
    points: &[Point3<f64>],
    cache: &mut UvCache,
    cancel: &CancelToken,
) -> Result<WalkedFace, TessError> {
    cancel.check()?;
    let geometry = body.face(face).map_err(|_| TessError::Missing)?;
    let eval = SurfaceEval::new(&geometry.surface);
    let topo_loops = body.topo().face_loops(face).ok_or(TessError::Missing)?;
    face_debug(
        face,
        &format!(
            "walk loops={} uses={:?} surface={}",
            topo_loops.len(),
            topo_loops.iter().map(|l| l.uses.len()).collect::<Vec<_>>(),
            match &geometry.surface {
                Surface::Plane(_) => "plane",
                Surface::Cylinder(_) => "cylinder",
                Surface::Cone(_) => "cone",
                Surface::Sphere(_) => "sphere",
                Surface::Torus(_) => "torus",
                Surface::Extrusion(_) => "extrusion",
                Surface::Spline(_) => "spline",
                Surface::Revolution(_) => "revolution",
                Surface::Offset(_) => "offset",
            },
        ),
    );
    let (u_period, v_period) = eval.periods();
    let mut loops: Vec<Vec<FaceNode>> = Vec::new();
    let mut poles: Vec<(u32, Point3<f64>)> = Vec::new();
    let face_sense = geometry.sense;
    for loop_data in topo_loops {
        let mut nodes: Vec<FaceNode> = Vec::new();
        let mut prev_uv: Option<Vec2> = None;
        let mut has_edge = false;
        // Whether the chain's last emitted node was an edge's endpoint
        // sample: the gap-merge below only fires at edge junctions, never
        // on interior samples.
        let mut last_endpoint = false;
        for use_ in &loop_data.uses {
            cancel.check()?;
            let edge_geom = body.edge(use_.edge).map_err(|_| TessError::Missing)?;
            let samples = edge_samples
                .get(use_.edge.0 as usize)
                .ok_or(TessError::Missing)?;
            if edge_geom.degenerated {
                if let Some(&gid) = samples.gids.first() {
                    let pos = *points.get(gid as usize).ok_or(TessError::Missing)?;
                    poles.push((gid, pos));
                }
                continue;
            }
            if samples.parameters.is_empty() || samples.parameters.len() != samples.gids.len() {
                continue;
            }
            has_edge = true;
            let n = samples.parameters.len();
            let forward = use_.sense.is_forward();
            let pcurve = body.face_pcurve_for_use(face, use_.edge, use_.sense);
            for step in 0..n {
                if step.is_multiple_of(1024) {
                    cancel.check()?;
                }
                let idx = if forward { step } else { n - 1 - step };
                let gid = samples.gids[idx];
                let pos = *points.get(gid as usize).ok_or(TessError::Missing)?;
                let pcurve_uv = pcurve.map(|pc| pcurve_uv(pc, samples.parameters[idx]));
                let mut uv_raw = match pcurve_uv {
                    Some((u, v)) if u.is_finite() && v.is_finite() => (u, v),
                    _ => {
                        let key = (face.0, use_.edge.0, samples.parameters[idx].to_bits());
                        match cache.raw.get(&key) {
                            Some(&uv) => (uv.x, uv.y),
                            None => {
                                let uv = eval.project(pos, prev_uv.map(|u| (u.x, u.y)))?;
                                cache.raw.insert(key, Vec2::new(uv.0, uv.1));
                                uv
                            }
                        }
                    }
                };
                if let Some(prev) = prev_uv {
                    uv_raw.0 = unwrap_periodic(uv_raw.0, prev.x, u_period);
                    uv_raw.1 = unwrap_periodic(uv_raw.1, prev.y, v_period);
                }
                // At a cone apex the angle is undefined (atan2 at zero
                // radius). Decide it from the edge geometry: the angle of a
                // point a hair beside the pole along the tangent toward the
                // run's neighboring sample.
                // A pole the run departs from (its first sample) takes the
                // whole-period image that keeps the loop's angular cluster
                // tight; a pole the run arrives at (its last sample) continues
                // the run's own branch. The previous sample's angle is the
                // fallback.
                if uv_raw.0.is_finite() && uv_raw.1.is_finite() && eval.at_angular_pole(pos) {
                    let neighbor_step = if step + 1 < n { step + 1 } else { step - 1 };
                    let neighbor_idx = if forward {
                        neighbor_step
                    } else {
                        n - 1 - neighbor_step
                    };
                    let toward = samples.parameters[neighbor_idx];
                    let tangent = edge_geom
                        .curve
                        .derivative(samples.parameters[idx])
                        .ok()
                        .map(|d| d * (toward - samples.parameters[idx]).signum());
                    let mut decided = false;
                    if let Some(tangent) = tangent
                        && tangent.norm() > 1e-14
                    {
                        let mut beside = pos + tangent.normalize() * 1e-3;
                        // A run tangent to the axis has no angle there yet.
                        if eval.at_angular_pole(beside) {
                            let next = samples.gids[neighbor_idx] as usize;
                            beside = *points.get(next).ok_or(TessError::Missing)?;
                        }
                        if let Ok((beside_u, _)) = eval.project(beside, None) {
                            let twin: Vec<&FaceNode> = nodes
                                .iter()
                                .filter(|node| node.source.is_some_and(|(e, _)| e == use_.edge.0))
                                .collect();
                            if let (true, Some(first), Some(last)) =
                                (step == 0, twin.first(), twin.last())
                            {
                                let period = u_period.unwrap_or(std::f64::consts::TAU);
                                let down = last.uv.y < first.uv.y;
                                let side = if down == face_sense { 1.0 } else { -1.0 };
                                let target = first.uv.x + side * period;
                                uv_raw.0 =
                                    beside_u + ((target - beside_u) / period).round() * period;
                            } else if step == 0 && !nodes.is_empty() {
                                // Departing: pick the image nearest the loop's
                                // existing angles so the sector stays one
                                // sheet.
                                let period = u_period.unwrap_or(std::f64::consts::TAU);
                                let base = prev_uv.map_or(beside_u, |prev| prev.x);
                                let k0 = ((base - beside_u) / period).round() as i64;
                                let mut best = beside_u + k0 as f64 * period;
                                let mut best_distance = f64::INFINITY;
                                for k in k0 - 1..=k0 + 1 {
                                    let candidate = beside_u + k as f64 * period;
                                    let distance = nodes
                                        .iter()
                                        .map(|node| (candidate - node.uv.x).abs())
                                        .fold(f64::INFINITY, f64::min);
                                    if distance < best_distance {
                                        best_distance = distance;
                                        best = candidate;
                                    }
                                }
                                uv_raw.0 = best;
                            } else {
                                uv_raw.0 = match prev_uv {
                                    Some(prev) => unwrap_periodic(beside_u, prev.x, u_period),
                                    None => beside_u,
                                };
                            }
                            decided = true;
                        }
                    }
                    if !decided && let Some(prev) = prev_uv {
                        uv_raw.0 = prev.x;
                    }
                }
                let uv = Vector2::new(uv_raw.0, uv_raw.1);
                let at_use_end = step == n - 1;
                let mut merged_into_last = false;
                if let Some(last) = nodes.last() {
                    if last.gid == gid && uv_close(last.uv, uv) {
                        merged_into_last = true;
                    } else if step == 0
                        && last_endpoint
                        && (last.uv - uv).norm() <= 1e-4 * (1.0 + last.uv.norm().max(uv.norm()))
                    {
                        // A shared corner vertex whose two incident edge
                        // curves disagree with each other by a modeling-noise
                        // hair (the import already tolerates vertex gaps an
                        // order of magnitude wider): keeping both endpoint
                        // samples leaves a sliver segment that the
                        // uncrossing reads as a self-crossing and splits a
                        // phantom fragment off the chain, so merge the
                        // junction into one point.
                        merged_into_last = true;
                        face_debug(
                            face,
                            &format!(
                                "corner gap merged: uv ({:.6},{:.6}) vs ({:.6},{:.6})",
                                last.uv.x, last.uv.y, uv.x, uv.y
                            ),
                        );
                    }
                }
                if merged_into_last {
                    if let Some(last) = nodes.last() {
                        prev_uv = Some(last.uv);
                    }
                    continue;
                }
                last_endpoint = at_use_end;
                nodes.push(FaceNode {
                    uv,
                    gid,
                    pos,
                    source: Some((use_.edge.0, samples.parameters[idx])),
                    normal: None,
                });
                prev_uv = Some(uv);
            }
        }
        if has_edge && !nodes.is_empty() {
            close_past_apex(&mut nodes, &eval, u_period);
            snap_repeated_uv(&mut nodes);
            loops.push(nodes);
        }
    }
    Ok((loops, poles))
}

/// Turns the rest of a loop back that goes down a seam to an apex and up its
/// other side: taken the wrong way round, the turn at the apex adds to the one
/// along the rim, and the loop ends two periods from where it began.
fn close_past_apex(nodes: &mut [FaceNode], eval: &SurfaceEval<'_>, u_period: Option<f64>) {
    let (Some(period), [first, .., last]) = (u_period, &*nodes) else {
        return;
    };
    let turns = ((last.uv.x - first.uv.x) / period).round();
    if turns.abs() != 2.0 || first.gid != last.gid {
        return;
    }
    let turned = (1..nodes.len()).find(|&i| {
        let step = (nodes[i].uv.x - nodes[i - 1].uv.x) / period;
        (step - 0.5 * turns).abs() <= 1.0e-6
            && nodes[i].gid == nodes[i - 1].gid
            && eval.at_angular_pole(nodes[i].pos)
    });
    if let Some(at) = turned {
        for node in &mut nodes[at..] {
            node.uv.x -= turns * period;
        }
    }
}

/// Snaps the parameter-plane images of a loop's same-vertex nodes that agree
/// to within rounding of the loop's box diagonal to the first image. A loop
/// that revisits a vertex (a pinched boundary) can see it a rounding step
/// apart along its two runs, which the crossing detector would otherwise
/// read as a sliver segment.
fn snap_repeated_uv(nodes: &mut [FaceNode]) {
    if nodes.len() < 2 {
        return;
    }
    let (lo, hi) = uv_bbox(nodes);
    let span = hi - lo;
    let span = if span.x.is_finite() && span.y.is_finite() {
        span.norm()
    } else {
        1.0
    };
    let near = 1e-9 * span;
    let mut seen: BTreeMap<u32, Vec<Vec2>> = BTreeMap::new();
    for node in nodes.iter_mut() {
        let images = seen.entry(node.gid).or_default();
        match images.iter().find(|q| (**q - node.uv).norm() <= near) {
            Some(&q) => node.uv = q,
            None => images.push(node.uv),
        }
    }
}

/// Meshes one face of `body` against its local point pool.
#[allow(clippy::too_many_arguments)]
pub(crate) fn mesh_face(
    body: &Body,
    face: FaceId,
    edge_samples: &[EdgeSamples],
    base_points: &[Point3<f64>],
    params: &TessellationParams,
    uv_cache: &mut UvCache,
    forced_uv: &[Vec2],
    cancel: &CancelToken,
) -> FaceAttempt {
    let mut points = FacePoints::new(base_points);
    let outcome = match mesh_face_inner(
        body,
        face,
        edge_samples,
        &mut points,
        params,
        uv_cache,
        forced_uv,
        None,
        false,
        cancel,
    ) {
        Ok((result, _)) => Ok(result),
        Err(error) => Err(error),
    };
    FaceAttempt {
        outcome,
        local_points: points.into_local(),
    }
}

/// Meshes one face reusing `template` when its target boundary matches the
/// template's signature, and builds a fresh template for later reuse
/// otherwise. Returns the attempt and the template to store, if any.
#[allow(clippy::too_many_arguments)]
pub(crate) fn mesh_face_templated(
    body: &Body,
    face: FaceId,
    edge_samples: &[EdgeSamples],
    base_points: &[Point3<f64>],
    params: &TessellationParams,
    uv_cache: &mut UvCache,
    template: Option<&FaceTemplate>,
    cancel: &CancelToken,
) -> (FaceAttempt, Option<FaceTemplate>) {
    let mut points = FacePoints::new(base_points);
    let outcome = mesh_face_inner(
        body,
        face,
        edge_samples,
        &mut points,
        params,
        uv_cache,
        &[],
        template,
        true,
        cancel,
    );
    let (outcome, built) = match outcome {
        Ok((result, template)) => (Ok(result), template),
        Err(error) => (Err(error), None),
    };
    (
        FaceAttempt {
            outcome,
            local_points: points.into_local(),
        },
        built,
    )
}

/// The trimmed parameter-plane region of one face: closed boundary loops
/// with the face's hole orientations, in the evaluation view's coordinates.
pub(crate) struct FaceRegion {
    /// True when the domain was built on the transposed parameter view.
    pub(crate) transposed: bool,
    /// Closed polygon loops: outer loops and holes.
    pub(crate) loops: Vec<Vec<FaceNode>>,
}

impl FaceRegion {
    /// Parameter-space bounding box of all loops, when finite.
    pub(crate) fn bbox(&self) -> Option<(Vec2, Vec2)> {
        let mut lo = Vec2::new(f64::INFINITY, f64::INFINITY);
        let mut hi = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
        for loop_nodes in &self.loops {
            let (l, h) = uv_bbox(loop_nodes);
            lo.x = lo.x.min(l.x);
            lo.y = lo.y.min(l.y);
            hi.x = hi.x.max(h.x);
            hi.y = hi.y.max(h.y);
        }
        (lo.x.is_finite() && hi.x.is_finite() && lo.y.is_finite() && hi.y.is_finite())
            .then_some((lo, hi))
    }

    /// Whether `p` lies inside the region, by even-odd parity over the
    /// oriented boundary loops (outer loops and holes alike).
    pub(crate) fn contains(&self, p: Vec2) -> bool {
        let mut inside = false;
        for loop_nodes in &self.loops {
            if point_in_polygon(p, loop_nodes) {
                inside = !inside;
            }
        }
        inside
    }

    /// Whether `p` lies inside the region or within `tolerance` of one of
    /// its boundary loops.
    pub(crate) fn contains_near(&self, p: Vec2, tolerance: f64) -> bool {
        if self.contains(p) {
            return true;
        }
        let distance = |p: Vec2, a: Vec2, b: Vec2| -> f64 {
            let ab = b - a;
            let len2 = ab.dot(&ab);
            let t = if len2 > 0.0 {
                ((p - a).dot(&ab) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (p - (a + ab * t)).norm()
        };
        self.loops.iter().any(|nodes| {
            if nodes.len() < 2 {
                return false;
            }
            nodes
                .windows(2)
                .any(|w| distance(p, w[0].uv, w[1].uv) <= tolerance)
                || distance(p, nodes[nodes.len() - 1].uv, nodes[0].uv) <= tolerance
        })
    }
}

/// Builds a face's trimmed parameter-plane domain: walks the boundary
/// loops, classifies winding loops into caps/bands, shifts holes into the
/// outer window, uncrosses boundary chords and orients the loops.
pub(crate) fn build_face_domain(
    body: &Body,
    face: FaceId,
    edge_samples: &[EdgeSamples],
    pool: &mut FacePoints<'_>,
    params: &TessellationParams,
    uv_cache: &mut UvCache,
    cancel: &CancelToken,
) -> Result<FaceRegion, TessError> {
    cancel.check()?;
    let geometry = body.face(face).map_err(|_| TessError::Missing)?;
    let eval = SurfaceEval::new(&geometry.surface);
    let (walked, poles) = walk_face_loops(body, face, edge_samples, pool.base(), uv_cache, cancel)?;
    let (u_period, v_period) = eval.periods();
    // Chains defer their destination until every loop is classified: a face
    // whose boundary winds in v (a closed carrier's second axis) runs the
    // band machinery on a transposed view, so every chain - holes included -
    // has to transpose together.
    let mut chains: Vec<(bool, i64, Vec<FaceNode>)> = Vec::new();
    let holed = walked.len() > 1;
    for mut nodes in walked {
        cancel.check()?;
        if nodes.len() < 2 {
            continue;
        }
        // Close a contractible loop by dropping the repeated closing point.
        let first = nodes[0].uv;
        let last = nodes[nodes.len() - 1].uv;
        let diff = last - first;
        let closed = uv_close(first, last);
        if closed {
            nodes.pop();
            let (lo, hi) = uv_bbox(&nodes);
            face_debug(
                face,
                &format!(
                    "closed loop nodes={} uv x[{:.4},{:.4}] y[{:.4},{:.4}]",
                    nodes.len(),
                    lo.x,
                    hi.x,
                    lo.y,
                    hi.y
                ),
            );
        }
        if !closed {
            let drift_u = axis_drift(diff.x, first.x, last.x, u_period);
            let drift_v = axis_drift(diff.y, first.y, last.y, v_period);
            let ok = drift_u.is_ok() && drift_v.is_ok();
            let w_u = drift_u.unwrap_or(0);
            let w_v = drift_v.unwrap_or(0);
            face_debug(
                face,
                &format!(
                    "loop ok={ok} w_u={w_u} w_v={w_v} nodes={} first=({:.4},{:.4}) last=({:.4},{:.4})",
                    nodes.len(),
                    first.x,
                    first.y,
                    last.x,
                    last.y
                ),
            );
            if std::env::var("OCAD_FACE_DEBUG").is_ok() {
                let (lo, hi) = uv_bbox(&nodes);
                face_debug(face, &format!("loop v range {:.4}..{:.4}", lo.y, hi.y));
            }
            // A loop that starts and ends on poles of a face with more
            // than one pole, or with holes, drifts a whole period only along
            // them: it is a sector closed across the pole rows, as a
            // sphere's seam wire is, not a winding loop.
            let pole_sector = (poles.len() > 1 || (poles.len() == 1 && holed))
                && nodes.first().is_some_and(|n| eval.at_angular_pole(n.pos))
                && nodes.last().is_some_and(|n| eval.at_angular_pole(n.pos));
            if ok && (w_u != 0 || w_v != 0) && !pole_sector {
                if w_v != 0 && w_u == 0 && w_v.abs() == 1 {
                    chains.push((true, w_v, nodes));
                    continue;
                }
                if w_u != 0 && w_v == 0 && w_u.abs() == 1 {
                    chains.push((false, w_u, nodes));
                    continue;
                }
                return Err(TessError::Triangulation);
            }
            if pole_sector {
                // Its pole rows carry no edge samples, so the only chords
                // across the sector would join the two copies of the seam,
                // which are one curve in space. Points along each row give
                // the pole its fan and the refinement real triangles.
                nodes = with_pole_rows(&nodes, &eval);
            }
            // A loop whose endpoints sit on different period images is a
            // pole-touching sector: only a whole-period drift makes a winding
            // loop; the triangulation closes the polygon across the corner.
        }
        if nodes.len() < 3 {
            return Err(TessError::Triangulation);
        }
        // A pole-touching sector's loop is a closed region without being
        // point-closed (its corners sit on different period images); the
        // triangulation closes the polygon across the corner. When the walk
        // starts and ends on the same physical vertex — a closed boundary
        // edge through a pole — the chain bounds two candidate half-sheets
        // and the lift picked one arbitrarily at the half-period jump. The
        // face's own orientation decides: the region lies left of the
        // traversal seen from the face normal, so the polygon must run
        // positive when the face agrees with the parametrization normal and
        // negative when it is flipped. Re-lift the tail past the half-period
        // jump when the sign disagrees.
        if let Some(p) = u_period {
            if !closed && nodes.len() > 2 {
                let d = (nodes[0].pos - nodes[nodes.len() - 1].pos).norm();
                if d <= 1e-9 {
                    let want_positive = geometry.sense;
                    if (polygon_signed_area(&nodes) > 0.0) != want_positive {
                        let jump = (1..nodes.len()).find(|&i| {
                            let step = (nodes[i].uv.x - nodes[i - 1].uv.x).abs();
                            step > 0.1 * p && step < 0.9 * p
                        });
                        if let Some(j) = jump {
                            let step = nodes[j].uv.x - nodes[j - 1].uv.x;
                            let shift = if step > 0.0 { -p } else { p };
                            for node in &mut nodes[j..] {
                                node.uv.x += shift;
                            }
                        }
                    }
                }
            }
        }
        chains.push((false, 0, nodes));
    }
    // Materialize: a face winding in v runs everything on the transposed
    // view (every chain swaps coordinates together, holes included); mixed
    // u- and v-winding stays unsupported.
    let transposed = chains.iter().any(|(is_v, _, _)| *is_v);
    if transposed && chains.iter().any(|(is_v, w, _)| !*is_v && *w != 0) {
        return Err(TessError::UnsupportedSurface);
    }
    let mut regular: Vec<Vec<FaceNode>> = Vec::new();
    let mut winding: Vec<WindingLoop> = Vec::new();
    for (_is_v, w, mut nodes) in chains {
        if transposed {
            for node in &mut nodes {
                let (x, y) = (node.uv.x, node.uv.y);
                node.uv.x = y;
                node.uv.y = x;
            }
        }
        if w != 0 {
            winding.push(WindingLoop { nodes, winding: w });
        } else {
            regular.push(nodes);
        }
    }
    let eval = if transposed {
        SurfaceEval::new_transposed(&geometry.surface)
    } else {
        eval
    };
    let (u_period, v_period) = eval.periods();
    // A vertex window with no loops is a rectangular parameter restriction.
    if regular.is_empty() && winding.is_empty() {
        if let Some((u1, u2, v1, v2)) = geometry.window {
            if u1.is_finite() && u2.is_finite() && v1.is_finite() && v2.is_finite() {
                let corners = [
                    Vector2::new(u1, v1),
                    Vector2::new(u2, v1),
                    Vector2::new(u2, v2),
                    Vector2::new(u1, v2),
                ];
                regular.push(sample_rect_boundary(&eval, corners, pool, params)?);
            }
        }
    }
    if regular.is_empty() && winding.is_empty() {
        return Err(TessError::Triangulation);
    }
    orient_regular_loops(&mut regular);
    let mut boundaries: Vec<Vec<FaceNode>> = regular;
    if !winding.is_empty() {
        // A single winding chain that itself touches the angular pole (the
        // cone apex on the boundary) carries the pole in its own bbox - the
        // rectangle is the whole region, no cap machinery needed.
        let chain_touches_pole =
            winding.len() == 1 && winding[0].nodes.iter().any(|n| eval.at_angular_pole(n.pos));
        if winding.len() <= 2 && poles.is_empty() && (chain_touches_pole || !boundaries.is_empty())
        {
            // A band with holes: one winding loop spans a whole period, so its bbox is
            // the band rectangle; two winding loops are the seam-split
            // circuit pair assembled as one band. Each regular hole joins
            // them on the same sheet by whole-period shifts.
            let band = if winding.len() == 1 {
                let loop_nodes = &winding[0].nodes;
                let tau = u_period.ok_or(TessError::UnsupportedSurface)?;
                let (bbox_lo, bbox_hi) = uv_bbox(loop_nodes);
                // A chain that touches the angular pole carries the pole on
                // its boundary: the pole-edge spans u spuriously (it is
                // degenerate in space - any u image evaluates to the same
                // point), so the bbox over-covers. The rectangle's u-range
                // comes from the densest contiguous cluster of non-pole
                // samples - the face's true angular span.
                let pole = |n: &FaceNode| eval.at_angular_pole(n.pos);
                let touches = loop_nodes.iter().any(pole);
                let mut us: Vec<f64> = loop_nodes
                    .iter()
                    .filter(|n| !pole(n))
                    .map(|n| n.uv.x)
                    .collect();
                us.sort_by(|a, b| a.total_cmp(b));
                let (u_lo, u_hi) = if touches && !us.is_empty() {
                    // Split at gaps wider than a quarter period; the densest
                    // cluster is the region's span (the boundary spends its
                    // samples there).
                    let mut clusters: Vec<Vec<f64>> = Vec::new();
                    for &u in &us {
                        match clusters.last_mut() {
                            Some(cluster) if u - cluster[cluster.len() - 1] <= 0.25 * tau => {
                                cluster.push(u);
                            }
                            _ => clusters.push(vec![u]),
                        }
                    }
                    let best = clusters
                        .iter()
                        .max_by(|a, b| a.len().cmp(&b.len()))
                        .ok_or(TessError::Triangulation)?;
                    (
                        best.first().copied().unwrap_or(bbox_lo.x),
                        best.last().copied().unwrap_or(bbox_hi.x),
                    )
                } else {
                    (bbox_lo.x, bbox_hi.x)
                };
                let v_lo = bbox_lo.y;
                let v_hi = bbox_hi.y;
                let corners = [
                    Vector2::new(u_lo, v_lo),
                    Vector2::new(u_hi, v_lo),
                    Vector2::new(u_hi, v_hi),
                    Vector2::new(u_lo, v_hi),
                ];
                sample_rect_boundary(&eval, corners, pool, params)?
            } else {
                build_band_boundary(&winding, &eval, geometry.sense, pool, params)?
            };
            boundaries.push(band);
        } else if boundaries.is_empty() {
            let boundary = if winding.len() == 1 {
                build_cap_boundary(
                    &winding[0],
                    &poles,
                    &geometry.surface,
                    &eval,
                    geometry.sense,
                    pool,
                    params,
                )?
            } else if winding.len() == 2 {
                build_band_boundary(&winding, &eval, geometry.sense, pool, params)?
            } else {
                return Err(TessError::UnsupportedSurface);
            };
            boundaries.push(boundary);
        } else {
            debug_line("winding+regular mix rejected");
            return Err(TessError::UnsupportedSurface);
        }
    }
    let mut loops = std::mem::take(&mut boundaries);
    {
        let dump = |tag: &str, ls: &[Vec<FaceNode>]| {
            for (k, l) in ls.iter().enumerate() {
                let pts: String = l
                    .iter()
                    .map(|n| format!("({:.4},{:.4})", n.uv.x, n.uv.y))
                    .collect::<Vec<_>>()
                    .join(" ");
                debug_line(&format!("loops {tag}[{k}] nodes={} {pts}", l.len()));
            }
        };
        dump("pre", &loops);
    }
    // Hole loops walk in their own period images; on a periodic surface a
    // hole may sit a whole period away from the loop that bounds it, where
    // the triangulation sees no containment and the fill covers the physical
    // opening. Lay every smaller loop on the largest loop's sheet by whole
    // periods so the classification sees the nesting it must cut by. Whole
    // periods are the same physical sheet, so nothing moves in space.
    harmonize_loops(&mut loops, u_period, v_period);
    {
        let mut work = std::mem::take(&mut loops);
        let mut splits_left = 64usize;
        while let Some(mut loop_nodes) = work.pop() {
            cancel.check()?;
            match uncross_loop(body, &eval, &mut loop_nodes, pool, cancel)? {
                UncrossOutcome::Clean(nodes) => loops.push(nodes),
                UncrossOutcome::Split(a, b) => {
                    if splits_left == 0 {
                        return Err(TessError::CrossedBoundary);
                    }
                    splits_left -= 1;
                    debug_line(&format!("uncross split: a={} b={}", a.len(), b.len()));
                    work.push(a);
                    work.push(b);
                }
            }
        }
    }
    orient_regular_loops(&mut loops);
    for loop_nodes in &loops {
        face_debug(
            face,
            &format!(
                "cdt loop nodes={} area={:.4} x[{:.4},{:.4}] y[{:.4},{:.4}]",
                loop_nodes.len(),
                polygon_signed_area(loop_nodes),
                uv_bbox(loop_nodes).0.x,
                uv_bbox(loop_nodes).1.x,
                uv_bbox(loop_nodes).0.y,
                uv_bbox(loop_nodes).1.y
            ),
        );
    }
    Ok(FaceRegion { transposed, loops })
}

#[allow(clippy::too_many_arguments)]
fn mesh_face_inner(
    body: &Body,
    face: FaceId,
    edge_samples: &[EdgeSamples],
    pool: &mut FacePoints<'_>,
    params: &TessellationParams,
    uv_cache: &mut UvCache,
    forced_uv: &[Vec2],
    template: Option<&FaceTemplate>,
    build_template: bool,
    cancel: &CancelToken,
) -> Result<(FaceMeshResult, Option<FaceTemplate>), TessError> {
    cancel.check()?;
    let geometry = body.face(face).map_err(|_| TessError::Missing)?;
    let region = build_face_domain(body, face, edge_samples, pool, params, uv_cache, cancel)?;
    let transposed = region.transposed;
    let eval = if transposed {
        SurfaceEval::new_transposed(&geometry.surface)
    } else {
        SurfaceEval::new(&geometry.surface)
    };
    let boundaries = region.loops;
    // Parameter-space scale for the constrained triangulation.
    let (mut builder, constraints, boundary_edges, boundary_count) =
        build_boundary_cdt(face, &boundaries, &eval, params)?;
    for &(a, b) in &constraints {
        if let Err(err) = builder.cdt.insert_segment(a, b) {
            face_debug(
                face,
                &format!(
                    "insert_segment {a}->{b} failed: {err} uv_a=({:.6},{:.6}) uv_b=({:.6},{:.6})",
                    builder.to_uv(builder.cdt.p[a as usize]).x,
                    builder.to_uv(builder.cdt.p[a as usize]).y,
                    builder.to_uv(builder.cdt.p[b as usize]).x,
                    builder.to_uv(builder.cdt.p[b as usize]).y
                ),
            );
            return Err(TessError::Triangulation);
        }
    }
    builder.cdt.legalize_all();
    face_debug(face, "stage classify");
    builder
        .classify_inside(&constraints)
        .inspect_err(|e| face_debug(face, &format!("classify_inside failed: {e}")))?;
    // A cached template applies when the target face built the same boundary
    // nodes (same count, same geometry, same chords): its triangulation and
    // interior nodes are reused, with local ids reassigned to this pool.
    if let Some(template) = template
        && forced_uv.is_empty()
        && template.transposed == transposed
        && template.boundary_nodes == boundary_count
        && template.boundary_edges == boundary_edges
        && template.boundary_sig.len() == boundary_count
        && builder.nodes[..boundary_count]
            .iter()
            .zip(&template.boundary_sig)
            .all(|(node, sig)| node_signature(node) == *sig)
    {
        let mut nodes = builder.nodes;
        for node in &template.interior {
            let gid = pool.add(node.pos);
            nodes.push(FaceNode {
                gid,
                ..node.clone()
            });
        }
        return Ok((
            FaceMeshResult {
                nodes,
                triangles: template.triangles.clone(),
                boundary_nodes: boundary_count,
                boundary_edges,
                transposed,
            },
            None,
        ));
    }
    // Forced points sit on interior chords the caller wants split; they are
    // inserted before refinement so the triangulation keeps them.
    for &uv in forced_uv {
        builder.add_interior_point(pool, &eval, builder.cdt.hint(), uv);
    }
    face_debug(face, "stage refine");
    builder
        .refine(&eval, pool, params, cancel)
        .inspect_err(|e| face_debug(face, &format!("refine failed: {e}")))?;
    // Collect triangles.
    let mut triangles = Vec::new();
    for t in 0..builder.cdt.tri.len() {
        if !builder.inside.get(t).copied().unwrap_or(false) {
            continue;
        }
        let tri = builder.cdt.tri[t];
        if tri.iter().any(|&v| v < BOX) {
            continue;
        }
        let mut local = [0u32; 3];
        let mut ok = true;
        for i in 0..3 {
            match builder.local_of_cdt.get(tri[i] as usize).and_then(|x| *x) {
                Some(l) => local[i] = l,
                None => {
                    ok = false;
                    break;
                }
            }
        }
        if !ok {
            continue;
        }
        let nodes = &builder.nodes;
        let n0 = match nodes.get(local[0] as usize) {
            Some(n) => n,
            None => continue,
        };
        let n1 = match nodes.get(local[1] as usize) {
            Some(n) => n,
            None => continue,
        };
        let n2 = match nodes.get(local[2] as usize) {
            Some(n) => n,
            None => continue,
        };
        if n0.gid == n1.gid || n1.gid == n2.gid || n2.gid == n0.gid {
            continue;
        }
        let area = (n1.pos - n0.pos).cross(&(n2.pos - n0.pos)).norm();
        if area <= 1e-30 {
            continue;
        }
        if geometry.sense {
            triangles.push(local);
        } else {
            triangles.push([local[0], local[2], local[1]]);
        }
    }
    let triangles = unfold_folded(triangles);
    let built = (build_template && forced_uv.is_empty()).then(|| FaceTemplate {
        transposed,
        boundary_nodes: boundary_count,
        boundary_sig: builder.nodes[..boundary_count]
            .iter()
            .map(node_signature)
            .collect(),
        boundary_edges: boundary_edges.clone(),
        interior: builder.nodes[boundary_count..].to_vec(),
        triangles: triangles.clone(),
    });
    Ok((
        FaceMeshResult {
            nodes: builder.nodes,
            triangles,
            boundary_nodes: boundary_count,
            boundary_edges,
            transposed,
        },
        built,
    ))
}

/// Inserts every boundary loop into a fresh CDT builder and returns the
/// builder, its constraint pairs, the boundary chord pairs, and the number
/// of boundary nodes. The chord pairs are the local node pairs of fixed
/// constraint edges: an interior chord between two boundary nodes is not
/// one of them, which the shared-chord repair needs to tell apart.
type BoundaryStage = (CdtBuilder, Vec<(u32, u32)>, Vec<(u32, u32)>, usize);

fn build_boundary_cdt(
    face: FaceId,
    boundaries: &[Vec<FaceNode>],
    eval: &SurfaceEval<'_>,
    params: &TessellationParams,
) -> Result<BoundaryStage, TessError> {
    let (lo, hi) = boundaries.iter().map(|b| uv_bbox(b)).fold(
        (
            Vec2::new(f64::INFINITY, f64::INFINITY),
            Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
        ),
        |(alo, ahi), (blo, bhi)| {
            (
                Vec2::new(alo.x.min(blo.x), alo.y.min(blo.y)),
                Vec2::new(ahi.x.max(bhi.x), ahi.y.max(bhi.y)),
            )
        },
    );
    if !(lo.x.is_finite() && hi.x.is_finite() && lo.y.is_finite() && hi.y.is_finite()) {
        return Err(TessError::Triangulation);
    }
    let span_u = (hi.x - lo.x).max(1e-9);
    let span_v = (hi.y - lo.y).max(1e-9);
    let scale = metric_scale(eval, boundaries, span_u, span_v)
        .component_mul(&along_rulings(eval, span_u, span_v, params));
    let scaled_lo = Vec2::new(lo.x * scale.x, lo.y * scale.y);
    let scaled_hi = Vec2::new(hi.x * scale.x, hi.y * scale.y);
    let mut builder = CdtBuilder::new(scaled_lo, scaled_hi, scale);
    builder.cdt = builder.cdt.measured(measure(eval, lo, hi, scale, params));
    let mut constraints: Vec<(u32, u32)> = Vec::new();
    for boundary in boundaries {
        let cdt_ids = builder.insert_boundary(boundary).inspect_err(|_| {
            face_debug(
                face,
                &format!(
                    "insert_boundary failed: nodes={} last=({:.6},{:.6})",
                    boundary.len(),
                    boundary.last().map(|n| n.uv.x).unwrap_or(0.0),
                    boundary.last().map(|n| n.uv.y).unwrap_or(0.0)
                ),
            );
        })?;
        if cdt_ids.len() < 2 {
            continue;
        }
        for i in 0..cdt_ids.len() {
            let a = cdt_ids[i];
            let b = cdt_ids[(i + 1) % cdt_ids.len()];
            if a != b {
                constraints.push((a, b));
            }
        }
    }
    let mut boundary_edges: Vec<(u32, u32)> = Vec::new();
    for &(a, b) in &constraints {
        if let (Some(la), Some(lb)) = (
            builder.local_of_cdt.get(a as usize).and_then(|x| *x),
            builder.local_of_cdt.get(b as usize).and_then(|x| *x),
        ) {
            boundary_edges.push(if la < lb { (la, lb) } else { (lb, la) });
        }
    }
    let boundary_count = builder.nodes.len();
    Ok((builder, constraints, boundary_edges, boundary_count))
}

/// Builds `face`'s mesh by moving `source`'s mesh of `source_face` with
/// `transform`, when the target boundary corresponds node for node to the
/// transformed source boundary; `None` asks the caller to mesh the face
/// normally.
#[allow(clippy::too_many_arguments)]
pub(crate) fn moved_face_attempt(
    body: &Body,
    face: FaceId,
    edge_samples: &[EdgeSamples],
    base_points: &[Point3<f64>],
    params: &TessellationParams,
    uv_cache: &mut UvCache,
    source_face: FaceId,
    source: &FaceMeshResult,
    transform: &Rigid3,
    cancel: &CancelToken,
) -> Result<Option<FaceAttempt>, TessError> {
    cancel.check()?;
    let (Ok(geometry), Ok(source_geometry)) = (body.face(face), body.face(source_face)) else {
        return Ok(None);
    };
    let mut points = FacePoints::new(base_points);
    let region = match build_face_domain(
        body,
        face,
        edge_samples,
        &mut points,
        params,
        uv_cache,
        cancel,
    ) {
        Ok(region) => region,
        Err(TessError::Canceled) => return Err(TessError::Canceled),
        Err(_) => return Ok(None),
    };
    let transposed = region.transposed;
    let eval = if transposed {
        SurfaceEval::new_transposed(&geometry.surface)
    } else {
        SurfaceEval::new(&geometry.surface)
    };
    let boundaries = region.loops;
    let (builder, _constraints, boundary_edges, boundary_count) =
        match build_boundary_cdt(face, &boundaries, &eval, params) {
            Ok(stage) => stage,
            Err(TessError::Canceled) => return Err(TessError::Canceled),
            Err(_) => return Ok(None),
        };
    if boundary_count != source.boundary_nodes
        || source.boundary_nodes > source.nodes.len()
        || boundary_edges != source.boundary_edges
    {
        return Ok(None);
    }
    let source_boundary = &source.nodes[..source.boundary_nodes];
    let mut scale = 0.0f64;
    for node in &builder.nodes[..boundary_count] {
        scale = scale.max(node.pos.coords.norm());
    }
    for node in source_boundary {
        scale = scale.max(transform.apply_point(node.pos).coords.norm());
    }
    let tol = 50.0 * geometry.tolerance.max(1e-7) + 1e-7 * scale;
    for (target, source_node) in builder.nodes[..boundary_count].iter().zip(source_boundary) {
        if (target.pos - transform.apply_point(source_node.pos)).norm() > tol {
            return Ok(None);
        }
    }
    let source_eval = if source.transposed {
        SurfaceEval::new_transposed(&source_geometry.surface)
    } else {
        SurfaceEval::new(&source_geometry.surface)
    };
    let flip = geometry.sense != source_geometry.sense;
    let mut nodes = builder.nodes;
    for node in &source.nodes[source.boundary_nodes..] {
        let pos = transform.apply_point(node.pos);
        let param_normal = match node.normal {
            Some(normal) => normal,
            None => match source_eval.normal(node.uv.x, node.uv.y) {
                Ok(normal) => normal,
                Err(_) => return Ok(None),
            },
        };
        let mut normal = transform.apply_vector(param_normal);
        if flip {
            normal = -normal;
        }
        let gid = points.add(pos);
        nodes.push(FaceNode {
            uv: Vector2::zeros(),
            gid,
            pos,
            source: None,
            normal: Some(normal),
        });
    }
    #[cfg(test)]
    MOVED_FACE_REUSES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    Ok(Some(FaceAttempt {
        outcome: Ok(FaceMeshResult {
            nodes,
            triangles: source.triangles.clone(),
            boundary_nodes: boundary_count,
            boundary_edges,
            transposed,
        }),
        local_points: points.into_local(),
    }))
}

/// Drops every pair of triangles on the same three points facing opposite
/// ways. Beside a pole, whose copies along the parameter plane are one
/// point, a point can be joined to the pole on both sides of one chord: the
/// two triangles cover nothing and each of their edges would be used twice
/// too often. Turning each triangle to start at its least point makes a
/// folded pair read `a, b, c` and `a, c, b`, so a stack of open triangles
/// finds the partner.
fn unfold_folded(triangles: Vec<[u32; 3]>) -> Vec<[u32; 3]> {
    let turned = |g: [u32; 3]| {
        let k = (0..3).min_by_key(|&k| g[k]).unwrap_or(0);
        [g[k], g[(k + 1) % 3], g[(k + 2) % 3]]
    };
    let mut points: Vec<[u32; 3]> = triangles.clone();
    points.iter_mut().for_each(|g| g.sort_unstable());
    points.sort_unstable();
    if points.windows(2).all(|pair| pair[0] != pair[1]) {
        return triangles;
    }
    let mut open: BTreeMap<[u32; 3], Vec<usize>> = BTreeMap::new();
    let mut folded = vec![false; triangles.len()];
    for (i, &g) in triangles.iter().enumerate() {
        let [a, b, c] = turned(g);
        if let Some(j) = open.get_mut(&[a, c, b]).and_then(Vec::pop) {
            folded[i] = true;
            folded[j] = true;
        } else {
            open.entry([a, b, c]).or_default().push(i);
        }
    }
    triangles
        .into_iter()
        .zip(folded)
        .filter_map(|(g, f)| (!f).then_some(g))
        .collect()
}

fn find_first_crossing(nodes: &[FaceNode]) -> Option<(usize, usize, Vec2)> {
    let n = nodes.len();
    if n < 4 {
        return None;
    }
    for i in 0..n {
        let a = nodes[i].uv;
        let b = nodes[(i + 1) % n].uv;
        let (a_lo_x, a_hi_x) = (a.x.min(b.x), a.x.max(b.x));
        let (a_lo_y, a_hi_y) = (a.y.min(b.y), a.y.max(b.y));
        for j in (i + 1)..n {
            if j == i || (j + 1) % n == i || j == (i + 1) % n {
                continue;
            }
            let c = nodes[j].uv;
            let d = nodes[(j + 1) % n].uv;
            if c.x.max(d.x) < a_lo_x
                || c.x.min(d.x) > a_hi_x
                || c.y.max(d.y) < a_lo_y
                || c.y.min(d.y) > a_hi_y
            {
                continue;
            }
            if segments_cross(a, b, c, d) {
                let uv = segment_intersection(a, b, c, d).map_or((a + b) * 0.5, |(_, _, p)| p);
                debug_line(&format!(
                    "final cross: seg{i} ({:.6},{:.6})->({:.6},{:.6}) seg{j} ({:.6},{:.6})->({:.6},{:.6})",
                    a.x, a.y, b.x, b.y, c.x, c.y, d.x, d.y
                ));
                return Some((i, j, uv));
            }
        }
    }
    None
}

pub(crate) enum UncrossOutcome {
    Clean(Vec<FaceNode>),
    Split(Vec<FaceNode>, Vec<FaceNode>),
}

fn segment_intersection(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> Option<(f64, f64, Vec2)> {
    let r = b - a;
    let s = d - c;
    let denom = r.x * s.y - r.y * s.x;
    if denom.abs() <= 1e-18 {
        return None;
    }
    let ca = c - a;
    let t = (ca.x * s.y - ca.y * s.x) / denom;
    let u = (ca.x * r.y - ca.y * r.x) / denom;
    if t > 0.0 && t < 1.0 && u > 0.0 && u < 1.0 {
        Some((t, u, a + r * t))
    } else {
        None
    }
}

fn split_crossed_loop(
    nodes: &[FaceNode],
    i: usize,
    j: usize,
    uv: Vec2,
    eval: &SurfaceEval<'_>,
    pool: &mut FacePoints<'_>,
) -> Result<(Vec<FaceNode>, Vec<FaceNode>), TessError> {
    let n = nodes.len();
    let pos = eval.point(uv.x, uv.y)?;
    let x = FaceNode {
        uv,
        gid: pool.add(pos),
        pos,
        source: None,
        normal: None,
    };
    let mut first = vec![x.clone()];
    let mut k = (i + 1) % n;
    loop {
        first.push(nodes[k].clone());
        if k == j {
            break;
        }
        k = (k + 1) % n;
        if first.len() > n + 2 {
            return Err(TessError::Triangulation);
        }
    }
    let mut second = vec![x];
    let mut k = (j + 1) % n;
    loop {
        second.push(nodes[k].clone());
        if k == i {
            break;
        }
        k = (k + 1) % n;
        if second.len() > n + 2 {
            return Err(TessError::Triangulation);
        }
    }
    Ok((first, second))
}

/// Splits curved boundary chords that cross another chord of the same loop
/// in parameter space. Two branches of the curve can come closer than the
/// deflection-limited chord sag; the chords then cross although the curve
/// does not. If subdivision cannot separate the chords (a real self-touch
/// or self-crossing of the boundary curve), the loop is split into the two
/// simple loops at the crossing point.
pub(crate) fn uncross_loop(
    body: &Body,
    eval: &SurfaceEval<'_>,
    nodes: &mut Vec<FaceNode>,
    pool: &mut FacePoints<'_>,
    cancel: &CancelToken,
) -> Result<UncrossOutcome, TessError> {
    let max_rounds = 8usize;
    let max_nodes = nodes.len() + 4000;
    let (u_period, v_period) = eval.periods();
    for _round in 0..max_rounds {
        cancel.check()?;
        let n = nodes.len();
        if n < 4 {
            return Ok(UncrossOutcome::Clean(std::mem::take(nodes)));
        }
        let mut split = vec![false; n];
        let mut any_cross = false;
        for i in 0..n {
            if i.is_multiple_of(64) {
                cancel.check()?;
            }
            let a = nodes[i].uv;
            let b = nodes[(i + 1) % n].uv;
            let (a_lo_x, a_hi_x) = (a.x.min(b.x), a.x.max(b.x));
            let (a_lo_y, a_hi_y) = (a.y.min(b.y), a.y.max(b.y));
            for j in (i + 1)..n {
                if j == i || (j + 1) % n == i || j == (i + 1) % n {
                    continue;
                }
                let c = nodes[j].uv;
                let d = nodes[(j + 1) % n].uv;
                if c.x.max(d.x) < a_lo_x
                    || c.x.min(d.x) > a_hi_x
                    || c.y.max(d.y) < a_lo_y
                    || c.y.min(d.y) > a_hi_y
                {
                    continue;
                }
                if segments_cross(a, b, c, d) {
                    debug_line(&format!(
                        "round cross: seg{i} ({:.6},{:.6})->({:.6},{:.6}) seg{j} ({:.6},{:.6})->({:.6},{:.6})",
                        a.x, a.y, b.x, b.y, c.x, c.y, d.x, d.y
                    ));
                    any_cross = true;
                    split[i] = true;
                    split[j] = true;
                }
            }
        }
        if !any_cross {
            return Ok(UncrossOutcome::Clean(std::mem::take(nodes)));
        }
        let mut changed = false;
        let mut out = Vec::with_capacity(n + n / 4);
        for i in 0..n {
            if i.is_multiple_of(64) {
                cancel.check()?;
            }
            let node = nodes[i].clone();
            out.push(node.clone());
            if !split[i] {
                continue;
            }
            let next = &nodes[(i + 1) % n];
            if let (Some((e0, t0)), Some((e1, t1))) = (node.source, next.source) {
                if e0 == e1 && (t0 - t1).abs() > 1e-14 {
                    let tm = 0.5 * (t0 + t1);
                    let geometry = body.edge(EdgeId(e0)).map_err(|_| TessError::Missing)?;
                    // Halving cannot part a chord already within the edge
                    // tolerance; stop there instead of chasing a self-touch.
                    let within = geometry.tolerance.max(1e-7);
                    if (node.pos - next.pos).norm() <= within {
                        continue;
                    }
                    let pos = geometry
                        .curve
                        .point(tm)
                        .map_err(|_| TessError::Evaluation)?;
                    let mid = (node.uv + next.uv) * 0.5;
                    let raw = eval.project(pos, Some((mid.x, mid.y)))?;
                    let uv = Vector2::new(
                        unwrap_periodic(raw.0, mid.x, u_period),
                        unwrap_periodic(raw.1, mid.y, v_period),
                    );
                    if out.len() >= max_nodes {
                        break;
                    }
                    let gid = pool.add(pos);
                    out.push(FaceNode {
                        uv,
                        gid,
                        pos,
                        source: Some((e0, tm)),
                        normal: None,
                    });
                    changed = true;
                }
            }
        }
        if !changed {
            break;
        }
        *nodes = out;
    }
    if let Some((i, j, uv)) = find_first_crossing(nodes) {
        let (a, b) = split_crossed_loop(nodes, i, j, uv, eval, pool)?;
        return Ok(UncrossOutcome::Split(a, b));
    }
    Ok(UncrossOutcome::Clean(std::mem::take(nodes)))
}

/// How much further to draw a cylinder's plane together along its rulings,
/// on a face that well-shaped triangles would take very many points to cover:
/// the surface is straight that way, so triangles may be as long as they like.
fn along_rulings(
    eval: &SurfaceEval<'_>,
    span_u: f64,
    span_v: f64,
    params: &TessellationParams,
) -> Vec2 {
    /// Points of a face whose triangles keep their shape.
    const MANY: f64 = 2.0e5;
    let Some(radius) = eval.cylinder_radius() else {
        return Vec2::new(1.0, 1.0);
    };
    let (around, tall) = if eval.is_transposed() {
        (span_v, span_u)
    } else {
        (span_u, span_v)
    };
    let step = (8.0 * radius * params.linear_deflection).sqrt();
    let points = around * radius / step * (tall / step);
    let squeeze = (MANY / points).min(1.0);
    if eval.is_transposed() {
        Vec2::new(squeeze, 1.0)
    } else {
        Vec2::new(1.0, squeeze)
    }
}

/// How to measure the plane of a ball or cone that takes very many points: one
/// scale for all of it would crowd the points wherever the parameters run
/// together.
fn measure(
    eval: &SurfaceEval<'_>,
    lo: Vec2,
    hi: Vec2,
    scale: Vec2,
    params: &TessellationParams,
) -> Option<Measure> {
    /// Points of a face worth the trouble.
    const MANY: f64 = 2.0e4;
    /// What is left of the longest side a triangle on a ball may have, as its
    /// sides do not all come out even.
    const SHORT: f64 = 0.85;
    /// Points of a cone, whose triangles may be long along its rulings.
    const ENOUGH: f64 = 2.0e5;
    if eval.is_transposed() {
        return None;
    }
    let (span, deflection) = (hi - lo, params.linear_deflection);
    if let Some(radius) = eval.ball_radius() {
        let points = span.x * span.y * radius / (8.0 * deflection);
        let step = SHORT * (6.0 * radius * deflection).sqrt();
        return (points > MANY).then(|| Measure::Ball {
            round: radius / (step * scale.x),
            up: radius / (step * scale.y),
            turn: 1.0 / scale.y,
        });
    }
    let half = eval.cone_half_angle()?;
    // The radius is even along the rulings; across them the cone is curved by
    // less than a circle of it.
    let cosine = deterministic::cos(half).abs();
    let at = |v: f64| {
        let (a, b) = (
            eval.point(lo.x, v).ok()?,
            eval.point(lo.x + 1.0e-3, v).ok()?,
        );
        Some(distance3(a, b) / 1.0e-3)
    };
    let (low, high) = (at(lo.y)?, at(hi.y)?);
    let tall = distance3(eval.point(lo.x, lo.y).ok()?, eval.point(lo.x, hi.y).ok()?);
    // Turns a step round takes, squared, by the radius.
    let share = cosine / (8.0 * deflection);
    let mean = 0.5 * (low + high);
    let step = (mean / share).sqrt();
    let points = span.x * (mean * share).sqrt() * (tall / step);
    if !points.is_finite() || points <= MANY {
        return None;
    }
    let long = (step * (points / ENOUGH).max(1.0)).min(tall);
    let rate = (high - low) / span.y;
    let round = share / scale.x.powi(2);
    Some(Measure::Cone {
        at: round * (low - rate * lo.y),
        rate: round * rate / scale.y,
        along: tall / (span.y * long * scale.y),
    })
}

fn metric_scale(
    eval: &SurfaceEval<'_>,
    boundaries: &[Vec<FaceNode>],
    span_u: f64,
    span_v: f64,
) -> Vec2 {
    let all: Vec<Vec2> = boundaries
        .iter()
        .flat_map(|b| b.iter().map(|n| n.uv))
        .collect();
    if all.is_empty() {
        return Vec2::new(1.0, 1.0);
    }
    let stride = (all.len() / 96).max(1);
    let du = 1e-6 * span_u.max(1.0);
    let dv = 1e-6 * span_v.max(1.0);
    let mut su_sum = 0.0;
    let mut sv_sum = 0.0;
    let mut count = 0usize;
    for uv in all.iter().step_by(stride) {
        let pu1 = eval.point(uv.x + du, uv.y);
        let pu0 = eval.point(uv.x - du, uv.y);
        let lu = match (pu1, pu0) {
            (Ok(a), Ok(b)) => distance3(a, b) / (2.0 * du),
            _ => 0.0,
        };
        let pv1 = eval.point(uv.x, uv.y + dv);
        let pv0 = eval.point(uv.x, uv.y - dv);
        let lv = match (pv1, pv0) {
            (Ok(a), Ok(b)) => distance3(a, b) / (2.0 * dv),
            _ => 0.0,
        };
        if lu.is_finite() && lv.is_finite() && lu > 1e-12 && lv > 1e-12 {
            su_sum += lu;
            sv_sum += lv;
            count += 1;
        }
    }
    if count == 0 {
        return Vec2::new(1.0, 1.0);
    }
    let su = su_sum / count as f64;
    let sv = sv_sum / count as f64;
    let max = su.max(sv).max(1e-12);
    Vec2::new(su / max, sv / max)
}

fn point_in_polygon(p: Vec2, nodes: &[FaceNode]) -> bool {
    let n = nodes.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    for i in 0..n {
        let a = nodes[i].uv;
        let b = nodes[(i + 1) % n].uv;
        if (a.y > p.y) != (b.y > p.y) {
            let x = a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x);
            if p.x < x {
                inside = !inside;
            }
        }
    }
    inside
}

fn loop_contained_in(candidate: &[FaceNode], other: &[FaceNode]) -> bool {
    if candidate.is_empty() || other.len() < 3 {
        return false;
    }
    let p = candidate[0].uv;
    let m = (candidate.len() / 2).max(1);
    let q = candidate[m.min(candidate.len() - 1)].uv;
    point_in_polygon(p, other) || point_in_polygon(q, other)
}

fn orient_regular_loops(loops: &mut [Vec<FaceNode>]) {
    let depths: Vec<usize> = (0..loops.len())
        .map(|i| {
            (0..loops.len())
                .filter(|&j| j != i && loop_contained_in(&loops[i], &loops[j]))
                .count()
        })
        .collect();
    for (i, nodes) in loops.iter_mut().enumerate() {
        let area = polygon_signed_area(nodes);
        let want_positive = depths[i].is_multiple_of(2);
        if (area > 0.0) != want_positive {
            nodes.reverse();
        }
    }
}

fn sample_uv_segment(
    eval: &SurfaceEval<'_>,
    start: Vec2,
    end: Vec2,
    params: &TessellationParams,
) -> Result<Vec<Vec2>, TessError> {
    let mut out = vec![start];
    let p0 = eval.point(start.x, start.y)?;
    let p1 = eval.point(end.x, end.y)?;
    sample_uv_subdivide(eval, start, end, p0, p1, params, 0, &mut out)?;
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn sample_uv_subdivide(
    eval: &SurfaceEval<'_>,
    a: Vec2,
    b: Vec2,
    pa: Point3<f64>,
    pb: Point3<f64>,
    params: &TessellationParams,
    depth: usize,
    out: &mut Vec<Vec2>,
) -> Result<(), TessError> {
    let mut deviation = 0.0f64;
    for &s in &[0.25, 0.5, 0.75] {
        let uv = a + (b - a) * s;
        let p = eval.point(uv.x, uv.y)?;
        deviation = deviation.max(point_segment_distance(p, pa, pb));
    }
    let chord = distance3(pa, pb);
    let flat = deviation <= params.linear_deflection;
    let tiny = chord <= params.linear_deflection * 1e-12;
    if flat || tiny || depth >= 24 {
        if (b - a).norm() > 1e-14 {
            out.push(b);
        }
        return Ok(());
    }
    let mid = (a + b) * 0.5;
    let pm = eval.point(mid.x, mid.y)?;
    sample_uv_subdivide(eval, a, mid, pa, pm, params, depth + 1, out)?;
    sample_uv_subdivide(eval, mid, b, pm, pb, params, depth + 1, out)?;
    Ok(())
}

/// Samples one closed rectangle ring in uv: shared corners kept once, the
/// repeated closing sample dropped, a numerically-duplicated closing corner
/// snapped onto the first node.
fn sample_rect_boundary(
    eval: &SurfaceEval<'_>,
    corners: [Vec2; 4],
    pool: &mut FacePoints<'_>,
    params: &TessellationParams,
) -> Result<Vec<FaceNode>, TessError> {
    let mut nodes: Vec<FaceNode> = Vec::new();
    for i in 0..4 {
        let start = corners[i];
        let end = corners[(i + 1) % 4];
        let sampled = sample_uv_segment(eval, start, end, params)?;
        let count = sampled.len();
        for (k, uv) in sampled.into_iter().enumerate() {
            if i > 0 && k == 0 {
                continue;
            }
            if i == 3 && k == count - 1 {
                continue;
            }
            let pos = eval.point(uv.x, uv.y)?;
            let gid = if !nodes.is_empty() && uv_close(uv, corners[0]) {
                nodes[0].gid
            } else {
                pool.add(pos)
            };
            nodes.push(FaceNode {
                uv,
                gid,
                pos,
                source: None,
                normal: None,
            });
        }
    }
    Ok(nodes)
}

fn polygon_signed_area(nodes: &[FaceNode]) -> f64 {
    let n = nodes.len();
    if n < 3 {
        return 0.0;
    }
    let mut twice = 0.0;
    for i in 0..n {
        let a = nodes[i].uv;
        let b = nodes[(i + 1) % n].uv;
        twice += a.x * b.y - b.x * a.y;
    }
    twice * 0.5
}

fn normalize_loop_path(loop_: &WindingLoop) -> Vec<FaceNode> {
    let mut path = loop_.nodes.clone();
    if loop_.winding < 0 {
        path.reverse();
    }
    path
}

/// Samples one seam run in uv with its two end samples bound to the
/// boundary nodes it connects.
#[allow(clippy::type_complexity)]
fn seam_nodes(
    eval: &SurfaceEval<'_>,
    start: Vec2,
    end: Vec2,
    first: (u32, Point3<f64>),
    last: (u32, Point3<f64>),
    pool: &mut FacePoints<'_>,
    params: &TessellationParams,
) -> Result<(Vec<Vec2>, Vec<u32>, Vec<Point3<f64>>), TessError> {
    let uvs = sample_uv_segment(eval, start, end, params)?;
    let mut gids = Vec::with_capacity(uvs.len());
    let mut pos = Vec::with_capacity(uvs.len());
    for (i, uv) in uvs.iter().enumerate() {
        if i == 0 {
            gids.push(first.0);
            pos.push(first.1);
        } else if i == uvs.len() - 1 {
            gids.push(last.0);
            pos.push(last.1);
        } else {
            let p = eval.point(uv.x, uv.y)?;
            gids.push(pool.add(p));
            pos.push(p);
        }
    }
    Ok((uvs, gids, pos))
}

fn cap_pole_v(
    surface: &Surface,
    eval: &SurfaceEval<'_>,
    boundary_v: f64,
    side_in: f64,
    explicit_pole: Option<(u32, Point3<f64>)>,
) -> Result<(f64, Point3<f64>), TessError> {
    if let Some((_, pos)) = explicit_pole {
        let (_, v) = eval.project(pos, None)?;
        return Ok((v, pos));
    }
    let (u0, u1, v0, v1) = eval.bounds();
    match surface {
        Surface::Sphere(_) => {
            let v = if side_in > 0.0 { v1 } else { v0 };
            let pos = eval.point(0.0, v)?;
            Ok((v, pos))
        }
        Surface::Cone(_) => {
            if (boundary_v > 0.0 && side_in < 0.0) || (boundary_v < 0.0 && side_in > 0.0) {
                let pos = eval.point(0.0, 0.0)?;
                Ok((0.0, pos))
            } else {
                Err(TessError::UnsupportedSurface)
            }
        }
        Surface::Revolution(rev) => {
            let (b0, b1) = rev.basis.domain();
            let candidates = if side_in > 0.0 { [b1, b0] } else { [b0, b1] };
            for v in candidates {
                let p = eval.point(0.0, v)?;
                if v == v0 || v == v1 || (v - b0).abs() < 1e-12 || (v - b1).abs() < 1e-12 {
                    return Ok((v, p));
                }
            }
            Err(TessError::UnsupportedSurface)
        }
        Surface::Spline(s) => {
            let ((_, _), (sv0, sv1)) = s.domain();
            let v_bounds = [sv0, sv1];
            let mut singular = [false; 2];
            for (idx, &v) in v_bounds.iter().enumerate() {
                let mut p0 = None;
                let mut all_same = true;
                for k in 0..8 {
                    let u = u0 + (u1 - u0) * k as f64 / 8.0;
                    let p = match eval.point(u, v) {
                        Ok(p) => p,
                        Err(_) => {
                            all_same = false;
                            break;
                        }
                    };
                    match p0 {
                        None => p0 = Some(p),
                        Some(first) => {
                            if distance3(first, p) > 1e-7 * (1.0 + first.coords.norm()) {
                                all_same = false;
                                break;
                            }
                        }
                    }
                }
                singular[idx] = all_same && p0.is_some();
            }
            let order = if side_in > 0.0 { [1usize, 0] } else { [0, 1] };
            for idx in order {
                if singular[idx] {
                    let v = v_bounds[idx];
                    let pos = eval.point(0.0, v)?;
                    return Ok((v, pos));
                }
            }
            // An explicit degenerate row may not be the only cap form; fall back to the
            // natural bound in the region's direction.
            let v = if side_in > 0.0 { v1 } else { v0 };
            let pos = eval.point(0.0, v)?;
            Ok((v, pos))
        }
        _ => Err(TessError::UnsupportedSurface),
    }
}

/// Pole-row points between consecutive nodes of a closed loop that both
/// sit on the same pole at one parameter row, the closing pair included:
/// each such row is split into equal steps that share the pole's vertex.
fn with_pole_rows(nodes: &[FaceNode], eval: &SurfaceEval<'_>) -> Vec<FaceNode> {
    const ROW_STEPS: usize = 16;
    let count = nodes.len();
    let mut out = Vec::with_capacity(count + 2 * ROW_STEPS);
    for (index, a) in nodes.iter().enumerate() {
        out.push(a.clone());
        let Some(b) = nodes.get((index + 1) % count) else {
            continue;
        };
        let row = a.gid == b.gid
            && eval.at_angular_pole(a.pos)
            && (b.uv.y - a.uv.y).abs() <= 1e-12 * (1.0 + a.uv.y.abs())
            && (b.uv.x - a.uv.x).abs() > 1e-9;
        if !row {
            continue;
        }
        for step in 1..ROW_STEPS {
            let t = step as f64 / ROW_STEPS as f64;
            out.push(FaceNode {
                uv: a.uv + (b.uv - a.uv) * t,
                gid: a.gid,
                pos: a.pos,
                source: None,
                normal: None,
            });
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn build_cap_boundary(
    loop_: &WindingLoop,
    poles: &[(u32, Point3<f64>)],
    surface: &Surface,
    eval: &SurfaceEval<'_>,
    face_sense: bool,
    pool: &mut FacePoints<'_>,
    params: &TessellationParams,
) -> Result<Vec<FaceNode>, TessError> {
    if poles.len() > 1 {
        return Err(TessError::UnsupportedSurface);
    }
    let explicit = poles.first().copied();
    let path = normalize_loop_path(loop_);
    if path.len() < 2 {
        return Err(TessError::Triangulation);
    }
    let u_start = path[0].uv.x;
    let u_end = path[path.len() - 1].uv.x;
    let v_boundary = path[0].uv.y;
    let orientation = if face_sense { 1.0 } else { -1.0 };
    let side_in = orientation * (loop_.winding.signum() as f64);
    let (v_pole, pole_pos) = cap_pole_v(surface, eval, v_boundary, side_in, explicit)?;
    let pole_gid = match explicit {
        Some((gid, _)) => gid,
        None => pool.add(pole_pos),
    };
    let seam_start = Vector2::new(u_start, v_boundary);
    let seam_end = Vector2::new(u_start, v_pole);
    let (seam_uvs, seam_gids, seam_pos) = seam_nodes(
        eval,
        seam_start,
        seam_end,
        (path[0].gid, path[0].pos),
        (pole_gid, pole_pos),
        pool,
        params,
    )?;
    let mut out = path;
    let period_u = u_end - u_start;
    for i in 1..seam_uvs.len() {
        let uv = Vector2::new(seam_uvs[i].x + period_u, seam_uvs[i].y);
        out.push(FaceNode {
            uv,
            gid: seam_gids[i],
            pos: seam_pos[i],
            source: None,
            normal: None,
        });
    }
    // Top edge between the two parameter-plane copies of the pole.
    out.push(FaceNode {
        uv: Vector2::new(u_start, v_pole),
        gid: pole_gid,
        pos: pole_pos,
        source: None,
        normal: None,
    });
    for i in (1..seam_uvs.len() - 1).rev() {
        out.push(FaceNode {
            uv: seam_uvs[i],
            gid: seam_gids[i],
            pos: seam_pos[i],
            source: None,
            normal: None,
        });
    }
    if polygon_signed_area(&out) < 0.0 {
        out.reverse();
    }
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn build_band_boundary(
    loops: &[WindingLoop],
    eval: &SurfaceEval<'_>,
    face_sense: bool,
    pool: &mut FacePoints<'_>,
    params: &TessellationParams,
) -> Result<Vec<FaceNode>, TessError> {
    let (u_period, v_period) = eval.periods();
    let pu = u_period.ok_or(TessError::UnsupportedSurface)?;
    let orientation = if face_sense { 1.0 } else { -1.0 };
    let mut sided: Vec<(f64, Vec<FaceNode>, f64)> = Vec::new();
    for lp in loops {
        let side = orientation * (lp.winding.signum() as f64);
        let path = normalize_loop_path(lp);
        let avg_v = path.iter().map(|n| n.uv.y).sum::<f64>() / path.len() as f64;
        sided.push((side, path, avg_v));
    }
    let (li, ui) = if v_period.is_some() {
        let lower_idx = sided.iter().position(|x| x.0 > 0.0);
        let upper_idx = sided.iter().position(|x| x.0 < 0.0);
        match (lower_idx, upper_idx) {
            (Some(l), Some(u)) if l != u => (l, u),
            // Same-sign rings carry no winding-sign pairing: the transposed
            // view's second axis may still be periodic while the rings sit at
            // different heights, so fall back to the height comparison.
            _ if sided.len() == 2 && sided[0].2 <= sided[1].2 => (0, 1),
            _ if sided.len() == 2 => (1, 0),
            _ => return Err(TessError::Triangulation),
        }
    } else if sided.len() == 2 && sided[0].2 <= sided[1].2 {
        (0, 1)
    } else {
        (1, 0)
    };
    let lower_path = sided[li].1.clone();
    let mut upper_path = sided[ui].1.clone();
    if lower_path.len() < 2 || upper_path.len() < 2 {
        return Err(TessError::Triangulation);
    }
    let v_low = sided[li].2;
    let v_up_raw = sided[ui].2;
    if let Some(pv) = v_period {
        let mut k = ((v_low - v_up_raw) / pv).ceil() as i64;
        if v_up_raw + k as f64 * pv <= v_low + 1e-12 {
            k += 1;
        }
        let shift = k as f64 * pv;
        for n in &mut upper_path {
            n.uv.y += shift;
        }
    } else if v_up_raw <= v_low {
        return Err(TessError::Triangulation);
    }
    // The seamed band: the two whole-period rings merge into one
    // continuous ring on a seam meridian — lower full turn, seam up, upper
    // full turn, seam down, winding sum zero. Both rings lift in walk order
    // (each u step rounds to its whole-period image, so a ring that steps
    // across v keeps its step wherever the seam falls); moving samples onto
    // window images one by one instead scrambles whatever ring feature sits
    // at the window edge and cuts the wall corner there. The seam runs on
    // the lower walk's own start meridian — a real boundary point — with the
    // upper ring anchored on it by rotation, or by cutting a new vertex
    // where it crosses the meridian.
    let lower = lift_chain(&lower_path, pu);
    let upper = {
        let lifted = lift_chain(&upper_path, pu);
        anchor_ring_at_seam(lifted, lower[0].uv.x, pu, eval, pool)?
    };
    let u_s = lower[0].uv.x;
    let seam_start = Vector2::new(u_s, lower[0].uv.y);
    let seam_end = Vector2::new(u_s, upper[0].uv.y);
    let (seam_uvs, seam_gids, seam_pos) = seam_nodes(
        eval,
        seam_start,
        seam_end,
        (lower[0].gid, lower[0].pos),
        (upper[0].gid, upper[0].pos),
        pool,
        params,
    )?;
    let mut out = Vec::new();
    // Lower ring, one full turn from the seam to its period image.
    out.extend(lower);
    // Right seam (the left seam shifted by one period in u). Its top corner
    // is the anchor's period image: the same physical point, so the corner
    // keeps its true position.
    for i in 1..seam_uvs.len() {
        let uv = Vector2::new(seam_uvs[i].x + pu, seam_uvs[i].y);
        let last = i + 1 == seam_uvs.len();
        let (gid, pos) = if last {
            (upper[0].gid, upper[0].pos)
        } else {
            (seam_gids[i], seam_pos[i])
        };
        out.push(FaceNode {
            uv,
            gid,
            pos,
            source: None,
            normal: None,
        });
    }
    // Upper ring walked back from its period image to the seam; the ring's
    // last sample sits before the anchor's period image, which the right
    // seam's top corner already placed.
    for node in upper.iter().rev() {
        out.push(node.clone());
    }
    // Left seam descending to the lower ring's start, which closes the ring.
    for i in (1..seam_uvs.len() - 1).rev() {
        out.push(FaceNode {
            uv: seam_uvs[i],
            gid: seam_gids[i],
            pos: seam_pos[i],
            source: None,
            normal: None,
        });
    }
    if polygon_signed_area(&out) < 0.0 {
        out.reverse();
    }
    Ok(out)
}

/// Lifts a walked winding loop into one continuous chain: consecutive
/// samples sit close on the surface, so each u step rounds to its true
/// whole-period image. The lifted chain rises exactly one period from its
/// first to its last sample.
fn lift_chain(path: &[FaceNode], pu: f64) -> Vec<FaceNode> {
    let mut out = Vec::with_capacity(path.len());
    let mut u = path[0].uv.x;
    out.push(path[0].clone());
    for node in &path[1..] {
        let raw = node.uv.x - u;
        u += raw - pu * (raw / pu).round();
        let mut lifted = node.clone();
        lifted.uv.x = u;
        out.push(lifted);
    }
    out
}

/// Lays every smaller loop in the largest loop's parameter-plane sheet:
/// whole-period shifts on both periodic axes move the loop's midpoint
/// inside the outer polygon, choosing the smallest such shift.
fn harmonize_loops(loops: &mut [Vec<FaceNode>], u_period: Option<f64>, v_period: Option<f64>) {
    if loops.len() < 2 || (u_period.is_none() && v_period.is_none()) {
        return;
    }
    let area = |nodes: &[FaceNode]| polygon_signed_area(nodes).abs();
    let Some(outer) = (0..loops.len())
        .filter(|&i| !loops[i].is_empty())
        .max_by(|&a, &b| area(&loops[a]).total_cmp(&area(&loops[b])))
    else {
        return;
    };
    let steps = |period: Option<f64>| -> Vec<f64> {
        match period {
            Some(p) if p > 0.0 && p.is_finite() => (-3..=3).map(|k| k as f64 * p).collect(),
            _ => vec![0.0],
        }
    };
    let u_steps = steps(u_period);
    let v_steps = steps(v_period);
    let outer_ring = loops[outer].clone();
    let outer_lo = uv_bbox(&outer_ring).0.x;
    let outer_hi = uv_bbox(&outer_ring).1.x;
    let u_fallback = u_period.filter(|&p| p > 0.0 && p.is_finite());
    for (index, nodes) in loops.iter_mut().enumerate() {
        if index == outer || nodes.is_empty() {
            continue;
        }
        let count = nodes.len() as f64;
        let mid = nodes.iter().fold(Vec2::zeros(), |sum, node| sum + node.uv) * (1.0 / count);
        if point_in_polygon(mid, &outer_ring) {
            continue;
        }
        let mut best: Option<Vec2> = None;
        for &du in &u_steps {
            for &dv in &v_steps {
                if du == 0.0 && dv == 0.0 {
                    continue;
                }
                let shift = Vec2::new(du, dv);
                if best.is_some_and(|b| shift.norm() >= b.norm()) {
                    continue;
                }
                if point_in_polygon(mid + shift, &outer_ring) {
                    best = Some(shift);
                }
            }
        }
        if let Some(shift) = best {
            for node in nodes.iter_mut() {
                node.uv += shift;
            }
        } else if let Some(period) = u_fallback {
            shift_loop_into_window(nodes, outer_lo, outer_hi, period);
        }
    }
}

/// Shifts a loop by whole periods so it sits wholly inside the window
/// `[u_lo, u_hi]`: the smallest placement whose left end clears the window's
/// left edge; the span is rounded up after the seam and a hole that crosses
/// it is refused. A loop that fits no placement — it wraps the seam
/// physically — falls back to the center-aligned shift; a seam clear of
/// holes is a recorded follow-up.
fn shift_loop_into_window(loop_nodes: &mut [FaceNode], u_lo: f64, u_hi: f64, period: f64) {
    let h_lo = loop_nodes
        .iter()
        .map(|n| n.uv.x)
        .fold(f64::INFINITY, f64::min);
    let h_hi = loop_nodes
        .iter()
        .map(|n| n.uv.x)
        .fold(f64::NEG_INFINITY, f64::max);
    let h_mid = (h_lo + h_hi) / 2.0;
    let base = ((u_lo - h_lo) / period).ceil() * period;
    let shift = if h_hi + base <= u_hi {
        base
    } else {
        ((u_lo - h_mid) / period).round() * period
    };
    for n in loop_nodes.iter_mut() {
        n.uv.x += shift;
    }
}

/// Rotates a lifted ring (one whole period, rising) to start on the seam
/// meridian `u_s`, so the merged band's seam corners sit on both rings. A
/// sample already on the meridian anchors the ring; otherwise a new vertex
/// is cut where the ring crosses the meridian. Either way the anchor ends up
/// at exactly `u_s`, one whole
/// period image of its true position.
///
/// Returns an open chain starting at the anchor and ending at the sample
/// just before the anchor's period image (a repeated closure point is kept
/// once), so the caller closes the merged band across the seam without
/// dropping any boundary sample.
fn anchor_ring_at_seam(
    ring: Vec<FaceNode>,
    u_s: f64,
    pu: f64,
    eval: &SurfaceEval<'_>,
    pool: &mut FacePoints<'_>,
) -> Result<Vec<FaceNode>, TessError> {
    let meridian_gap = |u: f64| {
        let q = (u - u_s) / pu;
        let frac = q - q.floor();
        frac.min(1.0 - frac) * pu
    };
    let nearest = |ring: &[FaceNode]| {
        (0..ring.len())
            .map(|i| (i, meridian_gap(ring[i].uv.x)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .ok_or(TessError::Triangulation)
    };
    let (_, gap) = nearest(&ring)?;
    // A sample within the walk's endpoint drift of the meridian anchors the
    // ring (the whole ring shifts onto it — uv only, the 3D points stay).
    // Cutting in that gray zone would plant a sliver next to an existing
    // sample; beyond it the meridian truly falls in a sample gap.
    let ring = if gap <= 1e-5 * (2.0 + 2.0 * pu) {
        ring
    } else {
        // The meridian's image inside the ring's one-period span falls
        // strictly between two samples (a sample on it would have anchored).
        // If it reaches past the closure's end sample within the walk's
        // endpoint drift, the closure sample anchors instead.
        let c0 = ring[0].uv.x;
        let q = (u_s - c0) / pu;
        let u_cut = c0 + (q - q.floor()) * pu;
        match (1..ring.len()).find(|&i| ring[i].uv.x > u_cut) {
            Some(span) => {
                let a = &ring[span - 1];
                let b = &ring[span];
                let t = (u_cut - a.uv.x) / (b.uv.x - a.uv.x);
                let v = a.uv.y + (b.uv.y - a.uv.y) * t;
                let pos = eval.point(u_cut, v)?;
                let mut cut = ring;
                cut.splice(
                    span..span,
                    [FaceNode {
                        uv: Vector2::new(u_cut, v),
                        gid: pool.add(pos),
                        pos,
                        source: None,
                        normal: None,
                    }],
                );
                cut
            }
            None => ring,
        }
    };
    let (k, _) = nearest(&ring)?;
    let mut doubled = Vec::with_capacity(2 * ring.len());
    doubled.extend(ring.iter().cloned());
    doubled.extend(ring.iter().map(|n| {
        let mut im = n.clone();
        im.uv.x += pu;
        im
    }));
    let mut out = doubled[k..k + ring.len()].to_vec();
    // The doubled chain repeats the walk's closure point: its end sample and
    // its shifted start sample are the same physical vertex (up to the walk's
    // endpoint drift). The rotated circuit crosses that joint whenever the
    // anchor is not the chain's own start, and the pair's leftover drift
    // becomes a sliver constraint, so keep the closure point once.
    let mut kept: Vec<FaceNode> = Vec::with_capacity(out.len());
    for node in out.drain(..) {
        if let Some(last) = kept.last() {
            let drift = (last.uv - node.uv).norm();
            if last.gid == node.gid && drift <= 1e-5 * (2.0 + last.uv.norm() + node.uv.norm()) {
                continue;
            }
        }
        kept.push(node);
    }
    // The ring's own closure point may straddle the slice: when the anchor is
    // the chain's first sample, the slice starts at the closure point and
    // ends at its period image. Keep it once; the anchor's period image is
    // placed by the merged band's right seam corner, not by the ring.
    if kept.len() > 1 {
        let first = kept[0].uv;
        let last = kept[kept.len() - 1].uv;
        let im = first + Vector2::new(pu, 0.0);
        let drift = (last - im).norm();
        if kept[0].gid == kept[kept.len() - 1].gid
            && drift <= 1e-5 * (2.0 + im.norm() + last.norm())
        {
            kept.pop();
        }
    }
    let shift = u_s - kept[0].uv.x;
    if shift != 0.0 {
        for n in &mut kept {
            n.uv.x += shift;
        }
    }
    Ok(kept)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    #[test]
    fn signed_area_of_a_square_is_positive() {
        let mk = |x: f64, y: f64| FaceNode {
            uv: Vector2::new(x, y),
            gid: 0,
            pos: Point3::new(x, y, 0.0),
            source: None,
            normal: None,
        };
        let square = vec![mk(0.0, 0.0), mk(1.0, 0.0), mk(1.0, 1.0), mk(0.0, 1.0)];
        assert!((polygon_signed_area(&square) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn nested_loops_sharing_a_point_orient_the_inner_loop_as_a_hole() {
        let mk = |x: f64, y: f64| FaceNode {
            uv: Vector2::new(x, y),
            gid: 0,
            pos: Point3::new(x, y, 0.0),
            source: None,
            normal: None,
        };
        let outer = vec![
            mk(0.0, 0.0),
            mk(5.0, 0.0),
            mk(10.0, 0.0),
            mk(10.0, 10.0),
            mk(0.0, 10.0),
        ];
        let hole = vec![mk(5.0, 0.0), mk(6.0, 2.0), mk(4.0, 2.0)];
        let mut loops = vec![outer, hole];
        orient_regular_loops(&mut loops);
        assert!(polygon_signed_area(&loops[0]) > 0.0);
        assert!(polygon_signed_area(&loops[1]) < 0.0);
    }

    #[test]
    fn rotated_circuit_drops_the_closure_duplicate() {
        // A rising ring whose closure point drifts past the uv_close
        // tolerance (real walks drift up to the classification bound): the
        // rotated circuit crosses the doubled chain's joint, and the leftover
        // drift must not survive as a sliver constraint.
        let tau = std::f64::consts::TAU;
        let cyl = ocad_geom::Cylinder::try_new(
            Point3::origin(),
            nalgebra::Vector3::z(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            1.0,
        )
        .unwrap();
        let surface = Surface::Cylinder(cyl);
        let eval = SurfaceEval::new(&surface);
        let mut pool = FacePoints::new(&[]);
        let drift = -8.0e-5;
        let mut ring = Vec::new();
        for i in 0..=16usize {
            let u = -tau + 2.0e-4 + tau * i as f64 / 16.0 + if i == 16 { drift } else { 0.0 };
            ring.push(FaceNode {
                uv: Vector2::new(u, 5.0),
                gid: if i == 0 || i == 16 { 7 } else { i as u32 },
                pos: Point3::new(u.cos(), u.sin(), 5.0),
                source: None,
                normal: None,
            });
        }
        let rotated = anchor_ring_at_seam(ring, 0.0, tau, &eval, &mut pool).unwrap();
        assert_eq!(rotated.len(), 16);
        assert!((rotated[0].uv.x - 0.0).abs() < 1e-12);
        for pair in rotated.windows(2) {
            assert!(
                pair[0].gid != pair[1].gid,
                "consecutive nodes share a vertex: {} and {}",
                pair[0].uv,
                pair[1].uv
            );
        }
        let tail = 15.0 * tau / 16.0;
        assert!((rotated[rotated.len() - 1].uv.x - tail).abs() < 1e-3);
    }

    #[test]
    fn folded_triangle_pairs_are_dropped_and_others_stay() {
        // A folded pair reads a, b, c and a, c, b after both are turned to
        // start at their least point, whatever rotation it arrived in.
        let kept = unfold_folded(vec![[0, 1, 2], [1, 0, 2], [3, 4, 5], [0, 1, 3]]);
        assert_eq!(kept, vec![[3, 4, 5], [0, 1, 3]]);
        // One triangle alone is not folded.
        assert_eq!(unfold_folded(vec![[4, 5, 6]]), vec![[4, 5, 6]]);
    }

    #[test]
    fn harmonized_hole_shifts_on_both_periodic_axes_into_the_outer_loop() {
        let mk = |x: f64, y: f64| FaceNode {
            uv: Vector2::new(x, y),
            gid: 0,
            pos: Point3::new(x, y, 0.0),
            source: None,
            normal: None,
        };
        let outer = vec![mk(0.0, 0.0), mk(10.0, 0.0), mk(10.0, 10.0), mk(0.0, 10.0)];
        let inside = vec![mk(2.0, 2.0), mk(4.0, 2.0), mk(3.0, 4.0)];
        let displaced = vec![mk(20.5, -7.5), mk(21.5, -7.5), mk(21.0, -6.5)];
        let mut loops = vec![outer, inside, displaced];
        harmonize_loops(&mut loops, Some(10.0), Some(10.0));
        assert_eq!(loops[1][0].uv, Vector2::new(2.0, 2.0));
        for (k, expected) in [
            Vector2::new(0.5, 2.5),
            Vector2::new(1.5, 2.5),
            Vector2::new(1.0, 3.5),
        ]
        .iter()
        .enumerate()
        {
            assert_eq!(loops[2][k].uv, *expected);
        }
    }

    #[test]
    fn repeated_same_vertex_images_snap_to_the_first_within_rounding() {
        let mk = |x: f64, y: f64, gid: u32| FaceNode {
            uv: Vector2::new(x, y),
            gid,
            pos: Point3::new(x, y, 0.0),
            source: None,
            normal: None,
        };
        let mut nodes = vec![
            mk(0.0, 0.0, 1),
            mk(2.0, 0.0, 2),
            mk(1e-10, 0.0, 1),
            mk(1.5, 0.0, 1),
        ];
        snap_repeated_uv(&mut nodes);
        assert_eq!(nodes[2].uv, nodes[0].uv);
        // A second visit far from the first keeps its own image.
        assert_eq!(nodes[3].uv, Vector2::new(1.5, 0.0));
        assert_eq!(nodes[1].uv, Vector2::new(2.0, 0.0));
    }
}
