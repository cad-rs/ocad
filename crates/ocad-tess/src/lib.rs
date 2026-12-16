//! Tessellation: rendering meshes and edge polylines from the B-rep.
//!
//! A tessellation is built from linear and angular deflection limits. Edges
//! are sampled once into polylines that every incident face shares; faces
//! triangulate their boundary samples and refine the interior in the
//! surface's parameter domain until every triangle lies within the limits
//! (docs/requirements.md 4.7, T-01..T-09; docs/tech-selection.md TS-23).
//! Prototype caching, LOD selection, batched/cancellable runs and chunked
//! flat buffers cover the assembly-facing side of the same contract;
//! `EdgeSampler` and `PreparedTessellation` expose independent edge/face work
//! items for caller-driven parallelism, and `silhouette_lines` extracts
//! view-dependent face outlines. Edge sampling also refines straight or
//! smooth chords against every incident curved face so boundary triangles
//! follow the surface.
//!
//! All trigonometry goes through `ocad_math::deterministic`, so identical
//! input and parameters produce byte-identical output on every target.
//!
//! See docs/requirements.md for the responsibilities of this crate.

mod batch;
mod buffers;
mod cache;
mod cancel;
mod cdt;
mod edge;
mod edge_sampler;
mod face;
mod face_cache;
mod lod;
mod mapping;
mod predicates;
mod prepared;
mod sag;
mod silhouette;
mod uncross;

use std::collections::BTreeMap;

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_topo::{EdgeId, FaceId, Sense, VertexId};

use crate::face::{EdgeSamples, UvCache};
use crate::mapping::SurfaceEval;
use crate::predicates::Vec2;

pub use batch::{TessellationBatch, TessellationRequest, TessellationResult};
pub use buffers::{
    ChunkFace, ChunkPolyline, ChunkedMesh, MeshChunk, chunk_mesh, tessellate_body_chunks,
    tessellate_body_chunks_cancellable,
};
pub use cache::{CacheStats, PrototypeId, TessellationCache};
pub use cancel::CancelToken;
pub use edge_sampler::EdgeSampler;
pub use lod::{LodSelector, TessellationPlan};
pub use prepared::{FaceTaskOutput, PreparedTessellation, sample_edge_parameters};
pub use silhouette::{
    PreparedSilhouette, SilhouetteCurve, SilhouetteParams, SilhouetteView, silhouette_lines,
};

/// Tessellation limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TessellationParams {
    /// Largest allowed distance from a triangle or segment to the exact
    /// geometry, in model units.
    pub linear_deflection: f64,
    /// Largest allowed normal or tangent turn across one triangle or
    /// segment, in radians.
    pub angular_deflection: f64,
}

impl TessellationParams {
    /// Builds a parameter set.
    pub const fn new(linear_deflection: f64, angular_deflection: f64) -> Self {
        Self {
            linear_deflection,
            angular_deflection,
        }
    }
}

/// Tessellation failures, all typed.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum TessError {
    /// A tessellation parameter is invalid or not finite and positive.
    #[error("invalid tessellation parameter: {0}")]
    InvalidParameter(&'static str),
    /// A requested precision level does not exist in the plan.
    #[error("precision level is out of range")]
    InvalidLevel,
    /// The face outputs do not match the body's faces in count or order.
    #[error("face task outputs do not match the body's faces")]
    InvalidTaskOutputs,
    /// A face copy relation is invalid: duplicate, self, out-of-range or cyclic.
    #[error("face copy relation is invalid")]
    InvalidFaceCopy,
    /// A referenced topology/geometry entity is missing.
    #[error("entity has no bound geometry")]
    Missing,
    /// A carrier evaluation failed.
    #[error("geometric evaluation failed")]
    Evaluation,
    /// The surface kind is outside the supported set.
    #[error("surface kind is not supported by tessellation")]
    UnsupportedSurface,
    /// The curve kind or parameter range is outside the supported set.
    #[error("curve kind or range is not supported by tessellation")]
    UnsupportedCurve,
    /// The face boundary could not be assembled or triangulated.
    #[error("face boundary could not be triangulated")]
    Triangulation,
    /// The face boundary still crosses itself in the parameter plane after
    /// the refinement rounds; the face is refused while the rest of the body
    /// is still meshed.
    #[error("face boundary crosses itself in the parameter plane")]
    CrossedBoundary,
    /// Refinement exceeded its deterministic work limit.
    #[error("tessellation refinement limit reached")]
    RefinementLimit,
    /// The caller cancelled the run through its [`CancelToken`].
    #[error("tessellation canceled")]
    Canceled,
}

/// Global vertex positions of the B-rep mesh.
#[derive(Debug, Clone)]
pub(crate) struct VertexPool {
    pub(crate) points: Vec<Point3<f64>>,
}

impl VertexPool {
    fn new() -> Self {
        Self { points: Vec::new() }
    }

    pub(crate) fn add(&mut self, p: Point3<f64>) -> u32 {
        let id = self.points.len() as u32;
        self.points.push(p);
        id
    }
}

/// Triangles produced for one face, as a range of [`BodyMesh::triangles`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaceTriangles {
    /// The face.
    pub face: FaceId,
    /// First triangle index in [`BodyMesh::triangles`].
    pub start: usize,
    /// Number of triangles.
    pub count: usize,
}

/// How an edge reads in a CAD-style line display (T-05).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeClass {
    /// Edge of an open sheet: one incident face, used once.
    Boundary,
    /// Seam of a periodic face: one incident face uses the edge twice.
    Seam,
    /// Two faces meeting tangentially at the edge; degenerate pole edges also
    /// carry no crease or open boundary and land here.
    Smooth,
    /// Two faces meeting at an angle, or a non-manifold edge.
    Sharp,
}

/// The polyline of one edge.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgePolyline {
    /// The edge.
    pub edge: EdgeId,
    /// Polyline points in curve-forward order.
    pub points: Vec<[f64; 3]>,
    /// Edge classification for line display (boundary, smooth, sharp, seam).
    pub class: EdgeClass,
}

/// A face that could not be meshed.
#[derive(Debug, Clone, PartialEq)]
pub struct FaceFailure {
    /// The face.
    pub face: FaceId,
    /// Why meshing failed.
    pub reason: TessError,
}

/// One tessellated body: flat vertex/triangle buffers plus edge polylines.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BodyMesh {
    /// Vertex positions, one row per global vertex.
    pub vertices: Vec<[f64; 3]>,
    /// Per-triangle corner normals (outward, from analytic differentiation).
    pub normals: Vec<[[f64; 3]; 3]>,
    /// Global-vertex triangle indices, grouped by face in topology face order.
    pub triangles: Vec<[u32; 3]>,
    /// Triangle range of every face (empty for a failed face).
    pub faces: Vec<FaceTriangles>,
    /// Edge polylines, indexed by topology edge order.
    pub edges: Vec<EdgePolyline>,
    /// Faces that failed, with their typed reasons.
    pub errors: Vec<FaceFailure>,
}

pub(crate) fn to_array(p: Point3<f64>) -> [f64; 3] {
    [p.x, p.y, p.z]
}

impl BodyMesh {
    /// Number of triangles of `face`.
    pub fn face_triangle_count(&self, face: FaceId) -> usize {
        self.faces
            .iter()
            .find(|f| f.face == face)
            .map_or(0, |f| f.count)
    }

    /// Position of vertex `id`.
    pub fn vertex(&self, id: u32) -> Option<[f64; 3]> {
        self.vertices.get(id as usize).copied()
    }
}

pub(crate) fn validate(params: &TessellationParams) -> Result<(), TessError> {
    if !params.linear_deflection.is_finite() || params.linear_deflection <= 0.0 {
        return Err(TessError::InvalidParameter("linear deflection"));
    }
    if !params.angular_deflection.is_finite() || params.angular_deflection <= 0.0 {
        return Err(TessError::InvalidParameter("angular deflection"));
    }
    Ok(())
}

const SMOOTH_NORMAL_TOLERANCE: f64 = 1e-6;

fn outward_normal_at(body: &Body, face: FaceId, p: Point3<f64>) -> Option<Vector3<f64>> {
    let geometry = body.face(face).ok()?;
    let eval = SurfaceEval::new(&geometry.surface);
    let (u, v) = eval.project(p, None).ok()?;
    let n = body.face_outward_normal(face, eval.normal(u, v).ok()?);
    let norm = n.norm();
    if !(n.x.is_finite() && n.y.is_finite() && n.z.is_finite()) || norm <= 1e-14 {
        return None;
    }
    Some(n / norm)
}

fn classify_edge(body: &Body, edge_id: EdgeId, uses: &[FaceId]) -> EdgeClass {
    let Ok(geometry) = body.edge(edge_id) else {
        return EdgeClass::Boundary;
    };
    if geometry.degenerated {
        return EdgeClass::Smooth;
    }
    let mut distinct: Vec<FaceId> = Vec::new();
    for &face in uses {
        if !distinct.contains(&face) {
            distinct.push(face);
        }
    }
    if distinct.len() == 1 && uses.len() >= 2 {
        return EdgeClass::Seam;
    }
    if distinct.len() <= 1 {
        return EdgeClass::Boundary;
    }
    if distinct.len() != 2 || uses.len() != 2 {
        return EdgeClass::Sharp;
    }
    let (t0, t1) = geometry.range;
    for &fraction in &[0.25, 0.5, 0.75] {
        let t = t0 + (t1 - t0) * fraction;
        let Ok(p) = geometry.curve.point(t) else {
            return EdgeClass::Sharp;
        };
        let Some(n0) = outward_normal_at(body, distinct[0], p) else {
            return EdgeClass::Sharp;
        };
        let Some(n1) = outward_normal_at(body, distinct[1], p) else {
            return EdgeClass::Sharp;
        };
        if n0.cross(&n1).norm() > SMOOTH_NORMAL_TOLERANCE || n0.dot(&n1) <= 0.0 {
            return EdgeClass::Sharp;
        }
    }
    EdgeClass::Smooth
}

fn same_edge_parameter(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-12 * (1.0 + a.abs() + b.abs())
}

/// One tessellation run's shared edge sampling: the authoritative parameter
/// table, the samples derived from it, and the vertex pool the faces add
/// their interior nodes to. Every incident face consumes the same samples,
/// so adjacent faces stay conformal by construction.
pub(crate) struct Sampling {
    /// Curve parameters per non-degenerated edge, ascending.
    pub(crate) parameters: Vec<Vec<f64>>,
    /// Samples built from `parameters`, one entry per edge.
    pub(crate) samples: Vec<EdgeSamples>,
    /// Global vertices: body vertices, then edge samples, then face nodes.
    pub(crate) pool: VertexPool,
    /// Global vertex of every topology vertex.
    vertex_gids: Vec<u32>,
    /// Faces using each edge, once per loop use.
    edge_uses: Vec<Vec<FaceId>>,
    /// Cached parameter-plane projections of boundary samples.
    pub(crate) uv_cache: UvCache,
}

impl Sampling {
    pub(crate) fn new(
        body: &Body,
        params: &TessellationParams,
        cancel: &CancelToken,
    ) -> Result<Self, TessError> {
        cancel.check()?;
        let sampler = crate::edge_sampler::EdgeSampler::new(body, params)?;
        let parameters = sampler.sample_all(cancel)?;
        Self::from_parameters(body, parameters, cancel)
    }

    pub(crate) fn from_parameters(
        body: &Body,
        parameters: Vec<Vec<f64>>,
        cancel: &CancelToken,
    ) -> Result<Self, TessError> {
        cancel.check()?;
        let vertex_count = body.topo().len_vertices();
        let edge_count = body.topo().len_edges();
        let face_count = body.topo().len_faces();
        if parameters.len() != edge_count {
            return Err(TessError::InvalidParameter("edge parameter table"));
        }
        for (i, ts) in parameters.iter().enumerate() {
            let geometry = body
                .edge(EdgeId(i as u32))
                .map_err(|_| TessError::Missing)?;
            if geometry.degenerated {
                continue;
            }
            if ts.len() < 2
                || !ts.iter().all(|t| t.is_finite())
                || ts.windows(2).any(|w| w[0] > w[1])
            {
                return Err(TessError::InvalidParameter("edge parameter table"));
            }
        }
        let mut pool = VertexPool::new();
        let mut vertex_gids = Vec::with_capacity(vertex_count);
        for i in 0..vertex_count {
            let p = body
                .point(VertexId(i as u32))
                .map_err(|_| TessError::Missing)?;
            vertex_gids.push(pool.add(p));
        }
        let mut edge_uses: Vec<Vec<FaceId>> = vec![Vec::new(); edge_count];
        for fi in 0..face_count {
            let face = FaceId(fi as u32);
            for lp in body.topo().face_loops(face).unwrap_or(&[]) {
                for use_ in &lp.uses {
                    if let Some(list) = edge_uses.get_mut(use_.edge.0 as usize) {
                        list.push(face);
                    }
                }
            }
        }
        let mut sampling = Self {
            parameters,
            samples: Vec::with_capacity(edge_count),
            pool,
            vertex_gids,
            edge_uses,
            uv_cache: UvCache::default(),
        };
        for i in 0..edge_count {
            cancel.check()?;
            sampling.build_edge(body, i, cancel)?;
        }
        Ok(sampling)
    }

    /// Rebuilds edge `i`'s samples from the parameter table, keeping the
    /// global vertex of every sample the table already had.
    fn build_edge(&mut self, body: &Body, i: usize, cancel: &CancelToken) -> Result<(), TessError> {
        cancel.check()?;
        let edge_id = EdgeId(i as u32);
        let geometry = body.edge(edge_id).map_err(|_| TessError::Missing)?;
        let start_v = body.topo().edge_start(edge_id).ok_or(TessError::Missing)?;
        let end_v = body.topo().edge_end(edge_id).ok_or(TessError::Missing)?;
        let start_gid = self
            .vertex_gids
            .get(start_v.0 as usize)
            .copied()
            .ok_or(TessError::Missing)?;
        let end_gid = self
            .vertex_gids
            .get(end_v.0 as usize)
            .copied()
            .ok_or(TessError::Missing)?;
        if geometry.degenerated {
            if self.samples.len() <= i {
                self.samples.push(EdgeSamples {
                    parameters: vec![0.0],
                    gids: vec![start_gid],
                });
            } else {
                self.samples[i] = EdgeSamples {
                    parameters: vec![0.0],
                    gids: vec![start_gid],
                };
            }
            return Ok(());
        }
        let old = self.samples.get(i);
        let old = old.map(|s| (s.parameters.as_slice(), s.gids.as_slice()));
        let mut old_at = 0usize;
        let ts = self.parameters[i].clone();
        let n = ts.len();
        let mut gids = Vec::with_capacity(n);
        for (k, &t) in ts.iter().enumerate() {
            let gid = if n >= 2 && k == 0 {
                start_gid
            } else if n >= 2 && k == n - 1 {
                end_gid
            } else {
                let mut kept = None;
                if let Some((old_ts, old_gids)) = old {
                    while old_at < old_ts.len() && old_ts[old_at] < t {
                        old_at += 1;
                    }
                    if old_at < old_ts.len() && old_ts[old_at] == t {
                        kept = Some(old_gids[old_at]);
                        old_at += 1;
                    }
                }
                match kept {
                    Some(g) => g,
                    None => {
                        let p = geometry.curve.point(t).map_err(|_| TessError::Evaluation)?;
                        self.pool.add(p)
                    }
                }
            };
            gids.push(gid);
        }
        if self.samples.len() <= i {
            self.samples.push(EdgeSamples {
                parameters: ts,
                gids,
            });
        } else {
            self.samples[i] = EdgeSamples {
                parameters: ts,
                gids,
            };
        }
        Ok(())
    }

    /// Inserts refined chord midpoints into the parameter table and rebuilds
    /// the touched edges' samples. Returns false when nothing changed.
    fn insert_refinements(
        &mut self,
        body: &Body,
        insertions: &[(usize, f64)],
        cancel: &CancelToken,
    ) -> Result<bool, TessError> {
        let mut by_edge: BTreeMap<usize, Vec<f64>> = BTreeMap::new();
        for (edge, t) in insertions {
            by_edge.entry(*edge).or_default().push(*t);
        }
        let mut touched: Vec<usize> = Vec::new();
        for (edge, mut mids) in by_edge {
            mids.sort_by(f64::total_cmp);
            let Some(ts) = self.parameters.get_mut(edge) else {
                continue;
            };
            let mut changed = false;
            for t in mids {
                let pos = ts.partition_point(|&x| x < t);
                if pos < ts.len() && same_edge_parameter(ts[pos], t) {
                    continue;
                }
                if pos > 0 && same_edge_parameter(ts[pos - 1], t) {
                    continue;
                }
                ts.insert(pos, t);
                changed = true;
            }
            if changed {
                touched.push(edge);
            }
        }
        let added = !touched.is_empty();
        for edge in touched {
            self.build_edge(body, edge, cancel)?;
        }
        Ok(added)
    }

    /// The edge polylines of the final mesh.
    fn polylines(&self, body: &Body, cancel: &CancelToken) -> Result<Vec<EdgePolyline>, TessError> {
        let mut edges = Vec::with_capacity(self.samples.len());
        for (i, samples) in self.samples.iter().enumerate() {
            cancel.check()?;
            let edge_id = EdgeId(i as u32);
            let points = samples
                .gids
                .iter()
                .map(|&g| {
                    self.pool
                        .points
                        .get(g as usize)
                        .map(|&p| to_array(p))
                        .ok_or(TessError::Missing)
                })
                .collect::<Result<Vec<_>, _>>()?;
            let uses = self.edge_uses.get(i).map(|v| &v[..]).unwrap_or(&[]);
            edges.push(EdgePolyline {
                edge: edge_id,
                points,
                class: classify_edge(body, edge_id, uses),
            });
        }
        Ok(edges)
    }
}

/// Drops the interior samples of an imported edge with a local tolerance
/// that one of its faces sees at the same parameter-plane point as a
/// neighbour sample: the edge misses that face by up to its tolerance, and
/// where it runs past a pole a stretch of it projects to one point. Both
/// faces then share every chord, and the repeated image cannot tear a
/// boundary. The endpoints always stay.
fn drop_unresolved_samples(
    body: &Body,
    sampling: &mut Sampling,
    params: &TessellationParams,
    cancel: &CancelToken,
) -> Result<(), TessError> {
    let edge_count = body.topo().len_edges();
    let face_count = body.topo().len_faces();
    let mut uses: Vec<Vec<(FaceId, Sense)>> = vec![Vec::new(); edge_count];
    for fi in 0..face_count {
        let face = FaceId(fi as u32);
        for lp in body.topo().face_loops(face).unwrap_or(&[]) {
            for use_ in &lp.uses {
                if let Some(list) = uses.get_mut(use_.edge.0 as usize) {
                    list.push((face, use_.sense));
                }
            }
        }
    }
    for (i, uses_for_edge) in uses.iter().enumerate() {
        cancel.check()?;
        let edge_id = EdgeId(i as u32);
        let geometry = body.edge(edge_id).map_err(|_| TessError::Missing)?;
        if geometry.degenerated || geometry.tolerance <= params.linear_deflection {
            continue;
        }
        let ts = sampling.parameters[i].clone();
        if ts.len() < 3 {
            continue;
        }
        let mut images: Vec<Vec<Vec2>> = Vec::new();
        for &(face, sense) in uses_for_edge {
            let face_geometry = body.face(face).map_err(|_| TessError::Missing)?;
            let eval = SurfaceEval::new(&face_geometry.surface);
            let pcurve = body.face_pcurve_for_use(face, edge_id, sense);
            let mut uvs = Vec::with_capacity(ts.len());
            for &t in ts.iter() {
                let uv = match pcurve {
                    Some(pc) => {
                        let lo = pc.range.0.min(pc.range.1);
                        let hi = pc.range.0.max(pc.range.1);
                        let tt = if hi > lo { t.clamp(lo, hi) } else { t };
                        let q = pc.curve.point(tt);
                        (q.x, q.y)
                    }
                    None => geometry
                        .curve
                        .point(t)
                        .ok()
                        .and_then(|p| eval.project(p, None).ok())
                        .unwrap_or((f64::NAN, f64::NAN)),
                };
                uvs.push(Vec2::new(uv.0, uv.1));
            }
            images.push(uvs);
        }
        let keep = keep_unresolved_samples(&images, &ts);
        if keep.len() < ts.len() {
            sampling.parameters[i] = keep.iter().map(|&k| ts[k]).collect();
            sampling.build_edge(body, i, cancel)?;
        }
    }
    Ok(())
}

/// The sample indices of a high-tolerance edge to keep: the endpoints, and
/// every interior sample whose parameter-plane image is not the image of
/// the sample kept before it or of the end. A NaN image never coincides.
fn keep_unresolved_samples(images: &[Vec<Vec2>], ts: &[f64]) -> Vec<usize> {
    let last = ts.len() - 1;
    let same = |a: usize, z: usize| {
        images.iter().any(|uvs| {
            let near = 1e-12 * (1.0 + uvs[a].x.abs() + uvs[a].y.abs());
            (uvs[a] - uvs[z]).norm() <= near
        })
    };
    let mut kept = vec![0];
    for k in 1..last {
        if !same(*kept.last().unwrap_or(&0), k) && !same(k, last) {
            kept.push(k);
        }
    }
    kept.push(last);
    kept
}

/// Tessellates every face and edge of `body`.
///
/// Edges are sampled once into a shared table; boundary crossings in the
/// faces' parameter planes refine that table before any face meshes, so each
/// face meshes exactly once on the same frozen samples. Per-face failures
/// are collected in [`BodyMesh::errors`]; the rest of the body is still
/// meshed. Fatal parameter or topology errors return `Err`.
pub fn tessellate_body(body: &Body, params: &TessellationParams) -> Result<BodyMesh, TessError> {
    tessellate_body_cancellable(body, params, &CancelToken::never())
}

/// Tessellates every face and edge of `body` under `cancel`.
///
/// Equivalent to [`tessellate_body`] unless `cancel` is cancelled during the
/// run, in which case the run stops at the next poll with
/// [`TessError::Canceled`]. No partial mesh is returned.
pub fn tessellate_body_cancellable(
    body: &Body,
    params: &TessellationParams,
    cancel: &CancelToken,
) -> Result<BodyMesh, TessError> {
    let prepared = PreparedTessellation::prepare(body, params, cancel)?;
    let face_count = prepared.face_count();
    let mut outputs = Vec::with_capacity(face_count);
    for face_index in 0..face_count {
        cancel.check()?;
        outputs.push(prepared.tessellate_face(face_index, cancel));
    }
    prepared.finish_cancellable(outputs, cancel)
}

/// Like [`tessellate_body_cancellable`], reusing face mesh templates from
/// `cache` for faces whose inputs did not change (T-04).
pub(crate) fn tessellate_body_with_face_cache(
    body: &Body,
    params: &TessellationParams,
    cancel: &CancelToken,
    cache: &mut face_cache::FaceCache,
) -> Result<BodyMesh, TessError> {
    let prepared = PreparedTessellation::prepare(body, params, cancel)?;
    let face_count = prepared.face_count();
    let mut outputs = Vec::with_capacity(face_count);
    for face_index in 0..face_count {
        cancel.check()?;
        outputs.push(prepared.tessellate_face_cached(face_index, cache, cancel));
    }
    prepared.finish_cancellable(outputs, cancel)
}

/// A face that is a rigid copy of another face of the same body (T-02, T-04).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FaceCopy {
    /// The copy face whose mesh is derived from the source's.
    pub face: FaceId,
    /// The source face, meshed normally (or by its own source) first.
    pub source: FaceId,
    /// Rigid motion taking source points onto the copy face.
    pub transform: ocad_math::Rigid3,
}

pub(crate) fn rigid_is_finite(transform: &ocad_math::Rigid3) -> bool {
    transform.rotation.iter().all(|v| v.is_finite())
        && transform.translation.iter().all(|v| v.is_finite())
}

/// Tessellates `body`, deriving each face named in `copies` from its source
/// face's mesh moved by the copy's rigid transform (T-02, T-04).
///
/// Invalid relations (duplicate copy faces, self copies, out-of-range faces,
/// non-finite transforms or cyclic sources) return
/// [`TessError::InvalidFaceCopy`]. A copy whose source failed or whose
/// boundary does not match the moved source boundary is meshed normally.
pub fn tessellate_body_with_copies(
    body: &Body,
    params: &TessellationParams,
    copies: &[FaceCopy],
) -> Result<BodyMesh, TessError> {
    tessellate_body_with_copies_cancellable(body, params, copies, &CancelToken::never())
}

/// Cancellable form of [`tessellate_body_with_copies`].
pub fn tessellate_body_with_copies_cancellable(
    body: &Body,
    params: &TessellationParams,
    copies: &[FaceCopy],
    cancel: &CancelToken,
) -> Result<BodyMesh, TessError> {
    validate(params)?;
    cancel.check()?;
    let prepared = PreparedTessellation::prepare(body, params, cancel)?;
    let face_count = prepared.face_count();
    let mut copy_of: BTreeMap<usize, FaceCopy> = BTreeMap::new();
    for &copy in copies {
        let fi = copy.face.0 as usize;
        let si = copy.source.0 as usize;
        if fi >= face_count
            || si >= face_count
            || fi == si
            || !rigid_is_finite(&copy.transform)
            || copy_of.contains_key(&fi)
        {
            return Err(TessError::InvalidFaceCopy);
        }
        copy_of.insert(fi, copy);
    }
    let mut outputs: Vec<Option<Result<FaceTaskOutput, TessError>>> =
        (0..face_count).map(|_| None).collect();
    for (fi, slot) in outputs.iter_mut().enumerate() {
        if copy_of.contains_key(&fi) {
            continue;
        }
        cancel.check()?;
        *slot = Some(prepared.tessellate_face(fi, cancel));
    }
    let mut pending: Vec<FaceCopy> = copies.to_vec();
    while !pending.is_empty() {
        cancel.check()?;
        let mut deferred = Vec::new();
        let mut progressed = false;
        for copy in pending {
            let fi = copy.face.0 as usize;
            let si = copy.source.0 as usize;
            let Some(source_slot) = outputs.get(si).and_then(|slot| slot.as_ref()) else {
                deferred.push(copy);
                continue;
            };
            let produced = match source_slot {
                Ok(source_output) => prepared.tessellate_copied_face(copy, source_output, cancel),
                Err(TessError::Canceled) => return Err(TessError::Canceled),
                Err(error) => Err(error.clone()),
            };
            outputs[fi] = Some(produced);
            progressed = true;
        }
        if !progressed {
            return Err(TessError::InvalidFaceCopy);
        }
        pending = deferred;
    }
    let mut final_outputs = Vec::with_capacity(face_count);
    for slot in outputs {
        final_outputs.push(slot.ok_or(TessError::InvalidFaceCopy)?);
    }
    prepared.finish_cancellable(final_outputs, cancel)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::face::{FaceNode, UncrossOutcome};
    use nalgebra::{Point2, Point3};
    use ocad_brep::{Curve3, Surface};
    use ocad_build::BodyBuilder;
    use ocad_geom::{Circle3, Cylinder, Line3, Plane};
    use ocad_math::Tolerances;
    use ocad_topo::{EdgeUse, Loop, Sense};

    fn tols() -> Tolerances {
        Tolerances::spike()
    }

    /// A closed box-like body with a single planar square face.
    fn unit_square_face() -> (Body, FaceId) {
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let v2 = b.add_vertex(Point3::new(2.0, 2.0, 0.0));
        let v3 = b.add_vertex(Point3::new(0.0, 2.0, 0.0));
        let e0 = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::origin(), nalgebra::Vector3::x()).unwrap()),
                (0.0, 2.0),
                v0,
                v1,
                &tols(),
            )
            .unwrap();
        let e1 = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(2.0, 0.0, 0.0), nalgebra::Vector3::y()).unwrap(),
                ),
                (0.0, 2.0),
                v1,
                v2,
                &tols(),
            )
            .unwrap();
        let e2 = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(2.0, 2.0, 0.0), -nalgebra::Vector3::x()).unwrap(),
                ),
                (0.0, 2.0),
                v2,
                v3,
                &tols(),
            )
            .unwrap();
        let e3 = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(0.0, 2.0, 0.0), -nalgebra::Vector3::y()).unwrap(),
                ),
                (0.0, 2.0),
                v3,
                v0,
                &tols(),
            )
            .unwrap();
        let loop_ = Loop {
            uses: vec![
                EdgeUse {
                    edge: e0,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e1,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e2,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e3,
                    sense: Sense::Forward,
                },
            ],
        };
        let plane = Surface::Plane(
            ocad_geom::Plane::try_new(
                Point3::origin(),
                nalgebra::Vector3::x(),
                nalgebra::Vector3::y(),
            )
            .unwrap(),
        );
        let face = b.add_face(plane, true, vec![loop_], &tols()).unwrap();
        (b.build(), face)
    }

    #[test]
    fn pcurve_for_use_selects_the_branch_matching_the_loop_sense() {
        let (mut body, face) = unit_square_face();
        let edge = ocad_topo::EdgeId(0);
        let branch = |y: f64| {
            ocad_geom::Curve2::Line(
                ocad_geom::Line2::try_new(Point2::new(0.0, y), nalgebra::Vector2::new(1.0, 0.0))
                    .unwrap(),
            )
        };
        body.add_face_pcurve(
            face,
            ocad_brep::Pcurve {
                edge,
                curve: branch(0.0),
                range: (0.0, 2.0),
                sense: Some(Sense::Forward),
            },
        )
        .unwrap();
        body.add_face_pcurve(
            face,
            ocad_brep::Pcurve {
                edge,
                curve: branch(1.0),
                range: (0.0, 2.0),
                sense: Some(Sense::Reversed),
            },
        )
        .unwrap();
        let forward = body
            .edge_parameter_to_uv_for_use(face, edge, Sense::Forward, 1.0)
            .unwrap();
        let reversed = body
            .edge_parameter_to_uv_for_use(face, edge, Sense::Reversed, 1.0)
            .unwrap();
        assert_eq!(forward, Point2::new(1.0, 0.0));
        assert_eq!(reversed, Point2::new(1.0, 1.0));
        assert!(
            body.edge_parameter_to_uv_for_use(face, edge, Sense::Reversed, 0.5)
                .is_some()
        );
    }

    #[test]
    fn trimmed_two_dimensional_pcurve_is_consumed_at_edge_parameters() {
        let (mut body, face) = unit_square_face();
        let edge = ocad_topo::EdgeId(0);
        let line = ocad_geom::Line2::try_new(Point2::origin(), nalgebra::Vector2::x()).unwrap();
        let trimmed = ocad_geom::Curve2::Trimmed(Box::new(ocad_geom::TrimmedCurve2 {
            basis: ocad_geom::Curve2::Line(line),
            u1: 0.0,
            u2: 2.0,
            sense: true,
        }));
        body.add_face_pcurve(
            face,
            ocad_brep::Pcurve {
                edge,
                curve: trimmed,
                range: (0.0, 2.0),
                sense: None,
            },
        )
        .unwrap();
        let uv = body.edge_parameter_to_uv(face, edge, 1.0).unwrap();
        assert!((uv.x - 1.0).abs() < 1e-12 && uv.y.abs() < 1e-12);
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        assert_eq!(mesh.triangles.len(), 2);
    }

    #[test]
    fn planar_square_meshes_without_interior_points() {
        let (body, _face) = unit_square_face();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        assert_eq!(mesh.faces.len(), 1);
        assert_eq!(mesh.faces[0].count, 2);
        assert_eq!(mesh.triangles.len(), 2);
        let mut area = 0.0;
        for tri in &mesh.triangles {
            let p: Vec<Point3<f64>> = tri
                .iter()
                .map(|&i| {
                    let v = mesh.vertices[i as usize];
                    Point3::new(v[0], v[1], v[2])
                })
                .collect();
            area += 0.5 * (p[1] - p[0]).cross(&(p[2] - p[0])).norm();
        }
        assert!((area - 4.0).abs() < 1e-9, "area {area}");
        assert!(mesh.edges.iter().all(|e| e.class == EdgeClass::Boundary));
    }

    #[test]
    fn edge_classes_cover_boundary_seam_smooth_and_sharp() {
        // A periodic face with a seam edge used twice in its loop.
        let mut b = BodyBuilder::new();
        let radius = 2.0;
        let height = 3.0;
        let vb = b.add_vertex(Point3::new(radius, 0.0, 0.0));
        let vt = b.add_vertex(Point3::new(radius, 0.0, height));
        let cb = Circle3::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let ct = Circle3::try_new(
            Point3::new(0.0, 0.0, height),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let e_bottom = b
            .add_edge(
                Curve3::Circle(cb),
                (0.0, std::f64::consts::TAU),
                vb,
                vb,
                &tols(),
            )
            .unwrap();
        let e_top = b
            .add_edge(
                Curve3::Circle(ct),
                (0.0, std::f64::consts::TAU),
                vt,
                vt,
                &tols(),
            )
            .unwrap();
        let e_seam = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(radius, 0.0, 0.0), nalgebra::Vector3::z()).unwrap(),
                ),
                (0.0, height),
                vb,
                vt,
                &tols(),
            )
            .unwrap();
        let cyl = Cylinder::try_new(
            Point3::origin(),
            nalgebra::Vector3::z(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let loop_ = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_bottom,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_seam,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_top,
                    sense: Sense::Reversed,
                },
                EdgeUse {
                    edge: e_seam,
                    sense: Sense::Reversed,
                },
            ],
        };
        let _face = b
            .add_face(Surface::Cylinder(cyl), true, vec![loop_], &tols())
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let class_of = |mesh: &BodyMesh, e| {
            mesh.edges
                .iter()
                .find(|p| p.edge == e)
                .map(|p| p.class)
                .unwrap()
        };
        assert_eq!(class_of(&mesh, e_seam), EdgeClass::Seam);
        assert_eq!(class_of(&mesh, e_bottom), EdgeClass::Boundary);
        assert_eq!(class_of(&mesh, e_top), EdgeClass::Boundary);

        // Two coplanar faces sharing an edge: smooth; perpendicular: sharp.
        let add_line = |b: &mut BodyBuilder,
                        origin: Point3<f64>,
                        dir: nalgebra::Vector3<f64>,
                        len: f64,
                        va,
                        vb| {
            b.add_edge(
                Curve3::Line(Line3::try_new(origin, dir).unwrap()),
                (0.0, len),
                va,
                vb,
                &tols(),
            )
            .unwrap()
        };
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v2 = b.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let v3 = b.add_vertex(Point3::new(2.0, 1.0, 0.0));
        let v4 = b.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let v5 = b.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let e_bot_l = add_line(
            &mut b,
            Point3::new(0.0, 0.0, 0.0),
            nalgebra::Vector3::x(),
            1.0,
            v0,
            v1,
        );
        let e_bot_r = add_line(
            &mut b,
            Point3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::x(),
            1.0,
            v1,
            v2,
        );
        let e_right = add_line(
            &mut b,
            Point3::new(2.0, 0.0, 0.0),
            nalgebra::Vector3::y(),
            1.0,
            v2,
            v3,
        );
        let e_top_r = add_line(
            &mut b,
            Point3::new(2.0, 1.0, 0.0),
            -nalgebra::Vector3::x(),
            1.0,
            v3,
            v4,
        );
        let e_top_l = add_line(
            &mut b,
            Point3::new(1.0, 1.0, 0.0),
            -nalgebra::Vector3::x(),
            1.0,
            v4,
            v5,
        );
        let e_left = add_line(
            &mut b,
            Point3::new(0.0, 1.0, 0.0),
            -nalgebra::Vector3::y(),
            1.0,
            v5,
            v0,
        );
        let e_shared = add_line(
            &mut b,
            Point3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::y(),
            1.0,
            v1,
            v4,
        );
        let plane = || {
            Surface::Plane(
                Plane::try_new(
                    Point3::origin(),
                    nalgebra::Vector3::x(),
                    nalgebra::Vector3::y(),
                )
                .unwrap(),
            )
        };
        let left = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_bot_l,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_shared,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_top_l,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_left,
                    sense: Sense::Forward,
                },
            ],
        };
        let right = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_bot_r,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_right,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_top_r,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_shared,
                    sense: Sense::Reversed,
                },
            ],
        };
        b.add_face(plane(), true, vec![left], &tols()).unwrap();
        b.add_face(plane(), true, vec![right], &tols()).unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert_eq!(class_of(&mesh, e_shared), EdgeClass::Smooth);
        assert_eq!(class_of(&mesh, e_bot_l), EdgeClass::Boundary);

        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v4 = b.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let v5 = b.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let v6 = b.add_vertex(Point3::new(1.0, 1.0, 1.0));
        let v7 = b.add_vertex(Point3::new(1.0, 0.0, 1.0));
        let e_bot = add_line(
            &mut b,
            Point3::new(0.0, 0.0, 0.0),
            nalgebra::Vector3::x(),
            1.0,
            v0,
            v1,
        );
        let e_shared = add_line(
            &mut b,
            Point3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::y(),
            1.0,
            v1,
            v4,
        );
        let e_top = add_line(
            &mut b,
            Point3::new(1.0, 1.0, 0.0),
            -nalgebra::Vector3::x(),
            1.0,
            v4,
            v5,
        );
        let e_left = add_line(
            &mut b,
            Point3::new(0.0, 1.0, 0.0),
            -nalgebra::Vector3::y(),
            1.0,
            v5,
            v0,
        );
        let e_up = add_line(
            &mut b,
            Point3::new(1.0, 1.0, 0.0),
            nalgebra::Vector3::z(),
            1.0,
            v4,
            v6,
        );
        let e_back = add_line(
            &mut b,
            Point3::new(1.0, 1.0, 1.0),
            -nalgebra::Vector3::y(),
            1.0,
            v6,
            v7,
        );
        let e_down = add_line(
            &mut b,
            Point3::new(1.0, 0.0, 1.0),
            -nalgebra::Vector3::z(),
            1.0,
            v7,
            v1,
        );
        let floor = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_bot,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_shared,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_top,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_left,
                    sense: Sense::Forward,
                },
            ],
        };
        let wall = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_shared,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_up,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_back,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_down,
                    sense: Sense::Forward,
                },
            ],
        };
        let floor_plane = Surface::Plane(
            Plane::try_new(
                Point3::origin(),
                nalgebra::Vector3::x(),
                nalgebra::Vector3::y(),
            )
            .unwrap(),
        );
        let wall_plane = Surface::Plane(
            Plane::try_new(
                Point3::new(1.0, 0.0, 0.0),
                nalgebra::Vector3::y(),
                nalgebra::Vector3::z(),
            )
            .unwrap(),
        );
        b.add_face(floor_plane, true, vec![floor], &tols()).unwrap();
        b.add_face(wall_plane, true, vec![wall], &tols()).unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert_eq!(class_of(&mesh, e_shared), EdgeClass::Sharp);
    }

    #[test]
    fn cylinder_side_winding_loops_mesh_and_share_edge_vertices() {
        let mut b = BodyBuilder::new();
        let radius = 2.0;
        let height = 3.0;
        let v0 = b.add_vertex(Point3::new(radius, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(radius, 0.0, height));
        let circ_bottom = Circle3::try_new(
            Point3::new(0.0, 0.0, 0.0),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let circ_top = Circle3::try_new(
            Point3::new(0.0, 0.0, height),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let e_bottom = b
            .add_edge(
                Curve3::Circle(circ_bottom),
                (0.0, std::f64::consts::TAU),
                v0,
                v0,
                &tols(),
            )
            .unwrap();
        let e_top = b
            .add_edge(
                Curve3::Circle(circ_top),
                (0.0, std::f64::consts::TAU),
                v1,
                v1,
                &tols(),
            )
            .unwrap();
        let cyl = Cylinder::try_new(
            Point3::origin(),
            nalgebra::Vector3::z(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let side_loop = Loop {
            uses: vec![EdgeUse {
                edge: e_bottom,
                sense: Sense::Forward,
            }],
        };
        let side_loop2 = Loop {
            uses: vec![EdgeUse {
                edge: e_top,
                sense: Sense::Reversed,
            }],
        };
        let face = b
            .add_face(
                Surface::Cylinder(cyl),
                true,
                vec![side_loop, side_loop2],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.05, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let count = mesh.face_triangle_count(face);
        assert!(count > 10, "triangles {count}");
        // The cylinder side area is 2*pi*r*h; the triangulated area must be close.
        let mut area = 0.0;
        for tri in &mesh.triangles {
            let p: Vec<Point3<f64>> = tri
                .iter()
                .map(|&i| {
                    let v = mesh.vertices[i as usize];
                    Point3::new(v[0], v[1], v[2])
                })
                .collect();
            area += 0.5 * (p[1] - p[0]).cross(&(p[2] - p[0])).norm();
        }
        let exact = 2.0 * std::f64::consts::PI * radius * height;
        assert!(
            (area - exact).abs() / exact < 0.01,
            "area {area} exact {exact}"
        );
        // Boundary vertices are shared with the edge polylines.
        let edge_points = mesh.edges[0].points.len();
        assert!(edge_points > 4);
    }

    fn circle_edge(
        b: &mut BodyBuilder,
        center: Point3<f64>,
        radius: f64,
        v: ocad_topo::VertexId,
    ) -> ocad_topo::EdgeId {
        let circle = Circle3::try_new(
            center,
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        b.add_edge(
            Curve3::Circle(circle),
            (0.0, std::f64::consts::TAU),
            v,
            v,
            &tols(),
        )
        .unwrap()
    }

    fn area_of(mesh: &BodyMesh, face: ocad_topo::FaceId) -> f64 {
        let entry = mesh.faces.iter().find(|f| f.face == face).unwrap();
        let mut area = 0.0;
        for tri in &mesh.triangles[entry.start..entry.start + entry.count] {
            let p: Vec<Point3<f64>> = tri
                .iter()
                .map(|&i| {
                    let v = mesh.vertices[i as usize];
                    Point3::new(v[0], v[1], v[2])
                })
                .collect();
            area += 0.5 * (p[1] - p[0]).cross(&(p[2] - p[0])).norm();
        }
        area
    }

    /// Asserts the hole of a wall band fixture is actually cut: no triangle
    /// centroid deep inside the hole's angular/z rectangle. The 2% area
    /// tolerance cannot see a filled hole on its own. `flip_y` mirrors the
    /// cylinder frame, so the parameter angle reads -atan2(y, x) there.
    fn assert_hole_cut(
        mesh: &BodyMesh,
        face: ocad_topo::FaceId,
        flip_y: bool,
        hole: (f64, f64, f64, f64),
    ) {
        let tau = std::f64::consts::TAU;
        let (u0, v0, du, dv) = hole;
        let entry = mesh.faces.iter().find(|f| f.face == face).unwrap();
        for tri in &mesh.triangles[entry.start..entry.start + entry.count] {
            let c: [f64; 3] = [0usize, 1, 2].map(|k| {
                [0usize, 1, 2]
                    .iter()
                    .map(|&i| mesh.vertices[tri[i] as usize][k])
                    .sum::<f64>()
                    / 3.0
            });
            let ang = c[1].atan2(c[0]) * if flip_y { -1.0 } else { 1.0 };
            let d = (ang - u0 + std::f64::consts::PI).rem_euclid(tau) - std::f64::consts::PI;
            assert!(
                d.abs() > du * 0.5 || (c[2] - v0).abs() > dv * 0.5,
                "hole filled: centroid at angle {ang} z {} in hole {hole:?}",
                c[2]
            );
        }
    }

    /// Asserts every triangle centroid of the stepped thread wall stays
    /// inside its analytic region: below the stepped top run (v1, then v2,
    /// then v1 over the window) in the cylinder's own parameters. The area
    /// tolerance alone cannot see a seam-corner wedge a bad merge adds or
    /// cuts between the two rings (1% of the wall).
    fn assert_stepped_profile(mesh: &BodyMesh, face: ocad_topo::FaceId, flip_y: bool) {
        let tau = std::f64::consts::TAU;
        let v1 = 12.7_f64;
        let v2 = 38.1_f64;
        let g1 = 1.445_f64;
        let window_lo = std::f64::consts::FRAC_PI_2;
        let up_to_v2 = tau - g1;
        let down_at = g1 + tau;
        let sign = if flip_y { -1.0 } else { 1.0 };
        let entry = mesh.faces.iter().find(|f| f.face == face).unwrap();
        for tri in &mesh.triangles[entry.start..entry.start + entry.count] {
            let c: [f64; 3] = [0usize, 1, 2].map(|k| {
                [0usize, 1, 2]
                    .iter()
                    .map(|&i| mesh.vertices[tri[i] as usize][k])
                    .sum::<f64>()
                    / 3.0
            });
            let raw_u = (c[1] * sign).atan2(c[0]);
            let u = window_lo + (raw_u - window_lo).rem_euclid(tau);
            let top = if u <= up_to_v2 || u > down_at { v1 } else { v2 };
            assert!(
                c[2] <= top + 1e-9,
                "centroid at u={u} v={} above the wall top {top}",
                c[2]
            );
        }
    }

    #[test]
    fn sphere_cap_winding_loop_meshes_to_the_cap_area() {
        let mut b = BodyBuilder::new();
        let v = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let eq = circle_edge(&mut b, Point3::origin(), 1.0, v);
        let sphere = ocad_geom::Sphere::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            nalgebra::Vector3::z(),
            1.0,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Sphere(sphere),
                true,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge: eq,
                        sense: Sense::Forward,
                    }],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let params = TessellationParams::new(0.02, 0.5);
        let mesh = tessellate_body(&body, &params).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        let exact = 2.0 * std::f64::consts::PI;
        assert!(
            (area - exact).abs() / exact < 0.015,
            "area {area} exact {exact}"
        );
        for p in mesh.triangles[mesh.faces[0].start..mesh.faces[0].start + mesh.faces[0].count]
            .iter()
            .flat_map(|t| t.iter())
            .map(|&i| mesh.vertices[i as usize])
        {
            let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
            assert!((r - 1.0).abs() < 2e-2, "vertex radius {r}");
        }
        assert_eq!(mesh, tessellate_body(&body, &params).unwrap());
    }

    #[test]
    fn cone_cap_with_apex_pole_meshes() {
        let mut b = BodyBuilder::new();
        let v = b.add_vertex(Point3::new(10.0, 0.0, 10.0));
        let base = circle_edge(&mut b, Point3::new(0.0, 0.0, 10.0), 10.0, v);
        let cone = ocad_geom::Cone::try_new(
            Point3::origin(),
            nalgebra::Vector3::z(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            std::f64::consts::FRAC_PI_4,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Cone(cone),
                true,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge: base,
                        sense: Sense::Reversed,
                    }],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.05, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        let exact = std::f64::consts::PI * 10.0 * (10.0f64.powi(2) + 10.0f64.powi(2)).sqrt();
        assert!(
            (area - exact).abs() / exact < 0.02,
            "area {area} exact {exact}"
        );
    }

    #[test]
    fn an_offset_cylinder_band_meshes_at_the_offset_radius() {
        // The offset carrier keeps its basis's parameterization: a band on
        // a cylinder offset by +2 meshes at radius 12, its UV corners being
        // the basis's.
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(12.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(0.0, 12.0, 0.0));
        let v2 = b.add_vertex(Point3::new(0.0, 12.0, 5.0));
        let v3 = b.add_vertex(Point3::new(12.0, 0.0, 5.0));
        let arc_b = Circle3::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            12.0,
        )
        .unwrap();
        let e_b = b
            .add_edge(
                Curve3::Circle(arc_b),
                (0.0, std::f64::consts::FRAC_PI_2),
                v0,
                v1,
                &tols(),
            )
            .unwrap();
        let arc_t = Circle3::try_new(
            Point3::new(0.0, 0.0, 5.0),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            12.0,
        )
        .unwrap();
        let e_t = b
            .add_edge(
                Curve3::Circle(arc_t),
                (0.0, std::f64::consts::FRAC_PI_2),
                v3,
                v2,
                &tols(),
            )
            .unwrap();
        let seam0 =
            ocad_geom::Line3::try_new(Point3::new(12.0, 0.0, 0.0), nalgebra::Vector3::z()).unwrap();
        let e_0 = b
            .add_edge(Curve3::Line(seam0), (0.0, 5.0), v0, v3, &tols())
            .unwrap();
        let seam1 =
            ocad_geom::Line3::try_new(Point3::new(0.0, 12.0, 0.0), nalgebra::Vector3::z()).unwrap();
        let e_1 = b
            .add_edge(Curve3::Line(seam1), (0.0, 5.0), v1, v2, &tols())
            .unwrap();
        let cylinder = ocad_geom::Cylinder::try_new(
            Point3::origin(),
            nalgebra::Vector3::z(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            10.0,
        )
        .unwrap();
        let surface = Surface::Offset(Box::new(ocad_brep::OffsetSurface {
            basis: Surface::Cylinder(cylinder),
            distance: 2.0,
        }));
        let face = b
            .add_face(
                surface,
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_b,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_1,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_t,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_0,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let params = TessellationParams::new(0.05, 0.5);
        let mesh = tessellate_body(&body, &params).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        let exact = std::f64::consts::FRAC_PI_2 * 12.0 * 5.0;
        assert!(
            (area - exact).abs() / exact < 0.02,
            "area {area} exact {exact}"
        );
        let face_triangles =
            &mesh.triangles[mesh.faces[0].start..mesh.faces[0].start + mesh.faces[0].count];
        for p in face_triangles
            .iter()
            .flat_map(|t| t.iter())
            .map(|&i| mesh.vertices[i as usize])
        {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!((r - 12.0).abs() < 0.05, "vertex radius {r}");
        }
    }

    #[test]
    fn cone_sector_through_positive_y_meshes() {
        // The NIST thread flanks: a cone sector whose boundary generatrices
        // meet at the apex. The apex sample's angle is undefined; the walk
        // must keep the sector's UV polygon on one sheet instead of turning
        // it into a fake full turn.
        let mut b = BodyBuilder::new();
        let apex = b.add_vertex(Point3::origin());
        let va = b.add_vertex(Point3::new(6.0, 0.0, 6.0));
        let vb = b.add_vertex(Point3::new(-6.0, 0.0, 6.0));
        let arc = Circle3::try_new(
            Point3::new(0.0, 0.0, 6.0),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            6.0,
        )
        .unwrap();
        let e_arc = b
            .add_edge(
                Curve3::Circle(arc),
                (0.0, std::f64::consts::PI),
                va,
                vb,
                &tols(),
            )
            .unwrap();
        let line_a = ocad_geom::Line3::try_new(
            Point3::origin(),
            nalgebra::Vector3::new(1.0, 0.0, 1.0).normalize(),
        )
        .unwrap();
        let e_la = b
            .add_edge(
                Curve3::Line(line_a),
                (0.0, 6.0 * std::f64::consts::SQRT_2),
                apex,
                va,
                &tols(),
            )
            .unwrap();
        let line_b = ocad_geom::Line3::try_new(
            Point3::origin(),
            nalgebra::Vector3::new(-1.0, 0.0, 1.0).normalize(),
        )
        .unwrap();
        let e_lb = b
            .add_edge(
                Curve3::Line(line_b),
                (0.0, 6.0 * std::f64::consts::SQRT_2),
                apex,
                vb,
                &tols(),
            )
            .unwrap();
        let cone = ocad_geom::Cone::try_new(
            Point3::origin(),
            nalgebra::Vector3::z(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            std::f64::consts::FRAC_PI_4,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Cone(cone),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_arc,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_lb,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_la,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let params = TessellationParams::new(0.05, 0.5);
        let mesh = tessellate_body(&body, &params).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        // Slant sector from the apex to v = 6: (theta/2) * r * slant.
        let exact = 0.5 * std::f64::consts::PI * 6.0 * (6.0 * std::f64::consts::SQRT_2);
        assert!(
            (area - exact).abs() / exact < 0.02,
            "area {area} exact {exact}"
        );
    }

    #[test]
    fn cone_sector_through_negative_y_meshes() {
        // The NIST thread flanks: a cone sector whose boundary generatrices
        // meet at the apex. The apex sample's angle is undefined; the walk
        // must keep the sector's UV polygon on one sheet instead of turning
        // it into a fake full turn.
        let mut b = BodyBuilder::new();
        let apex = b.add_vertex(Point3::origin());
        let va = b.add_vertex(Point3::new(6.0, 0.0, 6.0));
        let vb = b.add_vertex(Point3::new(-6.0, 0.0, 6.0));
        let arc = Circle3::try_new(
            Point3::new(0.0, 0.0, 6.0),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::new(0.0, -1.0, 0.0),
            6.0,
        )
        .unwrap();
        let e_arc = b
            .add_edge(
                Curve3::Circle(arc),
                (0.0, std::f64::consts::PI),
                va,
                vb,
                &tols(),
            )
            .unwrap();
        let line_a = ocad_geom::Line3::try_new(
            Point3::origin(),
            nalgebra::Vector3::new(1.0, 0.0, 1.0).normalize(),
        )
        .unwrap();
        let e_la = b
            .add_edge(
                Curve3::Line(line_a),
                (0.0, 6.0 * std::f64::consts::SQRT_2),
                apex,
                va,
                &tols(),
            )
            .unwrap();
        let line_b = ocad_geom::Line3::try_new(
            Point3::origin(),
            nalgebra::Vector3::new(-1.0, 0.0, 1.0).normalize(),
        )
        .unwrap();
        let e_lb = b
            .add_edge(
                Curve3::Line(line_b),
                (0.0, 6.0 * std::f64::consts::SQRT_2),
                apex,
                vb,
                &tols(),
            )
            .unwrap();
        let cone = ocad_geom::Cone::try_new(
            Point3::origin(),
            nalgebra::Vector3::z(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            std::f64::consts::FRAC_PI_4,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Cone(cone),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_arc,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_lb,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_la,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let params = TessellationParams::new(0.05, 0.5);
        let mesh = tessellate_body(&body, &params).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        // Slant sector from the apex to v = 6: (theta/2) * r * slant.
        let exact = 0.5 * std::f64::consts::PI * 6.0 * (6.0 * std::f64::consts::SQRT_2);
        assert!(
            (area - exact).abs() / exact < 0.02,
            "area {area} exact {exact}"
        );
    }

    #[test]
    fn torus_v_winding_tube_band_meshes() {
        // The ctc_02 closed-spline band pairs wind in v: a torus tube band
        // (two full tube circles at two main-axis angles) reproduces the
        // v-winding pairing and runs the band machinery on the transposed
        // view. The wall spans the main-axis arc at full tube circumference.
        let tau = std::f64::consts::TAU;
        let (lo, hi) = (std::f64::consts::FRAC_PI_2, std::f64::consts::PI);
        let mut b = BodyBuilder::new();
        let mut loops = Vec::new();
        for angle in [lo, hi] {
            let center = Point3::new(20.0 * angle.cos(), 20.0 * angle.sin(), 0.0);
            let radial = nalgebra::Vector3::new(angle.cos(), angle.sin(), 0.0);
            let circle =
                ocad_geom::Circle3::try_new(center, radial, nalgebra::Vector3::z(), 5.0).unwrap();
            let v = b.add_vertex(center + radial * 5.0);
            let edge = b
                .add_edge(Curve3::Circle(circle), (0.0, tau), v, v, &tols())
                .unwrap();
            loops.push(Loop {
                uses: vec![EdgeUse {
                    edge,
                    sense: Sense::Forward,
                }],
            });
        }
        let torus = ocad_geom::Torus::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            nalgebra::Vector3::z(),
            20.0,
            5.0,
        )
        .unwrap();
        let face = b
            .add_face(Surface::Torus(torus), true, loops, &tols())
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.05, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        // r * arc * R * full tube circumference.
        let exact = 5.0 * (hi - lo) * 20.0 * tau;
        assert!(
            (area - exact).abs() / exact < 0.02,
            "area {area} exact {exact}"
        );
    }

    #[test]
    fn torus_half_band_winding_loops_mesh() {
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(25.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(15.0, 0.0, 0.0));
        let outer = circle_edge(&mut b, Point3::origin(), 25.0, v0);
        let inner = circle_edge(&mut b, Point3::origin(), 15.0, v1);
        let torus = ocad_geom::Torus::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            nalgebra::Vector3::z(),
            20.0,
            5.0,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Torus(torus),
                true,
                vec![
                    Loop {
                        uses: vec![EdgeUse {
                            edge: outer,
                            sense: Sense::Forward,
                        }],
                    },
                    Loop {
                        uses: vec![EdgeUse {
                            edge: inner,
                            sense: Sense::Reversed,
                        }],
                    },
                ],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        let exact = 2.0 * std::f64::consts::PI.powi(2) * 20.0 * 5.0;
        assert!(
            (area - exact).abs() / exact < 0.02,
            "area {area} exact {exact}"
        );
    }

    #[test]
    fn revolution_surface_cylinder_band_meshes() {
        let mut b = BodyBuilder::new();
        let radius = 2.0;
        let height = 3.0;
        let v0 = b.add_vertex(Point3::new(radius, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(radius, 0.0, height));
        let bottom = circle_edge(&mut b, Point3::origin(), radius, v0);
        let top = circle_edge(&mut b, Point3::new(0.0, 0.0, height), radius, v1);
        let basis = Curve3::Line(
            Line3::try_new(Point3::new(radius, 0.0, 0.0), nalgebra::Vector3::z()).unwrap(),
        );
        let rev =
            ocad_brep::RevolutionSurface::try_new(basis, Point3::origin(), nalgebra::Vector3::z())
                .unwrap();
        let face = b
            .add_face(
                Surface::Revolution(rev),
                true,
                vec![
                    Loop {
                        uses: vec![EdgeUse {
                            edge: bottom,
                            sense: Sense::Forward,
                        }],
                    },
                    Loop {
                        uses: vec![EdgeUse {
                            edge: top,
                            sense: Sense::Reversed,
                        }],
                    },
                ],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.05, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        let exact = 2.0 * std::f64::consts::PI * radius * height;
        assert!(
            (area - exact).abs() / exact < 0.01,
            "area {area} exact {exact}"
        );
    }

    #[test]
    fn extrusion_surface_planar_face_meshes() {
        let mut b = BodyBuilder::new();
        // Build an extrusion of the x-line along y; the parallelogram domain is
        // bounded by two parallel x-lines and two y-extrusion edges.
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let v2 = b.add_vertex(Point3::new(2.0, 3.0, 0.0));
        let v3 = b.add_vertex(Point3::new(0.0, 3.0, 0.0));
        let bottom = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(0.0, 0.0, 0.0), nalgebra::Vector3::x()).unwrap(),
                ),
                (0.0, 2.0),
                v0,
                v1,
                &tols(),
            )
            .unwrap();
        let right = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(2.0, 0.0, 0.0), nalgebra::Vector3::y()).unwrap(),
                ),
                (0.0, 3.0),
                v1,
                v2,
                &tols(),
            )
            .unwrap();
        let top = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(2.0, 3.0, 0.0), -nalgebra::Vector3::x()).unwrap(),
                ),
                (0.0, 2.0),
                v2,
                v3,
                &tols(),
            )
            .unwrap();
        let left = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(0.0, 3.0, 0.0), -nalgebra::Vector3::y()).unwrap(),
                ),
                (0.0, 3.0),
                v3,
                v0,
                &tols(),
            )
            .unwrap();
        let basis = Curve3::Line(Line3::try_new(Point3::origin(), nalgebra::Vector3::x()).unwrap());
        let ext = ocad_brep::ExtrusionSurface::try_new(basis, nalgebra::Vector3::y()).unwrap();
        let face = b
            .add_face(
                Surface::Extrusion(ext),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: bottom,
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
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        assert!((area - 6.0).abs() < 0.1, "area {area}");
    }

    #[test]
    fn curved_bspline_patch_meshes_and_normals_point_outward() {
        let surf = ocad_geom::BSplineSurface::try_new(
            2,
            1,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            vec![
                nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                nalgebra::Vector4::new(0.5, 0.0, 0.25, 1.0),
                nalgebra::Vector4::new(1.0, 0.0, 0.0, 1.0),
                nalgebra::Vector4::new(0.0, 1.0, 0.0, 1.0),
                nalgebra::Vector4::new(0.5, 1.0, 0.25, 1.0),
                nalgebra::Vector4::new(1.0, 1.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let mut b = BodyBuilder::new();
        let v00 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v10 = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v11 = b.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let v01 = b.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let e0 = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::origin(), nalgebra::Vector3::y()).unwrap()),
                (0.0, 1.0),
                v00,
                v01,
                &tols(),
            )
            .unwrap();
        let e1 = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(1.0, 0.0, 0.0), nalgebra::Vector3::y()).unwrap(),
                ),
                (0.0, 1.0),
                v10,
                v11,
                &tols(),
            )
            .unwrap();
        let arc_curve = ocad_geom::BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                nalgebra::Vector4::new(0.5, 0.0, 0.25, 1.0),
                nalgebra::Vector4::new(1.0, 0.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let arc_curve_top = ocad_geom::BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                nalgebra::Vector4::new(0.0, 1.0, 0.0, 1.0),
                nalgebra::Vector4::new(0.5, 1.0, 0.25, 1.0),
                nalgebra::Vector4::new(1.0, 1.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let e2 = b
            .add_edge(Curve3::Spline(arc_curve), (0.0, 1.0), v00, v10, &tols())
            .unwrap();
        let e3 = b
            .add_edge(Curve3::Spline(arc_curve_top), (0.0, 1.0), v01, v11, &tols())
            .unwrap();
        let face = b
            .add_face(
                Surface::Spline(surf),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e0,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e3,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e1,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e2,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.02, 0.4)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        assert!(mesh.face_triangle_count(face) > 2);
        let area = area_of(&mesh, face);
        assert!(area > 1.0 && area < 1.2, "area {area}");
        let mid = mesh.normals.iter().find(|n| n[0][2] > 0.8);
        assert!(
            mid.is_some(),
            "no upward normal in {:?}",
            &mesh.normals[..mesh.normals.len().min(3)]
        );
    }

    #[test]
    fn a_bspline_sheet_with_a_collapsed_pole_edge_meshes_without_chasing_noise_normals() {
        // A quadratic patch whose u = 0 control column collapses to one
        // point far from the origin: along that pole edge the v partial
        // derivative is zero, so the surface normal there is only the
        // rounding residue of the derivative formula. The reference's face
        // mesher skips degenerate triangles and drops the angular check
        // where no normal exists; without both guards refinement splits
        // toward the pole corner until the deterministic work limit.
        let apex = Point3::new(100.0, 200.0, 300.0);
        let e0 = Point3::new(101.0, 200.0, 300.0);
        let e1 = Point3::new(100.0, 202.0, 296.0);
        let mid0 = Point3::new(100.5, 200.0, 300.0);
        let mid1 = Point3::new(100.0, 201.0, 298.0);
        let uv_mid = Point3::new(100.5, 201.0, 298.0);
        let bulge = Point3::new(100.25, 200.5, 299.0);
        let c = |p: Point3<f64>| nalgebra::Vector4::new(p.x, p.y, p.z, 1.0);
        let surf = ocad_geom::BSplineSurface::try_new(
            2,
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                c(apex),
                c(mid0),
                c(e0),
                c(apex),
                c(bulge),
                c(uv_mid),
                c(apex),
                c(mid1),
                c(e1),
            ],
        )
        .unwrap();
        let mut b = BodyBuilder::new();
        let va = b.add_vertex(apex);
        let v0 = b.add_vertex(e0);
        let v1 = b.add_vertex(e1);
        let line = |b: &mut BodyBuilder, from: Point3<f64>, to: Point3<f64>, a, c| {
            let d = (to - from).norm();
            let dir = (to - from) / d;
            b.add_edge(
                Curve3::Line(Line3::try_new(from, dir).unwrap()),
                (0.0, d),
                a,
                c,
                &tols(),
            )
            .unwrap()
        };
        let e_bottom = line(&mut b, apex, e0, va, v0);
        let e_side = line(&mut b, e0, e1, v0, v1);
        let e_top = line(&mut b, e1, apex, v1, va);
        let e_pole = b.add_degenerated_edge(va, &tols()).unwrap();
        let face = b
            .add_face(
                Surface::Spline(surf),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_bottom,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_side,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_top,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_pole,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.02, 0.4)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let entry = mesh.faces.iter().find(|f| f.face == face).unwrap();
        assert!(
            entry.count > 0 && entry.count <= 200,
            "triangle count {}",
            entry.count
        );
        let mut smallest = f64::INFINITY;
        for tri in &mesh.triangles[entry.start..entry.start + entry.count] {
            for k in 0..3 {
                let a = Point3::from(mesh.vertices[tri[k] as usize]);
                let d = Point3::from(mesh.vertices[tri[(k + 1) % 3] as usize]);
                smallest = smallest.min((a - d).norm());
            }
        }
        assert!(
            smallest > 1e-3,
            "refinement chased the pole corner down to a {smallest} mm edge"
        );
    }

    /// A planar face whose top edge carries a pcurve whose parameter-plane
    /// image wanders back over its own outgoing branch: an arch out, a jump
    /// back, and a return that genuinely crosses the arch. No amount of
    /// halving parts the branches, so the shared-sample rounds refine the
    /// edge until the guards stop them and the face is then refused. This is
    /// the shape of folded pcurve data the refinement exists for; the
    /// converging variant (a fold the halving can part) is covered by the
    /// corpus's freeform panel at all four tolerances.
    fn crossed_pcurve_body() -> (Body, ocad_topo::EdgeId) {
        let surface = Surface::Plane(
            ocad_geom::Plane::try_new(
                Point3::origin(),
                nalgebra::Vector3::x(),
                nalgebra::Vector3::y(),
            )
            .unwrap(),
        );
        // The carrier stays subdividable: a shallow circular arc in the
        // plane, chord 6, radius 8.
        let center_y = (8.0f64 * 8.0 - 3.0 * 3.0).sqrt();
        let arc = Curve3::Circle(
            ocad_geom::Circle3::try_new(
                Point3::new(3.0, center_y, 0.0),
                nalgebra::Vector3::x(),
                nalgebra::Vector3::y(),
                8.0,
            )
            .unwrap(),
        );
        let t_start = (-center_y).atan2(-3.0);
        let t_end = (-center_y).atan2(3.0);
        // The pcurve is evaluated at the edge's own parameters, so its knot
        // vector spans the arc's angular range, and its image starts and
        // ends at the face's corner UVs. A degree-one trace is its own
        // control polygon: the crossing below is exact, not a sampling
        // artifact.
        let step = (t_end - t_start) / 4.0;
        let trace = |controls: [nalgebra::Vector4<f64>; 5]| {
            ocad_geom::Curve2::Spline(
                ocad_geom::BSplineCurve::try_new(
                    1,
                    vec![
                        t_start,
                        t_start,
                        t_start + step,
                        t_start + 2.0 * step,
                        t_start + 3.0 * step,
                        t_end,
                        t_end,
                    ],
                    controls.to_vec(),
                )
                .unwrap(),
            )
        };
        let v4 = |x: f64, y: f64| nalgebra::Vector4::new(x, y, 0.0, 1.0);
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(6.0, 0.0, 0.0));
        let top = b.add_edge(arc, (t_start, t_end), v0, v1, &tols()).unwrap();
        let bottom = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(6.0, 0.0, 0.0), -nalgebra::Vector3::x()).unwrap(),
                ),
                (0.0, 6.0),
                v1,
                v0,
                &tols(),
            )
            .unwrap();
        let face = b
            .add_face(
                surface,
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: top,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: bottom,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        // Out along an arch dipping to 0.3, a jump back, and a return that
        // crosses the arch's span: the branches part only by splitting.
        b.add_face_pcurve(
            face,
            top,
            trace([
                v4(0.0, 0.0),
                v4(2.0, 1.0),
                v4(1.9, 0.8),
                v4(-1.0, 0.6),
                v4(6.0, 0.0),
            ]),
            (t_start, t_end),
        )
        .unwrap();
        (b.build(), top)
    }

    #[test]
    fn a_truly_crossing_pcurve_refines_the_shared_edge_then_the_face_refuses() {
        let (body, top) = crossed_pcurve_body();
        // Deflection 0.1 samples the arc at exactly the trace's knots, so
        // the coarse boundary already shows the crossing.
        let params = TessellationParams::new(0.1, 0.5);
        let initial = body
            .edge(top)
            .map(|g| {
                edge::sample_parameters(&g.curve, g.range, &params, &CancelToken::never())
                    .unwrap()
                    .len()
            })
            .unwrap();
        let mesh = tessellate_body(&body, &params).unwrap();
        assert_eq!(mesh.errors.len(), 1, "{:?}", mesh.errors);
        assert_eq!(mesh.errors[0].face, FaceId(0));
        assert_eq!(mesh.errors[0].reason, TessError::CrossedBoundary);
        // The rounds refined the shared edge before the face was refused:
        // every incident face would have consumed the same samples.
        let refined = mesh
            .edges
            .iter()
            .find(|e| e.edge == top)
            .map(|e| e.points.len())
            .unwrap();
        assert!(
            refined > initial,
            "top edge not refined: {refined} <= initial {initial}"
        );
    }

    #[test]
    fn a_boundary_still_crossing_after_the_rounds_is_split() {
        // A planar body with one straight edge; the loop below is hand-built
        // and its third chord crosses the first: a genuine boundary crossing
        // that halving cannot part.
        let mut b = BodyBuilder::new();
        let va = b.add_vertex(Point3::origin());
        let vb = b.add_vertex(Point3::new(6.0, 0.0, 0.0));
        b.add_edge(
            Curve3::Line(Line3::try_new(Point3::origin(), nalgebra::Vector3::x()).unwrap()),
            (0.0, 6.0),
            va,
            vb,
            &tols(),
        )
        .unwrap();
        let body = b.build();
        let surface = Surface::Plane(
            ocad_geom::Plane::try_new(
                Point3::origin(),
                nalgebra::Vector3::x(),
                nalgebra::Vector3::y(),
            )
            .unwrap(),
        );
        let eval = SurfaceEval::new(&surface);
        let mk = |x: f64, y: f64, t: f64| FaceNode {
            uv: nalgebra::Vector2::new(x, y),
            gid: 0,
            pos: Point3::new(x, y, 0.0),
            source: Some((0, t)),
            normal: None,
        };
        let mut pool = face::FacePoints::new(&[]);
        let mut nodes = vec![
            mk(0.0, 0.0, 0.0),
            mk(4.0, 1.0, 0.25),
            mk(4.0, 2.0, 0.5),
            mk(1.0, 0.1, 0.75),
        ];
        let outcome =
            face::uncross_loop(&body, &eval, &mut nodes, &mut pool, &CancelToken::never())
                .expect("a hand-built crossing loop still splits");
        assert!(matches!(outcome, UncrossOutcome::Split(_, _)));
        // The rounds subdivided the crossing chords before splitting.
        assert!(nodes.len() > 4, "nodes {}", nodes.len());
    }

    /// A cylindrical-wall arc edge from parameter angle `from` to `to`. The
    /// y-mirrored frame flips the walk direction the reference's negative-y
    /// fixtures exercise.
    #[allow(clippy::too_many_arguments)]
    fn wall_arc_edge(
        b: &mut BodyBuilder,
        center: Point3<f64>,
        radius: f64,
        flip_y: bool,
        from: f64,
        to: f64,
        va: ocad_topo::VertexId,
        vb: ocad_topo::VertexId,
    ) -> ocad_topo::EdgeId {
        let y = if flip_y {
            -nalgebra::Vector3::y()
        } else {
            nalgebra::Vector3::y()
        };
        let circle = Circle3::try_new(center, nalgebra::Vector3::x(), y, radius).unwrap();
        b.add_edge(Curve3::Circle(circle), (from, to), va, vb, &tols())
            .unwrap()
    }

    /// A wall generatrix edge from z=`z0` to z=`z1` at parameter angle `u`.
    #[allow(clippy::too_many_arguments)]
    fn wall_line_edge(
        b: &mut BodyBuilder,
        radius: f64,
        flip_y: bool,
        u: f64,
        z0: f64,
        z1: f64,
        va: ocad_topo::VertexId,
        vb: ocad_topo::VertexId,
    ) -> ocad_topo::EdgeId {
        let y = if flip_y { -1.0 } else { 1.0 };
        let p0 = Point3::new(radius * u.cos(), y * radius * u.sin(), z0);
        let p1 = Point3::new(radius * u.cos(), y * radius * u.sin(), z1);
        let line = Line3::try_new(p0, (p1 - p0).normalize()).unwrap();
        b.add_edge(Curve3::Line(line), (0.0, (z1 - z0).abs()), va, vb, &tols())
            .unwrap()
    }

    /// A vertex on the cylinder wall at parameter angle `u`, height `z`.
    fn wall_vertex(
        b: &mut BodyBuilder,
        radius: f64,
        flip_y: bool,
        u: f64,
        z: f64,
    ) -> ocad_topo::VertexId {
        let y = if flip_y { -1.0 } else { 1.0 };
        b.add_vertex(Point3::new(radius * u.cos(), y * radius * u.sin(), z))
    }

    /// Builds a cylindrical band face (radius `r`, z from 0 to `h`) whose two
    /// boundary loops each wind one whole period: the bottom loop walked
    /// forward from the bottom circle's phase `bottom_at`, the top loop walked
    /// forward or reversed from `top_at` — the seam-split circuit pair of the
    /// NIST thread parts, including the phase-offset pairing where the two
    /// loops start half a turn apart. An optional rectangular wall hole
    /// centered at (`hole_u`, `hole_v`) with half-sizes (`hole_du`, `hole_dv`)
    /// makes the face a band pair with a hole. Returns the body, the face and
    /// the exact wall area.
    #[allow(clippy::type_complexity)]
    fn band_pair_body(
        r: f64,
        h: f64,
        flip_y: bool,
        bottom_at: f64,
        top_at: f64,
        top_forward: bool,
        hole: Option<(f64, f64, f64, f64)>,
    ) -> (Body, ocad_topo::FaceId, f64) {
        let tau = std::f64::consts::TAU;
        let mut b = BodyBuilder::new();
        let vb0 = wall_vertex(&mut b, r, flip_y, bottom_at, 0.0);
        let bottom = wall_arc_edge(
            &mut b,
            Point3::origin(),
            r,
            flip_y,
            bottom_at,
            bottom_at + tau,
            vb0,
            vb0,
        );
        let vc0 = wall_vertex(&mut b, r, flip_y, top_at, h);
        let top = wall_arc_edge(
            &mut b,
            Point3::new(0.0, 0.0, h),
            r,
            flip_y,
            top_at,
            top_at + tau,
            vc0,
            vc0,
        );
        let mut loops = vec![
            Loop {
                uses: vec![EdgeUse {
                    edge: bottom,
                    sense: Sense::Forward,
                }],
            },
            Loop {
                uses: vec![EdgeUse {
                    edge: top,
                    sense: if top_forward {
                        Sense::Forward
                    } else {
                        Sense::Reversed
                    },
                }],
            },
        ];
        let mut exact = tau * r * h;
        if let Some((u0, v0, du, dv)) = hole {
            let ha = wall_vertex(&mut b, r, flip_y, u0 - du, v0 - dv);
            let hb = wall_vertex(&mut b, r, flip_y, u0 + du, v0 - dv);
            let hc = wall_vertex(&mut b, r, flip_y, u0 + du, v0 + dv);
            let hd = wall_vertex(&mut b, r, flip_y, u0 - du, v0 + dv);
            let arc_lo = wall_arc_edge(
                &mut b,
                Point3::new(0.0, 0.0, v0 - dv),
                r,
                flip_y,
                u0 - du,
                u0 + du,
                ha,
                hb,
            );
            let arc_hi = wall_arc_edge(
                &mut b,
                Point3::new(0.0, 0.0, v0 + dv),
                r,
                flip_y,
                u0 - du,
                u0 + du,
                hd,
                hc,
            );
            let line_lo = wall_line_edge(&mut b, r, flip_y, u0 + du, v0 - dv, v0 + dv, hb, hc);
            let line_hi = wall_line_edge(&mut b, r, flip_y, u0 - du, v0 - dv, v0 + dv, ha, hd);
            loops.push(Loop {
                uses: vec![
                    EdgeUse {
                        edge: arc_lo,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: line_lo,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: arc_hi,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: line_hi,
                        sense: Sense::Reversed,
                    },
                ],
            });
            exact -= 2.0 * du * r * (2.0 * dv);
        }
        let frame_y = if flip_y {
            -nalgebra::Vector3::y()
        } else {
            nalgebra::Vector3::y()
        };
        let cyl = Cylinder::try_new(
            Point3::origin(),
            nalgebra::Vector3::z(),
            nalgebra::Vector3::x(),
            frame_y,
            r,
        )
        .unwrap();
        let face = b
            .add_face(Surface::Cylinder(cyl), true, loops, &tols())
            .unwrap();
        let body = b.build();
        (body, face, exact)
    }

    fn assert_band_pair_meshes(
        flip_y: bool,
        bottom_at: f64,
        top_at: f64,
        top_forward: bool,
        hole: Option<(f64, f64, f64, f64)>,
    ) {
        let (body, face, exact) =
            band_pair_body(6.0, 10.0, flip_y, bottom_at, top_at, top_forward, hole);
        let mesh = tessellate_body(&body, &TessellationParams::new(0.05, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        assert!(
            (area - exact).abs() / exact < 0.02,
            "area {area} exact {exact}"
        );
        if let Some(hole) = hole {
            assert_hole_cut(&mesh, face, flip_y, hole);
        }
    }

    #[test]
    fn opposite_winding_band_pair_meshes() {
        // The NIST seam-split circuit pair: both loops start at the seam
        // split, the top loop wound against the bottom one.
        assert_band_pair_meshes(
            false,
            std::f64::consts::PI,
            std::f64::consts::PI,
            false,
            None,
        );
    }

    #[test]
    fn opposite_winding_band_pair_meshes_mirrored() {
        assert_band_pair_meshes(
            true,
            std::f64::consts::PI,
            std::f64::consts::PI,
            false,
            None,
        );
    }

    #[test]
    fn phase_offset_band_pair_meshes() {
        // The stc_06 pairing: the loops' walks start half a turn apart, so no
        // whole-period shift puts the upper set inside the lower's window; the
        // window's phase comes from the lower loop and the upper samples are
        // re-imaged into it.
        assert_band_pair_meshes(
            false,
            std::f64::consts::FRAC_PI_2,
            std::f64::consts::PI + std::f64::consts::FRAC_PI_2,
            false,
            None,
        );
    }

    #[test]
    fn phase_offset_band_pair_meshes_mirrored() {
        assert_band_pair_meshes(
            true,
            std::f64::consts::FRAC_PI_2,
            std::f64::consts::PI + std::f64::consts::FRAC_PI_2,
            false,
            None,
        );
    }

    #[test]
    fn opposite_winding_band_pair_with_hole_meshes() {
        // The ftc_10 pairing: the band pair carries a regular closed hole.
        assert_band_pair_meshes(
            false,
            std::f64::consts::PI,
            std::f64::consts::PI,
            false,
            Some((2.0 * std::f64::consts::PI, 5.0, 0.4, 2.0)),
        );
    }

    #[test]
    fn same_winding_band_pair_with_hole_meshes() {
        // The stc_10 pairing: both loops wind the same way.
        assert_band_pair_meshes(
            false,
            0.0,
            0.0,
            true,
            Some((std::f64::consts::PI, 5.0, 0.4, 2.0)),
        );
    }

    #[test]
    fn same_winding_band_pair_with_hole_meshes_mirrored() {
        assert_band_pair_meshes(
            true,
            0.0,
            0.0,
            true,
            Some((std::f64::consts::PI, 5.0, 0.4, 2.0)),
        );
    }

    #[test]
    fn interior_hole_stays_inside_the_band_window() {
        // The stc_10 drilled wall: the hole sits at 3*pi/2 while the band's
        // window starts at 0. Shifting the hole by whole periods toward the
        // window's start puts it outside the window, where nothing bounds
        // its orientation and the fill covers the physical bore; the hole
        // must stay where it fits.
        assert_band_pair_meshes(
            false,
            0.0,
            0.0,
            false,
            Some((3.0 * std::f64::consts::FRAC_PI_2, 5.0, 0.4, 2.0)),
        );
    }

    #[test]
    fn interior_hole_stays_inside_the_band_window_mirrored() {
        assert_band_pair_meshes(
            true,
            0.0,
            0.0,
            false,
            Some((3.0 * std::f64::consts::FRAC_PI_2, 5.0, 0.4, 2.0)),
        );
    }

    /// Builds the stc_06 thread-tooth wall: a cylindrical band whose lower
    /// loop is a full circle at z=0 and whose upper loop winds one whole
    /// period while stepping across two z levels (two partial circles joined
    /// by wall generatrices), its walk starting half a turn off the lower
    /// loop's phase. Returns the body, the face and the exact wall area.
    fn stepped_band_pair_body(r: f64, flip_y: bool) -> (Body, ocad_topo::FaceId, f64) {
        let tau = std::f64::consts::TAU;
        let bottom_at = std::f64::consts::FRAC_PI_2;
        let v1 = 12.7_f64;
        let v2 = 38.1_f64;
        let g1 = 1.445_f64;
        let g2 = tau - g1;
        let mut b = BodyBuilder::new();
        let vb0 = wall_vertex(&mut b, r, flip_y, bottom_at, 0.0);
        let bottom = wall_arc_edge(
            &mut b,
            Point3::origin(),
            r,
            flip_y,
            bottom_at,
            bottom_at + tau,
            vb0,
            vb0,
        );
        let a_a0 = wall_vertex(&mut b, r, flip_y, g1, v1);
        let a_a1 = wall_vertex(&mut b, r, flip_y, g2, v1);
        let a_b0 = wall_vertex(&mut b, r, flip_y, -g1, v2);
        let a_b1 = wall_vertex(&mut b, r, flip_y, g1, v2);
        let arc_a = wall_arc_edge(
            &mut b,
            Point3::new(0.0, 0.0, v1),
            r,
            flip_y,
            g1,
            g2,
            a_a0,
            a_a1,
        );
        let gen_a = wall_line_edge(&mut b, r, flip_y, g1, v1, v2, a_a0, a_b1);
        let arc_b = wall_arc_edge(
            &mut b,
            Point3::new(0.0, 0.0, v2),
            r,
            flip_y,
            -g1,
            g1,
            a_b0,
            a_b1,
        );
        let gen_b = wall_line_edge(&mut b, r, flip_y, -g1, v2, v1, a_b0, a_a1);
        let face = b
            .add_face(
                Surface::Cylinder(
                    Cylinder::try_new(
                        Point3::origin(),
                        nalgebra::Vector3::z(),
                        nalgebra::Vector3::x(),
                        if flip_y {
                            -nalgebra::Vector3::y()
                        } else {
                            nalgebra::Vector3::y()
                        },
                        r,
                    )
                    .unwrap(),
                ),
                true,
                vec![
                    Loop {
                        uses: vec![EdgeUse {
                            edge: bottom,
                            sense: Sense::Forward,
                        }],
                    },
                    Loop {
                        uses: vec![
                            EdgeUse {
                                edge: arc_a,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: gen_a,
                                sense: Sense::Forward,
                            },
                            EdgeUse {
                                edge: arc_b,
                                sense: Sense::Reversed,
                            },
                            EdgeUse {
                                edge: gen_b,
                                sense: Sense::Forward,
                            },
                        ],
                    },
                ],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        // Window [pi/2, pi/2 + 2*pi]: the raw -g1 generatrix images to
        // tau - g1, and the raw g1 run below pi/2 images one period up, so
        // the wall rises to v1, then to v2, then back down to v1.
        let window_lo = bottom_at;
        let up_to_v2 = tau - g1;
        let down_at = g1 + tau;
        let exact = r
            * ((up_to_v2 - window_lo) * v1
                + (down_at - up_to_v2) * v2
                + (window_lo + tau - down_at) * v1);
        (body, face, exact)
    }

    #[test]
    fn stepped_winding_band_pair_meshes() {
        let (body, face, exact) = stepped_band_pair_body(6.0, false);
        let mesh = tessellate_body(&body, &TessellationParams::new(0.05, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        assert!(
            (area - exact).abs() / exact < 0.02,
            "area {area} exact {exact}"
        );
        assert_stepped_profile(&mesh, face, false);
    }

    #[test]
    fn stepped_winding_band_pair_meshes_mirrored() {
        let (body, face, exact) = stepped_band_pair_body(6.0, true);
        let mesh = tessellate_body(&body, &TessellationParams::new(0.05, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        assert!(
            (area - exact).abs() / exact < 0.02,
            "area {area} exact {exact}"
        );
        assert_stepped_profile(&mesh, face, true);
    }

    #[test]
    fn cancellable_tessellation_stops_at_its_next_poll_and_matches_the_plain_run() {
        let (body, _) = unit_square_face();
        let params = TessellationParams::new(0.1, 0.5);
        let plain = tessellate_body(&body, &params).unwrap();
        let live = CancelToken::new();
        assert_eq!(
            tessellate_body_cancellable(&body, &params, &live).unwrap(),
            plain
        );
        let canceled = CancelToken::new();
        canceled.cancel();
        assert_eq!(
            tessellate_body_cancellable(&body, &params, &canceled),
            Err(TessError::Canceled)
        );
        let mid = CancelToken::new();
        mid.cancel_after(5);
        assert_eq!(
            tessellate_body_cancellable(&body, &params, &mid),
            Err(TessError::Canceled)
        );
        let probe = CancelToken::new();
        assert_eq!(
            tessellate_body_cancellable(&body, &params, &probe).unwrap(),
            plain
        );
        let polls = probe.poll_count();
        assert!(polls > 0);
        for cut in 1..=polls {
            let token = CancelToken::new();
            token.cancel_after(cut);
            assert_eq!(
                tessellate_body_cancellable(&body, &params, &token),
                Err(TessError::Canceled),
                "cancel at poll {cut} of {polls}"
            );
        }
    }

    #[test]
    fn lod_selector_picks_finest_to_coarsest_with_a_hysteresis_band() {
        let plan = TessellationPlan::new(
            PrototypeId::new(7),
            [
                TessellationParams::new(0.1, 0.5),
                TessellationParams::new(0.0125, 0.5),
                TessellationParams::new(0.5, 0.5),
                TessellationParams::new(0.0125, 0.5),
            ],
        );
        let deflections: Vec<f64> = plan
            .levels()
            .iter()
            .map(|level| level.linear_deflection)
            .collect();
        assert_eq!(deflections, vec![0.0125, 0.1, 0.5]);
        assert_eq!(plan.prototype(), PrototypeId::new(7));
        assert_eq!(plan.level(1).map(|p| p.linear_deflection), Some(0.1));
        assert_eq!(plan.level(3), None);
        let selector = LodSelector::default();
        // 0.1 mm at 5 px/mm is 0.5 px: coarsen from the finest with headroom.
        assert_eq!(selector.select(&plan, 1.0, 5.0, 0), 1);
        // 0.1 mm at 10 px/mm is exactly 1 px: the dead band keeps level 0.
        assert_eq!(selector.select(&plan, 1.0, 10.0, 0), 0);
        assert_eq!(selector.select(&plan, 1.0, 10.0, 1), 1);
        // 0.5 mm at 1.5 px/mm is 0.75 px, inside the coarsening band.
        assert_eq!(selector.select(&plan, 1.0, 1.5, 0), 2);
        // Refining back needs the current error to clear the dead band.
        assert_eq!(selector.select(&plan, 1.0, 20.0, 1), 0);
        assert_eq!(selector.select(&plan, 1.0, 10.0, 1), 1);
        // An instance scale multiplies the projected error.
        assert_eq!(selector.select(&plan, 2.0, 5.0, 0), 0);
        assert_eq!(selector.select(&plan, 1.0, 0.0, 2), 0);
        let empty = TessellationPlan::new(PrototypeId::new(8), []);
        assert!(empty.is_empty());
        assert_eq!(selector.select(&empty, 1.0, 1.0, 0), 0);
    }

    #[test]
    fn cache_shares_prototypes_across_instances_and_separates_precision_levels() {
        let (body, _) = unit_square_face();
        let plan = TessellationPlan::new(
            PrototypeId::new(1),
            [
                TessellationParams::new(0.01, 0.5),
                TessellationParams::new(0.2, 0.5),
            ],
        );
        let mut cache = TessellationCache::new();
        assert!(cache.is_empty());
        let cancel = CancelToken::new();
        let fine = cache.mesh_at_level(&plan, 0, &body, &cancel).unwrap();
        let fine_again = cache.mesh_at_level(&plan, 0, &body, &cancel).unwrap();
        assert!(std::sync::Arc::ptr_eq(&fine, &fine_again));
        assert_eq!(
            cache.stats(),
            CacheStats {
                hits: 1,
                misses: 1,
                evictions: 0
            }
        );
        assert!(cache.contains(plan.prototype(), plan.level(0).unwrap()));
        let coarse = cache.mesh_at_level(&plan, 1, &body, &cancel).unwrap();
        assert!(!std::sync::Arc::ptr_eq(&fine, &coarse));
        assert_eq!(
            cache.stats(),
            CacheStats {
                hits: 1,
                misses: 2,
                evictions: 0
            }
        );
        assert_eq!(cache.len(), 2);
        assert_eq!(
            cache.mesh_at_level(&plan, 2, &body, &cancel).unwrap_err(),
            TessError::InvalidLevel
        );
        let looked_up = cache.get(plan.prototype(), plan.level(0).unwrap()).unwrap();
        assert!(std::sync::Arc::ptr_eq(&looked_up, &fine));
        assert_eq!(
            cache.stats(),
            CacheStats {
                hits: 2,
                misses: 2,
                evictions: 0
            }
        );
        assert!(
            cache
                .get(PrototypeId::new(9), plan.level(0).unwrap())
                .is_none()
        );
        assert_eq!(cache.remove_prototype(PrototypeId::new(1)), 2);
        assert!(cache.is_empty());
        let bad = TessellationParams::new(0.0, 0.5);
        assert_eq!(
            cache
                .mesh(PrototypeId::new(2), &body, &bad, &cancel)
                .unwrap_err(),
            TessError::InvalidParameter("linear deflection")
        );
        let rebuilt = cache.mesh_at_level(&plan, 0, &body, &cancel).unwrap();
        assert_eq!(cache.stats().misses, 3);
        assert_eq!(cache.clear(), 1);
        let rebuilt_again = cache.mesh_at_level(&plan, 0, &body, &cancel).unwrap();
        assert_eq!(cache.stats().misses, 4);
        assert!(!std::sync::Arc::ptr_eq(&rebuilt, &rebuilt_again));
        assert_eq!(*rebuilt, *rebuilt_again);
        let stored = cache
            .insert(
                PrototypeId::new(3),
                &TessellationParams::new(0.2, 0.5),
                std::sync::Arc::clone(&rebuilt_again),
            )
            .unwrap();
        assert!(stored.is_none());
        assert_eq!(
            cache.remove(PrototypeId::new(3), &plan.level(1).copied().unwrap()),
            Some(rebuilt_again)
        );
    }

    #[test]
    fn a_batch_processes_requests_in_bounded_slices_and_shares_the_cache() {
        let (body, _) = unit_square_face();
        let fine = TessellationParams::new(0.05, 0.5);
        let coarse = TessellationParams::new(0.25, 0.5);
        let mut cache = TessellationCache::new();
        let requests = [
            TessellationRequest {
                prototype: PrototypeId::new(1),
                body: &body,
                params: fine,
            },
            TessellationRequest {
                prototype: PrototypeId::new(1),
                body: &body,
                params: fine,
            },
            TessellationRequest {
                prototype: PrototypeId::new(1),
                body: &body,
                params: coarse,
            },
            TessellationRequest {
                prototype: PrototypeId::new(2),
                body: &body,
                params: fine,
            },
        ];
        let mut batch = TessellationBatch::new(requests);
        assert_eq!(batch.remaining(), 4);
        let cancel = CancelToken::new();
        let first = batch.step(&mut cache, 2, &cancel).unwrap();
        assert_eq!(first.len(), 2);
        assert!(std::sync::Arc::ptr_eq(&first[0].mesh, &first[1].mesh));
        assert_eq!(batch.remaining(), 2);
        assert_eq!(
            cache.stats(),
            CacheStats {
                hits: 1,
                misses: 1,
                evictions: 0
            }
        );
        let stop = CancelToken::new();
        stop.cancel();
        assert!(matches!(
            batch.step(&mut cache, 1, &stop),
            Err(TessError::Canceled)
        ));
        assert_eq!(batch.remaining(), 2);
        let rest = batch.step(&mut cache, 10, &cancel).unwrap();
        assert_eq!(rest.len(), 2);
        assert!(batch.is_empty());
        assert_eq!(
            cache.stats(),
            CacheStats {
                hits: 1,
                misses: 3,
                evictions: 0
            }
        );

        let bad = TessellationParams::new(-1.0, 0.5);
        let mut failing = TessellationBatch::new([
            TessellationRequest {
                prototype: PrototypeId::new(4),
                body: &body,
                params: bad,
            },
            TessellationRequest {
                prototype: PrototypeId::new(5),
                body: &body,
                params: fine,
            },
        ]);
        assert_eq!(
            failing.step(&mut cache, 2, &cancel).unwrap_err(),
            TessError::InvalidParameter("linear deflection")
        );
        assert_eq!(failing.remaining(), 1);
        assert_eq!(failing.step(&mut cache, 2, &cancel).unwrap().len(), 1);
    }

    #[test]
    fn chunked_mesh_keeps_flat_buffers_and_local_indices_bounded() {
        let (body, face) = unit_square_face();
        let params = TessellationParams::new(0.1, 0.5);
        let mesh = tessellate_body(&body, &params).unwrap();
        let chunked = tessellate_body_chunks(&body, &params, 1).unwrap();
        assert!(chunked.errors.is_empty());
        assert_eq!(chunked.max_triangles, 1);
        assert_eq!(chunked.chunks.len(), 2);
        assert_eq!(chunked.triangle_count(), mesh.triangles.len());
        assert!(!chunked.is_empty());
        let mut edges = Vec::new();
        let mut area = 0.0;
        for chunk in &chunked.chunks {
            assert_eq!(chunk.triangle_count(), 1);
            assert_eq!(chunk.positions.len(), chunk.vertex_count() * 3);
            assert_eq!(chunk.indices.len(), chunk.triangle_count() * 3);
            assert_eq!(chunk.normals.len(), chunk.triangle_count() * 9);
            assert!(
                chunk
                    .indices
                    .iter()
                    .all(|&i| (i as usize) < chunk.vertex_count())
            );
            assert_eq!(chunk.faces.len(), 1);
            assert_eq!(chunk.faces[0].face, face);
            assert_eq!(chunk.faces[0].start, 0);
            assert_eq!(chunk.faces[0].count, 1);
            let point = |index: u32| -> Point3<f64> {
                let at = index as usize * 3;
                Point3::new(
                    chunk.positions[at],
                    chunk.positions[at + 1],
                    chunk.positions[at + 2],
                )
            };
            let a = point(chunk.indices[0]);
            let b = point(chunk.indices[1]);
            let c = point(chunk.indices[2]);
            area += 0.5 * (b - a).cross(&(c - a)).norm();
            for polyline in &chunk.polylines {
                assert!(polyline.start + polyline.count <= chunk.polyline_points.len() / 3);
                edges.push(polyline.edge);
            }
        }
        assert!((area - 4.0).abs() < 1e-9, "area {area}");
        assert_eq!(edges.len(), mesh.edges.len());
        assert_eq!(
            edges,
            vec![
                ocad_topo::EdgeId(0),
                ocad_topo::EdgeId(1),
                ocad_topo::EdgeId(2),
                ocad_topo::EdgeId(3)
            ]
        );
        let polyline_points: usize = mesh.edges.iter().map(|e| e.points.len()).sum();
        let chunk_points: usize = chunked
            .chunks
            .iter()
            .map(|chunk| chunk.polyline_points.len() / 3)
            .sum();
        assert_eq!(chunk_points, polyline_points);
        for chunk in &chunked.chunks {
            for polyline in &chunk.polylines {
                let edge = mesh
                    .edges
                    .iter()
                    .find(|edge| edge.edge == polyline.edge)
                    .unwrap();
                assert_eq!(polyline.count, edge.points.len());
                assert_eq!(polyline.class, edge.class);
                let points = &chunk.polyline_points[polyline.start * 3..];
                for (index, expected) in edge.points.iter().enumerate() {
                    let at = index * 3;
                    assert_eq!(&points[at..at + 3], expected);
                }
            }
        }
        assert_eq!(chunked, tessellate_body_chunks(&body, &params, 1).unwrap());

        let single = chunk_mesh(&body, &mesh, 1024).unwrap();
        assert_eq!(single.chunks.len(), 1);
        let chunk = &single.chunks[0];
        assert_eq!(chunk.triangle_count(), mesh.triangles.len());
        assert_eq!(chunk.faces.len(), 1);
        assert_eq!(chunk.faces[0].count, mesh.triangles.len());
        assert_eq!(chunk.polyline_points.len(), polyline_points * 3);
        assert_eq!(chunk.polylines.len(), mesh.edges.len());
        let flat_normals: Vec<f64> = mesh.normals.iter().flatten().flatten().copied().collect();
        assert_eq!(chunk.normals, flat_normals);
        assert!(matches!(
            chunk_mesh(&body, &mesh, 0),
            Err(TessError::InvalidParameter(_))
        ));
        assert!(matches!(
            tessellate_body_chunks(&body, &params, 0),
            Err(TessError::InvalidParameter(_))
        ));
    }

    #[test]
    fn chunked_mesh_assigns_each_shared_edge_to_one_chunk() {
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let v2 = b.add_vertex(Point3::new(2.0, 2.0, 0.0));
        let v3 = b.add_vertex(Point3::new(0.0, 2.0, 0.0));
        let v4 = b.add_vertex(Point3::new(2.0, 0.0, 2.0));
        let v5 = b.add_vertex(Point3::new(2.0, 2.0, 2.0));
        let add = |b: &mut BodyBuilder,
                   origin: Point3<f64>,
                   dir: nalgebra::Vector3<f64>,
                   len: f64,
                   a,
                   c| {
            let line = Line3::try_new(origin, dir).unwrap();
            b.add_edge(Curve3::Line(line), (0.0, len), a, c, &tols())
                .unwrap()
        };
        let e0 = add(
            &mut b,
            Point3::new(0.0, 0.0, 0.0),
            nalgebra::Vector3::x(),
            2.0,
            v0,
            v1,
        );
        let e1 = add(
            &mut b,
            Point3::new(2.0, 0.0, 0.0),
            nalgebra::Vector3::y(),
            2.0,
            v1,
            v2,
        );
        let e2 = add(
            &mut b,
            Point3::new(2.0, 2.0, 0.0),
            -nalgebra::Vector3::x(),
            2.0,
            v2,
            v3,
        );
        let e3 = add(
            &mut b,
            Point3::new(0.0, 2.0, 0.0),
            -nalgebra::Vector3::y(),
            2.0,
            v3,
            v0,
        );
        let e4 = add(
            &mut b,
            Point3::new(2.0, 0.0, 0.0),
            nalgebra::Vector3::z(),
            2.0,
            v1,
            v4,
        );
        let e5 = add(
            &mut b,
            Point3::new(2.0, 0.0, 2.0),
            nalgebra::Vector3::y(),
            2.0,
            v4,
            v5,
        );
        let e6 = add(
            &mut b,
            Point3::new(2.0, 2.0, 2.0),
            -nalgebra::Vector3::z(),
            2.0,
            v5,
            v2,
        );
        let bottom = b
            .add_face(
                Surface::Plane(
                    Plane::try_new(
                        Point3::origin(),
                        nalgebra::Vector3::x(),
                        nalgebra::Vector3::y(),
                    )
                    .unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e0,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e1,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e2,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e3,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let side = b
            .add_face(
                Surface::Plane(
                    Plane::try_new(
                        Point3::new(2.0, 0.0, 0.0),
                        nalgebra::Vector3::y(),
                        nalgebra::Vector3::z(),
                    )
                    .unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e1,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e6,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e5,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e4,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let params = TessellationParams::new(0.1, 0.5);
        let mesh = tessellate_body(&body, &params).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let chunked = chunk_mesh(&body, &mesh, 2).unwrap();
        assert_eq!(chunked.chunks.len(), 2);
        assert_eq!(chunked.chunks[0].faces.len(), 1);
        assert_eq!(chunked.chunks[0].faces[0].face, bottom);
        assert_eq!(chunked.chunks[1].faces[0].face, side);
        let mut all_edges = Vec::new();
        for chunk in &chunked.chunks {
            for polyline in &chunk.polylines {
                all_edges.push(polyline.edge);
            }
        }
        all_edges.sort_by_key(|edge| edge.0);
        all_edges.dedup();
        assert_eq!(all_edges.len(), mesh.edges.len());
        let shared = chunked.chunks[0]
            .polylines
            .iter()
            .any(|polyline| polyline.edge == e1);
        assert!(shared, "shared edge not in the first face's chunk");
        assert!(
            chunked.chunks[1]
                .polylines
                .iter()
                .all(|polyline| polyline.edge != e1)
        );
    }

    /// Adds a full cylinder side face between `z` and `z + height` at the
    /// given center, returning its face id.
    fn add_cylinder_side_face(
        b: &mut BodyBuilder,
        center: Point3<f64>,
        radius: f64,
        height: f64,
    ) -> FaceId {
        let bottom_center = center;
        let top_center = center + nalgebra::Vector3::z() * height;
        let v0 = b.add_vertex(bottom_center + nalgebra::Vector3::x() * radius);
        let v1 = b.add_vertex(top_center + nalgebra::Vector3::x() * radius);
        let bottom_circle = Circle3::try_new(
            bottom_center,
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let top_circle = Circle3::try_new(
            top_center,
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let bottom = b
            .add_edge(
                Curve3::Circle(bottom_circle),
                (0.0, std::f64::consts::TAU),
                v0,
                v0,
                &tols(),
            )
            .unwrap();
        let top = b
            .add_edge(
                Curve3::Circle(top_circle),
                (0.0, std::f64::consts::TAU),
                v1,
                v1,
                &tols(),
            )
            .unwrap();
        let cylinder = Cylinder::try_new(
            bottom_center,
            nalgebra::Vector3::z(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        b.add_face(
            Surface::Cylinder(cylinder),
            true,
            vec![
                Loop {
                    uses: vec![EdgeUse {
                        edge: bottom,
                        sense: Sense::Forward,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: top,
                        sense: Sense::Reversed,
                    }],
                },
            ],
            &tols(),
        )
        .unwrap()
    }

    #[test]
    fn prepared_face_and_edge_work_items_match_the_serial_mesh_across_threads() {
        let mut b = BodyBuilder::new();
        add_cylinder_side_face(&mut b, Point3::new(-3.0, 0.0, 0.0), 2.0, 3.0);
        add_cylinder_side_face(&mut b, Point3::new(3.0, 0.0, 0.0), 1.5, 2.0);
        let body = b.build();
        let params = TessellationParams::new(0.1, 0.5);
        let serial = tessellate_body(&body, &params).unwrap();
        assert!(serial.errors.is_empty(), "{:?}", serial.errors);

        let cancel = CancelToken::new();
        let prepared = PreparedTessellation::prepare(&body, &params, &cancel).unwrap();
        assert_eq!(prepared.face_count(), 2);
        let outputs = std::thread::scope(|scope| {
            let handles: Vec<_> = (0..prepared.face_count())
                .map(|face| {
                    let prepared = &prepared;
                    let cancel = &cancel;
                    scope.spawn(move || prepared.tessellate_face(face, cancel))
                })
                .collect();
            handles
                .into_iter()
                .map(|handle| handle.join().unwrap())
                .collect::<Vec<_>>()
        });
        assert!(outputs.iter().all(Result::is_ok));
        assert_eq!(outputs[0].as_ref().unwrap().face(), FaceId(0));
        let parallel = prepared.finish(outputs).unwrap();
        assert_eq!(parallel, serial);

        let sampler = EdgeSampler::new(&body, &params).unwrap();
        let edge_count = sampler.edge_count();
        assert_eq!(edge_count, body.topo().len_edges());
        let sampled = std::thread::scope(|scope| {
            let handles: Vec<_> = (0..edge_count)
                .map(|edge| {
                    let sampler = &sampler;
                    let cancel = &cancel;
                    scope.spawn(move || sampler.sample(ocad_topo::EdgeId(edge as u32), cancel))
                })
                .collect();
            handles
                .into_iter()
                .map(|handle| handle.join().unwrap())
                .collect::<Vec<_>>()
        });
        let table = sampled.into_iter().collect::<Result<Vec<_>, _>>().unwrap();
        assert_eq!(
            sample_edge_parameters(&body, ocad_topo::EdgeId(0), &params, &cancel).unwrap(),
            table[0]
        );
        let prepared =
            PreparedTessellation::prepare_with_edge_parameters(&body, &params, table, &cancel)
                .unwrap();
        let outputs = (0..prepared.face_count())
            .map(|face| prepared.tessellate_face(face, &cancel))
            .collect();
        assert_eq!(prepared.finish(outputs).unwrap(), serial);

        let prepared = PreparedTessellation::prepare(&body, &params, &cancel).unwrap();
        let first = prepared.tessellate_face(0, &cancel).unwrap();
        let second = prepared.tessellate_face(1, &cancel).unwrap();
        assert_eq!(
            prepared.finish(vec![Ok(second), Ok(first)]).unwrap_err(),
            TessError::InvalidTaskOutputs
        );
        let prepared = PreparedTessellation::prepare(&body, &params, &cancel).unwrap();
        assert_eq!(
            prepared.finish(Vec::new()).unwrap_err(),
            TessError::InvalidTaskOutputs
        );
        assert_eq!(
            PreparedTessellation::prepare_with_edge_parameters(&body, &params, Vec::new(), &cancel)
                .err(),
            Some(TessError::InvalidParameter("edge parameter table"))
        );
        let cannot_prepare =
            PreparedTessellation::prepare(&body, &TessellationParams::new(0.0, 0.5), &cancel);
        assert_eq!(
            cannot_prepare.err(),
            Some(TessError::InvalidParameter("linear deflection"))
        );
    }

    #[test]
    fn cylinder_silhouette_generators_are_exact_and_clipped_to_the_side() {
        let mut b = BodyBuilder::new();
        let face = add_cylinder_side_face(&mut b, Point3::origin(), 2.0, 3.0);
        let body = b.build();
        let params = SilhouetteParams::new(0.02, 32);
        let cancel = CancelToken::new();
        let curves = silhouette_lines(
            &body,
            &SilhouetteView::Parallel([1.0, 0.0, 0.0]),
            &params,
            &cancel,
        )
        .unwrap();
        assert_eq!(curves.len(), 2, "{curves:?}");
        let total: f64 = curves.iter().map(SilhouetteCurve::length).sum();
        assert!((total - 6.0).abs() < 1e-6, "total length {total}");
        for curve in &curves {
            assert_eq!(curve.face, face);
            assert!(!curve.closed);
            assert_eq!(curve.points.len(), curve.uv.len());
            for point in &curve.points {
                assert!(point[0].abs() < 1e-6, "point {point:?}");
                let radius = (point[0] * point[0] + point[1] * point[1]).sqrt();
                assert!((radius - 2.0).abs() < 1e-6, "radius {radius}");
                assert!((-1e-6..=3.0 + 1e-6).contains(&point[2]));
            }
        }
        let invalid = silhouette_lines(
            &body,
            &SilhouetteView::Parallel([0.0, 0.0, 0.0]),
            &params,
            &cancel,
        );
        assert!(matches!(
            invalid,
            Err(TessError::InvalidParameter("silhouette view direction"))
        ));
        let stopped = CancelToken::new();
        stopped.cancel();
        assert!(matches!(
            silhouette_lines(
                &body,
                &SilhouetteView::Parallel([1.0, 0.0, 0.0]),
                &params,
                &stopped
            ),
            Err(TessError::Canceled)
        ));
        let mid = CancelToken::new();
        mid.cancel_after(5);
        assert!(matches!(
            silhouette_lines(
                &body,
                &SilhouetteView::Parallel([1.0, 0.0, 0.0]),
                &params,
                &mid
            ),
            Err(TessError::Canceled)
        ));
    }

    #[test]
    fn sphere_silhouette_is_the_great_circle_clipped_to_the_face() {
        let mut b = BodyBuilder::new();
        let v = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let eq = circle_edge(&mut b, Point3::origin(), 1.0, v);
        let sphere = ocad_geom::Sphere::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            nalgebra::Vector3::z(),
            1.0,
        )
        .unwrap();
        b.add_face(
            Surface::Sphere(sphere),
            true,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: eq,
                    sense: Sense::Forward,
                }],
            }],
            &tols(),
        )
        .unwrap();
        let body = b.build();
        let params = SilhouetteParams::new(0.02, 32);
        let cancel = CancelToken::new();
        let curves = silhouette_lines(
            &body,
            &SilhouetteView::Parallel([0.0, 1.0, 0.0]),
            &params,
            &cancel,
        )
        .unwrap();
        assert!(!curves.is_empty(), "no sphere silhouette");
        for curve in &curves {
            assert_eq!(curve.points.len(), curve.uv.len());
            for point in &curve.points {
                let norm = (point[0] * point[0] + point[1] * point[1] + point[2] * point[2]).sqrt();
                assert!((norm - 1.0).abs() < 1e-4, "radius {norm}");
                assert!(point[1].abs() < 1e-4, "not on the great circle: {point:?}");
            }
        }
    }

    #[test]
    fn traced_silhouette_on_a_torus_lies_on_the_surface() {
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(25.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(15.0, 0.0, 0.0));
        let outer = circle_edge(&mut b, Point3::origin(), 25.0, v0);
        let inner = circle_edge(&mut b, Point3::origin(), 15.0, v1);
        let torus = ocad_geom::Torus::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            nalgebra::Vector3::z(),
            20.0,
            5.0,
        )
        .unwrap();
        b.add_face(
            Surface::Torus(torus),
            true,
            vec![
                Loop {
                    uses: vec![EdgeUse {
                        edge: outer,
                        sense: Sense::Forward,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: inner,
                        sense: Sense::Reversed,
                    }],
                },
            ],
            &tols(),
        )
        .unwrap();
        let body = b.build();
        let direction = nalgebra::Vector3::new(0.3, 0.5, 1.0).normalize();
        let params = SilhouetteParams::new(0.05, 48);
        let cancel = CancelToken::new();
        let curves = silhouette_lines(
            &body,
            &SilhouetteView::Parallel([direction.x, direction.y, direction.z]),
            &params,
            &cancel,
        )
        .unwrap();
        assert!(!curves.is_empty(), "no torus silhouette");
        let (major, minor) = (20.0, 5.0);
        for curve in &curves {
            for point in &curve.points {
                let p = Point3::new(point[0], point[1], point[2]);
                let rho = (p.x * p.x + p.y * p.y).sqrt();
                let radial = Point3::new(p.x / rho, p.y / rho, 0.0);
                let tube_center = Point3::new(radial.x * major, radial.y * major, 0.0);
                let tube = p - tube_center;
                let normal = tube / minor;
                assert!(
                    (normal.dot(&direction)).abs() < 1e-3,
                    "normal not perpendicular: {}",
                    normal.dot(&direction)
                );
                assert!(
                    (tube.norm() - minor).abs() < 1e-3,
                    "off torus: {}",
                    tube.norm()
                );
            }
        }
    }

    #[test]
    fn cylinder_silhouette_from_an_eye_point_keeps_the_exact_generators() {
        let mut b = BodyBuilder::new();
        add_cylinder_side_face(&mut b, Point3::origin(), 2.0, 3.0);
        let body = b.build();
        let params = SilhouetteParams::new(0.02, 32);
        let cancel = CancelToken::new();
        let curves = silhouette_lines(
            &body,
            &SilhouetteView::Perspective([5.0, 0.0, 1.5]),
            &params,
            &cancel,
        )
        .unwrap();
        assert_eq!(curves.len(), 2, "{curves:?}");
        let total: f64 = curves.iter().map(SilhouetteCurve::length).sum();
        assert!((total - 6.0).abs() < 1e-6, "total length {total}");
        for curve in &curves {
            for point in &curve.points {
                assert!((point[0] - 0.8).abs() < 1e-6, "point {point:?}");
                let radius = (point[0] * point[0] + point[1] * point[1]).sqrt();
                assert!((radius - 2.0).abs() < 1e-6, "radius {radius}");
                assert!((-1e-6..=3.0 + 1e-6).contains(&point[2]));
            }
        }
        assert!(matches!(
            silhouette_lines(
                &body,
                &SilhouetteView::Perspective([f64::NAN, 0.0, 0.0]),
                &params,
                &cancel
            ),
            Err(TessError::InvalidParameter("silhouette view point"))
        ));
        assert!(matches!(
            silhouette_lines(
                &body,
                &SilhouetteView::Parallel([1.0, 0.0, 0.0]),
                &SilhouetteParams::new(0.0, 32),
                &cancel
            ),
            Err(TessError::InvalidParameter("silhouette tolerance"))
        ));
    }

    #[test]
    fn face_aware_edge_sampling_splits_a_straight_edge_on_a_twisted_face() {
        // Bilinear saddle surface (u, v, 2uv): its bottom edge v=0 is a
        // straight line, but the face normal turns along it.
        let surface = ocad_geom::BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            vec![
                nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                nalgebra::Vector4::new(1.0, 0.0, 0.0, 1.0),
                nalgebra::Vector4::new(0.0, 1.0, 0.0, 1.0),
                nalgebra::Vector4::new(1.0, 1.0, 2.0, 1.0),
            ],
        )
        .unwrap();
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v2 = b.add_vertex(Point3::new(1.0, 1.0, 2.0));
        let v3 = b.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let add_line = |b: &mut BodyBuilder,
                        start: Point3<f64>,
                        dir: nalgebra::Vector3<f64>,
                        len: f64,
                        a: ocad_topo::VertexId,
                        c: ocad_topo::VertexId| {
            b.add_edge(
                Curve3::Line(Line3::try_new(start, dir).unwrap()),
                (0.0, len),
                a,
                c,
                &tols(),
            )
            .unwrap()
        };
        let diagonal = (2.0f64 * 2.0 + 1.0).sqrt();
        let bottom = add_line(
            &mut b,
            Point3::origin(),
            nalgebra::Vector3::x(),
            1.0,
            v0,
            v1,
        );
        let right = add_line(
            &mut b,
            Point3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 2.0) / diagonal,
            diagonal,
            v1,
            v2,
        );
        let top = add_line(
            &mut b,
            Point3::new(1.0, 1.0, 2.0),
            nalgebra::Vector3::new(-1.0, 0.0, -2.0).normalize(),
            (1.0f64 + 4.0).sqrt(),
            v2,
            v3,
        );
        let left = add_line(
            &mut b,
            Point3::new(0.0, 1.0, 0.0),
            -nalgebra::Vector3::y(),
            1.0,
            v3,
            v0,
        );
        b.add_face(
            Surface::Spline(surface),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom,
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
            &tols(),
        )
        .unwrap();
        let body = b.build();
        let params = TessellationParams::new(0.1, 0.5);
        let cancel = CancelToken::new();
        let geometry = body.edge(bottom).unwrap();
        let base =
            edge::sample_parameters(&geometry.curve, geometry.range, &params, &cancel).unwrap();
        assert_eq!(base.len(), 2);
        let sampler = EdgeSampler::new(&body, &params).unwrap();
        assert_eq!(sampler.edge_count(), body.topo().len_edges());
        let fitted = sampler.sample(bottom, &cancel).unwrap();
        assert!(
            fitted.len() > base.len(),
            "straight edge not refined for the face normal turn: {fitted:?}"
        );
        assert!(fitted.windows(2).all(|w| w[0] < w[1]));
        assert_eq!(fitted[0], base[0]);
        assert_eq!(*fitted.last().unwrap(), *base.last().unwrap());
        let mesh = tessellate_body(&body, &params).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let edge_points = mesh
            .edges
            .iter()
            .find(|polyline| polyline.edge == bottom)
            .map(|polyline| polyline.points.len())
            .unwrap();
        assert_eq!(edge_points, fitted.len());
    }

    #[test]
    fn cache_budget_evicts_older_generation_deterministically() {
        let (body, _) = unit_square_face();
        let params = TessellationParams::new(0.1, 0.5);
        let cancel = CancelToken::new();
        let mut cache = TessellationCache::with_budget(1);
        assert_eq!(cache.budget(), Some(1));
        let first = cache
            .mesh(PrototypeId::new(1), &body, &params, &cancel)
            .unwrap();
        assert_eq!(cache.len(), 1);
        assert_eq!(cache.stats().evictions, 0);
        let looked_up = cache.get(PrototypeId::new(1), &params).unwrap();
        assert!(std::sync::Arc::ptr_eq(&looked_up, &first));
        let second = cache
            .mesh(PrototypeId::new(2), &body, &params, &cancel)
            .unwrap();
        assert_eq!(cache.len(), 2);
        assert_eq!(cache.stats().evictions, 0);
        let _third = cache
            .mesh(PrototypeId::new(3), &body, &params, &cancel)
            .unwrap();
        assert_eq!(cache.len(), 2);
        assert_eq!(cache.stats().evictions, 1);
        assert!(!cache.contains(PrototypeId::new(1), &params));
        assert!(cache.contains(PrototypeId::new(2), &params));
        assert!(cache.contains(PrototypeId::new(3), &params));
        assert!(cache.bytes() > 0);
        let promoted = cache.get(PrototypeId::new(2), &params).unwrap();
        assert!(std::sync::Arc::ptr_eq(&promoted, &second));
        assert!(cache.contains(PrototypeId::new(3), &params));
        assert!(cache.get(PrototypeId::new(1), &params).is_none());
        let before = cache.len();
        assert_eq!(cache.clear(), before);
        assert!(cache.is_empty());
        assert_eq!(cache.bytes(), 0);
    }

    #[test]
    fn high_tolerance_edge_drops_coincident_parameter_images() {
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::origin());
        let v1 = b.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let circle = Circle3::try_new(
            Point3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            1.0,
        )
        .unwrap();
        let arc = b
            .add_edge_unchecked(
                Curve3::Circle(circle),
                (-std::f64::consts::PI, 0.0),
                v0,
                v1,
                1.0,
            )
            .unwrap();
        let back = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(2.0, 0.0, 0.0), -nalgebra::Vector3::x()).unwrap(),
                ),
                (0.0, 2.0),
                v1,
                v0,
                &tols(),
            )
            .unwrap();
        let plane = Surface::Plane(
            Plane::try_new(
                Point3::origin(),
                nalgebra::Vector3::x(),
                nalgebra::Vector3::y(),
            )
            .unwrap(),
        );
        let face = b
            .add_face(
                plane,
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: arc,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: back,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        // A constant pcurve image: every parameter reads one parameter-plane
        // point, as an imported edge that runs past a pole does.
        b.add_face_pcurve(
            face,
            arc,
            ocad_geom::Curve2::Line(
                ocad_geom::Line2::try_new(Point2::origin(), nalgebra::Vector2::x()).unwrap(),
            ),
            (0.0, 1e-13),
        )
        .unwrap();
        let body = b.build();
        let params = TessellationParams::new(0.1, 0.5);
        let table = vec![
            vec![-std::f64::consts::PI, -2.0, -1.0, -0.5, 0.0],
            vec![0.0, 2.0],
        ];
        let mut sampling = Sampling::from_parameters(&body, table, &CancelToken::never()).unwrap();
        assert_eq!(sampling.parameters[arc.0 as usize].len(), 5);
        drop_unresolved_samples(&body, &mut sampling, &params, &CancelToken::never()).unwrap();
        assert_eq!(
            sampling.parameters[arc.0 as usize],
            vec![-std::f64::consts::PI, 0.0]
        );
        assert_eq!(sampling.samples[arc.0 as usize].gids.len(), 2);
    }

    #[test]
    fn a_chord_two_faces_join_is_split_at_its_midpoint() {
        let line = |b: &mut BodyBuilder,
                    from: Point3<f64>,
                    to: Point3<f64>,
                    a: ocad_topo::VertexId,
                    c: ocad_topo::VertexId| {
            let d = (to - from).norm();
            let dir = (to - from) / d;
            b.add_edge(
                Curve3::Line(Line3::try_new(from, dir).unwrap()),
                (0.0, d),
                a,
                c,
                &tols(),
            )
            .unwrap()
        };
        let mut b = BodyBuilder::new();
        // Two coplanar faces sharing only the vertices a and b. Each quad's
        // Delaunay diagonal is the short a-b chord, so the two faces join the
        // same two boundary points by an interior side of their triangles.
        let a = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let bb = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let c = b.add_vertex(Point3::new(0.5, 2.0, 0.0));
        let d = b.add_vertex(Point3::new(0.5, -2.0, 0.0));
        let e = b.add_vertex(Point3::new(1.5, 2.0, 0.0));
        let f = b.add_vertex(Point3::new(1.5, -2.0, 0.0));
        let ac = line(
            &mut b,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.5, 2.0, 0.0),
            a,
            c,
        );
        let cb = line(
            &mut b,
            Point3::new(0.5, 2.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            c,
            bb,
        );
        let bd = line(
            &mut b,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.5, -2.0, 0.0),
            bb,
            d,
        );
        let da = line(
            &mut b,
            Point3::new(0.5, -2.0, 0.0),
            Point3::new(0.0, 0.0, 0.0),
            d,
            a,
        );
        let ae = line(
            &mut b,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.5, 2.0, 0.0),
            a,
            e,
        );
        let eb = line(
            &mut b,
            Point3::new(1.5, 2.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            e,
            bb,
        );
        let bf = line(
            &mut b,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.5, -2.0, 0.0),
            bb,
            f,
        );
        let fa = line(
            &mut b,
            Point3::new(1.5, -2.0, 0.0),
            Point3::new(0.0, 0.0, 0.0),
            f,
            a,
        );
        let plane = || {
            Surface::Plane(
                Plane::try_new(
                    Point3::origin(),
                    nalgebra::Vector3::x(),
                    nalgebra::Vector3::y(),
                )
                .unwrap(),
            )
        };
        let loop_of = |edges: [ocad_topo::EdgeId; 4]| Loop {
            uses: edges
                .iter()
                .map(|&edge| EdgeUse {
                    edge,
                    sense: Sense::Forward,
                })
                .collect(),
        };
        b.add_face(plane(), true, vec![loop_of([ac, cb, bd, da])], &tols())
            .unwrap();
        b.add_face(plane(), true, vec![loop_of([ae, eb, bf, fa])], &tols())
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        // The two topology vertices are the first two global vertices; the
        // repair splits the chord each face joined, so no triangle spans it.
        assert!(
            !mesh
                .triangles
                .iter()
                .any(|t| t.contains(&0) && t.contains(&1)),
            "the shared chord survived: {:?}",
            mesh.triangles
        );
        // Two triangles per face before the split, four after.
        assert_eq!(mesh.triangles.len(), 8);
        // The streaming path runs the same repair before splitting chunks.
        let chunked = tessellate_body_chunks(&body, &TessellationParams::new(0.1, 0.5), 3).unwrap();
        assert_eq!(chunked, chunk_mesh(&body, &mesh, 3).unwrap());
    }

    #[test]
    fn streaming_chunks_equal_chunk_mesh_of_the_finished_mesh() {
        let (body, _) = unit_square_face();
        let params = TessellationParams::new(0.1, 0.5);
        let mesh = tessellate_body(&body, &params).unwrap();
        for limit in [1usize, 2, 3, 8, 64] {
            let expected = chunk_mesh(&body, &mesh, limit).unwrap();
            let prepared =
                PreparedTessellation::prepare(&body, &params, &CancelToken::never()).unwrap();
            let mut outputs = Vec::with_capacity(prepared.face_count());
            for fi in 0..prepared.face_count() {
                outputs.push(prepared.tessellate_face(fi, &CancelToken::never()));
            }
            assert_eq!(
                prepared.finish_chunks(outputs, limit).unwrap(),
                expected,
                "limit {limit}"
            );
        }
        // A failed face keeps its error and its edge-only trailing chunk.
        let (body, _) = crossed_pcurve_body();
        let mesh = tessellate_body(&body, &params).unwrap();
        assert_eq!(mesh.errors.len(), 1);
        let expected = chunk_mesh(&body, &mesh, 8).unwrap();
        assert_eq!(tessellate_body_chunks(&body, &params, 8).unwrap(), expected);
    }

    #[test]
    fn silhouette_pieces_split_by_a_periodic_seam_merge_back_into_one_curve() {
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(25.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(15.0, 0.0, 0.0));
        let outer = circle_edge(&mut b, Point3::origin(), 25.0, v0);
        let inner = circle_edge(&mut b, Point3::origin(), 15.0, v1);
        let torus = ocad_geom::Torus::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            nalgebra::Vector3::z(),
            20.0,
            5.0,
        )
        .unwrap();
        b.add_face(
            Surface::Torus(torus),
            true,
            vec![
                Loop {
                    uses: vec![EdgeUse {
                        edge: outer,
                        sense: Sense::Forward,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: inner,
                        sense: Sense::Reversed,
                    }],
                },
            ],
            &tols(),
        )
        .unwrap();
        let body = b.build();
        let params = SilhouetteParams::new(0.05, 48);
        let view = nalgebra::Vector3::new(1.0, 0.3, 0.2);
        let curves = silhouette_lines(
            &body,
            &SilhouetteView::Parallel([view.x, view.y, view.z]),
            &params,
            &CancelToken::new(),
        )
        .unwrap();
        assert!(!curves.is_empty(), "no torus silhouette");
        for curve in &curves {
            for p in &curve.points {
                let rho = (p[0] * p[0] + p[1] * p[1]).sqrt();
                let off = ((rho - 20.0).powi(2) + p[2] * p[2]).sqrt() - 5.0;
                assert!(off.abs() < 1e-5, "point off the torus: {p:?} off={off}");
                let u = p[1].atan2(p[0]);
                let normal =
                    nalgebra::Vector3::new((rho - 20.0) * u.cos(), (rho - 20.0) * u.sin(), p[2]);
                let g = normal.dot(&view) / 5.0;
                assert!(g.abs() < 1e-3, "not on the silhouette: g={g} at {p:?}");
            }
        }
        // One arc touches the inner equator across the seam and came back
        // as two pieces before the merge; the other stays inside.
        assert_eq!(curves.len(), 2, "curves: {}", curves.len());
    }

    #[test]
    fn silhouettes_of_revolution_and_extrusion_surfaces_use_their_analytic_paths() {
        let params = SilhouetteParams::new(0.05, 32);
        let cancel = CancelToken::new();
        let view = SilhouetteView::Parallel([1.0, 0.0, 0.0]);

        // A cylinder represented as a line-profile revolution yields the
        // exact generators rather than a traced contour.
        let mut b = BodyBuilder::new();
        let radius = 2.0;
        let height = 3.0;
        let v0 = b.add_vertex(Point3::new(radius, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(radius, 0.0, height));
        let bottom = circle_edge(&mut b, Point3::origin(), radius, v0);
        let top = circle_edge(&mut b, Point3::new(0.0, 0.0, height), radius, v1);
        let basis = Curve3::Line(
            Line3::try_new(Point3::new(radius, 0.0, 0.0), nalgebra::Vector3::z()).unwrap(),
        );
        let rev =
            ocad_brep::RevolutionSurface::try_new(basis, Point3::origin(), nalgebra::Vector3::z())
                .unwrap();
        b.add_face(
            Surface::Revolution(rev),
            true,
            vec![
                Loop {
                    uses: vec![EdgeUse {
                        edge: bottom,
                        sense: Sense::Forward,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: top,
                        sense: Sense::Reversed,
                    }],
                },
            ],
            &tols(),
        )
        .unwrap();
        let body = b.build();
        let curves = silhouette_lines(&body, &view, &params, &cancel).unwrap();
        assert_eq!(curves.len(), 2, "generators: {}", curves.len());
        for curve in &curves {
            assert_eq!(curve.points.len(), 2);
            for p in &curve.points {
                assert!(p[0].abs() < 1e-6, "generator not at x=0: {p:?}");
                assert!((p[1].abs() - radius).abs() < 1e-6, "not at radius: {p:?}");
                assert!(
                    (-1e-6..=height + 1e-6).contains(&p[2]),
                    "out of range: {p:?}"
                );
            }
        }

        // An extrusion of a circle along its axis is a cylinder too.
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(radius, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(radius, 0.0, height));
        let bottom = circle_edge(&mut b, Point3::origin(), radius, v0);
        let top = circle_edge(&mut b, Point3::new(0.0, 0.0, height), radius, v1);
        let circle = ocad_geom::Circle3::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let ext =
            ocad_brep::ExtrusionSurface::try_new(Curve3::Circle(circle), nalgebra::Vector3::z())
                .unwrap();
        b.add_face(
            Surface::Extrusion(ext),
            true,
            vec![
                Loop {
                    uses: vec![EdgeUse {
                        edge: bottom,
                        sense: Sense::Forward,
                    }],
                },
                Loop {
                    uses: vec![EdgeUse {
                        edge: top,
                        sense: Sense::Reversed,
                    }],
                },
            ],
            &tols(),
        )
        .unwrap();
        let body = b.build();
        let curves = silhouette_lines(&body, &view, &params, &cancel).unwrap();
        assert_eq!(curves.len(), 2, "extrusion generators: {}", curves.len());
        for curve in &curves {
            for p in &curve.points {
                assert!(p[0].abs() < 1e-6, "generator not at x=0: {p:?}");
                assert!((p[1].abs() - radius).abs() < 1e-6, "not at radius: {p:?}");
            }
        }

        // A planar extrusion is a plane: edge-on views show its boundary,
        // face-on views none.
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let v2 = b.add_vertex(Point3::new(2.0, 3.0, 0.0));
        let v3 = b.add_vertex(Point3::new(0.0, 3.0, 0.0));
        let add = |b: &mut BodyBuilder,
                   from: Point3<f64>,
                   to: Point3<f64>,
                   a: ocad_topo::VertexId,
                   c: ocad_topo::VertexId| {
            let d = (to - from).norm();
            let dir = (to - from) / d;
            b.add_edge(
                Curve3::Line(Line3::try_new(from, dir).unwrap()),
                (0.0, d),
                a,
                c,
                &tols(),
            )
            .unwrap()
        };
        let e0 = add(
            &mut b,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            v0,
            v1,
        );
        let e1 = add(
            &mut b,
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 3.0, 0.0),
            v1,
            v2,
        );
        let e2 = add(
            &mut b,
            Point3::new(2.0, 3.0, 0.0),
            Point3::new(0.0, 3.0, 0.0),
            v2,
            v3,
        );
        let e3 = add(
            &mut b,
            Point3::new(0.0, 3.0, 0.0),
            Point3::new(0.0, 0.0, 0.0),
            v3,
            v0,
        );
        let basis = Curve3::Line(Line3::try_new(Point3::origin(), nalgebra::Vector3::x()).unwrap());
        let ext = ocad_brep::ExtrusionSurface::try_new(basis, nalgebra::Vector3::y()).unwrap();
        b.add_face(
            Surface::Extrusion(ext),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: e0,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: e1,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: e2,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: e3,
                        sense: Sense::Forward,
                    },
                ],
            }],
            &tols(),
        )
        .unwrap();
        let body = b.build();
        let edge_on = silhouette_lines(&body, &view, &params, &cancel).unwrap();
        assert!(!edge_on.is_empty(), "edge-on extrusion has no silhouette");
        for curve in &edge_on {
            for p in &curve.points {
                assert!(p[2].abs() < 1e-9, "boundary off the plane: {p:?}");
            }
        }
        let face_on = silhouette_lines(
            &body,
            &SilhouetteView::Parallel([0.0, 0.0, 1.0]),
            &params,
            &cancel,
        )
        .unwrap();
        assert!(
            face_on.is_empty(),
            "face-on extrusion has {}",
            face_on.len()
        );
    }

    #[test]
    fn face_templates_are_reused_across_bodies_with_shifted_ids() {
        let params = TessellationParams::new(0.05, 0.5);
        let mut b1 = BodyBuilder::new();
        add_cylinder_side_face(&mut b1, Point3::origin(), 2.0, 3.0);
        let body1 = b1.build();
        // The same cylinder with an unrelated leading vertex shifts every
        // boundary vertex id and sample-gid number.
        let mut b2 = BodyBuilder::new();
        b2.add_vertex(Point3::new(50.0, 60.0, 70.0));
        add_cylinder_side_face(&mut b2, Point3::origin(), 2.0, 3.0);
        let body2 = b2.build();
        let mut cache = TessellationCache::new();
        let first = cache
            .mesh(PrototypeId::new(1), &body1, &params, &CancelToken::never())
            .unwrap();
        assert_eq!(first.as_ref(), &tessellate_body(&body1, &params).unwrap());
        assert_eq!(cache.face_cache_hits(), 0);
        let second = cache
            .mesh(PrototypeId::new(2), &body2, &params, &CancelToken::never())
            .unwrap();
        assert_eq!(cache.face_cache_hits(), 1);
        assert_eq!(cache.face_cache_reused(), 1);
        assert_eq!(second.as_ref(), &tessellate_body(&body2, &params).unwrap());
        assert!(cache.bytes() > 0);

        // A face whose geometry changed misses and matches the plain run.
        let mut b3 = BodyBuilder::new();
        add_cylinder_side_face(&mut b3, Point3::origin(), 2.5, 3.0);
        let body3 = b3.build();
        let third = cache
            .mesh(PrototypeId::new(3), &body3, &params, &CancelToken::never())
            .unwrap();
        assert_eq!(cache.face_cache_hits(), 1);
        assert_eq!(third.as_ref(), &tessellate_body(&body3, &params).unwrap());

        cache.clear();
        assert_eq!(cache.bytes(), 0);
        assert!(cache.is_empty());
    }

    #[test]
    fn rigid_face_copies_move_the_source_mesh() {
        let params = TessellationParams::new(0.1, 0.5);
        let mut b = BodyBuilder::new();
        let source = add_cylinder_side_face(&mut b, Point3::origin(), 2.0, 3.0);
        let copy = add_cylinder_side_face(&mut b, Point3::new(10.0, 0.0, 0.0), 2.0, 3.0);
        let body = b.build();
        let transform = ocad_math::Rigid3::new(
            nalgebra::Matrix3::identity(),
            nalgebra::Vector3::new(10.0, 0.0, 0.0),
        );
        let plain = tessellate_body(&body, &params).unwrap();
        let reuses_before =
            crate::face::MOVED_FACE_REUSES.load(std::sync::atomic::Ordering::Relaxed);
        let moved = tessellate_body_with_copies(
            &body,
            &params,
            &[FaceCopy {
                face: copy,
                source,
                transform,
            }],
        )
        .unwrap();
        assert!(
            crate::face::MOVED_FACE_REUSES.load(std::sync::atomic::Ordering::Relaxed)
                > reuses_before
        );
        assert!(moved.errors.is_empty(), "{:?}", moved.errors);
        let count = plain.face_triangle_count(source);
        assert!(count > 0);
        assert_eq!(moved.face_triangle_count(source), count);
        assert_eq!(moved.face_triangle_count(copy), count);
        let span = |mesh: &BodyMesh, face: FaceId| -> (usize, usize) {
            let entry = mesh.faces.iter().find(|f| f.face == face).unwrap();
            (entry.start, entry.count)
        };
        let (source_start, source_count) = span(&moved, source);
        let (copy_start, copy_count) = span(&moved, copy);
        assert_eq!(source_count, count);
        assert_eq!(copy_count, count);
        for k in 0..count {
            for corner in 0..3 {
                for axis in 0..3 {
                    assert!(
                        (moved.normals[source_start + k][corner][axis]
                            - moved.normals[copy_start + k][corner][axis])
                            .abs()
                            < 1e-12,
                        "normal mismatch at triangle {k} corner {corner}"
                    );
                }
                let ps = moved.vertices[moved.triangles[source_start + k][corner] as usize];
                let pc = moved.vertices[moved.triangles[copy_start + k][corner] as usize];
                assert!((pc[0] - ps[0] - 10.0).abs() < 1e-6);
                assert!((pc[1] - ps[1]).abs() < 1e-6);
                assert!((pc[2] - ps[2]).abs() < 1e-6);
            }
        }
        // A wrong transform falls back to normal meshing.
        let wrong = tessellate_body_with_copies(
            &body,
            &params,
            &[FaceCopy {
                face: copy,
                source,
                transform: ocad_math::Rigid3::new(
                    nalgebra::Matrix3::identity(),
                    nalgebra::Vector3::new(11.0, 0.0, 0.0),
                ),
            }],
        )
        .unwrap();
        assert_eq!(wrong, plain);
    }

    #[test]
    fn face_copies_rotate_with_the_transform() {
        let add_square = |b: &mut BodyBuilder,
                          corners: [Point3<f64>; 4],
                          u: nalgebra::Vector3<f64>,
                          v: nalgebra::Vector3<f64>|
         -> FaceId {
            let verts: Vec<_> = corners.iter().map(|&p| b.add_vertex(p)).collect();
            let mut edges = Vec::new();
            for i in 0..4 {
                let from = corners[i];
                let to = corners[(i + 1) % 4];
                let d = (to - from).norm();
                let dir = (to - from) / d;
                edges.push(
                    b.add_edge(
                        Curve3::Line(Line3::try_new(from, dir).unwrap()),
                        (0.0, d),
                        verts[i],
                        verts[(i + 1) % 4],
                        &tols(),
                    )
                    .unwrap(),
                );
            }
            let loop_ = Loop {
                uses: edges
                    .iter()
                    .map(|&edge| EdgeUse {
                        edge,
                        sense: Sense::Forward,
                    })
                    .collect(),
            };
            b.add_face(
                Surface::Plane(Plane::try_new(Point3::origin(), u, v).unwrap()),
                true,
                vec![loop_],
                &tols(),
            )
            .unwrap()
        };
        let mut b = BodyBuilder::new();
        let source = add_square(
            &mut b,
            [
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(2.0, 0.0, 0.0),
                Point3::new(2.0, 2.0, 0.0),
                Point3::new(0.0, 2.0, 0.0),
            ],
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
        );
        let copy = add_square(
            &mut b,
            [
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(0.0, 0.0, -2.0),
                Point3::new(0.0, 2.0, -2.0),
                Point3::new(0.0, 2.0, 0.0),
            ],
            -nalgebra::Vector3::z(),
            nalgebra::Vector3::y(),
        );
        let body = b.build();
        // +90 degrees about y: x -> -z, z -> x.
        let transform = ocad_math::Rigid3::new(
            nalgebra::Matrix3::new(0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0),
            nalgebra::Vector3::zeros(),
        );
        let params = TessellationParams::new(0.1, 0.5);
        let mesh = tessellate_body_with_copies(
            &body,
            &params,
            &[FaceCopy {
                face: copy,
                source,
                transform,
            }],
        )
        .unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        assert_eq!(mesh.face_triangle_count(copy), 2);
        let entry = mesh.faces.iter().find(|f| f.face == copy).unwrap();
        let mut area = 0.0;
        for tri in &mesh.triangles[entry.start..entry.start + entry.count] {
            let p: Vec<Point3<f64>> = tri
                .iter()
                .map(|&i| Point3::from(mesh.vertices[i as usize]))
                .collect();
            area += 0.5 * (p[1] - p[0]).cross(&(p[2] - p[0])).norm();
            for corner in &p {
                assert!(corner.x.abs() < 1e-9, "copy vertex off x=0: {corner:?}");
            }
        }
        assert!((area - 4.0).abs() < 1e-9, "area {area}");
        let index = entry.start;
        for normal in &mesh.normals[index] {
            assert!((normal[0] - 1.0).abs() < 1e-9, "normal {normal:?}");
        }
    }

    #[test]
    fn invalid_face_copy_relations_are_rejected() {
        let params = TessellationParams::new(0.1, 0.5);
        let mut b = BodyBuilder::new();
        let a = add_cylinder_side_face(&mut b, Point3::origin(), 2.0, 3.0);
        let c = add_cylinder_side_face(&mut b, Point3::new(10.0, 0.0, 0.0), 2.0, 3.0);
        let body = b.build();
        let t = ocad_math::Rigid3::new(
            nalgebra::Matrix3::identity(),
            nalgebra::Vector3::new(10.0, 0.0, 0.0),
        );
        let bad = [
            vec![FaceCopy {
                face: a,
                source: a,
                transform: t,
            }],
            vec![
                FaceCopy {
                    face: c,
                    source: a,
                    transform: t,
                },
                FaceCopy {
                    face: c,
                    source: a,
                    transform: t,
                },
            ],
            vec![FaceCopy {
                face: ocad_topo::FaceId(7),
                source: a,
                transform: t,
            }],
            vec![
                FaceCopy {
                    face: a,
                    source: c,
                    transform: t,
                },
                FaceCopy {
                    face: c,
                    source: a,
                    transform: t,
                },
            ],
        ];
        for copies in bad {
            assert_eq!(
                tessellate_body_with_copies(&body, &params, &copies),
                Err(TessError::InvalidFaceCopy)
            );
        }
        let mut nan = t;
        nan.translation.x = f64::NAN;
        assert_eq!(
            tessellate_body_with_copies(
                &body,
                &params,
                &[FaceCopy {
                    face: c,
                    source: a,
                    transform: nan,
                }],
            ),
            Err(TessError::InvalidFaceCopy)
        );
        let prepared =
            PreparedTessellation::prepare(&body, &params, &CancelToken::never()).unwrap();
        let source_output = prepared
            .tessellate_face(a.0 as usize, &CancelToken::never())
            .unwrap();
        assert!(matches!(
            prepared.tessellate_copied_face(
                FaceCopy {
                    face: a,
                    source: c,
                    transform: t,
                },
                &source_output,
                &CancelToken::never(),
            ),
            Err(TessError::InvalidFaceCopy)
        ));
    }

    #[test]
    fn a_ball_smaller_than_the_deflection_stays_coarse_without_folding() {
        let radius = 1.0;
        let mut b = BodyBuilder::new();
        let v = b.add_vertex(Point3::new(radius, 0.0, 0.0));
        let eq = circle_edge(&mut b, Point3::origin(), radius, v);
        let sphere = ocad_geom::Sphere::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            nalgebra::Vector3::z(),
            radius,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Sphere(sphere),
                true,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge: eq,
                        sense: Sense::Forward,
                    }],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(5.0, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let count = mesh.face_triangle_count(face);
        assert!(
            count > 0 && count <= 64,
            "ball over-refined: {count} triangles"
        );
        let entry = mesh.faces.iter().find(|f| f.face == face).unwrap();
        for tri in &mesh.triangles[entry.start..entry.start + entry.count] {
            let p: Vec<Point3<f64>> = tri
                .iter()
                .map(|&i| Point3::from(mesh.vertices[i as usize]))
                .collect();
            let area = 0.5 * (p[1] - p[0]).cross(&(p[2] - p[0])).norm();
            assert!(area > 0.0, "folded triangle {tri:?}");
            for q in &p {
                let r = q.coords.norm();
                assert!((r - radius).abs() < 1e-3, "vertex off the ball: {q:?}");
            }
        }
        for normal in &mesh.normals[entry.start..entry.start + entry.count] {
            for corner in normal {
                let len =
                    (corner[0] * corner[0] + corner[1] * corner[1] + corner[2] * corner[2]).sqrt();
                assert!((len - 1.0).abs() < 1e-9, "normal not unit: {corner:?}");
            }
        }
    }

    #[test]
    fn prepared_silhouette_face_work_items_match_the_serial_curves() {
        let mut b = BodyBuilder::new();
        add_cylinder_side_face(&mut b, Point3::new(-3.0, 0.0, 0.0), 2.0, 3.0);
        add_cylinder_side_face(&mut b, Point3::new(3.0, 0.0, 0.0), 1.5, 2.0);
        let body = b.build();
        let view = SilhouetteView::Parallel([1.0, 0.0, 0.0]);
        let params = SilhouetteParams::new(0.05, 32);
        let cancel = CancelToken::new();
        let serial = silhouette_lines(&body, &view, &params, &cancel).unwrap();
        assert!(!serial.is_empty(), "no silhouette curves");
        let prepared = PreparedSilhouette::prepare(&body, &view, &params, &cancel).unwrap();
        assert_eq!(prepared.face_count(), 2);
        assert!(matches!(
            prepared.silhouette_face(prepared.face_count(), &cancel),
            Err(TessError::Missing)
        ));
        let outputs: Vec<_> = std::thread::scope(|scope| {
            let handles: Vec<_> = (0..prepared.face_count())
                .map(|face| {
                    let prepared = &prepared;
                    let cancel = &cancel;
                    scope.spawn(move || prepared.silhouette_face(face, cancel).unwrap())
                })
                .collect();
            handles
                .into_iter()
                .map(|handle| handle.join().unwrap())
                .collect()
        });
        let parallel = prepared.finish(outputs).unwrap();
        assert_eq!(parallel, serial);
        let prepared = PreparedSilhouette::prepare(&body, &view, &params, &cancel).unwrap();
        assert!(matches!(
            prepared.finish(Vec::new()),
            Err(TessError::InvalidTaskOutputs)
        ));
        let prepared = PreparedSilhouette::prepare(&body, &view, &params, &cancel).unwrap();
        cancel.cancel();
        assert!(matches!(
            prepared.silhouette_face(0, &cancel),
            Err(TessError::Canceled)
        ));
    }
}
