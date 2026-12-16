//! Prepared tessellation and independent face work items (T-07).
//!
//! The kernel keeps its thread-free rule: this module exposes the shared
//! edge sampling/domain uncrossing stage and then one independent work item
//! per face. A caller that wants parallel tessellation runs the work items
//! on its own executor and calls [`PreparedTessellation::finish`] in face
//! order; a serial caller uses [`super::tessellate_body`]. Results are
//! positionally assembled, so output is identical at any degree of
//! parallelism.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_topo::{EdgeId, FaceId};

use crate::cancel::CancelToken;
use crate::face::{self, FaceAttempt, UvCache};
use crate::mapping::SurfaceEval;
use crate::predicates::Vec2;
use crate::{
    BodyMesh, ChunkedMesh, FaceCopy, FaceFailure, FaceTriangles, Sampling, TessError,
    TessellationParams, to_array, validate,
};

/// One face task's opaque output, handed back to
/// [`PreparedTessellation::finish`].
pub struct FaceTaskOutput {
    face: FaceId,
    attempt: FaceAttempt,
}

impl FaceTaskOutput {
    /// The face this output belongs to.
    pub fn face(&self) -> FaceId {
        self.face
    }
}

/// A tessellation prepared through shared edge sampling and boundary
/// uncrossing, ready for independent per-face work items (T-07).
///
/// The kernel itself does not spawn threads. Callers may run
/// [`PreparedTessellation::tessellate_face`] for the face indices in any
/// order on any executor (for example `std::thread::scope` or rayon), then
/// call [`PreparedTessellation::finish`] with the outputs in face order.
/// Output is deterministic and identical to the serial path.
pub struct PreparedTessellation<'a> {
    body: &'a Body,
    params: TessellationParams,
    sampling: Sampling,
    face_caches: Vec<UvCache>,
    base_count: usize,
}

impl<'a> PreparedTessellation<'a> {
    /// Samples every edge, uncrosses shared boundary chords, and prepares
    /// the per-face work items.
    pub fn prepare(
        body: &'a Body,
        params: &TessellationParams,
        cancel: &CancelToken,
    ) -> Result<Self, TessError> {
        validate(params)?;
        cancel.check()?;
        let mut sampling = Sampling::new(body, params, cancel)?;
        crate::uncross::refine_shared_samples(body, &mut sampling, cancel)?;
        crate::drop_unresolved_samples(body, &mut sampling, params, cancel)?;
        Self::after_uncross(body, *params, sampling)
    }

    /// Like [`PreparedTessellation::prepare`], but takes an edge parameter
    /// table already sampled by [`sample_edge_parameters`] so the edge stage
    /// can run in parallel too.
    ///
    /// `edge_parameters` must be indexed by edge id, contain one entry per
    /// edge of `body`, and match what [`sample_edge_parameters`] returns.
    pub fn prepare_with_edge_parameters(
        body: &'a Body,
        params: &TessellationParams,
        edge_parameters: Vec<Vec<f64>>,
        cancel: &CancelToken,
    ) -> Result<Self, TessError> {
        validate(params)?;
        cancel.check()?;
        let mut sampling = Sampling::from_parameters(body, edge_parameters, cancel)?;
        crate::uncross::refine_shared_samples(body, &mut sampling, cancel)?;
        crate::drop_unresolved_samples(body, &mut sampling, params, cancel)?;
        Self::after_uncross(body, *params, sampling)
    }

    fn after_uncross(
        body: &'a Body,
        params: TessellationParams,
        mut sampling: Sampling,
    ) -> Result<Self, TessError> {
        let face_count = body.topo().len_faces();
        let face_caches = sampling.uv_cache.split_by_face(face_count);
        let base_count = sampling.pool.points.len();
        Ok(Self {
            body,
            params,
            sampling,
            face_caches,
            base_count,
        })
    }

    /// Number of face work items; indices run `0..face_count()`.
    pub fn face_count(&self) -> usize {
        self.face_caches.len()
    }

    /// Runs one face work item against the frozen shared samples.
    ///
    /// Face meshing failures other than cancellation are carried in the
    /// returned output and reported by [`PreparedTessellation::finish`] as
    /// [`BodyMesh::errors`]. Cancellation returns [`TessError::Canceled`].
    pub fn tessellate_face(
        &self,
        face_index: usize,
        cancel: &CancelToken,
    ) -> Result<FaceTaskOutput, TessError> {
        self.tessellate_face_forced(face_index, &[], cancel)
    }

    /// Runs one face work item with extra parameter-plane points the
    /// triangulation must contain. The points sit on interior chords the
    /// shared-chord repair wants split, so each face keeps its own copy of
    /// the chord instead of two faces joining the same two boundary points.
    fn tessellate_face_forced(
        &self,
        face_index: usize,
        forced_uv: &[Vec2],
        cancel: &CancelToken,
    ) -> Result<FaceTaskOutput, TessError> {
        if face_index >= self.face_caches.len() {
            return Err(TessError::Missing);
        }
        cancel.check()?;
        let face = FaceId(face_index as u32);
        let mut cache = self
            .face_caches
            .get(face_index)
            .cloned()
            .unwrap_or_default();
        let attempt = face::mesh_face(
            self.body,
            face,
            &self.sampling.samples,
            &self.sampling.pool.points,
            &self.params,
            &mut cache,
            forced_uv,
            cancel,
        );
        match attempt.outcome {
            Err(TessError::Canceled) => Err(TessError::Canceled),
            _ => Ok(FaceTaskOutput { face, attempt }),
        }
    }

    /// Runs one face work item, reusing a cached face template when the
    /// face's content key matches and the rebuilt boundary agrees (T-04).
    pub(crate) fn tessellate_face_cached(
        &self,
        face_index: usize,
        cache: &mut crate::face_cache::FaceCache,
        cancel: &CancelToken,
    ) -> Result<FaceTaskOutput, TessError> {
        if face_index >= self.face_caches.len() {
            return Err(TessError::Missing);
        }
        cancel.check()?;
        let face = FaceId(face_index as u32);
        let key = crate::face_cache::face_key(
            self.body,
            face,
            &self.sampling.samples,
            &self.sampling.pool.points,
            &self.params,
        );
        let template = key.and_then(|key| cache.get(key));
        let mut uv_cache = self
            .face_caches
            .get(face_index)
            .cloned()
            .unwrap_or_default();
        let (attempt, built) = face::mesh_face_templated(
            self.body,
            face,
            &self.sampling.samples,
            &self.sampling.pool.points,
            &self.params,
            &mut uv_cache,
            template.as_deref(),
            cancel,
        );
        if template.is_some() && built.is_none() {
            cache.record_reuse();
        }
        if let (Some(key), Some(template)) = (key, built) {
            cache.insert(key, template);
        }
        match attempt.outcome {
            Err(TessError::Canceled) => Err(TessError::Canceled),
            _ => Ok(FaceTaskOutput { face, attempt }),
        }
    }

    /// Meshes `copy.face` by moving the mesh of `copy.source` from `source`
    /// (that face's output) with `copy.transform` (T-02, T-04).
    ///
    /// Falls back to meshing `copy.face` normally when the source failed or
    /// when the copy's boundary does not correspond to the moved source
    /// boundary. Returns [`TessError::InvalidFaceCopy`] when `copy` does not
    /// refer to this body's faces or `source` is not the source face's
    /// output.
    pub fn tessellate_copied_face(
        &self,
        copy: FaceCopy,
        source: &FaceTaskOutput,
        cancel: &CancelToken,
    ) -> Result<FaceTaskOutput, TessError> {
        cancel.check()?;
        let face_index = copy.face.0 as usize;
        if face_index >= self.face_caches.len()
            || copy.face == copy.source
            || source.face != copy.source
            || !crate::rigid_is_finite(&copy.transform)
        {
            return Err(TessError::InvalidFaceCopy);
        }
        let face = copy.face;
        let source_result = match &source.attempt.outcome {
            Ok(result) => result,
            Err(TessError::Canceled) => return Err(TessError::Canceled),
            Err(_) => return self.tessellate_face_forced(face_index, &[], cancel),
        };
        let mut uv_cache = self
            .face_caches
            .get(face_index)
            .cloned()
            .unwrap_or_default();
        let moved = face::moved_face_attempt(
            self.body,
            face,
            &self.sampling.samples,
            &self.sampling.pool.points,
            &self.params,
            &mut uv_cache,
            copy.source,
            source_result,
            &copy.transform,
            cancel,
        )?;
        match moved {
            Some(attempt) => match attempt.outcome {
                Err(TessError::Canceled) => Err(TessError::Canceled),
                _ => Ok(FaceTaskOutput { face, attempt }),
            },
            None => self.tessellate_face_forced(face_index, &[], cancel),
        }
    }

    /// Assembles the body mesh from face outputs in topology face order.
    ///
    /// The output vector must have one entry per face, in face order.
    pub fn finish(
        self,
        outputs: Vec<Result<FaceTaskOutput, TessError>>,
    ) -> Result<BodyMesh, TessError> {
        self.finish_cancellable(outputs, &CancelToken::never())
    }

    /// Cancellable form of [`PreparedTessellation::finish`].
    pub fn finish_cancellable(
        self,
        mut outputs: Vec<Result<FaceTaskOutput, TessError>>,
        cancel: &CancelToken,
    ) -> Result<BodyMesh, TessError> {
        let face_count = self.face_caches.len();
        if outputs.len() != face_count {
            return Err(TessError::InvalidTaskOutputs);
        }
        for output in &outputs {
            if let Err(error) = output {
                return Err(match error {
                    TessError::Canceled => TessError::Canceled,
                    other => other.clone(),
                });
            }
        }
        // Two faces can join the same two boundary points by an interior
        // side of their triangles; the mesh edge would then be non-manifold.
        // Insert a point in the middle of that chord in each face and mesh
        // the affected faces again, as the reference does.
        let splits = shared_chord_splits(self.body, self.base_count, &outputs);
        for (face_index, uvs) in splits {
            cancel.check()?;
            outputs[face_index] = Ok(self.tessellate_face_forced(face_index, &uvs, cancel)?);
        }
        let PreparedTessellation {
            body,
            mut sampling,
            base_count,
            ..
        } = self;
        let mut mesh = BodyMesh {
            edges: sampling.polylines(body, cancel)?,
            ..BodyMesh::default()
        };
        for (face_index, output) in outputs.into_iter().enumerate() {
            cancel.check()?;
            let face = FaceId(face_index as u32);
            let task = match output {
                Ok(task) if task.face == face => task,
                _ => return Err(TessError::InvalidTaskOutputs),
            };
            let offset = sampling.pool.points.len().saturating_sub(base_count);
            sampling.pool.points.extend(task.attempt.local_points);
            let start = mesh.triangles.len();
            match task.attempt.outcome {
                Ok(result) => {
                    let geometry = body.face(face).map_err(|_| TessError::Missing)?;
                    let eval = if result.transposed {
                        SurfaceEval::new_transposed(&geometry.surface)
                    } else {
                        SurfaceEval::new(&geometry.surface)
                    };
                    let sense = geometry.sense;
                    let map_gid = |gid: u32| -> u32 {
                        let index = gid as usize;
                        if index < base_count {
                            gid
                        } else {
                            (base_count + offset + (index - base_count)) as u32
                        }
                    };
                    for tri in result.triangles {
                        let (Some(n0), Some(n1), Some(n2)) = (
                            result.nodes.get(tri[0] as usize),
                            result.nodes.get(tri[1] as usize),
                            result.nodes.get(tri[2] as usize),
                        ) else {
                            continue;
                        };
                        let geom = (n1.pos - n0.pos).cross(&(n2.pos - n0.pos));
                        let len = geom.norm();
                        let geom_n = if len > 1e-30 {
                            geom / len
                        } else {
                            Vector3::new(0.0, 0.0, 1.0)
                        };
                        let mut corner = [[0.0f64; 3]; 3];
                        for (slot, node) in [n0, n1, n2].iter().enumerate() {
                            let n = match node.normal {
                                Some(n) => n,
                                None => eval.normal(node.uv.x, node.uv.y).unwrap_or(geom_n),
                            };
                            corner[slot] = to_array(Point3::from(if sense { n } else { -n }));
                        }
                        mesh.triangles
                            .push([map_gid(n0.gid), map_gid(n1.gid), map_gid(n2.gid)]);
                        mesh.normals.push(corner);
                    }
                }
                Err(TessError::Canceled) => return Err(TessError::Canceled),
                Err(reason) => mesh.errors.push(FaceFailure { face, reason }),
            }
            mesh.faces.push(FaceTriangles {
                face,
                start,
                count: mesh.triangles.len() - start,
            });
        }
        mesh.vertices = sampling.pool.points.into_iter().map(to_array).collect();
        Ok(mesh)
    }

    /// Assembles the body's mesh straight into flat chunks of at most
    /// `max_triangles` triangles (T-06), without building the intermediate
    /// [`BodyMesh`].
    ///
    /// Output equals [`chunk_mesh`](crate::chunk_mesh) applied to
    /// [`PreparedTessellation::finish`]; `max_triangles` must be positive.
    pub fn finish_chunks(
        self,
        outputs: Vec<Result<FaceTaskOutput, TessError>>,
        max_triangles: usize,
    ) -> Result<ChunkedMesh, TessError> {
        self.finish_chunks_cancellable(outputs, max_triangles, &CancelToken::never())
    }

    /// Cancellable form of [`PreparedTessellation::finish_chunks`].
    pub fn finish_chunks_cancellable(
        self,
        mut outputs: Vec<Result<FaceTaskOutput, TessError>>,
        max_triangles: usize,
        cancel: &CancelToken,
    ) -> Result<ChunkedMesh, TessError> {
        if max_triangles == 0 {
            return Err(TessError::InvalidParameter("chunk triangle limit"));
        }
        let face_count = self.face_caches.len();
        if outputs.len() != face_count {
            return Err(TessError::InvalidTaskOutputs);
        }
        for output in &outputs {
            if let Err(error) = output {
                return Err(match error {
                    TessError::Canceled => TessError::Canceled,
                    other => other.clone(),
                });
            }
        }
        let splits = shared_chord_splits(self.body, self.base_count, &outputs);
        for (face_index, uvs) in splits {
            cancel.check()?;
            outputs[face_index] = Ok(self.tessellate_face_forced(face_index, &uvs, cancel)?);
        }
        let PreparedTessellation {
            body,
            sampling,
            base_count,
            ..
        } = self;
        let polylines = sampling.polylines(body, cancel)?;
        let mut sink = crate::buffers::ChunkSink::new(max_triangles, face_count);
        let mut errors = Vec::new();
        let mut offset = 0usize;
        for (face_index, output) in outputs.into_iter().enumerate() {
            cancel.check()?;
            let face = FaceId(face_index as u32);
            let task = match output {
                Ok(task) if task.face == face => task,
                _ => return Err(TessError::InvalidTaskOutputs),
            };
            let local_points = task.attempt.local_points;
            let face_offset = offset;
            offset += local_points.len();
            match task.attempt.outcome {
                Ok(result) => {
                    let geometry = body.face(face).map_err(|_| TessError::Missing)?;
                    let eval = if result.transposed {
                        SurfaceEval::new_transposed(&geometry.surface)
                    } else {
                        SurfaceEval::new(&geometry.surface)
                    };
                    let sense = geometry.sense;
                    let map_gid = |gid: u32| -> u32 {
                        let index = gid as usize;
                        if index < base_count {
                            gid
                        } else {
                            (base_count + face_offset + (index - base_count)) as u32
                        }
                    };
                    let position = |gid: u32| -> [f64; 3] {
                        let index = gid as usize;
                        if index < base_count {
                            sampling
                                .pool
                                .points
                                .get(index)
                                .copied()
                                .map(to_array)
                                .unwrap_or([0.0; 3])
                        } else {
                            local_points
                                .get(index - base_count)
                                .copied()
                                .map(to_array)
                                .unwrap_or([0.0; 3])
                        }
                    };
                    let mut triangles = Vec::with_capacity(result.triangles.len());
                    for tri in result.triangles {
                        let (Some(n0), Some(n1), Some(n2)) = (
                            result.nodes.get(tri[0] as usize),
                            result.nodes.get(tri[1] as usize),
                            result.nodes.get(tri[2] as usize),
                        ) else {
                            continue;
                        };
                        let geom = (n1.pos - n0.pos).cross(&(n2.pos - n0.pos));
                        let len = geom.norm();
                        let geom_n = if len > 1e-30 {
                            geom / len
                        } else {
                            Vector3::new(0.0, 0.0, 1.0)
                        };
                        let mut corner = [[0.0f64; 3]; 3];
                        for (slot, node) in [n0, n1, n2].iter().enumerate() {
                            let n = match node.normal {
                                Some(n) => n,
                                None => eval.normal(node.uv.x, node.uv.y).unwrap_or(geom_n),
                            };
                            corner[slot] = to_array(Point3::from(if sense { n } else { -n }));
                        }
                        let gids = [map_gid(n0.gid), map_gid(n1.gid), map_gid(n2.gid)];
                        let positions = [position(n0.gid), position(n1.gid), position(n2.gid)];
                        triangles.push((gids, positions, corner));
                    }
                    sink.push_face(face, triangles);
                }
                Err(TessError::Canceled) => return Err(TessError::Canceled),
                Err(reason) => errors.push(FaceFailure { face, reason }),
            }
        }
        let (mut chunks, face_chunks) = sink.finish();
        crate::buffers::attach_polylines(body, &mut chunks, &face_chunks, &polylines);
        Ok(ChunkedMesh {
            chunks,
            errors,
            max_triangles,
        })
    }
}

/// Per face, the parameter-plane midpoints of the boundary-point chords
/// that more than two triangles of different faces joined, and therefore
/// have to be split so the mesh edge stops being non-manifold.
///
/// Only chords whose both ends are shared boundary points are considered:
/// a face's own interior points are unique to it, so two faces cannot join
/// the same pair through them. An interior chord is used by two triangles
/// of its face, so a chord two faces joined is used four times; boundary
/// chords are excluded by their fixed flag.
fn shared_chord_splits(
    body: &Body,
    base_count: usize,
    outputs: &[Result<FaceTaskOutput, TessError>],
) -> Vec<(usize, Vec<Vec2>)> {
    struct Inner {
        gids: (u32, u32),
        local: (u32, u32),
        uv_a: Vec2,
        uv_c: Vec2,
    }
    let face_count = outputs.len();
    let mut boundary: Vec<BTreeSet<(u32, u32)>> = vec![BTreeSet::new(); face_count];
    let mut counts: BTreeMap<(u32, u32), usize> = BTreeMap::new();
    let mut inner: Vec<Vec<Inner>> = (0..face_count).map(|_| Vec::new()).collect();
    for (fi, output) in outputs.iter().enumerate() {
        let Ok(task) = output else { continue };
        let Ok(result) = &task.attempt.outcome else {
            continue;
        };
        boundary[fi] = result.boundary_edges.iter().copied().collect();
        for tri in &result.triangles {
            let nodes = tri.map(|v| result.nodes.get(v as usize));
            let [Some(n0), Some(n1), Some(n2)] = nodes else {
                continue;
            };
            let gids = [n0.gid, n1.gid, n2.gid];
            if gids[0] == gids[1] || gids[1] == gids[2] || gids[2] == gids[0] {
                continue;
            }
            let corners = [n0, n1, n2];
            for k in 0..3 {
                let a = tri[k];
                let c = tri[(k + 1) % 3];
                let local = if a < c { (a, c) } else { (c, a) };
                if boundary[fi].contains(&local) {
                    continue;
                }
                let (ga, gc) = (gids[k], gids[(k + 1) % 3]);
                let gids = if ga < gc { (ga, gc) } else { (gc, ga) };
                *counts.entry(gids).or_default() += 1;
                inner[fi].push(Inner {
                    gids,
                    local,
                    uv_a: corners[k].uv,
                    uv_c: corners[(k + 1) % 3].uv,
                });
            }
        }
    }
    let mut forced: BTreeMap<usize, Vec<Vec2>> = BTreeMap::new();
    let mut seen: BTreeMap<usize, BTreeSet<(u32, u32)>> = BTreeMap::new();
    for (fi, edges) in inner.iter().enumerate() {
        let Ok(task) = &outputs[fi] else { continue };
        let Ok(result) = &task.attempt.outcome else {
            continue;
        };
        let Ok(geometry) = body.face(FaceId(fi as u32)) else {
            continue;
        };
        let eval = if result.transposed {
            SurfaceEval::new_transposed(&geometry.surface)
        } else {
            SurfaceEval::new(&geometry.surface)
        };
        let periods = eval.periods();
        let seen = seen.entry(fi).or_default();
        for edge in edges {
            if edge.gids.0 as usize >= base_count || edge.gids.1 as usize >= base_count {
                continue;
            }
            if counts.get(&edge.gids).copied().unwrap_or(0) <= 2 {
                continue;
            }
            if !seen.insert(edge.local) {
                continue;
            }
            let uv = (edge.uv_a + facing(edge.uv_c, edge.uv_a, periods)) * 0.5;
            forced.entry(fi).or_default().push(uv);
        }
    }
    forced.into_iter().collect()
}

/// The image of `uv` nearest `toward` along each periodic axis: a chord's
/// two ends can sit a whole period apart in the parameter plane, and the
/// midpoint has to be taken on one sheet.
fn facing(uv: Vec2, toward: Vec2, periods: (Option<f64>, Option<f64>)) -> Vec2 {
    let shift = |value: f64, target: f64, period: Option<f64>| match period {
        Some(p) if p > 0.0 => value + ((target - value) / p).round() * p,
        _ => value,
    };
    Vec2::new(
        shift(uv.x, toward.x, periods.0),
        shift(uv.y, toward.y, periods.1),
    )
}

/// Samples one edge's curve parameters for a tessellation run.
///
/// This is one independent work item of the edge stage: callers may evaluate
/// it for different edges in parallel and pass the resulting table, indexed
/// by edge id, to
/// [`PreparedTessellation::prepare_with_edge_parameters`].
pub fn sample_edge_parameters(
    body: &Body,
    edge: EdgeId,
    params: &TessellationParams,
    cancel: &CancelToken,
) -> Result<Vec<f64>, TessError> {
    validate(params)?;
    crate::edge_sampler::EdgeSampler::new(body, params)?.sample(edge, cancel)
}
