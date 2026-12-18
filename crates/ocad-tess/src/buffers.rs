//! Flat, chunked mesh buffers (T-06).
//!
//! [`BodyMesh`] is the topology-oriented result used inside the kernel.
//! [`chunk_mesh`] turns it into contiguous `f64`/`u32` buffers split into
//! bounded chunks with chunk-local vertex indices, so a wasm or GPU boundary
//! can copy each chunk as bytes without chasing nested vectors. All streams
//! stay in `f64` inside the kernel; only the consumer narrows to `f32`.
//! [`PreparedTessellation::finish_chunks`](crate::PreparedTessellation::finish_chunks)
//! streams face outputs straight into the same chunks without building the
//! intermediate [`BodyMesh`].

use ocad_brep::Body;
use ocad_topo::{EdgeId, FaceId};

use crate::{BodyMesh, EdgeClass, EdgePolyline, FaceFailure, TessError};

/// A face's triangle range inside one chunk.
///
/// `start` and `count` are triangle indices local to the chunk. A face
/// spanning two chunks appears once in each chunk it touches.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChunkFace {
    /// The face.
    pub face: FaceId,
    /// First triangle in the chunk's triangle stream.
    pub start: usize,
    /// Number of triangles of this face in the chunk.
    pub count: usize,
}

/// One edge polyline inside a chunk's flat polyline point buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChunkPolyline {
    /// The edge.
    pub edge: EdgeId,
    /// First point in the chunk's `polyline_points` buffer.
    pub start: usize,
    /// Number of points of this polyline.
    pub count: usize,
    /// Display class of the edge.
    pub class: EdgeClass,
}

/// One self-contained chunk of flat mesh buffers.
///
/// Invariants: `positions` holds `3 * vertex_count` values; `indices` holds
/// `3 * triangle_count` chunk-local indices into `positions`; `normals`
/// holds `9 * triangle_count` values (three corners per triangle, matching
/// the triangle order); `polyline_points` holds `3 * point_count` values
/// referenced by [`ChunkPolyline`] entries.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MeshChunk {
    /// Vertex positions as `x, y, z` triples, chunk-local.
    pub positions: Vec<f64>,
    /// Per-corner normals as `x, y, z` triples, three corners per triangle.
    pub normals: Vec<f64>,
    /// Triangle vertex indices, three per triangle, into `positions`.
    pub indices: Vec<u32>,
    /// Per-face triangle ranges local to this chunk, in face order.
    pub faces: Vec<ChunkFace>,
    /// Polyline points as `x, y, z` triples.
    pub polyline_points: Vec<f64>,
    /// Edge polylines stored in `polyline_points`, in topology edge order.
    pub polylines: Vec<ChunkPolyline>,
}

impl MeshChunk {
    /// Number of vertices in this chunk.
    pub fn vertex_count(&self) -> usize {
        self.positions.len() / 3
    }

    /// Number of triangles in this chunk.
    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }
}

/// A body's mesh split into flat chunks plus its face failures (T-06).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ChunkedMesh {
    /// Triangle chunks in deterministic face order, followed by an optional
    /// edge-only chunk for edges whose faces produced no triangles.
    pub chunks: Vec<MeshChunk>,
    /// Faces that failed, preserved from the source mesh.
    pub errors: Vec<FaceFailure>,
    /// Largest triangle count requested per chunk.
    pub max_triangles: usize,
}

impl ChunkedMesh {
    /// Total number of triangles across all chunks.
    pub fn triangle_count(&self) -> usize {
        self.chunks.iter().map(MeshChunk::triangle_count).sum()
    }

    /// Whether no chunk carries any triangle or polyline.
    pub fn is_empty(&self) -> bool {
        self.chunks
            .iter()
            .all(|chunk| chunk.indices.is_empty() && chunk.polylines.is_empty())
    }
}

/// Accumulates triangles into bounded chunks, remapping global vertex ids to
/// chunk-local indices in first-use order. Shared by [`chunk_mesh`] and the
/// streaming [`PreparedTessellation::finish_chunks`](crate::PreparedTessellation::finish_chunks).
pub(crate) struct ChunkSink {
    max_triangles: usize,
    chunks: Vec<MeshChunk>,
    current: MeshChunk,
    map: Vec<u32>,
    touched: Vec<u32>,
    face_chunks: Vec<Option<usize>>,
}

impl ChunkSink {
    pub(crate) fn new(max_triangles: usize, face_count: usize) -> Self {
        Self {
            max_triangles,
            chunks: Vec::new(),
            current: MeshChunk::default(),
            map: Vec::new(),
            touched: Vec::new(),
            face_chunks: vec![None; face_count],
        }
    }

    fn finish_current(&mut self) {
        for gid in self.touched.drain(..) {
            if let Some(slot) = self.map.get_mut(gid as usize) {
                *slot = u32::MAX;
            }
        }
        self.chunks.push(std::mem::take(&mut self.current));
    }

    fn push_triangle(&mut self, gids: [u32; 3], positions: [[f64; 3]; 3], normals: [[f64; 3]; 3]) {
        let mut local = [0u32; 3];
        for (slot, &gid) in gids.iter().enumerate() {
            let index = gid as usize;
            if self.map.len() <= index {
                self.map.resize(index + 1, u32::MAX);
            }
            let id = if self.map[index] != u32::MAX {
                self.map[index]
            } else {
                let id = (self.current.positions.len() / 3) as u32;
                self.current.positions.extend_from_slice(&positions[slot]);
                self.map[index] = id;
                self.touched.push(gid);
                id
            };
            local[slot] = id;
        }
        self.current.indices.extend_from_slice(&local);
        for corner in normals {
            self.current.normals.extend_from_slice(&corner);
        }
    }

    /// Appends one face's triangles, starting a new chunk whenever the
    /// current one is full and recording the face's range in every chunk it
    /// touches.
    pub(crate) fn push_face<I>(&mut self, face: FaceId, triangles: I)
    where
        I: IntoIterator<Item = ([u32; 3], [[f64; 3]; 3], [[f64; 3]; 3])>,
    {
        let face_index = face.0 as usize;
        let mut slice: Option<(usize, usize)> = None;
        for (gids, positions, normals) in triangles {
            if self.current.triangle_count() >= self.max_triangles {
                if let Some((start, count)) = slice.take() {
                    self.current.faces.push(ChunkFace { face, start, count });
                }
                self.finish_current();
            }
            if slice.is_none() {
                if self
                    .face_chunks
                    .get(face_index)
                    .is_some_and(|chunk| chunk.is_none())
                {
                    self.face_chunks[face_index] = Some(self.chunks.len());
                }
                slice = Some((self.current.triangle_count(), 0));
            }
            self.push_triangle(gids, positions, normals);
            if let Some((_, count)) = slice.as_mut() {
                *count += 1;
            }
        }
        if let Some((start, count)) = slice
            && count > 0
        {
            self.current.faces.push(ChunkFace { face, start, count });
        }
    }

    pub(crate) fn finish(mut self) -> (Vec<MeshChunk>, Vec<Option<usize>>) {
        if !self.current.indices.is_empty() {
            self.finish_current();
        }
        (self.chunks, self.face_chunks)
    }
}

/// Appends each edge polyline to the chunk of its first incident face (in
/// topology face order), or to a trailing edge-only chunk when no incident
/// face produced triangles.
pub(crate) fn attach_polylines(
    body: &Body,
    chunks: &mut Vec<MeshChunk>,
    face_chunks: &[Option<usize>],
    polylines: &[EdgePolyline],
) {
    let uses = crate::sampling::edge_face_uses(body);
    let mut trailing: Option<MeshChunk> = None;
    for polyline in polylines {
        let edge_index = polyline.edge.0 as usize;
        let target = uses.get(edge_index).and_then(|edge_uses| {
            edge_uses
                .iter()
                .find_map(|(face, _)| face_chunks.get(face.0 as usize).copied().flatten())
        });
        let chunk = match target {
            Some(index) => chunks.get_mut(index),
            None => {
                if trailing.is_none() {
                    trailing = Some(MeshChunk::default());
                }
                trailing.as_mut()
            }
        };
        let Some(chunk) = chunk else {
            continue;
        };
        let start = chunk.polyline_points.len() / 3;
        for point in &polyline.points {
            chunk.polyline_points.extend_from_slice(point);
        }
        chunk.polylines.push(ChunkPolyline {
            edge: polyline.edge,
            start,
            count: polyline.points.len(),
            class: polyline.class,
        });
    }
    if let Some(chunk) = trailing
        && !chunk.polylines.is_empty()
    {
        chunks.push(chunk);
    }
}

/// Splits a finished [`BodyMesh`] into flat chunks of at most `max_triangles`
/// triangles.
///
/// Triangle order, face ranges and per-corner normals are preserved; vertex
/// indices are rebased to each chunk's local vertex buffer. Every edge
/// polyline is emitted once, in the chunk of its first incident face (or in
/// a trailing edge-only chunk when no incident face produced triangles).
/// `max_triangles` must be positive.
pub fn chunk_mesh(
    body: &Body,
    mesh: &BodyMesh,
    max_triangles: usize,
) -> Result<ChunkedMesh, TessError> {
    if max_triangles == 0 {
        return Err(TessError::InvalidParameter("chunk triangle limit"));
    }
    let face_count = body.topo().len_faces();
    let mut sink = ChunkSink::new(max_triangles, face_count);
    for face in &mesh.faces {
        let start = face.start.min(mesh.triangles.len());
        let end = start.saturating_add(face.count).min(mesh.triangles.len());
        let triangles = (start..end).filter_map(|index| {
            let gids = mesh.triangles.get(index).copied()?;
            let positions =
                gids.map(|gid| mesh.vertices.get(gid as usize).copied().unwrap_or([0.0; 3]));
            let normals = mesh.normals.get(index).copied().unwrap_or([[0.0; 3]; 3]);
            Some((gids, positions, normals))
        });
        sink.push_face(face.face, triangles);
    }
    let (mut chunks, face_chunks) = sink.finish();
    attach_polylines(body, &mut chunks, &face_chunks, &mesh.edges);
    Ok(ChunkedMesh {
        chunks,
        errors: mesh.errors.clone(),
        max_triangles,
    })
}

/// Tessellates `body` and returns its flat chunked output (T-06).
///
/// Equivalent to [`tessellate_body`](crate::tessellate_body) followed by
/// [`chunk_mesh`], but streams face outputs straight into the chunks without
/// building the intermediate [`BodyMesh`].
pub fn tessellate_body_chunks(
    body: &Body,
    params: &crate::TessellationParams,
    max_triangles: usize,
) -> Result<ChunkedMesh, TessError> {
    tessellate_body_chunks_cancellable(body, params, max_triangles, &crate::CancelToken::never())
}

/// Cancellable form of [`tessellate_body_chunks`].
pub fn tessellate_body_chunks_cancellable(
    body: &Body,
    params: &crate::TessellationParams,
    max_triangles: usize,
    cancel: &crate::CancelToken,
) -> Result<ChunkedMesh, TessError> {
    if max_triangles == 0 {
        return Err(TessError::InvalidParameter("chunk triangle limit"));
    }
    let prepared = crate::PreparedTessellation::prepare(body, params, cancel)?;
    let face_count = prepared.face_count();
    let mut outputs = Vec::with_capacity(face_count);
    for face_index in 0..face_count {
        cancel.check()?;
        outputs.push(prepared.tessellate_face(face_index, cancel));
    }
    prepared.finish_chunks_cancellable(outputs, max_triangles, cancel)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Point3, Vector3};
    use ocad_brep::{Curve3, Surface};
    use ocad_geom::{Line3, Plane};
    use ocad_math::Tolerances;
    use ocad_topo::{EdgeUse, Loop, Sense};

    /// An edge attaches to the first incident face that produced a chunk,
    /// skipping an earlier incident face that failed or produced no triangle.
    #[test]
    fn polyline_owner_skips_faces_without_chunks() {
        let tolerances = Tolerances::spike();
        let mut builder = ocad_build::BodyBuilder::new();
        let v0 = builder.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = builder.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v2 = builder.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let e0 = builder
            .add_edge_unchecked(
                Curve3::Line(Line3::try_new(Point3::origin(), Vector3::x()).unwrap()),
                (0.0, 1.0),
                v0,
                v1,
                tolerances.linear,
            )
            .unwrap();
        let e1 = builder
            .add_edge_unchecked(
                Curve3::Line(Line3::try_new(Point3::new(1.0, 0.0, 0.0), Vector3::y()).unwrap()),
                (0.0, 1.0),
                v1,
                v2,
                tolerances.linear,
            )
            .unwrap();
        let e2 = builder
            .add_edge_unchecked(
                Curve3::Line(Line3::try_new(Point3::new(0.0, 1.0, 0.0), Vector3::x()).unwrap()),
                (0.0, 1.0),
                v2,
                v0,
                tolerances.linear,
            )
            .unwrap();
        let loop_ = || Loop {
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
            ],
        };
        let surface =
            Surface::Plane(Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap());
        builder.add_face_unchecked(surface.clone(), true, vec![loop_()], &tolerances);
        builder.add_face_unchecked(surface, true, vec![loop_()], &tolerances);
        let body = builder.build();

        let mut chunks = vec![MeshChunk::default()];
        let face_chunks = [None, Some(0)];
        let polylines = vec![EdgePolyline {
            edge: e0,
            points: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            class: EdgeClass::Sharp,
        }];
        attach_polylines(&body, &mut chunks, &face_chunks, &polylines);
        assert_eq!(chunks.len(), 1);
        assert_eq!(chunks[0].polyline_points.len(), 6);
        assert_eq!(chunks[0].polylines.len(), 1);
    }
}
