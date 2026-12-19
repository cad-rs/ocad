//! Topology arena (K-01, K-11; TS-16 minimal slice).
//!
//! Entities live in `Vec` tables addressed by 32-bit typed indices; a face
//! owns its loops inline, a shell lists its faces with orientation, and a
//! solid references one outer shell plus any void shells. No geometry here —
//! [`ocad_brep`] binds points, curves, and surfaces to these indices.
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

/// A typed index into the vertex table.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct VertexId(pub u32);

/// A typed index into the edge table.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct EdgeId(pub u32);

/// A typed index into the face table.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct FaceId(pub u32);

/// A typed index into the shell table.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ShellId(pub u32);

/// A typed index into the solid table.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SolidId(pub u32);

/// The traversal orientation of one use: along the entity's own
/// start-to-end parametrization ([`Sense::Forward`]) or against it
/// ([`Sense::Reversed`]). Named instead of a bool because orientation
/// flips are the bug class a kernel keeps meeting — a flip is a match
/// arm, not a `!`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sense {
    /// Along the entity's own direction.
    Forward,
    /// Against the entity's own direction.
    Reversed,
}

impl Sense {
    /// The boundary conversion for file readers and fixtures; kernel
    /// logic names the sense directly.
    pub fn from_bool(forward: bool) -> Self {
        if forward {
            Sense::Forward
        } else {
            Sense::Reversed
        }
    }

    /// Whether this is the forward sense.
    pub fn is_forward(self) -> bool {
        matches!(self, Sense::Forward)
    }

    /// The opposite sense.
    pub fn flipped(self) -> Self {
        match self {
            Sense::Forward => Sense::Reversed,
            Sense::Reversed => Sense::Forward,
        }
    }
}

/// One use of an edge inside a loop, with its traversal orientation: the
/// loop runs along the edge curve or against it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EdgeUse {
    /// Which edge.
    pub edge: EdgeId,
    /// The traversal orientation against the edge's own direction.
    pub sense: Sense,
}

/// A closed path of edge uses in traversal order (owned by one face).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Loop {
    /// Edge uses in path order; each edge appears at most once per loop,
    /// except a seam edge of a periodic surface, which appears exactly
    /// twice with opposite orientations.
    pub uses: Vec<EdgeUse>,
}

/// Face payload: its boundary loops (the first loop is conventionally the
/// outer one; nesting is decided by classification, not storage).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct FaceData {
    /// Boundary loops; empty for an unbounded face.
    pub loops: Vec<Loop>,
    /// Interior loops carried by the face: open or closed paths that lie
    /// in the face interior and do not bound material. Kept apart from
    /// the boundary loops so area, tessellation, and closure checks see
    /// only the boundary.
    pub internal_loops: Vec<Loop>,
}

/// The four-way orientation flag a whole-shape use can carry, beside the
/// per-use senses already stored on edges and face uses. Only FORWARD and
/// REVERSED carry direction; INTERNAL and EXTERNAL mark shapes used as
/// interior/exterior regions, which the ocad carriers do not model beyond
/// keeping the flag.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Orientation {
    /// The shape is used along its own natural orientation.
    #[default]
    Forward,
    /// The shape is used against its own natural orientation.
    Reversed,
    /// The shape bounds the interior of its container.
    Internal,
    /// The shape lies outside its container's material.
    External,
}

impl Orientation {
    /// F R swap (I/E unchanged) — the flip a `reverse` of the whole shape
    /// applies.
    pub fn flipped(self) -> Self {
        match self {
            Orientation::Forward => Orientation::Reversed,
            Orientation::Reversed => Orientation::Forward,
            other => other,
        }
    }

    /// I E swap (F/R unchanged) — the flip a `complement` of the whole
    /// shape applies.
    pub fn complemented(self) -> Self {
        match self {
            Orientation::Internal => Orientation::External,
            Orientation::External => Orientation::Internal,
            other => other,
        }
    }

    /// Whether the flag carries a direction reversal (F or R).
    pub fn is_reversed(self) -> bool {
        matches!(self, Orientation::Reversed)
    }
}

/// Face use inside a shell, with the shell-level orientation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaceUse {
    /// Which face.
    pub face: FaceId,
    /// Whether the shell traversal agrees with the face's own orientation.
    pub sense: Sense,
}

/// Shell payload: the faces it bounds.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ShellData {
    /// Face uses of the shell.
    pub faces: Vec<FaceUse>,
}

/// Solid payload: one outer bounding shell and the void shells enclosed by
/// it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SolidData {
    /// The outer (closed) shell of the solid.
    pub shell: ShellId,
    /// Closed shells bounding internal voids.
    pub voids: Vec<ShellId>,
}

/// The topology arena.
#[derive(Debug, Clone, Default)]
pub struct Topology {
    vertices: Vec<Vec<EdgeId>>,
    edges: Vec<(VertexId, VertexId)>,
    faces: Vec<FaceData>,
    shells: Vec<ShellData>,
    solids: Vec<SolidData>,
}

impl Topology {
    /// An empty arena.
    pub fn new() -> Self {
        Self::default()
    }

    /// Number of vertices.
    pub fn len_vertices(&self) -> usize {
        self.vertices.len()
    }

    /// Number of edges.
    pub fn len_edges(&self) -> usize {
        self.edges.len()
    }

    /// Number of faces.
    pub fn len_faces(&self) -> usize {
        self.faces.len()
    }

    /// Number of shells.
    pub fn len_shells(&self) -> usize {
        self.shells.len()
    }

    /// Number of solids.
    pub fn len_solids(&self) -> usize {
        self.solids.len()
    }

    /// Adds a vertex; returns its index. The (later-filled) incident-edge
    /// list keeps the adjacency query K-11 needs without a rebuild.
    pub fn add_vertex(&mut self) -> VertexId {
        let id = VertexId(self.vertices.len() as u32);
        self.vertices.push(Vec::new());
        id
    }

    /// Start vertex of `edge`.
    pub fn edge_start(&self, edge: EdgeId) -> Option<VertexId> {
        self.edges.get(edge.0 as usize).map(|e| e.0)
    }

    /// End vertex of `edge`; a closed edge has `end == start`.
    pub fn edge_end(&self, edge: EdgeId) -> Option<VertexId> {
        self.edges.get(edge.0 as usize).map(|e| e.1)
    }

    /// Incident edges of `vertex`.
    pub fn vertex_edges(&self, vertex: VertexId) -> Option<&[EdgeId]> {
        self.vertices.get(vertex.0 as usize).map(|v| v.as_slice())
    }

    /// Adds an edge between two (already added) vertices and records the
    /// incidence on both; a closed edge has `start == end`.
    pub fn add_edge(&mut self, start: VertexId, end: VertexId) -> Option<EdgeId> {
        if start.0 as usize >= self.vertices.len() || end.0 as usize >= self.vertices.len() {
            return None;
        }
        let id = EdgeId(self.edges.len() as u32);
        self.edges.push((start, end));
        self.vertices[start.0 as usize].push(id);
        if end != start {
            self.vertices[end.0 as usize].push(id);
        }
        Some(id)
    }

    /// Adds a face with the given loops.
    pub fn add_face(&mut self, loops: Vec<Loop>) -> FaceId {
        let id = FaceId(self.faces.len() as u32);
        self.faces.push(FaceData {
            loops,
            internal_loops: Vec::new(),
        });
        id
    }

    /// Boundary loops of `face`.
    pub fn face_loops(&self, face: FaceId) -> Option<&[Loop]> {
        self.faces.get(face.0 as usize).map(|f| f.loops.as_slice())
    }

    /// Interior loops of `face`.
    pub fn face_internal_loops(&self, face: FaceId) -> Option<&[Loop]> {
        self.faces
            .get(face.0 as usize)
            .map(|f| f.internal_loops.as_slice())
    }

    /// Attaches one interior loop to an already-added face.
    pub fn add_internal_loop(&mut self, face: FaceId, loop_: Loop) -> bool {
        if let Some(data) = self.faces.get_mut(face.0 as usize) {
            data.internal_loops.push(loop_);
            true
        } else {
            false
        }
    }

    /// Adds a shell over the given face uses.
    pub fn add_shell(&mut self, faces: Vec<FaceUse>) -> ShellId {
        let id = ShellId(self.shells.len() as u32);
        self.shells.push(ShellData { faces });
        id
    }

    /// Face uses of `shell`.
    pub fn shell_faces(&self, shell: ShellId) -> Option<&[FaceUse]> {
        self.shells
            .get(shell.0 as usize)
            .map(|s| s.faces.as_slice())
    }

    /// Adds a solid over one (already added) shell.
    pub fn add_solid(&mut self, shell: ShellId) -> Option<SolidId> {
        self.add_solid_with_voids(shell, Vec::new())
    }

    /// Adds a solid over an outer shell and its void shells (all already
    /// added).
    pub fn add_solid_with_voids(&mut self, shell: ShellId, voids: Vec<ShellId>) -> Option<SolidId> {
        let in_range = |s: ShellId| (s.0 as usize) < self.shells.len();
        if !in_range(shell) || !voids.iter().all(|&s| in_range(s)) {
            return None;
        }
        let id = SolidId(self.solids.len() as u32);
        self.solids.push(SolidData { shell, voids });
        Some(id)
    }

    /// Outer shell of `solid`.
    pub fn solid_shell(&self, solid: SolidId) -> Option<ShellId> {
        self.solids.get(solid.0 as usize).map(|s| s.shell)
    }

    /// Void shells of `solid`.
    pub fn solid_voids(&self, solid: SolidId) -> Option<&[ShellId]> {
        self.solids
            .get(solid.0 as usize)
            .map(|s| s.voids.as_slice())
    }

    /// Every edge use of one face's boundary loops, in loop order.
    pub fn iter_face_edge_uses(&self, face: FaceId) -> impl Iterator<Item = EdgeUse> + '_ {
        self.faces
            .get(face.0 as usize)
            .into_iter()
            .flat_map(|f| f.loops.iter())
            .flat_map(|l| l.uses.iter().copied())
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    /// A tetrahedron-like closed shell on four vertices is too much for a
    /// unit test; two triangles sharing one edge suffice to exercise the
    /// incidence bookkeeping.
    #[test]
    fn shell_with_two_faces_shares_an_edge() {
        let mut topo = Topology::new();
        let v: Vec<VertexId> = (0..4).map(|_| topo.add_vertex()).collect();
        let e01 = topo.add_edge(v[0], v[1]).unwrap();
        let e12 = topo.add_edge(v[1], v[2]).unwrap();
        let e20 = topo.add_edge(v[2], v[0]).unwrap();
        let e13 = topo.add_edge(v[1], v[3]).unwrap();
        let e31 = topo.add_edge(v[3], v[1]).unwrap();
        assert_eq!(topo.edge_start(e01), Some(v[0]));
        assert_eq!(topo.edge_end(e01), Some(v[1]));
        assert_eq!(topo.vertex_edges(v[1]), Some(&[e01, e12, e13, e31][..]));

        let f1 = topo.add_face(vec![
            Loop {
                uses: vec![
                    EdgeUse {
                        edge: e01,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: e12,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: e20,
                        sense: Sense::Forward,
                    },
                ],
            },
            Loop::default(),
        ]);
        let f2 = topo.add_face(vec![Loop {
            uses: vec![EdgeUse {
                edge: e13,
                sense: Sense::Forward,
            }],
        }]);
        assert_eq!(topo.face_loops(f1).unwrap().len(), 2);
        assert_eq!(topo.iter_face_edge_uses(f2).count(), 1);

        let shell = topo.add_shell(vec![
            FaceUse {
                face: f1,
                sense: Sense::Forward,
            },
            FaceUse {
                face: f2,
                sense: Sense::Reversed,
            },
        ]);
        let solid = topo.add_solid(shell).unwrap();
        assert_eq!(topo.solid_shell(solid), Some(shell));
        assert_eq!(topo.solid_voids(solid), Some(&[][..]));
        assert_eq!(topo.len_solids(), 1);

        let void_shell = topo.add_shell(Vec::new());
        let voided = topo.add_solid_with_voids(shell, vec![void_shell]).unwrap();
        assert_eq!(topo.solid_shell(voided), Some(shell));
        assert_eq!(topo.solid_voids(voided), Some(&[void_shell][..]));
        assert_eq!(topo.len_solids(), 2);
    }

    #[test]
    fn out_of_range_lookups_are_none() {
        let topo = Topology::new();
        assert_eq!(topo.edge_start(EdgeId(0)), None);
        assert_eq!(topo.face_loops(FaceId(3)), None);
        assert_eq!(topo.shell_faces(ShellId(1)), None);
        assert_eq!(topo.solid_shell(SolidId(0)), None);
        let mut topo = Topology::new();
        let v = topo.add_vertex();
        assert_eq!(topo.add_edge(v, VertexId(99)), None);
        assert_eq!(topo.add_solid(ShellId(7)), None);
    }
}
