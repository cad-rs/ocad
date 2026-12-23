//! Provenance from imported STEP entity ids to the built body topology.
//!
//! The reference readers bind each translated STEP topological item to the
//! shape they build and keep that map beside the transfer process; the Rust
//! reference's assembly keeps per-face and per-edge origin ids on the built
//! record. [`BodySource`] is the equivalent sidecar here: parallel vectors
//! indexed by the kernel topology id, with `None` for synthetic entities the
//! reader creates itself (seams, welded tessellation vertices, polygon-loop
//! edges and transformed replicas).

use std::collections::BTreeMap;

use ocad_topo::{EdgeId, FaceId, ShellId, SolidId, VertexId};

/// One kernel topology entity referenced by its STEP entity id.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SourceTopology {
    /// Vertex.
    Vertex(VertexId),
    /// Edge.
    Edge(EdgeId),
    /// Face.
    Face(FaceId),
    /// Shell.
    Shell(ShellId),
    /// Solid.
    Solid(SolidId),
}

/// STEP source ids for one built body, in kernel topology id order.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct BodySource {
    /// The representation item entity the body was built from (solid, shell
    /// model, face-based model, or the item's own id for other builders).
    pub item: u64,
    /// Source entity id per vertex.
    pub vertices: Vec<Option<u64>>,
    /// Underlying `CARTESIAN_POINT` id per vertex, when the vertex was built
    /// from a point record (the reference reader binds cartesian points to
    /// vertices alongside the vertex records).
    pub points: Vec<Option<u64>>,
    /// Source entity id per edge.
    pub edges: Vec<Option<u64>>,
    /// Source underlying edge geometry `EDGE_CURVE` curve id per edge.
    pub edge_curves: Vec<Option<u64>>,
    /// Source entity id per face.
    pub faces: Vec<Option<u64>>,
    /// Source underlying surface entity id per face.
    pub face_surfaces: Vec<Option<u64>>,
    /// Source entity id per shell.
    pub shells: Vec<Option<u64>>,
    /// Source entity id per solid.
    pub solids: Vec<Option<u64>>,
}

impl BodySource {
    /// Resolves the STEP item names of this source's topology entities.
    pub fn labels(&self, names: &BTreeMap<u64, String>) -> BodyLabels {
        let pick = |values: &[Option<u64>]| -> Vec<Option<String>> {
            values
                .iter()
                .map(|source| source.and_then(|id| names.get(&id)).cloned())
                .collect()
        };
        BodyLabels {
            body: names.get(&self.item).cloned(),
            vertices: pick(&self.vertices),
            edges: pick(&self.edges),
            faces: pick(&self.faces),
            shells: pick(&self.shells),
            solids: pick(&self.solids),
        }
    }

    /// A source with only the top-level item id (builders that do not map
    /// their synthetic topology back to STEP records).
    pub fn item_only(item: u64) -> Self {
        Self {
            item,
            ..Self::default()
        }
    }

    /// The underlying cartesian point entity id of a vertex, if any.
    pub fn point_id(&self, vertex: VertexId) -> Option<u64> {
        self.points.get(vertex.0 as usize).copied().flatten()
    }

    /// The STEP entity id of a kernel topology entity.
    pub fn step_id(&self, entity: SourceTopology) -> Option<u64> {
        let slot = |values: &[Option<u64>], index: u32| -> Option<u64> {
            values.get(index as usize).copied().flatten()
        };
        match entity {
            SourceTopology::Vertex(id) => slot(&self.vertices, id.0),
            SourceTopology::Edge(id) => slot(&self.edges, id.0),
            SourceTopology::Face(id) => slot(&self.faces, id.0),
            SourceTopology::Shell(id) => slot(&self.shells, id.0),
            SourceTopology::Solid(id) => slot(&self.solids, id.0),
        }
    }

    /// Resolves a STEP entity id to the kernel topology entity built from
    /// it, if this body carries one.
    pub fn find(&self, step_id: u64) -> Option<SourceTopology> {
        let find = |values: &[Option<u64>]| -> Option<u32> {
            values
                .iter()
                .position(|source| *source == Some(step_id))
                .and_then(|index| u32::try_from(index).ok())
        };
        if let Some(index) = find(&self.faces) {
            return Some(SourceTopology::Face(FaceId(index)));
        }
        if let Some(index) = find(&self.edges) {
            return Some(SourceTopology::Edge(EdgeId(index)));
        }
        if let Some(index) = find(&self.vertices) {
            return Some(SourceTopology::Vertex(VertexId(index)));
        }
        if let Some(index) = find(&self.points) {
            return Some(SourceTopology::Vertex(VertexId(index)));
        }
        if let Some(index) = find(&self.shells) {
            return Some(SourceTopology::Shell(ShellId(index)));
        }
        if let Some(index) = find(&self.solids) {
            return Some(SourceTopology::Solid(SolidId(index)));
        }
        None
    }
}

/// Names of one body's topology entities, in kernel topology id order.
/// Each entry is the non-empty STEP item name of the source entity, when
/// present.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct BodyLabels {
    /// Name of the body's top-level source representation item, when named.
    pub body: Option<String>,
    /// Names per vertex.
    pub vertices: Vec<Option<String>>,
    /// Names per edge.
    pub edges: Vec<Option<String>>,
    /// Names per face.
    pub faces: Vec<Option<String>>,
    /// Names per shell.
    pub shells: Vec<Option<String>>,
    /// Names per solid.
    pub solids: Vec<Option<String>>,
}

impl BodyLabels {
    /// Name of the body's top-level item.
    pub fn body(&self) -> Option<&str> {
        self.body.as_deref()
    }

    /// Name of a vertex.
    pub fn vertex(&self, vertex: VertexId) -> Option<&str> {
        self.vertices
            .get(vertex.0 as usize)
            .and_then(|name| name.as_deref())
    }

    /// Name of an edge.
    pub fn edge(&self, edge: EdgeId) -> Option<&str> {
        self.edges
            .get(edge.0 as usize)
            .and_then(|name| name.as_deref())
    }

    /// Name of a face.
    pub fn face(&self, face: FaceId) -> Option<&str> {
        self.faces
            .get(face.0 as usize)
            .and_then(|name| name.as_deref())
    }

    /// Name of a shell.
    pub fn shell(&self, shell: ShellId) -> Option<&str> {
        self.shells
            .get(shell.0 as usize)
            .and_then(|name| name.as_deref())
    }

    /// Name of a solid.
    pub fn solid(&self, solid: SolidId) -> Option<&str> {
        self.solids
            .get(solid.0 as usize)
            .and_then(|name| name.as_deref())
    }

    /// Finds the first vertex carrying `name`.
    pub fn find_vertex(&self, name: &str) -> Option<VertexId> {
        find_named(&self.vertices, name).map(|index| VertexId(index as u32))
    }

    /// Finds the first edge carrying `name`.
    pub fn find_edge(&self, name: &str) -> Option<EdgeId> {
        find_named(&self.edges, name).map(|index| EdgeId(index as u32))
    }

    /// Finds the first face carrying `name`.
    pub fn find_face(&self, name: &str) -> Option<FaceId> {
        find_named(&self.faces, name).map(|index| FaceId(index as u32))
    }

    /// Finds the first shell carrying `name`.
    pub fn find_shell(&self, name: &str) -> Option<ShellId> {
        find_named(&self.shells, name).map(|index| ShellId(index as u32))
    }

    /// Finds the first solid carrying `name`.
    pub fn find_solid(&self, name: &str) -> Option<SolidId> {
        find_named(&self.solids, name).map(|index| SolidId(index as u32))
    }

    /// Finds the topology entity of `source`'s kind carrying the same name.
    pub fn resolve(&self, source: SourceTopology, label: &BodyLabels) -> Option<SourceTopology> {
        let name = match source {
            SourceTopology::Vertex(vertex) => label.vertex(vertex)?,
            SourceTopology::Edge(edge) => label.edge(edge)?,
            SourceTopology::Face(face) => label.face(face)?,
            SourceTopology::Shell(shell) => label.shell(shell)?,
            SourceTopology::Solid(solid) => label.solid(solid)?,
        };
        match source {
            SourceTopology::Vertex(_) => self.find_vertex(name).map(SourceTopology::Vertex),
            SourceTopology::Edge(_) => self.find_edge(name).map(SourceTopology::Edge),
            SourceTopology::Face(_) => self.find_face(name).map(SourceTopology::Face),
            SourceTopology::Shell(_) => self.find_shell(name).map(SourceTopology::Shell),
            SourceTopology::Solid(_) => self.find_solid(name).map(SourceTopology::Solid),
        }
    }
}

fn find_named(values: &[Option<String>], name: &str) -> Option<usize> {
    values
        .iter()
        .position(|value| value.as_deref() == Some(name))
}

/// A named group of body topology entities, with an optional tag payload
/// carried by the STEP `GROUP` description.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BodyGroup {
    /// Group name.
    pub name: String,
    /// Optional description/tag payload.
    pub description: Option<String>,
    /// Member topology entities in applied order.
    pub members: Vec<SourceTopology>,
}

impl BodyGroup {
    /// Rebinds members from one body's labels to another body's labels by
    /// matching entity names. The source and target labels normally come
    /// from different files or from a rewritten copy of the same file.
    /// Members whose name is missing or absent from `target` are kept
    /// unchanged; returns the number rebound.
    pub fn rebind_by_name(&mut self, source: &BodyLabels, target: &BodyLabels) -> usize {
        let mut rebound = 0;
        for member in &mut self.members {
            if let Some(found) = target.resolve(*member, source) {
                if found != *member {
                    *member = found;
                }
                rebound += 1;
            }
        }
        rebound
    }
}

/// One built body together with the STEP source ids of its topology.
#[derive(Debug, Clone)]
pub struct MappedBody {
    /// Built local-coordinate body.
    pub body: ocad_brep::Body,
    /// STEP entity ids backing its topology.
    pub source: BodySource,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn groups_rebind_members_by_entity_names() {
        let source = BodyLabels {
            body: Some("part".into()),
            vertices: vec![Some("v0".into()), Some("v1".into())],
            edges: vec![Some("e0".into()), Some("e1".into())],
            faces: vec![Some("f0".into()), Some("f1".into())],
            shells: vec![Some("s0".into())],
            solids: vec![Some("solid0".into())],
        };
        let target = BodyLabels {
            body: Some("part-copy".into()),
            vertices: vec![Some("v1".into()), Some("v0".into())],
            edges: vec![Some("e1".into()), Some("e0".into())],
            faces: vec![Some("f1".into()), Some("f0".into())],
            shells: vec![Some("s0".into())],
            solids: vec![Some("solid0".into())],
        };
        let mut group = BodyGroup {
            name: "material".into(),
            description: Some("steel".into()),
            members: vec![
                SourceTopology::Vertex(VertexId(0)),
                SourceTopology::Edge(EdgeId(0)),
                SourceTopology::Face(FaceId(0)),
                SourceTopology::Shell(ShellId(0)),
                SourceTopology::Solid(SolidId(0)),
            ],
        };
        assert_eq!(group.rebind_by_name(&source, &target), 5);
        assert_eq!(
            group.members,
            vec![
                SourceTopology::Vertex(VertexId(1)),
                SourceTopology::Edge(EdgeId(1)),
                SourceTopology::Face(FaceId(1)),
                SourceTopology::Shell(ShellId(0)),
                SourceTopology::Solid(SolidId(0)),
            ]
        );
        assert_eq!(target.find_vertex("v0"), Some(VertexId(1)));
        assert_eq!(target.find_edge("e1"), Some(EdgeId(0)));
        assert_eq!(target.find_face("missing"), None);
    }
}
