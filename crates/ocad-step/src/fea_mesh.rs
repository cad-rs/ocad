//! Finite-element mesh construction from AP209/AP242 FEA records.
//!
//! Resolves each `FEA_MODEL_3D`'s nodes to world-space coordinates and its
//! `VOLUME_3D_ELEMENT_REPRESENTATION` records to indexed linear volume cells
//! (hexahedron, wedge, tetrahedron or pyramid). Element faces are oriented
//! outward and deduplicated so shared internal faces cancel, leaving an
//! outward-oriented boundary triangle surface.

use std::collections::BTreeMap;

use nalgebra::{Point3, Vector3};

use crate::fea::{FeaElementDescriptorRecord, FeaNodeRecord};
use crate::geom::{MappedFile, MappedPoint};

/// Linear volume element shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeaElementShape {
    /// Eight-node hexahedron.
    Hexahedron,
    /// Six-node wedge (triangular prism).
    Wedge,
    /// Four-node tetrahedron.
    Tetrahedron,
    /// Five-node pyramid.
    Pyramid,
}

impl FeaElementShape {
    /// Number of corner nodes for this linear element shape.
    pub fn node_count(self) -> usize {
        match self {
            Self::Hexahedron => 8,
            Self::Wedge => 6,
            Self::Tetrahedron => 4,
            Self::Pyramid => 5,
        }
    }

    fn faces(self) -> &'static [&'static [usize]] {
        match self {
            Self::Hexahedron => &[
                &[0, 1, 2, 3],
                &[4, 5, 6, 7],
                &[0, 1, 5, 4],
                &[1, 2, 6, 5],
                &[2, 3, 7, 6],
                &[3, 0, 4, 7],
            ],
            Self::Wedge => &[
                &[0, 1, 2],
                &[3, 4, 5],
                &[0, 1, 4, 3],
                &[1, 2, 5, 4],
                &[2, 0, 3, 5],
            ],
            Self::Tetrahedron => &[&[0, 1, 2], &[0, 1, 3], &[0, 2, 3], &[1, 2, 3]],
            Self::Pyramid => &[
                &[0, 1, 2, 3],
                &[0, 1, 4],
                &[1, 2, 4],
                &[2, 3, 4],
                &[3, 0, 4],
            ],
        }
    }
}

/// One resolved finite-element node.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaMeshNode {
    /// `NODE` / `DUMMY_NODE` entity id.
    pub node: u64,
    /// Node name.
    pub name: Option<String>,
    /// Resolved 3D coordinates in millimetres.
    pub point: Point3<f64>,
    /// Whether the record is a `DUMMY_NODE`.
    pub dummy: bool,
}

/// One resolved finite-element volume element.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaMeshElement {
    /// `VOLUME_3D_ELEMENT_REPRESENTATION` entity id.
    pub element: u64,
    /// Element name.
    pub name: Option<String>,
    /// Linear element shape.
    pub shape: FeaElementShape,
    /// Indices into [`FeaMesh::nodes`], in the record's node order.
    pub nodes: Vec<usize>,
    /// Element descriptor entity id.
    pub descriptor: Option<u64>,
    /// Material entity id.
    pub material: Option<u64>,
}

/// Category of one FE mesh construction issue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeaMeshIssueKind {
    /// A referenced node, point or descriptor is absent.
    MissingReference,
    /// A referenced entity has the wrong kind.
    WrongReferenceKind,
    /// The element descriptor shape is not one of the four supported linear
    /// volume shapes.
    UnsupportedShape,
    /// Node count, node uniqueness or face geometry is invalid for the shape.
    InvalidConnectivity,
    /// More than two elements share a face.
    NonManifoldBoundary,
    /// Two elements share a face with the same outward orientation.
    InconsistentOrientation,
}

/// One FE mesh construction issue.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaMeshIssue {
    /// Entity id that carries the issue.
    pub entity_id: u64,
    /// Issue category.
    pub kind: FeaMeshIssueKind,
    /// Human-readable description.
    pub message: String,
}

/// Resolved volume mesh of one `FEA_MODEL_3D`.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaMesh {
    /// Owning `FEA_MODEL_3D` entity id.
    pub model: u64,
    /// Resolved nodes in entity-id order.
    pub nodes: Vec<FeaMeshNode>,
    /// Resolved elements in entity-id order.
    pub elements: Vec<FeaMeshElement>,
    /// Outward-oriented boundary surface triangles as indices into `nodes`.
    pub boundary_triangles: Vec<[u32; 3]>,
    /// Construction issues in entity-id order.
    pub issues: Vec<FeaMeshIssue>,
}

impl FeaMesh {
    /// Axis-aligned bounds of the resolved nodes.
    pub fn bounds(&self) -> Option<(Point3<f64>, Point3<f64>)> {
        let first = self.nodes.first()?.point;
        let mut min = first;
        let mut max = first;
        for node in &self.nodes {
            min = min.inf(&node.point);
            max = max.sup(&node.point);
        }
        Some((min, max))
    }

    /// Signed enclosed volume from the outward-oriented boundary surface.
    /// Empty meshes return zero.
    pub fn volume(&self) -> f64 {
        let mut volume = 0.0;
        for triangle in &self.boundary_triangles {
            let [a, b, c] = *triangle;
            let Some(a) = self.nodes.get(a as usize) else {
                continue;
            };
            let Some(b) = self.nodes.get(b as usize) else {
                continue;
            };
            let Some(c) = self.nodes.get(c as usize) else {
                continue;
            };
            volume += a.point.coords.dot(&b.point.coords.cross(&c.point.coords)) / 6.0;
        }
        volume
    }
}

impl MappedFile {
    /// Builds the mesh of one `FEA_MODEL_3D`. Returns `None` when the model
    /// record is absent.
    pub fn fea_mesh(&self, model_id: u64) -> Option<FeaMesh> {
        if !self
            .fea
            .models
            .iter()
            .any(|model| model.entity_id == model_id)
        {
            return None;
        }
        let mut issues = Vec::new();
        let mut nodes = Vec::new();
        let mut node_index = BTreeMap::new();
        for node in &self.fea.nodes {
            if node.model.is_some_and(|model| model != model_id) {
                continue;
            }
            let point = resolve_node_point(self, node, &mut issues);
            let Some(point) = point else {
                continue;
            };
            let index = nodes.len();
            node_index.insert(node.entity_id, index);
            nodes.push(FeaMeshNode {
                node: node.entity_id,
                name: node.name.clone(),
                point,
                dummy: node.dummy,
            });
        }
        let mut elements = Vec::new();
        for element in &self.fea.elements {
            if element.model.is_some_and(|model| model != model_id) {
                continue;
            }
            let descriptor = match element.descriptor {
                Some(id) => self
                    .fea
                    .element_descriptors
                    .iter()
                    .find(|descriptor| descriptor.entity_id == id),
                None => None,
            };
            let shape = match descriptor {
                Some(descriptor) => match parse_shape(descriptor) {
                    Some(shape) => shape,
                    None => {
                        issues.push(FeaMeshIssue {
                            entity_id: element.entity_id,
                            kind: FeaMeshIssueKind::UnsupportedShape,
                            message: format!(
                                "element descriptor #{} has unsupported shape {:?}",
                                descriptor.entity_id, descriptor.shape
                            ),
                        });
                        continue;
                    }
                },
                None => {
                    issues.push(FeaMeshIssue {
                        entity_id: element.entity_id,
                        kind: FeaMeshIssueKind::MissingReference,
                        message: "missing element descriptor".into(),
                    });
                    continue;
                }
            };
            if element.nodes.len() != shape.node_count() {
                issues.push(FeaMeshIssue {
                    entity_id: element.entity_id,
                    kind: FeaMeshIssueKind::InvalidConnectivity,
                    message: format!(
                        "element has {} nodes, {:?} needs {}",
                        element.nodes.len(),
                        shape,
                        shape.node_count()
                    ),
                });
                continue;
            }
            let mut indices = Vec::with_capacity(element.nodes.len());
            let mut missing = false;
            for &node_id in &element.nodes {
                match node_index.get(&node_id) {
                    Some(&index) => indices.push(index),
                    None => {
                        issues.push(FeaMeshIssue {
                            entity_id: element.entity_id,
                            kind: FeaMeshIssueKind::MissingReference,
                            message: format!("referenced node #{node_id} is unresolved"),
                        });
                        missing = true;
                        break;
                    }
                }
            }
            if missing {
                continue;
            }
            let mut unique = indices.clone();
            unique.sort_unstable();
            unique.dedup();
            if unique.len() != indices.len() {
                issues.push(FeaMeshIssue {
                    entity_id: element.entity_id,
                    kind: FeaMeshIssueKind::InvalidConnectivity,
                    message: "element repeats a node".into(),
                });
                continue;
            }
            elements.push(FeaMeshElement {
                element: element.entity_id,
                name: element.name.clone(),
                shape,
                nodes: indices,
                descriptor: element.descriptor,
                material: element.material,
            });
        }

        struct FaceUse {
            vertices: Vec<u32>,
            count: usize,
            normal: Vector3<f64>,
        }
        let mut faces: BTreeMap<Vec<u32>, FaceUse> = BTreeMap::new();
        for element in &elements {
            let element_points: Vec<Point3<f64>> = element
                .nodes
                .iter()
                .map(|&index| nodes[index].point)
                .collect();
            let centroid = element_points
                .iter()
                .fold(Vector3::zeros(), |sum, point| sum + point.coords)
                / element_points.len() as f64;
            for local_face in element.shape.faces() {
                let mut vertices: Vec<u32> = local_face
                    .iter()
                    .map(|&local| element.nodes[local] as u32)
                    .collect();
                let face_points: Vec<Point3<f64>> = vertices
                    .iter()
                    .map(|&index| nodes[index as usize].point)
                    .collect();
                let face_center = face_points
                    .iter()
                    .fold(Vector3::zeros(), |sum, point| sum + point.coords)
                    / face_points.len() as f64;
                let mut normal = Vector3::zeros();
                for index in 0..face_points.len() {
                    let a = face_points[index].coords - face_center;
                    let b = face_points[(index + 1) % face_points.len()].coords - face_center;
                    normal += a.cross(&b);
                }
                if normal.norm() <= 1e-18 {
                    issues.push(FeaMeshIssue {
                        entity_id: element.element,
                        kind: FeaMeshIssueKind::InvalidConnectivity,
                        message: "element has a degenerate face".into(),
                    });
                    continue;
                }
                if normal.dot(&(face_center - centroid)) < 0.0 {
                    vertices.reverse();
                    normal = -normal;
                }
                let mut key = vertices.clone();
                key.sort_unstable();
                match faces.get_mut(&key) {
                    Some(entry) => {
                        entry.count += 1;
                        if entry.count == 2 && entry.normal.dot(&normal) >= 0.0 {
                            issues.push(FeaMeshIssue {
                                entity_id: element.element,
                                kind: FeaMeshIssueKind::InconsistentOrientation,
                                message: "shared face has matching outward orientation".into(),
                            });
                        }
                        if entry.count > 2 {
                            issues.push(FeaMeshIssue {
                                entity_id: element.element,
                                kind: FeaMeshIssueKind::NonManifoldBoundary,
                                message: "more than two elements share a face".into(),
                            });
                        }
                    }
                    None => {
                        faces.insert(
                            key,
                            FaceUse {
                                vertices,
                                count: 1,
                                normal,
                            },
                        );
                    }
                }
            }
        }
        let mut boundary_triangles = Vec::new();
        for face in faces.into_values() {
            if face.count != 1 {
                continue;
            }
            for index in 1..face.vertices.len().saturating_sub(1) {
                boundary_triangles.push([
                    face.vertices[0],
                    face.vertices[index],
                    face.vertices[index + 1],
                ]);
            }
        }
        issues.sort_by(|left, right| {
            (left.entity_id, &left.message).cmp(&(right.entity_id, &right.message))
        });
        Some(FeaMesh {
            model: model_id,
            nodes,
            elements,
            boundary_triangles,
            issues,
        })
    }

    /// Builds meshes for every `FEA_MODEL_3D` in entity-id order.
    pub fn fea_meshes(&self) -> Vec<FeaMesh> {
        self.fea
            .models
            .iter()
            .filter_map(|model| self.fea_mesh(model.entity_id))
            .collect()
    }
}

fn resolve_node_point(
    file: &MappedFile,
    node: &FeaNodeRecord,
    issues: &mut Vec<FeaMeshIssue>,
) -> Option<Point3<f64>> {
    let mut saw_wrong_kind = false;
    for &item in &node.items {
        match file.model.point(item) {
            Some(MappedPoint::P3(point)) => return Some(*point),
            Some(MappedPoint::P2(_)) => saw_wrong_kind = true,
            None => {}
        }
    }
    if saw_wrong_kind {
        issues.push(FeaMeshIssue {
            entity_id: node.entity_id,
            kind: FeaMeshIssueKind::WrongReferenceKind,
            message: "node item is a 2D point".into(),
        });
    } else {
        issues.push(FeaMeshIssue {
            entity_id: node.entity_id,
            kind: FeaMeshIssueKind::MissingReference,
            message: "node has no 3D cartesian point".into(),
        });
    }
    None
}

fn parse_shape(descriptor: &FeaElementDescriptorRecord) -> Option<FeaElementShape> {
    match descriptor.shape.as_deref()?.to_ascii_uppercase().as_str() {
        "HEXAHEDRON" => Some(FeaElementShape::Hexahedron),
        "WEDGE" => Some(FeaElementShape::Wedge),
        "TETRAHEDRON" => Some(FeaElementShape::Tetrahedron),
        "PYRAMID" => Some(FeaElementShape::Pyramid),
        _ => None,
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;
    use std::fmt::Write as _;

    fn fixture() -> String {
        let mut text = String::from(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#4=CARTESIAN_POINT('',(0.,0.,0.));\n\
#5=DIRECTION('',(0.,0.,1.));\n\
#6=DIRECTION('',(1.,0.,0.));\n\
#7=AXIS2_PLACEMENT_3D('',#4,#5,#6);\n\
#10=FEA_MODEL_3D('mesh',(#7),#3,'software',('CODE'),'desc','LINEAR_STATIC');\n\
#20=VOLUME_3D_ELEMENT_DESCRIPTOR(.LINEAR.,'tet',(),.TETRAHEDRON.);\n\
#21=VOLUME_3D_ELEMENT_DESCRIPTOR(.LINEAR.,'hex',(),.HEXAHEDRON.);\n\
#22=VOLUME_3D_ELEMENT_DESCRIPTOR(.LINEAR.,'wedge',(),.WEDGE.);\n\
#23=VOLUME_3D_ELEMENT_DESCRIPTOR(.LINEAR.,'pyr',(),.PYRAMID.);\n",
        );
        let points: [[f64; 3]; 23] = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [10.0, 0.0, 0.0],
            [11.0, 0.0, 0.0],
            [11.0, 1.0, 0.0],
            [10.0, 1.0, 0.0],
            [10.0, 0.0, 1.0],
            [11.0, 0.0, 1.0],
            [11.0, 1.0, 1.0],
            [10.0, 1.0, 1.0],
            [20.0, 0.0, 0.0],
            [21.0, 0.0, 0.0],
            [20.0, 1.0, 0.0],
            [20.0, 0.0, 1.0],
            [21.0, 0.0, 1.0],
            [20.0, 1.0, 1.0],
            [30.0, 0.0, 0.0],
            [31.0, 0.0, 0.0],
            [31.0, 1.0, 0.0],
            [30.0, 1.0, 0.0],
            [30.5, 0.5, 1.0],
        ];
        let mut node_ids = Vec::new();
        for (index, [x, y, z]) in points.iter().enumerate() {
            let node_id = 100 + index as u64;
            let point_id = 150 + index as u64;
            node_ids.push(node_id);
            let _ = writeln!(text, "#{point_id}=CARTESIAN_POINT('',({x},{y},{z}));");
            let _ = writeln!(
                text,
                "#{node_id}=NODE('n{}',(#{point_id}),#3,#10);",
                index + 1
            );
        }
        let refs = |range: std::ops::Range<usize>| {
            node_ids[range]
                .iter()
                .map(|id| format!("#{id}"))
                .collect::<Vec<_>>()
                .join(",")
        };
        let _ = writeln!(
            text,
            "#200=VOLUME_3D_ELEMENT_REPRESENTATION('tet',(#7),#3,({}),#10,#20,$);",
            refs(0..4)
        );
        let _ = writeln!(
            text,
            "#201=VOLUME_3D_ELEMENT_REPRESENTATION('hex',(#7),#3,({}),#10,#21,$);",
            refs(4..12)
        );
        let _ = writeln!(
            text,
            "#202=VOLUME_3D_ELEMENT_REPRESENTATION('wedge',(#7),#3,({}),#10,#22,$);",
            refs(12..18)
        );
        let _ = writeln!(
            text,
            "#203=VOLUME_3D_ELEMENT_REPRESENTATION('pyr',(#7),#3,({}),#10,#23,$);",
            refs(18..23)
        );
        text.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
        text
    }

    #[test]
    fn fea_mesh_builds_cells_and_boundary_surface() {
        let file = parse_text(&fixture());
        let mesh = file.fea_mesh(10).unwrap();
        assert_eq!(mesh.model, 10);
        assert_eq!(mesh.nodes.len(), 23);
        assert_eq!(mesh.elements.len(), 4);
        assert_eq!(
            mesh.elements
                .iter()
                .map(|element| element.shape)
                .collect::<Vec<_>>(),
            vec![
                FeaElementShape::Tetrahedron,
                FeaElementShape::Hexahedron,
                FeaElementShape::Wedge,
                FeaElementShape::Pyramid,
            ]
        );
        assert_eq!(mesh.boundary_triangles.len(), 30);
        assert!((mesh.volume() - 2.0).abs() < 1e-9, "{}", mesh.volume());
        let (min, max) = mesh.bounds().unwrap();
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((max - Point3::new(31.0, 1.0, 1.0)).norm() < 1e-12);
        assert!(mesh.issues.is_empty());
        assert_eq!(file.fea_meshes().len(), 1);
        assert!(file.fea_mesh(999).is_none());
    }

    #[test]
    fn fea_mesh_reports_resolution_and_connectivity_issues() {
        let mut file = parse_text(&fixture());
        file.fea.nodes[0].items.clear();
        file.fea.element_descriptors[0].shape = Some("CONE".into());
        file.fea.elements[1].descriptor = None;
        file.fea.elements[2].nodes.pop();
        let mesh = file.fea_mesh(10).unwrap();
        assert_eq!(mesh.elements.len(), 1);
        assert_eq!(mesh.elements[0].element, 203);
        assert_eq!(mesh.boundary_triangles.len(), 6);
        assert!((mesh.volume() - 1.0 / 3.0).abs() < 1e-9);
        let issue = |entity_id: u64, kind: FeaMeshIssueKind| {
            mesh.issues
                .iter()
                .any(|issue| issue.entity_id == entity_id && issue.kind == kind)
        };
        assert!(issue(100, FeaMeshIssueKind::MissingReference));
        assert!(issue(200, FeaMeshIssueKind::UnsupportedShape));
        assert!(issue(201, FeaMeshIssueKind::MissingReference));
        assert!(issue(202, FeaMeshIssueKind::InvalidConnectivity));
    }
}
