//! Finite-element mesh construction from AP209/AP242 FEA records.
//!
//! Resolves each `FEA_MODEL_3D`'s nodes to world-space coordinates and its
//! `VOLUME_3D_ELEMENT_REPRESENTATION` records to indexed linear or quadratic
//! volume cells (hexahedron, wedge, tetrahedron or pyramid). Element faces are
//! oriented outward and deduplicated so shared internal faces cancel, leaving
//! an outward-oriented boundary triangle surface.

use std::collections::BTreeMap;

use nalgebra::{Point3, Vector3};

use crate::fea::{FeaElementDescriptorRecord, FeaNodeRecord};
use crate::geom::{MappedFile, MappedPoint};

/// Volume element shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeaElementShape {
    /// Eight-corner hexahedron.
    Hexahedron,
    /// Six-corner wedge (triangular prism).
    Wedge,
    /// Four-corner tetrahedron.
    Tetrahedron,
    /// Five-corner pyramid.
    Pyramid,
}

/// Interpolation order of a volume element descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeaElementOrder {
    /// Linear interpolation (corner nodes only).
    Linear,
    /// Quadratic interpolation (edge and optional face/body nodes).
    Quadratic,
    /// Cubic interpolation, recognized but not supported by mesh
    /// construction.
    Cubic,
}

#[derive(Clone, Copy)]
struct FaceDef {
    corners: &'static [usize],
    mid_nodes: &'static [usize],
    center_node: Option<usize>,
}

const HEX_FACES: [FaceDef; 6] = [
    FaceDef {
        corners: &[0, 3, 2, 1],
        mid_nodes: &[15, 14, 13, 12],
        center_node: Some(24),
    },
    FaceDef {
        corners: &[4, 5, 6, 7],
        mid_nodes: &[16, 17, 18, 19],
        center_node: Some(25),
    },
    FaceDef {
        corners: &[0, 1, 5, 4],
        mid_nodes: &[12, 9, 16, 8],
        center_node: Some(20),
    },
    FaceDef {
        corners: &[2, 6, 5, 1],
        mid_nodes: &[10, 17, 9, 13],
        center_node: Some(21),
    },
    FaceDef {
        corners: &[2, 3, 7, 6],
        mid_nodes: &[14, 11, 18, 10],
        center_node: Some(22),
    },
    FaceDef {
        corners: &[0, 4, 7, 3],
        mid_nodes: &[8, 19, 11, 15],
        center_node: Some(23),
    },
];
const WEDGE_FACES: [FaceDef; 5] = [
    FaceDef {
        corners: &[0, 2, 1],
        mid_nodes: &[11, 10, 9],
        center_node: None,
    },
    FaceDef {
        corners: &[3, 4, 5],
        mid_nodes: &[12, 13, 14],
        center_node: None,
    },
    FaceDef {
        corners: &[0, 1, 4, 3],
        mid_nodes: &[9, 7, 12, 6],
        center_node: Some(15),
    },
    FaceDef {
        corners: &[1, 2, 5, 4],
        mid_nodes: &[10, 8, 13, 7],
        center_node: Some(16),
    },
    FaceDef {
        corners: &[0, 3, 5, 2],
        mid_nodes: &[6, 14, 8, 11],
        center_node: Some(17),
    },
];
const TETRAHEDRON_FACES: [FaceDef; 4] = [
    FaceDef {
        corners: &[0, 1, 2],
        mid_nodes: &[7, 8, 9],
        center_node: None,
    },
    FaceDef {
        corners: &[0, 3, 1],
        mid_nodes: &[4, 5, 7],
        center_node: None,
    },
    FaceDef {
        corners: &[1, 3, 2],
        mid_nodes: &[5, 6, 8],
        center_node: None,
    },
    FaceDef {
        corners: &[2, 3, 0],
        mid_nodes: &[6, 4, 9],
        center_node: None,
    },
];
const PYRAMID_FACES: [FaceDef; 5] = [
    FaceDef {
        corners: &[0, 3, 2, 1],
        mid_nodes: &[12, 11, 10, 9],
        center_node: Some(13),
    },
    FaceDef {
        corners: &[0, 1, 4],
        mid_nodes: &[9, 6, 5],
        center_node: None,
    },
    FaceDef {
        corners: &[1, 2, 4],
        mid_nodes: &[10, 7, 6],
        center_node: None,
    },
    FaceDef {
        corners: &[2, 3, 4],
        mid_nodes: &[11, 8, 7],
        center_node: None,
    },
    FaceDef {
        corners: &[3, 0, 4],
        mid_nodes: &[12, 5, 8],
        center_node: None,
    },
];

impl FeaElementShape {
    /// Number of corner (vertex) nodes for this element shape.
    pub fn node_count(self) -> usize {
        match self {
            Self::Hexahedron => 8,
            Self::Wedge => 6,
            Self::Tetrahedron => 4,
            Self::Pyramid => 5,
        }
    }

    /// Accepted node-list lengths for this shape and interpolation order.
    pub fn node_counts(self, order: FeaElementOrder) -> &'static [usize] {
        use FeaElementOrder::{Cubic, Linear, Quadratic};
        match (self, order) {
            (Self::Hexahedron, Linear) => &[8],
            (Self::Hexahedron, Quadratic) => &[20, 27],
            (Self::Hexahedron, Cubic) => &[32, 64],
            (Self::Wedge, Linear) => &[6],
            (Self::Wedge, Quadratic) => &[15, 18],
            (Self::Wedge, Cubic) => &[24, 40],
            (Self::Tetrahedron, Linear) => &[4],
            (Self::Tetrahedron, Quadratic) => &[10],
            (Self::Tetrahedron, Cubic) => &[16, 20],
            (Self::Pyramid, Linear) => &[5],
            (Self::Pyramid, Quadratic) => &[13, 14],
            (Self::Pyramid, Cubic) => &[21, 30],
        }
    }

    fn faces(self) -> &'static [FaceDef] {
        match self {
            Self::Hexahedron => &HEX_FACES,
            Self::Wedge => &WEDGE_FACES,
            Self::Tetrahedron => &TETRAHEDRON_FACES,
            Self::Pyramid => &PYRAMID_FACES,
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
    /// Element shape.
    pub shape: FeaElementShape,
    /// Element interpolation order.
    pub order: FeaElementOrder,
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
    /// The element descriptor shape is not one of the four supported volume
    /// shapes.
    UnsupportedShape,
    /// The element descriptor topology order is missing, unknown or not
    /// supported by mesh construction.
    UnsupportedOrder,
    /// Node count, node uniqueness or face geometry is invalid for the shape
    /// and order.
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
            let Some(descriptor) = descriptor else {
                continue;
            };
            let order = match parse_order(descriptor) {
                Some(order) => order,
                None => {
                    issues.push(FeaMeshIssue {
                        entity_id: element.entity_id,
                        kind: FeaMeshIssueKind::UnsupportedOrder,
                        message: format!(
                            "element descriptor #{} has unsupported topology order {:?}",
                            descriptor.entity_id, descriptor.topology_order
                        ),
                    });
                    continue;
                }
            };
            if order == FeaElementOrder::Cubic {
                issues.push(FeaMeshIssue {
                    entity_id: element.entity_id,
                    kind: FeaMeshIssueKind::UnsupportedOrder,
                    message: format!(
                        "element descriptor #{} uses unsupported cubic order",
                        descriptor.entity_id
                    ),
                });
                continue;
            }
            let node_counts = shape.node_counts(order);
            if !node_counts.contains(&element.nodes.len()) {
                issues.push(FeaMeshIssue {
                    entity_id: element.entity_id,
                    kind: FeaMeshIssueKind::InvalidConnectivity,
                    message: format!(
                        "element has {} nodes, {:?} {:?} needs {:?}",
                        element.nodes.len(),
                        shape,
                        order,
                        node_counts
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
                order,
                nodes: indices,
                descriptor: element.descriptor,
                material: element.material,
            });
        }

        let mut faces: BTreeMap<Vec<u32>, FaceUse> = BTreeMap::new();
        for element in &elements {
            let corner_count = element.shape.node_count();
            let has_centers = element
                .shape
                .node_counts(element.order)
                .get(1)
                .is_some_and(|&count| element.nodes.len() == count);
            let element_points: Vec<Point3<f64>> = element.nodes[..corner_count]
                .iter()
                .map(|&index| nodes[index].point)
                .collect();
            let centroid = element_points
                .iter()
                .fold(Vector3::zeros(), |sum, point| sum + point.coords)
                / element_points.len() as f64;
            for face in element.shape.faces() {
                let mut corners: Vec<u32> = face
                    .corners
                    .iter()
                    .map(|&local| element.nodes[local] as u32)
                    .collect();
                let mut mids: Vec<u32> = if element.order == FeaElementOrder::Quadratic {
                    face.mid_nodes
                        .iter()
                        .map(|&local| element.nodes[local] as u32)
                        .collect()
                } else {
                    Vec::new()
                };
                let center = if element.order == FeaElementOrder::Quadratic && has_centers {
                    face.center_node.map(|local| element.nodes[local] as u32)
                } else {
                    None
                };
                let face_points: Vec<Point3<f64>> = corners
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
                    corners.reverse();
                    mids = reverse_face_mids(&mids);
                    normal = -normal;
                }
                let mut key = corners.clone();
                key.extend(mids.iter().copied());
                if let Some(center) = center {
                    key.push(center);
                }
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
                                corners,
                                mids,
                                center,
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
            triangulate_boundary_face(&face, &mut boundary_triangles);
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

fn parse_order(descriptor: &FeaElementDescriptorRecord) -> Option<FeaElementOrder> {
    match descriptor
        .topology_order
        .as_deref()?
        .to_ascii_uppercase()
        .as_str()
    {
        "LINEAR" => Some(FeaElementOrder::Linear),
        "QUADRATIC" => Some(FeaElementOrder::Quadratic),
        "CUBIC" => Some(FeaElementOrder::Cubic),
        _ => None,
    }
}

struct FaceUse {
    corners: Vec<u32>,
    mids: Vec<u32>,
    center: Option<u32>,
    count: usize,
    normal: Vector3<f64>,
}

fn reverse_face_mids(mids: &[u32]) -> Vec<u32> {
    let count = mids.len();
    if count < 2 {
        return mids.to_vec();
    }
    (0..count)
        .map(|index| mids[(2 * count - 2 - index) % count])
        .collect()
}

fn triangulate_boundary_face(face: &FaceUse, out: &mut Vec<[u32; 3]>) {
    let corners = &face.corners;
    let count = corners.len();
    if face.mids.is_empty() {
        for index in 1..count.saturating_sub(1) {
            out.push([corners[0], corners[index], corners[index + 1]]);
        }
        return;
    }
    if let Some(center) = face.center {
        for (index, &corner) in corners.iter().enumerate() {
            let previous = (index + count - 1) % count;
            out.push([corner, face.mids[index], center]);
            out.push([corner, center, face.mids[previous]]);
        }
        return;
    }
    match count {
        3 => {
            out.push([corners[0], face.mids[0], face.mids[2]]);
            out.push([face.mids[0], corners[1], face.mids[1]]);
            out.push([face.mids[1], corners[2], face.mids[2]]);
            out.push([face.mids[0], face.mids[1], face.mids[2]]);
        }
        4 => {
            for (index, &corner) in corners.iter().enumerate() {
                let previous = (index + 3) % 4;
                out.push([corner, face.mids[index], face.mids[previous]]);
            }
            out.push([face.mids[0], face.mids[1], face.mids[2]]);
            out.push([face.mids[0], face.mids[2], face.mids[3]]);
        }
        _ => {
            for index in 1..count.saturating_sub(1) {
                out.push([corners[0], corners[index], corners[index + 1]]);
            }
        }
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

    fn element_points(
        vertices: &[[f64; 3]],
        edges: &[(usize, usize)],
        face_centers: &[&[usize]],
        body_center: bool,
        origin: [f64; 3],
    ) -> Vec<[f64; 3]> {
        let mut points: Vec<[f64; 3]> = vertices
            .iter()
            .map(|&[x, y, z]| [x + origin[0], y + origin[1], z + origin[2]])
            .collect();
        for &(a, b) in edges {
            let (a, b) = (vertices[a], vertices[b]);
            points.push([
                (a[0] + b[0]) / 2.0 + origin[0],
                (a[1] + b[1]) / 2.0 + origin[1],
                (a[2] + b[2]) / 2.0 + origin[2],
            ]);
        }
        for face in face_centers {
            let mut sum = [0.0; 3];
            for &vertex in *face {
                for axis in 0..3 {
                    sum[axis] += vertices[vertex][axis];
                }
            }
            let count = face.len() as f64;
            points.push([
                sum[0] / count + origin[0],
                sum[1] / count + origin[1],
                sum[2] / count + origin[2],
            ]);
        }
        if body_center {
            let mut sum = [0.0; 3];
            for vertex in vertices {
                for axis in 0..3 {
                    sum[axis] += vertex[axis];
                }
            }
            let count = vertices.len() as f64;
            points.push([
                sum[0] / count + origin[0],
                sum[1] / count + origin[1],
                sum[2] / count + origin[2],
            ]);
        }
        points
    }

    fn quadratic_fixture() -> String {
        let mut text = String::from(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#4=CARTESIAN_POINT('',(0.,0.,0.));\n\
#5=DIRECTION('',(0.,0.,1.));\n\
#6=DIRECTION('',(1.,0.,0.));\n\
#7=AXIS2_PLACEMENT_3D('',#4,#5,#6);\n\
#10=FEA_MODEL_3D('mesh',(#7),#3,'software',('CODE'),'desc','LINEAR_STATIC');\n",
        );
        let descriptors: [(u64, &str, &str); 7] = [
            (20, "tet10", "TETRAHEDRON"),
            (21, "hex20", "HEXAHEDRON"),
            (22, "hex27", "HEXAHEDRON"),
            (23, "wedge15", "WEDGE"),
            (24, "wedge18", "WEDGE"),
            (25, "pyr13", "PYRAMID"),
            (26, "pyr14", "PYRAMID"),
        ];
        for (id, name, shape) in descriptors {
            let _ = writeln!(
                text,
                "#{id}=VOLUME_3D_ELEMENT_DESCRIPTOR(.QUADRATIC.,'{name}',(),.{shape}.);"
            );
        }
        let tet = element_points(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            &[(0, 3), (1, 3), (2, 3), (0, 1), (1, 2), (2, 0)],
            &[],
            false,
            [0.0, 0.0, 0.0],
        );
        let hex_vertices = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let hex_edges = [
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
            (0, 1),
            (1, 2),
            (2, 3),
            (3, 0),
            (4, 5),
            (5, 6),
            (6, 7),
            (7, 4),
        ];
        let hex_centers: [&[usize]; 6] = [
            &[0, 1, 5, 4],
            &[2, 6, 5, 1],
            &[2, 3, 7, 6],
            &[0, 4, 7, 3],
            &[0, 3, 2, 1],
            &[4, 5, 6, 7],
        ];
        let hex20 = element_points(&hex_vertices, &hex_edges, &[], false, [10.0, 0.0, 0.0]);
        let hex27 = element_points(
            &hex_vertices,
            &hex_edges,
            &hex_centers,
            true,
            [20.0, 0.0, 0.0],
        );
        let wedge_vertices = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let wedge_edges = [
            (0, 3),
            (1, 4),
            (2, 5),
            (0, 1),
            (1, 2),
            (2, 0),
            (3, 4),
            (4, 5),
            (5, 3),
        ];
        let wedge_centers: [&[usize]; 3] = [&[0, 1, 4, 3], &[1, 2, 5, 4], &[0, 3, 5, 2]];
        let wedge15 = element_points(&wedge_vertices, &wedge_edges, &[], false, [30.0, 0.0, 0.0]);
        let wedge18 = element_points(
            &wedge_vertices,
            &wedge_edges,
            &wedge_centers,
            false,
            [40.0, 0.0, 0.0],
        );
        let pyramid_vertices = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.5, 0.5, 1.0],
        ];
        let pyramid_edges = [
            (0, 4),
            (1, 4),
            (2, 4),
            (3, 4),
            (0, 1),
            (1, 2),
            (2, 3),
            (3, 0),
        ];
        let pyramid_center: [&[usize]; 1] = [&[0, 3, 2, 1]];
        let pyramid13 = element_points(
            &pyramid_vertices,
            &pyramid_edges,
            &[],
            false,
            [50.0, 0.0, 0.0],
        );
        let pyramid14 = element_points(
            &pyramid_vertices,
            &pyramid_edges,
            &pyramid_center,
            false,
            [60.0, 0.0, 0.0],
        );
        let elements: [(&str, u64, Vec<[f64; 3]>); 7] = [
            ("tet10", 20, tet),
            ("hex20", 21, hex20),
            ("hex27", 22, hex27),
            ("wedge15", 23, wedge15),
            ("wedge18", 24, wedge18),
            ("pyr13", 25, pyramid13),
            ("pyr14", 26, pyramid14),
        ];
        let mut next_node = 1000u64;
        let mut next_point = 10000u64;
        for (index, (name, descriptor, points)) in elements.iter().enumerate() {
            let mut node_ids = Vec::new();
            for (point_index, [x, y, z]) in points.iter().enumerate() {
                let node_id = next_node;
                let point_id = next_point;
                next_node += 1;
                next_point += 1;
                node_ids.push(node_id);
                let _ = writeln!(text, "#{point_id}=CARTESIAN_POINT('',({x},{y},{z}));");
                let _ = writeln!(
                    text,
                    "#{node_id}=NODE('{name}_{}',(#{point_id}),#3,#10);",
                    point_index + 1
                );
            }
            let refs = node_ids
                .iter()
                .map(|id| format!("#{id}"))
                .collect::<Vec<_>>()
                .join(",");
            let _ = writeln!(
                text,
                "#{}=VOLUME_3D_ELEMENT_REPRESENTATION('{name}',(#7),#3,({refs}),#10,#{descriptor},$);",
                200 + index as u64
            );
        }
        text.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
        text
    }

    #[test]
    fn fea_mesh_builds_quadratic_elements_and_subdivided_boundary() {
        let file = parse_text(&quadratic_fixture());
        let mesh = file.fea_mesh(10).unwrap();
        assert_eq!(mesh.nodes.len(), 117);
        assert_eq!(mesh.elements.len(), 7);
        assert!(
            mesh.elements
                .iter()
                .all(|element| element.order == FeaElementOrder::Quadratic)
        );
        assert_eq!(
            mesh.elements
                .iter()
                .map(|element| element.nodes.len())
                .collect::<Vec<_>>(),
            vec![10, 20, 27, 15, 18, 13, 14]
        );
        assert_eq!(
            mesh.boundary_triangles.len(),
            16 + 36 + 48 + 26 + 32 + 22 + 24
        );
        let expected = 1.0 / 6.0 + 1.0 + 1.0 + 0.5 + 0.5 + 1.0 / 3.0 + 1.0 / 3.0;
        assert!((mesh.volume() - expected).abs() < 1e-9, "{}", mesh.volume());
        assert!(mesh.issues.is_empty(), "{:?}", mesh.issues);
        let used: BTreeMap<u32, usize> = mesh
            .boundary_triangles
            .iter()
            .flat_map(|triangle| triangle.iter().copied())
            .fold(BTreeMap::new(), |mut map, node| {
                *map.entry(node).or_default() += 1;
                map
            });
        assert_eq!(used.len(), 116);
        assert!(!used.contains_key(&(30 + 26)));
        let (min, max) = mesh.bounds().unwrap();
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((max - Point3::new(61.0, 1.0, 1.0)).norm() < 1e-12);
    }

    #[test]
    fn fea_mesh_reports_unsupported_order_and_quadratic_connectivity() {
        let mut file = parse_text(&fixture());
        file.fea.element_descriptors[0].topology_order = Some("CUBIC".into());
        file.fea.element_descriptors[1].topology_order = Some("QUADRATIC".into());
        file.fea.element_descriptors[2].topology_order = None;
        let mesh = file.fea_mesh(10).unwrap();
        assert_eq!(mesh.elements.len(), 1);
        assert_eq!(mesh.elements[0].element, 203);
        assert_eq!(mesh.elements[0].order, FeaElementOrder::Linear);
        let issue = |entity_id: u64, kind: FeaMeshIssueKind| {
            mesh.issues
                .iter()
                .any(|issue| issue.entity_id == entity_id && issue.kind == kind)
        };
        assert!(issue(200, FeaMeshIssueKind::UnsupportedOrder));
        assert!(issue(201, FeaMeshIssueKind::InvalidConnectivity));
        assert!(issue(202, FeaMeshIssueKind::UnsupportedOrder));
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
        assert!(
            mesh.elements
                .iter()
                .all(|element| element.order == FeaElementOrder::Linear)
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
