//! Finite-element mesh construction from AP209/AP242 FEA records.
//!
//! Resolves each `FEA_MODEL_3D`'s nodes to world-space coordinates and its
//! `VOLUME_3D_ELEMENT_REPRESENTATION` records to indexed linear, quadratic or
//! cubic volume cells (hexahedron, wedge, tetrahedron or pyramid). Element
//! faces are oriented outward and deduplicated so shared internal faces cancel,
//! leaving an outward-oriented boundary triangle surface.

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
    /// Cubic interpolation (two interior nodes per edge and optional face and
    /// body nodes).
    Cubic,
}

#[derive(Clone, Copy)]
struct FaceDef {
    corners: &'static [usize],
    mid_nodes: &'static [usize],
    center_node: Option<usize>,
}

struct CubicFaceDef {
    edges: &'static [[usize; 2]],
    interior: &'static [usize],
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

const HEX_CUBIC_FACES: [CubicFaceDef; 6] = [
    CubicFaceDef {
        edges: &[[23, 22], [21, 20], [19, 18], [17, 16]],
        interior: &[48, 51, 49, 50],
    },
    CubicFaceDef {
        edges: &[[24, 25], [26, 27], [28, 29], [30, 31]],
        interior: &[52, 53, 55, 54],
    },
    CubicFaceDef {
        edges: &[[16, 17], [9, 13], [25, 24], [12, 8]],
        interior: &[32, 33, 40, 41],
    },
    CubicFaceDef {
        edges: &[[10, 14], [27, 26], [13, 9], [18, 19]],
        interior: &[35, 43, 34, 42],
    },
    CubicFaceDef {
        edges: &[[20, 21], [11, 15], [29, 28], [14, 10]],
        interior: &[36, 37, 44, 45],
    },
    CubicFaceDef {
        edges: &[[8, 12], [31, 30], [15, 11], [22, 23]],
        interior: &[39, 47, 38, 46],
    },
];
const WEDGE_CUBIC_FACES: [CubicFaceDef; 5] = [
    CubicFaceDef {
        edges: &[[17, 16], [15, 14], [13, 12]],
        interior: &[36],
    },
    CubicFaceDef {
        edges: &[[18, 19], [20, 21], [22, 23]],
        interior: &[37],
    },
    CubicFaceDef {
        edges: &[[12, 13], [7, 10], [19, 18], [9, 6]],
        interior: &[24, 25, 30, 31],
    },
    CubicFaceDef {
        edges: &[[14, 15], [8, 11], [21, 20], [10, 7]],
        interior: &[26, 27, 32, 33],
    },
    CubicFaceDef {
        edges: &[[6, 9], [23, 22], [11, 8], [16, 17]],
        interior: &[29, 35, 28, 34],
    },
];
const TETRAHEDRON_CUBIC_FACES: [CubicFaceDef; 4] = [
    CubicFaceDef {
        edges: &[[10, 11], [12, 13], [14, 15]],
        interior: &[19],
    },
    CubicFaceDef {
        edges: &[[4, 7], [8, 5], [11, 10]],
        interior: &[16],
    },
    CubicFaceDef {
        edges: &[[5, 8], [9, 6], [13, 12]],
        interior: &[17],
    },
    CubicFaceDef {
        edges: &[[6, 9], [7, 4], [15, 14]],
        interior: &[18],
    },
];
const PYRAMID_CUBIC_FACES: [CubicFaceDef; 5] = [
    CubicFaceDef {
        edges: &[[20, 19], [18, 17], [16, 15], [14, 13]],
        interior: &[25, 28, 26, 27],
    },
    CubicFaceDef {
        edges: &[[13, 14], [6, 10], [9, 5]],
        interior: &[21],
    },
    CubicFaceDef {
        edges: &[[15, 16], [7, 11], [10, 6]],
        interior: &[22],
    },
    CubicFaceDef {
        edges: &[[17, 18], [8, 12], [11, 7]],
        interior: &[23],
    },
    CubicFaceDef {
        edges: &[[19, 20], [5, 9], [12, 8]],
        interior: &[24],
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

    fn cubic_faces(self) -> &'static [CubicFaceDef] {
        match self {
            Self::Hexahedron => &HEX_CUBIC_FACES,
            Self::Wedge => &WEDGE_CUBIC_FACES,
            Self::Tetrahedron => &TETRAHEDRON_CUBIC_FACES,
            Self::Pyramid => &PYRAMID_CUBIC_FACES,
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
    /// The element descriptor topology order is missing or unknown.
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
            let has_extra_nodes = element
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
            for (face_index, face) in element.shape.faces().iter().enumerate() {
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
                let center = if element.order == FeaElementOrder::Quadratic && has_extra_nodes {
                    face.center_node.map(|local| element.nodes[local] as u32)
                } else {
                    None
                };
                let cubic_face = &element.shape.cubic_faces()[face_index];
                let mut cubic_edges: Vec<[u32; 2]> = if element.order == FeaElementOrder::Cubic {
                    cubic_face
                        .edges
                        .iter()
                        .map(|pair| [element.nodes[pair[0]] as u32, element.nodes[pair[1]] as u32])
                        .collect()
                } else {
                    Vec::new()
                };
                let mut cubic_interior: Vec<u32> =
                    if element.order == FeaElementOrder::Cubic && has_extra_nodes {
                        cubic_face
                            .interior
                            .iter()
                            .map(|&local| element.nodes[local] as u32)
                            .collect()
                    } else {
                        Vec::new()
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
                    if !cubic_edges.is_empty() {
                        cubic_edges = reverse_cubic_edges(&cubic_edges);
                        cubic_interior = reverse_cubic_interior(&cubic_interior);
                    }
                    normal = -normal;
                }
                let mut key = corners.clone();
                key.extend(mids.iter().copied());
                if let Some(center) = center {
                    key.push(center);
                }
                for pair in &cubic_edges {
                    key.extend(pair.iter().copied());
                }
                key.extend(cubic_interior.iter().copied());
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
                                cubic_edges,
                                cubic_interior,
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
    cubic_edges: Vec<[u32; 2]>,
    cubic_interior: Vec<u32>,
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

fn reverse_cubic_edges(edges: &[[u32; 2]]) -> Vec<[u32; 2]> {
    let count = edges.len();
    (0..count)
        .map(|index| {
            let source = edges[(2 * count - 2 - index) % count];
            [source[1], source[0]]
        })
        .collect()
}

fn reverse_cubic_interior(interior: &[u32]) -> Vec<u32> {
    match interior.len() {
        4 => vec![interior[2], interior[3], interior[0], interior[1]],
        _ => interior.to_vec(),
    }
}

fn triangulate_boundary_face(face: &FaceUse, out: &mut Vec<[u32; 3]>) {
    let corners = &face.corners;
    let count = corners.len();
    if !face.cubic_edges.is_empty() {
        triangulate_cubic_face(face, out);
        return;
    }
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

fn triangulate_cubic_face(face: &FaceUse, out: &mut Vec<[u32; 3]>) {
    let corners = &face.corners;
    let edges = &face.cubic_edges;
    let corner_count = corners.len();
    if corner_count == 4 && face.cubic_interior.len() == 4 {
        let interior = &face.cubic_interior;
        let grid = [
            [corners[0], edges[0][0], edges[0][1], corners[1]],
            [edges[3][1], interior[0], interior[1], edges[1][0]],
            [edges[3][0], interior[2], interior[3], edges[1][1]],
            [corners[3], edges[2][1], edges[2][0], corners[2]],
        ];
        for row in 0..3 {
            for column in 0..3 {
                let a = grid[row][column];
                let b = grid[row][column + 1];
                let c = grid[row + 1][column + 1];
                let d = grid[row + 1][column];
                out.push([a, b, c]);
                out.push([a, c, d]);
            }
        }
        return;
    }
    let mut ring = Vec::with_capacity(corner_count * 3);
    for (index, &corner) in corners.iter().enumerate() {
        ring.push(corner);
        ring.push(edges[index][0]);
        ring.push(edges[index][1]);
    }
    if corner_count == 3 && face.cubic_interior.len() == 1 {
        let center = face.cubic_interior[0];
        for index in 0..ring.len() {
            out.push([center, ring[index], ring[(index + 1) % ring.len()]]);
        }
        return;
    }
    for index in 0..corner_count {
        let incoming = edges[(corner_count + index - 1) % corner_count][1];
        let outgoing = edges[index][0];
        out.push([incoming, corners[index], outgoing]);
    }
    let mut inner = Vec::with_capacity(corner_count * 2);
    for edge in edges {
        inner.push(edge[0]);
        inner.push(edge[1]);
    }
    for index in 1..inner.len().saturating_sub(1) {
        out.push([inner[0], inner[index], inner[index + 1]]);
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

    fn lerp3(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
        [
            a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t,
        ]
    }

    fn cubic_points(
        shape: FeaElementShape,
        vertices: &[[f64; 3]],
        full: bool,
        origin: [f64; 3],
    ) -> Vec<[f64; 3]> {
        let max_count = *shape.node_counts(FeaElementOrder::Cubic).last().unwrap();
        let mut points: Vec<Option<[f64; 3]>> = vec![None; max_count];
        let mut assign = |local: usize, point: [f64; 3]| {
            if let Some(existing) = points[local] {
                assert!(
                    existing
                        .iter()
                        .zip(point.iter())
                        .all(|(a, b)| (a - b).abs() < 1e-9),
                    "conflicting cubic node {local}: {existing:?} vs {point:?}"
                );
            } else {
                points[local] = Some(point);
            }
        };
        for (index, vertex) in vertices.iter().enumerate() {
            assign(index, *vertex);
        }
        let faces = shape.faces();
        let cubic_faces = shape.cubic_faces();
        for (face_index, face) in faces.iter().enumerate() {
            let corners = face.corners;
            let cubic = &cubic_faces[face_index];
            let count = corners.len();
            for edge_index in 0..count {
                let a = vertices[corners[edge_index]];
                let b = vertices[corners[(edge_index + 1) % count]];
                assign(cubic.edges[edge_index][0], lerp3(a, b, 1.0 / 3.0));
                assign(cubic.edges[edge_index][1], lerp3(a, b, 2.0 / 3.0));
            }
            if cubic.interior.len() == 4 {
                let p0 = vertices[corners[0]];
                let p1 = vertices[corners[1]];
                let p2 = vertices[corners[2]];
                let p3 = vertices[corners[3]];
                for (local, (u, v)) in cubic.interior.iter().zip([
                    (1.0 / 3.0, 1.0 / 3.0),
                    (2.0 / 3.0, 1.0 / 3.0),
                    (1.0 / 3.0, 2.0 / 3.0),
                    (2.0 / 3.0, 2.0 / 3.0),
                ]) {
                    let mut point = [0.0; 3];
                    for axis in 0..3 {
                        point[axis] = (1.0 - u) * (1.0 - v) * p0[axis]
                            + u * (1.0 - v) * p1[axis]
                            + u * v * p2[axis]
                            + (1.0 - u) * v * p3[axis];
                    }
                    assign(*local, point);
                }
            } else if cubic.interior.len() == 1 {
                let mut point = [0.0; 3];
                for &corner in corners {
                    for axis in 0..3 {
                        point[axis] += vertices[corner][axis] / count as f64;
                    }
                }
                assign(cubic.interior[0], point);
            }
        }
        let mut centroid = [0.0; 3];
        for vertex in vertices {
            for axis in 0..3 {
                centroid[axis] += vertex[axis] / vertices.len() as f64;
            }
        }
        let mut points: Vec<[f64; 3]> = points
            .into_iter()
            .map(|point| point.unwrap_or(centroid))
            .collect();
        if !full {
            points.truncate(shape.node_counts(FeaElementOrder::Cubic)[0]);
        }
        for point in &mut points {
            for axis in 0..3 {
                point[axis] += origin[axis];
            }
        }
        points
    }

    fn cubic_fixture() -> String {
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
        let descriptors: [(u64, &str, &str); 8] = [
            (20, "hex32", "HEXAHEDRON"),
            (21, "hex64", "HEXAHEDRON"),
            (22, "wedge24", "WEDGE"),
            (23, "wedge40", "WEDGE"),
            (24, "tet16", "TETRAHEDRON"),
            (25, "tet20", "TETRAHEDRON"),
            (26, "pyr21", "PYRAMID"),
            (27, "pyr30", "PYRAMID"),
        ];
        for (id, name, shape) in descriptors {
            let _ = writeln!(
                text,
                "#{id}=VOLUME_3D_ELEMENT_DESCRIPTOR(.CUBIC.,'{name}',(),.{shape}.);"
            );
        }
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
        let wedge_vertices = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let tetra_vertices = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let pyramid_vertices = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.5, 0.5, 1.0],
        ];
        let elements: [(&str, u64, Vec<[f64; 3]>); 8] = [
            (
                "hex32",
                20,
                cubic_points(
                    FeaElementShape::Hexahedron,
                    &hex_vertices,
                    false,
                    [0.0, 0.0, 0.0],
                ),
            ),
            (
                "hex64",
                21,
                cubic_points(
                    FeaElementShape::Hexahedron,
                    &hex_vertices,
                    true,
                    [4.0, 0.0, 0.0],
                ),
            ),
            (
                "wedge24",
                22,
                cubic_points(
                    FeaElementShape::Wedge,
                    &wedge_vertices,
                    false,
                    [8.0, 0.0, 0.0],
                ),
            ),
            (
                "wedge40",
                23,
                cubic_points(
                    FeaElementShape::Wedge,
                    &wedge_vertices,
                    true,
                    [12.0, 0.0, 0.0],
                ),
            ),
            (
                "tet16",
                24,
                cubic_points(
                    FeaElementShape::Tetrahedron,
                    &tetra_vertices,
                    false,
                    [16.0, 0.0, 0.0],
                ),
            ),
            (
                "tet20",
                25,
                cubic_points(
                    FeaElementShape::Tetrahedron,
                    &tetra_vertices,
                    true,
                    [20.0, 0.0, 0.0],
                ),
            ),
            (
                "pyr21",
                26,
                cubic_points(
                    FeaElementShape::Pyramid,
                    &pyramid_vertices,
                    false,
                    [24.0, 0.0, 0.0],
                ),
            ),
            (
                "pyr30",
                27,
                cubic_points(
                    FeaElementShape::Pyramid,
                    &pyramid_vertices,
                    true,
                    [28.0, 0.0, 0.0],
                ),
            ),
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
    fn fea_mesh_builds_cubic_elements_and_degree_raised_boundaries() {
        let file = parse_text(&cubic_fixture());
        let mesh = file.fea_mesh(10).unwrap();
        assert!(mesh.issues.is_empty(), "{:?}", mesh.issues);
        assert_eq!(mesh.nodes.len(), 247);
        assert_eq!(mesh.elements.len(), 8);
        assert!(
            mesh.elements
                .iter()
                .all(|element| element.order == FeaElementOrder::Cubic)
        );
        assert_eq!(
            mesh.elements
                .iter()
                .map(|element| element.nodes.len())
                .collect::<Vec<_>>(),
            vec![32, 64, 24, 40, 16, 20, 21, 30]
        );
        assert_eq!(
            mesh.boundary_triangles.len(),
            60 + 108 + 44 + 72 + 28 + 36 + 38 + 54
        );
        assert!((mesh.volume() - 4.0).abs() < 1e-9, "{}", mesh.volume());
        let used: BTreeMap<u32, usize> = mesh
            .boundary_triangles
            .iter()
            .flat_map(|triangle| triangle.iter().copied())
            .fold(BTreeMap::new(), |mut map, node| {
                *map.entry(node).or_default() += 1;
                map
            });
        assert_eq!(used.len(), 236);
        let (min, max) = mesh.bounds().unwrap();
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((max - Point3::new(29.0, 1.0, 1.0)).norm() < 1e-12);
    }

    #[test]
    fn fea_mesh_cancels_shared_cubic_face() {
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
        let left = cubic_points(
            FeaElementShape::Hexahedron,
            &hex_vertices,
            false,
            [0.0, 0.0, 0.0],
        );
        let right = cubic_points(
            FeaElementShape::Hexahedron,
            &hex_vertices,
            false,
            [1.0, 0.0, 0.0],
        );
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
#20=VOLUME_3D_ELEMENT_DESCRIPTOR(.CUBIC.,'hex',(),.HEXAHEDRON.);\n",
        );
        let mut coordinate_ids: BTreeMap<(i64, i64, i64), u64> = BTreeMap::new();
        let mut next_node = 1000u64;
        let mut next_point = 10000u64;
        let mut add_nodes = |points: &[[f64; 3]], text: &mut String| -> Vec<u64> {
            let mut node_ids = Vec::with_capacity(points.len());
            for point in points {
                let key = (
                    (point[0] * 1e6).round() as i64,
                    (point[1] * 1e6).round() as i64,
                    (point[2] * 1e6).round() as i64,
                );
                let node_id = *coordinate_ids.entry(key).or_insert_with(|| {
                    let node_id = next_node;
                    let point_id = next_point;
                    next_node += 1;
                    next_point += 1;
                    let _ = writeln!(
                        text,
                        "#{point_id}=CARTESIAN_POINT('',({},{},{}));",
                        point[0], point[1], point[2]
                    );
                    let _ = writeln!(text, "#{node_id}=NODE('n{node_id}',(#{point_id}),#3,#10);");
                    node_id
                });
                node_ids.push(node_id);
            }
            node_ids
        };
        let left_ids = add_nodes(&left, &mut text);
        let right_ids = add_nodes(&right, &mut text);
        for (index, ids) in [left_ids, right_ids].iter().enumerate() {
            let refs = ids
                .iter()
                .map(|id| format!("#{id}"))
                .collect::<Vec<_>>()
                .join(",");
            let _ = writeln!(
                text,
                "#{}=VOLUME_3D_ELEMENT_REPRESENTATION('hex{index}',(#7),#3,({refs}),#10,#20,$);",
                200 + index
            );
        }
        text.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
        let file = parse_text(&text);
        let mesh = file.fea_mesh(10).unwrap();
        assert!(mesh.issues.is_empty(), "{:?}", mesh.issues);
        assert_eq!(mesh.nodes.len(), 52);
        assert_eq!(mesh.elements.len(), 2);
        assert_eq!(mesh.boundary_triangles.len(), 100);
        assert!((mesh.volume() - 2.0).abs() < 1e-9, "{}", mesh.volume());
        let used: BTreeMap<u32, usize> = mesh
            .boundary_triangles
            .iter()
            .flat_map(|triangle| triangle.iter().copied())
            .fold(BTreeMap::new(), |mut map, node| {
                *map.entry(node).or_default() += 1;
                map
            });
        assert_eq!(used.len(), 52);
    }

    #[test]
    fn fea_mesh_reports_unsupported_order_and_connectivity_mismatches() {
        let mut file = parse_text(&fixture());
        file.fea.element_descriptors[0].topology_order = Some("CUBIC".into());
        file.fea.element_descriptors[1].topology_order = Some("QUADRATIC".into());
        file.fea.element_descriptors[2].topology_order = Some("QUINTIC".into());
        let mesh = file.fea_mesh(10).unwrap();
        assert_eq!(mesh.elements.len(), 1);
        assert_eq!(mesh.elements[0].element, 203);
        assert_eq!(mesh.elements[0].order, FeaElementOrder::Linear);
        let issue = |entity_id: u64, kind: FeaMeshIssueKind| {
            mesh.issues
                .iter()
                .any(|issue| issue.entity_id == entity_id && issue.kind == kind)
        };
        assert!(issue(200, FeaMeshIssueKind::InvalidConnectivity));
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
