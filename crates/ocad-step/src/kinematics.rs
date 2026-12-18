//! Kinematics schema records: kinematic links, joints, pairs and pair
//! values, link and mechanism representations, topology structures and
//! kinematic property representations.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Matrix3, Vector3};
use ocad_math::Rigid3;

use crate::geom::{AxisFrame, MappedDirection, MappedFile};
use crate::parser::{Entity, Param};
use crate::units::FileUnits;

/// One kinematic link (`KINEMATIC_LINK`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KinematicLinkRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Link name.
    pub name: Option<String>,
}

/// One kinematic joint (`KINEMATIC_JOINT`), the edge between two links.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KinematicJointRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Joint name.
    pub name: Option<String>,
    /// Starting vertex/link reference.
    pub edge_start: Option<u64>,
    /// Ending vertex/link reference.
    pub edge_end: Option<u64>,
}

/// One oriented kinematic joint (`ORIENTED_JOINT`), an oriented edge whose
/// element is a kinematic joint.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OrientedJointRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Joint item name.
    pub name: Option<String>,
    /// Starting vertex reference.
    pub edge_start: Option<u64>,
    /// Ending vertex reference.
    pub edge_end: Option<u64>,
    /// Underlying edge/joint reference.
    pub edge_element: Option<u64>,
    /// Orientation flag.
    pub orientation: Option<bool>,
}

/// Actuation direction of one kinematic-pair degree of freedom.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KinematicActuation {
    /// Motion is allowed in both directions.
    Bidirectional,
    /// Motion is allowed in the positive direction only.
    PositiveOnly,
    /// Motion is allowed in the negative direction only.
    NegativeOnly,
    /// The degree of freedom is not actuated.
    NotActuated,
}

/// Orientation select of a kinematic pair value: a rotation-about-direction
/// reference or yaw/pitch/roll angles in radians.
#[derive(Debug, Clone, PartialEq)]
pub enum KinematicOrientation {
    /// Reference to a `ROTATION_ABOUT_DIRECTION` entity.
    RotationAboutDirection(u64),
    /// Yaw, pitch and roll angles in radians, in written order.
    YawPitchRoll(Vec<f64>),
}

/// One kinematic link representation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KinematicLinkRepresentationRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Upper-cased entity keyword (rigid/flexible/generic link representation).
    pub kind: String,
    /// Representation name.
    pub name: Option<String>,
    /// Item references.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
    /// Represented link reference.
    pub represented_link: Option<u64>,
}

/// One kinematic link representation association.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KinematicLinkAssociationRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Relationship name.
    pub name: Option<String>,
    /// Relationship description.
    pub description: Option<String>,
    /// Relating representation.
    pub relating: Option<u64>,
    /// Related representation.
    pub related: Option<u64>,
}

/// One context-dependent kinematic link representation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ContextDependentKinematicLinkRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Representation relation reference.
    pub representation_relation: Option<u64>,
    /// Represented product relation reference.
    pub represented_product_relation: Option<u64>,
}

/// One mechanism representation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MechanismRepresentationRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Representation name.
    pub name: Option<String>,
    /// Item references.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
    /// Represented topology reference.
    pub represented_topology: Option<u64>,
}

/// One mechanism state representation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MechanismStateRepresentationRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Representation name.
    pub name: Option<String>,
    /// Item references.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
    /// Represented mechanism reference.
    pub represented_mechanism: Option<u64>,
}

/// Kinematic topology structure subtype.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KinematicTopologyKind {
    /// Plain `KINEMATIC_TOPOLOGY_STRUCTURE`.
    Structure,
    /// `KINEMATIC_TOPOLOGY_DIRECTED_STRUCTURE`.
    Directed,
    /// `KINEMATIC_TOPOLOGY_NETWORK_STRUCTURE`.
    Network,
}

/// One kinematic topology structure.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KinematicTopologyStructureRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Structure subtype.
    pub kind: KinematicTopologyKind,
    /// Representation name.
    pub name: Option<String>,
    /// Item references.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
    /// Optional parent structure reference.
    pub parent: Option<u64>,
}

/// One kinematic product-definition property.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KinematicPropertyRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Upper-cased entity keyword.
    pub kind: String,
    /// Property name.
    pub name: Option<String>,
    /// Property description.
    pub description: Option<String>,
    /// Property definition reference.
    pub definition: Option<u64>,
}

/// One kinematic property definition representation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KinematicPropertyRepresentationRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Property definition reference.
    pub definition: Option<u64>,
    /// Used representation reference.
    pub used_representation: Option<u64>,
}

/// One kinematic property mechanism representation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KinematicPropertyMechanismRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Property definition reference.
    pub definition: Option<u64>,
    /// Used representation reference.
    pub used_representation: Option<u64>,
    /// Base link representation reference.
    pub base: Option<u64>,
}

/// One kinematic pair (joint type and degree-of-freedom flags).
#[derive(Debug, Clone, PartialEq)]
pub struct KinematicPairRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Upper-cased entity keyword (for example `REVOLUTE_PAIR`).
    pub kind: String,
    /// Pair item name.
    pub name: Option<String>,
    /// Transformation name.
    pub transformation_name: Option<String>,
    /// Transformation description.
    pub transformation_description: Option<String>,
    /// First transformed item reference.
    pub transform_item1: Option<u64>,
    /// Second transformed item reference.
    pub transform_item2: Option<u64>,
    /// Kinematic joint reference.
    pub joint: Option<u64>,
    /// Translation-X degree-of-freedom flag.
    pub tx: Option<bool>,
    /// Translation-Y degree-of-freedom flag.
    pub ty: Option<bool>,
    /// Translation-Z degree-of-freedom flag.
    pub tz: Option<bool>,
    /// Rotation-X degree-of-freedom flag.
    pub rx: Option<bool>,
    /// Rotation-Y degree-of-freedom flag.
    pub ry: Option<bool>,
    /// Rotation-Z degree-of-freedom flag.
    pub rz: Option<bool>,
    /// Actuation modes for `t_x`, `t_y`, `t_z`, `r_x`, `r_y`, `r_z`
    /// (`ACTUATED_KINEMATIC_PAIR`); empty for other pair types.
    pub actuation: [Option<KinematicActuation>; 6],
    /// Pair orientation flag for curve/surface pairs.
    pub orientation: Option<bool>,
    /// Subtype numeric attributes in schema order; lengths are millimetres,
    /// angles radians, other numbers as written.
    pub values: Vec<f64>,
    /// Subtype reference attributes in schema order.
    pub items: Vec<u64>,
    /// Subtype enumeration/string attributes in schema order.
    pub tokens: Vec<String>,
}

impl KinematicPairRecord {
    /// Number of degrees of freedom described by the pair when the file
    /// supplies low-order flags or actuation modes, or a known low-order pair
    /// kind without flags.
    pub fn degrees_of_freedom(&self) -> Option<u8> {
        let flags = [self.tx, self.ty, self.tz, self.rx, self.ry, self.rz];
        if flags.iter().any(Option::is_some) {
            return Some(
                flags
                    .iter()
                    .filter(|flag| matches!(flag, Some(true)))
                    .count() as u8,
            );
        }
        if self.actuation.iter().any(Option::is_some) {
            return Some(
                self.actuation
                    .iter()
                    .filter(|mode| {
                        matches!(mode, Some(mode) if *mode != KinematicActuation::NotActuated)
                    })
                    .count() as u8,
            );
        }
        match self.kind.as_str() {
            "REVOLUTE_PAIR" | "PRISMATIC_PAIR" => Some(1),
            "CYLINDRICAL_PAIR" | "UNIVERSAL_PAIR" => Some(2),
            "SPHERICAL_PAIR" | "PLANAR_PAIR" => Some(3),
            "FULLY_CONSTRAINED_PAIR" => Some(0),
            "UNCONSTRAINED_PAIR" => Some(6),
            _ => None,
        }
    }

    /// Lower/upper ranges in schema order for range-carrying pair kinds.
    /// Lengths are millimetres and rotations radians.
    pub fn range_limits(&self) -> Vec<KinematicRangeLimit> {
        fn collect(values: &[f64], pairs: &[(usize, usize)]) -> Vec<KinematicRangeLimit> {
            pairs
                .iter()
                .filter_map(|&(lower, upper)| {
                    Some(KinematicRangeLimit {
                        lower: *values.get(lower)?,
                        upper: *values.get(upper)?,
                    })
                })
                .collect()
        }
        let values = &self.values;
        match self.kind.as_str() {
            "REVOLUTE_PAIR_WITH_RANGE" | "PRISMATIC_PAIR_WITH_RANGE" => collect(values, &[(0, 1)]),
            "CYLINDRICAL_PAIR_WITH_RANGE" => collect(values, &[(0, 1), (2, 3)]),
            "PLANAR_PAIR_WITH_RANGE" => collect(values, &[(0, 1), (2, 3), (4, 5)]),
            "UNIVERSAL_PAIR_WITH_RANGE" => collect(values, &[(1, 2), (3, 4)]),
            "SPHERICAL_PAIR_WITH_RANGE" => collect(values, &[(0, 1), (2, 3), (4, 5)]),
            "SPHERICAL_PAIR_WITH_PIN_AND_RANGE" => collect(values, &[(0, 1), (2, 3)]),
            "LOW_ORDER_KINEMATIC_PAIR_WITH_RANGE" => {
                collect(values, &[(0, 1), (2, 3), (4, 5), (6, 7), (8, 9), (10, 11)])
            }
            "GEAR_PAIR_WITH_RANGE" => collect(values, &[(5, 6)]),
            "RACK_AND_PINION_PAIR_WITH_RANGE" | "SCREW_PAIR_WITH_RANGE" => {
                collect(values, &[(1, 2)])
            }
            "POINT_ON_PLANAR_CURVE_PAIR_WITH_RANGE" | "POINT_ON_SURFACE_PAIR_WITH_RANGE" => {
                collect(values, &[(0, 1), (2, 3), (4, 5)])
            }
            "SURFACE_PAIR_WITH_RANGE" => collect(values, &[(0, 1)]),
            _ => Vec::new(),
        }
    }
}

/// One kinematic pair value record.
#[derive(Debug, Clone, PartialEq)]
pub struct KinematicPairValueRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Upper-cased entity keyword (for example `REVOLUTE_PAIR_VALUE`).
    pub kind: String,
    /// Value item name.
    pub name: Option<String>,
    /// Applied pair reference.
    pub applies_to_pair: Option<u64>,
    /// Orientation select for pair values that carry one.
    pub orientation: Option<KinematicOrientation>,
    /// Numeric attributes in schema order; lengths are millimetres, angles
    /// radians, other numbers as written.
    pub values: Vec<f64>,
    /// Reference attributes in schema order.
    pub items: Vec<u64>,
    /// Enumeration/string attributes in schema order.
    pub tokens: Vec<String>,
}

/// One pair representation relationship.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PairRepresentationRelationshipRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Representation item name.
    pub name: Option<String>,
    /// Relationship name.
    pub relationship_name: Option<String>,
    /// Relationship description.
    pub description: Option<String>,
    /// First representation reference.
    pub relating: Option<u64>,
    /// Second representation reference.
    pub related: Option<u64>,
    /// Transformation operator reference.
    pub transformation: Option<u64>,
}

/// One rotation-about-direction record.
#[derive(Debug, Clone, PartialEq)]
pub struct RotationAboutDirectionRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Item name.
    pub name: Option<String>,
    /// Direction-of-axis reference.
    pub direction_of_axis: Option<u64>,
    /// Rotation angle in radians.
    pub rotation_angle: Option<f64>,
}

/// One lower/upper motion range of a range-carrying pair.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KinematicRangeLimit {
    /// Lower limit in millimetres (translation) or radians (rotation).
    pub lower: f64,
    /// Upper limit in millimetres (translation) or radians (rotation).
    pub upper: f64,
}

/// One validation issue found in a kinematics model.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KinematicsIssue {
    /// Entity id that carries the invalid reference or value.
    pub entity_id: u64,
    /// Rule category.
    pub kind: KinematicsIssueKind,
    /// Human-readable description.
    pub message: String,
}

/// Category of a kinematics validation issue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KinematicsIssueKind {
    /// A required or referenced entity is absent.
    MissingReference,
    /// A reference points to a record of the wrong kinematic kind.
    WrongReferenceKind,
    /// A numeric value or range is invalid.
    InvalidValue,
    /// The record's own fields are inconsistent.
    InconsistentData,
}

/// Mobility classification of a kinematic component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KinematicMobility {
    /// Zero mobility or a single isolated link.
    Structure,
    /// Exactly one degree of freedom.
    SingleDof,
    /// More than one degree of freedom.
    MultiDof,
    /// Negative spatial mobility (over-constrained).
    OverConstrained,
}

/// One connected component of the link/joint graph.
#[derive(Debug, Clone, PartialEq)]
pub struct KinematicComponent {
    /// Link entity ids in the component.
    pub links: Vec<u64>,
    /// Joint entity ids in the component.
    pub joints: Vec<u64>,
    /// Pair entity ids attached to those joints.
    pub pairs: Vec<u64>,
    /// Independent cycles (`joints - links + 1`).
    pub cycles: usize,
    /// Spatial mobility from the Kutzbach criterion, when every attached pair
    /// has a known degree-of-freedom count.
    pub total_dof: Option<i64>,
    /// Mobility classification derived from `total_dof`.
    pub mobility: Option<KinematicMobility>,
}

/// Structural analysis of a kinematics model.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct KinematicAnalysis {
    /// Connected components over the kinematic links.
    pub components: Vec<KinematicComponent>,
    /// Known pair degrees of freedom by pair entity id.
    pub pair_dofs: Vec<(u64, u8)>,
    /// Joint ids whose endpoints are missing from the link set.
    pub unresolved_joints: Vec<u64>,
    /// Pair ids whose joint is missing or not attached to resolved links.
    pub unresolved_pairs: Vec<u64>,
}

/// All kinematics records extracted from one file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct KinematicsModel {
    /// Links in entity-id order.
    pub links: Vec<KinematicLinkRecord>,
    /// Joints in entity-id order.
    pub joints: Vec<KinematicJointRecord>,
    /// Oriented joints in entity-id order.
    pub oriented_joints: Vec<OrientedJointRecord>,
    /// Link representations in entity-id order.
    pub link_representations: Vec<KinematicLinkRepresentationRecord>,
    /// Link representation associations in entity-id order.
    pub link_associations: Vec<KinematicLinkAssociationRecord>,
    /// Context-dependent link representations in entity-id order.
    pub context_dependent_links: Vec<ContextDependentKinematicLinkRecord>,
    /// Mechanism representations in entity-id order.
    pub mechanism_representations: Vec<MechanismRepresentationRecord>,
    /// Mechanism state representations in entity-id order.
    pub mechanism_states: Vec<MechanismStateRepresentationRecord>,
    /// Topology structures in entity-id order.
    pub topology_structures: Vec<KinematicTopologyStructureRecord>,
    /// Kinematic definitions in entity-id order.
    pub properties: Vec<KinematicPropertyRecord>,
    /// Kinematic property representations in entity-id order.
    pub property_representations: Vec<KinematicPropertyRepresentationRecord>,
    /// Kinematic property mechanism representations in entity-id order.
    pub property_mechanisms: Vec<KinematicPropertyMechanismRecord>,
    /// Kinematic pairs in entity-id order.
    pub pairs: Vec<KinematicPairRecord>,
    /// Kinematic pair values in entity-id order.
    pub pair_values: Vec<KinematicPairValueRecord>,
    /// Pair representation relationships in entity-id order.
    pub pair_relationships: Vec<PairRepresentationRelationshipRecord>,
    /// Rotation-about-direction records in entity-id order.
    pub rotations: Vec<RotationAboutDirectionRecord>,
}

impl MappedFile {
    /// Kinematics records for this file.
    pub fn kinematics(&self) -> &KinematicsModel {
        &self.kinematics
    }

    /// Resolves a spatial-rotation select to a rigid rotation about the
    /// origin. Yaw/pitch/roll angles are composed as `Rz(yaw) * Ry(pitch) *
    /// Rx(roll)`.
    pub fn resolve_kinematic_orientation(
        &self,
        orientation: &KinematicOrientation,
    ) -> Option<Rigid3> {
        match orientation {
            KinematicOrientation::RotationAboutDirection(id) => {
                let record = self
                    .kinematics
                    .rotations
                    .iter()
                    .find(|record| record.entity_id == *id)?;
                self.resolve_rotation_about_direction(record)
            }
            KinematicOrientation::YawPitchRoll(angles) => {
                let [yaw, pitch, roll] = match angles.as_slice() {
                    [yaw, pitch, roll] => [*yaw, *pitch, *roll],
                    _ => return None,
                };
                let yaw = axis_rotation(Vector3::z(), yaw)?;
                let pitch = axis_rotation(Vector3::y(), pitch)?;
                let roll = axis_rotation(Vector3::x(), roll)?;
                Some(compose(yaw, compose(pitch, roll)))
            }
        }
    }

    /// Resolves a rotation-about-direction record against the mapped
    /// direction entity.
    pub fn resolve_rotation_about_direction(
        &self,
        record: &RotationAboutDirectionRecord,
    ) -> Option<Rigid3> {
        let direction_id = record.direction_of_axis?;
        let MappedDirection::D3(direction) = self.model.direction(direction_id)? else {
            return None;
        };
        axis_rotation(*direction, record.rotation_angle?)
    }

    /// Converts an axis-placement frame entity into its rigid placement.
    pub fn resolve_rigid_placement(&self, entity_id: u64) -> Option<Rigid3> {
        let frame = self.model.frame(entity_id)?;
        Some(rigid_from_frame(frame))
    }

    /// Computes a pair value's rigid motion in the placement frame of the
    /// pair's first transformation item. Returns `None` when the pair or
    /// value shape is not a supported motion form or the frame/direction is
    /// unresolved.
    pub fn evaluate_kinematic_pair_value(
        &self,
        value: &KinematicPairValueRecord,
    ) -> Option<Rigid3> {
        let pair_id = value.applies_to_pair?;
        let pair = self
            .kinematics
            .pairs
            .iter()
            .find(|pair| pair.entity_id == pair_id)?;
        let base = pair
            .transform_item1
            .and_then(|id| self.resolve_rigid_placement(id))
            .unwrap_or_else(Rigid3::identity);
        if let Some(orientation) = &value.orientation {
            let local = self.resolve_kinematic_orientation(orientation)?;
            return Some(compose(base, local));
        }
        let first = *value.values.first()?;
        let local = match value.kind.as_str() {
            "REVOLUTE_PAIR_VALUE" => axis_rotation(Vector3::z(), first)?,
            "PRISMATIC_PAIR_VALUE" => translation(0.0, 0.0, first),
            "CYLINDRICAL_PAIR_VALUE" => {
                let angle = *value.values.get(1)?;
                compose(
                    translation(0.0, 0.0, first),
                    axis_rotation(Vector3::z(), angle)?,
                )
            }
            "PLANAR_PAIR_VALUE" => {
                let tx = *value.values.get(1)?;
                let ty = *value.values.get(2)?;
                compose(
                    translation(tx, ty, 0.0),
                    axis_rotation(Vector3::z(), first)?,
                )
            }
            "LOW_ORDER_KINEMATIC_PAIR_VALUE" => {
                let tx = first;
                let ty = *value.values.get(1)?;
                let tz = *value.values.get(2)?;
                let rx = *value.values.get(3)?;
                let ry = *value.values.get(4)?;
                let rz = *value.values.get(5)?;
                let rotation = compose(
                    axis_rotation(Vector3::z(), rz)?,
                    compose(
                        axis_rotation(Vector3::y(), ry)?,
                        axis_rotation(Vector3::x(), rx)?,
                    ),
                );
                compose(translation(tx, ty, tz), rotation)
            }
            "UNIVERSAL_PAIR_VALUE" => {
                let second = *value.values.get(1)?;
                compose(
                    axis_rotation(Vector3::x(), first)?,
                    axis_rotation(Vector3::y(), second)?,
                )
            }
            "GEAR_PAIR_VALUE" => axis_rotation(Vector3::z(), first)?,
            "SCREW_PAIR_VALUE" => {
                let pitch = pair.values.first().copied().unwrap_or(0.0);
                let distance = pitch * first / (2.0 * std::f64::consts::PI);
                compose(
                    translation(0.0, 0.0, distance),
                    axis_rotation(Vector3::z(), first)?,
                )
            }
            "ROLLING_SURFACE_PAIR_VALUE" | "SLIDING_SURFACE_PAIR_VALUE" => {
                axis_rotation(Vector3::z(), first)?
            }
            "UNCONSTRAINED_PAIR_VALUE" => {
                let placement = *value.items.first()?;
                return self.resolve_rigid_placement(placement);
            }
            _ => return None,
        };
        Some(compose(base, local))
    }
}

fn rigid_from_frame(frame: &AxisFrame) -> Rigid3 {
    Rigid3::new(
        Matrix3::new(
            frame.x.x, frame.y.x, frame.z.x, frame.x.y, frame.y.y, frame.z.y, frame.x.z, frame.y.z,
            frame.z.z,
        ),
        frame.origin.coords,
    )
}

/// Returns `first` applied after `second`.
fn compose(first: Rigid3, second: Rigid3) -> Rigid3 {
    Rigid3::new(
        first.rotation * second.rotation,
        first.translation + first.rotation * second.translation,
    )
}

fn translation(x: f64, y: f64, z: f64) -> Rigid3 {
    Rigid3::new(Matrix3::identity(), Vector3::new(x, y, z))
}

fn axis_rotation(axis: Vector3<f64>, angle: f64) -> Option<Rigid3> {
    let norm = axis.norm();
    if !norm.is_finite() || norm <= 1e-12 || !angle.is_finite() {
        return None;
    }
    let k = axis / norm;
    let (sin, cos) = angle.sin_cos();
    let v = 1.0 - cos;
    let rotation = Matrix3::new(
        cos + k.x * k.x * v,
        k.x * k.y * v - k.z * sin,
        k.x * k.z * v + k.y * sin,
        k.y * k.x * v + k.z * sin,
        cos + k.y * k.y * v,
        k.y * k.z * v - k.x * sin,
        k.z * k.x * v - k.y * sin,
        k.z * k.y * v + k.x * sin,
        cos + k.z * k.z * v,
    );
    Some(Rigid3::new(rotation, Vector3::zeros()))
}

impl KinematicsModel {
    /// Validates internal kinematic references, required fields and range
    /// limits. Geometry references are left to the file model.
    pub fn validate(&self) -> Vec<KinematicsIssue> {
        let link_ids: BTreeSet<u64> = self.links.iter().map(|record| record.entity_id).collect();
        let joint_ids: BTreeSet<u64> = self.joints.iter().map(|record| record.entity_id).collect();
        let link_rep_ids: BTreeSet<u64> = self
            .link_representations
            .iter()
            .map(|record| record.entity_id)
            .collect();
        let mechanism_ids: BTreeSet<u64> = self
            .mechanism_representations
            .iter()
            .map(|record| record.entity_id)
            .collect();
        let topology_ids: BTreeSet<u64> = self
            .topology_structures
            .iter()
            .map(|record| record.entity_id)
            .collect();
        let pair_ids: BTreeSet<u64> = self.pairs.iter().map(|record| record.entity_id).collect();
        let rotation_ids: BTreeSet<u64> = self
            .rotations
            .iter()
            .map(|record| record.entity_id)
            .collect();
        let mut issues = Vec::new();
        let mut issue = |entity_id: u64, kind: KinematicsIssueKind, message: String| {
            issues.push(KinematicsIssue {
                entity_id,
                kind,
                message,
            });
        };
        for joint in &self.joints {
            for (label, endpoint) in [
                ("edge_start", joint.edge_start),
                ("edge_end", joint.edge_end),
            ] {
                match endpoint {
                    Some(id) if link_ids.contains(&id) => {}
                    Some(id) => issue(
                        joint.entity_id,
                        KinematicsIssueKind::MissingReference,
                        format!("{label} references unknown link #{id}"),
                    ),
                    None => issue(
                        joint.entity_id,
                        KinematicsIssueKind::MissingReference,
                        format!("missing {label}"),
                    ),
                }
            }
        }
        for joint in &self.oriented_joints {
            for (label, endpoint) in [
                ("edge_start", joint.edge_start),
                ("edge_end", joint.edge_end),
            ] {
                if let Some(id) = endpoint
                    && !link_ids.contains(&id)
                {
                    issue(
                        joint.entity_id,
                        KinematicsIssueKind::MissingReference,
                        format!("{label} references unknown link #{id}"),
                    );
                }
            }
            match joint.edge_element {
                Some(id) if joint_ids.contains(&id) => {}
                Some(id) => issue(
                    joint.entity_id,
                    KinematicsIssueKind::WrongReferenceKind,
                    format!("edge_element references non-joint #{id}"),
                ),
                None => issue(
                    joint.entity_id,
                    KinematicsIssueKind::MissingReference,
                    "missing edge_element".into(),
                ),
            }
        }
        for rep in &self.link_representations {
            match rep.represented_link {
                Some(id) if link_ids.contains(&id) => {}
                Some(id) => issue(
                    rep.entity_id,
                    KinematicsIssueKind::WrongReferenceKind,
                    format!("represented_link references non-link #{id}"),
                ),
                None => issue(
                    rep.entity_id,
                    KinematicsIssueKind::MissingReference,
                    "missing represented_link".into(),
                ),
            }
        }
        for association in &self.link_associations {
            for (label, target) in [
                ("relating", association.relating),
                ("related", association.related),
            ] {
                match target {
                    Some(id) if link_rep_ids.contains(&id) => {}
                    Some(id) => issue(
                        association.entity_id,
                        KinematicsIssueKind::WrongReferenceKind,
                        format!("{label} references unknown link representation #{id}"),
                    ),
                    None => issue(
                        association.entity_id,
                        KinematicsIssueKind::MissingReference,
                        format!("missing {label}"),
                    ),
                }
            }
        }
        for rep in &self.mechanism_representations {
            match rep.represented_topology {
                Some(id) if topology_ids.contains(&id) => {}
                Some(id) => issue(
                    rep.entity_id,
                    KinematicsIssueKind::WrongReferenceKind,
                    format!("represented_topology references unknown topology #{id}"),
                ),
                None => issue(
                    rep.entity_id,
                    KinematicsIssueKind::MissingReference,
                    "missing represented_topology".into(),
                ),
            }
        }
        for state in &self.mechanism_states {
            match state.represented_mechanism {
                Some(id) if mechanism_ids.contains(&id) => {}
                Some(id) => issue(
                    state.entity_id,
                    KinematicsIssueKind::WrongReferenceKind,
                    format!("represented_mechanism references unknown mechanism #{id}"),
                ),
                None => issue(
                    state.entity_id,
                    KinematicsIssueKind::MissingReference,
                    "missing represented_mechanism".into(),
                ),
            }
        }
        for structure in &self.topology_structures {
            match (structure.kind, structure.parent) {
                (KinematicTopologyKind::Structure, None) => {}
                (KinematicTopologyKind::Structure, Some(id)) => issue(
                    structure.entity_id,
                    KinematicsIssueKind::InconsistentData,
                    format!("plain topology structure carries parent #{id}"),
                ),
                (_, Some(id)) if topology_ids.contains(&id) => {}
                (_, Some(id)) => issue(
                    structure.entity_id,
                    KinematicsIssueKind::MissingReference,
                    format!("parent references unknown topology #{id}"),
                ),
                (_, None) => issue(
                    structure.entity_id,
                    KinematicsIssueKind::MissingReference,
                    "missing topology parent".into(),
                ),
            }
        }
        for pair in &self.pairs {
            match pair.joint {
                Some(id) if joint_ids.contains(&id) => {}
                Some(id) => issue(
                    pair.entity_id,
                    KinematicsIssueKind::WrongReferenceKind,
                    format!("joint references unknown joint #{id}"),
                ),
                None => issue(
                    pair.entity_id,
                    KinematicsIssueKind::MissingReference,
                    "missing joint".into(),
                ),
            }
            for (label, target) in [
                ("transform_item1", pair.transform_item1),
                ("transform_item2", pair.transform_item2),
            ] {
                if target.is_none() {
                    issue(
                        pair.entity_id,
                        KinematicsIssueKind::MissingReference,
                        format!("missing {label}"),
                    );
                }
            }
            let flags = [pair.tx, pair.ty, pair.tz, pair.rx, pair.ry, pair.rz];
            let present = flags.iter().filter(|flag| flag.is_some()).count();
            if present > 0 && present < flags.len() {
                issue(
                    pair.entity_id,
                    KinematicsIssueKind::InconsistentData,
                    "partially specified low-order degree-of-freedom flags".into(),
                );
            }
            for limit in pair.range_limits() {
                if !limit.lower.is_finite() || !limit.upper.is_finite() || limit.lower > limit.upper
                {
                    issue(
                        pair.entity_id,
                        KinematicsIssueKind::InvalidValue,
                        format!("invalid range [{}..{}]", limit.lower, limit.upper),
                    );
                }
            }
        }
        for value in &self.pair_values {
            match value.applies_to_pair {
                Some(id) if pair_ids.contains(&id) => {}
                Some(id) => issue(
                    value.entity_id,
                    KinematicsIssueKind::WrongReferenceKind,
                    format!("applies_to_pair references unknown pair #{id}"),
                ),
                None => issue(
                    value.entity_id,
                    KinematicsIssueKind::MissingReference,
                    "missing applies_to_pair".into(),
                ),
            }
            if let Some(KinematicOrientation::RotationAboutDirection(id)) = &value.orientation
                && !rotation_ids.contains(id)
            {
                issue(
                    value.entity_id,
                    KinematicsIssueKind::MissingReference,
                    format!("orientation references unknown rotation #{id}"),
                );
            }
        }
        for rotation in &self.rotations {
            if rotation.direction_of_axis.is_none() {
                issue(
                    rotation.entity_id,
                    KinematicsIssueKind::MissingReference,
                    "missing direction_of_axis".into(),
                );
            }
            if rotation.rotation_angle.is_none() {
                issue(
                    rotation.entity_id,
                    KinematicsIssueKind::MissingReference,
                    "missing rotation_angle".into(),
                );
            }
        }
        issues.sort_by(|left, right| {
            (left.entity_id, &left.message).cmp(&(right.entity_id, &right.message))
        });
        issues
    }

    /// Builds the link/joint graph and evaluates spatial mobility with the
    /// Kutzbach criterion. Pairs whose degree of freedom cannot be determined
    /// leave the component mobility as `None`.
    pub fn analyze(&self) -> KinematicAnalysis {
        let link_ids: BTreeSet<u64> = self.links.iter().map(|record| record.entity_id).collect();
        let mut analysis = KinematicAnalysis::default();
        let mut pair_dofs: BTreeMap<u64, u8> = BTreeMap::new();
        for pair in &self.pairs {
            if let Some(dof) = pair.degrees_of_freedom() {
                analysis.pair_dofs.push((pair.entity_id, dof));
                pair_dofs.insert(pair.entity_id, dof);
            }
        }
        let mut adjacency: BTreeMap<u64, Vec<u64>> =
            link_ids.iter().map(|id| (*id, Vec::new())).collect();
        let mut edges: Vec<(u64, u64, u64)> = Vec::new();
        let mut resolved_joints = BTreeSet::new();
        for joint in &self.joints {
            let (Some(start), Some(end)) = (joint.edge_start, joint.edge_end) else {
                analysis.unresolved_joints.push(joint.entity_id);
                continue;
            };
            if !link_ids.contains(&start) || !link_ids.contains(&end) {
                analysis.unresolved_joints.push(joint.entity_id);
                continue;
            }
            adjacency.entry(start).or_default().push(end);
            adjacency.entry(end).or_default().push(start);
            edges.push((joint.entity_id, start, end));
            resolved_joints.insert(joint.entity_id);
        }
        let mut pairs_by_joint: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
        for pair in &self.pairs {
            let Some(joint) = pair.joint else {
                analysis.unresolved_pairs.push(pair.entity_id);
                continue;
            };
            if !resolved_joints.contains(&joint) {
                analysis.unresolved_pairs.push(pair.entity_id);
                continue;
            }
            pairs_by_joint
                .entry(joint)
                .or_default()
                .push(pair.entity_id);
        }
        let mut visited = BTreeSet::new();
        for &start in &link_ids {
            if !visited.insert(start) {
                continue;
            }
            let mut stack = vec![start];
            let mut links = Vec::new();
            while let Some(node) = stack.pop() {
                links.push(node);
                if let Some(neighbors) = adjacency.get(&node) {
                    for &neighbor in neighbors {
                        if visited.insert(neighbor) {
                            stack.push(neighbor);
                        }
                    }
                }
            }
            links.sort_unstable();
            let link_set: BTreeSet<u64> = links.iter().copied().collect();
            let component_edges: Vec<(u64, u64, u64)> = edges
                .iter()
                .filter(|(_, start, end)| link_set.contains(start) && link_set.contains(end))
                .copied()
                .collect();
            let mut joints: Vec<u64> = component_edges.iter().map(|(id, _, _)| *id).collect();
            joints.sort_unstable();
            let mut pairs: Vec<u64> = Vec::new();
            for joint in &joints {
                if let Some(joint_pairs) = pairs_by_joint.get(joint) {
                    pairs.extend(joint_pairs);
                }
            }
            pairs.sort_unstable();
            let cycles = component_edges
                .len()
                .saturating_sub(links.len().saturating_sub(1));
            let mut known = true;
            let mut constraints = 0i64;
            for (joint_id, _, _) in &component_edges {
                let joint_pairs = pairs_by_joint
                    .get(joint_id)
                    .map(Vec::as_slice)
                    .unwrap_or(&[]);
                if joint_pairs.is_empty() {
                    known = false;
                    continue;
                }
                let mut joint_dof = 0u16;
                for pair_id in joint_pairs {
                    match pair_dofs.get(pair_id) {
                        Some(dof) => joint_dof += u16::from(*dof),
                        None => known = false,
                    }
                }
                constraints += 6 - i64::from(joint_dof);
            }
            let total_dof = known.then(|| 6 * (links.len() as i64 - 1) - constraints);
            let mobility = total_dof.map(|dof| {
                if dof < 0 {
                    KinematicMobility::OverConstrained
                } else if dof == 0 {
                    KinematicMobility::Structure
                } else if dof == 1 {
                    KinematicMobility::SingleDof
                } else {
                    KinematicMobility::MultiDof
                }
            });
            analysis.components.push(KinematicComponent {
                links,
                joints,
                pairs,
                cycles,
                total_dof,
                mobility,
            });
        }
        analysis
    }
}

fn simple_keyword(entity: &Entity, keyword: &str) -> bool {
    entity.keyword == keyword
}

fn string_at(params: &[Param], index: usize) -> Option<String> {
    match params.get(index) {
        Some(Param::Str(value)) if !value.trim().is_empty() => Some(value.clone()),
        _ => None,
    }
}

fn number_of(param: &Param) -> Option<f64> {
    match param {
        Param::Real(value) => Some(*value),
        Param::Int(value) => Some(*value as f64),
        Param::Typed(_, inner) => number_of(inner),
        _ => None,
    }
}

fn number_at(params: &[Param], index: usize) -> Option<f64> {
    number_of(params.get(index)?)
}

fn reference_at(params: &[Param], index: usize) -> Option<u64> {
    match params.get(index) {
        Some(Param::Reference(id)) => Some(*id),
        _ => None,
    }
}

fn boolean_at(params: &[Param], index: usize) -> Option<bool> {
    match params.get(index) {
        Some(Param::Enumeration(token)) if token == "t" => Some(true),
        Some(Param::Enumeration(token)) if token == "f" => Some(false),
        _ => None,
    }
}

fn collect_references(param: &Param, out: &mut Vec<u64>) {
    match param {
        Param::Reference(id) => out.push(*id),
        Param::List(items) => {
            for item in items {
                collect_references(item, out);
            }
        }
        Param::Typed(_, inner) => collect_references(inner, out),
        _ => {}
    }
}

fn references_at(params: &[Param], index: usize) -> Vec<u64> {
    let Some(param) = params.get(index) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    collect_references(param, &mut out);
    out
}

fn collect_tail(
    params: &[Param],
    start: usize,
    values: &mut Vec<f64>,
    items: &mut Vec<u64>,
    tokens: &mut Vec<String>,
) {
    for param in params.iter().skip(start) {
        collect_tail_param(param, values, items, tokens);
    }
}

fn collect_tail_param(
    param: &Param,
    values: &mut Vec<f64>,
    items: &mut Vec<u64>,
    tokens: &mut Vec<String>,
) {
    match param {
        Param::Real(value) => values.push(*value),
        Param::Int(value) => values.push(*value as f64),
        Param::Reference(id) => items.push(*id),
        Param::Enumeration(token) => tokens.push(token.to_ascii_uppercase()),
        Param::Str(value) if !value.trim().is_empty() => tokens.push(value.clone()),
        Param::List(parts) => {
            for part in parts {
                collect_tail_param(part, values, items, tokens);
            }
        }
        Param::Typed(_, inner) => collect_tail_param(inner, values, items, tokens),
        _ => {}
    }
}

fn is_link_representation(entity: &Entity) -> bool {
    simple_keyword(entity, "kinematic_link_representation")
        || simple_keyword(entity, "rigid_link_representation")
        || simple_keyword(entity, "linear_flexible_link_representation")
}

fn is_pair_keyword(keyword: &str) -> bool {
    if keyword == "kinematic_pair" || keyword.contains("pair_value") {
        return false;
    }
    keyword == "low_order_kinematic_pair"
        || keyword == "revolute_pair"
        || keyword == "prismatic_pair"
        || keyword == "cylindrical_pair"
        || keyword == "spherical_pair"
        || keyword == "planar_pair"
        || keyword == "universal_pair"
        || keyword == "fully_constrained_pair"
        || keyword == "unconstrained_pair"
        || keyword == "homokinetic_pair"
        || keyword == "actuated_kinematic_pair"
        || keyword == "spherical_pair_with_pin"
        || keyword == "revolute_pair_with_range"
        || keyword == "prismatic_pair_with_range"
        || keyword == "cylindrical_pair_with_range"
        || keyword == "planar_pair_with_range"
        || keyword == "universal_pair_with_range"
        || keyword == "spherical_pair_with_range"
        || keyword == "spherical_pair_with_pin_and_range"
        || keyword == "low_order_kinematic_pair_with_range"
        || keyword == "screw_pair"
        || keyword == "screw_pair_with_range"
        || keyword == "gear_pair"
        || keyword == "gear_pair_with_range"
        || keyword == "rack_and_pinion_pair"
        || keyword == "rack_and_pinion_pair_with_range"
        || keyword == "linear_flexible_and_pinion_pair"
        || keyword == "linear_flexible_and_planar_curve_pair"
        || keyword == "planar_curve_pair"
        || keyword == "planar_curve_pair_range"
        || keyword == "point_on_planar_curve_pair"
        || keyword == "point_on_planar_curve_pair_with_range"
        || keyword == "point_on_surface_pair"
        || keyword == "point_on_surface_pair_with_range"
        || keyword == "surface_pair_with_range"
        || keyword == "rolling_curve_pair"
        || keyword == "surface_pair"
        || keyword == "rolling_surface_pair"
        || keyword == "rolling_surface_pair_with_range"
        || keyword == "sliding_curve_pair"
        || keyword == "sliding_surface_pair"
        || keyword == "sliding_surface_pair_with_range"
        || keyword == "actuated_kin_pair_and_order_kin_pair"
}

fn pair_has_flags(params: &[Param]) -> bool {
    params.len() >= 12
        && params[6..12].iter().all(|param| {
            matches!(param, Param::Enumeration(token) if token == "t" || token == "f")
                || matches!(param, Param::Unset)
        })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FieldKind {
    Length,
    Angle,
    Number,
    Reference,
    OrientationFlag,
    Orientation,
}

pub(crate) fn pair_tail_layout(kind: &str) -> Option<&'static [FieldKind]> {
    use FieldKind::{Angle, Length, Number, OrientationFlag as Flag, Reference as Ref};
    const EMPTY: &[FieldKind] = &[];
    match kind {
        "low_order_kinematic_pair"
        | "revolute_pair"
        | "prismatic_pair"
        | "cylindrical_pair"
        | "spherical_pair"
        | "planar_pair"
        | "fully_constrained_pair"
        | "unconstrained_pair"
        | "actuated_kinematic_pair"
        | "spherical_pair_with_pin" => Some(EMPTY),
        "universal_pair" | "homokinetic_pair" => Some(&[Angle]),
        "revolute_pair_with_range" => Some(&[Angle, Angle]),
        "prismatic_pair_with_range" => Some(&[Length, Length]),
        "cylindrical_pair_with_range" => Some(&[Length, Length, Angle, Angle]),
        "planar_pair_with_range" => Some(&[Angle, Angle, Length, Length, Length, Length]),
        "universal_pair_with_range" => Some(&[Angle, Angle, Angle, Angle, Angle]),
        "spherical_pair_with_range" => Some(&[Angle, Angle, Angle, Angle, Angle, Angle]),
        "spherical_pair_with_pin_and_range" => Some(&[Angle, Angle, Angle, Angle]),
        "low_order_kinematic_pair_with_range" => Some(&[
            Angle, Angle, Angle, Angle, Angle, Angle, Length, Length, Length, Length, Length,
            Length,
        ]),
        "linear_flexible_and_pinion_pair" | "rack_and_pinion_pair" | "screw_pair" => {
            Some(&[Length])
        }
        "rack_and_pinion_pair_with_range" => Some(&[Length, Length, Length]),
        "gear_pair" => Some(&[Length, Length, Angle, Angle, Number]),
        "gear_pair_with_range" => Some(&[Length, Length, Angle, Angle, Number, Angle, Angle]),
        "screw_pair_with_range" => Some(&[Length, Angle, Angle]),
        "linear_flexible_and_planar_curve_pair" | "point_on_planar_curve_pair" => {
            Some(&[Ref, Flag])
        }
        "planar_curve_pair" | "rolling_curve_pair" | "sliding_curve_pair" => {
            Some(&[Ref, Ref, Flag])
        }
        "planar_curve_pair_range" => Some(&[Ref, Ref, Flag, Ref, Ref]),
        "point_on_planar_curve_pair_with_range" => {
            Some(&[Ref, Flag, Ref, Angle, Angle, Angle, Angle, Angle, Angle])
        }
        "point_on_surface_pair" => Some(&[Ref]),
        "point_on_surface_pair_with_range" => {
            Some(&[Ref, Ref, Angle, Angle, Angle, Angle, Angle, Angle])
        }
        "surface_pair" | "rolling_surface_pair" | "sliding_surface_pair" => Some(&[Ref, Ref, Flag]),
        "surface_pair_with_range" => Some(&[Ref, Ref, Flag, Ref, Ref, Angle, Angle]),
        _ => None,
    }
}

pub(crate) fn pair_value_tail_layout(kind: &str) -> Option<&'static [FieldKind]> {
    use FieldKind::{Angle, Length, Orientation, Reference as Ref};
    match kind {
        "revolute_pair_value" | "gear_pair_value" | "screw_pair_value" => Some(&[Angle]),
        "prismatic_pair_value" | "rack_and_pinion_pair_value" => Some(&[Length]),
        "cylindrical_pair_value" => Some(&[Length, Angle]),
        "planar_pair_value" => Some(&[Angle, Length, Length]),
        "low_order_kinematic_pair_value" => Some(&[Length, Length, Length, Angle, Angle, Angle]),
        "universal_pair_value" => Some(&[Angle, Angle]),
        "point_on_planar_curve_pair_value" | "point_on_surface_pair_value" => {
            Some(&[Ref, Orientation])
        }
        "rolling_curve_pair_value" => Some(&[Ref]),
        "rolling_surface_pair_value" => Some(&[Ref, Angle]),
        "sliding_curve_pair_value" => Some(&[Ref, Ref]),
        "sliding_surface_pair_value" => Some(&[Ref, Ref, Angle]),
        "spherical_pair_value" => Some(&[Orientation]),
        "unconstrained_pair_value" => Some(&[Ref]),
        _ => None,
    }
}

fn parse_actuation(param: &Param) -> Option<KinematicActuation> {
    match param {
        Param::Enumeration(token) => match token.as_str() {
            "bidirectional" => Some(KinematicActuation::Bidirectional),
            "positive_only" => Some(KinematicActuation::PositiveOnly),
            "negative_only" => Some(KinematicActuation::NegativeOnly),
            "not_actuated" => Some(KinematicActuation::NotActuated),
            _ => None,
        },
        _ => None,
    }
}

fn parse_orientation(param: &Param, units: &FileUnits) -> Option<KinematicOrientation> {
    match param {
        Param::Reference(id) => Some(KinematicOrientation::RotationAboutDirection(*id)),
        Param::List(items) => {
            let mut angles = Vec::with_capacity(items.len());
            for item in items {
                angles.push(number_of(item)? * units.angle_to_rad);
            }
            Some(KinematicOrientation::YawPitchRoll(angles))
        }
        Param::Typed(_, inner) => parse_orientation(inner, units),
        _ => None,
    }
}

fn record_unexpected_token(param: &Param, tokens: &mut Vec<String>) {
    match param {
        Param::Enumeration(token) => tokens.push(token.to_ascii_uppercase()),
        Param::Str(value) if !value.trim().is_empty() => tokens.push(value.clone()),
        _ => {}
    }
}

fn parse_typed_fields(
    params: &[Param],
    start: usize,
    layout: &[FieldKind],
    units: &FileUnits,
    values: &mut Vec<f64>,
    items: &mut Vec<u64>,
    tokens: &mut Vec<String>,
) -> (Option<bool>, Option<KinematicOrientation>) {
    let mut orientation_flag = None;
    let mut orientation = None;
    for (offset, kind) in layout.iter().enumerate() {
        let Some(param) = params.get(start + offset) else {
            break;
        };
        if matches!(param, Param::Unset) {
            continue;
        }
        match kind {
            FieldKind::Length => match number_of(param) {
                Some(value) => values.push(value * units.length_to_mm),
                None => record_unexpected_token(param, tokens),
            },
            FieldKind::Angle => match number_of(param) {
                Some(value) => values.push(value * units.angle_to_rad),
                None => record_unexpected_token(param, tokens),
            },
            FieldKind::Number => match number_of(param) {
                Some(value) => values.push(value),
                None => record_unexpected_token(param, tokens),
            },
            FieldKind::Reference => {
                let before = items.len();
                collect_references(param, items);
                if items.len() == before {
                    record_unexpected_token(param, tokens);
                }
            }
            FieldKind::OrientationFlag => {
                orientation_flag = boolean_at(params, start + offset);
            }
            FieldKind::Orientation => {
                orientation = parse_orientation(param, units);
            }
        }
    }
    (orientation_flag, orientation)
}

fn parse_pair(entity: &Entity, units: &FileUnits) -> KinematicPairRecord {
    let params = &entity.params;
    let kind = entity.keyword.to_ascii_uppercase();
    let mut values = Vec::new();
    let mut items = Vec::new();
    let mut tokens = Vec::new();
    let mut actuation = [None; 6];
    let mut orientation = None;
    let (tx, ty, tz, rx, ry, rz, tail_start) = if kind == "ACTUATED_KINEMATIC_PAIR" {
        for (slot, index) in actuation.iter_mut().zip(6..12) {
            *slot = params.get(index).and_then(parse_actuation);
        }
        (None, None, None, None, None, None, 12)
    } else if pair_has_flags(params) {
        (
            boolean_at(params, 6),
            boolean_at(params, 7),
            boolean_at(params, 8),
            boolean_at(params, 9),
            boolean_at(params, 10),
            boolean_at(params, 11),
            12,
        )
    } else {
        (None, None, None, None, None, None, 6)
    };
    if let Some(layout) = pair_tail_layout(&entity.keyword)
        && params.len() == tail_start + layout.len()
    {
        let (flag, _) = parse_typed_fields(
            params,
            tail_start,
            layout,
            units,
            &mut values,
            &mut items,
            &mut tokens,
        );
        orientation = flag;
    } else {
        collect_tail(params, tail_start, &mut values, &mut items, &mut tokens);
    }
    KinematicPairRecord {
        entity_id: entity.id,
        kind,
        name: string_at(params, 0),
        transformation_name: string_at(params, 1),
        transformation_description: string_at(params, 2),
        transform_item1: reference_at(params, 3),
        transform_item2: reference_at(params, 4),
        joint: reference_at(params, 5),
        tx,
        ty,
        tz,
        rx,
        ry,
        rz,
        actuation,
        orientation,
        values,
        items,
        tokens,
    }
}

fn parse_pair_value(entity: &Entity, units: &FileUnits) -> KinematicPairValueRecord {
    let params = &entity.params;
    let kind = entity.keyword.to_ascii_uppercase();
    let mut values = Vec::new();
    let mut items = Vec::new();
    let mut tokens = Vec::new();
    let mut orientation = None;
    if let Some(layout) = pair_value_tail_layout(&entity.keyword)
        && params.len() == 2 + layout.len()
    {
        let (_, select) = parse_typed_fields(
            params,
            2,
            layout,
            units,
            &mut values,
            &mut items,
            &mut tokens,
        );
        orientation = select;
    } else {
        collect_tail(params, 2, &mut values, &mut items, &mut tokens);
    }
    KinematicPairValueRecord {
        entity_id: entity.id,
        kind,
        name: string_at(params, 0),
        applies_to_pair: reference_at(params, 1),
        orientation,
        values,
        items,
        tokens,
    }
}

const PAIR_GROUP_ORDER: &[&str] = &[
    "actuated_kinematic_pair",
    "high_order_kinematic_pair",
    "low_order_kinematic_pair_with_motion_coupling",
    "low_order_kinematic_pair",
    "revolute_pair",
    "prismatic_pair",
    "cylindrical_pair",
    "spherical_pair",
    "planar_pair",
    "universal_pair",
    "homokinetic_pair",
    "fully_constrained_pair",
    "unconstrained_pair",
    "spherical_pair_with_pin",
    "linear_flexible_and_pinion_pair",
    "linear_flexible_and_planar_curve_pair",
    "rack_and_pinion_pair",
    "rack_and_pinion_pair_with_range",
    "gear_pair",
    "gear_pair_with_range",
    "screw_pair",
    "screw_pair_with_range",
    "revolute_pair_with_range",
    "prismatic_pair_with_range",
    "cylindrical_pair_with_range",
    "planar_pair_with_range",
    "universal_pair_with_range",
    "spherical_pair_with_range",
    "spherical_pair_with_pin_and_range",
    "low_order_kinematic_pair_with_range",
    "point_on_planar_curve_pair",
    "point_on_planar_curve_pair_with_range",
    "point_on_surface_pair",
    "point_on_surface_pair_with_range",
    "planar_curve_pair",
    "planar_curve_pair_range",
    "rolling_curve_pair",
    "sliding_curve_pair",
    "surface_pair",
    "surface_pair_with_range",
    "rolling_surface_pair",
    "sliding_surface_pair",
];

fn group_params<'a>(groups: &'a [(String, Vec<Param>)], name: &str) -> Option<&'a [Param]> {
    groups
        .iter()
        .find(|(group, _)| group == name)
        .map(|(_, params)| params.as_slice())
}

fn extract_complex_entity(
    entity: &Entity,
    groups: &[(String, Vec<Param>)],
    units: &FileUnits,
    out: &mut KinematicsModel,
) {
    let pair_groups: Vec<&str> = groups
        .iter()
        .map(|(group, _)| group.as_str())
        .filter(|group| is_pair_keyword(group))
        .collect();
    if !pair_groups.is_empty() || group_params(groups, "kinematic_pair").is_some() {
        if let Some(record) = parse_complex_pair(entity.id, groups, units) {
            out.pairs.push(record);
        }
        return;
    }
    if groups
        .iter()
        .any(|(group, _)| group == "pair_value" || group.ends_with("_pair_value"))
    {
        if let Some(record) = parse_complex_pair_value(entity.id, groups, units) {
            out.pair_values.push(record);
        }
        return;
    }
    if groups.iter().any(|(group, _)| group == "oriented_joint") {
        let name =
            group_params(groups, "representation_item").and_then(|params| string_at(params, 0));
        let edge = group_params(groups, "edge");
        let oriented = group_params(groups, "oriented_edge");
        out.oriented_joints.push(OrientedJointRecord {
            entity_id: entity.id,
            name,
            edge_start: edge.and_then(|params| reference_at(params, 0)),
            edge_end: edge.and_then(|params| reference_at(params, 1)),
            edge_element: oriented.and_then(|params| reference_at(params, 0)),
            orientation: oriented.and_then(|params| boolean_at(params, 1)),
        });
        return;
    }
    if groups
        .iter()
        .any(|(group, _)| group == "rotation_about_direction")
    {
        let name =
            group_params(groups, "representation_item").and_then(|params| string_at(params, 0));
        let own = group_params(groups, "rotation_about_direction").unwrap_or(&[]);
        out.rotations.push(RotationAboutDirectionRecord {
            entity_id: entity.id,
            name,
            direction_of_axis: reference_at(own, 0),
            rotation_angle: number_at(own, 1).map(|value| value * units.angle_to_rad),
        });
    }
}

fn parse_complex_pair(
    entity_id: u64,
    groups: &[(String, Vec<Param>)],
    units: &FileUnits,
) -> Option<KinematicPairRecord> {
    let representation = group_params(groups, "representation_item");
    let transformation = group_params(groups, "item_defined_transformation");
    let pair = group_params(groups, "kinematic_pair");
    let low_order = group_params(groups, "low_order_kinematic_pair");
    let actuated = group_params(groups, "actuated_kinematic_pair");
    let mut kind_group = "";
    for group in PAIR_GROUP_ORDER {
        if group_params(groups, group).is_some() {
            kind_group = group;
        }
    }
    if kind_group.is_empty() {
        return None;
    }
    let mut values = Vec::new();
    let mut items = Vec::new();
    let mut tokens = Vec::new();
    let mut tail = Vec::new();
    for group in PAIR_GROUP_ORDER {
        if *group == "low_order_kinematic_pair" || *group == "actuated_kinematic_pair" {
            continue;
        }
        if let Some(params) = group_params(groups, group) {
            tail.extend(params.iter().cloned());
        }
    }
    if let Some(layout) = pair_tail_layout(kind_group)
        && tail.len() == layout.len()
    {
        let (flag, _) = parse_typed_fields(
            &tail,
            0,
            layout,
            units,
            &mut values,
            &mut items,
            &mut tokens,
        );
        let flags = low_order.map(|group| {
            (
                boolean_at(group, 0),
                boolean_at(group, 1),
                boolean_at(group, 2),
                boolean_at(group, 3),
                boolean_at(group, 4),
                boolean_at(group, 5),
            )
        });
        let (tx, ty, tz, rx, ry, rz) = flags.unwrap_or((None, None, None, None, None, None));
        Some(KinematicPairRecord {
            entity_id,
            kind: kind_group.to_ascii_uppercase(),
            name: representation.and_then(|params| string_at(params, 0)),
            transformation_name: transformation.and_then(|params| string_at(params, 0)),
            transformation_description: transformation.and_then(|params| string_at(params, 1)),
            transform_item1: transformation.and_then(|params| reference_at(params, 2)),
            transform_item2: transformation.and_then(|params| reference_at(params, 3)),
            joint: pair.and_then(|params| reference_at(params, 0)),
            tx,
            ty,
            tz,
            rx,
            ry,
            rz,
            actuation: if let Some(group) = actuated {
                let mut actuation = [None; 6];
                for (slot, index) in actuation.iter_mut().zip(0..6) {
                    *slot = group.get(index).and_then(parse_actuation);
                }
                actuation
            } else {
                [None; 6]
            },
            orientation: flag,
            values,
            items,
            tokens,
        })
    } else {
        collect_tail(&tail, 0, &mut values, &mut items, &mut tokens);
        let mut actuation = [None; 6];
        if let Some(group) = actuated {
            for (slot, index) in actuation.iter_mut().zip(0..6) {
                *slot = group.get(index).and_then(parse_actuation);
            }
        }
        let flags = low_order.map(|group| {
            (
                boolean_at(group, 0),
                boolean_at(group, 1),
                boolean_at(group, 2),
                boolean_at(group, 3),
                boolean_at(group, 4),
                boolean_at(group, 5),
            )
        });
        let (tx, ty, tz, rx, ry, rz) = flags.unwrap_or((None, None, None, None, None, None));
        Some(KinematicPairRecord {
            entity_id,
            kind: kind_group.to_ascii_uppercase(),
            name: representation.and_then(|params| string_at(params, 0)),
            transformation_name: transformation.and_then(|params| string_at(params, 0)),
            transformation_description: transformation.and_then(|params| string_at(params, 1)),
            transform_item1: transformation.and_then(|params| reference_at(params, 2)),
            transform_item2: transformation.and_then(|params| reference_at(params, 3)),
            joint: pair.and_then(|params| reference_at(params, 0)),
            tx,
            ty,
            tz,
            rx,
            ry,
            rz,
            actuation,
            orientation: None,
            values,
            items,
            tokens,
        })
    }
}

fn parse_complex_pair_value(
    entity_id: u64,
    groups: &[(String, Vec<Param>)],
    units: &FileUnits,
) -> Option<KinematicPairValueRecord> {
    let representation = group_params(groups, "representation_item");
    let pair_value = group_params(groups, "pair_value");
    let concrete = groups
        .iter()
        .rev()
        .find(|(group, _)| group != "pair_value" && group.ends_with("_pair_value"))
        .map(|(group, params)| (group.as_str(), params.as_slice()));
    let (kind_group, tail) = concrete?;
    let mut values = Vec::new();
    let mut items = Vec::new();
    let mut tokens = Vec::new();
    let mut orientation = None;
    if let Some(layout) = pair_value_tail_layout(kind_group)
        && tail.len() == layout.len()
    {
        let (_, select) =
            parse_typed_fields(tail, 0, layout, units, &mut values, &mut items, &mut tokens);
        orientation = select;
    } else {
        collect_tail(tail, 0, &mut values, &mut items, &mut tokens);
    }
    Some(KinematicPairValueRecord {
        entity_id,
        kind: kind_group.to_ascii_uppercase(),
        name: representation.and_then(|params| string_at(params, 0)),
        applies_to_pair: pair_value.and_then(|params| reference_at(params, 0)),
        orientation,
        values,
        items,
        tokens,
    })
}

fn extract_model(
    instances: &BTreeMap<u64, Entity>,
    complex_groups: &BTreeMap<u64, Vec<(String, Vec<Param>)>>,
    units: &FileUnits,
) -> KinematicsModel {
    let mut out = KinematicsModel::default();
    for entity in instances.values() {
        let id = entity.id;
        let params = &entity.params;
        let keyword = entity.keyword.as_str();
        if let Some(groups) = complex_groups.get(&id) {
            extract_complex_entity(entity, groups, units, &mut out);
            continue;
        }
        if simple_keyword(entity, "kinematic_link") {
            out.links.push(KinematicLinkRecord {
                entity_id: id,
                name: string_at(params, 0),
            });
        } else if simple_keyword(entity, "kinematic_joint") {
            out.joints.push(KinematicJointRecord {
                entity_id: id,
                name: string_at(params, 0),
                edge_start: reference_at(params, 1),
                edge_end: reference_at(params, 2),
            });
        } else if simple_keyword(entity, "oriented_joint") {
            out.oriented_joints.push(OrientedJointRecord {
                entity_id: id,
                name: string_at(params, 0),
                edge_start: reference_at(params, 1),
                edge_end: reference_at(params, 2),
                edge_element: reference_at(params, 3),
                orientation: boolean_at(params, 4),
            });
        } else if is_link_representation(entity) {
            out.link_representations
                .push(KinematicLinkRepresentationRecord {
                    entity_id: id,
                    kind: keyword.to_ascii_uppercase(),
                    name: string_at(params, 0),
                    items: references_at(params, 1),
                    context: reference_at(params, 2),
                    represented_link: reference_at(params, 3),
                });
        } else if simple_keyword(entity, "kinematic_link_representation_association") {
            out.link_associations.push(KinematicLinkAssociationRecord {
                entity_id: id,
                name: string_at(params, 0),
                description: string_at(params, 1),
                relating: reference_at(params, 2),
                related: reference_at(params, 3),
            });
        } else if simple_keyword(entity, "context_dependent_kinematic_link_representation") {
            out.context_dependent_links
                .push(ContextDependentKinematicLinkRecord {
                    entity_id: id,
                    representation_relation: reference_at(params, 0),
                    represented_product_relation: reference_at(params, 1),
                });
        } else if simple_keyword(entity, "mechanism_representation") {
            out.mechanism_representations
                .push(MechanismRepresentationRecord {
                    entity_id: id,
                    name: string_at(params, 0),
                    items: references_at(params, 1),
                    context: reference_at(params, 2),
                    represented_topology: reference_at(params, 3),
                });
        } else if simple_keyword(entity, "mechanism_state_representation") {
            out.mechanism_states
                .push(MechanismStateRepresentationRecord {
                    entity_id: id,
                    name: string_at(params, 0),
                    items: references_at(params, 1),
                    context: reference_at(params, 2),
                    represented_mechanism: reference_at(params, 3),
                });
        } else if simple_keyword(entity, "kinematic_topology_structure")
            || simple_keyword(entity, "kinematic_topology_directed_structure")
            || simple_keyword(entity, "kinematic_topology_network_structure")
        {
            let kind = if simple_keyword(entity, "kinematic_topology_directed_structure") {
                KinematicTopologyKind::Directed
            } else if simple_keyword(entity, "kinematic_topology_network_structure") {
                KinematicTopologyKind::Network
            } else {
                KinematicTopologyKind::Structure
            };
            let parent = if matches!(kind, KinematicTopologyKind::Structure) {
                None
            } else {
                reference_at(params, 3)
            };
            out.topology_structures
                .push(KinematicTopologyStructureRecord {
                    entity_id: id,
                    kind,
                    name: string_at(params, 0),
                    items: references_at(params, 1),
                    context: reference_at(params, 2),
                    parent,
                });
        } else if simple_keyword(entity, "product_definition_kinematics")
            || simple_keyword(entity, "product_definition_relationship_kinematics")
        {
            out.properties.push(KinematicPropertyRecord {
                entity_id: id,
                kind: keyword.to_ascii_uppercase(),
                name: string_at(params, 0),
                description: string_at(params, 1),
                definition: reference_at(params, 2),
            });
        } else if simple_keyword(entity, "kinematic_property_definition_representation") {
            out.property_representations
                .push(KinematicPropertyRepresentationRecord {
                    entity_id: id,
                    definition: reference_at(params, 0),
                    used_representation: reference_at(params, 1),
                });
        } else if simple_keyword(entity, "kinematic_property_mechanism_representation") {
            out.property_mechanisms
                .push(KinematicPropertyMechanismRecord {
                    entity_id: id,
                    definition: reference_at(params, 0),
                    used_representation: reference_at(params, 1),
                    base: reference_at(params, 2),
                });
        } else if simple_keyword(entity, "pair_representation_relationship") {
            out.pair_relationships
                .push(PairRepresentationRelationshipRecord {
                    entity_id: id,
                    name: string_at(params, 0),
                    relationship_name: string_at(params, 1),
                    description: string_at(params, 2),
                    relating: reference_at(params, 3),
                    related: reference_at(params, 4),
                    transformation: reference_at(params, 5),
                });
        } else if simple_keyword(entity, "rotation_about_direction") {
            out.rotations.push(RotationAboutDirectionRecord {
                entity_id: id,
                name: string_at(params, 0),
                direction_of_axis: reference_at(params, 1),
                rotation_angle: number_at(params, 2).map(|value| value * units.angle_to_rad),
            });
        } else if keyword.ends_with("_pair_value") || keyword == "pair_value" {
            out.pair_values.push(parse_pair_value(entity, units));
        } else if is_pair_keyword(keyword) {
            out.pairs.push(parse_pair(entity, units));
        }
    }
    out
}

/// Extracts kinematics records from the buffered instances using the file's
/// length and plane-angle units.
pub(crate) fn extract_kinematics(instances: &BTreeMap<u64, Entity>, file: &mut MappedFile) {
    let units = file.units;
    let kinematics = extract_model(instances, &file.complex_groups, &units);
    file.kinematics = kinematics;
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::geom::GeometryMapper;
    use crate::parser::Driver;

    fn parse_text(text: &str) -> MappedFile {
        let mut driver = Driver::new();
        let mut mapper = GeometryMapper::new();
        driver.feed(text.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        mapper.finalize().unwrap()
    }

    #[test]
    fn kinematics_core_and_pair_records_extract() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=KINEMATIC_LINK('link1');\n\
#11=KINEMATIC_LINK('link2');\n\
#12=KINEMATIC_JOINT('joint',#10,#11);\n\
#13=REVOLUTE_PAIR('rev','t','d',#1,#2,#12,.F.,.F.,.F.,.T.,.F.,.F.);\n\
#14=UNIVERSAL_PAIR('u','t','',#1,#2,#12,.F.,.F.,.F.,.T.,.T.,.F.,0.5);\n\
#15=POINT_ON_SURFACE_PAIR('ps','t','',#1,#2,#12,#1);\n\
#16=REVOLUTE_PAIR_VALUE('rv',#13,0.25);\n\
#17=LOW_ORDER_KINEMATIC_PAIR_VALUE('low',#13,1.,2.,3.,0.1,0.2,0.3);\n\
#20=RIGID_LINK_REPRESENTATION('rep',(#10),#3,#10);\n\
#21=KINEMATIC_LINK_REPRESENTATION_ASSOCIATION('assoc','',#20,#20);\n\
#22=CONTEXT_DEPENDENT_KINEMATIC_LINK_REPRESENTATION(#21,#21);\n\
#23=MECHANISM_REPRESENTATION('mech',(#13,#14),#3,#24);\n\
#24=KINEMATIC_TOPOLOGY_STRUCTURE('top',(#10,#11,#12),#3);\n\
#25=KINEMATIC_TOPOLOGY_DIRECTED_STRUCTURE('dir',(#10,#11,#12),#3,#24);\n\
#26=KINEMATIC_TOPOLOGY_NETWORK_STRUCTURE('net',(#10,#11,#12),#3,#24);\n\
#27=MECHANISM_STATE_REPRESENTATION('state',(#13,#14),#3,#23);\n\
#28=PRODUCT_DEFINITION_KINEMATICS('pd','desc',#20);\n\
#29=KINEMATIC_PROPERTY_DEFINITION_REPRESENTATION(#28,#23);\n\
#30=KINEMATIC_PROPERTY_MECHANISM_REPRESENTATION(#28,#23,#20);\n\
#31=PAIR_REPRESENTATION_RELATIONSHIP('pair rel','rname','desc',#20,#23,#1);\n\
#32=ROTATION_ABOUT_DIRECTION('rot',#2,0.5);\n\
#18=ACTUATED_KINEMATIC_PAIR('act','t','',#1,#2,#12,.BIDIRECTIONAL.,.POSITIVE_ONLY.,.NOT_ACTUATED.,.NEGATIVE_ONLY.,$,$);\n\
#19=ORIENTED_JOINT('oj',#10,#11,#12,.T.);\n\
#33=REVOLUTE_PAIR_WITH_RANGE('rr','t','',#1,#2,#12,.F.,.F.,.F.,.T.,.F.,.F.,-1.57,1.57);\n\
#34=GEAR_PAIR('gp','t','',#1,#2,#12,10.,20.,0.5,0.3,2.);\n\
#35=POINT_ON_PLANAR_CURVE_PAIR('pc','t','',#1,#2,#12,#1,.T.);\n\
#36=POINT_ON_SURFACE_PAIR_VALUE('psv',#15,#1,(0.1,0.2,0.3));\n\
#37=SPHERICAL_PAIR_VALUE('spv',#13,#32);\n\
#38=SLIDING_CURVE_PAIR_VALUE('scv',#13,#1,#2);\n\
#39=UNIVERSAL_PAIR_VALUE('uv',#14,0.1,0.2);\n\
#40=SLIDING_CURVE_PAIR('scp','t','',#1,#2,#12,#1,#2,.F.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let kinematics = file.kinematics();

        assert_eq!(kinematics.links.len(), 2);
        assert_eq!(kinematics.links[0].name.as_deref(), Some("link1"));
        assert_eq!(kinematics.joints.len(), 1);
        let joint = &kinematics.joints[0];
        assert_eq!(joint.entity_id, 12);
        assert_eq!(joint.name.as_deref(), Some("joint"));
        assert_eq!(joint.edge_start, Some(10));
        assert_eq!(joint.edge_end, Some(11));

        assert_eq!(kinematics.oriented_joints.len(), 1);
        let oriented_joint = &kinematics.oriented_joints[0];
        assert_eq!(oriented_joint.entity_id, 19);
        assert_eq!(oriented_joint.name.as_deref(), Some("oj"));
        assert_eq!(oriented_joint.edge_start, Some(10));
        assert_eq!(oriented_joint.edge_end, Some(11));
        assert_eq!(oriented_joint.edge_element, Some(12));
        assert_eq!(oriented_joint.orientation, Some(true));
        let oriented_edge = file
            .oriented_edges
            .iter()
            .find(|edge| edge.id == 19)
            .unwrap();
        assert_eq!(oriented_edge.element, 12);
        assert!(oriented_edge.orientation);

        assert_eq!(kinematics.pairs.len(), 8);
        let pair = |kind: &str| {
            kinematics
                .pairs
                .iter()
                .find(|pair| pair.kind == kind)
                .unwrap()
        };
        let revolute = pair("REVOLUTE_PAIR");
        assert_eq!(revolute.name.as_deref(), Some("rev"));
        assert_eq!(revolute.transformation_name.as_deref(), Some("t"));
        assert_eq!(revolute.transformation_description.as_deref(), Some("d"));
        assert_eq!(revolute.transform_item1, Some(1));
        assert_eq!(revolute.transform_item2, Some(2));
        assert_eq!(revolute.joint, Some(12));
        assert_eq!(revolute.tx, Some(false));
        assert_eq!(revolute.rx, Some(true));
        assert_eq!(revolute.orientation, None);
        assert!(revolute.values.is_empty());
        let universal = pair("UNIVERSAL_PAIR");
        assert!(universal.transformation_description.is_none());
        assert_eq!(universal.ry, Some(true));
        assert_eq!(universal.values, vec![0.5]);
        let point_on_surface = pair("POINT_ON_SURFACE_PAIR");
        assert!(point_on_surface.tx.is_none());
        assert_eq!(point_on_surface.items, vec![1]);
        let actuated = pair("ACTUATED_KINEMATIC_PAIR");
        assert_eq!(actuated.tx, None);
        assert_eq!(
            actuated.actuation,
            [
                Some(KinematicActuation::Bidirectional),
                Some(KinematicActuation::PositiveOnly),
                Some(KinematicActuation::NotActuated),
                Some(KinematicActuation::NegativeOnly),
                None,
                None
            ]
        );
        let revolute_range = pair("REVOLUTE_PAIR_WITH_RANGE");
        assert_eq!(revolute_range.rx, Some(true));
        assert_eq!(revolute_range.values, vec![-1.57, 1.57]);
        let gear = pair("GEAR_PAIR");
        assert_eq!(gear.values, vec![10.0, 20.0, 0.5, 0.3, 2.0]);
        assert_eq!(gear.orientation, None);
        let point_curve = pair("POINT_ON_PLANAR_CURVE_PAIR");
        assert_eq!(point_curve.items, vec![1]);
        assert_eq!(point_curve.orientation, Some(true));
        let sliding_curve = pair("SLIDING_CURVE_PAIR");
        assert_eq!(sliding_curve.items, vec![1, 2]);
        assert_eq!(sliding_curve.orientation, Some(false));

        assert_eq!(kinematics.pair_values.len(), 6);
        let value = |kind: &str| {
            kinematics
                .pair_values
                .iter()
                .find(|value| value.kind == kind)
                .unwrap()
        };
        let revolution_value = value("REVOLUTE_PAIR_VALUE");
        assert_eq!(revolution_value.name.as_deref(), Some("rv"));
        assert_eq!(revolution_value.applies_to_pair, Some(13));
        assert_eq!(revolution_value.values, vec![0.25]);
        assert_eq!(revolution_value.orientation, None);
        let low_value = value("LOW_ORDER_KINEMATIC_PAIR_VALUE");
        assert_eq!(low_value.values, vec![1.0, 2.0, 3.0, 0.1, 0.2, 0.3]);
        let surface_value = value("POINT_ON_SURFACE_PAIR_VALUE");
        assert_eq!(surface_value.items, vec![1]);
        assert_eq!(
            surface_value.orientation,
            Some(KinematicOrientation::YawPitchRoll(vec![0.1, 0.2, 0.3]))
        );
        let spherical_value = value("SPHERICAL_PAIR_VALUE");
        assert_eq!(
            spherical_value.orientation,
            Some(KinematicOrientation::RotationAboutDirection(32))
        );
        let sliding_value = value("SLIDING_CURVE_PAIR_VALUE");
        assert_eq!(sliding_value.items, vec![1, 2]);
        assert_eq!(sliding_value.orientation, None);
        let universal_value = value("UNIVERSAL_PAIR_VALUE");
        assert_eq!(universal_value.values, vec![0.1, 0.2]);

        assert_eq!(kinematics.link_representations.len(), 1);
        let representation = &kinematics.link_representations[0];
        assert_eq!(representation.kind, "RIGID_LINK_REPRESENTATION");
        assert_eq!(representation.name.as_deref(), Some("rep"));
        assert_eq!(representation.items, vec![10]);
        assert_eq!(representation.context, Some(3));
        assert_eq!(representation.represented_link, Some(10));
        assert_eq!(kinematics.link_associations.len(), 1);
        assert_eq!(kinematics.link_associations[0].relating, Some(20));
        assert_eq!(kinematics.context_dependent_links.len(), 1);
        assert_eq!(
            kinematics.context_dependent_links[0].representation_relation,
            Some(21)
        );

        assert_eq!(kinematics.mechanism_representations.len(), 1);
        assert_eq!(
            kinematics.mechanism_representations[0].represented_topology,
            Some(24)
        );
        assert_eq!(
            kinematics.mechanism_states[0].represented_mechanism,
            Some(23)
        );
        assert_eq!(kinematics.topology_structures.len(), 3);
        assert_eq!(
            kinematics.topology_structures[0].kind,
            KinematicTopologyKind::Structure
        );
        assert!(kinematics.topology_structures[0].parent.is_none());
        assert_eq!(
            kinematics.topology_structures[1].kind,
            KinematicTopologyKind::Directed
        );
        assert_eq!(kinematics.topology_structures[1].parent, Some(24));
        assert_eq!(
            kinematics.topology_structures[2].kind,
            KinematicTopologyKind::Network
        );

        assert_eq!(kinematics.properties.len(), 1);
        let property = &kinematics.properties[0];
        assert_eq!(property.kind, "PRODUCT_DEFINITION_KINEMATICS");
        assert_eq!(property.name.as_deref(), Some("pd"));
        assert_eq!(property.description.as_deref(), Some("desc"));
        assert_eq!(property.definition, Some(20));
        assert_eq!(kinematics.property_representations[0].definition, Some(28));
        assert_eq!(
            kinematics.property_representations[0].used_representation,
            Some(23)
        );
        assert_eq!(kinematics.property_mechanisms[0].base, Some(20));
        assert_eq!(kinematics.pair_relationships.len(), 1);
        let pair_relationship = &kinematics.pair_relationships[0];
        assert_eq!(
            pair_relationship.relationship_name.as_deref(),
            Some("rname")
        );
        assert_eq!(pair_relationship.relating, Some(20));
        assert_eq!(pair_relationship.related, Some(23));
        assert_eq!(pair_relationship.transformation, Some(1));

        assert_eq!(kinematics.rotations.len(), 1);
        let rotation = &kinematics.rotations[0];
        assert_eq!(rotation.name.as_deref(), Some("rot"));
        assert_eq!(rotation.direction_of_axis, Some(2));
        assert_eq!(rotation.rotation_angle, Some(0.5));
    }

    #[test]
    fn kinematics_convert_lengths_angles_and_orientations() {
        let mut instances = BTreeMap::new();
        let string = |value: &str| Param::Str(value.into());
        instances.insert(
            1,
            Entity {
                id: 1,
                keyword: "revolute_pair_value".into(),
                params: vec![string("rv"), Param::Reference(2), Param::Real(90.0)],
            },
        );
        instances.insert(
            2,
            Entity {
                id: 2,
                keyword: "low_order_kinematic_pair_value".into(),
                params: vec![
                    string("lv"),
                    Param::Reference(2),
                    Param::Real(1.0),
                    Param::Real(2.0),
                    Param::Real(3.0),
                    Param::Real(30.0),
                    Param::Real(90.0),
                    Param::Real(180.0),
                ],
            },
        );
        instances.insert(
            3,
            Entity {
                id: 3,
                keyword: "gear_pair".into(),
                params: vec![
                    string("g"),
                    string("t"),
                    Param::Unset,
                    Param::Reference(4),
                    Param::Reference(4),
                    Param::Reference(4),
                    Param::Real(1.0),
                    Param::Real(2.0),
                    Param::Real(0.5),
                    Param::Real(30.0),
                    Param::Real(4.0),
                ],
            },
        );
        let mut range_params = vec![
            string("rr"),
            string("t"),
            string(""),
            Param::Reference(5),
            Param::Reference(5),
            Param::Reference(5),
        ];
        for token in ["f", "f", "f", "t", "f", "f"] {
            range_params.push(Param::Enumeration(token.into()));
        }
        range_params.push(Param::Real(-90.0));
        range_params.push(Param::Real(90.0));
        instances.insert(
            4,
            Entity {
                id: 4,
                keyword: "revolute_pair_with_range".into(),
                params: range_params,
            },
        );
        instances.insert(
            5,
            Entity {
                id: 5,
                keyword: "point_on_surface_pair_value".into(),
                params: vec![
                    string("psv"),
                    Param::Reference(3),
                    Param::Reference(6),
                    Param::List(vec![
                        Param::Real(0.0),
                        Param::Real(90.0),
                        Param::Real(180.0),
                    ]),
                ],
            },
        );
        instances.insert(
            6,
            Entity {
                id: 6,
                keyword: "rotation_about_direction".into(),
                params: vec![string("rot"), Param::Reference(7), Param::Real(180.0)],
            },
        );
        let units = FileUnits {
            length_to_mm: 25.4,
            angle_to_rad: std::f64::consts::PI / 180.0,
        };
        let model = extract_model(&instances, &BTreeMap::new(), &units);
        let close = |actual: f64, expected: f64| {
            assert!(
                (actual - expected).abs() < 1e-12,
                "{actual} differs from {expected}"
            );
        };
        let values = &model
            .pair_values
            .iter()
            .find(|value| value.kind == "REVOLUTE_PAIR_VALUE")
            .unwrap()
            .values;
        close(values[0], std::f64::consts::FRAC_PI_2);
        let low = &model
            .pair_values
            .iter()
            .find(|value| value.kind == "LOW_ORDER_KINEMATIC_PAIR_VALUE")
            .unwrap()
            .values;
        close(low[0], 25.4);
        close(low[1], 50.8);
        close(low[2], 76.2);
        close(low[3], std::f64::consts::FRAC_PI_6);
        close(low[4], std::f64::consts::FRAC_PI_2);
        close(low[5], std::f64::consts::PI);
        let gear = &model
            .pairs
            .iter()
            .find(|pair| pair.kind == "GEAR_PAIR")
            .unwrap()
            .values;
        close(gear[0], 25.4);
        close(gear[1], 50.8);
        close(gear[2], 0.5 * std::f64::consts::PI / 180.0);
        close(gear[3], std::f64::consts::FRAC_PI_6);
        close(gear[4], 4.0);
        let range = &model
            .pairs
            .iter()
            .find(|pair| pair.kind == "REVOLUTE_PAIR_WITH_RANGE")
            .unwrap()
            .values;
        close(range[0], -std::f64::consts::FRAC_PI_2);
        close(range[1], std::f64::consts::FRAC_PI_2);
        let orientation = model
            .pair_values
            .iter()
            .find(|value| value.kind == "POINT_ON_SURFACE_PAIR_VALUE")
            .unwrap()
            .orientation
            .clone()
            .unwrap();
        let KinematicOrientation::YawPitchRoll(angles) = orientation else {
            panic!("expected yaw/pitch/roll orientation");
        };
        close(angles[0], 0.0);
        close(angles[1], std::f64::consts::FRAC_PI_2);
        close(angles[2], std::f64::consts::PI);
        close(
            model.rotations[0].rotation_angle.unwrap(),
            std::f64::consts::PI,
        );
    }

    #[test]
    fn kinematics_complex_instances_and_surface_pair_decode() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#10=KINEMATIC_LINK('link1');\n\
#11=KINEMATIC_LINK('link2');\n\
#12=KINEMATIC_JOINT('joint',#10,#11);\n\
#20=(ACTUATED_KINEMATIC_PAIR(.BIDIRECTIONAL.,.POSITIVE_ONLY.,.NOT_ACTUATED.,$,$,$)\n\
 GEOMETRIC_REPRESENTATION_ITEM()\n\
 ITEM_DEFINED_TRANSFORMATION('tc','dc',#1,#2)\n\
 KINEMATIC_PAIR(#12)\n\
 LOW_ORDER_KINEMATIC_PAIR(.F.,.F.,.F.,.T.,.F.,.F.)\n\
 REPRESENTATION_ITEM('cx')\n\
 REVOLUTE_PAIR());\n\
#21=(GEOMETRIC_REPRESENTATION_ITEM()\n\
 ITEM_DEFINED_TRANSFORMATION('t','',#1,#2)\n\
 KINEMATIC_PAIR(#12)\n\
 LOW_ORDER_KINEMATIC_PAIR(.F.,.F.,.F.,.F.,.F.,.T.)\n\
 REVOLUTE_PAIR()\n\
 REVOLUTE_PAIR_WITH_RANGE(-1.,1.)\n\
 REPRESENTATION_ITEM('cr'));\n\
#22=(PAIR_VALUE(#21) REPRESENTATION_ITEM('crv') REVOLUTE_PAIR_VALUE(0.5));\n\
#23=(EDGE(#10,#11) ORIENTED_EDGE(#12,.T.) ORIENTED_JOINT() REPRESENTATION_ITEM('oc'));\n\
#24=(GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM('cro') ROTATION_ABOUT_DIRECTION(#2,1.5));\n\
#25=SURFACE_PAIR('sp','t','',#1,#2,#12,#1,#2,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let model = file.kinematics();
        let complex = model
            .pairs
            .iter()
            .find(|pair| pair.name.as_deref() == Some("cx"))
            .unwrap();
        assert_eq!(complex.kind, "REVOLUTE_PAIR");
        assert_eq!(complex.transformation_name.as_deref(), Some("tc"));
        assert_eq!(complex.transformation_description.as_deref(), Some("dc"));
        assert_eq!(complex.transform_item1, Some(1));
        assert_eq!(complex.transform_item2, Some(2));
        assert_eq!(complex.joint, Some(12));
        assert_eq!(complex.rx, Some(true));
        assert_eq!(
            complex.actuation[0],
            Some(KinematicActuation::Bidirectional)
        );
        assert_eq!(complex.actuation[1], Some(KinematicActuation::PositiveOnly));
        assert_eq!(complex.actuation[2], Some(KinematicActuation::NotActuated));
        assert_eq!(complex.actuation[3], None);
        let range = model
            .pairs
            .iter()
            .find(|pair| pair.name.as_deref() == Some("cr"))
            .unwrap();
        assert_eq!(range.kind, "REVOLUTE_PAIR_WITH_RANGE");
        assert_eq!(range.rz, Some(true));
        assert_eq!(range.values, vec![-1.0, 1.0]);
        assert_eq!(range.range_limits()[0].lower, -1.0);
        assert_eq!(range.range_limits()[0].upper, 1.0);
        let value = model
            .pair_values
            .iter()
            .find(|value| value.name.as_deref() == Some("crv"))
            .unwrap();
        assert_eq!(value.kind, "REVOLUTE_PAIR_VALUE");
        assert_eq!(value.applies_to_pair, Some(21));
        assert_eq!(value.values, vec![0.5]);
        let oriented = model
            .oriented_joints
            .iter()
            .find(|joint| joint.name.as_deref() == Some("oc"))
            .unwrap();
        assert_eq!(oriented.edge_start, Some(10));
        assert_eq!(oriented.edge_end, Some(11));
        assert_eq!(oriented.edge_element, Some(12));
        assert_eq!(oriented.orientation, Some(true));
        let rotation = model
            .rotations
            .iter()
            .find(|rotation| rotation.name.as_deref() == Some("cro"))
            .unwrap();
        assert_eq!(rotation.direction_of_axis, Some(2));
        assert_eq!(rotation.rotation_angle, Some(1.5));
        let surface = model
            .pairs
            .iter()
            .find(|pair| pair.kind == "SURFACE_PAIR")
            .unwrap();
        assert_eq!(surface.items, vec![1, 2]);
        assert_eq!(surface.orientation, Some(true));
    }

    fn test_link(id: u64) -> KinematicLinkRecord {
        KinematicLinkRecord {
            entity_id: id,
            name: None,
        }
    }

    fn test_joint(id: u64, start: u64, end: u64) -> KinematicJointRecord {
        KinematicJointRecord {
            entity_id: id,
            name: None,
            edge_start: Some(start),
            edge_end: Some(end),
        }
    }

    fn test_low_pair(
        id: u64,
        joint: u64,
        kind: &str,
        flags: [Option<bool>; 6],
    ) -> KinematicPairRecord {
        KinematicPairRecord {
            entity_id: id,
            kind: kind.into(),
            name: None,
            transformation_name: None,
            transformation_description: None,
            transform_item1: Some(1),
            transform_item2: Some(2),
            joint: Some(joint),
            tx: flags[0],
            ty: flags[1],
            tz: flags[2],
            rx: flags[3],
            ry: flags[4],
            rz: flags[5],
            actuation: [None; 6],
            orientation: None,
            values: Vec::new(),
            items: Vec::new(),
            tokens: Vec::new(),
        }
    }

    #[test]
    fn kinematics_validate_and_analyze() {
        let mut model = KinematicsModel {
            links: vec![test_link(10), test_link(11)],
            joints: vec![test_joint(12, 10, 11)],
            pairs: vec![test_low_pair(
                13,
                12,
                "REVOLUTE_PAIR",
                [
                    Some(false),
                    Some(false),
                    Some(false),
                    Some(false),
                    Some(false),
                    Some(true),
                ],
            )],
            ..KinematicsModel::default()
        };
        assert!(model.validate().is_empty());
        let analysis = model.analyze();
        assert_eq!(analysis.components.len(), 1);
        assert_eq!(analysis.components[0].links, vec![10, 11]);
        assert_eq!(analysis.components[0].joints, vec![12]);
        assert_eq!(analysis.components[0].pairs, vec![13]);
        assert_eq!(analysis.components[0].cycles, 0);
        assert_eq!(analysis.components[0].total_dof, Some(1));
        assert_eq!(
            analysis.components[0].mobility,
            Some(KinematicMobility::SingleDof)
        );
        assert_eq!(analysis.pair_dofs, vec![(13, 1)]);

        let chain = KinematicsModel {
            links: vec![test_link(1), test_link(2), test_link(3)],
            joints: vec![test_joint(10, 1, 2), test_joint(11, 2, 3)],
            pairs: vec![
                test_low_pair(
                    20,
                    10,
                    "REVOLUTE_PAIR",
                    [
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(true),
                    ],
                ),
                test_low_pair(
                    21,
                    11,
                    "PRISMATIC_PAIR",
                    [
                        Some(false),
                        Some(false),
                        Some(true),
                        Some(false),
                        Some(false),
                        Some(false),
                    ],
                ),
            ],
            ..KinematicsModel::default()
        };
        let chain_analysis = chain.analyze();
        assert_eq!(chain_analysis.components[0].total_dof, Some(2));
        assert_eq!(
            chain_analysis.components[0].mobility,
            Some(KinematicMobility::MultiDof)
        );

        let loop_model = KinematicsModel {
            links: vec![test_link(1), test_link(2), test_link(3), test_link(4)],
            joints: vec![
                test_joint(10, 1, 2),
                test_joint(11, 2, 3),
                test_joint(12, 3, 4),
                test_joint(13, 4, 1),
            ],
            pairs: vec![
                test_low_pair(
                    20,
                    10,
                    "REVOLUTE_PAIR",
                    [
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(true),
                    ],
                ),
                test_low_pair(
                    21,
                    11,
                    "REVOLUTE_PAIR",
                    [
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(true),
                    ],
                ),
                test_low_pair(
                    22,
                    12,
                    "REVOLUTE_PAIR",
                    [
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(true),
                    ],
                ),
                test_low_pair(
                    23,
                    13,
                    "REVOLUTE_PAIR",
                    [
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(false),
                        Some(true),
                    ],
                ),
            ],
            ..KinematicsModel::default()
        };
        let loop_analysis = loop_model.analyze();
        assert_eq!(loop_analysis.components[0].cycles, 1);
        assert_eq!(loop_analysis.components[0].total_dof, Some(-2));
        assert_eq!(
            loop_analysis.components[0].mobility,
            Some(KinematicMobility::OverConstrained)
        );

        model.pairs[0].joint = Some(999);
        model.joints[0].edge_end = Some(998);
        model.pairs.push(test_low_pair(
            30,
            12,
            "REVOLUTE_PAIR_WITH_RANGE",
            [
                Some(false),
                Some(false),
                Some(false),
                Some(false),
                Some(false),
                Some(true),
            ],
        ));
        let last = model.pairs.last_mut().unwrap();
        last.values = vec![2.0, -2.0];
        model.rotations.push(RotationAboutDirectionRecord {
            entity_id: 40,
            name: None,
            direction_of_axis: Some(2),
            rotation_angle: Some(0.5),
        });
        model.pair_values.push(KinematicPairValueRecord {
            entity_id: 41,
            kind: "REVOLUTE_PAIR_VALUE".into(),
            name: None,
            applies_to_pair: Some(999),
            orientation: Some(KinematicOrientation::RotationAboutDirection(77)),
            values: vec![0.1],
            items: Vec::new(),
            tokens: Vec::new(),
        });
        let issues = model.validate();
        assert!(issues.iter().any(|issue| {
            issue.entity_id == 13 && issue.kind == KinematicsIssueKind::WrongReferenceKind
        }));
        assert!(issues.iter().any(|issue| {
            issue.entity_id == 12 && issue.kind == KinematicsIssueKind::MissingReference
        }));
        assert!(issues.iter().any(|issue| {
            issue.entity_id == 30 && issue.kind == KinematicsIssueKind::InvalidValue
        }));
        assert!(issues.iter().any(|issue| {
            issue.entity_id == 41 && issue.kind == KinematicsIssueKind::WrongReferenceKind
        }));
        assert!(issues.iter().any(|issue| {
            issue.entity_id == 41 && issue.kind == KinematicsIssueKind::MissingReference
        }));
    }

    #[test]
    fn kinematics_resolves_select_geometry_and_pair_pose() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(1.,2.,3.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#20=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#10=KINEMATIC_LINK('link1');\n\
#11=KINEMATIC_LINK('link2');\n\
#12=KINEMATIC_JOINT('joint',#10,#11);\n\
#13=REVOLUTE_PAIR('rev','t','',#20,#20,#12,.F.,.F.,.F.,.F.,.F.,.T.);\n\
#16=REVOLUTE_PAIR_VALUE('rv',#13,1.5707963267948966);\n\
#32=ROTATION_ABOUT_DIRECTION('rot',#2,1.5707963267948966);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let placement = file.resolve_rigid_placement(20).unwrap();
        assert_eq!(placement.translation, Vector3::new(1.0, 2.0, 3.0));
        let mapped = placement.apply_point(nalgebra::Point3::new(1.0, 0.0, 0.0));
        assert!((mapped.x - 2.0).abs() < 1e-9);
        assert!((mapped.y - 2.0).abs() < 1e-9);

        let rotation = file
            .resolve_rotation_about_direction(&file.kinematics().rotations[0])
            .unwrap();
        let x = rotation.apply_vector(Vector3::x());
        assert!(x.x.abs() < 1e-9 && (x.y - 1.0).abs() < 1e-9);
        let ypr = file
            .resolve_kinematic_orientation(&KinematicOrientation::YawPitchRoll(vec![
                std::f64::consts::FRAC_PI_2,
                0.0,
                0.0,
            ]))
            .unwrap();
        let x = ypr.apply_vector(Vector3::x());
        assert!(x.x.abs() < 1e-9 && (x.y - 1.0).abs() < 1e-9);
        let ref_orientation = file
            .resolve_kinematic_orientation(&KinematicOrientation::RotationAboutDirection(32))
            .unwrap();
        let x = ref_orientation.apply_vector(Vector3::x());
        assert!(x.x.abs() < 1e-9 && (x.y - 1.0).abs() < 1e-9);

        let value = &file.kinematics().pair_values[0];
        let pose = file.evaluate_kinematic_pair_value(value).unwrap();
        let point = pose.apply_point(nalgebra::Point3::new(1.0, 0.0, 0.0));
        assert!((point.x - 1.0).abs() < 1e-9, "{point:?}");
        assert!((point.y - 3.0).abs() < 1e-9, "{point:?}");
        assert!((point.z - 3.0).abs() < 1e-9, "{point:?}");
    }
}
