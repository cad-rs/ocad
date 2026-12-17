//! Kinematics schema records: kinematic links, joints, pairs and pair
//! values, link and mechanism representations, topology structures and
//! kinematic property representations.

use std::collections::BTreeMap;

use crate::geom::MappedFile;
use crate::parser::{Entity, Param};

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
    /// Subtype numeric attributes in written order.
    pub values: Vec<f64>,
    /// Subtype reference attributes in written order.
    pub items: Vec<u64>,
    /// Subtype enumeration/string attributes in written order.
    pub tokens: Vec<String>,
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
    /// Numeric attributes in written order.
    pub values: Vec<f64>,
    /// Reference attributes in written order.
    pub items: Vec<u64>,
    /// Enumeration/string attributes in written order.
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
    /// Rotation angle in file units.
    pub rotation_angle: Option<f64>,
}

/// All kinematics records extracted from one file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct KinematicsModel {
    /// Links in entity-id order.
    pub links: Vec<KinematicLinkRecord>,
    /// Joints in entity-id order.
    pub joints: Vec<KinematicJointRecord>,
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

fn parse_pair(entity: &Entity) -> KinematicPairRecord {
    let params = &entity.params;
    let (tx, ty, tz, rx, ry, rz, tail_start) = if pair_has_flags(params) {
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
    let mut values = Vec::new();
    let mut items = Vec::new();
    let mut tokens = Vec::new();
    collect_tail(params, tail_start, &mut values, &mut items, &mut tokens);
    KinematicPairRecord {
        entity_id: entity.id,
        kind: entity.keyword.to_ascii_uppercase(),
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
        values,
        items,
        tokens,
    }
}

fn parse_pair_value(entity: &Entity) -> KinematicPairValueRecord {
    let params = &entity.params;
    let mut values = Vec::new();
    let mut items = Vec::new();
    let mut tokens = Vec::new();
    collect_tail(params, 2, &mut values, &mut items, &mut tokens);
    KinematicPairValueRecord {
        entity_id: entity.id,
        kind: entity.keyword.to_ascii_uppercase(),
        name: string_at(params, 0),
        applies_to_pair: reference_at(params, 1),
        values,
        items,
        tokens,
    }
}

fn extract_model(instances: &BTreeMap<u64, Entity>) -> KinematicsModel {
    let mut out = KinematicsModel::default();
    for entity in instances.values() {
        let id = entity.id;
        let params = &entity.params;
        let keyword = entity.keyword.as_str();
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
                rotation_angle: number_at(params, 2),
            });
        } else if keyword.ends_with("_pair_value") || keyword == "pair_value" {
            out.pair_values.push(parse_pair_value(entity));
        } else if is_pair_keyword(keyword) {
            out.pairs.push(parse_pair(entity));
        }
    }
    out
}

/// Extracts kinematics records from the buffered instances.
pub(crate) fn extract_kinematics(instances: &BTreeMap<u64, Entity>, file: &mut MappedFile) {
    let kinematics = extract_model(instances);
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

        assert_eq!(kinematics.pairs.len(), 3);
        let revolute = &kinematics.pairs[0];
        assert_eq!(revolute.kind, "REVOLUTE_PAIR");
        assert_eq!(revolute.name.as_deref(), Some("rev"));
        assert_eq!(revolute.transformation_name.as_deref(), Some("t"));
        assert_eq!(revolute.transformation_description.as_deref(), Some("d"));
        assert_eq!(revolute.transform_item1, Some(1));
        assert_eq!(revolute.transform_item2, Some(2));
        assert_eq!(revolute.joint, Some(12));
        assert_eq!(revolute.tx, Some(false));
        assert_eq!(revolute.rx, Some(true));
        assert!(revolute.values.is_empty());
        let universal = &kinematics.pairs[1];
        assert_eq!(universal.kind, "UNIVERSAL_PAIR");
        assert!(universal.transformation_description.is_none());
        assert_eq!(universal.ry, Some(true));
        assert_eq!(universal.values, vec![0.5]);
        let point_on_surface = &kinematics.pairs[2];
        assert_eq!(point_on_surface.kind, "POINT_ON_SURFACE_PAIR");
        assert!(point_on_surface.tx.is_none());
        assert_eq!(point_on_surface.items, vec![1]);

        assert_eq!(kinematics.pair_values.len(), 2);
        let revolution_value = &kinematics.pair_values[0];
        assert_eq!(revolution_value.kind, "REVOLUTE_PAIR_VALUE");
        assert_eq!(revolution_value.name.as_deref(), Some("rv"));
        assert_eq!(revolution_value.applies_to_pair, Some(13));
        assert_eq!(revolution_value.values, vec![0.25]);
        let low_value = &kinematics.pair_values[1];
        assert_eq!(low_value.kind, "LOW_ORDER_KINEMATIC_PAIR_VALUE");
        assert_eq!(low_value.values, vec![1.0, 2.0, 3.0, 0.1, 0.2, 0.3]);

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
}
