//! ISO 10303-21 writer for kinematics models.
//!
//! The writer keeps every kinematic entity id from the model, so references
//! between kinematic records stay stable across a write/read round-trip.
//! References to entities outside the model are emitted as minimal
//! placeholders of the schema role (an origin placement, a unit direction, a
//! plane/line/point, or a representation context with SI units) unless the
//! caller supplies their entity text through
//! [`write_kinematics_step_with_external`].

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use crate::kinematics::{
    KinematicActuation, KinematicLinkRepresentationRecord, KinematicOrientation,
    KinematicPairRecord, KinematicPairValueRecord, KinematicsModel, RotationAboutDirectionRecord,
    pair_uses_low_order_flags,
};
use crate::write::{
    StepWriteOptions, WriteError, WriterUnits, add_writer_units, escape_text, real,
    validate_write_options, write_file_footer, write_file_header,
};

/// Role of an entity referenced by a kinematics record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RefRole {
    Context,
    Direction,
    Placement,
    Surface,
    RangeSurface,
    Curve,
    Point,
    Representation,
    Other,
}

impl RefRole {
    fn priority(self) -> u8 {
        match self {
            Self::Context => 8,
            Self::Direction => 7,
            Self::Placement => 6,
            Self::Surface | Self::RangeSurface => 5,
            Self::Curve => 4,
            Self::Point => 3,
            Self::Representation => 2,
            Self::Other => 1,
        }
    }
}

struct KinematicsWriter<'a> {
    options: &'a StepWriteOptions,
    external: &'a BTreeMap<u64, String>,
    rows: BTreeMap<u64, String>,
    defined: BTreeSet<u64>,
    roles: BTreeMap<u64, RefRole>,
    next_extra: u64,
    units: Option<WriterUnits>,
    geometry: GeometryPlaceholders,
}

#[derive(Default)]
struct GeometryPlaceholders {
    point: Option<u64>,
    direction_z: Option<u64>,
    direction_x: Option<u64>,
    vector_z: Option<u64>,
    axis: Option<u64>,
    plane: Option<u64>,
    context: Option<u64>,
}

/// Writes a kinematics model as a deterministic standalone STEP file using
/// generated placeholders for referenced entities outside the model.
pub fn write_kinematics_step(
    model: &KinematicsModel,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    write_kinematics_step_with_external(model, options, &BTreeMap::new())
}

/// Writes a kinematics model as a deterministic standalone STEP file.
/// `external` maps source entity ids to complete Part 21 entity bodies
/// (`KEYWORD(...)`, without `#id=` and `;`) for referenced non-kinematic
/// entities such as axis placements, directions, contexts and geometry.
pub fn write_kinematics_step_with_external(
    model: &KinematicsModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<String, WriteError> {
    let (_, rows) = kinematics_rows_with_external(model, options, external)?;
    let mut out = String::new();
    write_file_header(&mut out, options, "ocad kinematics export");
    for (id, body) in &rows {
        let _ = writeln!(out, "#{id}={body};");
    }
    write_file_footer(&mut out);
    Ok(out)
}

/// Returns the domain-owned rows (model records and synthesized domain helpers)
/// with raw external rows omitted; shared-document writers merge these into the
/// preserved source table without replacing unrelated records.
fn kinematics_rows_with_external(
    model: &KinematicsModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<(BTreeSet<u64>, BTreeMap<u64, String>), WriteError> {
    if model_is_empty(model) {
        return Err(WriteError::Invalid("empty kinematics model"));
    }
    validate_write_options(options)?;
    for (id, text) in external {
        if *id == 0 {
            return Err(WriteError::Invalid("external entity id must be nonzero"));
        }
        if text.contains(['\0', '\n', '\r']) {
            return Err(WriteError::Invalid(
                "external entity text contains NUL or line break",
            ));
        }
    }
    let mut writer = KinematicsWriter {
        options,
        external,
        rows: BTreeMap::new(),
        defined: BTreeSet::new(),
        roles: BTreeMap::new(),
        next_extra: 1,
        units: None,
        geometry: GeometryPlaceholders::default(),
    };
    writer.emit_records(model)?;
    let defined = writer.rows.keys().copied().collect::<BTreeSet<u64>>();
    let rows = writer.finish_rows()?;
    Ok((defined, rows))
}

/// Returns the domain-owned rows (model records and synthesized domain helpers)
/// with raw external rows omitted; shared-document writers merge these into the
/// preserved source table without replacing unrelated records.
pub(crate) fn kinematics_entities_with_external(
    model: &KinematicsModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<BTreeMap<u64, String>, WriteError> {
    let (defined, rows) = kinematics_rows_with_external(model, options, external)?;
    let mut out = BTreeMap::new();
    for (id, body) in rows {
        if defined.contains(&id) || !external.contains_key(&id) {
            out.insert(id, body);
        }
    }
    Ok(out)
}

fn model_is_empty(model: &KinematicsModel) -> bool {
    model.links.is_empty()
        && model.joints.is_empty()
        && model.oriented_joints.is_empty()
        && model.link_representations.is_empty()
        && model.link_associations.is_empty()
        && model.context_dependent_links.is_empty()
        && model.mechanism_representations.is_empty()
        && model.mechanism_states.is_empty()
        && model.topology_structures.is_empty()
        && model.properties.is_empty()
        && model.property_representations.is_empty()
        && model.property_mechanisms.is_empty()
        && model.pairs.is_empty()
        && model.pair_values.is_empty()
        && model.pair_relationships.is_empty()
        && model.rotations.is_empty()
}

/// Uppercase spellings of the dynamically emitted kinematics keywords.
const KINEMATIC_KEYWORDS: &[&str] = &[
    "ACTUATED_KINEMATIC_PAIR",
    "ACTUATED_KIN_PAIR_AND_ORDER_KIN_PAIR",
    "CYLINDRICAL_PAIR",
    "CYLINDRICAL_PAIR_VALUE",
    "CYLINDRICAL_PAIR_WITH_RANGE",
    "FULLY_CONSTRAINED_PAIR",
    "GEAR_PAIR",
    "GEAR_PAIR_VALUE",
    "GEAR_PAIR_WITH_RANGE",
    "HOMOKINETIC_PAIR",
    "KINEMATIC_LINK_REPRESENTATION",
    "HIGH_ORDER_KINEMATIC_PAIR",
    "LINEAR_FLEXIBLE_AND_PINION_PAIR",
    "LINEAR_FLEXIBLE_AND_PLANAR_CURVE_PAIR",
    "LINEAR_FLEXIBLE_LINK_REPRESENTATION",
    "LOW_ORDER_KINEMATIC_PAIR",
    "LOW_ORDER_KINEMATIC_PAIR_VALUE",
    "LOW_ORDER_KINEMATIC_PAIR_WITH_MOTION_COUPLING",
    "LOW_ORDER_KINEMATIC_PAIR_WITH_RANGE",
    "PLANAR_CURVE_PAIR",
    "PLANAR_CURVE_PAIR_RANGE",
    "PLANAR_PAIR",
    "PLANAR_PAIR_VALUE",
    "PLANAR_PAIR_WITH_RANGE",
    "POINT_ON_PLANAR_CURVE_PAIR",
    "POINT_ON_PLANAR_CURVE_PAIR_VALUE",
    "POINT_ON_PLANAR_CURVE_PAIR_WITH_RANGE",
    "POINT_ON_SURFACE_PAIR",
    "POINT_ON_SURFACE_PAIR_VALUE",
    "POINT_ON_SURFACE_PAIR_WITH_RANGE",
    "PRISMATIC_PAIR",
    "PRISMATIC_PAIR_VALUE",
    "PRISMATIC_PAIR_WITH_RANGE",
    "PRODUCT_DEFINITION_KINEMATICS",
    "PRODUCT_DEFINITION_RELATIONSHIP_KINEMATICS",
    "RACK_AND_PINION_PAIR",
    "RACK_AND_PINION_PAIR_VALUE",
    "RACK_AND_PINION_PAIR_WITH_RANGE",
    "REVOLUTE_PAIR",
    "REVOLUTE_PAIR_VALUE",
    "REVOLUTE_PAIR_WITH_RANGE",
    "RIGID_LINK_REPRESENTATION",
    "ROLLING_CURVE_PAIR",
    "ROLLING_CURVE_PAIR_VALUE",
    "ROLLING_SURFACE_PAIR",
    "ROLLING_SURFACE_PAIR_VALUE",
    "ROLLING_SURFACE_PAIR_WITH_RANGE",
    "SCREW_PAIR",
    "SCREW_PAIR_VALUE",
    "SCREW_PAIR_WITH_RANGE",
    "SLIDING_CURVE_PAIR",
    "SLIDING_CURVE_PAIR_VALUE",
    "SLIDING_SURFACE_PAIR",
    "SLIDING_SURFACE_PAIR_VALUE",
    "SLIDING_SURFACE_PAIR_WITH_RANGE",
    "SPHERICAL_PAIR",
    "SPHERICAL_PAIR_VALUE",
    "SPHERICAL_PAIR_WITH_PIN",
    "SPHERICAL_PAIR_WITH_PIN_AND_RANGE",
    "SPHERICAL_PAIR_WITH_RANGE",
    "SURFACE_PAIR",
    "SURFACE_PAIR_WITH_RANGE",
    "UNCONSTRAINED_PAIR",
    "UNCONSTRAINED_PAIR_VALUE",
    "UNIVERSAL_PAIR",
    "UNIVERSAL_PAIR_VALUE",
    "UNIVERSAL_PAIR_WITH_RANGE",
];

fn kinematic_keyword(kind: &str) -> String {
    KINEMATIC_KEYWORDS
        .iter()
        .find(|known| known.eq_ignore_ascii_case(kind))
        .map(|known| (*known).to_string())
        .unwrap_or_else(|| kind.to_ascii_uppercase())
}

impl KinematicsWriter<'_> {
    fn emit_records(&mut self, model: &KinematicsModel) -> Result<(), WriteError> {
        for link in &model.links {
            let body = format!("KINEMATIC_LINK({})", self.string_opt(link.name.as_deref()));
            self.add_record(link.entity_id, body)?;
        }
        for joint in &model.joints {
            let body = format!(
                "KINEMATIC_JOINT({},{},{})",
                self.string_opt(joint.name.as_deref()),
                self.reference(joint.edge_start, RefRole::Other),
                self.reference(joint.edge_end, RefRole::Other)
            );
            self.add_record(joint.entity_id, body)?;
        }
        for joint in &model.oriented_joints {
            let body = format!(
                "ORIENTED_JOINT({},{},{},{},{})",
                self.string_opt(joint.name.as_deref()),
                self.reference(joint.edge_start, RefRole::Other),
                self.reference(joint.edge_end, RefRole::Other),
                self.reference(joint.edge_element, RefRole::Other),
                self.bool_opt(joint.orientation)
            );
            self.add_record(joint.entity_id, body)?;
        }
        for rep in &model.link_representations {
            let body = self.format_link_representation(rep);
            self.add_record(rep.entity_id, body)?;
        }
        for association in &model.link_associations {
            let body = format!(
                "KINEMATIC_LINK_REPRESENTATION_ASSOCIATION({},{},{},{})",
                self.string_opt(association.name.as_deref()),
                self.string_opt(association.description.as_deref()),
                self.reference(association.relating, RefRole::Representation),
                self.reference(association.related, RefRole::Representation)
            );
            self.add_record(association.entity_id, body)?;
        }
        for link in &model.context_dependent_links {
            let body = format!(
                "CONTEXT_DEPENDENT_KINEMATIC_LINK_REPRESENTATION({},{})",
                self.reference(link.representation_relation, RefRole::Other),
                self.reference(link.represented_product_relation, RefRole::Other)
            );
            self.add_record(link.entity_id, body)?;
        }
        for rep in &model.mechanism_representations {
            let body = format!(
                "MECHANISM_REPRESENTATION({},{},{},{})",
                self.string_opt(rep.name.as_deref()),
                self.reference_list(&rep.items, RefRole::Other),
                self.reference(rep.context, RefRole::Context),
                self.reference(rep.represented_topology, RefRole::Other)
            );
            self.add_record(rep.entity_id, body)?;
        }
        for state in &model.mechanism_states {
            let body = format!(
                "MECHANISM_STATE_REPRESENTATION({},{},{},{})",
                self.string_opt(state.name.as_deref()),
                self.reference_list(&state.items, RefRole::Other),
                self.reference(state.context, RefRole::Context),
                self.reference(state.represented_mechanism, RefRole::Other)
            );
            self.add_record(state.entity_id, body)?;
        }
        for structure in &model.topology_structures {
            let keyword = match structure.kind {
                crate::kinematics::KinematicTopologyKind::Structure => {
                    "KINEMATIC_TOPOLOGY_STRUCTURE"
                }
                crate::kinematics::KinematicTopologyKind::Directed => {
                    "KINEMATIC_TOPOLOGY_DIRECTED_STRUCTURE"
                }
                crate::kinematics::KinematicTopologyKind::Network => {
                    "KINEMATIC_TOPOLOGY_NETWORK_STRUCTURE"
                }
            };
            let mut params = vec![
                self.string_opt(structure.name.as_deref()),
                self.reference_list(&structure.items, RefRole::Other),
                self.reference(structure.context, RefRole::Context),
            ];
            if !matches!(
                structure.kind,
                crate::kinematics::KinematicTopologyKind::Structure
            ) {
                params.push(self.reference(structure.parent, RefRole::Other));
            }
            let body = format!("{keyword}({})", params.join(","));
            self.add_record(structure.entity_id, body)?;
        }
        for property in &model.properties {
            let body = format!(
                "{}({},{},{})",
                kinematic_keyword(&property.kind),
                self.string_opt(property.name.as_deref()),
                self.string_opt(property.description.as_deref()),
                self.reference(property.definition, RefRole::Other)
            );
            self.add_record(property.entity_id, body)?;
        }
        for representation in &model.property_representations {
            let body = format!(
                "KINEMATIC_PROPERTY_DEFINITION_REPRESENTATION({},{})",
                self.reference(representation.definition, RefRole::Other),
                self.reference(representation.used_representation, RefRole::Representation)
            );
            self.add_record(representation.entity_id, body)?;
        }
        for mechanism in &model.property_mechanisms {
            let body = format!(
                "KINEMATIC_PROPERTY_MECHANISM_REPRESENTATION({},{},{})",
                self.reference(mechanism.definition, RefRole::Other),
                self.reference(mechanism.used_representation, RefRole::Representation),
                self.reference(mechanism.base, RefRole::Representation)
            );
            self.add_record(mechanism.entity_id, body)?;
        }
        for pair in &model.pairs {
            let body = self.format_pair(pair)?;
            self.add_record(pair.entity_id, body)?;
        }
        for value in &model.pair_values {
            let body = self.format_pair_value(value)?;
            self.add_record(value.entity_id, body)?;
        }
        for relationship in &model.pair_relationships {
            let body = format!(
                "PAIR_REPRESENTATION_RELATIONSHIP({},{},{},{},{},{})",
                self.string_opt(relationship.name.as_deref()),
                self.string_opt(relationship.relationship_name.as_deref()),
                self.string_opt(relationship.description.as_deref()),
                self.reference(relationship.relating, RefRole::Representation),
                self.reference(relationship.related, RefRole::Representation),
                self.reference(relationship.transformation, RefRole::Placement)
            );
            self.add_record(relationship.entity_id, body)?;
        }
        for rotation in &model.rotations {
            let body = self.format_rotation(rotation)?;
            self.add_record(rotation.entity_id, body)?;
        }
        Ok(())
    }

    fn format_link_representation(&mut self, rep: &KinematicLinkRepresentationRecord) -> String {
        format!(
            "{}({},{},{},{})",
            kinematic_keyword(&rep.kind),
            self.string_opt(rep.name.as_deref()),
            self.reference_list(&rep.items, RefRole::Other),
            self.reference(rep.context, RefRole::Context),
            self.reference(rep.represented_link, RefRole::Other)
        )
    }

    fn format_rotation(
        &mut self,
        rotation: &RotationAboutDirectionRecord,
    ) -> Result<String, WriteError> {
        Ok(format!(
            "ROTATION_ABOUT_DIRECTION({},{},{})",
            self.string_opt(rotation.name.as_deref()),
            self.reference(rotation.direction_of_axis, RefRole::Direction),
            match rotation.rotation_angle {
                Some(angle) => real(angle)?,
                None => "$".into(),
            }
        ))
    }

    fn format_pair(&mut self, pair: &KinematicPairRecord) -> Result<String, WriteError> {
        let kind = pair.kind.to_ascii_lowercase();
        let keyword = kinematic_keyword(&pair.kind);
        let mut params = vec![
            self.string_opt(pair.name.as_deref()),
            self.string_opt(pair.transformation_name.as_deref()),
            self.string_opt(pair.transformation_description.as_deref()),
            self.reference(pair.transform_item1, RefRole::Placement),
            self.reference(pair.transform_item2, RefRole::Placement),
            self.reference(pair.joint, RefRole::Other),
        ];
        if keyword == "ACTUATED_KINEMATIC_PAIR" {
            for mode in pair.actuation {
                params.push(match mode {
                    Some(KinematicActuation::Bidirectional) => ".BIDIRECTIONAL.".into(),
                    Some(KinematicActuation::PositiveOnly) => ".POSITIVE_ONLY.".into(),
                    Some(KinematicActuation::NegativeOnly) => ".NEGATIVE_ONLY.".into(),
                    Some(KinematicActuation::NotActuated) => ".NOT_ACTUATED.".into(),
                    None => "$".into(),
                });
            }
        } else if pair_uses_low_order_flags(&kind) {
            for flag in [pair.tx, pair.ty, pair.tz, pair.rx, pair.ry, pair.rz] {
                params.push(self.bool_opt(flag));
            }
        }
        let mut value_index = 0usize;
        let mut item_index = 0usize;
        if let Some(layout) = crate::kinematics::pair_tail_layout(&kind) {
            for (offset, field) in layout.iter().enumerate() {
                let field = match field {
                    crate::kinematics::FieldKind::Length => {
                        if let Some(value) = pair.values.get(value_index) {
                            value_index += 1;
                            self.length_real(*value)?
                        } else {
                            "$".into()
                        }
                    }
                    crate::kinematics::FieldKind::Angle | crate::kinematics::FieldKind::Number => {
                        if let Some(value) = pair.values.get(value_index) {
                            value_index += 1;
                            real(*value)?
                        } else {
                            "$".into()
                        }
                    }
                    crate::kinematics::FieldKind::Reference => {
                        if let Some(id) = pair.items.get(item_index) {
                            item_index += 1;
                            let role = pair_item_role(&kind, offset);
                            self.reference(Some(*id), role)
                        } else {
                            "$".into()
                        }
                    }
                    crate::kinematics::FieldKind::OrientationFlag => {
                        self.bool_opt(pair.orientation)
                    }
                    crate::kinematics::FieldKind::Orientation => "$".into(),
                };
                params.push(field);
            }
        } else {
            for value in &pair.values {
                params.push(real(*value)?);
            }
            for id in &pair.items {
                params.push(self.reference(Some(*id), RefRole::Other));
            }
            for token in &pair.tokens {
                params.push(format!("'{}'", escape_text(token)));
            }
        }
        Ok(format!("{keyword}({})", params.join(",")))
    }

    fn format_pair_value(
        &mut self,
        value: &KinematicPairValueRecord,
    ) -> Result<String, WriteError> {
        let kind = value.kind.to_ascii_lowercase();
        let keyword = kinematic_keyword(&value.kind);
        let mut params = vec![
            self.string_opt(value.name.as_deref()),
            self.reference(value.applies_to_pair, RefRole::Other),
        ];
        let mut value_index = 0usize;
        let mut item_index = 0usize;
        if let Some(layout) = crate::kinematics::pair_value_tail_layout(&kind) {
            for (offset, field) in layout.iter().enumerate() {
                let field = match field {
                    crate::kinematics::FieldKind::Length => {
                        if let Some(number) = value.values.get(value_index) {
                            value_index += 1;
                            self.length_real(*number)?
                        } else {
                            "$".into()
                        }
                    }
                    crate::kinematics::FieldKind::Angle | crate::kinematics::FieldKind::Number => {
                        if let Some(number) = value.values.get(value_index) {
                            value_index += 1;
                            real(*number)?
                        } else {
                            "$".into()
                        }
                    }
                    crate::kinematics::FieldKind::Reference => {
                        if let Some(id) = value.items.get(item_index) {
                            item_index += 1;
                            let role = pair_value_item_role(&kind, offset);
                            self.reference(Some(*id), role)
                        } else {
                            "$".into()
                        }
                    }
                    crate::kinematics::FieldKind::OrientationFlag => self.bool_opt(None),
                    crate::kinematics::FieldKind::Orientation => match &value.orientation {
                        Some(KinematicOrientation::RotationAboutDirection(id)) => {
                            self.reference(Some(*id), RefRole::Other)
                        }
                        Some(KinematicOrientation::YawPitchRoll(angles)) => {
                            let mut parts = Vec::with_capacity(angles.len());
                            for angle in angles {
                                parts.push(real(*angle)?);
                            }
                            format!("({})", parts.join(","))
                        }
                        None => "$".into(),
                    },
                };
                params.push(field);
            }
        } else {
            for number in &value.values {
                params.push(real(*number)?);
            }
            for id in &value.items {
                params.push(self.reference(Some(*id), RefRole::Other));
            }
            for token in &value.tokens {
                params.push(format!("'{}'", escape_text(token)));
            }
        }
        Ok(format!("{keyword}({})", params.join(",")))
    }

    fn add_record(&mut self, id: u64, body: String) -> Result<(), WriteError> {
        if id == 0 {
            return Err(WriteError::Invalid("kinematics entity id must be nonzero"));
        }
        if self.rows.contains_key(&id) || !self.defined.insert(id) {
            return Err(WriteError::Invalid("duplicate kinematics entity id"));
        }
        self.rows.insert(id, body);
        Ok(())
    }

    fn string_opt(&self, value: Option<&str>) -> String {
        match value {
            Some(value) => format!("'{}'", escape_text(value)),
            None => "$".into(),
        }
    }

    fn bool_opt(&self, value: Option<bool>) -> String {
        match value {
            Some(true) => ".T.".into(),
            Some(false) => ".F.".into(),
            None => "$".into(),
        }
    }

    fn length_real(&self, value: f64) -> Result<String, WriteError> {
        real(value / self.options.mm_per_unit())
    }

    fn remember(&mut self, id: u64, role: RefRole) -> String {
        self.roles
            .entry(id)
            .and_modify(|old| {
                if role.priority() > old.priority() {
                    *old = role;
                }
            })
            .or_insert(role);
        format!("#{id}")
    }

    fn reference(&mut self, id: Option<u64>, role: RefRole) -> String {
        match id {
            Some(id) => self.remember(id, role),
            None => "$".into(),
        }
    }

    fn reference_list(&mut self, ids: &[u64], role: RefRole) -> String {
        let mut refs = Vec::with_capacity(ids.len());
        for &id in ids {
            refs.push(self.remember(id, role));
        }
        format!("({})", refs.join(","))
    }

    fn finish_rows(mut self) -> Result<BTreeMap<u64, String>, WriteError> {
        let mut max_id = self.rows.keys().next_back().copied().unwrap_or(0);
        for &id in self.roles.keys().chain(self.external.keys()) {
            max_id = max_id.max(id);
        }
        self.next_extra = max_id + 1;
        let external_ids: Vec<(u64, RefRole)> = self
            .roles
            .iter()
            .filter(|(id, _)| !self.defined.contains(id))
            .map(|(id, role)| (*id, *role))
            .collect();
        for (id, role) in external_ids {
            if self.rows.contains_key(&id) {
                continue;
            }
            if let Some(text) = self.external.get(&id) {
                self.rows
                    .insert(id, text.trim().trim_end_matches(';').to_string());
                continue;
            }
            let body = self.placeholder(role)?;
            self.rows.insert(id, body);
        }
        Ok(self.rows)
    }

    fn placeholder(&mut self, role: RefRole) -> Result<String, WriteError> {
        match role {
            RefRole::Context => self.context_body(),
            RefRole::Direction => Ok("DIRECTION('',(0.,0.,1.))".into()),
            RefRole::Point => Ok("CARTESIAN_POINT('',(0.,0.,0.))".into()),
            RefRole::Curve => {
                let point = self.ensure_point()?;
                let vector = self.ensure_vector_z()?;
                Ok(format!("LINE('',#{point},#{vector})"))
            }
            RefRole::Surface => {
                let axis = self.ensure_axis_placement()?;
                Ok(format!("PLANE('',#{axis})"))
            }
            RefRole::RangeSurface => {
                let plane = self.ensure_plane()?;
                Ok(format!(
                    "RECTANGULAR_TRIMMED_SURFACE('',#{plane},0.,1.,0.,1.,.T.,.T.)"
                ))
            }
            RefRole::Placement | RefRole::Other => {
                let point = self.ensure_point()?;
                let z = self.ensure_direction_z()?;
                let x = self.ensure_direction_x()?;
                Ok(format!("AXIS2_PLACEMENT_3D('',#{point},#{z},#{x})"))
            }
            RefRole::Representation => {
                let context = self.ensure_context()?;
                Ok(format!("SHAPE_REPRESENTATION('',(),#{context})"))
            }
        }
    }

    fn ensure_point(&mut self) -> Result<u64, WriteError> {
        if let Some(id) = self.geometry.point {
            return Ok(id);
        }
        let id = self.alloc_extra("CARTESIAN_POINT('',(0.,0.,0.))".into());
        self.geometry.point = Some(id);
        Ok(id)
    }

    fn ensure_direction_z(&mut self) -> Result<u64, WriteError> {
        if let Some(id) = self.geometry.direction_z {
            return Ok(id);
        }
        let id = self.alloc_extra("DIRECTION('',(0.,0.,1.))".into());
        self.geometry.direction_z = Some(id);
        Ok(id)
    }

    fn ensure_direction_x(&mut self) -> Result<u64, WriteError> {
        if let Some(id) = self.geometry.direction_x {
            return Ok(id);
        }
        let id = self.alloc_extra("DIRECTION('',(1.,0.,0.))".into());
        self.geometry.direction_x = Some(id);
        Ok(id)
    }

    fn ensure_vector_z(&mut self) -> Result<u64, WriteError> {
        if let Some(id) = self.geometry.vector_z {
            return Ok(id);
        }
        let direction = self.ensure_direction_z()?;
        let id = self.alloc_extra(format!("VECTOR('',#{direction},1.)"));
        self.geometry.vector_z = Some(id);
        Ok(id)
    }

    fn ensure_axis_placement(&mut self) -> Result<u64, WriteError> {
        if let Some(id) = self.geometry.axis {
            return Ok(id);
        }
        let point = self.ensure_point()?;
        let z = self.ensure_direction_z()?;
        let x = self.ensure_direction_x()?;
        let id = self.alloc_extra(format!("AXIS2_PLACEMENT_3D('',#{point},#{z},#{x})"));
        self.geometry.axis = Some(id);
        Ok(id)
    }

    fn ensure_plane(&mut self) -> Result<u64, WriteError> {
        if let Some(id) = self.geometry.plane {
            return Ok(id);
        }
        let axis = self.ensure_axis_placement()?;
        let id = self.alloc_extra(format!("PLANE('',#{axis})"));
        self.geometry.plane = Some(id);
        Ok(id)
    }

    fn ensure_units(&mut self) -> Result<WriterUnits, WriteError> {
        if let Some(units) = self.units {
            return Ok(units);
        }
        let units = add_writer_units(self.options, 1e-6, |text| self.alloc_extra(text))?;
        self.units = Some(units);
        Ok(units)
    }

    fn context_body(&mut self) -> Result<String, WriteError> {
        let units = self.ensure_units()?;
        Ok(format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{},#{},#{})) REPRESENTATION_CONTEXT('',''))",
            units.uncertainty, units.length, units.angle, units.solid_angle
        ))
    }

    fn ensure_context(&mut self) -> Result<u64, WriteError> {
        if let Some(id) = self.geometry.context {
            return Ok(id);
        }
        let body = self.context_body()?;
        let id = self.alloc_extra(body);
        self.geometry.context = Some(id);
        Ok(id)
    }

    fn alloc_extra(&mut self, body: String) -> u64 {
        let id = self.next_extra;
        self.next_extra += 1;
        self.rows.insert(id, body);
        id
    }
}

fn pair_item_role(kind: &str, offset: usize) -> RefRole {
    match kind {
        "point_on_surface_pair" => RefRole::Surface,
        "point_on_surface_pair_with_range" => match offset {
            0 => RefRole::Surface,
            1 => RefRole::RangeSurface,
            _ => RefRole::Other,
        },
        "surface_pair" | "rolling_surface_pair" | "sliding_surface_pair" => RefRole::Surface,
        "surface_pair_with_range" => match offset {
            0 | 1 => RefRole::Surface,
            2 => RefRole::Other,
            _ => RefRole::RangeSurface,
        },
        "point_on_planar_curve_pair" => RefRole::Curve,
        "point_on_planar_curve_pair_with_range" => match offset {
            0 | 2 => RefRole::Curve,
            _ => RefRole::Other,
        },
        "planar_curve_pair" | "rolling_curve_pair" | "sliding_curve_pair" => RefRole::Curve,
        "planar_curve_pair_range" => match offset {
            0 | 1 | 3 | 4 => RefRole::Curve,
            _ => RefRole::Other,
        },
        _ => RefRole::Other,
    }
}

fn pair_value_item_role(kind: &str, _offset: usize) -> RefRole {
    match kind {
        "unconstrained_pair_value" => RefRole::Placement,
        _ => RefRole::Point,
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    const FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=KINEMATIC_LINK('link1');\n\
#11=KINEMATIC_LINK('link2');\n\
#12=KINEMATIC_JOINT('joint',#10,#11);\n\
#13=REVOLUTE_PAIR_WITH_RANGE('rev','t','',#1,#2,#12,.F.,.F.,.F.,.F.,.F.,.T.,-1.57,1.57);\n\
#14=UNIVERSAL_PAIR('u','t','',#1,#2,#12,.F.,.F.,.F.,.T.,.T.,.F.,0.5);\n\
#15=POINT_ON_SURFACE_PAIR('ps','t','',#1,#2,#12,#1);\n\
#16=REVOLUTE_PAIR_VALUE('rv',#13,0.25);\n\
#17=POINT_ON_SURFACE_PAIR_VALUE('psv',#15,#1,(0.1,0.2,0.3));\n\
#18=ACTUATED_KINEMATIC_PAIR('act','t','',#1,#2,#12,.BIDIRECTIONAL.,.POSITIVE_ONLY.,.NOT_ACTUATED.,.NEGATIVE_ONLY.,$,$);\n\
#19=ORIENTED_JOINT('oj',#10,#11,#12,.T.);\n\
#20=RIGID_LINK_REPRESENTATION('rep',(#10),#3,#10);\n\
#21=KINEMATIC_LINK_REPRESENTATION_ASSOCIATION('assoc','',#20,#22);\n\
#22=SHAPE_REPRESENTATION('geom',(),#3);\n\
#23=MECHANISM_REPRESENTATION('mech',(#13,#14),#3,#24);\n\
#24=KINEMATIC_TOPOLOGY_STRUCTURE('top',(#10,#11,#12),#3);\n\
#25=KINEMATIC_TOPOLOGY_DIRECTED_STRUCTURE('dir',(#10,#11,#12),#3,#24);\n\
#27=MECHANISM_STATE_REPRESENTATION('state',(#13,#14),#3,#23);\n\
#28=PRODUCT_DEFINITION_KINEMATICS('pd','desc',#20);\n\
#29=KINEMATIC_PROPERTY_DEFINITION_REPRESENTATION(#28,#23);\n\
#30=KINEMATIC_PROPERTY_MECHANISM_REPRESENTATION(#28,#23,#20);\n\
#31=PAIR_REPRESENTATION_RELATIONSHIP('pair rel','rname','desc',#20,#23,#1);\n\
#32=ROTATION_ABOUT_DIRECTION('rot',#2,0.5);\n\
#33=SPHERICAL_PAIR_VALUE('spv',#13,#32);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn kinematics_round_trip_through_the_writer() {
        let file = parse_text(FIXTURE);
        let options = StepWriteOptions::default();
        let text = write_kinematics_step(file.kinematics(), &options).unwrap();
        let back = parse_text(&text);
        assert_eq!(back.kinematics(), file.kinematics());
        assert!(file.kinematics().validate().is_empty());
        assert!(back.kinematics().validate().is_empty());
    }

    #[test]
    fn kinematics_writer_keeps_values_in_inches() {
        let file = parse_text(FIXTURE);
        let options = StepWriteOptions {
            length_unit: crate::write::StepLengthUnit::Inch,
            ..StepWriteOptions::default()
        };
        let text = write_kinematics_step(file.kinematics(), &options).unwrap();
        let back = parse_text(&text);
        assert_eq!(back.kinematics(), file.kinematics());
    }

    #[test]
    fn kinematics_writer_uses_supplied_external_entities() {
        let file = parse_text(FIXTURE);
        let mut external = BTreeMap::new();
        external.insert(1, "CARTESIAN_POINT('custom',(1.,2.,3.))".to_string());
        let text = write_kinematics_step_with_external(
            file.kinematics(),
            &StepWriteOptions::default(),
            &external,
        )
        .unwrap();
        assert!(text.contains("#1=CARTESIAN_POINT('custom',(1.,2.,3.));"));
        let back = parse_text(&text);
        assert_eq!(back.kinematics(), file.kinematics());
    }
}
