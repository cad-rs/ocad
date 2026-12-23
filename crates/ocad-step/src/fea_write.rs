//! ISO 10303-21 writer for AP242 finite-element analysis records.
//!
//! The writer keeps every FEA entity id from the model so references between
//! FEA records stay stable across a write/read round trip. References to
//! entities outside the model are emitted as minimal placeholders of the
//! schema role (an origin placement or a unit-bearing context) unless the
//! caller supplies their entity text through
//! [`write_fea_step_with_external`].

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use crate::fea::{
    FeaFieldValueRecord, FeaFieldVariableKind, FeaMaterialPropertyKind, FeaModel, FeaStateKind,
    FeaValue,
};
use crate::write::{
    StepWriteOptions, WriteError, WriterUnits, add_writer_units, escape_text, real,
    validate_write_options, write_file_footer, write_file_header,
};

/// Role of an entity referenced by an FEA record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RefRole {
    Context,
    MassUnit,
    Other,
}

impl RefRole {
    fn priority(self) -> u8 {
        match self {
            Self::Context | Self::MassUnit => 2,
            Self::Other => 1,
        }
    }
}

struct FeaWriter<'a> {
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
}

/// Writes an FEA model as a deterministic standalone STEP file using
/// generated placeholders for referenced entities outside the model.
pub fn write_fea_step(model: &FeaModel, options: &StepWriteOptions) -> Result<String, WriteError> {
    write_fea_step_with_external(model, options, &BTreeMap::new())
}

/// Writes an FEA model as a deterministic standalone STEP file. `external`
/// maps source entity ids to complete Part 21 entity bodies (`KEYWORD(...)`,
/// without `#id=` and `;`) for referenced non-FEA entities such as contexts
/// and geometry.
pub fn write_fea_step_with_external(
    model: &FeaModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<String, WriteError> {
    let (_, rows) = fea_rows_with_external(model, options, external)?;
    let mut out = String::new();
    write_file_header(&mut out, options, "ocad FEA export");
    for (id, body) in &rows {
        let _ = writeln!(out, "#{id}={body};");
    }
    write_file_footer(&mut out);
    Ok(out)
}

/// Returns the domain-owned rows (model records and synthesized domain helpers)
/// with raw external rows omitted; shared-document writers merge these into the
/// preserved source table without replacing unrelated records.
fn fea_rows_with_external(
    model: &FeaModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<(BTreeSet<u64>, BTreeMap<u64, String>), WriteError> {
    if model_is_empty(model) {
        return Err(WriteError::Invalid("empty FEA model"));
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
    let mut writer = FeaWriter {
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
pub(crate) fn fea_entities_with_external(
    model: &FeaModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<BTreeMap<u64, String>, WriteError> {
    let (defined, rows) = fea_rows_with_external(model, options, external)?;
    let mut out = BTreeMap::new();
    for (id, body) in rows {
        if defined.contains(&id) || !external.contains_key(&id) {
            out.insert(id, body);
        }
    }
    Ok(out)
}

fn model_is_empty(model: &FeaModel) -> bool {
    model.models.is_empty()
        && model.model_definitions.is_empty()
        && model.data_environments.is_empty()
        && model.controls.is_empty()
        && model.control_steps.is_empty()
        && model.load_processes.is_empty()
        && model.control_result_relationships.is_empty()
        && model.states.is_empty()
        && model.output_request_states.is_empty()
        && model.state_relationships.is_empty()
        && model.results.is_empty()
        && model.result_sub_steps.is_empty()
        && model.structural_response_properties.is_empty()
        && model.structural_response_representations.is_empty()
        && model.nodes.is_empty()
        && model.node_sets.is_empty()
        && model.node_groups.is_empty()
        && model.coordinate_systems.is_empty()
        && model.arbitrary_coordinate_systems.is_empty()
        && model.parametric_points.is_empty()
        && model.elements.is_empty()
        && model.element_descriptors.is_empty()
        && model.element_groups.is_empty()
        && model.element_materials.is_empty()
        && model.material_properties.is_empty()
        && model.material_property_representations.is_empty()
        && model.element_geometric_relationships.is_empty()
        && model.analysis_items.is_empty()
        && model.volume_element_locations.is_empty()
        && model.volume_values_and_locations.is_empty()
        && model.volume_variable_values.is_empty()
        && model.boundary_variable_values.is_empty()
        && model.field_variable_values.is_empty()
        && model.freedoms_lists.is_empty()
        && model.freedom_coefficients.is_empty()
        && model.nodal_freedom_values.is_empty()
        && model.nodal_freedom_actions.is_empty()
        && model.constraints.is_empty()
        && model.constraint_values.is_empty()
        && model.mass_measures.is_empty()
        && model.element_coordinate_systems.is_empty()
        && model.curve_element_properties.is_empty()
        && model.curve_element_locations.is_empty()
        && model.curve_element_intervals.is_empty()
        && model.curve_element_end_offsets.is_empty()
        && model.curve_element_end_releases.is_empty()
        && model.section_relationships.is_empty()
        && model.groups.is_empty()
        && model.node_definitions.is_empty()
        && model.auxiliaries.is_empty()
}

impl FeaWriter<'_> {
    fn emit_records(&mut self, model: &FeaModel) -> Result<(), WriteError> {
        for rec in &model.models {
            let keyword = if rec.model_3d {
                "FEA_MODEL_3D"
            } else {
                "FEA_MODEL"
            };
            let body = format!(
                "{keyword}({},{},{},{},{},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.reference_list(&rec.items, RefRole::Other),
                self.reference(rec.context, RefRole::Context),
                self.string_opt(rec.creating_software.as_deref()),
                self.string_list(&rec.intended_analysis_codes),
                self.string_opt(rec.description.as_deref()),
                self.string_opt(rec.analysis_type.as_deref())
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.model_definitions {
            let body = format!(
                "FEA_MODEL_DEFINITION({},{},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.reference(rec.of_shape, RefRole::Other),
                self.bool_opt(rec.product_definitional)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.data_environments {
            let body = format!(
                "DATA_ENVIRONMENT({},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.reference_list(&rec.elements, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.controls {
            let body = format!(
                "CONTROL({},{},{},{},{})",
                self.reference(rec.model, RefRole::Other),
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.source.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.string_list(&rec.options)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.control_steps {
            let body = format!(
                "CONTROL_LINEAR_STATIC_ANALYSIS_STEP({},{},{},{},{},{})",
                self.reference(rec.control, RefRole::Other),
                self.string_opt(rec.name.as_deref()),
                self.int_opt(rec.step_number),
                self.reference(rec.state, RefRole::Other),
                self.string_opt(rec.description.as_deref()),
                self.reference(rec.process, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.load_processes {
            let body = format!(
                "CONTROL_LINEAR_STATIC_LOAD_INCREMENT_PROCESS({},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.reference(rec.state, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.control_result_relationships {
            let body = format!(
                "CONTROL_RESULT_RELATIONSHIP({},{})",
                self.reference(rec.control_step, RefRole::Other),
                self.reference(rec.result_sub_step, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.states {
            let keyword = match rec.kind {
                FeaStateKind::Specified => "SPECIFIED_STATE",
                FeaStateKind::State => "STATE",
                FeaStateKind::Calculated => "CALCULATED_STATE",
            };
            let body = format!(
                "{keyword}({},{})",
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.description.as_deref())
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.output_request_states {
            let body = format!(
                "OUTPUT_REQUEST_STATE({},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.reference_list(&rec.requests, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.state_relationships {
            let body = format!(
                "STATE_RELATIONSHIP({},{},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.reference(rec.relating, RefRole::Other),
                self.reference(rec.related, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.results {
            let body = format!(
                "RESULT({},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.string_opt(rec.kind.as_deref())
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.result_sub_steps {
            let body = format!(
                "RESULT_LINEAR_STATIC_ANALYSIS_SUB_STEP({},{},{})",
                self.reference(rec.control_step, RefRole::Other),
                self.reference(rec.result, RefRole::Other),
                self.reference(rec.calculated_state, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.structural_response_properties {
            let body = format!(
                "STRUCTURAL_RESPONSE_PROPERTY({},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.reference(rec.definition, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.structural_response_representations {
            let body = format!(
                "STRUCTURAL_RESPONSE_PROPERTY_DEFINITION_REPRESENTATION({},{})",
                self.reference(rec.definition, RefRole::Other),
                self.reference(rec.used_representation, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.nodes {
            let keyword = match rec.keyword.as_str() {
                "dummy_node" => "DUMMY_NODE",
                "node_representation" => "NODE_REPRESENTATION",
                "node_with_vector" => "NODE_WITH_VECTOR",
                "node_with_solution_coordinate_system" => "NODE_WITH_SOLUTION_COORDINATE_SYSTEM",
                _ if rec.dummy => "DUMMY_NODE",
                _ => "NODE",
            };
            let body = format!(
                "{keyword}({},{},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.reference_list(&rec.items, RefRole::Other),
                self.reference(rec.context, RefRole::Context),
                self.reference(rec.model, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.node_sets {
            let body = format!(
                "NODE_SET({},{})",
                self.string_opt(rec.name.as_deref()),
                self.reference_list(&rec.nodes, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.node_groups {
            let body = format!(
                "NODE_GROUP({},{},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.reference(rec.model, RefRole::Other),
                self.reference_list(&rec.nodes, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.coordinate_systems {
            let body = format!(
                "FEA_AXIS2_PLACEMENT_3D({},{},{},{},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.reference(rec.location, RefRole::Other),
                self.reference(rec.axis, RefRole::Other),
                self.reference(rec.ref_direction, RefRole::Other),
                self.enum_token(rec.system_type.as_deref()),
                self.string_opt(rec.description.as_deref())
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.arbitrary_coordinate_systems {
            let body = format!(
                "ARBITRARY_VOLUME_3D_ELEMENT_COORDINATE_SYSTEM({},{})",
                self.string_opt(rec.name.as_deref()),
                self.reference(rec.coordinate_system, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.parametric_points {
            let body = format!(
                "FEA_PARAMETRIC_POINT({},{})",
                self.string_opt(rec.name.as_deref()),
                self.number_list(&rec.coordinates)?
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.elements {
            let keyword = match rec.keyword.as_str() {
                "surface_3d_element_representation" => "SURFACE_3D_ELEMENT_REPRESENTATION",
                "curve_3d_element_representation" => "CURVE_3D_ELEMENT_REPRESENTATION",
                "element_representation" => "ELEMENT_REPRESENTATION",
                _ => "VOLUME_3D_ELEMENT_REPRESENTATION",
            };
            let body = if keyword == "ELEMENT_REPRESENTATION" {
                format!(
                    "{keyword}({},{},{},{})",
                    self.string_opt(rec.name.as_deref()),
                    self.reference_list(&rec.items, RefRole::Other),
                    self.reference(rec.context, RefRole::Context),
                    self.reference_list(&rec.nodes, RefRole::Other)
                )
            } else if matches!(
                keyword,
                "SURFACE_3D_ELEMENT_REPRESENTATION" | "CURVE_3D_ELEMENT_REPRESENTATION"
            ) {
                format!(
                    "{keyword}({},{},{},{},{},{},{},{})",
                    self.string_opt(rec.name.as_deref()),
                    self.reference_list(&rec.items, RefRole::Other),
                    self.reference(rec.context, RefRole::Context),
                    self.reference_list(&rec.nodes, RefRole::Other),
                    self.reference(rec.model, RefRole::Other),
                    self.reference(rec.descriptor, RefRole::Other),
                    self.reference(rec.property, RefRole::Other),
                    self.reference(rec.material, RefRole::Other)
                )
            } else {
                format!(
                    "{keyword}({},{},{},{},{},{},{})",
                    self.string_opt(rec.name.as_deref()),
                    self.reference_list(&rec.items, RefRole::Other),
                    self.reference(rec.context, RefRole::Context),
                    self.reference_list(&rec.nodes, RefRole::Other),
                    self.reference(rec.model, RefRole::Other),
                    self.reference(rec.descriptor, RefRole::Other),
                    self.reference(rec.material, RefRole::Other)
                )
            };
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.element_descriptors {
            let body = format!(
                "VOLUME_3D_ELEMENT_DESCRIPTOR({},{},{},{})",
                self.enum_token(rec.topology_order.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.select_list(&rec.purposes),
                self.enum_token(rec.shape.as_deref())
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.element_groups {
            let keyword = if rec.volume_3d {
                "VOLUME_3D_ELEMENT_GROUP"
            } else {
                "ELEMENT_GROUP"
            };
            let body = format!(
                "{keyword}({},{},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.reference(rec.model, RefRole::Other),
                self.reference_list(&rec.elements, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.element_materials {
            let body = format!(
                "ELEMENT_MATERIAL({},{},{})",
                self.string_opt(rec.material_id.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.reference_list(&rec.properties, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.material_properties {
            let name = self.string_opt(rec.name.as_deref());
            let tensor = self.typed_tensor(rec.tensor_kind.as_deref(), &rec.constants)?;
            let body = match rec.kind {
                FeaMaterialPropertyKind::MassDensity => {
                    format!("FEA_MASS_DENSITY({name},{})", self.real_opt(rec.scalar)?)
                }
                FeaMaterialPropertyKind::LinearElasticity => {
                    format!("FEA_LINEAR_ELASTICITY({name},{tensor})")
                }
                FeaMaterialPropertyKind::ThermalExpansion => format!(
                    "FEA_TANGENTIAL_COEFFICIENT_OF_LINEAR_THERMAL_EXPANSION({name},{tensor})"
                ),
                FeaMaterialPropertyKind::AreaDensity => {
                    format!("FEA_AREA_DENSITY({name},{})", self.real_opt(rec.scalar)?)
                }
                FeaMaterialPropertyKind::MoistureAbsorption => {
                    format!("FEA_MOISTURE_ABSORPTION({name},{tensor})")
                }
                FeaMaterialPropertyKind::SecantThermalExpansion => format!(
                    "FEA_SECANT_COEFFICIENT_OF_LINEAR_THERMAL_EXPANSION({name},{tensor},{})",
                    self.real_opt(rec.reference_temperature)?
                ),
                FeaMaterialPropertyKind::ShellBendingStiffness => {
                    format!("FEA_SHELL_BENDING_STIFFNESS({name},{tensor})")
                }
                FeaMaterialPropertyKind::ShellMembraneBendingCouplingStiffness => {
                    format!("FEA_SHELL_MEMBRANE_BENDING_COUPLING_STIFFNESS({name},{tensor})")
                }
                FeaMaterialPropertyKind::ShellMembraneStiffness => {
                    format!("FEA_SHELL_MEMBRANE_STIFFNESS({name},{tensor})")
                }
                FeaMaterialPropertyKind::ShellShearStiffness => {
                    format!("FEA_SHELL_SHEAR_STIFFNESS({name},{tensor})")
                }
            };
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.material_property_representations {
            let body = format!(
                "FEA_MATERIAL_PROPERTY_REPRESENTATION({},{},{})",
                self.reference(rec.definition, RefRole::Other),
                self.reference(rec.used_representation, RefRole::Other),
                self.reference(rec.dependent_environment, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.element_geometric_relationships {
            let body = format!(
                "ELEMENT_GEOMETRIC_RELATIONSHIP({},{},{})",
                self.reference(rec.element, RefRole::Other),
                self.reference(rec.item, RefRole::Other),
                self.select_opt(rec.aspect.as_deref())
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.analysis_items {
            let body = format!(
                "ANALYSIS_ITEM_WITHIN_REPRESENTATION({},{},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.reference(rec.item, RefRole::Other),
                self.reference(rec.representation, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.volume_element_locations {
            let body = format!(
                "VOLUME_ELEMENT_LOCATION({})",
                self.reference(rec.point, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.volume_values_and_locations {
            let body = format!(
                "VOLUME_3D_ELEMENT_VALUE_AND_LOCATION({},{},{})",
                self.typed_field_value(rec.value_kind.as_deref(), &rec.constants)?,
                self.reference(rec.location, RefRole::Other),
                self.reference(rec.coordinate_system, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.volume_variable_values {
            let body = format!(
                "VOLUME_3D_ELEMENT_LOCATION_POINT_VARIABLE_VALUES({},{},{},{},{})",
                self.reference(rec.state, RefRole::Other),
                self.reference(rec.group, RefRole::Other),
                self.bool_opt(rec.flag),
                self.reference_list(&rec.values, RefRole::Other),
                self.typed_variable(rec.variable_kind.as_deref(), rec.variable.as_deref())
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.boundary_variable_values {
            let constants: Vec<f64> = if rec.constants.is_empty() {
                rec.value.into_iter().collect()
            } else {
                rec.constants.clone()
            };
            let body = format!(
                "VOLUME_3D_ELEMENT_BOUNDARY_CONSTANT_SPECIFIED_VARIABLE_VALUE({},{},{},{},{},{})",
                self.reference(rec.state, RefRole::Other),
                self.reference(rec.element, RefRole::Other),
                self.typed_field_value(rec.value_kind.as_deref(), &constants)?,
                self.typed_variable(rec.variable_kind.as_deref(), rec.variable.as_deref()),
                self.int_opt(rec.index),
                self.reference(rec.coordinate_system, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.field_variable_values {
            let state = self.reference(rec.state, RefRole::Other);
            let element = self.reference(rec.element, RefRole::Other);
            let variable =
                self.typed_variable(rec.variable_kind.as_deref(), rec.variable.as_deref());
            let single = self.field_value_opt(rec.field_values.first())?;
            let list = self.field_value_list(&rec.field_values)?;
            let locations = self.reference_list(&rec.values, RefRole::Other);
            let body = match rec.kind {
                FeaFieldVariableKind::VolumeWholeElement => format!(
                    "VOLUME_3D_WHOLE_ELEMENT_VARIABLE_VALUE({state},{element},{single},{variable},{})",
                    self.reference(rec.coordinate_system, RefRole::Other)
                ),
                FeaFieldVariableKind::VolumeConstantSpecified => format!(
                    "VOLUME_3D_ELEMENT_CONSTANT_SPECIFIED_VARIABLE_VALUE({state},{element},{single},{variable},{})",
                    self.reference(rec.coordinate_system, RefRole::Other)
                ),
                FeaFieldVariableKind::VolumeNodalSpecified => format!(
                    "VOLUME_3D_ELEMENT_NODAL_SPECIFIED_VARIABLE_VALUES({state},{element},{list},{},{variable})",
                    self.bool_opt(rec.additional_node_values)
                ),
                FeaFieldVariableKind::BoundaryLocationPoints => format!(
                    "VOLUME_3D_ELEMENT_BOUNDARY_LOCATION_POINT_VARIABLE_VALUES({state},{element},{},{locations},{variable},{})",
                    self.bool_opt(rec.basis),
                    self.int_opt(rec.face)
                ),
                FeaFieldVariableKind::BoundaryWholeFace => format!(
                    "VOLUME_3D_ELEMENT_BOUNDARY_WHOLE_FACE_VARIABLE_VALUE({state},{element},{single},{variable},{},{})",
                    self.int_opt(rec.face),
                    self.reference(rec.coordinate_system, RefRole::Other)
                ),
                FeaFieldVariableKind::BoundaryNodalSpecified => format!(
                    "VOLUME_3D_ELEMENT_BOUNDARY_NODAL_SPECIFIED_VARIABLE_VALUES({state},{element},{list},{},{variable},{})",
                    self.bool_opt(rec.additional_node_values),
                    self.int_opt(rec.face)
                ),
                FeaFieldVariableKind::BoundaryEdgeLocationPoints => format!(
                    "VOLUME_3D_ELEMENT_BOUNDARY_EDGE_LOCATION_POINT_VOLUME_VARIABLE_VALUES({state},{element},{},{locations},{variable},{})",
                    self.bool_opt(rec.basis),
                    self.int_opt(rec.edge)
                ),
                FeaFieldVariableKind::BoundaryEdgeWholeEdge => format!(
                    "VOLUME_3D_ELEMENT_BOUNDARY_EDGE_WHOLE_EDGE_VARIABLE_VALUE({state},{element},{single},{variable},{},{})",
                    self.int_opt(rec.edge),
                    self.reference(rec.coordinate_system, RefRole::Other)
                ),
                FeaFieldVariableKind::BoundaryEdgeConstantSpecified => format!(
                    "VOLUME_3D_ELEMENT_BOUNDARY_EDGE_CONSTANT_SPECIFIED_VOLUME_VARIABLE_VALUE({state},{element},{single},{variable},{},{})",
                    self.int_opt(rec.edge),
                    self.reference(rec.coordinate_system, RefRole::Other)
                ),
                FeaFieldVariableKind::BoundaryEdgeNodalSpecified => format!(
                    "VOLUME_3D_ELEMENT_BOUNDARY_EDGE_NODAL_SPECIFIED_VARIABLE_VALUES({state},{element},{list},{},{variable},{})",
                    self.bool_opt(rec.additional_node_values),
                    self.int_opt(rec.edge)
                ),
            };
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.freedoms_lists {
            let body = format!("FREEDOMS_LIST({})", self.select_list(&rec.freedoms));
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.freedom_coefficients {
            let body = format!(
                "FREEDOM_AND_COEFFICIENT({},{})",
                self.select_opt(rec.freedom.as_deref()),
                self.typed_measure(rec.coefficient_kind.as_deref(), rec.coefficient)?
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.nodal_freedom_values {
            let body = format!(
                "NODAL_FREEDOM_VALUES({},{},{},{},{})",
                self.reference(rec.state, RefRole::Other),
                self.reference(rec.node_group, RefRole::Other),
                self.reference(rec.coordinate_system, RefRole::Other),
                self.reference(rec.freedoms, RefRole::Other),
                self.measured_list(&rec.values)?
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.nodal_freedom_actions {
            let body = format!(
                "NODAL_FREEDOM_ACTION_DEFINITION({},{},{},{},{},{})",
                self.reference(rec.state, RefRole::Other),
                self.reference(rec.node_group, RefRole::Other),
                self.reference(rec.coordinate_system, RefRole::Other),
                self.reference(rec.freedoms, RefRole::Other),
                self.measured_list(&rec.values)?,
                self.select_opt(rec.action_type.as_deref())
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.constraints {
            let body = format!(
                "SINGLE_POINT_CONSTRAINT_ELEMENT({},{},{},{},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.reference_list(&rec.controls, RefRole::Other),
                self.reference(rec.node_group, RefRole::Other),
                self.reference(rec.coordinate_system, RefRole::Other),
                self.reference_list(&rec.freedoms, RefRole::Other),
                self.string_opt(rec.description.as_deref())
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.constraint_values {
            let body = format!(
                "SINGLE_POINT_CONSTRAINT_ELEMENT_VALUES({},{},{},{})",
                self.reference(rec.state, RefRole::Other),
                self.reference(rec.constraint, RefRole::Other),
                self.reference(rec.freedoms, RefRole::Other),
                self.measured_list(&rec.values)?
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.mass_measures {
            let measure = match rec.value {
                Some(value) => format!("MASS_MEASURE({})", real(value)?),
                None => "$".into(),
            };
            let body = format!(
                "MASS_MEASURE_WITH_UNIT({},{})",
                measure,
                self.reference(rec.unit, RefRole::MassUnit)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.element_coordinate_systems {
            let name = self.string_opt(rec.name.as_deref());
            let keyword = match rec.keyword.as_str() {
                "aligned_curve_3d_element_coordinate_system" => {
                    "ALIGNED_CURVE_3D_ELEMENT_COORDINATE_SYSTEM"
                }
                "aligned_surface_3d_element_coordinate_system" => {
                    "ALIGNED_SURFACE_3D_ELEMENT_COORDINATE_SYSTEM"
                }
                "constant_surface_3d_element_coordinate_system" => {
                    "CONSTANT_SURFACE_3D_ELEMENT_COORDINATE_SYSTEM"
                }
                "parametric_curve_3d_element_coordinate_direction" => {
                    "PARAMETRIC_CURVE_3D_ELEMENT_COORDINATE_DIRECTION"
                }
                "parametric_curve_3d_element_coordinate_system" => {
                    "PARAMETRIC_CURVE_3D_ELEMENT_COORDINATE_SYSTEM"
                }
                _ => "PARAMETRIC_SURFACE_3D_ELEMENT_COORDINATE_SYSTEM",
            };
            let body = match keyword {
                "CONSTANT_SURFACE_3D_ELEMENT_COORDINATE_SYSTEM"
                | "PARAMETRIC_SURFACE_3D_ELEMENT_COORDINATE_SYSTEM" => format!(
                    "{keyword}({name},{},{})",
                    self.int_opt(rec.axis),
                    self.real_opt(rec.angle)?
                ),
                _ => format!(
                    "{keyword}({name},{})",
                    self.reference(rec.reference, RefRole::Other)
                ),
            };
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.curve_element_properties {
            let body = format!(
                "CURVE_3D_ELEMENT_PROPERTY({},{},{},{},{})",
                self.string_opt(rec.property_id.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.reference_list(&rec.intervals, RefRole::Other),
                self.reference_list(&rec.end_offsets, RefRole::Other),
                self.reference_list(&rec.end_releases, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.curve_element_locations {
            let body = format!(
                "CURVE_ELEMENT_LOCATION({})",
                self.reference(rec.coordinate, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.curve_element_intervals {
            let keyword = match rec.keyword.as_str() {
                "curve_element_interval_constant" => "CURVE_ELEMENT_INTERVAL_CONSTANT",
                "curve_element_interval_linearly_varying" => {
                    "CURVE_ELEMENT_INTERVAL_LINEARLY_VARYING"
                }
                _ => "CURVE_ELEMENT_INTERVAL",
            };
            let finish = self.reference(rec.finish_position, RefRole::Other);
            let angles = self.reference(rec.eu_angles, RefRole::Other);
            let body = if keyword == "CURVE_ELEMENT_INTERVAL_CONSTANT" {
                format!(
                    "{keyword}({finish},{angles},{})",
                    self.reference(rec.section, RefRole::Other)
                )
            } else if keyword == "CURVE_ELEMENT_INTERVAL_LINEARLY_VARYING" {
                format!(
                    "{keyword}({finish},{angles},{})",
                    self.reference_list(&rec.sections, RefRole::Other)
                )
            } else {
                format!("{keyword}({finish},{angles})")
            };
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.curve_element_end_offsets {
            let body = format!(
                "CURVE_ELEMENT_END_OFFSET({},{})",
                self.select_opt(rec.coordinate_system.as_deref()),
                self.number_list(&rec.offset_vector)?
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.curve_element_end_releases {
            let body = format!(
                "CURVE_ELEMENT_END_RELEASE({},{})",
                self.select_opt(rec.coordinate_system.as_deref()),
                self.reference_list(&rec.releases, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.section_relationships {
            let keyword = match rec.keyword.as_str() {
                "fea_curve_section_geometric_relationship" => {
                    "FEA_CURVE_SECTION_GEOMETRIC_RELATIONSHIP"
                }
                _ => "FEA_SURFACE_SECTION_GEOMETRIC_RELATIONSHIP",
            };
            let body = format!(
                "{keyword}({},{})",
                self.reference(rec.section, RefRole::Other),
                self.reference(rec.item, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.groups {
            let body = format!(
                "FEA_GROUP({},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.reference(rec.model, RefRole::Other)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.node_definitions {
            let body = format!(
                "NODE_DEFINITION({},{},{},{})",
                self.string_opt(rec.name.as_deref()),
                self.string_opt(rec.description.as_deref()),
                self.reference(rec.of_shape, RefRole::Other),
                self.bool_opt(rec.product_definitional)
            );
            self.add_record(rec.entity_id, body)?;
        }
        for rec in &model.auxiliaries {
            let keyword = fea_aux_keyword(&rec.keyword)?;
            let mut parts = Vec::with_capacity(rec.params.len());
            for param in &rec.params {
                parts.push(self.fea_value(param)?);
            }
            let body = format!("{keyword}({})", parts.join(","));
            self.add_record(rec.entity_id, body)?;
        }
        Ok(())
    }

    fn add_record(&mut self, id: u64, body: String) -> Result<(), WriteError> {
        if id == 0 {
            return Err(WriteError::Invalid("FEA entity id must be nonzero"));
        }
        if self.rows.contains_key(&id) || !self.defined.insert(id) {
            return Err(WriteError::Invalid("duplicate FEA entity id"));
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

    fn int_opt(&self, value: Option<i64>) -> String {
        match value {
            Some(value) => format!("{value}"),
            None => "$".into(),
        }
    }

    fn real_opt(&self, value: Option<f64>) -> Result<String, WriteError> {
        match value {
            Some(value) => real(value),
            None => Ok("$".into()),
        }
    }

    fn number_list(&self, values: &[f64]) -> Result<String, WriteError> {
        let mut parts = Vec::with_capacity(values.len());
        for &value in values {
            parts.push(real(value)?);
        }
        Ok(format!("({})", parts.join(",")))
    }

    fn string_list(&self, values: &[String]) -> String {
        let parts: Vec<String> = values
            .iter()
            .map(|value| format!("'{}'", escape_text(value)))
            .collect();
        format!("({})", parts.join(","))
    }

    fn enum_token(&self, value: Option<&str>) -> String {
        match value {
            Some(value) => format!(".{value}."),
            None => "$".into(),
        }
    }

    fn select_opt(&self, value: Option<&str>) -> String {
        match value {
            Some(value) => select_token(value),
            None => "$".into(),
        }
    }

    fn select_list(&self, values: &[String]) -> String {
        let parts: Vec<String> = values.iter().map(|value| select_token(value)).collect();
        format!("({})", parts.join(","))
    }

    fn measured_list(&self, values: &[Option<f64>]) -> Result<String, WriteError> {
        let mut parts = Vec::with_capacity(values.len());
        for value in values {
            parts.push(match value {
                Some(value) => format!("CONTEXT_DEPENDENT_MEASURE({})", real(*value)?),
                None => "UNSPECIFIED_VALUE(.UNSPECIFIED.)".into(),
            });
        }
        Ok(format!("({})", parts.join(",")))
    }

    fn typed_measure(&self, kind: Option<&str>, value: Option<f64>) -> Result<String, WriteError> {
        match (kind, value) {
            (Some(kind), Some(value)) => Ok(format!("{kind}({})", real(value)?)),
            (Some(kind), None) => Ok(format!("{kind}($)")),
            (None, Some(value)) => real(value),
            (None, None) => Ok("$".into()),
        }
    }

    fn typed_tensor(&self, kind: Option<&str>, constants: &[f64]) -> Result<String, WriteError> {
        match kind {
            Some(kind) => Ok(format!("{kind}({})", self.number_list(constants)?)),
            None => Ok("$".into()),
        }
    }

    fn typed_field_value(
        &self,
        kind: Option<&str>,
        constants: &[f64],
    ) -> Result<String, WriteError> {
        let Some(kind) = kind else {
            return Ok("$".into());
        };
        let kind_upper = kind.to_ascii_uppercase();
        if kind_upper == "UNSPECIFIED_VALUE" {
            return Ok("UNSPECIFIED_VALUE(.UNSPECIFIED.)".into());
        }
        if constants.is_empty() {
            return Ok(format!("{kind}($)"));
        }
        if constants.len() == 1
            && matches!(
                kind_upper.as_str(),
                "SCALAR" | "ISOTROPIC_SYMMETRIC_TENSOR2_3D"
            )
        {
            return Ok(format!("{kind}({})", real(constants[0])?));
        }
        Ok(format!("{kind}({})", self.number_list(constants)?))
    }

    fn field_value_opt(&self, value: Option<&FeaFieldValueRecord>) -> Result<String, WriteError> {
        match value {
            Some(value) => self.typed_field_value(value.value_kind.as_deref(), &value.constants),
            None => Ok("$".into()),
        }
    }

    fn field_value_list(&self, values: &[FeaFieldValueRecord]) -> Result<String, WriteError> {
        let mut parts = Vec::with_capacity(values.len());
        for value in values {
            parts.push(self.typed_field_value(value.value_kind.as_deref(), &value.constants)?);
        }
        Ok(format!("({})", parts.join(",")))
    }

    fn typed_variable(&self, kind: Option<&str>, variable: Option<&str>) -> String {
        match (kind, variable) {
            (Some(kind), Some(value)) => format!("{kind}({})", select_token(value)),
            (Some(kind), None) => format!("{kind}($)"),
            (None, Some(value)) => select_token(value),
            (None, None) => "$".into(),
        }
    }

    fn fea_value(&mut self, value: &FeaValue) -> Result<String, WriteError> {
        match value {
            FeaValue::Unset => Ok("$".into()),
            FeaValue::Derived => Ok("*".into()),
            FeaValue::Str(text) => Ok(format!("'{}'", escape_text(text))),
            FeaValue::Binary(text) => Ok(format!("\"{text}\"")),
            FeaValue::Int(value) => Ok(format!("{value}")),
            FeaValue::Real(value) => real(*value),
            FeaValue::Enumeration(token) => Ok(format!(".{}.", token.to_ascii_uppercase())),
            FeaValue::Reference(id) => Ok(self.remember(*id, RefRole::Other)),
            FeaValue::Typed(name, inner) => Ok(format!(
                "{}({})",
                name.to_ascii_uppercase(),
                self.fea_value(inner)?
            )),
            FeaValue::List(items) => {
                let mut parts = Vec::with_capacity(items.len());
                for item in items {
                    parts.push(self.fea_value(item)?);
                }
                Ok(format!("({})", parts.join(",")))
            }
        }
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
            RefRole::MassUnit => Ok("(MASS_UNIT() NAMED_UNIT(*) SI_UNIT(.KILO.,.GRAM.))".into()),
            RefRole::Other => {
                let point = self.ensure_point()?;
                let z = self.ensure_direction_z()?;
                let x = self.ensure_direction_x()?;
                Ok(format!("AXIS2_PLACEMENT_3D('',#{point},#{z},#{x})"))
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

    fn alloc_extra(&mut self, body: String) -> u64 {
        let id = self.next_extra;
        self.next_extra += 1;
        self.rows.insert(id, body);
        id
    }
}

/// Uppercase keywords of the generic FEA auxiliary entities, in the same
/// order as `FEA_AUX_ENTITIES` in the extractor.
const FEA_AUX_KEYWORDS: &[&str] = &[
    "FEA_MATERIAL_PROPERTY_REPRESENTATION_ITEM",
    "FEA_REPRESENTATION_ITEM",
];

fn fea_aux_keyword(keyword: &str) -> Result<&'static str, WriteError> {
    FEA_AUX_KEYWORDS
        .iter()
        .copied()
        .find(|known| known.eq_ignore_ascii_case(keyword))
        .ok_or(WriteError::Invalid("unknown FEA auxiliary keyword"))
}

/// One select token: an uppercase identifier becomes an enumeration, anything
/// else a quoted string (the extractor reads both into the same text).
fn select_token(value: &str) -> String {
    let is_enum = !value.is_empty()
        && value
            .chars()
            .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '_')
        && !value.starts_with(|c: char| c.is_ascii_digit());
    if is_enum {
        format!(".{value}.")
    } else {
        format!("'{}'", escape_text(value))
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::fea::FEA_AUX_ENTITIES;
    use crate::test_support::parse_text;

    const FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#4=CARTESIAN_POINT('',(0.,0.,0.));\n\
#5=DIRECTION('',(0.,0.,1.));\n\
#6=AXIS2_PLACEMENT_3D('',#4,#5,#5);\n\
#10=FEA_MODEL_3D('model',(#6),#3,'software',('CODE'),'desc','LINEAR_STATIC');\n\
#11=FEA_MODEL_DEFINITION('def','desc',#4,.T.);\n\
#12=DATA_ENVIRONMENT('env','ambient',(#10));\n\
#13=CONTROL(#10,'ctrl','src','desc',('opt1','opt2'),('solver'));\n\
#14=SPECIFIED_STATE('s0','desc0');\n\
#15=STATE('s1','desc1');\n\
#16=CALCULATED_STATE('s2','desc2');\n\
#17=CONTROL_LINEAR_STATIC_ANALYSIS_STEP(#13,'step',1,#14,'desc',#18);\n\
#18=CONTROL_LINEAR_STATIC_LOAD_INCREMENT_PROCESS('proc','long',#14);\n\
#19=CONTROL_RESULT_RELATIONSHIP(#17,#20);\n\
#20=RESULT('R1','desc','RESULTS STATIC');\n\
#21=RESULT_LINEAR_STATIC_ANALYSIS_SUB_STEP(#17,#20,#16);\n\
#22=STATE_RELATIONSHIP('rel','desc',#15,#16);\n\
#23=OUTPUT_REQUEST_STATE('req','desc',(#17));\n\
#24=STRUCTURAL_RESPONSE_PROPERTY('srp','desc',#11);\n\
#25=STRUCTURAL_RESPONSE_PROPERTY_DEFINITION_REPRESENTATION(#24,#10);\n\
#26=FEA_AXIS2_PLACEMENT_3D('cs',#4,#5,#5,.CARTESIAN.,'coord');\n\
#27=ARBITRARY_VOLUME_3D_ELEMENT_COORDINATE_SYSTEM('arb',#26);\n\
#28=FEA_PARAMETRIC_POINT('p',(1.,2.,3.));\n\
#29=NODE('n1',(#26),#3,#10);\n\
#30=DUMMY_NODE('n2',(#26),#3,#10);\n\
#31=NODE_SET('set',(#29,#30));\n\
#32=NODE_GROUP('group','desc',#10,(#29));\n\
#33=FREEDOMS_LIST((ENUMERATED_DEGREE_OF_FREEDOM(.X_TRANSLATION.),ENUMERATED_DEGREE_OF_FREEDOM(.Y_TRANSLATION.)));\n\
#34=FREEDOM_AND_COEFFICIENT(ENUMERATED_DEGREE_OF_FREEDOM(.X_TRANSLATION.),CONTEXT_DEPENDENT_MEASURE(1.5));\n\
#35=NODAL_FREEDOM_VALUES(#23,#32,#26,#33,(CONTEXT_DEPENDENT_MEASURE(2.0),UNSPECIFIED_VALUE(.UNSPECIFIED.)));\n\
#36=NODAL_FREEDOM_ACTION_DEFINITION(#14,#32,#26,#33,(CONTEXT_DEPENDENT_MEASURE(-3.0)),.APPLIED_LOADS.);\n\
#37=SINGLE_POINT_CONSTRAINT_ELEMENT('c',(#17),#32,#26,(#34),'constraint');\n\
#38=SINGLE_POINT_CONSTRAINT_ELEMENT_VALUES(#14,#37,#33,(CONTEXT_DEPENDENT_MEASURE(0.0)));\n\
#39=FEA_MASS_DENSITY('rho',0.5);\n\
#40=FEA_LINEAR_ELASTICITY('el',FEA_ISOTROPIC_SYMMETRIC_TENSOR4_3D((1000.,0.3)));\n\
#41=FEA_TANGENTIAL_COEFFICIENT_OF_LINEAR_THERMAL_EXPANSION('th',ANISOTROPIC_SYMMETRIC_TENSOR2_3D((1.,2.,3.,4.,5.,6.)));\n\
#42=FEA_MATERIAL_PROPERTY_REPRESENTATION(#24,#10,#12);\n\
#43=ELEMENT_MATERIAL('mat','desc',(#39,#40,#41,#42));\n\
#44=VOLUME_3D_ELEMENT_DESCRIPTOR(.LINEAR.,'tet',(ENUMERATED_VOLUME_ELEMENT_PURPOSE(.STRESS_DISPLACEMENT.),APPLICATION_DEFINED_ELEMENT_PURPOSE('Custom')),.TETRAHEDRON.);\n\
#45=VOLUME_3D_ELEMENT_REPRESENTATION('e1',(#6,#28),#3,(#29,#30),#10,#44,#43);\n\
#46=ELEMENT_GROUP('eg','desc',#10,(#45));\n\
#47=VOLUME_3D_ELEMENT_GROUP('vg','desc',#10,(#45));\n\
#48=ANALYSIS_ITEM_WITHIN_REPRESENTATION('ai','desc',#45,#10);\n\
#49=ELEMENT_GEOMETRIC_RELATIONSHIP(#45,#48,ELEMENT_VOLUME(.VOLUME.));\n\
#50=VOLUME_ELEMENT_LOCATION(#28);\n\
#51=VOLUME_3D_ELEMENT_VALUE_AND_LOCATION(ANISOTROPIC_SYMMETRIC_TENSOR2_3D((1.,2.,3.,4.,5.,6.)),#50,#26);\n\
#52=VOLUME_3D_ELEMENT_LOCATION_POINT_VARIABLE_VALUES(#23,#47,.F.,(#51),VOLUME_TENSOR2_3D_VARIABLE(.STRESS.));\n\
#53=VOLUME_3D_ELEMENT_BOUNDARY_CONSTANT_SPECIFIED_VARIABLE_VALUE(#14,#45,SCALAR(100.),BOUNDARY_SURFACE_SCALAR_VARIABLE(.PRESSURE.),3,#27);\n\
#54=MASS_MEASURE_WITH_UNIT(MASS_MEASURE(2.5),#1);\n\
#55=VOLUME_3D_ELEMENT_CONSTANT_SPECIFIED_VARIABLE_VALUE(#14,#45,TENSOR1_3D((1.,2.,3.)),VOLUME_VECTOR_3D_VARIABLE(.DISPLACEMENT.),#26);\n\
#56=VOLUME_3D_WHOLE_ELEMENT_VARIABLE_VALUE(#23,#45,SCALAR(2.5),AGGREGATED_SCALAR_VARIABLE(.VOLUME.),$);\n\
#57=VOLUME_3D_ELEMENT_NODAL_SPECIFIED_VARIABLE_VALUES(#14,#45,(SCALAR(1.),SCALAR(2.)),.T.,VOLUME_SCALAR_VARIABLE(.TEMPERATURE.));\n\
#58=VOLUME_3D_ELEMENT_BOUNDARY_LOCATION_POINT_VARIABLE_VALUES(#14,#45,.F.,(#51),BOUNDARY_SURFACE_SCALAR_VARIABLE(.PRESSURE.),3);\n\
#59=VOLUME_3D_ELEMENT_BOUNDARY_WHOLE_FACE_VARIABLE_VALUE(#14,#45,TENSOR1_3D((1.,2.,3.)),AGGREGATED_VECTOR_3D_VARIABLE(.TOTAL_APPLIED_FORCE.),4,#27);\n\
#60=VOLUME_3D_ELEMENT_BOUNDARY_NODAL_SPECIFIED_VARIABLE_VALUES(#14,#45,(SCALAR(5.),SCALAR(6.)),.F.,BOUNDARY_SURFACE_SCALAR_VARIABLE(.PRESSURE.),2);\n\
#61=VOLUME_3D_ELEMENT_BOUNDARY_EDGE_LOCATION_POINT_VOLUME_VARIABLE_VALUES(#14,#45,.T.,(#51),BOUNDARY_CURVE_SCALAR_VARIABLE(.NORMAL_FORCE_PER_UNIT_LENGTH.),1);\n\
#62=VOLUME_3D_ELEMENT_BOUNDARY_EDGE_WHOLE_EDGE_VARIABLE_VALUE(#14,#45,TENSOR1_3D((7.,8.,9.)),AGGREGATED_VECTOR_3D_VARIABLE(.CENTRE_OF_MASS_OFFSET.),2,#26);\n\
#63=VOLUME_3D_ELEMENT_BOUNDARY_EDGE_CONSTANT_SPECIFIED_VOLUME_VARIABLE_VALUE(#14,#45,SCALAR(10.),BOUNDARY_CURVE_SCALAR_VARIABLE(.NORMAL_FORCE_PER_UNIT_LENGTH.),3,#27);\n\
#64=VOLUME_3D_ELEMENT_BOUNDARY_EDGE_NODAL_SPECIFIED_VARIABLE_VALUES(#14,#45,(SCALAR(11.),SCALAR(12.)),.T.,BOUNDARY_CURVE_SCALAR_VARIABLE(.NORMAL_FORCE_PER_UNIT_LENGTH.),4);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn fea_round_trip_through_the_writer() {
        let file = parse_text(FIXTURE);
        let options = StepWriteOptions::default();
        let text = write_fea_step(file.fea(), &options).unwrap();
        assert!(text.contains("MASS_UNIT() NAMED_UNIT(*) SI_UNIT(.KILO.,.GRAM.)"));
        let back = parse_text(&text);
        assert_eq!(back.fea(), file.fea());
    }

    #[test]
    fn fea_writer_uses_supplied_external_entities() {
        let file = parse_text(FIXTURE);
        let mut external = BTreeMap::new();
        external.insert(4, "CARTESIAN_POINT('custom',(1.,2.,3.))".to_string());
        let text =
            write_fea_step_with_external(file.fea(), &StepWriteOptions::default(), &external)
                .unwrap();
        assert!(text.contains("#4=CARTESIAN_POINT('custom',(1.,2.,3.));"));
        let back = parse_text(&text);
        assert_eq!(back.fea(), file.fea());
    }

    #[test]
    fn empty_fea_model_is_rejected() {
        let empty = FeaModel::default();
        let result = write_fea_step(&empty, &StepWriteOptions::default());
        assert!(matches!(result, Err(WriteError::Invalid(_))));
    }
    #[test]
    fn fea_auxiliary_entity_lists_agree() {
        assert_eq!(FEA_AUX_ENTITIES.len(), FEA_AUX_KEYWORDS.len());
        for (lower, upper) in FEA_AUX_ENTITIES.iter().zip(FEA_AUX_KEYWORDS) {
            assert_eq!(lower.to_ascii_uppercase(), *upper);
        }
    }

    #[test]
    fn fea_model_alias_and_auxiliary_records_round_trip() {
        let mut text = String::from(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) REPRESENTATION_CONTEXT('C','3D') );\n\
#6=AXIS2_PLACEMENT_3D('',#1,#2,#2);\n\
#10=FEA_MODEL('model',(#6),#3,'software',('CODE'),'desc','LINEAR_STATIC');\n",
        );
        for (index, keyword) in FEA_AUX_ENTITIES.iter().enumerate() {
            let id = 100 + index;
            text.push_str(&format!(
                "#{id}={}('a{index}',#6,(1.,2.5),.SOME_ENUM.,TYPED(FEA_VALUE(3)),\"00FF\",$,*);\n",
                keyword.to_ascii_uppercase()
            ));
        }
        text.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
        let file = parse_text(&text);
        let fea = file.fea();
        assert_eq!(fea.models.len(), 1);
        assert!(!fea.models[0].model_3d);
        assert_eq!(fea.auxiliaries.len(), FEA_AUX_ENTITIES.len());
        for (record, keyword) in fea.auxiliaries.iter().zip(FEA_AUX_ENTITIES) {
            assert_eq!(record.keyword, *keyword);
        }
        let written = write_fea_step(fea, &StepWriteOptions::default()).unwrap();
        assert!(written.contains("FEA_MODEL('model'"));
        let back = parse_text(&written);
        assert_eq!(back.fea(), fea);
    }
    #[test]
    fn fea_node_and_element_representation_subtypes_round_trip() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) REPRESENTATION_CONTEXT('C','3D') );\n\
#6=AXIS2_PLACEMENT_3D('',#1,#2,#2);\n\
#10=FEA_MODEL_3D('model',(#6),#3,'software',('CODE'),'desc','LINEAR_STATIC');\n\
#11=NODE_REPRESENTATION('n1',(#6),#3,#10);\n\
#12=NODE_WITH_VECTOR('n2',(#6),#3,#10);\n\
#13=NODE_WITH_SOLUTION_COORDINATE_SYSTEM('n3',(#6),#3,#10);\n\
#14=ELEMENT_REPRESENTATION('er',(#6),#3,(#11,#12));\n\
#15=SURFACE_3D_ELEMENT_REPRESENTATION('se',(#6),#3,(#11),#10,#16,#17,#18);\n\
#19=CURVE_3D_ELEMENT_REPRESENTATION('ce',(#6),#3,(#12),#10,#20,#21,#18);\n\
#16=SURFACE_ELEMENT_DESCRIPTOR('d',());\n\
#17=SURFACE_ELEMENT_PROPERTY('p');\n\
#18=ELEMENT_MATERIAL('m','desc',());\n\
#20=CURVE_ELEMENT_DESCRIPTOR('cd',());\n\
#21=CURVE_ELEMENT_PROPERTY('cp');\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let fea = file.fea();
        assert_eq!(fea.nodes.len(), 3);
        assert_eq!(fea.elements.len(), 3);
        assert_eq!(fea.elements[1].property, Some(17));
        assert_eq!(fea.elements[2].property, Some(21));
        let written = write_fea_step(fea, &StepWriteOptions::default()).unwrap();
        assert!(written.contains("NODE_REPRESENTATION('n1',(#6),#3,#10);"));
        assert!(written.contains("NODE_WITH_VECTOR('n2',(#6),#3,#10);"));
        assert!(written.contains("NODE_WITH_SOLUTION_COORDINATE_SYSTEM('n3',(#6),#3,#10);"));
        assert!(written.contains("ELEMENT_REPRESENTATION('er',(#6),#3,(#11,#12));"));
        assert!(
            written
                .contains("SURFACE_3D_ELEMENT_REPRESENTATION('se',(#6),#3,(#11),#10,#16,#17,#18);")
        );
        assert!(
            written
                .contains("CURVE_3D_ELEMENT_REPRESENTATION('ce',(#6),#3,(#12),#10,#20,#21,#18);")
        );
        let back = parse_text(&written);
        assert_eq!(back.fea(), fea);
    }
    #[test]
    fn fea_extended_material_properties_round_trip() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) REPRESENTATION_CONTEXT('C','3D') );\n\
#6=AXIS2_PLACEMENT_3D('',#1,#2,#2);\n\
#10=FEA_MODEL_3D('model',(#6),#3,'software',('CODE'),'desc','LINEAR_STATIC');\n\
#11=FEA_AREA_DENSITY('area',2.5);\n\
#12=FEA_MOISTURE_ABSORPTION('moist',ANISOTROPIC_SYMMETRIC_TENSOR2_3D((1.,2.,3.,4.,5.,6.)));\n\
#13=FEA_SECANT_COEFFICIENT_OF_LINEAR_THERMAL_EXPANSION('sec',ANISOTROPIC_SYMMETRIC_TENSOR2_3D((1.,2.,3.,4.,5.,6.)),20.);\n\
#14=FEA_SHELL_BENDING_STIFFNESS('bend',FEA_ISOTROPIC_SYMMETRIC_TENSOR4_2D((1.,2.,3.,4.,5.,6.,7.)));\n\
#15=FEA_SHELL_MEMBRANE_BENDING_COUPLING_STIFFNESS('couple',FEA_ISOTROPIC_SYMMETRIC_TENSOR4_2D((1.,2.,3.,4.,5.,6.,7.)));\n\
#16=FEA_SHELL_MEMBRANE_STIFFNESS('memb',FEA_ISOTROPIC_SYMMETRIC_TENSOR4_2D((1.,2.,3.,4.,5.,6.,7.)));\n\
#17=FEA_SHELL_SHEAR_STIFFNESS('shear',FEA_ISOTROPIC_SYMMETRIC_TENSOR2_2D((1.,2.,3.)));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let fea = file.fea();
        assert_eq!(fea.material_properties.len(), 7);
        assert_eq!(fea.material_properties[2].reference_temperature, Some(20.0));
        let written = write_fea_step(fea, &StepWriteOptions::default()).unwrap();
        for keyword in [
            "FEA_AREA_DENSITY('area',2.5);",
            "FEA_MOISTURE_ABSORPTION('moist',ANISOTROPIC_SYMMETRIC_TENSOR2_3D((1.0,2.0,3.0,4.0,5.0,6.0)));",
            "FEA_SECANT_COEFFICIENT_OF_LINEAR_THERMAL_EXPANSION('sec',ANISOTROPIC_SYMMETRIC_TENSOR2_3D((1.0,2.0,3.0,4.0,5.0,6.0)),20.0);",
            "FEA_SHELL_BENDING_STIFFNESS('bend',FEA_ISOTROPIC_SYMMETRIC_TENSOR4_2D((1.0,2.0,3.0,4.0,5.0,6.0,7.0)));",
            "FEA_SHELL_MEMBRANE_BENDING_COUPLING_STIFFNESS('couple',FEA_ISOTROPIC_SYMMETRIC_TENSOR4_2D((1.0,2.0,3.0,4.0,5.0,6.0,7.0)));",
            "FEA_SHELL_MEMBRANE_STIFFNESS('memb',FEA_ISOTROPIC_SYMMETRIC_TENSOR4_2D((1.0,2.0,3.0,4.0,5.0,6.0,7.0)));",
            "FEA_SHELL_SHEAR_STIFFNESS('shear',FEA_ISOTROPIC_SYMMETRIC_TENSOR2_2D((1.0,2.0,3.0)));",
        ] {
            assert!(written.contains(keyword), "missing {keyword}\n{written}");
        }
        let back = parse_text(&written);
        assert_eq!(back.fea(), fea);
    }
    #[test]
    fn fea_coordinate_curve_group_and_node_records_round_trip() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) REPRESENTATION_CONTEXT('C','3D') );\n\
#6=AXIS2_PLACEMENT_3D('',#1,#2,#2);\n\
#10=FEA_MODEL_3D('model',(#6),#3,'software',('CODE'),'desc','LINEAR_STATIC');\n\
#20=ALIGNED_CURVE_3D_ELEMENT_COORDINATE_SYSTEM('a',#21);\n\
#21=FEA_AXIS2_PLACEMENT_3D('cs',#1,#2,#2,.CARTESIAN.,'d');\n\
#22=ALIGNED_SURFACE_3D_ELEMENT_COORDINATE_SYSTEM('b',#21);\n\
#23=CONSTANT_SURFACE_3D_ELEMENT_COORDINATE_SYSTEM('c',2,0.5);\n\
#24=PARAMETRIC_CURVE_3D_ELEMENT_COORDINATE_DIRECTION('d',#2);\n\
#25=PARAMETRIC_CURVE_3D_ELEMENT_COORDINATE_SYSTEM('e',#24);\n\
#26=PARAMETRIC_SURFACE_3D_ELEMENT_COORDINATE_SYSTEM('f',1,0.25);\n\
#27=CURVE_3D_ELEMENT_PROPERTY('p','desc',(#28),(#29),(#30));\n\
#28=CURVE_ELEMENT_INTERVAL(#31,#32);\n\
#29=CURVE_ELEMENT_END_OFFSET(.CURVE_START.,(1.,2.,3.));\n\
#30=CURVE_ELEMENT_END_RELEASE(.CURVE_END.,(#33));\n\
#31=CURVE_ELEMENT_LOCATION(#34);\n\
#32=EULER_ANGLES((1.,2.,3.));\n\
#33=CURVE_ELEMENT_END_RELEASE_PACKET(.F.,#32);\n\
#34=FEA_PARAMETRIC_POINT('pt',(1.,2.,3.,4.));\n\
#35=CURVE_ELEMENT_INTERVAL_CONSTANT(#31,#32,#36);\n\
#36=CURVE_ELEMENT_SECTION_DEFINITION('s');\n\
#37=CURVE_ELEMENT_INTERVAL_LINEARLY_VARYING(#31,#32,(#36,#38));\n\
#38=CURVE_ELEMENT_SECTION_DEFINITION('s2');\n\
#39=FEA_CURVE_SECTION_GEOMETRIC_RELATIONSHIP(#36,#40);\n\
#40=ANALYSIS_ITEM_WITHIN_REPRESENTATION('ai','d',#41,#10);\n\
#41=ELEMENT_GROUP('eg','desc',#10,());\n\
#42=FEA_SURFACE_SECTION_GEOMETRIC_RELATIONSHIP(#43,#40);\n\
#43=SURFACE_SECTION('ss');\n\
#44=FEA_GROUP('g','desc',#10);\n\
#45=NODE_DEFINITION('nd','desc',#46,.T.);\n\
#46=SHAPE_ASPECT('sa','',#10,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let fea = file.fea();
        assert_eq!(fea.element_coordinate_systems.len(), 6);
        assert_eq!(fea.curve_element_properties.len(), 1);
        assert_eq!(fea.curve_element_locations.len(), 1);
        assert_eq!(fea.curve_element_intervals.len(), 3);
        assert_eq!(fea.curve_element_end_offsets.len(), 1);
        assert_eq!(fea.curve_element_end_releases.len(), 1);
        assert_eq!(fea.section_relationships.len(), 2);
        assert_eq!(fea.groups.len(), 1);
        assert_eq!(fea.node_definitions.len(), 1);
        assert!(fea.auxiliaries.is_empty());
        let written = write_fea_step(fea, &StepWriteOptions::default()).unwrap();
        for snippet in [
            "ALIGNED_CURVE_3D_ELEMENT_COORDINATE_SYSTEM('a',#21);",
            "ALIGNED_SURFACE_3D_ELEMENT_COORDINATE_SYSTEM('b',#21);",
            "CONSTANT_SURFACE_3D_ELEMENT_COORDINATE_SYSTEM('c',2,0.5);",
            "PARAMETRIC_CURVE_3D_ELEMENT_COORDINATE_DIRECTION('d',#2);",
            "PARAMETRIC_CURVE_3D_ELEMENT_COORDINATE_SYSTEM('e',#24);",
            "PARAMETRIC_SURFACE_3D_ELEMENT_COORDINATE_SYSTEM('f',1,0.25);",
            "CURVE_3D_ELEMENT_PROPERTY('p','desc',(#28),(#29),(#30));",
            "CURVE_ELEMENT_LOCATION(#34);",
            "CURVE_ELEMENT_INTERVAL(#31,#32);",
            "CURVE_ELEMENT_INTERVAL_CONSTANT(#31,#32,#36);",
            "CURVE_ELEMENT_INTERVAL_LINEARLY_VARYING(#31,#32,(#36,#38));",
            "CURVE_ELEMENT_END_OFFSET(.CURVE_START.,(1.0,2.0,3.0));",
            "CURVE_ELEMENT_END_RELEASE(.CURVE_END.,(#33));",
            "FEA_CURVE_SECTION_GEOMETRIC_RELATIONSHIP(#36,#40);",
            "FEA_SURFACE_SECTION_GEOMETRIC_RELATIONSHIP(#43,#40);",
            "FEA_GROUP('g','desc',#10);",
            "NODE_DEFINITION('nd','desc',#46,.T.);",
        ] {
            assert!(written.contains(snippet), "missing {snippet}\n{written}");
        }
        let back = parse_text(&written);
        assert_eq!(back.fea(), fea);
    }
}
