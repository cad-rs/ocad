//! AP242 finite-element analysis records: models, controls, states, results,
//! nodes and groups, elements and materials, coordinate systems, freedoms,
//! constraints, loads and analysis results.

use std::collections::BTreeMap;

use crate::access::{
    boolean_at, entities_matching, enum_at, integer_at, number_at, number_of, reference_at,
    references_at, simple_keyword, string_at,
};
use crate::geom::MappedFile;
use crate::parser::{Entity, Param};

/// One finite-element model representation (`FEA_MODEL_3D`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaModelRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Whether the entity is `FEA_MODEL_3D` rather than `FEA_MODEL`.
    pub model_3d: bool,
    /// Model name.
    pub name: Option<String>,
    /// Representation item references.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
    /// Creating software name.
    pub creating_software: Option<String>,
    /// Intended analysis codes.
    pub intended_analysis_codes: Vec<String>,
    /// Model description.
    pub description: Option<String>,
    /// Analysis type token.
    pub analysis_type: Option<String>,
}

/// One finite-element model definition (`FEA_MODEL_DEFINITION`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaModelDefinitionRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Definition name.
    pub name: Option<String>,
    /// Definition description.
    pub description: Option<String>,
    /// Owning product-definition shape.
    pub of_shape: Option<u64>,
    /// Product-definitional flag, when present.
    pub product_definitional: Option<bool>,
}

/// One data environment (`DATA_ENVIRONMENT`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaDataEnvironmentRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Environment name.
    pub name: Option<String>,
    /// Environment description.
    pub description: Option<String>,
    /// Element references (property-definition representations).
    pub elements: Vec<u64>,
}

/// One analysis control (`CONTROL`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaControlRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Referenced model.
    pub model: Option<u64>,
    /// Control name.
    pub name: Option<String>,
    /// Control source.
    pub source: Option<String>,
    /// Control description.
    pub description: Option<String>,
    /// Option strings in written order.
    pub options: Vec<String>,
}

/// One linear-static analysis step control (`CONTROL_LINEAR_STATIC_ANALYSIS_STEP`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaControlStepRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Controlling `CONTROL`.
    pub control: Option<u64>,
    /// Step name.
    pub name: Option<String>,
    /// Step number.
    pub step_number: Option<i64>,
    /// Referenced state.
    pub state: Option<u64>,
    /// Step description.
    pub description: Option<String>,
    /// Referenced load-increment process.
    pub process: Option<u64>,
}

/// One linear-static load-increment process (`CONTROL_LINEAR_STATIC_LOAD_INCREMENT_PROCESS`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaLoadProcessRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Process name.
    pub name: Option<String>,
    /// Process description.
    pub description: Option<String>,
    /// Optional referenced state.
    pub state: Option<u64>,
}

/// One control/result relationship (`CONTROL_RESULT_RELATIONSHIP`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaControlResultRelationshipRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Related control step.
    pub control_step: Option<u64>,
    /// Related result sub-step.
    pub result_sub_step: Option<u64>,
}

/// State subtype.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeaStateKind {
    /// `SPECIFIED_STATE`.
    Specified,
    /// `STATE`.
    State,
    /// `CALCULATED_STATE`.
    Calculated,
}

/// One state record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaStateRecord {
    /// Entity id.
    pub entity_id: u64,
    /// State subtype.
    pub kind: FeaStateKind,
    /// State name.
    pub name: Option<String>,
    /// State description.
    pub description: Option<String>,
}

/// One output-request state (`OUTPUT_REQUEST_STATE`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaOutputRequestRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Request name.
    pub name: Option<String>,
    /// Request description.
    pub description: Option<String>,
    /// Requested control/result references.
    pub requests: Vec<u64>,
}

/// One state relationship (`STATE_RELATIONSHIP`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaStateRelationshipRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Relationship name.
    pub name: Option<String>,
    /// Relationship description.
    pub description: Option<String>,
    /// Relating state.
    pub relating: Option<u64>,
    /// Related state.
    pub related: Option<u64>,
}

/// One analysis result (`RESULT`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaResultRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Result name.
    pub name: Option<String>,
    /// Result description.
    pub description: Option<String>,
    /// Result kind/type string.
    pub kind: Option<String>,
}

/// One linear-static result sub-step (`RESULT_LINEAR_STATIC_ANALYSIS_SUB_STEP`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaResultSubStepRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Controlling analysis step.
    pub control_step: Option<u64>,
    /// Referenced result.
    pub result: Option<u64>,
    /// Calculated state.
    pub calculated_state: Option<u64>,
}

/// One structural-response property (`STRUCTURAL_RESPONSE_PROPERTY`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaStructuralResponsePropertyRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Property name.
    pub name: Option<String>,
    /// Property description.
    pub description: Option<String>,
    /// Property definition reference.
    pub definition: Option<u64>,
}

/// One structural-response property representation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaStructuralResponseRepresentationRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Property definition reference.
    pub definition: Option<u64>,
    /// Used representation reference.
    pub used_representation: Option<u64>,
}

/// One finite-element node or dummy node (`NODE` / `DUMMY_NODE`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaNodeRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Lowercase source keyword (`node`, `dummy_node`, `node_representation`,
    /// `node_with_vector`, `node_with_solution_coordinate_system`).
    pub keyword: String,
    /// Whether this is a `DUMMY_NODE`.
    pub dummy: bool,
    /// Node name.
    pub name: Option<String>,
    /// Node representation item references.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
    /// Owning model reference.
    pub model: Option<u64>,
}

/// One node set (`NODE_SET`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaNodeSetRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Set name.
    pub name: Option<String>,
    /// Node references.
    pub nodes: Vec<u64>,
}

/// One node group (`NODE_GROUP`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaNodeGroupRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Group name.
    pub name: Option<String>,
    /// Group description.
    pub description: Option<String>,
    /// Owning model reference.
    pub model: Option<u64>,
    /// Node references.
    pub nodes: Vec<u64>,
}

/// One finite-element coordinate system (`FEA_AXIS2_PLACEMENT_3D`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaCoordinateSystemRecord {
    /// Entity id.
    pub entity_id: u64,
    /// System name.
    pub name: Option<String>,
    /// Placement location reference.
    pub location: Option<u64>,
    /// Placement axis reference.
    pub axis: Option<u64>,
    /// Placement reference direction.
    pub ref_direction: Option<u64>,
    /// Coordinate-system type token.
    pub system_type: Option<String>,
    /// System description.
    pub description: Option<String>,
}

/// One arbitrary volume-element coordinate system.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaArbitraryCoordinateSystemRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Coordinate-system name.
    pub name: Option<String>,
    /// Referenced placement.
    pub coordinate_system: Option<u64>,
}

/// One parametric point (`FEA_PARAMETRIC_POINT`).
#[derive(Debug, Clone, PartialEq)]
pub struct FeaParametricPointRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Point name.
    pub name: Option<String>,
    /// Parametric coordinates.
    pub coordinates: Vec<f64>,
}

/// One volume element representation (`VOLUME_3D_ELEMENT_REPRESENTATION`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaElementRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Lowercase source keyword (`volume_3d_element_representation`,
    /// `surface_3d_element_representation`, `curve_3d_element_representation`
    /// or `element_representation`).
    pub keyword: String,
    /// Element name.
    pub name: Option<String>,
    /// Representation item references.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
    /// Referenced node ids.
    pub nodes: Vec<u64>,
    /// Owning model reference.
    pub model: Option<u64>,
    /// Element descriptor reference.
    pub descriptor: Option<u64>,
    /// Surface/curve element property reference, when present.
    pub property: Option<u64>,
    /// Material reference.
    pub material: Option<u64>,
}

/// One volume element descriptor (`VOLUME_3D_ELEMENT_DESCRIPTOR`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaElementDescriptorRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Topology-order token.
    pub topology_order: Option<String>,
    /// Descriptor description.
    pub description: Option<String>,
    /// Purpose tokens/strings.
    pub purposes: Vec<String>,
    /// Element-shape token.
    pub shape: Option<String>,
}

/// One finite-element group (`ELEMENT_GROUP` / `VOLUME_3D_ELEMENT_GROUP`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaElementGroupRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Whether this is a `VOLUME_3D_ELEMENT_GROUP`.
    pub volume_3d: bool,
    /// Group name.
    pub name: Option<String>,
    /// Group description.
    pub description: Option<String>,
    /// Owning model reference.
    pub model: Option<u64>,
    /// Element references.
    pub elements: Vec<u64>,
}

/// One element material (`ELEMENT_MATERIAL`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaElementMaterialRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Material identifier.
    pub material_id: Option<String>,
    /// Material description.
    pub description: Option<String>,
    /// Property representation references.
    pub properties: Vec<u64>,
}

/// Finite-element material property kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeaMaterialPropertyKind {
    /// `FEA_LINEAR_ELASTICITY`.
    LinearElasticity,
    /// `FEA_MASS_DENSITY`.
    MassDensity,
    /// `FEA_TANGENTIAL_COEFFICIENT_OF_LINEAR_THERMAL_EXPANSION`.
    ThermalExpansion,
    /// `FEA_AREA_DENSITY`.
    AreaDensity,
    /// `FEA_MOISTURE_ABSORPTION`.
    MoistureAbsorption,
    /// `FEA_SECANT_COEFFICIENT_OF_LINEAR_THERMAL_EXPANSION`.
    SecantThermalExpansion,
    /// `FEA_SHELL_BENDING_STIFFNESS`.
    ShellBendingStiffness,
    /// `FEA_SHELL_MEMBRANE_BENDING_COUPLING_STIFFNESS`.
    ShellMembraneBendingCouplingStiffness,
    /// `FEA_SHELL_MEMBRANE_STIFFNESS`.
    ShellMembraneStiffness,
    /// `FEA_SHELL_SHEAR_STIFFNESS`.
    ShellShearStiffness,
}

/// One finite-element material property item.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaMaterialPropertyRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Property item name.
    pub name: Option<String>,
    /// Property kind.
    pub kind: FeaMaterialPropertyKind,
    /// Scalar value for mass density.
    pub scalar: Option<f64>,
    /// Tensor select name for tensor properties.
    pub tensor_kind: Option<String>,
    /// Tensor constants in written order.
    pub constants: Vec<f64>,
    /// Reference temperature of the secant thermal expansion coefficient.
    pub reference_temperature: Option<f64>,
}

/// One material property representation (`FEA_MATERIAL_PROPERTY_REPRESENTATION`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaMaterialPropertyRepresentationRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Property definition reference.
    pub definition: Option<u64>,
    /// Used representation reference.
    pub used_representation: Option<u64>,
    /// Dependent data environment reference.
    pub dependent_environment: Option<u64>,
}

/// One element/geometry relationship (`ELEMENT_GEOMETRIC_RELATIONSHIP`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaElementGeometricRelationshipRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Referenced element or element group.
    pub element: Option<u64>,
    /// Referenced analysis item.
    pub item: Option<u64>,
    /// Element-aspect token.
    pub aspect: Option<String>,
}

/// One analysis item within a representation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaAnalysisItemRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Item name.
    pub name: Option<String>,
    /// Item description.
    pub description: Option<String>,
    /// Referenced representation item.
    pub item: Option<u64>,
    /// Referenced representation.
    pub representation: Option<u64>,
}

/// One volume element location (`VOLUME_ELEMENT_LOCATION`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaVolumeElementLocationRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Referenced parametric point.
    pub point: Option<u64>,
}

/// One volume element value-and-location record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaVolumeValueAndLocationRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Value select type name.
    pub value_kind: Option<String>,
    /// Tensor constants in written order.
    pub constants: Vec<f64>,
    /// Referenced element location.
    pub location: Option<u64>,
    /// Optional coordinate-system reference.
    pub coordinate_system: Option<u64>,
}

/// One inline field value (`field_value` select).
#[derive(Debug, Clone, PartialEq)]
pub struct FeaFieldValueRecord {
    /// Value select type name.
    pub value_kind: Option<String>,
    /// Numeric components in written order.
    pub constants: Vec<f64>,
}

/// Subtype of a 3D volume/boundary field variable record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeaFieldVariableKind {
    /// `VOLUME_3D_WHOLE_ELEMENT_VARIABLE_VALUE`.
    VolumeWholeElement,
    /// `VOLUME_3D_ELEMENT_CONSTANT_SPECIFIED_VARIABLE_VALUE`.
    VolumeConstantSpecified,
    /// `VOLUME_3D_ELEMENT_NODAL_SPECIFIED_VARIABLE_VALUES`.
    VolumeNodalSpecified,
    /// `VOLUME_3D_ELEMENT_BOUNDARY_LOCATION_POINT_VARIABLE_VALUES`.
    BoundaryLocationPoints,
    /// `VOLUME_3D_ELEMENT_BOUNDARY_WHOLE_FACE_VARIABLE_VALUE`.
    BoundaryWholeFace,
    /// `VOLUME_3D_ELEMENT_BOUNDARY_NODAL_SPECIFIED_VARIABLE_VALUES`.
    BoundaryNodalSpecified,
    /// `VOLUME_3D_ELEMENT_BOUNDARY_EDGE_LOCATION_POINT_VOLUME_VARIABLE_VALUES`.
    BoundaryEdgeLocationPoints,
    /// `VOLUME_3D_ELEMENT_BOUNDARY_EDGE_WHOLE_EDGE_VARIABLE_VALUE`.
    BoundaryEdgeWholeEdge,
    /// `VOLUME_3D_ELEMENT_BOUNDARY_EDGE_CONSTANT_SPECIFIED_VOLUME_VARIABLE_VALUE`.
    BoundaryEdgeConstantSpecified,
    /// `VOLUME_3D_ELEMENT_BOUNDARY_EDGE_NODAL_SPECIFIED_VARIABLE_VALUES`.
    BoundaryEdgeNodalSpecified,
}

/// One remaining 3D volume/boundary field variable record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaFieldVariableValueRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Record subtype.
    pub kind: FeaFieldVariableKind,
    /// State reference.
    pub state: Option<u64>,
    /// Element (or group/descriptor/analysis-item) reference.
    pub element: Option<u64>,
    /// Basis flag on location-point subtypes.
    pub basis: Option<bool>,
    /// Value-and-location references in written order.
    pub values: Vec<u64>,
    /// Inline field values (single value or nodal list).
    pub field_values: Vec<FeaFieldValueRecord>,
    /// Additional-node-value flag on nodal subtypes.
    pub additional_node_values: Option<bool>,
    /// Variable select type name.
    pub variable_kind: Option<String>,
    /// Variable token or application-defined name.
    pub variable: Option<String>,
    /// One-based element face index on boundary surface subtypes.
    pub face: Option<i64>,
    /// One-based element edge index on boundary edge subtypes.
    pub edge: Option<i64>,
    /// Coordinate-system reference on single-value subtypes.
    pub coordinate_system: Option<u64>,
}

/// One volume element variable-values record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaVolumeVariableValuesRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Request state reference.
    pub state: Option<u64>,
    /// Element group reference.
    pub group: Option<u64>,
    /// Boolean flag.
    pub flag: Option<bool>,
    /// Value-and-location references in written order.
    pub values: Vec<u64>,
    /// Variable select type name.
    pub variable_kind: Option<String>,
    /// Variable token.
    pub variable: Option<String>,
}

/// One volume boundary variable value record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaBoundaryVariableValueRecord {
    /// Entity id.
    pub entity_id: u64,
    /// State reference.
    pub state: Option<u64>,
    /// Element reference.
    pub element: Option<u64>,
    /// Value select type name.
    pub value_kind: Option<String>,
    /// Numeric value for scalar field values.
    pub value: Option<f64>,
    /// Numeric components in written order.
    pub constants: Vec<f64>,
    /// Variable select type name.
    pub variable_kind: Option<String>,
    /// Variable token.
    pub variable: Option<String>,
    /// Component/index value.
    pub index: Option<i64>,
    /// Coordinate-system reference.
    pub coordinate_system: Option<u64>,
}

/// One freedoms list (`FREEDOMS_LIST`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaFreedomsListRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Degree-of-freedom tokens.
    pub freedoms: Vec<String>,
}

/// One freedom-and-coefficient record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaFreedomCoefficientRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Degree-of-freedom token.
    pub freedom: Option<String>,
    /// Numeric coefficient value, when present.
    pub coefficient: Option<f64>,
    /// Coefficient select name.
    pub coefficient_kind: Option<String>,
}

/// One nodal freedom values record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaNodalFreedomValuesRecord {
    /// Entity id.
    pub entity_id: u64,
    /// State reference.
    pub state: Option<u64>,
    /// Node group reference.
    pub node_group: Option<u64>,
    /// Coordinate-system reference.
    pub coordinate_system: Option<u64>,
    /// Freedoms-list reference.
    pub freedoms: Option<u64>,
    /// Values (`None` for unspecified entries).
    pub values: Vec<Option<f64>>,
}

/// One nodal freedom action definition record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaNodalFreedomActionRecord {
    /// Entity id.
    pub entity_id: u64,
    /// State reference.
    pub state: Option<u64>,
    /// Node group reference.
    pub node_group: Option<u64>,
    /// Coordinate-system reference.
    pub coordinate_system: Option<u64>,
    /// Freedoms-list reference.
    pub freedoms: Option<u64>,
    /// Values (`None` for unspecified entries).
    pub values: Vec<Option<f64>>,
    /// Action kind token.
    pub action_type: Option<String>,
}

/// One single-point constraint element.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaSinglePointConstraintRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Constraint name.
    pub name: Option<String>,
    /// Referenced control steps.
    pub controls: Vec<u64>,
    /// Node group reference.
    pub node_group: Option<u64>,
    /// Coordinate-system reference.
    pub coordinate_system: Option<u64>,
    /// Freedom-and-coefficient references.
    pub freedoms: Vec<u64>,
    /// Constraint description.
    pub description: Option<String>,
}

/// One single-point constraint values record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaConstraintValuesRecord {
    /// Entity id.
    pub entity_id: u64,
    /// State reference.
    pub state: Option<u64>,
    /// Constraint element reference.
    pub constraint: Option<u64>,
    /// Freedoms-list reference.
    pub freedoms: Option<u64>,
    /// Values (`None` for unspecified entries).
    pub values: Vec<Option<f64>>,
}

/// One standalone mass measure record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaMassMeasureRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Measure value.
    pub value: Option<f64>,
    /// Referenced unit.
    pub unit: Option<u64>,
}

/// One FEA element coordinate-system or parametric-direction record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaElementCoordinateSystemRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Lowercase source keyword.
    pub keyword: String,
    /// Item name.
    pub name: Option<String>,
    /// Referenced coordinate system, orientation or direction.
    pub reference: Option<u64>,
    /// Axis index for surface coordinate systems.
    pub axis: Option<i64>,
    /// Rotation angle in file units for surface coordinate systems.
    pub angle: Option<f64>,
}

/// One curve element property (`CURVE_3D_ELEMENT_PROPERTY`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaCurveElementPropertyRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Property identifier.
    pub property_id: Option<String>,
    /// Property description.
    pub description: Option<String>,
    /// Interval definition references.
    pub intervals: Vec<u64>,
    /// End offset references.
    pub end_offsets: Vec<u64>,
    /// End release references.
    pub end_releases: Vec<u64>,
}

/// One curve element location (`CURVE_ELEMENT_LOCATION`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaCurveElementLocationRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Referenced parametric point.
    pub coordinate: Option<u64>,
}

/// One curve element interval (`CURVE_ELEMENT_INTERVAL*`).
#[derive(Debug, Clone, PartialEq)]
pub struct FeaCurveElementIntervalRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Lowercase source keyword.
    pub keyword: String,
    /// Finish position reference.
    pub finish_position: Option<u64>,
    /// Euler angles reference.
    pub eu_angles: Option<u64>,
    /// Constant-section definition reference.
    pub section: Option<u64>,
    /// Linearly-varying section definition references.
    pub sections: Vec<u64>,
}

/// One curve element end offset (`CURVE_ELEMENT_END_OFFSET`).
#[derive(Debug, Clone, PartialEq)]
pub struct FeaCurveElementEndOffsetRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Coordinate-system select token.
    pub coordinate_system: Option<String>,
    /// Offset vector components.
    pub offset_vector: Vec<f64>,
}

/// One curve element end release (`CURVE_ELEMENT_END_RELEASE`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaCurveElementEndReleaseRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Coordinate-system select token.
    pub coordinate_system: Option<String>,
    /// Release packet references.
    pub releases: Vec<u64>,
}

/// One curve/surface section geometric relationship.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaSectionRelationshipRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Lowercase source keyword.
    pub keyword: String,
    /// Section definition reference.
    pub section: Option<u64>,
    /// Analysis item reference.
    pub item: Option<u64>,
}

/// One FEAgroup (`FEA_GROUP`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaGroupRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Group name.
    pub name: Option<String>,
    /// Group description.
    pub description: Option<String>,
    /// Owning model reference.
    pub model: Option<u64>,
}

/// One node definition (`NODE_DEFINITION`, a shape aspect).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaNodeDefinitionRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Shape aspect name.
    pub name: Option<String>,
    /// Shape aspect description.
    pub description: Option<String>,
    /// Owning shape reference.
    pub of_shape: Option<u64>,
    /// Product-definitional flag.
    pub product_definitional: Option<bool>,
}

/// One parameter value of a generic FEA auxiliary record.
#[derive(Debug, Clone, PartialEq)]
pub enum FeaValue {
    /// `$`.
    Unset,
    /// `*`.
    Derived,
    /// Quoted string.
    Str(String),
    /// Binary literal contents.
    Binary(String),
    /// Integer literal.
    Int(i64),
    /// Real literal.
    Real(f64),
    /// Enumeration token without dots, lowercased.
    Enumeration(String),
    /// `#id`.
    Reference(u64),
    /// Typed parameter `KEYWORD(value)`.
    Typed(String, Box<FeaValue>),
    /// Parenthesized parameter list.
    List(Vec<FeaValue>),
}

impl FeaValue {
    fn from_param(param: &Param) -> Self {
        match param {
            Param::Unset => Self::Unset,
            Param::Derived => Self::Derived,
            Param::Str(value) => Self::Str(value.to_string()),
            Param::Binary(value) => Self::Binary(value.to_string()),
            Param::Int(value) => Self::Int(*value),
            Param::Real(value) => Self::Real(*value),
            Param::Enumeration(value) => Self::Enumeration(value.to_string()),
            Param::Reference(id) => Self::Reference(*id),
            Param::Typed(name, inner) => {
                Self::Typed((**name).clone(), Box::new(Self::from_param(inner)))
            }
            Param::List(items) => Self::List(items.iter().map(Self::from_param).collect()),
            Param::Coords2(values) => {
                Self::List(values.iter().map(|value| Self::Real(*value)).collect())
            }
            Param::Coords3(values) => {
                Self::List(values.iter().map(|value| Self::Real(*value)).collect())
            }
        }
    }
}

/// One FEA entity preserved with its original parameter layout.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaAuxRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Lowercase entity keyword.
    pub keyword: String,
    /// Parameters in written order.
    pub params: Vec<FeaValue>,
}

/// FEA entity keywords preserved as generic parameter records.
pub(crate) const FEA_AUX_ENTITIES: &[&str] = &[
    "fea_material_property_representation_item",
    "fea_representation_item",
];

pub(crate) fn is_fea_aux_entity(keyword: &str) -> bool {
    FEA_AUX_ENTITIES.contains(&keyword)
}

/// All finite-element analysis records extracted from one file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FeaModel {
    /// Model representations in entity-id order.
    pub models: Vec<FeaModelRecord>,
    /// Model definitions in entity-id order.
    pub model_definitions: Vec<FeaModelDefinitionRecord>,
    /// Data environments in entity-id order.
    pub data_environments: Vec<FeaDataEnvironmentRecord>,
    /// Controls in entity-id order.
    pub controls: Vec<FeaControlRecord>,
    /// Control steps in entity-id order.
    pub control_steps: Vec<FeaControlStepRecord>,
    /// Load-increment processes in entity-id order.
    pub load_processes: Vec<FeaLoadProcessRecord>,
    /// Control/result relationships in entity-id order.
    pub control_result_relationships: Vec<FeaControlResultRelationshipRecord>,
    /// States in entity-id order.
    pub states: Vec<FeaStateRecord>,
    /// Output-request states in entity-id order.
    pub output_request_states: Vec<FeaOutputRequestRecord>,
    /// State relationships in entity-id order.
    pub state_relationships: Vec<FeaStateRelationshipRecord>,
    /// Results in entity-id order.
    pub results: Vec<FeaResultRecord>,
    /// Result sub-steps in entity-id order.
    pub result_sub_steps: Vec<FeaResultSubStepRecord>,
    /// Structural-response properties in entity-id order.
    pub structural_response_properties: Vec<FeaStructuralResponsePropertyRecord>,
    /// Structural-response property representations in entity-id order.
    pub structural_response_representations: Vec<FeaStructuralResponseRepresentationRecord>,
    /// Nodes and dummy nodes in entity-id order.
    pub nodes: Vec<FeaNodeRecord>,
    /// Node sets in entity-id order.
    pub node_sets: Vec<FeaNodeSetRecord>,
    /// Node groups in entity-id order.
    pub node_groups: Vec<FeaNodeGroupRecord>,
    /// Coordinate systems in entity-id order.
    pub coordinate_systems: Vec<FeaCoordinateSystemRecord>,
    /// Arbitrary element coordinate systems in entity-id order.
    pub arbitrary_coordinate_systems: Vec<FeaArbitraryCoordinateSystemRecord>,
    /// Parametric points in entity-id order.
    pub parametric_points: Vec<FeaParametricPointRecord>,
    /// Volume element representations in entity-id order.
    pub elements: Vec<FeaElementRecord>,
    /// Element descriptors in entity-id order.
    pub element_descriptors: Vec<FeaElementDescriptorRecord>,
    /// Element groups in entity-id order.
    pub element_groups: Vec<FeaElementGroupRecord>,
    /// Element materials in entity-id order.
    pub element_materials: Vec<FeaElementMaterialRecord>,
    /// Material property items in entity-id order.
    pub material_properties: Vec<FeaMaterialPropertyRecord>,
    /// Material property representations in entity-id order.
    pub material_property_representations: Vec<FeaMaterialPropertyRepresentationRecord>,
    /// Element/geometry relationships in entity-id order.
    pub element_geometric_relationships: Vec<FeaElementGeometricRelationshipRecord>,
    /// Analysis items in entity-id order.
    pub analysis_items: Vec<FeaAnalysisItemRecord>,
    /// Volume element locations in entity-id order.
    pub volume_element_locations: Vec<FeaVolumeElementLocationRecord>,
    /// Volume values and locations in entity-id order.
    pub volume_values_and_locations: Vec<FeaVolumeValueAndLocationRecord>,
    /// Volume variable-values records in entity-id order.
    pub volume_variable_values: Vec<FeaVolumeVariableValuesRecord>,
    /// Boundary variable-value records in entity-id order.
    pub boundary_variable_values: Vec<FeaBoundaryVariableValueRecord>,
    /// Remaining volume/boundary field variable records in entity-id order.
    pub field_variable_values: Vec<FeaFieldVariableValueRecord>,
    /// Freedoms lists in entity-id order.
    pub freedoms_lists: Vec<FeaFreedomsListRecord>,
    /// Freedom-and-coefficient records in entity-id order.
    pub freedom_coefficients: Vec<FeaFreedomCoefficientRecord>,
    /// Nodal freedom values in entity-id order.
    pub nodal_freedom_values: Vec<FeaNodalFreedomValuesRecord>,
    /// Nodal freedom action definitions in entity-id order.
    pub nodal_freedom_actions: Vec<FeaNodalFreedomActionRecord>,
    /// Single-point constraint elements in entity-id order.
    pub constraints: Vec<FeaSinglePointConstraintRecord>,
    /// Single-point constraint values in entity-id order.
    pub constraint_values: Vec<FeaConstraintValuesRecord>,
    /// Standalone mass measures in entity-id order.
    pub mass_measures: Vec<FeaMassMeasureRecord>,
    /// Element coordinate systems and parametric directions in entity-id order.
    pub element_coordinate_systems: Vec<FeaElementCoordinateSystemRecord>,
    /// Curve element properties in entity-id order.
    pub curve_element_properties: Vec<FeaCurveElementPropertyRecord>,
    /// Curve element locations in entity-id order.
    pub curve_element_locations: Vec<FeaCurveElementLocationRecord>,
    /// Curve element intervals in entity-id order.
    pub curve_element_intervals: Vec<FeaCurveElementIntervalRecord>,
    /// Curve element end offsets in entity-id order.
    pub curve_element_end_offsets: Vec<FeaCurveElementEndOffsetRecord>,
    /// Curve element end releases in entity-id order.
    pub curve_element_end_releases: Vec<FeaCurveElementEndReleaseRecord>,
    /// Curve/surface section geometric relationships in entity-id order.
    pub section_relationships: Vec<FeaSectionRelationshipRecord>,
    /// FEAgroups in entity-id order.
    pub groups: Vec<FeaGroupRecord>,
    /// Node definitions in entity-id order.
    pub node_definitions: Vec<FeaNodeDefinitionRecord>,
    /// Auxiliary FEA records preserved generically in entity-id order.
    pub auxiliaries: Vec<FeaAuxRecord>,
}

impl MappedFile {
    /// Finite-element analysis records for this file.
    pub fn fea(&self) -> &FeaModel {
        &self.fea
    }
}

fn typed_name(param: &Param) -> Option<String> {
    match param {
        Param::Typed(name, _) => Some(name.to_ascii_uppercase()),
        _ => None,
    }
}

fn collect_numbers(param: &Param, out: &mut Vec<f64>) {
    match param {
        Param::Real(value) => out.push(*value),
        Param::Int(value) => out.push(*value as f64),
        Param::List(items) => {
            for item in items {
                collect_numbers(item, out);
            }
        }
        Param::Typed(_, inner) => collect_numbers(inner, out),
        _ => {}
    }
}

fn numbers_recursive(param: Option<&Param>) -> Vec<f64> {
    let Some(param) = param else {
        return Vec::new();
    };
    let mut out = Vec::new();
    collect_numbers(param, &mut out);
    out
}

fn field_value_record(param: &Param) -> FeaFieldValueRecord {
    FeaFieldValueRecord {
        value_kind: typed_name(param),
        constants: numbers_recursive(Some(param)),
    }
}

fn field_value_list_at(params: &[Param], index: usize) -> Vec<FeaFieldValueRecord> {
    match params.get(index) {
        Some(Param::List(items)) => items.iter().map(field_value_record).collect(),
        Some(param) => vec![field_value_record(param)],
        None => Vec::new(),
    }
}

fn collect_strings(param: &Param, out: &mut Vec<String>) {
    match param {
        Param::Str(value) => out.push(value.to_string()),
        Param::List(items) => {
            for item in items {
                collect_strings(item, out);
            }
        }
        Param::Typed(_, inner) => collect_strings(inner, out),
        _ => {}
    }
}

fn strings_from(params: &[Param], start: usize) -> Vec<String> {
    let mut out = Vec::new();
    for param in params.iter().skip(start) {
        collect_strings(param, &mut out);
    }
    out
}

fn select_text(param: &Param) -> Option<String> {
    match param {
        Param::Enumeration(token) => Some(token.to_ascii_uppercase()),
        Param::Str(value) if !value.trim().is_empty() => Some(value.to_string()),
        Param::Typed(_, inner) => select_text(inner),
        Param::List(items) => items.iter().find_map(select_text),
        _ => None,
    }
}

fn select_text_at(params: &[Param], index: usize) -> Option<String> {
    select_text(params.get(index)?)
}

fn select_text_list(param: Option<&Param>) -> Vec<String> {
    match param {
        Some(Param::List(items)) => items.iter().filter_map(select_text).collect(),
        Some(param) => select_text(param).into_iter().collect(),
        None => Vec::new(),
    }
}

fn measured_values(param: Option<&Param>) -> Vec<Option<f64>> {
    let Some(Param::List(items)) = param else {
        return Vec::new();
    };
    items
        .iter()
        .map(|item| match item {
            Param::Typed(name, _) if name.as_str() == "unspecified_value" => None,
            Param::Enumeration(_) | Param::Unset | Param::Derived => None,
            other => number_of(other),
        })
        .collect()
}

fn is_fea_keyword(keyword: &str) -> bool {
    matches!(
        keyword,
        "aligned_curve_3d_element_coordinate_system"
            | "aligned_surface_3d_element_coordinate_system"
            | "analysis_item_within_representation"
            | "arbitrary_volume_3d_element_coordinate_system"
            | "calculated_state"
            | "constant_surface_3d_element_coordinate_system"
            | "control"
            | "control_linear_static_analysis_step"
            | "control_linear_static_load_increment_process"
            | "control_result_relationship"
            | "curve_3d_element_property"
            | "curve_3d_element_representation"
            | "curve_element_end_offset"
            | "curve_element_end_release"
            | "curve_element_interval"
            | "curve_element_interval_constant"
            | "curve_element_interval_linearly_varying"
            | "curve_element_location"
            | "data_environment"
            | "dummy_node"
            | "element_geometric_relationship"
            | "element_group"
            | "element_material"
            | "element_representation"
            | "fea_area_density"
            | "fea_axis2_placement_3d"
            | "fea_axis_2_placement_3d"
            | "fea_curve_section_geometric_relationship"
            | "fea_group"
            | "fea_linear_elasticity"
            | "fea_mass_density"
            | "fea_material_property_representation"
            | "fea_model"
            | "fea_model_3d"
            | "fea_model_definition"
            | "fea_moisture_absorption"
            | "fea_parametric_point"
            | "fea_secant_coefficient_of_linear_thermal_expansion"
            | "fea_shell_bending_stiffness"
            | "fea_shell_membrane_bending_coupling_stiffness"
            | "fea_shell_membrane_stiffness"
            | "fea_shell_shear_stiffness"
            | "fea_surface_section_geometric_relationship"
            | "freedom_and_coefficient"
            | "freedoms_list"
            | "mass_measure_with_unit"
            | "nodal_freedom_action_definition"
            | "nodal_freedom_values"
            | "node"
            | "node_definition"
            | "node_group"
            | "node_representation"
            | "node_set"
            | "node_with_solution_coordinate_system"
            | "node_with_vector"
            | "output_request_state"
            | "parametric_curve_3d_element_coordinate_direction"
            | "parametric_curve_3d_element_coordinate_system"
            | "parametric_surface_3d_element_coordinate_system"
            | "result"
            | "result_linear_static_analysis_sub_step"
            | "single_point_constraint_element"
            | "single_point_constraint_element_values"
            | "specified_state"
            | "state"
            | "state_relationship"
            | "structural_response_property"
            | "surface_3d_element_representation"
            | "volume_3d_element_descriptor"
            | "volume_3d_element_group"
            | "volume_3d_element_location_point_variable_values"
            | "volume_3d_element_nodal_specified_variable_values"
            | "volume_3d_element_representation"
            | "volume_3d_element_value_and_location"
            | "volume_3d_whole_element_variable_value"
            | "volume_element_location"
            | "fea_tangential_coefficient_of_linear_thermal_expansion"
            | "structural_response_property_definition_representation"
            | "volume_3d_element_boundary_constant_specified_variable_value"
            | "volume_3d_element_boundary_edge_constant_specified_volume_variable_value"
            | "volume_3d_element_boundary_edge_location_point_volume_variable_values"
            | "volume_3d_element_boundary_edge_nodal_specified_variable_values"
            | "volume_3d_element_boundary_edge_whole_edge_variable_value"
            | "volume_3d_element_boundary_location_point_variable_values"
            | "volume_3d_element_boundary_nodal_specified_variable_values"
            | "volume_3d_element_boundary_whole_face_variable_value"
            | "volume_3d_element_constant_specified_variable_value"
    ) || is_fea_aux_entity(keyword)
}

fn extract_model(instances: &BTreeMap<u64, Entity>) -> FeaModel {
    let mut out = FeaModel::default();
    for entity in entities_matching(instances, is_fea_keyword) {
        let id = entity.id;
        let params = &entity.params;
        if simple_keyword(entity, "fea_model_3d") || simple_keyword(entity, "fea_model") {
            out.models.push(FeaModelRecord {
                entity_id: id,
                model_3d: simple_keyword(entity, "fea_model_3d"),
                name: string_at(params, 0),
                items: references_at(params, 1),
                context: reference_at(params, 2),
                creating_software: string_at(params, 3),
                intended_analysis_codes: select_text_list(params.get(4)),
                description: string_at(params, 5),
                analysis_type: string_at(params, 6),
            });
        } else if simple_keyword(entity, "fea_model_definition") {
            out.model_definitions.push(FeaModelDefinitionRecord {
                entity_id: id,
                name: string_at(params, 0),
                description: string_at(params, 1),
                of_shape: reference_at(params, 2),
                product_definitional: boolean_at(params, 3),
            });
        } else if simple_keyword(entity, "data_environment") {
            out.data_environments.push(FeaDataEnvironmentRecord {
                entity_id: id,
                name: string_at(params, 0),
                description: string_at(params, 1),
                elements: references_at(params, 2),
            });
        } else if simple_keyword(entity, "control") {
            out.controls.push(FeaControlRecord {
                entity_id: id,
                model: reference_at(params, 0),
                name: string_at(params, 1),
                source: string_at(params, 2),
                description: string_at(params, 3),
                options: strings_from(params, 4),
            });
        } else if simple_keyword(entity, "control_linear_static_analysis_step") {
            out.control_steps.push(FeaControlStepRecord {
                entity_id: id,
                control: reference_at(params, 0),
                name: string_at(params, 1),
                step_number: integer_at(params, 2),
                state: reference_at(params, 3),
                description: string_at(params, 4),
                process: reference_at(params, 5),
            });
        } else if simple_keyword(entity, "control_linear_static_load_increment_process") {
            out.load_processes.push(FeaLoadProcessRecord {
                entity_id: id,
                name: string_at(params, 0),
                description: string_at(params, 1),
                state: reference_at(params, 2),
            });
        } else if simple_keyword(entity, "control_result_relationship") {
            out.control_result_relationships
                .push(FeaControlResultRelationshipRecord {
                    entity_id: id,
                    control_step: reference_at(params, 0),
                    result_sub_step: reference_at(params, 1),
                });
        } else if simple_keyword(entity, "specified_state")
            || simple_keyword(entity, "state")
            || simple_keyword(entity, "calculated_state")
        {
            let kind = match entity.keyword.as_ref() {
                "specified_state" => FeaStateKind::Specified,
                "state" => FeaStateKind::State,
                _ => FeaStateKind::Calculated,
            };
            out.states.push(FeaStateRecord {
                entity_id: id,
                kind,
                name: string_at(params, 0),
                description: string_at(params, 1),
            });
        } else if simple_keyword(entity, "output_request_state") {
            out.output_request_states.push(FeaOutputRequestRecord {
                entity_id: id,
                name: string_at(params, 0),
                description: string_at(params, 1),
                requests: references_at(params, 2),
            });
        } else if simple_keyword(entity, "state_relationship") {
            out.state_relationships.push(FeaStateRelationshipRecord {
                entity_id: id,
                name: string_at(params, 0),
                description: string_at(params, 1),
                relating: reference_at(params, 2),
                related: reference_at(params, 3),
            });
        } else if simple_keyword(entity, "result") {
            out.results.push(FeaResultRecord {
                entity_id: id,
                name: string_at(params, 0),
                description: string_at(params, 1),
                kind: string_at(params, 2),
            });
        } else if simple_keyword(entity, "result_linear_static_analysis_sub_step") {
            out.result_sub_steps.push(FeaResultSubStepRecord {
                entity_id: id,
                control_step: reference_at(params, 0),
                result: reference_at(params, 1),
                calculated_state: reference_at(params, 2),
            });
        } else if simple_keyword(entity, "structural_response_property") {
            out.structural_response_properties
                .push(FeaStructuralResponsePropertyRecord {
                    entity_id: id,
                    name: string_at(params, 0),
                    description: string_at(params, 1),
                    definition: reference_at(params, 2),
                });
        } else if simple_keyword(
            entity,
            "structural_response_property_definition_representation",
        ) {
            out.structural_response_representations.push(
                FeaStructuralResponseRepresentationRecord {
                    entity_id: id,
                    definition: reference_at(params, 0),
                    used_representation: reference_at(params, 1),
                },
            );
        } else if simple_keyword(entity, "node")
            || simple_keyword(entity, "dummy_node")
            || simple_keyword(entity, "node_representation")
            || simple_keyword(entity, "node_with_vector")
            || simple_keyword(entity, "node_with_solution_coordinate_system")
        {
            out.nodes.push(FeaNodeRecord {
                entity_id: id,
                keyword: entity.keyword.to_string(),
                dummy: simple_keyword(entity, "dummy_node"),
                name: string_at(params, 0),
                items: references_at(params, 1),
                context: reference_at(params, 2),
                model: reference_at(params, 3),
            });
        } else if simple_keyword(entity, "node_set") {
            out.node_sets.push(FeaNodeSetRecord {
                entity_id: id,
                name: string_at(params, 0),
                nodes: references_at(params, 1),
            });
        } else if simple_keyword(entity, "node_group") {
            out.node_groups.push(FeaNodeGroupRecord {
                entity_id: id,
                name: string_at(params, 0),
                description: string_at(params, 1),
                model: reference_at(params, 2),
                nodes: references_at(params, 3),
            });
        } else if simple_keyword(entity, "fea_axis2_placement_3d")
            || simple_keyword(entity, "fea_axis_2_placement_3d")
        {
            out.coordinate_systems.push(FeaCoordinateSystemRecord {
                entity_id: id,
                name: string_at(params, 0),
                location: reference_at(params, 1),
                axis: reference_at(params, 2),
                ref_direction: reference_at(params, 3),
                system_type: enum_at(params, 4),
                description: string_at(params, 5),
            });
        } else if simple_keyword(entity, "arbitrary_volume_3d_element_coordinate_system") {
            out.arbitrary_coordinate_systems
                .push(FeaArbitraryCoordinateSystemRecord {
                    entity_id: id,
                    name: string_at(params, 0),
                    coordinate_system: reference_at(params, 1),
                });
        } else if simple_keyword(entity, "fea_parametric_point") {
            out.parametric_points.push(FeaParametricPointRecord {
                entity_id: id,
                name: string_at(params, 0),
                coordinates: numbers_recursive(params.get(1)),
            });
        } else if simple_keyword(entity, "volume_3d_element_representation")
            || simple_keyword(entity, "surface_3d_element_representation")
            || simple_keyword(entity, "curve_3d_element_representation")
            || simple_keyword(entity, "element_representation")
        {
            let basic = simple_keyword(entity, "element_representation");
            let property_element = simple_keyword(entity, "surface_3d_element_representation")
                || simple_keyword(entity, "curve_3d_element_representation");
            out.elements.push(FeaElementRecord {
                entity_id: id,
                keyword: entity.keyword.to_string(),
                name: string_at(params, 0),
                items: references_at(params, 1),
                context: reference_at(params, 2),
                nodes: references_at(params, 3),
                model: if basic { None } else { reference_at(params, 4) },
                descriptor: if basic { None } else { reference_at(params, 5) },
                property: if property_element {
                    reference_at(params, 6)
                } else {
                    None
                },
                material: if basic {
                    None
                } else if property_element {
                    reference_at(params, 7)
                } else {
                    reference_at(params, 6)
                },
            });
        } else if simple_keyword(entity, "volume_3d_element_descriptor") {
            out.element_descriptors.push(FeaElementDescriptorRecord {
                entity_id: id,
                topology_order: enum_at(params, 0),
                description: string_at(params, 1),
                purposes: select_text_list(params.get(2)),
                shape: enum_at(params, 3),
            });
        } else if simple_keyword(entity, "element_group")
            || simple_keyword(entity, "volume_3d_element_group")
        {
            out.element_groups.push(FeaElementGroupRecord {
                entity_id: id,
                volume_3d: simple_keyword(entity, "volume_3d_element_group"),
                name: string_at(params, 0),
                description: string_at(params, 1),
                model: reference_at(params, 2),
                elements: references_at(params, 3),
            });
        } else if simple_keyword(entity, "element_material") {
            out.element_materials.push(FeaElementMaterialRecord {
                entity_id: id,
                material_id: string_at(params, 0),
                description: string_at(params, 1),
                properties: references_at(params, 2),
            });
        } else if simple_keyword(entity, "fea_linear_elasticity")
            || simple_keyword(entity, "fea_mass_density")
            || simple_keyword(
                entity,
                "fea_tangential_coefficient_of_linear_thermal_expansion",
            )
            || simple_keyword(entity, "fea_area_density")
            || simple_keyword(entity, "fea_moisture_absorption")
            || simple_keyword(entity, "fea_secant_coefficient_of_linear_thermal_expansion")
            || simple_keyword(entity, "fea_shell_bending_stiffness")
            || simple_keyword(entity, "fea_shell_membrane_bending_coupling_stiffness")
            || simple_keyword(entity, "fea_shell_membrane_stiffness")
            || simple_keyword(entity, "fea_shell_shear_stiffness")
        {
            let (kind, scalar, tensor_kind, constants, reference_temperature) =
                if simple_keyword(entity, "fea_linear_elasticity") {
                    (
                        FeaMaterialPropertyKind::LinearElasticity,
                        None,
                        params.get(1).and_then(typed_name),
                        numbers_recursive(params.get(1)),
                        None,
                    )
                } else if simple_keyword(entity, "fea_mass_density") {
                    (
                        FeaMaterialPropertyKind::MassDensity,
                        number_at(params, 1),
                        None,
                        Vec::new(),
                        None,
                    )
                } else if simple_keyword(entity, "fea_area_density") {
                    (
                        FeaMaterialPropertyKind::AreaDensity,
                        number_at(params, 1),
                        None,
                        Vec::new(),
                        None,
                    )
                } else if simple_keyword(entity, "fea_moisture_absorption") {
                    (
                        FeaMaterialPropertyKind::MoistureAbsorption,
                        None,
                        params.get(1).and_then(typed_name),
                        numbers_recursive(params.get(1)),
                        None,
                    )
                } else if simple_keyword(
                    entity,
                    "fea_secant_coefficient_of_linear_thermal_expansion",
                ) {
                    (
                        FeaMaterialPropertyKind::SecantThermalExpansion,
                        None,
                        params.get(1).and_then(typed_name),
                        numbers_recursive(params.get(1)),
                        number_at(params, 2),
                    )
                } else if simple_keyword(entity, "fea_shell_bending_stiffness") {
                    (
                        FeaMaterialPropertyKind::ShellBendingStiffness,
                        None,
                        params.get(1).and_then(typed_name),
                        numbers_recursive(params.get(1)),
                        None,
                    )
                } else if simple_keyword(entity, "fea_shell_membrane_bending_coupling_stiffness") {
                    (
                        FeaMaterialPropertyKind::ShellMembraneBendingCouplingStiffness,
                        None,
                        params.get(1).and_then(typed_name),
                        numbers_recursive(params.get(1)),
                        None,
                    )
                } else if simple_keyword(entity, "fea_shell_membrane_stiffness") {
                    (
                        FeaMaterialPropertyKind::ShellMembraneStiffness,
                        None,
                        params.get(1).and_then(typed_name),
                        numbers_recursive(params.get(1)),
                        None,
                    )
                } else if simple_keyword(entity, "fea_shell_shear_stiffness") {
                    (
                        FeaMaterialPropertyKind::ShellShearStiffness,
                        None,
                        params.get(1).and_then(typed_name),
                        numbers_recursive(params.get(1)),
                        None,
                    )
                } else {
                    (
                        FeaMaterialPropertyKind::ThermalExpansion,
                        None,
                        params.get(1).and_then(typed_name),
                        numbers_recursive(params.get(1)),
                        None,
                    )
                };
            out.material_properties.push(FeaMaterialPropertyRecord {
                entity_id: id,
                name: string_at(params, 0),
                kind,
                scalar,
                tensor_kind,
                constants,
                reference_temperature,
            });
        } else if simple_keyword(entity, "fea_material_property_representation") {
            out.material_property_representations
                .push(FeaMaterialPropertyRepresentationRecord {
                    entity_id: id,
                    definition: reference_at(params, 0),
                    used_representation: reference_at(params, 1),
                    dependent_environment: reference_at(params, 2),
                });
        } else if simple_keyword(entity, "element_geometric_relationship") {
            out.element_geometric_relationships
                .push(FeaElementGeometricRelationshipRecord {
                    entity_id: id,
                    element: reference_at(params, 0),
                    item: reference_at(params, 1),
                    aspect: select_text_at(params, 2),
                });
        } else if simple_keyword(entity, "analysis_item_within_representation") {
            out.analysis_items.push(FeaAnalysisItemRecord {
                entity_id: id,
                name: string_at(params, 0),
                description: string_at(params, 1),
                item: reference_at(params, 2),
                representation: reference_at(params, 3),
            });
        } else if simple_keyword(entity, "volume_element_location") {
            out.volume_element_locations
                .push(FeaVolumeElementLocationRecord {
                    entity_id: id,
                    point: reference_at(params, 0),
                });
        } else if simple_keyword(entity, "volume_3d_element_value_and_location") {
            out.volume_values_and_locations
                .push(FeaVolumeValueAndLocationRecord {
                    entity_id: id,
                    value_kind: params.first().and_then(typed_name),
                    constants: numbers_recursive(params.first()),
                    location: reference_at(params, 1),
                    coordinate_system: reference_at(params, 2),
                });
        } else if simple_keyword(entity, "volume_3d_element_location_point_variable_values") {
            out.volume_variable_values
                .push(FeaVolumeVariableValuesRecord {
                    entity_id: id,
                    state: reference_at(params, 0),
                    group: reference_at(params, 1),
                    flag: boolean_at(params, 2),
                    values: references_at(params, 3),
                    variable_kind: params.get(4).and_then(typed_name),
                    variable: select_text_at(params, 4),
                });
        } else if simple_keyword(
            entity,
            "volume_3d_element_boundary_constant_specified_variable_value",
        ) {
            out.boundary_variable_values
                .push(FeaBoundaryVariableValueRecord {
                    entity_id: id,
                    state: reference_at(params, 0),
                    element: reference_at(params, 1),
                    value_kind: params.get(2).and_then(typed_name),
                    value: number_at(params, 2),
                    constants: numbers_recursive(params.get(2)),
                    variable_kind: params.get(3).and_then(typed_name),
                    variable: select_text_at(params, 3),
                    index: integer_at(params, 4),
                    coordinate_system: reference_at(params, 5),
                });
        } else if simple_keyword(entity, "volume_3d_whole_element_variable_value") {
            out.field_variable_values.push(FeaFieldVariableValueRecord {
                entity_id: id,
                kind: FeaFieldVariableKind::VolumeWholeElement,
                state: reference_at(params, 0),
                element: reference_at(params, 1),
                basis: None,
                values: Vec::new(),
                field_values: params.get(2).map(field_value_record).into_iter().collect(),
                additional_node_values: None,
                variable_kind: params.get(3).and_then(typed_name),
                variable: select_text_at(params, 3),
                face: None,
                edge: None,
                coordinate_system: reference_at(params, 4),
            });
        } else if simple_keyword(
            entity,
            "volume_3d_element_constant_specified_variable_value",
        ) {
            out.field_variable_values.push(FeaFieldVariableValueRecord {
                entity_id: id,
                kind: FeaFieldVariableKind::VolumeConstantSpecified,
                state: reference_at(params, 0),
                element: reference_at(params, 1),
                basis: None,
                values: Vec::new(),
                field_values: params.get(2).map(field_value_record).into_iter().collect(),
                additional_node_values: None,
                variable_kind: params.get(3).and_then(typed_name),
                variable: select_text_at(params, 3),
                face: None,
                edge: None,
                coordinate_system: reference_at(params, 4),
            });
        } else if simple_keyword(entity, "volume_3d_element_nodal_specified_variable_values") {
            out.field_variable_values.push(FeaFieldVariableValueRecord {
                entity_id: id,
                kind: FeaFieldVariableKind::VolumeNodalSpecified,
                state: reference_at(params, 0),
                element: reference_at(params, 1),
                basis: None,
                values: Vec::new(),
                field_values: field_value_list_at(params, 2),
                additional_node_values: boolean_at(params, 3),
                variable_kind: params.get(4).and_then(typed_name),
                variable: select_text_at(params, 4),
                face: None,
                edge: None,
                coordinate_system: None,
            });
        } else if simple_keyword(
            entity,
            "volume_3d_element_boundary_location_point_variable_values",
        ) {
            out.field_variable_values.push(FeaFieldVariableValueRecord {
                entity_id: id,
                kind: FeaFieldVariableKind::BoundaryLocationPoints,
                state: reference_at(params, 0),
                element: reference_at(params, 1),
                basis: boolean_at(params, 2),
                values: references_at(params, 3),
                field_values: Vec::new(),
                additional_node_values: None,
                variable_kind: params.get(4).and_then(typed_name),
                variable: select_text_at(params, 4),
                face: integer_at(params, 5),
                edge: None,
                coordinate_system: None,
            });
        } else if simple_keyword(
            entity,
            "volume_3d_element_boundary_whole_face_variable_value",
        ) {
            out.field_variable_values.push(FeaFieldVariableValueRecord {
                entity_id: id,
                kind: FeaFieldVariableKind::BoundaryWholeFace,
                state: reference_at(params, 0),
                element: reference_at(params, 1),
                basis: None,
                values: Vec::new(),
                field_values: params.get(2).map(field_value_record).into_iter().collect(),
                additional_node_values: None,
                variable_kind: params.get(3).and_then(typed_name),
                variable: select_text_at(params, 3),
                face: integer_at(params, 4),
                edge: None,
                coordinate_system: reference_at(params, 5),
            });
        } else if simple_keyword(
            entity,
            "volume_3d_element_boundary_nodal_specified_variable_values",
        ) {
            out.field_variable_values.push(FeaFieldVariableValueRecord {
                entity_id: id,
                kind: FeaFieldVariableKind::BoundaryNodalSpecified,
                state: reference_at(params, 0),
                element: reference_at(params, 1),
                basis: None,
                values: Vec::new(),
                field_values: field_value_list_at(params, 2),
                additional_node_values: boolean_at(params, 3),
                variable_kind: params.get(4).and_then(typed_name),
                variable: select_text_at(params, 4),
                face: integer_at(params, 5),
                edge: None,
                coordinate_system: None,
            });
        } else if simple_keyword(
            entity,
            "volume_3d_element_boundary_edge_location_point_volume_variable_values",
        ) {
            out.field_variable_values.push(FeaFieldVariableValueRecord {
                entity_id: id,
                kind: FeaFieldVariableKind::BoundaryEdgeLocationPoints,
                state: reference_at(params, 0),
                element: reference_at(params, 1),
                basis: boolean_at(params, 2),
                values: references_at(params, 3),
                field_values: Vec::new(),
                additional_node_values: None,
                variable_kind: params.get(4).and_then(typed_name),
                variable: select_text_at(params, 4),
                face: None,
                edge: integer_at(params, 5),
                coordinate_system: None,
            });
        } else if simple_keyword(
            entity,
            "volume_3d_element_boundary_edge_whole_edge_variable_value",
        ) {
            out.field_variable_values.push(FeaFieldVariableValueRecord {
                entity_id: id,
                kind: FeaFieldVariableKind::BoundaryEdgeWholeEdge,
                state: reference_at(params, 0),
                element: reference_at(params, 1),
                basis: None,
                values: Vec::new(),
                field_values: params.get(2).map(field_value_record).into_iter().collect(),
                additional_node_values: None,
                variable_kind: params.get(3).and_then(typed_name),
                variable: select_text_at(params, 3),
                face: None,
                edge: integer_at(params, 4),
                coordinate_system: reference_at(params, 5),
            });
        } else if simple_keyword(
            entity,
            "volume_3d_element_boundary_edge_constant_specified_volume_variable_value",
        ) {
            out.field_variable_values.push(FeaFieldVariableValueRecord {
                entity_id: id,
                kind: FeaFieldVariableKind::BoundaryEdgeConstantSpecified,
                state: reference_at(params, 0),
                element: reference_at(params, 1),
                basis: None,
                values: Vec::new(),
                field_values: params.get(2).map(field_value_record).into_iter().collect(),
                additional_node_values: None,
                variable_kind: params.get(3).and_then(typed_name),
                variable: select_text_at(params, 3),
                face: None,
                edge: integer_at(params, 4),
                coordinate_system: reference_at(params, 5),
            });
        } else if simple_keyword(
            entity,
            "volume_3d_element_boundary_edge_nodal_specified_variable_values",
        ) {
            out.field_variable_values.push(FeaFieldVariableValueRecord {
                entity_id: id,
                kind: FeaFieldVariableKind::BoundaryEdgeNodalSpecified,
                state: reference_at(params, 0),
                element: reference_at(params, 1),
                basis: None,
                values: Vec::new(),
                field_values: field_value_list_at(params, 2),
                additional_node_values: boolean_at(params, 3),
                variable_kind: params.get(4).and_then(typed_name),
                variable: select_text_at(params, 4),
                face: None,
                edge: integer_at(params, 5),
                coordinate_system: None,
            });
        } else if simple_keyword(entity, "freedoms_list") {
            out.freedoms_lists.push(FeaFreedomsListRecord {
                entity_id: id,
                freedoms: select_text_list(params.first()),
            });
        } else if simple_keyword(entity, "freedom_and_coefficient") {
            out.freedom_coefficients.push(FeaFreedomCoefficientRecord {
                entity_id: id,
                freedom: select_text_at(params, 0),
                coefficient: number_at(params, 1),
                coefficient_kind: params.get(1).and_then(typed_name),
            });
        } else if simple_keyword(entity, "nodal_freedom_values") {
            out.nodal_freedom_values.push(FeaNodalFreedomValuesRecord {
                entity_id: id,
                state: reference_at(params, 0),
                node_group: reference_at(params, 1),
                coordinate_system: reference_at(params, 2),
                freedoms: reference_at(params, 3),
                values: measured_values(params.get(4)),
            });
        } else if simple_keyword(entity, "nodal_freedom_action_definition") {
            out.nodal_freedom_actions.push(FeaNodalFreedomActionRecord {
                entity_id: id,
                state: reference_at(params, 0),
                node_group: reference_at(params, 1),
                coordinate_system: reference_at(params, 2),
                freedoms: reference_at(params, 3),
                values: measured_values(params.get(4)),
                action_type: select_text_at(params, 5),
            });
        } else if simple_keyword(entity, "single_point_constraint_element") {
            out.constraints.push(FeaSinglePointConstraintRecord {
                entity_id: id,
                name: string_at(params, 0),
                controls: references_at(params, 1),
                node_group: reference_at(params, 2),
                coordinate_system: reference_at(params, 3),
                freedoms: references_at(params, 4),
                description: string_at(params, 5),
            });
        } else if simple_keyword(entity, "single_point_constraint_element_values") {
            out.constraint_values.push(FeaConstraintValuesRecord {
                entity_id: id,
                state: reference_at(params, 0),
                constraint: reference_at(params, 1),
                freedoms: reference_at(params, 2),
                values: measured_values(params.get(3)),
            });
        } else if simple_keyword(entity, "aligned_curve_3d_element_coordinate_system")
            || simple_keyword(entity, "aligned_surface_3d_element_coordinate_system")
        {
            out.element_coordinate_systems
                .push(FeaElementCoordinateSystemRecord {
                    entity_id: id,
                    keyword: entity.keyword.to_string(),
                    name: string_at(params, 0),
                    reference: reference_at(params, 1),
                    axis: None,
                    angle: None,
                });
        } else if simple_keyword(entity, "constant_surface_3d_element_coordinate_system")
            || simple_keyword(entity, "parametric_surface_3d_element_coordinate_system")
        {
            out.element_coordinate_systems
                .push(FeaElementCoordinateSystemRecord {
                    entity_id: id,
                    keyword: entity.keyword.to_string(),
                    name: string_at(params, 0),
                    reference: None,
                    axis: integer_at(params, 1),
                    angle: number_at(params, 2),
                });
        } else if simple_keyword(entity, "parametric_curve_3d_element_coordinate_direction")
            || simple_keyword(entity, "parametric_curve_3d_element_coordinate_system")
        {
            out.element_coordinate_systems
                .push(FeaElementCoordinateSystemRecord {
                    entity_id: id,
                    keyword: entity.keyword.to_string(),
                    name: string_at(params, 0),
                    reference: reference_at(params, 1),
                    axis: None,
                    angle: None,
                });
        } else if simple_keyword(entity, "curve_3d_element_property") {
            out.curve_element_properties
                .push(FeaCurveElementPropertyRecord {
                    entity_id: id,
                    property_id: string_at(params, 0),
                    description: string_at(params, 1),
                    intervals: references_at(params, 2),
                    end_offsets: references_at(params, 3),
                    end_releases: references_at(params, 4),
                });
        } else if simple_keyword(entity, "curve_element_location") {
            out.curve_element_locations
                .push(FeaCurveElementLocationRecord {
                    entity_id: id,
                    coordinate: reference_at(params, 0),
                });
        } else if simple_keyword(entity, "curve_element_interval")
            || simple_keyword(entity, "curve_element_interval_constant")
            || simple_keyword(entity, "curve_element_interval_linearly_varying")
        {
            out.curve_element_intervals
                .push(FeaCurveElementIntervalRecord {
                    entity_id: id,
                    keyword: entity.keyword.to_string(),
                    finish_position: reference_at(params, 0),
                    eu_angles: reference_at(params, 1),
                    section: if simple_keyword(entity, "curve_element_interval_constant") {
                        reference_at(params, 2)
                    } else {
                        None
                    },
                    sections: if simple_keyword(entity, "curve_element_interval_linearly_varying") {
                        references_at(params, 2)
                    } else {
                        Vec::new()
                    },
                });
        } else if simple_keyword(entity, "curve_element_end_offset") {
            out.curve_element_end_offsets
                .push(FeaCurveElementEndOffsetRecord {
                    entity_id: id,
                    coordinate_system: select_text_at(params, 0),
                    offset_vector: numbers_recursive(params.get(1)),
                });
        } else if simple_keyword(entity, "curve_element_end_release") {
            out.curve_element_end_releases
                .push(FeaCurveElementEndReleaseRecord {
                    entity_id: id,
                    coordinate_system: select_text_at(params, 0),
                    releases: references_at(params, 1),
                });
        } else if simple_keyword(entity, "fea_curve_section_geometric_relationship")
            || simple_keyword(entity, "fea_surface_section_geometric_relationship")
        {
            out.section_relationships
                .push(FeaSectionRelationshipRecord {
                    entity_id: id,
                    keyword: entity.keyword.to_string(),
                    section: reference_at(params, 0),
                    item: reference_at(params, 1),
                });
        } else if simple_keyword(entity, "fea_group") {
            out.groups.push(FeaGroupRecord {
                entity_id: id,
                name: string_at(params, 0),
                description: string_at(params, 1),
                model: reference_at(params, 2),
            });
        } else if simple_keyword(entity, "node_definition") {
            out.node_definitions.push(FeaNodeDefinitionRecord {
                entity_id: id,
                name: string_at(params, 0),
                description: string_at(params, 1),
                of_shape: reference_at(params, 2),
                product_definitional: boolean_at(params, 3),
            });
        } else if simple_keyword(entity, "mass_measure_with_unit") {
            out.mass_measures.push(FeaMassMeasureRecord {
                entity_id: id,
                value: number_at(params, 0),
                unit: reference_at(params, 1),
            });
        } else if is_fea_aux_entity(&entity.keyword) {
            out.auxiliaries.push(FeaAuxRecord {
                entity_id: id,
                keyword: entity.keyword.to_string(),
                params: params.iter().map(FeaValue::from_param).collect(),
            });
        }
    }
    out
}

/// Extracts finite-element analysis records from the buffered instances.
pub(crate) fn extract_fea(instances: &BTreeMap<u64, Entity>, file: &mut MappedFile) {
    let fea = extract_model(instances);
    file.fea = fea;
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    #[test]
    fn ap242_fea_records_extract() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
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
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let fea = file.fea();

        assert_eq!(fea.models.len(), 1);
        let model = &fea.models[0];
        assert_eq!(model.entity_id, 10);
        assert_eq!(model.name.as_deref(), Some("model"));
        assert_eq!(model.items, vec![6]);
        assert_eq!(model.context, Some(3));
        assert_eq!(model.creating_software.as_deref(), Some("software"));
        assert_eq!(model.intended_analysis_codes, vec!["CODE"]);
        assert_eq!(model.analysis_type.as_deref(), Some("LINEAR_STATIC"));

        assert_eq!(fea.model_definitions.len(), 1);
        assert_eq!(fea.model_definitions[0].product_definitional, Some(true));
        assert_eq!(fea.data_environments.len(), 1);
        assert_eq!(fea.data_environments[0].elements, vec![10]);
        assert_eq!(fea.controls.len(), 1);
        assert_eq!(fea.controls[0].model, Some(10));
        assert_eq!(
            fea.controls[0].options,
            vec!["opt1".to_string(), "opt2".to_string(), "solver".to_string()]
        );
        assert_eq!(fea.control_steps.len(), 1);
        assert_eq!(fea.control_steps[0].step_number, Some(1));
        assert_eq!(fea.control_steps[0].state, Some(14));
        assert_eq!(fea.control_steps[0].process, Some(18));
        assert_eq!(fea.load_processes[0].state, Some(14));
        assert_eq!(
            fea.control_result_relationships[0].result_sub_step,
            Some(20)
        );

        assert_eq!(fea.states.len(), 3);
        assert_eq!(fea.states[0].kind, FeaStateKind::Specified);
        assert_eq!(fea.states[1].kind, FeaStateKind::State);
        assert_eq!(fea.states[2].kind, FeaStateKind::Calculated);
        assert_eq!(fea.output_request_states[0].requests, vec![17]);
        assert_eq!(fea.state_relationships[0].relating, Some(15));
        assert_eq!(fea.results[0].kind.as_deref(), Some("RESULTS STATIC"));
        assert_eq!(fea.result_sub_steps[0].calculated_state, Some(16));
        assert_eq!(fea.structural_response_properties[0].definition, Some(11));
        assert_eq!(
            fea.structural_response_representations[0].used_representation,
            Some(10)
        );

        assert_eq!(fea.nodes.len(), 2);
        assert!(!fea.nodes[0].dummy);
        assert_eq!(fea.nodes[0].items, vec![26]);
        assert_eq!(fea.nodes[0].model, Some(10));
        assert!(fea.nodes[1].dummy);
        assert_eq!(fea.node_sets[0].nodes, vec![29, 30]);
        assert_eq!(fea.node_groups[0].nodes, vec![29]);
        assert_eq!(
            fea.coordinate_systems[0].system_type.as_deref(),
            Some("CARTESIAN")
        );
        assert_eq!(
            fea.arbitrary_coordinate_systems[0].coordinate_system,
            Some(26)
        );
        assert_eq!(fea.parametric_points[0].coordinates, vec![1.0, 2.0, 3.0]);

        assert_eq!(fea.freedoms_lists.len(), 1);
        assert_eq!(
            fea.freedoms_lists[0].freedoms,
            vec!["X_TRANSLATION", "Y_TRANSLATION"]
        );
        assert_eq!(
            fea.freedom_coefficients[0].freedom.as_deref(),
            Some("X_TRANSLATION")
        );
        assert_eq!(fea.freedom_coefficients[0].coefficient, Some(1.5));
        assert_eq!(
            fea.freedom_coefficients[0].coefficient_kind.as_deref(),
            Some("CONTEXT_DEPENDENT_MEASURE")
        );
        assert_eq!(fea.nodal_freedom_values[0].values, vec![Some(2.0), None]);
        assert_eq!(fea.nodal_freedom_actions[0].values, vec![Some(-3.0)]);
        assert_eq!(
            fea.nodal_freedom_actions[0].action_type.as_deref(),
            Some("APPLIED_LOADS")
        );
        assert_eq!(fea.constraints[0].controls, vec![17]);
        assert_eq!(fea.constraints[0].node_group, Some(32));
        assert_eq!(fea.constraints[0].freedoms, vec![34]);
        assert_eq!(
            fea.constraints[0].description.as_deref(),
            Some("constraint")
        );
        assert_eq!(fea.constraint_values[0].values, vec![Some(0.0)]);

        assert_eq!(fea.material_properties.len(), 3);
        let density = &fea.material_properties[0];
        assert_eq!(density.kind, FeaMaterialPropertyKind::MassDensity);
        assert_eq!(density.scalar, Some(0.5));
        let elasticity = &fea.material_properties[1];
        assert_eq!(elasticity.kind, FeaMaterialPropertyKind::LinearElasticity);
        assert_eq!(
            elasticity.tensor_kind.as_deref(),
            Some("FEA_ISOTROPIC_SYMMETRIC_TENSOR4_3D")
        );
        assert_eq!(elasticity.constants, vec![1000.0, 0.3]);
        let thermal = &fea.material_properties[2];
        assert_eq!(thermal.kind, FeaMaterialPropertyKind::ThermalExpansion);
        assert_eq!(thermal.constants, vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        assert_eq!(
            fea.material_property_representations[0].dependent_environment,
            Some(12)
        );
        assert_eq!(fea.element_materials[0].material_id.as_deref(), Some("mat"));
        assert_eq!(fea.element_materials[0].properties, vec![39, 40, 41, 42]);

        assert_eq!(
            fea.element_descriptors[0].topology_order.as_deref(),
            Some("LINEAR")
        );
        assert_eq!(
            fea.element_descriptors[0].purposes,
            vec!["STRESS_DISPLACEMENT", "Custom"]
        );
        assert_eq!(
            fea.element_descriptors[0].shape.as_deref(),
            Some("TETRAHEDRON")
        );
        assert_eq!(fea.elements[0].nodes, vec![29, 30]);
        assert_eq!(fea.elements[0].descriptor, Some(44));
        assert_eq!(fea.elements[0].material, Some(43));
        assert_eq!(fea.element_groups.len(), 2);
        assert!(!fea.element_groups[0].volume_3d);
        assert!(fea.element_groups[1].volume_3d);
        assert_eq!(fea.element_groups[0].elements, vec![45]);
        assert_eq!(fea.analysis_items[0].item, Some(45));
        assert_eq!(
            fea.element_geometric_relationships[0].aspect.as_deref(),
            Some("VOLUME")
        );
        assert_eq!(fea.volume_element_locations[0].point, Some(28));
        let value = &fea.volume_values_and_locations[0];
        assert_eq!(
            value.value_kind.as_deref(),
            Some("ANISOTROPIC_SYMMETRIC_TENSOR2_3D")
        );
        assert_eq!(value.constants, vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        assert_eq!(value.location, Some(50));
        assert_eq!(value.coordinate_system, Some(26));
        let variables = &fea.volume_variable_values[0];
        assert_eq!(variables.state, Some(23));
        assert_eq!(variables.group, Some(47));
        assert_eq!(variables.flag, Some(false));
        assert_eq!(variables.values, vec![51]);
        assert_eq!(
            variables.variable_kind.as_deref(),
            Some("VOLUME_TENSOR2_3D_VARIABLE")
        );
        assert_eq!(variables.variable.as_deref(), Some("STRESS"));
        let boundary = &fea.boundary_variable_values[0];
        assert_eq!(boundary.state, Some(14));
        assert_eq!(boundary.element, Some(45));
        assert_eq!(boundary.value_kind.as_deref(), Some("SCALAR"));
        assert_eq!(boundary.value, Some(100.0));
        assert_eq!(boundary.variable.as_deref(), Some("PRESSURE"));
        assert_eq!(boundary.index, Some(3));
        assert_eq!(boundary.coordinate_system, Some(27));
        assert_eq!(fea.mass_measures[0].value, Some(2.5));
        assert_eq!(fea.mass_measures[0].unit, Some(1));
    }
}
