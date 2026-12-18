//! Finite-element analysis result evaluation from AP209/AP242 records.
//!
//! Resolves each `RESULT` through its analysis sub-step, control chain and
//! load-case states, then evaluates nodal freedom values, volume element
//! fields, boundary values, nodal actions and constraint values into typed
//! records tied to node, element and coordinate-system entities.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use nalgebra::Vector3;

use crate::fea::{
    FeaBoundaryVariableValueRecord, FeaConstraintValuesRecord, FeaFieldValueRecord,
    FeaFieldVariableKind, FeaFieldVariableValueRecord, FeaNodalFreedomActionRecord,
    FeaNodalFreedomValuesRecord, FeaStateKind, FeaVolumeValueAndLocationRecord,
    FeaVolumeVariableValuesRecord,
};
use crate::geom::{AxisFrame, MappedDirection, MappedFile, MappedPoint};

/// Shape and components of one field value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FeaFieldValue {
    /// No value is specified for this location.
    Unspecified,
    /// Scalar value.
    Scalar(f64),
    /// Two-component vector in written component order.
    Vector2([f64; 2]),
    /// Three-component vector in written component order.
    Vector3([f64; 3]),
    /// Symmetric 2D tensor in written component order.
    SymmetricTensor2D([f64; 3]),
    /// Isotropic symmetric 3D tensor.
    IsotropicSymmetricTensor3D(f64),
    /// Orthotropic symmetric 3D tensor in written component order.
    OrthotropicSymmetricTensor3D([f64; 3]),
    /// Anisotropic symmetric 3D tensor in written component order.
    AnisotropicSymmetricTensor3D([f64; 6]),
}

impl FeaFieldValue {
    /// Whether the value is the schema's unspecified placeholder.
    pub fn is_unspecified(&self) -> bool {
        matches!(self, Self::Unspecified)
    }
}

/// Category of one FEA result evaluation issue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeaResultIssueKind {
    /// A referenced record is absent.
    MissingReference,
    /// A referenced record exists but is not the required kind.
    WrongReferenceKind,
    /// A numeric attribute, component count or index is invalid.
    InvalidValue,
    /// The field variable kind or token is not supported.
    UnsupportedVariable,
    /// The field value select kind is not supported.
    UnsupportedValue,
    /// Related records contradict the schema where-rules.
    InconsistentData,
}

/// One FEA result evaluation issue.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaResultIssue {
    /// Entity id that carries the issue.
    pub entity_id: u64,
    /// Issue category.
    pub kind: FeaResultIssueKind,
    /// Human-readable description.
    pub message: String,
}

/// One resolved nodal value record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaNodalValue {
    /// `NODAL_FREEDOM_VALUES` entity id.
    pub record: u64,
    /// Defined state entity id.
    pub state: u64,
    /// Node or group reference as written.
    pub node_reference: u64,
    /// Expanded target node ids in entity-id order.
    pub nodes: Vec<u64>,
    /// Coordinate system entity id.
    pub coordinate_system: u64,
    /// Degree-of-freedom tokens in the freedoms-list order.
    pub freedoms: Vec<String>,
    /// Values aligned with `freedoms`; `None` means unspecified.
    pub values: Vec<Option<f64>>,
}

/// One resolved nodal action record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaNodalActionValue {
    /// `NODAL_FREEDOM_ACTION_DEFINITION` entity id.
    pub record: u64,
    /// Defined state entity id.
    pub state: u64,
    /// Node or group reference as written.
    pub node_reference: u64,
    /// Expanded target node ids in entity-id order.
    pub nodes: Vec<u64>,
    /// Coordinate system entity id.
    pub coordinate_system: u64,
    /// Degree-of-freedom tokens in the freedoms-list order.
    pub freedoms: Vec<String>,
    /// Values aligned with `freedoms`; `None` means unspecified.
    pub values: Vec<Option<f64>>,
    /// Action token (`APPLIED_LOADS` or `RESIDUAL_LOADS`).
    pub action: String,
}

/// One resolved volume field point value.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaVolumePointValue {
    /// `VOLUME_3D_ELEMENT_VALUE_AND_LOCATION` entity id.
    pub record: u64,
    /// Parsed field value.
    pub value: FeaFieldValue,
    /// `VOLUME_ELEMENT_LOCATION` entity id.
    pub location: u64,
    /// `FEA_PARAMETRIC_POINT` entity id.
    pub parametric_point: u64,
    /// Parametric coordinates in written order, each within `[-1, 1]`.
    pub coordinates: Vec<f64>,
    /// Optional coordinate system entity id.
    pub coordinate_system: Option<u64>,
}

/// One resolved volume element field record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaVolumeField {
    /// `VOLUME_3D_ELEMENT_LOCATION_POINT_VARIABLE_VALUES` entity id.
    pub record: u64,
    /// Defined state entity id.
    pub state: u64,
    /// Element, group, descriptor or analysis-item reference as written.
    pub output_reference: u64,
    /// Expanded target element ids in entity-id order.
    pub elements: Vec<u64>,
    /// Basis flag from the record.
    pub basis: bool,
    /// Variable select type name as written.
    pub variable_kind: Option<String>,
    /// Variable token or application-defined name as written.
    pub variable: Option<String>,
    /// Resolved point values in written order.
    pub values: Vec<FeaVolumePointValue>,
}

/// One resolved boundary variable value record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaBoundaryValue {
    /// `VOLUME_3D_ELEMENT_BOUNDARY_CONSTANT_SPECIFIED_VARIABLE_VALUE` entity id.
    pub record: u64,
    /// Defined state entity id.
    pub state: u64,
    /// Target element entity id.
    pub element: u64,
    /// Scalar value; `None` for an unspecified or non-scalar value.
    pub value: Option<f64>,
    /// Full decoded field value.
    pub field: FeaFieldValue,
    /// Boundary variable token as written.
    pub variable: String,
    /// One-based element face index.
    pub face: i64,
    /// Optional coordinate system entity id.
    pub coordinate_system: Option<u64>,
}

/// Decoded values of one remaining volume/boundary field variable record.
#[derive(Debug, Clone, PartialEq)]
pub enum FeaFieldVariableValues {
    /// One whole-element, constant or whole-boundary value.
    Single(FeaFieldValue),
    /// Ordered nodal values on an element, face or edge.
    Nodal {
        /// Field values in written order.
        values: Vec<FeaFieldValue>,
        /// Whether additional node values are present.
        additional_node_values: bool,
    },
    /// Values at parametric locations on an element, face or edge.
    Locations(Vec<FeaVolumePointValue>),
}

/// One resolved remaining volume/boundary field variable record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaFieldVariableValue {
    /// Source entity id.
    pub record: u64,
    /// Defined state entity id.
    pub state: u64,
    /// Element, group, descriptor or analysis-item reference as written.
    pub output_reference: u64,
    /// Expanded target element ids in entity-id order.
    pub elements: Vec<u64>,
    /// Basis flag on location-point records.
    pub basis: Option<bool>,
    /// Variable select type name as written.
    pub variable_kind: Option<String>,
    /// Variable token or application-defined name as written.
    pub variable: Option<String>,
    /// One-based element face index on boundary surface records.
    pub face: Option<i64>,
    /// One-based element edge index on boundary edge records.
    pub edge: Option<i64>,
    /// Optional coordinate system entity id on single-value records.
    pub coordinate_system: Option<u64>,
    /// Decoded field values.
    pub values: FeaFieldVariableValues,
}

/// One resolved single-point constraint value record.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaConstraintValue {
    /// `SINGLE_POINT_CONSTRAINT_ELEMENT_VALUES` entity id.
    pub record: u64,
    /// Defined state entity id.
    pub state: u64,
    /// `SINGLE_POINT_CONSTRAINT_ELEMENT` entity id.
    pub constraint: u64,
    /// Constraint name.
    pub name: Option<String>,
    /// Expanded target node ids in entity-id order.
    pub nodes: Vec<u64>,
    /// Coordinate system entity id.
    pub coordinate_system: u64,
    /// Degree-of-freedom tokens in the freedoms-list order.
    pub freedoms: Vec<String>,
    /// Values aligned with `freedoms`; `None` means unspecified.
    pub values: Vec<Option<f64>>,
}

/// Evaluated analysis result and its associated load-case values.
#[derive(Debug, Clone, PartialEq)]
pub struct FeaResultEvaluation {
    /// `RESULT` entity id.
    pub result: u64,
    /// Result identifier.
    pub name: Option<String>,
    /// Result category/description.
    pub kind: Option<String>,
    /// Owning `FEA_MODEL_3D` entity id resolved through the control.
    pub model: Option<u64>,
    /// Result sub-step entity ids in entity-id order.
    pub sub_steps: Vec<u64>,
    /// Linked analysis control-step entity ids in entity-id order.
    pub control_steps: Vec<u64>,
    /// Calculated state entity ids in entity-id order.
    pub calculated_states: Vec<u64>,
    /// Output request state entity ids in entity-id order.
    pub output_states: Vec<u64>,
    /// Load-case input state entity ids in entity-id order.
    pub input_states: Vec<u64>,
    /// Resolved nodal freedom value records.
    pub nodal_values: Vec<FeaNodalValue>,
    /// Resolved volume element field records.
    pub volume_fields: Vec<FeaVolumeField>,
    /// Resolved remaining volume/boundary field variable records.
    pub field_variable_values: Vec<FeaFieldVariableValue>,
    /// Resolved boundary variable value records.
    pub boundary_values: Vec<FeaBoundaryValue>,
    /// Resolved nodal action records on input states.
    pub nodal_actions: Vec<FeaNodalActionValue>,
    /// Resolved single-point constraint values on input states.
    pub constraint_values: Vec<FeaConstraintValue>,
    /// Issues in entity-id order.
    pub issues: Vec<FeaResultIssue>,
}

impl MappedFile {
    /// Resolves an FEA axis placement or arbitrary volume-element coordinate
    /// system reference to its frame.
    pub fn fea_coordinate_system(&self, id: u64) -> Option<AxisFrame> {
        resolve_coordinate_system(self, id, 0)
    }

    /// Evaluates one `RESULT` entity. Returns `None` when the result record
    /// is absent.
    pub fn evaluate_fea_result(&self, result_id: u64) -> Option<FeaResultEvaluation> {
        let result = self
            .fea
            .results
            .iter()
            .find(|result| result.entity_id == result_id)?;
        let fea = &self.fea;
        let mut issues = Vec::new();

        let mut sub_steps = Vec::new();
        let mut control_steps = BTreeSet::new();
        let mut calculated_states = BTreeSet::new();
        let mut models = BTreeSet::new();

        let mut substep_records: Vec<_> = fea
            .result_sub_steps
            .iter()
            .filter(|step| step.result == Some(result_id))
            .collect();
        substep_records.sort_by_key(|step| step.entity_id);
        if substep_records.is_empty() {
            push_issue(
                &mut issues,
                result_id,
                FeaResultIssueKind::MissingReference,
                "result has no result sub-step".into(),
            );
        }

        for step in &substep_records {
            sub_steps.push(step.entity_id);
            if let Some(control_id) = step.control_step {
                if let Some(control) = fea.controls.iter().find(|c| c.entity_id == control_id) {
                    if let Some(model) = control.model {
                        models.insert(model);
                    } else {
                        push_issue(
                            &mut issues,
                            control_id,
                            FeaResultIssueKind::MissingReference,
                            "control has no model".into(),
                        );
                    }
                } else {
                    report_unresolved(self, control_id, step.entity_id, "control", &mut issues);
                }
            } else {
                push_issue(
                    &mut issues,
                    step.entity_id,
                    FeaResultIssueKind::MissingReference,
                    "result sub-step has no control".into(),
                );
            }

            if let Some(state_id) = step.calculated_state {
                match fea.states.iter().find(|state| state.entity_id == state_id) {
                    Some(state) if state.kind == FeaStateKind::Calculated => {
                        calculated_states.insert(state_id);
                    }
                    Some(_) => push_issue(
                        &mut issues,
                        step.entity_id,
                        FeaResultIssueKind::WrongReferenceKind,
                        format!("calculated state #{state_id} is not a calculated state"),
                    ),
                    None => {
                        report_unresolved(
                            self,
                            state_id,
                            step.entity_id,
                            "calculated state",
                            &mut issues,
                        );
                    }
                }
            } else {
                push_issue(
                    &mut issues,
                    step.entity_id,
                    FeaResultIssueKind::MissingReference,
                    "result sub-step has no calculated state".into(),
                );
            }

            for relation in fea
                .control_result_relationships
                .iter()
                .filter(|relation| relation.result_sub_step == Some(step.entity_id))
            {
                let Some(step_id) = relation.control_step else {
                    push_issue(
                        &mut issues,
                        relation.entity_id,
                        FeaResultIssueKind::MissingReference,
                        "control/result relationship has no control step".into(),
                    );
                    continue;
                };
                if let Some(analysis_step) = fea
                    .control_steps
                    .iter()
                    .find(|analysis_step| analysis_step.entity_id == step_id)
                {
                    if let (Some(sub_control), Some(step_control)) =
                        (step.control_step, analysis_step.control)
                    {
                        if sub_control != step_control {
                            push_issue(
                                &mut issues,
                                relation.entity_id,
                                FeaResultIssueKind::InconsistentData,
                                format!(
                                    "control step #{step_id} belongs to control #{step_control}, sub-step uses control #{sub_control}"
                                ),
                            );
                        }
                    }
                    control_steps.insert(step_id);
                } else {
                    report_unresolved(
                        self,
                        step_id,
                        relation.entity_id,
                        "control step",
                        &mut issues,
                    );
                }
            }
        }

        let model = if models.len() > 1 {
            push_issue(
                &mut issues,
                result_id,
                FeaResultIssueKind::InconsistentData,
                format!("result sub-steps belong to multiple models {models:?}"),
            );
            models.iter().next().copied()
        } else {
            models.iter().next().copied()
        };

        let mut output_states = BTreeSet::new();
        for request in &fea.output_request_states {
            let linked = request
                .requests
                .iter()
                .any(|requested| control_steps.contains(requested));
            if !linked {
                continue;
            }
            output_states.insert(request.entity_id);
            for &requested in &request.requests {
                if !fea
                    .control_steps
                    .iter()
                    .any(|analysis_step| analysis_step.entity_id == requested)
                {
                    report_unresolved(
                        self,
                        requested,
                        request.entity_id,
                        "requested control step",
                        &mut issues,
                    );
                }
            }
        }

        let ctx = EvalContext { file: self, model };

        let mut input_states = BTreeSet::new();
        let mut reverse_relations: BTreeMap<u64, Vec<(Option<u64>, u64)>> = BTreeMap::new();
        for relation in &fea.state_relationships {
            if let Some(related) = relation.related {
                reverse_relations
                    .entry(related)
                    .or_default()
                    .push((relation.relating, relation.entity_id));
            }
        }
        for &step_id in &control_steps {
            let Some(analysis_step) = fea
                .control_steps
                .iter()
                .find(|analysis_step| analysis_step.entity_id == step_id)
            else {
                continue;
            };
            if let Some(initial_state) = analysis_step.state {
                validate_plain_state(self, initial_state, step_id, &mut issues);
            } else {
                push_issue(
                    &mut issues,
                    step_id,
                    FeaResultIssueKind::MissingReference,
                    "control step has no initial state".into(),
                );
            }
            let Some(process_id) = analysis_step.process else {
                push_issue(
                    &mut issues,
                    step_id,
                    FeaResultIssueKind::MissingReference,
                    "control step has no load process".into(),
                );
                continue;
            };
            let Some(process) = fea
                .load_processes
                .iter()
                .find(|process| process.entity_id == process_id)
            else {
                report_unresolved(self, process_id, step_id, "load process", &mut issues);
                continue;
            };
            let Some(input_state) = process.state else {
                push_issue(
                    &mut issues,
                    process_id,
                    FeaResultIssueKind::MissingReference,
                    "load process has no input state".into(),
                );
                continue;
            };
            if !validate_plain_state(self, input_state, process_id, &mut issues) {
                continue;
            }
            let mut queue = VecDeque::new();
            let mut visited = BTreeSet::new();
            visited.insert(input_state);
            input_states.insert(input_state);
            queue.push_back(input_state);
            while let Some(state_id) = queue.pop_front() {
                let Some(related) = reverse_relations.get(&state_id) else {
                    continue;
                };
                for &(relating, relation_id) in related {
                    let Some(state) = relating else {
                        push_issue(
                            &mut issues,
                            relation_id,
                            FeaResultIssueKind::MissingReference,
                            "state relationship has no relating state".into(),
                        );
                        continue;
                    };
                    if !visited.insert(state) {
                        continue;
                    }
                    if validate_plain_state(self, state, relation_id, &mut issues) {
                        input_states.insert(state);
                        queue.push_back(state);
                    }
                }
            }
        }

        let result_states: BTreeSet<u64> = calculated_states
            .iter()
            .chain(output_states.iter())
            .copied()
            .collect();
        let boundary_states: BTreeSet<u64> = result_states
            .iter()
            .chain(input_states.iter())
            .copied()
            .collect();

        let mut nodal_values = Vec::new();
        for record in &fea.nodal_freedom_values {
            let Some(state) = record.state else {
                continue;
            };
            if !result_states.contains(&state) {
                continue;
            }
            let output_state = output_states.contains(&state);
            let source = NodalSource::new(record, state, output_state);
            if let Some(fields) = ctx.resolve_nodal_fields(&source, &mut issues) {
                nodal_values.push(FeaNodalValue {
                    record: record.entity_id,
                    state,
                    node_reference: fields.node_reference,
                    nodes: fields.nodes,
                    coordinate_system: fields.coordinate_system,
                    freedoms: fields.freedoms,
                    values: fields.values,
                });
            }
        }

        let mut volume_fields = Vec::new();
        for record in &fea.volume_variable_values {
            let Some(state) = record.state else {
                continue;
            };
            if !result_states.contains(&state) {
                continue;
            }
            let output_state = output_states.contains(&state);
            if let Some(field) = ctx.evaluate_volume_field(record, state, output_state, &mut issues)
            {
                volume_fields.push(field);
            }
        }

        let mut field_variable_values = Vec::new();
        for record in &fea.field_variable_values {
            let Some(state) = record.state else {
                continue;
            };
            if !boundary_states.contains(&state) {
                continue;
            }
            let output_state = output_states.contains(&state);
            if let Some(value) =
                ctx.evaluate_field_variable_value(record, state, output_state, &mut issues)
            {
                field_variable_values.push(value);
            }
        }

        let mut boundary_values = Vec::new();
        for record in &fea.boundary_variable_values {
            let Some(state) = record.state else {
                continue;
            };
            if !boundary_states.contains(&state) {
                continue;
            }
            let output_state = output_states.contains(&state);
            if let Some(value) =
                ctx.evaluate_boundary_value(record, state, output_state, &mut issues)
            {
                boundary_values.push(value);
            }
        }

        let mut nodal_actions = Vec::new();
        for record in &fea.nodal_freedom_actions {
            let Some(state) = record.state else {
                continue;
            };
            if !input_states.contains(&state) {
                continue;
            }
            let Some(action) = source_action_token(record, &mut issues) else {
                continue;
            };
            let source = NodalSource::new_action(record, state);
            if let Some(fields) = ctx.resolve_nodal_fields(&source, &mut issues) {
                nodal_actions.push(FeaNodalActionValue {
                    record: record.entity_id,
                    state,
                    node_reference: fields.node_reference,
                    nodes: fields.nodes,
                    coordinate_system: fields.coordinate_system,
                    freedoms: fields.freedoms,
                    values: fields.values,
                    action,
                });
            }
        }

        let mut constraint_values = Vec::new();
        let control_step_list: Vec<u64> = control_steps.iter().copied().collect();
        for record in &fea.constraint_values {
            let Some(state) = record.state else {
                continue;
            };
            if !input_states.contains(&state) {
                continue;
            }
            if let Some(value) =
                ctx.evaluate_constraint_value(record, state, &control_step_list, &mut issues)
            {
                constraint_values.push(value);
            }
        }

        issues.sort_by(|left, right| {
            (left.entity_id, &left.message).cmp(&(right.entity_id, &right.message))
        });
        issues.dedup();

        Some(FeaResultEvaluation {
            result: result.entity_id,
            name: result.name.clone(),
            kind: result.kind.clone(),
            model,
            sub_steps,
            control_steps: control_steps.into_iter().collect(),
            calculated_states: calculated_states.into_iter().collect(),
            output_states: output_states.into_iter().collect(),
            input_states: input_states.into_iter().collect(),
            nodal_values,
            volume_fields,
            field_variable_values,
            boundary_values,
            nodal_actions,
            constraint_values,
            issues,
        })
    }

    /// Evaluates every `RESULT` in entity-id order.
    pub fn fea_result_evaluations(&self) -> Vec<FeaResultEvaluation> {
        self.fea
            .results
            .iter()
            .filter_map(|result| self.evaluate_fea_result(result.entity_id))
            .collect()
    }
}

#[derive(Clone, Copy)]
struct EvalContext<'a> {
    file: &'a MappedFile,
    model: Option<u64>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ValueRole {
    Scalar,
    Vector3,
    Tensor3,
}

#[derive(Clone, Copy)]
struct FieldExpectation<'a> {
    state: u64,
    output_state: bool,
    role: ValueRole,
    variable: &'a str,
    kind_upper: Option<&'a str>,
}

#[derive(Clone, Copy)]
struct InlineFieldCheck<'a> {
    owner: u64,
    expectation: FieldExpectation<'a>,
    coordinate_system: Option<u64>,
    require_coordinate_system: bool,
}

struct NodalFields {
    node_reference: u64,
    nodes: Vec<u64>,
    coordinate_system: u64,
    freedoms: Vec<String>,
    values: Vec<Option<f64>>,
}

struct NodalSource<'a> {
    record_id: u64,
    state: u64,
    node_reference: Option<u64>,
    coordinate_system: Option<u64>,
    freedoms: Option<u64>,
    values: &'a [Option<f64>],
    output_state: bool,
}

impl<'a> NodalSource<'a> {
    fn new(record: &'a FeaNodalFreedomValuesRecord, state: u64, output_state: bool) -> Self {
        Self {
            record_id: record.entity_id,
            state,
            node_reference: record.node_group,
            coordinate_system: record.coordinate_system,
            freedoms: record.freedoms,
            values: &record.values,
            output_state,
        }
    }

    fn new_action(record: &'a FeaNodalFreedomActionRecord, state: u64) -> Self {
        Self {
            record_id: record.entity_id,
            state,
            node_reference: record.node_group,
            coordinate_system: record.coordinate_system,
            freedoms: record.freedoms,
            values: &record.values,
            output_state: false,
        }
    }
}

fn source_action_token(
    record: &FeaNodalFreedomActionRecord,
    issues: &mut Vec<FeaResultIssue>,
) -> Option<String> {
    let Some(action) = record
        .action_type
        .as_deref()
        .filter(|action| !action.trim().is_empty())
    else {
        push_issue(
            issues,
            record.entity_id,
            FeaResultIssueKind::InvalidValue,
            "nodal action has no action type".into(),
        );
        return None;
    };
    let upper = action.to_ascii_uppercase();
    if upper != "APPLIED_LOADS" && upper != "RESIDUAL_LOADS" {
        push_issue(
            issues,
            record.entity_id,
            FeaResultIssueKind::InvalidValue,
            format!("nodal action has unsupported action type '{action}'"),
        );
        return None;
    }
    Some(action.to_string())
}

impl<'a> EvalContext<'a> {
    fn resolve_node_reference(
        &self,
        id: u64,
        owner: u64,
        depth: usize,
        issues: &mut Vec<FeaResultIssue>,
    ) -> Option<Vec<u64>> {
        if depth > 16 {
            push_issue(
                issues,
                owner,
                FeaResultIssueKind::InconsistentData,
                format!("node reference #{id} exceeds resolution depth"),
            );
            return None;
        }
        let fea = &self.file.fea;
        if let Some(node) = fea.nodes.iter().find(|node| node.entity_id == id) {
            if let (Some(expected), Some(actual)) = (self.model, node.model) {
                if expected != actual {
                    push_issue(
                        issues,
                        owner,
                        FeaResultIssueKind::InconsistentData,
                        format!("node #{id} belongs to model #{actual}, expected #{expected}"),
                    );
                    return None;
                }
            }
            return Some(vec![id]);
        }
        if let Some(group) = fea.node_groups.iter().find(|group| group.entity_id == id) {
            if let (Some(expected), Some(actual)) = (self.model, group.model) {
                if expected != actual {
                    push_issue(
                        issues,
                        owner,
                        FeaResultIssueKind::InconsistentData,
                        format!(
                            "node group #{id} belongs to model #{actual}, expected #{expected}"
                        ),
                    );
                    return None;
                }
            }
            if group.nodes.is_empty() {
                push_issue(
                    issues,
                    owner,
                    FeaResultIssueKind::InvalidValue,
                    format!("node group #{id} has no nodes"),
                );
                return None;
            }
            let mut nodes = BTreeSet::new();
            for &node_id in &group.nodes {
                if let Some(resolved) =
                    self.resolve_node_reference(node_id, owner, depth + 1, issues)
                {
                    nodes.extend(resolved);
                }
            }
            if nodes.is_empty() {
                return None;
            }
            return Some(nodes.into_iter().collect());
        }
        if let Some(item) = fea.analysis_items.iter().find(|item| item.entity_id == id) {
            let Some(item_id) = item.item else {
                push_issue(
                    issues,
                    owner,
                    FeaResultIssueKind::MissingReference,
                    format!("analysis item #{id} has no item"),
                );
                return None;
            };
            return self.resolve_node_reference(item_id, owner, depth + 1, issues);
        }
        if fea.node_sets.iter().any(|set| set.entity_id == id) {
            push_issue(
                issues,
                owner,
                FeaResultIssueKind::WrongReferenceKind,
                format!("node set #{id} is not a node output reference"),
            );
            return None;
        }
        report_unresolved(self.file, id, owner, "node reference", issues);
        None
    }

    fn resolve_element_reference(
        &self,
        id: u64,
        owner: u64,
        depth: usize,
        issues: &mut Vec<FeaResultIssue>,
    ) -> Option<Vec<u64>> {
        if depth > 16 {
            push_issue(
                issues,
                owner,
                FeaResultIssueKind::InconsistentData,
                format!("element reference #{id} exceeds resolution depth"),
            );
            return None;
        }
        let fea = &self.file.fea;
        if let Some(element) = fea.elements.iter().find(|element| element.entity_id == id) {
            if let (Some(expected), Some(actual)) = (self.model, element.model) {
                if expected != actual {
                    push_issue(
                        issues,
                        owner,
                        FeaResultIssueKind::InconsistentData,
                        format!("element #{id} belongs to model #{actual}, expected #{expected}"),
                    );
                    return None;
                }
            }
            return Some(vec![id]);
        }
        if let Some(group) = fea
            .element_groups
            .iter()
            .find(|group| group.entity_id == id)
        {
            if let (Some(expected), Some(actual)) = (self.model, group.model) {
                if expected != actual {
                    push_issue(
                        issues,
                        owner,
                        FeaResultIssueKind::InconsistentData,
                        format!(
                            "element group #{id} belongs to model #{actual}, expected #{expected}"
                        ),
                    );
                    return None;
                }
            }
            if group.elements.is_empty() {
                push_issue(
                    issues,
                    owner,
                    FeaResultIssueKind::InvalidValue,
                    format!("element group #{id} has no elements"),
                );
                return None;
            }
            let mut elements = BTreeSet::new();
            for &element_id in &group.elements {
                if let Some(resolved) =
                    self.resolve_element_reference(element_id, owner, depth + 1, issues)
                {
                    elements.extend(resolved);
                }
            }
            if elements.is_empty() {
                return None;
            }
            return Some(elements.into_iter().collect());
        }
        if fea
            .element_descriptors
            .iter()
            .any(|descriptor| descriptor.entity_id == id)
        {
            let elements: Vec<u64> = fea
                .elements
                .iter()
                .filter(|element| element.descriptor == Some(id))
                .filter(|element| {
                    self.model.is_none_or(|expected| {
                        element.model.is_none_or(|actual| actual == expected)
                    })
                })
                .map(|element| element.entity_id)
                .collect();
            return Some(elements);
        }
        if let Some(item) = fea.analysis_items.iter().find(|item| item.entity_id == id) {
            let Some(item_id) = item.item else {
                push_issue(
                    issues,
                    owner,
                    FeaResultIssueKind::MissingReference,
                    format!("analysis item #{id} has no item"),
                );
                return None;
            };
            return self.resolve_element_reference(item_id, owner, depth + 1, issues);
        }
        report_unresolved(self.file, id, owner, "element reference", issues);
        None
    }

    fn resolve_freedoms(
        &self,
        id: u64,
        owner: u64,
        issues: &mut Vec<FeaResultIssue>,
    ) -> Option<Vec<String>> {
        let Some(list) = self
            .file
            .fea
            .freedoms_lists
            .iter()
            .find(|list| list.entity_id == id)
        else {
            report_unresolved(self.file, id, owner, "freedoms list", issues);
            return None;
        };
        if list.freedoms.is_empty()
            || list
                .freedoms
                .iter()
                .any(|freedom| freedom.trim().is_empty())
        {
            push_issue(
                issues,
                owner,
                FeaResultIssueKind::InvalidValue,
                format!("freedoms list #{id} has an empty freedom token"),
            );
            return None;
        }
        Some(list.freedoms.clone())
    }

    fn validate_coordinate_system(
        &self,
        id: u64,
        owner: u64,
        issues: &mut Vec<FeaResultIssue>,
    ) -> bool {
        let fea = &self.file.fea;
        let exists = fea
            .coordinate_systems
            .iter()
            .any(|coordinate_system| coordinate_system.entity_id == id)
            || fea
                .arbitrary_coordinate_systems
                .iter()
                .any(|coordinate_system| coordinate_system.entity_id == id);
        if !exists {
            report_unresolved(self.file, id, owner, "coordinate system", issues);
            return false;
        }
        if self.file.fea_coordinate_system(id).is_none() {
            push_issue(
                issues,
                owner,
                FeaResultIssueKind::MissingReference,
                format!("coordinate system #{id} has no resolved frame"),
            );
            return false;
        }
        true
    }

    fn resolve_nodal_fields(
        &self,
        source: &NodalSource<'_>,
        issues: &mut Vec<FeaResultIssue>,
    ) -> Option<NodalFields> {
        let record_id = source.record_id;
        let Some(node_reference) = source.node_reference else {
            push_issue(
                issues,
                record_id,
                FeaResultIssueKind::MissingReference,
                "nodal record has no node reference".into(),
            );
            return None;
        };
        let nodes = self.resolve_node_reference(node_reference, record_id, 0, issues)?;
        let Some(coordinate_system) = source.coordinate_system else {
            push_issue(
                issues,
                record_id,
                FeaResultIssueKind::MissingReference,
                "nodal record has no coordinate system".into(),
            );
            return None;
        };
        if !self.validate_coordinate_system(coordinate_system, record_id, issues) {
            return None;
        }
        let Some(freedoms_ref) = source.freedoms else {
            push_issue(
                issues,
                record_id,
                FeaResultIssueKind::MissingReference,
                "nodal record has no freedoms list".into(),
            );
            return None;
        };
        let freedoms = self.resolve_freedoms(freedoms_ref, record_id, issues)?;
        if source.values.len() != freedoms.len() {
            push_issue(
                issues,
                record_id,
                FeaResultIssueKind::InvalidValue,
                format!(
                    "nodal record has {} values for {} freedoms",
                    source.values.len(),
                    freedoms.len()
                ),
            );
            return None;
        }
        if source
            .values
            .iter()
            .flatten()
            .any(|value| !value.is_finite())
        {
            push_issue(
                issues,
                record_id,
                FeaResultIssueKind::InvalidValue,
                "nodal record has a non-finite value".into(),
            );
            return None;
        }
        if source.output_state && source.values.iter().any(Option::is_some) {
            push_issue(
                issues,
                record_id,
                FeaResultIssueKind::InconsistentData,
                format!(
                    "output request state #{} carries specified nodal values",
                    source.state
                ),
            );
            return None;
        }
        Some(NodalFields {
            node_reference,
            nodes,
            coordinate_system,
            freedoms,
            values: source.values.to_vec(),
        })
    }

    fn evaluate_volume_field(
        &self,
        record: &FeaVolumeVariableValuesRecord,
        state: u64,
        output_state: bool,
        issues: &mut Vec<FeaResultIssue>,
    ) -> Option<FeaVolumeField> {
        let Some(output_reference) = record.group else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::MissingReference,
                "volume field has no element reference".into(),
            );
            return None;
        };
        let elements =
            self.resolve_element_reference(output_reference, record.entity_id, 0, issues)?;
        let Some(basis) = record.flag else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::InvalidValue,
                "volume field has no basis flag".into(),
            );
            return None;
        };
        let kind_upper = record.variable_kind.as_deref().map(str::to_ascii_uppercase);
        let role = match kind_upper.as_deref() {
            Some("VOLUME_SCALAR_VARIABLE")
            | Some("VOLUME_ANGULAR_VARIABLE")
            | Some("APPLICATION_DEFINED_SCALAR_VARIABLE") => ValueRole::Scalar,
            Some("VOLUME_VECTOR_3D_VARIABLE") | Some("APPLICATION_DEFINED_VECTOR_3D_VARIABLE") => {
                ValueRole::Vector3
            }
            Some("VOLUME_TENSOR2_3D_VARIABLE")
            | Some("APPLICATION_DEFINED_TENSOR2_3D_VARIABLE") => ValueRole::Tensor3,
            _ => {
                push_issue(
                    issues,
                    record.entity_id,
                    FeaResultIssueKind::UnsupportedVariable,
                    format!(
                        "volume field has unsupported variable kind {:?}",
                        record.variable_kind
                    ),
                );
                return None;
            }
        };
        let Some(variable) = record
            .variable
            .as_deref()
            .filter(|variable| !variable.trim().is_empty())
        else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::UnsupportedVariable,
                "volume field has no variable token".into(),
            );
            return None;
        };
        let variable_upper = variable.to_ascii_uppercase();
        if !variable_token_allowed(kind_upper.as_deref().unwrap_or_default(), &variable_upper) {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::UnsupportedVariable,
                format!(
                    "volume field variable '{variable}' does not match kind {:?}",
                    record.variable_kind
                ),
            );
            return None;
        }
        if record.values.is_empty() {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::InvalidValue,
                "volume field has no value references".into(),
            );
            return None;
        }
        let expectation = FieldExpectation {
            state,
            output_state,
            role,
            variable,
            kind_upper: kind_upper.as_deref(),
        };
        let mut values = Vec::new();
        for &value_id in &record.values {
            let Some(value_record) = self
                .file
                .fea
                .volume_values_and_locations
                .iter()
                .find(|value| value.entity_id == value_id)
            else {
                report_unresolved(
                    self.file,
                    value_id,
                    record.entity_id,
                    "volume value",
                    issues,
                );
                continue;
            };
            if let Some(point) = self.resolve_volume_point_value(value_record, expectation, issues)
            {
                values.push(point);
            }
        }
        if values.is_empty() {
            return None;
        }
        Some(FeaVolumeField {
            record: record.entity_id,
            state,
            output_reference,
            elements,
            basis,
            variable_kind: record.variable_kind.clone(),
            variable: record.variable.clone(),
            values,
        })
    }

    fn resolve_volume_point_value(
        &self,
        value_record: &FeaVolumeValueAndLocationRecord,
        expectation: FieldExpectation<'_>,
        issues: &mut Vec<FeaResultIssue>,
    ) -> Option<FeaVolumePointValue> {
        let value = parse_field_value(value_record, issues)?;
        if expectation.output_state && !value.is_unspecified() {
            push_issue(
                issues,
                value_record.entity_id,
                FeaResultIssueKind::InconsistentData,
                format!(
                    "output request state #{} carries a specified field value",
                    expectation.state
                ),
            );
            return None;
        }
        if !value_matches_role(&value, expectation.role) {
            push_issue(
                issues,
                value_record.entity_id,
                FeaResultIssueKind::InconsistentData,
                format!(
                    "field value does not match variable '{}' ({:?})",
                    expectation.variable, expectation.kind_upper
                ),
            );
            return None;
        }
        if let Some(coordinate_system) = value_record.coordinate_system {
            if !self.validate_coordinate_system(coordinate_system, value_record.entity_id, issues) {
                return None;
            }
        }
        if value_requires_coordinate_system(&value) && value_record.coordinate_system.is_none() {
            push_issue(
                issues,
                value_record.entity_id,
                FeaResultIssueKind::InconsistentData,
                "tensor or vector field value has no coordinate system".into(),
            );
            return None;
        }
        let Some(location_id) = value_record.location else {
            push_issue(
                issues,
                value_record.entity_id,
                FeaResultIssueKind::MissingReference,
                "field value has no volume location".into(),
            );
            return None;
        };
        let Some(location) = self
            .file
            .fea
            .volume_element_locations
            .iter()
            .find(|location| location.entity_id == location_id)
        else {
            report_unresolved(
                self.file,
                location_id,
                value_record.entity_id,
                "volume element location",
                issues,
            );
            return None;
        };
        let Some(point_id) = location.point else {
            push_issue(
                issues,
                value_record.entity_id,
                FeaResultIssueKind::MissingReference,
                format!("volume location #{location_id} has no parametric point"),
            );
            return None;
        };
        let Some(point) = self
            .file
            .fea
            .parametric_points
            .iter()
            .find(|point| point.entity_id == point_id)
        else {
            report_unresolved(
                self.file,
                point_id,
                value_record.entity_id,
                "parametric point",
                issues,
            );
            return None;
        };
        if !valid_parametric_coordinates(&point.coordinates) {
            push_issue(
                issues,
                value_record.entity_id,
                FeaResultIssueKind::InvalidValue,
                format!("parametric point #{point_id} has invalid coordinates"),
            );
            return None;
        }
        Some(FeaVolumePointValue {
            record: value_record.entity_id,
            value,
            location: location_id,
            parametric_point: point_id,
            coordinates: point.coordinates.clone(),
            coordinate_system: value_record.coordinate_system,
        })
    }

    fn validate_inline_field_value(
        &self,
        value_record: &FeaFieldValueRecord,
        check: InlineFieldCheck<'_>,
        issues: &mut Vec<FeaResultIssue>,
    ) -> Option<FeaFieldValue> {
        let value = parse_field_value_record(value_record, check.owner, issues)?;
        if check.expectation.output_state && !value.is_unspecified() {
            push_issue(
                issues,
                check.owner,
                FeaResultIssueKind::InconsistentData,
                format!(
                    "output request state #{} carries a specified field value",
                    check.expectation.state
                ),
            );
            return None;
        }
        if !value_matches_role(&value, check.expectation.role) {
            push_issue(
                issues,
                check.owner,
                FeaResultIssueKind::InconsistentData,
                format!(
                    "field value does not match variable '{}' ({:?})",
                    check.expectation.variable, check.expectation.kind_upper
                ),
            );
            return None;
        }
        if let Some(system) = check.coordinate_system {
            if !self.validate_coordinate_system(system, check.owner, issues) {
                return None;
            }
        }
        if check.require_coordinate_system
            && value_requires_coordinate_system(&value)
            && check.coordinate_system.is_none()
        {
            push_issue(
                issues,
                check.owner,
                FeaResultIssueKind::InconsistentData,
                "tensor or vector field value has no coordinate system".into(),
            );
            return None;
        }
        Some(value)
    }

    fn evaluate_field_variable_value(
        &self,
        record: &FeaFieldVariableValueRecord,
        state: u64,
        output_state: bool,
        issues: &mut Vec<FeaResultIssue>,
    ) -> Option<FeaFieldVariableValue> {
        let Some(output_reference) = record.element else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::MissingReference,
                "field variable record has no element reference".into(),
            );
            return None;
        };
        let elements =
            self.resolve_element_reference(output_reference, record.entity_id, 0, issues)?;
        let kind_upper = record.variable_kind.as_deref().map(str::to_ascii_uppercase);
        let Some(kind_string) = kind_upper.as_deref() else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::UnsupportedVariable,
                "field variable record has no variable kind".into(),
            );
            return None;
        };
        if !field_variable_kinds(record.kind).contains(&kind_string) {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::UnsupportedVariable,
                format!(
                    "field variable record has unsupported variable kind {:?}",
                    record.variable_kind
                ),
            );
            return None;
        }
        let Some(role) = variable_role(kind_string) else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::UnsupportedVariable,
                format!(
                    "field variable record has unsupported variable kind {:?}",
                    record.variable_kind
                ),
            );
            return None;
        };
        let Some(variable) = record
            .variable
            .as_deref()
            .filter(|variable| !variable.trim().is_empty())
        else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::UnsupportedVariable,
                "field variable record has no variable token".into(),
            );
            return None;
        };
        if !variable_token_allowed(kind_string, &variable.to_ascii_uppercase()) {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::UnsupportedVariable,
                format!(
                    "field variable '{variable}' does not match kind {:?}",
                    record.variable_kind
                ),
            );
            return None;
        }
        let expectation = FieldExpectation {
            state,
            output_state,
            role,
            variable,
            kind_upper: kind_upper.as_deref(),
        };
        if matches!(
            record.kind,
            FeaFieldVariableKind::BoundaryLocationPoints
                | FeaFieldVariableKind::BoundaryWholeFace
                | FeaFieldVariableKind::BoundaryNodalSpecified
        ) && !record.face.is_some_and(|face| (1..=6).contains(&face))
        {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::InvalidValue,
                format!("boundary field has invalid element face {:?}", record.face),
            );
            return None;
        }
        if matches!(
            record.kind,
            FeaFieldVariableKind::BoundaryEdgeLocationPoints
                | FeaFieldVariableKind::BoundaryEdgeWholeEdge
                | FeaFieldVariableKind::BoundaryEdgeConstantSpecified
                | FeaFieldVariableKind::BoundaryEdgeNodalSpecified
        ) && !record.edge.is_some_and(|edge| (1..=12).contains(&edge))
        {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::InvalidValue,
                format!(
                    "boundary edge field has invalid element edge {:?}",
                    record.edge
                ),
            );
            return None;
        }
        let values = match record.kind {
            FeaFieldVariableKind::VolumeWholeElement
            | FeaFieldVariableKind::VolumeConstantSpecified
            | FeaFieldVariableKind::BoundaryWholeFace
            | FeaFieldVariableKind::BoundaryEdgeWholeEdge
            | FeaFieldVariableKind::BoundaryEdgeConstantSpecified => {
                if record.field_values.len() != 1 {
                    push_issue(
                        issues,
                        record.entity_id,
                        FeaResultIssueKind::InvalidValue,
                        format!(
                            "field variable record has {} simple values, expected 1",
                            record.field_values.len()
                        ),
                    );
                    return None;
                }
                let value = self.validate_inline_field_value(
                    &record.field_values[0],
                    InlineFieldCheck {
                        owner: record.entity_id,
                        expectation,
                        coordinate_system: record.coordinate_system,
                        require_coordinate_system: true,
                    },
                    issues,
                )?;
                FeaFieldVariableValues::Single(value)
            }
            FeaFieldVariableKind::VolumeNodalSpecified
            | FeaFieldVariableKind::BoundaryNodalSpecified
            | FeaFieldVariableKind::BoundaryEdgeNodalSpecified => {
                let Some(additional_node_values) = record.additional_node_values else {
                    push_issue(
                        issues,
                        record.entity_id,
                        FeaResultIssueKind::InvalidValue,
                        "field variable record has no additional-node-values flag".into(),
                    );
                    return None;
                };
                if record.field_values.is_empty() {
                    push_issue(
                        issues,
                        record.entity_id,
                        FeaResultIssueKind::InvalidValue,
                        "field variable record has no nodal values".into(),
                    );
                    return None;
                }
                let mut values = Vec::new();
                for value_record in &record.field_values {
                    let value = self.validate_inline_field_value(
                        value_record,
                        InlineFieldCheck {
                            owner: record.entity_id,
                            expectation,
                            coordinate_system: None,
                            require_coordinate_system: false,
                        },
                        issues,
                    )?;
                    values.push(value);
                }
                FeaFieldVariableValues::Nodal {
                    values,
                    additional_node_values,
                }
            }
            FeaFieldVariableKind::BoundaryLocationPoints
            | FeaFieldVariableKind::BoundaryEdgeLocationPoints => {
                let Some(basis) = record.basis else {
                    push_issue(
                        issues,
                        record.entity_id,
                        FeaResultIssueKind::InvalidValue,
                        "field variable record has no basis flag".into(),
                    );
                    return None;
                };
                if record.values.is_empty() {
                    push_issue(
                        issues,
                        record.entity_id,
                        FeaResultIssueKind::InvalidValue,
                        "field variable record has no value references".into(),
                    );
                    return None;
                }
                let mut values = Vec::new();
                for &value_id in &record.values {
                    let Some(value_record) = self
                        .file
                        .fea
                        .volume_values_and_locations
                        .iter()
                        .find(|value| value.entity_id == value_id)
                    else {
                        report_unresolved(
                            self.file,
                            value_id,
                            record.entity_id,
                            "volume value",
                            issues,
                        );
                        continue;
                    };
                    if let Some(point) =
                        self.resolve_volume_point_value(value_record, expectation, issues)
                    {
                        values.push(point);
                    }
                }
                if values.is_empty() {
                    return None;
                }
                let _ = basis;
                FeaFieldVariableValues::Locations(values)
            }
        };
        Some(FeaFieldVariableValue {
            record: record.entity_id,
            state,
            output_reference,
            elements,
            basis: record.basis,
            variable_kind: record.variable_kind.clone(),
            variable: record.variable.clone(),
            face: record.face,
            edge: record.edge,
            coordinate_system: record.coordinate_system,
            values,
        })
    }

    fn evaluate_boundary_value(
        &self,
        record: &FeaBoundaryVariableValueRecord,
        state: u64,
        output_state: bool,
        issues: &mut Vec<FeaResultIssue>,
    ) -> Option<FeaBoundaryValue> {
        let Some(element) = record.element else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::MissingReference,
                "boundary value has no element".into(),
            );
            return None;
        };
        let Some(element_record) = self
            .file
            .fea
            .elements
            .iter()
            .find(|candidate| candidate.entity_id == element)
        else {
            report_unresolved(self.file, element, record.entity_id, "element", issues);
            return None;
        };
        if let (Some(expected), Some(actual)) = (self.model, element_record.model) {
            if expected != actual {
                push_issue(
                    issues,
                    record.entity_id,
                    FeaResultIssueKind::InconsistentData,
                    format!("element #{element} belongs to model #{actual}, expected #{expected}"),
                );
                return None;
            }
        }
        let Some(variable) = record
            .variable
            .as_deref()
            .filter(|variable| !variable.trim().is_empty())
        else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::UnsupportedVariable,
                "boundary value has no variable".into(),
            );
            return None;
        };
        let Some(variable_kind) = record.variable_kind.as_deref() else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::UnsupportedVariable,
                "boundary value has no variable kind".into(),
            );
            return None;
        };
        let kind_upper = variable_kind.to_ascii_uppercase();
        if !field_variable_kinds(FeaFieldVariableKind::BoundaryLocationPoints)
            .contains(&kind_upper.as_str())
        {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::UnsupportedVariable,
                format!(
                    "boundary value has unsupported variable kind {:?}",
                    record.variable_kind
                ),
            );
            return None;
        }
        let Some(role) = variable_role(&kind_upper) else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::UnsupportedVariable,
                format!(
                    "boundary value has unsupported variable kind {:?}",
                    record.variable_kind
                ),
            );
            return None;
        };
        if !variable_token_allowed(&kind_upper, &variable.to_ascii_uppercase()) {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::UnsupportedVariable,
                format!(
                    "boundary value variable '{variable}' does not match kind {:?}",
                    record.variable_kind
                ),
            );
            return None;
        }
        let constants: Vec<f64> = if record.constants.is_empty() {
            record.value.into_iter().collect()
        } else {
            record.constants.clone()
        };
        let field = if record.value_kind.is_none() {
            let Some(value) = record.value else {
                push_issue(
                    issues,
                    record.entity_id,
                    FeaResultIssueKind::InvalidValue,
                    "boundary value has no scalar number".into(),
                );
                return None;
            };
            if !value.is_finite() {
                push_issue(
                    issues,
                    record.entity_id,
                    FeaResultIssueKind::InvalidValue,
                    "boundary value is not finite".into(),
                );
                return None;
            }
            FeaFieldValue::Scalar(value)
        } else {
            parse_field_value_parts(
                record.value_kind.as_deref(),
                &constants,
                record.entity_id,
                issues,
            )?
        };
        if !value_matches_role(&field, role) {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::InconsistentData,
                format!(
                    "field value does not match variable '{variable}' ({:?})",
                    record.variable_kind
                ),
            );
            return None;
        }
        if output_state && !field.is_unspecified() {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::InconsistentData,
                format!("output request state #{state} carries a specified boundary value"),
            );
            return None;
        }
        let Some(face) = record.index.filter(|face| (1..=6).contains(face)) else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::InvalidValue,
                format!("boundary value has invalid element face {:?}", record.index),
            );
            return None;
        };
        if let Some(coordinate_system) = record.coordinate_system {
            if !self.validate_coordinate_system(coordinate_system, record.entity_id, issues) {
                return None;
            }
        }
        if value_requires_coordinate_system(&field) && record.coordinate_system.is_none() {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::InconsistentData,
                "tensor or vector field value has no coordinate system".into(),
            );
            return None;
        }
        let scalar = match field {
            FeaFieldValue::Scalar(value) => Some(value),
            _ => None,
        };
        Some(FeaBoundaryValue {
            record: record.entity_id,
            state,
            element,
            value: scalar,
            field,
            variable: variable.to_string(),
            face,
            coordinate_system: record.coordinate_system,
        })
    }

    fn evaluate_constraint_value(
        &self,
        record: &FeaConstraintValuesRecord,
        state: u64,
        result_control_steps: &[u64],
        issues: &mut Vec<FeaResultIssue>,
    ) -> Option<FeaConstraintValue> {
        let Some(constraint_id) = record.constraint else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::MissingReference,
                "constraint value has no constraint element".into(),
            );
            return None;
        };
        let Some(constraint) = self
            .file
            .fea
            .constraints
            .iter()
            .find(|constraint| constraint.entity_id == constraint_id)
        else {
            report_unresolved(
                self.file,
                constraint_id,
                record.entity_id,
                "constraint element",
                issues,
            );
            return None;
        };
        if constraint.controls.is_empty() {
            push_issue(
                issues,
                constraint.entity_id,
                FeaResultIssueKind::InvalidValue,
                "constraint element has no control steps".into(),
            );
            return None;
        }
        for &control in &constraint.controls {
            if !self
                .file
                .fea
                .control_steps
                .iter()
                .any(|step| step.entity_id == control)
            {
                report_unresolved(
                    self.file,
                    control,
                    constraint.entity_id,
                    "control step",
                    issues,
                );
                return None;
            }
        }
        if !result_control_steps.is_empty()
            && !constraint
                .controls
                .iter()
                .any(|control| result_control_steps.contains(control))
        {
            push_issue(
                issues,
                constraint.entity_id,
                FeaResultIssueKind::InconsistentData,
                "constraint element is not assigned to a result control step".into(),
            );
            return None;
        }
        let Some(node_reference) = constraint.node_group else {
            push_issue(
                issues,
                constraint.entity_id,
                FeaResultIssueKind::MissingReference,
                "constraint element has no node reference".into(),
            );
            return None;
        };
        let nodes = self.resolve_node_reference(node_reference, constraint.entity_id, 0, issues)?;
        let Some(coordinate_system) = constraint.coordinate_system else {
            push_issue(
                issues,
                constraint.entity_id,
                FeaResultIssueKind::MissingReference,
                "constraint element has no coordinate system".into(),
            );
            return None;
        };
        if !self.validate_coordinate_system(coordinate_system, constraint.entity_id, issues) {
            return None;
        }
        if constraint.freedoms.is_empty() {
            push_issue(
                issues,
                constraint.entity_id,
                FeaResultIssueKind::InvalidValue,
                "constraint element has no freedom coefficients".into(),
            );
            return None;
        }
        for &freedom in &constraint.freedoms {
            if !self
                .file
                .fea
                .freedom_coefficients
                .iter()
                .any(|coefficient| coefficient.entity_id == freedom)
            {
                report_unresolved(
                    self.file,
                    freedom,
                    constraint.entity_id,
                    "freedom coefficient",
                    issues,
                );
                return None;
            }
        }
        let Some(freedoms_ref) = record.freedoms else {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::MissingReference,
                "constraint value has no freedoms list".into(),
            );
            return None;
        };
        let freedoms = self.resolve_freedoms(freedoms_ref, record.entity_id, issues)?;
        if record.values.len() != freedoms.len() {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::InvalidValue,
                format!(
                    "constraint value has {} values for {} freedoms",
                    record.values.len(),
                    freedoms.len()
                ),
            );
            return None;
        }
        if record
            .values
            .iter()
            .flatten()
            .any(|value| !value.is_finite())
        {
            push_issue(
                issues,
                record.entity_id,
                FeaResultIssueKind::InvalidValue,
                "constraint value is not finite".into(),
            );
            return None;
        }
        Some(FeaConstraintValue {
            record: record.entity_id,
            state,
            constraint: constraint.entity_id,
            name: constraint.name.clone(),
            nodes,
            coordinate_system,
            freedoms,
            values: record.values.clone(),
        })
    }
}

fn parse_field_value(
    record: &FeaVolumeValueAndLocationRecord,
    issues: &mut Vec<FeaResultIssue>,
) -> Option<FeaFieldValue> {
    parse_field_value_parts(
        record.value_kind.as_deref(),
        &record.constants,
        record.entity_id,
        issues,
    )
}

fn parse_field_value_record(
    record: &FeaFieldValueRecord,
    entity_id: u64,
    issues: &mut Vec<FeaResultIssue>,
) -> Option<FeaFieldValue> {
    parse_field_value_parts(
        record.value_kind.as_deref(),
        &record.constants,
        entity_id,
        issues,
    )
}

fn parse_field_value_parts(
    kind: Option<&str>,
    constants: &[f64],
    entity_id: u64,
    issues: &mut Vec<FeaResultIssue>,
) -> Option<FeaFieldValue> {
    let kind_upper = kind.map(str::to_ascii_uppercase);
    match kind_upper.as_deref() {
        Some("UNSPECIFIED_VALUE") => {
            if !constants.is_empty() {
                push_issue(
                    issues,
                    entity_id,
                    FeaResultIssueKind::InvalidValue,
                    "unspecified field value carries components".into(),
                );
                return None;
            }
            Some(FeaFieldValue::Unspecified)
        }
        Some("SCALAR") => expect_components::<1>(constants, entity_id, issues)
            .map(|v| FeaFieldValue::Scalar(v[0])),
        Some("TENSOR1_2D") => {
            expect_components::<2>(constants, entity_id, issues).map(FeaFieldValue::Vector2)
        }
        Some("TENSOR1_3D") => {
            expect_components::<3>(constants, entity_id, issues).map(FeaFieldValue::Vector3)
        }
        Some("ANISOTROPIC_SYMMETRIC_TENSOR2_2D") => {
            expect_components::<3>(constants, entity_id, issues)
                .map(FeaFieldValue::SymmetricTensor2D)
        }
        Some("ISOTROPIC_SYMMETRIC_TENSOR2_3D") => {
            expect_components::<1>(constants, entity_id, issues)
                .map(|v| FeaFieldValue::IsotropicSymmetricTensor3D(v[0]))
        }
        Some("ORTHOTROPIC_SYMMETRIC_TENSOR2_3D") => {
            expect_components::<3>(constants, entity_id, issues)
                .map(FeaFieldValue::OrthotropicSymmetricTensor3D)
        }
        Some("ANISOTROPIC_SYMMETRIC_TENSOR2_3D") => {
            expect_components::<6>(constants, entity_id, issues)
                .map(FeaFieldValue::AnisotropicSymmetricTensor3D)
        }
        Some(other) => {
            push_issue(
                issues,
                entity_id,
                FeaResultIssueKind::UnsupportedValue,
                format!("field value has unsupported kind '{other}'"),
            );
            None
        }
        None => {
            push_issue(
                issues,
                entity_id,
                FeaResultIssueKind::UnsupportedValue,
                "field value has no select kind".into(),
            );
            None
        }
    }
}

fn expect_components<const N: usize>(
    constants: &[f64],
    entity_id: u64,
    issues: &mut Vec<FeaResultIssue>,
) -> Option<[f64; N]> {
    let Ok(values) = <[f64; N]>::try_from(constants) else {
        push_issue(
            issues,
            entity_id,
            FeaResultIssueKind::InvalidValue,
            format!(
                "field value has {} components, expected {N}",
                constants.len()
            ),
        );
        return None;
    };
    if values.iter().any(|value| !value.is_finite()) {
        push_issue(
            issues,
            entity_id,
            FeaResultIssueKind::InvalidValue,
            "field value has a non-finite component".into(),
        );
        return None;
    }
    Some(values)
}

fn variable_role(kind: &str) -> Option<ValueRole> {
    match kind {
        "VOLUME_SCALAR_VARIABLE"
        | "VOLUME_ANGULAR_VARIABLE"
        | "APPLICATION_DEFINED_SCALAR_VARIABLE"
        | "AGGREGATED_SCALAR_VARIABLE"
        | "AGGREGATED_ANGULAR_VARIABLE"
        | "BOUNDARY_SURFACE_SCALAR_VARIABLE"
        | "BOUNDARY_CURVE_SCALAR_VARIABLE" => Some(ValueRole::Scalar),
        "VOLUME_VECTOR_3D_VARIABLE"
        | "APPLICATION_DEFINED_VECTOR_3D_VARIABLE"
        | "AGGREGATED_VECTOR_3D_VARIABLE"
        | "BOUNDARY_SURFACE_VECTOR_3D_VARIABLE"
        | "BOUNDARY_CURVE_VECTOR_3D_VARIABLE" => Some(ValueRole::Vector3),
        "VOLUME_TENSOR2_3D_VARIABLE"
        | "APPLICATION_DEFINED_TENSOR2_3D_VARIABLE"
        | "AGGREGATED_TENSOR2_3D_VARIABLE" => Some(ValueRole::Tensor3),
        _ => None,
    }
}

fn field_variable_kinds(kind: FeaFieldVariableKind) -> &'static [&'static str] {
    const VOLUME: &[&str] = &[
        "VOLUME_SCALAR_VARIABLE",
        "VOLUME_ANGULAR_VARIABLE",
        "VOLUME_VECTOR_3D_VARIABLE",
        "VOLUME_TENSOR2_3D_VARIABLE",
        "APPLICATION_DEFINED_SCALAR_VARIABLE",
        "APPLICATION_DEFINED_VECTOR_3D_VARIABLE",
        "APPLICATION_DEFINED_TENSOR2_3D_VARIABLE",
    ];
    const AGGREGATED: &[&str] = &[
        "AGGREGATED_SCALAR_VARIABLE",
        "AGGREGATED_ANGULAR_VARIABLE",
        "AGGREGATED_VECTOR_3D_VARIABLE",
        "AGGREGATED_TENSOR2_3D_VARIABLE",
        "APPLICATION_DEFINED_SCALAR_VARIABLE",
        "APPLICATION_DEFINED_VECTOR_3D_VARIABLE",
        "APPLICATION_DEFINED_TENSOR2_3D_VARIABLE",
    ];
    const BOUNDARY_SURFACE: &[&str] = &[
        "BOUNDARY_SURFACE_SCALAR_VARIABLE",
        "BOUNDARY_SURFACE_VECTOR_3D_VARIABLE",
        "APPLICATION_DEFINED_SCALAR_VARIABLE",
        "APPLICATION_DEFINED_VECTOR_3D_VARIABLE",
    ];
    const BOUNDARY_AGGREGATED: &[&str] = &[
        "AGGREGATED_VECTOR_3D_VARIABLE",
        "APPLICATION_DEFINED_VECTOR_3D_VARIABLE",
    ];
    const BOUNDARY_CURVE: &[&str] = &[
        "BOUNDARY_CURVE_SCALAR_VARIABLE",
        "BOUNDARY_CURVE_VECTOR_3D_VARIABLE",
        "APPLICATION_DEFINED_SCALAR_VARIABLE",
        "APPLICATION_DEFINED_VECTOR_3D_VARIABLE",
    ];
    match kind {
        FeaFieldVariableKind::VolumeWholeElement => AGGREGATED,
        FeaFieldVariableKind::VolumeConstantSpecified
        | FeaFieldVariableKind::VolumeNodalSpecified => VOLUME,
        FeaFieldVariableKind::BoundaryLocationPoints
        | FeaFieldVariableKind::BoundaryNodalSpecified => BOUNDARY_SURFACE,
        FeaFieldVariableKind::BoundaryWholeFace | FeaFieldVariableKind::BoundaryEdgeWholeEdge => {
            BOUNDARY_AGGREGATED
        }
        FeaFieldVariableKind::BoundaryEdgeLocationPoints
        | FeaFieldVariableKind::BoundaryEdgeConstantSpecified
        | FeaFieldVariableKind::BoundaryEdgeNodalSpecified => BOUNDARY_CURVE,
    }
}

fn variable_token_allowed(kind: &str, token: &str) -> bool {
    match kind {
        "VOLUME_SCALAR_VARIABLE" => matches!(
            token,
            "TEMPERATURE" | "MOISTURE" | "REFERENCE_TEMPERATURE" | "STRAIN_ENERGY_PER_UNIT_VOLUME"
        ),
        "VOLUME_ANGULAR_VARIABLE" => matches!(
            token,
            "CONSTANT_ANGULAR_ACCELERATION" | "APPLICATION_DEFINED_ANGULAR_SCALAR_VARIABLE"
        ),
        "VOLUME_VECTOR_3D_VARIABLE" => matches!(
            token,
            "POSITION"
                | "APPLIED_FORCE_PER_UNIT_VOLUME"
                | "APPLIED_MOMENT_PER_UNIT_VOLUME"
                | "DISPLACEMENT"
                | "INFINITESIMAL_ROTATION"
                | "ACCELERATION"
        ),
        "VOLUME_TENSOR2_3D_VARIABLE" => matches!(token, "TOTAL_STRAIN" | "STRESS"),
        "AGGREGATED_SCALAR_VARIABLE" => {
            matches!(token, "TOTAL_STRAIN_ENERGY" | "MASS" | "VOLUME")
        }
        "AGGREGATED_ANGULAR_VARIABLE" => matches!(
            token,
            "TOTAL_APPLIED_MOMENT" | "APPLICATION_DEFINED_AGGREGATED_ANGULAR_SCALAR_VARIABLE"
        ),
        "AGGREGATED_VECTOR_3D_VARIABLE" => {
            matches!(token, "TOTAL_APPLIED_FORCE" | "CENTRE_OF_MASS_OFFSET")
        }
        "AGGREGATED_TENSOR2_3D_VARIABLE" => matches!(token, "ROTATIONAL_INERTIA"),
        "BOUNDARY_SURFACE_SCALAR_VARIABLE" => matches!(token, "PRESSURE"),
        "BOUNDARY_SURFACE_VECTOR_3D_VARIABLE" => matches!(
            token,
            "APPLIED_FORCE_PER_UNIT_AREA" | "APPLIED_MOMENT_PER_UNIT_AREA"
        ),
        "BOUNDARY_CURVE_SCALAR_VARIABLE" => matches!(token, "NORMAL_FORCE_PER_UNIT_LENGTH"),
        "BOUNDARY_CURVE_VECTOR_3D_VARIABLE" => matches!(
            token,
            "APPLIED_FORCE_PER_UNIT_LENGTH" | "APPLIED_MOMENT_PER_UNIT_LENGTH"
        ),
        "APPLICATION_DEFINED_SCALAR_VARIABLE"
        | "APPLICATION_DEFINED_VECTOR_3D_VARIABLE"
        | "APPLICATION_DEFINED_TENSOR2_3D_VARIABLE" => true,
        _ => false,
    }
}

fn value_matches_role(value: &FeaFieldValue, role: ValueRole) -> bool {
    matches!(
        (value, role),
        (FeaFieldValue::Unspecified, _)
            | (FeaFieldValue::Scalar(_), ValueRole::Scalar)
            | (FeaFieldValue::Vector3(_), ValueRole::Vector3)
            | (
                FeaFieldValue::IsotropicSymmetricTensor3D(_)
                    | FeaFieldValue::OrthotropicSymmetricTensor3D(_)
                    | FeaFieldValue::AnisotropicSymmetricTensor3D(_),
                ValueRole::Tensor3,
            )
    )
}

fn value_requires_coordinate_system(value: &FeaFieldValue) -> bool {
    !matches!(value, FeaFieldValue::Unspecified | FeaFieldValue::Scalar(_))
}

fn valid_parametric_coordinates(coordinates: &[f64]) -> bool {
    (1..=3).contains(&coordinates.len())
        && coordinates
            .iter()
            .all(|coordinate| coordinate.is_finite() && (-1.0..=1.0).contains(coordinate))
}

fn validate_plain_state(
    file: &MappedFile,
    state_id: u64,
    owner: u64,
    issues: &mut Vec<FeaResultIssue>,
) -> bool {
    let fea = &file.fea;
    if let Some(state) = fea.states.iter().find(|state| state.entity_id == state_id) {
        if state.kind == FeaStateKind::Calculated {
            push_issue(
                issues,
                owner,
                FeaResultIssueKind::InconsistentData,
                format!("calculated state #{state_id} cannot be a load-case input state"),
            );
            return false;
        }
        return true;
    }
    if fea
        .output_request_states
        .iter()
        .any(|state| state.entity_id == state_id)
    {
        push_issue(
            issues,
            owner,
            FeaResultIssueKind::InconsistentData,
            format!("output request state #{state_id} cannot be a load-case input state"),
        );
        return false;
    }
    report_unresolved(file, state_id, owner, "state", issues);
    false
}

fn resolve_coordinate_system(file: &MappedFile, id: u64, depth: usize) -> Option<AxisFrame> {
    if depth > 8 {
        return None;
    }
    if let Some(record) = file
        .fea
        .coordinate_systems
        .iter()
        .find(|coordinate_system| coordinate_system.entity_id == id)
    {
        let location = record.location?;
        let origin = match file.model.point(location)? {
            MappedPoint::P3(point) => *point,
            MappedPoint::P2(_) => return None,
        };
        let mut z = Vector3::new(0.0, 0.0, 1.0);
        if let Some(axis) = record.axis {
            let direction = match file.model.direction(axis)? {
                MappedDirection::D3(direction) => *direction,
                MappedDirection::D2(_) => return None,
            };
            z = direction;
        }
        let x_hint = match record.ref_direction {
            Some(ref_direction) => match file.model.direction(ref_direction)? {
                MappedDirection::D3(direction) => Some(*direction),
                MappedDirection::D2(_) => return None,
            },
            None => None,
        };
        return AxisFrame::from_directions(origin, z, x_hint);
    }
    if let Some(record) = file
        .fea
        .arbitrary_coordinate_systems
        .iter()
        .find(|coordinate_system| coordinate_system.entity_id == id)
    {
        return resolve_coordinate_system(file, record.coordinate_system?, depth + 1);
    }
    file.model.frame(id).copied()
}

fn report_unresolved(
    file: &MappedFile,
    id: u64,
    owner: u64,
    what: &str,
    issues: &mut Vec<FeaResultIssue>,
) {
    if let Some(kind) = fea_entity_kind(file, id) {
        push_issue(
            issues,
            owner,
            FeaResultIssueKind::WrongReferenceKind,
            format!("{what} #{id} is a {kind}"),
        );
    } else {
        push_issue(
            issues,
            owner,
            FeaResultIssueKind::MissingReference,
            format!("{what} #{id} is missing"),
        );
    }
}

fn push_issue(
    issues: &mut Vec<FeaResultIssue>,
    entity_id: u64,
    kind: FeaResultIssueKind,
    message: String,
) {
    issues.push(FeaResultIssue {
        entity_id,
        kind,
        message,
    });
}

fn fea_entity_kind(file: &MappedFile, id: u64) -> Option<&'static str> {
    let fea = &file.fea;
    if fea.controls.iter().any(|record| record.entity_id == id) {
        return Some("CONTROL");
    }
    if fea
        .control_steps
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("CONTROL_STEP");
    }
    if fea
        .load_processes
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("LOAD_PROCESS");
    }
    if fea.states.iter().any(|record| record.entity_id == id) {
        return Some("STATE");
    }
    if fea
        .output_request_states
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("OUTPUT_REQUEST_STATE");
    }
    if fea.results.iter().any(|record| record.entity_id == id) {
        return Some("RESULT");
    }
    if fea
        .result_sub_steps
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("RESULT_SUB_STEP");
    }
    if fea.nodes.iter().any(|record| record.entity_id == id) {
        return Some("NODE");
    }
    if fea.node_sets.iter().any(|record| record.entity_id == id) {
        return Some("NODE_SET");
    }
    if fea.node_groups.iter().any(|record| record.entity_id == id) {
        return Some("NODE_GROUP");
    }
    if fea.elements.iter().any(|record| record.entity_id == id) {
        return Some("ELEMENT");
    }
    if fea
        .element_groups
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("ELEMENT_GROUP");
    }
    if fea
        .element_descriptors
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("ELEMENT_DESCRIPTOR");
    }
    if fea
        .freedoms_lists
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("FREEDOMS_LIST");
    }
    if fea
        .freedom_coefficients
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("FREEDOM_AND_COEFFICIENT");
    }
    if fea
        .nodal_freedom_values
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("NODAL_FREEDOM_VALUES");
    }
    if fea
        .nodal_freedom_actions
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("NODAL_FREEDOM_ACTION_DEFINITION");
    }
    if fea.constraints.iter().any(|record| record.entity_id == id) {
        return Some("SINGLE_POINT_CONSTRAINT_ELEMENT");
    }
    if fea
        .constraint_values
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("SINGLE_POINT_CONSTRAINT_ELEMENT_VALUES");
    }
    if fea
        .boundary_variable_values
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("VOLUME_3D_ELEMENT_BOUNDARY_VARIABLE_VALUE");
    }
    if fea
        .volume_variable_values
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("VOLUME_3D_ELEMENT_LOCATION_POINT_VARIABLE_VALUES");
    }
    if fea
        .volume_values_and_locations
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("VOLUME_3D_ELEMENT_VALUE_AND_LOCATION");
    }
    if fea
        .volume_element_locations
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("VOLUME_ELEMENT_LOCATION");
    }
    if fea
        .parametric_points
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("FEA_PARAMETRIC_POINT");
    }
    if fea
        .coordinate_systems
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("FEA_AXIS2_PLACEMENT_3D");
    }
    if fea
        .arbitrary_coordinate_systems
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("ARBITRARY_VOLUME_3D_ELEMENT_COORDINATE_SYSTEM");
    }
    if fea
        .analysis_items
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("ANALYSIS_ITEM_WITHIN_REPRESENTATION");
    }
    if fea
        .element_materials
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("ELEMENT_MATERIAL");
    }
    if fea
        .material_properties
        .iter()
        .any(|record| record.entity_id == id)
    {
        return Some("MATERIAL_PROPERTY");
    }
    None
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    fn fixture() -> String {
        String::from(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#4=CARTESIAN_POINT('',(0.,0.,0.));\n\
#5=DIRECTION('',(0.,0.,1.));\n\
#6=DIRECTION('',(1.,0.,0.));\n\
#7=AXIS2_PLACEMENT_3D('',#4,#5,#6);\n\
#10=FEA_MODEL_3D('mesh',(#7),#3,'software',('CODE'),'desc','LINEAR_STATIC');\n\
#20=CONTROL(#10,'ctrl','src','desc',('opt'),('solver'));\n\
#21=CONTROL_LINEAR_STATIC_LOAD_INCREMENT_PROCESS('case','desc',#40);\n\
#22=CONTROL_LINEAR_STATIC_ANALYSIS_STEP(#20,'step',1,#39,'desc',#21);\n\
#30=RESULT('R1','desc','RESULTS STATIC');\n\
#31=RESULT_LINEAR_STATIC_ANALYSIS_SUB_STEP(#20,#30,#41);\n\
#32=CONTROL_RESULT_RELATIONSHIP(#22,#31);\n\
#39=SPECIFIED_STATE('S0','initial');\n\
#40=STATE('case','load case');\n\
#41=CALCULATED_STATE('result','static');\n\
#42=OUTPUT_REQUEST_STATE('req','request',(#22));\n\
#43=SPECIFIED_STATE('loads','loads');\n\
#44=STATE_RELATIONSHIP('rel','desc',#43,#40);\n\
#100=NODE('n1',(#300),#3,#10);\n\
#101=NODE('n2',(#300),#3,#10);\n\
#110=NODE_GROUP('nodes','desc',#10,(#100,#101));\n\
#120=FREEDOMS_LIST((ENUMERATED_DEGREE_OF_FREEDOM(.X_TRANSLATION.),ENUMERATED_DEGREE_OF_FREEDOM(.Y_TRANSLATION.),ENUMERATED_DEGREE_OF_FREEDOM(.Z_TRANSLATION.)));\n\
#121=FREEDOM_AND_COEFFICIENT(ENUMERATED_DEGREE_OF_FREEDOM(.X_TRANSLATION.),CONTEXT_DEPENDENT_MEASURE(1.0));\n\
#130=NODAL_FREEDOM_VALUES(#41,#100,#300,#120,(CONTEXT_DEPENDENT_MEASURE(1.0),CONTEXT_DEPENDENT_MEASURE(2.0),CONTEXT_DEPENDENT_MEASURE(3.0)));\n\
#131=NODAL_FREEDOM_VALUES(#42,#110,#300,#120,(UNSPECIFIED_VALUE(.UNSPECIFIED.),UNSPECIFIED_VALUE(.UNSPECIFIED.),UNSPECIFIED_VALUE(.UNSPECIFIED.)));\n\
#132=NODAL_FREEDOM_ACTION_DEFINITION(#43,#110,#300,#120,(CONTEXT_DEPENDENT_MEASURE(0.0),CONTEXT_DEPENDENT_MEASURE(-10.0),CONTEXT_DEPENDENT_MEASURE(0.0)),.APPLIED_LOADS.);\n\
#140=FEA_PARAMETRIC_POINT('p0',(0.0,0.0,0.0));\n\
#141=FEA_PARAMETRIC_POINT('p1',(0.5,1.0,-1.0));\n\
#150=VOLUME_ELEMENT_LOCATION(#140);\n\
#151=VOLUME_ELEMENT_LOCATION(#141);\n\
#160=VOLUME_3D_ELEMENT_VALUE_AND_LOCATION(ANISOTROPIC_SYMMETRIC_TENSOR2_3D((1.0,2.0,3.0,4.0,5.0,6.0)),#150,#305);\n\
#161=VOLUME_3D_ELEMENT_VALUE_AND_LOCATION(ANISOTROPIC_SYMMETRIC_TENSOR2_3D((7.0,8.0,9.0,10.0,11.0,12.0)),#151,#305);\n\
#162=VOLUME_3D_ELEMENT_VALUE_AND_LOCATION(UNSPECIFIED_VALUE(.UNSPECIFIED.),#150,$);\n\
#165=VOLUME_3D_ELEMENT_LOCATION_POINT_VARIABLE_VALUES(#42,#200,.F.,(#162),VOLUME_TENSOR2_3D_VARIABLE(.STRESS.));\n\
#166=VOLUME_3D_ELEMENT_LOCATION_POINT_VARIABLE_VALUES(#41,#200,.T.,(#160,#161),VOLUME_TENSOR2_3D_VARIABLE(.STRESS.));\n\
#170=VOLUME_3D_ELEMENT_BOUNDARY_CONSTANT_SPECIFIED_VARIABLE_VALUE(#43,#200,SCALAR(100.0),BOUNDARY_SURFACE_SCALAR_VARIABLE(.PRESSURE.),3,#305);\n\
#167=VOLUME_3D_ELEMENT_VALUE_AND_LOCATION(SCALAR(12.0),#150,$);\n\
#168=VOLUME_3D_ELEMENT_VALUE_AND_LOCATION(SCALAR(13.0),#151,$);\n\
#171=VOLUME_3D_ELEMENT_BOUNDARY_CONSTANT_SPECIFIED_VARIABLE_VALUE(#43,#200,TENSOR1_3D((1.0,2.0,3.0)),BOUNDARY_SURFACE_VECTOR_3D_VARIABLE(.APPLIED_FORCE_PER_UNIT_AREA.),2,#305);\n\
#172=VOLUME_3D_ELEMENT_CONSTANT_SPECIFIED_VARIABLE_VALUE(#41,#200,TENSOR1_3D((0.1,0.2,0.3)),VOLUME_VECTOR_3D_VARIABLE(.DISPLACEMENT.),#305);\n\
#173=VOLUME_3D_WHOLE_ELEMENT_VARIABLE_VALUE(#41,#200,SCALAR(2.5),AGGREGATED_SCALAR_VARIABLE(.VOLUME.),$);\n\
#174=VOLUME_3D_ELEMENT_NODAL_SPECIFIED_VARIABLE_VALUES(#41,#200,(SCALAR(1.5),SCALAR(2.5)),.T.,VOLUME_SCALAR_VARIABLE(.TEMPERATURE.));\n\
#175=VOLUME_3D_ELEMENT_BOUNDARY_LOCATION_POINT_VARIABLE_VALUES(#41,#200,.T.,(#167,#168),BOUNDARY_SURFACE_SCALAR_VARIABLE(.PRESSURE.),3);\n\
#176=VOLUME_3D_ELEMENT_BOUNDARY_WHOLE_FACE_VARIABLE_VALUE(#41,#200,TENSOR1_3D((4.0,5.0,6.0)),AGGREGATED_VECTOR_3D_VARIABLE(.TOTAL_APPLIED_FORCE.),4,#305);\n\
#177=VOLUME_3D_ELEMENT_BOUNDARY_NODAL_SPECIFIED_VARIABLE_VALUES(#41,#200,(SCALAR(7.0),SCALAR(8.0)),.F.,BOUNDARY_SURFACE_SCALAR_VARIABLE(.PRESSURE.),2);\n\
#178=VOLUME_3D_ELEMENT_BOUNDARY_EDGE_LOCATION_POINT_VOLUME_VARIABLE_VALUES(#41,#200,.F.,(#167),BOUNDARY_CURVE_SCALAR_VARIABLE(.NORMAL_FORCE_PER_UNIT_LENGTH.),1);\n\
#179=VOLUME_3D_ELEMENT_BOUNDARY_EDGE_WHOLE_EDGE_VARIABLE_VALUE(#41,#200,TENSOR1_3D((9.0,10.0,11.0)),AGGREGATED_VECTOR_3D_VARIABLE(.CENTRE_OF_MASS_OFFSET.),2,#305);\n\
#181=VOLUME_3D_ELEMENT_BOUNDARY_EDGE_CONSTANT_SPECIFIED_VOLUME_VARIABLE_VALUE(#41,#200,SCALAR(14.0),BOUNDARY_CURVE_SCALAR_VARIABLE(.NORMAL_FORCE_PER_UNIT_LENGTH.),3,#305);\n\
#182=VOLUME_3D_ELEMENT_BOUNDARY_EDGE_NODAL_SPECIFIED_VARIABLE_VALUES(#41,#200,(SCALAR(15.0),SCALAR(16.0)),.T.,BOUNDARY_CURVE_SCALAR_VARIABLE(.NORMAL_FORCE_PER_UNIT_LENGTH.),4);\n\
#183=VOLUME_3D_ELEMENT_NODAL_SPECIFIED_VARIABLE_VALUES(#42,#200,(UNSPECIFIED_VALUE(.UNSPECIFIED.),UNSPECIFIED_VALUE(.UNSPECIFIED.)),.F.,VOLUME_SCALAR_VARIABLE(.TEMPERATURE.));\n\
#184=VOLUME_3D_ELEMENT_CONSTANT_SPECIFIED_VARIABLE_VALUE(#43,#200,SCALAR(3.5),VOLUME_SCALAR_VARIABLE(.TEMPERATURE.),$);\n\
#180=SINGLE_POINT_CONSTRAINT_ELEMENT('fix',(#22),#110,#300,(#121),'constraint');\n\
#185=SINGLE_POINT_CONSTRAINT_ELEMENT_VALUES(#43,#180,#120,(CONTEXT_DEPENDENT_MEASURE(0.0),CONTEXT_DEPENDENT_MEASURE(0.0),CONTEXT_DEPENDENT_MEASURE(0.0)));\n\
#200=VOLUME_3D_ELEMENT_REPRESENTATION('e1',(#7),#3,(#100,#101),#10,$,$);\n\
#300=FEA_AXIS2_PLACEMENT_3D('cs',#4,#5,#6,.CARTESIAN.,'coord');\n\
#305=ARBITRARY_VOLUME_3D_ELEMENT_COORDINATE_SYSTEM('arb',#300);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        )
    }

    #[test]
    fn evaluates_result_values_and_load_case() {
        let file = parse_text(&fixture());
        let evaluation = file.evaluate_fea_result(30).unwrap();
        assert_eq!(evaluation.result, 30);
        assert_eq!(evaluation.name.as_deref(), Some("R1"));
        assert_eq!(evaluation.kind.as_deref(), Some("RESULTS STATIC"));
        assert_eq!(evaluation.model, Some(10));
        assert_eq!(evaluation.sub_steps, vec![31]);
        assert_eq!(evaluation.control_steps, vec![22]);
        assert_eq!(evaluation.calculated_states, vec![41]);
        assert_eq!(evaluation.output_states, vec![42]);
        assert_eq!(evaluation.input_states, vec![40, 43]);
        assert!(evaluation.issues.is_empty(), "{:?}", evaluation.issues);

        assert_eq!(evaluation.nodal_values.len(), 2);
        let nodal = &evaluation.nodal_values[0];
        assert_eq!(nodal.record, 130);
        assert_eq!(nodal.state, 41);
        assert_eq!(nodal.node_reference, 100);
        assert_eq!(nodal.nodes, vec![100]);
        assert_eq!(nodal.coordinate_system, 300);
        assert_eq!(nodal.freedoms.len(), 3);
        assert_eq!(nodal.values, vec![Some(1.0), Some(2.0), Some(3.0)]);
        let output = &evaluation.nodal_values[1];
        assert_eq!(output.record, 131);
        assert_eq!(output.nodes, vec![100, 101]);
        assert_eq!(output.values, vec![None, None, None]);

        assert_eq!(evaluation.volume_fields.len(), 2);
        let output_field = &evaluation.volume_fields[0];
        assert_eq!(output_field.record, 165);
        assert_eq!(output_field.state, 42);
        assert_eq!(output_field.elements, vec![200]);
        assert_eq!(output_field.values.len(), 1);
        assert_eq!(output_field.values[0].value, FeaFieldValue::Unspecified);
        assert_eq!(output_field.values[0].coordinates, vec![0.0, 0.0, 0.0]);
        let field = &evaluation.volume_fields[1];
        assert_eq!(field.record, 166);
        assert_eq!(field.state, 41);
        assert!(field.basis);
        assert_eq!(
            field.variable_kind.as_deref(),
            Some("VOLUME_TENSOR2_3D_VARIABLE")
        );
        assert_eq!(field.variable.as_deref(), Some("STRESS"));
        assert_eq!(field.values.len(), 2);
        assert_eq!(
            field.values[0].value,
            FeaFieldValue::AnisotropicSymmetricTensor3D([1.0, 2.0, 3.0, 4.0, 5.0, 6.0])
        );
        assert_eq!(field.values[0].parametric_point, 140);
        assert_eq!(field.values[0].coordinate_system, Some(305));
        assert_eq!(field.values[1].coordinates, vec![0.5, 1.0, -1.0]);

        assert_eq!(evaluation.boundary_values.len(), 2);
        let boundary = &evaluation.boundary_values[0];
        assert_eq!(boundary.element, 200);
        assert_eq!(boundary.value, Some(100.0));
        assert_eq!(boundary.field, FeaFieldValue::Scalar(100.0));
        assert_eq!(boundary.variable, "PRESSURE");
        assert_eq!(boundary.face, 3);
        assert_eq!(boundary.coordinate_system, Some(305));
        let vector_boundary = &evaluation.boundary_values[1];
        assert_eq!(vector_boundary.record, 171);
        assert_eq!(vector_boundary.value, None);
        assert_eq!(
            vector_boundary.field,
            FeaFieldValue::Vector3([1.0, 2.0, 3.0])
        );
        assert_eq!(vector_boundary.variable, "APPLIED_FORCE_PER_UNIT_AREA");
        assert_eq!(vector_boundary.face, 2);

        assert_eq!(evaluation.field_variable_values.len(), 12);
        let field_record = |id: u64| {
            evaluation
                .field_variable_values
                .iter()
                .find(|value| value.record == id)
                .unwrap()
        };
        let constant = field_record(172);
        assert_eq!(constant.state, 41);
        assert_eq!(constant.elements, vec![200]);
        assert_eq!(constant.coordinate_system, Some(305));
        assert_eq!(
            constant.values,
            FeaFieldVariableValues::Single(FeaFieldValue::Vector3([0.1, 0.2, 0.3]))
        );
        assert_eq!(
            field_record(173).values,
            FeaFieldVariableValues::Single(FeaFieldValue::Scalar(2.5))
        );
        assert_eq!(
            field_record(174).values,
            FeaFieldVariableValues::Nodal {
                values: vec![FeaFieldValue::Scalar(1.5), FeaFieldValue::Scalar(2.5)],
                additional_node_values: true
            }
        );
        let boundary_points = field_record(175);
        assert_eq!(boundary_points.basis, Some(true));
        assert_eq!(boundary_points.face, Some(3));
        assert_eq!(
            boundary_points.values,
            FeaFieldVariableValues::Locations(vec![
                FeaVolumePointValue {
                    record: 167,
                    value: FeaFieldValue::Scalar(12.0),
                    location: 150,
                    parametric_point: 140,
                    coordinates: vec![0.0, 0.0, 0.0],
                    coordinate_system: None,
                },
                FeaVolumePointValue {
                    record: 168,
                    value: FeaFieldValue::Scalar(13.0),
                    location: 151,
                    parametric_point: 141,
                    coordinates: vec![0.5, 1.0, -1.0],
                    coordinate_system: None,
                },
            ])
        );
        let whole_face = field_record(176);
        assert_eq!(whole_face.face, Some(4));
        assert_eq!(
            whole_face.values,
            FeaFieldVariableValues::Single(FeaFieldValue::Vector3([4.0, 5.0, 6.0]))
        );
        assert_eq!(
            field_record(177).values,
            FeaFieldVariableValues::Nodal {
                values: vec![FeaFieldValue::Scalar(7.0), FeaFieldValue::Scalar(8.0)],
                additional_node_values: false
            }
        );
        let edge_points = field_record(178);
        assert_eq!(edge_points.edge, Some(1));
        assert_eq!(edge_points.basis, Some(false));
        assert_eq!(
            edge_points.values,
            FeaFieldVariableValues::Locations(vec![FeaVolumePointValue {
                record: 167,
                value: FeaFieldValue::Scalar(12.0),
                location: 150,
                parametric_point: 140,
                coordinates: vec![0.0, 0.0, 0.0],
                coordinate_system: None,
            }])
        );
        let edge_whole = field_record(179);
        assert_eq!(edge_whole.edge, Some(2));
        assert_eq!(
            edge_whole.values,
            FeaFieldVariableValues::Single(FeaFieldValue::Vector3([9.0, 10.0, 11.0]))
        );
        let edge_constant = field_record(181);
        assert_eq!(edge_constant.edge, Some(3));
        assert_eq!(
            edge_constant.values,
            FeaFieldVariableValues::Single(FeaFieldValue::Scalar(14.0))
        );
        let edge_nodal = field_record(182);
        assert_eq!(edge_nodal.edge, Some(4));
        assert_eq!(
            edge_nodal.values,
            FeaFieldVariableValues::Nodal {
                values: vec![FeaFieldValue::Scalar(15.0), FeaFieldValue::Scalar(16.0)],
                additional_node_values: true
            }
        );
        assert_eq!(field_record(183).state, 42);
        assert_eq!(
            field_record(183).values,
            FeaFieldVariableValues::Nodal {
                values: vec![FeaFieldValue::Unspecified, FeaFieldValue::Unspecified],
                additional_node_values: false
            }
        );
        assert_eq!(field_record(184).state, 43);
        assert_eq!(
            field_record(184).values,
            FeaFieldVariableValues::Single(FeaFieldValue::Scalar(3.5))
        );

        assert_eq!(evaluation.nodal_actions.len(), 1);
        assert_eq!(evaluation.nodal_actions[0].record, 132);
        assert_eq!(evaluation.nodal_actions[0].action, "APPLIED_LOADS");
        assert_eq!(evaluation.nodal_actions[0].nodes, vec![100, 101]);
        assert_eq!(
            evaluation.nodal_actions[0].values,
            vec![Some(0.0), Some(-10.0), Some(0.0)]
        );

        assert_eq!(evaluation.constraint_values.len(), 1);
        let constraint = &evaluation.constraint_values[0];
        assert_eq!(constraint.constraint, 180);
        assert_eq!(constraint.name.as_deref(), Some("fix"));
        assert_eq!(constraint.nodes, vec![100, 101]);
        assert_eq!(constraint.coordinate_system, 300);
        assert_eq!(constraint.freedoms.len(), 3);
        assert_eq!(constraint.values, vec![Some(0.0), Some(0.0), Some(0.0)]);

        let frame = file.fea_coordinate_system(305).unwrap();
        assert!((frame.origin - nalgebra::Point3::new(0.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((frame.z - Vector3::new(0.0, 0.0, 1.0)).norm() < 1e-12);
        assert!(file.fea_coordinate_system(999).is_none());
        assert_eq!(file.fea_result_evaluations().len(), 1);
        assert!(file.evaluate_fea_result(999).is_none());
    }

    #[test]
    fn reports_result_reference_and_value_issues() {
        let mut file = parse_text(&fixture());
        file.fea.nodal_freedom_values[0].values.pop();
        file.fea.nodal_freedom_values[1].values[0] = Some(1.0);
        file.fea.volume_values_and_locations[0].coordinate_system = None;
        file.fea.volume_values_and_locations[1].value_kind = Some("SCALAR".into());
        file.fea.volume_values_and_locations[1].constants = vec![1.0];
        file.fea.volume_values_and_locations[2].location = None;
        file.fea.boundary_variable_values[0].index = Some(7);
        file.fea.nodal_freedom_actions[0].action_type = None;
        file.fea.constraints[0].node_group = Some(999);
        let evaluation = file.evaluate_fea_result(30).unwrap();
        assert_eq!(evaluation.nodal_values.len(), 0);
        assert_eq!(evaluation.volume_fields.len(), 0);
        assert_eq!(evaluation.boundary_values.len(), 1);
        assert_eq!(evaluation.boundary_values[0].record, 171);
        assert_eq!(evaluation.nodal_actions.len(), 0);
        assert_eq!(evaluation.constraint_values.len(), 0);
        let issue = |entity_id: u64, kind: FeaResultIssueKind| {
            evaluation
                .issues
                .iter()
                .any(|issue| issue.entity_id == entity_id && issue.kind == kind)
        };
        assert!(issue(130, FeaResultIssueKind::InvalidValue));
        assert!(issue(131, FeaResultIssueKind::InconsistentData));
        assert!(issue(160, FeaResultIssueKind::InconsistentData));
        assert!(issue(161, FeaResultIssueKind::InconsistentData));
        assert!(issue(162, FeaResultIssueKind::MissingReference));
        assert!(issue(170, FeaResultIssueKind::InvalidValue));
        assert!(issue(132, FeaResultIssueKind::InvalidValue));
        assert!(issue(180, FeaResultIssueKind::MissingReference));
    }

    #[test]
    fn reports_wrong_reference_and_unsupported_kinds() {
        let mut file = parse_text(&fixture());
        file.fea.nodal_freedom_values[0].freedoms = Some(100);
        file.fea.volume_variable_values[0].variable = Some("BOGUS".into());
        file.fea.volume_values_and_locations[0].value_kind = Some("MYSTERY".into());
        file.fea.volume_values_and_locations[1].value_kind = Some("MYSTERY".into());
        let evaluation = file.evaluate_fea_result(30).unwrap();
        assert_eq!(evaluation.nodal_values.len(), 1);
        assert_eq!(evaluation.volume_fields.len(), 0);
        let issue = |entity_id: u64, kind: FeaResultIssueKind| {
            evaluation
                .issues
                .iter()
                .any(|issue| issue.entity_id == entity_id && issue.kind == kind)
        };
        assert!(issue(130, FeaResultIssueKind::WrongReferenceKind));
        assert!(issue(165, FeaResultIssueKind::UnsupportedVariable));
        assert!(issue(160, FeaResultIssueKind::UnsupportedValue));
        assert!(issue(161, FeaResultIssueKind::UnsupportedValue));
    }

    #[test]
    fn reports_remaining_field_variable_issues() {
        let mut file = parse_text(&fixture());
        fn record(file: &mut crate::geom::MappedFile, id: u64) -> &mut FeaFieldVariableValueRecord {
            file.fea
                .field_variable_values
                .iter_mut()
                .find(|record| record.entity_id == id)
                .unwrap()
        }
        record(&mut file, 172).variable = Some("BOGUS".into());
        record(&mut file, 173).variable_kind = Some("BOUNDARY_SURFACE_SCALAR_VARIABLE".into());
        record(&mut file, 174).field_values[0].value_kind = Some("SCALAR".into());
        record(&mut file, 174).variable_kind = Some("VOLUME_VECTOR_3D_VARIABLE".into());
        record(&mut file, 174).variable = Some("DISPLACEMENT".into());
        record(&mut file, 175).face = Some(7);
        record(&mut file, 176).coordinate_system = None;
        record(&mut file, 178).edge = Some(13);
        record(&mut file, 183).field_values[0].value_kind = Some("SCALAR".into());
        record(&mut file, 183).field_values[0].constants = vec![1.0];
        record(&mut file, 181).element = Some(999);
        let evaluation = file.evaluate_fea_result(30).unwrap();
        let issue = |entity_id: u64, kind: FeaResultIssueKind| {
            evaluation
                .issues
                .iter()
                .any(|issue| issue.entity_id == entity_id && issue.kind == kind)
        };
        assert!(issue(172, FeaResultIssueKind::UnsupportedVariable));
        assert!(issue(173, FeaResultIssueKind::UnsupportedVariable));
        assert!(issue(174, FeaResultIssueKind::InconsistentData));
        assert!(issue(175, FeaResultIssueKind::InvalidValue));
        assert!(issue(176, FeaResultIssueKind::InconsistentData));
        assert!(issue(178, FeaResultIssueKind::InvalidValue));
        assert!(issue(183, FeaResultIssueKind::InconsistentData));
        assert!(issue(181, FeaResultIssueKind::MissingReference));
        let valid: Vec<u64> = evaluation
            .field_variable_values
            .iter()
            .map(|value| value.record)
            .collect();
        assert!(!valid.contains(&172));
        assert!(!valid.contains(&173));
        assert!(!valid.contains(&174));
        assert!(!valid.contains(&175));
        assert!(!valid.contains(&176));
        assert!(!valid.contains(&178));
        assert!(!valid.contains(&181));
        assert!(!valid.contains(&183));
        assert!(valid.contains(&179));
    }

    #[test]
    fn result_without_sub_step_reports_missing_reference() {
        let mut file = parse_text(&fixture());
        file.fea.results.push(crate::fea::FeaResultRecord {
            entity_id: 35,
            name: Some("orphan".into()),
            description: None,
            kind: None,
        });
        let evaluation = file.evaluate_fea_result(35).unwrap();
        assert!(evaluation.sub_steps.is_empty());
        assert!(evaluation.issues.iter().any(|issue| {
            issue.entity_id == 35 && issue.kind == FeaResultIssueKind::MissingReference
        }));
    }
}
