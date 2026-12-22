//! EXPRESS schema tables and Part 21 instance validation.
//!
//! The tables are generated from the AP214 and AP242 longform EXPRESS
//! schemas by `cargo xtask gen-step-schema`. Validation checks entity
//! arity, required and derived attributes, attribute value kinds,
//! aggregate bounds, enumeration values and select alternatives. WHERE
//! rules are counted but not evaluated; they are reported as schema
//! metadata rather than as pass/fail results.

#[path = "schema_data.rs"]
mod schema_data;
#[path = "where_eval.rs"]
mod where_eval;

use std::collections::{BTreeMap, BTreeSet};

use crate::geom::MappedFile;
use crate::parser::Param;

/// One EXPRESS schema: entities sorted by name plus a flat type table.
#[derive(Debug)]
pub struct Schema {
    /// Schema name as written in the EXPRESS file.
    pub name: &'static str,
    /// Entities sorted by name for binary search.
    pub entities: &'static [SchemaEntity],
    /// Flat type table referenced by attribute type indices.
    pub types: &'static [SchemaType],
}

/// One EXPRESS WHERE rule kept as source text.
#[derive(Debug)]
pub struct SchemaWhereRule {
    /// Rule label (`wr1`, `ur1`, ...).
    pub label: &'static str,
    /// Rule expression as written in the EXPRESS schema.
    pub expression: &'static str,
}

/// One EXPRESS entity definition.
#[derive(Debug)]
pub struct SchemaEntity {
    /// Lowercase entity name.
    pub name: &'static str,
    /// Whether the entity is declared `ABSTRACT SUPERTYPE`.
    pub is_abstract: bool,
    /// WHERE rules declared on the entity.
    pub where_rules: &'static [SchemaWhereRule],
    /// Attributes in Part 21 serialization order, including inherited
    /// explicit attributes and derived redeclarations.
    pub attributes: &'static [SchemaAttribute],
    /// Attributes declared by this entity itself, used for complex-entity
    /// groups (inherited and redeclared attributes belong to other groups).
    pub own_attributes: &'static [SchemaAttribute],
    /// Direct supertype indices into [`Schema::entities`].
    pub supertypes: &'static [u16],
    /// Transitive supertype indices, sorted ascending.
    pub ancestors: &'static [u16],
}

/// One attribute of an entity.
#[derive(Debug)]
pub struct SchemaAttribute {
    /// Lowercase attribute name.
    pub name: &'static str,
    /// Index into [`Schema::types`].
    pub ty: u32,
    /// Whether the attribute is declared `OPTIONAL`.
    pub optional: bool,
    /// Whether the attribute is derived (serialized as `*` when present).
    pub derived: bool,
}

/// One alternative of an EXPRESS `SELECT`.
#[derive(Debug)]
pub struct SchemaSelectAlternative {
    /// Alternative name as written in the SELECT.
    pub name: &'static str,
    /// Index into [`Schema::types`].
    pub ty: u32,
}

/// A resolved EXPRESS type.
#[derive(Debug)]
pub enum SchemaType {
    /// Reference to an entity.
    Entity(&'static str),
    /// A `SELECT` with named alternatives.
    Select {
        /// Type name, when the select is a named type.
        name: Option<&'static str>,
        /// Alternatives as written in the SELECT.
        alternatives: &'static [SchemaSelectAlternative],
    },
    /// An `ENUMERATION` with its allowed values.
    Enumeration {
        /// Type name, when the enumeration is a named type.
        name: Option<&'static str>,
        /// Allowed lowercase values.
        values: &'static [&'static str],
    },
    /// A primitive EXPRESS type.
    Simple(SimpleType),
    /// An aggregate (`SET`, `LIST`, `BAG` or `ARRAY`).
    Aggregate {
        /// Type name, when the aggregate is a named type.
        name: Option<&'static str>,
        /// Element type index.
        element: u32,
        /// Minimum size, if bounded.
        min: Option<u32>,
        /// Maximum size, if bounded.
        max: Option<u32>,
        /// Whether the aggregate is declared `UNIQUE`.
        unique: bool,
    },
    /// A type name the generator could not resolve.
    Unknown(&'static str),
}

/// A primitive EXPRESS type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SimpleType {
    /// `STRING` with an optional width.
    String(Option<u32>),
    /// `INTEGER`.
    Integer,
    /// `REAL`.
    Real,
    /// `NUMBER`.
    Number,
    /// `BOOLEAN`.
    Boolean,
    /// `LOGICAL`.
    Logical,
    /// `BINARY` with an optional width.
    Binary(Option<u32>),
    /// `GENERIC`.
    Generic,
    /// `GENERIC_ENTITY`.
    GenericEntity,
}

/// Severity of a schema validation issue.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum SchemaIssueSeverity {
    /// The instance cannot be consumed reliably under the schema.
    Error,
    /// The instance is readable but does not follow the schema exactly.
    Warning,
}

/// Kind of a schema validation issue.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum SchemaIssueKind {
    /// The entity keyword is not in the schema.
    UnknownEntity,
    /// An abstract entity was instantiated.
    AbstractEntity,
    /// The parameter count does not match the entity attributes.
    AttributeCount,
    /// A required attribute is `$`.
    MissingAttribute,
    /// A derived attribute is not `*`.
    DerivedAttribute,
    /// A parameter does not match the attribute type.
    AttributeType,
    /// An aggregate is outside its declared bounds.
    AggregateBounds,
    /// An enumeration value is not declared.
    EnumerationValue,
    /// A select alternative does not match.
    SelectMismatch,
    /// A string exceeds its declared width.
    StringLength,
    /// A `UNIQUE` aggregate contains duplicates.
    UniqueViolation,
    /// An evaluated WHERE rule is false for this instance.
    WhereRuleFailed,
    /// A type name could not be resolved.
    UnknownType,
}

/// One schema validation issue.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct SchemaIssue {
    /// Entity id the issue belongs to, when applicable.
    pub entity: Option<u64>,
    /// Entity type name (or the unknown keyword).
    pub entity_type: String,
    /// Attribute name, when the issue is attribute-specific.
    pub attribute: Option<String>,
    /// Severity.
    pub severity: SchemaIssueSeverity,
    /// Issue kind.
    pub kind: SchemaIssueKind,
    /// Human-readable detail.
    pub detail: String,
}

/// Result of validating one document against one schema.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct SchemaValidationReport {
    /// Issues in deterministic order.
    pub issues: Vec<SchemaIssue>,
    /// Number of DATA-section entity instances.
    pub entities: usize,
    /// Number of entity instances whose keyword is in the schema.
    pub known_entities: usize,
    /// Number of WHERE rules on the entity types present in the document.
    pub where_rules: usize,
    /// Number of WHERE rules evaluated by the scoped evaluator.
    pub where_rules_evaluated: usize,
    /// Number of evaluated WHERE rules that failed.
    pub where_rules_failed: usize,
    /// Number of WHERE rules the scoped evaluator could not decide.
    pub where_rules_unevaluated: usize,
}

impl SchemaValidationReport {
    /// Whether any error-severity issue was found.
    pub fn has_errors(&self) -> bool {
        self.issues
            .iter()
            .any(|issue| issue.severity == SchemaIssueSeverity::Error)
    }

    /// Number of error-severity issues.
    pub fn error_count(&self) -> usize {
        self.issues
            .iter()
            .filter(|issue| issue.severity == SchemaIssueSeverity::Error)
            .count()
    }

    /// Number of warning-severity issues.
    pub fn warning_count(&self) -> usize {
        self.issues
            .iter()
            .filter(|issue| issue.severity == SchemaIssueSeverity::Warning)
            .count()
    }
}

impl Schema {
    /// Looks up an entity by lowercase name.
    pub fn entity(&self, name: &str) -> Option<&SchemaEntity> {
        self.entities
            .binary_search_by(|entity| entity.name.cmp(name))
            .ok()
            .map(|index| &self.entities[index])
    }

    /// Returns the type at `index`, if the index is valid.
    pub fn type_at(&self, index: u32) -> Option<&SchemaType> {
        self.types.get(index as usize)
    }

    /// Allowed values of a named enumeration type.
    pub fn enumeration_values(&self, name: &str) -> Option<&'static [&'static str]> {
        self.types.iter().find_map(|kind| match kind {
            SchemaType::Enumeration {
                name: type_name,
                values,
            } if *type_name == Some(name) => Some(*values),
            _ => None,
        })
    }

    /// Whether `entity` is `ancestor` or derives from it.
    pub fn is_subtype(&self, entity: &SchemaEntity, ancestor: &SchemaEntity) -> bool {
        if entity.name == ancestor.name {
            return true;
        }
        entity
            .ancestors
            .binary_search_by(|index| self.entities[*index as usize].name.cmp(ancestor.name))
            .is_ok()
    }
}

/// Names of the select types each entity is a member of, precomputed per run.
///
/// `TYPEOF` returns "the names of all the data types of which the parameter is
/// a member" (10303-11); select membership is part of that set because a value
/// referenced through a select-typed attribute is a member of the select.
#[derive(Debug, Default)]
pub struct SelectIndex {
    members: BTreeMap<&'static str, Vec<&'static str>>,
}

impl SelectIndex {
    /// Builds the index for `schema`.
    pub fn build(schema: &Schema) -> Self {
        let mut members: BTreeMap<&'static str, Vec<&'static str>> = BTreeMap::new();
        for (ty_index, ty) in schema.types.iter().enumerate() {
            let SchemaType::Select {
                name: Some(name), ..
            } = ty
            else {
                continue;
            };
            for entity in schema.entities {
                if select_reaches(schema, ty_index as u32, entity, &mut Vec::new()) {
                    members.entry(entity.name).or_default().push(name);
                }
            }
        }
        for names in members.values_mut() {
            names.sort_unstable();
        }
        Self { members }
    }

    /// Select type names of which `entity_name` is a member, sorted ascending.
    pub fn names(&self, entity_name: &str) -> &[&'static str] {
        self.members
            .get(entity_name)
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }
}

fn select_reaches(schema: &Schema, ty: u32, entity: &SchemaEntity, visited: &mut Vec<u32>) -> bool {
    if visited.contains(&ty) {
        return false;
    }
    visited.push(ty);
    let Some(SchemaType::Select { alternatives, .. }) = schema.type_at(ty) else {
        return false;
    };
    alternatives.iter().any(|alt| match schema.type_at(alt.ty) {
        Some(SchemaType::Entity(name)) => schema
            .entity(name)
            .is_some_and(|alt_entity| schema.is_subtype(entity, alt_entity)),
        Some(SchemaType::Select { .. }) => select_reaches(schema, alt.ty, entity, visited),
        _ => false,
    })
}

/// The AP214 schema table.
pub fn ap214() -> &'static Schema {
    &schema_data::AUTOMOTIVE_DESIGN
}

/// The AP242 schema table.
pub fn ap242() -> &'static Schema {
    &schema_data::AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF
}

/// Selects the schema from the document's `FILE_SCHEMA` header.
///
/// AP242 schema names contain `242`; every other document (AP203, AP214 and
/// documents without a header) uses the AP214 table.
pub fn schema_for_file(file: &MappedFile) -> &'static Schema {
    let mut text = String::new();
    for (keyword, params) in &file.header {
        if keyword == "file_schema" {
            collect_strings(params, &mut text);
        }
    }
    if text.contains("242") {
        ap242()
    } else {
        ap214()
    }
}

fn collect_strings(params: &[Param], out: &mut String) {
    for param in params {
        match param {
            Param::Str(value) => {
                out.push_str(value);
                out.push(' ');
            }
            Param::List(items) => collect_strings(items, out),
            Param::Typed(_, inner) => collect_strings(std::slice::from_ref(inner), out),
            _ => {}
        }
    }
}

/// Validates the document against `schema`.
pub fn validate_schema(file: &MappedFile, schema: &Schema) -> SchemaValidationReport {
    let mut issues = Vec::new();
    let mut known = 0usize;
    let mut seen = BTreeSet::new();

    for (id, entity) in &file.entities {
        if file.complex_groups.contains_key(id) {
            continue;
        }
        if validate_group(
            schema,
            file,
            Some(*id),
            &entity.keyword,
            &entity.params,
            false,
            &mut issues,
        ) {
            known += 1;
            seen.insert(entity_keyword_name(schema, &entity.keyword));
        }
    }
    for (id, groups) in &file.complex_groups {
        let mut any_known = false;
        for (keyword, params) in groups {
            if validate_group(schema, file, Some(*id), keyword, params, true, &mut issues) {
                any_known = true;
                seen.insert(entity_keyword_name(schema, keyword));
            }
        }
        if any_known {
            known += 1;
        }
    }

    let mut where_rules = 0usize;
    for entity in file.entities.values() {
        if let Some(schema_entity) = schema.entity(&entity.keyword) {
            where_rules += schema_entity.where_rules.len();
        }
    }
    for groups in file.complex_groups.values() {
        for (keyword, _) in groups {
            if let Some(schema_entity) = schema.entity(keyword) {
                where_rules += schema_entity.where_rules.len();
            }
        }
    }
    let inverse = where_eval::build_inverse(schema, file);
    let selects = SelectIndex::build(schema);
    let mut where_rules_evaluated = 0usize;
    let mut where_rules_failed = 0usize;
    for (id, entity) in &file.entities {
        if file.complex_groups.contains_key(id) {
            continue;
        }
        let Some(schema_entity) = schema.entity(&entity.keyword) else {
            continue;
        };
        for rule in schema_entity.where_rules {
            match where_eval::evaluate(
                schema,
                file,
                &inverse,
                &selects,
                *id,
                schema_entity,
                &entity.params,
                None,
                rule.expression,
            ) {
                where_eval::Outcome::True => where_rules_evaluated += 1,
                where_eval::Outcome::False => {
                    where_rules_evaluated += 1;
                    where_rules_failed += 1;
                    issues.push(SchemaIssue {
                        entity: Some(*id),
                        entity_type: schema_entity.name.to_string(),
                        attribute: None,
                        severity: SchemaIssueSeverity::Warning,
                        kind: SchemaIssueKind::WhereRuleFailed,
                        detail: format!("{}: {}", rule.label, rule.expression),
                    });
                }
                where_eval::Outcome::Unknown => {}
            }
        }
    }
    for (id, groups) in &file.complex_groups {
        let view = where_eval::ComplexView {
            groups: groups
                .iter()
                .filter_map(|(keyword, params)| {
                    schema
                        .entity(keyword)
                        .map(|entity| (keyword.as_str(), params.as_slice(), entity))
                })
                .collect(),
        };
        for (keyword, params) in groups {
            let Some(schema_entity) = schema.entity(keyword) else {
                continue;
            };
            for rule in schema_entity.where_rules {
                match where_eval::evaluate(
                    schema,
                    file,
                    &inverse,
                    &selects,
                    *id,
                    schema_entity,
                    params,
                    Some(&view),
                    rule.expression,
                ) {
                    where_eval::Outcome::True => where_rules_evaluated += 1,
                    where_eval::Outcome::False => {
                        where_rules_evaluated += 1;
                        where_rules_failed += 1;
                        issues.push(SchemaIssue {
                            entity: Some(*id),
                            entity_type: schema_entity.name.to_string(),
                            attribute: None,
                            severity: SchemaIssueSeverity::Warning,
                            kind: SchemaIssueKind::WhereRuleFailed,
                            detail: format!("{}: {}", rule.label, rule.expression),
                        });
                    }
                    where_eval::Outcome::Unknown => {}
                }
            }
        }
    }
    let where_rules_unevaluated = where_rules.saturating_sub(where_rules_evaluated);
    issues.sort();
    SchemaValidationReport {
        issues,
        entities: file.entities.len(),
        known_entities: known,
        where_rules,
        where_rules_evaluated,
        where_rules_failed,
        where_rules_unevaluated,
    }
}

/// Validates the document against the schema selected by its header.
pub fn validate_schema_for_file(file: &MappedFile) -> SchemaValidationReport {
    validate_schema(file, schema_for_file(file))
}

fn entity_keyword_name<'a>(schema: &'a Schema, keyword: &'a str) -> &'a str {
    schema.entity(keyword).map_or(keyword, |entity| entity.name)
}

fn validate_group(
    schema: &Schema,
    file: &MappedFile,
    entity_id: Option<u64>,
    keyword: &str,
    params: &[Param],
    complex: bool,
    issues: &mut Vec<SchemaIssue>,
) -> bool {
    let Some(entity) = schema.entity(keyword) else {
        issues.push(SchemaIssue {
            entity: entity_id,
            entity_type: keyword.to_string(),
            attribute: None,
            severity: SchemaIssueSeverity::Warning,
            kind: SchemaIssueKind::UnknownEntity,
            detail: keyword.to_string(),
        });
        return false;
    };
    if entity.is_abstract {
        issues.push(SchemaIssue {
            entity: entity_id,
            entity_type: entity.name.to_string(),
            attribute: None,
            severity: SchemaIssueSeverity::Warning,
            kind: SchemaIssueKind::AbstractEntity,
            detail: entity.name.to_string(),
        });
    }
    let attrs = if complex {
        entity.own_attributes
    } else {
        entity.attributes
    };
    let explicit: Vec<&SchemaAttribute> = attrs.iter().filter(|a| !a.derived).collect();
    let use_attrs: Vec<&SchemaAttribute> = if params.len() == attrs.len() {
        attrs.iter().collect()
    } else if params.len() == explicit.len() {
        explicit
    } else {
        issues.push(SchemaIssue {
            entity: entity_id,
            entity_type: entity.name.to_string(),
            attribute: None,
            severity: SchemaIssueSeverity::Error,
            kind: SchemaIssueKind::AttributeCount,
            detail: format!(
                "{} parameters, expected {} (or {} without derived)",
                params.len(),
                attrs.len(),
                explicit.len()
            ),
        });
        return true;
    };
    for (attr, param) in use_attrs.iter().zip(params) {
        if attr.derived {
            if !matches!(param, Param::Derived) {
                issues.push(SchemaIssue {
                    entity: entity_id,
                    entity_type: entity.name.to_string(),
                    attribute: Some(attr.name.to_string()),
                    severity: SchemaIssueSeverity::Error,
                    kind: SchemaIssueKind::DerivedAttribute,
                    detail: "derived attribute is not *".to_string(),
                });
            }
            continue;
        }
        if matches!(param, Param::Unset) && !attr.optional {
            issues.push(SchemaIssue {
                entity: entity_id,
                entity_type: entity.name.to_string(),
                attribute: Some(attr.name.to_string()),
                severity: SchemaIssueSeverity::Warning,
                kind: SchemaIssueKind::MissingAttribute,
                detail: format!("required attribute {} is $", attr.name),
            });
            continue;
        }
        let mut ctx = CheckCtx {
            schema,
            file,
            entity: entity_id,
            entity_type: entity.name,
            attribute: attr.name,
            issues,
        };
        ctx.check(param, attr.ty);
    }
    true
}

struct CheckCtx<'a> {
    schema: &'a Schema,
    file: &'a MappedFile,
    entity: Option<u64>,
    entity_type: &'a str,
    attribute: &'a str,
    issues: &'a mut Vec<SchemaIssue>,
}

impl CheckCtx<'_> {
    fn push(&mut self, severity: SchemaIssueSeverity, kind: SchemaIssueKind, detail: String) {
        self.issues.push(SchemaIssue {
            entity: self.entity,
            entity_type: self.entity_type.to_string(),
            attribute: Some(self.attribute.to_string()),
            severity,
            kind,
            detail,
        });
    }

    fn check(&mut self, param: &Param, ty_index: u32) -> bool {
        let Some(ty) = self.schema.type_at(ty_index) else {
            self.push(
                SchemaIssueSeverity::Warning,
                SchemaIssueKind::UnknownType,
                format!("unknown type index {ty_index}"),
            );
            return true;
        };
        match ty {
            SchemaType::Entity(name) => self.check_entity(param, name),
            SchemaType::Simple(simple) => self.check_simple(param, *simple),
            SchemaType::Enumeration { name, values } => {
                self.check_enumeration(param, *name, values, ty_index)
            }
            SchemaType::Aggregate {
                name,
                element,
                min,
                max,
                unique,
            } => self.check_aggregate(param, *name, *element, *min, *max, *unique, ty_index),
            SchemaType::Select {
                alternatives: alts, ..
            } => self.check_select(param, alts),
            SchemaType::Unknown(name) => {
                self.push(
                    SchemaIssueSeverity::Warning,
                    SchemaIssueKind::UnknownType,
                    name.to_string(),
                );
                true
            }
        }
    }

    fn check_entity(&mut self, param: &Param, name: &str) -> bool {
        match param {
            Param::Reference(target) => self.check_reference(*target, name),
            Param::Unset | Param::Derived => true,
            _ => {
                self.push(
                    SchemaIssueSeverity::Error,
                    SchemaIssueKind::AttributeType,
                    format!("expected entity reference to {name}"),
                );
                false
            }
        }
    }

    fn check_reference(&mut self, target: u64, name: &str) -> bool {
        let Some(expected) = self.schema.entity(name) else {
            self.push(
                SchemaIssueSeverity::Warning,
                SchemaIssueKind::UnknownType,
                name.to_string(),
            );
            return true;
        };
        let mut checked = false;
        let mut known = false;
        if let Some(entity) = self.file.entities.get(&target) {
            checked = true;
            if let Some(actual) = self.schema.entity(&entity.keyword) {
                known = true;
                if self.schema.is_subtype(actual, expected) {
                    return true;
                }
            }
        }
        if let Some(groups) = self.file.complex_groups.get(&target) {
            checked = true;
            for (keyword, _) in groups {
                if let Some(actual) = self.schema.entity(keyword) {
                    known = true;
                    if self.schema.is_subtype(actual, expected) {
                        return true;
                    }
                }
            }
        }
        if !checked {
            // Dangling references are reported by the document integrity gate.
            return true;
        }
        if !known {
            // The schema table may not cover every entity used by an older
            // application protocol; report the gap instead of a type error.
            self.push(
                SchemaIssueSeverity::Warning,
                SchemaIssueKind::UnknownEntity,
                format!("#{target} uses an entity outside the schema"),
            );
            return true;
        }
        self.push(
            SchemaIssueSeverity::Error,
            SchemaIssueKind::AttributeType,
            format!("#{target} is not a {name}"),
        );
        false
    }

    fn check_simple(&mut self, param: &Param, simple: SimpleType) -> bool {
        match simple {
            SimpleType::String(width) => match param {
                Param::Str(value) => {
                    if let Some(width) = width {
                        if value.chars().count() > width as usize {
                            self.push(
                                SchemaIssueSeverity::Warning,
                                SchemaIssueKind::StringLength,
                                format!("string length {} exceeds {width}", value.chars().count()),
                            );
                        }
                    }
                    true
                }
                Param::Unset | Param::Derived => true,
                _ => {
                    self.push(
                        SchemaIssueSeverity::Error,
                        SchemaIssueKind::AttributeType,
                        "expected string".to_string(),
                    );
                    false
                }
            },
            SimpleType::Integer => match param {
                Param::Int(_) => true,
                Param::Real(value) => {
                    self.push(
                        SchemaIssueSeverity::Warning,
                        SchemaIssueKind::AttributeType,
                        format!("integer attribute has real value {value}"),
                    );
                    true
                }
                Param::Unset | Param::Derived => true,
                _ => {
                    self.push(
                        SchemaIssueSeverity::Error,
                        SchemaIssueKind::AttributeType,
                        "expected integer".to_string(),
                    );
                    false
                }
            },
            SimpleType::Real => match param {
                Param::Int(_) | Param::Real(_) | Param::Unset | Param::Derived => true,
                _ => {
                    self.push(
                        SchemaIssueSeverity::Error,
                        SchemaIssueKind::AttributeType,
                        "expected real".to_string(),
                    );
                    false
                }
            },
            SimpleType::Number => match param {
                Param::Int(_) | Param::Real(_) | Param::Unset | Param::Derived => true,
                _ => {
                    self.push(
                        SchemaIssueSeverity::Error,
                        SchemaIssueKind::AttributeType,
                        "expected number".to_string(),
                    );
                    false
                }
            },
            SimpleType::Boolean => match param {
                Param::Enumeration(value)
                    if matches!(value.as_str(), "t" | "f" | "true" | "false") =>
                {
                    true
                }
                Param::Unset | Param::Derived => true,
                _ => {
                    self.push(
                        SchemaIssueSeverity::Error,
                        SchemaIssueKind::AttributeType,
                        "expected boolean".to_string(),
                    );
                    false
                }
            },
            SimpleType::Logical => match param {
                Param::Enumeration(value)
                    if matches!(
                        value.as_str(),
                        "t" | "f" | "u" | "true" | "false" | "unknown"
                    ) =>
                {
                    true
                }
                Param::Unset | Param::Derived => true,
                _ => {
                    self.push(
                        SchemaIssueSeverity::Error,
                        SchemaIssueKind::AttributeType,
                        "expected logical".to_string(),
                    );
                    false
                }
            },
            SimpleType::Binary(_) => match param {
                Param::Binary(_) | Param::Unset | Param::Derived => true,
                _ => {
                    self.push(
                        SchemaIssueSeverity::Error,
                        SchemaIssueKind::AttributeType,
                        "expected binary".to_string(),
                    );
                    false
                }
            },
            SimpleType::Generic | SimpleType::GenericEntity => true,
        }
    }

    fn check_enumeration(
        &mut self,
        param: &Param,
        name: Option<&str>,
        values: &[&str],
        ty: u32,
    ) -> bool {
        match param {
            Param::Enumeration(value) => {
                if values.contains(&value.as_str()) {
                    true
                } else {
                    self.push(
                        SchemaIssueSeverity::Error,
                        SchemaIssueKind::EnumerationValue,
                        format!("unknown enumeration value {value}"),
                    );
                    false
                }
            }
            Param::Typed(typed, inner) => {
                if name.is_some_and(|name| name == typed) {
                    self.check(inner, ty)
                } else {
                    self.push(
                        SchemaIssueSeverity::Error,
                        SchemaIssueKind::AttributeType,
                        format!("expected enumeration {name:?}"),
                    );
                    false
                }
            }
            Param::Unset | Param::Derived => true,
            _ => {
                self.push(
                    SchemaIssueSeverity::Error,
                    SchemaIssueKind::AttributeType,
                    "expected enumeration".to_string(),
                );
                false
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn check_aggregate(
        &mut self,
        param: &Param,
        name: Option<&str>,
        element: u32,
        min: Option<u32>,
        max: Option<u32>,
        unique: bool,
        ty: u32,
    ) -> bool {
        let items = match param {
            Param::List(items) => items,
            Param::Typed(typed, inner) if name.is_some_and(|name| name == typed) => {
                return self.check(inner, ty);
            }
            Param::Unset | Param::Derived => return true,
            _ => {
                self.push(
                    SchemaIssueSeverity::Error,
                    SchemaIssueKind::AttributeType,
                    "expected aggregate".to_string(),
                );
                return false;
            }
        };
        let mut ok = true;
        if let Some(min) = min {
            if (items.len() as u32) < min {
                self.push(
                    SchemaIssueSeverity::Warning,
                    SchemaIssueKind::AggregateBounds,
                    format!("aggregate size {} is below minimum {min}", items.len()),
                );
                ok = false;
            }
        }
        if let Some(max) = max {
            if (items.len() as u32) > max {
                self.push(
                    SchemaIssueSeverity::Warning,
                    SchemaIssueKind::AggregateBounds,
                    format!("aggregate size {} is above maximum {max}", items.len()),
                );
                ok = false;
            }
        }
        if unique {
            let mut seen = BTreeSet::new();
            for item in items {
                if !seen.insert(param_key(item)) {
                    self.push(
                        SchemaIssueSeverity::Error,
                        SchemaIssueKind::UniqueViolation,
                        "duplicate value in UNIQUE aggregate".to_string(),
                    );
                    ok = false;
                    break;
                }
            }
        }
        for item in items {
            if !self.check(item, element) {
                ok = false;
            }
        }
        ok
    }

    fn check_select(&mut self, param: &Param, alts: &[SchemaSelectAlternative]) -> bool {
        match param {
            Param::Unset | Param::Derived => true,
            Param::Typed(typed, inner) => {
                for alt in alts {
                    if alt.name == typed {
                        let mark = self.issues.len();
                        if self.check(inner, alt.ty) {
                            return true;
                        }
                        self.issues.truncate(mark);
                    }
                }
                // A typed value may name a nested select alternative.
                for alt in alts {
                    if matches!(self.schema.type_at(alt.ty), Some(SchemaType::Select { .. })) {
                        let mark = self.issues.len();
                        if self.check(param, alt.ty) {
                            return true;
                        }
                        self.issues.truncate(mark);
                    }
                }
                self.push(
                    SchemaIssueSeverity::Error,
                    SchemaIssueKind::SelectMismatch,
                    format!("typed value {typed} does not match any select alternative"),
                );
                false
            }
            _ => {
                for alt in alts {
                    let mark = self.issues.len();
                    if self.check(param, alt.ty) {
                        return true;
                    }
                    self.issues.truncate(mark);
                }
                self.push(
                    SchemaIssueSeverity::Error,
                    SchemaIssueKind::SelectMismatch,
                    "value does not match any select alternative".to_string(),
                );
                false
            }
        }
    }
}

fn param_key(param: &Param) -> String {
    match param {
        Param::Reference(id) => format!("#{id}"),
        Param::Int(value) => format!("i:{value}"),
        Param::Real(value) => format!("r:{value}"),
        Param::Str(value) => format!("s:{value}"),
        Param::Binary(value) => format!("b:{value}"),
        Param::Enumeration(value) => format!("e:{value}"),
        Param::List(items) => format!(
            "l:{}",
            items.iter().map(param_key).collect::<Vec<_>>().join(",")
        ),
        Param::Typed(name, inner) => format!("t:{name}:{}", param_key(inner)),
        Param::Unset => "u".to_string(),
        Param::Derived => "d".to_string(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    const AP214_HEADER: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 }'));\nENDSEC;\nDATA;\n";
    const AP242_HEADER: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));\nENDSEC;\nDATA;\n";
    const FOOTER: &str = "ENDSEC;\nEND-ISO-10303-21;\n";

    fn validate(text: &str) -> SchemaValidationReport {
        validate_schema_for_file(&parse_text(text))
    }

    #[test]
    fn ap214_placement_document_has_no_schema_errors() {
        let text = format!(
            "{AP214_HEADER}#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
             #2=DIRECTION('',(0.,0.,1.));\n\
             #3=AXIS2_PLACEMENT_3D('',#1,#2,#2);\n{FOOTER}"
        );
        let report = validate(&text);
        assert!(!report.has_errors(), "{:?}", report.issues);
    }

    #[test]
    fn aggregate_below_minimum_is_a_warning() {
        let text = format!("{AP214_HEADER}#1=EDGE_LOOP('',());\n{FOOTER}");
        let report = validate(&text);
        assert!(!report.has_errors());
        assert!(
            report
                .issues
                .iter()
                .any(|issue| issue.kind == SchemaIssueKind::AggregateBounds)
        );
    }

    #[test]
    fn unknown_entity_is_a_warning() {
        let text = format!("{AP214_HEADER}#1=NOT_IN_THE_SCHEMA('x');\n{FOOTER}");
        let report = validate(&text);
        assert!(!report.has_errors());
        assert!(
            report
                .issues
                .iter()
                .any(|issue| issue.kind == SchemaIssueKind::UnknownEntity)
        );
    }

    #[test]
    fn integer_attribute_with_real_value_is_a_warning() {
        let text = format!("{AP242_HEADER}#1=INTEGER_REPRESENTATION_ITEM('x',3.);\n{FOOTER}");
        let report = validate(&text);
        assert!(!report.has_errors(), "{:?}", report.issues);
        assert!(
            report
                .issues
                .iter()
                .any(|issue| issue.kind == SchemaIssueKind::AttributeType
                    && issue.severity == SchemaIssueSeverity::Warning)
        );
    }

    #[test]
    fn complex_unit_groups_use_own_attributes() {
        let text =
            format!("{AP214_HEADER}#1=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.));\n{FOOTER}");
        let report = validate(&text);
        assert!(!report.has_errors(), "{:?}", report.issues);
    }

    #[test]
    fn where_rule_true_is_evaluated() {
        let text = format!(
            "{AP214_HEADER}#1=DIRECTION('',(0.,0.,1.));\n\
             #2=VECTOR('',#1,1.);\n{FOOTER}"
        );
        let report = validate(&text);
        assert!(!report.has_errors(), "{:?}", report.issues);
        assert!(report.where_rules_evaluated > 0);
        assert_eq!(report.where_rules_failed, 0);
    }

    #[test]
    fn where_rule_failure_is_reported() {
        let text = format!(
            "{AP214_HEADER}#1=DIRECTION('',(0.,0.,1.));\n\
             #2=VECTOR('',#1,-1.);\n{FOOTER}"
        );
        let report = validate(&text);
        assert!(report.where_rules_failed > 0);
        assert!(
            report
                .issues
                .iter()
                .any(|issue| issue.kind == SchemaIssueKind::WhereRuleFailed)
        );
    }

    #[test]
    fn set_difference_query_is_unevaluated() {
        let text = format!("{AP214_HEADER}#1=SURFACE_SIDE_STYLE('x',(#1));\n{FOOTER}");
        let report = validate(&text);
        assert_eq!(report.where_rules_failed, 0, "{:?}", report.issues);
        assert_eq!(report.where_rules_evaluated, 0);
    }

    #[test]
    fn usedin_where_rule_is_evaluated() {
        let one = format!(
            "{AP214_HEADER}#1=GROUP('g','d');\n\
             #2=ID_ATTRIBUTE('a',#1);\n{FOOTER}"
        );
        let report = validate(&one);
        assert_eq!(report.where_rules_failed, 0, "{:?}", report.issues);
        assert!(report.where_rules_evaluated > 0);
        let two = format!(
            "{AP214_HEADER}#1=GROUP('g','d');\n\
             #2=ID_ATTRIBUTE('a',#1);\n\
             #3=ID_ATTRIBUTE('b',#1);\n{FOOTER}"
        );
        let report = validate(&two);
        assert!(report.where_rules_failed > 0);
        assert!(
            report
                .issues
                .iter()
                .any(|issue| issue.kind == SchemaIssueKind::WhereRuleFailed)
        );
    }

    #[test]
    fn query_where_rule_is_evaluated() {
        let text = format!("{AP214_HEADER}#1=DIRECTION('',(0.,0.,0.));\n{FOOTER}");
        let report = validate(&text);
        assert!(report.where_rules_failed > 0);
        assert!(
            report
                .issues
                .iter()
                .any(|issue| issue.kind == SchemaIssueKind::WhereRuleFailed)
        );
    }

    #[test]
    fn exists_where_rule_is_evaluated() {
        let text = format!("{AP214_HEADER}#1=PERSON('x',$,'y',$,$,$);\n{FOOTER}");
        let report = validate(&text);
        assert!(!report.has_errors(), "{:?}", report.issues);
        assert!(report.where_rules_evaluated > 0);
        assert_eq!(report.where_rules_failed, 0);
    }

    #[test]
    fn typed_select_value_is_accepted() {
        let text = format!(
            "{AP214_HEADER}#1=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.),#2);\n\
             #2=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.));\n{FOOTER}"
        );
        let report = validate(&text);
        assert!(!report.has_errors(), "{:?}", report.issues);
    }
}
