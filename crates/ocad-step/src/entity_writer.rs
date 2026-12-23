//! Shared entity table and record helpers for the semantic-domain writers.
//!
//! Each domain writer keeps its source entity ids and emits deterministic
//! standalone rows, synthesizing placeholders for referenced entities the
//! caller did not supply through the `external` map. This module holds the
//! parts that do not depend on the domain's record grammar: external-map
//! validation, generated ids and geometry placeholders, unit and context
//! rows, reference resolution and file assembly.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use crate::write::{
    StepWriteOptions, WriteError, WriterUnits, add_writer_units, escape_text, real,
    write_file_footer, write_file_header,
};

/// Length uncertainty of synthesized representation contexts, in millimetres.
const CONTEXT_UNCERTAINTY_MM: f64 = 1e-6;

/// Rejects an external map whose ids are zero or whose bodies carry line
/// breaks or NUL bytes.
pub(crate) fn validate_external(external: &BTreeMap<u64, String>) -> Result<(), WriteError> {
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
    Ok(())
}

/// Quoted STEP string literal, rejecting an embedded NUL.
pub(crate) fn text_literal(value: &str) -> Result<String, WriteError> {
    if value.contains('\0') {
        return Err(WriteError::Invalid("string contains NUL"));
    }
    Ok(format!("'{}'", escape_text(value)))
}

/// Assembles a deterministic standalone exchange file from sorted rows.
pub(crate) fn standalone_text(
    rows: &BTreeMap<u64, String>,
    options: &StepWriteOptions,
    description: &str,
) -> String {
    let mut out = String::new();
    write_file_header(&mut out, options, description);
    for (id, body) in rows {
        let _ = writeln!(out, "#{id}={body};");
    }
    write_file_footer(&mut out);
    out
}

/// Keeps the domain-owned rows and synthesized helpers while dropping the
/// raw external rows preserved from the source document.
pub(crate) fn domain_entities(
    defined: &BTreeSet<u64>,
    rows: BTreeMap<u64, String>,
    external: &BTreeMap<u64, String>,
) -> BTreeMap<u64, String> {
    let mut out = BTreeMap::new();
    for (id, body) in rows {
        if defined.contains(&id) || !external.contains_key(&id) {
            out.insert(id, body);
        }
    }
    out
}

/// Generated geometry placeholders shared by the domain writers.
#[derive(Debug, Default, Clone, Copy)]
pub(crate) struct GeometryIds {
    point: Option<u64>,
    direction_z: Option<u64>,
    direction_x: Option<u64>,
    vector_z: Option<u64>,
    axis: Option<u64>,
    plane: Option<u64>,
}

/// Entity table owned by a domain writer.
pub(crate) struct EntityTable<'a> {
    pub(crate) options: &'a StepWriteOptions,
    pub(crate) external: &'a BTreeMap<u64, String>,
    pub(crate) rows: BTreeMap<u64, String>,
    pub(crate) next_extra: u64,
    pub(crate) units: Option<WriterUnits>,
    pub(crate) context: Option<u64>,
    geometry: GeometryIds,
}

impl<'a> EntityTable<'a> {
    pub(crate) fn new(
        options: &'a StepWriteOptions,
        external: &'a BTreeMap<u64, String>,
        next_extra: u64,
    ) -> Self {
        Self {
            options,
            external,
            rows: BTreeMap::new(),
            next_extra,
            units: None,
            context: None,
            geometry: GeometryIds::default(),
        }
    }

    /// Allocates a generated entity id above every existing row and reference.
    pub(crate) fn alloc_extra(&mut self, body: String) -> u64 {
        let id = self.next_extra;
        self.next_extra += 1;
        self.rows.insert(id, body);
        id
    }

    /// Inserts a source-id record, rejecting zero and duplicate ids.
    pub(crate) fn insert_record(
        &mut self,
        id: u64,
        body: String,
        zero_error: &'static str,
        duplicate_error: &'static str,
    ) -> Result<(), WriteError> {
        if id == 0 {
            return Err(WriteError::Invalid(zero_error));
        }
        if self.rows.contains_key(&id) {
            return Err(WriteError::Invalid(duplicate_error));
        }
        self.rows.insert(id, body);
        Ok(())
    }

    pub(crate) fn ensure_units(&mut self) -> Result<WriterUnits, WriteError> {
        if let Some(units) = self.units {
            return Ok(units);
        }
        let units = add_writer_units(self.options, CONTEXT_UNCERTAINTY_MM, |text| {
            self.alloc_extra(text)
        })?;
        self.units = Some(units);
        Ok(units)
    }

    pub(crate) fn context_body(&mut self) -> Result<String, WriteError> {
        let units = self.ensure_units()?;
        Ok(format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{},#{},#{})) REPRESENTATION_CONTEXT('',''))",
            units.uncertainty, units.length, units.angle, units.solid_angle
        ))
    }

    pub(crate) fn ensure_context(&mut self) -> Result<u64, WriteError> {
        if let Some(id) = self.context {
            return Ok(id);
        }
        let body = self.context_body()?;
        let id = self.alloc_extra(body);
        self.context = Some(id);
        Ok(id)
    }

    pub(crate) fn ensure_point(&mut self) -> u64 {
        if let Some(id) = self.geometry.point {
            return id;
        }
        let id = self.alloc_extra("CARTESIAN_POINT('',(0.,0.,0.))".into());
        self.geometry.point = Some(id);
        id
    }

    pub(crate) fn ensure_direction_z(&mut self) -> u64 {
        if let Some(id) = self.geometry.direction_z {
            return id;
        }
        let id = self.alloc_extra("DIRECTION('',(0.,0.,1.))".into());
        self.geometry.direction_z = Some(id);
        id
    }

    pub(crate) fn ensure_direction_x(&mut self) -> u64 {
        if let Some(id) = self.geometry.direction_x {
            return id;
        }
        let id = self.alloc_extra("DIRECTION('',(1.,0.,0.))".into());
        self.geometry.direction_x = Some(id);
        id
    }

    pub(crate) fn ensure_vector_z(&mut self) -> u64 {
        if let Some(id) = self.geometry.vector_z {
            return id;
        }
        let direction = self.ensure_direction_z();
        let id = self.alloc_extra(format!("VECTOR('',#{direction},1.)"));
        self.geometry.vector_z = Some(id);
        id
    }

    pub(crate) fn ensure_axis_placement(&mut self) -> u64 {
        if let Some(id) = self.geometry.axis {
            return id;
        }
        let point = self.ensure_point();
        let z = self.ensure_direction_z();
        let x = self.ensure_direction_x();
        let id = self.alloc_extra(format!("AXIS2_PLACEMENT_3D('',#{point},#{z},#{x})"));
        self.geometry.axis = Some(id);
        id
    }

    pub(crate) fn ensure_plane(&mut self) -> u64 {
        if let Some(id) = self.geometry.plane {
            return id;
        }
        let axis = self.ensure_axis_placement();
        let id = self.alloc_extra(format!("PLANE('',#{axis})"));
        self.geometry.plane = Some(id);
        id
    }

    /// Resolves ids referenced by the domain records that have no row yet:
    /// supplied external bodies win over placeholders generated per role.
    pub(crate) fn resolve_references<R: Copy>(
        &mut self,
        roles: &BTreeMap<u64, R>,
        include_all_external: bool,
        mut placeholder: impl FnMut(&mut Self, u64, R) -> Result<String, WriteError>,
    ) -> Result<(), WriteError> {
        let mut max_id = self.rows.keys().next_back().copied().unwrap_or(0);
        for &id in roles.keys().chain(self.external.keys()) {
            max_id = max_id.max(id);
        }
        self.next_extra = max_id + 1;
        if include_all_external {
            let external_rows: Vec<(u64, String)> = self
                .external
                .iter()
                .map(|(id, text)| (*id, text.trim().trim_end_matches(';').to_string()))
                .collect();
            for (id, text) in external_rows {
                self.rows.entry(id).or_insert(text);
            }
        }
        let pending: Vec<(u64, R)> = roles
            .iter()
            .filter(|(id, _)| !self.rows.contains_key(id))
            .map(|(&id, &role)| (id, role))
            .collect();
        for (id, role) in pending {
            if self.rows.contains_key(&id) {
                continue;
            }
            if let Some(text) = self.external.get(&id) {
                self.rows
                    .insert(id, text.trim().trim_end_matches(';').to_string());
                continue;
            }
            let body = placeholder(self, id, role)?;
            self.rows.insert(id, body);
        }
        Ok(())
    }

    pub(crate) fn string_opt(&self, value: Option<&str>) -> String {
        match value {
            Some(value) => format!("'{}'", escape_text(value)),
            None => "$".into(),
        }
    }

    pub(crate) fn bool_opt(&self, value: Option<bool>) -> String {
        match value {
            Some(true) => ".T.".into(),
            Some(false) => ".F.".into(),
            None => "$".into(),
        }
    }

    pub(crate) fn int_opt(&self, value: Option<i64>) -> String {
        match value {
            Some(value) => format!("{value}"),
            None => "$".into(),
        }
    }

    pub(crate) fn real_opt(&self, value: Option<f64>) -> Result<String, WriteError> {
        match value {
            Some(value) => real(value),
            None => Ok("$".into()),
        }
    }

    pub(crate) fn enum_token(&self, value: Option<&str>) -> String {
        match value {
            Some(value) => format!(".{value}."),
            None => "$".into(),
        }
    }

    pub(crate) fn number_list(&self, values: &[f64]) -> Result<String, WriteError> {
        let mut parts = Vec::with_capacity(values.len());
        for &value in values {
            parts.push(real(value)?);
        }
        Ok(format!("({})", parts.join(",")))
    }

    pub(crate) fn string_list(&self, values: &[String]) -> String {
        let parts: Vec<String> = values
            .iter()
            .map(|value| format!("'{}'", escape_text(value)))
            .collect();
        format!("({})", parts.join(","))
    }

    pub(crate) fn length_real(&self, value: f64) -> Result<String, WriteError> {
        real(value / self.options.mm_per_unit())
    }
}

/// A reference role that orders competing roles for the same entity id.
pub(crate) trait ReferenceRole: Copy {
    fn priority(self) -> u8;
}

impl ReferenceRole for () {
    fn priority(self) -> u8 {
        0
    }
}

/// Reference bookkeeping shared by the role-aware domain writers.
pub(crate) struct ReferenceRoles<R> {
    pub(crate) roles: BTreeMap<u64, R>,
}

impl<R> Default for ReferenceRoles<R> {
    fn default() -> Self {
        Self {
            roles: BTreeMap::new(),
        }
    }
}

impl<R: ReferenceRole> ReferenceRoles<R> {
    pub(crate) fn remember(&mut self, id: u64, role: R) -> String {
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

    pub(crate) fn reference(&mut self, id: Option<u64>, role: R) -> String {
        match id {
            Some(id) => self.remember(id, role),
            None => "$".into(),
        }
    }

    pub(crate) fn reference_list(&mut self, ids: &[u64], role: R) -> String {
        let mut refs = Vec::with_capacity(ids.len());
        for &id in ids {
            refs.push(self.remember(id, role));
        }
        format!("({})", refs.join(","))
    }
}
