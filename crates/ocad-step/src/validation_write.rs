//! Writer for geometric validation property records (`PROPERTY_DEFINITION`
//! named `geometric validation property`, its representation and link).
//!
//! Source entity ids are kept so references between validation records remain
//! stable. Referenced contexts and target shapes resolve through the supplied
//! `external` map (preserved source records); standalone writes synthesize
//! placeholders and a millimetre representation context when they are absent.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use crate::validation::{
    ValidationItemRecord, ValidationModel, ValidationPropertyRecord, ValidationQuantity,
    ValidationTarget,
};
use crate::write::{
    StepWriteOptions, WriteError, WriterUnits, add_writer_units, escape_text, real,
    validate_write_options, write_file_footer, write_file_header,
};

const PROPERTY_NAME: &str = "geometric validation property";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RefRole {
    Context,
    ProductDefinitionShape,
    ShapeAspect,
}

struct ValidationWriter<'a> {
    options: &'a StepWriteOptions,
    external: &'a BTreeMap<u64, String>,
    rows: BTreeMap<u64, String>,
    defined: BTreeSet<u64>,
    roles: BTreeMap<u64, RefRole>,
    next_extra: u64,
    units: Option<WriterUnits>,
    measure_units: Option<(u64, u64)>,
    context: Option<u64>,
}

fn model_is_empty(model: &ValidationModel) -> bool {
    model.properties.is_empty()
}

fn model_max_id(model: &ValidationModel) -> u64 {
    let mut max = 0u64;
    let mut bump = |id: u64| max = max.max(id);
    for record in &model.properties {
        bump(record.pdr_entity);
        bump(record.property_entity);
        bump(record.representation_entity);
        bump(record.target.entity_id());
        if let Some(id) = record.product_definition {
            bump(id);
        }
        if let Some(id) = record.context {
            bump(id);
        }
        for item in &record.items {
            bump(item.entity_id);
        }
    }
    max
}

/// Writes a standalone validation-property document using placeholders for
/// referenced contexts and target shapes.
pub fn write_validation_step(
    model: &ValidationModel,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    write_validation_step_with_external(model, options, &BTreeMap::new())
}

/// Writes a standalone validation-property document with caller-supplied
/// external entity bodies keyed by id.
pub fn write_validation_step_with_external(
    model: &ValidationModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<String, WriteError> {
    let (_, rows) = validation_rows_with_external(model, options, external)?;
    let mut out = String::new();
    write_file_header(&mut out, options, "ocad validation property export");
    for (id, body) in &rows {
        let _ = writeln!(out, "#{id}={body};");
    }
    write_file_footer(&mut out);
    Ok(out)
}

/// Returns the validation-domain rows for the preserved-document merge:
/// model records plus synthesized helpers, without raw external rows.
pub(crate) fn validation_entities_with_external(
    model: &ValidationModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<BTreeMap<u64, String>, WriteError> {
    let (defined, rows) = validation_rows_with_external(model, options, external)?;
    let mut out = BTreeMap::new();
    for (id, body) in rows {
        if defined.contains(&id) || !external.contains_key(&id) {
            out.insert(id, body);
        }
    }
    Ok(out)
}

fn validation_rows_with_external(
    model: &ValidationModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<(BTreeSet<u64>, BTreeMap<u64, String>), WriteError> {
    if model_is_empty(model) {
        return Err(WriteError::Invalid("empty validation property model"));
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
    let base = model_max_id(model).max(external.keys().copied().max().unwrap_or(0));
    let mut writer = ValidationWriter {
        options,
        external,
        rows: BTreeMap::new(),
        defined: BTreeSet::new(),
        roles: BTreeMap::new(),
        next_extra: base + 1,
        units: None,
        measure_units: None,
        context: None,
    };
    writer.emit_records(model)?;
    let defined = writer.rows.keys().copied().collect();
    let rows = writer.finish_rows()?;
    Ok((defined, rows))
}

impl ValidationWriter<'_> {
    fn emit_records(&mut self, model: &ValidationModel) -> Result<(), WriteError> {
        for record in &model.properties {
            self.emit_property(record)?;
        }
        Ok(())
    }

    fn emit_property(&mut self, record: &ValidationPropertyRecord) -> Result<(), WriteError> {
        if record.items.is_empty() {
            return Err(WriteError::Invalid("validation property has no items"));
        }
        let target_id = record.target.entity_id();
        let role = match record.target {
            ValidationTarget::ProductDefinitionShape(_) => RefRole::ProductDefinitionShape,
            ValidationTarget::ShapeAspect(_) => RefRole::ShapeAspect,
        };
        let target = self.reference(target_id, role);
        let name = record
            .name
            .as_deref()
            .filter(|name| !name.is_empty())
            .unwrap_or(PROPERTY_NAME);
        let description = record.description.as_deref().unwrap_or("");
        self.add_record(
            record.property_entity,
            format!(
                "PROPERTY_DEFINITION({},{},{target})",
                self.text(name)?,
                self.text(description)?
            ),
        )?;
        let mut item_refs = Vec::with_capacity(record.items.len());
        for item in &record.items {
            self.emit_item(item)?;
            item_refs.push(format!("#{}", item.entity_id));
        }
        let context = self.context_ref(record.context)?;
        let representation_name = record.representation_name.as_deref().unwrap_or("");
        self.add_record(
            record.representation_entity,
            format!(
                "REPRESENTATION({},({}),#{context})",
                self.text(representation_name)?,
                item_refs.join(",")
            ),
        )?;
        self.add_record(
            record.pdr_entity,
            format!(
                "PROPERTY_DEFINITION_REPRESENTATION(#{},#{})",
                record.property_entity, record.representation_entity
            ),
        )?;
        Ok(())
    }

    fn emit_item(&mut self, item: &ValidationItemRecord) -> Result<(), WriteError> {
        if self.rows.contains_key(&item.entity_id) {
            return Ok(());
        }
        let body = match item.quantity {
            ValidationQuantity::VolumeMm3(value) => {
                let (_, volume) = self.measure_units()?;
                let name = item.name.as_deref().unwrap_or("volume measure");
                format!(
                    "MEASURE_REPRESENTATION_ITEM({},VOLUME_MEASURE({}),#{volume})",
                    self.text(name)?,
                    real(value)?
                )
            }
            ValidationQuantity::SurfaceAreaMm2(value) => {
                let (area, _) = self.measure_units()?;
                let name = item.name.as_deref().unwrap_or("surface area measure");
                format!(
                    "MEASURE_REPRESENTATION_ITEM({},AREA_MEASURE({}),#{area})",
                    self.text(name)?,
                    real(value)?
                )
            }
            ValidationQuantity::WettedAreaMm2(value) => {
                let (area, _) = self.measure_units()?;
                let name = item.name.as_deref().unwrap_or("wetted area measure");
                format!(
                    "MEASURE_REPRESENTATION_ITEM({},AREA_MEASURE({}),#{area})",
                    self.text(name)?,
                    real(value)?
                )
            }
            ValidationQuantity::SheetAreaMm2(value) => {
                let (area, _) = self.measure_units()?;
                let name = item
                    .name
                    .as_deref()
                    .unwrap_or("independent surface area measure");
                format!(
                    "MEASURE_REPRESENTATION_ITEM({},AREA_MEASURE({}),#{area})",
                    self.text(name)?,
                    real(value)?
                )
            }
            ValidationQuantity::CentroidMm(point) => {
                let (x, y, z) = self.point_values(point)?;
                let name = item.name.as_deref().unwrap_or("centre point");
                format!("CARTESIAN_POINT({},({x},{y},{z}))", self.text(name)?)
            }
            ValidationQuantity::SheetCentroidMm(point) => {
                let (x, y, z) = self.point_values(point)?;
                let name = item.name.as_deref().unwrap_or("surface centre point");
                format!("CARTESIAN_POINT({},({x},{y},{z}))", self.text(name)?)
            }
        };
        self.add_record(item.entity_id, body)
    }

    fn point_values(
        &self,
        point: nalgebra::Point3<f64>,
    ) -> Result<(String, String, String), WriteError> {
        let scale = self.options.length_unit.mm_per_unit();
        Ok((
            real(point.x / scale)?,
            real(point.y / scale)?,
            real(point.z / scale)?,
        ))
    }

    fn measure_units(&mut self) -> Result<(u64, u64), WriteError> {
        if let Some(units) = self.measure_units {
            return Ok(units);
        }
        let millimetre =
            self.alloc_extra("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))".into());
        let area_element = self.alloc_extra(format!("DERIVED_UNIT_ELEMENT(#{millimetre},2.)"));
        let area = self.alloc_extra(format!("DERIVED_UNIT((#{area_element}))"));
        let volume_element = self.alloc_extra(format!("DERIVED_UNIT_ELEMENT(#{millimetre},3.)"));
        let volume = self.alloc_extra(format!("DERIVED_UNIT((#{volume_element}))"));
        self.measure_units = Some((area, volume));
        Ok((area, volume))
    }

    fn context_ref(&mut self, requested: Option<u64>) -> Result<u64, WriteError> {
        if let Some(id) = requested {
            if self.external.contains_key(&id) || self.rows.contains_key(&id) {
                self.roles.entry(id).or_insert(RefRole::Context);
                return Ok(id);
            }
            let body = self.context_body()?;
            self.add_record(id, body)?;
            return Ok(id);
        }
        if let Some(id) = self.context {
            return Ok(id);
        }
        let body = self.context_body()?;
        let id = self.alloc_extra(body);
        self.context = Some(id);
        Ok(id)
    }

    fn context_body(&mut self) -> Result<String, WriteError> {
        let units = self.ensure_units()?;
        Ok(format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{},#{},#{})) REPRESENTATION_CONTEXT('',''))",
            units.uncertainty, units.length, units.angle, units.solid_angle
        ))
    }

    fn ensure_units(&mut self) -> Result<WriterUnits, WriteError> {
        if let Some(units) = self.units {
            return Ok(units);
        }
        let unit = self.options.length_unit;
        let units = add_writer_units(unit, 1e-6, |text| self.alloc_extra(text))?;
        self.units = Some(units);
        Ok(units)
    }

    fn reference(&mut self, id: u64, role: RefRole) -> String {
        if !self.defined.contains(&id) && !self.rows.contains_key(&id) {
            self.roles.entry(id).or_insert(role);
        }
        format!("#{id}")
    }

    fn text(&self, value: &str) -> Result<String, WriteError> {
        if value.contains('\0') {
            return Err(WriteError::Invalid("string contains NUL"));
        }
        Ok(format!("'{}'", escape_text(value)))
    }

    fn alloc_extra(&mut self, body: String) -> u64 {
        let id = self.next_extra;
        self.next_extra += 1;
        self.rows.insert(id, body);
        self.defined.insert(id);
        id
    }

    fn add_record(&mut self, id: u64, body: String) -> Result<(), WriteError> {
        if id == 0 {
            return Err(WriteError::Invalid("validation entity id must be nonzero"));
        }
        if let Some(existing) = self.rows.get(&id) {
            if existing == &body {
                return Ok(());
            }
            return Err(WriteError::Invalid("duplicate validation entity id"));
        }
        self.rows.insert(id, body);
        self.defined.insert(id);
        Ok(())
    }

    fn finish_rows(mut self) -> Result<BTreeMap<u64, String>, WriteError> {
        let mut max_id = self.rows.keys().next_back().copied().unwrap_or(0);
        for &id in self.roles.keys().chain(self.external.keys()) {
            max_id = max_id.max(id);
        }
        self.next_extra = max_id + 1;
        let external_rows: Vec<(u64, String)> = self
            .external
            .iter()
            .map(|(id, text)| (*id, text.trim().trim_end_matches(';').to_string()))
            .collect();
        for (id, text) in external_rows {
            self.rows.entry(id).or_insert(text);
        }
        let roles: Vec<(u64, RefRole)> = self
            .roles
            .iter()
            .filter(|(id, _)| !self.rows.contains_key(id))
            .map(|(id, role)| (*id, *role))
            .collect();
        for (id, role) in roles {
            if self.rows.contains_key(&id) {
                continue;
            }
            if let Some(text) = self.external.get(&id) {
                self.rows
                    .insert(id, text.trim().trim_end_matches(';').to_string());
                continue;
            }
            let body = match role {
                RefRole::Context => self.context_body()?,
                RefRole::ProductDefinitionShape => "PRODUCT_DEFINITION_SHAPE('','',$)".into(),
                RefRole::ShapeAspect => "SHAPE_ASPECT('','',$,.F.)".into(),
            };
            self.rows.insert(id, body);
        }
        Ok(self.rows)
    }
}
