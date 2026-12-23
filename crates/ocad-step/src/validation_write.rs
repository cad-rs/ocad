//! Writer for geometric validation property records (`PROPERTY_DEFINITION`
//! named `geometric validation property`, its representation and link).
//!
//! Source entity ids are kept so references between validation records remain
//! stable. Referenced contexts and target shapes resolve through the supplied
//! `external` map (preserved source records); standalone writes synthesize
//! placeholders and a millimetre representation context when they are absent.

use std::collections::{BTreeMap, BTreeSet};

use crate::entity_writer::{
    EntityTable, ReferenceRole, ReferenceRoles, domain_entities, standalone_text, validate_external,
};
use crate::validation::{
    ValidationItemRecord, ValidationModel, ValidationPropertyRecord, ValidationQuantity,
    ValidationTarget,
};
use crate::write::{StepWriteOptions, WriteError, escape_text, real, validate_write_options};

const PROPERTY_NAME: &str = "geometric validation property";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RefRole {
    Context,
    ProductDefinitionShape,
    ShapeAspect,
}

impl ReferenceRole for RefRole {
    fn priority(self) -> u8 {
        0
    }
}

struct ValidationWriter<'a> {
    table: EntityTable<'a>,
    refs: ReferenceRoles<RefRole>,
    measure_units: Option<(u64, u64)>,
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
    Ok(standalone_text(
        &rows,
        options,
        "ocad validation property export",
    ))
}

/// Returns the validation-domain rows for the preserved-document merge:
/// model records plus synthesized helpers, without raw external rows.
pub(crate) fn validation_entities_with_external(
    model: &ValidationModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<BTreeMap<u64, String>, WriteError> {
    let (defined, rows) = validation_rows_with_external(model, options, external)?;
    Ok(domain_entities(&defined, rows, external))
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
    validate_external(external)?;
    let base = model_max_id(model).max(external.keys().copied().max().unwrap_or(0));
    let mut writer = ValidationWriter {
        table: EntityTable::new(options, external, base + 1),
        refs: ReferenceRoles::default(),
        measure_units: None,
    };
    writer.emit_records(model)?;
    let defined = writer.table.rows.keys().copied().collect();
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
        if self.table.rows.contains_key(&item.entity_id) {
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
        let scale = self.table.options.mm_per_unit();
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
        let millimetre = self
            .table
            .alloc_extra("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))".into());
        let area_element = self
            .table
            .alloc_extra(format!("DERIVED_UNIT_ELEMENT(#{millimetre},2.)"));
        let area = self
            .table
            .alloc_extra(format!("DERIVED_UNIT((#{area_element}))"));
        let volume_element = self
            .table
            .alloc_extra(format!("DERIVED_UNIT_ELEMENT(#{millimetre},3.)"));
        let volume = self
            .table
            .alloc_extra(format!("DERIVED_UNIT((#{volume_element}))"));
        self.measure_units = Some((area, volume));
        Ok((area, volume))
    }

    fn context_ref(&mut self, requested: Option<u64>) -> Result<u64, WriteError> {
        if let Some(id) = requested {
            if self.table.external.contains_key(&id) || self.table.rows.contains_key(&id) {
                let _ = self.refs.remember(id, RefRole::Context);
                return Ok(id);
            }
            let body = self.table.context_body()?;
            self.add_record(id, body)?;
            return Ok(id);
        }
        self.table.ensure_context()
    }

    fn reference(&mut self, id: u64, role: RefRole) -> String {
        if !self.table.rows.contains_key(&id) {
            let _ = self.refs.remember(id, role);
        }
        format!("#{id}")
    }

    fn text(&self, value: &str) -> Result<String, WriteError> {
        if value.contains('\0') {
            return Err(WriteError::Invalid("string contains NUL"));
        }
        Ok(format!("'{}'", escape_text(value)))
    }

    fn add_record(&mut self, id: u64, body: String) -> Result<(), WriteError> {
        if id == 0 {
            return Err(WriteError::Invalid("validation entity id must be nonzero"));
        }
        if let Some(existing) = self.table.rows.get(&id) {
            if existing == &body {
                return Ok(());
            }
            return Err(WriteError::Invalid("duplicate validation entity id"));
        }
        self.table.rows.insert(id, body);
        Ok(())
    }

    fn finish_rows(mut self) -> Result<BTreeMap<u64, String>, WriteError> {
        self.table
            .resolve_references(&self.refs.roles, true, |table, _, role| {
                placeholder(table, role)
            })?;
        Ok(self.table.rows)
    }
}

fn placeholder(table: &mut EntityTable<'_>, role: RefRole) -> Result<String, WriteError> {
    match role {
        RefRole::Context => table.context_body(),
        RefRole::ProductDefinitionShape => Ok("PRODUCT_DEFINITION_SHAPE('','',$)".into()),
        RefRole::ShapeAspect => Ok("SHAPE_ASPECT('','',$,.F.)".into()),
    }
}
