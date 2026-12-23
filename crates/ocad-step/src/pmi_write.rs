//! ISO 10303-21 writer for semantic PMI and GD&T records.
//!
//! The writer keeps every semantic entity id from the model and rebuilds the
//! minimal canonical chains the extractor reads: dimension characteristics
//! with their dimension representation, tolerance structures with datum
//! systems and tolerance zones, datum/target parameter structures, shape
//! aspects and their relationships, measure qualifications and annotation
//! planes. Resolved attachment anchors are backed by minimal vertex/edge/face
//! topology so the read-back recovers the same anchors. References to
//! entities outside the model are emitted as inert placeholders unless the
//! caller supplies their entity text through
//! [`write_pmi_step_with_external`].

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use nalgebra::{Point3, Vector3};

use crate::geom::MappedFile;
use crate::pmi::{
    AngularSelection, MaterialRequirement, PmiAttachment, PmiDatumModifier, PmiDatumReference,
    PmiFrame, PmiModel, PmiQualifier, ShapeAspectKind, ToleranceKind, ZoneDefinition, ZoneShape,
};
use crate::source::MappedBody;
use crate::write::{
    StepWriteOptions, WriteError, WriterUnits, add_writer_units, escape_text, real,
    validate_write_options, write_file_footer, write_file_header,
};

struct PmiWriter<'a> {
    options: &'a StepWriteOptions,
    external: &'a BTreeMap<u64, String>,
    rows: BTreeMap<u64, String>,
    roles: BTreeSet<u64>,
    next_extra: u64,
    units: Option<WriterUnits>,
    context: Option<u64>,
    inert_aspect: Option<u64>,
    angle_units: BTreeMap<u64, u64>,
    qualifiers: BTreeMap<u64, (String, Option<String>)>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum AnchorShape {
    Edge(Point3<f64>, Point3<f64>),
    Face(Point3<f64>),
    None,
}

/// Writes a PMI model as a deterministic standalone STEP file using generated
/// minimal chains and inert placeholders for referenced entities outside the
/// model.
pub fn write_pmi_step(model: &PmiModel, options: &StepWriteOptions) -> Result<String, WriteError> {
    write_pmi_step_with_external(model, options, &BTreeMap::new())
}

/// Writes a PMI model as a deterministic standalone STEP file. `external`
/// maps source entity ids to complete Part 21 entity bodies (`KEYWORD(...)`,
/// without `#id=` and `;`) for referenced non-PMI entities such as
/// representations, measures and geometry.
pub fn write_pmi_step_with_external(
    model: &PmiModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<String, WriteError> {
    let (_, rows) = pmi_rows_with_external(model, options, external)?;
    let mut out = String::new();
    write_file_header(&mut out, options, "ocad PMI export");
    for (id, body) in &rows {
        let _ = writeln!(out, "#{id}={body};");
    }
    write_file_footer(&mut out);
    Ok(out)
}

/// Writes a PMI model as a standalone STEP file while preserving the
/// isolated point and curve items referenced by its attachments.
///
/// `bodies` is the imported body list used to distinguish attachments that
/// already resolve to B-rep topology from isolated geometry items. The
/// isolated items and their dependency closure are copied from `file` at
/// their source ids, so the read-back attachments resolve to the same
/// coordinates and curve windows.
pub fn write_pmi_step_with_file(
    model: &PmiModel,
    file: &MappedFile,
    bodies: &[MappedBody],
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    let anchors = model.isolated_attachment_anchors(file, bodies);
    let roots = anchors.iter().map(|anchor| anchor.identified_item);
    let external = crate::document::raw_entity_closure(file, roots)?;
    write_pmi_step_with_external(model, options, &external)
}

/// Returns the domain-owned rows (model records and synthesized domain helpers)
/// with raw external rows omitted; shared-document writers merge these into the
/// preserved source table without replacing unrelated records.
pub(crate) fn pmi_rows_with_external(
    model: &PmiModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<(BTreeSet<u64>, BTreeMap<u64, String>), WriteError> {
    if model_is_empty(model) {
        return Err(WriteError::Invalid("empty PMI model"));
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
    let mut writer = PmiWriter {
        options,
        external,
        rows: BTreeMap::new(),
        roles: BTreeSet::new(),
        next_extra: base + 1,
        units: None,
        context: None,
        inert_aspect: None,
        angle_units: BTreeMap::new(),
        qualifiers: BTreeMap::new(),
    };
    writer.emit_records(model)?;
    let defined = writer.rows.keys().copied().collect::<BTreeSet<u64>>();
    let rows = writer.finish_rows()?;
    Ok((defined, rows))
}

/// Returns the domain-owned rows (model records and synthesized domain helpers)
/// with raw external rows omitted; shared-document writers merge these into the
/// preserved source table without replacing unrelated records.
pub(crate) fn pmi_entities_with_external(
    model: &PmiModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<BTreeMap<u64, String>, WriteError> {
    let (defined, rows) = pmi_rows_with_external(model, options, external)?;
    let mut out = BTreeMap::new();
    for (id, body) in rows {
        if defined.contains(&id) || !external.contains_key(&id) {
            out.insert(id, body);
        }
    }
    Ok(out)
}

pub(crate) fn model_is_empty(model: &PmiModel) -> bool {
    model.dimensions.is_empty()
        && model.geometric_tolerances.is_empty()
        && model.datums.is_empty()
        && model.annotation_planes.is_empty()
        && model.limits_and_fits.is_empty()
        && model.measure_qualifications.is_empty()
        && model.value_ranges.is_empty()
        && model.shape_aspects.is_empty()
        && model.shape_aspect_relationships.is_empty()
        && model.geometric_tolerance_relationships.is_empty()
        && model.item_usages.is_empty()
        && model.characterized_items.is_empty()
}

fn bump(max: &mut u64, id: u64) {
    if id > *max {
        *max = id;
    }
}

fn bump_opt(max: &mut u64, id: Option<u64>) {
    if let Some(id) = id {
        bump(max, id);
    }
}

fn bump_attachments(max: &mut u64, attachments: &[PmiAttachment]) {
    for attachment in attachments {
        bump(max, attachment.shape_aspect);
        bump(max, attachment.identified_item);
    }
}

fn bump_qualifiers(max: &mut u64, qualifiers: &[PmiQualifier]) {
    for qualifier in qualifiers {
        bump(max, qualifier.entity_id);
    }
}

pub(crate) fn model_max_id(model: &PmiModel) -> u64 {
    let mut max = 0u64;
    for dimension in &model.dimensions {
        bump(&mut max, dimension.entity_id);
        bump_opt(&mut max, dimension.path);
        bump_opt(&mut max, dimension.limits_and_fits);
        bump_qualifiers(&mut max, &dimension.nominal_qualifiers);
        bump_qualifiers(&mut max, &dimension.upper_limit_qualifiers);
        bump_qualifiers(&mut max, &dimension.lower_limit_qualifiers);
        bump_qualifiers(&mut max, &dimension.upper_deviation_qualifiers);
        bump_qualifiers(&mut max, &dimension.lower_deviation_qualifiers);
        bump_attachments(&mut max, &dimension.attachments);
    }
    for tolerance in &model.geometric_tolerances {
        bump(&mut max, tolerance.entity_id);
        bump_qualifiers(&mut max, &tolerance.magnitude_qualifiers);
        bump_qualifiers(&mut max, &tolerance.max_value_qualifiers);
        for reference in &tolerance.datum_references {
            bump(&mut max, reference.datum);
        }
        bump_attachments(&mut max, &tolerance.attachments);
    }
    for datum in &model.datums {
        bump(&mut max, datum.entity_id);
        bump_attachments(&mut max, &datum.attachments);
        for target in &datum.targets {
            bump(&mut max, target.feature_entity_id);
        }
    }
    for plane in &model.annotation_planes {
        bump(&mut max, plane.entity_id);
        bump(&mut max, plane.owner_entity_id);
        bump_opt(&mut max, plane.placeholder);
    }
    for record in &model.limits_and_fits {
        bump(&mut max, record.entity_id);
    }
    for record in &model.measure_qualifications {
        bump(&mut max, record.entity_id);
        bump_opt(&mut max, record.qualified_measure);
        bump_qualifiers(&mut max, &record.qualifiers);
        bump_qualifiers(&mut max, &record.qualified_item_qualifiers);
    }
    for record in &model.value_ranges {
        bump(&mut max, record.entity_id);
        for &item in &record.items {
            bump(&mut max, item);
        }
    }
    for record in &model.shape_aspects {
        bump(&mut max, record.entity_id);
        bump_opt(&mut max, record.of_shape);
    }
    for record in &model.shape_aspect_relationships {
        bump(&mut max, record.entity_id);
        bump_opt(&mut max, record.relating);
        bump_opt(&mut max, record.related);
    }
    for record in &model.geometric_tolerance_relationships {
        bump(&mut max, record.entity_id);
        bump_opt(&mut max, record.relating);
        bump_opt(&mut max, record.related);
    }
    for record in &model.item_usages {
        bump(&mut max, record.entity_id);
        bump_opt(&mut max, record.definition);
        bump_opt(&mut max, record.used_representation);
        for &item in &record.identified_items {
            bump(&mut max, item);
        }
    }
    for record in &model.characterized_items {
        bump(&mut max, record.entity_id);
        bump_opt(&mut max, record.item);
        bump_opt(&mut max, record.representation);
    }
    max
}

fn shape_aspect_keyword(kind: ShapeAspectKind) -> &'static str {
    match kind {
        ShapeAspectKind::ShapeAspect => "SHAPE_ASPECT",
        ShapeAspectKind::Composite => "COMPOSITE_SHAPE_ASPECT",
        ShapeAspectKind::CompositeGroup => "COMPOSITE_GROUP_SHAPE_ASPECT",
        ShapeAspectKind::AllAround => "ALL_AROUND_SHAPE_ASPECT",
        ShapeAspectKind::DatumFeature => "DATUM_FEATURE",
    }
}

fn tolerance_keyword(kind: ToleranceKind) -> &'static str {
    match kind {
        ToleranceKind::Angularity => "ANGULARITY_TOLERANCE",
        ToleranceKind::CircularRunout => "CIRCULAR_RUNOUT_TOLERANCE",
        ToleranceKind::Roundness => "ROUNDNESS_TOLERANCE",
        ToleranceKind::Coaxiality => "COAXIALITY_TOLERANCE",
        ToleranceKind::Concentricity => "CONCENTRICITY_TOLERANCE",
        ToleranceKind::Cylindricity => "CYLINDRICITY_TOLERANCE",
        ToleranceKind::Flatness => "FLATNESS_TOLERANCE",
        ToleranceKind::Parallelism => "PARALLELISM_TOLERANCE",
        ToleranceKind::Perpendicularity => "PERPENDICULARITY_TOLERANCE",
        ToleranceKind::Position => "POSITION_TOLERANCE",
        ToleranceKind::LineProfile => "LINE_PROFILE_TOLERANCE",
        ToleranceKind::SurfaceProfile => "SURFACE_PROFILE_TOLERANCE",
        ToleranceKind::Straightness => "STRAIGHTNESS_TOLERANCE",
        ToleranceKind::Symmetry => "SYMMETRY_TOLERANCE",
        ToleranceKind::TotalRunout => "TOTAL_RUNOUT_TOLERANCE",
    }
}

impl PmiWriter<'_> {
    fn emit_records(&mut self, model: &PmiModel) -> Result<(), WriteError> {
        self.emit_shape_aspects(model)?;
        self.emit_shape_aspect_relationships(model)?;
        self.emit_limits_and_fits(model)?;
        self.emit_value_ranges(model)?;
        self.emit_measure_qualifications(model)?;
        self.emit_geometric_tolerance_relationships(model)?;
        self.emit_item_usages(model)?;
        self.emit_characterized_items(model)?;
        self.emit_dimensions(model)?;
        self.emit_tolerances(model)?;
        self.emit_datums(model)?;
        self.emit_annotation_planes(model)?;
        self.emit_attachments(model)?;
        Ok(())
    }

    fn emit_shape_aspects(&mut self, model: &PmiModel) -> Result<(), WriteError> {
        for record in &model.shape_aspects {
            let keyword = match record.keyword.as_str() {
                "shape_aspect" => "SHAPE_ASPECT",
                "composite_shape_aspect" => "COMPOSITE_SHAPE_ASPECT",
                "composite_group_shape_aspect" => "COMPOSITE_GROUP_SHAPE_ASPECT",
                "all_around_shape_aspect" => "ALL_AROUND_SHAPE_ASPECT",
                "datum_feature" => "DATUM_FEATURE",
                "apex" => "APEX",
                "between_shape_aspect" => "BETWEEN_SHAPE_ASPECT",
                "continuos_shape_aspect" => "CONTINUOS_SHAPE_ASPECT",
                "continuous_shape_aspect" => "CONTINUOUS_SHAPE_ASPECT",
                "derived_shape_aspect" => "DERIVED_SHAPE_ASPECT",
                "geometric_alignment" => "GEOMETRIC_ALIGNMENT",
                "geometric_node" => "GEOMETRIC_NODE",
                "perpendicular_to" => "PERPENDICULAR_TO",
                "parallel_offset" => "PARALLEL_OFFSET",
                "general_datum_reference" => "GENERAL_DATUM_REFERENCE",
                "datum_reference_element" => "DATUM_REFERENCE_ELEMENT",
                "common_datum" => "COMMON_DATUM",
                _ => shape_aspect_keyword(record.kind),
            };
            let body = if keyword == "PARALLEL_OFFSET" {
                format!(
                    "{keyword}({},{},{},{},{})",
                    self.string_opt(record.name.as_deref()),
                    self.string_opt(record.description.as_deref()),
                    self.reference(record.of_shape),
                    self.bool_opt(record.product_definitional),
                    self.reference(record.offset)
                )
            } else if keyword == "COMMON_DATUM" {
                format!(
                    "{keyword}({},{},{},{},{},{},{},{},{})",
                    self.string_opt(record.name.as_deref()),
                    self.string_opt(record.description.as_deref()),
                    self.reference(record.of_shape),
                    self.bool_opt(record.product_definitional),
                    self.string_opt(record.datum_name.as_deref()),
                    self.string_opt(record.datum_description.as_deref()),
                    self.reference(record.datum_of_shape),
                    self.bool_opt(record.datum_product_definitional),
                    self.string_opt(record.datum_identification.as_deref())
                )
            } else if keyword == "GENERAL_DATUM_REFERENCE" || keyword == "DATUM_REFERENCE_ELEMENT" {
                let base = if let Some(base) = record.datum_base {
                    self.reference(Some(base))
                } else if !record.datum_base_elements.is_empty() {
                    let refs: Vec<String> = record
                        .datum_base_elements
                        .iter()
                        .map(|&id| self.reference(Some(id)))
                        .collect();
                    format!("({})", refs.join(","))
                } else {
                    "$".into()
                };
                let modifiers = self.datum_modifier_list(&record.datum_modifiers)?;
                format!(
                    "{keyword}({},{},{},{},{base},{modifiers})",
                    self.string_opt(record.name.as_deref()),
                    self.string_opt(record.description.as_deref()),
                    self.reference(record.of_shape),
                    self.bool_opt(record.product_definitional),
                )
            } else {
                format!(
                    "{keyword}({},{},{},{})",
                    self.string_opt(record.name.as_deref()),
                    self.string_opt(record.description.as_deref()),
                    self.reference(record.of_shape),
                    self.bool_opt(record.product_definitional)
                )
            };
            self.add_record(record.entity_id, body)?;
        }
        Ok(())
    }

    fn emit_shape_aspect_relationships(&mut self, model: &PmiModel) -> Result<(), WriteError> {
        for record in &model.shape_aspect_relationships {
            let keyword = match record.keyword.as_str() {
                "shape_aspect_deriving_relationship" => "SHAPE_ASPECT_DERIVING_RELATIONSHIP",
                "shape_aspect_transition" => "SHAPE_ASPECT_TRANSITION",
                _ => "SHAPE_ASPECT_RELATIONSHIP",
            };
            let body = format!(
                "{keyword}({},{},{},{})",
                self.string_opt(record.name.as_deref()),
                self.string_opt(record.description.as_deref()),
                self.reference(record.relating),
                self.reference(record.related)
            );
            self.add_record(record.entity_id, body)?;
        }
        Ok(())
    }

    fn emit_limits_and_fits(&mut self, model: &PmiModel) -> Result<(), WriteError> {
        for record in &model.limits_and_fits {
            let body = format!(
                "LIMITS_AND_FITS({},{},{},{})",
                self.string_opt(record.form_variance.as_deref()),
                self.string_opt(record.zone_variance.as_deref()),
                self.string_opt(record.grade.as_deref()),
                self.string_opt(record.source.as_deref())
            );
            self.add_record(record.entity_id, body)?;
        }
        Ok(())
    }

    fn emit_value_ranges(&mut self, model: &PmiModel) -> Result<(), WriteError> {
        for record in &model.value_ranges {
            let refs = self.reference_list(&record.items);
            let body = format!(
                "VALUE_RANGE({},SET_REPRESENTATION_ITEM(({})))",
                self.string_opt(record.name.as_deref()),
                refs
            );
            self.add_record(record.entity_id, body)?;
        }
        Ok(())
    }

    fn emit_measure_qualifications(&mut self, model: &PmiModel) -> Result<(), WriteError> {
        for record in &model.measure_qualifications {
            if let Some(target) = record.qualified_measure {
                let _ = self.emit_measure(
                    Some(target),
                    record.qualified_value_mm,
                    record.qualified_value_deg,
                    None,
                    &record.qualified_item_qualifiers,
                )?;
            }
            let qualifier_refs = self.qualifier_refs(&record.qualifiers)?;
            let body = format!(
                "MEASURE_QUALIFICATION({},{},{},({}))",
                self.string_opt(record.name.as_deref()),
                self.string_opt(record.description.as_deref()),
                self.reference(record.qualified_measure),
                qualifier_refs.join(",")
            );
            self.add_record(record.entity_id, body)?;
        }
        Ok(())
    }

    fn emit_geometric_tolerance_relationships(
        &mut self,
        model: &PmiModel,
    ) -> Result<(), WriteError> {
        for record in &model.geometric_tolerance_relationships {
            let body = format!(
                "GEOMETRIC_TOLERANCE_RELATIONSHIP({},{},{},{})",
                self.string_opt(record.name.as_deref()),
                self.string_opt(record.description.as_deref()),
                self.reference(record.relating),
                self.reference(record.related)
            );
            self.add_record(record.entity_id, body)?;
        }
        Ok(())
    }

    fn emit_item_usages(&mut self, model: &PmiModel) -> Result<(), WriteError> {
        for record in &model.item_usages {
            let definition = match record.definition {
                Some(id) => self.remember(id),
                None => "SET_REPRESENTATION_ITEM(())".into(),
            };
            let identified = self.reference_set(&record.identified_items);
            let body = format!(
                "ITEM_IDENTIFIED_REPRESENTATION_USAGE({},{},{},{},{})",
                self.string_opt(record.name.as_deref()),
                self.string_opt(record.description.as_deref()),
                definition,
                self.reference(record.used_representation),
                identified
            );
            self.add_record(record.entity_id, body)?;
        }
        Ok(())
    }

    fn emit_characterized_items(&mut self, model: &PmiModel) -> Result<(), WriteError> {
        for record in &model.characterized_items {
            let body = format!(
                "CHARACTERIZED_ITEM_WITHIN_REPRESENTATION({},{},{},{})",
                self.string_opt(record.name.as_deref()),
                self.string_opt(record.description.as_deref()),
                self.reference(record.item),
                self.reference(record.representation)
            );
            self.add_record(record.entity_id, body)?;
        }
        Ok(())
    }

    fn emit_dimensions(&mut self, model: &PmiModel) -> Result<(), WriteError> {
        for dimension in &model.dimensions {
            let aspect = dimension
                .attachments
                .first()
                .map(|attachment| attachment.shape_aspect);
            let aspect_ref = self.reference(aspect);
            let name = self.string_opt(dimension.name.as_deref());
            let path = if self.options.schema == crate::write::StepSchema::Ap242 {
                dimension.path
            } else {
                None
            };
            let body = if dimension.keyword == "dimensional_size_with_datum_feature" {
                let applies_to = if let Some(aspect) = dimension.shape_aspect_applies_to {
                    self.reference(Some(aspect))
                } else {
                    aspect_ref
                };
                format!(
                    "DIMENSIONAL_SIZE_WITH_DATUM_FEATURE({},{},{},{},{applies_to},{name})",
                    self.string_opt(dimension.shape_aspect_name.as_deref()),
                    self.string_opt(dimension.shape_aspect_description.as_deref()),
                    self.reference(dimension.shape_aspect_of_shape),
                    self.bool_opt(dimension.shape_aspect_product_definitional),
                )
            } else if dimension.keyword == "directed_dimensional_location" {
                let relating = dimension
                    .relating_aspect
                    .or_else(|| dimension.attachments.first().map(|item| item.shape_aspect));
                let related = dimension
                    .related_aspect
                    .or_else(|| dimension.attachments.get(1).map(|item| item.shape_aspect));
                format!(
                    "DIRECTED_DIMENSIONAL_LOCATION({name},$,{},{})",
                    self.reference(relating),
                    self.reference(related)
                )
            } else {
                match (dimension.is_location, dimension.is_angular, path) {
                    (false, false, Some(path)) => format!(
                        "DIMENSIONAL_SIZE_WITH_PATH({aspect_ref},{name},{})",
                        self.reference(Some(path))
                    ),
                    (false, false, None) => format!("DIMENSIONAL_SIZE({aspect_ref},{name})"),
                    (false, true, _) => format!(
                        "ANGULAR_SIZE({aspect_ref},{name},{})",
                        self.angular_selection_opt(dimension.angle_selection)?
                    ),
                    (true, false, Some(path)) => {
                        let relating = dimension.relating_aspect.or_else(|| {
                            dimension.attachments.first().map(|item| item.shape_aspect)
                        });
                        let related = dimension
                            .related_aspect
                            .or_else(|| dimension.attachments.get(1).map(|item| item.shape_aspect));
                        format!(
                            "DIMENSIONAL_LOCATION_WITH_PATH({name},$,{},{},{})",
                            self.reference(relating),
                            self.reference(related),
                            self.reference(Some(path))
                        )
                    }
                    (true, false, None) => {
                        let relating = dimension.relating_aspect.or_else(|| {
                            dimension.attachments.first().map(|item| item.shape_aspect)
                        });
                        let related = dimension
                            .related_aspect
                            .or_else(|| dimension.attachments.get(1).map(|item| item.shape_aspect));
                        format!(
                            "DIMENSIONAL_LOCATION({name},$,{},{})",
                            self.reference(relating),
                            self.reference(related)
                        )
                    }
                    (true, true, _) => {
                        let relating = dimension.relating_aspect.or_else(|| {
                            dimension.attachments.first().map(|item| item.shape_aspect)
                        });
                        let related = dimension
                            .related_aspect
                            .or_else(|| dimension.attachments.get(1).map(|item| item.shape_aspect));
                        format!(
                            "ANGULAR_LOCATION({name},$,{},{},{})",
                            self.reference(relating),
                            self.reference(related),
                            self.angular_selection_opt(dimension.angle_selection)?
                        )
                    }
                }
            };
            self.add_record(dimension.entity_id, body)?;

            let mut items = Vec::new();
            if dimension.is_angular {
                if let Some(deg) = dimension.nominal_deg {
                    items.push(self.angle_measure_named(
                        deg,
                        "nominal value",
                        &dimension.nominal_qualifiers,
                    )?);
                }
                if let Some(deg) = dimension.upper_limit_deg {
                    items.push(self.angle_measure_named(
                        deg,
                        "upper limit",
                        &dimension.upper_limit_qualifiers,
                    )?);
                }
                if let Some(deg) = dimension.lower_limit_deg {
                    items.push(self.angle_measure_named(
                        deg,
                        "lower limit",
                        &dimension.lower_limit_qualifiers,
                    )?);
                }
            } else {
                if let Some(mm) = dimension.nominal_mm {
                    items.push(self.length_measure_named(
                        mm,
                        "nominal value",
                        &dimension.nominal_qualifiers,
                    )?);
                }
                if let Some(mm) = dimension.upper_limit_mm {
                    items.push(self.length_measure_named(
                        mm,
                        "upper limit",
                        &dimension.upper_limit_qualifiers,
                    )?);
                }
                if let Some(mm) = dimension.lower_limit_mm {
                    items.push(self.length_measure_named(
                        mm,
                        "lower limit",
                        &dimension.lower_limit_qualifiers,
                    )?);
                }
            }
            let item_refs: Vec<String> = items.iter().map(|id| format!("#{id}")).collect();
            let representation = self.alloc_extra(format!(
                "SHAPE_DIMENSION_REPRESENTATION('',({}),$)",
                item_refs.join(",")
            ));
            self.alloc_extra(format!(
                "DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{},#{representation})",
                dimension.entity_id
            ));

            if dimension.upper_deviation_mm.is_some()
                || dimension.upper_deviation_deg.is_some()
                || dimension.lower_deviation_mm.is_some()
                || dimension.lower_deviation_deg.is_some()
            {
                let lower = self.deviation_measure(
                    dimension.lower_deviation_mm,
                    dimension.lower_deviation_deg,
                    &dimension.lower_deviation_qualifiers,
                )?;
                let upper = self.deviation_measure(
                    dimension.upper_deviation_mm,
                    dimension.upper_deviation_deg,
                    &dimension.upper_deviation_qualifiers,
                )?;
                let value = self.alloc_extra(format!("TOLERANCE_VALUE({lower},{upper})"));
                self.alloc_extra(format!(
                    "PLUS_MINUS_TOLERANCE(#{value},#{})",
                    dimension.entity_id
                ));
            }
            if let Some(limits) = dimension.limits_and_fits {
                let limits_ref = self.remember(limits);
                self.alloc_extra(format!(
                    "PLUS_MINUS_TOLERANCE({limits_ref},#{})",
                    dimension.entity_id
                ));
            }
        }
        Ok(())
    }

    fn emit_tolerances(&mut self, model: &PmiModel) -> Result<(), WriteError> {
        for tolerance in &model.geometric_tolerances {
            let magnitude = match tolerance.value_mm {
                Some(mm) => {
                    self.length_measure_with_qualifiers(mm, &tolerance.magnitude_qualifiers)?
                }
                None => "$".into(),
            };
            let aspect_ref = match tolerance.attachments.first() {
                Some(attachment) => self.reference(Some(attachment.shape_aspect)),
                None => self.inert_aspect_ref()?,
            };
            let mut groups = vec![format!(
                "GEOMETRIC_TOLERANCE('',$,{magnitude},{aspect_ref}) {}()",
                tolerance_keyword(tolerance.kind)
            )];
            if !tolerance.datum_references.is_empty() {
                if self.options.schema == crate::write::StepSchema::Ap242 {
                    let system = self.datum_system(&tolerance.datum_references)?;
                    groups.push(format!(
                        "GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE((#{system}))"
                    ));
                } else {
                    let mut references = Vec::with_capacity(tolerance.datum_references.len());
                    for (index, reference) in tolerance.datum_references.iter().enumerate() {
                        let datum = self.reference(Some(reference.datum));
                        let entry =
                            self.alloc_extra(format!("DATUM_REFERENCE({},{datum})", index + 1));
                        references.push(format!("#{entry}"));
                    }
                    groups.push(format!(
                        "GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE(({}))",
                        references.join(",")
                    ));
                }
            }
            let mut modifiers = Vec::new();
            if let Some(requirement) = tolerance.material_requirement {
                modifiers.push(match requirement {
                    MaterialRequirement::Maximum => "MAXIMUM_MATERIAL_REQUIREMENT".to_string(),
                    MaterialRequirement::Least => "LEAST_MATERIAL_REQUIREMENT".to_string(),
                });
            }
            modifiers.extend(tolerance.other_modifiers.iter().cloned());
            if !modifiers.is_empty() {
                let tokens: Vec<String> =
                    modifiers.iter().map(|token| format!(".{token}.")).collect();
                groups.push(format!(
                    "GEOMETRIC_TOLERANCE_WITH_MODIFIERS(({}))",
                    tokens.join(",")
                ));
            }
            if let Some(mm) = tolerance.max_value_mm {
                let max =
                    self.length_measure_with_qualifiers(mm, &tolerance.max_value_qualifiers)?;
                groups.push(format!("GEOMETRIC_TOLERANCE_WITH_MAXIMUM_TOLERANCE({max})"));
            }
            if let Some(mm) = tolerance.defined_unit_size_mm {
                let unit = self.length_measure_simple(mm)?;
                groups.push(format!("GEOMETRIC_TOLERANCE_WITH_DEFINED_UNIT({unit})"));
            }
            if let Some(area_type) = &tolerance.area_unit_type {
                let second = match tolerance.second_unit_size_mm {
                    Some(mm) => self.length_measure_simple(mm)?,
                    None => "$".into(),
                };
                groups.push(format!(
                    "GEOMETRIC_TOLERANCE_WITH_DEFINED_AREA_UNIT(.{area_type}.,{second})"
                ));
            }
            if let Some(condition) = &tolerance.limit_condition {
                groups.push(format!("MODIFIED_GEOMETRIC_TOLERANCE(.{condition}.)"));
            }
            if let Some(mm) = tolerance.displacement_mm {
                let displacement = self.length_measure_simple(mm)?;
                groups.push(format!(
                    "UNEQUALLY_DISPOSED_GEOMETRIC_TOLERANCE({displacement})"
                ));
            }
            let body = format!("( {} )", groups.join(" "));
            self.add_record(tolerance.entity_id, body)?;

            if tolerance.zone_shape.is_some() || tolerance.zone_definition.is_some() {
                let form = match tolerance.zone_shape {
                    Some(ZoneShape::Diameter) => {
                        let id = self
                            .alloc_extra("TOLERANCE_ZONE_FORM('cylindrical or circular')".into());
                        format!("#{id}")
                    }
                    Some(ZoneShape::SphericalDiameter) => {
                        let id = self.alloc_extra("TOLERANCE_ZONE_FORM('spherical')".into());
                        format!("#{id}")
                    }
                    None => "$".into(),
                };
                let zone = self.alloc_extra(format!(
                    "TOLERANCE_ZONE('',$, $, .F., (#{}),{form})",
                    tolerance.entity_id
                ));
                match &tolerance.zone_definition {
                    Some(ZoneDefinition::Projected { length_mm }) => {
                        let length = match length_mm {
                            Some(mm) => self.length_measure_simple(*mm)?,
                            None => "$".into(),
                        };
                        self.alloc_extra(format!(
                            "PROJECTED_ZONE_DEFINITION(#{zone},(),$,{length})"
                        ));
                    }
                    Some(ZoneDefinition::Runout { angle_deg }) => match angle_deg {
                        Some(deg) => {
                            let measure = self.angle_measure_simple(*deg)?;
                            let orientation =
                                self.alloc_extra(format!("RUNOUT_ZONE_ORIENTATION('',{measure})"));
                            self.alloc_extra(format!(
                                "RUNOUT_ZONE_DEFINITION(#{zone},(),#{orientation})"
                            ));
                        }
                        None => {
                            self.alloc_extra(format!("RUNOUT_ZONE_DEFINITION(#{zone},(),$)"));
                        }
                    },
                    Some(ZoneDefinition::NonUniform { boundaries }) => {
                        let refs: Vec<String> = boundaries
                            .iter()
                            .map(|id| self.reference(Some(*id)))
                            .collect();
                        self.alloc_extra(format!(
                            "NON_UNIFORM_ZONE_DEFINITION(#{zone},({}))",
                            refs.join(",")
                        ));
                    }
                    Some(ZoneDefinition::ToleranceZone { boundaries }) => {
                        let refs: Vec<String> = boundaries
                            .iter()
                            .map(|id| self.reference(Some(*id)))
                            .collect();
                        self.alloc_extra(format!(
                            "TOLERANCE_ZONE_DEFINITION(#{zone},({}))",
                            refs.join(",")
                        ));
                    }
                    None => {}
                }
            }
        }
        Ok(())
    }

    fn emit_datums(&mut self, model: &PmiModel) -> Result<(), WriteError> {
        let mut target_cursor: BTreeMap<u64, usize> = BTreeMap::new();
        for datum in &model.datums {
            let identification = self.string_opt(datum.identification.as_deref());
            self.add_record(
                datum.entity_id,
                format!("DATUM('',$, $, .F.,{identification})"),
            )?;
            for target in &datum.targets {
                let number = match target.number {
                    Some(number) => format!("'{number}'"),
                    None => "$".into(),
                };
                let target_keyword = match target.keyword.as_str() {
                    "placed_datum_target_feature" => "PLACED_DATUM_TARGET_FEATURE",
                    _ => "DATUM_TARGET",
                };
                self.add_record(
                    target.feature_entity_id,
                    format!(
                        "{target_keyword}('',{}, $, .T., {number})",
                        self.string_opt(target.kind_token.as_deref())
                    ),
                )?;
                if target.length_mm.is_some() || target.width_mm.is_some() || target.axis.is_some()
                {
                    let mut items = Vec::new();
                    if let Some(mm) = target.length_mm {
                        let id = self.length_measure_named(mm, "target length", &[])?;
                        items.push(format!("#{id}"));
                    }
                    if let Some(mm) = target.width_mm {
                        let id = self.length_measure_named(mm, "target width", &[])?;
                        items.push(format!("#{id}"));
                    }
                    if let Some(frame) = target.axis {
                        let id = self.axis_placement_frame(&frame)?;
                        items.push(format!("#{id}"));
                    }
                    let property = self.alloc_extra(format!(
                        "PROPERTY_DEFINITION('',$,#{})",
                        target.feature_entity_id
                    ));
                    let representation = self.alloc_extra(format!(
                        "SHAPE_REPRESENTATION_WITH_PARAMETERS('',({}),$)",
                        items.join(",")
                    ));
                    self.alloc_extra(format!(
                        "SHAPE_DEFINITION_REPRESENTATION(#{property},#{representation})"
                    ));
                }
            }
            for attachment in &datum.attachments {
                let aspect = attachment.shape_aspect;
                let linked_direct = model.shape_aspect_relationships.iter().any(|relation| {
                    relation.relating == Some(aspect) && relation.related == Some(datum.entity_id)
                });
                if linked_direct {
                    continue;
                }
                let cursor = target_cursor.entry(datum.entity_id).or_insert(0);
                let Some(target) = datum.targets.get(*cursor) else {
                    return Err(WriteError::Invalid(
                        "datum attachment has no linking relationship or target",
                    ));
                };
                *cursor += 1;
                let aspect_ref = self.reference(Some(aspect));
                let target_ref = self.reference(Some(target.feature_entity_id));
                self.alloc_extra(format!(
                    "FEATURE_FOR_DATUM_TARGET_RELATIONSHIP('',$, {aspect_ref},{target_ref})"
                ));
            }
        }
        Ok(())
    }

    fn emit_annotation_planes(&mut self, model: &PmiModel) -> Result<(), WriteError> {
        for plane in &model.annotation_planes {
            let point = self.point_row(plane.origin)?;
            let normal = self.direction_row(plane.normal)?;
            let x_direction = self.direction_row(plane.x_direction)?;
            let placement = self.alloc_extra(format!(
                "AXIS2_PLACEMENT_3D('',#{point},#{normal},#{x_direction})"
            ));
            let item = self.alloc_extra(format!("PLANE('',#{placement})"));
            let callout = self.alloc_extra("REPRESENTATION_ITEM('')".into());
            let annotation_plane =
                self.alloc_extra(format!("ANNOTATION_PLANE('',(),#{item},(#{callout}))"));
            let definition = self.reference(Some(plane.owner_entity_id));
            let _ = annotation_plane;
            let body = if let Some(placeholder) = plane.placeholder {
                let placeholder = self.reference(Some(placeholder));
                format!(
                    "DRAUGHTING_MODEL_ITEM_ASSOCIATION_WITH_PLACEHOLDER('PMI representation to presentation link','',{definition},$,(#{callout}),{placeholder})"
                )
            } else {
                format!(
                    "DRAUGHTING_MODEL_ITEM_ASSOCIATION('PMI representation to presentation link','',{definition},$,(#{callout}))"
                )
            };
            self.add_record(plane.entity_id, body)?;
        }
        Ok(())
    }

    fn emit_attachments(&mut self, model: &PmiModel) -> Result<(), WriteError> {
        let mut shapes: BTreeMap<u64, AnchorShape> = BTreeMap::new();
        let mut gisu_pairs: BTreeSet<(u64, u64)> = BTreeSet::new();
        let mut attachments: Vec<&PmiAttachment> = Vec::new();
        for dimension in &model.dimensions {
            attachments.extend(dimension.attachments.iter());
        }
        for tolerance in &model.geometric_tolerances {
            attachments.extend(tolerance.attachments.iter());
        }
        for datum in &model.datums {
            attachments.extend(datum.attachments.iter());
        }
        for attachment in attachments {
            let identified = attachment.identified_item;
            let shape = match (attachment.edge_vertices, attachment.face_centroid) {
                (Some((a, b)), None) => AnchorShape::Edge(a, b),
                (None, Some(center)) => AnchorShape::Face(center),
                (None, None) => AnchorShape::None,
                (Some(_), Some(_)) => {
                    return Err(WriteError::Invalid(
                        "attachment cannot resolve as both edge and face",
                    ));
                }
            };
            if let Some(existing) = shapes.get(&identified) {
                if !anchors_same(existing, &shape) {
                    return Err(WriteError::Invalid(
                        "conflicting attachment anchors for one identified item",
                    ));
                }
            } else {
                shapes.insert(identified, shape);
                if !self.external.contains_key(&identified) {
                    match shape {
                        AnchorShape::Edge(a, b) => self.emit_edge_anchor(identified, a, b)?,
                        AnchorShape::Face(center) => self.emit_face_anchor(identified, center)?,
                        AnchorShape::None => {}
                    }
                }
            }
            if gisu_pairs.insert((attachment.shape_aspect, identified)) {
                let aspect = self.reference(Some(attachment.shape_aspect));
                let identified_ref = self.reference(Some(identified));
                self.alloc_extra(format!(
                    "GEOMETRIC_ITEM_SPECIFIC_USAGE('','',{aspect},$,{identified_ref})"
                ));
            }
        }
        Ok(())
    }

    fn emit_edge_anchor(
        &mut self,
        id: u64,
        start: Point3<f64>,
        end: Point3<f64>,
    ) -> Result<(), WriteError> {
        let p0 = self.point_row(start)?;
        let p1 = self.point_row(end)?;
        let vertex0 = self.alloc_extra(format!("VERTEX_POINT('',#{p0})"));
        let vertex1 = self.alloc_extra(format!("VERTEX_POINT('',#{p1})"));
        let delta = end - start;
        let direction = if delta.norm() > 1e-12 {
            delta.normalize()
        } else {
            Vector3::new(1.0, 0.0, 0.0)
        };
        let d = self.direction_row(direction)?;
        let vector = self.alloc_extra(format!("VECTOR('',#{d},1.)"));
        let line = self.alloc_extra(format!("LINE('',#{p0},#{vector})"));
        self.add_record(
            id,
            format!("EDGE_CURVE('',#{vertex0},#{vertex1},#{line},.T.)"),
        )?;
        Ok(())
    }

    fn emit_face_anchor(&mut self, id: u64, centroid: Point3<f64>) -> Result<(), WriteError> {
        let point = self.point_row(centroid)?;
        let vertex = self.alloc_extra(format!("VERTEX_POINT('',#{point})"));
        let x_direction = self.direction_row(Vector3::new(1.0, 0.0, 0.0))?;
        let z_direction = self.direction_row(Vector3::new(0.0, 0.0, 1.0))?;
        let vector = self.alloc_extra(format!("VECTOR('',#{x_direction},1.)"));
        let line = self.alloc_extra(format!("LINE('',#{point},#{vector})"));
        let edge = self.alloc_extra(format!("EDGE_CURVE('',#{vertex},#{vertex},#{line},.T.)"));
        let oriented = self.alloc_extra(format!("ORIENTED_EDGE('',*,*,#{edge},.T.)"));
        let lp = self.alloc_extra(format!("EDGE_LOOP('',(#{oriented}))"));
        let bound = self.alloc_extra(format!("FACE_OUTER_BOUND('',#{lp},.T.)"));
        let axis = self.alloc_extra(format!(
            "AXIS2_PLACEMENT_3D('',#{point},#{z_direction},#{x_direction})"
        ));
        let plane = self.alloc_extra(format!("PLANE('',#{axis})"));
        self.add_record(id, format!("ADVANCED_FACE('',(#{bound}),#{plane},.T.)"))?;
        Ok(())
    }

    fn datum_system(&mut self, references: &[PmiDatumReference]) -> Result<u64, WriteError> {
        let mut compartments = Vec::with_capacity(references.len());
        for reference in references {
            let datum = self.reference(Some(reference.datum));
            let modifiers = self.datum_modifier_list(&reference.modifiers)?;
            let compartment = self.alloc_extra(format!(
                "DATUM_REFERENCE_COMPARTMENT('',$,$,.F.,{datum},{modifiers})"
            ));
            compartments.push(format!("#{compartment}"));
        }
        let system = self.alloc_extra(format!(
            "DATUM_SYSTEM('',$,$,.F.,({}))",
            compartments.join(",")
        ));
        Ok(system)
    }

    fn datum_modifier_list(
        &mut self,
        modifiers: &[PmiDatumModifier],
    ) -> Result<String, WriteError> {
        if modifiers.is_empty() {
            return Ok("$".to_string());
        }
        let mut entries = Vec::with_capacity(modifiers.len());
        for modifier in modifiers {
            match modifier {
                PmiDatumModifier::Simple(token) => {
                    entries.push(format!(".{token}."));
                }
                PmiDatumModifier::WithValue { kind, value_mm } => {
                    let measure = self.length_measure_simple(*value_mm)?;
                    let id = self.alloc_extra(format!(
                        "DATUM_REFERENCE_MODIFIER_WITH_VALUE(.{kind}.,{measure})"
                    ));
                    entries.push(format!("#{id}"));
                }
            }
        }
        Ok(format!("({})", entries.join(",")))
    }

    fn angular_selection_opt(
        &self,
        selection: Option<AngularSelection>,
    ) -> Result<String, WriteError> {
        match selection {
            Some(AngularSelection::Equal) => Ok(".EQUAL.".into()),
            Some(AngularSelection::Large) => Ok(".LARGE.".into()),
            Some(AngularSelection::Small) => Ok(".SMALL.".into()),
            None => Ok("$".into()),
        }
    }

    fn length_measure_simple(&mut self, mm: f64) -> Result<String, WriteError> {
        let units = self.ensure_units()?;
        let raw = real(mm / self.options.mm_per_unit())?;
        let id = self.alloc_extra(format!(
            "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({raw}),#{})",
            units.length
        ));
        Ok(format!("#{id}"))
    }

    fn length_measure_with_qualifiers(
        &mut self,
        mm: f64,
        qualifiers: &[PmiQualifier],
    ) -> Result<String, WriteError> {
        if qualifiers.is_empty() {
            return self.length_measure_simple(mm);
        }
        let Some(id) = self.emit_measure(None, Some(mm), None, None, qualifiers)? else {
            return Err(WriteError::Invalid("length measure definition is missing"));
        };
        Ok(format!("#{id}"))
    }

    fn length_measure_named(
        &mut self,
        mm: f64,
        name: &str,
        qualifiers: &[PmiQualifier],
    ) -> Result<u64, WriteError> {
        self.emit_measure(None, Some(mm), None, Some(name), qualifiers)?
            .ok_or(WriteError::Invalid("length measure definition is missing"))
    }

    fn angle_measure_named(
        &mut self,
        deg: f64,
        name: &str,
        qualifiers: &[PmiQualifier],
    ) -> Result<u64, WriteError> {
        self.emit_measure(None, None, Some(deg), Some(name), qualifiers)?
            .ok_or(WriteError::Invalid("angle measure definition is missing"))
    }

    fn angle_measure_simple(&mut self, deg: f64) -> Result<String, WriteError> {
        let units = self.ensure_units()?;
        let raw = real(deg.to_radians())?;
        let id = self.alloc_extra(format!(
            "PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE({raw}),#{})",
            units.angle
        ));
        Ok(format!("#{id}"))
    }

    fn deviation_measure(
        &mut self,
        mm: Option<f64>,
        deg: Option<f64>,
        qualifiers: &[PmiQualifier],
    ) -> Result<String, WriteError> {
        match self.emit_measure(None, mm, deg, None, qualifiers)? {
            Some(id) => Ok(format!("#{id}")),
            None => Ok("$".into()),
        }
    }

    fn measure_definition(
        &mut self,
        mm: Option<f64>,
        deg: Option<f64>,
        name: Option<&str>,
        qualifiers: &[PmiQualifier],
    ) -> Result<Option<String>, WriteError> {
        match (mm, deg) {
            (None, None) => {
                if qualifiers.is_empty() {
                    return Ok(None);
                }
                let refs = self.qualifier_refs(qualifiers)?;
                if refs.is_empty() {
                    return Ok(None);
                }
                let item_name = escape_text(name.unwrap_or(""));
                Ok(Some(format!(
                    "( QUALIFIED_REPRESENTATION_ITEM(({})) REPRESENTATION_ITEM('{item_name}') )",
                    refs.join(",")
                )))
            }
            (Some(mm_value), Some(deg_value)) => {
                let factor = if mm_value == 0.0 {
                    1.0
                } else {
                    let factor = deg_value.to_radians() / mm_value;
                    if !factor.is_finite() || factor <= 0.0 {
                        return Err(WriteError::Invalid(
                            "angle deviation conversion factor is not positive",
                        ));
                    }
                    factor
                };
                let unit = self.angle_unit_for_factor(factor)?;
                let raw = real(mm_value)?;
                Ok(Some(self.measure_text(
                    "PLANE_ANGLE_MEASURE_WITH_UNIT",
                    &format!("PLANE_ANGLE_MEASURE({raw})"),
                    unit,
                    name,
                    qualifiers,
                )?))
            }
            (Some(mm_value), None) => {
                let units = self.ensure_units()?;
                let raw = real(mm_value / self.options.mm_per_unit())?;
                Ok(Some(self.measure_text(
                    "LENGTH_MEASURE_WITH_UNIT",
                    &format!("LENGTH_MEASURE({raw})"),
                    units.length,
                    name,
                    qualifiers,
                )?))
            }
            (None, Some(deg_value)) => {
                let units = self.ensure_units()?;
                let raw = real(deg_value.to_radians())?;
                Ok(Some(self.measure_text(
                    "PLANE_ANGLE_MEASURE_WITH_UNIT",
                    &format!("PLANE_ANGLE_MEASURE({raw})"),
                    units.angle,
                    name,
                    qualifiers,
                )?))
            }
        }
    }

    fn measure_text(
        &mut self,
        keyword: &str,
        value: &str,
        unit: u64,
        name: Option<&str>,
        qualifiers: &[PmiQualifier],
    ) -> Result<String, WriteError> {
        if name.is_none() && qualifiers.is_empty() {
            return Ok(format!("{keyword}({value},#{unit})"));
        }
        let qualifier_group = if qualifiers.is_empty() {
            String::new()
        } else {
            let refs = self.qualifier_refs(qualifiers)?;
            format!(" QUALIFIED_REPRESENTATION_ITEM(({}))", refs.join(","))
        };
        let item_name = escape_text(name.unwrap_or(""));
        Ok(format!(
            "( {keyword}() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT({value},#{unit}){qualifier_group} REPRESENTATION_ITEM('{item_name}') )"
        ))
    }

    fn emit_measure(
        &mut self,
        fixed_id: Option<u64>,
        mm: Option<f64>,
        deg: Option<f64>,
        name: Option<&str>,
        qualifiers: &[PmiQualifier],
    ) -> Result<Option<u64>, WriteError> {
        if let Some(id) = fixed_id {
            if self.rows.contains_key(&id) || self.external.contains_key(&id) {
                self.remember(id);
                return Ok(Some(id));
            }
        }
        let Some(body) = self.measure_definition(mm, deg, name, qualifiers)? else {
            return Ok(None);
        };
        let id = match fixed_id {
            Some(id) => {
                self.add_record(id, body)?;
                id
            }
            None => self.alloc_extra(body),
        };
        Ok(Some(id))
    }

    fn ensure_qualifier(&mut self, qualifier: &PmiQualifier) -> Result<String, WriteError> {
        let entry = (qualifier.kind.clone(), qualifier.text.clone());
        if let Some(previous) = self.qualifiers.get(&qualifier.entity_id) {
            if *previous != entry {
                return Err(WriteError::Invalid(
                    "conflicting qualifier records share one entity id",
                ));
            }
        } else {
            let value = if qualifier.kind == "PRECISION_QUALIFIER" {
                let precision = qualifier.precision.or_else(|| {
                    qualifier
                        .text
                        .as_deref()
                        .and_then(|text| text.trim().parse::<i64>().ok())
                });
                match precision {
                    Some(value) => value.to_string(),
                    None => match &qualifier.text {
                        Some(text) => format!("'{}'", escape_text(text)),
                        None => "$".into(),
                    },
                }
            } else {
                match &qualifier.text {
                    Some(text) => format!("'{}'", escape_text(text)),
                    None => "$".into(),
                }
            };
            let body = format!("{}({value})", qualifier.kind);
            self.add_record(qualifier.entity_id, body)?;
            self.qualifiers.insert(qualifier.entity_id, entry);
        }
        Ok(self.remember(qualifier.entity_id))
    }

    fn qualifier_refs(&mut self, qualifiers: &[PmiQualifier]) -> Result<Vec<String>, WriteError> {
        let mut refs = Vec::with_capacity(qualifiers.len());
        for qualifier in qualifiers {
            let reference = self.ensure_qualifier(qualifier)?;
            if !refs.contains(&reference) {
                refs.push(reference);
            }
        }
        Ok(refs)
    }

    fn angle_unit_for_factor(&mut self, factor: f64) -> Result<u64, WriteError> {
        if (factor - 1.0).abs() <= 1e-15 {
            return Ok(self.ensure_units()?.angle);
        }
        let key = factor.to_bits();
        if let Some(&unit) = self.angle_units.get(&key) {
            return Ok(unit);
        }
        let units = self.ensure_units()?;
        let factor_text = real(factor)?;
        let measure = self.alloc_extra(format!(
            "PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE({factor_text}),#{})",
            units.angle
        ));
        let unit = self.alloc_extra(format!(
            "( CONVERSION_BASED_UNIT('CUSTOM',#{measure}) NAMED_UNIT(*) PLANE_ANGLE_UNIT() )"
        ));
        self.angle_units.insert(key, unit);
        Ok(unit)
    }

    fn inert_aspect_ref(&mut self) -> Result<String, WriteError> {
        if let Some(id) = self.inert_aspect {
            return Ok(format!("#{id}"));
        }
        let id = self.alloc_extra("REPRESENTATION_ITEM('')".into());
        self.inert_aspect = Some(id);
        Ok(format!("#{id}"))
    }

    fn point_row(&mut self, point: Point3<f64>) -> Result<u64, WriteError> {
        let scale = self.options.mm_per_unit();
        let x = real(point.x / scale)?;
        let y = real(point.y / scale)?;
        let z = real(point.z / scale)?;
        Ok(self.alloc_extra(format!("CARTESIAN_POINT('',({x},{y},{z}))")))
    }

    fn direction_row(&mut self, vector: Vector3<f64>) -> Result<u64, WriteError> {
        let x = real(vector.x)?;
        let y = real(vector.y)?;
        let z = real(vector.z)?;
        Ok(self.alloc_extra(format!("DIRECTION('',({x},{y},{z}))")))
    }

    fn axis_placement_frame(&mut self, frame: &PmiFrame) -> Result<u64, WriteError> {
        let point = self.point_row(frame.origin)?;
        let z = self.direction_row(frame.normal)?;
        let x = self.direction_row(frame.x_direction)?;
        Ok(self.alloc_extra(format!("AXIS2_PLACEMENT_3D('',#{point},#{z},#{x})")))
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

    fn remember(&mut self, id: u64) -> String {
        self.roles.insert(id);
        format!("#{id}")
    }

    fn reference(&mut self, id: Option<u64>) -> String {
        match id {
            Some(id) => self.remember(id),
            None => "$".into(),
        }
    }

    fn reference_list(&mut self, ids: &[u64]) -> String {
        let refs: Vec<String> = ids.iter().map(|&id| self.remember(id)).collect();
        refs.join(",")
    }

    fn reference_set(&mut self, ids: &[u64]) -> String {
        let refs = self.reference_list(ids);
        format!("SET_REPRESENTATION_ITEM(({refs}))")
    }

    fn add_record(&mut self, id: u64, body: String) -> Result<(), WriteError> {
        if id == 0 {
            return Err(WriteError::Invalid("PMI entity id must be nonzero"));
        }
        if self.rows.contains_key(&id) {
            return Err(WriteError::Invalid("duplicate PMI entity id"));
        }
        self.rows.insert(id, body);
        Ok(())
    }

    fn alloc_extra(&mut self, body: String) -> u64 {
        let id = self.next_extra;
        self.next_extra += 1;
        self.rows.insert(id, body);
        id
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
        if let Some(id) = self.context {
            return Ok(id);
        }
        let body = self.context_body()?;
        let id = self.alloc_extra(body);
        self.context = Some(id);
        Ok(id)
    }

    fn finish_rows(mut self) -> Result<BTreeMap<u64, String>, WriteError> {
        let mut max_id = self.rows.keys().next_back().copied().unwrap_or(0);
        for &id in self.roles.iter().chain(self.external.keys()) {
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
        let roles: Vec<u64> = self.roles.iter().copied().collect();
        for id in roles {
            if self.rows.contains_key(&id) {
                continue;
            }
            if let Some(text) = self.external.get(&id) {
                self.rows
                    .insert(id, text.trim().trim_end_matches(';').to_string());
                continue;
            }
            self.rows.insert(id, "REPRESENTATION_ITEM('')".into());
        }
        self.ensure_context()?;
        Ok(self.rows)
    }
}

fn anchors_same(left: &AnchorShape, right: &AnchorShape) -> bool {
    match (left, right) {
        (AnchorShape::Edge(a0, a1), AnchorShape::Edge(b0, b1)) => {
            (*a0 - *b0).norm() <= 1e-9 && (*a1 - *b1).norm() <= 1e-9
        }
        (AnchorShape::Face(a), AnchorShape::Face(b)) => (*a - *b).norm() <= 1e-9,
        (AnchorShape::None, AnchorShape::None) => true,
        _ => false,
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    fn assert_models_close(original: &PmiModel, converted: &PmiModel) {
        assert_eq!(original.shape_aspects, converted.shape_aspects);
        assert_eq!(
            original.shape_aspect_relationships,
            converted.shape_aspect_relationships
        );
        assert_eq!(original.limits_and_fits, converted.limits_and_fits);
        assert_eq!(original.value_ranges, converted.value_ranges);
        assert_eq!(
            original.measure_qualifications.len(),
            converted.measure_qualifications.len()
        );
        for (a, b) in original
            .measure_qualifications
            .iter()
            .zip(&converted.measure_qualifications)
        {
            assert_eq!(a.entity_id, b.entity_id);
            assert_eq!(a.name, b.name);
            assert_eq!(a.description, b.description);
            assert_eq!(a.qualified_measure, b.qualified_measure);
            assert_eq!(a.qualifiers, b.qualifiers);
            assert_eq!(a.qualified_item_qualifiers, b.qualified_item_qualifiers);
            assert_close(a.qualified_value_mm, b.qualified_value_mm);
            assert_close(a.qualified_value_deg, b.qualified_value_deg);
        }
        assert_eq!(
            original.geometric_tolerance_relationships,
            converted.geometric_tolerance_relationships
        );
        assert_eq!(original.item_usages, converted.item_usages);
        assert_eq!(original.characterized_items, converted.characterized_items);
        assert_eq!(original.dimensions.len(), converted.dimensions.len());
        for (a, b) in original.dimensions.iter().zip(&converted.dimensions) {
            assert_eq!(a.entity_id, b.entity_id);
            assert_eq!(a.name, b.name);
            assert_eq!(a.is_location, b.is_location);
            assert_eq!(a.keyword, b.keyword);
            assert_eq!(a.shape_aspect_name, b.shape_aspect_name);
            assert_eq!(a.shape_aspect_description, b.shape_aspect_description);
            assert_eq!(a.shape_aspect_of_shape, b.shape_aspect_of_shape);
            assert_eq!(
                a.shape_aspect_product_definitional,
                b.shape_aspect_product_definitional
            );
            assert_eq!(a.shape_aspect_applies_to, b.shape_aspect_applies_to);
            assert_eq!(a.relating_aspect, b.relating_aspect);
            assert_eq!(a.related_aspect, b.related_aspect);
            assert_eq!(a.is_angular, b.is_angular);
            assert_eq!(a.angle_selection, b.angle_selection);
            assert_eq!(a.path, b.path);
            assert_close(a.nominal_mm, b.nominal_mm);
            assert_close(a.upper_deviation_mm, b.upper_deviation_mm);
            assert_close(a.lower_deviation_mm, b.lower_deviation_mm);
            assert_close(a.upper_limit_mm, b.upper_limit_mm);
            assert_close(a.lower_limit_mm, b.lower_limit_mm);
            assert_close(a.nominal_deg, b.nominal_deg);
            assert_close(a.upper_deviation_deg, b.upper_deviation_deg);
            assert_close(a.lower_deviation_deg, b.lower_deviation_deg);
            assert_close(a.upper_limit_deg, b.upper_limit_deg);
            assert_close(a.lower_limit_deg, b.lower_limit_deg);
            assert_eq!(a.limits_and_fits, b.limits_and_fits);
            assert_eq!(a.nominal_qualifiers, b.nominal_qualifiers);
            assert_eq!(a.upper_limit_qualifiers, b.upper_limit_qualifiers);
            assert_eq!(a.lower_limit_qualifiers, b.lower_limit_qualifiers);
            assert_eq!(a.upper_deviation_qualifiers, b.upper_deviation_qualifiers);
            assert_eq!(a.lower_deviation_qualifiers, b.lower_deviation_qualifiers);
            assert_attachments_close(&a.attachments, &b.attachments);
        }
        assert_eq!(
            original.geometric_tolerances.len(),
            converted.geometric_tolerances.len()
        );
        for (a, b) in original
            .geometric_tolerances
            .iter()
            .zip(&converted.geometric_tolerances)
        {
            assert_eq!(a.entity_id, b.entity_id);
            assert_eq!(a.kind, b.kind);
            assert_close(a.value_mm, b.value_mm);
            assert_eq!(a.material_requirement, b.material_requirement);
            assert_eq!(a.other_modifiers, b.other_modifiers);
            assert_close(a.max_value_mm, b.max_value_mm);
            assert_close(a.defined_unit_size_mm, b.defined_unit_size_mm);
            assert_eq!(a.area_unit_type, b.area_unit_type);
            assert_close(a.second_unit_size_mm, b.second_unit_size_mm);
            assert_eq!(a.limit_condition, b.limit_condition);
            assert_close(a.displacement_mm, b.displacement_mm);
            assert_eq!(a.magnitude_qualifiers, b.magnitude_qualifiers);
            assert_eq!(a.max_value_qualifiers, b.max_value_qualifiers);
            assert_eq!(a.zone_shape, b.zone_shape);
            match (&a.zone_definition, &b.zone_definition) {
                (None, None) => {}
                (
                    Some(ZoneDefinition::Projected { length_mm: a_len }),
                    Some(ZoneDefinition::Projected { length_mm: b_len }),
                ) => assert_close(*a_len, *b_len),
                (
                    Some(ZoneDefinition::Runout { angle_deg: a_deg }),
                    Some(ZoneDefinition::Runout { angle_deg: b_deg }),
                ) => assert_close(*a_deg, *b_deg),
                (
                    Some(ZoneDefinition::NonUniform {
                        boundaries: a_boundaries,
                    }),
                    Some(ZoneDefinition::NonUniform {
                        boundaries: b_boundaries,
                    }),
                ) => assert_eq!(a_boundaries, b_boundaries),
                (
                    Some(ZoneDefinition::ToleranceZone {
                        boundaries: a_boundaries,
                    }),
                    Some(ZoneDefinition::ToleranceZone {
                        boundaries: b_boundaries,
                    }),
                ) => assert_eq!(a_boundaries, b_boundaries),
                (left, right) => panic!("zone mismatch: {left:?} vs {right:?}"),
            }
            assert_eq!(a.datum_references, b.datum_references);
            assert_attachments_close(&a.attachments, &b.attachments);
        }
        assert_eq!(original.datums.len(), converted.datums.len());
        for (a, b) in original.datums.iter().zip(&converted.datums) {
            assert_eq!(a.entity_id, b.entity_id);
            assert_eq!(a.identification, b.identification);
            assert_attachments_close(&a.attachments, &b.attachments);
            assert_eq!(a.targets.len(), b.targets.len());
            for (ta, tb) in a.targets.iter().zip(&b.targets) {
                assert_eq!(ta.feature_entity_id, tb.feature_entity_id);
                assert_eq!(ta.keyword, tb.keyword);
                assert_eq!(ta.kind_token, tb.kind_token);
                assert_eq!(ta.number, tb.number);
                assert_close(ta.length_mm, tb.length_mm);
                assert_close(ta.width_mm, tb.width_mm);
                match (&ta.axis, &tb.axis) {
                    (None, None) => {}
                    (Some(fa), Some(fb)) => assert_frames_close(fa, fb),
                    (left, right) => panic!("axis mismatch: {left:?} vs {right:?}"),
                }
            }
        }
        assert_eq!(
            original.annotation_planes.len(),
            converted.annotation_planes.len()
        );
        for (a, b) in original
            .annotation_planes
            .iter()
            .zip(&converted.annotation_planes)
        {
            assert_eq!(a.owner_entity_id, b.owner_entity_id);
            assert_eq!(a.placeholder, b.placeholder);
            assert_points_close(a.origin, b.origin);
            assert_vectors_close(a.normal, b.normal);
            assert_vectors_close(a.x_direction, b.x_direction);
        }
    }

    fn assert_close(left: Option<f64>, right: Option<f64>) {
        match (left, right) {
            (None, None) => {}
            (Some(a), Some(b)) => {
                assert!(
                    (a - b).abs() <= 1e-7 * a.abs().max(b.abs()).max(1.0),
                    "{a} vs {b}"
                )
            }
            (left, right) => panic!("value mismatch: {left:?} vs {right:?}"),
        }
    }

    fn assert_points_close(a: Point3<f64>, b: Point3<f64>) {
        assert!((a - b).norm() <= 1e-7, "{a:?} vs {b:?}");
    }

    fn assert_vectors_close(a: Vector3<f64>, b: Vector3<f64>) {
        assert!((a - b).norm() <= 1e-7, "{a:?} vs {b:?}");
    }

    fn assert_frames_close(a: &PmiFrame, b: &PmiFrame) {
        assert_points_close(a.origin, b.origin);
        assert_vectors_close(a.normal, b.normal);
        assert_vectors_close(a.x_direction, b.x_direction);
    }

    fn assert_attachments_close(a: &[PmiAttachment], b: &[PmiAttachment]) {
        assert_eq!(a.len(), b.len());
        for (left, right) in a.iter().zip(b) {
            assert_eq!(left.shape_aspect, right.shape_aspect);
            assert_eq!(left.identified_item, right.identified_item);
            match (left.edge_vertices, right.edge_vertices) {
                (None, None) => {}
                (Some((a0, a1)), Some((b0, b1))) => {
                    assert_points_close(a0, b0);
                    assert_points_close(a1, b1);
                }
                (left, right) => panic!("edge anchor mismatch: {left:?} vs {right:?}"),
            }
            match (left.face_centroid, right.face_centroid) {
                (None, None) => {}
                (Some(a), Some(b)) => assert_points_close(a, b),
                (left, right) => panic!("face anchor mismatch: {left:?} vs {right:?}"),
            }
        }
    }

    fn roundtrip(text: &str, options: &StepWriteOptions) -> (PmiModel, PmiModel, String) {
        let file = parse_text(text);
        let written = write_pmi_step(file.pmi(), options).unwrap();
        let back = parse_text(&written);
        (file.pmi().clone(), back.pmi().clone(), written)
    }

    const DIMENSION_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#4=CARTESIAN_POINT('',(0.,0.,0.));\n\
#5=CARTESIAN_POINT('',(0.,0.,10.));\n\
#6=DIRECTION('',(0.,0.,1.));\n\
#7=VECTOR('',#6,1.);\n\
#8=LINE('',#4,#7);\n\
#9=VERTEX_POINT('',#4);\n\
#10=VERTEX_POINT('',#5);\n\
#11=EDGE_CURVE('',#9,#10,#8,.T.);\n\
#12=SHAPE_ASPECT('','',#4,.T.);\n\
#13=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#12,#4,#11);\n\
#14=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(50.),#1) REPRESENTATION_ITEM('nominal value') );\n\
#15=SHAPE_DIMENSION_REPRESENTATION('',(#14),#3);\n\
#16=DIMENSIONAL_SIZE(#12,'curve length');\n\
#17=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#16,#15);\n\
#18=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#1);\n\
#19=TOLERANCE_VALUE(#18,#18);\n\
#20=PLUS_MINUS_TOLERANCE(#19,#16);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn pmi_dimension_attachment_round_trips() {
        let (original, converted, _) = roundtrip(DIMENSION_FIXTURE, &StepWriteOptions::default());
        assert_models_close(&original, &converted);
    }

    #[test]
    fn pmi_writer_uses_supplied_external_entities() {
        let file = parse_text(DIMENSION_FIXTURE);
        let mut model = file.pmi().clone();
        model
            .characterized_items
            .push(crate::pmi::PmiCharacterizedItem {
                entity_id: 900,
                name: Some("ci".into()),
                description: None,
                item: Some(1),
                representation: Some(77),
            });
        let mut external = BTreeMap::new();
        external.insert(77, "SHAPE_REPRESENTATION('custom',(),$)".to_string());
        let text =
            write_pmi_step_with_external(&model, &StepWriteOptions::default(), &external).unwrap();
        assert!(text.contains("#77=SHAPE_REPRESENTATION('custom',(),$);"));
        let back = parse_text(&text);
        assert_models_close(&model, back.pmi());
    }

    #[test]
    fn pmi_writer_preserves_external_anchor_geometry_and_unreferenced_rows() {
        let file = parse_text(DIMENSION_FIXTURE);
        let model = file.pmi.clone();
        let raw = crate::document::raw_entity_bodies(&file).unwrap();
        let mut external: BTreeMap<u64, String> = raw
            .into_iter()
            .filter(|(id, _)| (4..=11).contains(id))
            .collect();
        external.insert(11, "EDGE_CURVE('original',#9,#10,#8,.T.)".to_string());
        external.insert(99, "FUTURE_RECORD('kept')".to_string());
        let text =
            write_pmi_step_with_external(&model, &StepWriteOptions::default(), &external).unwrap();
        assert!(
            text.contains("#11=EDGE_CURVE('original',#9,#10,#8,.T.);"),
            "{text}"
        );
        assert!(text.contains("#99=FUTURE_RECORD('kept');"), "{text}");
        let back = parse_text(&text);
        assert_models_close(&model, back.pmi());
    }

    #[test]
    fn pmi_writer_keeps_values_in_inches() {
        let options = StepWriteOptions {
            length_unit: crate::write::StepLengthUnit::Inch,
            ..StepWriteOptions::default()
        };
        let (original, converted, written) = roundtrip(DIMENSION_FIXTURE, &options);
        assert!(written.contains("CONVERSION_BASED_UNIT('INCH'"));
        assert_models_close(&original, &converted);
    }

    const ZONE_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#20=CARTESIAN_POINT('',(0.,0.,0.));\n\
#21=SHAPE_ASPECT('','',#20,.T.);\n\
#30=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.2),#1);\n\
#31=CARTESIAN_POINT('',(0.,0.,0.));\n\
#32=DATUM('',$,#31,.F.,'A');\n\
#33=DATUM('',$,#31,.F.,'B');\n\
#34=DATUM_REFERENCE_COMPARTMENT('',$,#31,.F.,#32,$);\n\
#35=DATUM_REFERENCE_COMPARTMENT('',$,#31,.F.,#33,$);\n\
#36=DATUM_SYSTEM('',$,#31,.F.,(#34,#35));\n\
#41=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.4),#1);\n\
#40=( GEOMETRIC_TOLERANCE('t','',#30,#21) GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE((#36)) GEOMETRIC_TOLERANCE_WITH_MODIFIERS((.MAXIMUM_MATERIAL_REQUIREMENT.,.FREE_STATE.)) GEOMETRIC_TOLERANCE_WITH_MAXIMUM_TOLERANCE(#41) FLATNESS_TOLERANCE() );\n\
#43=TOLERANCE_ZONE_FORM('spherical');\n\
#42=TOLERANCE_ZONE('',$,#31,.F.,(#40),#43);\n\
#46=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(5.),#1);\n\
#44=PROJECTED_ZONE_DEFINITION(#42,(),$ ,#46);\n\
#50=( GEOMETRIC_TOLERANCE('r','',#30,#21) CIRCULAR_RUNOUT_TOLERANCE() );\n\
#51=TOLERANCE_ZONE('',$,#31,.F.,(#50),$);\n\
#47=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.5235987755982988),#2);\n\
#53=RUNOUT_ZONE_ORIENTATION('',#47);\n\
#54=RUNOUT_ZONE_DEFINITION(#51,(),#53);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn pmi_zone_definitions_and_modifiers_round_trip() {
        let (original, converted, written) = roundtrip(ZONE_FIXTURE, &StepWriteOptions::default());
        assert!(written.contains("DATUM_REFERENCE(1,#"), "{written}");
        assert!(written.contains("DATUM_REFERENCE(2,#"), "{written}");
        assert!(
            written.contains("GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE((#"),
            "{written}"
        );
        assert!(!written.contains("DATUM_SYSTEM("), "{written}");
        assert_models_close(&original, &converted);
    }

    #[test]
    fn pmi_datum_references_follow_the_schema_branch() {
        let ap242 = StepWriteOptions {
            schema: crate::write::StepSchema::Ap242,
            ..StepWriteOptions::default()
        };
        let (original, converted, written) = roundtrip(ZONE_FIXTURE, &ap242);
        assert!(
            written.contains("DATUM_REFERENCE_COMPARTMENT(")
                && written.contains("DATUM_SYSTEM(")
                && written.contains("GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE((#"),
            "{written}"
        );
        assert!(!written.contains("DATUM_REFERENCE(1,#"), "{written}");
        assert_models_close(&original, &converted);
    }

    #[test]
    fn pmi_non_uniform_and_generic_zone_definitions_round_trip() {
        let fixture = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#20=CARTESIAN_POINT('',(0.,0.,0.));\n\
#21=SHAPE_ASPECT('','',#20,.T.);\n\
#30=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.2),#1);\n\
#40=( GEOMETRIC_TOLERANCE('t','',#30,#21) FLATNESS_TOLERANCE() );\n\
#42=TOLERANCE_ZONE('',$,#21,.F.,(#40),$);\n\
#43=NON_UNIFORM_ZONE_DEFINITION(#42,(#21));\n\
#50=( GEOMETRIC_TOLERANCE('t2','',#30,#21) FLATNESS_TOLERANCE() );\n\
#52=TOLERANCE_ZONE('',$,#21,.F.,(#50),$);\n\
#53=TOLERANCE_ZONE_DEFINITION(#52,(#21));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let parsed = parse_text(fixture);
        let pmi = parsed.pmi();
        assert_eq!(pmi.geometric_tolerances.len(), 2);
        assert_eq!(
            pmi.geometric_tolerances[0].zone_definition,
            Some(ZoneDefinition::NonUniform {
                boundaries: vec![21],
            })
        );
        assert_eq!(
            pmi.geometric_tolerances[1].zone_definition,
            Some(ZoneDefinition::ToleranceZone {
                boundaries: vec![21],
            })
        );
        let (original, converted, written) = roundtrip(fixture, &StepWriteOptions::default());
        assert!(
            written.contains("NON_UNIFORM_ZONE_DEFINITION(")
                && written.contains("TOLERANCE_ZONE_DEFINITION("),
            "{written}"
        );
        assert_models_close(&original, &converted);
    }

    #[test]
    fn pmi_datum_reference_modifiers_round_trip() {
        let fixture = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#20=SHAPE_ASPECT('','',$,.T.);\n\
#21=SHAPE_ASPECT('','',$,.T.);\n\
#30=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.2),#1);\n\
#31=DATUM('',$,#20,.F.,'A');\n\
#32=DATUM_REFERENCE_COMPARTMENT('',$,#20,.F.,#31,(.FREE_STATE.,#33));\n\
#33=DATUM_REFERENCE_MODIFIER_WITH_VALUE(.DISTANCE.,#30);\n\
#34=DATUM_SYSTEM('',$,#20,.F.,(#32));\n\
#40=( GEOMETRIC_TOLERANCE('t','',#30,#21) GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE((#34)) FLATNESS_TOLERANCE() );\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let parsed = parse_text(fixture);
        let tolerance = &parsed.pmi().geometric_tolerances[0];
        assert_eq!(tolerance.datum_references.len(), 1);
        assert_eq!(
            tolerance.datum_references[0].modifiers,
            vec![
                PmiDatumModifier::Simple("FREE_STATE".into()),
                PmiDatumModifier::WithValue {
                    kind: "DISTANCE".into(),
                    value_mm: 0.2,
                },
            ]
        );
        let ap242 = StepWriteOptions {
            schema: crate::write::StepSchema::Ap242,
            ..StepWriteOptions::default()
        };
        let (original, converted, written) = roundtrip(fixture, &ap242);
        assert!(written.contains(".FREE_STATE."), "{written}");
        assert!(
            written.contains("DATUM_REFERENCE_MODIFIER_WITH_VALUE(.DISTANCE.,#"),
            "{written}"
        );
        assert_models_close(&original, &converted);
        let (_, ap214_back, ap214_written) = roundtrip(fixture, &StepWriteOptions::default());
        assert!(
            !ap214_written.contains("DATUM_REFERENCE_MODIFIER_WITH_VALUE"),
            "{ap214_written}"
        );
        assert!(
            ap214_back.geometric_tolerances[0].datum_references[0]
                .modifiers
                .is_empty()
        );
    }

    #[test]
    fn pmi_with_path_dimensions_round_trip() {
        let fixture = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#4=CARTESIAN_POINT('',(0.,0.,0.));\n\
#5=CARTESIAN_POINT('',(0.,0.,10.));\n\
#6=DIRECTION('',(0.,0.,1.));\n\
#7=VECTOR('',#6,1.);\n\
#8=LINE('',#4,#7);\n\
#9=VERTEX_POINT('',#4);\n\
#10=VERTEX_POINT('',#5);\n\
#11=EDGE_CURVE('',#9,#10,#8,.T.);\n\
#12=SHAPE_ASPECT('','',#4,.T.);\n\
#13=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#12,#4,#11);\n\
#14=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(50.),#1) REPRESENTATION_ITEM('nominal value') );\n\
#15=SHAPE_DIMENSION_REPRESENTATION('',(#14),#3);\n\
#16=DIMENSIONAL_SIZE_WITH_PATH(#12,'path size',#21);\n\
#17=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#16,#15);\n\
#18=DIMENSIONAL_LOCATION_WITH_PATH('path location',$,#12,#22,#21);\n\
#19=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#18,#15);\n\
#21=SHAPE_ASPECT('path','',#4,.T.);\n\
#22=SHAPE_ASPECT('','',#4,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let ap242 = StepWriteOptions {
            schema: crate::write::StepSchema::Ap242,
            ..StepWriteOptions::default()
        };
        let (original, converted, written) = roundtrip(fixture, &ap242);
        assert!(written.contains("DIMENSIONAL_SIZE_WITH_PATH("), "{written}");
        assert!(
            written.contains("DIMENSIONAL_LOCATION_WITH_PATH("),
            "{written}"
        );
        assert_eq!(original.dimensions.len(), 2);
        assert!(
            original
                .dimensions
                .iter()
                .any(|dimension| dimension.path == Some(21))
        );
        assert_models_close(&original, &converted);
        // The non-AP242 path writes the plain dimension classes and drops
        // the path attribute, matching the reference writer.
        let (_, ap214_back, ap214_written) = roundtrip(fixture, &StepWriteOptions::default());
        assert!(!ap214_written.contains("_WITH_PATH("), "{ap214_written}");
        assert!(
            ap214_back
                .dimensions
                .iter()
                .all(|dimension| dimension.path.is_none())
        );
    }

    const TARGET_ATTACHMENT_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=CARTESIAN_POINT('',(0.,0.,0.));\n\
#3=CARTESIAN_POINT('',(1.,0.,0.));\n\
#4=DIRECTION('',(1.,0.,0.));\n\
#5=VECTOR('',#4,1.);\n\
#6=LINE('',#2,#5);\n\
#7=VERTEX_POINT('',#2);\n\
#8=VERTEX_POINT('',#3);\n\
#9=EDGE_CURVE('',#7,#8,#6,.T.);\n\
#10=SHAPE_ASPECT('','',#2,.T.);\n\
#11=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#10,#2,#9);\n\
#12=DATUM('',$,#2,.F.,'K');\n\
#13=DATUM_TARGET('', 'area', #2,.T.,'1');\n\
#14=SHAPE_ASPECT_RELATIONSHIP('',$,#13,#12);\n\
#15=SHAPE_ASPECT('targetfeat','',#2,.T.);\n\
#16=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#15,#2,#9);\n\
#17=FEATURE_FOR_DATUM_TARGET_RELATIONSHIP('',$,#15,#13);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn pmi_datum_target_attachment_round_trips() {
        let file = parse_text(TARGET_ATTACHMENT_FIXTURE);
        assert_eq!(file.pmi().datums.len(), 1);
        assert_eq!(file.pmi().datums[0].targets.len(), 1);
        assert_eq!(file.pmi().datums[0].attachments.len(), 1);
        let (original, converted, _) =
            roundtrip(TARGET_ATTACHMENT_FIXTURE, &StepWriteOptions::default());
        assert_models_close(&original, &converted);
    }

    const SHARED_QUALIFIER_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.),#1);\n\
#3=VALUE_FORMAT_TYPE_QUALIFIER('NR2');\n\
#4=MEASURE_QUALIFICATION('a','',#2,(#3));\n\
#5=MEASURE_QUALIFICATION('b','',#2,(#3));\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn shared_measure_qualifier_entity_is_written_once() {
        let file = parse_text(SHARED_QUALIFIER_FIXTURE);
        let written = write_pmi_step(file.pmi(), &StepWriteOptions::default()).unwrap();
        assert_eq!(written.matches("VALUE_FORMAT_TYPE_QUALIFIER").count(), 1);
        let back = parse_text(&written);
        assert_models_close(file.pmi(), back.pmi());
    }

    #[test]
    fn empty_pmi_model_is_rejected() {
        let empty = PmiModel::default();
        assert!(matches!(
            write_pmi_step(&empty, &StepWriteOptions::default()),
            Err(WriteError::Invalid(_))
        ));
    }

    const COMPLEX_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=CARTESIAN_POINT('',(0.,0.,0.));\n\
#3=CARTESIAN_POINT('',(0.,0.,10.));\n\
#4=DIRECTION('',(0.,0.,1.));\n\
#5=VECTOR('',#4,1.);\n\
#6=LINE('',#2,#5);\n\
#7=VERTEX_POINT('',#2);\n\
#8=VERTEX_POINT('',#3);\n\
#9=EDGE_CURVE('',#7,#8,#6,.T.);\n\
#10=SHAPE_ASPECT('','',#2,.T.);\n\
#11=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#10,#2,#9);\n\
#12=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.1),#1);\n\
#13=DATUM('',$,#2,.F.,'A');\n\
#14=DATUM_REFERENCE_COMPARTMENT('',$,#2,.F.,#13,$);\n\
#15=DATUM_SYSTEM('',$,#2,.F.,(#14));\n\
#16=( GEOMETRIC_TOLERANCE('pos','',#12,#10) GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE((#15)) GEOMETRIC_TOLERANCE_WITH_MODIFIERS((.MAXIMUM_MATERIAL_REQUIREMENT.)) POSITION_TOLERANCE() );\n\
#17=TOLERANCE_ZONE_FORM('cylindrical or circular');\n\
#18=TOLERANCE_ZONE('',$,#2,.F.,(#16),#17);\n\
#19=DATUM_FEATURE('datum feature',$,#2,.T.);\n\
#20=SHAPE_ASPECT_RELATIONSHIP('',$,#19,#13);\n\
#21=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#19,#2,#9);\n\
#22=DRAUGHTING_CALLOUT('callout',());\n\
#23=CARTESIAN_POINT('',(1.,2.,3.));\n\
#24=DIRECTION('',(0.,0.,1.));\n\
#25=DIRECTION('',(1.,0.,0.));\n\
#26=AXIS2_PLACEMENT_3D('',#23,#24,#25);\n\
#27=PLANE('',#26);\n\
#28=ANNOTATION_PLANE('',(),#27,(#22));\n\
#29=DRAUGHTING_MODEL_ITEM_ASSOCIATION('PMI representation to presentation link','',#19,#30,#22);\n\
#30=SHAPE_REPRESENTATION('',(),$);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn pmi_complex_tolerance_datum_and_plane_round_trip() {
        let (original, converted, _) = roundtrip(COMPLEX_FIXTURE, &StepWriteOptions::default());
        assert_models_close(&original, &converted);
    }

    const DATUM_TARGET_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=CARTESIAN_POINT('',(0.,0.,0.));\n\
#3=DIRECTION('',(0.,0.,1.));\n\
#4=DIRECTION('',(1.,0.,0.));\n\
#5=AXIS2_PLACEMENT_3D('',#2,#3,#4);\n\
#6=MEASURE_REPRESENTATION_ITEM('target length',LENGTH_MEASURE(12.),#1);\n\
#7=MEASURE_REPRESENTATION_ITEM('target width',LENGTH_MEASURE(4.),#1);\n\
#8=SHAPE_REPRESENTATION_WITH_PARAMETERS('',(#6,#7,#5),#9);\n\
#9=( GEOMETRIC_REPRESENTATION_CONTEXT(3) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=PROPERTY_DEFINITION('',$,#11);\n\
#11=DATUM_TARGET('K','area',#2,.T.,'1');\n\
#12=DATUM('',$,#2,.F.,'K');\n\
#13=SHAPE_ASPECT_RELATIONSHIP('',$,#11,#12);\n\
#14=SHAPE_DEFINITION_REPRESENTATION(#10,#8);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn pmi_datum_target_parameters_round_trip() {
        let (original, converted, _) =
            roundtrip(DATUM_TARGET_FIXTURE, &StepWriteOptions::default());
        assert_models_close(&original, &converted);
    }

    const RESIDUAL_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.017453292519943295),#2);\n\
#4=( CONVERSION_BASED_UNIT('DEGREE',#3) NAMED_UNIT(*) PLANE_ANGLE_UNIT() );\n\
#10=SHAPE_ASPECT('','',#4,.F.);\n\
#11=ANGULAR_LOCATION('angle',$,#10,#10,.LARGE.);\n\
#12=( MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(60.0),#4) PLANE_ANGLE_MEASURE_WITH_UNIT() REPRESENTATION_ITEM('nominal value') );\n\
#13=SHAPE_DIMENSION_REPRESENTATION('',(#12),#4);\n\
#14=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#11,#13);\n\
#15=( MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(-0.5),#4) PLANE_ANGLE_MEASURE_WITH_UNIT() REPRESENTATION_ITEM('') );\n\
#16=( MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.5),#4) PLANE_ANGLE_MEASURE_WITH_UNIT() REPRESENTATION_ITEM('') );\n\
#17=TOLERANCE_VALUE(#15,#16);\n\
#18=PLUS_MINUS_TOLERANCE(#17,#11);\n\
#20=SHAPE_ASPECT('D16','',#10,.T.);\n\
#21=DIMENSIONAL_SIZE(#20,'diametral size dimension');\n\
#22=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(0.95),#1) REPRESENTATION_ITEM('lower limit') );\n\
#23=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(1.05),#1) REPRESENTATION_ITEM('upper limit') );\n\
#24=VALUE_RANGE('D16',SET_REPRESENTATION_ITEM((#22,#23)));\n\
#25=SHAPE_DIMENSION_REPRESENTATION('D16',(#24),#1);\n\
#26=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#21,#25);\n\
#27=DIMENSIONAL_SIZE(#20,'diameter');\n\
#28=LIMITS_AND_FITS('G6','hole','','');\n\
#29=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(12.0),#1) REPRESENTATION_ITEM('nominal value') );\n\
#30=SHAPE_DIMENSION_REPRESENTATION('D17',(#29),#1);\n\
#31=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#27,#30);\n\
#32=PLUS_MINUS_TOLERANCE(#28,#27);\n\
#33=VALUE_FORMAT_TYPE_QUALIFIER('NR2 0.2');\n\
#34=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.2),#1);\n\
#35=MEASURE_QUALIFICATION('q','desc',#34,(#33));\n\
#36=( GEOMETRIC_TOLERANCE('a','',#34,#10) FLATNESS_TOLERANCE() );\n\
#37=( GEOMETRIC_TOLERANCE('b','',#34,#10) FLATNESS_TOLERANCE() );\n\
#38=GEOMETRIC_TOLERANCE_RELATIONSHIP('composite','',#36,#37);\n\
#40=SHAPE_REPRESENTATION('',(),#1);\n\
#41=DRAUGHTING_CALLOUT('callout',());\n\
#42=ITEM_IDENTIFIED_REPRESENTATION_USAGE('comp','desc',#10,#40,SET_REPRESENTATION_ITEM((#33,#34)));\n\
#43=CHARACTERIZED_ITEM_WITHIN_REPRESENTATION('ci','desc',#41,#40);\n\
#44=COMPOSITE_SHAPE_ASPECT('csa','composite',#10,.T.);\n\
#45=COMPOSITE_GROUP_SHAPE_ASPECT('cgsa','group',#10,.F.);\n\
#46=ALL_AROUND_SHAPE_ASPECT('all','around',#10,.T.);\n\
#47=DATUM_FEATURE('df','feature',#10,.T.);\n\
#48=( COMPOSITE_GROUP_SHAPE_ASPECT() COMPOSITE_SHAPE_ASPECT() DATUM_FEATURE() SHAPE_ASPECT('complex','composite',#10,.T.) );\n\
#49=SHAPE_ASPECT_DERIVING_RELATIONSHIP('derived','desc',#10,#44);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn pmi_residual_records_and_angular_dimensions_round_trip() {
        let (original, converted, _) = roundtrip(RESIDUAL_FIXTURE, &StepWriteOptions::default());
        assert_models_close(&original, &converted);
    }

    const FACE_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#10=CARTESIAN_POINT('',(0.,0.,0.));\n\
#11=CARTESIAN_POINT('',(2.,0.,0.));\n\
#12=CARTESIAN_POINT('',(2.,2.,0.));\n\
#13=CARTESIAN_POINT('',(0.,2.,0.));\n\
#14=VERTEX_POINT('',#10);\n\
#15=VERTEX_POINT('',#11);\n\
#16=VERTEX_POINT('',#12);\n\
#17=VERTEX_POINT('',#13);\n\
#18=DIRECTION('',(1.,0.,0.));\n\
#19=DIRECTION('',(0.,1.,0.));\n\
#20=DIRECTION('',(-1.,0.,0.));\n\
#21=DIRECTION('',(0.,-1.,0.));\n\
#22=VECTOR('',#18,1.);\n\
#23=VECTOR('',#19,1.);\n\
#24=VECTOR('',#20,1.);\n\
#25=VECTOR('',#21,1.);\n\
#26=LINE('',#10,#22);\n\
#27=LINE('',#11,#23);\n\
#28=LINE('',#12,#24);\n\
#29=LINE('',#13,#25);\n\
#30=EDGE_CURVE('',#14,#15,#26,.T.);\n\
#31=EDGE_CURVE('',#15,#16,#27,.T.);\n\
#32=EDGE_CURVE('',#16,#17,#28,.T.);\n\
#33=EDGE_CURVE('',#17,#14,#29,.T.);\n\
#34=ORIENTED_EDGE('',*,*,#30,.T.);\n\
#35=ORIENTED_EDGE('',*,*,#31,.T.);\n\
#36=ORIENTED_EDGE('',*,*,#32,.T.);\n\
#37=ORIENTED_EDGE('',*,*,#33,.T.);\n\
#38=EDGE_LOOP('',(#34,#35,#36,#37));\n\
#39=FACE_OUTER_BOUND('',#38,.T.);\n\
#400=DIRECTION('',(0.,0.,1.));\n\
#40=AXIS2_PLACEMENT_3D('',#10,#400,#18);\n\
#41=PLANE('',#40);\n\
#42=ADVANCED_FACE('',(#39),#41,.T.);\n\
#43=SHAPE_ASPECT('','',#10,.T.);\n\
#44=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#43,#10,#42);\n\
#45=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(5.),#1) REPRESENTATION_ITEM('nominal value') );\n\
#46=SHAPE_DIMENSION_REPRESENTATION('',(#45),$);\n\
#47=DIMENSIONAL_SIZE(#43,'width');\n\
#48=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#47,#46);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn pmi_face_attachment_round_trips() {
        let (original, converted, _) = roundtrip(FACE_FIXTURE, &StepWriteOptions::default());
        assert_models_close(&original, &converted);
    }

    const QUALIFIER_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#4=CARTESIAN_POINT('',(0.,0.,0.));\n\
#5=SHAPE_ASPECT('','',#4,.T.);\n\
#6=VALUE_FORMAT_TYPE_QUALIFIER('NR2S 3.2');\n\
#7=PRECISION_QUALIFIER(4);\n\
#8=TYPE_QUALIFIER('minimum');\n\
#9=VALUE_FORMAT_TYPE_QUALIFIER('NR2..2.3');\n\
#10=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(10.),#1) QUALIFIED_REPRESENTATION_ITEM((#6)) REPRESENTATION_ITEM('nominal value') );\n\
#11=SHAPE_DIMENSION_REPRESENTATION('',(#10),#3);\n\
#12=DIMENSIONAL_SIZE(#5,'width');\n\
#13=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#12,#11);\n\
#14=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.2),#1);\n\
#15=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.1),#1);\n\
#16=TOLERANCE_VALUE(#15,#14);\n\
#17=PLUS_MINUS_TOLERANCE(#16,#12);\n\
#18=MEASURE_QUALIFICATION('dev','',#14,(#6));\n\
#19=MEASURE_QUALIFICATION('dev2','',#15,(#9));\n\
#20=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#1);\n\
#21=( GEOMETRIC_TOLERANCE('tol','',#20,#5) FLATNESS_TOLERANCE() );\n\
#22=MEASURE_QUALIFICATION('tolq','',#20,(#8));\n\
#23=MEASURE_QUALIFICATION('qri','desc',#10,(#7,#8));\n\
#24=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.5),#2);\n\
#25=MEASURE_QUALIFICATION('ang','',#24,());\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn pmi_measure_qualifier_numerics_and_qri_round_trip() {
        let (original, converted, written) =
            roundtrip(QUALIFIER_FIXTURE, &StepWriteOptions::default());
        assert!(written.contains("PRECISION_QUALIFIER(4)"));
        assert!(written.contains("QUALIFIED_REPRESENTATION_ITEM((#6))"));
        assert_models_close(&original, &converted);
    }
    const ADVANCED_TOLERANCE_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#20=CARTESIAN_POINT('',(0.,0.,0.));\n\
#21=SHAPE_ASPECT('','',#20,.T.);\n\
#30=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.2),#1);\n\
#31=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#1);\n\
#32=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.01),#1);\n\
#40=( GEOMETRIC_TOLERANCE('t','',#30,#21) GEOMETRIC_TOLERANCE_WITH_DEFINED_UNIT(#31) FLATNESS_TOLERANCE() );\n\
#41=( GEOMETRIC_TOLERANCE('a','',#30,#21) GEOMETRIC_TOLERANCE_WITH_DEFINED_UNIT(#31) GEOMETRIC_TOLERANCE_WITH_DEFINED_AREA_UNIT(.CIRCULAR.,#32) FLATNESS_TOLERANCE() );\n\
#42=( GEOMETRIC_TOLERANCE('m','',#30,#21) MODIFIED_GEOMETRIC_TOLERANCE(.MAXIMUM_MATERIAL_CONDITION.) FLATNESS_TOLERANCE() );\n\
#43=( GEOMETRIC_TOLERANCE('u','',#30,#21) UNEQUALLY_DISPOSED_GEOMETRIC_TOLERANCE(#31) FLATNESS_TOLERANCE() );\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn pmi_advanced_tolerance_subtypes_round_trip() {
        let options = StepWriteOptions {
            schema: crate::write::StepSchema::Ap242,
            ..StepWriteOptions::default()
        };
        let file = parse_text(ADVANCED_TOLERANCE_FIXTURE);
        let tolerance = &file.pmi().geometric_tolerances[0];
        assert_eq!(tolerance.defined_unit_size_mm, Some(0.05));
        assert_eq!(
            file.pmi().geometric_tolerances[1].area_unit_type.as_deref(),
            Some("CIRCULAR")
        );
        assert_eq!(
            file.pmi().geometric_tolerances[1].second_unit_size_mm,
            Some(0.01)
        );
        assert_eq!(
            file.pmi().geometric_tolerances[2]
                .limit_condition
                .as_deref(),
            Some("MAXIMUM_MATERIAL_CONDITION")
        );
        assert_eq!(
            file.pmi().geometric_tolerances[3].displacement_mm,
            Some(0.05)
        );
        let written = write_pmi_step(file.pmi(), &options).unwrap();
        assert!(
            written.contains("GEOMETRIC_TOLERANCE_WITH_DEFINED_UNIT(#"),
            "{written}"
        );
        assert!(
            written.contains("GEOMETRIC_TOLERANCE_WITH_DEFINED_AREA_UNIT(.CIRCULAR.,#"),
            "{written}"
        );
        assert!(
            written.contains("MODIFIED_GEOMETRIC_TOLERANCE(.MAXIMUM_MATERIAL_CONDITION.)"),
            "{written}"
        );
        assert!(
            written.contains("UNEQUALLY_DISPOSED_GEOMETRIC_TOLERANCE(#"),
            "{written}"
        );
        let back = parse_text(&written);
        assert_models_close(file.pmi(), back.pmi());
    }
    #[test]
    fn pmi_shape_aspect_subtypes_and_placed_target_round_trip() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#20=CARTESIAN_POINT('',(0.,0.,0.));\n\
#21=SHAPE_ASPECT('base','',#20,.T.);\n\
#22=DERIVED_SHAPE_ASPECT('derived','',#20,.T.);\n\
#23=APEX('apex','',#20,.T.);\n\
#24=BETWEEN_SHAPE_ASPECT('between','',#20,.T.);\n\
#25=GEOMETRIC_ALIGNMENT('align','',#20,.T.);\n\
#26=PERPENDICULAR_TO('perp','',#20,.T.);\n\
#27=SHAPE_ASPECT_TRANSITION('trans','',#21,#22);\n\
#30=DATUM('',$,#20,.F.,'A');\n\
#31=PLACED_DATUM_TARGET_FEATURE('A','point',#20,.T.,'1');\n\
#32=SHAPE_ASPECT_RELATIONSHIP('',$,#31,#30);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let pmi = file.pmi();
        let aspect = |id| {
            pmi.shape_aspects
                .iter()
                .find(|item| item.entity_id == id)
                .unwrap()
        };
        assert_eq!(aspect(22).keyword, "derived_shape_aspect");
        assert_eq!(aspect(23).keyword, "apex");
        assert_eq!(aspect(24).keyword, "between_shape_aspect");
        assert_eq!(aspect(25).keyword, "geometric_alignment");
        assert_eq!(aspect(26).keyword, "perpendicular_to");
        let relationship = &pmi.shape_aspect_relationships[0];
        assert_eq!(relationship.keyword, "shape_aspect_transition");
        assert_eq!(
            pmi.datums[0].targets[0].keyword,
            "placed_datum_target_feature"
        );
        let text = write_pmi_step(pmi, &StepWriteOptions::default()).unwrap();
        for keyword in [
            "DERIVED_SHAPE_ASPECT(",
            "APEX(",
            "BETWEEN_SHAPE_ASPECT(",
            "GEOMETRIC_ALIGNMENT(",
            "PERPENDICULAR_TO(",
            "SHAPE_ASPECT_TRANSITION(",
            "PLACED_DATUM_TARGET_FEATURE(",
        ] {
            assert!(text.contains(keyword), "missing {keyword}\n{text}");
        }
        let back = parse_text(&text);
        assert_models_close(pmi, back.pmi());
    }
    #[test]
    fn pmi_common_datum_compartment_elements_round_trip() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#20=CARTESIAN_POINT('',(0.,0.,0.));\n\
#21=SHAPE_ASPECT('','',#20,.T.);\n\
#30=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.2),#1);\n\
#31=DATUM('',$,#20,.F.,'A');\n\
#32=DATUM('',$,#20,.F.,'B');\n\
#33=DATUM_REFERENCE_ELEMENT('','',#20,.T.,#31,(.FREE_STATE.));\n\
#34=DATUM_REFERENCE_ELEMENT('','',#20,.T.,#32,(#35));\n\
#35=DATUM_REFERENCE_MODIFIER_WITH_VALUE(.DISTANCE.,#36);\n\
#36=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.1),#1);\n\
#37=DATUM_SYSTEM('',$,#20,.F.,(#38));\n\
#38=DATUM_REFERENCE_COMPARTMENT('','',#20,.F.,(#33,#34),$);\n\
#40=( GEOMETRIC_TOLERANCE('t','',#30,#21) GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE((#37)) FLATNESS_TOLERANCE() );\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let pmi = file.pmi();
        let tolerance = &pmi.geometric_tolerances[0];
        assert_eq!(tolerance.datum_references.len(), 2);
        assert_eq!(tolerance.datum_references[0].datum, 31);
        assert_eq!(
            tolerance.datum_references[0].identification.as_deref(),
            Some("A")
        );
        assert_eq!(
            tolerance.datum_references[0].modifiers,
            vec![crate::pmi::PmiDatumModifier::Simple("FREE_STATE".into())]
        );
        assert_eq!(tolerance.datum_references[1].datum, 32);
        assert_eq!(
            tolerance.datum_references[1].identification.as_deref(),
            Some("B")
        );
        assert_eq!(
            tolerance.datum_references[1].modifiers,
            vec![crate::pmi::PmiDatumModifier::WithValue {
                kind: "DISTANCE".into(),
                value_mm: 0.1,
            }]
        );
        let options = StepWriteOptions {
            schema: crate::write::StepSchema::Ap242,
            ..StepWriteOptions::default()
        };
        let text = write_pmi_step(pmi, &options).unwrap();
        assert!(text.contains("DATUM_REFERENCE_COMPARTMENT("), "{text}");
        let back = parse_text(&text);
        assert_models_close(pmi, back.pmi());
    }
    #[test]
    fn pmi_parallel_offset_and_general_datum_reference_round_trip() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.2),#1);\n\
#20=CARTESIAN_POINT('',(0.,0.,0.));\n\
#21=SHAPE_ASPECT('base','',#20,.T.);\n\
#22=PARALLEL_OFFSET('po',$,#21,.T.,#2);\n\
#23=DATUM('',$,#20,.F.,'A');\n\
#24=GENERAL_DATUM_REFERENCE('gdr',$,#20,.T.,#23,(.FREE_STATE.));\n\
#25=DATUM_REFERENCE_ELEMENT('dre',$,#20,.T.,#23,(#26));\n\
#26=DATUM_REFERENCE_MODIFIER_WITH_VALUE(.DISTANCE.,#2);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let pmi = file.pmi();
        let aspect = |id| {
            pmi.shape_aspects
                .iter()
                .find(|item| item.entity_id == id)
                .unwrap()
        };
        assert_eq!(aspect(22).keyword, "parallel_offset");
        assert_eq!(aspect(22).offset, Some(2));
        let general = aspect(24);
        assert_eq!(general.keyword, "general_datum_reference");
        assert_eq!(general.datum_base, Some(23));
        assert_eq!(
            general.datum_modifiers,
            vec![crate::pmi::PmiDatumModifier::Simple("FREE_STATE".into())]
        );
        let element = aspect(25);
        assert_eq!(element.keyword, "datum_reference_element");
        assert_eq!(element.datum_base, Some(23));
        assert_eq!(
            element.datum_modifiers,
            vec![crate::pmi::PmiDatumModifier::WithValue {
                kind: "DISTANCE".into(),
                value_mm: 0.2,
            }]
        );
        let text = write_pmi_step(pmi, &StepWriteOptions::default()).unwrap();
        assert!(
            text.contains("PARALLEL_OFFSET('po',$,#21,.T.,#2);"),
            "{text}"
        );
        assert!(
            text.contains("GENERAL_DATUM_REFERENCE('gdr',$,#20,.T.,#23,(.FREE_STATE.));"),
            "{text}"
        );
        assert!(
            text.contains("DATUM_REFERENCE_ELEMENT('dre',$,#20,.T.,#23,(#"),
            "{text}"
        );
        let back = parse_text(&text);
        assert_models_close(pmi, back.pmi());
    }
    #[test]
    fn pmi_common_datum_and_dimension_subtypes_round_trip() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#20=CARTESIAN_POINT('',(0.,0.,0.));\n\
#21=SHAPE_ASPECT('sa','',#20,.T.);\n\
#22=SHAPE_ASPECT('sa2','',#20,.T.);\n\
#23=COMMON_DATUM('cd','desc',#20,.T.,'cdn','cdn-desc',#20,.F.,'C');\n\
#24=DIMENSIONAL_SIZE_WITH_DATUM_FEATURE('sa','desc',#21,.T.,#22,'dim');\n\
#25=DIRECTED_DIMENSIONAL_LOCATION('loc','',#21,#22);\n\
#26=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#24,#27);\n\
#27=SHAPE_DIMENSION_REPRESENTATION('',(#28),$);\n\
#29=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#25,#27);\n\
#28=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.2),#1);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let pmi = file.pmi();
        let common = pmi
            .shape_aspects
            .iter()
            .find(|item| item.entity_id == 23)
            .unwrap();
        assert_eq!(common.keyword, "common_datum");
        assert_eq!(common.datum_name.as_deref(), Some("cdn"));
        assert_eq!(common.datum_identification.as_deref(), Some("C"));
        assert_eq!(common.datum_product_definitional, Some(false));
        let size = pmi
            .dimensions
            .iter()
            .find(|item| item.entity_id == 24)
            .unwrap();
        assert_eq!(size.keyword, "dimensional_size_with_datum_feature");
        assert_eq!(size.shape_aspect_name.as_deref(), Some("sa"));
        assert_eq!(size.shape_aspect_product_definitional, Some(true));
        assert_eq!(size.name.as_deref(), Some("dim"));
        let text = write_pmi_step(pmi, &StepWriteOptions::default()).unwrap();
        assert!(
            text.contains("COMMON_DATUM('cd','desc',#20,.T.,'cdn','cdn-desc',#20,.F.,'C');"),
            "{text}"
        );
        assert!(
            text.contains("DIMENSIONAL_SIZE_WITH_DATUM_FEATURE('sa','desc',#21,.T.,#22,'dim');"),
            "{text}"
        );
        assert!(
            text.contains("DIRECTED_DIMENSIONAL_LOCATION('loc',$,#21,#22);"),
            "{text}"
        );
        let back = parse_text(&text);
        assert_models_close(pmi, back.pmi());
    }
}
