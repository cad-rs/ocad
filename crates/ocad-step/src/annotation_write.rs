//! ISO 10303-21 writer for annotation and drawing presentation records.
//!
//! The writer keeps every annotation entity id from the model so references
//! between records stay stable across a write/read round trip. Complex source
//! records are emitted in their canonical simple-entity form and text extents
//! synthesize `PLANAR_EXTENT` entities. Numeric values are written as stored:
//! the annotation model carries presentation values in file model units and
//! records no source unit factor. References to entities outside the model
//! are emitted as minimal placeholders of the schema role (a placement, point,
//! style assignment, coordinate table, colour, or unit-bearing context) unless
//! the caller supplies their entity text through
//! [`write_annotation_step_with_external`].

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use crate::annotation::{
    AnnotationAssociationRecord, AnnotationModel, AnnotationOccurrenceRecord, AssociationKind,
    CalloutKind, LeaderKind, OccurrenceKind, SymbolKind,
};
use crate::write::{
    StepWriteOptions, WriteError, WriterUnits, add_writer_units, escape_text, real,
    validate_write_options, write_file_footer, write_file_header,
};

/// Role of an entity referenced by an annotation record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RefRole {
    Context,
    Placement,
    Point,
    Style,
    Colour,
    Coordinates,
    Other,
}

impl RefRole {
    fn priority(self) -> u8 {
        match self {
            Self::Context => 7,
            Self::Placement => 6,
            Self::Point => 5,
            Self::Style => 4,
            Self::Colour => 3,
            Self::Coordinates => 2,
            Self::Other => 1,
        }
    }
}

struct AnnotationWriter<'a> {
    options: &'a StepWriteOptions,
    external: &'a BTreeMap<u64, String>,
    rows: BTreeMap<u64, String>,
    defined: BTreeSet<u64>,
    roles: BTreeMap<u64, RefRole>,
    next_extra: u64,
    units: Option<WriterUnits>,
    extents: BTreeMap<(u64, u64), u64>,
    geometry: GeometryPlaceholders,
}

#[derive(Default)]
struct GeometryPlaceholders {
    point: Option<u64>,
    direction_z: Option<u64>,
    direction_x: Option<u64>,
    context: Option<u64>,
}

/// Writes an annotation model as a deterministic standalone STEP file using
/// generated placeholders for referenced entities outside the model.
pub fn write_annotation_step(
    model: &AnnotationModel,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    write_annotation_step_with_external(model, options, &BTreeMap::new())
}

/// Writes an annotation model as a deterministic standalone STEP file.
/// `external` maps source entity ids to complete Part 21 entity bodies
/// (`KEYWORD(...)`, without `#id=` and `;`) for referenced non-annotation
/// entities such as placements, coordinate tables, styles, colours and points.
pub fn write_annotation_step_with_external(
    model: &AnnotationModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<String, WriteError> {
    let (_, rows) = annotation_rows_with_external(model, options, external)?;
    let mut out = String::new();
    write_file_header(&mut out, options, "ocad annotation export");
    for (id, body) in &rows {
        let _ = writeln!(out, "#{id}={body};");
    }
    write_file_footer(&mut out);
    Ok(out)
}

/// Returns the domain-owned rows (model records and synthesized domain helpers)
/// with raw external rows omitted; shared-document writers merge these into the
/// preserved source table without replacing unrelated records.
fn annotation_rows_with_external(
    model: &AnnotationModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<(BTreeSet<u64>, BTreeMap<u64, String>), WriteError> {
    if model_is_empty(model) {
        return Err(WriteError::Invalid("empty annotation model"));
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
    // The first pass records every referenced id so synthesized extent and
    // placeholder ids can start above all model and external ids.
    let base = model_max_id(model).max(external.keys().copied().max().unwrap_or(0));
    let mut scan = AnnotationWriter::new(options, external, base + 1);
    scan.emit_records(model)?;
    let max_id = scan
        .rows
        .keys()
        .chain(scan.roles.keys())
        .chain(external.keys())
        .copied()
        .max()
        .unwrap_or(0);
    let mut writer = AnnotationWriter::new(options, external, max_id + 1);
    writer.emit_records(model)?;
    let defined = writer.rows.keys().copied().collect::<BTreeSet<u64>>();
    let rows = writer.finish_rows()?;
    Ok((defined, rows))
}

/// Returns the domain-owned rows (model records and synthesized domain helpers)
/// with raw external rows omitted; shared-document writers merge these into the
/// preserved source table without replacing unrelated records.
pub(crate) fn annotation_entities_with_external(
    model: &AnnotationModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<BTreeMap<u64, String>, WriteError> {
    let (defined, rows) = annotation_rows_with_external(model, options, external)?;
    let mut out = BTreeMap::new();
    for (id, body) in rows {
        if defined.contains(&id) || !external.contains_key(&id) {
            out.insert(id, body);
        }
    }
    Ok(out)
}

fn model_is_empty(model: &AnnotationModel) -> bool {
    model.models.is_empty()
        && model.views.is_empty()
        && model.cameras.is_empty()
        && model.view_volumes.is_empty()
        && model.planar_boxes.is_empty()
        && model.fill_areas.is_empty()
        && model.fill_area_occurrences.is_empty()
        && model.callouts.is_empty()
        && model.callout_relationships.is_empty()
        && model.occurrences.is_empty()
        && model.texts.is_empty()
        && model.composite_texts.is_empty()
        && model.tessellated_curve_sets.is_empty()
        && model.tessellated_geometric_sets.is_empty()
        && model.complex_triangulated_surface_sets.is_empty()
        && model.symbols.is_empty()
        && model.symbol_targets.is_empty()
        && model.symbol_colours.is_empty()
        && model.symbol_styles.is_empty()
        && model.leaders.is_empty()
        && model.associations.is_empty()
        && model.fonts.is_empty()
        && model.drawing_definitions.is_empty()
        && model.drawing_revisions.is_empty()
        && model.drawing_sheet_revisions.is_empty()
        && model.drawing_sheet_revision_usages.is_empty()
        && model.draughting_titles.is_empty()
}

fn model_max_id(model: &AnnotationModel) -> u64 {
    let mut max = 0u64;
    macro_rules! scan {
        ($($list:ident),* $(,)?) => {
            $(for record in &model.$list {
                max = max.max(record.entity_id);
            })*
        };
    }
    scan!(
        models,
        views,
        cameras,
        view_volumes,
        planar_boxes,
        fill_areas,
        fill_area_occurrences,
        callouts,
        callout_relationships,
        occurrences,
        texts,
        composite_texts,
        tessellated_curve_sets,
        tessellated_geometric_sets,
        complex_triangulated_surface_sets,
        symbols,
        symbol_targets,
        symbol_colours,
        symbol_styles,
        leaders,
        associations,
        fonts,
        drawing_definitions,
        drawing_revisions,
        drawing_sheet_revisions,
        drawing_sheet_revision_usages,
        draughting_titles,
    );
    max
}

impl AnnotationWriter<'_> {
    fn new<'a>(
        options: &'a StepWriteOptions,
        external: &'a BTreeMap<u64, String>,
        next_extra: u64,
    ) -> AnnotationWriter<'a> {
        AnnotationWriter {
            options,
            external,
            rows: BTreeMap::new(),
            defined: BTreeSet::new(),
            roles: BTreeMap::new(),
            next_extra,
            units: None,
            extents: BTreeMap::new(),
            geometry: GeometryPlaceholders::default(),
        }
    }

    fn emit_records(&mut self, model: &AnnotationModel) -> Result<(), WriteError> {
        for record in &model.models {
            let body = format!(
                "DRAUGHTING_MODEL({},{},{})",
                self.string_opt(record.name.as_deref()),
                self.reference_list(&record.items, RefRole::Other),
                self.reference(record.context, RefRole::Context)
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.views {
            let keyword = if record.is_default {
                "DEFAULT_MODEL_GEOMETRIC_VIEW"
            } else {
                "MODEL_GEOMETRIC_VIEW"
            };
            let body = format!(
                "{keyword}({},{},{},{})",
                self.string_opt(record.name.as_deref()),
                self.string_opt(record.description.as_deref()),
                self.reference(record.camera, RefRole::Other),
                self.reference(record.model, RefRole::Other)
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.cameras {
            let body = format!(
                "CAMERA_MODEL_D3({},{},{})",
                self.string_opt(record.name.as_deref()),
                self.reference(record.reference_system, RefRole::Placement),
                self.reference(record.view_volume, RefRole::Other)
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.view_volumes {
            let body = format!(
                "VIEW_VOLUME({},{},{},{},{},{},{},{},{})",
                self.enum_opt(record.projection.as_deref())?,
                self.reference(record.projection_point, RefRole::Point),
                self.number_opt(record.view_plane_distance)?,
                self.number_opt(record.front_distance)?,
                bool_literal(record.front_clipping),
                self.number_opt(record.back_distance)?,
                bool_literal(record.back_clipping),
                bool_literal(record.sides_clipping),
                self.reference(record.view_window, RefRole::Other)
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.planar_boxes {
            let body = format!(
                "PLANAR_BOX({},{},{},{})",
                self.string_opt(record.name.as_deref()),
                self.number_opt(record.width)?,
                self.number_opt(record.height)?,
                self.reference(record.placement, RefRole::Placement)
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.fill_areas {
            let body = format!(
                "ANNOTATION_FILL_AREA({},{})",
                self.string_opt(record.name.as_deref()),
                self.reference_list(&record.boundaries, RefRole::Other)
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.fill_area_occurrences {
            let body = format!(
                "ANNOTATION_FILL_AREA_OCCURRENCE({},{},{},{})",
                self.string_opt(record.name.as_deref()),
                self.reference_list(&record.styles, RefRole::Style),
                self.reference(record.item, RefRole::Other),
                self.reference(record.fill_style_target, RefRole::Other)
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.callouts {
            let keyword = match record.keyword.as_str() {
                "draughting_callout" => "DRAUGHTING_CALLOUT",
                "draughting_elements" => "DRAUGHTING_ELEMENTS",
                "leader_directed_callout" => "LEADER_DIRECTED_CALLOUT",
                "dimension_curve_directed_callout" => "DIMENSION_CURVE_DIRECTED_CALLOUT",
                "linear_dimension" => "LINEAR_DIMENSION",
                "angular_dimension" => "ANGULAR_DIMENSION",
                "structured_dimension_callout" => "STRUCTURED_DIMENSION_CALLOUT",
                _ => match record.kind {
                    CalloutKind::Draughting => "DRAUGHTING_CALLOUT",
                    CalloutKind::LeaderDirected => "LEADER_DIRECTED_CALLOUT",
                    CalloutKind::DimensionCurveDirected => "DIMENSION_CURVE_DIRECTED_CALLOUT",
                    CalloutKind::StructuredDimension => "STRUCTURED_DIMENSION_CALLOUT",
                },
            };
            let body = format!(
                "{keyword}({},{})",
                self.string_opt(record.name.as_deref()),
                self.reference_list(&record.contents, RefRole::Other)
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.callout_relationships {
            let keyword = if record.dimension {
                "DIMENSION_CALLOUT_RELATIONSHIP"
            } else {
                "DRAUGHTING_CALLOUT_RELATIONSHIP"
            };
            let body = format!(
                "{keyword}({},{},{},{})",
                self.string_opt(record.name.as_deref()),
                self.string_opt(record.description.as_deref()),
                self.reference(record.relating, RefRole::Other),
                self.reference(record.related, RefRole::Other)
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.occurrences {
            let body = self.occurrence_body(record)?;
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.texts {
            let name = self.string_opt(record.name.as_deref());
            let literal = format!("'{}'", escape_text(&record.literal));
            let placement = self.reference(record.placement, RefRole::Placement);
            let alignment = self.string_opt(record.alignment.as_deref());
            let path = self.enum_opt(record.path.as_deref())?;
            let font = self.reference(record.font, RefRole::Other);
            let mut params = vec![name, literal, placement, alignment, path, font];
            let keyword = match record.extent {
                Some((width, height)) => {
                    let extent = self.extent_ref(width, height)?;
                    params.push(format!("#{extent}"));
                    "TEXT_LITERAL_WITH_EXTENT"
                }
                None => "TEXT_LITERAL",
            };
            let body = format!("{keyword}({})", params.join(","));
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.composite_texts {
            let name = self.string_opt(record.name.as_deref());
            let texts = self.reference_list(&record.texts, RefRole::Other);
            let mut params = vec![name, texts];
            let keyword = match record.extent {
                Some((width, height)) => {
                    let extent = self.extent_ref(width, height)?;
                    params.push(format!("#{extent}"));
                    "COMPOSITE_TEXT_WITH_EXTENT"
                }
                None => "COMPOSITE_TEXT",
            };
            let body = format!("{keyword}({})", params.join(","));
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.tessellated_curve_sets {
            let body = format!(
                "TESSELLATED_CURVE_SET({},{},{})",
                self.string_opt(record.name.as_deref()),
                self.reference(record.coordinates, RefRole::Coordinates),
                index_rows_text(&record.curves)
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.tessellated_geometric_sets {
            let body = if record.repositioned {
                let location = self.reference(record.location, RefRole::Placement);
                let items = self.reference_list(&record.items, RefRole::Other);
                let name = self.string_opt(record.name.as_deref());
                format!(
                    "( GEOMETRIC_REPRESENTATION_ITEM() REPOSITIONED_TESSELLATED_ITEM({location}) REPRESENTATION_ITEM({name}) TESSELLATED_GEOMETRIC_SET({items}) TESSELLATED_ITEM() )"
                )
            } else {
                if record.location.is_some() {
                    return Err(WriteError::Invalid(
                        "tessellated geometric set location requires repositioned flag",
                    ));
                }
                format!(
                    "TESSELLATED_GEOMETRIC_SET({},{})",
                    self.string_opt(record.name.as_deref()),
                    self.reference_list(&record.items, RefRole::Other)
                )
            };
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.complex_triangulated_surface_sets {
            let pnmax = match record.pnmax {
                Some(value) => value.to_string(),
                None => "$".into(),
            };
            let body = format!(
                "COMPLEX_TRIANGULATED_SURFACE_SET({},{},{},{},{},{},{})",
                self.string_opt(record.name.as_deref()),
                self.reference(record.coordinates, RefRole::Coordinates),
                pnmax,
                normal_rows_text(&record.normals)?,
                index_list_text(&record.point_index),
                index_rows_text(&record.triangle_strips),
                index_rows_text(&record.triangle_fans)
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.symbols {
            let name = self.string_opt(record.name.as_deref());
            let body = match record.kind {
                SymbolKind::Defined => {
                    let definition = self.reference(record.definition, RefRole::Other);
                    let target = self.reference(record.target, RefRole::Other);
                    format!("DEFINED_SYMBOL({name},{definition},{target})")
                }
                SymbolKind::PreDefined => format!("PRE_DEFINED_SYMBOL({name})"),
                SymbolKind::PreDefinedMarker => format!("PRE_DEFINED_MARKER({name})"),
                SymbolKind::PreDefinedPointMarker => {
                    format!("PRE_DEFINED_POINT_MARKER_SYMBOL({name})")
                }
                SymbolKind::PreDefinedDimension => {
                    format!("PRE_DEFINED_DIMENSION_SYMBOL({name})")
                }
                SymbolKind::PreDefinedTerminator => {
                    format!("PRE_DEFINED_TERMINATOR_SYMBOL({name})")
                }
            };
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.symbol_targets {
            let body = format!(
                "SYMBOL_TARGET({},{},{},{})",
                self.string_opt(record.name.as_deref()),
                self.reference(record.placement, RefRole::Placement),
                self.number_opt(record.size_x)?,
                self.number_opt(record.size_y)?
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.symbol_colours {
            let colour = self.remember(record.colour, RefRole::Colour);
            self.add_record(record.entity_id, format!("SYMBOL_COLOUR({colour})"))?;
        }
        for record in &model.symbol_styles {
            let body = format!(
                "SYMBOL_STYLE({},{})",
                self.string_opt(record.name.as_deref()),
                self.reference(record.colour, RefRole::Other)
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.leaders {
            let name = self.string_opt(record.name.as_deref());
            let points = self.reference_list(&record.points, RefRole::Point);
            let body = match record.kind {
                LeaderKind::AnnotationToModel => {
                    format!("ANNOTATION_TO_MODEL_LEADER_LINE({name},{points})")
                }
                LeaderKind::Auxiliary => {
                    let target = self.reference(record.target, RefRole::Other);
                    format!("AUXILIARY_LEADER_LINE({name},{points},{target})")
                }
            };
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.associations {
            let body = self.association_body(record)?;
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.fonts {
            let keyword = match record.keyword.as_str() {
                "draughting_pre_defined_text_font" => "DRAUGHTING_PRE_DEFINED_TEXT_FONT",
                "draughting_pre_defined_curve_font" => "DRAUGHTING_PRE_DEFINED_CURVE_FONT",
                "pre_defined_curve_font" => "PRE_DEFINED_CURVE_FONT",
                _ if record.text => "DRAUGHTING_PRE_DEFINED_TEXT_FONT",
                _ => "DRAUGHTING_PRE_DEFINED_CURVE_FONT",
            };
            let body = format!("{keyword}({})", self.string_opt(record.name.as_deref()));
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.drawing_definitions {
            let body = format!(
                "DRAWING_DEFINITION({},{})",
                self.string_opt(record.name.as_deref()),
                self.string_opt(record.description.as_deref())
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.drawing_revisions {
            let body = format!(
                "DRAWING_REVISION({},{},{})",
                self.string_opt(record.name.as_deref()),
                self.reference(record.definition, RefRole::Other),
                self.string_opt(record.description.as_deref())
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.drawing_sheet_revisions {
            let body = format!(
                "DRAWING_SHEET_REVISION({},{},{},{})",
                self.string_opt(record.name.as_deref()),
                self.reference_list(&record.items, RefRole::Other),
                self.reference(record.reference, RefRole::Other),
                self.string_opt(record.description.as_deref())
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.drawing_sheet_revision_usages {
            let body = format!(
                "DRAWING_SHEET_REVISION_USAGE({},{},{})",
                self.reference(record.sheet, RefRole::Other),
                self.reference(record.revision, RefRole::Other),
                self.string_opt(record.identifier.as_deref())
            );
            self.add_record(record.entity_id, body)?;
        }
        for record in &model.draughting_titles {
            let body = format!(
                "DRAUGHTING_TITLE({},{},{})",
                self.reference_list(&record.items, RefRole::Other),
                self.string_opt(record.language.as_deref()),
                self.string_opt(record.contents.as_deref())
            );
            self.add_record(record.entity_id, body)?;
        }
        Ok(())
    }

    fn occurrence_body(
        &mut self,
        record: &AnnotationOccurrenceRecord,
    ) -> Result<String, WriteError> {
        let name = self.string_opt(record.name.as_deref());
        let styles = self.reference_list(&record.styles, RefRole::Style);
        let item = self.reference(record.item, RefRole::Other);
        let role = self.enum_opt(record.role.as_deref())?;
        let scale = self.number_opt(record.scale)?;
        let mut params = vec![name, styles, item];
        let placeholder = matches!(
            record.kind,
            OccurrenceKind::Placeholder | OccurrenceKind::PlaceholderWithLeaderLine
        );
        let source_keyword = record.keyword.as_str();
        if matches!(
            source_keyword,
            "terminator_symbol" | "leader_terminator" | "dimension_curve_terminator"
        ) {
            let annotated_id = record.related.first().copied();
            let annotated = self.reference(annotated_id, RefRole::Other);
            params.push(annotated);
            if source_keyword == "dimension_curve_terminator" {
                params.push(role);
            }
            let keyword = match source_keyword {
                "leader_terminator" => "LEADER_TERMINATOR",
                "dimension_curve_terminator" => "DIMENSION_CURVE_TERMINATOR",
                _ => "TERMINATOR_SYMBOL",
            };
            return Ok(format!("{keyword}({})", params.join(",")));
        }
        if matches!(
            source_keyword,
            "dimension_curve"
                | "leader_curve"
                | "projection_curve"
                | "draughting_annotation_occurrence"
        ) {
            let keyword = match source_keyword {
                "dimension_curve" => "DIMENSION_CURVE",
                "leader_curve" => "LEADER_CURVE",
                "projection_curve" => "PROJECTION_CURVE",
                _ => "DRAUGHTING_ANNOTATION_OCCURRENCE",
            };
            return Ok(format!("{keyword}({})", params.join(",")));
        }
        let keyword = match record.kind {
            OccurrenceKind::Annotation => "ANNOTATION_OCCURRENCE",
            OccurrenceKind::Text => "ANNOTATION_TEXT_OCCURRENCE",
            OccurrenceKind::Curve => "ANNOTATION_CURVE_OCCURRENCE",
            OccurrenceKind::Symbol => "ANNOTATION_SYMBOL_OCCURRENCE",
            OccurrenceKind::Placeholder => {
                params.push(role.clone());
                params.push(scale);
                "ANNOTATION_PLACEHOLDER_OCCURRENCE"
            }
            OccurrenceKind::PlaceholderWithLeaderLine => {
                params.push(role.clone());
                params.push(scale);
                let leaders = self.reference_list(&record.leaders, RefRole::Other);
                params.push(leaders);
                "ANNOTATION_PLACEHOLDER_OCCURRENCE_WITH_LEADER_LINE"
            }
            OccurrenceKind::Tessellated => "TESSELLATED_ANNOTATION_OCCURRENCE",
        };
        if !placeholder && record.role.is_some() {
            params.push(role);
        }
        for &id in &record.related {
            params.push(self.remember(id, RefRole::Other));
        }
        Ok(format!("{keyword}({})", params.join(",")))
    }

    fn association_body(
        &mut self,
        record: &AnnotationAssociationRecord,
    ) -> Result<String, WriteError> {
        match record.kind {
            AssociationKind::OccurrenceAssociativity => {
                let name = self.string_opt(record.name.as_deref());
                let description = self.string_opt(record.description.as_deref());
                let relating = self.reference(record.relating, RefRole::Other);
                let related = self.reference(record.related, RefRole::Other);
                Ok(format!(
                    "ANNOTATION_OCCURRENCE_ASSOCIATIVITY({name},{description},{relating},{related})"
                ))
            }
            AssociationKind::DimensionText => {
                let extras = dimension_text_extras(record)?;
                let name = self.string_opt(record.name.as_deref());
                let literal = self.string_opt(record.literal.as_deref());
                let placement = self.reference(record.placement, RefRole::Placement);
                let alignment = self.string_opt(record.alignment.as_deref());
                let path = self.enum_opt(record.path.as_deref())?;
                let font = self.reference(record.font, RefRole::Other);
                let mut params = vec![name, literal, placement, alignment, path, font];
                for &id in extras {
                    params.push(self.remember(id, RefRole::Other));
                }
                Ok(format!(
                    "DIMENSION_TEXT_ASSOCIATIVITY({})",
                    params.join(",")
                ))
            }
        }
    }

    fn extent_ref(&mut self, width: f64, height: f64) -> Result<u64, WriteError> {
        let width_text = real(width)?;
        let height_text = real(height)?;
        let key = (width.to_bits(), height.to_bits());
        if let Some(&id) = self.extents.get(&key) {
            return Ok(id);
        }
        let id = self.alloc_extra(format!("PLANAR_EXTENT(' ',{width_text},{height_text})"));
        self.extents.insert(key, id);
        Ok(id)
    }

    fn add_record(&mut self, id: u64, body: String) -> Result<(), WriteError> {
        if id == 0 {
            return Err(WriteError::Invalid("annotation entity id must be nonzero"));
        }
        if self.rows.contains_key(&id) || !self.defined.insert(id) {
            return Err(WriteError::Invalid("duplicate annotation entity id"));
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

    fn number_opt(&self, value: Option<f64>) -> Result<String, WriteError> {
        match value {
            Some(value) => real(value),
            None => Ok("$".into()),
        }
    }

    fn enum_opt(&self, value: Option<&str>) -> Result<String, WriteError> {
        match value {
            Some(token) => {
                let valid = !token.is_empty()
                    && !token.starts_with(|c: char| c.is_ascii_digit())
                    && token
                        .chars()
                        .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '_');
                if !valid {
                    return Err(WriteError::Invalid(
                        "enumeration token must be an uppercase identifier",
                    ));
                }
                Ok(format!(".{token}."))
            }
            None => Ok("$".into()),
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
        self.ensure_context()?;
        Ok(self.rows)
    }

    fn placeholder(&mut self, role: RefRole) -> Result<String, WriteError> {
        match role {
            RefRole::Context => self.context_body(),
            RefRole::Placement | RefRole::Other => {
                let point = self.ensure_point()?;
                let z = self.ensure_direction_z()?;
                let x = self.ensure_direction_x()?;
                Ok(format!("AXIS2_PLACEMENT_3D('',#{point},#{z},#{x})"))
            }
            RefRole::Point => Ok("CARTESIAN_POINT('',(0.,0.,0.))".into()),
            RefRole::Style => Ok("PRESENTATION_STYLE_ASSIGNMENT(())".into()),
            RefRole::Colour => Ok("COLOUR_RGB('',0.,0.,0.)".into()),
            RefRole::Coordinates => Ok("COORDINATES_LIST('',0,())".into()),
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

fn dimension_text_extras(record: &AnnotationAssociationRecord) -> Result<&[u64], WriteError> {
    match (record.placement, record.font) {
        (Some(_), Some(font)) => {
            if record.references.first() != Some(&font) {
                return Err(WriteError::Invalid(
                    "dimension text references must begin with the font when placement is set",
                ));
            }
            Ok(&record.references[1..])
        }
        (Some(_), None) | (None, Some(_)) => Ok(&record.references[..]),
        (None, None) => {
            if record.references.is_empty() {
                Ok(&record.references[..])
            } else {
                Err(WriteError::Invalid(
                    "dimension text references cannot precede a missing placement and font",
                ))
            }
        }
    }
}

fn bool_literal(value: bool) -> &'static str {
    if value { ".T." } else { ".F." }
}

fn index_list_text(values: &[u32]) -> String {
    let parts: Vec<String> = values.iter().map(u32::to_string).collect();
    format!("({})", parts.join(","))
}

fn index_rows_text(rows: &[Vec<u32>]) -> String {
    let parts: Vec<String> = rows.iter().map(|row| index_list_text(row)).collect();
    format!("({})", parts.join(","))
}

fn normal_rows_text(rows: &[[f64; 3]]) -> Result<String, WriteError> {
    let mut parts = Vec::with_capacity(rows.len());
    for [x, y, z] in rows {
        parts.push(format!("({},{},{})", real(*x)?, real(*y)?, real(*z)?));
    }
    Ok(format!("({})", parts.join(",")))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    const FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PRESENTATION_STYLE_ASSIGNMENT(());\n\
#6=DRAUGHTING_PRE_DEFINED_TEXT_FONT('ISO');\n\
#7=PLANAR_EXTENT(' ',12.,4.);\n\
#8=COORDINATES_LIST('',6,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(1.,1.,0.),(2.,0.,0.),(0.,2.,0.)));\n\
#9=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#10=DRAUGHTING_MODEL('MBD',(#11,#12,#31,#32,#40),#9);\n\
#11=DRAUGHTING_CALLOUT('callout',(#13));\n\
#12=GEOMETRIC_SET('',());\n\
#13=ANNOTATION_PLACEHOLDER_OCCURRENCE_WITH_LEADER_LINE('ph',(#5),#12,.GPS_DATA.,2.5,(#15));\n\
#15=ANNOTATION_TO_MODEL_LEADER_LINE('lead',(#1,#1));\n\
#16=PLANAR_BOX('box',100.,50.,#4);\n\
#17=VIEW_VOLUME(.PARALLEL.,#1,123.,0.,.F.,0.,.F.,.F.,#16);\n\
#18=CAMERA_MODEL_D3('cam',#4,#17);\n\
#19=MODEL_GEOMETRIC_VIEW('view','desc',#18,#10);\n\
#20=DEFAULT_MODEL_GEOMETRIC_VIEW('default','',#18,#10);\n\
#21=TEXT_LITERAL('text','TOP',#4,'baseline left',.RIGHT.,#6);\n\
#22=TEXT_LITERAL_WITH_EXTENT('text2','LEFT',#4,'baseline left',.RIGHT.,#6,#7);\n\
#23=COMPOSITE_TEXT('ct',(#21,#22));\n\
#24=COMPOSITE_TEXT_WITH_EXTENT('ct2',(#21),#7);\n\
#25=PRE_DEFINED_TERMINATOR_SYMBOL('filled arrow');\n\
#26=SYMBOL_TARGET('',#4,1.,0.5);\n\
#27=DEFINED_SYMBOL('sym',#25,#26);\n\
#28=SYMBOL_COLOUR(#33);\n\
#29=SYMBOL_STYLE('black',#28);\n\
#30=DRAUGHTING_CALLOUT('other',());\n\
#31=DRAUGHTING_CALLOUT_RELATIONSHIP('rel','',#11,#30);\n\
#32=DIMENSION_CALLOUT_RELATIONSHIP('primary','',#11,#30);\n\
#33=COLOUR_RGB('',0.,0.,0.);\n\
#34=AUXILIARY_LEADER_LINE('aux',(#1,#1),#30);\n\
#35=DRAUGHTING_PRE_DEFINED_CURVE_FONT('continuous');\n\
#36=ANNOTATION_OCCURRENCE_ASSOCIATIVITY('assoc','desc',#13,#12);\n\
#37=DIMENSION_TEXT_ASSOCIATIVITY('dt','40.0',#4,'baseline left',.RIGHT.,#6,#30,#11);\n\
#38=DRAWING_DEFINITION('PROD1','TYPE');\n\
#39=DRAWING_REVISION('A',#38,'');\n\
#40=DRAUGHTING_TITLE((#39),'English','Default Title');\n\
#41=DRAWING_SHEET_REVISION('*DRAFT',(#39),#38,'');\n\
#42=DRAWING_SHEET_REVISION_USAGE(#41,#39,'1');\n\
#43=TESSELLATED_CURVE_SET('edges',#8,((1,2),(2,3,1)));\n\
#44=COMPLEX_TRIANGULATED_SURFACE_SET('face',#8,3,((0.,0.,1.)),(1,2,3),((1,2,3),(1,3,2)),((1,2,3)));\n\
#45=TESSELLATED_GEOMETRIC_SET('datum',(#43,#44));\n\
#46=( GEOMETRIC_REPRESENTATION_ITEM() REPOSITIONED_TESSELLATED_ITEM(#4) REPRESENTATION_ITEM('dim') TESSELLATED_GEOMETRIC_SET((#43,#44)) TESSELLATED_ITEM() );\n\
#47=TESSELLATED_ANNOTATION_OCCURRENCE('occ',(),#46);\n\
#48=ANNOTATION_TEXT_OCCURRENCE('note',(),#21);\n\
#49=ANNOTATION_CURVE_OCCURRENCE('curve',(#5),#21);\n\
#50=ANNOTATION_SYMBOL_OCCURRENCE('arrow',(#5),#27,.ORIGIN.,#12);\n\
#51=ANNOTATION_OCCURRENCE('plain',(),#12);\n\
#52=ANNOTATION_PLACEHOLDER_OCCURRENCE('p2',(#5),#12,.GPS_DATA.,1.5);\n\
#53=DRAUGHTING_ANNOTATION_OCCURRENCE('da',(#5),#12);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    const COMPLEX_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=AXIS2_PLACEMENT_2D('',#1,#2);\n\
#4=PRESENTATION_STYLE_ASSIGNMENT(());\n\
#5=TEXT_LITERAL('t','TXT',#3,'left',.RIGHT.,#6);\n\
#6=DRAUGHTING_PRE_DEFINED_TEXT_FONT('ISO');\n\
#10=( ANNOTATION_OCCURRENCE() ANNOTATION_TEXT_OCCURRENCE() DRAUGHTING_ANNOTATION_OCCURRENCE() REPRESENTATION_ITEM('note') STYLED_ITEM((#4),#5) );\n\
#11=PRE_DEFINED_TERMINATOR_SYMBOL('arrow');\n\
#12=SYMBOL_TARGET('',#3,1.,1.);\n\
#13=DEFINED_SYMBOL('sym',#11,#12);\n\
#14=ANNOTATION_CURVE_OCCURRENCE('curve',(#4),#5);\n\
#15=( ANNOTATION_OCCURRENCE() ANNOTATION_SYMBOL_OCCURRENCE() DIMENSION_CURVE_TERMINATOR(.ORIGIN.) DRAUGHTING_ANNOTATION_OCCURRENCE() GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM('arrow') STYLED_ITEM((#4),#13) TERMINATOR_SYMBOL(#14) );\n\
#16=( DIMENSION_CURVE_DIRECTED_CALLOUT() DRAUGHTING_CALLOUT((#10,#15)) DRAUGHTING_ELEMENTS() GEOMETRIC_REPRESENTATION_ITEM() LINEAR_DIMENSION() REPRESENTATION_ITEM('dim') );\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn annotation_round_trip_through_the_writer() {
        let file = parse_text(FIXTURE);
        let options = StepWriteOptions::default();
        let text = write_annotation_step(file.annotations(), &options).unwrap();
        let back = parse_text(&text);
        assert_eq!(back.annotations(), file.annotations());
    }

    #[test]
    fn complex_annotation_records_canonicalize_on_write() {
        let file = parse_text(COMPLEX_FIXTURE);
        let options = StepWriteOptions::default();
        let text = write_annotation_step(file.annotations(), &options).unwrap();
        let back = parse_text(&text);
        assert_eq!(back.annotations(), file.annotations());
    }

    #[test]
    fn annotation_writer_keeps_values_in_non_millimetre_files() {
        let file = parse_text(FIXTURE);
        let options = StepWriteOptions {
            length_unit: crate::write::StepLengthUnit::Inch,
            ..StepWriteOptions::default()
        };
        let text = write_annotation_step(file.annotations(), &options).unwrap();
        assert!(
            text.contains("CONVERSION_BASED_UNIT('INCH'"),
            "inch unit not written:\n{text}"
        );
        let back = parse_text(&text);
        assert_eq!(back.annotations(), file.annotations());
    }

    #[test]
    fn annotation_writer_uses_supplied_external_entities() {
        let file = parse_text(FIXTURE);
        let mut external = BTreeMap::new();
        external.insert(1, "CARTESIAN_POINT('custom',(1.,2.,3.))".to_string());
        let text = write_annotation_step_with_external(
            file.annotations(),
            &StepWriteOptions::default(),
            &external,
        )
        .unwrap();
        assert!(text.contains("#1=CARTESIAN_POINT('custom',(1.,2.,3.));"));
        let back = parse_text(&text);
        assert_eq!(back.annotations(), file.annotations());
    }

    #[test]
    fn empty_annotation_model_is_rejected() {
        let empty = AnnotationModel::default();
        let result = write_annotation_step(&empty, &StepWriteOptions::default());
        assert!(matches!(result, Err(WriteError::Invalid(_))));
    }
    #[test]
    fn annotation_fill_area_records_round_trip() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=ANNOTATION_FILL_AREA('fill',(#5));\n\
#2=ANNOTATION_FILL_AREA_OCCURRENCE('fillocc',(#7),#1,#5);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let model = file.annotations();
        assert_eq!(model.fill_areas.len(), 1);
        assert_eq!(model.fill_areas[0].name.as_deref(), Some("fill"));
        assert_eq!(model.fill_areas[0].boundaries, vec![5]);
        assert_eq!(model.fill_area_occurrences.len(), 1);
        assert_eq!(model.fill_area_occurrences[0].styles, vec![7]);
        assert_eq!(model.fill_area_occurrences[0].item, Some(1));
        assert_eq!(model.fill_area_occurrences[0].fill_style_target, Some(5));
        let text = write_annotation_step(model, &StepWriteOptions::default()).unwrap();
        assert!(text.contains("ANNOTATION_FILL_AREA('fill',(#5));"));
        assert!(text.contains("ANNOTATION_FILL_AREA_OCCURRENCE('fillocc',(#7),#1,#5);"));
        let back = parse_text(&text);
        assert_eq!(back.annotations(), model);
    }
    #[test]
    fn pre_defined_curve_font_alias_round_trips_with_source_keyword() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=PRE_DEFINED_CURVE_FONT('continuous');\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        assert_eq!(file.annotations().fonts.len(), 1);
        assert_eq!(
            file.annotations().fonts[0].keyword,
            "pre_defined_curve_font"
        );
        let text = write_annotation_step(file.annotations(), &StepWriteOptions::default()).unwrap();
        assert!(text.contains("PRE_DEFINED_CURVE_FONT('continuous');"));
        let back = parse_text(&text);
        assert_eq!(back.annotations(), file.annotations());
    }
    #[test]
    fn annotation_subtype_simple_entities_round_trip() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=PRESENTATION_STYLE_ASSIGNMENT(());\n\
#2=DIMENSION_CURVE('dim',(#1),#10);\n\
#3=LEADER_CURVE('lead',(#1),#10);\n\
#4=PROJECTION_CURVE('proj',(#1),#10);\n\
#5=DRAUGHTING_ANNOTATION_OCCURRENCE('ann',(#1),#10);\n\
#6=TERMINATOR_SYMBOL('term',(#1),#10,#2);\n\
#7=LEADER_TERMINATOR('lterm',(#1),#10,#2);\n\
#8=DIMENSION_CURVE_TERMINATOR('dterm',(#1),#10,#2,.ORIGIN.);\n\
#9=LINEAR_DIMENSION('ld',(#2,#3));\n\
#11=ANGULAR_DIMENSION('ad',(#2,#3));\n\
#12=DRAUGHTING_ELEMENTS('de',(#2,#3));\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let model = file.annotations();
        assert_eq!(model.occurrences.len(), 7);
        assert_eq!(model.callouts.len(), 3);
        assert_eq!(model.occurrences[0].keyword, "dimension_curve");
        assert_eq!(
            model.occurrences[3].keyword,
            "draughting_annotation_occurrence"
        );
        assert_eq!(model.occurrences[4].keyword, "terminator_symbol");
        assert_eq!(model.occurrences[5].keyword, "leader_terminator");
        assert_eq!(model.occurrences[6].keyword, "dimension_curve_terminator");
        assert_eq!(model.callouts[0].keyword, "linear_dimension");
        assert_eq!(model.callouts[1].keyword, "angular_dimension");
        assert_eq!(model.callouts[2].keyword, "draughting_elements");
        let text = write_annotation_step(model, &StepWriteOptions::default()).unwrap();
        for keyword in [
            "DIMENSION_CURVE('dim'",
            "LEADER_CURVE('lead'",
            "PROJECTION_CURVE('proj'",
            "DRAUGHTING_ANNOTATION_OCCURRENCE('ann'",
            "TERMINATOR_SYMBOL('term'",
            "LEADER_TERMINATOR('lterm'",
            "DIMENSION_CURVE_TERMINATOR('dterm'",
            "LINEAR_DIMENSION('ld'",
            "ANGULAR_DIMENSION('ad'",
            "DRAUGHTING_ELEMENTS('de'",
        ] {
            assert!(text.contains(keyword), "missing {keyword}\n{text}");
        }
        let back = parse_text(&text);
        assert_eq!(back.annotations(), model);
    }
}
