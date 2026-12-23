//! ISO 10303-21 writer for presentation style records.
//!
//! The writer keeps every presentation entity id from the model and rebuilds
//! the style chains the extractor reads: surface style usages with their fill,
//! rendering and boundary/parameter-line parts, curve/point/text styles,
//! curve fonts and patterns, presentation style assignments, styled items,
//! layers, and the presentation view/texture wrapper records. Resolved surface
//! styles are emitted through generated side-style chains at their original
//! `SURFACE_STYLE_USAGE` ids. References to entities outside the model are
//! emitted as minimal placeholders of the schema role unless the caller
//! supplies their entity text through [`write_style_step_with_external`].

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use crate::metadata::{
    CurveStyleRecord, MetadataModel, PointStyleRecord, PresentationStyleAssignmentRecord,
    StyleColour, StyledItemRecord, SurfaceSide, SurfaceStyleRecord, TextStyleRecord,
};
use crate::write::{
    StepWriteOptions, WriteError, WriterUnits, add_writer_units, escape_text, real,
    validate_write_options, write_file_footer, write_file_header,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RefRole {
    Item,
    Context,
    Style,
    Font,
    Pattern,
    Colour,
    Other,
}

struct PreparedStyleModel {
    colours: BTreeMap<u64, StyleColour>,
    surface_styles: BTreeMap<u64, SurfaceStyleRecord>,
    curve_styles: BTreeMap<u64, CurveStyleRecord>,
    point_styles: BTreeMap<u64, PointStyleRecord>,
    text_styles: BTreeMap<u64, TextStyleRecord>,
    fill_style_colours: BTreeMap<u64, u64>,
}

struct StyleWriter<'a> {
    options: &'a StepWriteOptions,
    external: &'a BTreeMap<u64, String>,
    rows: BTreeMap<u64, String>,
    roles: BTreeMap<u64, RefRole>,
    next_extra: u64,
    units: Option<WriterUnits>,
}

/// Writes a presentation metadata model as a deterministic standalone STEP
/// file using generated chains and placeholders for referenced entities outside
/// the model.
pub fn write_style_step(
    model: &MetadataModel,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    write_style_step_with_external(model, options, &BTreeMap::new())
}

/// Writes a presentation metadata model as a deterministic standalone STEP
/// file. `external` maps source entity ids to complete Part 21 entity bodies
/// (`KEYWORD(...)`, without `#id=` and `;`) for referenced non-style entities
/// such as styled targets, contexts and geometry.
pub fn write_style_step_with_external(
    model: &MetadataModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<String, WriteError> {
    let (_, rows) = style_rows_with_external(model, options, external)?;
    let mut out = String::new();
    write_file_header(&mut out, options, "ocad presentation style export");
    for (id, body) in &rows {
        let _ = writeln!(out, "#{id}={body};");
    }
    write_file_footer(&mut out);
    Ok(out)
}

fn style_rows_with_external(
    model: &MetadataModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<(BTreeSet<u64>, BTreeMap<u64, String>), WriteError> {
    if model_is_empty(model) {
        return Err(WriteError::Invalid("empty presentation style model"));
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
    let prepared = prepare_model(model, external)?;
    let base = model_max_id(model, &prepared).max(external.keys().copied().max().unwrap_or(0));
    let mut writer = StyleWriter {
        options,
        external,
        rows: BTreeMap::new(),
        roles: BTreeMap::new(),
        next_extra: base + 1,
        units: None,
    };
    writer.emit_records(model, &prepared)?;
    let defined = writer.rows.keys().copied().collect();
    let rows = writer.finish_rows()?;
    Ok((defined, rows))
}

pub(crate) fn style_entities_with_external(
    model: &MetadataModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<BTreeMap<u64, String>, WriteError> {
    let (defined, rows) = style_rows_with_external(model, options, external)?;
    let mut out = BTreeMap::new();
    for (id, body) in rows {
        if defined.contains(&id) || !external.contains_key(&id) {
            out.insert(id, body);
        }
    }
    Ok(out)
}

fn model_is_empty(model: &MetadataModel) -> bool {
    model.style_colours.is_empty()
        && model.style_assignments.is_empty()
        && model.surface_styles.is_empty()
        && model.curve_styles.is_empty()
        && model.point_styles.is_empty()
        && model.text_styles.is_empty()
        && model.styled_items.is_empty()
        && model.layers.is_empty()
        && model.curve_style_fonts.is_empty()
        && model.curve_style_font_patterns.is_empty()
        && model.externally_defined_text_fonts.is_empty()
        && model.presented_items.is_empty()
        && model.applied_presented_items.is_empty()
        && model.presentation_views.is_empty()
        && model.surface_texture_representations.is_empty()
        && model.presentation_representations.is_empty()
        && model.presentation_relationships.is_empty()
        && model.pre_defined_items.is_empty()
        && model.context_dependent_invisibilities.is_empty()
        && model.area_in_sets.is_empty()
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

fn bump_colour(max: &mut u64, colour: &Option<StyleColour>) {
    if let Some(colour) = colour {
        bump(max, colour.entity);
    }
}

fn bump_curve(max: &mut u64, curve: &CurveStyleRecord) {
    bump(max, curve.id);
    bump_opt(max, curve.font);
    bump_colour(max, &curve.colour);
}

fn bump_surface(max: &mut u64, surface: &SurfaceStyleRecord) {
    bump(max, surface.id);
    bump_colour(max, &surface.fill);
    bump_colour(max, &surface.rendering);
    if let Some(curve) = &surface.boundary {
        bump_curve(max, curve);
    }
    if let Some(curve) = &surface.parameter_line {
        bump_curve(max, curve);
    }
}

fn bump_point(max: &mut u64, point: &PointStyleRecord) {
    bump(max, point.id);
    bump_colour(max, &point.colour);
}

fn bump_text(max: &mut u64, text: &TextStyleRecord) {
    bump(max, text.id);
    bump_colour(max, &text.colour);
}

fn model_max_id(model: &MetadataModel, prepared: &PreparedStyleModel) -> u64 {
    let mut max = 0u64;
    for (id, colour) in &prepared.colours {
        bump(&mut max, *id);
        bump(&mut max, colour.entity);
    }
    for assignment in &model.style_assignments {
        bump(&mut max, assignment.id);
        bump_opt(&mut max, assignment.context);
        for &style in &assignment.styles {
            bump(&mut max, style);
        }
    }
    for surface in prepared.surface_styles.values() {
        bump_surface(&mut max, surface);
    }
    for curve in prepared.curve_styles.values() {
        bump_curve(&mut max, curve);
    }
    for point in prepared.point_styles.values() {
        bump_point(&mut max, point);
    }
    for text in prepared.text_styles.values() {
        bump_text(&mut max, text);
    }
    for styled in &model.styled_items {
        bump(&mut max, styled.id);
        bump(&mut max, styled.item);
        bump_opt(&mut max, styled.colour);
        bump_opt(&mut max, styled.over_riding_item);
        for &style in &styled.styles {
            bump(&mut max, style);
        }
        for surface in &styled.surface_styles {
            bump_surface(&mut max, surface);
        }
        for curve in &styled.curve_styles {
            bump_curve(&mut max, curve);
        }
        for point in &styled.point_styles {
            bump_point(&mut max, point);
        }
        for text in &styled.text_styles {
            bump_text(&mut max, text);
        }
    }
    for font in &model.curve_style_fonts {
        bump(&mut max, font.id);
        for &pattern in &font.patterns {
            bump(&mut max, pattern);
        }
    }
    for pattern in &model.curve_style_font_patterns {
        bump(&mut max, pattern.id);
    }
    for font in &model.externally_defined_text_fonts {
        bump(&mut max, font.id);
        bump_opt(&mut max, font.source);
    }
    for record in &model.presented_items {
        bump(&mut max, record.id);
        bump_opt(&mut max, record.presentation);
        bump_opt(&mut max, record.item);
    }
    for record in &model.applied_presented_items {
        bump(&mut max, record.id);
        for &item in &record.items {
            bump(&mut max, item);
        }
    }
    for record in &model.presentation_views {
        bump(&mut max, record.id);
        bump_opt(&mut max, record.context);
        for &item in &record.items {
            bump(&mut max, item);
        }
    }
    for record in &model.surface_texture_representations {
        bump(&mut max, record.id);
        bump_opt(&mut max, record.context);
        for &item in &record.items {
            bump(&mut max, item);
        }
    }
    for record in &model.presentation_representations {
        bump(&mut max, record.id);
        bump_opt(&mut max, record.context);
        for &item in &record.items {
            bump(&mut max, item);
        }
    }
    for record in &model.presentation_relationships {
        bump(&mut max, record.id);
        bump_opt(&mut max, record.rep_1);
        bump_opt(&mut max, record.rep_2);
    }
    for record in &model.pre_defined_items {
        bump(&mut max, record.entity_id);
    }
    for record in &model.area_in_sets {
        bump(&mut max, record.entity_id);
        bump_opt(&mut max, record.area);
        bump_opt(&mut max, record.in_set);
    }
    for record in &model.context_dependent_invisibilities {
        bump(&mut max, record.entity_id);
        bump_opt(&mut max, record.presentation_context);
        for &item in &record.items {
            bump(&mut max, item);
        }
    }
    for layer in &model.layers {
        bump(&mut max, layer.id);
        for &item in &layer.items {
            bump(&mut max, item);
        }
    }
    for &id in prepared.fill_style_colours.keys() {
        bump(&mut max, id);
    }
    for &colour in prepared.fill_style_colours.values() {
        bump(&mut max, colour);
    }
    max
}

fn insert_curve(map: &mut BTreeMap<u64, CurveStyleRecord>, curve: &CurveStyleRecord) {
    map.entry(curve.id).or_insert_with(|| curve.clone());
}

fn insert_point(map: &mut BTreeMap<u64, PointStyleRecord>, point: &PointStyleRecord) {
    map.entry(point.id).or_insert_with(|| point.clone());
}

fn insert_text(map: &mut BTreeMap<u64, TextStyleRecord>, text: &TextStyleRecord) {
    map.entry(text.id).or_insert_with(|| text.clone());
}

fn insert_colour(map: &mut BTreeMap<u64, StyleColour>, colour: &Option<StyleColour>) {
    if let Some(colour) = colour {
        map.entry(colour.entity).or_insert_with(|| colour.clone());
    }
}

fn insert_surface(
    map: &mut BTreeMap<u64, SurfaceStyleRecord>,
    colours: &mut BTreeMap<u64, StyleColour>,
    curves: &mut BTreeMap<u64, CurveStyleRecord>,
    surface: &SurfaceStyleRecord,
) {
    insert_colour(colours, &surface.fill);
    insert_colour(colours, &surface.rendering);
    if let Some(curve) = &surface.boundary {
        insert_colour(colours, &curve.colour);
        insert_curve(curves, curve);
    }
    if let Some(curve) = &surface.parameter_line {
        insert_colour(colours, &curve.colour);
        insert_curve(curves, curve);
    }
    map.entry(surface.id).or_insert_with(|| surface.clone());
}

fn prepare_model(
    model: &MetadataModel,
    external: &BTreeMap<u64, String>,
) -> Result<PreparedStyleModel, WriteError> {
    let mut colours = model.style_colours.clone();
    let mut surface_styles = BTreeMap::new();
    let mut curve_styles = BTreeMap::new();
    let mut point_styles = BTreeMap::new();
    let mut text_styles = BTreeMap::new();

    for surface in &model.surface_styles {
        insert_surface(
            &mut surface_styles,
            &mut colours,
            &mut curve_styles,
            surface,
        );
    }
    for curve in &model.curve_styles {
        insert_colour(&mut colours, &curve.colour);
        insert_curve(&mut curve_styles, curve);
    }
    for point in &model.point_styles {
        insert_colour(&mut colours, &point.colour);
        insert_point(&mut point_styles, point);
    }
    for text in &model.text_styles {
        insert_colour(&mut colours, &text.colour);
        insert_text(&mut text_styles, text);
    }
    for styled in &model.styled_items {
        for surface in &styled.surface_styles {
            insert_surface(
                &mut surface_styles,
                &mut colours,
                &mut curve_styles,
                surface,
            );
        }
        for curve in &styled.curve_styles {
            insert_colour(&mut colours, &curve.colour);
            insert_curve(&mut curve_styles, curve);
        }
        for point in &styled.point_styles {
            insert_colour(&mut colours, &point.colour);
            insert_point(&mut point_styles, point);
        }
        for text in &styled.text_styles {
            insert_colour(&mut colours, &text.colour);
            insert_text(&mut text_styles, text);
        }
    }
    for assignment in &model.style_assignments {
        if assignment.id == 0 {
            return Err(WriteError::Invalid(
                "presentation style assignment id is zero",
            ));
        }
        for &style in &assignment.styles {
            if style == 0 {
                return Err(WriteError::Invalid("presentation style reference is zero"));
            }
        }
    }
    for &id in colours.keys() {
        if id == 0 {
            return Err(WriteError::Invalid("style colour id is zero"));
        }
    }
    if colours.values().any(|colour| {
        !colour.pre_defined
            && colour
                .rgb
                .is_none_or(|rgb| rgb.iter().any(|v| !v.is_finite()))
    }) {
        return Err(WriteError::Invalid("style colour has invalid rgb"));
    }

    let mut known_styles: BTreeSet<u64> = BTreeSet::new();
    known_styles.extend(surface_styles.keys().copied());
    known_styles.extend(curve_styles.keys().copied());
    known_styles.extend(point_styles.keys().copied());
    known_styles.extend(text_styles.keys().copied());
    known_styles.extend(colours.values().map(|colour| colour.entity));
    for assignment in &model.style_assignments {
        known_styles.insert(assignment.id);
    }
    let assignment_map: BTreeMap<u64, &PresentationStyleAssignmentRecord> = model
        .style_assignments
        .iter()
        .map(|assignment| (assignment.id, assignment))
        .collect();
    let mut fill_style_colours = BTreeMap::new();
    for styled in &model.styled_items {
        let Some(colour) = styled.colour else {
            continue;
        };
        let mut unresolved = Vec::new();
        for &style in &styled.styles {
            if let Some(assignment) = assignment_map.get(&style) {
                unresolved.extend(
                    assignment
                        .styles
                        .iter()
                        .copied()
                        .filter(|reference| !known_styles.contains(reference)),
                );
            } else if !known_styles.contains(&style) {
                unresolved.push(style);
            }
        }
        for style in unresolved {
            if !external.contains_key(&style) {
                fill_style_colours.entry(style).or_insert(colour);
            }
        }
    }
    Ok(PreparedStyleModel {
        colours,
        surface_styles,
        curve_styles,
        point_styles,
        text_styles,
        fill_style_colours,
    })
}

impl StyleWriter<'_> {
    fn put(&mut self, id: u64, body: String) -> Result<(), WriteError> {
        if id == 0 {
            return Err(WriteError::Invalid("presentation entity id is zero"));
        }
        if self.rows.contains_key(&id) {
            return Err(WriteError::Invalid(
                "duplicate presentation entity id in model",
            ));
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

    fn reference(&mut self, id: u64, role: RefRole) -> Result<String, WriteError> {
        if id == 0 {
            return Err(WriteError::Invalid("reference id is zero"));
        }
        self.roles.entry(id).or_insert(role);
        Ok(format!("#{id}"))
    }

    fn reference_list(&mut self, ids: &[u64], role: RefRole) -> Result<String, WriteError> {
        let mut refs = Vec::with_capacity(ids.len());
        for &id in ids {
            refs.push(self.reference(id, role)?);
        }
        Ok(format!("({})", refs.join(",")))
    }

    fn typed_length(&self, value: Option<f64>) -> Result<String, WriteError> {
        match value {
            Some(value) => Ok(format!("POSITIVE_LENGTH_MEASURE({})", real(value)?)),
            None => Ok("$".into()),
        }
    }

    fn emit_records(
        &mut self,
        model: &MetadataModel,
        prepared: &PreparedStyleModel,
    ) -> Result<(), WriteError> {
        self.emit_colours(prepared)?;
        self.emit_assignments(&model.style_assignments)?;
        self.emit_curve_records(model, prepared)?;
        self.emit_point_styles(prepared)?;
        self.emit_text_styles(prepared)?;
        self.emit_surface_styles(prepared)?;
        self.emit_presentation_records(model)?;
        self.emit_styled_items(&model.styled_items)?;
        self.emit_layers(model)?;
        self.emit_context_dependent_invisibilities(model)?;
        self.emit_area_in_sets(model)?;
        self.emit_fill_style_fallbacks(prepared)?;
        Ok(())
    }

    fn emit_colours(&mut self, prepared: &PreparedStyleModel) -> Result<(), WriteError> {
        for (id, colour) in &prepared.colours {
            let name = escape_text(&colour.name);
            let body = if colour.pre_defined {
                let keyword = match colour.keyword.as_str() {
                    "pre_defined_colour" => "PRE_DEFINED_COLOUR",
                    _ => "DRAUGHTING_PRE_DEFINED_COLOUR",
                };
                format!("{keyword}('{}')", name)
            } else {
                let rgb = colour
                    .rgb
                    .ok_or(WriteError::Invalid("style colour missing rgb"))?;
                format!(
                    "COLOUR_RGB('{name}',{},{},{})",
                    real(rgb[0])?,
                    real(rgb[1])?,
                    real(rgb[2])?
                )
            };
            self.put(*id, body)?;
        }
        Ok(())
    }

    fn emit_assignments(
        &mut self,
        assignments: &[PresentationStyleAssignmentRecord],
    ) -> Result<(), WriteError> {
        for assignment in assignments {
            let styles = self.reference_list(&assignment.styles, RefRole::Style)?;
            let body = if assignment.by_context {
                let context = match assignment.context {
                    Some(context) => self.reference(context, RefRole::Context)?,
                    None => "$".into(),
                };
                format!("PRESENTATION_STYLE_BY_CONTEXT({styles},{context})")
            } else {
                format!("PRESENTATION_STYLE_ASSIGNMENT({styles})")
            };
            self.put(assignment.id, body)?;
        }
        Ok(())
    }

    fn emit_curve_records(
        &mut self,
        model: &MetadataModel,
        prepared: &PreparedStyleModel,
    ) -> Result<(), WriteError> {
        for pattern in &model.curve_style_font_patterns {
            let visible = match pattern.visible_length {
                Some(value) => real(value)?,
                None => "$".into(),
            };
            let invisible = match pattern.invisible_length {
                Some(value) => real(value)?,
                None => "$".into(),
            };
            self.put(
                pattern.id,
                format!("CURVE_STYLE_FONT_PATTERN({visible},{invisible})"),
            )?;
        }
        for font in &model.curve_style_fonts {
            let styles = self.reference_list(&font.patterns, RefRole::Pattern)?;
            self.put(
                font.id,
                format!("CURVE_STYLE_FONT('{}',{styles})", escape_text(&font.name)),
            )?;
        }
        for (id, curve) in &prepared.curve_styles {
            let font = match curve.font {
                Some(font) => self.reference(font, RefRole::Font)?,
                None => "$".into(),
            };
            let width = self.typed_length(curve.width)?;
            let colour = match &curve.colour {
                Some(colour) => self.reference(colour.entity, RefRole::Colour)?,
                None => "$".into(),
            };
            self.put(
                *id,
                format!(
                    "CURVE_STYLE('{}',{font},{width},{colour})",
                    escape_text(&curve.name)
                ),
            )?;
        }
        Ok(())
    }

    fn emit_point_styles(&mut self, prepared: &PreparedStyleModel) -> Result<(), WriteError> {
        for (id, point) in &prepared.point_styles {
            let marker = match &point.marker {
                Some(marker) => {
                    let body =
                        format!("PRE_DEFINED_POINT_MARKER_SYMBOL('{}')", escape_text(marker));
                    format!("#{}", self.alloc_extra(body))
                }
                None => "$".into(),
            };
            let size = self.typed_length(point.size)?;
            let colour = match &point.colour {
                Some(colour) => self.reference(colour.entity, RefRole::Colour)?,
                None => "$".into(),
            };
            self.put(
                *id,
                format!(
                    "POINT_STYLE('{}',{marker},{size},{colour})",
                    escape_text(&point.name)
                ),
            )?;
        }
        Ok(())
    }

    fn emit_text_styles(&mut self, prepared: &PreparedStyleModel) -> Result<(), WriteError> {
        for (id, text) in &prepared.text_styles {
            let appearance = match &text.colour {
                Some(colour) => {
                    let colour_ref = self.reference(colour.entity, RefRole::Colour)?;
                    let body = format!("TEXT_STYLE_FOR_DEFINED_FONT({colour_ref})");
                    format!("#{}", self.alloc_extra(body))
                }
                None => "$".into(),
            };
            let body = if text.box_characteristics.is_empty() {
                format!("TEXT_STYLE('{}',{appearance})", escape_text(&text.name))
            } else {
                for token in &text.box_characteristics {
                    validate_token(token, "text box characteristic")?;
                }
                format!(
                    "TEXT_STYLE_WITH_BOX_CHARACTERISTICS('{}',{appearance},({}))",
                    escape_text(&text.name),
                    text.box_characteristics.join(",")
                )
            };
            self.put(*id, body)?;
        }
        Ok(())
    }

    fn emit_surface_styles(&mut self, prepared: &PreparedStyleModel) -> Result<(), WriteError> {
        for (id, surface) in &prepared.surface_styles {
            let side_style_id = self.surface_side_style(surface)?;
            let side = match surface.side {
                SurfaceSide::Positive => "POSITIVE",
                SurfaceSide::Negative => "NEGATIVE",
                SurfaceSide::Both => "BOTH",
            };
            self.put(
                *id,
                format!("SURFACE_STYLE_USAGE(.{side}.,#{side_style_id})"),
            )?;
        }
        Ok(())
    }

    fn surface_side_style(&mut self, surface: &SurfaceStyleRecord) -> Result<u64, WriteError> {
        let mut items = Vec::new();
        if let Some(fill) = &surface.fill {
            let colour = self.reference(fill.entity, RefRole::Colour)?;
            let style_colour = self.alloc_extra(format!("FILL_AREA_STYLE_COLOUR('',{colour})"));
            let fill_style = self.alloc_extra(format!("FILL_AREA_STYLE('',(#{style_colour}))"));
            let fill_area = self.alloc_extra(format!("SURFACE_STYLE_FILL_AREA(#{fill_style})"));
            items.push(fill_area);
        }
        if let Some(rendering) = &surface.rendering {
            let colour = self.reference(rendering.entity, RefRole::Colour)?;
            let mode = surface
                .rendering_mode
                .as_deref()
                .unwrap_or("NORMAL_SHADING");
            validate_token(mode, "surface rendering mode")?;
            let rendering_id = if let Some(transparency) = surface.transparency {
                let value = real(transparency)?;
                let transparent = self.alloc_extra(format!("SURFACE_STYLE_TRANSPARENT({value})"));
                self.alloc_extra(format!(
                    "SURFACE_STYLE_RENDERING_WITH_PROPERTIES(.{mode}.,{colour},(#{transparent}))"
                ))
            } else {
                self.alloc_extra(format!("SURFACE_STYLE_RENDERING(.{mode}.,{colour})"))
            };
            items.push(rendering_id);
        } else if let Some(transparency) = surface.transparency {
            let value = real(transparency)?;
            items.push(self.alloc_extra(format!("SURFACE_STYLE_TRANSPARENT({value})")));
        }
        if let Some(boundary) = &surface.boundary {
            let curve = self.reference(boundary.id, RefRole::Style)?;
            let boundary_id = self.alloc_extra(format!("SURFACE_STYLE_BOUNDARY({curve})"));
            items.push(boundary_id);
        }
        if let Some(parameter_line) = &surface.parameter_line {
            for token in &surface.parameter_line_counts {
                validate_token(token, "parameter line direction count")?;
            }
            let curve = self.reference(parameter_line.id, RefRole::Style)?;
            let parameter_id = self.alloc_extra(format!(
                "SURFACE_STYLE_PARAMETER_LINE({curve},({}))",
                surface.parameter_line_counts.join(",")
            ));
            items.push(parameter_id);
        }
        let list = items
            .iter()
            .map(|id| format!("#{id}"))
            .collect::<Vec<_>>()
            .join(",");
        Ok(self.alloc_extra(format!("SURFACE_SIDE_STYLE('',({list}))")))
    }

    fn emit_presentation_records(&mut self, model: &MetadataModel) -> Result<(), WriteError> {
        for font in &model.externally_defined_text_fonts {
            let source = match font.source {
                Some(source) => self.reference(source, RefRole::Other)?,
                None => "$".into(),
            };
            self.put(
                font.id,
                format!(
                    "EXTERNALLY_DEFINED_TEXT_FONT(IDENTIFIER('{}'),{source})",
                    escape_text(&font.name)
                ),
            )?;
        }
        for record in &model.presented_items {
            let presentation = match record.presentation {
                Some(presentation) => self.reference(presentation, RefRole::Other)?,
                None => "$".into(),
            };
            let item = match record.item {
                Some(item) => self.reference(item, RefRole::Other)?,
                None => "$".into(),
            };
            self.put(
                record.id,
                format!("PRESENTED_ITEM_REPRESENTATION({presentation},{item})"),
            )?;
        }
        for record in &model.applied_presented_items {
            let items = self.reference_list(&record.items, RefRole::Item)?;
            self.put(record.id, format!("APPLIED_PRESENTED_ITEM({items})"))?;
        }
        for record in &model.presentation_views {
            let items = self.reference_list(&record.items, RefRole::Item)?;
            let context = match record.context {
                Some(context) => self.reference(context, RefRole::Context)?,
                None => "$".into(),
            };
            self.put(
                record.id,
                format!(
                    "PRESENTATION_VIEW('{}',{items},{context})",
                    escape_text(&record.name)
                ),
            )?;
        }
        for record in &model.surface_texture_representations {
            let items = self.reference_list(&record.items, RefRole::Item)?;
            let context = match record.context {
                Some(context) => self.reference(context, RefRole::Context)?,
                None => "$".into(),
            };
            self.put(
                record.id,
                format!(
                    "SURFACE_TEXTURE_REPRESENTATION('{}',{items},{context})",
                    escape_text(&record.name)
                ),
            )?;
        }
        for record in &model.presentation_representations {
            let items = self.reference_list(&record.items, RefRole::Item)?;
            let context = match record.context {
                Some(context) => self.reference(context, RefRole::Context)?,
                None => "$".into(),
            };
            let name = format!("'{}'", escape_text(&record.name));
            let keyword = match record.keyword.as_str() {
                "mechanical_design_geometric_presentation_representation" => {
                    "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION"
                }
                "mechanical_design_geometric_presentation_area" => {
                    "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_AREA"
                }
                "draughting_model" => "DRAUGHTING_MODEL",
                "presentation_representation" => "PRESENTATION_REPRESENTATION",
                other => {
                    self.put(
                        record.id,
                        format!("{}({name},{items},{context})", other.to_ascii_uppercase()),
                    )?;
                    continue;
                }
            };
            self.put(record.id, format!("{keyword}({name},{items},{context})"))?;
        }
        for record in &model.pre_defined_items {
            self.put(
                record.entity_id,
                format!("PRE_DEFINED_ITEM('{}')", escape_text(&record.name)),
            )?;
        }
        for record in &model.presentation_relationships {
            let rep_1 = match record.rep_1 {
                Some(rep_1) => self.reference(rep_1, RefRole::Other)?,
                None => "$".into(),
            };
            let rep_2 = match record.rep_2 {
                Some(rep_2) => self.reference(rep_2, RefRole::Other)?,
                None => "$".into(),
            };
            self.put(
                record.id,
                format!(
                    "MECHANICAL_DESIGN_AND_DRAUGHTING_RELATIONSHIP('{}','{}',{rep_1},{rep_2})",
                    escape_text(&record.name),
                    escape_text(&record.description)
                ),
            )?;
        }
        Ok(())
    }

    fn emit_styled_items(&mut self, styled_items: &[StyledItemRecord]) -> Result<(), WriteError> {
        for styled in styled_items {
            let styles = self.reference_list(&styled.styles, RefRole::Style)?;
            let item = self.reference(styled.item, RefRole::Item)?;
            let body = if !styled.style_context.is_empty() {
                let over = match styled.over_riding_item {
                    Some(over) => self.reference(over, RefRole::Style)?,
                    None => "$".into(),
                };
                let contexts = self.reference_list(&styled.style_context, RefRole::Other)?;
                format!(
                    "CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM('{}',{styles},{item},{over},{contexts})",
                    escape_text(&styled.name)
                )
            } else if styled.over_riding {
                let over = match styled.over_riding_item {
                    Some(over) => self.reference(over, RefRole::Style)?,
                    None => "$".into(),
                };
                format!(
                    "OVER_RIDING_STYLED_ITEM('{}',{styles},{item},{over})",
                    escape_text(&styled.name)
                )
            } else {
                format!(
                    "STYLED_ITEM('{}',{styles},{item})",
                    escape_text(&styled.name)
                )
            };
            self.put(styled.id, body)?;
        }
        Ok(())
    }

    fn emit_layers(&mut self, model: &MetadataModel) -> Result<(), WriteError> {
        let mut hidden = Vec::new();
        for layer in &model.layers {
            let items = self.reference_list(&layer.items, RefRole::Item)?;
            self.put(
                layer.id,
                format!(
                    "PRESENTATION_LAYER_ASSIGNMENT('{}','{}',{items})",
                    escape_text(&layer.name),
                    escape_text(&layer.description)
                ),
            )?;
            if !layer.visible {
                hidden.push(layer.id);
            }
        }
        hidden.extend(
            model
                .styled_items
                .iter()
                .filter(|styled| !styled.visible)
                .map(|styled| styled.id),
        );
        if !hidden.is_empty() {
            hidden.sort_unstable();
            let items = hidden
                .iter()
                .map(|id| format!("#{id}"))
                .collect::<Vec<_>>()
                .join(",");
            self.alloc_extra(format!("INVISIBILITY(({items}))"));
        }
        Ok(())
    }

    fn emit_context_dependent_invisibilities(
        &mut self,
        model: &MetadataModel,
    ) -> Result<(), WriteError> {
        for record in &model.context_dependent_invisibilities {
            let items = self.reference_list(&record.items, RefRole::Item)?;
            let context = match record.presentation_context {
                Some(context) => self.reference(context, RefRole::Context)?,
                None => "$".into(),
            };
            self.put(
                record.entity_id,
                format!("CONTEXT_DEPENDENT_INVISIBILITY({items},{context})"),
            )?;
        }
        Ok(())
    }

    fn emit_area_in_sets(&mut self, model: &MetadataModel) -> Result<(), WriteError> {
        for record in &model.area_in_sets {
            let area = match record.area {
                Some(area) => self.reference(area, RefRole::Other)?,
                None => "$".into(),
            };
            let in_set = match record.in_set {
                Some(in_set) => self.reference(in_set, RefRole::Other)?,
                None => "$".into(),
            };
            self.put(record.entity_id, format!("AREA_IN_SET({area},{in_set})"))?;
        }
        Ok(())
    }

    fn emit_fill_style_fallbacks(
        &mut self,
        prepared: &PreparedStyleModel,
    ) -> Result<(), WriteError> {
        for (&style_id, &colour_id) in &prepared.fill_style_colours {
            if self.rows.contains_key(&style_id) || self.external.contains_key(&style_id) {
                continue;
            }
            let colour = self.reference(colour_id, RefRole::Colour)?;
            let style_colour = self.alloc_extra(format!("FILL_AREA_STYLE_COLOUR('',{colour})"));
            self.put(style_id, format!("FILL_AREA_STYLE('',(#{style_colour}))"))?;
        }
        Ok(())
    }

    fn finish_rows(mut self) -> Result<BTreeMap<u64, String>, WriteError> {
        let external_ids: Vec<(u64, RefRole)> = self
            .roles
            .iter()
            .filter(|(id, _)| !self.rows.contains_key(id))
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
        Ok(match role {
            RefRole::Item => "CARTESIAN_POINT('',(0.,0.,0.))".into(),
            RefRole::Context => self.context_body()?,
            RefRole::Style => "FILL_AREA_STYLE('',())".into(),
            RefRole::Font => "DRAUGHTING_PRE_DEFINED_CURVE_FONT('continuous')".into(),
            RefRole::Pattern => "CURVE_STYLE_FONT_PATTERN(1.,1.)".into(),
            RefRole::Colour => "COLOUR_RGB('',0.,0.,0.)".into(),
            RefRole::Other => "REPRESENTATION_ITEM('')".into(),
        })
    }

    fn context_body(&mut self) -> Result<String, WriteError> {
        if self.units.is_none() {
            let units = add_writer_units(self.options, 1e-6, |text| self.alloc_extra(text))?;
            self.units = Some(units);
        }
        let units = self.units.ok_or(WriteError::Invalid("missing units"))?;
        Ok(format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{},#{},#{})) REPRESENTATION_CONTEXT('',''))",
            units.uncertainty, units.length, units.angle, units.solid_angle
        ))
    }
}

fn validate_token(token: &str, what: &'static str) -> Result<(), WriteError> {
    if token.is_empty()
        || token
            .chars()
            .any(|ch| ch == '\0' || ch == '\n' || ch == '\r' || ch == ';')
    {
        return Err(WriteError::Invalid(what));
    }
    Ok(())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    const STYLE_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('base',#4);\n\
#6=ADVANCED_FACE('face',(),#5,.T.);\n\
#8=DRAUGHTING_PRE_DEFINED_COLOUR('green');\n\
#10=DRAUGHTING_PRE_DEFINED_CURVE_FONT('continuous');\n\
#11=CURVE_STYLE_FONT_PATTERN(0.25,0.125);\n\
#12=CURVE_STYLE_FONT('dash',(#11));\n\
#14=CURVE_STYLE('edge',#12,POSITIVE_LENGTH_MEASURE(0.5),#8);\n\
#15=SURFACE_STYLE_BOUNDARY(#14);\n\
#16=SURFACE_STYLE_PARAMETER_LINE(#14,(U_DIRECTION_COUNT(5),V_DIRECTION_COUNT(5)));\n\
#17=SURFACE_SIDE_STYLE('',(#15,#16));\n\
#18=SURFACE_STYLE_USAGE(.POSITIVE.,#17);\n\
#20=PRE_DEFINED_POINT_MARKER_SYMBOL('dot');\n\
#21=POINT_STYLE('marker',#20,POSITIVE_LENGTH_MEASURE(0.35),#8);\n\
#22=TEXT_STYLE_FOR_DEFINED_FONT(#8);\n\
#23=TEXT_STYLE_WITH_BOX_CHARACTERISTICS('text style',#22,(BOX_HEIGHT(3.0),BOX_WIDTH(4.0)));\n\
#24=EXTERNALLY_DEFINED_TEXT_FONT(IDENTIFIER('ROMANS.SHX'),#12);\n\
#25=PRESENTED_ITEM_REPRESENTATION(#27,#26);\n\
#26=APPLIED_PRESENTED_ITEM((#6));\n\
#27=PRESENTATION_VIEW('main_view',(#6),#4);\n\
#28=SURFACE_TEXTURE_REPRESENTATION('tex',(#6),#4);\n\
#30=PRESENTATION_STYLE_ASSIGNMENT((#18,#21,#23));\n\
#31=STYLED_ITEM('all',(#30),#6);\n\
#32=PRESENTATION_LAYER_ASSIGNMENT('L1','visible',(#6));\n\
#33=PRESENTATION_LAYER_ASSIGNMENT('L2','hidden',(#6));\n\
#34=INVISIBILITY((#33));\n\
#36=SURFACE_STYLE_TRANSPARENT(0.25);\n\
#37=SURFACE_STYLE_RENDERING_WITH_PROPERTIES(.CONSTANT_SHADING.,#8,(#36));\n\
#38=COLOUR_RGB('ink',0.1,0.2,0.3);\n\
#39=CURVE_STYLE('curve',$,POSITIVE_LENGTH_MEASURE(0.25),#38);\n\
#40=SURFACE_SIDE_STYLE('',(#37));\n\
#41=SURFACE_STYLE_USAGE(.BOTH.,#40);\n\
#42=PRESENTATION_STYLE_BY_CONTEXT((#41,#39),#6);\n\
#43=STYLED_ITEM('context',(#42),#6);\n\
#44=OVER_RIDING_STYLED_ITEM('override',(#30),#6,#31);\n\
#45=MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('md',(#31,#43,#44),#4);\n\
#51=MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_AREA('area',(#6),#4);\n\
#46=MECHANICAL_DESIGN_AND_DRAUGHTING_RELATIONSHIP('rel','desc',#45,#4);\n\
#47=STYLED_ITEM('hidden',(#30),#6);\n\
#48=INVISIBILITY((#47));\n\
#49=CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM('ctx',(#30),#6,#31,(#6));\n\
#50=INVISIBILITY((#49));\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn style_writer_roundtrips_presentation_records() {
        let file = parse_text(STYLE_FIXTURE);
        let model = file.metadata();
        let text = write_style_step(model, &StepWriteOptions::default()).unwrap();
        let reread = parse_text(&text);
        let round = reread.metadata();

        assert_eq!(round.style_colours, model.style_colours);
        assert!(
            text.contains("SURFACE_STYLE_RENDERING_WITH_PROPERTIES(.CONSTANT_SHADING.,"),
            "rendering mode lost:\n{text}"
        );
        assert_eq!(round.style_assignments, model.style_assignments);
        assert_eq!(round.surface_styles, model.surface_styles);
        assert_eq!(round.curve_styles, model.curve_styles);
        assert_eq!(round.point_styles, model.point_styles);
        assert_eq!(round.text_styles, model.text_styles);
        assert_eq!(round.styled_items, model.styled_items);
        assert!(model.styled_items.iter().any(|styled| !styled.visible));
        assert!(round.hidden_items.contains(&6));
        assert_eq!(round.hidden_items, model.hidden_items);
        assert_eq!(round.layers, model.layers);
        assert_eq!(
            round.curve_style_font_patterns,
            model.curve_style_font_patterns
        );
        assert_eq!(round.curve_style_fonts, model.curve_style_fonts);
        assert_eq!(
            round.externally_defined_text_fonts,
            model.externally_defined_text_fonts
        );
        assert_eq!(round.presented_items, model.presented_items);
        assert_eq!(round.applied_presented_items, model.applied_presented_items);
        assert_eq!(round.presentation_views, model.presentation_views);
        assert_eq!(
            round.surface_texture_representations,
            model.surface_texture_representations
        );
        assert_eq!(
            round.presentation_representations,
            model.presentation_representations
        );
        assert!(
            text.contains("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_AREA('area',(#6),#4);"),
            "area keyword lost:\n{text}"
        );
        assert_eq!(
            round.presentation_relationships,
            model.presentation_relationships
        );
        assert_eq!(
            round.styled_items[0].surface_styles[0]
                .boundary
                .as_ref()
                .unwrap()
                .id,
            14
        );
        assert_eq!(
            round.styled_items[1].surface_styles[0].transparency,
            Some(0.25)
        );
        assert_eq!(reread.colour_of(6), file.colour_of(6));
    }

    #[test]
    fn style_writer_injects_external_entities() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COLOUR_RGB('red',1.,0.,0.);\n\
#2=STYLED_ITEM('part',(#3),#6);\n\
#3=PRESENTATION_STYLE_ASSIGNMENT((#4));\n\
#4=SURFACE_STYLE_USAGE(.BOTH.,#5);\n\
#5=SURFACE_SIDE_STYLE('',(#7));\n\
#7=SURFACE_STYLE_FILL_AREA(#8);\n\
#8=FILL_AREA_STYLE('',(#9));\n\
#9=FILL_AREA_STYLE_COLOUR('',#1);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let mut external = BTreeMap::new();
        external.insert(6, "ADVANCED_FACE('external',(),#10,.T.)".to_string());
        external.insert(10, "PLANE('',#11)".to_string());
        let text = write_style_step_with_external(
            file.metadata(),
            &StepWriteOptions::default(),
            &external,
        )
        .unwrap();
        assert!(text.contains("#6=ADVANCED_FACE('external',(),#10,.T.);"));
        let round = parse_text(&text);
        assert_eq!(round.item_name(6), Some("external"));
        assert_eq!(round.metadata().styled_items, file.metadata().styled_items);
    }

    #[test]
    fn style_writer_emits_direct_fill_fallback_and_validates_inputs() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COLOUR_RGB('red',1.,0.,0.);\n\
#2=STYLED_ITEM('',(#4),#6);\n\
#3=FILL_AREA_STYLE('',(#5));\n\
#4=PRESENTATION_STYLE_ASSIGNMENT((#3));\n\
#5=FILL_AREA_STYLE_COLOUR('',#1);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let model = file.metadata();
        let text = write_style_step(model, &StepWriteOptions::default()).unwrap();
        let round = parse_text(&text);
        assert_eq!(round.metadata().styled_items[0].colour, Some(1));
        assert_eq!(round.colour_of(6).unwrap().name, "red");

        let empty = MetadataModel::default();
        assert!(matches!(
            write_style_step(&empty, &StepWriteOptions::default()),
            Err(WriteError::Invalid("empty presentation style model"))
        ));
        let mut bad = model.clone();
        bad.layers.push(crate::metadata::LayerRecord {
            id: 6,
            name: "bad".into(),
            description: "bad".into(),
            items: vec![0],
            visible: true,
        });
        assert!(write_style_step(&bad, &StepWriteOptions::default()).is_err());
        let mut bad_token = model.clone();
        bad_token.text_styles.push(TextStyleRecord {
            id: 20,
            name: "bad".into(),
            colour: None,
            box_characteristics: vec!["BOX_HEIGHT(3);".into()],
        });
        assert!(write_style_step(&bad_token, &StepWriteOptions::default()).is_err());
    }
    #[test]
    fn pre_defined_items_and_colour_alias_round_trip() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=PRE_DEFINED_ITEM('grid');\n\
#2=PRE_DEFINED_COLOUR('red');\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let model = file.metadata();
        assert_eq!(model.pre_defined_items.len(), 1);
        assert_eq!(model.pre_defined_items[0].name, "grid");
        assert_eq!(model.style_colours.len(), 1);
        let colour = model.style_colours.get(&2).unwrap();
        assert!(colour.pre_defined);
        assert_eq!(colour.rgb, Some([1.0, 0.0, 0.0]));
        let text = write_style_step(model, &StepWriteOptions::default()).unwrap();
        assert!(text.contains("PRE_DEFINED_ITEM('grid');"));
        assert!(text.contains("PRE_DEFINED_COLOUR('red');"));
        let reread = parse_text(&text);
        let round = reread.metadata();
        assert_eq!(round.pre_defined_items, model.pre_defined_items);
        assert_eq!(round.style_colours, model.style_colours);
    }
    #[test]
    fn context_dependent_invisibility_round_trips_without_global_hiding() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CONTEXT_DEPENDENT_INVISIBILITY((#8),#5);\n\
#5=PRESENTATION_REPRESENTATION('ctx',(#8),$);\n\
#8=REPRESENTATION_ITEM('item');\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let model = file.metadata();
        assert_eq!(model.context_dependent_invisibilities.len(), 1);
        assert_eq!(model.context_dependent_invisibilities[0].items, vec![8]);
        assert_eq!(
            model.context_dependent_invisibilities[0].presentation_context,
            Some(5)
        );
        assert!(!model.hidden_items.contains(&8));
        let text = write_style_step(model, &StepWriteOptions::default()).unwrap();
        assert!(text.contains("CONTEXT_DEPENDENT_INVISIBILITY((#8),#5);"));
        let reread = parse_text(&text);
        let round = reread.metadata();
        assert_eq!(
            round.context_dependent_invisibilities,
            model.context_dependent_invisibilities
        );
        assert_eq!(
            round.presentation_representations,
            model.presentation_representations
        );
        assert!(!round.hidden_items.contains(&8));
    }
    #[test]
    fn area_in_set_round_trips_with_presentation_area() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=AREA_IN_SET(#5,#6);\n\
#5=MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_AREA('area',(#8),$);\n\
#6=PRESENTATION_SET();\n\
#8=REPRESENTATION_ITEM('item');\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let model = file.metadata();
        assert_eq!(model.area_in_sets.len(), 1);
        assert_eq!(model.area_in_sets[0].area, Some(5));
        assert_eq!(model.area_in_sets[0].in_set, Some(6));
        let text = write_style_step(model, &StepWriteOptions::default()).unwrap();
        assert!(text.contains("AREA_IN_SET(#5,#6);"), "{text}");
        let reread = parse_text(&text);
        let round = reread.metadata();
        assert_eq!(round.area_in_sets, model.area_in_sets);
        assert_eq!(
            round.presentation_representations,
            model.presentation_representations
        );
    }
}
