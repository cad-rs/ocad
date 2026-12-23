//! Annotation and drawing presentation records: draughting models, views,
//! callouts, annotation occurrences, text, symbols, leader lines and
//! associative links.
//!
//! The extraction follows the presentation chains: views resolve from
//! `CAMERA_MODEL_D3` through `VIEW_VOLUME` and
//! `PLANAR_BOX`; callouts decompose into annotation occurrences and their
//! styled items; text literals and composite text keep placement, alignment,
//! path and optional planar extent; symbols resolve their definition and
//! target placement; leader lines keep their point chains.

use std::collections::BTreeMap;

use nalgebra::{Point2, Point3, Vector2, Vector3};

use crate::access::{
    boolean_param, deep_list_references, entities_matching, enumeration_param, first_string,
    has_group, number_param, raw_string_param, reference_param, string_param, top_level_references,
};
use crate::geom::{MappedFile, tessellated_triangle_is_degenerate, triangle_strip_indices};
use crate::parser::{Entity, Param};

/// One draughting model or representation carrying annotation presentation.
#[derive(Debug, Clone, PartialEq)]
pub struct DraughtingModelRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Model name.
    pub name: Option<String>,
    /// Item references in model order.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
}

/// One geometric view definition over a draughting model.
#[derive(Debug, Clone, PartialEq)]
pub struct ModelViewRecord {
    /// Entity id.
    pub entity_id: u64,
    /// View name.
    pub name: Option<String>,
    /// View description.
    pub description: Option<String>,
    /// Camera model reference.
    pub camera: Option<u64>,
    /// Draughting model reference.
    pub model: Option<u64>,
    /// Whether the view is the default model geometric view.
    pub is_default: bool,
}

/// One camera model.
#[derive(Debug, Clone, PartialEq)]
pub struct CameraModelRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Camera name.
    pub name: Option<String>,
    /// View reference system placement reference.
    pub reference_system: Option<u64>,
    /// View volume reference.
    pub view_volume: Option<u64>,
}

/// One view volume.
#[derive(Debug, Clone, PartialEq)]
pub struct ViewVolumeRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Projection type token (`PARALLEL` / `CENTRAL`).
    pub projection: Option<String>,
    /// Projection point reference.
    pub projection_point: Option<u64>,
    /// View plane distance.
    pub view_plane_distance: Option<f64>,
    /// Front clipping plane distance.
    pub front_distance: Option<f64>,
    /// Whether front plane clipping is active.
    pub front_clipping: bool,
    /// Back clipping plane distance.
    pub back_distance: Option<f64>,
    /// Whether back plane clipping is active.
    pub back_clipping: bool,
    /// Whether side clipping is active.
    pub sides_clipping: bool,
    /// View window planar box reference.
    pub view_window: Option<u64>,
}

/// One planar box record (view window or annotation extent carrier).
#[derive(Debug, Clone, PartialEq)]
pub struct PlanarBoxRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Box name.
    pub name: Option<String>,
    /// Width in model units.
    pub width: Option<f64>,
    /// Height in model units.
    pub height: Option<f64>,
    /// Placement reference.
    pub placement: Option<u64>,
}

/// The callout subtype.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalloutKind {
    /// Plain `DRAUGHTING_CALLOUT`.
    Draughting,
    /// Leader-directed callout.
    LeaderDirected,
    /// Dimension-curve-directed callout.
    DimensionCurveDirected,
    /// Structured dimension callout.
    StructuredDimension,
}

/// One draughting callout: name, kind and content element references.
#[derive(Debug, Clone, PartialEq)]
pub struct CalloutRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Source keyword.
    pub keyword: String,
    /// Callout name.
    pub name: Option<String>,
    /// Callout subtype.
    pub kind: CalloutKind,
    /// Content element references.
    pub contents: Vec<u64>,
}

/// One callout relationship between two callouts.
#[derive(Debug, Clone, PartialEq)]
pub struct CalloutRelationshipRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Relationship name.
    pub name: Option<String>,
    /// Relationship description.
    pub description: Option<String>,
    /// Relating callout reference.
    pub relating: Option<u64>,
    /// Related callout reference.
    pub related: Option<u64>,
    /// Whether the record is a `DIMENSION_CALLOUT_RELATIONSHIP`.
    pub dimension: bool,
}

/// The annotation occurrence subtype.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OccurrenceKind {
    /// Plain annotation occurrence.
    Annotation,
    /// Text occurrence.
    Text,
    /// Curve occurrence.
    Curve,
    /// Symbol occurrence.
    Symbol,
    /// Placeholder occurrence.
    Placeholder,
    /// Placeholder occurrence carrying leader lines.
    PlaceholderWithLeaderLine,
    /// Tessellated annotation occurrence.
    Tessellated,
}

/// One annotation occurrence and its styled item.
#[derive(Debug, Clone, PartialEq)]
pub struct AnnotationOccurrenceRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Source keyword.
    pub keyword: String,
    /// Occurrence name.
    pub name: Option<String>,
    /// Occurrence subtype.
    pub kind: OccurrenceKind,
    /// Presentation style assignment references.
    pub styles: Vec<u64>,
    /// Styled item reference (curve, text literal, symbol or tessellated set).
    pub item: Option<u64>,
    /// Leader line references of placeholder occurrences.
    pub leaders: Vec<u64>,
    /// Other directly referenced items (terminator symbols etc.).
    pub related: Vec<u64>,
    /// Terminator, curve or placeholder role token.
    pub role: Option<String>,
    /// Placeholder scale value, when present.
    pub scale: Option<f64>,
}

/// One annotation fill area (`ANNOTATION_FILL_AREA`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AnnotationFillAreaRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Fill area name.
    pub name: Option<String>,
    /// Boundary curve/element references in written order.
    pub boundaries: Vec<u64>,
}

/// One annotation fill area occurrence (`ANNOTATION_FILL_AREA_OCCURRENCE`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AnnotationFillAreaOccurrenceRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Occurrence name.
    pub name: Option<String>,
    /// Presentation style assignment references.
    pub styles: Vec<u64>,
    /// Styled fill area item reference.
    pub item: Option<u64>,
    /// Fill style target geometric item reference.
    pub fill_style_target: Option<u64>,
}

/// One text literal.
#[derive(Debug, Clone, PartialEq)]
pub struct AnnotationTextRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Text literal name.
    pub name: Option<String>,
    /// Literal text content.
    pub literal: String,
    /// Placement reference.
    pub placement: Option<u64>,
    /// Alignment description.
    pub alignment: Option<String>,
    /// Text path token (`RIGHT` / `LEFT` / `UP` / `DOWN`).
    pub path: Option<String>,
    /// Font reference.
    pub font: Option<u64>,
    /// Planar extent `(width, height)` in model units, when present.
    pub extent: Option<(f64, f64)>,
}

/// One composite text grouping text literals.
#[derive(Debug, Clone, PartialEq)]
pub struct CompositeTextRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Composite text name.
    pub name: Option<String>,
    /// Text item references.
    pub texts: Vec<u64>,
    /// Planar extent `(width, height)` in model units, when present.
    pub extent: Option<(f64, f64)>,
}

/// One tessellated curve set: a coordinate table reference and the
/// polylines drawn over it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TessellatedCurveSetRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Item name.
    pub name: Option<String>,
    /// Referenced `COORDINATES_LIST`.
    pub coordinates: Option<u64>,
    /// Point chains as one-based indices into the coordinates list, kept as
    /// written in the file.
    pub curves: Vec<Vec<u32>>,
}

/// One tessellated geometric set, simple or repositioned.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TessellatedGeometricSetRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Set name.
    pub name: Option<String>,
    /// Referenced tessellated items (curve sets or surface sets).
    pub items: Vec<u64>,
    /// Placement reference of a repositioned set; `None` for a plain set.
    pub location: Option<u64>,
    /// Whether the record carries a `REPOSITIONED_TESSELLATED_ITEM` group.
    pub repositioned: bool,
}

/// One complex triangulated surface set: a coordinate table, normals,
/// point-index table and triangle strips/fans.
#[derive(Debug, Clone, PartialEq)]
pub struct ComplexTriangulatedSurfaceSetRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Item name.
    pub name: Option<String>,
    /// Referenced `COORDINATES_LIST`.
    pub coordinates: Option<u64>,
    /// Declared point-normal pair bound, when present.
    pub pnmax: Option<u32>,
    /// Surface normals, one per row.
    pub normals: Vec<[f64; 3]>,
    /// Point-index table as one-based indices into the coordinates list,
    /// kept as written in the file.
    pub point_index: Vec<u32>,
    /// Triangle strips as one-based indices, kept as written.
    pub triangle_strips: Vec<Vec<u32>>,
    /// Triangle fans as one-based indices, kept as written.
    pub triangle_fans: Vec<Vec<u32>>,
}

/// Resolved presentation geometry of one annotation occurrence.
#[derive(Debug, Clone, PartialEq)]
pub struct AnnotationGeometry {
    /// Owning annotation occurrence id.
    pub occurrence_id: u64,
    /// Polylines of tessellated curve sets, in world millimetres.
    pub curves: Vec<Vec<Point3<f64>>>,
    /// Triangles of complex triangulated surface sets, in world millimetres.
    pub triangles: Vec<[Point3<f64>; 3]>,
    /// Resolved leader-line polylines in world millimetres.
    pub leaders: Vec<Vec<Point3<f64>>>,
    /// Resolved text literals, in occurrence item order.
    pub texts: Vec<AnnotationTextGeometry>,
    /// Resolved annotation symbols, in occurrence item order.
    pub symbols: Vec<AnnotationSymbolGeometry>,
}

/// A resolved annotation placement: a 3D world frame or a 2D drawing frame.
#[derive(Debug, Clone, PartialEq)]
pub enum AnnotationPlacement {
    /// 3D placement with world coordinates in millimetres.
    ThreeD {
        /// Placement origin in millimetres.
        origin: Point3<f64>,
        /// Unit x direction.
        x_direction: Vector3<f64>,
        /// Unit y direction.
        y_direction: Vector3<f64>,
        /// Unit z direction.
        z_direction: Vector3<f64>,
    },
    /// 2D placement in its own annotation coordinate space, in file units
    /// as written.
    TwoD {
        /// Placement origin in the 2D coordinate space.
        origin: Point2<f64>,
        /// Unit x direction.
        x_direction: Vector2<f64>,
        /// Unit y direction.
        y_direction: Vector2<f64>,
    },
}

/// Resolved geometry and presentation hints of one text literal.
#[derive(Debug, Clone, PartialEq)]
pub struct AnnotationTextGeometry {
    /// `TEXT_LITERAL` entity id.
    pub entity_id: u64,
    /// Literal text content.
    pub literal: String,
    /// Resolved placement, when present.
    pub placement: Option<AnnotationPlacement>,
    /// Planar extent `(width, height)` in model units, when present.
    pub extent: Option<(f64, f64)>,
    /// Alignment description.
    pub alignment: Option<String>,
    /// Text path token (`RIGHT` / `LEFT` / `UP` / `DOWN`).
    pub path: Option<String>,
    /// Font reference.
    pub font: Option<u64>,
}

/// Resolved geometry and target parameters of one annotation symbol.
#[derive(Debug, Clone, PartialEq)]
pub struct AnnotationSymbolGeometry {
    /// Symbol entity id.
    pub entity_id: u64,
    /// Symbol subtype.
    pub kind: SymbolKind,
    /// Symbol name or pre-defined token.
    pub name: Option<String>,
    /// Referenced symbol definition.
    pub definition: Option<u64>,
    /// Referenced symbol target entity id.
    pub target: Option<u64>,
    /// Resolved target placement, when present.
    pub placement: Option<AnnotationPlacement>,
    /// Target width factor as written.
    pub size_x: Option<f64>,
    /// Target height factor as written.
    pub size_y: Option<f64>,
}

/// The annotation symbol subtype.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SymbolKind {
    /// `DEFINED_SYMBOL` with a definition and target.
    Defined,
    /// Pre-defined symbol name.
    PreDefined,
    /// Pre-defined marker name.
    PreDefinedMarker,
    /// Pre-defined point marker symbol.
    PreDefinedPointMarker,
    /// Pre-defined dimension symbol.
    PreDefinedDimension,
    /// Pre-defined terminator symbol.
    PreDefinedTerminator,
}

/// One annotation symbol definition.
#[derive(Debug, Clone, PartialEq)]
pub struct AnnotationSymbolRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Symbol name or pre-defined token.
    pub name: Option<String>,
    /// Symbol subtype.
    pub kind: SymbolKind,
    /// Symbol definition reference.
    pub definition: Option<u64>,
    /// Symbol target reference.
    pub target: Option<u64>,
}

/// One symbol target placement.
#[derive(Debug, Clone, PartialEq)]
pub struct SymbolTargetRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Target name.
    pub name: Option<String>,
    /// Placement reference.
    pub placement: Option<u64>,
    /// Target width factor.
    pub size_x: Option<f64>,
    /// Target height factor.
    pub size_y: Option<f64>,
}

/// One symbol colour record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SymbolColourRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Referenced colour entity.
    pub colour: u64,
}

/// One symbol style record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SymbolStyleRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Style name.
    pub name: Option<String>,
    /// Referenced symbol colour record.
    pub colour: Option<u64>,
}

/// The leader line subtype.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeaderKind {
    /// `ANNOTATION_TO_MODEL_LEADER_LINE`.
    AnnotationToModel,
    /// `AUXILIARY_LEADER_LINE`.
    Auxiliary,
}

/// One leader line point chain.
#[derive(Debug, Clone, PartialEq)]
pub struct LeaderLineRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Leader name.
    pub name: Option<String>,
    /// Leader subtype.
    pub kind: LeaderKind,
    /// Point references in path order.
    pub points: Vec<u64>,
    /// Optional target reference.
    pub target: Option<u64>,
}

/// The annotation association subtype.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AssociationKind {
    /// `ANNOTATION_OCCURRENCE_ASSOCIATIVITY`.
    OccurrenceAssociativity,
    /// `DIMENSION_TEXT_ASSOCIATIVITY`.
    DimensionText,
}

/// One annotation association record.
#[derive(Debug, Clone, PartialEq)]
pub struct AnnotationAssociationRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Association subtype.
    pub kind: AssociationKind,
    /// Association name.
    pub name: Option<String>,
    /// Association description.
    pub description: Option<String>,
    /// Relating item reference.
    pub relating: Option<u64>,
    /// Related item reference.
    pub related: Option<u64>,
    /// Literal text carried by dimension-text associativity.
    pub literal: Option<String>,
    /// Placement reference carried by dimension-text associativity.
    pub placement: Option<u64>,
    /// Alignment description carried by dimension-text associativity.
    pub alignment: Option<String>,
    /// Text path token carried by dimension-text associativity.
    pub path: Option<String>,
    /// Font reference carried by dimension-text associativity.
    pub font: Option<u64>,
    /// Additional references (representation map, curve).
    pub references: Vec<u64>,
}

/// One pre-defined font record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AnnotationFontRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Lowercase source keyword.
    pub keyword: String,
    /// Font name.
    pub name: Option<String>,
    /// Whether this is a text font (curve font otherwise).
    pub text: bool,
}

/// One drawing definition record.
#[derive(Debug, Clone, PartialEq)]
pub struct DrawingDefinitionRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Drawing identifier or name.
    pub name: Option<String>,
    /// Drawing description.
    pub description: Option<String>,
}

/// One drawing revision record.
#[derive(Debug, Clone, PartialEq)]
pub struct DrawingRevisionRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Revision label.
    pub name: Option<String>,
    /// Drawing definition reference.
    pub definition: Option<u64>,
    /// Revision description.
    pub description: Option<String>,
}

/// One drawing sheet revision record.
#[derive(Debug, Clone, PartialEq)]
pub struct DrawingSheetRevisionRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Sheet revision name.
    pub name: Option<String>,
    /// Sheet item references.
    pub items: Vec<u64>,
    /// Carried reference.
    pub reference: Option<u64>,
    /// Sheet revision description.
    pub description: Option<String>,
}

/// One drawing sheet revision usage record.
#[derive(Debug, Clone, PartialEq)]
pub struct DrawingSheetRevisionUsageRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Sheet reference.
    pub sheet: Option<u64>,
    /// Revision reference.
    pub revision: Option<u64>,
    /// Usage identifier.
    pub identifier: Option<String>,
}

/// One draughting title record.
#[derive(Debug, Clone, PartialEq)]
pub struct DraughtingTitleRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Title item references.
    pub items: Vec<u64>,
    /// Language identifier.
    pub language: Option<String>,
    /// Title contents.
    pub contents: Option<String>,
}

/// All annotation and drawing presentation records extracted from one file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AnnotationModel {
    /// Draughting models in entity-id order.
    pub models: Vec<DraughtingModelRecord>,
    /// Model geometric views in entity-id order.
    pub views: Vec<ModelViewRecord>,
    /// Camera models in entity-id order.
    pub cameras: Vec<CameraModelRecord>,
    /// View volumes in entity-id order.
    pub view_volumes: Vec<ViewVolumeRecord>,
    /// Planar boxes in entity-id order.
    pub planar_boxes: Vec<PlanarBoxRecord>,
    /// Annotation fill areas in entity-id order.
    pub fill_areas: Vec<AnnotationFillAreaRecord>,
    /// Annotation fill area occurrences in entity-id order.
    pub fill_area_occurrences: Vec<AnnotationFillAreaOccurrenceRecord>,
    /// Callouts in entity-id order.
    pub callouts: Vec<CalloutRecord>,
    /// Callout relationships in entity-id order.
    pub callout_relationships: Vec<CalloutRelationshipRecord>,
    /// Annotation occurrences in entity-id order.
    pub occurrences: Vec<AnnotationOccurrenceRecord>,
    /// Text literals in entity-id order.
    pub texts: Vec<AnnotationTextRecord>,
    /// Composite text records in entity-id order.
    pub composite_texts: Vec<CompositeTextRecord>,
    /// Tessellated curve sets in entity-id order.
    pub tessellated_curve_sets: Vec<TessellatedCurveSetRecord>,
    /// Tessellated geometric sets in entity-id order.
    pub tessellated_geometric_sets: Vec<TessellatedGeometricSetRecord>,
    /// Complex triangulated surface sets in entity-id order.
    pub complex_triangulated_surface_sets: Vec<ComplexTriangulatedSurfaceSetRecord>,
    /// Symbols in entity-id order.
    pub symbols: Vec<AnnotationSymbolRecord>,
    /// Symbol targets in entity-id order.
    pub symbol_targets: Vec<SymbolTargetRecord>,
    /// Symbol colours in entity-id order.
    pub symbol_colours: Vec<SymbolColourRecord>,
    /// Symbol styles in entity-id order.
    pub symbol_styles: Vec<SymbolStyleRecord>,
    /// Leader lines in entity-id order.
    pub leaders: Vec<LeaderLineRecord>,
    /// Annotation associations in entity-id order.
    pub associations: Vec<AnnotationAssociationRecord>,
    /// Pre-defined font records in entity-id order.
    pub fonts: Vec<AnnotationFontRecord>,
    /// Drawing definitions in entity-id order.
    pub drawing_definitions: Vec<DrawingDefinitionRecord>,
    /// Drawing revisions in entity-id order.
    pub drawing_revisions: Vec<DrawingRevisionRecord>,
    /// Drawing sheet revisions in entity-id order.
    pub drawing_sheet_revisions: Vec<DrawingSheetRevisionRecord>,
    /// Drawing sheet revision usages in entity-id order.
    pub drawing_sheet_revision_usages: Vec<DrawingSheetRevisionUsageRecord>,
    /// Draughting titles in entity-id order.
    pub draughting_titles: Vec<DraughtingTitleRecord>,
}

impl MappedFile {
    /// Annotation and drawing presentation records for this file.
    pub fn annotations(&self) -> &AnnotationModel {
        &self.annotations
    }

    /// Resolves the presentation geometry of one annotation occurrence into
    /// world-space millimetres. Tessellated geometric sets apply their
    /// `AXIS2_PLACEMENT_3D` frame, curve chains become polylines, tessellated
    /// edges become straight or sampled cubic polylines and complex surface
    /// strips/fans expand into triangles; other occurrences resolve their
    /// geometric curve-set, polyline and curve items into sampled polylines
    /// (fixed 32-segment sampling; unbounded carriers and 2D parameter-space
    /// points are skipped). Leader lines resolve their point chains (3D
    /// cartesian or APLL points), text literals and symbols resolve their
    /// placements (3D or 2D frames) and target parameters.
    pub fn annotation_geometry(&self, occurrence_id: u64) -> Option<AnnotationGeometry> {
        let occurrence = self
            .annotations
            .occurrences
            .iter()
            .find(|occurrence| occurrence.entity_id == occurrence_id)?;
        let mut curves = Vec::new();
        let mut triangles = Vec::new();
        let mut leaders = Vec::new();
        let mut texts = Vec::new();
        let mut symbols = Vec::new();
        let mut resolved = false;
        if let Some(item) = occurrence.item {
            resolved = resolve_annotation_item_geometry(self, item, &mut curves, &mut triangles);
            if !resolved {
                append_annotation_curve_item(self, item, &mut curves, 0);
            }
            append_annotation_text_item(self, item, &mut texts, 0);
            append_annotation_symbol_item(self, item, &mut symbols);
        }
        let mut leader_ids = Vec::new();
        if let Some(item) = occurrence.item
            && self
                .annotations
                .leaders
                .iter()
                .any(|leader| leader.entity_id == item)
        {
            leader_ids.push(item);
        }
        for &id in occurrence.leaders.iter().chain(occurrence.related.iter()) {
            if !leader_ids.contains(&id)
                && self
                    .annotations
                    .leaders
                    .iter()
                    .any(|leader| leader.entity_id == id)
            {
                leader_ids.push(id);
            }
        }
        for id in leader_ids {
            append_annotation_leader(self, id, &mut leaders);
        }
        let has_payload = resolved
            || !curves.is_empty()
            || !triangles.is_empty()
            || !leaders.is_empty()
            || !texts.is_empty()
            || !symbols.is_empty();
        has_payload.then_some(AnnotationGeometry {
            occurrence_id,
            curves,
            triangles,
            leaders,
            texts,
            symbols,
        })
    }

    /// Resolves every annotation occurrence with presentation geometry in
    /// entity-id order.
    pub fn annotation_geometries(&self) -> Vec<AnnotationGeometry> {
        self.annotations
            .occurrences
            .iter()
            .filter_map(|occurrence| self.annotation_geometry(occurrence.entity_id))
            .collect()
    }

    /// Resolves every tessellated annotation occurrence in entity-id order.
    pub fn tessellated_annotation_geometries(&self) -> Vec<AnnotationGeometry> {
        self.annotations
            .occurrences
            .iter()
            .filter(|occurrence| occurrence.kind == OccurrenceKind::Tessellated)
            .filter_map(|occurrence| self.annotation_geometry(occurrence.entity_id))
            .collect()
    }
}

fn resolve_annotation_item_geometry(
    file: &MappedFile,
    item: u64,
    curves: &mut Vec<Vec<Point3<f64>>>,
    triangles: &mut Vec<[Point3<f64>; 3]>,
) -> bool {
    if let Some(set) = file
        .annotations
        .tessellated_geometric_sets
        .iter()
        .find(|set| set.entity_id == item)
    {
        let transform = set
            .location
            .and_then(|location| file.model.frame(location))
            .map(AnnotationTransform::from_frame)
            .unwrap_or_else(AnnotationTransform::identity);
        for &member in &set.items {
            append_annotation_item(file, member, &transform, curves, triangles);
        }
        return true;
    }
    let transform = AnnotationTransform::identity();
    let mut found = false;
    if file
        .annotations
        .tessellated_curve_sets
        .iter()
        .any(|set| set.entity_id == item)
    {
        append_curve_set(file, item, &transform, curves);
        found = true;
    }
    if file
        .annotations
        .complex_triangulated_surface_sets
        .iter()
        .any(|set| set.entity_id == item)
    {
        append_surface_set(file, item, &transform, triangles);
        found = true;
    }
    if file.tessellated_edges.iter().any(|edge| edge.id == item) {
        append_tessellated_edge(file, item, &transform, curves);
        found = true;
    }
    found
}

fn resolve_annotation_placement(
    file: &MappedFile,
    placement: Option<u64>,
) -> Option<AnnotationPlacement> {
    let id = placement?;
    if let Some(frame) = file.model.frame(id) {
        return Some(AnnotationPlacement::ThreeD {
            origin: frame.origin,
            x_direction: frame.x,
            y_direction: frame.y,
            z_direction: frame.z,
        });
    }
    file.model
        .frame2d(id)
        .map(|frame| AnnotationPlacement::TwoD {
            origin: frame.origin,
            x_direction: frame.x,
            y_direction: frame.y,
        })
}

fn append_annotation_text_item(
    file: &MappedFile,
    item: u64,
    texts: &mut Vec<AnnotationTextGeometry>,
    depth: usize,
) {
    if depth > 8 {
        return;
    }
    if let Some(record) = file
        .annotations
        .texts
        .iter()
        .find(|text| text.entity_id == item)
    {
        if texts.iter().any(|text| text.entity_id == item) {
            return;
        }
        texts.push(AnnotationTextGeometry {
            entity_id: record.entity_id,
            literal: record.literal.clone(),
            placement: resolve_annotation_placement(file, record.placement),
            extent: record.extent,
            alignment: record.alignment.clone(),
            path: record.path.clone(),
            font: record.font,
        });
        return;
    }
    if let Some(composite) = file
        .annotations
        .composite_texts
        .iter()
        .find(|text| text.entity_id == item)
    {
        for &text in &composite.texts {
            append_annotation_text_item(file, text, texts, depth + 1);
        }
    }
}

fn append_annotation_symbol_item(
    file: &MappedFile,
    item: u64,
    symbols: &mut Vec<AnnotationSymbolGeometry>,
) {
    let Some(symbol) = file
        .annotations
        .symbols
        .iter()
        .find(|symbol| symbol.entity_id == item)
    else {
        return;
    };
    if symbols.iter().any(|symbol| symbol.entity_id == item) {
        return;
    }
    let target = symbol.target.and_then(|target| {
        file.annotations
            .symbol_targets
            .iter()
            .find(|record| record.entity_id == target)
    });
    symbols.push(AnnotationSymbolGeometry {
        entity_id: symbol.entity_id,
        kind: symbol.kind,
        name: symbol.name.clone(),
        definition: symbol.definition,
        target: symbol.target,
        placement: target.and_then(|target| resolve_annotation_placement(file, target.placement)),
        size_x: target.and_then(|target| target.size_x),
        size_y: target.and_then(|target| target.size_y),
    });
}

fn append_annotation_leader(file: &MappedFile, item: u64, leaders: &mut Vec<Vec<Point3<f64>>>) {
    let Some(record) = file
        .annotations
        .leaders
        .iter()
        .find(|leader| leader.entity_id == item)
    else {
        return;
    };
    let mut points = Vec::with_capacity(record.points.len());
    for &point_id in &record.points {
        let Some(point) = annotation_point(file, point_id) else {
            return;
        };
        points.push(point);
    }
    if points.len() >= 2 {
        leaders.push(points);
    }
}

fn annotation_point(file: &MappedFile, id: u64) -> Option<Point3<f64>> {
    if let Some(point) = file.model.point(id) {
        return match point {
            crate::geom::MappedPoint::P3(point) => Some(*point),
            crate::geom::MappedPoint::P2(_) => None,
        };
    }
    let point = file
        .features
        .apll_points
        .iter()
        .find(|point| point.entity_id == id)?;
    if point.coordinates_mm.len() < 3 {
        return None;
    }
    Some(Point3::new(
        point.coordinates_mm[0],
        point.coordinates_mm[1],
        point.coordinates_mm[2],
    ))
}

fn append_annotation_curve_item(
    file: &MappedFile,
    item: u64,
    curves: &mut Vec<Vec<Point3<f64>>>,
    depth: usize,
) {
    if depth > 8 {
        return;
    }
    if let Some(polyline) = file.polylines.iter().find(|polyline| polyline.id == item) {
        let mut points = Vec::with_capacity(polyline.points.len());
        for &point_id in &polyline.points {
            match file.model.point(point_id) {
                Some(crate::geom::MappedPoint::P3(point)) => points.push(*point),
                _ => return,
            }
        }
        if points.len() >= 2 {
            curves.push(points);
        }
        return;
    }
    if let Some(set) = file.geometric_sets.iter().find(|set| set.id == item) {
        for &element in &set.elements {
            append_annotation_curve_item(file, element, curves, depth + 1);
        }
        return;
    }
    if let Some(curve) = file.model.curve(item)
        && let Some(points) = sample_annotation_curve(curve)
    {
        curves.push(points);
    }
}

fn sample_annotation_curve(curve: &crate::geom::MappedCurve) -> Option<Vec<Point3<f64>>> {
    const SEGMENTS: usize = 32;
    let (curve3, range, forward) = crate::brep::loose_curve_geometry(curve)?;
    if !range.0.is_finite() || !range.1.is_finite() || range.1 <= range.0 {
        return None;
    }
    let mut points = Vec::with_capacity(SEGMENTS + 1);
    for step in 0..=SEGMENTS {
        let t = range.0 + (range.1 - range.0) * step as f64 / SEGMENTS as f64;
        points.push(curve3.point(t).ok()?);
    }
    if !forward {
        points.reverse();
    }
    Some(points)
}

#[derive(Clone, Copy)]
struct AnnotationTransform {
    origin: Point3<f64>,
    x: Vector3<f64>,
    y: Vector3<f64>,
    z: Vector3<f64>,
}

impl AnnotationTransform {
    fn identity() -> Self {
        Self {
            origin: Point3::origin(),
            x: Vector3::x(),
            y: Vector3::y(),
            z: Vector3::z(),
        }
    }

    fn from_frame(frame: &crate::geom::AxisFrame) -> Self {
        Self {
            origin: frame.origin,
            x: frame.x,
            y: frame.y,
            z: frame.z,
        }
    }

    fn apply(&self, point: Point3<f64>) -> Point3<f64> {
        self.origin + self.x * point.x + self.y * point.y + self.z * point.z
    }
}

fn append_annotation_item(
    file: &MappedFile,
    item: u64,
    transform: &AnnotationTransform,
    curves: &mut Vec<Vec<Point3<f64>>>,
    triangles: &mut Vec<[Point3<f64>; 3]>,
) {
    if file
        .annotations
        .tessellated_curve_sets
        .iter()
        .any(|set| set.entity_id == item)
    {
        append_curve_set(file, item, transform, curves);
    } else if file
        .annotations
        .complex_triangulated_surface_sets
        .iter()
        .any(|set| set.entity_id == item)
    {
        append_surface_set(file, item, transform, triangles);
    } else if file.tessellated_edges.iter().any(|edge| edge.id == item) {
        append_tessellated_edge(file, item, transform, curves);
    }
}

fn append_tessellated_edge(
    file: &MappedFile,
    item: u64,
    transform: &AnnotationTransform,
    curves: &mut Vec<Vec<Point3<f64>>>,
) {
    const CUBIC_SEGMENTS: usize = 8;
    let Some(edge) = file.tessellated_edges.iter().find(|edge| edge.id == item) else {
        return;
    };
    let Some(coordinates) = file
        .coordinates_lists
        .iter()
        .find(|list| list.id == edge.coordinates)
    else {
        return;
    };
    let mut points = Vec::with_capacity(edge.line_strip.len());
    for &index in &edge.line_strip {
        let Some(point) = coordinates.points.get(index as usize) else {
            return;
        };
        points.push(*point);
    }
    let mut sampled = Vec::new();
    if edge.cubic && points.len() >= 4 && (points.len() - 1) % 3 == 0 {
        sampled.push(points[0]);
        for span in 0..(points.len() - 1) / 3 {
            let control = &points[3 * span..3 * span + 4];
            for step in 1..=CUBIC_SEGMENTS {
                let t = step as f64 / CUBIC_SEGMENTS as f64;
                let s = 1.0 - t;
                let mut point = control[0].coords * (s * s * s);
                point += control[1].coords * (3.0 * s * s * t);
                point += control[2].coords * (3.0 * s * t * t);
                point += control[3].coords * (t * t * t);
                sampled.push(Point3::from(point));
            }
        }
    } else {
        sampled = points;
    }
    if sampled.len() >= 2 {
        curves.push(sampled.into_iter().map(|p| transform.apply(p)).collect());
    }
}

fn append_curve_set(
    file: &MappedFile,
    item: u64,
    transform: &AnnotationTransform,
    curves: &mut Vec<Vec<Point3<f64>>>,
) {
    let Some(record) = file
        .annotations
        .tessellated_curve_sets
        .iter()
        .find(|set| set.entity_id == item)
    else {
        return;
    };
    let Some(coordinates) = record
        .coordinates
        .and_then(|id| file.coordinates_lists.iter().find(|list| list.id == id))
    else {
        return;
    };
    if record
        .curves
        .iter()
        .flatten()
        .any(|&index| index == 0 || index as usize > coordinates.points.len())
    {
        return;
    }
    for chain in &record.curves {
        let mut polyline = Vec::with_capacity(chain.len());
        for &index in chain {
            let Some(point) = index
                .checked_sub(1)
                .and_then(|index| coordinates.points.get(index as usize))
            else {
                return;
            };
            polyline.push(transform.apply(*point));
        }
        if polyline.len() >= 2 {
            curves.push(polyline);
        }
    }
}

fn append_surface_set(
    file: &MappedFile,
    item: u64,
    transform: &AnnotationTransform,
    triangles: &mut Vec<[Point3<f64>; 3]>,
) {
    let Some(record) = file
        .annotations
        .complex_triangulated_surface_sets
        .iter()
        .find(|set| set.entity_id == item)
    else {
        return;
    };
    let Some(coordinates) = record
        .coordinates
        .and_then(|id| file.coordinates_lists.iter().find(|list| list.id == id))
    else {
        return;
    };
    let points = &coordinates.points;
    let node_count = if record.point_index.is_empty() {
        points.len()
    } else {
        record.point_index.len()
    };
    if record
        .point_index
        .iter()
        .any(|&index| index == 0 || index as usize > points.len())
        || record
            .triangle_strips
            .iter()
            .chain(record.triangle_fans.iter())
            .flatten()
            .any(|&index| index == 0 || index as usize > node_count)
    {
        return;
    }
    let nodes: Vec<Option<Point3<f64>>> = (1..=node_count)
        .map(|node| {
            let coordinate_index = if record.point_index.is_empty() {
                node
            } else {
                *record.point_index.get(node - 1)? as usize
            };
            let point = coordinate_index
                .checked_sub(1)
                .and_then(|index| points.get(index))?;
            Some(transform.apply(*point))
        })
        .collect();
    let point = |index: u32| -> Option<Point3<f64>> {
        nodes.get(index.checked_sub(1)? as usize).copied().flatten()
    };
    let mut push_triangle = |a: u32, b: u32, c: u32| {
        if a == b || b == c || a == c {
            return;
        }
        let (Some(pa), Some(pb), Some(pc)) = (point(a), point(b), point(c)) else {
            return;
        };
        if tessellated_triangle_is_degenerate(pa, pb, pc) {
            return;
        }
        triangles.push([pa, pb, pc]);
    };
    for strip in &record.triangle_strips {
        for [a, b, c] in triangle_strip_indices(strip) {
            push_triangle(a, b, c);
        }
    }
    for fan in &record.triangle_fans {
        for j in 2..fan.len() {
            push_triangle(fan[0], fan[j - 1], fan[j]);
        }
    }
}

fn first_list_index(params: &[Param]) -> Option<usize> {
    params
        .iter()
        .position(|param| matches!(param, Param::List(_)))
}

fn first_list_refs(params: &[Param]) -> Vec<u64> {
    first_list_index(params)
        .map(|index| deep_list_references(params.get(index)))
        .unwrap_or_default()
}

fn first_direct_enumeration(params: &[Param]) -> Option<String> {
    params.iter().find_map(|param| match param {
        Param::Enumeration(value) => Some(value.to_ascii_uppercase()),
        _ => None,
    })
}

fn planar_extent(instances: &BTreeMap<u64, Entity>, id: Option<u64>) -> Option<(f64, f64)> {
    let entity = instances.get(&id?)?;
    if entity.keyword != "planar_extent" {
        return None;
    }
    Some((
        number_param(entity.params.get(1))?,
        number_param(entity.params.get(2))?,
    ))
}

fn one_based_index(param: &Param) -> Option<u32> {
    let value = number_param(Some(param))?;
    if !value.is_finite() || value < 1.0 || (value - value.round()).abs() > 1e-9 {
        return None;
    }
    u32::try_from(value.round() as u64).ok()
}

fn nonnegative_u32(param: Option<&Param>) -> Option<u32> {
    let value = number_param(param)?;
    if !value.is_finite() || value < 0.0 || (value - value.round()).abs() > 1e-9 {
        return None;
    }
    u32::try_from(value.round() as u64).ok()
}

fn strict_positive_u32_indices(param: Option<&Param>) -> Option<Vec<u32>> {
    match param {
        None | Some(Param::Unset) | Some(Param::Derived) => Some(Vec::new()),
        Some(Param::List(items)) => items.iter().map(one_based_index).collect(),
        Some(_) => None,
    }
}

fn strict_index_rows(param: Option<&Param>) -> Option<Vec<Vec<u32>>> {
    match param {
        None | Some(Param::Unset) | Some(Param::Derived) => Some(Vec::new()),
        Some(Param::List(rows)) => rows
            .iter()
            .map(|row| match row {
                Param::List(_) => strict_positive_u32_indices(Some(row)),
                Param::Unset | Param::Derived => Some(Vec::new()),
                _ => None,
            })
            .collect(),
        Some(_) => None,
    }
}

fn normal_rows(param: Option<&Param>) -> Vec<[f64; 3]> {
    match param {
        Some(Param::List(rows)) => rows
            .iter()
            .filter_map(|row| {
                let Param::List(values) = row else {
                    return None;
                };
                if values.len() < 3 {
                    return None;
                }
                Some([
                    number_param(values.first())?,
                    number_param(values.get(1))?,
                    number_param(values.get(2))?,
                ])
            })
            .collect(),
        _ => Vec::new(),
    }
}

fn parse_tessellated_curve_set(entity: &Entity) -> Option<TessellatedCurveSetRecord> {
    if entity.keyword != "tessellated_curve_set" {
        return None;
    }
    Some(TessellatedCurveSetRecord {
        entity_id: entity.id,
        name: string_param(entity.params.first()),
        coordinates: reference_param(entity.params.get(1)),
        curves: strict_index_rows(entity.params.get(2))?,
    })
}

fn parse_tessellated_geometric_set(entity: &Entity) -> Option<TessellatedGeometricSetRecord> {
    if !entity.keyword.contains('&') {
        if entity.keyword != "tessellated_geometric_set" {
            return None;
        }
        return Some(TessellatedGeometricSetRecord {
            entity_id: entity.id,
            name: string_param(entity.params.first()),
            items: deep_list_references(entity.params.get(1)),
            location: None,
            repositioned: false,
        });
    }
    if !has_group(entity, "tessellated_geometric_set") {
        return None;
    }
    let repositioned = has_group(entity, "repositioned_tessellated_item");
    let location = if repositioned {
        top_level_references(&entity.params).first().copied()
    } else {
        None
    };
    Some(TessellatedGeometricSetRecord {
        entity_id: entity.id,
        name: first_string(&entity.params),
        items: first_list_refs(&entity.params),
        location,
        repositioned,
    })
}

fn parse_complex_triangulated_surface_set(
    entity: &Entity,
) -> Option<ComplexTriangulatedSurfaceSetRecord> {
    if entity.keyword != "complex_triangulated_surface_set" {
        return None;
    }
    let params = &entity.params;
    Some(ComplexTriangulatedSurfaceSetRecord {
        entity_id: entity.id,
        name: string_param(params.first()),
        coordinates: reference_param(params.get(1)),
        pnmax: nonnegative_u32(params.get(2)),
        normals: normal_rows(params.get(3)),
        point_index: strict_positive_u32_indices(params.get(4))?,
        triangle_strips: strict_index_rows(params.get(5))?,
        triangle_fans: strict_index_rows(params.get(6))?,
    })
}

fn parse_callout(entity: &Entity) -> Option<CalloutRecord> {
    let simple = !entity.keyword.contains('&');
    if simple {
        let kind = match entity.keyword.as_ref() {
            "draughting_callout" | "draughting_elements" => CalloutKind::Draughting,
            "leader_directed_callout" => CalloutKind::LeaderDirected,
            "dimension_curve_directed_callout" | "linear_dimension" | "angular_dimension" => {
                CalloutKind::DimensionCurveDirected
            }
            "structured_dimension_callout" => CalloutKind::StructuredDimension,
            _ => return None,
        };
        let name = string_param(entity.params.first());
        let contents = deep_list_references(entity.params.get(1));
        return Some(CalloutRecord {
            entity_id: entity.id,
            keyword: entity.keyword.to_string(),
            name,
            kind,
            contents,
        });
    }
    if !has_group(entity, "draughting_callout") {
        return None;
    }
    let kind = if has_group(entity, "leader_directed_callout") {
        CalloutKind::LeaderDirected
    } else if has_group(entity, "structured_dimension_callout") {
        CalloutKind::StructuredDimension
    } else if has_group(entity, "dimension_curve_directed_callout")
        || has_group(entity, "linear_dimension")
        || has_group(entity, "angular_dimension")
    {
        CalloutKind::DimensionCurveDirected
    } else {
        CalloutKind::Draughting
    };
    let name = first_string(&entity.params);
    let contents = first_list_refs(&entity.params);
    let keyword = if has_group(entity, "linear_dimension") {
        "linear_dimension"
    } else if has_group(entity, "angular_dimension") {
        "angular_dimension"
    } else if has_group(entity, "leader_directed_callout") {
        "leader_directed_callout"
    } else if has_group(entity, "structured_dimension_callout") {
        "structured_dimension_callout"
    } else if has_group(entity, "dimension_curve_directed_callout") {
        "dimension_curve_directed_callout"
    } else if has_group(entity, "draughting_elements") {
        "draughting_elements"
    } else {
        "draughting_callout"
    };
    Some(CalloutRecord {
        entity_id: entity.id,
        keyword: keyword.to_string(),
        name,
        kind,
        contents,
    })
}

fn parse_occurrence(entity: &Entity, kind: OccurrenceKind) -> AnnotationOccurrenceRecord {
    let simple = !entity.keyword.contains('&');
    let mut styles = Vec::new();
    let mut item = None;
    let mut leaders = Vec::new();
    let mut related = Vec::new();
    let mut role = None;
    let mut scale = None;
    let name;
    if simple {
        name = string_param(entity.params.first());
        styles = deep_list_references(entity.params.get(1));
        item = reference_param(entity.params.get(2));
        if matches!(
            kind,
            OccurrenceKind::Placeholder | OccurrenceKind::PlaceholderWithLeaderLine
        ) {
            role = enumeration_param(entity.params.get(3));
            scale = number_param(entity.params.get(4));
            if kind == OccurrenceKind::PlaceholderWithLeaderLine {
                leaders = deep_list_references(entity.params.get(5));
            }
        } else if let Some(token) = first_direct_enumeration(&entity.params) {
            role = Some(token);
        }
        for &id in &top_level_references(&entity.params) {
            if Some(id) != item {
                related.push(id);
            }
        }
    } else {
        name = first_string(&entity.params);
        if let Some(index) = first_list_index(&entity.params) {
            styles = deep_list_references(entity.params.get(index));
            if let Some(found) = entity.params[index + 1..]
                .iter()
                .find_map(|param| match param {
                    Param::Reference(id) => Some(*id),
                    _ => None,
                })
            {
                item = Some(found);
            }
        }
        if has_group(entity, "dimension_curve") {
            role = Some("DIMENSION_CURVE".to_string());
        } else if has_group(entity, "projection_curve") {
            role = Some("PROJECTION_CURVE".to_string());
        } else if has_group(entity, "leader_curve") {
            role = Some("LEADER_CURVE".to_string());
        } else if has_group(entity, "leader_terminator") {
            role = Some("LEADER_TERMINATOR".to_string());
        } else {
            role = first_direct_enumeration(&entity.params);
        }
        for id in top_level_references(&entity.params) {
            if Some(id) != item {
                related.push(id);
            }
        }
    }
    let keyword = if simple {
        entity.keyword.to_string()
    } else {
        match kind {
            OccurrenceKind::Annotation => "annotation_occurrence",
            OccurrenceKind::Text => "annotation_text_occurrence",
            OccurrenceKind::Curve => "annotation_curve_occurrence",
            OccurrenceKind::Symbol => "annotation_symbol_occurrence",
            OccurrenceKind::Placeholder => "annotation_placeholder_occurrence",
            OccurrenceKind::PlaceholderWithLeaderLine => {
                "annotation_placeholder_occurrence_with_leader_line"
            }
            OccurrenceKind::Tessellated => "tessellated_annotation_occurrence",
        }
        .to_string()
    };
    AnnotationOccurrenceRecord {
        entity_id: entity.id,
        keyword,
        name,
        kind,
        styles,
        item,
        leaders,
        related,
        role,
        scale,
    }
}

fn parse_text_record(
    entity: &Entity,
    instances: &BTreeMap<u64, Entity>,
    with_extent: bool,
) -> AnnotationTextRecord {
    let params = &entity.params;
    let name = string_param(params.first());
    let literal = raw_string_param(params.get(1)).unwrap_or_default();
    let placement = reference_param(params.get(2));
    let alignment = raw_string_param(params.get(3)).filter(|value| !value.is_empty());
    let path = enumeration_param(params.get(4));
    let font = reference_param(params.get(5));
    let extent = if with_extent {
        planar_extent(instances, reference_param(params.get(6)))
    } else {
        None
    };
    AnnotationTextRecord {
        entity_id: entity.id,
        name,
        literal,
        placement,
        alignment,
        path,
        font,
        extent,
    }
}

fn parse_symbol(entity: &Entity) -> Option<AnnotationSymbolRecord> {
    let (kind, name, definition, target) = match entity.keyword.as_ref() {
        "defined_symbol" => (
            SymbolKind::Defined,
            raw_string_param(entity.params.first()),
            reference_param(entity.params.get(1)),
            reference_param(entity.params.get(2)),
        ),
        "pre_defined_symbol" => (
            SymbolKind::PreDefined,
            raw_string_param(entity.params.first()),
            None,
            None,
        ),
        "pre_defined_marker" => (
            SymbolKind::PreDefinedMarker,
            raw_string_param(entity.params.first()),
            None,
            None,
        ),
        "pre_defined_point_marker_symbol" => (
            SymbolKind::PreDefinedPointMarker,
            raw_string_param(entity.params.first()),
            None,
            None,
        ),
        "pre_defined_dimension_symbol" => (
            SymbolKind::PreDefinedDimension,
            raw_string_param(entity.params.first()),
            None,
            None,
        ),
        "pre_defined_terminator_symbol" => (
            SymbolKind::PreDefinedTerminator,
            raw_string_param(entity.params.first()),
            None,
            None,
        ),
        _ => return None,
    };
    Some(AnnotationSymbolRecord {
        entity_id: entity.id,
        name,
        kind,
        definition,
        target,
    })
}

fn parse_leader(entity: &Entity) -> Option<LeaderLineRecord> {
    let (kind, points_index, target_index) = match entity.keyword.as_ref() {
        "annotation_to_model_leader_line" => (LeaderKind::AnnotationToModel, 1, None),
        "auxiliary_leader_line" => (LeaderKind::Auxiliary, 1, Some(2)),
        _ => return None,
    };
    let points = deep_list_references(entity.params.get(points_index));
    let target = target_index.and_then(|index| reference_param(entity.params.get(index)));
    Some(LeaderLineRecord {
        entity_id: entity.id,
        name: string_param(entity.params.first()),
        kind,
        points,
        target,
    })
}

fn parse_association(entity: &Entity) -> Option<AnnotationAssociationRecord> {
    match entity.keyword.as_ref() {
        "annotation_occurrence_associativity" => Some(AnnotationAssociationRecord {
            entity_id: entity.id,
            kind: AssociationKind::OccurrenceAssociativity,
            name: string_param(entity.params.first()),
            description: string_param(entity.params.get(1)),
            relating: reference_param(entity.params.get(2)),
            related: reference_param(entity.params.get(3)),
            literal: None,
            placement: None,
            alignment: None,
            path: None,
            font: None,
            references: Vec::new(),
        }),
        "dimension_text_associativity" => Some(AnnotationAssociationRecord {
            entity_id: entity.id,
            kind: AssociationKind::DimensionText,
            name: string_param(entity.params.first()),
            description: None,
            relating: None,
            related: None,
            literal: raw_string_param(entity.params.get(1)),
            placement: reference_param(entity.params.get(2)),
            alignment: raw_string_param(entity.params.get(3)).filter(|value| !value.is_empty()),
            path: enumeration_param(entity.params.get(4)),
            font: reference_param(entity.params.get(5)),
            references: top_level_references(&entity.params)
                .into_iter()
                .skip(1)
                .collect(),
        }),
        _ => None,
    }
}

fn parse_draughting_model(entity: &Entity) -> Option<DraughtingModelRecord> {
    let simple = !entity.keyword.contains('&');
    if simple && entity.keyword != "draughting_model" {
        return None;
    }
    if !simple && !has_group(entity, "draughting_model") {
        return None;
    }
    let name = first_string(&entity.params);
    let items = first_list_refs(&entity.params);
    let context = top_level_references(&entity.params).last().copied();
    Some(DraughtingModelRecord {
        entity_id: entity.id,
        name,
        items,
        context,
    })
}

fn is_annotation_keyword(keyword: &str) -> bool {
    if !keyword.contains('&') {
        return matches!(
            keyword,
            "draughting_model"
                | "model_geometric_view"
                | "default_model_geometric_view"
                | "camera_model_d3"
                | "view_volume"
                | "planar_box"
                | "annotation_fill_area"
                | "annotation_fill_area_occurrence"
                | "draughting_callout"
                | "draughting_elements"
                | "leader_directed_callout"
                | "dimension_curve_directed_callout"
                | "structured_dimension_callout"
                | "linear_dimension"
                | "angular_dimension"
                | "draughting_callout_relationship"
                | "dimension_callout_relationship"
                | "annotation_occurrence"
                | "draughting_annotation_occurrence"
                | "annotation_text_occurrence"
                | "annotation_curve_occurrence"
                | "dimension_curve"
                | "leader_curve"
                | "projection_curve"
                | "annotation_symbol_occurrence"
                | "terminator_symbol"
                | "leader_terminator"
                | "dimension_curve_terminator"
                | "annotation_placeholder_occurrence"
                | "annotation_placeholder_occurrence_with_leader_line"
                | "tessellated_annotation_occurrence"
                | "text_literal"
                | "text_literal_with_extent"
                | "composite_text"
                | "composite_text_with_extent"
                | "tessellated_curve_set"
                | "tessellated_geometric_set"
                | "complex_triangulated_surface_set"
                | "defined_symbol"
                | "pre_defined_symbol"
                | "pre_defined_marker"
                | "pre_defined_point_marker_symbol"
                | "pre_defined_dimension_symbol"
                | "pre_defined_terminator_symbol"
                | "symbol_target"
                | "symbol_colour"
                | "symbol_style"
                | "annotation_to_model_leader_line"
                | "auxiliary_leader_line"
                | "annotation_occurrence_associativity"
                | "dimension_text_associativity"
                | "draughting_pre_defined_curve_font"
                | "draughting_pre_defined_text_font"
                | "pre_defined_curve_font"
                | "drawing_definition"
                | "drawing_revision"
                | "drawing_sheet_revision"
                | "drawing_sheet_revision_usage"
                | "draughting_title"
        );
    }
    keyword.split('&').any(|group| {
        matches!(
            group,
            "draughting_model"
                | "tessellated_geometric_set"
                | "draughting_callout"
                | "annotation_occurrence"
        )
    })
}

fn extract_model(instances: &BTreeMap<u64, Entity>) -> AnnotationModel {
    let mut out = AnnotationModel::default();
    for entity in entities_matching(instances, is_annotation_keyword) {
        let id = entity.id;
        if let Some(record) = parse_draughting_model(entity) {
            out.models.push(record);
        } else if entity.keyword == "model_geometric_view"
            || entity.keyword == "default_model_geometric_view"
        {
            out.views.push(ModelViewRecord {
                entity_id: id,
                name: string_param(entity.params.first()),
                description: string_param(entity.params.get(1)),
                camera: reference_param(entity.params.get(2)),
                model: reference_param(entity.params.get(3)),
                is_default: entity.keyword == "default_model_geometric_view",
            });
        } else if entity.keyword == "camera_model_d3" {
            out.cameras.push(CameraModelRecord {
                entity_id: id,
                name: string_param(entity.params.first()),
                reference_system: reference_param(entity.params.get(1)),
                view_volume: reference_param(entity.params.get(2)),
            });
        } else if entity.keyword == "view_volume" {
            out.view_volumes.push(ViewVolumeRecord {
                entity_id: id,
                projection: enumeration_param(entity.params.first()),
                projection_point: reference_param(entity.params.get(1)),
                view_plane_distance: number_param(entity.params.get(2)),
                front_distance: number_param(entity.params.get(3)),
                front_clipping: boolean_param(entity.params.get(4)),
                back_distance: number_param(entity.params.get(5)),
                back_clipping: boolean_param(entity.params.get(6)),
                sides_clipping: boolean_param(entity.params.get(7)),
                view_window: reference_param(entity.params.get(8)),
            });
        } else if entity.keyword == "planar_box" {
            out.planar_boxes.push(PlanarBoxRecord {
                entity_id: id,
                name: string_param(entity.params.first()),
                width: number_param(entity.params.get(1)),
                height: number_param(entity.params.get(2)),
                placement: reference_param(entity.params.get(3)),
            });
        } else if entity.keyword == "annotation_fill_area" {
            out.fill_areas.push(AnnotationFillAreaRecord {
                entity_id: id,
                name: string_param(entity.params.first()),
                boundaries: deep_list_references(entity.params.get(1)),
            });
        } else if entity.keyword == "annotation_fill_area_occurrence" {
            out.fill_area_occurrences
                .push(AnnotationFillAreaOccurrenceRecord {
                    entity_id: id,
                    name: string_param(entity.params.first()),
                    styles: deep_list_references(entity.params.get(1)),
                    item: reference_param(entity.params.get(2)),
                    fill_style_target: reference_param(entity.params.get(3)),
                });
        } else if let Some(callout) = parse_callout(entity) {
            out.callouts.push(callout);
        } else if entity.keyword == "draughting_callout_relationship"
            || entity.keyword == "dimension_callout_relationship"
        {
            out.callout_relationships.push(CalloutRelationshipRecord {
                entity_id: id,
                name: string_param(entity.params.first()),
                description: string_param(entity.params.get(1)),
                relating: reference_param(entity.params.get(2)),
                related: reference_param(entity.params.get(3)),
                dimension: entity.keyword == "dimension_callout_relationship",
            });
        } else if let Some(kind) = simple_occurrence_kind(entity) {
            out.occurrences.push(parse_occurrence(entity, kind));
        } else if entity.keyword == "text_literal" {
            out.texts.push(parse_text_record(entity, instances, false));
        } else if entity.keyword == "text_literal_with_extent" {
            out.texts.push(parse_text_record(entity, instances, true));
        } else if entity.keyword == "composite_text"
            || entity.keyword == "composite_text_with_extent"
        {
            out.composite_texts.push(CompositeTextRecord {
                entity_id: id,
                name: string_param(entity.params.first()),
                texts: deep_list_references(entity.params.get(1)),
                extent: if entity.keyword == "composite_text_with_extent" {
                    planar_extent(instances, reference_param(entity.params.get(2)))
                } else {
                    None
                },
            });
        } else if let Some(curves) = parse_tessellated_curve_set(entity) {
            out.tessellated_curve_sets.push(curves);
        } else if let Some(set) = parse_tessellated_geometric_set(entity) {
            out.tessellated_geometric_sets.push(set);
        } else if let Some(surface) = parse_complex_triangulated_surface_set(entity) {
            out.complex_triangulated_surface_sets.push(surface);
        } else if let Some(symbol) = parse_symbol(entity) {
            out.symbols.push(symbol);
        } else if entity.keyword == "symbol_target" {
            out.symbol_targets.push(SymbolTargetRecord {
                entity_id: id,
                name: string_param(entity.params.first()),
                placement: reference_param(entity.params.get(1)),
                size_x: number_param(entity.params.get(2)),
                size_y: number_param(entity.params.get(3)),
            });
        } else if entity.keyword == "symbol_colour" {
            if let Some(colour) = reference_param(entity.params.first()) {
                out.symbol_colours.push(SymbolColourRecord {
                    entity_id: id,
                    colour,
                });
            }
        } else if entity.keyword == "symbol_style" {
            out.symbol_styles.push(SymbolStyleRecord {
                entity_id: id,
                name: string_param(entity.params.first()),
                colour: reference_param(entity.params.get(1)),
            });
        } else if let Some(leader) = parse_leader(entity) {
            out.leaders.push(leader);
        } else if let Some(association) = parse_association(entity) {
            out.associations.push(association);
        } else if entity.keyword == "draughting_pre_defined_curve_font"
            || entity.keyword == "draughting_pre_defined_text_font"
            || entity.keyword == "pre_defined_curve_font"
        {
            out.fonts.push(AnnotationFontRecord {
                entity_id: id,
                keyword: entity.keyword.to_string(),
                name: string_param(entity.params.first()),
                text: entity.keyword == "draughting_pre_defined_text_font",
            });
        } else if entity.keyword == "drawing_definition" {
            out.drawing_definitions.push(DrawingDefinitionRecord {
                entity_id: id,
                name: string_param(entity.params.first()),
                description: string_param(entity.params.get(1)),
            });
        } else if entity.keyword == "drawing_revision" {
            out.drawing_revisions.push(DrawingRevisionRecord {
                entity_id: id,
                name: string_param(entity.params.first()),
                definition: reference_param(entity.params.get(1)),
                description: string_param(entity.params.get(2)),
            });
        } else if entity.keyword == "drawing_sheet_revision" {
            out.drawing_sheet_revisions
                .push(DrawingSheetRevisionRecord {
                    entity_id: id,
                    name: string_param(entity.params.first()),
                    items: deep_list_references(entity.params.get(1)),
                    reference: reference_param(entity.params.get(2)),
                    description: string_param(entity.params.get(3)),
                });
        } else if entity.keyword == "drawing_sheet_revision_usage" {
            out.drawing_sheet_revision_usages
                .push(DrawingSheetRevisionUsageRecord {
                    entity_id: id,
                    sheet: reference_param(entity.params.first()),
                    revision: reference_param(entity.params.get(1)),
                    identifier: string_param(entity.params.get(2)),
                });
        } else if entity.keyword == "draughting_title" {
            out.draughting_titles.push(DraughtingTitleRecord {
                entity_id: id,
                items: deep_list_references(entity.params.first()),
                language: string_param(entity.params.get(1)),
                contents: raw_string_param(entity.params.get(2)),
            });
        }
    }
    out
}

fn simple_occurrence_kind(entity: &Entity) -> Option<OccurrenceKind> {
    if !entity.keyword.contains('&') {
        return match entity.keyword.as_ref() {
            "annotation_occurrence" | "draughting_annotation_occurrence" => {
                Some(OccurrenceKind::Annotation)
            }
            "annotation_text_occurrence" => Some(OccurrenceKind::Text),
            "annotation_curve_occurrence" => Some(OccurrenceKind::Curve),
            "dimension_curve" | "leader_curve" | "projection_curve" => Some(OccurrenceKind::Curve),
            "annotation_symbol_occurrence"
            | "terminator_symbol"
            | "leader_terminator"
            | "dimension_curve_terminator" => Some(OccurrenceKind::Symbol),
            "annotation_placeholder_occurrence" => Some(OccurrenceKind::Placeholder),
            "annotation_placeholder_occurrence_with_leader_line" => {
                Some(OccurrenceKind::PlaceholderWithLeaderLine)
            }
            "tessellated_annotation_occurrence" => Some(OccurrenceKind::Tessellated),
            _ => None,
        };
    }
    if !has_group(entity, "annotation_occurrence") {
        return None;
    }
    if has_group(entity, "annotation_text_occurrence") {
        Some(OccurrenceKind::Text)
    } else if has_group(entity, "annotation_symbol_occurrence") {
        Some(OccurrenceKind::Symbol)
    } else if has_group(entity, "annotation_curve_occurrence") {
        Some(OccurrenceKind::Curve)
    } else {
        Some(OccurrenceKind::Annotation)
    }
}

/// Extracts annotation presentation records from the buffered instances.
pub(crate) fn extract_annotation(instances: &BTreeMap<u64, Entity>, file: &mut MappedFile) {
    let annotation = extract_model(instances);
    file.annotations = annotation;
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    #[test]
    fn models_views_callouts_texts_symbols_and_leaders_extract() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#10=DRAUGHTING_MODEL('MBD',(#11,#12),#4);\n\
#11=DRAUGHTING_CALLOUT('callout',(#13));\n\
#12=GEOMETRIC_SET('',());\n\
#13=ANNOTATION_PLACEHOLDER_OCCURRENCE_WITH_LEADER_LINE('ph',(#14),#12,.GPS_DATA.,2.5,(#15));\n\
#14=PRESENTATION_STYLE_ASSIGNMENT(());\n\
#15=ANNOTATION_TO_MODEL_LEADER_LINE('lead',(#1,#1));\n\
#16=PLANAR_BOX('box',100.,50.,#4);\n\
#17=VIEW_VOLUME(.PARALLEL.,#1,123.,0.,.F.,0.,.F.,.F.,#16);\n\
#18=CAMERA_MODEL_D3('cam',#4,#17);\n\
#19=MODEL_GEOMETRIC_VIEW('view','desc',#18,#10);\n\
#20=DEFAULT_MODEL_GEOMETRIC_VIEW('default','',#18,#10,'','',#21,*);\n\
#21=TEXT_LITERAL('text','TOP',#4,'baseline left',.RIGHT.,#22);\n\
#22=DRAUGHTING_PRE_DEFINED_TEXT_FONT('ISO');\n\
#23=PLANAR_EXTENT(' ',12.,4.);\n\
#24=TEXT_LITERAL_WITH_EXTENT('text2','LEFT',#4,'baseline left',.RIGHT.,#22,#23);\n\
#25=COMPOSITE_TEXT('ct',(#21,#24));\n\
#26=COMPOSITE_TEXT_WITH_EXTENT('ct2',(#21),#23);\n\
#27=PRE_DEFINED_TERMINATOR_SYMBOL('filled arrow');\n\
#28=SYMBOL_TARGET('',#4,1.,0.5);\n\
#29=DEFINED_SYMBOL('sym',#27,#28);\n\
#30=SYMBOL_COLOUR(#32);\n\
#31=SYMBOL_STYLE('black',#30);\n\
#32=COLOUR_RGB('',0.,0.,0.);\n\
#33=DRAUGHTING_CALLOUT('other',());\n\
#34=DRAUGHTING_CALLOUT_RELATIONSHIP('rel','',#11,#33);\n\
#35=DIMENSION_CALLOUT_RELATIONSHIP('primary','',#11,#33);\n\
#36=AUXILIARY_LEADER_LINE('aux',(#1,#1),#33);\n\
#37=DRAUGHTING_PRE_DEFINED_CURVE_FONT('continuous');\n\
#38=ANNOTATION_OCCURRENCE_ASSOCIATIVITY('assoc','desc',#13,#12);\n\
#39=DIMENSION_TEXT_ASSOCIATIVITY('dt','40.0',#4,'baseline left',.RIGHT.,#22,#33,#11);\n\
#40=DRAWING_DEFINITION('PROD1','TYPE');\n\
#41=DRAWING_REVISION('A',#40,'');\n\
#42=DRAUGHTING_TITLE((#41),'English','Default Title');\n\
#43=DRAWING_SHEET_REVISION('*DRAFT',(#41),#40,'');\n\
#44=DRAWING_SHEET_REVISION_USAGE(#43,#41,'1');\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let annotation = file.annotations();
        assert_eq!(annotation.models.len(), 1);
        assert_eq!(annotation.models[0].name.as_deref(), Some("MBD"));
        assert_eq!(annotation.models[0].items, vec![11, 12]);
        assert_eq!(annotation.models[0].context, Some(4));

        assert_eq!(annotation.views.len(), 2);
        assert!(annotation.views[0].description.is_some());
        assert!(!annotation.views[0].is_default);
        assert!(annotation.views[1].is_default);
        assert_eq!(annotation.cameras.len(), 1);
        assert_eq!(annotation.cameras[0].view_volume, Some(17));
        assert_eq!(annotation.view_volumes.len(), 1);
        let volume = &annotation.view_volumes[0];
        assert_eq!(volume.projection.as_deref(), Some("PARALLEL"));
        assert!((volume.view_plane_distance.unwrap() - 123.0).abs() < 1e-9);
        assert!(!volume.front_clipping && !volume.sides_clipping);
        assert_eq!(annotation.planar_boxes.len(), 1);
        assert!((annotation.planar_boxes[0].width.unwrap() - 100.0).abs() < 1e-9);

        assert_eq!(annotation.callouts.len(), 2);
        assert_eq!(annotation.callouts[0].contents, vec![13]);
        assert_eq!(annotation.callout_relationships.len(), 2);
        assert!(annotation.callout_relationships[1].dimension);

        assert_eq!(annotation.occurrences.len(), 1);
        let occurrence = &annotation.occurrences[0];
        assert_eq!(occurrence.kind, OccurrenceKind::PlaceholderWithLeaderLine);
        assert_eq!(occurrence.styles, vec![14]);
        assert_eq!(occurrence.item, Some(12));
        assert_eq!(occurrence.leaders, vec![15]);
        assert_eq!(occurrence.role.as_deref(), Some("GPS_DATA"));
        assert!((occurrence.scale.unwrap() - 2.5).abs() < 1e-9);

        assert_eq!(annotation.texts.len(), 2);
        assert_eq!(annotation.texts[0].literal, "TOP");
        assert_eq!(annotation.texts[0].path.as_deref(), Some("RIGHT"));
        assert_eq!(annotation.texts[1].extent, Some((12.0, 4.0)));
        assert_eq!(annotation.composite_texts.len(), 2);
        assert_eq!(annotation.composite_texts[0].texts, vec![21, 24]);
        assert_eq!(annotation.composite_texts[1].extent, Some((12.0, 4.0)));

        assert_eq!(annotation.symbols.len(), 2);
        assert_eq!(annotation.symbols[0].kind, SymbolKind::PreDefinedTerminator);
        assert_eq!(annotation.symbols[1].kind, SymbolKind::Defined);
        assert_eq!(annotation.symbols[1].target, Some(28));
        assert_eq!(annotation.symbol_targets.len(), 1);
        assert_eq!(annotation.symbol_colours.len(), 1);
        assert_eq!(annotation.symbol_styles.len(), 1);

        assert_eq!(annotation.leaders.len(), 2);
        assert_eq!(annotation.leaders[0].kind, LeaderKind::AnnotationToModel);
        assert_eq!(annotation.leaders[0].points, vec![1, 1]);
        assert_eq!(annotation.leaders[1].kind, LeaderKind::Auxiliary);
        assert_eq!(annotation.leaders[1].target, Some(33));
        assert_eq!(annotation.associations.len(), 2);
        assert_eq!(annotation.associations[1].literal.as_deref(), Some("40.0"));
        assert_eq!(annotation.fonts.len(), 2);
        assert!(annotation.fonts[0].text);
        assert!(!annotation.fonts[1].text);
        assert_eq!(annotation.drawing_definitions.len(), 1);
        assert_eq!(
            annotation.drawing_definitions[0].description.as_deref(),
            Some("TYPE")
        );
        assert_eq!(annotation.drawing_revisions[0].definition, Some(40));
        assert_eq!(
            annotation.draughting_titles[0].contents.as_deref(),
            Some("Default Title")
        );
        assert_eq!(annotation.drawing_sheet_revisions[0].items, vec![41]);
        assert_eq!(
            annotation.drawing_sheet_revision_usages[0]
                .identifier
                .as_deref(),
            Some("1")
        );
    }

    #[test]
    fn complex_annotations_decompose_styled_items_and_terminators() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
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
        let file = parse_text(text);
        let annotation = file.annotations();
        let text_occ = annotation
            .occurrences
            .iter()
            .find(|occ| occ.entity_id == 10)
            .unwrap();
        assert_eq!(text_occ.kind, OccurrenceKind::Text);
        assert_eq!(text_occ.name.as_deref(), Some("note"));
        assert_eq!(text_occ.styles, vec![4]);
        assert_eq!(text_occ.item, Some(5));

        let symbol_occ = annotation
            .occurrences
            .iter()
            .find(|occ| occ.entity_id == 15)
            .unwrap();
        assert_eq!(symbol_occ.kind, OccurrenceKind::Symbol);
        assert_eq!(symbol_occ.item, Some(13));
        assert_eq!(symbol_occ.related, vec![14]);
        assert_eq!(symbol_occ.role.as_deref(), Some("ORIGIN"));

        let callout = annotation
            .callouts
            .iter()
            .find(|callout| callout.entity_id == 16)
            .unwrap();
        assert_eq!(callout.kind, CalloutKind::DimensionCurveDirected);
        assert_eq!(callout.name.as_deref(), Some("dim"));
        assert_eq!(callout.contents, vec![10, 15]);
    }

    #[test]
    fn tessellated_presentation_sets_and_repositioned_items_extract() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=COORDINATES_LIST('',6,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(1.,1.,0.),(2.,0.,0.),(0.,2.,0.)));\n\
#6=TESSELLATED_CURVE_SET('edges',#5,((1,2),(2,3,1)));\n\
#7=COMPLEX_TRIANGULATED_SURFACE_SET('face',#5,3,((0.,0.,1.)),(1,2,3),((1,2,3),(1,3,2)),((1,2,3)));\n\
#8=TESSELLATED_GEOMETRIC_SET('datum',(#6,#7));\n\
#9=( GEOMETRIC_REPRESENTATION_ITEM() REPOSITIONED_TESSELLATED_ITEM(#4) REPRESENTATION_ITEM('dim') TESSELLATED_GEOMETRIC_SET((#6,#7)) TESSELLATED_ITEM() );\n\
#10=TESSELLATED_ANNOTATION_OCCURRENCE('occ',(),#9);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let annotation = file.annotations();

        assert_eq!(annotation.tessellated_curve_sets.len(), 1);
        let curves = &annotation.tessellated_curve_sets[0];
        assert_eq!(curves.entity_id, 6);
        assert_eq!(curves.name.as_deref(), Some("edges"));
        assert_eq!(curves.coordinates, Some(5));
        assert_eq!(curves.curves, vec![vec![1, 2], vec![2, 3, 1]]);

        assert_eq!(annotation.complex_triangulated_surface_sets.len(), 1);
        let surface = &annotation.complex_triangulated_surface_sets[0];
        assert_eq!(surface.entity_id, 7);
        assert_eq!(surface.name.as_deref(), Some("face"));
        assert_eq!(surface.coordinates, Some(5));
        assert_eq!(surface.pnmax, Some(3));
        assert_eq!(surface.normals, vec![[0.0, 0.0, 1.0]]);
        assert_eq!(surface.point_index, vec![1, 2, 3]);
        assert_eq!(surface.triangle_strips, vec![vec![1, 2, 3], vec![1, 3, 2]]);
        assert_eq!(surface.triangle_fans, vec![vec![1, 2, 3]]);

        assert_eq!(annotation.tessellated_geometric_sets.len(), 2);
        let plain = &annotation.tessellated_geometric_sets[0];
        assert_eq!(plain.entity_id, 8);
        assert_eq!(plain.name.as_deref(), Some("datum"));
        assert_eq!(plain.items, vec![6, 7]);
        assert_eq!(plain.location, None);
        assert!(!plain.repositioned);
        let moved = &annotation.tessellated_geometric_sets[1];
        assert_eq!(moved.entity_id, 9);
        assert_eq!(moved.name.as_deref(), Some("dim"));
        assert_eq!(moved.items, vec![6, 7]);
        assert_eq!(moved.location, Some(4));
        assert!(moved.repositioned);

        let occurrence = &annotation.occurrences[0];
        assert_eq!(occurrence.kind, OccurrenceKind::Tessellated);
        assert_eq!(occurrence.item, Some(9));
    }

    #[test]
    fn annotation_geometry_resolves_curves_triangles_and_placement() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#4=CARTESIAN_POINT('',(10.,0.,0.));\n\
#5=DIRECTION('',(0.,0.,1.));\n\
#6=DIRECTION('',(0.,1.,0.));\n\
#7=AXIS2_PLACEMENT_3D('',#4,#5,#6);\n\
#10=COORDINATES_LIST('',4,((0.,0.,0.),(1.,0.,0.),(1.,1.,0.),(0.,1.,0.)));\n\
#11=TESSELLATED_CURVE_SET('edges',#10,((1,2,3)));\n\
#12=COMPLEX_TRIANGULATED_SURFACE_SET('surf',#10,4,((0.,0.,1.)),(),((1,2,3,4)),((1,2,4)));\n\
#13=TESSELLATED_GEOMETRIC_SET('datum',(#11,#12));\n\
#14=( GEOMETRIC_REPRESENTATION_ITEM() REPOSITIONED_TESSELLATED_ITEM(#7) REPRESENTATION_ITEM('dim') TESSELLATED_GEOMETRIC_SET((#11,#12)) TESSELLATED_ITEM() );\n\
#15=TESSELLATED_ANNOTATION_OCCURRENCE('moved',(),#14);\n\
#16=TESSELLATED_ANNOTATION_OCCURRENCE('plain',(),#13);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);

        let moved = file.annotation_geometry(15).unwrap();
        assert_eq!(moved.occurrence_id, 15);
        assert_eq!(moved.curves.len(), 1);
        assert_eq!(moved.curves[0].len(), 3);
        assert!((moved.curves[0][0] - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((moved.curves[0][1] - Point3::new(10.0, 1.0, 0.0)).norm() < 1e-12);
        assert!((moved.curves[0][2] - Point3::new(9.0, 1.0, 0.0)).norm() < 1e-12);
        assert_eq!(moved.triangles.len(), 3);
        assert!((moved.triangles[0][0] - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((moved.triangles[0][1] - Point3::new(10.0, 1.0, 0.0)).norm() < 1e-12);
        assert!((moved.triangles[0][2] - Point3::new(9.0, 1.0, 0.0)).norm() < 1e-12);
        assert!((moved.triangles[1][2] - Point3::new(9.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((moved.triangles[2][2] - Point3::new(9.0, 0.0, 0.0)).norm() < 1e-12);

        let plain = file.annotation_geometry(16).unwrap();
        assert_eq!(plain.curves.len(), 1);
        assert!((plain.curves[0][0] - Point3::origin()).norm() < 1e-12);
        assert_eq!(plain.triangles.len(), 3);
        assert!((plain.triangles[0][1] - Point3::new(1.0, 0.0, 0.0)).norm() < 1e-12);
        assert_eq!(file.tessellated_annotation_geometries().len(), 2);
    }
    #[test]
    fn annotation_geometry_uses_pnindex_and_filters_degenerate_triangles() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COORDINATES_LIST('',6,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(1.,1.,0.),(2.,0.,0.),(0.,2.,0.)));\n\
#2=COMPLEX_TRIANGULATED_SURFACE_SET('surf',#1,3,((0.,0.,1.)),(2,3,4),((1,2,3)),((1,2,3)));\n\
#3=COMPLEX_TRIANGULATED_SURFACE_SET('collinear',#1,6,((0.,0.,1.)),(),((1,2,5)),());\n\
#4=TESSELLATED_GEOMETRIC_SET('set',(#2,#3));\n\
#5=TESSELLATED_ANNOTATION_OCCURRENCE('occ',(),#4);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let geometry = file.annotation_geometry(5).unwrap();
        assert_eq!(geometry.triangles.len(), 2);
        let expected = [
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
        ];
        for triangle in &geometry.triangles {
            for (actual, expected) in triangle.iter().zip(expected.iter()) {
                assert!((*actual - *expected).norm() < 1e-12, "{actual:?}");
            }
        }
    }

    #[test]
    fn annotation_surface_sets_reject_invalid_indices_without_shifting() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COORDINATES_LIST('',4,((0.,0.,0.),(1.,0.,0.),(1.,1.,0.),(0.,1.,0.)));\n\
#2=COMPLEX_TRIANGULATED_SURFACE_SET('zero',#1,4,((0.,0.,1.)),(),((1,0,2,3)),());\n\
#3=COMPLEX_TRIANGULATED_SURFACE_SET('bad index',#1,4,((0.,0.,1.)),(1,0,2),((1,2,3)),());\n\
#4=COMPLEX_TRIANGULATED_SURFACE_SET('out of range',#1,4,((0.,0.,1.)),(),((1,2,5)),((1,2,3)));\n\
#5=COMPLEX_TRIANGULATED_SURFACE_SET('mixed',#1,4,((0.,0.,1.)),(),((1,2,3)),((1,2,9)));\n\
#6=COMPLEX_TRIANGULATED_SURFACE_SET('valid',#1,4,((0.,0.,1.)),(),((1,2,3)),());\n\
#7=COMPLEX_TRIANGULATED_SURFACE_SET('null row',#1,4,((0.,0.,1.)),(),($),());\n\
#10=TESSELLATED_ANNOTATION_OCCURRENCE('zero',(),#2);\n\
#11=TESSELLATED_ANNOTATION_OCCURRENCE('bad index',(),#3);\n\
#12=TESSELLATED_ANNOTATION_OCCURRENCE('out of range',(),#4);\n\
#13=TESSELLATED_ANNOTATION_OCCURRENCE('mixed',(),#5);\n\
#14=TESSELLATED_ANNOTATION_OCCURRENCE('valid',(),#6);\n\
#15=TESSELLATED_ANNOTATION_OCCURRENCE('null row',(),#7);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let records: Vec<u64> = file
            .annotations()
            .complex_triangulated_surface_sets
            .iter()
            .map(|set| set.entity_id)
            .collect();
        assert_eq!(records, vec![4, 5, 6, 7]);
        for occurrence in [10, 11] {
            assert!(
                file.annotation_geometry(occurrence).is_none(),
                "rejected surface set {occurrence} should not have geometry"
            );
        }
        for occurrence in [12, 13, 15] {
            let geometry = file.annotation_geometry(occurrence).unwrap();
            assert!(
                geometry.triangles.is_empty(),
                "occurrence {occurrence} should not yield triangles"
            );
        }
        let geometry = file.annotation_geometry(14).unwrap();
        assert_eq!(geometry.triangles.len(), 1);
        let expected = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
        ];
        for (actual, expected) in geometry.triangles[0].iter().zip(expected.iter()) {
            assert!((*actual - *expected).norm() < 1e-12, "{actual:?}");
        }
    }

    #[test]
    fn annotation_curve_sets_reject_invalid_indices_without_shifting() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COORDINATES_LIST('',4,((0.,0.,0.),(1.,0.,0.),(1.,1.,0.),(0.,1.,0.)));\n\
#2=TESSELLATED_CURVE_SET('zero',#1,((1,0,3)));\n\
#3=TESSELLATED_CURVE_SET('fraction',#1,((1,2.5,3)));\n\
#4=TESSELLATED_CURVE_SET('bad row',#1,(1,2));\n\
#5=TESSELLATED_CURVE_SET('out of range',#1,((1,2,9)));\n\
#6=TESSELLATED_CURVE_SET('mixed',#1,((1,2),(2,9)));\n\
#7=TESSELLATED_CURVE_SET('valid',#1,((1,2),(2,3,4)));\n\
#8=TESSELLATED_CURVE_SET('null row',#1,($));\n\
#10=TESSELLATED_ANNOTATION_OCCURRENCE('zero',(),#2);\n\
#11=TESSELLATED_ANNOTATION_OCCURRENCE('fraction',(),#3);\n\
#12=TESSELLATED_ANNOTATION_OCCURRENCE('bad row',(),#4);\n\
#13=TESSELLATED_ANNOTATION_OCCURRENCE('out of range',(),#5);\n\
#14=TESSELLATED_ANNOTATION_OCCURRENCE('mixed',(),#6);\n\
#15=TESSELLATED_ANNOTATION_OCCURRENCE('valid',(),#7);\n\
#16=TESSELLATED_ANNOTATION_OCCURRENCE('null row',(),#8);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let annotation = file.annotations();
        let records: Vec<u64> = annotation
            .tessellated_curve_sets
            .iter()
            .map(|set| set.entity_id)
            .collect();
        assert_eq!(records, vec![5, 6, 7, 8]);
        assert_eq!(
            annotation
                .tessellated_curve_sets
                .iter()
                .find(|set| set.entity_id == 5)
                .unwrap()
                .curves,
            vec![vec![1, 2, 9]]
        );
        for occurrence in [10, 11, 12] {
            assert!(
                file.annotation_geometry(occurrence).is_none(),
                "rejected curve set {occurrence} should not have geometry"
            );
        }
        for occurrence in [13, 14, 16] {
            let geometry = file.annotation_geometry(occurrence).unwrap();
            assert!(
                geometry.curves.is_empty(),
                "occurrence {occurrence} should not yield curves"
            );
        }
        let geometry = file.annotation_geometry(15).unwrap();
        assert_eq!(geometry.curves.len(), 2);
        assert_eq!(
            geometry.curves[0],
            vec![Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0)]
        );
        assert_eq!(
            geometry.curves[1],
            vec![
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(1.0, 1.0, 0.0),
                Point3::new(0.0, 1.0, 0.0)
            ]
        );
    }

    #[test]
    fn annotation_geometry_resolves_curve_sets_polylines_and_curves() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(2.,0.,0.));\n\
#3=CARTESIAN_POINT('',(2.,3.,0.));\n\
#4=POLYLINE('',(#1,#2,#3));\n\
#5=CARTESIAN_POINT('',(0.,0.,0.));\n\
#6=DIRECTION('',(0.,0.,1.));\n\
#7=DIRECTION('',(1.,0.,0.));\n\
#8=AXIS2_PLACEMENT_3D('',#5,#6,#7);\n\
#9=CIRCLE('',#8,1.);\n\
#10=TRIMMED_CURVE('',#9,(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(1.5707963267948966)),.T.,.PARAMETER.);\n\
#11=GEOMETRIC_CURVE_SET('curves',(#4,#10));\n\
#12=ANNOTATION_CURVE_OCCURRENCE('curves',(),#11);\n\
#13=ANNOTATION_OCCURRENCE('poly',(),#4);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let curves = file.annotation_geometry(12).unwrap();
        assert_eq!(curves.curves.len(), 2);
        assert_eq!(curves.curves[0].len(), 3);
        assert!((curves.curves[0][2] - Point3::new(2.0, 3.0, 0.0)).norm() < 1e-12);
        let arc = &curves.curves[1];
        assert_eq!(arc.len(), 33);
        assert!((arc[0] - Point3::new(1.0, 0.0, 0.0)).norm() < 1e-9);
        assert!((arc[32] - Point3::new(0.0, 1.0, 0.0)).norm() < 1e-9);
        let poly = file.annotation_geometry(13).unwrap();
        assert_eq!(poly.curves, vec![curves.curves[0].clone()]);
        assert!(file.tessellated_annotation_geometries().is_empty());
    }

    #[test]
    fn annotation_geometry_samples_cubic_and_straight_tessellated_edges() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COORDINATES_LIST('',4,((0.,0.,0.),(0.,2.,0.),(2.,2.,0.),(2.,0.,0.)));\n\
#2=CUBIC_BEZIER_TESSELLATED_EDGE('curve',#1,$,(1,2,3,4));\n\
#3=TESSELLATED_EDGE('line',#1,$,(1,4));\n\
#4=TESSELLATED_ANNOTATION_OCCURRENCE('curve',(),#2);\n\
#5=TESSELLATED_GEOMETRIC_SET('set',(#3,#2));\n\
#6=TESSELLATED_ANNOTATION_OCCURRENCE('set',(),#5);\n\
#7=CARTESIAN_POINT('',(10.,0.,0.));\n\
#8=DIRECTION('',(0.,0.,1.));\n\
#9=DIRECTION('',(1.,0.,0.));\n\
#10=AXIS2_PLACEMENT_3D('',#7,#8,#9);\n\
#11=( GEOMETRIC_REPRESENTATION_ITEM() REPOSITIONED_TESSELLATED_ITEM(#10) REPRESENTATION_ITEM('moved') TESSELLATED_GEOMETRIC_SET((#2)) TESSELLATED_ITEM() );\n\
#12=TESSELLATED_ANNOTATION_OCCURRENCE('moved',(),#11);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let curve = file.annotation_geometry(4).unwrap();
        assert_eq!(curve.curves.len(), 1);
        let spline = &curve.curves[0];
        assert_eq!(spline.len(), 9);
        assert!((spline[0] - Point3::origin()).norm() < 1e-12);
        assert!((spline[4] - Point3::new(1.0, 1.5, 0.0)).norm() < 1e-12);
        assert!((spline[8] - Point3::new(2.0, 0.0, 0.0)).norm() < 1e-12);
        assert!(curve.triangles.is_empty());

        let set = file.annotation_geometry(6).unwrap();
        assert_eq!(set.curves.len(), 2);
        assert_eq!(set.curves[0].len(), 2);
        assert!((set.curves[0][1] - Point3::new(2.0, 0.0, 0.0)).norm() < 1e-12);
        assert_eq!(set.curves[1], *spline);

        let moved = file.annotation_geometry(12).unwrap();
        assert_eq!(moved.curves.len(), 1);
        assert!((moved.curves[0][0] - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((moved.curves[0][4] - Point3::new(11.0, 1.5, 0.0)).norm() < 1e-12);
        assert_eq!(file.tessellated_annotation_geometries().len(), 3);
    }

    #[test]
    fn annotation_geometry_resolves_leader_text_and_symbol_items() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#4=CARTESIAN_POINT('',(2.,3.));\n\
#5=DIRECTION('',(1.,0.));\n\
#6=AXIS2_PLACEMENT_2D('',#4,#5);\n\
#7=CARTESIAN_POINT('',(10.,20.,30.));\n\
#8=DIRECTION('',(0.,0.,1.));\n\
#9=DIRECTION('',(1.,0.,0.));\n\
#10=AXIS2_PLACEMENT_3D('',#7,#8,#9);\n\
#11=DRAUGHTING_PRE_DEFINED_TEXT_FONT('ISO');\n\
#12=PLANAR_EXTENT('',6.25E-1,1.5625E-1);\n\
#13=TEXT_LITERAL_WITH_EXTENT('text','10.00',#10,'baseline left',.RIGHT.,#11,#12);\n\
#14=PRESENTATION_STYLE_ASSIGNMENT(());\n\
#15=( ANNOTATION_OCCURRENCE() ANNOTATION_TEXT_OCCURRENCE() DRAUGHTING_ANNOTATION_OCCURRENCE() REPRESENTATION_ITEM('note') STYLED_ITEM((#14),#13) );\n\
#16=TEXT_LITERAL('t2','TOP',#6,'baseline left',.RIGHT.,#11);\n\
#17=( ANNOTATION_OCCURRENCE() ANNOTATION_TEXT_OCCURRENCE() DRAUGHTING_ANNOTATION_OCCURRENCE() REPRESENTATION_ITEM('t2') STYLED_ITEM((#14),#16) );\n\
#18=COMPOSITE_TEXT('ct',(#13,#16));\n\
#19=ANNOTATION_TEXT_OCCURRENCE('comp',(),#18);\n\
#20=PRE_DEFINED_TERMINATOR_SYMBOL('unfilled arrow');\n\
#21=AXIS2_PLACEMENT_2D('',#4,#5);\n\
#22=SYMBOL_TARGET('',#21,7.5,2.5);\n\
#23=DEFINED_SYMBOL('sym',#20,#22);\n\
#24=( ANNOTATION_OCCURRENCE() ANNOTATION_SYMBOL_OCCURRENCE() DRAUGHTING_ANNOTATION_OCCURRENCE() LEADER_TERMINATOR() REPRESENTATION_ITEM('sym') STYLED_ITEM((#14),#23) );\n\
#25=CARTESIAN_POINT('',(5.,6.,7.));\n\
#26=SYMBOL_TARGET('',#27,1.,1.);\n\
#27=AXIS2_PLACEMENT_3D('',#25,#8,#9);\n\
#28=DEFINED_SYMBOL('sym3',#20,#26);\n\
#29=ANNOTATION_OCCURRENCE('sym3',(#14),#28);\n\
#30=APLL_POINT('Leader Point',(146.,204.,28.),.NONE.);\n\
#31=APLL_POINT('Leader Point',(150.,204.,28.),.NONE.);\n\
#32=CARTESIAN_POINT('',(151.,204.,28.));\n\
#33=ANNOTATION_TO_MODEL_LEADER_LINE('lead',(#30,#31,#32));\n\
#34=GEOMETRIC_SET('datum',());\n\
#35=ANNOTATION_PLACEHOLDER_OCCURRENCE_WITH_LEADER_LINE('ph',(),#34,.GPS_DATA.,6.,(#33));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);

        let three_d = file.annotation_geometry(15).unwrap();
        assert!(three_d.curves.is_empty());
        assert_eq!(three_d.texts.len(), 1);
        let text3d = &three_d.texts[0];
        assert_eq!(text3d.entity_id, 13);
        assert_eq!(text3d.literal, "10.00");
        assert_eq!(text3d.extent, Some((0.625, 0.15625)));
        assert_eq!(text3d.alignment.as_deref(), Some("baseline left"));
        assert_eq!(text3d.path.as_deref(), Some("RIGHT"));
        assert_eq!(text3d.font, Some(11));
        match text3d.placement.as_ref().unwrap() {
            AnnotationPlacement::ThreeD {
                origin,
                x_direction,
                y_direction,
                z_direction,
            } => {
                assert!((*origin - Point3::new(10.0, 20.0, 30.0)).norm() < 1e-12);
                assert!((*x_direction - Vector3::new(1.0, 0.0, 0.0)).norm() < 1e-12);
                assert!((*y_direction - Vector3::new(0.0, 1.0, 0.0)).norm() < 1e-12);
                assert!((*z_direction - Vector3::new(0.0, 0.0, 1.0)).norm() < 1e-12);
            }
            other => panic!("expected 3D placement, got {other:?}"),
        }

        let two_d = file.annotation_geometry(17).unwrap();
        assert_eq!(two_d.texts.len(), 1);
        assert_eq!(two_d.texts[0].literal, "TOP");
        assert!(two_d.texts[0].extent.is_none());
        match two_d.texts[0].placement.as_ref().unwrap() {
            AnnotationPlacement::TwoD {
                origin,
                x_direction,
                y_direction,
            } => {
                assert!((*origin - Point2::new(2.0, 3.0)).norm() < 1e-12);
                assert!((*x_direction - Vector2::new(1.0, 0.0)).norm() < 1e-12);
                assert!((*y_direction - Vector2::new(0.0, 1.0)).norm() < 1e-12);
            }
            other => panic!("expected 2D placement, got {other:?}"),
        }

        let composite = file.annotation_geometry(19).unwrap();
        assert_eq!(
            composite
                .texts
                .iter()
                .map(|text| text.entity_id)
                .collect::<Vec<_>>(),
            vec![13, 16]
        );

        let symbol2d = file.annotation_geometry(24).unwrap();
        assert_eq!(symbol2d.symbols.len(), 1);
        let symbol = &symbol2d.symbols[0];
        assert_eq!(symbol.entity_id, 23);
        assert_eq!(symbol.kind, SymbolKind::Defined);
        assert_eq!(symbol.name.as_deref(), Some("sym"));
        assert_eq!(symbol.definition, Some(20));
        assert_eq!(symbol.target, Some(22));
        assert_eq!(symbol.size_x, Some(7.5));
        assert_eq!(symbol.size_y, Some(2.5));
        assert!(matches!(
            symbol.placement,
            Some(AnnotationPlacement::TwoD { .. })
        ));

        let symbol3d = file.annotation_geometry(29).unwrap();
        assert_eq!(symbol3d.symbols.len(), 1);
        match symbol3d.symbols[0].placement.as_ref().unwrap() {
            AnnotationPlacement::ThreeD { origin, .. } => {
                assert!((*origin - Point3::new(5.0, 6.0, 7.0)).norm() < 1e-12);
            }
            other => panic!("expected 3D placement, got {other:?}"),
        }

        let leader = file.annotation_geometry(35).unwrap();
        assert_eq!(leader.leaders.len(), 1);
        assert_eq!(leader.leaders[0].len(), 3);
        assert!((leader.leaders[0][0] - Point3::new(146.0, 204.0, 28.0)).norm() < 1e-12);
        assert!((leader.leaders[0][1] - Point3::new(150.0, 204.0, 28.0)).norm() < 1e-12);
        assert!((leader.leaders[0][2] - Point3::new(151.0, 204.0, 28.0)).norm() < 1e-12);
        assert!(leader.curves.is_empty());
        assert!(leader.texts.is_empty());
        assert!(leader.symbols.is_empty());
        assert_eq!(file.annotation_geometries().len(), 6);
    }
}
