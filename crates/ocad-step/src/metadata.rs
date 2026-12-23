//! Presentation metadata: item names, colours, styles, and layers.
//!
//! The extraction follows the STEP presentation chains: a `STYLED_ITEM` (or
//! `OVER_RIDING_STYLED_ITEM`) names a target item and a list of
//! `PRESENTATION_STYLE_ASSIGNMENT` (or `PRESENTATION_STYLE_BY_CONTEXT`)
//! entities. Surface styles resolve through the surface style usage / side
//! style / fill area or rendering chain and carry the fill colour, rendering
//! colour and transparency; curve styles carry their width, font reference and
//! colour. Point styles carry marker/size/colour; text styles carry their
//! character colour and box characteristics; curve style fonts and patterns are
//! kept in entity-id order. Colours may be `COLOUR_RGB` or
//! `DRAUGHTING_PRE_DEFINED_COLOUR` (the eight ISO 10303-46 names have a fixed
//! RGB table). Present presentation records (`PRESENTED_ITEM_REPRESENTATION`,
//! `APPLIED_PRESENTED_ITEM`, `PRESENTATION_VIEW`, and
//! `SURFACE_TEXTURE_REPRESENTATION`) are kept alongside the layers. Layers come
//! from `PRESENTATION_LAYER_ASSIGNMENT`; an `INVISIBILITY` record listing a
//! layer hides the layer and its assigned items, while one listing a styled
//! item hides that item's target.
//! Products, occurrences, and placements are extracted separately in
//! [`crate::assembly`]; this module stores per-item names for shape and
//! topology entities (product and occurrence labels come from the product
//! chain; item names are left to the caller).
//!
//! Content problems never fail the read: an unresolved style link simply
//! leaves the styled item without that style.

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};

use crate::access::{
    deep_list_references, enum_at, first_string, list_references, number_param, reference_at,
    reference_param, string_at, text_or_empty, top_level_references,
};
use crate::assembly::AssemblyModel;
use crate::entity_table::EntityLookup;
use crate::geom::MappedFile;
use crate::parser::{Entity, Param};

/// An RGB colour component set, components in the file's 0..1 range.
#[derive(Debug, Clone, PartialEq)]
pub struct ColourRgb {
    /// Colour name (may be empty).
    pub name: String,
    /// Red component.
    pub red: f64,
    /// Green component.
    pub green: f64,
    /// Blue component.
    pub blue: f64,
}

/// A resolved style colour entity (`COLOUR_RGB` or
/// `DRAUGHTING_PRE_DEFINED_COLOUR`).
#[derive(Debug, Clone, PartialEq)]
pub struct StyleColour {
    /// Colour entity id.
    pub entity: u64,
    /// Lowercase source keyword (`colour_rgb`, `draughting_pre_defined_colour`,
    /// `pre_defined_colour`).
    pub keyword: String,
    /// Colour name as written.
    pub name: String,
    /// RGB components when defined.
    pub rgb: Option<[f64; 3]>,
    /// Whether the source is a pre-defined colour.
    pub pre_defined: bool,
}

/// Surface side selected by a `SURFACE_STYLE_USAGE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SurfaceSide {
    /// Positive side.
    Positive,
    /// Negative side.
    Negative,
    /// Both sides, or an unrecognized side token.
    Both,
}

/// One resolved `SURFACE_STYLE_USAGE` chain.
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceStyleRecord {
    /// `SURFACE_STYLE_USAGE` entity id.
    pub id: u64,
    /// Surface side.
    pub side: SurfaceSide,
    /// Fill area colour, when present.
    pub fill: Option<StyleColour>,
    /// Rendering colour, when present.
    pub rendering: Option<StyleColour>,
    /// Rendering mode token of the `SURFACE_STYLE_RENDERING` attribute.
    pub rendering_mode: Option<String>,
    /// Transparency in `0..=1` as written (0 opaque, 1 invisible).
    pub transparency: Option<f64>,
    /// Boundary curve style, when its target is a `CURVE_STYLE`.
    pub boundary: Option<CurveStyleRecord>,
    /// Parameter-line curve style, when its target is a `CURVE_STYLE`.
    pub parameter_line: Option<CurveStyleRecord>,
    /// Parameter-line direction count tokens, when present.
    pub parameter_line_counts: Vec<String>,
}

/// One resolved `CURVE_STYLE`.
#[derive(Debug, Clone, PartialEq)]
pub struct CurveStyleRecord {
    /// `CURVE_STYLE` entity id.
    pub id: u64,
    /// Style name.
    pub name: String,
    /// Curve font entity reference.
    pub font: Option<u64>,
    /// Curve width as written in file units.
    pub width: Option<f64>,
    /// Curve colour, when present.
    pub colour: Option<StyleColour>,
}

/// One `CURVE_STYLE_FONT_PATTERN`.
#[derive(Debug, Clone, PartialEq)]
pub struct CurveStyleFontPatternRecord {
    /// Pattern entity id.
    pub id: u64,
    /// Visible segment length as written in file units.
    pub visible_length: Option<f64>,
    /// Invisible segment length as written in file units.
    pub invisible_length: Option<f64>,
}

/// One `CURVE_STYLE_FONT`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CurveStyleFontRecord {
    /// Font entity id.
    pub id: u64,
    /// Font name.
    pub name: String,
    /// Pattern entity references in written order.
    pub patterns: Vec<u64>,
}

/// One resolved `POINT_STYLE`.
#[derive(Debug, Clone, PartialEq)]
pub struct PointStyleRecord {
    /// `POINT_STYLE` entity id.
    pub id: u64,
    /// Style name.
    pub name: String,
    /// Marker name or token when resolved.
    pub marker: Option<String>,
    /// Marker size as written in file units.
    pub size: Option<f64>,
    /// Marker colour, when present.
    pub colour: Option<StyleColour>,
}

/// One resolved `TEXT_STYLE` or subtype.
#[derive(Debug, Clone, PartialEq)]
pub struct TextStyleRecord {
    /// Text style entity id.
    pub id: u64,
    /// Style name.
    pub name: String,
    /// Character colour resolved through `TEXT_STYLE_FOR_DEFINED_FONT`.
    pub colour: Option<StyleColour>,
    /// Box characteristics rendered as text (for example `BOX_HEIGHT(3)`).
    pub box_characteristics: Vec<String>,
}

/// One `EXTERNALLY_DEFINED_TEXT_FONT`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExternallyDefinedTextFontRecord {
    /// Font entity id.
    pub id: u64,
    /// External font identifier/name.
    pub name: String,
    /// Optional referenced font entity.
    pub source: Option<u64>,
}

/// One `PRESENTED_ITEM_REPRESENTATION`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PresentedItemRepresentationRecord {
    /// Record entity id.
    pub id: u64,
    /// Presentation representation reference.
    pub presentation: Option<u64>,
    /// Presented item reference.
    pub item: Option<u64>,
}

/// One `APPLIED_PRESENTED_ITEM`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AppliedPresentedItemRecord {
    /// Record entity id.
    pub id: u64,
    /// Presented item references in written order.
    pub items: Vec<u64>,
}

/// One `PRESENTATION_VIEW`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PresentationViewRecord {
    /// View entity id.
    pub id: u64,
    /// View name.
    pub name: String,
    /// View item references in written order.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
}

/// One `SURFACE_TEXTURE_REPRESENTATION`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SurfaceTextureRepresentationRecord {
    /// Texture representation entity id.
    pub id: u64,
    /// Representation name.
    pub name: String,
    /// Representation item references in written order.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
}

/// One `PRE_DEFINED_ITEM` record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PreDefinedItemRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Pre-defined item name.
    pub name: String,
}

/// One `CONTEXT_DEPENDENT_INVISIBILITY` record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ContextDependentInvisibilityRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Invisible item references in written order.
    pub items: Vec<u64>,
    /// Presentation context reference.
    pub presentation_context: Option<u64>,
}

/// One `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PresentationRepresentationRecord {
    /// Presentation representation entity id.
    pub id: u64,
    /// Lowercase source keyword (`mechanical_design_geometric_presentation_representation`,
    /// `mechanical_design_geometric_presentation_area`, `draughting_model`, ...).
    pub keyword: String,
    /// Representation name.
    pub name: String,
    /// Presentation item references in written order.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
}

/// One `AREA_IN_SET` record joining a presentation area and a presentation set.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AreaInSetRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Presentation area reference.
    pub area: Option<u64>,
    /// Presentation set reference.
    pub in_set: Option<u64>,
}

/// One `MECHANICAL_DESIGN_AND_DRAUGHTING_RELATIONSHIP`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PresentationRelationshipRecord {
    /// Relationship entity id.
    pub id: u64,
    /// Relationship name.
    pub name: String,
    /// Relationship description.
    pub description: String,
    /// First related representation reference.
    pub rep_1: Option<u64>,
    /// Second related representation reference.
    pub rep_2: Option<u64>,
}

/// One `STYLED_ITEM` / `OVER_RIDING_STYLED_ITEM` with its resolved styles.
#[derive(Debug, Clone, PartialEq)]
pub struct StyledItemRecord {
    /// Styled item entity id.
    pub id: u64,
    /// Styled item name.
    pub name: String,
    /// Target item entity id.
    pub item: u64,
    /// Presentation style assignment references.
    pub styles: Vec<u64>,
    /// First resolved surface fill colour entity id (or direct fill fallback
    /// / rendering colour), if any.
    pub colour: Option<u64>,
    /// Whether this styled item is visible (`INVISIBILITY` listing it hides
    /// the styled item).
    pub visible: bool,
    /// Whether this record is an `OVER_RIDING_STYLED_ITEM` or
    /// `CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM`.
    pub over_riding: bool,
    /// Style assignment or styled item overridden by this record, when
    /// present.
    pub over_riding_item: Option<u64>,
    /// Style-context entity references from a
    /// `CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM`, in written order.
    pub style_context: Vec<u64>,
    /// Assembly occurrence resolved from the style context (a direct context
    /// or a `PRESENTATION_STYLE_BY_CONTEXT` assignment), when any.
    pub context_occurrence: Option<u64>,
    /// Resolved surface styles in written order.
    pub surface_styles: Vec<SurfaceStyleRecord>,
    /// Resolved curve styles in written order.
    pub curve_styles: Vec<CurveStyleRecord>,
    /// Resolved point styles in written order.
    pub point_styles: Vec<PointStyleRecord>,
    /// Resolved text styles in written order.
    pub text_styles: Vec<TextStyleRecord>,
}

/// One `PRESENTATION_STYLE_ASSIGNMENT` or `PRESENTATION_STYLE_BY_CONTEXT`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PresentationStyleAssignmentRecord {
    /// Assignment entity id.
    pub id: u64,
    /// Referenced style entity ids in written order.
    pub styles: Vec<u64>,
    /// Whether the source record is a `PRESENTATION_STYLE_BY_CONTEXT`.
    pub by_context: bool,
    /// Context reference on a context-qualified assignment, when present.
    pub context: Option<u64>,
}

/// One `PRESENTATION_LAYER_ASSIGNMENT`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LayerRecord {
    /// Layer assignment entity id.
    pub id: u64,
    /// Layer name.
    pub name: String,
    /// Layer description.
    pub description: String,
    /// Assigned item entity ids.
    pub items: Vec<u64>,
    /// Whether the layer is visible (an `INVISIBILITY` mark hides it).
    pub visible: bool,
}

/// One `GROUP` record: a named tag container whose membership is recorded by
/// `APPLIED_GROUP_ASSIGNMENT`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GroupRecord {
    /// `GROUP` entity id.
    pub id: u64,
    /// Source entity keyword (for example `group` or `class`).
    pub keyword: String,
    /// Group name.
    pub name: String,
    /// Optional description/tag payload.
    pub description: Option<String>,
    /// Representation-item name carried by `REP_ITEM_GROUP`, when present.
    pub representation_item_name: Option<String>,
}

/// One `APPLIED_GROUP_ASSIGNMENT` record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AppliedGroupAssignmentRecord {
    /// Assignment entity id.
    pub id: u64,
    /// Source entity keyword (for example `applied_group_assignment`).
    pub keyword: String,
    /// Referenced `GROUP` entity id.
    pub group: Option<u64>,
    /// Assigned item entity ids in written order.
    pub items: Vec<u64>,
}

/// One `GROUP_RELATIONSHIP` record joining a relating and related group.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GroupRelationshipRecord {
    /// Relationship entity id.
    pub id: u64,
    /// Source entity keyword (for example `group_relationship`).
    pub keyword: String,
    /// Relationship name.
    pub name: Option<String>,
    /// Optional relationship description.
    pub description: Option<String>,
    /// Relating group entity id.
    pub relating_group: Option<u64>,
    /// Related group entity id.
    pub related_group: Option<u64>,
}

/// One document group with resolved direct membership, assignments and
/// parent/child group relationships.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DocumentGroup {
    /// `GROUP` entity id.
    pub id: u64,
    /// Group name.
    pub name: String,
    /// Optional group description/tag payload.
    pub description: Option<String>,
    /// Assigned member entity ids in assignment order.
    pub members: Vec<u64>,
    /// Parent group ids (relationships whose related group is this group).
    pub parents: Vec<u64>,
    /// Child group ids (relationships whose relating group is this group).
    pub children: Vec<u64>,
}

/// All presentation metadata extracted from one file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MetadataModel {
    /// Names of shape/topology/representation entities, keyed by entity id.
    pub item_names: BTreeMap<u64, String>,
    /// Resolved RGB colours by entity id, including known pre-defined
    /// colours.
    pub colours: BTreeMap<u64, ColourRgb>,
    /// All resolved style colour entities by entity id.
    pub style_colours: BTreeMap<u64, StyleColour>,
    /// Presentation style assignments in entity-id order.
    pub style_assignments: Vec<PresentationStyleAssignmentRecord>,
    /// Resolved surface style usages in entity-id order.
    pub surface_styles: Vec<SurfaceStyleRecord>,
    /// Resolved curve styles in entity-id order.
    pub curve_styles: Vec<CurveStyleRecord>,
    /// Resolved point styles in entity-id order.
    pub point_styles: Vec<PointStyleRecord>,
    /// Resolved text styles in entity-id order.
    pub text_styles: Vec<TextStyleRecord>,
    /// Styled item records in entity-id order.
    pub styled_items: Vec<StyledItemRecord>,
    /// Resolved target item -> colour entity id.
    pub item_colours: BTreeMap<u64, u64>,
    /// Resolved target item -> colour entity id for non-contextual styles.
    pub plain_item_colours: BTreeMap<u64, u64>,
    /// Resolved target item -> curve-colour entity id.
    pub item_curve_colours: BTreeMap<u64, u64>,
    /// Resolved target item -> curve-colour entity id for non-contextual
    /// styles.
    pub plain_curve_colours: BTreeMap<u64, u64>,
    /// Curve-colour entity ids by assembly occurrence and target item.
    pub contextual_curve_colours: BTreeMap<u64, BTreeMap<u64, u64>>,
    /// Items hidden by an invisible styled item or a hidden layer.
    pub hidden_items: BTreeSet<u64>,
    /// Face presentation items hidden in one assembly occurrence context
    /// (context-dependent styled items targeting faces).
    pub contextual_hidden_faces: BTreeMap<u64, BTreeSet<u64>>,
    /// Face-colour entity ids by assembly occurrence and face item.
    pub contextual_face_colours: BTreeMap<u64, BTreeMap<u64, u64>>,
    /// Layer assignments in entity-id order.
    pub layers: Vec<LayerRecord>,
    /// Curve style fonts in entity-id order.
    pub curve_style_fonts: Vec<CurveStyleFontRecord>,
    /// Curve style font patterns in entity-id order.
    pub curve_style_font_patterns: Vec<CurveStyleFontPatternRecord>,
    /// Externally defined text fonts in entity-id order.
    pub externally_defined_text_fonts: Vec<ExternallyDefinedTextFontRecord>,
    /// Presented item representations in entity-id order.
    pub presented_items: Vec<PresentedItemRepresentationRecord>,
    /// Applied presented items in entity-id order.
    pub applied_presented_items: Vec<AppliedPresentedItemRecord>,
    /// Presentation views in entity-id order.
    pub presentation_views: Vec<PresentationViewRecord>,
    /// Surface texture representations in entity-id order.
    pub surface_texture_representations: Vec<SurfaceTextureRepresentationRecord>,
    /// Mechanical design geometric presentation representations in entity-id
    /// order.
    pub presentation_representations: Vec<PresentationRepresentationRecord>,
    /// Pre-defined presentation items in entity-id order.
    pub pre_defined_items: Vec<PreDefinedItemRecord>,
    /// Context-dependent invisibility records in entity-id order.
    pub context_dependent_invisibilities: Vec<ContextDependentInvisibilityRecord>,
    /// Items hidden in one assembly occurrence context by context-dependent
    /// invisibility records.
    pub contextual_hidden_items: BTreeMap<u64, BTreeSet<u64>>,
    /// `AREA_IN_SET` membership records in entity-id order.
    pub area_in_sets: Vec<AreaInSetRecord>,
    /// Mechanical design and draughting relationships in entity-id order.
    pub presentation_relationships: Vec<PresentationRelationshipRecord>,
    /// Named `GROUP` records in entity-id order.
    pub groups: Vec<GroupRecord>,
    /// `APPLIED_GROUP_ASSIGNMENT` membership records in entity-id order.
    pub group_assignments: Vec<AppliedGroupAssignmentRecord>,
    /// `GROUP_RELATIONSHIP` records in entity-id order.
    pub group_relationships: Vec<GroupRelationshipRecord>,
}

impl MappedFile {
    /// Presentation metadata for this file.
    pub fn metadata(&self) -> &MetadataModel {
        &self.metadata
    }

    /// Name of an entity, when it carries a non-empty item name.
    pub fn item_name(&self, id: u64) -> Option<&str> {
        self.metadata.item_names.get(&id).map(String::as_str)
    }

    /// Named topology groups resolved from `GROUP` / `APPLIED_GROUP_ASSIGNMENT`
    /// membership through `source`; members outside this body's topology are
    /// omitted.
    pub fn body_groups(&self, source: &crate::source::BodySource) -> Vec<crate::source::BodyGroup> {
        let mut members: BTreeMap<u64, Vec<crate::source::SourceTopology>> = BTreeMap::new();
        for assignment in &self.metadata.group_assignments {
            let Some(group) = assignment.group else {
                continue;
            };
            let entry = members.entry(group).or_default();
            for &item in &assignment.items {
                if let Some(topology) = source.find(item)
                    && !entry.contains(&topology)
                {
                    entry.push(topology);
                }
            }
        }
        let mut out = Vec::new();
        for record in &self.metadata.groups {
            let Some(resolved) = members.get(&record.id) else {
                continue;
            };
            if resolved.is_empty() {
                continue;
            }
            out.push(crate::source::BodyGroup {
                name: record.name.clone(),
                description: record.description.clone(),
                members: resolved.clone(),
            });
        }
        out
    }

    /// Direct assigned member entity ids of `group`, across assignments and
    /// without topology filtering.
    pub fn group_members(&self, group: u64) -> Vec<u64> {
        let mut out = Vec::new();
        for assignment in &self.metadata.group_assignments {
            if assignment.group != Some(group) {
                continue;
            }
            for &item in &assignment.items {
                if !out.contains(&item) {
                    out.push(item);
                }
            }
        }
        out
    }

    /// Direct child group ids of `group` (related groups of relationships
    /// whose relating group is `group`).
    pub fn group_children(&self, group: u64) -> Vec<u64> {
        let mut out = Vec::new();
        for relationship in &self.metadata.group_relationships {
            if relationship.relating_group == Some(group)
                && let Some(child) = relationship.related_group
                && !out.contains(&child)
            {
                out.push(child);
            }
        }
        out
    }

    /// Direct parent group ids of `group` (relating groups of relationships
    /// whose related group is `group`).
    pub fn group_parents(&self, group: u64) -> Vec<u64> {
        let mut out = Vec::new();
        for relationship in &self.metadata.group_relationships {
            if relationship.related_group == Some(group)
                && let Some(parent) = relationship.relating_group
                && !out.contains(&parent)
            {
                out.push(parent);
            }
        }
        out
    }

    /// Transitive child group ids of `group` in breadth-first relationship
    /// order, excluding `group` itself. Cycles are broken by visited set.
    pub fn group_descendants(&self, group: u64) -> Vec<u64> {
        let mut visited = std::collections::BTreeSet::new();
        visited.insert(group);
        let mut queue = std::collections::VecDeque::from([group]);
        let mut out = Vec::new();
        while let Some(current) = queue.pop_front() {
            for child in self.group_children(current) {
                if visited.insert(child) {
                    out.push(child);
                    queue.push_back(child);
                }
            }
        }
        out
    }

    /// All document groups with resolved membership and parent/child links,
    /// including groups whose members are not body topology or cross-body
    /// entities.
    pub fn document_groups(&self) -> Vec<DocumentGroup> {
        self.metadata
            .groups
            .iter()
            .map(|record| DocumentGroup {
                id: record.id,
                name: record.name.clone(),
                description: record.description.clone(),
                members: self.group_members(record.id),
                parents: self.group_parents(record.id),
                children: self.group_children(record.id),
            })
            .collect()
    }

    /// Resolved RGB colour of a styled item target.
    pub fn colour_of(&self, item: u64) -> Option<&ColourRgb> {
        let colour = self.metadata.item_colours.get(&item)?;
        self.metadata.colours.get(colour)
    }

    /// Resolved RGB colour of a non-contextual styled item target.
    pub fn plain_colour_of(&self, item: u64) -> Option<&ColourRgb> {
        let colour = self.metadata.plain_item_colours.get(&item)?;
        self.metadata.colours.get(colour)
    }

    /// Resolved RGB curve colour of a non-contextual styled curve target.
    pub fn plain_curve_colour_of(&self, item: u64) -> Option<&ColourRgb> {
        let colour = self.metadata.plain_curve_colours.get(&item)?;
        self.metadata.colours.get(colour)
    }

    /// Effective curve colour of a styled item target, optionally inside an
    /// assembly occurrence context.
    pub fn curve_colour_of(&self, item: u64, occurrence: Option<u64>) -> Option<&ColourRgb> {
        let colour = occurrence
            .and_then(|occurrence| self.metadata.contextual_curve_colours.get(&occurrence))
            .and_then(|items| items.get(&item))
            .or_else(|| self.metadata.item_curve_colours.get(&item))?;
        self.metadata.colours.get(colour)
    }

    /// Whether presentation records leave `item` visible.
    ///
    /// An item is hidden when an invisible styled item targets it or a hidden
    /// layer contains it. Items without style or layer records are visible.
    pub fn item_visible(&self, item: u64) -> bool {
        !self.metadata.hidden_items.contains(&item)
    }

    /// Whether presentation records leave `item` visible inside `occurrence`.
    pub fn item_visible_in_occurrence(&self, item: u64, occurrence: Option<u64>) -> bool {
        let contextual = occurrence
            .and_then(|occurrence| self.metadata.contextual_hidden_items.get(&occurrence));
        self.item_visible(item) && !contextual.is_some_and(|hidden| hidden.contains(&item))
    }

    /// Effective colour of a face item, optionally inside an assembly
    /// occurrence context.
    pub fn face_colour_of(&self, face: u64, occurrence: Option<u64>) -> Option<&ColourRgb> {
        let colour = occurrence
            .and_then(|occurrence| self.metadata.contextual_face_colours.get(&occurrence))
            .and_then(|faces| faces.get(&face))
            .or_else(|| self.metadata.item_colours.get(&face))?;
        self.metadata.colours.get(colour)
    }

    /// Per-face visibility of one built body in kernel face order.
    ///
    /// A face is hidden by a plain invisible styled item or hidden layer on
    /// its STEP face item, or by a context-dependent hidden face style for
    /// `occurrence`. Faces without a STEP source inherit the body item's
    /// visibility.
    pub fn face_visibility(
        &self,
        source: &crate::source::BodySource,
        occurrence: Option<u64>,
    ) -> Vec<bool> {
        let contextual = occurrence
            .and_then(|occurrence| self.metadata.contextual_hidden_faces.get(&occurrence));
        let contextual_items = occurrence
            .and_then(|occurrence| self.metadata.contextual_hidden_items.get(&occurrence));
        (0..source.faces.len())
            .map(|index| match source.faces.get(index).copied().flatten() {
                Some(face) => {
                    self.item_visible(face)
                        && !contextual.is_some_and(|hidden| hidden.contains(&face))
                        && !contextual_items.is_some_and(|hidden| hidden.contains(&face))
                }
                None => self.item_visible_in_occurrence(source.item, occurrence),
            })
            .collect()
    }

    /// Resolved style colour entity by id.
    pub fn style_colour(&self, id: u64) -> Option<&StyleColour> {
        self.metadata.style_colours.get(&id)
    }

    /// Curve style font by entity id.
    pub fn curve_font(&self, id: u64) -> Option<&CurveStyleFontRecord> {
        self.metadata
            .curve_style_fonts
            .iter()
            .find(|font| font.id == id)
    }

    /// Styled item records targeting `item`, in entity-id order.
    pub fn styles_of(&self, item: u64) -> Vec<&StyledItemRecord> {
        self.metadata
            .styled_items
            .iter()
            .filter(|styled| styled.item == item)
            .collect()
    }

    /// Layers containing `item`, in entity-id order.
    pub fn layers_of(&self, item: u64) -> Vec<&LayerRecord> {
        self.metadata
            .layers
            .iter()
            .filter(|layer| layer.items.contains(&item))
            .collect()
    }
}

/// The RGB value of a pre-defined colour name (ISO 10303-46).
pub fn pre_defined_colour_rgb(name: &str) -> Option<[f64; 3]> {
    Some(match name.to_ascii_lowercase().as_str() {
        "red" => [1.0, 0.0, 0.0],
        "green" => [0.0, 1.0, 0.0],
        "blue" => [0.0, 0.0, 1.0],
        "yellow" => [1.0, 1.0, 0.0],
        "magenta" => [1.0, 0.0, 1.0],
        "cyan" => [0.0, 1.0, 1.0],
        "black" => [0.0, 0.0, 0.0],
        "white" => [1.0, 1.0, 1.0],
        _ => return None,
    })
}

fn carries_item_name(keyword: &str) -> bool {
    let carries = |name: &str| {
        matches!(
            name,
            "advanced_face"
                | "face_surface"
                | "closed_shell"
                | "open_shell"
                | "oriented_closed_shell"
                | "oriented_open_shell"
                | "manifold_solid_brep"
                | "brep_with_voids"
                | "shell_based_surface_model"
                | "shell_based_wireframe_model"
                | "rectangular_composite_surface"
                | "rectangular_pyramid"
                | "tetrahedron"
                | "convex_hexahedron"
                | "ellipsoid"
                | "eccentric_cone"
                | "extruded_area_solid"
                | "extruded_face_solid"
                | "revolved_area_solid"
                | "revolved_face_solid"
                | "surface_curve_swept_area_solid"
                | "surface_curve_swept_face_solid"
                | "swept_disk_solid"
                | "geometric_set"
                | "geometric_curve_set"
                | "face_based_surface_model"
                | "connected_face_set"
                | "connected_face_sub_set"
                | "tessellated_solid"
                | "tessellated_shell"
                | "right_circular_cylinder"
                | "right_circular_cone"
                | "boolean_result"
                | "circular_closed_profile"
                | "edge_based_wireframe_model"
                | "wire_shell"
                | "vertex_shell"
                | "edge_curve"
                | "oriented_edge"
                | "vertex_point"
                | "edge_loop"
                | "vertex_loop"
                | "face_bound"
                | "face_outer_bound"
                | "pcurve"
                | "surface_curve"
                | "seam_curve"
        ) || crate::access::is_shape_representation_name(name)
    };
    if keyword.contains('&') {
        keyword.split('&').any(carries)
    } else {
        carries(keyword)
    }
}

struct CurveStyleRaw {
    id: u64,
    name: String,
    font: Option<u64>,
    width: Option<f64>,
    colour: Option<u64>,
}

struct RawStyledItem {
    id: u64,
    name: String,
    item: u64,
    styles: Vec<u64>,
    over_riding: bool,
    over_riding_item: Option<u64>,
    style_context: Vec<u64>,
}

/// Resolves presentation style-context references to assembly occurrences.
/// Extra presentation-context lookup maps resolved from the assembly source.
#[derive(Debug, Default)]
pub(crate) struct StyleContextData {
    cdsr_pds: BTreeMap<u64, u64>,
    pds_by_relationship: BTreeMap<u64, u64>,
    pds_by_representation: BTreeMap<u64, u64>,
    presentation_items: BTreeMap<u64, Vec<u64>>,
    item_representations: BTreeMap<u64, Vec<u64>>,
    rep_maps: BTreeMap<u64, u64>,
    mapped_items: BTreeMap<u64, u64>,
    styled_targets: BTreeMap<u64, u64>,
    containers: BTreeMap<u64, u64>,
    face_items: Vec<u64>,
    curve_items: Vec<u64>,
}

impl StyleContextData {
    pub(crate) fn new(
        cdsr_pds: BTreeMap<u64, u64>,
        pds_by_relationship: BTreeMap<u64, u64>,
        pds_by_representation: BTreeMap<u64, u64>,
    ) -> Self {
        Self {
            cdsr_pds,
            pds_by_relationship,
            pds_by_representation,
            ..Self::default()
        }
    }

    pub(crate) fn set_face_items(&mut self, faces: impl IntoIterator<Item = u64>) {
        self.face_items.clear();
        self.face_items.extend(faces);
        self.face_items.sort_unstable();
        self.face_items.dedup();
    }

    pub(crate) fn set_curve_items(&mut self, curves: impl IntoIterator<Item = u64>) {
        self.curve_items.clear();
        self.curve_items.extend(curves);
        self.curve_items.sort_unstable();
        self.curve_items.dedup();
    }

    fn is_face_item(&self, item: u64) -> bool {
        self.face_items.binary_search(&item).is_ok()
    }

    fn is_curve_item(&self, item: u64) -> bool {
        self.curve_items.binary_search(&item).is_ok()
    }

    pub(crate) fn populate_links(
        &mut self,
        instances: &impl EntityLookup,
        complex_groups: &BTreeMap<u64, Vec<(String, Vec<Param>)>>,
    ) {
        let mut mapped_sources = Vec::new();
        let mut references = Vec::new();
        for (&id, entity) in instances.iter() {
            let keyword = entity.keyword;
            let simple = !keyword.contains('&');
            let is_face =
                |name: &str| matches!(name, "advanced_face" | "face_surface" | "oriented_face");
            let is_curve = |name: &str| {
                matches!(
                    name,
                    "edge_curve" | "oriented_edge" | "subedge" | "seam_edge"
                )
            };
            if simple {
                if is_face(keyword) {
                    self.face_items.push(id);
                }
                if is_curve(keyword) {
                    self.curve_items.push(id);
                }
                self.add_group_links(id, keyword, &entity.params, &mut mapped_sources);
            } else {
                for group in keyword.split('&') {
                    if is_face(group) {
                        self.face_items.push(id);
                    }
                    if is_curve(group) {
                        self.curve_items.push(id);
                    }
                }
                if let Some(groups) = complex_groups.get(&id) {
                    for (name, params) in groups {
                        self.add_group_links(id, name, params, &mut mapped_sources);
                    }
                } else {
                    for name in keyword.split('&') {
                        self.add_group_links(id, name, &entity.params, &mut mapped_sources);
                    }
                }
            }
            let mut record_param = |param: &Param| {
                references.clear();
                crate::access::collect_references(param, &mut references);
                if references.len() == 1 {
                    self.containers.entry(references[0]).or_insert(id);
                }
            };
            match complex_groups.get(&id) {
                Some(groups) => {
                    for (_, params) in groups {
                        for param in params {
                            record_param(param);
                        }
                    }
                }
                None => {
                    for param in &entity.params {
                        record_param(param);
                    }
                }
            }
        }
        for (mapped_item, source) in mapped_sources {
            if let Some(&rep) = self.rep_maps.get(&source) {
                self.mapped_items.insert(mapped_item, rep);
            }
        }
        self.face_items.sort_unstable();
        self.face_items.dedup();
        for reps in self.item_representations.values_mut() {
            reps.sort_unstable();
            reps.dedup();
        }
    }

    fn add_group_links(
        &mut self,
        id: u64,
        name: &str,
        params: &[Param],
        mapped_sources: &mut Vec<(u64, u64)>,
    ) {
        let is_presentation_rep = |name: &str| {
            name.ends_with("presentation_representation")
                || name.ends_with("presentation_area")
                || name == "draughting_model"
        };
        let is_shape_or_generic_rep = |name: &str| {
            name == "representation"
                || crate::access::is_shape_representation_name(name)
                || is_presentation_rep(name)
        };
        if name == "representation_map" || name.ends_with("representation_map") {
            if let Some(rep) = reference_at(params, 1) {
                self.rep_maps.insert(id, rep);
            }
        }
        if name == "mapped_item" || name.ends_with("mapped_item") {
            if let Some(source) = reference_at(params, 1) {
                mapped_sources.push((id, source));
            }
        }
        if name.starts_with("styled_item")
            || name.starts_with("over_riding_styled_item")
            || name.starts_with("context_dependent_over_riding_styled_item")
        {
            let target = reference_at(params, 2).or_else(|| {
                params.iter().find_map(|param| match param {
                    Param::Reference(reference) => Some(*reference),
                    _ => None,
                })
            });
            if let Some(target) = target {
                self.styled_targets.insert(id, target);
            }
        }
        if is_presentation_rep(name) {
            if let Some(Param::List(items)) = params.get(1) {
                let refs: Vec<u64> = items
                    .iter()
                    .filter_map(|param| match param {
                        Param::Reference(reference) => Some(*reference),
                        _ => None,
                    })
                    .collect();
                self.presentation_items.insert(id, refs);
            }
        }
        if is_shape_or_generic_rep(name) {
            if let Some(Param::List(items)) = params.get(1) {
                for item in items {
                    if let Param::Reference(reference) = item {
                        self.item_representations
                            .entry(*reference)
                            .or_default()
                            .push(id);
                    }
                }
            }
        }
    }
}

struct StyleContextResolver<'a> {
    assembly: &'a AssemblyModel,
    data: &'a StyleContextData,
    cache: RefCell<BTreeMap<(u64, usize), Option<u64>>>,
}

const MAX_CONTEXT_DEPTH: usize = 10;

impl StyleContextResolver<'_> {
    /// Resolves candidates to occurrences and accepts the result only when
    /// every resolvable candidate agrees.
    fn resolve_unique(&self, candidates: impl Iterator<Item = u64>, depth: usize) -> Option<u64> {
        let mut resolved = None;
        for candidate in candidates {
            if let Some(occurrence) = self.occurrence_of(candidate, depth + 1) {
                if resolved.is_some_and(|previous| previous != occurrence) {
                    return None;
                }
                resolved = Some(occurrence);
            }
        }
        resolved
    }

    fn occurrence_of(&self, id: u64, depth: usize) -> Option<u64> {
        if depth > MAX_CONTEXT_DEPTH {
            return None;
        }
        let cached = self.cache.borrow().get(&(id, depth)).copied();
        if let Some(cached) = cached {
            return cached;
        }
        let resolved = self.occurrence_of_uncached(id, depth);
        self.cache.borrow_mut().insert((id, depth), resolved);
        resolved
    }

    fn occurrence_of_uncached(&self, id: u64, depth: usize) -> Option<u64> {
        if self
            .assembly
            .occurrences
            .binary_search_by_key(&id, |occurrence| occurrence.id)
            .is_ok()
        {
            return Some(id);
        }
        if let Some(&definition) = self.assembly.product_definition_shapes.get(&id) {
            return self.occurrence_of(definition, depth + 1);
        }
        if let Some(&pds) = self.data.cdsr_pds.get(&id) {
            return self.occurrence_of(pds, depth + 1);
        }
        if let Some(&pds) = self.data.pds_by_relationship.get(&id) {
            return self.occurrence_of(pds, depth + 1);
        }
        if let Some(&pds) = self.data.pds_by_representation.get(&id) {
            return self.occurrence_of(pds, depth + 1);
        }
        if let Some(&rep) = self.data.rep_maps.get(&id) {
            return self.occurrence_of(rep, depth + 1);
        }
        if let Some(&rep) = self.data.mapped_items.get(&id) {
            return self.occurrence_of(rep, depth + 1);
        }
        if let Some(&target) = self.data.styled_targets.get(&id)
            && target != id
        {
            if let Some(occurrence) = self.occurrence_of(target, depth + 1) {
                return Some(occurrence);
            }
        }
        if let Some(reps) = self.data.item_representations.get(&id) {
            let resolved =
                self.resolve_unique(reps.iter().copied().filter(|&rep| rep != id), depth);
            if resolved.is_some() {
                return resolved;
            }
        }
        if let Some(items) = self.data.presentation_items.get(&id) {
            for &(a, b) in &self.assembly.rep_links {
                let other = if a == id {
                    Some(b)
                } else if b == id {
                    Some(a)
                } else {
                    None
                };
                if let Some(other) = other
                    && other != id
                    && let Some(occurrence) = self.occurrence_of(other, depth + 1)
                {
                    return Some(occurrence);
                }
            }
            let resolved =
                self.resolve_unique(items.iter().copied().filter(|&item| item != id), depth);
            if resolved.is_some() {
                return resolved;
            }
        }
        if let Some(&container) = self.data.containers.get(&id)
            && container != id
        {
            return self.occurrence_of(container, depth + 1);
        }
        None
    }
}

fn item_is_face(instances: &impl EntityLookup, context: &StyleContextData, item: u64) -> bool {
    context.is_face_item(item)
        || instances.get(&item).is_some_and(|entity| {
            entity
                .keyword
                .split('&')
                .any(|group| matches!(group, "advanced_face" | "face_surface" | "oriented_face"))
        })
}

fn item_is_curve(instances: &impl EntityLookup, context: &StyleContextData, item: u64) -> bool {
    context.is_curve_item(item)
        || instances.get(&item).is_some_and(|entity| {
            entity.keyword.split('&').any(|group| {
                matches!(
                    group,
                    "edge_curve" | "oriented_edge" | "subedge" | "seam_edge"
                )
            })
        })
}

struct PointStyleRaw {
    id: u64,
    name: String,
    marker: Option<String>,
    size: Option<f64>,
    colour: Option<u64>,
}

struct TextStyleRaw {
    id: u64,
    name: String,
    appearance: Option<u64>,
    box_characteristics: Vec<String>,
}

fn text_value(param: Option<&Param>) -> Option<String> {
    match param? {
        Param::Str(value) => Some(value.to_string()),
        Param::Typed(_, inner) => text_value(Some(inner)),
        _ => None,
    }
}

fn characteristic_text(param: &Param) -> String {
    match param {
        Param::Typed(name, inner) => {
            format!(
                "{}({})",
                name.to_ascii_uppercase(),
                characteristic_text(inner)
            )
        }
        Param::List(items) => format!(
            "({})",
            items
                .iter()
                .map(characteristic_text)
                .collect::<Vec<_>>()
                .join(",")
        ),
        Param::Real(value) => format!("{value}"),
        Param::Int(value) => format!("{value}"),
        Param::Coords2(values) => format!("({},{})", values[0], values[1]),
        Param::Coords3(values) => format!("({},{},{})", values[0], values[1], values[2]),
        Param::Str(value) => format!("'{value}'"),
        Param::Enumeration(value) => format!(".{}.", value.to_ascii_uppercase()),
        Param::Reference(id) => format!("#{id}"),
        Param::Unset => "$".into(),
        Param::Derived => "*".into(),
        Param::Binary(value) => format!("\"{value}\""),
    }
}

fn characteristic_list(param: Option<&Param>) -> Vec<String> {
    match param {
        Some(Param::List(items)) => items.iter().map(characteristic_text).collect(),
        Some(param) => vec![characteristic_text(param)],
        None => Vec::new(),
    }
}

fn marker_text(entity: &Entity) -> Option<String> {
    text_value(entity.params.first()).or_else(|| {
        entity.params.first().and_then(|param| match param {
            Param::Enumeration(token) => Some(token.to_ascii_uppercase()),
            _ => None,
        })
    })
}

fn fill_area_colour(
    style_id: u64,
    fill_area_styles: &BTreeMap<u64, Vec<u64>>,
    fill_area_style_colours: &BTreeMap<u64, u64>,
    style_colours: &BTreeMap<u64, StyleColour>,
) -> Option<StyleColour> {
    let parts = fill_area_styles.get(&style_id)?;
    for part in parts {
        if let Some(colour) = fill_area_style_colours.get(part) {
            if let Some(value) = style_colours.get(colour) {
                return Some(value.clone());
            }
        }
    }
    None
}

fn direct_style_colour(
    style_ref: u64,
    fill_area_styles: &BTreeMap<u64, Vec<u64>>,
    fill_area_style_colours: &BTreeMap<u64, u64>,
    style_colours: &BTreeMap<u64, StyleColour>,
) -> Option<StyleColour> {
    if let Some(colour) = fill_area_colour(
        style_ref,
        fill_area_styles,
        fill_area_style_colours,
        style_colours,
    ) {
        return Some(colour);
    }
    if let Some(colour) = fill_area_style_colours.get(&style_ref) {
        if let Some(value) = style_colours.get(colour) {
            return Some(value.clone());
        }
    }
    style_colours.get(&style_ref).cloned()
}

struct SurfaceStyleTables<'a> {
    sides: &'a BTreeMap<u64, SurfaceSide>,
    usages: &'a BTreeMap<u64, u64>,
    side_styles: &'a BTreeMap<u64, Vec<u64>>,
    fill_areas: &'a BTreeMap<u64, u64>,
    fill_styles: &'a BTreeMap<u64, Vec<u64>>,
    fill_colours: &'a BTreeMap<u64, u64>,
    renderings: &'a BTreeMap<u64, u64>,
    rendering_modes: &'a BTreeMap<u64, String>,
    rendering_properties: &'a BTreeMap<u64, Vec<u64>>,
    transparencies: &'a BTreeMap<u64, f64>,
    boundaries: &'a BTreeMap<u64, u64>,
    parameter_lines: &'a BTreeMap<u64, u64>,
    parameter_line_counts: &'a BTreeMap<u64, Vec<String>>,
    curve_styles: &'a BTreeMap<u64, CurveStyleRaw>,
    style_colours: &'a BTreeMap<u64, StyleColour>,
}

impl SurfaceStyleTables<'_> {
    fn resolve(&self, style_ref: u64) -> Option<SurfaceStyleRecord> {
        let side_ref = self.usages.get(&style_ref)?;
        let side = self
            .sides
            .get(&style_ref)
            .copied()
            .unwrap_or(SurfaceSide::Both);
        let mut fill = None;
        let mut rendering = None;
        let mut rendering_mode = None;
        let mut transparency = None;
        let mut boundary = None;
        let mut parameter_line = None;
        let mut parameter_line_counts = Vec::new();
        if let Some(side_items) = self.side_styles.get(side_ref) {
            for item in side_items {
                if fill.is_none() {
                    if let Some(fill_ref) = self.fill_areas.get(item) {
                        fill = fill_area_colour(
                            *fill_ref,
                            self.fill_styles,
                            self.fill_colours,
                            self.style_colours,
                        );
                    }
                }
                if let Some(colour_ref) = self.renderings.get(item) {
                    if rendering.is_none() {
                        rendering = self.style_colours.get(colour_ref).cloned();
                        rendering_mode = self.rendering_modes.get(item).cloned();
                    }
                    if let Some(properties) = self.rendering_properties.get(item) {
                        for property in properties {
                            if transparency.is_none() {
                                transparency = self.transparencies.get(property).copied();
                            }
                        }
                    }
                }
                if transparency.is_none() {
                    transparency = self.transparencies.get(item).copied();
                }
                if boundary.is_none() {
                    if let Some(target) = self.boundaries.get(item) {
                        boundary =
                            resolve_curve_style(*target, self.curve_styles, self.style_colours);
                    }
                }
                if parameter_line.is_none() {
                    if let Some(target) = self.parameter_lines.get(item) {
                        parameter_line =
                            resolve_curve_style(*target, self.curve_styles, self.style_colours);
                        parameter_line_counts = self
                            .parameter_line_counts
                            .get(item)
                            .cloned()
                            .unwrap_or_default();
                    }
                }
            }
        }
        Some(SurfaceStyleRecord {
            id: style_ref,
            side,
            fill,
            rendering,
            rendering_mode,
            transparency,
            boundary,
            parameter_line,
            parameter_line_counts,
        })
    }
}

fn resolve_curve_style(
    style_ref: u64,
    raw_curve_styles: &BTreeMap<u64, CurveStyleRaw>,
    style_colours: &BTreeMap<u64, StyleColour>,
) -> Option<CurveStyleRecord> {
    let raw = raw_curve_styles.get(&style_ref)?;
    Some(CurveStyleRecord {
        id: raw.id,
        name: raw.name.clone(),
        font: raw.font,
        width: raw.width,
        colour: raw
            .colour
            .and_then(|colour| style_colours.get(&colour).cloned()),
    })
}

fn resolve_point_style(
    style_ref: u64,
    raw_point_styles: &BTreeMap<u64, PointStyleRaw>,
    style_colours: &BTreeMap<u64, StyleColour>,
) -> Option<PointStyleRecord> {
    let raw = raw_point_styles.get(&style_ref)?;
    Some(PointStyleRecord {
        id: raw.id,
        name: raw.name.clone(),
        marker: raw.marker.clone(),
        size: raw.size,
        colour: raw
            .colour
            .and_then(|colour| style_colours.get(&colour).cloned()),
    })
}

fn resolve_text_style(
    style_ref: u64,
    raw_text_styles: &BTreeMap<u64, TextStyleRaw>,
    text_font_colours: &BTreeMap<u64, u64>,
    style_colours: &BTreeMap<u64, StyleColour>,
) -> Option<TextStyleRecord> {
    let raw = raw_text_styles.get(&style_ref)?;
    let colour = raw
        .appearance
        .and_then(|appearance| text_font_colours.get(&appearance))
        .and_then(|colour| style_colours.get(colour))
        .cloned();
    Some(TextStyleRecord {
        id: raw.id,
        name: raw.name.clone(),
        colour,
        box_characteristics: raw.box_characteristics.clone(),
    })
}

/// Extracts presentation metadata from the buffered instances and complex
/// entity groups. Called once from [`crate::geom::GeometryMapper::finalize`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum GroupKind {
    Group,
    Assignment,
    Relationship,
}

fn extract_group_record(
    metadata: &mut MetadataModel,
    id: u64,
    keyword: &str,
    kind: GroupKind,
    params: &[Param],
) {
    match kind {
        GroupKind::Group => {
            let name = text_or_empty(params.first());
            if !name.is_empty() {
                let description = match params.get(1) {
                    Some(Param::Str(value)) if !value.is_empty() => Some(value.to_string()),
                    _ => None,
                };
                let representation_item_name = if keyword == "rep_item_group" {
                    params.get(2).and_then(|param| match param {
                        Param::Str(value) if !value.is_empty() => Some(value.to_string()),
                        _ => None,
                    })
                } else {
                    None
                };
                metadata.groups.push(GroupRecord {
                    id,
                    keyword: keyword.to_string(),
                    name,
                    description,
                    representation_item_name,
                });
            }
        }
        GroupKind::Assignment => {
            metadata
                .group_assignments
                .push(AppliedGroupAssignmentRecord {
                    id,
                    keyword: keyword.to_string(),
                    group: reference_at(params, 0),
                    items: list_references(params.get(1)),
                });
        }
        GroupKind::Relationship => {
            metadata.group_relationships.push(GroupRelationshipRecord {
                id,
                keyword: keyword.to_string(),
                name: string_at(params, 0),
                description: string_at(params, 1),
                relating_group: reference_at(params, 2),
                related_group: reference_at(params, 3),
            });
        }
    }
}

fn group_kind(keyword: &str) -> Option<GroupKind> {
    use std::sync::OnceLock;
    static KINDS: OnceLock<BTreeMap<&'static str, GroupKind>> = OnceLock::new();
    let kinds = KINDS.get_or_init(|| {
        let mut kinds = BTreeMap::new();
        for schema in [crate::schema::ap214(), crate::schema::ap242()] {
            for (name, kind) in [
                ("group", GroupKind::Group),
                ("group_assignment", GroupKind::Assignment),
                ("group_relationship", GroupKind::Relationship),
            ] {
                let Some(base) = schema.entity(name) else {
                    continue;
                };
                for entity in schema.entities {
                    if schema.is_subtype(entity, base) {
                        kinds.entry(entity.name).or_insert(kind);
                    }
                }
            }
        }
        kinds
    });
    kinds.get(keyword).copied()
}

pub(crate) fn extract_metadata_with_context(
    instances: &impl EntityLookup,
    complex_groups: &BTreeMap<u64, Vec<(String, Vec<Param>)>>,
    assembly: &AssemblyModel,
    context: &StyleContextData,
) -> MetadataModel {
    let mut metadata = MetadataModel::default();

    let mut surface_style_sides: BTreeMap<u64, SurfaceSide> = BTreeMap::new();
    let mut surface_style_usages: BTreeMap<u64, u64> = BTreeMap::new();
    let mut surface_side_styles: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut surface_style_fill_areas: BTreeMap<u64, u64> = BTreeMap::new();
    let mut fill_area_styles: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut fill_area_style_colours: BTreeMap<u64, u64> = BTreeMap::new();
    let mut surface_style_renderings: BTreeMap<u64, u64> = BTreeMap::new();
    let mut rendering_modes: BTreeMap<u64, String> = BTreeMap::new();
    let mut rendering_properties: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut surface_style_transparencies: BTreeMap<u64, f64> = BTreeMap::new();
    let mut surface_style_boundaries: BTreeMap<u64, u64> = BTreeMap::new();
    let mut surface_style_parameter_lines: BTreeMap<u64, u64> = BTreeMap::new();
    let mut parameter_line_counts: BTreeMap<u64, Vec<String>> = BTreeMap::new();
    let mut raw_curve_styles: BTreeMap<u64, CurveStyleRaw> = BTreeMap::new();
    let mut raw_point_styles: BTreeMap<u64, PointStyleRaw> = BTreeMap::new();
    let mut raw_text_styles: BTreeMap<u64, TextStyleRaw> = BTreeMap::new();
    let mut text_font_colours: BTreeMap<u64, u64> = BTreeMap::new();
    let mut presentation_style_assignments: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut style_assignments: Vec<PresentationStyleAssignmentRecord> = Vec::new();
    let mut colour_assignments: Vec<(bool, u64, u64, u64)> = Vec::new();
    let mut plain_colour_assignments: Vec<(bool, u64, u64, u64)> = Vec::new();
    let mut occurrence_colour_assignments: Vec<(bool, u64, u64, u64)> = Vec::new();
    let mut curve_colour_assignments: Vec<(bool, u64, u64, u64)> = Vec::new();
    let mut plain_curve_colour_assignments: Vec<(bool, u64, u64, u64)> = Vec::new();
    let mut contextual_curve_colour_assignments: Vec<(bool, u64, u64, u64, u64)> = Vec::new();
    let mut face_colour_assignments: Vec<(bool, u64, u64, u64, u64)> = Vec::new();
    let mut raw_styled_items: Vec<RawStyledItem> = Vec::new();
    let mut invisible: BTreeSet<u64> = BTreeSet::new();

    for (&id, entity) in instances.iter() {
        let keyword = entity.keyword;
        let params = &entity.params;
        if keyword.contains('&') {
            if let Some(groups) = complex_groups.get(&id) {
                let mut draughting_model = false;
                for (group_keyword, group_params) in groups {
                    if let Some(kind) = group_kind(group_keyword) {
                        extract_group_record(&mut metadata, id, group_keyword, kind, group_params);
                    }
                    if group_keyword == "draughting_model" {
                        draughting_model = true;
                    }
                }
                if draughting_model {
                    let items = params
                        .iter()
                        .find_map(|param| match param {
                            Param::List(_) => Some(deep_list_references(Some(param))),
                            _ => None,
                        })
                        .unwrap_or_default();
                    metadata
                        .presentation_representations
                        .push(PresentationRepresentationRecord {
                            id,
                            keyword: "draughting_model".to_string(),
                            name: first_string(params).unwrap_or_default(),
                            items,
                            context: top_level_references(params).last().copied(),
                        });
                }
            }
            continue;
        }
        if crate::access::is_plain_geometry_keyword(keyword) {
            continue;
        }
        if carries_item_name(keyword) {
            let name = text_or_empty(params.first());
            if !name.is_empty() {
                metadata.item_names.insert(id, name);
            }
        }
        if let Some(kind) = group_kind(keyword) {
            extract_group_record(&mut metadata, id, keyword, kind, params);
            continue;
        }
        match keyword {
            "colour_rgb" => {
                let name = text_or_empty(params.first());
                let values = (
                    number_param(params.get(1)),
                    number_param(params.get(2)),
                    number_param(params.get(3)),
                );
                if let (Some(red), Some(green), Some(blue)) = values {
                    metadata.colours.insert(
                        id,
                        ColourRgb {
                            name: name.clone(),
                            red,
                            green,
                            blue,
                        },
                    );
                    metadata.style_colours.insert(
                        id,
                        StyleColour {
                            entity: id,
                            keyword: keyword.to_string(),
                            name,
                            rgb: Some([red, green, blue]),
                            pre_defined: false,
                        },
                    );
                }
            }
            "draughting_pre_defined_colour" | "pre_defined_colour" => {
                let name = text_or_empty(params.first());
                let rgb = pre_defined_colour_rgb(&name);
                if let Some([red, green, blue]) = rgb {
                    metadata.colours.insert(
                        id,
                        ColourRgb {
                            name: name.clone(),
                            red,
                            green,
                            blue,
                        },
                    );
                }
                metadata.style_colours.insert(
                    id,
                    StyleColour {
                        entity: id,
                        keyword: keyword.to_string(),
                        name,
                        rgb,
                        pre_defined: true,
                    },
                );
            }
            "pre_defined_item" => {
                metadata.pre_defined_items.push(PreDefinedItemRecord {
                    entity_id: id,
                    name: text_or_empty(params.first()),
                });
            }
            "area_in_set" => {
                metadata.area_in_sets.push(AreaInSetRecord {
                    entity_id: id,
                    area: reference_at(params, 0),
                    in_set: reference_at(params, 1),
                });
            }
            "fill_area_style_colour" => {
                if let Some(colour) = reference_param(params.get(1)) {
                    fill_area_style_colours.insert(id, colour);
                }
            }
            "fill_area_style" => {
                let parts = list_references(params.get(1));
                fill_area_styles.insert(id, parts);
            }
            "surface_style_fill_area" => {
                if let Some(fill) = reference_param(params.first()) {
                    surface_style_fill_areas.insert(id, fill);
                }
            }
            "surface_side_style" => {
                let styles = list_references(params.get(1));
                surface_side_styles.insert(id, styles);
            }
            "surface_style_usage" => {
                let side = match enum_at(params, 0).as_deref() {
                    Some("POSITIVE") => SurfaceSide::Positive,
                    Some("NEGATIVE") => SurfaceSide::Negative,
                    _ => SurfaceSide::Both,
                };
                if let Some(style) = reference_param(params.get(1)) {
                    surface_style_sides.insert(id, side);
                    surface_style_usages.insert(id, style);
                }
            }
            "surface_style_rendering" | "surface_style_rendering_with_properties" => {
                if let Some(colour) = reference_param(params.get(1)) {
                    surface_style_renderings.insert(id, colour);
                    if let Some(mode) = enum_at(params, 0) {
                        rendering_modes.insert(id, mode);
                    }
                }
                if keyword == "surface_style_rendering_with_properties" {
                    let properties = list_references(params.get(2));
                    rendering_properties.insert(id, properties);
                }
            }
            "surface_style_transparent" => {
                if let Some(value) = number_param(params.first()).filter(|value| value.is_finite())
                {
                    surface_style_transparencies.insert(id, value);
                }
            }
            "surface_style_boundary" => {
                if let Some(style) = reference_param(params.first()) {
                    surface_style_boundaries.insert(id, style);
                }
            }
            "surface_style_parameter_line" => {
                if let Some(style) = reference_param(params.first()) {
                    surface_style_parameter_lines.insert(id, style);
                    parameter_line_counts.insert(id, characteristic_list(params.get(1)));
                }
            }
            "curve_style" => {
                raw_curve_styles.insert(
                    id,
                    CurveStyleRaw {
                        id,
                        name: text_or_empty(params.first()),
                        font: reference_param(params.get(1)),
                        width: number_param(params.get(2)).filter(|width| width.is_finite()),
                        colour: reference_param(params.get(3)),
                    },
                );
            }
            "curve_style_font_pattern" => {
                metadata
                    .curve_style_font_patterns
                    .push(CurveStyleFontPatternRecord {
                        id,
                        visible_length: number_param(params.first())
                            .filter(|value| value.is_finite()),
                        invisible_length: number_param(params.get(1))
                            .filter(|value| value.is_finite()),
                    });
            }
            "curve_style_font" => {
                metadata.curve_style_fonts.push(CurveStyleFontRecord {
                    id,
                    name: text_or_empty(params.first()),
                    patterns: list_references(params.get(1)),
                });
            }
            "point_style" => {
                let marker = reference_param(params.get(1))
                    .and_then(|marker| instances.get(&marker))
                    .and_then(marker_text);
                raw_point_styles.insert(
                    id,
                    PointStyleRaw {
                        id,
                        name: text_or_empty(params.first()),
                        marker,
                        size: number_param(params.get(2)).filter(|size| size.is_finite()),
                        colour: reference_param(params.get(3)),
                    },
                );
            }
            "text_style_for_defined_font" => {
                if let Some(colour) = reference_param(params.first()) {
                    text_font_colours.insert(id, colour);
                }
            }
            "externally_defined_text_font" => {
                metadata
                    .externally_defined_text_fonts
                    .push(ExternallyDefinedTextFontRecord {
                        id,
                        name: text_value(params.first()).unwrap_or_default(),
                        source: reference_param(params.get(1)),
                    });
            }
            "presented_item_representation" => {
                metadata
                    .presented_items
                    .push(PresentedItemRepresentationRecord {
                        id,
                        presentation: reference_param(params.first()),
                        item: reference_param(params.get(1)),
                    });
            }
            "applied_presented_item" => {
                metadata
                    .applied_presented_items
                    .push(AppliedPresentedItemRecord {
                        id,
                        items: list_references(params.first()),
                    });
            }
            "presentation_view" => {
                metadata.presentation_views.push(PresentationViewRecord {
                    id,
                    name: text_or_empty(params.first()),
                    items: list_references(params.get(1)),
                    context: reference_param(params.get(2)),
                });
            }
            "surface_texture_representation" => {
                metadata
                    .surface_texture_representations
                    .push(SurfaceTextureRepresentationRecord {
                        id,
                        name: text_or_empty(params.first()),
                        items: list_references(params.get(1)),
                        context: reference_param(params.get(2)),
                    });
            }
            _ if keyword.ends_with("presentation_representation")
                || keyword.ends_with("presentation_area")
                || keyword == "draughting_model" =>
            {
                metadata
                    .presentation_representations
                    .push(PresentationRepresentationRecord {
                        id,
                        keyword: keyword.to_string(),
                        name: text_or_empty(params.first()),
                        items: list_references(params.get(1)),
                        context: reference_param(params.get(2)),
                    });
            }
            "mechanical_design_and_draughting_relationship" => {
                metadata
                    .presentation_relationships
                    .push(PresentationRelationshipRecord {
                        id,
                        name: text_or_empty(params.first()),
                        description: text_or_empty(params.get(1)),
                        rep_1: reference_param(params.get(2)),
                        rep_2: reference_param(params.get(3)),
                    });
            }
            "presentation_style_assignment" | "presentation_style_by_context" => {
                let styles = list_references(params.first());
                let by_context = keyword == "presentation_style_by_context";
                let context = if by_context {
                    reference_param(params.get(1))
                } else {
                    None
                };
                style_assignments.push(PresentationStyleAssignmentRecord {
                    id,
                    styles: styles.clone(),
                    by_context,
                    context,
                });
                presentation_style_assignments.insert(id, styles);
            }
            "styled_item"
            | "over_riding_styled_item"
            | "context_dependent_over_riding_styled_item" => {
                if let Some(item) = reference_param(params.get(2)) {
                    let styles = list_references(params.get(1));
                    let name = text_or_empty(params.first());
                    let over_riding = keyword != "styled_item";
                    let over_riding_item = if over_riding {
                        reference_param(params.get(3))
                    } else {
                        None
                    };
                    let style_context = if keyword == "context_dependent_over_riding_styled_item" {
                        list_references(params.get(4))
                    } else {
                        Vec::new()
                    };
                    raw_styled_items.push(RawStyledItem {
                        id,
                        name,
                        item,
                        styles,
                        over_riding,
                        over_riding_item,
                        style_context,
                    });
                }
            }
            "presentation_layer_assignment" => {
                let items = list_references(params.get(2));
                metadata.layers.push(LayerRecord {
                    id,
                    name: text_or_empty(params.first()),
                    description: text_or_empty(params.get(1)),
                    items,
                    visible: true,
                });
            }
            "invisibility" => {
                for param in params {
                    invisible.extend(list_references(Some(param)));
                }
            }
            "context_dependent_invisibility" => {
                metadata.context_dependent_invisibilities.push(
                    ContextDependentInvisibilityRecord {
                        entity_id: id,
                        items: list_references(params.first()),
                        presentation_context: reference_at(params, 1),
                    },
                );
            }
            _ if keyword == "text_style" || keyword.starts_with("text_style_with_") => {
                let box_characteristics = if keyword == "text_style_with_box_characteristics" {
                    characteristic_list(params.get(2))
                } else {
                    Vec::new()
                };
                raw_text_styles.insert(
                    id,
                    TextStyleRaw {
                        id,
                        name: text_or_empty(params.first()),
                        appearance: reference_param(params.get(1)),
                        box_characteristics,
                    },
                );
            }
            _ => {}
        }
    }

    for (&id, groups) in complex_groups {
        let Some((group_name, params)) = groups.iter().find(|(name, _)| {
            name.starts_with("styled_item")
                || name.starts_with("over_riding_styled_item")
                || name.starts_with("context_dependent_over_riding_styled_item")
        }) else {
            continue;
        };
        let mut lists: Vec<&Param> = Vec::new();
        let mut refs = Vec::new();
        for param in params {
            match param {
                Param::List(_) => lists.push(param),
                Param::Reference(item) => refs.push(*item),
                _ => {}
            }
        }
        let Some(item) = refs.first().copied() else {
            continue;
        };
        let styles = lists
            .first()
            .map(|param| list_references(Some(param)))
            .unwrap_or_default();
        let style_context = if group_name.starts_with("context_dependent_over_riding_styled_item") {
            lists
                .get(1)
                .map(|param| list_references(Some(param)))
                .unwrap_or_default()
        } else {
            Vec::new()
        };
        let name = groups
            .iter()
            .find(|(group, _)| group == "representation_item")
            .and_then(|(_, params)| text_or_empty(params.first()).into())
            .unwrap_or_default();
        let over_riding = group_name != "styled_item";
        raw_styled_items.push(RawStyledItem {
            id,
            name,
            item,
            styles,
            over_riding,
            over_riding_item: refs.get(1).copied(),
            style_context,
        });
    }
    raw_styled_items.sort_by_key(|entry| entry.id);
    let presentation_items: BTreeMap<u64, Vec<u64>> = metadata
        .presentation_representations
        .iter()
        .map(|record| (record.id, record.items.clone()))
        .collect();
    let mut pending: Vec<u64> = invisible.iter().copied().collect();
    while let Some(id) = pending.pop() {
        let Some(items) = presentation_items.get(&id) else {
            continue;
        };
        for &item in items {
            if invisible.insert(item) {
                pending.push(item);
            }
        }
    }
    let context_resolver = StyleContextResolver {
        assembly,
        data: context,
        cache: RefCell::new(BTreeMap::new()),
    };
    for record in &metadata.context_dependent_invisibilities {
        let Some(context) = record.presentation_context else {
            continue;
        };
        let Some(occurrence) = context_resolver.occurrence_of(context, 0) else {
            continue;
        };
        metadata
            .contextual_hidden_items
            .entry(occurrence)
            .or_default()
            .extend(record.items.iter().copied());
    }
    let assignment_contexts: BTreeMap<u64, u64> = style_assignments
        .iter()
        .filter_map(|assignment| assignment.context.map(|context| (assignment.id, context)))
        .collect();

    for layer in &mut metadata.layers {
        if invisible.contains(&layer.id) {
            layer.visible = false;
        }
    }

    let surface_tables = SurfaceStyleTables {
        sides: &surface_style_sides,
        usages: &surface_style_usages,
        side_styles: &surface_side_styles,
        fill_areas: &surface_style_fill_areas,
        fill_styles: &fill_area_styles,
        fill_colours: &fill_area_style_colours,
        renderings: &surface_style_renderings,
        rendering_modes: &rendering_modes,
        rendering_properties: &rendering_properties,
        transparencies: &surface_style_transparencies,
        boundaries: &surface_style_boundaries,
        parameter_lines: &surface_style_parameter_lines,
        parameter_line_counts: &parameter_line_counts,
        curve_styles: &raw_curve_styles,
        style_colours: &metadata.style_colours,
    };
    let resolved_surface_styles: Vec<SurfaceStyleRecord> = surface_style_usages
        .keys()
        .filter_map(|id| surface_tables.resolve(*id))
        .collect();
    for entry in raw_styled_items {
        let RawStyledItem {
            id,
            name,
            item,
            styles,
            over_riding,
            over_riding_item,
            style_context,
        } = entry;
        let mut colour = None;
        let mut curve_colour = None;
        let mut surface_styles = Vec::new();
        let mut curve_styles = Vec::new();
        let mut point_styles = Vec::new();
        let mut text_styles = Vec::new();
        for style_assignment in &styles {
            let candidates = match presentation_style_assignments.get(style_assignment) {
                Some(inner) => inner.as_slice(),
                None => std::slice::from_ref(style_assignment),
            };
            for style_ref in candidates {
                if let Some(surface) = surface_tables.resolve(*style_ref) {
                    if colour.is_none() {
                        colour = surface
                            .fill
                            .as_ref()
                            .or(surface.rendering.as_ref())
                            .map(|style_colour| style_colour.entity);
                    }
                    surface_styles.push(surface);
                    continue;
                }
                if let Some(curve) =
                    resolve_curve_style(*style_ref, &raw_curve_styles, &metadata.style_colours)
                {
                    if curve_colour.is_none() {
                        curve_colour = curve.colour.as_ref().map(|colour| colour.entity);
                    }
                    curve_styles.push(curve);
                    continue;
                }
                if let Some(point) =
                    resolve_point_style(*style_ref, &raw_point_styles, &metadata.style_colours)
                {
                    point_styles.push(point);
                    continue;
                }
                if let Some(text) = resolve_text_style(
                    *style_ref,
                    &raw_text_styles,
                    &text_font_colours,
                    &metadata.style_colours,
                ) {
                    text_styles.push(text);
                    continue;
                }
                if colour.is_none() {
                    if let Some(resolved) = direct_style_colour(
                        *style_ref,
                        &fill_area_styles,
                        &fill_area_style_colours,
                        &metadata.style_colours,
                    ) {
                        colour = Some(resolved.entity);
                    }
                }
            }
        }
        let assignment_context = styles
            .iter()
            .filter_map(|style_id| assignment_contexts.get(style_id).copied())
            .next_back();
        let contextual = assignment_context.is_some() || !style_context.is_empty();
        let face_item = item_is_face(instances, context, item);
        let curve_item = item_is_curve(instances, context, item);
        let context_occurrence = if let Some(context) = assignment_context {
            context_resolver.occurrence_of(context, 0)
        } else {
            style_context
                .iter()
                .rev()
                .find_map(|&context| context_resolver.occurrence_of(context, 0))
        };
        if let Some(colour) = colour {
            if contextual && face_item && context_occurrence.is_some() {
                if let Some(occurrence) = context_occurrence {
                    face_colour_assignments.push((over_riding, id, occurrence, item, colour));
                }
            } else {
                colour_assignments.push((over_riding, id, item, colour));
                if contextual {
                    if let Some(occurrence) = context_occurrence {
                        occurrence_colour_assignments.push((over_riding, id, occurrence, colour));
                    }
                } else {
                    plain_colour_assignments.push((over_riding, id, item, colour));
                }
            }
        }
        if let Some(colour) = curve_colour {
            curve_colour_assignments.push((over_riding, id, item, colour));
            if contextual {
                if let Some(occurrence) = context_occurrence {
                    contextual_curve_colour_assignments.push((
                        over_riding,
                        id,
                        occurrence,
                        item,
                        colour,
                    ));
                }
            } else {
                plain_curve_colour_assignments.push((over_riding, id, item, colour));
            }
        }
        let visible = !invisible.contains(&id);
        if !visible {
            if contextual {
                if let Some(occurrence) = context_occurrence {
                    if face_item {
                        metadata
                            .contextual_hidden_faces
                            .entry(occurrence)
                            .or_default()
                            .insert(item);
                    } else if curve_item {
                        metadata
                            .contextual_hidden_items
                            .entry(occurrence)
                            .or_default()
                            .insert(item);
                    } else {
                        metadata.hidden_items.insert(occurrence);
                    }
                }
            } else {
                metadata.hidden_items.insert(item);
            }
        }
        metadata.styled_items.push(StyledItemRecord {
            id,
            name,
            item,
            styles,
            colour,
            visible,
            over_riding,
            over_riding_item,
            style_context,
            context_occurrence,
            surface_styles,
            curve_styles,
            point_styles,
            text_styles,
        });
    }
    for assignments in [
        &mut colour_assignments,
        &mut plain_colour_assignments,
        &mut occurrence_colour_assignments,
        &mut curve_colour_assignments,
        &mut plain_curve_colour_assignments,
    ] {
        assignments.sort_by_key(|(overriding, id, ..)| (*overriding, *id));
    }
    face_colour_assignments.sort_by_key(|(overriding, id, ..)| (*overriding, *id));
    contextual_curve_colour_assignments.sort_by_key(|(overriding, id, ..)| (*overriding, *id));
    for (_, _, target, colour) in colour_assignments {
        metadata.item_colours.insert(target, colour);
    }
    for (_, _, target, colour) in plain_colour_assignments {
        metadata.plain_item_colours.insert(target, colour);
    }
    for (_, _, target, colour) in occurrence_colour_assignments {
        metadata.item_colours.insert(target, colour);
    }
    for (_, _, occurrence, face, colour) in face_colour_assignments {
        metadata
            .contextual_face_colours
            .entry(occurrence)
            .or_default()
            .insert(face, colour);
    }
    for (_, _, target, colour) in curve_colour_assignments {
        metadata.item_curve_colours.insert(target, colour);
    }
    for (_, _, target, colour) in plain_curve_colour_assignments {
        metadata.plain_curve_colours.insert(target, colour);
    }
    for (_, _, occurrence, target, colour) in contextual_curve_colour_assignments {
        metadata
            .contextual_curve_colours
            .entry(occurrence)
            .or_default()
            .insert(target, colour);
    }
    for layer in &metadata.layers {
        if !layer.visible {
            metadata.hidden_items.extend(layer.items.iter().copied());
        }
    }
    metadata.style_assignments = style_assignments;
    metadata.surface_styles = resolved_surface_styles;
    metadata.curve_styles = raw_curve_styles
        .keys()
        .filter_map(|id| resolve_curve_style(*id, &raw_curve_styles, &metadata.style_colours))
        .collect();
    metadata.point_styles = raw_point_styles
        .keys()
        .filter_map(|id| resolve_point_style(*id, &raw_point_styles, &metadata.style_colours))
        .collect();
    metadata.text_styles = raw_text_styles
        .keys()
        .filter_map(|id| {
            resolve_text_style(
                *id,
                &raw_text_styles,
                &text_font_colours,
                &metadata.style_colours,
            )
        })
        .collect();

    metadata
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;
    use crate::write::StepWriteOptions;

    #[test]
    fn colours_layers_and_names_follow_the_presentation_chain() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('base',#4);\n\
#6=ADVANCED_FACE('top face',(),#5,.T.);\n\
#7=STYLED_ITEM('',(#9),#6);\n\
#8=COLOUR_RGB('steel',0.25,0.5,0.75);\n\
#9=PRESENTATION_STYLE_ASSIGNMENT((#10));\n\
#10=SURFACE_STYLE_USAGE(.BOTH.,#11);\n\
#11=SURFACE_SIDE_STYLE('',(#12));\n\
#12=SURFACE_STYLE_FILL_AREA(#13);\n\
#13=FILL_AREA_STYLE('',(#14));\n\
#14=FILL_AREA_STYLE_COLOUR('',#8);\n\
#15=PRESENTATION_LAYER_ASSIGNMENT('L1','visible layer',(#6));\n\
#16=PRESENTATION_LAYER_ASSIGNMENT('L2','hidden layer',(#6));\n\
#17=INVISIBILITY((#16));\n\
#18=OVER_RIDING_STYLED_ITEM('',(#19),#6,#7);\n\
#19=PRESENTATION_STYLE_ASSIGNMENT((#20));\n\
#20=FILL_AREA_STYLE('',(#21));\n\
#21=FILL_AREA_STYLE_COLOUR('',#8);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert_eq!(file.item_name(6), Some("top face"));
        let colour = file.colour_of(6).unwrap();
        assert_eq!(colour.name, "steel");
        assert_eq!((colour.red, colour.green, colour.blue), (0.25, 0.5, 0.75));
        let layers = file.layers_of(6);
        assert_eq!(layers.len(), 2);
        assert_eq!(layers[0].name, "L1");
        assert_eq!(layers[0].description, "visible layer");
        assert!(layers[0].visible);
        assert_eq!(layers[1].name, "L2");
        assert!(!layers[1].visible);
        assert_eq!(file.metadata().styled_items.len(), 2);
        assert!(file.metadata().styled_items[1].over_riding);
        assert_eq!(file.metadata().styled_items[1].over_riding_item, Some(7));
        assert_eq!(file.metadata().style_assignments.len(), 2);
        assert_eq!(file.metadata().style_assignments[0].styles, vec![10]);
        assert_eq!(file.metadata().surface_styles.len(), 1);
        assert_eq!(file.metadata().surface_styles[0].id, 10);
        assert_eq!(file.metadata().styled_items[1].colour, Some(8));
        let item = &file.metadata().styled_items[0];
        assert_eq!(item.name, "");
        assert_eq!(item.surface_styles.len(), 1);
        assert_eq!(item.surface_styles[0].side, SurfaceSide::Both);
        assert_eq!(
            item.surface_styles[0].fill.as_ref().unwrap().rgb,
            Some([0.25, 0.5, 0.75])
        );
        assert_eq!(file.style_colour(8).unwrap().name, "steel");
        assert_eq!(file.styles_of(6).len(), 2);
    }

    #[test]
    fn invisibility_hides_styled_item_targets_and_hidden_layers() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('base',#4);\n\
#6=ADVANCED_FACE('hidden styled',(),#5,.T.);\n\
#7=ADVANCED_FACE('hidden layer',(),#5,.T.);\n\
#8=ADVANCED_FACE('plain',(),#5,.T.);\n\
#9=STYLED_ITEM('hide',(),#6);\n\
#10=INVISIBILITY((#9));\n\
#11=STYLED_ITEM('shown',(),#7);\n\
#12=PRESENTATION_LAYER_ASSIGNMENT('H','hidden',(#7));\n\
#13=INVISIBILITY((#12));\n\
#14=PRESENTATION_LAYER_ASSIGNMENT('V','visible',(#8));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert!(!file.item_visible(6));
        assert!(!file.item_visible(7));
        assert!(file.item_visible(8));
        assert!(file.metadata().hidden_items.contains(&6));
        assert!(file.metadata().hidden_items.contains(&7));
        assert!(!file.metadata().hidden_items.contains(&8));
        let styled = &file.metadata().styled_items;
        assert_eq!(styled.len(), 2);
        assert_eq!(styled[0].id, 9);
        assert!(!styled[0].visible);
        assert_eq!(styled[1].id, 11);
        assert!(styled[1].visible);
    }

    #[test]
    fn resolves_point_text_boundary_and_presentation_records() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('base',#4);\n\
#6=ADVANCED_FACE('face',(),#5,.T.);\n\
#10=COLOUR_RGB('ink',0.1,0.2,0.3);\n\
#11=CURVE_STYLE_FONT_PATTERN(0.25,0.125);\n\
#12=CURVE_STYLE_FONT('dash',(#11));\n\
#14=CURVE_STYLE('edge',#12,POSITIVE_LENGTH_MEASURE(0.5),#10);\n\
#15=SURFACE_STYLE_BOUNDARY(#14);\n\
#16=SURFACE_STYLE_PARAMETER_LINE(#14,(U_DIRECTION_COUNT(5),V_DIRECTION_COUNT(5)));\n\
#17=SURFACE_SIDE_STYLE('',(#15,#16));\n\
#18=SURFACE_STYLE_USAGE(.POSITIVE.,#17);\n\
#20=PRE_DEFINED_POINT_MARKER_SYMBOL('dot');\n\
#21=POINT_STYLE('marker',#20,POSITIVE_LENGTH_MEASURE(0.35),#10);\n\
#22=TEXT_STYLE_FOR_DEFINED_FONT(#10);\n\
#23=TEXT_STYLE_WITH_BOX_CHARACTERISTICS('text style',#22,(BOX_HEIGHT(3.0),BOX_WIDTH(3.999)));\n\
#24=EXTERNALLY_DEFINED_TEXT_FONT(IDENTIFIER('ROMANS.SHX'),#12);\n\
#25=PRESENTED_ITEM_REPRESENTATION(#27,#26);\n\
#26=APPLIED_PRESENTED_ITEM((#6));\n\
#27=PRESENTATION_VIEW('main_view',(#6),#4);\n\
#28=SURFACE_TEXTURE_REPRESENTATION('tex',(#6),#4);\n\
#30=PRESENTATION_STYLE_ASSIGNMENT((#18,#21,#23));\n\
#31=STYLED_ITEM('all',(#30),#6);\n\
#32=( ANNOTATION_OCCURRENCE() ANNOTATION_TEXT_OCCURRENCE() DRAUGHTING_ANNOTATION_OCCURRENCE() REPRESENTATION_ITEM('note') STYLED_ITEM((#33),#6) );\n\
#33=PRESENTATION_STYLE_ASSIGNMENT((#23));\n\
#34=MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('md',(#31),#4);\n\
#35=MECHANICAL_DESIGN_AND_DRAUGHTING_RELATIONSHIP('mr','desc',#34,#27);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let styled = &file.metadata().styled_items[0];
        assert_eq!(styled.name, "all");
        assert_eq!(styled.surface_styles.len(), 1);
        let surface = &styled.surface_styles[0];
        assert_eq!(surface.side, SurfaceSide::Positive);
        let boundary = surface.boundary.as_ref().unwrap();
        assert_eq!(boundary.id, 14);
        assert_eq!(boundary.width, Some(0.5));
        assert_eq!(boundary.colour.as_ref().unwrap().name, "ink");
        assert_eq!(surface.parameter_line.as_ref().unwrap().id, 14);
        assert_eq!(
            surface.parameter_line_counts,
            vec!["U_DIRECTION_COUNT(5)", "V_DIRECTION_COUNT(5)"]
        );
        assert_eq!(styled.point_styles.len(), 1);
        let point = &styled.point_styles[0];
        assert_eq!(point.name, "marker");
        assert_eq!(point.marker.as_deref(), Some("dot"));
        assert_eq!(point.size, Some(0.35));
        assert_eq!(point.colour.as_ref().unwrap().name, "ink");
        assert_eq!(styled.text_styles.len(), 1);
        let text_style = &styled.text_styles[0];
        assert_eq!(text_style.name, "text style");
        assert_eq!(text_style.colour.as_ref().unwrap().name, "ink");
        assert_eq!(text_style.box_characteristics.len(), 2);
        assert!(text_style.box_characteristics[0].starts_with("BOX_HEIGHT("));
        assert_eq!(file.metadata().styled_items.len(), 2);
        let complex = &file.metadata().styled_items[1];
        assert_eq!(complex.name, "note");
        assert_eq!(complex.item, 6);
        assert_eq!(complex.text_styles.len(), 1);

        let metadata = file.metadata();
        assert_eq!(metadata.curve_style_fonts.len(), 1);
        let font = &metadata.curve_style_fonts[0];
        assert_eq!(font.name, "dash");
        assert_eq!(font.patterns, vec![11]);
        assert_eq!(file.curve_font(12).unwrap().name, "dash");
        assert_eq!(metadata.curve_style_font_patterns.len(), 1);
        let pattern = &metadata.curve_style_font_patterns[0];
        assert_eq!(pattern.visible_length, Some(0.25));
        assert_eq!(pattern.invisible_length, Some(0.125));
        assert_eq!(metadata.externally_defined_text_fonts.len(), 1);
        let external = &metadata.externally_defined_text_fonts[0];
        assert_eq!(external.name, "ROMANS.SHX");
        assert_eq!(external.source, Some(12));
        assert_eq!(metadata.presented_items.len(), 1);
        assert_eq!(metadata.presented_items[0].presentation, Some(27));
        assert_eq!(metadata.presented_items[0].item, Some(26));
        assert_eq!(metadata.applied_presented_items.len(), 1);
        assert_eq!(metadata.applied_presented_items[0].items, vec![6]);
        assert_eq!(metadata.presentation_views.len(), 1);
        assert_eq!(metadata.presentation_views[0].name, "main_view");
        assert_eq!(metadata.presentation_views[0].items, vec![6]);
        assert_eq!(metadata.presentation_views[0].context, Some(4));
        assert_eq!(metadata.surface_texture_representations.len(), 1);
        assert_eq!(metadata.surface_texture_representations[0].name, "tex");
        assert_eq!(metadata.presentation_representations.len(), 1);
        assert_eq!(metadata.presentation_representations[0].name, "md");
        assert_eq!(metadata.presentation_representations[0].items, vec![31]);
        assert_eq!(metadata.presentation_representations[0].context, Some(4));
        assert_eq!(metadata.presentation_relationships.len(), 1);
        assert_eq!(metadata.presentation_relationships[0].name, "mr");
        assert_eq!(metadata.presentation_relationships[0].description, "desc");
        assert_eq!(metadata.presentation_relationships[0].rep_1, Some(34));
        assert_eq!(metadata.presentation_relationships[0].rep_2, Some(27));
    }

    #[test]
    fn group_relationships_and_cross_body_members_round_trip() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#34=ADVANCED_FACE('',(),#33,.T.);\n\
#60=GROUP('rootg','tag-root');\n\
#61=APPLIED_GROUP_ASSIGNMENT(#60,(#34,#99));\n\
#62=GROUP('subg','tag-sub');\n\
#63=APPLIED_GROUP_ASSIGNMENT(#62,(#1));\n\
#64=GROUP_RELATIONSHIP('contains','desc',#60,#62);\n\
#99=FUTURE_RECORD('non-topology member');\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert_eq!(file.metadata().group_relationships.len(), 1);
        let relationship = &file.metadata().group_relationships[0];
        assert_eq!(relationship.id, 64);
        assert_eq!(relationship.name.as_deref(), Some("contains"));
        assert_eq!(relationship.description.as_deref(), Some("desc"));
        assert_eq!(relationship.relating_group, Some(60));
        assert_eq!(relationship.related_group, Some(62));
        assert_eq!(file.group_members(60), vec![34, 99]);
        assert_eq!(file.group_members(62), vec![1]);
        assert_eq!(file.group_children(60), vec![62]);
        assert_eq!(file.group_parents(62), vec![60]);
        assert_eq!(file.group_descendants(60), vec![62]);
        let groups = file.document_groups();
        assert_eq!(groups.len(), 2);
        assert_eq!(groups[0].id, 60);
        assert_eq!(groups[0].description.as_deref(), Some("tag-root"));
        assert_eq!(groups[0].members, vec![34, 99]);
        assert_eq!(groups[0].children, vec![62]);
        assert_eq!(groups[1].parents, vec![60]);
        let written = crate::document::write_document_with_domain(
            &file,
            crate::document::DocumentDomain::Groups,
            &StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&written);
        assert_eq!(back.metadata.groups, file.metadata.groups);
        assert_eq!(
            back.metadata.group_assignments,
            file.metadata.group_assignments
        );
        assert_eq!(
            back.metadata.group_relationships,
            file.metadata.group_relationships
        );
        assert_eq!(back.document_groups(), groups);
        assert!(back.entities.contains_key(&99));
    }

    #[test]
    fn complex_group_entities_are_extracted_per_group() {
        let text = "ISO-10303-21;\nHEADER;\n\
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));ENDSEC;\nDATA;\n\
#1=(CLASS('class-group','class-desc') GROUP('plain-group','plain-desc'));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert_eq!(file.metadata.groups.len(), 2);
        assert_eq!(file.metadata.groups[0].keyword, "class");
        assert_eq!(file.metadata.groups[0].name, "class-group");
        assert_eq!(file.metadata.groups[1].keyword, "group");
        assert_eq!(file.metadata.groups[1].name, "plain-group");
        assert_eq!(file.document_groups().len(), 2);
        let written = crate::document::write_document_with_domain(
            &file,
            crate::document::DocumentDomain::Groups,
            &StepWriteOptions::default(),
        )
        .unwrap();
        assert!(
            written
                .contains("(CLASS('class-group','class-desc') GROUP('plain-group','plain-desc'))")
        );
        let back = parse_text(&written);
        assert_eq!(back.metadata.groups, file.metadata.groups);
    }

    #[test]
    fn group_subtypes_are_extracted_as_groups() {
        let text = "ISO-10303-21;\nHEADER;\n\
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));ENDSEC;\nDATA;\n\
#1=CLASS('class-group','class-desc');\n\
#2=PRODUCT_CONCEPT_FEATURE_CATEGORY_USAGE(#1,(#3));\n\
#3=PRODUCT('p','n','',(#4));\n\
#4=PRODUCT_CONTEXT('',#5,'mechanical');\n\
#5=APPLICATION_CONTEXT('core');\n\
#6=CHANGE_COMPOSITION_RELATIONSHIP('rel','desc',#1,#1);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert_eq!(file.metadata.groups.len(), 1);
        assert_eq!(file.metadata.groups[0].name, "class-group");
        assert_eq!(
            file.metadata.groups[0].description.as_deref(),
            Some("class-desc")
        );
        assert_eq!(file.metadata.group_assignments.len(), 1);
        assert_eq!(file.group_members(1), vec![3]);
        assert_eq!(file.metadata.group_relationships.len(), 1);
        assert_eq!(file.metadata.group_relationships[0].relating_group, Some(1));
        assert_eq!(file.metadata.group_relationships[0].related_group, Some(1));
        let written = crate::document::write_document_with_domain(
            &file,
            crate::document::DocumentDomain::Groups,
            &StepWriteOptions::default(),
        )
        .unwrap();
        assert!(written.contains("CLASS('class-group'"));
        assert!(written.contains("PRODUCT_CONCEPT_FEATURE_CATEGORY_USAGE("));
        assert!(written.contains("CHANGE_COMPOSITION_RELATIONSHIP("));
        let back = parse_text(&written);
        assert_eq!(back.metadata.groups, file.metadata.groups);
        assert_eq!(
            back.metadata.group_assignments,
            file.metadata.group_assignments
        );
        assert_eq!(
            back.metadata.group_relationships,
            file.metadata.group_relationships
        );
    }

    #[test]
    fn resolves_predefined_colours_rendering_transparency_and_curve_styles() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('base',#4);\n\
#6=ADVANCED_FACE('top face',(),#5,.T.);\n\
#8=DRAUGHTING_PRE_DEFINED_COLOUR('green');\n\
#9=DRAUGHTING_PRE_DEFINED_CURVE_FONT('continuous');\n\
#10=CURVE_STYLE('edge',#9,POSITIVE_LENGTH_MEASURE(0.25),#8);\n\
#11=SURFACE_STYLE_TRANSPARENT(0.25);\n\
#12=SURFACE_STYLE_RENDERING_WITH_PROPERTIES(.CONSTANT_SHADING.,#8,(#11));\n\
#13=FILL_AREA_STYLE_COLOUR('',#8);\n\
#14=FILL_AREA_STYLE('',(#13));\n\
#15=SURFACE_STYLE_FILL_AREA(#14);\n\
#16=SURFACE_SIDE_STYLE('',(#15,#12));\n\
#17=SURFACE_STYLE_USAGE(.BOTH.,#16);\n\
#18=PRESENTATION_STYLE_BY_CONTEXT((#17,#10),#6);\n\
#19=STYLED_ITEM('styled',(#18),#6);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert_eq!(pre_defined_colour_rgb("green"), Some([0.0, 1.0, 0.0]));
        assert_eq!(pre_defined_colour_rgb("Green"), Some([0.0, 1.0, 0.0]));
        assert_eq!(pre_defined_colour_rgb("chartreuse"), None);
        let styled = &file.metadata().styled_items[0];
        assert_eq!(styled.name, "styled");
        assert_eq!(styled.colour, Some(8));
        assert_eq!(styled.surface_styles.len(), 1);
        let surface = &styled.surface_styles[0];
        assert_eq!(surface.side, SurfaceSide::Both);
        let fill = surface.fill.as_ref().unwrap();
        assert!(fill.pre_defined);
        assert_eq!(fill.name, "green");
        assert_eq!(fill.rgb, Some([0.0, 1.0, 0.0]));
        assert_eq!(surface.rendering.as_ref().unwrap().entity, 8);
        assert_eq!(surface.transparency, Some(0.25));
        assert_eq!(styled.curve_styles.len(), 1);
        let curve = &styled.curve_styles[0];
        assert_eq!(curve.id, 10);
        assert_eq!(curve.name, "edge");
        assert_eq!(curve.font, Some(9));
        assert_eq!(curve.width, Some(0.25));
        assert_eq!(curve.colour.as_ref().unwrap().name, "green");
        let colour = file.colour_of(6).unwrap();
        assert_eq!((colour.red, colour.green, colour.blue), (0.0, 1.0, 0.0));
    }
}
