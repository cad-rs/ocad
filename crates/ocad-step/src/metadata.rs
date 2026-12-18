//! Presentation metadata: item names, colours, styles, and layers.
//!
//! The extraction follows the STEP presentation chains: a `STYLED_ITEM` (or
//! `OVER_RIDING_STYLED_ITEM`) names a target item and a list of
//! `PRESENTATION_STYLE_ASSIGNMENT` (or `PRESENTATION_STYLE_BY_CONTEXT`)
//! entities. Surface styles resolve through the surface style usage / side
//! style / fill area or rendering chain and carry the fill colour, rendering
//! colour and transparency; curve styles carry their width, font reference and
//! colour. Colours may be `COLOUR_RGB` or `DRAUGHTING_PRE_DEFINED_COLOUR`
//! (the eight ISO 10303-46 names have a fixed RGB table). Layers come from
//! `PRESENTATION_LAYER_ASSIGNMENT` and `INVISIBILITY` marks a layer hidden.
//! Products, occurrences, and placements are extracted separately in
//! [`crate::assembly`]; this module stores per-item names for shape and
//! topology entities (the reference reader names product and occurrence
//! labels from the product chain and leaves item names to the caller).
//!
//! Content problems never fail the read: an unresolved style link simply
//! leaves the styled item without that style, matching the reference reader's
//! tolerant metadata pass.

use std::collections::BTreeMap;

use crate::access::{enum_at, list_references, number_param, reference_param, text_or_empty};
use crate::geom::MappedFile;
use crate::parser::Entity;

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
    /// Surface side.
    pub side: SurfaceSide,
    /// Fill area colour, when present.
    pub fill: Option<StyleColour>,
    /// Rendering colour, when present.
    pub rendering: Option<StyleColour>,
    /// Transparency in `0..=1` as written (0 opaque, 1 invisible).
    pub transparency: Option<f64>,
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
    /// Whether this record is an `OVER_RIDING_STYLED_ITEM` or
    /// `CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM`.
    pub over_riding: bool,
    /// Resolved surface styles in written order.
    pub surface_styles: Vec<SurfaceStyleRecord>,
    /// Resolved curve styles in written order.
    pub curve_styles: Vec<CurveStyleRecord>,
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
    /// Styled item records in entity-id order.
    pub styled_items: Vec<StyledItemRecord>,
    /// Resolved target item -> colour entity id.
    pub item_colours: BTreeMap<u64, u64>,
    /// Layer assignments in entity-id order.
    pub layers: Vec<LayerRecord>,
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

    /// Resolved RGB colour of a styled item target.
    pub fn colour_of(&self, item: u64) -> Option<&ColourRgb> {
        let colour = self.metadata.item_colours.get(&item)?;
        self.metadata.colours.get(colour)
    }

    /// Resolved style colour entity by id.
    pub fn style_colour(&self, id: u64) -> Option<&StyleColour> {
        self.metadata.style_colours.get(&id)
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

fn carries_item_name(groups: &[&str]) -> bool {
    let has = |name: &str| groups.contains(&name);
    has("advanced_face")
        || has("face_surface")
        || has("closed_shell")
        || has("open_shell")
        || has("oriented_closed_shell")
        || has("oriented_open_shell")
        || has("manifold_solid_brep")
        || has("brep_with_voids")
        || has("shell_based_surface_model")
        || has("edge_curve")
        || has("oriented_edge")
        || has("vertex_point")
        || has("edge_loop")
        || has("vertex_loop")
        || has("face_bound")
        || has("face_outer_bound")
        || has("pcurve")
        || has("surface_curve")
        || has("seam_curve")
        || groups.iter().any(|g| g.ends_with("shape_representation"))
}

struct CurveStyleRaw {
    id: u64,
    name: String,
    font: Option<u64>,
    width: Option<f64>,
    colour: Option<u64>,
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
    rendering_properties: &'a BTreeMap<u64, Vec<u64>>,
    transparencies: &'a BTreeMap<u64, f64>,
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
        let mut transparency = None;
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
            }
        }
        Some(SurfaceStyleRecord {
            side,
            fill,
            rendering,
            transparency,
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

/// Extracts presentation metadata from the buffered instances into `file`.
/// Called once from [`crate::geom::GeometryMapper::finalize`].
pub(crate) fn extract_metadata(instances: &BTreeMap<u64, Entity>, file: &mut MappedFile) {
    let mut metadata = MetadataModel::default();

    let mut surface_style_sides: BTreeMap<u64, SurfaceSide> = BTreeMap::new();
    let mut surface_style_usages: BTreeMap<u64, u64> = BTreeMap::new();
    let mut surface_side_styles: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut surface_style_fill_areas: BTreeMap<u64, u64> = BTreeMap::new();
    let mut fill_area_styles: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut fill_area_style_colours: BTreeMap<u64, u64> = BTreeMap::new();
    let mut surface_style_renderings: BTreeMap<u64, u64> = BTreeMap::new();
    let mut rendering_properties: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut surface_style_transparencies: BTreeMap<u64, f64> = BTreeMap::new();
    let mut raw_curve_styles: BTreeMap<u64, CurveStyleRaw> = BTreeMap::new();
    let mut presentation_style_assignments: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut raw_styled_items: Vec<(u64, String, u64, Vec<u64>, bool)> = Vec::new();
    let mut invisible: Vec<u64> = Vec::new();

    for (&id, entity) in instances {
        let groups: Vec<&str> = entity.keyword.split('&').collect();
        let simple = groups.len() == 1;
        let keyword = entity.keyword.as_str();
        let params = &entity.params;
        if simple && carries_item_name(&groups) {
            let name = text_or_empty(params.first());
            if !name.is_empty() {
                metadata.item_names.insert(id, name);
            }
        }
        if !simple {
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
                            name,
                            rgb: Some([red, green, blue]),
                            pre_defined: false,
                        },
                    );
                }
            }
            "draughting_pre_defined_colour" => {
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
                        name,
                        rgb,
                        pre_defined: true,
                    },
                );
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
            "presentation_style_assignment" | "presentation_style_by_context" => {
                let styles = list_references(params.first());
                presentation_style_assignments.insert(id, styles);
            }
            "styled_item"
            | "over_riding_styled_item"
            | "context_dependent_over_riding_styled_item" => {
                if let Some(item) = reference_param(params.get(2)) {
                    let styles = list_references(params.get(1));
                    let name = text_or_empty(params.first());
                    raw_styled_items.push((id, name, item, styles, keyword != "styled_item"));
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
            "invisibility" | "context_dependent_invisibility" => {
                for param in params {
                    invisible.extend(list_references(Some(param)));
                }
            }
            _ => {}
        }
    }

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
        rendering_properties: &rendering_properties,
        transparencies: &surface_style_transparencies,
        style_colours: &metadata.style_colours,
    };
    for (id, name, item, styles, over_riding) in raw_styled_items {
        let mut colour = None;
        let mut surface_styles = Vec::new();
        let mut curve_styles = Vec::new();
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
                    curve_styles.push(curve);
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
        if let Some(colour) = colour {
            metadata.item_colours.insert(item, colour);
        }
        metadata.styled_items.push(StyledItemRecord {
            id,
            name,
            item,
            styles,
            colour,
            over_riding,
            surface_styles,
            curve_styles,
        });
    }

    file.metadata = metadata;
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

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
