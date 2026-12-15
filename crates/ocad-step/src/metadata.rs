//! Presentation metadata: item names, colours, and layers.
//!
//! The extraction follows the STEP presentation chain: a `STYLED_ITEM` (or
//! `OVER_RIDING_STYLED_ITEM`) names a target item and a list of
//! `PRESENTATION_STYLE_ASSIGNMENT` entities; each assignment carries a
//! surface style usage / side style / fill area style / fill area style
//! colour chain ending at a `COLOUR_RGB`. Layers come from
//! `PRESENTATION_LAYER_ASSIGNMENT` and `INVISIBILITY` marks a layer hidden.
//! Products, occurrences, and placements are extracted separately in
//! [`crate::assembly`]; this module stores per-item names for shape and
//! topology entities (the reference reader names product and occurrence
//! labels from the product chain and leaves item names to the caller).
//!
//! Content problems never fail the read: an unresolved style link simply
//! leaves the styled item without a colour, matching the reference reader's
//! tolerant metadata pass.

use std::collections::BTreeMap;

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

/// One `STYLED_ITEM` / `OVER_RIDING_STYLED_ITEM` with the resolved fill
/// colour entity, when the style chain reaches a `COLOUR_RGB`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StyledItemRecord {
    /// Styled item entity id.
    pub id: u64,
    /// Target item entity id.
    pub item: u64,
    /// Presentation style assignment references.
    pub styles: Vec<u64>,
    /// Resolved `COLOUR_RGB` entity id, if any.
    pub colour: Option<u64>,
    /// Whether this record is an `OVER_RIDING_STYLED_ITEM`.
    pub over_riding: bool,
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
    /// `COLOUR_RGB` entities by entity id.
    pub colours: BTreeMap<u64, ColourRgb>,
    /// Styled item records in entity-id order.
    pub styled_items: Vec<StyledItemRecord>,
    /// Resolved target item -> `COLOUR_RGB` entity id.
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

    /// Layers containing `item`, in entity-id order.
    pub fn layers_of(&self, item: u64) -> Vec<&LayerRecord> {
        self.metadata
            .layers
            .iter()
            .filter(|layer| layer.items.contains(&item))
            .collect()
    }
}

fn text_of(p: Option<&Param>) -> String {
    match p {
        Some(Param::Str(value)) => value.clone(),
        _ => String::new(),
    }
}

fn number_of(p: Option<&Param>) -> Option<f64> {
    match p {
        Some(Param::Real(value)) => Some(*value),
        Some(Param::Int(value)) => Some(*value as f64),
        _ => None,
    }
}

fn ref_of(p: Option<&Param>) -> Option<u64> {
    match p {
        Some(Param::Reference(id)) => Some(*id),
        _ => None,
    }
}

fn refs_of_list(p: Option<&Param>) -> Vec<u64> {
    match p {
        Some(Param::List(items)) => items
            .iter()
            .filter_map(|item| match item {
                Param::Reference(id) => Some(*id),
                _ => None,
            })
            .collect(),
        _ => Vec::new(),
    }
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

fn fill_area_colour(
    style_id: u64,
    fill_area_styles: &BTreeMap<u64, Vec<u64>>,
    fill_area_style_colours: &BTreeMap<u64, u64>,
    colours: &BTreeMap<u64, ColourRgb>,
) -> Option<u64> {
    let parts = fill_area_styles.get(&style_id)?;
    for part in parts {
        if let Some(colour) = fill_area_style_colours.get(part) {
            if colours.contains_key(colour) {
                return Some(*colour);
            }
        }
    }
    None
}

fn resolve_style_colour(
    style_ref: u64,
    surface_style_usages: &BTreeMap<u64, u64>,
    surface_side_styles: &BTreeMap<u64, Vec<u64>>,
    surface_style_fill_areas: &BTreeMap<u64, u64>,
    fill_area_styles: &BTreeMap<u64, Vec<u64>>,
    fill_area_style_colours: &BTreeMap<u64, u64>,
    colours: &BTreeMap<u64, ColourRgb>,
) -> Option<u64> {
    if let Some(side_ref) = surface_style_usages.get(&style_ref) {
        if let Some(side_items) = surface_side_styles.get(side_ref) {
            for item in side_items {
                if let Some(fill_ref) = surface_style_fill_areas.get(item) {
                    if let Some(colour) = fill_area_colour(
                        *fill_ref,
                        fill_area_styles,
                        fill_area_style_colours,
                        colours,
                    ) {
                        return Some(colour);
                    }
                }
            }
        }
    }
    if let Some(colour) = fill_area_colour(
        style_ref,
        fill_area_styles,
        fill_area_style_colours,
        colours,
    ) {
        return Some(colour);
    }
    if let Some(colour) = fill_area_style_colours.get(&style_ref) {
        if colours.contains_key(colour) {
            return Some(*colour);
        }
    }
    colours.contains_key(&style_ref).then_some(style_ref)
}

/// Extracts presentation metadata from the buffered instances into `file`.
/// Called once from [`crate::geom::GeometryMapper::finalize`].
pub(crate) fn extract_metadata(instances: &BTreeMap<u64, Entity>, file: &mut MappedFile) {
    let mut metadata = MetadataModel::default();

    let mut surface_style_usages: BTreeMap<u64, u64> = BTreeMap::new();
    let mut surface_side_styles: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut surface_style_fill_areas: BTreeMap<u64, u64> = BTreeMap::new();
    let mut fill_area_styles: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut fill_area_style_colours: BTreeMap<u64, u64> = BTreeMap::new();
    let mut presentation_style_assignments: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut raw_styled_items: Vec<(u64, u64, Vec<u64>, bool)> = Vec::new();
    let mut invisible: Vec<u64> = Vec::new();

    for (&id, entity) in instances {
        let groups: Vec<&str> = entity.keyword.split('&').collect();
        let simple = groups.len() == 1;
        let keyword = entity.keyword.as_str();
        let params = &entity.params;
        if simple && carries_item_name(&groups) {
            let name = text_of(params.first());
            if !name.is_empty() {
                metadata.item_names.insert(id, name);
            }
        }
        if !simple {
            continue;
        }
        match keyword {
            "colour_rgb" => {
                let name = text_of(params.first());
                let values = (
                    number_of(params.get(1)),
                    number_of(params.get(2)),
                    number_of(params.get(3)),
                );
                if let (Some(red), Some(green), Some(blue)) = values {
                    metadata.colours.insert(
                        id,
                        ColourRgb {
                            name,
                            red,
                            green,
                            blue,
                        },
                    );
                }
            }
            "fill_area_style_colour" => {
                if let Some(colour) = ref_of(params.get(1)) {
                    fill_area_style_colours.insert(id, colour);
                }
            }
            "fill_area_style" => {
                let parts = refs_of_list(params.get(1));
                fill_area_styles.insert(id, parts);
            }
            "surface_style_fill_area" => {
                if let Some(fill) = ref_of(params.first()) {
                    surface_style_fill_areas.insert(id, fill);
                }
            }
            "surface_side_style" => {
                let styles = refs_of_list(params.get(1));
                surface_side_styles.insert(id, styles);
            }
            "surface_style_usage" => {
                if let Some(side) = ref_of(params.get(1)) {
                    surface_style_usages.insert(id, side);
                }
            }
            "presentation_style_assignment" => {
                let styles = refs_of_list(params.first());
                presentation_style_assignments.insert(id, styles);
            }
            "styled_item" | "over_riding_styled_item" => {
                if let Some(item) = ref_of(params.get(2)) {
                    let styles = refs_of_list(params.get(1));
                    raw_styled_items.push((id, item, styles, keyword == "over_riding_styled_item"));
                }
            }
            "presentation_layer_assignment" => {
                let items = refs_of_list(params.get(2));
                metadata.layers.push(LayerRecord {
                    id,
                    name: text_of(params.first()),
                    description: text_of(params.get(1)),
                    items,
                    visible: true,
                });
            }
            "invisibility" => {
                for param in params {
                    invisible.extend(refs_of_list(Some(param)));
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

    for (id, item, styles, over_riding) in raw_styled_items {
        let mut colour = None;
        'styles: for style_assignment in &styles {
            let candidates = match presentation_style_assignments.get(style_assignment) {
                Some(inner) => inner.as_slice(),
                None => std::slice::from_ref(style_assignment),
            };
            for style_ref in candidates {
                if let Some(resolved) = resolve_style_colour(
                    *style_ref,
                    &surface_style_usages,
                    &surface_side_styles,
                    &surface_style_fill_areas,
                    &fill_area_styles,
                    &fill_area_style_colours,
                    &metadata.colours,
                ) {
                    colour = Some(resolved);
                    break 'styles;
                }
            }
        }
        if let Some(colour) = colour {
            metadata.item_colours.insert(item, colour);
        }
        metadata.styled_items.push(StyledItemRecord {
            id,
            item,
            styles,
            colour,
            over_riding,
        });
    }

    file.metadata = metadata;
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use crate::geom::GeometryMapper;
    use crate::parser::Driver;

    fn parse_text(text: &str) -> crate::geom::MappedFile {
        let mut driver = Driver::new();
        let mut mapper = GeometryMapper::new();
        driver.feed(text.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        mapper.finalize().unwrap()
    }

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
    }
}
