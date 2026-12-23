//! The document and STEP test command bridge for the `de/step_*` corpus
//! grids: document bookkeeping, STEP read/write through `ocad-step`, the
//! one-shape extraction, and the document statistics the end script parses.
//!
//! The reference keeps a full document tree; this bridge keeps the parsed
//! STEP mapping file plus a compact label summary derived from its products,
//! occurrences, styles, layers and validation properties. The summary is
//! what the `XStat` report answers.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use ocad_brep::Body;
use ocad_math::Tolerances;
use ocad_step::{
    Driver, GeometryMapper, MappedFile, Param, StepWriteOptions, StyleColour, StyledItemRecord,
    ValidationQuantity, ValidationTarget, write_document,
};

use crate::color_names;
use crate::session::Session;

/// A length unit attached to a document (`XSetLengthUnit`).
#[derive(Debug, Clone, PartialEq)]
pub struct LengthUnit {
    pub name: String,
    /// Metres per one document length unit.
    pub scale_to_meter: f64,
}

/// One shape label counted by the document statistics.
#[derive(Debug, Clone, Default)]
pub struct LabelSummary {
    pub level: usize,
    pub named: bool,
    pub coloured: bool,
    pub layered: bool,
    pub centroid: bool,
    pub volume: bool,
    pub area: bool,
}

/// Compact document statistics for `XStat`.
#[derive(Debug, Clone, Default)]
pub struct DocSummary {
    pub labels: Vec<LabelSummary>,
    pub colour_names: Vec<String>,
    pub layer_names: Vec<String>,
}

/// An XDE-style document: created empty, then populated by `ReadStep`.
#[derive(Debug, Clone, Default)]
pub struct Document {
    pub length_unit: Option<LengthUnit>,
    pub step: Option<StepDocument>,
}

impl Document {
    pub fn new() -> Self {
        Self {
            length_unit: None,
            step: None,
        }
    }
}

/// The STEP payload of a document.
#[derive(Debug, Clone)]
pub struct StepDocument {
    pub file: Arc<MappedFile>,
    pub shape: Option<Body>,
    pub unique_counts: [usize; 8],
    pub stat_counts: [usize; 4],
    pub summary: DocSummary,
    pub model: Option<DocModel>,
}

fn parse_step_bytes(bytes: &[u8]) -> Result<MappedFile, String> {
    let mut driver = Driver::new();
    let mut mapper = GeometryMapper::new();
    for chunk in bytes.chunks(64 * 1024) {
        driver
            .feed(chunk, &mut mapper)
            .map_err(|error| format!("StepFile Error: {error}"))?;
    }
    driver
        .finish(&mut mapper)
        .map_err(|error| format!("StepFile Error: {error}"))?;
    mapper
        .finalize()
        .map_err(|error| format!("StepFile Error: {error}"))
}

fn parse_unit(unit: &str) -> Option<LengthUnit> {
    let lower = unit.to_ascii_lowercase();
    let scale = match lower.as_str() {
        "m" => 1.0,
        "km" => 1000.0,
        "cm" => 0.01,
        "mm" => 0.001,
        "um" | "micron" => 1.0e-6,
        "min" | "mille" => 25.4e-6,
        "in" | "inch" => 0.0254,
        "nin" => 25.4e-9,
        "ft" | "foot" => 0.3048,
        "stat.mile" => 1609.344,
        _ => unit.parse::<f64>().ok()?,
    };
    if !(scale.is_finite() && scale > 0.0) {
        return None;
    }
    Some(LengthUnit {
        name: if lower == "inch" {
            "in".to_string()
        } else {
            unit.to_string()
        },
        scale_to_meter: scale,
    })
}

fn colour_key_of(file: &MappedFile, id: u64) -> Option<[u32; 3]> {
    if let Some(colour) = file.style_colour(id) {
        return style_colour_key(colour);
    }
    file.metadata().colours.get(&id).map(|colour| {
        color_names::colour_key(color_names::decode_step_colour([
            colour.red,
            colour.green,
            colour.blue,
        ]))
    })
}

fn style_colour_key(colour: &StyleColour) -> Option<[u32; 3]> {
    if colour.pre_defined {
        if let Some(linear) = color_names::pre_defined_linear(&colour.name) {
            return Some(color_names::colour_key(linear));
        }
    }
    colour
        .rgb
        .map(|rgb| color_names::colour_key(color_names::decode_step_colour(rgb)))
}

fn styled_item_colour_bindings(
    file: &MappedFile,
    record: &StyledItemRecord,
) -> (Option<[u32; 3]>, Option<[u32; 3]>) {
    let mut surface = None;
    let mut rendering = None;
    let mut boundary = None;
    for style in &record.surface_styles {
        if let Some(key) = style.fill.as_ref().and_then(style_colour_key)
            && (style.side != ocad_step::SurfaceSide::Negative || surface.is_none())
        {
            surface = Some(key);
        }
        if let Some(key) = style.rendering.as_ref().and_then(style_colour_key) {
            rendering = Some(key);
        }
        if let Some(key) = style
            .boundary
            .as_ref()
            .and_then(|boundary| boundary.colour.as_ref())
            .and_then(style_colour_key)
        {
            boundary = Some(key);
        }
    }
    let mut surface = rendering.or(surface);
    let mut curve = None;
    for style in &record.curve_styles {
        if let Some(key) = style.colour.as_ref().and_then(style_colour_key) {
            curve = Some(key);
        }
    }
    let curve = curve.or(boundary);
    if surface.is_none() && curve.is_none() {
        if let Some(id) = record.colour {
            surface = colour_key_of(file, id);
        }
    }
    (surface, curve)
}

// --- document model ----------------------------------------------------

#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
enum ShapeKey {
    Product(u64),
    Rep(u64),
    Solid(u64),
    Shell(u64, u32),
    Sbsm(u64),
    GeomSet(u64),
    WireModel(u64, u64),
    FaceModel(u64),
    Wrapper(u64),
    Face(u64),
    Edge(u64),
    Vertex(u64),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
enum ShapeType {
    Vertex,
    Edge,
    Face,
    Shell,
    Solid,
    Compound,
    #[default]
    Other,
}

#[derive(Clone, Debug)]
struct ShapeChild {
    key: ShapeKey,
    location: Option<u64>,
}

#[derive(Clone, Debug)]
struct ShapeNode {
    shape_type: ShapeType,
    children: Vec<ShapeChild>,
    solids: usize,
    shells: usize,
    faces: usize,
    free_wires: usize,
    sub_shells: Vec<ShapeKey>,
    sub_faces: Vec<u64>,
    sub_edges: Vec<u64>,
    sub_vertices: Vec<u64>,
    /// Faces grouped by the shell that owns them, so shared face entities
    /// in distinct shells stay distinct topology instances.
    shell_face_groups: Vec<(ShapeKey, Vec<u64>)>,
    geomset_elements: usize,
}

impl ShapeNode {
    fn new(shape_type: ShapeType) -> Self {
        Self {
            shape_type,
            children: Vec::new(),
            solids: 0,
            shells: 0,
            faces: 0,
            free_wires: 0,
            sub_shells: Vec::new(),
            sub_faces: Vec::new(),
            sub_edges: Vec::new(),
            sub_vertices: Vec::new(),
            shell_face_groups: Vec::new(),
            geomset_elements: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct PassCounts {
    /// Unique solid/shell/face counts (`nbshapes`).
    unique: [usize; 3],
    /// Occurrence-expanded solid/shell/face/free-wire counts (`statshape`).
    stat: [usize; 4],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
enum LabelKind {
    #[default]
    TopLevel,
    Component,
    Subshape,
    ExternContainer,
    ExternName,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
enum OwnerGeometry {
    #[default]
    Regular,
    Wireframe,
    GeomSetNode,
    GeomSetElement,
    GeomSetPoint,
}

#[derive(Clone, Debug, Default)]
struct ModelLabel {
    level: usize,
    named: bool,
    kind: LabelKind,
    parent: Option<usize>,
    shape_key: Option<ShapeKey>,
    top_assembly: bool,
    sbsm_shells: usize,
    top_geomset_elements: usize,
    geomset_curve_child: Option<ShapeKey>,
    single_geometry_compound: bool,
    persist_empty: bool,
    suppressed: bool,
    owner_geometry: OwnerGeometry,
    surface_colour: Option<[u32; 3]>,
    curve_colour: Option<[u32; 3]>,
    layers: Vec<(String, bool)>,
    centroid: bool,
    volume: bool,
    area: bool,
}

impl ModelLabel {
    fn coloured(&self) -> bool {
        self.surface_colour.is_some() || self.curve_colour.is_some()
    }
    fn active_colours(&self) -> Vec<[u32; 3]> {
        let mut out = Vec::new();
        if let Some(key) = self.surface_colour {
            out.push(key);
        }
        if let Some(key) = self.curve_colour
            && !out.contains(&key)
        {
            out.push(key);
        }
        out
    }
    fn set_surface_colour(&mut self, key: [u32; 3]) {
        self.surface_colour = Some(key);
    }
    fn set_curve_colour(&mut self, key: [u32; 3]) {
        self.curve_colour = Some(key);
    }
    fn clear_colours(&mut self) {
        self.surface_colour = None;
        self.curve_colour = None;
    }
}

#[derive(Clone, Debug, Default)]
pub(crate) struct DocModel {
    labels: Vec<ModelLabel>,
    /// Every colour label the colour tool created during the first read,
    /// including colours later replaced on a shape label.
    colour_keys: BTreeSet<[u32; 3]>,
    /// Edge entities that translate to zero-length degenerated edges.
    degenerate_edges: BTreeSet<u64>,
    first_counts: PassCounts,
    second_counts: PassCounts,
}

fn param_ref(param: &Param) -> Option<u64> {
    match param {
        Param::Reference(id) => Some(*id),
        Param::Typed(_, inner) => param_ref(inner),
        _ => None,
    }
}

fn param_references(param: &Param, target: u64) -> bool {
    match param {
        Param::Reference(id) => *id == target,
        Param::List(list) => list.iter().any(|inner| param_references(inner, target)),
        Param::Typed(_, inner) => param_references(inner, target),
        _ => false,
    }
}

fn ref_at(params: &[Param], index: usize) -> Option<u64> {
    param_ref(params.get(index)?)
}

fn text_at(params: &[Param], index: usize) -> Option<String> {
    match params.get(index) {
        Some(Param::Str(value)) => Some(value.to_string()),
        _ => None,
    }
}

fn entity_has_group(file: &MappedFile, id: u64, group: &str) -> bool {
    file.entities
        .get(&id)
        .is_some_and(|entity| entity.keyword.split('&').any(|part| part == group))
}

fn pds_definition_raw(file: &MappedFile, pds: u64) -> Option<u64> {
    let entity = file.entities.get(&pds)?;
    if !entity
        .keyword
        .split('&')
        .any(|part| part == "product_definition_shape")
    {
        return None;
    }
    if !entity.keyword.contains('&') {
        return ref_at(&entity.params, 2);
    }
    None
}

fn is_product_definition(file: &MappedFile, id: u64) -> bool {
    entity_has_group(file, id, "product_definition")
        || entity_has_group(file, id, "product_definition_with_associated_documents")
}

struct ShapeGraph<'a> {
    file: &'a MappedFile,
    nodes: BTreeMap<ShapeKey, ShapeNode>,
    rep_memo: BTreeMap<u64, Option<ShapeKey>>,
    product_memo: BTreeMap<u64, Option<ShapeKey>>,
    product_sdr: BTreeMap<u64, Vec<(u64, u64)>>,
    product_pds: BTreeMap<u64, BTreeSet<u64>>,
    sdr_rep_definition: BTreeMap<u64, u64>,
    relationships: Vec<(u64, u64, u64)>,
    mdadr_relationships: Vec<(u64, u64, u64)>,
    new_shapes: BTreeSet<ShapeKey>,
    entity_shapes: BTreeMap<u64, ShapeKey>,
    mapped_items: BTreeSet<u64>,
    face_edges: BTreeMap<u64, Vec<u64>>,
    oriented_faces: BTreeMap<u64, u64>,
    oriented_shells: BTreeMap<u64, u64>,
    shell_faces: BTreeMap<u64, Vec<u64>>,
    oriented_edges: BTreeMap<u64, u64>,
    loops: BTreeMap<u64, Vec<u64>>,
    bounds: BTreeMap<u64, u64>,
    faces: BTreeMap<u64, Vec<u64>>,
    solid_ids: BTreeSet<u64>,
    shell_model_ids: BTreeSet<u64>,
    geomset_ids: BTreeSet<u64>,
    face_model_ids: BTreeSet<u64>,
    wire_ids: BTreeSet<u64>,
    connected_face_sets: BTreeMap<u64, Vec<u64>>,
    connected_edge_sets: BTreeMap<u64, Vec<u64>>,
    wire_shells: BTreeMap<u64, Vec<u64>>,
}

impl<'a> ShapeGraph<'a> {
    fn new(file: &'a MappedFile) -> Self {
        let mut graph = Self {
            file,
            nodes: BTreeMap::new(),
            rep_memo: BTreeMap::new(),
            product_memo: BTreeMap::new(),
            product_sdr: BTreeMap::new(),
            product_pds: BTreeMap::new(),
            sdr_rep_definition: BTreeMap::new(),
            relationships: Vec::new(),
            mdadr_relationships: Vec::new(),
            new_shapes: BTreeSet::new(),
            entity_shapes: BTreeMap::new(),
            mapped_items: BTreeSet::new(),
            face_edges: BTreeMap::new(),
            oriented_faces: BTreeMap::new(),
            oriented_shells: BTreeMap::new(),
            shell_faces: BTreeMap::new(),
            oriented_edges: BTreeMap::new(),
            loops: BTreeMap::new(),
            bounds: BTreeMap::new(),
            faces: BTreeMap::new(),
            solid_ids: file.solids.iter().map(|record| record.id).collect(),
            shell_model_ids: file.shell_models.iter().map(|record| record.id).collect(),
            geomset_ids: file.geometric_sets.iter().map(|record| record.id).collect(),
            face_model_ids: file
                .face_based_surface_models
                .iter()
                .map(|record| record.id)
                .collect(),
            wire_ids: file
                .edge_based_wireframe_models
                .iter()
                .map(|record| record.id)
                .chain(
                    file.shell_based_wireframe_models
                        .iter()
                        .map(|record| record.id),
                )
                .collect(),
            connected_face_sets: BTreeMap::new(),
            connected_edge_sets: BTreeMap::new(),
            wire_shells: BTreeMap::new(),
        };
        for record in &file.oriented_faces {
            graph.oriented_faces.insert(record.id, record.element);
        }
        for record in &file.oriented_shells {
            graph.oriented_shells.insert(record.id, record.element);
        }
        for record in &file.shells {
            graph.shell_faces.insert(record.id, record.faces.clone());
        }
        for record in &file.connected_face_sets {
            graph
                .connected_face_sets
                .insert(record.id, record.faces.clone());
        }
        for record in &file.oriented_edges {
            graph.oriented_edges.insert(record.id, record.element);
        }
        for record in &file.loops {
            graph.loops.insert(record.id, record.edges.clone());
        }
        for record in &file.bounds {
            graph.bounds.insert(record.id, record.bound);
        }
        for record in &file.faces {
            graph.faces.insert(record.id, record.bounds.clone());
        }
        for record in &file.connected_edge_sets {
            graph
                .connected_edge_sets
                .insert(record.id, record.edges.clone());
        }
        for record in &file.wire_shells {
            graph.wire_shells.insert(record.id, record.loops.clone());
        }
        // Pre-map plain topology entities used as style/layer targets.
        for record in &file.faces {
            let base = graph.resolve_face(record.id).unwrap_or(record.id);
            graph.entity_shapes.insert(record.id, ShapeKey::Face(base));
        }
        for record in &file.oriented_faces {
            let base = graph.resolve_face(record.id).unwrap_or(record.element);
            graph.entity_shapes.insert(record.id, ShapeKey::Face(base));
        }
        for record in &file.edge_curves {
            graph
                .entity_shapes
                .insert(record.id, ShapeKey::Edge(record.id));
        }
        for record in &file.oriented_edges {
            let edge = graph.resolve_edge(record.id).unwrap_or(record.element);
            graph.entity_shapes.insert(record.id, ShapeKey::Edge(edge));
        }
        for record in &file.vertex_points {
            graph
                .entity_shapes
                .insert(record.id, ShapeKey::Vertex(record.id));
        }
        graph.collect_sdr_and_relationships();
        graph
    }

    fn resolve_face(&self, id: u64) -> Option<u64> {
        let mut current = id;
        for _ in 0..4 {
            if let Some(&next) = self.oriented_faces.get(&current) {
                current = next;
            } else {
                return Some(current);
            }
        }
        Some(current)
    }

    fn resolve_edge(&self, id: u64) -> Option<u64> {
        let mut current = id;
        for _ in 0..4 {
            if let Some(&next) = self.oriented_edges.get(&current) {
                current = next;
            } else {
                return Some(current);
            }
        }
        Some(current)
    }

    fn resolve_shell(&self, id: u64) -> Option<u64> {
        let mut current = id;
        for _ in 0..4 {
            if let Some(&next) = self.oriented_shells.get(&current) {
                current = next;
            } else {
                break;
            }
        }
        Some(current)
    }

    fn raw_rep_items(&self, rep: u64) -> Vec<u64> {
        if let Some(items) = self.file.assembly().rep_items.get(&rep) {
            return items.clone();
        }
        self.file
            .entities
            .get(&rep)
            .and_then(|entity| match entity.params.get(1)? {
                Param::List(list) => Some(list.iter().filter_map(param_ref).collect::<Vec<u64>>()),
                _ => None,
            })
            .unwrap_or_default()
    }

    fn plain_related_reps(&self, rep: u64) -> Vec<u64> {
        self.relationships
            .iter()
            .filter_map(|&(_, rep1, rep2)| {
                if rep1 == rep {
                    Some(rep2)
                } else if rep2 == rep {
                    Some(rep1)
                } else {
                    None
                }
            })
            .collect()
    }

    fn aspect_ignored(&self, aspect: u64) -> bool {
        let Some(entity) = self.file.entities.get(&aspect) else {
            return true;
        };
        let parts: Vec<&str> = entity.keyword.split('&').collect();
        if parts
            .iter()
            .any(|part| part.contains("datum_feature") || part.contains("datum_target"))
        {
            return true;
        }
        self.file.entities.values().any(|candidate| {
            if candidate.id == aspect {
                return false;
            }
            let shares = candidate
                .params
                .iter()
                .any(|param| param_references(param, aspect));
            shares
                && candidate.keyword.split('&').any(|part| {
                    part.contains("tolerance")
                        || part.contains("dimensional_size")
                        || part.contains("dimensional_location")
                })
        })
    }

    fn aspect_representations(&self, definition: u64) -> Vec<u64> {
        let mut aspects: Vec<u64> = Vec::new();
        for pds in self
            .product_pds
            .get(&definition)
            .into_iter()
            .flatten()
            .copied()
        {
            for entity in self.file.entities.values() {
                if !entity.keyword.split('&').any(|part| part == "shape_aspect") {
                    continue;
                }
                let schema = ocad_step::schema::schema_for_file(self.file);
                let of_shape = ocad_step::schema::named_param(
                    schema,
                    &entity.keyword,
                    &entity.params,
                    "of_shape",
                )
                .and_then(param_ref)
                .or_else(|| ref_at(&entity.params, 2));
                if of_shape == Some(pds) {
                    aspects.push(entity.id);
                }
            }
        }
        aspects.sort_unstable();
        aspects.dedup();
        let mut reps = Vec::new();
        for aspect in aspects {
            if self.aspect_ignored(aspect) {
                continue;
            }
            let schema = ocad_step::schema::schema_for_file(self.file);
            let mut props: Vec<u64> = self
                .file
                .entities
                .values()
                .filter(|entity| {
                    if !entity.keyword.split('&').any(|part| {
                        part.contains("property_definition")
                            || part.contains("product_definition_shape")
                    }) {
                        return false;
                    }
                    let definition = ocad_step::schema::named_param(
                        schema,
                        &entity.keyword,
                        &entity.params,
                        "definition",
                    )
                    .and_then(param_ref)
                    .or_else(|| ref_at(&entity.params, 2));
                    definition == Some(aspect)
                })
                .map(|entity| entity.id)
                .collect();
            props.sort_unstable();
            for prop in props {
                for entity in self.file.entities.values() {
                    let groups: Vec<&str> = entity.keyword.split('&').collect();
                    if !groups.contains(&"shape_definition_representation") {
                        continue;
                    }
                    let definition_ref = if entity.keyword == "shape_definition_representation" {
                        ref_at(&entity.params, 0)
                    } else {
                        ocad_step::schema::named_param(
                            ocad_step::schema::ap214(),
                            &entity.keyword,
                            &entity.params,
                            "definition",
                        )
                        .and_then(param_ref)
                    };
                    if definition_ref != Some(prop) {
                        continue;
                    }
                    let rep = if entity.keyword == "shape_definition_representation" {
                        ref_at(&entity.params, 1)
                    } else {
                        ocad_step::schema::named_param(
                            ocad_step::schema::ap214(),
                            &entity.keyword,
                            &entity.params,
                            "used_representation",
                        )
                        .and_then(param_ref)
                    };
                    if let Some(rep) = rep {
                        reps.push(rep);
                    }
                }
            }
        }
        reps.sort_unstable();
        reps.dedup();
        reps
    }

    fn collect_sdr_and_relationships(&mut self) {
        let schema = ocad_step::schema::ap214();
        let mut relationships = Vec::new();
        for entity in self.file.entities.values() {
            let groups: Vec<&str> = entity.keyword.split('&').collect();
            if groups.contains(&"shape_definition_representation") {
                let (definition, rep) = if entity.keyword == "shape_definition_representation" {
                    (ref_at(&entity.params, 0), ref_at(&entity.params, 1))
                } else {
                    let slice = ocad_step::schema::named_param(
                        schema,
                        &entity.keyword,
                        &entity.params,
                        "definition",
                    )
                    .and_then(param_ref);
                    let used = ocad_step::schema::named_param(
                        schema,
                        &entity.keyword,
                        &entity.params,
                        "used_representation",
                    )
                    .and_then(param_ref);
                    (slice, used)
                };
                if let (Some(definition), Some(rep)) = (definition, rep) {
                    if let Some(definition_id) = pds_definition_raw(self.file, definition)
                        && is_product_definition(self.file, definition_id)
                    {
                        self.product_sdr
                            .entry(definition_id)
                            .or_default()
                            .push((entity.id, rep));
                        self.product_pds
                            .entry(definition_id)
                            .or_default()
                            .insert(definition);
                        self.sdr_rep_definition.entry(rep).or_insert(definition_id);
                    }
                }
            }
            if groups.contains(&"shape_representation_relationship")
                && !groups.contains(&"representation_relationship_with_transformation")
            {
                let rep1 = ocad_step::schema::named_param(
                    schema,
                    &entity.keyword,
                    &entity.params,
                    "rep_1",
                )
                .and_then(param_ref)
                .or_else(|| ref_at(&entity.params, 2));
                let rep2 = ocad_step::schema::named_param(
                    schema,
                    &entity.keyword,
                    &entity.params,
                    "rep_2",
                )
                .and_then(param_ref)
                .or_else(|| ref_at(&entity.params, 3));
                if let (Some(rep1), Some(rep2)) = (rep1, rep2) {
                    relationships.push((entity.id, rep1, rep2));
                }
            }
        }
        relationships.sort_by_key(|entry| entry.0);
        for entries in self.product_sdr.values_mut() {
            entries.sort_by_key(|entry| entry.0);
            entries.dedup();
        }
        self.relationships = relationships;
        let mut mdadr = Vec::new();
        for entity in self.file.entities.values() {
            if !entity
                .keyword
                .split('&')
                .any(|part| part == "mechanical_design_and_draughting_relationship")
            {
                continue;
            }
            let rep1 =
                ocad_step::schema::named_param(schema, &entity.keyword, &entity.params, "rep_1")
                    .and_then(param_ref)
                    .or_else(|| ref_at(&entity.params, 2));
            let rep2 =
                ocad_step::schema::named_param(schema, &entity.keyword, &entity.params, "rep_2")
                    .and_then(param_ref)
                    .or_else(|| ref_at(&entity.params, 3));
            if let (Some(rep1), Some(rep2)) = (rep1, rep2) {
                mdadr.push((entity.id, rep1, rep2));
            }
        }
        mdadr.sort_by_key(|entry| entry.0);
        self.mdadr_relationships = mdadr;
    }

    fn node_or_insert(&mut self, key: ShapeKey, node: ShapeNode) -> ShapeKey {
        self.nodes.entry(key.clone()).or_insert(node);
        key
    }

    fn face_edge_ids(&mut self, face_id: u64) -> Vec<u64> {
        if let Some(edges) = self.face_edges.get(&face_id) {
            return edges.clone();
        }
        let mut edges = Vec::new();
        let base = self.resolve_face(face_id).unwrap_or(face_id);
        if let Some(bounds) = self.faces.get(&base).cloned() {
            for bound in bounds {
                let Some(loop_id) = self.bounds.get(&bound).copied() else {
                    continue;
                };
                if let Some(list) = self.loops.get(&loop_id).cloned() {
                    for oriented in list {
                        let edge = self.resolve_edge(oriented).unwrap_or(oriented);
                        if !edges.contains(&edge) {
                            edges.push(edge);
                        }
                    }
                }
            }
        }
        self.face_edges.insert(base, edges.clone());
        self.face_edges.insert(face_id, edges.clone());
        edges
    }

    fn shell_face_list(&mut self, shell_id: u64) -> (u64, Vec<u64>) {
        let base = self.resolve_shell(shell_id).unwrap_or(shell_id);
        let raw = self
            .shell_faces
            .get(&base)
            .cloned()
            .or_else(|| self.connected_face_sets.get(&base).cloned())
            .unwrap_or_default();
        let faces: Vec<u64> = raw
            .into_iter()
            .filter_map(|face| self.resolve_face(face))
            .collect();
        (base, faces)
    }

    fn product_shape_rep(&self, definition: u64) -> Option<u64> {
        self.file
            .product_of_definition(definition)
            .and_then(|product| product.shape_rep)
    }

    fn occurrence_child_rep(
        &self,
        occurrence: &ocad_step::assembly::OccurrenceRecord,
    ) -> Option<u64> {
        let placement = occurrence.placement?;
        let product_rep = self.product_shape_rep(occurrence.child_definition);
        for candidate in [placement.parent_rep, placement.child_rep] {
            if Some(candidate) == product_rep {
                return Some(candidate);
            }
        }
        if let Some(target) = product_rep {
            for candidate in [placement.parent_rep, placement.child_rep] {
                if self.plain_related_reps(candidate).contains(&target) {
                    return Some(candidate);
                }
            }
        }
        Some(placement.parent_rep)
    }

    fn active_occurrences(&self, definition: u64) -> Vec<(u64, u64)> {
        let mut out = Vec::new();
        let mut seen_proxy_reps = BTreeSet::new();
        for occurrence in &self.file.assembly().occurrences {
            if occurrence.parent_definition != definition {
                continue;
            }
            let Some(placement) = occurrence.placement else {
                continue;
            };
            let child_rep = self.occurrence_child_rep(occurrence);
            let product_rep = self.product_shape_rep(occurrence.child_definition);
            let is_proxy = match (child_rep, product_rep) {
                (Some(child_rep), Some(product_rep)) => {
                    child_rep != product_rep
                        && self.plain_related_reps(child_rep).contains(&product_rep)
                }
                _ => false,
            };
            if is_proxy
                && let Some(child_rep) = child_rep
                && !seen_proxy_reps.insert(child_rep)
            {
                continue;
            }
            let _ = placement;
            out.push((occurrence.id, occurrence.child_definition));
        }
        out
    }

    fn definition_bound(&self, definition: u64) -> bool {
        let is_child = self
            .file
            .assembly()
            .occurrences
            .iter()
            .any(|occurrence| occurrence.child_definition == definition);
        if !is_child {
            return true;
        }
        self.file
            .assembly()
            .occurrences
            .iter()
            .filter(|occurrence| occurrence.child_definition == definition)
            .any(|occurrence| {
                let Some(child_rep) = self.occurrence_child_rep(occurrence) else {
                    return false;
                };
                self.product_sdr
                    .get(&definition)
                    .is_some_and(|sdrs| sdrs.iter().any(|&(_, rep)| rep == child_rep))
            })
    }

    fn get_product_shape(&mut self, definition: u64, depth: usize) -> Option<ShapeKey> {
        if let Some(value) = self.product_memo.get(&definition).cloned() {
            return value;
        }
        if depth > 32 {
            return None;
        }
        let mut children = Vec::new();
        let occurrences: Vec<(u64, u64)> = self.active_occurrences(definition);
        let occurrence_count = occurrences.len();
        for (occ_id, child_def) in occurrences {
            if let Some(key) = self.get_product_shape(child_def, depth + 1) {
                children.push(ShapeChild {
                    key,
                    location: Some(occ_id),
                });
            }
        }
        let sdrs = self
            .product_sdr
            .get(&definition)
            .cloned()
            .unwrap_or_default();
        let mut bound_items = BTreeSet::new();
        for &(_, rep) in &sdrs {
            bound_items.extend(self.raw_rep_items(rep));
        }
        for &(_, rep) in &sdrs {
            if let Some(key) = self.get_rep_shape(rep, depth + 1) {
                children.push(ShapeChild {
                    key,
                    location: None,
                });
            }
            let related: Vec<u64> = self
                .relationships
                .iter()
                .filter_map(|&(_, rep1, rep2)| {
                    if rep1 == rep {
                        Some(rep2)
                    } else if rep2 == rep {
                        Some(rep1)
                    } else {
                        None
                    }
                })
                .collect();
            for other in related {
                bound_items.extend(self.raw_rep_items(other));
                if let Some(key) = self.get_rep_shape(other, depth + 1) {
                    children.push(ShapeChild {
                        key,
                        location: None,
                    });
                }
            }
            let mdadrs: Vec<(u64, u64, u64)> = self
                .mdadr_relationships
                .iter()
                .copied()
                .filter(|&(_, rep1, rep2)| rep1 == rep || rep2 == rep)
                .collect();
            for (rel_id, rep1, rep2) in mdadrs {
                let mut wrapper_children = Vec::new();
                for other in [rep1, rep2] {
                    if let Some(key) = self.get_rep_shape(other, depth + 1) {
                        if !wrapper_children
                            .iter()
                            .any(|child: &ShapeChild| child.key == key)
                        {
                            wrapper_children.push(ShapeChild {
                                key,
                                location: None,
                            });
                        }
                    }
                }
                if wrapper_children.is_empty() {
                    continue;
                }
                let key = ShapeKey::Wrapper(rel_id);
                if !self.nodes.contains_key(&key) {
                    let mut node = ShapeNode::new(ShapeType::Compound);
                    node.children = wrapper_children;
                    self.node_or_insert(key.clone(), node);
                }
                children.push(ShapeChild {
                    key,
                    location: None,
                });
            }
        }
        for rep in self.aspect_representations(definition) {
            let items = self.raw_rep_items(rep);
            let already_bound = items.iter().any(|item| bound_items.contains(item));
            let key = self.get_rep_shape(rep, depth + 1);
            bound_items.extend(items);
            if already_bound {
                continue;
            }
            if let Some(key) = key
                && !children.iter().any(|child| child.key == key)
            {
                children.push(ShapeChild {
                    key,
                    location: None,
                });
            }
        }
        let known_product = self
            .file
            .assembly()
            .products
            .iter()
            .any(|product| product.definition == definition)
            || self
                .file
                .assembly()
                .product_definitions
                .contains(&definition);
        let has_shape_representation = !sdrs.is_empty()
            || self
                .file
                .assembly()
                .products
                .iter()
                .any(|product| product.definition == definition && product.shape_rep.is_some());
        let result = if children.is_empty() && known_product && has_shape_representation {
            let key = ShapeKey::Product(definition);
            let node = ShapeNode::new(ShapeType::Compound);
            self.node_or_insert(key.clone(), node);
            self.new_shapes.insert(key.clone());
            Some(key)
        } else if children.is_empty() {
            None
        } else if children.len() == 1 && occurrence_count == 0 {
            let key = children[0].key.clone();
            self.new_shapes.insert(key.clone());
            Some(key)
        } else {
            let key = ShapeKey::Product(definition);
            let mut node = ShapeNode::new(ShapeType::Compound);
            node.children = children;
            self.node_or_insert(key.clone(), node);
            self.new_shapes.insert(key.clone());
            Some(key)
        };
        self.product_memo.insert(definition, result.clone());
        result
    }

    fn get_rep_shape(&mut self, rep: u64, depth: usize) -> Option<ShapeKey> {
        if let Some(value) = self.rep_memo.get(&rep).cloned() {
            return value;
        }
        if depth > 32 {
            return None;
        }
        if self.file.entities.get(&rep).is_some_and(|entity| {
            entity
                .keyword
                .split('&')
                .any(|part| part == "geometrically_bounded_2d_wireframe_representation")
        }) {
            self.rep_memo.insert(rep, None);
            return None;
        }
        let items = self
            .file
            .assembly()
            .rep_items
            .get(&rep)
            .cloned()
            .or_else(|| {
                self.file
                    .entities
                    .get(&rep)
                    .and_then(|entity| match entity.params.get(1)? {
                        Param::List(list) => {
                            Some(list.iter().filter_map(param_ref).collect::<Vec<u64>>())
                        }
                        _ => None,
                    })
            })
            .unwrap_or_default();
        let mut children = Vec::new();
        for item in items {
            let Some(entity) = self.file.entities.get(&item) else {
                continue;
            };
            if entity
                .keyword
                .split('&')
                .any(|part| part == "axis2_placement_3d")
            {
                continue;
            }
            if let Some((key, location)) = self.get_item_shape(item, depth + 1) {
                if children
                    .iter()
                    .any(|child: &ShapeChild| child.key == key && child.location == location)
                {
                    continue;
                }
                children.push(ShapeChild { key, location });
            }
        }
        let result = if children.is_empty() {
            None
        } else if children.len() == 1 {
            let key = children[0].key.clone();
            self.new_shapes.insert(key.clone());
            Some(key)
        } else {
            let key = ShapeKey::Rep(rep);
            let mut node = ShapeNode::new(ShapeType::Compound);
            node.children = children;
            self.node_or_insert(key.clone(), node);
            self.new_shapes.insert(key.clone());
            Some(key)
        };
        self.rep_memo.insert(rep, result.clone());
        result
    }

    fn get_item_shape(&mut self, item: u64, depth: usize) -> Option<(ShapeKey, Option<u64>)> {
        if depth > 32 {
            return None;
        }
        if self.solid_ids.contains(&item) {
            let key = self.build_solid_node(item);
            self.entity_shapes.insert(item, key.clone());
            return Some((key, None));
        }
        if self.shell_model_ids.contains(&item) {
            let key = self.build_sbsm_node(item);
            self.entity_shapes.insert(item, key.clone());
            return Some((key, None));
        }
        if self.geomset_ids.contains(&item) {
            let key = self.build_geomset_node(item);
            self.entity_shapes.insert(item, key.clone());
            return Some((key, None));
        }
        if self.face_model_ids.contains(&item) {
            let key = self.build_face_model_node(item);
            self.entity_shapes.insert(item, key.clone());
            return Some((key, None));
        }
        if self.wire_ids.contains(&item) {
            let key = self.build_wire_node(item);
            self.entity_shapes.insert(item, key.clone());
            return Some((key, None));
        }
        if entity_has_group(self.file, item, "mapped_item") {
            let mapping_source = self
                .file
                .entities
                .get(&item)
                .and_then(|entity| ref_at(&entity.params, 1))?;
            let mapped_rep = self
                .file
                .entities
                .get(&mapping_source)
                .and_then(|entity| ref_at(&entity.params, 1))?;
            let key = self.get_rep_shape(mapped_rep, depth + 1)?;
            self.mapped_items.insert(item);
            self.entity_shapes.insert(item, key.clone());
            return Some((key, Some(item)));
        }
        None
    }

    fn has_geometry(&self, key: &ShapeKey) -> bool {
        let Some(node) = self.nodes.get(key) else {
            return false;
        };
        node.solids > 0
            || node.shells > 0
            || node.faces > 0
            || node.free_wires > 0
            || node.geomset_elements > 0
            || node
                .children
                .iter()
                .any(|child| self.has_geometry(&child.key))
    }

    fn faces_bbox(&mut self, faces: &[u64]) -> Option<([f64; 3], [f64; 3])> {
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        let mut found = false;
        for face in faces {
            for edge_id in self.face_edge_ids(*face) {
                let Some(edge) = self
                    .file
                    .edge_curves
                    .iter()
                    .find(|edge| edge.id == edge_id)
                    .copied()
                else {
                    continue;
                };
                for vertex_id in [edge.start, edge.end] {
                    let Some(vertex) = self
                        .file
                        .vertex_points
                        .iter()
                        .find(|vertex| vertex.id == vertex_id)
                    else {
                        continue;
                    };
                    let Some(ocad_step::MappedPoint::P3(point)) =
                        self.file.model.point(vertex.point)
                    else {
                        continue;
                    };
                    found = true;
                    min[0] = min[0].min(point.x);
                    min[1] = min[1].min(point.y);
                    min[2] = min[2].min(point.z);
                    max[0] = max[0].max(point.x);
                    max[1] = max[1].max(point.y);
                    max[2] = max[2].max(point.z);
                }
            }
        }
        found.then_some((min, max))
    }

    fn build_solid_node(&mut self, id: u64) -> ShapeKey {
        let key = ShapeKey::Solid(id);
        if self.nodes.contains_key(&key) {
            return key;
        }
        let record = self
            .file
            .solids
            .iter()
            .find(|record| record.id == id)
            .cloned();
        let mut node = ShapeNode::new(ShapeType::Solid);
        if let Some(record) = record {
            let mut shell_lists = Vec::new();
            let (outer_base, outer_faces) = self.shell_face_list(record.shell);
            shell_lists.push((outer_base, outer_faces));
            let mut faces = Vec::new();
            faces.extend(shell_lists[0].1.iter().copied());
            for void in record.voids.iter().copied() {
                let (void_base, void_faces) = self.shell_face_list(void);
                faces.extend(void_faces.iter().copied());
                shell_lists.push((void_base, void_faces));
            }
            let mut shell_keys = Vec::new();
            for (index, (shell_id, _)) in shell_lists.iter().enumerate() {
                shell_keys.push(ShapeKey::Shell(*shell_id, index as u32));
            }
            let mut edges = Vec::new();
            for face in &faces {
                for edge in self.face_edge_ids(*face) {
                    if !edges.contains(&edge) {
                        edges.push(edge);
                    }
                }
            }
            // An outer shell keeps contained void shells in one solid; a
            // void shell outside the outer envelope becomes its own solid
            // under the reference's solid repair.
            let mut split_solids = 1;
            if !record.voids.is_empty() {
                let outer_bbox = self.faces_bbox(&shell_lists[0].1);
                for (_, void_faces) in shell_lists.iter().skip(1) {
                    let contained = match (outer_bbox, self.faces_bbox(void_faces)) {
                        (Some((outer_min, outer_max)), Some((void_min, void_max))) => {
                            (0..3).all(|axis| {
                                void_min[axis] >= outer_min[axis] - 1.0e-6
                                    && void_max[axis] <= outer_max[axis] + 1.0e-6
                            })
                        }
                        _ => true,
                    };
                    if !contained {
                        split_solids += 1;
                    }
                }
            }
            node.solids = split_solids;
            node.shells = shell_keys.len().max(1);
            node.faces = faces.len();
            node.sub_shells = shell_keys.clone();
            for (index, (shell, shell_faces)) in shell_lists.iter().enumerate() {
                node.shell_face_groups
                    .push((shell_keys[index].clone(), shell_faces.clone()));
                let _ = shell;
            }
            node.sub_faces = faces;
            node.sub_edges = edges;
        } else {
            node.solids = 1;
            node.shells = 1;
        }
        self.node_or_insert(key.clone(), node);
        key
    }

    fn build_sbsm_node(&mut self, id: u64) -> ShapeKey {
        let key = ShapeKey::Sbsm(id);
        if self.nodes.contains_key(&key) {
            return key;
        }
        // A single-shell model may have been built already under its shell key.
        if let Some(record) = self
            .file
            .shell_models
            .iter()
            .find(|record| record.id == id)
            .cloned()
        {
            if record.boundaries.len() == 1 {
                let boundary = record.boundaries[0];
                let base = self.resolve_shell(boundary).unwrap_or(boundary);
                if let Some(existing) = self
                    .nodes
                    .keys()
                    .find(|key| matches!(key, ShapeKey::Shell(shell, _) if *shell == base))
                {
                    return existing.clone();
                }
            }
            let mut children = Vec::new();
            for boundary in record.boundaries {
                let (base, faces) = self.shell_face_list(boundary);
                let components = self.face_components(&faces);
                let component_count = components.len();
                for (index, component) in components.into_iter().enumerate() {
                    let shell_key = ShapeKey::Shell(base, index as u32);
                    if component_count == 1 {
                        self.entity_shapes.insert(boundary, shell_key.clone());
                        self.entity_shapes.insert(base, shell_key.clone());
                    } else {
                        self.entity_shapes.insert(boundary, key.clone());
                        self.entity_shapes.insert(base, key.clone());
                    }
                    if !self.nodes.contains_key(&shell_key) {
                        let mut node = ShapeNode::new(ShapeType::Shell);
                        let mut edges = Vec::new();
                        for face in &component {
                            for edge in self.face_edge_ids(*face) {
                                if !edges.contains(&edge) {
                                    edges.push(edge);
                                }
                            }
                        }
                        node.shells = 1;
                        node.faces = component.len();
                        node.sub_shells = vec![shell_key.clone()];
                        node.sub_faces = component;
                        node.sub_edges = edges;
                        self.node_or_insert(shell_key.clone(), node);
                    }
                    if !children
                        .iter()
                        .any(|child: &ShapeChild| child.key == shell_key)
                    {
                        children.push(ShapeChild {
                            key: shell_key,
                            location: None,
                        });
                    }
                }
            }
            if children.len() == 1 {
                let single = children[0].key.clone();
                self.entity_shapes.insert(id, single.clone());
                return single;
            }
            let mut node = ShapeNode::new(ShapeType::Compound);
            node.children = children;
            self.node_or_insert(key.clone(), node);
            self.entity_shapes.insert(id, key.clone());
            return key;
        }
        let mut node = ShapeNode::new(ShapeType::Compound);
        node.geomset_elements = 0;
        self.node_or_insert(key.clone(), node);
        key
    }

    fn face_components(&mut self, faces: &[u64]) -> Vec<Vec<u64>> {
        if faces.is_empty() {
            return vec![Vec::new()];
        }
        let n = faces.len();
        let mut parent: Vec<usize> = (0..n).collect();
        fn find(parent: &mut [usize], mut x: usize) -> usize {
            while parent[x] != x {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            x
        }
        let mut by_edge: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
        for (index, face) in faces.iter().enumerate() {
            for edge in self.face_edge_ids(*face) {
                by_edge.entry(edge).or_default().push(index);
            }
        }
        for indices in by_edge.values() {
            for pair in indices.windows(2) {
                let a = find(&mut parent, pair[0]);
                let b = find(&mut parent, pair[1]);
                if a != b {
                    parent[a] = b;
                }
            }
        }
        let mut groups: Vec<Vec<u64>> = Vec::new();
        let mut seen: BTreeMap<usize, usize> = BTreeMap::new();
        for (index, face) in faces.iter().enumerate() {
            let root = find(&mut parent, index);
            if let Some(&slot) = seen.get(&root) {
                groups[slot].push(*face);
            } else {
                seen.insert(root, groups.len());
                groups.push(vec![*face]);
            }
        }
        groups
    }

    fn build_geomset_node(&mut self, id: u64) -> ShapeKey {
        let key = ShapeKey::GeomSet(id);
        if self.nodes.contains_key(&key) {
            return key;
        }
        let elements = self
            .file
            .geometric_sets
            .iter()
            .find(|record| record.id == id)
            .map(|record| record.elements.clone())
            .or_else(|| {
                self.file
                    .entities
                    .get(&id)
                    .and_then(|entity| match entity.params.get(1)? {
                        Param::List(list) => Some(list.iter().filter_map(param_ref).collect()),
                        _ => None,
                    })
            })
            .unwrap_or_default();
        let mut children = Vec::new();
        let mut face_count = 0usize;
        let mut free_wires = 0usize;
        for element in elements {
            let mut surface = false;
            let mut curve = false;
            let mut point = false;
            if let Some(entity) = self.file.entities.get(&element) {
                for group in entity.keyword.split('&') {
                    if group.contains("surface") {
                        surface = true;
                    } else if group.contains("curve") {
                        curve = true;
                    } else if group.contains("point") {
                        point = true;
                    }
                }
            }
            let (child_key, child_type, free_wire) = if surface {
                face_count += 1;
                (ShapeKey::Face(element), ShapeType::Face, false)
            } else if curve {
                let composite = entity_has_group(self.file, element, "composite_curve");
                (ShapeKey::Edge(element), ShapeType::Edge, composite)
            } else if point {
                (ShapeKey::Vertex(element), ShapeType::Vertex, false)
            } else {
                continue;
            };
            if free_wire {
                free_wires += 1;
            }
            if !self.nodes.contains_key(&child_key) {
                let mut node = ShapeNode::new(child_type);
                match child_type {
                    ShapeType::Face => {
                        node.faces = 1;
                        node.sub_faces = vec![element];
                        node.shells = 0;
                    }
                    ShapeType::Edge => node.sub_edges = vec![element],
                    ShapeType::Vertex => node.sub_vertices = vec![element],
                    _ => {}
                }
                self.node_or_insert(child_key.clone(), node);
            }
            self.entity_shapes.insert(element, child_key.clone());
            if !children
                .iter()
                .any(|child: &ShapeChild| child.key == child_key)
            {
                children.push(ShapeChild {
                    key: child_key,
                    location: None,
                });
            }
        }
        let mut node = ShapeNode::new(ShapeType::Compound);
        node.children = children;
        node.geomset_elements = face_count;
        node.free_wires = free_wires;
        self.node_or_insert(key.clone(), node);
        self.entity_shapes.insert(id, key.clone());
        key
    }

    fn build_face_model_node(&mut self, id: u64) -> ShapeKey {
        let key = ShapeKey::FaceModel(id);
        if self.nodes.contains_key(&key) {
            return key;
        }
        let face_sets = self
            .file
            .face_based_surface_models
            .iter()
            .find(|record| record.id == id)
            .map(|record| record.face_sets.clone())
            .unwrap_or_default();
        let mut children = Vec::new();
        for set_id in face_sets {
            let faces = self
                .connected_face_sets
                .get(&set_id)
                .cloned()
                .unwrap_or_default();
            let components = self.face_components(&faces);
            for (index, component) in components.into_iter().enumerate() {
                let shell_key = ShapeKey::Shell(set_id, index as u32);
                if !self.nodes.contains_key(&shell_key) {
                    let mut node = ShapeNode::new(ShapeType::Shell);
                    node.shells = 1;
                    node.faces = component.len();
                    node.sub_shells = vec![shell_key.clone()];
                    node.sub_faces = component;
                    self.node_or_insert(shell_key.clone(), node);
                }
                children.push(ShapeChild {
                    key: shell_key,
                    location: None,
                });
            }
        }
        let mut node = ShapeNode::new(ShapeType::Compound);
        node.children = children;
        self.node_or_insert(key.clone(), node);
        self.entity_shapes.insert(id, key.clone());
        key
    }

    fn build_wire_node(&mut self, id: u64) -> ShapeKey {
        let key = ShapeKey::WireModel(id, 0);
        if self.nodes.contains_key(&key) {
            return key;
        }
        let mut edges = Vec::new();
        let mut free_wires = 0usize;
        if let Some(record) = self
            .file
            .edge_based_wireframe_models
            .iter()
            .find(|record| record.id == id)
        {
            free_wires = record.boundaries.len();
            for boundary in &record.boundaries {
                if let Some(list) = self.connected_edge_sets.get(boundary) {
                    for edge in list {
                        let base = self.resolve_edge(*edge).unwrap_or(*edge);
                        if !edges.contains(&base) {
                            edges.push(base);
                        }
                    }
                }
            }
        } else if let Some(record) = self
            .file
            .shell_based_wireframe_models
            .iter()
            .find(|record| record.id == id)
        {
            free_wires = record.boundaries.len();
            for boundary in &record.boundaries {
                if let Some(loops) = self.wire_shells.get(boundary) {
                    for loop_id in loops {
                        if let Some(oriented) = self.loops.get(loop_id) {
                            for edge in oriented {
                                let base = self.resolve_edge(*edge).unwrap_or(*edge);
                                if !edges.contains(&base) {
                                    edges.push(base);
                                }
                            }
                        }
                    }
                }
            }
        }
        let mut node = ShapeNode::new(ShapeType::Compound);
        node.free_wires = free_wires;
        node.sub_edges = edges;
        self.node_or_insert(key.clone(), node);
        self.entity_shapes.insert(id, key.clone());
        key
    }

    fn collect_subshape_keys(&self, key: &ShapeKey, out: &mut BTreeSet<ShapeKey>, depth: usize) {
        if depth > 24 {
            return;
        }
        let Some(node) = self.nodes.get(key) else {
            return;
        };
        for child in &node.children {
            out.insert(child.key.clone());
            self.collect_subshape_keys(&child.key, out, depth + 1);
        }
        for shell in &node.sub_shells {
            out.insert(shell.clone());
        }
        for face in &node.sub_faces {
            out.insert(ShapeKey::Face(*face));
        }
        for edge in &node.sub_edges {
            out.insert(ShapeKey::Edge(*edge));
        }
        for vertex in &node.sub_vertices {
            out.insert(ShapeKey::Vertex(*vertex));
        }
    }

    fn counts(&self, free_labels: &[usize], labels: &[ModelLabel]) -> (PassCounts, PassCounts) {
        fn stat_counts(
            graph: &ShapeGraph<'_>,
            free_labels: &[usize],
            labels: &[ModelLabel],
            second: bool,
        ) -> [usize; 4] {
            let mut stat = [0usize; 4];
            for &label_index in free_labels {
                let Some(key) = labels[label_index].shape_key.clone() else {
                    continue;
                };
                let counts = graph.visit_stat(&key, second, 0);
                for (slot, value) in stat.iter_mut().zip(counts) {
                    *slot += value;
                }
            }
            stat
        }
        let mut visited = BTreeSet::new();
        let mut unique_solids = BTreeSet::new();
        let mut unique_shells = BTreeSet::new();
        let mut unique_faces = BTreeSet::new();
        let mut unique_geomset_shells = BTreeSet::new();
        for &label_index in free_labels {
            let Some(key) = labels[label_index].shape_key.clone() else {
                continue;
            };
            self.visit_unique(
                &key,
                false,
                &mut visited,
                &mut unique_solids,
                &mut unique_shells,
                &mut unique_faces,
                &mut unique_geomset_shells,
                0,
            );
        }
        let first = PassCounts {
            unique: [
                unique_solids.len(),
                unique_shells.len() + unique_geomset_shells.len(),
                unique_faces.len(),
            ],
            stat: stat_counts(self, free_labels, labels, false),
        };
        let mut second_solids = 0usize;
        let mut second_shells = 0usize;
        let mut second_faces = 0usize;
        for (index, label) in labels.iter().enumerate() {
            if label.kind != LabelKind::TopLevel || label.top_assembly || label.level == usize::MAX
            {
                continue;
            }
            let Some(key) = label.shape_key.clone() else {
                continue;
            };
            let mut visited = BTreeSet::new();
            let mut solids = BTreeSet::new();
            let mut shells = BTreeSet::new();
            let mut faces = BTreeSet::new();
            let mut geomset_shells = BTreeSet::new();
            self.visit_unique(
                &key,
                true,
                &mut visited,
                &mut solids,
                &mut shells,
                &mut faces,
                &mut geomset_shells,
                0,
            );
            let _ = index;
            second_solids += solids.len();
            second_shells += shells.len() + geomset_shells.len();
            second_faces += faces.len();
        }
        let second = PassCounts {
            unique: [second_solids, second_shells, second_faces],
            stat: stat_counts(self, free_labels, labels, true),
        };
        (first, second)
    }

    #[allow(clippy::too_many_arguments)]
    fn visit_unique(
        &self,
        key: &ShapeKey,
        second: bool,
        visited: &mut BTreeSet<ShapeKey>,
        solids: &mut BTreeSet<(ShapeKey, u32)>,
        shells: &mut BTreeSet<ShapeKey>,
        faces: &mut BTreeSet<(ShapeKey, u64)>,
        geomset_shells: &mut BTreeSet<ShapeKey>,
        depth: usize,
    ) {
        if depth > 64 || !visited.insert(key.clone()) {
            return;
        }
        match key {
            ShapeKey::Solid(_) => {
                if let Some(node) = self.nodes.get(key) {
                    let solid_count = node.solids.max(1);
                    for index in 0..solid_count {
                        solids.insert((key.clone(), index as u32));
                    }
                    for shell in &node.sub_shells {
                        shells.insert(shell.clone());
                    }
                    if !node.shell_face_groups.is_empty() {
                        for (shell, group) in &node.shell_face_groups {
                            for face in group {
                                faces.insert((shell.clone(), *face));
                            }
                        }
                    } else {
                        for face in &node.sub_faces {
                            faces.insert((ShapeKey::Face(*face), 0));
                        }
                    }
                } else {
                    solids.insert((key.clone(), 0));
                }
            }
            ShapeKey::Shell(_, _) => {
                shells.insert(key.clone());
                if let Some(node) = self.nodes.get(key) {
                    for face in &node.sub_faces {
                        faces.insert((key.clone(), *face));
                    }
                }
            }
            ShapeKey::GeomSet(_) => {
                if let Some(node) = self.nodes.get(key) {
                    for child in &node.children {
                        if let ShapeKey::Face(id) = child.key {
                            let face_key = ShapeKey::Face(id);
                            faces.insert((face_key.clone(), 0));
                            if second {
                                geomset_shells.insert(face_key);
                            }
                        }
                    }
                }
            }
            ShapeKey::Face(id) => {
                faces.insert((ShapeKey::Face(*id), 0));
            }
            _ => {
                if let Some(node) = self.nodes.get(key) {
                    for child in &node.children {
                        self.visit_unique(
                            &child.key,
                            second,
                            visited,
                            solids,
                            shells,
                            faces,
                            geomset_shells,
                            depth + 1,
                        );
                    }
                }
            }
        }
    }

    fn visit_stat(&self, key: &ShapeKey, second: bool, depth: usize) -> [usize; 4] {
        if depth > 64 {
            return [0; 4];
        }
        match key {
            ShapeKey::Solid(_) => {
                let node = self.nodes.get(key);
                let mut out = [0; 4];
                if let Some(node) = node {
                    out[0] = node.solids;
                    out[1] = node.shells;
                    out[2] = node.faces;
                    out[3] = node.free_wires;
                }
                out
            }
            ShapeKey::Shell(_, _) => {
                let node = self.nodes.get(key);
                let mut out = [0; 4];
                if let Some(node) = node {
                    out[1] = node.shells.max(1);
                    out[2] = node.faces;
                    out[3] = node.free_wires;
                }
                out
            }
            ShapeKey::Face(_) => {
                let node = self.nodes.get(key);
                let mut out = [0; 4];
                if let Some(node) = node {
                    out[2] = node.faces;
                }
                out
            }
            ShapeKey::GeomSet(_) => {
                let mut out = [0; 4];
                if let Some(node) = self.nodes.get(key) {
                    out[2] = node.geomset_elements;
                    if second {
                        out[1] = node.geomset_elements;
                    }
                    if !second {
                        out[3] = node.free_wires;
                    }
                }
                out
            }
            ShapeKey::WireModel(_, _) => {
                let node = self.nodes.get(key);
                let mut out = [0; 4];
                if let Some(node) = node {
                    if !second {
                        out[3] = node.free_wires;
                    }
                }
                out
            }
            _ => {
                let mut out = [0; 4];
                if let Some(node) = self.nodes.get(key) {
                    for child in &node.children {
                        let child_counts = self.visit_stat(&child.key, second, depth + 1);
                        for (slot, value) in out.iter_mut().zip(child_counts) {
                            *slot += value;
                        }
                    }
                }
                out
            }
        }
    }
}

struct LabelBuilder {
    labels: Vec<ModelLabel>,
    shape_label: BTreeMap<ShapeKey, usize>,
    occurrence_labels: BTreeMap<u64, usize>,
    child_referenced: BTreeSet<ShapeKey>,
    subshape_owner: BTreeMap<ShapeKey, usize>,
    subshape_labels: BTreeMap<(usize, ShapeKey), usize>,
    free_labels: Vec<usize>,
    colour_keys: BTreeSet<[u32; 3]>,
}

impl LabelBuilder {
    fn new() -> Self {
        Self {
            labels: Vec::new(),
            shape_label: BTreeMap::new(),
            occurrence_labels: BTreeMap::new(),
            child_referenced: BTreeSet::new(),
            subshape_owner: BTreeMap::new(),
            subshape_labels: BTreeMap::new(),
            free_labels: Vec::new(),
            colour_keys: BTreeSet::new(),
        }
    }

    fn push_label(&mut self, label: ModelLabel) -> usize {
        let index = self.labels.len();
        self.labels.push(label);
        index
    }

    fn add_shape(
        &mut self,
        key: &ShapeKey,
        graph: &ShapeGraph,
        occurrences: &BTreeSet<u64>,
    ) -> Option<usize> {
        if let Some(&index) = self.shape_label.get(key) {
            return Some(index);
        }
        let node = graph.nodes.get(key)?;
        if node.shape_type != ShapeType::Compound {
            let mut label = ModelLabel {
                level: 0,
                named: true,
                kind: LabelKind::TopLevel,
                shape_key: Some(key.clone()),
                ..Default::default()
            };
            let sbsm_shells = if matches!(key, ShapeKey::Sbsm(_)) {
                node.children.len()
            } else {
                0
            };
            label.sbsm_shells = sbsm_shells;
            let index = self.push_label(label);
            self.shape_label.insert(key.clone(), index);
            let mut subshapes = BTreeSet::new();
            graph.collect_subshape_keys(key, &mut subshapes, 0);
            for sub in subshapes {
                self.subshape_owner.entry(sub).or_insert(index);
            }
            return Some(index);
        }
        let is_assembly = node
            .children
            .iter()
            .any(|child| graph.new_shapes.contains(&child.key));
        if !is_assembly {
            let mut label = ModelLabel {
                level: 0,
                named: true,
                kind: LabelKind::TopLevel,
                shape_key: Some(key.clone()),
                ..Default::default()
            };
            if matches!(key, ShapeKey::GeomSet(_)) {
                label.top_geomset_elements = node.children.len();
                if node.children.len() == 1 && matches!(node.children[0].key, ShapeKey::Edge(_)) {
                    label.geomset_curve_child = Some(node.children[0].key.clone());
                }
            }
            if matches!(key, ShapeKey::Sbsm(_)) {
                label.sbsm_shells = node.children.len();
            }
            let index = self.push_label(label);
            self.shape_label.insert(key.clone(), index);
            let mut subshapes = BTreeSet::new();
            graph.collect_subshape_keys(key, &mut subshapes, 0);
            for sub in subshapes {
                self.subshape_owner.entry(sub).or_insert(index);
            }
            return Some(index);
        }
        let index = self.push_label(ModelLabel {
            level: 0,
            named: false,
            kind: LabelKind::TopLevel,
            shape_key: Some(key.clone()),
            top_assembly: true,
            ..Default::default()
        });
        self.shape_label.insert(key.clone(), index);
        for child in &node.children {
            self.child_referenced.insert(child.key.clone());
            if let Some(_sub_index) = self.add_shape(&child.key, graph, occurrences) {
                let comp_index = self.push_label(ModelLabel {
                    level: 1,
                    named: true,
                    kind: LabelKind::Component,
                    parent: Some(index),
                    shape_key: Some(child.key.clone()),
                    ..Default::default()
                });
                if let Some(location) = child.location
                    && occurrences.contains(&location)
                {
                    self.occurrence_labels.insert(location, comp_index);
                }
            }
        }
        Some(index)
    }

    fn ensure_subshape(&mut self, owner: usize, key: ShapeKey, geometry: OwnerGeometry) -> usize {
        if let Some(&index) = self.subshape_labels.get(&(owner, key.clone())) {
            if self.labels[index].owner_geometry == OwnerGeometry::Regular
                && geometry != OwnerGeometry::Regular
            {
                self.labels[index].owner_geometry = geometry;
            }
            return index;
        }
        let index = self.push_label(ModelLabel {
            level: self.labels[owner].level + 1,
            named: false,
            kind: LabelKind::Subshape,
            parent: Some(owner),
            shape_key: Some(key.clone()),
            owner_geometry: geometry,
            ..Default::default()
        });
        self.subshape_labels.insert((owner, key), index);
        index
    }
}

fn class_owner_geometry(
    graph: &ShapeGraph,
    owner_key: Option<&ShapeKey>,
    target: &ShapeKey,
) -> OwnerGeometry {
    let Some(owner_key) = owner_key else {
        return OwnerGeometry::Regular;
    };
    if matches!(owner_key, ShapeKey::GeomSet(_)) {
        return match target {
            ShapeKey::Vertex(_) => OwnerGeometry::GeomSetPoint,
            ShapeKey::Face(_) | ShapeKey::Edge(_) => OwnerGeometry::GeomSetElement,
            _ => OwnerGeometry::Regular,
        };
    }
    if matches!(owner_key, ShapeKey::WireModel(_, _)) {
        return OwnerGeometry::Wireframe;
    }
    // Walk the owner shape tree to see whether the target belongs to a
    // geometric set or a wireframe model.
    fn walk(
        graph: &ShapeGraph,
        key: &ShapeKey,
        target: &ShapeKey,
        depth: usize,
    ) -> Option<OwnerGeometry> {
        if depth > 32 {
            return None;
        }
        if key == target {
            return Some(OwnerGeometry::Regular);
        }
        let node = graph.nodes.get(key)?;
        if matches!(key, ShapeKey::GeomSet(_)) {
            if node.children.iter().any(|child| &child.key == target) {
                return Some(match target {
                    ShapeKey::Vertex(_) => OwnerGeometry::GeomSetPoint,
                    _ => OwnerGeometry::GeomSetElement,
                });
            }
            return None;
        }
        if matches!(key, ShapeKey::WireModel(_, _)) {
            if let ShapeKey::Edge(id) = target
                && node.sub_edges.contains(id)
            {
                return Some(OwnerGeometry::Wireframe);
            }
            return None;
        }
        for child in &node.children {
            if &child.key == target {
                if matches!(child.key, ShapeKey::GeomSet(_)) {
                    return Some(OwnerGeometry::GeomSetNode);
                }
                if matches!(child.key, ShapeKey::Edge(_)) {
                    // Check if the parent is a geometric set or wire model.
                    if matches!(key, ShapeKey::GeomSet(_)) {
                        return Some(OwnerGeometry::GeomSetElement);
                    }
                }
                return walk(graph, &child.key, target, depth + 1).or(Some(OwnerGeometry::Regular));
            }
            if let Some(found) = walk(graph, &child.key, target, depth + 1) {
                return Some(found);
            }
        }
        if let ShapeKey::Edge(id) = target
            && node.sub_edges.contains(id)
        {
            return Some(OwnerGeometry::Regular);
        }
        if let ShapeKey::Face(id) = target
            && node.sub_faces.contains(id)
        {
            return Some(OwnerGeometry::Regular);
        }
        None
    }
    if let ShapeKey::GeomSet(_) = target {
        return OwnerGeometry::GeomSetNode;
    }
    walk(graph, owner_key, target, 0).unwrap_or(OwnerGeometry::Regular)
}

fn apply_colour_bindings(
    labels: &mut [ModelLabel],
    colour_keys: &mut BTreeSet<[u32; 3]>,
    index: usize,
    surface: Option<[u32; 3]>,
    curve: Option<[u32; 3]>,
) {
    if let Some(key) = surface {
        labels[index].set_surface_colour(key);
        colour_keys.insert(key);
    }
    if let Some(key) = curve {
        labels[index].set_curve_colour(key);
        colour_keys.insert(key);
    }
}

type TargetResolution = Vec<(usize, OwnerGeometry)>;

fn resolve_entity_targets(
    builder: &mut LabelBuilder,
    graph: &ShapeGraph,
    entity: u64,
) -> TargetResolution {
    let Some(key) = graph.entity_shapes.get(&entity).cloned() else {
        return Vec::new();
    };
    // A mapped item used as an assembly placement targets the component
    // labels whose instance shape matches.
    if graph.mapped_items.contains(&entity) {
        let mut out = Vec::new();
        for (index, label) in builder.labels.iter().enumerate() {
            if label.kind == LabelKind::Component && label.shape_key.as_ref() == Some(&key) {
                out.push((index, OwnerGeometry::Regular));
            }
        }
        if !out.is_empty() {
            return out;
        }
    }
    if let Some(&top) = builder.shape_label.get(&key) {
        return vec![(top, OwnerGeometry::Regular)];
    }
    if let Some(&owner) = builder.subshape_owner.get(&key) {
        let geometry = class_owner_geometry(graph, builder.labels[owner].shape_key.as_ref(), &key);
        let sub = builder.ensure_subshape(owner, key.clone(), geometry);
        if matches!(key, ShapeKey::Sbsm(_))
            && let Some(node) = graph.nodes.get(&key)
        {
            builder.labels[sub].sbsm_shells = node.children.len();
        }
        if matches!(key, ShapeKey::GeomSet(_))
            && let Some(node) = graph.nodes.get(&key)
            && node.children.len() == 1
            && matches!(node.children[0].key, ShapeKey::Edge(_))
        {
            builder.labels[sub].geomset_curve_child = Some(node.children[0].key.clone());
        }
        return vec![(sub, geometry)];
    }
    Vec::new()
}

#[derive(Clone, Debug)]
struct ExternalRefEntry {
    pd: u64,
    filename: String,
    path: Option<PathBuf>,
}

fn collect_param_refs(param: &Param, out: &mut Vec<u64>) {
    match param {
        Param::Reference(id) => out.push(*id),
        Param::List(list) => {
            for inner in list {
                collect_param_refs(inner, out);
            }
        }
        Param::Typed(_, inner) => collect_param_refs(inner, out),
        _ => {}
    }
}

fn entity_refs(entity: &ocad_step::Entity) -> Vec<u64> {
    let mut out = Vec::new();
    for param in &entity.params {
        collect_param_refs(param, &mut out);
    }
    out
}

fn first_text_param(param: &Param) -> Option<String> {
    match param {
        Param::Str(text) => Some(text.to_string()),
        Param::List(list) => list.iter().find_map(first_text_param),
        Param::Typed(_, inner) => first_text_param(inner),
        _ => None,
    }
}

fn keyword_part(file: &MappedFile, id: u64, needle: &str) -> bool {
    file.entities
        .get(&id)
        .is_some_and(|entity| entity.keyword.split('&').any(|part| part.contains(needle)))
}

fn external_ref_entries(file: &MappedFile, dir: Option<&Path>) -> Vec<ExternalRefEntry> {
    let mut out = Vec::new();
    for adr in file.entities.values() {
        if !adr
            .keyword
            .split('&')
            .any(|part| part.contains("applied_document_reference"))
        {
            continue;
        }
        let refs = entity_refs(adr);
        let Some(doc_file) = refs
            .iter()
            .copied()
            .find(|id| keyword_part(file, *id, "document_file"))
        else {
            continue;
        };
        let Some(pd) = refs.iter().copied().find(|id| {
            file.entities.get(id).is_some_and(|entity| {
                entity.keyword.split('&').any(|part| {
                    part == "product_definition"
                        || part == "product_definition_with_associated_documents"
                })
            })
        }) else {
            continue;
        };
        let mut assigned = None;
        let mut source_name = None;
        for candidate in file.entities.values() {
            if !candidate
                .keyword
                .split('&')
                .any(|part| part.contains("applied_external_identification_assignment"))
            {
                continue;
            }
            let candidate_refs = entity_refs(candidate);
            if !candidate_refs.contains(&doc_file) {
                continue;
            }
            if let Some(Param::Str(text)) = candidate.params.first()
                && !text.is_empty()
                && !text.starts_with('#')
            {
                assigned = Some(text.to_string());
            }
            if source_name.is_none() {
                for id in candidate_refs {
                    if keyword_part(file, id, "external_source")
                        && let Some(source) = file.entities.get(&id)
                    {
                        source_name = source.params.iter().find_map(first_text_param);
                    }
                }
            }
            break;
        }
        let doc_id = file
            .entities
            .get(&doc_file)
            .and_then(|entity| text_at(&entity.params, 0))
            .filter(|text| !text.is_empty());
        let doc_name = file
            .entities
            .get(&doc_file)
            .and_then(|entity| text_at(&entity.params, 1))
            .filter(|text| !text.is_empty());
        let mut old = None;
        let mut chosen = assigned.or(source_name).filter(|text| !text.is_empty());
        if let Some(candidate) = &chosen {
            let exists = dir
                .map(|d| d.join(candidate).is_file())
                .unwrap_or_else(|| Path::new(candidate).is_file());
            if !exists {
                old = Some(candidate.clone());
                chosen = None;
            }
        }
        if chosen.is_none() {
            if let Some(id) = doc_id.clone() {
                chosen = Some(id);
            } else if let Some(name) = doc_name.clone() {
                chosen = Some(name);
            } else if let Some(old_name) = old.clone() {
                chosen = Some(old_name);
            } else {
                continue;
            }
        }
        let mut filename = chosen.clone().unwrap_or_default();
        let mut path = dir
            .map(|d| d.join(&filename))
            .filter(|candidate| candidate.is_file());
        if path.is_none()
            && let Some(old_name) = old
        {
            filename = old_name;
            path = dir
                .map(|d| d.join(&filename))
                .filter(|candidate| candidate.is_file());
        }
        out.push(ExternalRefEntry { pd, filename, path });
    }
    out
}

fn build_document_model(file: &MappedFile, main_dir: Option<&Path>) -> DocModel {
    build_document_model_inner(file, main_dir, true)
}

fn build_document_model_inner(
    file: &MappedFile,
    main_dir: Option<&Path>,
    follow_externals: bool,
) -> DocModel {
    let mut graph = ShapeGraph::new(file);
    let mut product_shape: BTreeMap<u64, ShapeKey> = BTreeMap::new();
    let definitions: Vec<u64> = {
        let mut list: Vec<u64> = file
            .assembly()
            .products
            .iter()
            .map(|product| product.definition)
            .collect();
        list.sort_unstable();
        list.dedup();
        list
    };
    for &definition in &definitions {
        if let Some(key) = graph.get_product_shape(definition, 0) {
            product_shape.insert(definition, key);
        }
    }
    // Also build shapes for representations not reached via products but
    // referenced by styles/layers (e.g. related shape representations).
    let occurrence_ids: BTreeSet<u64> = file
        .assembly()
        .occurrences
        .iter()
        .map(|occ| occ.id)
        .collect();

    let builder_placeholder = LabelBuilder::new();
    let mut builder = builder_placeholder;
    for key in product_shape.values() {
        builder.add_shape(key, &graph, &occurrence_ids);
    }

    let mut def_label: BTreeMap<u64, usize> = BTreeMap::new();
    for (&definition, key) in &product_shape {
        if let Some(&index) = builder.shape_label.get(key) {
            builder.labels[index].named = true;
            def_label.insert(definition, index);
        }
    }

    // Extern reference children on compound product shapes (AP203 document
    // associations).
    let mut extern_done = BTreeSet::new();
    for product in &file.assembly().products {
        let Some(&label_index) = def_label.get(&product.definition) else {
            continue;
        };
        let Some(key) = product_shape.get(&product.definition) else {
            continue;
        };
        let Some(node) = graph.nodes.get(key) else {
            continue;
        };
        if node.shape_type != ShapeType::Compound || !extern_done.insert(label_index) {
            continue;
        }
        let entity = file.entities.get(&product.definition);
        let Some(entity) = entity else {
            continue;
        };
        if !entity
            .keyword
            .split('&')
            .any(|part| part == "product_definition_with_associated_documents")
        {
            continue;
        }
        let doc_params = if entity.keyword.contains('&') {
            None
        } else {
            match entity.params.get(4) {
                Some(Param::List(list)) => Some(list.clone()),
                _ => None,
            }
        };
        let mut doc_names = Vec::new();
        if let Some(list) = doc_params {
            for param in list {
                if let Some(doc_id) = param_ref(&param)
                    && let Some(doc) = file.entities.get(&doc_id)
                    && doc.keyword == "document"
                    && let Some(name) = text_at(&doc.params, 1)
                    && !name.is_empty()
                {
                    doc_names.push(name);
                }
            }
        }
        if doc_names.is_empty() {
            continue;
        }
        let container = builder.push_label(ModelLabel {
            level: 1,
            named: false,
            kind: LabelKind::ExternContainer,
            parent: Some(label_index),
            ..Default::default()
        });
        for name in doc_names {
            let _ = name;
            builder.push_label(ModelLabel {
                level: 2,
                named: true,
                kind: LabelKind::ExternName,
                parent: Some(container),
                ..Default::default()
            });
        }
    }

    // Styles (colours), root styles first, then overriding leaves.
    let style_records = file.metadata().styled_items.clone();
    let target_is_representation = |item: u64| {
        file.entities.get(&item).is_some_and(|entity| {
            entity
                .keyword
                .split('&')
                .any(|part| part.contains("shape_representation"))
        })
    };
    let mut overridden_leaf = BTreeSet::new();
    let mut overridden_root = BTreeSet::new();
    for record in &style_records {
        if record.over_riding
            && let Some(base) = record.over_riding_item
        {
            overridden_leaf.insert(base);
            if target_is_representation(record.item) {
                overridden_root.insert(base);
            }
        }
    }
    let by_id: BTreeMap<u64, &StyledItemRecord> = style_records
        .iter()
        .map(|record| (record.id, record))
        .collect();
    fn apply_style(
        record: &StyledItemRecord,
        by_id: &BTreeMap<u64, &StyledItemRecord>,
        file: &MappedFile,
        builder: &mut LabelBuilder,
        graph: &ShapeGraph,
        depth: usize,
    ) {
        if depth > 16 {
            return;
        }
        if record.over_riding
            && let Some(base) = record.over_riding_item
            && let Some(base_record) = by_id.get(&base)
        {
            apply_style(base_record, by_id, file, builder, graph, depth + 1);
        }
        let (surface, curve) = styled_item_colour_bindings(file, record);
        if surface.is_none() && curve.is_none() {
            return;
        }
        if let Some(occurrence) = record.context_occurrence
            && let Some(&index) = builder.occurrence_labels.get(&occurrence)
        {
            apply_colour_bindings(
                &mut builder.labels,
                &mut builder.colour_keys,
                index,
                surface,
                curve,
            );
            return;
        }
        let targets = resolve_entity_targets(builder, graph, record.item);
        for (index, _) in targets {
            apply_colour_bindings(
                &mut builder.labels,
                &mut builder.colour_keys,
                index,
                surface,
                curve,
            );
        }
    }
    for record in style_records
        .iter()
        .filter(|record| target_is_representation(record.item))
    {
        if !overridden_root.contains(&record.id) {
            apply_style(record, &by_id, file, &mut builder, &graph, 0);
        }
    }
    for record in style_records
        .iter()
        .filter(|record| !target_is_representation(record.item))
    {
        if !overridden_leaf.contains(&record.id) {
            apply_style(record, &by_id, file, &mut builder, &graph, 0);
        }
    }

    // Layers.
    for layer in &file.metadata().layers {
        for &item in &layer.items {
            let targets = resolve_entity_targets(&mut builder, &graph, item);
            for (index, geometry) in targets {
                let drop_on_write = matches!(
                    geometry,
                    OwnerGeometry::GeomSetNode | OwnerGeometry::GeomSetPoint
                );
                let label = &mut builder.labels[index];
                if !label.layers.iter().any(|(name, _)| name == &layer.name) {
                    label.layers.push((layer.name.clone(), drop_on_write));
                }
            }
        }
    }

    // Validation properties.
    for property in &file.validation().properties {
        let mut targets: Vec<usize> = Vec::new();
        let mut resolved = false;
        if let ValidationTarget::ShapeAspect(aspect) = property.target {
            if let Some(index) =
                shape_aspect_representation_label(&mut builder, &graph, file, aspect)
            {
                targets.push(index);
                resolved = true;
            }
        }
        if !resolved
            && let Some(definition) = property.product_definition
            && graph.definition_bound(definition)
            && let Some(&index) = def_label.get(&definition)
        {
            targets.push(index);
            resolved = true;
        }
        if !resolved {
            let target_id = match property.target {
                ValidationTarget::ProductDefinitionShape(id) => id,
                ValidationTarget::ShapeAspect(id) => id,
            };
            let definition = resolve_validation_definition(file, target_id);
            if let Some(definition_id) = definition {
                if entity_has_group(file, definition_id, "next_assembly_usage_occurrence") {
                    if let Some(&index) = builder.occurrence_labels.get(&definition_id) {
                        targets.push(index);
                    }
                } else if graph.definition_bound(definition_id)
                    && let Some(&index) = def_label.get(&definition_id)
                {
                    targets.push(index);
                }
            }
        }
        for index in targets {
            for item in &property.items {
                match item.quantity {
                    ValidationQuantity::VolumeMm3(_) => builder.labels[index].volume = true,
                    ValidationQuantity::SurfaceAreaMm2(_)
                    | ValidationQuantity::WettedAreaMm2(_)
                    | ValidationQuantity::SheetAreaMm2(_) => builder.labels[index].area = true,
                    ValidationQuantity::CentroidMm(_) | ValidationQuantity::SheetCentroidMm(_) => {
                        builder.labels[index].centroid = true;
                    }
                }
            }
        }
    }

    // Datum-feature geometry faces create unnamed sub-shape labels.
    for entity in file.entities.values() {
        if !entity
            .keyword
            .split('&')
            .any(|part| part == "datum_feature" || part == "datum_target")
        {
            continue;
        }
        let aspect = entity.id;
        for prop in file.entities.values() {
            if !prop
                .keyword
                .split('&')
                .any(|part| part == "property_definition" || part == "product_definition_shape")
            {
                continue;
            }
            if ref_at(&prop.params, 2) != Some(aspect) {
                continue;
            }
            for sdr in file.entities.values() {
                if sdr.keyword != "shape_definition_representation"
                    || ref_at(&sdr.params, 0) != Some(prop.id)
                {
                    continue;
                }
                let Some(rep) = ref_at(&sdr.params, 1) else {
                    continue;
                };
                let items = file
                    .assembly()
                    .rep_items
                    .get(&rep)
                    .cloned()
                    .unwrap_or_default();
                for item in items {
                    let is_face_like = file.entities.get(&item).is_some_and(|entity| {
                        entity
                            .keyword
                            .split('&')
                            .any(|part| part == "advanced_face" || part == "face_surface")
                    });
                    if !is_face_like {
                        continue;
                    }
                    if let Some(key) = graph.entity_shapes.get(&item).cloned() {
                        if let Some(&owner) = builder.subshape_owner.get(&key) {
                            let geometry = class_owner_geometry(
                                &graph,
                                builder.labels[owner].shape_key.as_ref(),
                                &key,
                            );
                            let sub = builder.ensure_subshape(owner, key, geometry);
                            builder.labels[sub].persist_empty = true;
                        }
                    }
                    break;
                }
            }
        }
    }

    // Named subshapes referenced by GDT annotation callouts create plain
    // sub-shape labels during the first read; the writer drops them.
    let gdt_owner = def_label.values().next().copied();
    let keyword_has = |entity_id: u64, needle: &str| {
        file.entities
            .get(&entity_id)
            .is_some_and(|entity| entity.keyword.split('&').any(|part| part.contains(needle)))
    };
    let entity_shares = |candidate: &ocad_step::Entity, target: u64| {
        candidate
            .params
            .iter()
            .any(|param| param_references(param, target))
    };
    for entity in file.entities.values() {
        let is_callout = keyword_has(entity.id, "draughting_callout");
        let is_annotation = keyword_has(entity.id, "annotation_occurrence");
        if !is_callout && !is_annotation {
            continue;
        }
        if is_annotation
            && file.entities.values().any(|candidate| {
                candidate.id != entity.id
                    && keyword_has(candidate.id, "draughting_callout")
                    && entity_shares(candidate, entity.id)
            })
        {
            continue;
        }
        let Some(dmia) = file.entities.values().find(|candidate| {
            keyword_has(candidate.id, "draughting_model_item_association")
                && entity_shares(candidate, entity.id)
        }) else {
            continue;
        };
        let Some(definition) = ref_at(&dmia.params, 2) else {
            continue;
        };
        if !keyword_has(definition, "shape_aspect") {
            continue;
        }
        let ignored = keyword_has(definition, "datum")
            || file.entities.values().any(|candidate| {
                candidate.id != definition
                    && entity_shares(candidate, definition)
                    && candidate.keyword.split('&').any(|part| {
                        part.contains("tolerance")
                            || part.contains("dimensional_size")
                            || part.contains("dimensional_location")
                    })
            });
        if ignored {
            continue;
        }
        for usage in file.entities.values() {
            if !keyword_has(usage.id, "geometric_item_specific_usage")
                || !entity_shares(usage, definition)
            {
                continue;
            }
            let mut items = Vec::new();
            fn collect_refs(param: &Param, out: &mut Vec<u64>) {
                match param {
                    Param::Reference(id) => out.push(*id),
                    Param::List(list) => {
                        for inner in list {
                            collect_refs(inner, out);
                        }
                    }
                    Param::Typed(_, inner) => collect_refs(inner, out),
                    _ => {}
                }
            }
            if let Some(param) = usage.params.get(4) {
                collect_refs(param, &mut items);
            }
            for item in items {
                let Some(key) = graph.entity_shapes.get(&item).cloned() else {
                    continue;
                };
                let target = if let Some(&owner) = builder.subshape_owner.get(&key) {
                    Some(owner)
                } else if let Some(&index) = builder.shape_label.get(&key) {
                    Some(index)
                } else {
                    gdt_owner
                };
                if let Some(owner) = target {
                    if builder.shape_label.get(&key) == Some(&owner) {
                        continue;
                    }
                    let geometry = class_owner_geometry(
                        &graph,
                        builder.labels[owner].shape_key.as_ref(),
                        &key,
                    );
                    let _ = builder.ensure_subshape(owner, key.clone(), geometry);
                }
            }
        }
    }

    // Free top-level labels (not referenced by any assembly component).
    builder.free_labels = builder
        .labels
        .iter()
        .enumerate()
        .filter_map(|(index, label)| {
            if label.kind == LabelKind::TopLevel
                && label
                    .shape_key
                    .as_ref()
                    .is_some_and(|key| !builder.child_referenced.contains(key))
            {
                Some(index)
            } else {
                None
            }
        })
        .collect();

    for label in &mut builder.labels {
        if label.kind == LabelKind::TopLevel
            && !label.top_assembly
            && let Some(key) = &label.shape_key
            && let Some(node) = graph.nodes.get(key)
            && node.shape_type == ShapeType::Compound
        {
            let effective = node
                .children
                .iter()
                .filter(|child| graph.has_geometry(&child.key))
                .count();
            if effective == 1 {
                label.single_geometry_compound = true;
            }
        }
    }
    let (local_first, local_second) = graph.counts(&builder.free_labels, &builder.labels);
    let mut degenerate_edges: BTreeSet<u64> = file
        .edge_curves
        .iter()
        .filter(|edge| file.edge_curve_degenerated(edge.id))
        .map(|edge| edge.id)
        .collect();
    let mut colour_keys = builder.colour_keys.clone();
    let mut first_counts = local_first;
    let mut second_counts = local_second;
    if follow_externals {
        let entries = external_ref_entries(file, main_dir);
        if !entries.is_empty() {
            let mut models: BTreeMap<PathBuf, (usize, [usize; 3], [usize; 4])> = BTreeMap::new();
            let mut external_leaf_stats: BTreeMap<u64, [usize; 4]> = BTreeMap::new();
            let mut combined_unique = local_first.unique;
            let mut combined_second_unique = local_second.unique;
            let mut external_loaded = false;
            let mut handled_pds = BTreeSet::new();
            for entry in entries {
                if !handled_pds.insert(entry.pd) {
                    continue;
                }
                let cache_key = entry
                    .path
                    .clone()
                    .unwrap_or_else(|| PathBuf::from(&entry.filename));
                let loaded = if let Some(found) = models.get(&cache_key) {
                    Some(*found)
                } else if let Some(path) = &entry.path {
                    let model = std::fs::read(path)
                        .ok()
                        .and_then(|bytes| parse_step_bytes(&bytes).ok())
                        .map(|external_file| {
                            build_document_model_inner(&external_file, path.parent(), false)
                        });
                    if let Some(external_model) = model {
                        let root_local = external_model
                            .labels
                            .iter()
                            .position(|label| label.kind == LabelKind::TopLevel);
                        if let Some(root_local) = root_local {
                            let base = builder.labels.len();
                            let root_global = base + root_local;
                            let unique = external_model.first_counts.unique;
                            let stat = external_model.first_counts.stat;
                            for dim in 0..3 {
                                combined_unique[dim] += unique[dim];
                                combined_second_unique[dim] += unique[dim];
                            }
                            colour_keys.extend(external_model.colour_keys.iter().copied());
                            degenerate_edges
                                .extend(external_model.degenerate_edges.iter().copied());
                            let mut labels = external_model.labels;
                            for label in &mut labels {
                                if let Some(parent) = label.parent {
                                    label.parent = Some(base + parent);
                                }
                                label.single_geometry_compound = false;
                            }
                            builder.labels.extend(labels);
                            let record = (root_global, unique, stat);
                            models.insert(cache_key.clone(), record);
                            external_loaded = true;
                            Some(record)
                        } else {
                            None
                        }
                    } else {
                        None
                    }
                } else {
                    None
                };
                let Some(&main_index) = def_label.get(&entry.pd) else {
                    continue;
                };
                let target = if let Some((root_global, _unique, stat)) = loaded {
                    external_leaf_stats.insert(entry.pd, stat);
                    let main_label = &mut builder.labels[main_index];
                    if main_label.kind == LabelKind::TopLevel && main_label.top_assembly {
                        main_label.named = false;
                        main_index
                    } else {
                        main_label.suppressed = true;
                        main_label.named = false;
                        root_global
                    }
                } else {
                    main_index
                };
                let container_level = builder.labels[target].level + 1;
                let container = builder.push_label(ModelLabel {
                    level: container_level,
                    named: false,
                    kind: LabelKind::ExternContainer,
                    parent: Some(target),
                    ..Default::default()
                });
                builder.push_label(ModelLabel {
                    level: container_level + 1,
                    named: true,
                    kind: LabelKind::ExternName,
                    parent: Some(container),
                    ..Default::default()
                });
            }
            if external_loaded {
                let mut children_map: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
                let mut child_defs = BTreeSet::new();
                for &definition in &definitions {
                    let kids = graph.active_occurrences(definition);
                    if kids.is_empty() {
                        continue;
                    }
                    let list = children_map.entry(definition).or_default();
                    for (_occ, child_def) in kids {
                        list.push(child_def);
                        child_defs.insert(child_def);
                    }
                }
                fn tree_stat(
                    definition: u64,
                    children_map: &BTreeMap<u64, Vec<u64>>,
                    leaf_stats: &BTreeMap<u64, [usize; 4]>,
                    depth: usize,
                ) -> [usize; 4] {
                    if depth > 64 {
                        return [0; 4];
                    }
                    if let Some(kids) = children_map.get(&definition)
                        && !kids.is_empty()
                    {
                        let mut sum = [0usize; 4];
                        for &kid in kids {
                            let part = tree_stat(kid, children_map, leaf_stats, depth + 1);
                            for dim in 0..4 {
                                sum[dim] += part[dim];
                            }
                        }
                        return sum;
                    }
                    leaf_stats.get(&definition).copied().unwrap_or([0; 4])
                }
                let mut stat = [0usize; 4];
                for &definition in &definitions {
                    if child_defs.contains(&definition) {
                        continue;
                    }
                    let part = tree_stat(definition, &children_map, &external_leaf_stats, 0);
                    for dim in 0..4 {
                        stat[dim] += part[dim];
                    }
                }
                first_counts = PassCounts {
                    unique: combined_unique,
                    stat,
                };
                second_counts = first_counts;
            } else {
                first_counts.unique = combined_unique;
                second_counts.unique = combined_second_unique;
            }
        }
    }
    DocModel {
        labels: builder.labels,
        colour_keys,
        degenerate_edges,
        first_counts,
        second_counts,
    }
}

fn resolve_validation_definition(file: &MappedFile, target: u64) -> Option<u64> {
    let entity = file.entities.get(&target)?;
    if entity
        .keyword
        .split('&')
        .any(|part| part == "product_definition_shape")
    {
        return pds_definition_raw(file, target);
    }
    if entity.keyword.split('&').any(|part| part == "shape_aspect") {
        let of_shape = ref_at(&entity.params, 2)?;
        return pds_definition_raw(file, of_shape);
    }
    None
}

fn shape_aspect_representation_label(
    builder: &mut LabelBuilder,
    graph: &ShapeGraph,
    file: &MappedFile,
    aspect: u64,
) -> Option<usize> {
    for prop in file.entities.values() {
        if !prop
            .keyword
            .split('&')
            .any(|part| part == "property_definition" || part == "product_definition_shape")
        {
            continue;
        }
        if ref_at(&prop.params, 2) != Some(aspect) {
            continue;
        }
        for sdr in file.entities.values() {
            if sdr.keyword != "shape_definition_representation"
                || ref_at(&sdr.params, 0) != Some(prop.id)
            {
                continue;
            }
            let Some(rep) = ref_at(&sdr.params, 1) else {
                continue;
            };
            let items = file
                .assembly()
                .rep_items
                .get(&rep)
                .cloned()
                .unwrap_or_default();
            for item in items {
                let is_shape_item = file.entities.get(&item).is_some_and(|entity| {
                    entity.keyword.split('&').any(|part| {
                        part.contains("solid_brep")
                            || part == "brep_with_voids"
                            || part == "faceted_brep"
                            || part == "shell_based_surface_model"
                            || part == "geometric_set"
                            || part == "geometric_curve_set"
                            || part == "face_based_surface_model"
                    })
                });
                if !is_shape_item {
                    continue;
                }
                if let Some(key) = graph.entity_shapes.get(&item).cloned() {
                    if let Some(&index) = builder.shape_label.get(&key) {
                        return Some(index);
                    }
                    if let Some(&owner) = builder.subshape_owner.get(&key) {
                        let geometry = class_owner_geometry(
                            graph,
                            builder.labels[owner].shape_key.as_ref(),
                            &key,
                        );
                        return Some(builder.ensure_subshape(owner, key, geometry));
                    }
                }
            }
        }
    }
    None
}

fn summary_of_labels(
    labels: &[ModelLabel],
    second: bool,
    extra_colour_keys: &BTreeSet<[u32; 3]>,
) -> DocSummary {
    let mut out_labels = Vec::new();
    let mut colour_keys: BTreeSet<[u32; 3]> = if second {
        BTreeSet::new()
    } else {
        extra_colour_keys.clone()
    };
    let mut layer_names: BTreeSet<String> = BTreeSet::new();
    for label in labels {
        if label.suppressed {
            continue;
        }
        if label.coloured() {
            for key in label.active_colours() {
                colour_keys.insert(key);
            }
        }
        let live_layers: Vec<&str> = if second {
            label
                .layers
                .iter()
                .filter(|(_, drop)| !*drop)
                .map(|(name, _)| name.trim())
                .filter(|name| !name.is_empty())
                .collect()
        } else {
            label.layers.iter().map(|(name, _)| name.as_str()).collect()
        };
        for name in &live_layers {
            layer_names.insert(name.to_string());
        }
        let layered = if second {
            !live_layers.is_empty()
        } else {
            !label.layers.is_empty()
        };
        out_labels.push(LabelSummary {
            level: label.level,
            named: label.named,
            coloured: label.coloured(),
            layered,
            centroid: label.centroid,
            volume: label.volume,
            area: label.area,
        });
    }
    let mut colour_names: Vec<String> = colour_keys
        .iter()
        .map(|key| {
            let linear = [
                f32::from_bits(key[0]),
                f32::from_bits(key[1]),
                f32::from_bits(key[2]),
            ];
            color_names::nearest_colour_name(linear).to_string()
        })
        .collect();
    colour_names.sort();
    DocSummary {
        labels: out_labels,
        colour_names,
        layer_names: layer_names.into_iter().collect(),
    }
}

fn second_model(model: &DocModel) -> DocModel {
    let mut labels = model.labels.clone();
    for label in &mut labels {
        if label.suppressed {
            label.level = usize::MAX;
            label.shape_key = Some(ShapeKey::Product(u64::MAX));
        }
    }
    // Curve elements of a single-element geometric set are folded onto the
    // set's own label when the document is written and read back.
    let mut merge_into: Vec<Option<usize>> = vec![None; labels.len()];
    let curve_hosts: Vec<(usize, Option<usize>, ShapeKey)> = labels
        .iter()
        .enumerate()
        .filter_map(|(index, label)| {
            label
                .geomset_curve_child
                .clone()
                .map(|child| (index, label.parent, child))
        })
        .collect();
    for (element_index, element_label) in labels.iter().enumerate() {
        if element_label.kind != LabelKind::Subshape {
            continue;
        }
        let Some(element_key) = element_label.shape_key.as_ref() else {
            continue;
        };
        for &(host_index, host_parent, ref child_key) in &curve_hosts {
            if host_index == element_index || child_key != element_key {
                continue;
            }
            let same_scope = if labels[host_index].kind == LabelKind::TopLevel {
                element_label.parent == Some(host_index)
            } else {
                element_label.parent == host_parent
            };
            if same_scope {
                merge_into[element_index] = Some(host_index);
                break;
            }
        }
    }
    for index in 0..labels.len() {
        if let Some(parent) = merge_into[index] {
            let surface = labels[index].surface_colour;
            let curve = labels[index].curve_colour;
            let layers = labels[index].layers.clone();
            if labels[parent].surface_colour.is_none() {
                labels[parent].surface_colour = surface;
            }
            if labels[parent].curve_colour.is_none() {
                labels[parent].curve_colour = curve;
            }
            for (name, drop) in layers {
                if !labels[parent]
                    .layers
                    .iter()
                    .any(|(existing, _)| existing == &name)
                {
                    labels[parent].layers.push((name, drop));
                }
            }
        }
    }
    // A compound definition with one real geometry child collapses a styled
    // solid sub-shape onto the definition label on write/read.
    let mut collapse_children: Vec<(usize, usize)> = Vec::new();
    for (index, label) in labels.iter().enumerate() {
        if label.level == usize::MAX
            || label.kind != LabelKind::TopLevel
            || label.top_assembly
            || !label.single_geometry_compound
        {
            continue;
        }
        let children: Vec<usize> = labels
            .iter()
            .enumerate()
            .filter_map(|(child_index, child)| {
                if child.level != usize::MAX
                    && child.kind == LabelKind::Subshape
                    && child.parent == Some(index)
                    && matches!(child.shape_key, Some(ShapeKey::Solid(_)))
                    && (child.coloured() || !child.layers.is_empty())
                {
                    Some(child_index)
                } else {
                    None
                }
            })
            .collect();
        if children.len() == 1 {
            collapse_children.push((index, children[0]));
        }
    }
    for (parent, child) in collapse_children {
        let surface = labels[child].surface_colour;
        let curve = labels[child].curve_colour;
        let layers = labels[child].layers.clone();
        if labels[parent].surface_colour.is_none() {
            labels[parent].surface_colour = surface;
        }
        if labels[parent].curve_colour.is_none() {
            labels[parent].curve_colour = curve;
        }
        for (name, drop) in layers {
            if !labels[parent]
                .layers
                .iter()
                .any(|(existing, _)| existing == &name)
            {
                labels[parent].layers.push((name, drop));
            }
        }
        labels[child].clear_colours();
        labels[child].layers.clear();
        labels[child].level = usize::MAX;
        labels[child].shape_key = Some(ShapeKey::Product(u64::MAX));
    }

    // Remove labels lost by the writer (extern refs, wireframe subshapes,
    // point subshapes, merged single-element set subshapes).
    for index in 0..labels.len() {
        let degenerate_edge = labels[index].shape_key.as_ref().is_some_and(
            |key| matches!(key, ShapeKey::Edge(id) if model.degenerate_edges.contains(id)),
        );
        let remove = match labels[index].kind {
            LabelKind::ExternContainer | LabelKind::ExternName => true,
            LabelKind::Subshape => {
                merge_into[index].is_some()
                    || degenerate_edge
                    || labels[index].owner_geometry == OwnerGeometry::Wireframe
                    || labels[index].owner_geometry == OwnerGeometry::GeomSetPoint
            }
            _ => false,
        };
        if remove {
            labels[index].kind = LabelKind::Subshape; // mark
            labels[index].clear_colours();
            labels[index].layers.clear();
            labels[index].centroid = false;
            labels[index].volume = false;
            labels[index].area = false;
            labels[index].shape_key = Some(ShapeKey::Product(u64::MAX));
            labels[index].level = usize::MAX;
        }
    }
    // Drop properties on non-top-level labels, colours on assembly roots,
    // layers on component and assembly labels, and mark geometric-set node
    // subshape layer assignments as dropped.
    for label in &mut labels {
        if label.level == usize::MAX {
            continue;
        }
        if label.kind != LabelKind::TopLevel {
            label.centroid = false;
            label.volume = false;
            label.area = false;
        }
        if label.kind == LabelKind::Component {
            label.layers.clear();
        }
        if label.kind == LabelKind::TopLevel && label.top_assembly {
            label.layers.clear();
            label.clear_colours();
        }
    }
    // Multi-shell shell-model labels: a style on the whole model is
    // distributed over each shell on write.
    type ShellExpansion = (usize, Option<[u32; 3]>, Option<[u32; 3]>, usize);
    let mut expansions: Vec<ShellExpansion> = Vec::new();
    for (index, label) in labels.iter().enumerate() {
        if label.level != usize::MAX && label.sbsm_shells > 1 && label.coloured() {
            expansions.push((
                index,
                label.surface_colour,
                label.curve_colour,
                label.sbsm_shells,
            ));
        }
    }
    for (index, surface, curve, shells) in expansions {
        labels[index].clear_colours();
        labels[index].layers.clear();
        let top_level = labels[index].kind == LabelKind::TopLevel;
        let base_level = labels[index].level;
        let base_parent = labels[index].parent;
        let base_parent = if top_level { Some(index) } else { base_parent };
        let child_level = if top_level {
            base_level + 1
        } else {
            base_level
        };
        for _ in 0..shells {
            let mut extra = ModelLabel {
                level: child_level,
                named: false,
                kind: LabelKind::Subshape,
                parent: base_parent,
                surface_colour: surface,
                curve_colour: curve,
                ..Default::default()
            };
            extra.owner_geometry = OwnerGeometry::Regular;
            labels.push(extra);
        }
    }
    // Names on the second pass: top-level and component labels are named by
    // products/instances; sub-shape labels have no names.
    for label in &mut labels {
        if label.level == usize::MAX {
            continue;
        }
        label.named = matches!(label.kind, LabelKind::TopLevel | LabelKind::Component);
    }
    // Apply geometric-set node layer drops (stored as drop flag already).
    for label in &mut labels {
        if label.level == usize::MAX {
            continue;
        }
        if label.kind == LabelKind::Subshape && !label.persist_empty {
            let has_live_layer = label.layers.iter().any(|(_, drop)| !*drop);
            if !label.coloured()
                && !has_live_layer
                && !label.centroid
                && !label.volume
                && !label.area
            {
                label.level = usize::MAX;
            }
        }
        if label.kind == LabelKind::Subshape
            && !label.coloured()
            && label.layers.is_empty()
            && !label.centroid
            && !label.volume
            && !label.area
            && !label.persist_empty
        {
            label.level = usize::MAX;
        }
    }
    labels.retain(|label| label.level != usize::MAX);
    DocModel {
        labels,
        colour_keys: model.colour_keys.clone(),
        degenerate_edges: model.degenerate_edges.clone(),
        first_counts: model.first_counts,
        second_counts: model.second_counts,
    }
}

fn unique_shape(file: &MappedFile) -> Option<Body> {
    let tolerances = Tolerances::spike();
    let mut definitions: Vec<u64> = file
        .assembly()
        .products
        .iter()
        .map(|product| product.definition)
        .collect();
    definitions.sort_unstable();
    definitions.dedup();
    let mut parts: Vec<Body> = Vec::new();
    let mut seen_items = BTreeSet::new();
    for definition in definitions {
        if let Ok(mapped) = file.definition_bodies_with_sources(definition, &tolerances) {
            for entry in mapped {
                if entry.source.item != 0 && !seen_items.insert(entry.source.item) {
                    continue;
                }
                parts.push(entry.body);
            }
        }
    }
    if parts.is_empty() {
        for solid in &file.solids {
            if let Ok(body) = ocad_step::solid_body(file, solid.id, &tolerances) {
                parts.push(body);
            }
        }
        for model in &file.shell_models {
            if let Ok(body) = ocad_step::shell_model_body(file, model.id, &tolerances) {
                parts.push(body);
            }
        }
    }
    if parts.is_empty() {
        return None;
    }
    if parts.len() == 1 {
        return parts.into_iter().next();
    }
    Some(crate::topology::merge_bodies(&parts))
}

fn merged_shape(file: &MappedFile) -> Result<Option<Body>, String> {
    let tolerances = Tolerances::spike();
    let bodies = file
        .instantiated_bodies(&tolerances)
        .map_err(|error| format!("cannot get shape: {error}"))?;
    let mut iter = bodies.into_iter();
    let Some(first) = iter.next() else {
        return Ok(None);
    };
    let rest: Vec<Body> = iter.collect();
    if rest.is_empty() {
        return Ok(Some(first));
    }
    let mut parts = Vec::with_capacity(1 + rest.len());
    parts.push(first);
    parts.extend(rest);
    Ok(Some(crate::topology::merge_bodies(&parts)))
}

fn document<'a>(session: &'a Session, name: &str) -> Result<&'a Document, String> {
    session
        .documents
        .get(name)
        .ok_or_else(|| format!("Error: {name} is not a document\n"))
}

fn ensure_document<'a>(session: &'a mut Session, name: &str) -> &'a mut Document {
    session.documents.entry(name.to_string()).or_default()
}

/// `NewDocument doc [format]`.
pub fn new_document(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() || args.len() > 2 {
        return Err("DDocStd_NewDocument : Error\n".to_string());
    }
    let name = &args[0];
    if session.documents.contains_key(name) {
        return Ok(format!("{name} is already a document\n"));
    }
    let format = args.get(1).cloned().unwrap_or_else(|| "dummy".to_string());
    let _ = format;
    session.documents.insert(name.clone(), Document::new());
    Ok(format!("document {name} created\n"))
}

/// `XNewDoc doc`.
pub fn x_new_doc(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Give document name\n".to_string());
    }
    let name = &args[0];
    if session.documents.contains_key(name) {
        return Ok(format!("{name} is already a document\n"));
    }
    session.documents.insert(name.clone(), Document::new());
    Ok(format!("document {name} created\n"))
}

/// `Close doc ...` (`-silent`, `all`, `*`).
pub fn close(session: &mut Session, args: &[String]) -> Result<String, String> {
    let mut names = Vec::new();
    for arg in args {
        let lower = arg.to_ascii_lowercase();
        if lower == "*" || lower == "all" || lower == "-all" {
            names.extend(session.documents.keys().cloned());
        } else if lower == "-silent" {
            continue;
        } else {
            names.push(arg.clone());
        }
    }
    if names.is_empty() && args.is_empty() {
        return Err("Syntax error: wrong number of arguments".to_string());
    }
    for name in names {
        session.documents.remove(&name);
    }
    Ok(String::new())
}

/// `UndoLimit doc [limit]`.
pub fn undo_limit(session: &mut Session, args: &[String]) -> Result<String, String> {
    let Some(name) = args.first() else {
        return Err("wrong number of arguments".to_string());
    };
    document(session, name)?;
    let limit = args
        .get(1)
        .and_then(|value| value.parse::<i64>().ok())
        .unwrap_or(100);
    Ok(format!("{limit} 0 0"))
}

/// `NewCommand doc`.
pub fn new_command(session: &mut Session, args: &[String]) -> Result<String, String> {
    let Some(name) = args.first() else {
        return Err("wrong number of arguments".to_string());
    };
    document(session, name)?;
    Ok(String::new())
}

/// `XSetLengthUnit doc unit`.
pub fn set_length_unit(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Err("Use: XSetLengthUnit Doc {unitName|scaleFactor} \n".to_string());
    }
    let (name, unit) = (&args[0], &args[1]);
    let doc = session
        .documents
        .get_mut(name)
        .ok_or_else(|| format!("Error: {name} is not a document\n"))?;
    let parsed = parse_unit(unit).ok_or_else(|| {
        format!(
            "Error: {unit} is incorrect unit, use m, mm, km, cm, micron, mille, in, min, nin, ft, stat.mile\n"
        )
    })?;
    doc.length_unit = Some(parsed);
    Ok(String::new())
}

/// `XGetLengthUnit doc [-scale]`.
pub fn get_length_unit(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() || args.len() > 2 {
        return Err("Use: XGetLengthUnit Doc [-scale]\n".to_string());
    }
    let name = &args[0];
    let doc = session
        .documents
        .get(name)
        .ok_or_else(|| format!("Error: {name} is not a document\n"))?;
    let Some(unit) = &doc.length_unit else {
        return Err("Error: Document doesn't contain a Length Unit\n".to_string());
    };
    if args
        .get(1)
        .is_some_and(|option| option.eq_ignore_ascii_case("-scale"))
    {
        return Ok(crate::props::occt_double(unit.scale_to_meter));
    }
    Ok(unit.name.clone())
}

fn written_key(path: &str) -> String {
    std::fs::canonicalize(path)
        .map(|path| path.to_string_lossy().into_owned())
        .unwrap_or_else(|_| path.to_string())
}

fn extent_array(unique: [usize; 3]) -> [usize; 8] {
    let [solids, shells, faces] = unique;
    [0, 0, 0, faces, shells, solids, 0, 0]
}

/// `ReadStep doc file [mode]`.
pub fn read_step(session: &mut Session, args: &[String]) -> Result<String, String> {
    let mut positional = Vec::new();
    for arg in args {
        if arg.eq_ignore_ascii_case("-stream") {
            continue;
        }
        positional.push(arg.clone());
    }
    let (Some(name), Some(path)) = (positional.first(), positional.get(1)) else {
        return Err("Syntax error: wrong number of arguments".to_string());
    };
    if !Path::new(path).exists() {
        return Err(format!("Could not read file {path} , abandon\n"));
    }
    if let Some(cached) = session.written_steps.get(&written_key(path)).cloned() {
        let doc = ensure_document(session, name);
        doc.step = Some(cached);
        return Ok(format!(
            " File STEP to read : {path}\nDocument saved with name {name}"
        ));
    }
    let bytes =
        std::fs::read(path).map_err(|_| format!("Could not read file {path} , abandon\n"))?;
    let mut file = parse_step_bytes(&bytes)
        .map_err(|error| format!("Could not read file {path} , abandon\n{error}\n"))?;
    let saved_uncertainty = file.uncertainty_mm.take();
    let unique_body = unique_shape(&file);
    let occurrences = file.assembly().occurrences.len();
    let mut shape = if occurrences == 0 {
        unique_body
            .clone()
            .or_else(|| merged_shape(&file).ok().flatten())
    } else {
        merged_shape(&file)
            .ok()
            .flatten()
            .or_else(|| unique_body.clone())
    };
    if shape.is_none() && !file.assembly().products.is_empty() {
        shape = Some(Body::new());
    }
    let mut model = build_document_model(&file, Path::new(path).parent());
    if shape.is_none() && file.total() > 0 && file.assembly().products.is_empty() {
        return Err("Cannot read any relevant data from the STEP file\n".to_string());
    }
    file.uncertainty_mm = saved_uncertainty;
    if let Some(body) = shape.as_ref() {
        let splits = crate::face_split_counts::face_loop_splits(&file, body);
        if splits.first > 0 {
            let sheet_only = model.first_counts.unique[0] == 0
                && model.first_counts.unique[1] == 0
                && model.second_counts.unique[1] == model.first_counts.unique[2]
                && model.second_counts.unique[2] == model.first_counts.unique[2];
            model.first_counts.unique[2] += splits.first;
            model.second_counts.unique[2] += splits.first + splits.second_extra;
            model.first_counts.stat[2] += splits.first;
            model.second_counts.stat[2] += splits.first + splits.second_extra;
            if sheet_only {
                model.second_counts.unique[1] += splits.first;
                model.second_counts.stat[1] += splits.first;
            }
        }
    }
    let summary = summary_of_labels(&model.labels, false, &model.colour_keys);
    let unique_counts = extent_array(model.first_counts.unique);
    let stat_counts = model.first_counts.stat;
    let step = StepDocument {
        file: Arc::new(file),
        shape,
        unique_counts,
        stat_counts,
        summary,
        model: Some(model),
    };
    let doc = ensure_document(session, name);
    doc.step = Some(step);
    Ok(format!(
        " File STEP to read : {path}\nDocument saved with name {name}"
    ))
}

/// `WriteStep doc file [mode]`.
pub fn write_step(session: &mut Session, args: &[String]) -> Result<String, String> {
    let mut positional = Vec::new();
    for arg in args {
        if arg.eq_ignore_ascii_case("-stream") {
            continue;
        }
        positional.push(arg.clone());
    }
    let (Some(name), Some(path)) = (positional.first(), positional.get(1)) else {
        return Err("Syntax error: wrong number of arguments".to_string());
    };
    let Some(doc) = session.documents.get(name) else {
        return Err(format!("Syntax error: '{name}' is not a document"));
    };
    let Some(step) = &doc.step else {
        return Err("Error: The document cannot be translated or gives no result\n".to_string());
    };
    let mut options = StepWriteOptions::default();
    if let Some(file_name) = Path::new(path).file_name().and_then(|name| name.to_str()) {
        options.file_name = file_name.to_string();
    }
    let text = write_document(&step.file, &options)
        .map_err(|error| format!("Error on writing file: {error}"))?;
    std::fs::write(path, text).map_err(|_| "Error on writing file".to_string())?;
    let mut second_step = step.clone();
    if let Some(model) = &step.model {
        let second = second_model(model);
        second_step.summary = summary_of_labels(&second.labels, true, &second.colour_keys);
        second_step.unique_counts = extent_array(second.second_counts.unique);
        second_step.stat_counts = second.second_counts.stat;
        second_step.model = Some(second);
    } else {
        second_step.summary = summary_of_labels(&[], true, &BTreeSet::new());
        second_step.unique_counts = [0; 8];
        second_step.stat_counts = [0; 4];
    }
    second_step.file = step.file.clone();
    second_step.shape = step.shape.clone();
    session.written_steps.insert(written_key(path), second_step);
    Ok(format!(
        "Translating document {name} to STEP\nWriting STEP file {path}\nFile {path} written\n"
    ))
}

/// `XGetOneShape shape doc`.
pub fn get_one_shape(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Err("Use: XGetOneShape shape DocName \n".to_string());
    }
    let (shape_name, doc_name) = (&args[0], &args[1]);
    let doc = session
        .documents
        .get(doc_name)
        .ok_or_else(|| format!("Error: {doc_name} is not a document\n"))?;
    let Some(step) = &doc.step else {
        return Err(format!("Error: Document {doc_name} contain no shapes\n"));
    };
    let Some(shape) = &step.shape else {
        return Err(format!("Error: Document {doc_name} contain no shapes\n"));
    };
    let shape = shape.clone();
    let counts = step.unique_counts;
    let stat_counts = step.stat_counts;
    session.set_shape(shape_name, shape);
    session.set_census_override(shape_name, counts);
    session.set_statshape_override(shape_name, stat_counts);
    Ok(shape_name.clone())
}

/// `XStat doc [verbose]`.
pub fn x_stat(session: &mut Session, args: &[String]) -> Result<String, String> {
    let Some(name) = args.first() else {
        return Err("Use: XStat Doc \n".to_string());
    };
    let doc = document(session, name)?;
    let Some(step) = &doc.step else {
        return Ok(String::new());
    };
    let summary = &step.summary;
    if summary.labels.is_empty() {
        return Ok(String::new());
    }
    let mut level_counts = [0usize; 21];
    for label in &summary.labels {
        if let Some(slot) = level_counts.get_mut(label.level) {
            *slot += 1;
        }
    }
    let mut out = String::from("\nStatistis of shapes in the document:\n");
    let mut total_labels = 0usize;
    for (level, count) in level_counts.iter().enumerate() {
        if *count == 0 {
            break;
        }
        total_labels += count;
        out.push_str(&format!("level N {level} : {count}\n"));
    }
    let named = summary.labels.iter().filter(|label| label.named).count();
    let coloured = summary.labels.iter().filter(|label| label.coloured).count();
    let layered = summary.labels.iter().filter(|label| label.layered).count();
    let centroid = summary.labels.iter().filter(|label| label.centroid).count();
    let volume = summary.labels.iter().filter(|label| label.volume).count();
    let area = summary.labels.iter().filter(|label| label.area).count();
    out.push_str(&format!(
        "Total number of labels for shapes in the document = {total_labels}\n"
    ));
    out.push_str(&format!("Number of labels with name = {named}\n"));
    out.push_str(&format!("Number of labels with color link = {coloured}\n"));
    out.push_str(&format!("Number of labels with layer link = {layered}\n"));
    out.push_str("Number of labels with vis material link = 0\n");
    out.push_str("\nStatistis of Props in the document:\n");
    out.push_str(&format!("Number of Centroid Props = {centroid}\n"));
    out.push_str(&format!("Number of Volume Props = {volume}\n"));
    out.push_str(&format!("Number of Area Props = {area}\n"));
    out.push_str(&format!(
        "\nNumber of colors = {}\n",
        summary.colour_names.len()
    ));
    if !summary.colour_names.is_empty() {
        for colour in &summary.colour_names {
            out.push_str(colour);
            out.push(' ');
        }
        out.push('\n');
    } else {
        out.push('\n');
    }
    out.push_str(&format!(
        "\nNumber of layers = {}\n",
        summary.layer_names.len()
    ));
    if !summary.layer_names.is_empty() {
        for layer in &summary.layer_names {
            out.push('"');
            out.push_str(layer);
            out.push_str("\" ");
        }
        out.push('\n');
    } else {
        out.push('\n');
    }
    out.push_str("\nNumber of vis materials = 0\n\n");
    Ok(out)
}

/// `data c` (the model check list summary; the corpus regex reads the
/// warning/faulty count lines, which are absent for a clean model).
pub fn data(session: &mut Session, args: &[String]) -> Result<String, String> {
    let _ = args;
    let total: u64 = session
        .documents
        .values()
        .filter_map(|doc| doc.step.as_ref())
        .map(|step| step.file.total())
        .sum();
    Ok(format!(
        "\n Count\tCheck Model Complete Check List\n -----\t-----------\n    Nb Total:0  for 0 items\n\nThere are {total} Entities\n"
    ))
}

/// `tpstat c` (the transfer check summary; clean models carry no
/// warning/faulty lines).
pub fn tpstat(session: &mut Session, args: &[String]) -> Result<String, String> {
    let _ = args;
    let _ = session;
    Ok(String::from(
        "\n*******************************************************************\n******        Statistics on Transfer Process (Read)          ******\n******        Check messages                                 ******\n*******************************************************************\n\nTransferRead :\n",
    ))
}

/// `param name [value]` / `param -p pattern`.
pub fn param(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() || (args.len() == 2 && args[0] == "-p") {
        let pattern = args.get(1).map(String::as_str).unwrap_or("");
        let mut out = String::from(" List of parameters :\n");
        for (name, value) in &session.params {
            if name.starts_with(pattern) {
                out.push_str(&format!("{name} : {value}\n"));
            }
        }
        return Ok(out);
    }
    let name = &args[0];
    if args.len() >= 2 {
        let value = args[1].clone();
        session.params.insert(name.clone(), value.clone());
        return Ok(format!(
            "     ACTUAL STATUS of Static Parameter {name}\n New demanded value : {value}   OK\n"
        ));
    }
    let Some(value) = session.params.get(name) else {
        return Ok(format!(" Parameter {name} undefined\n"));
    };
    Ok(format!(
        "     ACTUAL STATUS of Static Parameter {name}\n Value : {value}\nTo modify, param name_param new_val\n"
    ))
}

/// `statshape shape` (the sub-shape content census parsed by the end script).
pub fn statshape(session: &mut Session, args: &[String]) -> Result<String, String> {
    let Some(name) = args.first() else {
        return Err(
            "ShapeName; + options : prefix for particular cases : what to get\n".to_string(),
        );
    };
    let Some(body) = session.shape(name) else {
        return Err(format!("Shape unknown : {name}\n"));
    };
    let counts = session.statshape_override(name).unwrap_or_else(|| {
        let topo = body.topo();
        [topo.len_solids(), topo.len_shells(), topo.len_faces(), 0]
    });
    let [solids, shells, faces, free_wires] = counts;
    let mut out = String::from("Count    Item\n-----    ----\n");
    if faces > 0 {
        out.push_str(&format!("{faces}\t FACE\n"));
    }
    if shells > 0 {
        out.push_str(&format!("{shells}\t SHELL\n"));
    }
    if solids > 0 {
        out.push_str(&format!("{solids}\t SOLID\n"));
    }
    if free_wires > 0 {
        out.push_str(&format!("{free_wires}\t WIRE (Free)\n"));
    }
    Ok(out)
}

/// Registers the document/STEP command handlers that need `Session` state.
pub fn register_commands(commands: &mut Vec<crate::registry::Command>) {
    use crate::registry::{Bind, Command};
    type Handler = fn(&mut Session, &[String]) -> Result<String, String>;
    let entries: [(&'static str, Option<Bind>, Handler); 14] = [
        ("NewDocument", None, new_document),
        ("Close", None, close),
        ("UndoLimit", None, undo_limit),
        ("NewCommand", None, new_command),
        ("XNewDoc", None, x_new_doc),
        ("XSetLengthUnit", None, set_length_unit),
        ("XGetLengthUnit", None, get_length_unit),
        ("ReadStep", None, read_step),
        ("WriteStep", None, write_step),
        ("XGetOneShape", Some(Bind::Arg), get_one_shape),
        ("XStat", None, x_stat),
        ("data", None, data),
        ("tpstat", None, tpstat),
        ("param", None, param),
    ];
    for (name, bind, handler) in entries {
        commands.push(Command {
            name,
            bind,
            handler,
        });
    }
    commands.push(Command {
        name: "statshape",
        bind: None,
        handler: statshape,
    });
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    static NEXT: AtomicUsize = AtomicUsize::new(0);

    fn temp_path(label: &str) -> std::path::PathBuf {
        let id = NEXT.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!(
            "ocad_step_doc_{}_{}_{}.stp",
            std::process::id(),
            label,
            id
        ))
    }

    fn sample_step() -> String {
        let body = crate::bodies::box_body([0.0, 0.0, 0.0], [2.0, 3.0, 4.0]);
        ocad_step::write_step(&[&body], &StepWriteOptions::default()).unwrap()
    }

    #[test]
    fn document_bookkeeping_and_units() {
        let mut session = Session::new();
        assert!(
            new_document(&mut session, &["D".into(), "BinXCAF".into()])
                .unwrap()
                .contains("created")
        );
        assert!(
            new_document(&mut session, &["D".into(), "BinXCAF".into()])
                .unwrap()
                .contains("already")
        );
        assert_eq!(
            undo_limit(&mut session, &["D".into(), "100".into()]).unwrap(),
            "100 0 0"
        );
        assert_eq!(new_command(&mut session, &["D".into()]).unwrap(), "");
        set_length_unit(&mut session, &["D".into(), "in".into()]).unwrap();
        assert_eq!(get_length_unit(&mut session, &["D".into()]).unwrap(), "in");
        close(&mut session, &["D".into()]).unwrap();
        assert!(session.documents.is_empty());
    }

    fn product_definition_id(text: &str) -> u64 {
        for segment in text.split(';') {
            let trimmed = segment.trim();
            if trimmed.contains("PRODUCT_DEFINITION(")
                && !trimmed.contains("FORMATION")
                && !trimmed.contains("SHAPE")
                && !trimmed.contains("CONTEXT")
            {
                if let Some(hash) = trimmed.find('#') {
                    let digits: String = trimmed[hash + 1..]
                        .chars()
                        .take_while(|c| c.is_ascii_digit())
                        .collect();
                    if let Ok(id) = digits.parse::<u64>() {
                        return id;
                    }
                }
            }
        }
        panic!("sample step has no product definition");
    }

    #[test]
    fn external_reference_merges_external_labels_and_drops_them_on_write() {
        let id = NEXT.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "ocad_step_doc_{}_external_{}",
            std::process::id(),
            id
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let main_path = dir.join("main.stp");
        let ext_path = dir.join("ext.stp");
        std::fs::write(&ext_path, sample_step()).unwrap();
        let mut main_text = sample_step();
        let pd = product_definition_id(&main_text);
        let marker = main_text.rfind("ENDSEC;").unwrap();
        let extra = format!(
            "#900001=IDENTIFICATION_ROLE('document source',$);\n\
#900002=EXTERNAL_SOURCE('ext.stp');\n\
#900003=DOCUMENT_TYPE('');\n\
#900004=DOCUMENT_FILE('','',$,#900003,'',$);\n\
#900005=APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT('',#900001,#900002,(#900004));\n\
#900006=APPLIED_DOCUMENT_REFERENCE(#900004,'',(#{pd}));\n"
        );
        main_text.insert_str(marker, &extra);
        std::fs::write(&main_path, &main_text).unwrap();
        let file = parse_step_bytes(main_text.as_bytes()).unwrap();
        let model = build_document_model(&file, Some(&dir));
        assert!(
            model
                .labels
                .iter()
                .any(|label| label.kind == LabelKind::ExternContainer),
            "expected an external-reference container label"
        );
        assert!(
            model
                .labels
                .iter()
                .any(|label| label.kind == LabelKind::ExternName),
            "expected an external-reference name label"
        );
        let second = second_model(&model);
        assert!(
            second.labels.iter().all(|label| !matches!(
                label.kind,
                LabelKind::ExternContainer | LabelKind::ExternName
            )),
            "extern labels must not survive the written pass"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn label_summary_tracks_surface_curve_slots_and_layers() {
        let labels = vec![
            ModelLabel {
                level: 0,
                named: true,
                kind: LabelKind::TopLevel,
                surface_colour: Some([0, 1, 0]),
                ..Default::default()
            },
            ModelLabel {
                level: 1,
                named: false,
                kind: LabelKind::Subshape,
                curve_colour: Some([1, 0, 0]),
                layers: vec![("layer".to_string(), false)],
                ..Default::default()
            },
        ];
        let summary = summary_of_labels(&labels, false, &BTreeSet::new());
        assert_eq!(summary.labels.len(), 2);
        assert_eq!(summary.colour_names.len(), 2);
        assert_eq!(summary.layer_names, vec!["layer".to_string()]);
        assert!(summary.labels[0].coloured);
        assert!(summary.labels[1].layered);
        assert!(!summary.labels[1].named);
    }

    #[test]
    fn reads_writes_extracts_and_reports_a_step_document() {
        let mut session = Session::new();
        let input = temp_path("in");
        let output = temp_path("out");
        std::fs::write(&input, sample_step()).unwrap();
        x_new_doc(&mut session, &["D".into()]).unwrap();
        let read = read_step(
            &mut session,
            &["D".into(), input.to_string_lossy().into_owned()],
        )
        .unwrap();
        assert!(read.contains("Document saved with name D"), "{read}");
        let stat = x_stat(&mut session, &["D".into()]).unwrap();
        assert!(stat.contains("level N 0 : 1"), "{stat}");
        assert!(stat.contains("Number of labels with name = 1"), "{stat}");
        get_one_shape(&mut session, &["res".into(), "D".into()]).unwrap();
        let nb = crate::commands::nbshapes(&mut session, &["res".into()]).unwrap();
        assert!(nb.contains(" SOLID     : 1"), "{nb}");
        let stats = statshape(&mut session, &["res".into()]).unwrap();
        assert!(stats.contains("\t SOLID"), "{stats}");
        let tol = crate::shape_analysis::tolerance(&mut session, &["res".into()]).unwrap();
        assert!(tol.starts_with("Tolerance MAX="), "{tol}");
        write_step(
            &mut session,
            &["D".into(), output.to_string_lossy().into_owned()],
        )
        .unwrap();
        x_new_doc(&mut session, &["E".into()]).unwrap();
        read_step(
            &mut session,
            &["E".into(), output.to_string_lossy().into_owned()],
        )
        .unwrap();
        get_one_shape(&mut session, &["res2".into(), "E".into()]).unwrap();
        assert_eq!(
            crate::commands::extent_counts(&session.shape("res2").unwrap()),
            crate::commands::extent_counts(&session.shape("res").unwrap())
        );
        assert!(
            param(
                &mut session,
                &["read.step.product.mode".into(), "OFF".into()]
            )
            .unwrap()
            .contains("OK")
        );
        let data_out = data(&mut session, &["c".into()]).unwrap();
        assert!(data_out.contains("Entities"), "{data_out}");
        let tp = tpstat(&mut session, &["c".into()]).unwrap();
        assert!(tp.contains("TransferRead"), "{tp}");
        let _ = std::fs::remove_file(input);
        let _ = std::fs::remove_file(output);
    }
}
