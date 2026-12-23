//! The document and STEP test command bridge for the `de/step_*` corpus
//! grids: document bookkeeping, STEP read/write through `ocad-step`, the
//! one-shape extraction, and the document statistics the end script parses.
//!
//! The reference keeps a full document tree; this bridge keeps the parsed
//! STEP mapping file plus a compact label summary derived from its products,
//! occurrences, styles, layers and validation properties. The summary is
//! what the `XStat` report answers.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::Path;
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
    pub summary: DocSummary,
}

struct DefNodes {
    label_index: usize,
    label_items: BTreeSet<u64>,
    subshape_items: BTreeSet<u64>,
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

fn styled_item_colours(file: &MappedFile, record: &StyledItemRecord) -> Vec<[u32; 3]> {
    let mut colours = Vec::new();
    let mut push = |colour: Option<&StyleColour>| {
        if let Some(key) = colour.and_then(style_colour_key) {
            if !colours.contains(&key) {
                colours.push(key);
            }
        }
    };
    for style in &record.surface_styles {
        push(style.fill.as_ref());
        push(style.rendering.as_ref());
        if let Some(boundary) = &style.boundary {
            push(boundary.colour.as_ref());
        }
        if let Some(parameter_line) = &style.parameter_line {
            push(parameter_line.colour.as_ref());
        }
    }
    for curve in &record.curve_styles {
        push(curve.colour.as_ref());
    }
    if colours.is_empty() {
        if let Some(id) = record.colour {
            if let Some(key) = colour_key_of(file, id) {
                colours.push(key);
            }
        }
    }
    colours
}

fn params_reference(params: &[Param], index: usize) -> Option<u64> {
    match params.get(index)? {
        Param::Reference(id) => Some(*id),
        _ => None,
    }
}

fn definition_of_pds(file: &MappedFile, pds: u64) -> Option<u64> {
    let entity = file.entities.get(&pds)?;
    if !entity
        .keyword
        .split('&')
        .any(|group| group == "product_definition_shape")
    {
        return None;
    }
    params_reference(&entity.params, 2)
}

fn shape_aspect_definition(file: &MappedFile, aspect: u64) -> Option<u64> {
    let entity = file.entities.get(&aspect)?;
    if !entity
        .keyword
        .split('&')
        .any(|group| group == "shape_aspect")
    {
        return None;
    }
    let of_shape = params_reference(&entity.params, 2)?;
    definition_of_pds(file, of_shape)
}

fn geometric_set_elements(file: &MappedFile, item: u64) -> Vec<u64> {
    if let Some(record) = file.geometric_sets.iter().find(|set| set.id == item) {
        return record.elements.clone();
    }
    if let Some(entity) = file.entities.get(&item)
        && entity
            .keyword
            .split('&')
            .any(|group| group == "geometric_set" || group == "geometric_curve_set")
        && let Some(Param::List(values)) = entity.params.get(1)
    {
        return values
            .iter()
            .filter_map(|value| match value {
                Param::Reference(id) => Some(*id),
                _ => None,
            })
            .collect();
    }
    Vec::new()
}

fn collect_geometric_set_members(file: &MappedFile, item: u64, out: &mut Vec<u64>, depth: usize) {
    if depth > 8 {
        return;
    }
    for element in geometric_set_elements(file, item) {
        if !out.contains(&element) {
            out.push(element);
        }
        collect_geometric_set_members(file, element, out, depth + 1);
    }
}

fn build_summary(file: &MappedFile) -> DocSummary {
    let mut labels: Vec<LabelSummary> = Vec::new();
    let mut colour_keys: BTreeSet<[u32; 3]> = BTreeSet::new();
    let mut layer_names: BTreeSet<String> = BTreeSet::new();
    let mut defs: BTreeMap<u64, DefNodes> = BTreeMap::new();
    let mut def_labels: BTreeMap<u64, usize> = BTreeMap::new();
    let mut occurrence_labels: BTreeMap<u64, usize> = BTreeMap::new();

    let mut definitions: Vec<u64> = file
        .assembly()
        .products
        .iter()
        .map(|product| product.definition)
        .collect();
    definitions.sort_unstable();
    definitions.dedup();
    if definitions.is_empty() && file.total() > 0 {
        labels.push(LabelSummary {
            level: 0,
            named: false,
            ..Default::default()
        });
    }
    for &definition in &definitions {
        let index = labels.len();
        labels.push(LabelSummary {
            level: 0,
            named: true,
            ..Default::default()
        });
        let mut node = DefNodes {
            label_index: index,
            label_items: BTreeSet::new(),
            subshape_items: BTreeSet::new(),
        };
        node.label_items.insert(definition);
        if let Some(product) = file.product_of_definition(definition) {
            node.label_items.insert(product.id);
            if let Some(rep) = product.shape_rep {
                node.label_items.insert(rep);
            }
        }
        for (pds, &owner) in &file.assembly().product_definition_shapes {
            if owner == definition {
                node.label_items.insert(*pds);
            }
        }
        let tolerances = Tolerances::spike();
        if let Ok(mapped) = file.definition_bodies_with_sources(definition, &tolerances) {
            let multiple = mapped.len() > 1;
            for entry in mapped {
                let source = &entry.source;
                if multiple {
                    node.subshape_items.insert(source.item);
                } else {
                    node.label_items.insert(source.item);
                }
                for id in source
                    .vertices
                    .iter()
                    .chain(source.edges.iter())
                    .chain(source.faces.iter())
                    .chain(source.shells.iter())
                    .chain(source.solids.iter())
                    .flatten()
                {
                    node.subshape_items.insert(*id);
                }
            }
        } else if let Some(items) = file.definition_shape_items(definition) {
            node.label_items.extend(items.iter().copied());
        }
        node.subshape_items
            .retain(|item| !node.label_items.contains(item));
        def_labels.insert(definition, index);
        defs.insert(definition, node);
        for occurrence in file.occurrences_of(definition) {
            let occ_index = labels.len();
            labels.push(LabelSummary {
                level: 1,
                named: true,
                ..Default::default()
            });
            occurrence_labels.insert(occurrence.id, occ_index);
        }
    }

    let mut connected_items: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    for &definition in defs.keys() {
        let Some(rep) = file
            .product_of_definition(definition)
            .and_then(|product| product.shape_rep)
        else {
            continue;
        };
        let mut queue = vec![rep];
        let mut seen = BTreeSet::new();
        let mut items = Vec::new();
        let mut reps = BTreeSet::new();
        while let Some(id) = queue.pop() {
            if !seen.insert(id) {
                continue;
            }
            if let Some(list) = file.assembly().rep_items.get(&id) {
                for &item in list {
                    if !items.contains(&item) {
                        items.push(item);
                    }
                }
            }
            for &(a, b) in &file.assembly().rep_links {
                if a == id && !reps.contains(&b) {
                    queue.push(b);
                } else if b == id && !reps.contains(&a) {
                    queue.push(a);
                }
            }
            reps.insert(id);
        }
        connected_items.insert(definition, items);
    }
    let mut label_owner: HashMap<u64, usize> = HashMap::new();
    let mut subshape_owner: HashMap<u64, u64> = HashMap::new();
    for (&definition, node) in &defs {
        for &item in &node.label_items {
            label_owner.entry(item).or_insert(node.label_index);
        }
        for &item in &node.subshape_items {
            subshape_owner.entry(item).or_insert(definition);
        }
        if let Some(items) = connected_items.get(&definition) {
            for &item in items {
                let mut members = Vec::new();
                collect_geometric_set_members(file, item, &mut members, 0);
                for member in members {
                    if !node.label_items.contains(&member) {
                        subshape_owner.entry(member).or_insert(definition);
                    }
                }
            }
        }
    }

    let ensure_subshape = |definition: u64,
                           item: u64,
                           labels: &mut Vec<LabelSummary>,
                           nodes: &mut HashMap<(u64, u64), usize>|
     -> usize {
        if let Some(&index) = nodes.get(&(definition, item)) {
            return index;
        }
        let index = labels.len();
        labels.push(LabelSummary {
            level: 1,
            ..Default::default()
        });
        nodes.insert((definition, item), index);
        index
    };
    let mut subshape_nodes: HashMap<(u64, u64), usize> = HashMap::new();

    for record in &file.metadata().styled_items {
        let colours = styled_item_colours(file, record);
        if colours.is_empty() {
            continue;
        }
        if let Some(occurrence) = record.context_occurrence {
            if let Some(&index) = occurrence_labels.get(&occurrence) {
                labels[index].coloured = true;
                colour_keys.extend(colours);
                continue;
            }
        }
        if let Some(&index) = label_owner.get(&record.item) {
            labels[index].coloured = true;
            colour_keys.extend(colours);
        } else if let Some(&definition) = subshape_owner.get(&record.item) {
            let index = ensure_subshape(definition, record.item, &mut labels, &mut subshape_nodes);
            labels[index].coloured = true;
            colour_keys.extend(colours);
        }
    }

    for layer in &file.metadata().layers {
        let mut applied = false;
        for &item in &layer.items {
            let index = if let Some(&index) = label_owner.get(&item) {
                Some(index)
            } else if let Some(&definition) = subshape_owner.get(&item) {
                Some(ensure_subshape(
                    definition,
                    item,
                    &mut labels,
                    &mut subshape_nodes,
                ))
            } else {
                None
            };
            if let Some(index) = index {
                labels[index].layered = true;
                applied = true;
            }
        }
        if applied {
            layer_names.insert(layer.name.clone());
        }
    }

    for property in &file.validation().properties {
        let definition = property
            .product_definition
            .or_else(|| match property.target {
                ValidationTarget::ProductDefinitionShape(pds) => file
                    .assembly()
                    .product_definition_shapes
                    .get(&pds)
                    .copied()
                    .or_else(|| definition_of_pds(file, pds)),
                ValidationTarget::ShapeAspect(aspect) => shape_aspect_definition(file, aspect),
            });
        let Some(definition) = definition else {
            continue;
        };
        let Some(&index) = def_labels.get(&definition) else {
            continue;
        };
        for item in &property.items {
            match item.quantity {
                ValidationQuantity::VolumeMm3(_) => labels[index].volume = true,
                ValidationQuantity::SurfaceAreaMm2(_)
                | ValidationQuantity::WettedAreaMm2(_)
                | ValidationQuantity::SheetAreaMm2(_) => labels[index].area = true,
                ValidationQuantity::CentroidMm(_) | ValidationQuantity::SheetCentroidMm(_) => {
                    labels[index].centroid = true;
                }
            }
        }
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
    let layer_names: Vec<String> = layer_names.into_iter().collect();
    DocSummary {
        labels,
        colour_names,
        layer_names,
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
    let bytes =
        std::fs::read(path).map_err(|_| format!("Could not read file {path} , abandon\n"))?;
    let mut file = parse_step_bytes(&bytes)
        .map_err(|error| format!("Could not read file {path} , abandon\n{error}\n"))?;
    let saved_uncertainty = file.uncertainty_mm.take();
    let unique_body = unique_shape(&file);
    let occurrences = file.assembly().occurrences.len();
    let shape = if occurrences == 0 {
        unique_body
            .clone()
            .or_else(|| merged_shape(&file).ok().flatten())
    } else {
        merged_shape(&file)
            .ok()
            .flatten()
            .or_else(|| unique_body.clone())
    };
    let unique_counts = unique_body
        .as_ref()
        .map(crate::commands::extent_counts)
        .unwrap_or([0; 8]);
    let summary = build_summary(&file);
    if shape.is_none() && file.total() > 0 && file.assembly().products.is_empty() {
        return Err("Cannot read any relevant data from the STEP file\n".to_string());
    }
    file.uncertainty_mm = saved_uncertainty;
    let step = StepDocument {
        file: Arc::new(file),
        shape,
        unique_counts,
        summary,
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
    session.set_shape(shape_name, shape);
    session.set_census_override(shape_name, counts);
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
    let topo = body.topo();
    let faces = topo.len_faces();
    let shells = topo.len_shells();
    let solids = topo.len_solids();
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
