//! Builds an [`ocad_assembly::Assembly`] from a file's STEP product facts.
//!
//! The STEP reader keeps products, occurrences and placements as flat
//! records; this module folds them into the kernel assembly model: one
//! definition per product definition, shared occurrences as sub-assembly
//! children, and a root occurrence for every top-level product. Local B-rep
//! geometry is optional: the default conversion builds the structure,
//! metadata and record-based local bounds only, and callers fill geometry
//! later with [`StepAssembly::load_geometry`] or
//! [`StepAssembly::load_definition_geometry`] (L-04).

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use ocad_assembly::{Assembly, AssemblyError, Bounds, DefinitionId, InstanceId, Metadata, Parent};
use ocad_brep::Body;
use ocad_math::{Similarity3, Tolerances};

use crate::brep::BrepError;
use crate::geom::MappedFile;
use crate::source::{BodySource, MappedBody};
use crate::units::FileUnits;

/// How a STEP file's assembly facts are converted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AssemblyBuildOptions {
    /// Build local B-rep bodies for every part definition during the
    /// conversion. The default leaves geometry slots empty so the structure
    /// can be used before geometry is loaded (L-04).
    pub load_geometry: bool,
}

impl AssemblyBuildOptions {
    /// Structure, metadata and bounds only; geometry stays deferred.
    pub const fn structure_only() -> Self {
        Self {
            load_geometry: false,
        }
    }

    /// Builds local bodies for every part definition during conversion.
    pub const fn with_geometry() -> Self {
        Self {
            load_geometry: true,
        }
    }
}

/// A converted STEP assembly together with the STEP-to-kernel id maps.
#[derive(Debug, Clone)]
pub struct StepAssembly {
    assembly: Assembly,
    definitions: BTreeMap<u64, DefinitionId>,
    parts: BTreeMap<u64, DefinitionId>,
    occurrences: BTreeMap<u64, InstanceId>,
    roots: BTreeMap<u64, InstanceId>,
    layout: StepAssemblyLayout,
}

/// Presentation colours and hidden flags keyed by STEP item ids, retained so
/// face metadata can still be applied after geometry is loaded separately from
/// the structure-only mapping file.
pub(crate) struct OccurrenceFaceMetadata {
    pub(crate) colours: BTreeMap<(u32, u32), [f64; 3]>,
    pub(crate) hidden: BTreeSet<(u32, u32)>,
}

pub(crate) struct OccurrenceEdgeMetadata {
    pub(crate) colours: BTreeMap<(u32, u32), [f64; 3]>,
    pub(crate) hidden: BTreeSet<(u32, u32)>,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct FaceStyleTables {
    plain_colours: BTreeMap<u64, [f64; 3]>,
    plain_curve_colours: BTreeMap<u64, [f64; 3]>,
    hidden_items: BTreeSet<u64>,
    contextual_colours: BTreeMap<u64, BTreeMap<u64, [f64; 3]>>,
    contextual_curve_colours: BTreeMap<u64, BTreeMap<u64, [f64; 3]>>,
    contextual_hidden_faces: BTreeMap<u64, BTreeSet<u64>>,
    contextual_hidden_items: BTreeMap<u64, BTreeSet<u64>>,
}

impl FaceStyleTables {
    pub(crate) fn from_file(file: &MappedFile) -> Self {
        let model = file.metadata();
        let plain_colours = model
            .plain_item_colours
            .keys()
            .filter_map(|&item| {
                file.plain_colour_of(item)
                    .map(|colour| (item, [colour.red, colour.green, colour.blue]))
            })
            .collect();
        let plain_curve_colours = model
            .plain_curve_colours
            .keys()
            .filter_map(|&item| {
                file.plain_curve_colour_of(item)
                    .map(|colour| (item, [colour.red, colour.green, colour.blue]))
            })
            .collect();
        let resolve_map = |input: &BTreeMap<u64, BTreeMap<u64, u64>>| {
            input
                .iter()
                .filter_map(|(&occurrence, items)| {
                    let resolved: BTreeMap<u64, [f64; 3]> = items
                        .iter()
                        .filter_map(|(&item, &colour)| {
                            let rgb = file
                                .style_colour(colour)
                                .and_then(|style| style.rgb)
                                .or_else(|| {
                                    model
                                        .colours
                                        .get(&colour)
                                        .map(|colour| [colour.red, colour.green, colour.blue])
                                })?;
                            Some((item, rgb))
                        })
                        .collect();
                    (!resolved.is_empty()).then_some((occurrence, resolved))
                })
                .collect()
        };
        let contextual_colours = resolve_map(&model.contextual_face_colours);
        let contextual_curve_colours = resolve_map(&model.contextual_curve_colours);
        Self {
            plain_colours,
            plain_curve_colours,
            hidden_items: model.hidden_items.clone(),
            contextual_colours,
            contextual_curve_colours,
            contextual_hidden_faces: model.contextual_hidden_faces.clone(),
            contextual_hidden_items: model.contextual_hidden_items.clone(),
        }
    }

    pub(crate) fn occurrence_face_maps<'a>(
        &self,
        step_occurrence: u64,
        sources: impl IntoIterator<Item = &'a BodySource>,
    ) -> OccurrenceFaceMetadata {
        let contextual_colours = self.contextual_colours.get(&step_occurrence);
        let contextual_hidden_faces = self.contextual_hidden_faces.get(&step_occurrence);
        let contextual_hidden_items = self.contextual_hidden_items.get(&step_occurrence);
        let mut face_colours = BTreeMap::new();
        let mut hidden_faces = BTreeSet::new();
        if contextual_colours.is_none()
            && contextual_hidden_faces.is_none()
            && contextual_hidden_items.is_none()
        {
            return OccurrenceFaceMetadata {
                colours: face_colours,
                hidden: hidden_faces,
            };
        }
        for (body_index, source) in sources.into_iter().enumerate() {
            let Ok(body_index) = u32::try_from(body_index) else {
                continue;
            };
            for (face_index, face) in source.faces.iter().enumerate() {
                let Some(face) = *face else {
                    continue;
                };
                let Ok(face_index) = u32::try_from(face_index) else {
                    continue;
                };
                if let Some(colour) = contextual_colours.and_then(|faces| faces.get(&face)) {
                    face_colours.insert((body_index, face_index), *colour);
                }
                if contextual_hidden_faces.is_some_and(|hidden| hidden.contains(&face))
                    || contextual_hidden_items.is_some_and(|hidden| hidden.contains(&face))
                {
                    hidden_faces.insert((body_index, face_index));
                }
            }
        }
        OccurrenceFaceMetadata {
            colours: face_colours,
            hidden: hidden_faces,
        }
    }

    pub(crate) fn occurrence_edge_maps<'a>(
        &self,
        step_occurrence: u64,
        sources: impl IntoIterator<Item = &'a BodySource>,
    ) -> OccurrenceEdgeMetadata {
        let contextual_colours = self.contextual_curve_colours.get(&step_occurrence);
        let contextual_hidden_items = self.contextual_hidden_items.get(&step_occurrence);
        let mut edge_colours = BTreeMap::new();
        let mut hidden = BTreeSet::new();
        if contextual_colours.is_none() && contextual_hidden_items.is_none() {
            return OccurrenceEdgeMetadata {
                colours: edge_colours,
                hidden,
            };
        }
        for (body_index, source) in sources.into_iter().enumerate() {
            let Ok(body_index) = u32::try_from(body_index) else {
                continue;
            };
            for (edge_index, edge) in source.edges.iter().enumerate() {
                let Some(edge) = *edge else {
                    continue;
                };
                let Ok(edge_index) = u32::try_from(edge_index) else {
                    continue;
                };
                if let Some(colour) = contextual_colours
                    .and_then(|items| items.get(&edge).or_else(|| items.get(&source.item)))
                {
                    edge_colours.insert((body_index, edge_index), *colour);
                }
                if contextual_hidden_items.is_some_and(|hidden_set| hidden_set.contains(&edge)) {
                    hidden.insert((body_index, edge_index));
                }
            }
        }
        OccurrenceEdgeMetadata {
            colours: edge_colours,
            hidden,
        }
    }
}

/// Product-structure layout facts the streaming geometry loader needs after
/// the structure-only mapping file has been dropped.
#[derive(Debug, Clone, Default)]
pub(crate) struct StepAssemblyLayout {
    pub(crate) shape_reps: BTreeMap<u64, u64>,
    pub(crate) rep_items: BTreeMap<u64, Vec<u64>>,
    pub(crate) rep_links: Vec<(u64, u64)>,
    pub(crate) mapped_reps: BTreeMap<u64, Option<u64>>,
    pub(crate) units: FileUnits,
    pub(crate) uncertainty_mm: Option<f64>,
    pub(crate) occurrence_definitions: BTreeMap<u64, u64>,
    pub(crate) face_styles: FaceStyleTables,
}

impl StepAssemblyLayout {
    /// Representation ids reachable from `root` through plain representation
    /// links and mapped-item targets, in deterministic id order.
    pub(crate) fn connected_representations(&self, root: u64) -> Vec<u64> {
        let mut reps = BTreeSet::new();
        let mut queue = VecDeque::from([root]);
        while let Some(rep) = queue.pop_front() {
            if !reps.insert(rep) {
                continue;
            }
            if let Some(items) = self.rep_items.get(&rep) {
                for item in items {
                    if let Some(&Some(mapped)) = self.mapped_reps.get(item)
                        && !reps.contains(&mapped)
                    {
                        queue.push_back(mapped);
                    }
                }
            }
            for &(a, b) in &self.rep_links {
                let next = if a == rep {
                    Some(b)
                } else if b == rep {
                    Some(a)
                } else {
                    None
                };
                if let Some(next) = next
                    && !reps.contains(&next)
                {
                    queue.push_back(next);
                }
            }
        }
        reps.into_iter().collect()
    }
}

impl StepAssembly {
    /// The converted assembly.
    pub fn assembly(&self) -> &Assembly {
        &self.assembly
    }

    /// Consumes the wrapper and returns the assembly.
    pub fn into_assembly(self) -> Assembly {
        self.assembly
    }

    /// Kernel definition id for a STEP `PRODUCT_DEFINITION` entity.
    pub fn definition_id(&self, step_definition: u64) -> Option<DefinitionId> {
        self.definitions.get(&step_definition).copied()
    }

    /// Kernel part definition carrying a STEP definition's local geometry,
    /// when the definition has own geometry. For a plain part this equals
    /// [`Self::definition_id`]; for a sub-assembly with own bodies it is the
    /// synthetic origin-part definition created for those bodies.
    pub fn part_id(&self, step_definition: u64) -> Option<DefinitionId> {
        self.parts.get(&step_definition).copied()
    }

    /// Kernel occurrence id for a STEP `NEXT_ASSEMBLY_USAGE_OCCURRENCE`.
    pub fn occurrence_id(&self, step_occurrence: u64) -> Option<InstanceId> {
        self.occurrences.get(&step_occurrence).copied()
    }

    /// Kernel root occurrence placed for a top-level STEP definition.
    pub fn root_instance(&self, step_definition: u64) -> Option<InstanceId> {
        self.roots.get(&step_definition).copied()
    }

    /// STEP shape representation id attached to a product definition, when
    /// the definition carries one.
    pub fn shape_representation(&self, step_definition: u64) -> Option<u64> {
        self.layout.shape_reps.get(&step_definition).copied()
    }

    /// Loads local geometry for every geometry-bearing part definition that
    /// can be built from `file`. Returns the number of definitions loaded.
    pub fn load_geometry(&mut self, file: &MappedFile, t: &Tolerances) -> Result<usize, BrepError> {
        let mut loaded = 0;
        let step_definitions: Vec<u64> = self.parts.keys().copied().collect();
        for step_definition in step_definitions {
            loaded += self.load_definition_geometry(file, step_definition, t)?;
        }
        Ok(loaded)
    }

    /// Loads local geometry for one STEP definition. Returns the number of
    /// bodies attached (zero when the definition has no own geometry).
    pub fn load_definition_geometry(
        &mut self,
        file: &MappedFile,
        step_definition: u64,
        t: &Tolerances,
    ) -> Result<usize, BrepError> {
        let Some(&part_id) = self.parts.get(&step_definition) else {
            return Ok(0);
        };
        let mapped = file.definition_bodies_with_sources(step_definition, t)?;
        let (bodies, sources) = split_mapped_bodies(mapped);
        let count = bodies.len();
        let bounds = file
            .definition_own_bounds(step_definition)
            .map(|(min, max)| Bounds::new(min, max))
            .filter(Bounds::is_valid);
        attach_geometry(&mut self.assembly, part_id, Some(bodies), bounds)?;
        self.update_loaded_face_metadata(step_definition, &sources)?;
        Ok(count)
    }

    pub(crate) fn layout(&self) -> &StepAssemblyLayout {
        &self.layout
    }

    pub(crate) fn part_definitions(&self) -> Vec<u64> {
        self.parts.keys().copied().collect()
    }

    fn update_loaded_face_metadata(
        &mut self,
        step_definition: u64,
        sources: &[BodySource],
    ) -> Result<(), BrepError> {
        if let Some(&part_id) = self.parts.get(&step_definition) {
            let current = self
                .assembly
                .definition(part_id)
                .map_err(assembly_rejected)?
                .metadata()
                .clone();
            let updated =
                apply_definition_face_metadata(&self.layout.face_styles, current, sources);
            self.assembly
                .set_definition_metadata(part_id, updated)
                .map_err(assembly_rejected)?;
        }
        let occurrence_ids: Vec<u64> = self
            .layout
            .occurrence_definitions
            .iter()
            .filter(|(_, child)| **child == step_definition)
            .map(|(&occurrence, _)| occurrence)
            .collect();
        for step_occurrence in occurrence_ids {
            let Some(&instance) = self.occurrences.get(&step_occurrence) else {
                continue;
            };
            let existing = self
                .assembly
                .instance(instance)
                .map_err(assembly_rejected)?
                .metadata()
                .cloned();
            let mut metadata = existing.clone().unwrap_or_default();
            metadata = apply_occurrence_face_metadata(
                &self.layout.face_styles,
                step_occurrence,
                metadata,
                sources,
            );
            if existing.is_some()
                || !metadata.face_colours.is_empty()
                || !metadata.hidden_faces.is_empty()
                || !metadata.edge_colours.is_empty()
                || !metadata.hidden_edges.is_empty()
            {
                self.assembly
                    .set_instance_metadata(instance, Some(metadata))
                    .map_err(assembly_rejected)?;
            }
        }
        Ok(())
    }

    pub(crate) fn attach_stream_bodies(
        &mut self,
        step_definition: u64,
        mapped: Vec<MappedBody>,
    ) -> Result<usize, BrepError> {
        let Some(&part_id) = self.parts.get(&step_definition) else {
            return Ok(0);
        };
        let (bodies, sources) = split_mapped_bodies(mapped);
        let count = bodies.len();
        if count == 0 {
            return Ok(0);
        }
        self.assembly
            .set_part_bodies(part_id, bodies)
            .map_err(assembly_rejected)?;
        self.update_loaded_face_metadata(step_definition, &sources)?;
        match self.assembly.set_part_bounds_from_bodies(part_id) {
            Ok(_) | Err(AssemblyError::BoundsUnavailable(_)) => Ok(count),
            Err(error) => Err(assembly_rejected(error)),
        }
    }
}

fn split_mapped_bodies(mapped: Vec<MappedBody>) -> (Vec<Body>, Vec<BodySource>) {
    let mut bodies = Vec::with_capacity(mapped.len());
    let mut sources = Vec::with_capacity(mapped.len());
    for body in mapped {
        bodies.push(body.body);
        sources.push(body.source);
    }
    (bodies, sources)
}

fn apply_definition_face_metadata(
    table: &FaceStyleTables,
    mut metadata: Metadata,
    sources: &[BodySource],
) -> Metadata {
    for (body_index, source) in sources.iter().enumerate() {
        let Ok(body_index) = u32::try_from(body_index) else {
            continue;
        };
        for (face_index, face) in source.faces.iter().enumerate() {
            let Some(face) = *face else {
                continue;
            };
            let Ok(face_index) = u32::try_from(face_index) else {
                continue;
            };
            if let Some(colour) = table.plain_colours.get(&face) {
                metadata
                    .face_colours
                    .insert((body_index, face_index), *colour);
            }
            if table.hidden_items.contains(&face) {
                metadata.hidden_faces.insert((body_index, face_index));
            }
        }
        let body_edge_colour = table.plain_curve_colours.get(&source.item);
        for (edge_index, edge) in source.edges.iter().enumerate() {
            let Some(edge) = *edge else {
                continue;
            };
            let Ok(edge_index) = u32::try_from(edge_index) else {
                continue;
            };
            if let Some(colour) = table.plain_curve_colours.get(&edge).or(body_edge_colour) {
                metadata
                    .edge_colours
                    .insert((body_index, edge_index), *colour);
            }
            if table.hidden_items.contains(&edge) {
                metadata.hidden_edges.insert((body_index, edge_index));
            }
        }
    }
    metadata
}

fn apply_occurrence_face_metadata(
    table: &FaceStyleTables,
    step_occurrence: u64,
    mut metadata: Metadata,
    sources: &[BodySource],
) -> Metadata {
    let maps = table.occurrence_face_maps(step_occurrence, sources.iter());
    metadata.face_colours.extend(maps.colours);
    metadata.hidden_faces.extend(maps.hidden);
    let edges = table.occurrence_edge_maps(step_occurrence, sources.iter());
    metadata.edge_colours.extend(edges.colours);
    metadata.hidden_edges.extend(edges.hidden);
    metadata
}

/// Converts a STEP file's products and occurrences into an
/// [`ocad_assembly::Assembly`].
///
/// A product definition with child occurrences becomes a sub-assembly
/// definition. A product with both child occurrences and own geometry gets a
/// synthetic part definition for its own bodies placed at the identity
/// transform under that sub-assembly. Top-level products (not used as a
/// child occurrence) are placed as root occurrences at identity.
pub fn build_step_assembly(
    file: &MappedFile,
    t: &Tolerances,
    options: &AssemblyBuildOptions,
) -> Result<StepAssembly, BrepError> {
    build_step_assembly_filtered(file, t, options, None, true)
}

/// Converts the product structure of a filtered mapping file. `body_items`
/// carries the STEP ids of body-producing items when the filtered file kept
/// no geometry records; `record_bounds` controls the record-based local
/// bounds pass. Both are internal to the streaming structure reader.
pub(crate) fn build_step_assembly_filtered(
    file: &MappedFile,
    t: &Tolerances,
    options: &AssemblyBuildOptions,
    body_items: Option<&BTreeSet<u64>>,
    record_bounds: bool,
) -> Result<StepAssembly, BrepError> {
    let mut definition_set: BTreeSet<u64> = file.assembly.product_definitions.clone();
    let mut occurrences_by_parent: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    for product in &file.assembly.products {
        definition_set.insert(product.definition);
    }
    for occurrence in &file.assembly.occurrences {
        definition_set.insert(occurrence.parent_definition);
        definition_set.insert(occurrence.child_definition);
        occurrences_by_parent
            .entry(occurrence.parent_definition)
            .or_default()
            .push(occurrence.id);
    }

    let face_styles = FaceStyleTables::from_file(file);
    let mut loaded_bodies: BTreeMap<u64, Vec<Body>> = BTreeMap::new();
    let mut definition_sources: BTreeMap<u64, Vec<BodySource>> = BTreeMap::new();
    if options.load_geometry {
        for &definition in &definition_set {
            let mapped = file.definition_bodies_with_sources(definition, t)?;
            let (bodies, sources) = split_mapped_bodies(mapped);
            definition_sources.insert(definition, sources);
            loaded_bodies.insert(definition, bodies);
        }
    }

    let assembly_name = file
        .assembly_root()
        .and_then(|root| file.product_of_definition(root))
        .map(|product| product.name.clone())
        .filter(|name| !name.is_empty())
        .unwrap_or_else(|| "step".to_string());
    let mut assembly = Assembly::new(assembly_name);
    let mut definitions = BTreeMap::new();
    let mut parts = BTreeMap::new();

    for &definition in &definition_set {
        let mut metadata = definition_metadata(file, definition);
        if let Some(sources) = definition_sources.get(&definition) {
            metadata = apply_definition_face_metadata(&face_styles, metadata, sources);
        }
        let has_children = occurrences_by_parent
            .get(&definition)
            .is_some_and(|children| !children.is_empty());
        let bodies = loaded_bodies.remove(&definition);
        let has_own_geometry = match &bodies {
            Some(bodies) => !bodies.is_empty(),
            None => definition_has_body_items(file, definition, body_items),
        };
        let bounds = (record_bounds && has_own_geometry)
            .then(|| file.definition_own_bounds(definition))
            .flatten()
            .map(|(min, max)| Bounds::new(min, max))
            .filter(Bounds::is_valid);
        if has_children {
            let subassembly = assembly
                .add_subassembly(metadata.clone())
                .map_err(assembly_rejected)?;
            definitions.insert(definition, subassembly);
            if has_own_geometry {
                let own_part = assembly.add_part(metadata).map_err(assembly_rejected)?;
                parts.insert(definition, own_part);
                attach_geometry(&mut assembly, own_part, bodies, bounds)?;
                assembly
                    .place(
                        Parent::Definition(subassembly),
                        own_part,
                        Similarity3::identity(),
                    )
                    .map_err(assembly_rejected)?;
            }
        } else {
            let part = assembly.add_part(metadata).map_err(assembly_rejected)?;
            definitions.insert(definition, part);
            if has_own_geometry {
                parts.insert(definition, part);
                attach_geometry(&mut assembly, part, bodies, bounds)?;
            }
        }
    }

    let mut occurrences = BTreeMap::new();
    for occurrence in &file.assembly.occurrences {
        if let Some(&reason) = file.assembly.rejected_occurrences.get(&occurrence.id) {
            return Err(BrepError::Rejected {
                entity: "assembly placement",
                reason: reason.to_string(),
            });
        }
        let parent = *definitions
            .get(&occurrence.parent_definition)
            .ok_or_else(|| occurrence_rejected(occurrence.id, "unknown parent definition"))?;
        let child = *definitions
            .get(&occurrence.child_definition)
            .ok_or_else(|| occurrence_rejected(occurrence.id, "unknown child definition"))?;
        let similarity = match &occurrence.placement {
            None => Similarity3::identity(),
            Some(_) => file.occurrence_transform(occurrence).ok_or_else(|| {
                occurrence_rejected(occurrence.id, "placement transform is unresolved")
            })?,
        };
        let metadata = occurrence_metadata(
            file,
            occurrence,
            definition_sources
                .get(&occurrence.child_definition)
                .map(Vec::as_slice),
            &face_styles,
        );
        let instance = match metadata {
            Some(metadata) => assembly.place_with_metadata(
                Parent::Definition(parent),
                child,
                similarity,
                metadata,
            ),
            None => assembly.place(Parent::Definition(parent), child, similarity),
        }
        .map_err(assembly_rejected)?;
        if !occurrence_visible(file, occurrence) {
            assembly
                .set_instance_visible(instance, false)
                .map_err(assembly_rejected)?;
        }
        occurrences.insert(occurrence.id, instance);
    }

    let child_definitions: BTreeSet<u64> = file
        .assembly
        .occurrences
        .iter()
        .map(|occurrence| occurrence.child_definition)
        .collect();
    let mut root_definitions: BTreeSet<u64> = file
        .assembly
        .occurrences
        .iter()
        .map(|occurrence| occurrence.parent_definition)
        .chain(
            file.assembly
                .products
                .iter()
                .map(|product| product.definition),
        )
        .collect();
    root_definitions.retain(|definition| !child_definitions.contains(definition));
    let mut roots = BTreeMap::new();
    for definition in root_definitions {
        let Some(&structural) = definitions.get(&definition) else {
            continue;
        };
        let instance = assembly
            .place(Parent::Root, structural, Similarity3::identity())
            .map_err(assembly_rejected)?;
        if !definition_visible(file, definition) {
            assembly
                .set_instance_visible(instance, false)
                .map_err(assembly_rejected)?;
        }
        roots.insert(definition, instance);
    }

    let shape_reps: BTreeMap<u64, u64> = file
        .assembly
        .products
        .iter()
        .filter_map(|product| product.shape_rep.map(|rep| (product.definition, rep)))
        .collect();
    let mapped_reps: BTreeMap<u64, Option<u64>> = file
        .mappings
        .mapped_items
        .iter()
        .map(|mapped| (mapped.entity_id, mapped.mapped_representation))
        .collect();
    let occurrence_definitions: BTreeMap<u64, u64> = file
        .assembly
        .occurrences
        .iter()
        .map(|occurrence| (occurrence.id, occurrence.child_definition))
        .collect();
    let layout = StepAssemblyLayout {
        shape_reps,
        rep_items: file.assembly.rep_items.clone(),
        rep_links: file.assembly.rep_links.clone(),
        mapped_reps,
        units: file.units,
        uncertainty_mm: file.uncertainty_mm,
        occurrence_definitions,
        face_styles,
    };
    Ok(StepAssembly {
        assembly,
        definitions,
        parts,
        occurrences,
        roots,
        layout,
    })
}

fn attach_geometry(
    assembly: &mut Assembly,
    part_id: DefinitionId,
    bodies: Option<Vec<Body>>,
    bounds: Option<Bounds>,
) -> Result<(), BrepError> {
    if let Some(bodies) = bodies.filter(|bodies| !bodies.is_empty()) {
        assembly
            .set_part_bodies(part_id, bodies)
            .map_err(assembly_rejected)?;
    }
    if let Some(bounds) = bounds {
        assembly
            .set_part_bounds(part_id, bounds)
            .map_err(assembly_rejected)?;
    }
    Ok(())
}

fn assembly_rejected(error: AssemblyError) -> BrepError {
    BrepError::Rejected {
        entity: "assembly structure",
        reason: error.to_string(),
    }
}

fn occurrence_rejected(id: u64, reason: &str) -> BrepError {
    BrepError::Rejected {
        entity: "assembly placement",
        reason: format!("occurrence {id}: {reason}"),
    }
}

fn definition_metadata(file: &MappedFile, definition: u64) -> Metadata {
    let product = file.product_of_definition(definition);
    let name = product
        .map(|product| product.name.clone())
        .filter(|name| !name.is_empty())
        .unwrap_or_else(|| format!("definition_{definition}"));
    let mut metadata = Metadata::named(name);
    if let Some(product) = product {
        if !product.identifier.is_empty() {
            metadata = metadata.with_number(product.identifier.clone());
        }
        if !product.description.is_empty() {
            metadata = metadata.with_description(product.description.clone());
        }
    }
    if let Some(colour) = definition_colour(file, definition) {
        metadata = metadata.with_colour(colour);
    }
    metadata
}

pub(crate) fn source_face_metadata(
    file: &MappedFile,
    source: &BodySource,
) -> (BTreeMap<u32, [f64; 3]>, BTreeSet<u32>) {
    let mut face_colours = BTreeMap::new();
    let mut hidden_faces = BTreeSet::new();
    for (face_index, face) in source.faces.iter().enumerate() {
        let Some(face) = *face else {
            continue;
        };
        let Ok(face_index) = u32::try_from(face_index) else {
            continue;
        };
        if let Some(colour) = file.plain_colour_of(face) {
            face_colours.insert(face_index, [colour.red, colour.green, colour.blue]);
        }
        if !file.item_visible(face) {
            hidden_faces.insert(face_index);
        }
    }
    (face_colours, hidden_faces)
}

pub(crate) fn source_edge_metadata(
    file: &MappedFile,
    source: &BodySource,
) -> (BTreeMap<u32, [f64; 3]>, BTreeSet<u32>) {
    let mut edge_colours = BTreeMap::new();
    let mut hidden_edges = BTreeSet::new();
    let body_colour = file.plain_curve_colour_of(source.item);
    for (edge_index, edge) in source.edges.iter().enumerate() {
        let Some(edge) = *edge else {
            continue;
        };
        let Ok(edge_index) = u32::try_from(edge_index) else {
            continue;
        };
        if let Some(colour) = file.plain_curve_colour_of(edge).or(body_colour) {
            edge_colours.insert(edge_index, [colour.red, colour.green, colour.blue]);
        }
        if !file.item_visible(edge) {
            hidden_edges.insert(edge_index);
        }
    }
    (edge_colours, hidden_edges)
}

pub(crate) fn definition_visible(file: &MappedFile, definition: u64) -> bool {
    let mut targets = Vec::new();
    if let Some(product) = file.product_of_definition(definition) {
        targets.push(product.definition);
        targets.push(product.id);
        if let Some(rep) = product.shape_rep {
            targets.push(rep);
        }
    }
    if let Some(items) = file.definition_shape_items(definition) {
        targets.extend_from_slice(items);
    }
    targets.into_iter().all(|id| file.item_visible(id))
}

pub(crate) fn occurrence_visible(
    file: &MappedFile,
    occurrence: &crate::assembly::OccurrenceRecord,
) -> bool {
    if !file.item_visible(occurrence.id) {
        return false;
    }
    if let Some(placement) = &occurrence.placement
        && !file.item_visible(placement.child_rep)
    {
        return false;
    }
    definition_visible(file, occurrence.child_definition)
}

fn occurrence_metadata(
    file: &MappedFile,
    occurrence: &crate::assembly::OccurrenceRecord,
    sources: Option<&[BodySource]>,
    face_styles: &FaceStyleTables,
) -> Option<Metadata> {
    let colour = file
        .colour_of(occurrence.id)
        .map(|colour| [colour.red, colour.green, colour.blue]);
    let has_base = !occurrence.name.is_empty() || colour.is_some();
    let mut metadata = Metadata::named(occurrence.name.clone());
    if let Some(colour) = colour {
        metadata = metadata.with_colour(colour);
    }
    if let Some(sources) = sources {
        metadata = apply_occurrence_face_metadata(face_styles, occurrence.id, metadata, sources);
    }
    if !has_base
        && metadata.face_colours.is_empty()
        && metadata.hidden_faces.is_empty()
        && metadata.edge_colours.is_empty()
        && metadata.hidden_edges.is_empty()
    {
        return None;
    }
    Some(metadata)
}

pub(crate) fn definition_colour(file: &MappedFile, definition: u64) -> Option<[f64; 3]> {
    let mut candidates = Vec::new();
    if let Some(product) = file.product_of_definition(definition) {
        candidates.push(product.definition);
        candidates.push(product.id);
        if let Some(rep) = product.shape_rep {
            candidates.push(rep);
        }
    }
    candidates.extend(file.connected_definition_items(definition));
    for id in candidates {
        if let Some(colour) = file.plain_colour_of(id) {
            return Some([colour.red, colour.green, colour.blue]);
        }
    }
    None
}

/// Whether a definition's shape representation carries an item that builds a
/// body, without building any geometry. Mirrors the item families accepted
/// by [`MappedFile::definition_bodies`].
fn definition_has_body_items(
    file: &MappedFile,
    definition: u64,
    body_items: Option<&BTreeSet<u64>>,
) -> bool {
    if file
        .product_of_definition(definition)
        .and_then(|product| product.shape_rep)
        .is_none()
    {
        return false;
    }
    let mut stack = Vec::new();
    file.connected_definition_items(definition)
        .into_iter()
        .any(|item| item_builds_body(file, item, body_items, &mut stack))
}

fn item_builds_body(
    file: &MappedFile,
    item: u64,
    body_items: Option<&BTreeSet<u64>>,
    stack: &mut Vec<u64>,
) -> bool {
    if let Some(mapped) = file
        .mappings
        .mapped_items
        .iter()
        .find(|mapped| mapped.entity_id == item)
    {
        let Some(rep) = mapped.mapped_representation else {
            return false;
        };
        if stack.contains(&rep) {
            return false;
        }
        stack.push(rep);
        let result = file
            .connected_representation_items(rep)
            .into_iter()
            .any(|inner| item_builds_body(file, inner, body_items, stack));
        stack.pop();
        return result;
    }
    if let Some(body_items) = body_items {
        return body_items.contains(&item);
    }
    file.solids.iter().any(|record| record.id == item)
        || file.solid_replicas.iter().any(|record| record.id == item)
        || file
            .extruded_area_solids
            .iter()
            .any(|record| record.id == item)
        || file
            .extruded_face_solids
            .iter()
            .any(|record| record.id == item)
        || file
            .revolved_area_solids
            .iter()
            .any(|record| record.id == item)
        || file
            .revolved_face_solids
            .iter()
            .any(|record| record.id == item)
        || file
            .surface_curve_swept_area_solids
            .iter()
            .any(|record| record.id == item)
        || file
            .surface_curve_swept_face_solids
            .iter()
            .any(|record| record.id == item)
        || file
            .swept_disk_solids
            .iter()
            .any(|record| record.id == item)
        || file.shell_models.iter().any(|model| model.id == item)
        || file
            .face_based_surface_models
            .iter()
            .any(|model| model.id == item)
        || file.geometric_sets.iter().any(|set| set.id == item)
        || file
            .geometric_set_replicas
            .iter()
            .any(|replica| replica.id == item)
        || file.tessellated_shapes.iter().any(|shape| shape.id == item)
        || file.tessellated_faces.iter().any(|face| face.id == item)
        || file
            .edge_based_wireframe_models
            .iter()
            .any(|model| model.id == item)
        || file
            .shell_based_wireframe_models
            .iter()
            .any(|model| model.id == item)
        || file
            .csg_primitives
            .iter()
            .any(|primitive| primitive.id == item)
        || file.boolean_results.iter().any(|result| result.id == item)
}

/// Whether a simple STEP keyword names a shape item that builds a body
/// (the streaming counterpart of the record-family check above).
pub(crate) fn keyword_builds_body(keyword: &str) -> bool {
    matches!(
        keyword,
        "manifold_solid_brep"
            | "faceted_brep"
            | "brep_with_voids"
            | "solid_replica"
            | "extruded_area_solid"
            | "extruded_face_solid"
            | "revolved_area_solid"
            | "revolved_face_solid"
            | "surface_curve_swept_area_solid"
            | "surface_curve_swept_face_solid"
            | "swept_disk_solid"
            | "shell_based_surface_model"
            | "face_based_surface_model"
            | "geometric_set"
            | "geometric_curve_set"
            | "geometric_set_replica"
            | "tessellated_solid"
            | "tessellated_shell"
            | "triangulated_face"
            | "complex_triangulated_face"
            | "cubic_bezier_triangulated_face"
            | "edge_based_wireframe_model"
            | "shell_based_wireframe_model"
            | "right_circular_cylinder"
            | "right_circular_cone"
            | "sphere"
            | "block"
            | "right_angular_wedge"
            | "rectangular_pyramid"
            | "tetrahedron"
            | "convex_hexahedron"
            | "torus"
            | "ellipsoid"
            | "eccentric_cone"
            | "boxed_half_space"
            | "half_space_solid"
            | "boolean_result"
    )
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;
    use nalgebra::{Point3, Vector3};

    const TWO_LEVEL: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#8=APPLICATION_CONTEXT('core data for automotive mechanical design processes');\n\
#9=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#8);\n\
#10=PRODUCT('top','top','',(#8));\n\
#11=PRODUCT_DEFINITION_FORMATION('','',#10);\n\
#12=PRODUCT_DEFINITION('design','',#11,#9);\n\
#13=PRODUCT_DEFINITION_SHAPE('','',#12);\n\
#14=SHAPE_DEFINITION_REPRESENTATION(#13,#30);\n\
#16=PRODUCT('BOLT-1','bolt','a bolt',(#8));\n\
#17=PRODUCT_DEFINITION_FORMATION('','',#16);\n\
#20=PRODUCT_DEFINITION('design','',#17,#9);\n\
#21=PRODUCT_DEFINITION_SHAPE('','',#20);\n\
#22=SHAPE_DEFINITION_REPRESENTATION(#21,#40);\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,1.);\n\
#4=LINE('',#1,#3);\n\
#5=TRIMMED_CURVE('',#4,(0.),(2.),.T.,.PARAMETER.);\n\
#70=GEOMETRIC_SET('',(#5));\n\
#50=CARTESIAN_POINT('',(0.,0.,0.));\n\
#60=CARTESIAN_POINT('',(10.,0.,0.));\n\
#51=DIRECTION('',(0.,0.,1.));\n\
#52=DIRECTION('',(1.,0.,0.));\n\
#25=AXIS2_PLACEMENT_3D('',#50,#51,#52);\n\
#80=AXIS2_PLACEMENT_3D('',#50,#51,#52);\n\
#87=AXIS2_PLACEMENT_3D('',#60,#51,#52);\n\
#30=SHAPE_REPRESENTATION('',(#80,#87),#9);\n\
#40=SHAPE_REPRESENTATION('',(#25,#70),#9);\n\
#90=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','bolt_1','',#12,#20,$);\n\
#91=PRODUCT_DEFINITION_SHAPE('Placement','',#90);\n\
#92=ITEM_DEFINED_TRANSFORMATION('','',#25,#87);\n\
#93=( REPRESENTATION_RELATIONSHIP('','',#40,#30) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#92) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#94=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#93,#91);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn structure_first_conversion_then_geometry_on_demand() {
        let file = parse_text(TWO_LEVEL);
        let tolerances = Tolerances::spike();
        let mut step =
            build_step_assembly(&file, &tolerances, &AssemblyBuildOptions::structure_only())
                .unwrap();
        assert_eq!(step.assembly().definition_count(), 2);
        let root_def = step.definition_id(12).unwrap();
        let bolt_def = step.definition_id(20).unwrap();
        assert!(
            step.assembly()
                .definition(root_def)
                .unwrap()
                .is_subassembly()
        );
        assert!(step.assembly().definition(bolt_def).unwrap().is_part());
        assert_eq!(step.part_id(12), None);
        assert_eq!(step.part_id(20), Some(bolt_def));

        let root_instance = step.root_instance(12).unwrap();
        let occurrence_instance = step.occurrence_id(90).unwrap();
        let placed = step.assembly().placed_parts().unwrap();
        assert_eq!(placed.len(), 1);
        assert_eq!(placed[0].path, vec![root_instance, occurrence_instance]);
        assert_eq!(placed[0].definition, bolt_def);
        assert!((placed[0].world.translation - Vector3::new(10.0, 0.0, 0.0)).norm() < 1e-12);

        assert!(step.assembly().part_bodies(bolt_def).unwrap().is_none());
        let bounds = step.assembly().part_bounds(bolt_def).unwrap().unwrap();
        assert!((bounds.min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9);
        assert!((bounds.max - Point3::new(2.0, 0.0, 0.0)).norm() < 1e-9);

        let metadata = step.assembly().definition(bolt_def).unwrap().metadata();
        assert_eq!(metadata.name, "bolt");
        assert_eq!(metadata.number.as_deref(), Some("BOLT-1"));
        assert_eq!(metadata.description, "a bolt");
        let occurrence_metadata = step
            .assembly()
            .instance(occurrence_instance)
            .unwrap()
            .metadata()
            .unwrap();
        assert_eq!(occurrence_metadata.name, "bolt_1");

        assert_eq!(
            step.load_definition_geometry(&file, 20, &tolerances)
                .unwrap(),
            1
        );
        assert_eq!(
            step.assembly()
                .part_bodies(bolt_def)
                .unwrap()
                .unwrap()
                .len(),
            1
        );
    }

    const TWO_OCCURRENCES: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#8=APPLICATION_CONTEXT('core data for automotive mechanical design processes');\n\
#9=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#8);\n\
#10=PRODUCT('top','top','',(#8));\n\
#11=PRODUCT_DEFINITION_FORMATION('','',#10);\n\
#12=PRODUCT_DEFINITION('design','',#11,#9);\n\
#13=PRODUCT_DEFINITION_SHAPE('','',#12);\n\
#14=SHAPE_DEFINITION_REPRESENTATION(#13,#30);\n\
#16=PRODUCT('BOLT-1','bolt','a bolt',(#8));\n\
#17=PRODUCT_DEFINITION_FORMATION('','',#16);\n\
#20=PRODUCT_DEFINITION('design','',#17,#9);\n\
#21=PRODUCT_DEFINITION_SHAPE('','',#20);\n\
#22=SHAPE_DEFINITION_REPRESENTATION(#21,#40);\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,1.);\n\
#4=LINE('',#1,#3);\n\
#5=TRIMMED_CURVE('',#4,(0.),(2.),.T.,.PARAMETER.);\n\
#70=GEOMETRIC_SET('',(#5));\n\
#50=CARTESIAN_POINT('',(0.,0.,0.));\n\
#60=CARTESIAN_POINT('',(10.,0.,0.));\n\
#51=DIRECTION('',(0.,0.,1.));\n\
#52=DIRECTION('',(1.,0.,0.));\n\
#25=AXIS2_PLACEMENT_3D('',#50,#51,#52);\n\
#80=AXIS2_PLACEMENT_3D('',#50,#51,#52);\n\
#87=AXIS2_PLACEMENT_3D('',#60,#51,#52);\n\
#30=SHAPE_REPRESENTATION('',(#80,#87),#9);\n\
#40=SHAPE_REPRESENTATION('',(#25,#70),#9);\n\
#90=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','bolt_1','',#12,#20,$);\n\
#91=PRODUCT_DEFINITION_SHAPE('Placement','',#90);\n\
#92=ITEM_DEFINED_TRANSFORMATION('','',#25,#87);\n\
#93=( REPRESENTATION_RELATIONSHIP('','',#40,#30) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#92) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#94=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#93,#91);\n\
#95=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','bolt_2','',#12,#20,$);\n\
#96=PRODUCT_DEFINITION_SHAPE('Placement','',#95);\n\
#97=ITEM_DEFINED_TRANSFORMATION('','',#25,#80);\n\
#98=( REPRESENTATION_RELATIONSHIP('','',#40,#30) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#97) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#99=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#98,#96);\n\
#200=PRESENTATION_STYLE_ASSIGNMENT(());\n\
#201=STYLED_ITEM('hide',(#200),#90);\n\
#202=INVISIBILITY((#201));\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn step_presentation_invisibility_maps_to_instance_visibility() {
        let tolerances = Tolerances::spike();
        let file = parse_text(TWO_OCCURRENCES);
        let step = build_step_assembly(&file, &tolerances, &AssemblyBuildOptions::structure_only())
            .unwrap();
        let first = step.occurrence_id(90).unwrap();
        let second = step.occurrence_id(95).unwrap();
        assert!(!step.assembly().instance(first).unwrap().visible());
        assert!(step.assembly().instance(second).unwrap().visible());
        let visible = step.assembly().visible_parts().unwrap();
        assert_eq!(visible.len(), 1);
        assert_eq!(visible[0].path.last(), Some(&second));
        let hidden = step
            .assembly()
            .placed_parts()
            .unwrap()
            .into_iter()
            .find(|part| part.path.last() == Some(&first))
            .unwrap();
        assert!(!hidden.visible);

        let hidden_layer = TWO_OCCURRENCES.replace(
            "#200=PRESENTATION_STYLE_ASSIGNMENT(());\n",
            "#210=PRESENTATION_LAYER_ASSIGNMENT('hidden','',(#40));\n\
#211=INVISIBILITY((#210));\n\
#200=PRESENTATION_STYLE_ASSIGNMENT(());\n",
        );
        let file = parse_text(&hidden_layer);
        let step = build_step_assembly(&file, &tolerances, &AssemblyBuildOptions::structure_only())
            .unwrap();
        assert!(
            !step
                .assembly()
                .instance(step.occurrence_id(90).unwrap())
                .unwrap()
                .visible()
        );
        assert!(
            !step
                .assembly()
                .instance(step.occurrence_id(95).unwrap())
                .unwrap()
                .visible()
        );
        assert!(step.assembly().visible_parts().unwrap().is_empty());

        let hidden_root = TWO_OCCURRENCES.replace(
            "#200=PRESENTATION_STYLE_ASSIGNMENT(());\n",
            "#212=PRESENTATION_STYLE_ASSIGNMENT(());\n\
#213=STYLED_ITEM('hide root',(#212),#12);\n\
#214=INVISIBILITY((#213));\n\
#200=PRESENTATION_STYLE_ASSIGNMENT(());\n",
        );
        let file = parse_text(&hidden_root);
        let step = build_step_assembly(&file, &tolerances, &AssemblyBuildOptions::structure_only())
            .unwrap();
        let root = step.root_instance(12).unwrap();
        assert!(!step.assembly().instance(root).unwrap().visible());
        assert!(step.assembly().visible_parts().unwrap().is_empty());
    }

    #[test]
    fn contextual_step_styles_map_to_occurrence_colour_and_visibility() {
        let styled = TWO_OCCURRENCES.replace(
            "#200=PRESENTATION_STYLE_ASSIGNMENT(());\n\
#201=STYLED_ITEM('hide',(#200),#90);\n\
#202=INVISIBILITY((#201));\n",
            "#220=COLOUR_RGB('ctx',0.25,0.5,0.75);\n\
#221=SURFACE_STYLE_USAGE(.BOTH.,#222);\n\
#222=SURFACE_SIDE_STYLE('',(#223));\n\
#223=SURFACE_STYLE_FILL_AREA(#224);\n\
#224=FILL_AREA_STYLE('',(#225));\n\
#225=FILL_AREA_STYLE_COLOUR('',#220);\n\
#226=PRESENTATION_STYLE_BY_CONTEXT((#221),#91);\n\
#227=STYLED_ITEM('context colour',(#226),#40);\n\
#190=COLOUR_RGB('override',0.9,0.1,0.2);\n\
#191=SURFACE_STYLE_USAGE(.BOTH.,#192);\n\
#192=SURFACE_SIDE_STYLE('',(#193));\n\
#193=SURFACE_STYLE_FILL_AREA(#194);\n\
#194=FILL_AREA_STYLE('',(#195));\n\
#195=FILL_AREA_STYLE_COLOUR('',#190);\n\
#196=PRESENTATION_STYLE_BY_CONTEXT((#191),#91);\n\
#197=STYLED_ITEM('base',(),#40);\n\
#198=CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM('override',(#196),#40,#197,(#91));\n\
#228=STYLED_ITEM('base hide',(),#40);\n\
#229=CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM('hidden occ',(),#40,#228,(#96));\n\
#232=INVISIBILITY((#229));\n",
        );
        let tolerances = Tolerances::spike();
        let file = parse_text(&styled);
        assert_eq!(
            file.metadata()
                .styled_items
                .iter()
                .find(|item| item.id == 227)
                .and_then(|item| item.context_occurrence),
            Some(90)
        );
        assert_eq!(
            file.metadata()
                .styled_items
                .iter()
                .find(|item| item.id == 198)
                .and_then(|item| item.context_occurrence),
            Some(90)
        );
        assert_eq!(
            file.metadata()
                .styled_items
                .iter()
                .find(|item| item.id == 229)
                .and_then(|item| item.context_occurrence),
            Some(95)
        );
        assert!(file.plain_colour_of(40).is_none());
        assert_eq!(
            file.colour_of(90)
                .map(|colour| [colour.red, colour.green, colour.blue]),
            Some([0.9, 0.1, 0.2])
        );
        assert!(file.item_visible(90));
        assert!(!file.item_visible(95));
        let step = build_step_assembly(&file, &tolerances, &AssemblyBuildOptions::structure_only())
            .unwrap();
        let first = step.occurrence_id(90).unwrap();
        let second = step.occurrence_id(95).unwrap();
        let bolt_definition = step.definition_id(20).unwrap();
        assert!(
            step.assembly()
                .definition(bolt_definition)
                .unwrap()
                .metadata()
                .colour
                .is_none()
        );
        let first_instance = step.assembly().instance(first).unwrap();
        assert!(first_instance.visible());
        assert_eq!(
            first_instance
                .metadata()
                .and_then(|metadata| metadata.colour),
            Some([0.9, 0.1, 0.2])
        );
        let second_instance = step.assembly().instance(second).unwrap();
        assert!(!second_instance.visible());
        assert!(
            second_instance
                .metadata()
                .and_then(|metadata| metadata.colour)
                .is_none()
        );

        let mut source: &[u8] = styled.as_bytes();
        let streamed =
            crate::assembly_stream::read_step_assembly_stream(&mut source, &tolerances).unwrap();
        let streamed_first = streamed
            .assembly()
            .instance(streamed.occurrence_id(90).unwrap())
            .unwrap();
        let streamed_second = streamed
            .assembly()
            .instance(streamed.occurrence_id(95).unwrap())
            .unwrap();
        assert!(streamed_first.visible());
        assert_eq!(
            streamed_first
                .metadata()
                .and_then(|metadata| metadata.colour),
            Some([0.9, 0.1, 0.2])
        );
        assert!(!streamed_second.visible());
        assert_eq!(streamed.assembly().visible_parts().unwrap().len(), 1);
    }

    #[test]
    fn eager_conversion_attaches_all_bodies_of_one_definition() {
        let text = TWO_LEVEL.replace(
            "#40=SHAPE_REPRESENTATION('',(#25,#70),#9);\n",
            "#40=SHAPE_REPRESENTATION('',(#25,#70,#71),#9);\n\
#71=GEOMETRIC_SET('',(#5));\n",
        );
        let file = parse_text(&text);
        let step = build_step_assembly(
            &file,
            &Tolerances::spike(),
            &AssemblyBuildOptions::with_geometry(),
        )
        .unwrap();
        let bolt_def = step.part_id(20).unwrap();
        let bodies = step.assembly().part_bodies(bolt_def).unwrap().unwrap();
        assert_eq!(bodies.len(), 2);
    }

    #[test]
    fn product_with_own_geometry_and_children_splits_into_subassembly_and_own_part() {
        let text = TWO_LEVEL.replace(
            "#30=SHAPE_REPRESENTATION('',(#80,#87),#9);\n",
            "#30=SHAPE_REPRESENTATION('',(#80,#87,#72),#9);\n\
#72=GEOMETRIC_SET('',(#5));\n",
        );
        let file = parse_text(&text);
        let mut step = build_step_assembly(
            &file,
            &Tolerances::spike(),
            &AssemblyBuildOptions::structure_only(),
        )
        .unwrap();
        let root_def = step.definition_id(12).unwrap();
        let own_part = step.part_id(12).unwrap();
        assert_ne!(root_def, own_part);
        assert!(
            step.assembly()
                .definition(root_def)
                .unwrap()
                .is_subassembly()
        );
        assert!(step.assembly().definition(own_part).unwrap().is_part());
        assert!(step.assembly().part_bodies(own_part).unwrap().is_none());
        let placed = step.assembly().placed_parts().unwrap();
        assert_eq!(placed.len(), 2);
        assert_eq!(placed[0].definition, own_part);
        assert!((placed[0].world.translation - Vector3::zeros()).norm() < 1e-12);
        assert_eq!(placed[1].definition, step.definition_id(20).unwrap());
        assert_eq!(step.load_geometry(&file, &Tolerances::spike()).unwrap(), 2);
        assert_eq!(
            step.assembly()
                .part_bodies(own_part)
                .unwrap()
                .unwrap()
                .len(),
            1
        );
    }

    #[test]
    fn flat_product_without_occurrences_becomes_a_root_part_instance() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,1.);\n\
#4=LINE('',#1,#3);\n\
#5=TRIMMED_CURVE('',#4,(0.),(2.),.T.,.PARAMETER.);\n\
#6=GEOMETRIC_SET('',(#5));\n\
#8=APPLICATION_CONTEXT('core data for automotive mechanical design processes');\n\
#9=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#8);\n\
#10=PRODUCT('SOLO','solo','',(#8));\n\
#11=PRODUCT_DEFINITION_FORMATION('','',#10);\n\
#12=PRODUCT_DEFINITION('design','',#11,#9);\n\
#13=PRODUCT_DEFINITION_SHAPE('','',#12);\n\
#14=SHAPE_DEFINITION_REPRESENTATION(#13,#30);\n\
#30=SHAPE_REPRESENTATION('',(#6),#9);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let step = build_step_assembly(
            &file,
            &Tolerances::spike(),
            &AssemblyBuildOptions::with_geometry(),
        )
        .unwrap();
        let def = step.definition_id(12).unwrap();
        assert!(step.assembly().definition(def).unwrap().is_part());
        let root = step.root_instance(12).unwrap();
        let placed = step.assembly().placed_parts().unwrap();
        assert_eq!(placed.len(), 1);
        assert_eq!(placed[0].path, vec![root]);
        assert_eq!(step.assembly().part_bodies(def).unwrap().unwrap().len(), 1);
    }

    #[test]
    fn contextual_face_styles_and_presentation_representation_contexts() {
        let text = TWO_OCCURRENCES.replace(
            "#200=PRESENTATION_STYLE_ASSIGNMENT(());\n\
#201=STYLED_ITEM('hide',(#200),#90);\n\
#202=INVISIBILITY((#201));\n",
            "#220=COLOUR_RGB('face',0.2,0.3,0.4);\n\
#221=SURFACE_STYLE_USAGE(.BOTH.,#222);\n\
#222=SURFACE_SIDE_STYLE('',(#223));\n\
#223=SURFACE_STYLE_FILL_AREA(#224);\n\
#224=FILL_AREA_STYLE('',(#225));\n\
#225=FILL_AREA_STYLE_COLOUR('',#220);\n\
#226=PRESENTATION_STYLE_ASSIGNMENT((#221));\n\
#227=CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM('face ctx',(#226),#300,#228,(#315));\n\
#228=STYLED_ITEM('face base',(),#300);\n\
#300=ADVANCED_FACE('face',(),#301,.T.);\n\
#301=PLANE('',#25);\n\
#315=PRESENTATION_REPRESENTATION('ctx',(#316),#8);\n\
#316=STYLED_ITEM('',(),#91);\n\
#317=INVISIBILITY((#227));\n\
#330=PRESENTATION_STYLE_ASSIGNMENT(());\n\
#331=STYLED_ITEM('hide occ',(#330),#95);\n\
#332=MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('hide set',(#331),#8);\n\
#333=INVISIBILITY((#332));\n",
        );
        let tolerances = Tolerances::spike();
        let file = parse_text(&text);
        let styled = file
            .metadata()
            .styled_items
            .iter()
            .find(|item| item.id == 227)
            .unwrap();
        assert_eq!(styled.item, 300);
        assert_eq!(styled.context_occurrence, Some(90));
        assert!(!styled.visible);
        assert!(file.metadata().contextual_hidden_faces[&90].contains(&300));
        assert_eq!(
            file.face_colour_of(300, Some(90)).map(|colour| [
                colour.red,
                colour.green,
                colour.blue
            ]),
            Some([0.2, 0.3, 0.4])
        );
        assert!(file.item_visible(90));
        assert!(!file.item_visible(95));

        let source = crate::source::BodySource {
            item: 300,
            faces: vec![Some(300)],
            ..crate::source::BodySource::default()
        };
        assert_eq!(file.face_visibility(&source, Some(90)), vec![false]);
        assert_eq!(file.face_visibility(&source, Some(95)), vec![true]);

        let step = build_step_assembly(&file, &tolerances, &AssemblyBuildOptions::structure_only())
            .unwrap();
        assert!(
            step.assembly()
                .instance(step.occurrence_id(90).unwrap())
                .unwrap()
                .visible()
        );
        assert!(
            !step
                .assembly()
                .instance(step.occurrence_id(95).unwrap())
                .unwrap()
                .visible()
        );

        let mut source = text.as_bytes();
        let streamed =
            crate::assembly_stream::read_step_assembly_stream(&mut source, &tolerances).unwrap();
        assert!(
            streamed
                .assembly()
                .instance(streamed.occurrence_id(90).unwrap())
                .unwrap()
                .visible()
        );
        assert!(
            !streamed
                .assembly()
                .instance(streamed.occurrence_id(95).unwrap())
                .unwrap()
                .visible()
        );
    }

    #[test]
    fn scaled_occurrence_placement_is_converted_to_similarity() {
        let text = TWO_LEVEL.replace(
            "#92=ITEM_DEFINED_TRANSFORMATION('','',#25,#87);",
            "#92=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#60,2.,*);",
        );
        let file = parse_text(&text);
        let step = build_step_assembly(
            &file,
            &Tolerances::spike(),
            &AssemblyBuildOptions::structure_only(),
        )
        .unwrap();
        let placed = step.assembly().placed_parts().unwrap();
        assert_eq!(placed.len(), 1);
        assert!((placed[0].world.scale - 2.0).abs() < 1e-12);
        let point = placed[0].world.apply_point(Point3::new(1.0, 0.0, 0.0));
        assert!((point - Point3::new(12.0, 0.0, 0.0)).norm() < 1e-9);
        let bounds = step.assembly().world_bounds().unwrap().expect("bounds");
        assert!((bounds.min - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-9);
        assert!((bounds.max - Point3::new(14.0, 0.0, 0.0)).norm() < 1e-9);
    }
    #[test]
    fn context_dependent_invisibility_is_scoped_to_the_resolved_occurrence() {
        let text = TWO_OCCURRENCES.replace(
            "#200=PRESENTATION_STYLE_ASSIGNMENT(());\n",
            "#210=CONTEXT_DEPENDENT_INVISIBILITY((#40),#91);\n\
#200=PRESENTATION_STYLE_ASSIGNMENT(());\n",
        );
        let file = parse_text(&text);
        assert_eq!(file.metadata().context_dependent_invisibilities.len(), 1);
        assert!(!file.metadata().hidden_items.contains(&40));
        assert!(file.item_visible(40));
        assert!(!file.item_visible_in_occurrence(40, Some(90)));
        assert!(file.item_visible_in_occurrence(40, Some(95)));
    }

    const FACE_ASSEMBLY: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(1.,0.,0.));\n\
#3=CARTESIAN_POINT('',(1.,1.,0.));\n\
#4=CARTESIAN_POINT('',(0.,1.,0.));\n\
#5=VERTEX_POINT('',#1);\n\
#6=VERTEX_POINT('',#2);\n\
#7=VERTEX_POINT('',#3);\n\
#8=VERTEX_POINT('',#4);\n\
#9=DIRECTION('',(0.,0.,1.));\n\
#10=DIRECTION('',(1.,0.,0.));\n\
#11=DIRECTION('',(0.,1.,0.));\n\
#12=DIRECTION('',(-1.,0.,0.));\n\
#13=DIRECTION('',(0.,-1.,0.));\n\
#14=VECTOR('',#10,1.);\n\
#15=VECTOR('',#11,1.);\n\
#16=VECTOR('',#12,1.);\n\
#17=VECTOR('',#13,1.);\n\
#18=LINE('',#1,#14);\n\
#19=LINE('',#2,#15);\n\
#20=LINE('',#3,#16);\n\
#21=LINE('',#4,#17);\n\
#22=EDGE_CURVE('',#5,#6,#18,.T.);\n\
#23=EDGE_CURVE('',#6,#7,#19,.T.);\n\
#24=EDGE_CURVE('',#7,#8,#20,.T.);\n\
#25=EDGE_CURVE('',#8,#5,#21,.T.);\n\
#26=ORIENTED_EDGE('',*,*,#22,.T.);\n\
#27=ORIENTED_EDGE('',*,*,#23,.T.);\n\
#28=ORIENTED_EDGE('',*,*,#24,.T.);\n\
#29=ORIENTED_EDGE('',*,*,#25,.T.);\n\
#30=EDGE_LOOP('',(#26,#27,#28,#29));\n\
#31=FACE_OUTER_BOUND('',#30,.T.);\n\
#32=AXIS2_PLACEMENT_3D('',#1,#9,#10);\n\
#33=PLANE('',#32);\n\
#34=ADVANCED_FACE('',(#31),#33,.T.);\n\
#35=OPEN_SHELL('',(#34));\n\
#38=SHELL_BASED_SURFACE_MODEL('',(#35));\n\
#100=APPLICATION_CONTEXT('core data for automotive mechanical design processes');\n\
#101=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#100);\n\
#102=PRODUCT('p1','Part','desc',(#100));\n\
#103=PRODUCT_DEFINITION_FORMATION('','',#102);\n\
#104=PRODUCT_DEFINITION('design','',#103,#101);\n\
#105=PRODUCT_DEFINITION_SHAPE('','',#104);\n\
#131=CARTESIAN_POINT('',(0.,0.,0.));\n\
#132=CARTESIAN_POINT('',(5.,0.,0.));\n\
#133=DIRECTION('',(0.,0.,1.));\n\
#134=DIRECTION('',(1.,0.,0.));\n\
#135=AXIS2_PLACEMENT_3D('',#131,#133,#134);\n\
#136=AXIS2_PLACEMENT_3D('',#132,#133,#134);\n\
#137=SHAPE_REPRESENTATION('part rep',(#38,#135),#101);\n\
#138=SHAPE_DEFINITION_REPRESENTATION(#105,#137);\n\
#110=PRODUCT('top','top','',(#100));\n\
#111=PRODUCT_DEFINITION_FORMATION('','',#110);\n\
#112=PRODUCT_DEFINITION('design','',#111,#101);\n\
#113=PRODUCT_DEFINITION_SHAPE('','',#112);\n\
#114=SHAPE_REPRESENTATION('top rep',(#136),#101);\n\
#115=SHAPE_DEFINITION_REPRESENTATION(#113,#114);\n\
#120=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','part_1','',#112,#104,$);\n\
#121=PRODUCT_DEFINITION_SHAPE('Placement','',#120);\n\
#122=ITEM_DEFINED_TRANSFORMATION('','',#135,#136);\n\
#123=( REPRESENTATION_RELATIONSHIP('','',#137,#114) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#122) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#124=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#123,#121);\n\
#150=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','part_2','',#112,#104,$);\n\
#151=PRODUCT_DEFINITION_SHAPE('Placement2','',#150);\n\
#152=ITEM_DEFINED_TRANSFORMATION('','',#135,#136);\n\
#153=( REPRESENTATION_RELATIONSHIP('','',#137,#114) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#152) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#154=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#153,#151);\n\
#200=COLOUR_RGB('base',0.1,0.2,0.3);\n\
#201=SURFACE_STYLE_USAGE(.BOTH.,#202);\n\
#202=SURFACE_SIDE_STYLE('',(#203));\n\
#203=SURFACE_STYLE_FILL_AREA(#204);\n\
#204=FILL_AREA_STYLE('',(#205));\n\
#205=FILL_AREA_STYLE_COLOUR('',#200);\n\
#206=PRESENTATION_STYLE_ASSIGNMENT((#201));\n\
#207=STYLED_ITEM('base face',(#206),#34);\n\
#220=COLOUR_RGB('ctx',0.7,0.8,0.9);\n\
#221=SURFACE_STYLE_USAGE(.BOTH.,#222);\n\
#222=SURFACE_SIDE_STYLE('',(#223));\n\
#223=SURFACE_STYLE_FILL_AREA(#224);\n\
#224=FILL_AREA_STYLE('',(#225));\n\
#225=FILL_AREA_STYLE_COLOUR('',#220);\n\
#226=PRESENTATION_STYLE_BY_CONTEXT((#221),#121);\n\
#227=STYLED_ITEM('ctx face',(#226),#34);\n\
#250=PRESENTATION_STYLE_BY_CONTEXT((),#151);\n\
#251=STYLED_ITEM('hide face',(#250),#34);\n\
#252=INVISIBILITY((#251));\n\
#260=COLOUR_RGB('edge base',0.06,0.16,0.26);\n\
#261=CURVE_STYLE('edge base',DRAUGHTING_PRE_DEFINED_CURVE_FONT('continuous'),POSITIVE_LENGTH_MEASURE(0.1),#260);\n\
#262=PRESENTATION_STYLE_ASSIGNMENT((#261));\n\
#263=STYLED_ITEM('edge base',(#262),#25);\n\
#270=COLOUR_RGB('edge ctx',0.36,0.46,0.56);\n\
#271=CURVE_STYLE('edge ctx',DRAUGHTING_PRE_DEFINED_CURVE_FONT('continuous'),POSITIVE_LENGTH_MEASURE(0.1),#270);\n\
#272=PRESENTATION_STYLE_BY_CONTEXT((#271),#121);\n\
#273=STYLED_ITEM('edge ctx',(#272),#25);\n\
#280=PRESENTATION_STYLE_BY_CONTEXT((),#151);\n\
#281=STYLED_ITEM('edge hide',(#280),#25);\n\
#282=INVISIBILITY((#281));\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn face_styles_land_in_definition_and_occurrence_metadata() {
        let tolerances = Tolerances::spike();
        let file = parse_text(FACE_ASSEMBLY);
        let source_bodies = file
            .definition_bodies_with_sources(104, &tolerances)
            .unwrap();
        let edge_index = source_bodies[0]
            .source
            .edges
            .iter()
            .position(|edge| *edge == Some(25))
            .expect("edge #25") as u32;
        assert_eq!(
            file.plain_colour_of(34)
                .map(|colour| [colour.red, colour.green, colour.blue]),
            Some([0.1, 0.2, 0.3])
        );
        assert_eq!(file.metadata().contextual_face_colours[&120][&34], 220);
        assert!(file.metadata().contextual_hidden_faces[&150].contains(&34));

        let step = build_step_assembly(&file, &tolerances, &AssemblyBuildOptions::with_geometry())
            .unwrap();
        let part = step.part_id(104).unwrap();
        let definition = step.assembly().definition(part).unwrap().metadata();
        assert_eq!(definition.face_colours.get(&(0, 0)), Some(&[0.1, 0.2, 0.3]));
        assert_eq!(
            definition.edge_colours.get(&(0, edge_index)),
            Some(&[0.06, 0.16, 0.26])
        );
        assert!(definition.hidden_faces.is_empty());

        let first = step.occurrence_id(120).unwrap();
        let second = step.occurrence_id(150).unwrap();
        let first_metadata = step.assembly().instance(first).unwrap().metadata().unwrap();
        assert_eq!(
            first_metadata.face_colours.get(&(0, 0)),
            Some(&[0.7, 0.8, 0.9])
        );
        assert_eq!(
            first_metadata.edge_colours.get(&(0, edge_index)),
            Some(&[0.36, 0.46, 0.56])
        );
        assert!(first_metadata.hidden_faces.is_empty());
        let second_metadata = step
            .assembly()
            .instance(second)
            .unwrap()
            .metadata()
            .unwrap();
        assert!(second_metadata.hidden_faces.contains(&(0, 0)));
        assert!(second_metadata.hidden_edges.contains(&(0, edge_index)));
        assert!(second_metadata.face_colours.is_empty());

        let placed = step.assembly().placed_parts().unwrap();
        let first_placed = placed
            .iter()
            .find(|part| part.path.last() == Some(&first))
            .unwrap();
        let effective = step
            .assembly()
            .effective_metadata(&first_placed.path)
            .unwrap();
        assert_eq!(effective.face_colour(0, 0), Some([0.7, 0.8, 0.9]));
        assert!(effective.face_visible(0, 0));
        let second_placed = placed
            .iter()
            .find(|part| part.path.last() == Some(&second))
            .unwrap();
        let effective = step
            .assembly()
            .effective_metadata(&second_placed.path)
            .unwrap();
        assert_eq!(effective.face_colour(0, 0), Some([0.1, 0.2, 0.3]));
        assert!(!effective.face_visible(0, 0));

        let mut lazy =
            build_step_assembly(&file, &tolerances, &AssemblyBuildOptions::structure_only())
                .unwrap();
        assert!(
            lazy.assembly()
                .definition(part)
                .unwrap()
                .metadata()
                .face_colours
                .is_empty()
        );
        assert_eq!(
            lazy.load_definition_geometry(&file, 104, &tolerances)
                .unwrap(),
            1
        );
        let definition = lazy.assembly().definition(part).unwrap().metadata();
        assert_eq!(definition.face_colours.get(&(0, 0)), Some(&[0.1, 0.2, 0.3]));
        let lazy_first = lazy
            .assembly()
            .instance(lazy.occurrence_id(120).unwrap())
            .unwrap()
            .metadata()
            .unwrap();
        assert_eq!(lazy_first.face_colours.get(&(0, 0)), Some(&[0.7, 0.8, 0.9]));
        let lazy_second = lazy
            .assembly()
            .instance(lazy.occurrence_id(150).unwrap())
            .unwrap()
            .metadata()
            .unwrap();
        assert!(lazy_second.hidden_faces.contains(&(0, 0)));

        let mut source = FACE_ASSEMBLY.as_bytes();
        let mut streamed =
            crate::assembly_stream::read_step_assembly_stream(&mut source, &tolerances).unwrap();
        assert_eq!(
            streamed
                .load_geometry_stream(&mut source, &tolerances)
                .unwrap(),
            1
        );
        let streamed_part = streamed.part_id(104).unwrap();
        let definition = streamed
            .assembly()
            .definition(streamed_part)
            .unwrap()
            .metadata();
        assert_eq!(definition.face_colours.get(&(0, 0)), Some(&[0.1, 0.2, 0.3]));
        let streamed_first = streamed
            .assembly()
            .instance(streamed.occurrence_id(120).unwrap())
            .unwrap()
            .metadata()
            .unwrap();
        assert_eq!(
            streamed_first.face_colours.get(&(0, 0)),
            Some(&[0.7, 0.8, 0.9])
        );
        let streamed_second = streamed
            .assembly()
            .instance(streamed.occurrence_id(150).unwrap())
            .unwrap()
            .metadata()
            .unwrap();
        assert!(streamed_second.hidden_faces.contains(&(0, 0)));

        let tree = crate::assembly_tree::assembly_product_tree(&file, &tolerances)
            .unwrap()
            .unwrap();
        let child = &tree.children[0].child;
        assert_eq!(child.parts[0].face_colours.get(&0), Some(&[0.1, 0.2, 0.3]));
        assert_eq!(
            child.parts[0].edge_colours.get(&edge_index),
            Some(&[0.06, 0.16, 0.26])
        );
        assert_eq!(
            tree.children[0].face_colours.get(&(0, 0)),
            Some(&[0.7, 0.8, 0.9])
        );
        assert_eq!(
            tree.children[0].edge_colours.get(&(0, edge_index)),
            Some(&[0.36, 0.46, 0.56])
        );
        assert!(tree.children[1].hidden_faces.contains(&(0, 0)));
        assert!(tree.children[1].hidden_edges.contains(&(0, edge_index)));

        let document = crate::write::write_mapped_document_step(
            &file,
            &tolerances,
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&document);
        let back_step =
            build_step_assembly(&back, &tolerances, &AssemblyBuildOptions::with_geometry())
                .unwrap();
        let back_definition_id = back
            .assembly()
            .products
            .iter()
            .find(|product| product.name == "Part")
            .map(|product| product.definition)
            .expect("part product");
        let back_part = back_step
            .part_id(back_definition_id)
            .or_else(|| back_step.definition_id(back_definition_id))
            .expect("back part definition");
        let back_definition = back_step
            .assembly()
            .definition(back_part)
            .unwrap()
            .metadata();
        assert_eq!(
            back_definition.face_colours.get(&(0, 0)),
            Some(&[0.1, 0.2, 0.3]),
            "written document:\n{document}"
        );
        assert_eq!(
            back_definition.edge_colours.get(&(0, edge_index)),
            Some(&[0.06, 0.16, 0.26])
        );
        let occurrences = &back.assembly().occurrences;
        for occurrence in occurrences {
            if occurrence.name == "part_1" {
                let metadata = back_step
                    .assembly()
                    .instance(back_step.occurrence_id(occurrence.id).unwrap())
                    .unwrap()
                    .metadata()
                    .unwrap();
                assert_eq!(metadata.face_colours.get(&(0, 0)), Some(&[0.7, 0.8, 0.9]));
                assert_eq!(
                    metadata.edge_colours.get(&(0, edge_index)),
                    Some(&[0.36, 0.46, 0.56])
                );
            }
            if occurrence.name == "part_2" {
                let metadata = back_step
                    .assembly()
                    .instance(back_step.occurrence_id(occurrence.id).unwrap())
                    .unwrap()
                    .metadata()
                    .unwrap();
                assert!(metadata.hidden_faces.contains(&(0, 0)));
                assert!(metadata.hidden_edges.contains(&(0, edge_index)));
            }
        }
    }
}
