//! Streaming STEP assembly structure extraction (L-04).
//!
//! The regular mapper buffers every DATA entity before resolving. This
//! module reads the product structure from a replayable chunk source with
//! memory proportional to the structure instead: the first pass turns
//! product/occurrence/placement records directly into compact assembly facts,
//! keeps only small style, shape-representation, mapping and unit entities
//! plus compact placement frames, and lets geometry records stream past. A
//! second pass keeps only the placement points and directions referenced by
//! occurrences and maps them straight into a minimal [`crate::MappedFile`].
//!
//! Those compact facts feed the same assembly, metadata and mapping
//! extraction and [`build_step_assembly_filtered`] as the full reader, so
//! definitions, occurrences, transforms and metadata agree with
//! [`crate::build_step_assembly`]. Local part bounds stay empty because no
//! geometry is mapped; callers fill them later with
//! [`crate::StepAssembly::load_definition_geometry`] or
//! [`crate::StepAssembly::load_geometry`].
//!
//! Selective geometry loading ([`StepAssembly::load_geometry_stream`] and
//! [`StepAssembly::load_definition_geometry_stream`]) adds two passes over a
//! replayable source: a compact outgoing-reference index for records with
//! references (leaf points and directions contribute no entry), then a
//! collection pass that retains only the reference closure of the selected
//! shape representations and builds bodies from that filtered mapping file.
//! [`StepGeometryIndex`] keeps that reference index for repeated selective
//! loads, turning each additional load into one collection pass.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use nalgebra::{Point2, Point3, Vector2, Vector3};
use ocad_math::Tolerances;
use thiserror::Error;

use crate::access::collect_references;
use crate::assembly::AssemblyFacts;
use crate::assembly_build::{
    AssemblyBuildOptions, StepAssembly, build_step_assembly_filtered, keyword_builds_body,
};
use crate::brep::BrepError;
use crate::error::StepError;
use crate::geom::{AxisFrame, GeometryMapper, MappedDirection, MappedFile, MappedPoint};
use crate::parser::{Driver, Entity, EntitySink, Param};
use crate::units::{ExtractedUnits, FileUnits};

/// Supplies one STEP document as chunks, restartable for multi-pass reads.
pub trait StepChunkSource {
    /// Streams the complete document through `feed`. Called once per pass;
    /// implementations must restart at the first byte each time. An I/O or
    /// other source failure is reported as [`StepAssemblyStreamError::Source`].
    fn feed_chunks(
        &mut self,
        feed: &mut dyn FnMut(&[u8]) -> Result<(), StepError>,
    ) -> Result<(), StepAssemblyStreamError>;
}

impl StepChunkSource for &[u8] {
    fn feed_chunks(
        &mut self,
        feed: &mut dyn FnMut(&[u8]) -> Result<(), StepError>,
    ) -> Result<(), StepAssemblyStreamError> {
        const CHUNK_BYTES: usize = 64 * 1024;
        for chunk in self.chunks(CHUNK_BYTES) {
            feed(chunk)?;
        }
        Ok(())
    }
}

impl StepChunkSource for Vec<u8> {
    fn feed_chunks(
        &mut self,
        feed: &mut dyn FnMut(&[u8]) -> Result<(), StepError>,
    ) -> Result<(), StepAssemblyStreamError> {
        self.as_slice().feed_chunks(feed)
    }
}

/// Failure of one streaming assembly read (structure or geometry): a STEP
/// syntax error or an assembly conversion rejection.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum StepAssemblyStreamError {
    /// Lexer, parser or end-of-file failure.
    #[error(transparent)]
    Step(#[from] StepError),
    /// Assembly conversion rejected the structure or a placement.
    #[error(transparent)]
    Assembly(#[from] BrepError),
    /// The source failed before delivering every chunk.
    #[error("step source: {0}")]
    Source(String),
}

/// Reads the assembly structure of a STEP document without buffering its
/// geometry records.
///
/// The structure, metadata and placements match [`crate::build_step_assembly`]
/// with [`AssemblyBuildOptions::structure_only`], except that record-based
/// local bounds are not extracted from the discarded geometry.
pub fn read_step_assembly_stream<S: StepChunkSource + ?Sized>(
    source: &mut S,
    tolerances: &Tolerances,
) -> Result<StepAssembly, StepAssemblyStreamError> {
    let mut pass = StructurePass::default();
    run_pass(source, &mut pass)?;
    let mut prepared = pass.prepare();
    let extracted = crate::units::extract(&prepared.entities);
    let mut leaves = GeometryLeafPass::new(
        std::mem::take(&mut prepared.wanted_geometry),
        extracted.units,
    );
    run_pass(source, &mut leaves)?;
    let (file, body_items) = assemble_structure_file(prepared, extracted, leaves)?;
    let assembly = build_step_assembly_filtered(
        &file,
        tolerances,
        &AssemblyBuildOptions::structure_only(),
        Some(&body_items),
        false,
    )?;
    Ok(assembly)
}

fn run_pass<S: StepChunkSource + ?Sized>(
    source: &mut S,
    sink: &mut dyn EntitySink,
) -> Result<(), StepAssemblyStreamError> {
    let mut driver = Driver::new();
    source.feed_chunks(&mut |chunk| driver.feed(chunk, sink))?;
    driver.finish(sink)?;
    Ok(())
}

/// Placement frame parameters kept compactly during the first pass; the
/// frame entity itself is rebuilt for the filtered mapping file. Optional
/// references are zero when unset (entity ids start above zero).
#[derive(Debug, Clone, Copy)]
struct CompactFrame {
    id: u64,
    location: u64,
    axis: u64,
    ref_dir: u64,
}

#[derive(Debug, Default)]
struct StructurePass {
    entities: BTreeMap<u64, Entity>,
    complex_groups: BTreeMap<u64, Vec<(String, Vec<Param>)>>,
    frames: Vec<CompactFrame>,
    body_items: BTreeSet<u64>,
    brep_item_keywords: BTreeMap<u64, std::borrow::Cow<'static, str>>,
    face_items: Vec<u64>,
    curve_items: Vec<u64>,
    facts: AssemblyFacts,
}

impl StructurePass {
    fn prepare(self) -> PreparedStructure {
        let mut wanted_frames: BTreeSet<u64> = BTreeSet::new();
        for (item1, item2) in self.facts.frame_pair_ids() {
            wanted_frames.insert(item1);
            wanted_frames.insert(item2);
        }
        let mut frames = Vec::new();
        let mut wanted_geometry: BTreeSet<u64> = BTreeSet::new();
        for entity in self.entities.values() {
            let groups: Vec<&str> = entity.keyword.split('&').collect();
            if groups.contains(&"cartesian_transformation_operator_3d") {
                let mut references = Vec::new();
                for param in &entity.params {
                    collect_references(param, &mut references);
                }
                wanted_geometry.extend(references);
            }
            if groups.iter().any(|group| {
                matches!(
                    *group,
                    "representation_map" | "mapped_item" | "camera_usage"
                )
            }) {
                for param in &entity.params {
                    let mut references = Vec::new();
                    collect_references(param, &mut references);
                    wanted_frames.extend(references);
                }
            }
        }
        let mut emitted = BTreeSet::new();
        for frame in &self.frames {
            if wanted_frames.contains(&frame.id) && emitted.insert(frame.id) {
                frames.push(*frame);
                wanted_geometry.insert(frame.location);
                if frame.axis != 0 {
                    wanted_geometry.insert(frame.axis);
                }
                if frame.ref_dir != 0 {
                    wanted_geometry.insert(frame.ref_dir);
                }
            }
        }
        let mut face_items = self.face_items;
        face_items.sort_unstable();
        face_items.dedup();
        let mut curve_items = self.curve_items;
        curve_items.sort_unstable();
        curve_items.dedup();
        let mut entities = self.entities;
        for (id, keyword) in self.brep_item_keywords {
            entities.entry(id).or_insert_with(|| Entity {
                id,
                keyword,
                params: Vec::new(),
            });
        }
        PreparedStructure {
            entities,
            complex_groups: self.complex_groups,
            wanted_geometry,
            body_items: self.body_items,
            face_items,
            curve_items,
            frames,
            facts: self.facts,
        }
    }
}

struct PreparedStructure {
    entities: BTreeMap<u64, Entity>,
    complex_groups: BTreeMap<u64, Vec<(String, Vec<Param>)>>,
    wanted_geometry: BTreeSet<u64>,
    body_items: BTreeSet<u64>,
    face_items: Vec<u64>,
    curve_items: Vec<u64>,
    frames: Vec<CompactFrame>,
    facts: AssemblyFacts,
}

impl EntitySink for StructurePass {
    fn entity(&mut self, entity: Entity) -> Result<(), StepError> {
        let groups: Vec<&str> = entity.keyword.split('&').collect();
        let simple = groups.len() == 1;
        if groups
            .iter()
            .any(|group| matches!(*group, "advanced_face" | "face_surface" | "oriented_face"))
        {
            self.face_items.push(entity.id);
        }
        if groups.iter().any(|group| {
            matches!(
                *group,
                "edge_curve" | "oriented_edge" | "subedge" | "seam_edge"
            )
        }) {
            self.curve_items.push(entity.id);
        }
        if simple && groups[0] == "axis2_placement_3d" {
            if let Some(frame) = compact_frame(&entity) {
                self.frames.push(frame);
            }
            return Ok(());
        }
        if simple && keyword_builds_body(&entity.keyword) {
            self.body_items.insert(entity.id);
        }
        if crate::units::is_brep_item(&entity.keyword) {
            self.brep_item_keywords
                .insert(entity.id, entity.keyword.clone());
        }
        if self.facts.ingest(&entity) {
            return Ok(());
        }
        if keep_keyword(&groups) {
            self.entities.insert(entity.id, entity);
        }
        Ok(())
    }

    fn complex_entity(
        &mut self,
        id: u64,
        groups: &[(String, Vec<Param>)],
    ) -> Result<(), StepError> {
        let names: Vec<&str> = groups.iter().map(|(name, _)| name.as_str()).collect();
        if keep_keyword(&names) && keep_complex_groups(&names) {
            self.complex_groups.insert(id, groups.to_vec());
        }
        Ok(())
    }
}

#[derive(Default)]
struct PickPass {
    wanted: BTreeSet<u64>,
    entities: BTreeMap<u64, Entity>,
    complex_groups: BTreeMap<u64, Vec<(String, Vec<Param>)>>,
}

#[derive(Debug, Clone, Copy)]
struct AdjacencyRecord {
    id: u64,
    start: usize,
    len: usize,
}

/// First pass of a selective geometry read: stores only the outgoing entity
/// references of records that have any, in a flat payload, so a closure over
/// arbitrary forward/backward references can be computed without retaining
/// geometry entities. Leaf entities (points, directions, numbers) contribute
/// no adjacency entry.
#[derive(Debug, Default)]
struct AdjacencyPass {
    records: Vec<AdjacencyRecord>,
    refs: Vec<u64>,
    scratch: Vec<u64>,
}

impl AdjacencyPass {
    fn finish(&mut self) {
        self.records.sort_by_key(|record| record.id);
    }

    fn closure(&self, seeds: &BTreeSet<u64>) -> BTreeSet<u64> {
        let mut closure = BTreeSet::new();
        let mut queue: VecDeque<u64> = seeds.iter().copied().collect();
        while let Some(id) = queue.pop_front() {
            if !closure.insert(id) {
                continue;
            }
            let Some(record) = self.lookup(id) else {
                continue;
            };
            for &target in &self.refs[record.start..record.start + record.len] {
                if target != 0 && !closure.contains(&target) {
                    queue.push_back(target);
                }
            }
        }
        closure
    }

    fn lookup(&self, id: u64) -> Option<&AdjacencyRecord> {
        let end = self.records.partition_point(|record| record.id <= id);
        let record = end
            .checked_sub(1)
            .and_then(|index| self.records.get(index))?;
        (record.id == id).then_some(record)
    }
}

impl EntitySink for AdjacencyPass {
    fn entity(&mut self, entity: Entity) -> Result<(), StepError> {
        self.scratch.clear();
        for param in &entity.params {
            collect_references(param, &mut self.scratch);
        }
        if self.scratch.is_empty() {
            return Ok(());
        }
        self.scratch.sort_unstable();
        self.scratch.dedup();
        let start = self.refs.len();
        let len = self.scratch.len();
        self.refs.extend_from_slice(&self.scratch);
        self.records.push(AdjacencyRecord {
            id: entity.id,
            start,
            len,
        });
        Ok(())
    }
}

/// Reusable reference index for repeated selective geometry loads from one
/// replayable STEP source. Building it performs one adjacency scan; each
/// subsequent load needs only one collection pass over the source.
#[derive(Debug)]
pub struct StepGeometryIndex {
    adjacency: AdjacencyPass,
}

impl StepGeometryIndex {
    /// Scans the document once and records its outgoing entity references.
    pub fn build<S: StepChunkSource + ?Sized>(
        source: &mut S,
    ) -> Result<Self, StepAssemblyStreamError> {
        let mut adjacency = AdjacencyPass::default();
        run_pass(source, &mut adjacency)?;
        adjacency.finish();
        Ok(Self { adjacency })
    }

    /// Loads local geometry for every geometry-bearing part definition.
    pub fn load_geometry<S: StepChunkSource + ?Sized>(
        &self,
        step: &mut StepAssembly,
        source: &mut S,
        t: &Tolerances,
    ) -> Result<usize, StepAssemblyStreamError> {
        let definitions = step.part_definitions();
        self.load_definitions_geometry(step, source, &definitions, t)
    }

    /// Loads local geometry for one STEP definition on demand.
    pub fn load_definition_geometry<S: StepChunkSource + ?Sized>(
        &self,
        step: &mut StepAssembly,
        source: &mut S,
        step_definition: u64,
        t: &Tolerances,
    ) -> Result<usize, StepAssemblyStreamError> {
        self.load_definitions_geometry(step, source, &[step_definition], t)
    }

    /// Loads local geometry for a set of STEP definitions in one collection
    /// pass, reusing the reference index built by [`Self::build`].
    pub fn load_definitions_geometry<S: StepChunkSource + ?Sized>(
        &self,
        step: &mut StepAssembly,
        source: &mut S,
        step_definitions: &[u64],
        t: &Tolerances,
    ) -> Result<usize, StepAssemblyStreamError> {
        load_definitions_geometry(step, source, step_definitions, t, Some(self))
    }
}

impl StepAssembly {
    /// Loads local geometry for every geometry-bearing part definition from a
    /// replayable source, retaining only the geometry records reachable from
    /// the selected shape representations. Returns the number of bodies
    /// attached.
    ///
    /// Repeated loads from the same source can reuse a [`StepGeometryIndex`]
    /// through [`StepGeometryIndex::load_geometry`].
    pub fn load_geometry_stream<S: StepChunkSource + ?Sized>(
        &mut self,
        source: &mut S,
        t: &Tolerances,
    ) -> Result<usize, StepAssemblyStreamError> {
        let definitions = self.part_definitions();
        self.load_definitions_geometry_stream(source, &definitions, t)
    }

    /// Loads local geometry for one STEP definition on demand from a
    /// replayable source. Returns the number of bodies attached (zero when
    /// the definition has no own geometry).
    pub fn load_definition_geometry_stream<S: StepChunkSource + ?Sized>(
        &mut self,
        source: &mut S,
        step_definition: u64,
        t: &Tolerances,
    ) -> Result<usize, StepAssemblyStreamError> {
        self.load_definitions_geometry_stream(source, &[step_definition], t)
    }

    /// Loads local geometry for a set of STEP definitions in one pair of
    /// streaming passes: one compact reference-index pass and one pass that
    /// retains only the geometry closure of the selected shape
    /// representations.
    pub fn load_definitions_geometry_stream<S: StepChunkSource + ?Sized>(
        &mut self,
        source: &mut S,
        step_definitions: &[u64],
        t: &Tolerances,
    ) -> Result<usize, StepAssemblyStreamError> {
        load_definitions_geometry(self, source, step_definitions, t, None)
    }
}

fn load_definitions_geometry<S: StepChunkSource + ?Sized>(
    step: &mut StepAssembly,
    source: &mut S,
    step_definitions: &[u64],
    t: &Tolerances,
    index: Option<&StepGeometryIndex>,
) -> Result<usize, StepAssemblyStreamError> {
    let mut selected = Vec::new();
    let mut seeds = BTreeSet::new();
    {
        let layout = step.layout();
        let requested: BTreeSet<u64> = step_definitions.iter().copied().collect();
        for step_definition in requested {
            if step.part_id(step_definition).is_none() {
                continue;
            }
            let Some(shape_rep) = layout.shape_reps.get(&step_definition).copied() else {
                continue;
            };
            seeds.extend(layout.connected_representations(shape_rep));
            selected.push((step_definition, shape_rep));
        }
    }
    if selected.is_empty() {
        return Ok(0);
    }
    let owned_index;
    let adjacency = match index {
        Some(index) => &index.adjacency,
        None => {
            let mut pass = AdjacencyPass::default();
            run_pass(source, &mut pass)?;
            pass.finish();
            owned_index = StepGeometryIndex { adjacency: pass };
            &owned_index.adjacency
        }
    };
    let closure = adjacency.closure(&seeds);
    let mut collect = PickPass {
        wanted: closure,
        ..PickPass::default()
    };
    run_pass(source, &mut collect)?;
    let (units, uncertainty_mm, rep_items, rep_links) = {
        let layout = step.layout();
        (
            layout.units,
            layout.uncertainty_mm,
            layout.rep_items.clone(),
            layout.rep_links.clone(),
        )
    };
    let mapper = filtered_mapper(collect.entities, collect.complex_groups)?;
    let mut file = mapper.finalize_geometry(units, uncertainty_mm)?;
    file.assembly.rep_items = rep_items;
    file.assembly.rep_links = rep_links;
    let mut total = 0;
    for (step_definition, shape_rep) in selected {
        let bodies = file.representation_bodies_with_sources(shape_rep, t)?;
        total += step.attach_stream_bodies(step_definition, bodies)?;
    }
    Ok(total)
}

impl EntitySink for PickPass {
    fn entity(&mut self, entity: Entity) -> Result<(), StepError> {
        if self.wanted.contains(&entity.id) {
            self.entities.insert(entity.id, entity);
        }
        Ok(())
    }

    fn complex_entity(
        &mut self,
        id: u64,
        groups: &[(String, Vec<Param>)],
    ) -> Result<(), StepError> {
        let names: Vec<&str> = groups.iter().map(|(name, _)| name.as_str()).collect();
        if self.wanted.contains(&id) && keep_complex_groups(&names) {
            self.complex_groups.insert(id, groups.to_vec());
        }
        Ok(())
    }
}

fn compact_frame(entity: &Entity) -> Option<CompactFrame> {
    let location = match entity.params.get(1) {
        Some(Param::Reference(id)) => *id,
        _ => return None,
    };
    let optional = |param: Option<&Param>| -> Option<u64> {
        match param {
            None | Some(Param::Unset) | Some(Param::Derived) => Some(0),
            Some(Param::Reference(id)) => Some(*id),
            _ => None,
        }
    };
    Some(CompactFrame {
        id: entity.id,
        location,
        axis: optional(entity.params.get(2))?,
        ref_dir: optional(entity.params.get(3))?,
    })
}

fn keep_keyword(groups: &[&str]) -> bool {
    let has = |name: &str| groups.contains(&name);
    let simple = groups.len() == 1;
    (simple
        && matches!(
            groups[0],
            "product"
                | "product_definition_formation"
                | "product_definition_formation_with_specified_source"
                | "product_definition"
                | "product_definition_with_associated_documents"
                | "product_definition_shape"
                | "shape_definition_representation"
                | "property_definition_representation"
                | "next_assembly_usage_occurrence"
                | "assembly_component_usage"
                | "quantified_assembly_component_usage"
                | "specified_higher_usage_occurrence"
                | "assembly_component_usage_substitute"
                | "item_defined_transformation"
                | "context_dependent_shape_representation"
                | "representation_map"
                | "camera_usage"
        ))
        || has("representation_relationship")
        || has("shape_representation_relationship")
        || has("representation_relationship_with_transformation")
        || has("shape_representation_relationship_with_transformation")
        || has("cartesian_transformation_operator_3d")
        || has("mapped_item")
        || (groups
            .iter()
            .any(|group| crate::access::is_shape_representation_name(group))
            && !groups
                .iter()
                .any(|group| group.ends_with("representation_context")))
        || is_unit_keyword(groups)
        || is_style_keyword(groups)
}

/// Complex instances whose group split is consumed by the mapper, placement
/// operator parsing or metadata style extraction. Other complex records
/// (for example representation relationships or splines) are read from their
/// flattened parameter list and need no copied group table.
fn keep_complex_groups(groups: &[&str]) -> bool {
    groups.iter().any(|group| {
        matches!(
            *group,
            "cartesian_transformation_operator"
                | "cartesian_transformation_operator_2d"
                | "cartesian_transformation_operator_3d"
                | "oriented_surface"
                | "rectangular_trimmed_surface"
        ) || group.starts_with("styled_item")
            || group.starts_with("over_riding_styled_item")
            || group.starts_with("context_dependent_over_riding_styled_item")
    })
}

fn is_unit_keyword(groups: &[&str]) -> bool {
    groups.iter().any(|group| {
        group.ends_with("_unit")
            || group.starts_with("derived_unit")
            || group.contains("unit_assigned_context")
            || group.contains("uncertainty_assigned_context")
    })
}

fn is_style_keyword(groups: &[&str]) -> bool {
    groups.iter().any(|group| {
        matches!(
            *group,
            "colour_rgb"
                | "draughting_pre_defined_colour"
                | "surface_side_style"
                | "curve_style"
                | "curve_style_font_pattern"
                | "curve_style_font"
                | "point_style"
                | "text_style_for_defined_font"
                | "externally_defined_text_font"
                | "presented_item_representation"
                | "applied_presented_item"
                | "presentation_view"
                | "surface_texture_representation"
                | "mechanical_design_geometric_presentation_representation"
                | "presentation_representation"
                | "presentation_set"
                | "draughting_model"
                | "mechanical_design_and_draughting_relationship"
                | "presentation_style_assignment"
                | "presentation_style_by_context"
                | "presentation_layer_assignment"
                | "invisibility"
                | "context_dependent_invisibility"
                | "text_style"
                | "defined_symbol"
        ) || group.starts_with("text_style_with_")
            || group.starts_with("surface_style_")
            || group.starts_with("fill_area_style")
            || group.starts_with("styled_item")
            || group.starts_with("over_riding_styled_item")
            || group.starts_with("context_dependent_over_riding_styled_item")
            || group.contains("marker")
    })
}

fn filtered_mapper(
    entities: BTreeMap<u64, Entity>,
    complex_groups: BTreeMap<u64, Vec<(String, Vec<Param>)>>,
) -> Result<GeometryMapper, StepError> {
    let mut mapper = GeometryMapper::new().discard_raw_entities();
    for (_, entity) in entities {
        mapper.entity(entity)?;
    }
    for (id, groups) in complex_groups {
        mapper.complex_entity(id, &groups)?;
    }
    Ok(mapper)
}

fn assemble_structure_file(
    prepared: PreparedStructure,
    extracted: ExtractedUnits,
    leaves: GeometryLeafPass,
) -> Result<(MappedFile, BTreeSet<u64>), StepError> {
    let PreparedStructure {
        entities,
        complex_groups,
        body_items,
        face_items,
        curve_items,
        frames,
        facts,
        ..
    } = prepared;
    let mut file = MappedFile {
        units: extracted.units,
        uncertainty_mm: extracted.uncertainty_mm,
        ..MappedFile::default()
    };
    for (id, point) in leaves.points {
        file.model.insert_point(id, point);
    }
    for (id, direction) in leaves.directions {
        file.model.insert_direction(id, direction);
    }
    for frame in frames {
        let Some(MappedPoint::P3(origin)) = file.model.point(frame.location) else {
            continue;
        };
        let origin = *origin;
        let z = if frame.axis == 0 {
            Vector3::new(0.0, 0.0, 1.0)
        } else {
            match file.model.direction(frame.axis) {
                Some(MappedDirection::D3(direction)) => *direction,
                _ => continue,
            }
        };
        let x_hint = if frame.ref_dir == 0 {
            None
        } else {
            match file.model.direction(frame.ref_dir) {
                Some(MappedDirection::D3(direction)) => Some(*direction),
                _ => continue,
            }
        };
        if let Some(axis_frame) = AxisFrame::from_directions(origin, z, x_hint) {
            file.model.insert_frame(frame.id, axis_frame);
        }
    }
    file.complex_groups = complex_groups;
    let mut context = facts.finalize(&entities, &mut file)?;
    context.set_face_items(face_items);
    context.set_curve_items(curve_items);
    let metadata = crate::metadata::extract_metadata_with_context(
        &entities,
        &file.complex_groups,
        &file.assembly,
        &context,
    );
    file.metadata = metadata;
    crate::mapping::extract_mappings(&entities, &mut file);
    Ok((file, body_items))
}

#[derive(Default)]
struct GeometryLeafPass {
    wanted: BTreeSet<u64>,
    points: BTreeMap<u64, MappedPoint>,
    directions: BTreeMap<u64, MappedDirection>,
    units: FileUnits,
}

impl GeometryLeafPass {
    fn new(wanted: BTreeSet<u64>, units: FileUnits) -> Self {
        Self {
            wanted,
            units,
            ..Self::default()
        }
    }
}

impl EntitySink for GeometryLeafPass {
    fn entity(&mut self, entity: Entity) -> Result<(), StepError> {
        if !self.wanted.contains(&entity.id) || entity.keyword.contains('&') {
            return Ok(());
        }
        if let Some(point) = parse_point_leaf(&entity, self.units) {
            self.points.insert(entity.id, point);
        } else if let Some(direction) = parse_direction_leaf(&entity) {
            self.directions.insert(entity.id, direction);
        }
        Ok(())
    }
}

fn number_value(param: &Param) -> Option<f64> {
    match param {
        Param::Real(value) => Some(*value),
        Param::Int(value) => Some(*value as f64),
        _ => None,
    }
}

fn coordinate_values(params: &[Param]) -> Option<Vec<f64>> {
    match params.get(1)? {
        Param::List(items) => items.iter().map(number_value).collect(),
        Param::Coords2(values) => Some(values.to_vec()),
        Param::Coords3(values) => Some(values.to_vec()),
        _ => None,
    }
}

fn parse_point_leaf(entity: &Entity, units: FileUnits) -> Option<MappedPoint> {
    let keyword = entity.keyword.as_ref();
    if keyword == "cartesian_point" {
        let values = coordinate_values(&entity.params)?;
        return match values.as_slice() {
            [x, y] => Some(MappedPoint::P2(Point2::new(*x, *y))),
            [x, y, z] => {
                let point = Point3::new(
                    x * units.length_to_mm,
                    y * units.length_to_mm,
                    z * units.length_to_mm,
                );
                point
                    .coords
                    .iter()
                    .all(|value| value.is_finite())
                    .then_some(MappedPoint::P3(point))
            }
            _ => None,
        };
    }
    if matches!(
        keyword,
        "cylindrical_point" | "spherical_point" | "polar_point"
    ) {
        use ocad_math::deterministic::{cos, sin};
        let raw_r = number_value(entity.params.get(1)?)?;
        let raw_theta = number_value(entity.params.get(2)?)?;
        if !raw_r.is_finite() || !raw_theta.is_finite() || raw_r < 0.0 {
            return None;
        }
        let theta = raw_theta * units.angle_to_rad;
        return match keyword {
            "cylindrical_point" => {
                let raw_z = number_value(entity.params.get(3)?)?;
                if !raw_z.is_finite() {
                    return None;
                }
                let r = raw_r * units.length_to_mm;
                Some(MappedPoint::P3(Point3::new(
                    r * cos(theta),
                    r * sin(theta),
                    raw_z * units.length_to_mm,
                )))
            }
            "spherical_point" => {
                let raw_phi = number_value(entity.params.get(3)?)?;
                if !raw_phi.is_finite() {
                    return None;
                }
                let phi = raw_phi * units.angle_to_rad;
                let r = raw_r * units.length_to_mm;
                let sin_theta = sin(theta);
                Some(MappedPoint::P3(Point3::new(
                    r * sin_theta * cos(phi),
                    r * sin_theta * sin(phi),
                    r * cos(theta),
                )))
            }
            "polar_point" => Some(MappedPoint::P2(Point2::new(
                raw_r * cos(theta),
                raw_r * sin(theta),
            ))),
            _ => None,
        };
    }
    None
}

fn parse_direction_leaf(entity: &Entity) -> Option<MappedDirection> {
    if entity.keyword != "direction" {
        return None;
    }
    let values = coordinate_values(&entity.params)?;
    match values.as_slice() {
        [x, y] => {
            let vector = Vector2::new(*x, *y);
            let norm = vector.norm();
            (norm.is_finite() && norm >= 1e-12).then_some(MappedDirection::D2(vector / norm))
        }
        [x, y, z] => {
            let vector = Vector3::new(*x, *y, *z);
            let norm = vector.norm();
            (norm.is_finite() && norm >= 1e-12).then_some(MappedDirection::D3(vector / norm))
        }
        _ => None,
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::assembly_build::build_step_assembly;
    use crate::test_support::parse_text;
    use nalgebra::{Point3, Vector3};

    const STREAM_ASSEMBLY: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#8=APPLICATION_CONTEXT('core data for automotive mechanical design processes');\n\
#9=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#8);\n\
#301=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#302=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#301);\n\
#304=( CONVERSION_BASED_UNIT('INCH',#302) LENGTH_UNIT() NAMED_UNIT(*) );\n\
#305=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n\
#306=( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );\n\
#307=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#304,#305,#306)) REPRESENTATION_CONTEXT('','3D') );\n\
#10=PRODUCT('top','top','top assembly',(#8));\n\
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
#72=GEOMETRIC_SET('',(#5));\n\
#50=CARTESIAN_POINT('',(0.,0.,0.));\n\
#60=CARTESIAN_POINT('',(10.,0.,0.));\n\
#61=CARTESIAN_POINT('',(20.,0.,0.));\n\
#51=DIRECTION('',(0.,0.,1.));\n\
#52=DIRECTION('',(1.,0.,0.));\n\
#25=AXIS2_PLACEMENT_3D('',#50,#51,#52);\n\
#80=AXIS2_PLACEMENT_3D('',#50,#51,#52);\n\
#87=AXIS2_PLACEMENT_3D('',#60,#51,#52);\n\
#30=SHAPE_REPRESENTATION('',(#80,#87,#72),#9);\n\
#40=SHAPE_REPRESENTATION('',(#25,#70),#9);\n\
#90=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','bolt_1','',#12,#20,$);\n\
#91=PRODUCT_DEFINITION_SHAPE('Placement','',#90);\n\
#92=ITEM_DEFINED_TRANSFORMATION('','',#25,#87);\n\
#93=( REPRESENTATION_RELATIONSHIP('','',#40,#30) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#92) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#94=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#93,#91);\n\
#95=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','bolt_2','',#12,#20,$);\n\
#96=PRODUCT_DEFINITION_SHAPE('Placement','',#95);\n\
#97=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#61,2.,*);\n\
#98=( REPRESENTATION_RELATIONSHIP('','',#40,#30) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#97) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#99=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#98,#96);\n\
#200=COLOUR_RGB('steel',0.25,0.5,0.75);\n\
#201=PRESENTATION_STYLE_ASSIGNMENT((#202));\n\
#202=SURFACE_STYLE_USAGE(.BOTH.,#203);\n\
#203=SURFACE_SIDE_STYLE('',(#204));\n\
#204=SURFACE_STYLE_FILL_AREA(#205);\n\
#205=FILL_AREA_STYLE('',(#206));\n\
#206=FILL_AREA_STYLE_COLOUR('',#200);\n\
#207=STYLED_ITEM('',(#201),#20);\n\
#208=STYLED_ITEM('',(#201),#90);\n\
#209=INVISIBILITY((#208));\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn streaming_structure_matches_full_conversion() {
        let source_bytes = STREAM_ASSEMBLY.as_bytes();
        let file = parse_text(STREAM_ASSEMBLY);
        let full = build_step_assembly(
            &file,
            &Tolerances::spike(),
            &AssemblyBuildOptions::structure_only(),
        )
        .unwrap();
        let streamed =
            read_step_assembly_stream(&mut &source_bytes[..], &Tolerances::spike()).unwrap();
        assert_eq!(
            streamed.assembly().definition_count(),
            full.assembly().definition_count()
        );
        assert_eq!(
            streamed.assembly().instance_count(),
            full.assembly().instance_count()
        );
        let full_root = full.definition_id(12).unwrap();
        let full_bolt = full.definition_id(20).unwrap();
        let full_own = full.part_id(12).unwrap();
        assert_ne!(full_own, full_root);
        assert_ne!(full_own, full_bolt);
        assert_eq!(streamed.definition_id(12), Some(full_root));
        assert_eq!(streamed.definition_id(20), Some(full_bolt));
        assert_eq!(streamed.part_id(12), Some(full_own));
        assert!(
            streamed
                .assembly()
                .definition(full_root)
                .unwrap()
                .is_subassembly()
        );
        assert!(streamed.assembly().definition(full_bolt).unwrap().is_part());
        assert!(streamed.assembly().part_bounds(full_own).unwrap().is_none());
        assert!(full.assembly().part_bounds(full_own).unwrap().is_some());

        let full_meta = full.assembly().definition(full_root).unwrap().metadata();
        let streamed_meta = streamed
            .assembly()
            .definition(full_root)
            .unwrap()
            .metadata();
        assert_eq!(streamed_meta, full_meta);
        assert_eq!(streamed_meta.name, "top");
        assert_eq!(streamed_meta.number.as_deref(), Some("top"));
        assert_eq!(streamed_meta.description, "top assembly");
        let full_bolt_meta = full.assembly().definition(full_bolt).unwrap().metadata();
        let streamed_bolt_meta = streamed
            .assembly()
            .definition(full_bolt)
            .unwrap()
            .metadata();
        assert_eq!(streamed_bolt_meta, full_bolt_meta);
        assert_eq!(streamed_bolt_meta.colour, Some([0.25, 0.5, 0.75]));
        assert_eq!(streamed_bolt_meta.number.as_deref(), Some("BOLT-1"));

        let full_placed = full.assembly().placed_parts().unwrap();
        let streamed_placed = streamed.assembly().placed_parts().unwrap();
        assert_eq!(streamed_placed.len(), full_placed.len());
        for (streamed_part, full_part) in streamed_placed.iter().zip(&full_placed) {
            assert_eq!(streamed_part.path, full_part.path);
            assert_eq!(streamed_part.definition, full_part.definition);
            assert!((streamed_part.world.translation - full_part.world.translation).norm() < 1e-9);
            assert!((streamed_part.world.rotation - full_part.world.rotation).norm() < 1e-12);
            assert!((streamed_part.world.scale - full_part.world.scale).abs() < 1e-12);
        }
        // Inch file units scale both IDT frames and the scaled operator origin.
        let points: Vec<Vector3<f64>> = streamed_placed
            .iter()
            .filter(|part| part.definition == full_bolt)
            .map(|part| part.world.translation)
            .collect();
        assert_eq!(points.len(), 2);
        assert!((points[0] - Vector3::new(254.0, 0.0, 0.0)).norm() < 1e-9);
        assert!((points[1] - Vector3::new(508.0, 0.0, 0.0)).norm() < 1e-9);
        let own = streamed_placed
            .iter()
            .find(|part| part.definition == full_own)
            .unwrap();
        assert!(own.world.translation.norm() < 1e-12);

        let full_occ_meta = full
            .assembly()
            .instance(full.occurrence_id(90).unwrap())
            .unwrap()
            .metadata()
            .unwrap();
        let streamed_occ_meta = streamed
            .assembly()
            .instance(streamed.occurrence_id(90).unwrap())
            .unwrap()
            .metadata()
            .unwrap();
        assert_eq!(streamed_occ_meta, full_occ_meta);
        assert_eq!(streamed_occ_meta.name, "bolt_1");
        assert_eq!(streamed_occ_meta.colour, Some([0.25, 0.5, 0.75]));
        let second = streamed
            .assembly()
            .instance(streamed.occurrence_id(95).unwrap())
            .unwrap();
        assert_eq!(second.metadata().unwrap().name, "bolt_2");
        assert!(second.metadata().unwrap().colour.is_none());
        let full_first = full
            .assembly()
            .instance(full.occurrence_id(90).unwrap())
            .unwrap();
        let streamed_first = streamed
            .assembly()
            .instance(streamed.occurrence_id(90).unwrap())
            .unwrap();
        assert!(!full_first.visible());
        assert!(!streamed_first.visible());
        assert!(second.visible());
        assert_eq!(
            streamed.assembly().visible_parts().unwrap().len(),
            full.assembly().visible_parts().unwrap().len()
        );
    }

    struct ChunkedSource<'a> {
        bytes: &'a [u8],
        chunk_size: usize,
        passes: usize,
    }

    impl StepChunkSource for ChunkedSource<'_> {
        fn feed_chunks(
            &mut self,
            feed: &mut dyn FnMut(&[u8]) -> Result<(), StepError>,
        ) -> Result<(), StepAssemblyStreamError> {
            let bytes = self.bytes;
            let chunk_size = self.chunk_size.max(1);
            for chunk in bytes.chunks(chunk_size) {
                feed(chunk)?;
            }
            self.passes += 1;
            Ok(())
        }
    }

    #[test]
    fn streaming_is_chunk_boundary_independent_and_replays_source_twice() {
        let reference =
            read_step_assembly_stream(&mut &STREAM_ASSEMBLY.as_bytes()[..], &Tolerances::spike())
                .unwrap();
        for chunk_size in [1, 7, 64, 4096] {
            let mut source = ChunkedSource {
                bytes: STREAM_ASSEMBLY.as_bytes(),
                chunk_size,
                passes: 0,
            };
            let streamed = read_step_assembly_stream(&mut source, &Tolerances::spike()).unwrap();
            assert_eq!(source.passes, 2);
            assert_eq!(
                streamed.assembly().definition_count(),
                reference.assembly().definition_count()
            );
            assert_eq!(
                streamed.assembly().instance_count(),
                reference.assembly().instance_count()
            );
            let left = reference.assembly().placed_parts().unwrap();
            let right = streamed.assembly().placed_parts().unwrap();
            assert_eq!(left.len(), right.len());
            for (a, b) in left.iter().zip(&right) {
                assert!((a.world.translation - b.world.translation).norm() < 1e-9);
            }
        }
    }

    /// Structure records and placement frames appear before the points and
    /// directions they reference; both passes must handle the forward
    /// references without depending on file order.
    #[test]
    fn streaming_resolves_forward_placement_references() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#10=PRODUCT('top','top','',(#8));\n\
#8=APPLICATION_CONTEXT('ctx');\n\
#9=APPLICATION_PROTOCOL_DEFINITION('std','ad',2000,#8);\n\
#11=PRODUCT_DEFINITION_FORMATION('','',#10);\n\
#12=PRODUCT_DEFINITION('design','',#11,#9);\n\
#13=PRODUCT_DEFINITION_SHAPE('','',#12);\n\
#14=SHAPE_DEFINITION_REPRESENTATION(#13,#30);\n\
#16=PRODUCT('bolt','bolt','',(#8));\n\
#17=PRODUCT_DEFINITION_FORMATION('','',#16);\n\
#20=PRODUCT_DEFINITION('design','',#17,#9);\n\
#21=PRODUCT_DEFINITION_SHAPE('','',#20);\n\
#22=SHAPE_DEFINITION_REPRESENTATION(#21,#40);\n\
#90=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','bolt_1','',#12,#20,$);\n\
#91=PRODUCT_DEFINITION_SHAPE('Placement','',#90);\n\
#92=ITEM_DEFINED_TRANSFORMATION('','',#100,#101);\n\
#93=( REPRESENTATION_RELATIONSHIP('','',#40,#30) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#92) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#94=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#93,#91);\n\
#30=SHAPE_REPRESENTATION('',(#100,#101),#9);\n\
#40=SHAPE_REPRESENTATION('',(#102),#9);\n\
#100=AXIS2_PLACEMENT_3D('',#200,#210,#211);\n\
#101=AXIS2_PLACEMENT_3D('',#201,#210,#211);\n\
#102=AXIS2_PLACEMENT_3D('',#200,#210,#211);\n\
#200=CARTESIAN_POINT('',(0.,0.,0.));\n\
#201=CARTESIAN_POINT('',(7.,8.,9.));\n\
#210=DIRECTION('',(0.,0.,1.));\n\
#211=DIRECTION('',(1.,0.,0.));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let streamed =
            read_step_assembly_stream(&mut &text.as_bytes()[..], &Tolerances::spike()).unwrap();
        let placed = streamed.assembly().placed_parts().unwrap();
        assert_eq!(placed.len(), 1);
        assert!((placed[0].world.translation - Vector3::new(7.0, 8.0, 9.0)).norm() < 1e-12);
    }

    #[test]
    fn streaming_finds_bodies_through_mapped_representations() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#8=APPLICATION_CONTEXT('ctx');\n\
#9=APPLICATION_PROTOCOL_DEFINITION('std','ad',2000,#8);\n\
#10=PRODUCT('mapped','mapped','',(#8));\n\
#11=PRODUCT_DEFINITION_FORMATION('','',#10);\n\
#12=PRODUCT_DEFINITION('design','',#11,#9);\n\
#13=PRODUCT_DEFINITION_SHAPE('','',#12);\n\
#14=SHAPE_DEFINITION_REPRESENTATION(#13,#30);\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,1.);\n\
#4=LINE('',#1,#3);\n\
#5=TRIMMED_CURVE('',#4,(0.),(2.),.T.,.PARAMETER.);\n\
#6=GEOMETRIC_SET('',(#5));\n\
#50=SHAPE_REPRESENTATION('mapped rep',(#6),#9);\n\
#60=MAPPED_ITEM('mapped',#61,#62);\n\
#61=REPRESENTATION_MAP(#70,#50);\n\
#62=AXIS2_PLACEMENT_3D('',#63,#64,#65);\n\
#70=AXIS2_PLACEMENT_3D('',#71,#64,#65);\n\
#63=CARTESIAN_POINT('',(1.,0.,0.));\n\
#71=CARTESIAN_POINT('',(0.,0.,0.));\n\
#64=DIRECTION('',(0.,0.,1.));\n\
#65=DIRECTION('',(1.,0.,0.));\n\
#30=SHAPE_REPRESENTATION('',(#60),#9);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let full = build_step_assembly(
            &file,
            &Tolerances::spike(),
            &AssemblyBuildOptions::structure_only(),
        )
        .unwrap();
        let streamed =
            read_step_assembly_stream(&mut &text.as_bytes()[..], &Tolerances::spike()).unwrap();
        assert_eq!(full.part_id(12), Some(full.definition_id(12).unwrap()));
        assert_eq!(streamed.part_id(12), full.part_id(12));
        assert!(
            streamed
                .assembly()
                .definition(streamed.part_id(12).unwrap())
                .unwrap()
                .is_part()
        );
        let placed = streamed.assembly().placed_parts().unwrap();
        assert_eq!(placed.len(), 1);
        assert!(placed[0].world.translation.x.abs() < 1e-12);
    }

    #[test]
    fn first_pass_discards_bulk_geometry_and_second_pass_picks_only_placement_points() {
        let mut text = STREAM_ASSEMBLY.to_string();
        for index in 0..1000u64 {
            let id = 10_000 + index;
            text.insert_str(
                text.rfind("ENDSEC;").unwrap(),
                &format!("#{id}=CARTESIAN_POINT('',({index}.0,0.,0.));\n"),
            );
        }
        let source_bytes = text.as_bytes();
        let mut pass = StructurePass::default();
        run_pass(&mut &source_bytes[..], &mut pass).unwrap();
        assert_eq!(pass.frames.len(), 3);
        assert!(
            pass.entities
                .values()
                .all(|entity| !entity.keyword.contains("cartesian_point"))
        );
        assert!(pass.body_items.len() >= 2);
        let prepared = pass.prepare();
        assert!(!prepared.wanted_geometry.contains(&10_000));
        assert!(!prepared.wanted_geometry.contains(&1));
        assert!(prepared.wanted_geometry.contains(&50));
        assert!(prepared.wanted_geometry.contains(&60));
        assert!(prepared.wanted_geometry.contains(&61));
        assert!(prepared.wanted_geometry.len() < 20);
    }

    #[test]
    fn truncated_stream_surfaces_the_parser_error() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n";
        let error =
            read_step_assembly_stream(&mut &text.as_bytes()[..], &Tolerances::spike()).unwrap_err();
        assert!(
            matches!(error, StepAssemblyStreamError::Step(_)),
            "{error:?}"
        );
    }

    const SELECTIVE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#8=APPLICATION_CONTEXT('ctx');\n\
#9=APPLICATION_PROTOCOL_DEFINITION('std','ad',2000,#8);\n\
#10=PRODUCT('top','top','',(#8));\n\
#11=PRODUCT_DEFINITION_FORMATION('','',#10);\n\
#12=PRODUCT_DEFINITION('design','',#11,#9);\n\
#13=PRODUCT_DEFINITION_SHAPE('','',#12);\n\
#14=SHAPE_DEFINITION_REPRESENTATION(#13,#30);\n\
#16=PRODUCT('A-part','a','',(#8));\n\
#17=PRODUCT_DEFINITION_FORMATION('','',#16);\n\
#20=PRODUCT_DEFINITION('design','',#17,#9);\n\
#21=PRODUCT_DEFINITION_SHAPE('','',#20);\n\
#22=SHAPE_DEFINITION_REPRESENTATION(#21,#40);\n\
#417=PRODUCT('B-part','b','',(#8));\n\
#418=PRODUCT_DEFINITION_FORMATION('','',#417);\n\
#419=PRODUCT_DEFINITION('design','',#418,#9);\n\
#420=PRODUCT_DEFINITION_SHAPE('','',#419);\n\
#421=SHAPE_DEFINITION_REPRESENTATION(#420,#41);\n\
#30=SHAPE_REPRESENTATION('',(#80,#81),#9);\n\
#40=SHAPE_REPRESENTATION('',(#25),#9);\n\
#41=SHAPE_REPRESENTATION('',(#60),#9);\n\
#45=SHAPE_REPRESENTATION_RELATIONSHIP('','',#40,#50);\n\
#50=SHAPE_REPRESENTATION('a geometry',(#70),#9);\n\
#55=SHAPE_REPRESENTATION('b geometry',(#105),#9);\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,1.);\n\
#4=LINE('',#1,#3);\n\
#5=TRIMMED_CURVE('',#4,(0.),(2.),.T.,.PARAMETER.);\n\
#70=GEOMETRIC_SET('',(#5));\n\
#100=CARTESIAN_POINT('',(0.,0.,0.));\n\
#101=DIRECTION('',(1.,0.,0.));\n\
#102=VECTOR('',#101,1.);\n\
#103=LINE('',#100,#102);\n\
#104=TRIMMED_CURVE('',#103,(0.),(1.),.T.,.PARAMETER.);\n\
#105=GEOMETRIC_SET('',(#104));\n\
#150=REPRESENTATION_MAP(#151,#55);\n\
#151=AXIS2_PLACEMENT_3D('',#152,#153,#154);\n\
#152=CARTESIAN_POINT('',(0.,0.,0.));\n\
#155=AXIS2_PLACEMENT_3D('',#156,#153,#154);\n\
#156=CARTESIAN_POINT('',(5.,0.,0.));\n\
#153=DIRECTION('',(0.,0.,1.));\n\
#154=DIRECTION('',(1.,0.,0.));\n\
#60=MAPPED_ITEM('b mapped',#150,#155);\n\
#25=AXIS2_PLACEMENT_3D('',#200,#201,#202);\n\
#80=AXIS2_PLACEMENT_3D('',#200,#201,#202);\n\
#81=AXIS2_PLACEMENT_3D('',#200,#201,#202);\n\
#87=AXIS2_PLACEMENT_3D('',#203,#201,#202);\n\
#88=AXIS2_PLACEMENT_3D('',#204,#201,#202);\n\
#200=CARTESIAN_POINT('',(0.,0.,0.));\n\
#203=CARTESIAN_POINT('',(10.,0.,0.));\n\
#204=CARTESIAN_POINT('',(0.,5.,0.));\n\
#201=DIRECTION('',(0.,0.,1.));\n\
#202=DIRECTION('',(1.,0.,0.));\n\
#90=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','a_occ','',#12,#20,$);\n\
#91=PRODUCT_DEFINITION_SHAPE('Placement','',#90);\n\
#92=ITEM_DEFINED_TRANSFORMATION('','',#25,#87);\n\
#93=( REPRESENTATION_RELATIONSHIP('','',#40,#30) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#92) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#94=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#93,#91);\n\
#190=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','b_occ','',#12,#419,$);\n\
#191=PRODUCT_DEFINITION_SHAPE('Placement','',#190);\n\
#192=ITEM_DEFINED_TRANSFORMATION('','',#25,#88);\n\
#193=( REPRESENTATION_RELATIONSHIP('','',#41,#30) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#192) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#194=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#193,#191);\n\
#9999=CARTESIAN_POINT('unused',(100.,100.,100.));\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    fn body_bounds(step: &StepAssembly, step_definition: u64) -> Option<[f64; 6]> {
        let part = step.part_id(step_definition)?;
        let bodies = step.assembly().part_bodies(part).ok()??;
        let mut total: Option<ocad_topoalgo::BodyBounds> = None;
        for body in bodies {
            let bounds = ocad_topoalgo::body_bounds(body)?;
            total = Some(match total {
                Some(current) => current.union(&bounds),
                None => bounds,
            });
        }
        let bounds = total?;
        Some([
            bounds.min.x,
            bounds.min.y,
            bounds.min.z,
            bounds.max.x,
            bounds.max.y,
            bounds.max.z,
        ])
    }

    fn bounds_match(left: [f64; 6], right: [f64; 6]) -> bool {
        left.iter().zip(&right).all(|(a, b)| (a - b).abs() <= 1e-9)
    }

    #[test]
    fn selective_geometry_loads_only_the_requested_definition() {
        let bytes = SELECTIVE.as_bytes();
        let mut step = read_step_assembly_stream(&mut &bytes[..], &Tolerances::spike()).unwrap();
        let loaded = step
            .load_definition_geometry_stream(&mut &bytes[..], 20, &Tolerances::spike())
            .unwrap();
        assert_eq!(loaded, 1);
        let a_part = step.part_id(20).unwrap();
        let b_part = step.part_id(419).unwrap();
        assert_eq!(
            step.assembly().part_bodies(a_part).unwrap().unwrap().len(),
            1
        );
        assert!(step.assembly().part_bodies(b_part).unwrap().is_none());
        let a_bounds = body_bounds(&step, 20).unwrap();
        assert!(
            bounds_match(a_bounds, [0., 0., 0., 2., 0., 0.]),
            "{a_bounds:?}"
        );

        let loaded = step
            .load_definition_geometry_stream(&mut &bytes[..], 419, &Tolerances::spike())
            .unwrap();
        assert_eq!(loaded, 1);
        let b_bounds = body_bounds(&step, 419).unwrap();
        assert!(
            bounds_match(b_bounds, [5., 0., 0., 6., 0., 0.]),
            "{b_bounds:?}"
        );
        assert!(step.assembly().part_bounds(a_part).unwrap().is_some());
        assert!(step.assembly().part_bounds(b_part).unwrap().is_some());
    }

    #[test]
    fn selective_geometry_matches_full_load_for_linked_and_mapped_representations() {
        let file = parse_text(SELECTIVE);
        let tolerances = Tolerances::spike();
        let mut full =
            build_step_assembly(&file, &tolerances, &AssemblyBuildOptions::structure_only())
                .unwrap();
        assert_eq!(full.load_geometry(&file, &tolerances).unwrap(), 2);
        let bytes = SELECTIVE.as_bytes();
        let mut streamed = read_step_assembly_stream(&mut &bytes[..], &tolerances).unwrap();
        assert_eq!(
            streamed
                .load_geometry_stream(&mut &bytes[..], &tolerances)
                .unwrap(),
            2
        );
        for definition in [20, 419] {
            let full_bounds = body_bounds(&full, definition).unwrap();
            let streamed_bounds = body_bounds(&streamed, definition).unwrap();
            assert!(
                bounds_match(full_bounds, streamed_bounds),
                "{definition}: {full_bounds:?} != {streamed_bounds:?}"
            );
            assert!(
                streamed
                    .assembly()
                    .part_bounds(streamed.part_id(definition).unwrap())
                    .unwrap()
                    .is_some()
            );
        }
        let placed = streamed.assembly().placed_parts().unwrap();
        assert_eq!(placed.len(), 2);
        let world_bounds = streamed.assembly().world_bounds().unwrap().unwrap();
        assert!((world_bounds.min - Point3::new(5., 0., 0.)).norm() < 1e-9);
        assert!((world_bounds.max - Point3::new(12., 5., 0.)).norm() < 1e-9);
    }

    #[test]
    fn reference_closure_excludes_unrelated_parts_and_unused_points() {
        let bytes = SELECTIVE.as_bytes();
        let step = read_step_assembly_stream(&mut &bytes[..], &Tolerances::spike()).unwrap();
        let layout = step.layout();
        let reps = layout.connected_representations(40);
        assert_eq!(reps, vec![40, 50]);
        let seeds: BTreeSet<u64> = reps.into_iter().collect();
        let mut adjacency = AdjacencyPass::default();
        run_pass(&mut &bytes[..], &mut adjacency).unwrap();
        adjacency.finish();
        let closure = adjacency.closure(&seeds);
        assert!(closure.contains(&5));
        assert!(closure.contains(&70));
        assert!(closure.contains(&1));
        assert!(!closure.contains(&60));
        assert!(!closure.contains(&105));
        assert!(!closure.contains(&150));
        assert!(!closure.contains(&9999));
        let mapped_layout = step.layout();
        let mapped_reps = mapped_layout.connected_representations(41);
        assert_eq!(mapped_reps, vec![41, 55]);
    }

    #[test]
    fn selective_geometry_uses_structure_units() {
        let fixture = SELECTIVE.replace(
            "#9=APPLICATION_PROTOCOL_DEFINITION('std','ad',2000,#8);\n",
            "#9=APPLICATION_PROTOCOL_DEFINITION('std','ad',2000,#8);\n\
#301=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#302=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#301);\n\
#304=( CONVERSION_BASED_UNIT('INCH',#302) LENGTH_UNIT() NAMED_UNIT(*) );\n\
#305=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n\
#306=( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );\n\
#307=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#304,#305,#306)) REPRESENTATION_CONTEXT('','3D') );\n",
        );
        let bytes = fixture.as_bytes();
        let tolerances = Tolerances::spike();
        let mut step = read_step_assembly_stream(&mut &bytes[..], &tolerances).unwrap();
        assert_eq!(
            step.load_definition_geometry_stream(&mut &bytes[..], 20, &tolerances)
                .unwrap(),
            1
        );
        let bounds = body_bounds(&step, 20).unwrap();
        assert!(
            bounds_match(bounds, [0., 0., 0., 50.8, 0., 0.]),
            "{bounds:?}"
        );
    }

    #[test]
    fn selective_geometry_handles_late_geometry_records() {
        let mut bytes = SELECTIVE.to_string();
        let geometry_start = bytes.find("#1=CARTESIAN_POINT").unwrap();
        let geometry_end = bytes.find("#150=REPRESENTATION_MAP").unwrap();
        let geometry = bytes[geometry_start..geometry_end].to_string();
        bytes.replace_range(geometry_start..geometry_end, "");
        let insert = bytes.rfind("ENDSEC;").unwrap();
        bytes.insert_str(insert, &geometry);
        let mut bytes = bytes.as_bytes();
        let tolerances = Tolerances::spike();
        let mut step = read_step_assembly_stream(&mut bytes, &tolerances).unwrap();
        assert_eq!(
            step.load_geometry_stream(&mut bytes, &tolerances).unwrap(),
            2
        );
        let a_bounds = body_bounds(&step, 20).unwrap();
        assert!(
            bounds_match(a_bounds, [0., 0., 0., 2., 0., 0.]),
            "{a_bounds:?}"
        );
    }

    #[test]
    fn selective_geometry_surfaces_parse_errors() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n";
        let mut step =
            read_step_assembly_stream(&mut &SELECTIVE.as_bytes()[..], &Tolerances::spike())
                .unwrap();
        let error = step
            .load_geometry_stream(&mut &text.as_bytes()[..], &Tolerances::spike())
            .unwrap_err();
        assert!(
            matches!(error, StepAssemblyStreamError::Step(_)),
            "{error:?}"
        );
    }
    #[test]
    fn geometry_index_reuses_adjacency_across_two_loads() {
        let bytes = SELECTIVE.as_bytes();
        let tolerances = Tolerances::spike();
        let mut source = ChunkedSource {
            bytes,
            chunk_size: 37,
            passes: 0,
        };
        let mut step = read_step_assembly_stream(&mut source, &tolerances).unwrap();
        assert_eq!(source.passes, 2);
        let index = StepGeometryIndex::build(&mut source).unwrap();
        assert_eq!(source.passes, 3);
        assert_eq!(
            index
                .load_definition_geometry(&mut step, &mut source, 20, &tolerances)
                .unwrap(),
            1
        );
        assert_eq!(source.passes, 4);
        let a_part = step.part_id(20).unwrap();
        let b_part = step.part_id(419).unwrap();
        assert!(step.assembly().part_bodies(a_part).unwrap().is_some());
        assert!(step.assembly().part_bodies(b_part).unwrap().is_none());
        assert_eq!(
            index
                .load_definition_geometry(&mut step, &mut source, 419, &tolerances)
                .unwrap(),
            1
        );
        assert_eq!(source.passes, 5);
        assert!(step.assembly().part_bodies(b_part).unwrap().is_some());
        let a = body_bounds(&step, 20).unwrap();
        let b = body_bounds(&step, 419).unwrap();
        assert!(bounds_match(a, [0., 0., 0., 2., 0., 0.]), "{a:?}");
        assert!(bounds_match(b, [5., 0., 0., 6., 0., 0.]), "{b:?}");

        let mut all = read_step_assembly_stream(&mut &bytes[..], &tolerances).unwrap();
        assert_eq!(
            index
                .load_geometry(&mut all, &mut &bytes[..], &tolerances)
                .unwrap(),
            2
        );
        assert!(all.assembly().part_bodies(a_part).unwrap().is_some());
        assert_eq!(
            all.assembly().part_bodies(a_part).unwrap().unwrap().len(),
            1
        );
        assert_eq!(
            all.assembly().part_bodies(b_part).unwrap().unwrap().len(),
            1
        );
    }
}
