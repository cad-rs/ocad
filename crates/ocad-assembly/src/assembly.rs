//! The assembly definition tree and its queries.

use std::collections::VecDeque;

use ocad_brep::Body;
use ocad_math::Similarity3;

use crate::bounds::Bounds;
use crate::error::AssemblyError;
use crate::ids::{DefinitionId, IdMap, InstanceId, Parent};
use crate::metadata::Metadata;

#[derive(Debug, Clone, Default)]
struct PartData {
    bodies: Option<Vec<Body>>,
    bounds: Option<Bounds>,
    tight_bounds: Option<Bounds>,
}

#[derive(Debug, Clone)]
enum DefinitionState {
    Part(Box<PartData>),
    Subassembly(Vec<InstanceId>),
}

/// One part or sub-assembly definition.
#[derive(Debug, Clone)]
pub struct Definition {
    metadata: Metadata,
    state: DefinitionState,
}

impl Definition {
    /// The definition's metadata.
    pub fn metadata(&self) -> &Metadata {
        &self.metadata
    }

    /// Whether this definition is a part prototype.
    pub fn is_part(&self) -> bool {
        matches!(self.state, DefinitionState::Part(_))
    }

    /// Whether this definition is a sub-assembly.
    pub fn is_subassembly(&self) -> bool {
        matches!(self.state, DefinitionState::Subassembly(_))
    }

    /// The part's loaded bodies, if the caller has attached them.
    pub fn bodies(&self) -> Option<&[Body]> {
        match &self.state {
            DefinitionState::Part(part) => part.bodies.as_deref(),
            DefinitionState::Subassembly(_) => None,
        }
    }

    /// The first loaded body of a part definition, if any.
    pub fn geometry(&self) -> Option<&Body> {
        self.bodies().and_then(|bodies| bodies.first())
    }

    /// The part's local-space bounding box, if the caller has attached it.
    pub fn bounds(&self) -> Option<Bounds> {
        match &self.state {
            DefinitionState::Part(part) => part.bounds,
            DefinitionState::Subassembly(_) => None,
        }
    }

    fn children(&self) -> Option<&[InstanceId]> {
        match &self.state {
            DefinitionState::Part(_) => None,
            DefinitionState::Subassembly(children) => Some(children),
        }
    }
}

/// One placed occurrence row: a definition reference, its transform and
/// optional occurrence-level metadata. Geometry is never stored here.
#[derive(Debug, Clone)]
pub struct Instance {
    definition: DefinitionId,
    parent: Parent,
    transform: Similarity3,
    visible: bool,
    metadata: Option<Box<Metadata>>,
}

impl Instance {
    /// The definition placed by this occurrence.
    pub fn definition(&self) -> DefinitionId {
        self.definition
    }

    /// The parent definition, or [`Parent::Root`] for a top-level occurrence.
    pub fn parent(&self) -> Parent {
        self.parent
    }

    /// The local transform from the definition's coordinates into the
    /// parent's coordinates.
    pub fn transform(&self) -> &Similarity3 {
        &self.transform
    }

    /// The occurrence's local visibility flag. Effective visibility also
    /// requires every ancestor to be visible; see [`PlacedInstance::visible`].
    pub fn visible(&self) -> bool {
        self.visible
    }

    /// Occurrence-level metadata overriding or adding to the definition's.
    pub fn metadata(&self) -> Option<&Metadata> {
        self.metadata.as_deref()
    }
}

/// One occurrence yielded by [`Assembly::visit_placed`].
#[derive(Debug, Clone, Copy)]
pub struct PlacedInstance<'a> {
    /// Sibling path from the assembly root to this occurrence.
    pub path: &'a [InstanceId],
    /// This occurrence's id.
    pub id: InstanceId,
    /// World placement of the occurrence.
    pub world: Similarity3,
    /// Effective visibility: this occurrence and every ancestor are visible.
    pub visible: bool,
    /// The occurrence row.
    pub instance: &'a Instance,
    /// The placed definition.
    pub definition: &'a Definition,
    /// Colour inherited from the outermost ancestor occurrence metadata,
    /// when an ancestor occurrence carries one.
    pub ancestor_colour: Option<[f64; 3]>,
    /// Default colour inherited from the nearest ancestor definition when the
    /// leaf metadata carries no colour of its own.
    pub ancestor_definition_colour: Option<[f64; 3]>,
}

impl PlacedInstance<'_> {
    /// The placed definition's id.
    pub fn definition_id(&self) -> DefinitionId {
        self.instance.definition()
    }

    /// Whether the placed definition is a leaf part.
    pub fn is_part(&self) -> bool {
        self.definition.is_part()
    }

    /// Occurrence metadata layered over the definition metadata, filled from
    /// the nearest ancestor definition colour when no own colour is set, and
    /// overridden by the outermost ancestor occurrence colour.
    pub fn effective_metadata(&self) -> Metadata {
        effective_metadata_for(
            self.instance,
            self.definition,
            self.ancestor_colour,
            self.ancestor_definition_colour,
        )
    }
}

/// Expanded occurrence counts for one live definition, computed over the
/// definition graph without expanding the occurrence tree.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DefinitionUsage {
    /// The counted definition.
    pub definition: DefinitionId,
    /// Total expanded occurrences of the definition (visible and hidden).
    pub occurrences: u64,
    /// Expanded occurrences whose effective visibility is true.
    pub visible_occurrences: u64,
}

/// A leaf part occurrence flattened to its world placement.
#[derive(Debug, Clone, PartialEq)]
pub struct PlacedPart {
    /// Sibling path from the assembly root to this occurrence.
    pub path: Vec<InstanceId>,
    /// The placed part definition.
    pub definition: DefinitionId,
    /// World placement of the part definition.
    pub world: Similarity3,
    /// Effective visibility: this occurrence and every ancestor are visible.
    pub visible: bool,
}

struct ResolvedPath {
    leaf: InstanceId,
    world: Similarity3,
    ancestor_colour: Option<[f64; 3]>,
    ancestor_definition_colour: Option<[f64; 3]>,
}

const SPATIAL_LOG_CAP: usize = 4096;

/// One spatial mutation recorded since the index revision.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SpatialEdit {
    Instance(InstanceId),
    DefinitionBounds(DefinitionId),
    Structural,
}

/// Assembly structure: shared part/sub-assembly definitions and their placed
/// occurrences.
///
/// Definitions live in a flat arena addressed by [`DefinitionId`], and
/// occurrences live in a flat arena addressed by [`InstanceId`]. A
/// sub-assembly definition owns an ordered child list of occurrence ids;
/// the assembly root owns the top-level occurrence list. Occurrences store
/// only a similarity transform and optional metadata, never geometry.
#[derive(Debug, Clone)]
pub struct Assembly {
    name: String,
    definitions: Vec<Option<Definition>>,
    instances: Vec<Option<Instance>>,
    roots: Vec<InstanceId>,
    live_definitions: usize,
    live_instances: usize,
    spatial_revision: u64,
    spatial_log: VecDeque<SpatialEdit>,
}

impl Assembly {
    /// An empty assembly with the given name.
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            definitions: Vec::new(),
            instances: Vec::new(),
            roots: Vec::new(),
            live_definitions: 0,
            live_instances: 0,
            spatial_revision: 0,
            spatial_log: VecDeque::new(),
        }
    }

    /// The assembly name.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Number of live definitions (parts and sub-assemblies).
    pub fn definition_count(&self) -> usize {
        self.live_definitions
    }

    /// Number of live occurrence rows.
    pub fn instance_count(&self) -> usize {
        self.live_instances
    }

    /// Monotonic revision of spatial facts: structure, transforms, effective
    /// visibility and part bounds.
    ///
    /// Metadata and body-only edits do not bump it, so spatial caches such
    /// as [`crate::SpatialIndex`] can skip unchanged updates.
    pub fn spatial_revision(&self) -> u64 {
        self.spatial_revision
    }

    fn touch_spatial(&mut self, edit: SpatialEdit) {
        self.spatial_revision = self.spatial_revision.wrapping_add(1);
        if self.spatial_log.len() == SPATIAL_LOG_CAP {
            self.spatial_log.pop_front();
        }
        self.spatial_log.push_back(edit);
    }

    pub(crate) fn spatial_log(&self) -> &VecDeque<SpatialEdit> {
        &self.spatial_log
    }

    /// Adds an empty part definition with the given metadata.
    pub fn add_part(&mut self, metadata: Metadata) -> Result<DefinitionId, AssemblyError> {
        self.push_definition(Definition {
            metadata,
            state: DefinitionState::Part(Box::default()),
        })
    }

    /// Adds an empty sub-assembly definition with the given metadata.
    pub fn add_subassembly(&mut self, metadata: Metadata) -> Result<DefinitionId, AssemblyError> {
        self.push_definition(Definition {
            metadata,
            state: DefinitionState::Subassembly(Vec::new()),
        })
    }

    fn push_definition(&mut self, definition: Definition) -> Result<DefinitionId, AssemblyError> {
        let index =
            u32::try_from(self.definitions.len()).map_err(|_| AssemblyError::IdSpaceExhausted)?;
        self.definitions.push(Some(definition));
        self.live_definitions += 1;
        Ok(DefinitionId(index))
    }

    /// A definition by id.
    pub fn definition(&self, id: DefinitionId) -> Result<&Definition, AssemblyError> {
        self.definitions
            .get(id.0 as usize)
            .and_then(Option::as_ref)
            .ok_or(AssemblyError::UnknownDefinition(id))
    }

    /// An occurrence by id.
    pub fn instance(&self, id: InstanceId) -> Result<&Instance, AssemblyError> {
        self.instances
            .get(id.0 as usize)
            .and_then(Option::as_ref)
            .ok_or(AssemblyError::UnknownInstance(id))
    }

    /// Top-level occurrences in insertion order.
    pub fn root_instances(&self) -> &[InstanceId] {
        &self.roots
    }

    /// Child occurrences of a definition in insertion order; empty for a
    /// part definition.
    pub fn children(&self, definition: DefinitionId) -> Result<&[InstanceId], AssemblyError> {
        let definition = self.definition(definition)?;
        Ok(definition.children().unwrap_or(&[]))
    }

    /// Places `definition` under `parent` with a local similarity transform.
    pub fn place(
        &mut self,
        parent: Parent,
        definition: DefinitionId,
        transform: Similarity3,
    ) -> Result<InstanceId, AssemblyError> {
        self.place_inner(parent, definition, transform, None)
    }

    /// Places `definition` under `parent` with occurrence metadata.
    pub fn place_with_metadata(
        &mut self,
        parent: Parent,
        definition: DefinitionId,
        transform: Similarity3,
        metadata: Metadata,
    ) -> Result<InstanceId, AssemblyError> {
        self.place_inner(parent, definition, transform, Some(metadata))
    }

    fn place_inner(
        &mut self,
        parent: Parent,
        definition: DefinitionId,
        transform: Similarity3,
        metadata: Option<Metadata>,
    ) -> Result<InstanceId, AssemblyError> {
        self.definition(definition)?;
        if let Parent::Definition(container) = parent {
            let container_definition = self.definition(container)?;
            if container_definition.is_part() {
                return Err(AssemblyError::NotSubassembly(container));
            }
            if container == definition || self.reaches(definition, container)? {
                return Err(AssemblyError::Cycle {
                    container,
                    definition,
                });
            }
        }
        let id = InstanceId(
            u32::try_from(self.instances.len()).map_err(|_| AssemblyError::IdSpaceExhausted)?,
        );
        self.instances.push(Some(Instance {
            definition,
            parent,
            transform,
            visible: true,
            metadata: metadata.map(Box::new),
        }));
        self.live_instances += 1;
        match parent {
            Parent::Root => self.roots.push(id),
            Parent::Definition(container) => {
                let Some(Some(container_definition)) =
                    self.definitions.get_mut(container.0 as usize)
                else {
                    return Err(AssemblyError::UnknownDefinition(container));
                };
                match &mut container_definition.state {
                    DefinitionState::Subassembly(children) => children.push(id),
                    DefinitionState::Part(_) => {
                        return Err(AssemblyError::NotSubassembly(container));
                    }
                }
            }
        }
        self.touch_spatial(SpatialEdit::Structural);
        Ok(id)
    }

    /// Whether `from` transitively contains `target` through occurrences of
    /// sub-assemblies. Iterative so deep imported hierarchies cannot exhaust
    /// the call stack.
    fn reaches(&self, from: DefinitionId, target: DefinitionId) -> Result<bool, AssemblyError> {
        if from == target {
            return Ok(true);
        }
        let mut seen = vec![false; self.definitions.len()];
        let mut stack = vec![from];
        while let Some(current) = stack.pop() {
            let Some(Some(definition)) = self.definitions.get(current.0 as usize) else {
                return Err(AssemblyError::UnknownDefinition(current));
            };
            if seen[current.0 as usize] {
                continue;
            }
            seen[current.0 as usize] = true;
            let DefinitionState::Subassembly(children) = &definition.state else {
                continue;
            };
            for &child_id in children {
                let child_definition = self.instance(child_id)?.definition();
                if child_definition == target {
                    return Ok(true);
                }
                stack.push(child_definition);
            }
        }
        Ok(false)
    }

    /// Attaches one body to a part definition. The body is stored once and
    /// shared by every occurrence of the definition.
    pub fn set_part_geometry(
        &mut self,
        definition: DefinitionId,
        body: Body,
    ) -> Result<(), AssemblyError> {
        self.set_part_bodies(definition, vec![body])
    }

    /// Attaches the bodies of a part definition. They are stored once and
    /// shared by every occurrence of the definition.
    pub fn set_part_bodies(
        &mut self,
        definition: DefinitionId,
        bodies: Vec<Body>,
    ) -> Result<(), AssemblyError> {
        let Some(Some(target)) = self.definitions.get_mut(definition.0 as usize) else {
            return Err(AssemblyError::UnknownDefinition(definition));
        };
        match &mut target.state {
            DefinitionState::Part(part) => {
                part.bodies = Some(bodies);
                part.tight_bounds = None;
                Ok(())
            }
            DefinitionState::Subassembly(_) => Err(AssemblyError::NotPart(definition)),
        }
    }

    /// Bodies attached to a part definition, if loaded.
    pub fn part_bodies(&self, definition: DefinitionId) -> Result<Option<&[Body]>, AssemblyError> {
        let target = self.definition(definition)?;
        match &target.state {
            DefinitionState::Part(part) => Ok(part.bodies.as_deref()),
            DefinitionState::Subassembly(_) => Err(AssemblyError::NotPart(definition)),
        }
    }

    /// First attached body of a part definition, if any.
    pub fn part_geometry(&self, definition: DefinitionId) -> Result<Option<&Body>, AssemblyError> {
        Ok(self
            .part_bodies(definition)?
            .and_then(|bodies| bodies.first()))
    }

    /// Attaches a local-space bounding box to a part definition.
    pub fn set_part_bounds(
        &mut self,
        definition: DefinitionId,
        bounds: Bounds,
    ) -> Result<(), AssemblyError> {
        if !bounds.is_valid() {
            return Err(AssemblyError::InvalidBounds);
        }
        let Some(Some(target)) = self.definitions.get_mut(definition.0 as usize) else {
            return Err(AssemblyError::UnknownDefinition(definition));
        };
        let edit = match &mut target.state {
            DefinitionState::Part(part) => {
                let edit = if part.bounds.is_some() {
                    SpatialEdit::DefinitionBounds(definition)
                } else {
                    SpatialEdit::Structural
                };
                part.bounds = Some(bounds);
                edit
            }
            DefinitionState::Subassembly(_) => return Err(AssemblyError::NotPart(definition)),
        };
        self.touch_spatial(edit);
        Ok(())
    }

    /// Local-space bounding box attached to a part definition, if any.
    pub fn part_bounds(&self, definition: DefinitionId) -> Result<Option<Bounds>, AssemblyError> {
        let target = self.definition(definition)?;
        match &target.state {
            DefinitionState::Part(part) => Ok(part.bounds),
            DefinitionState::Subassembly(_) => Err(AssemblyError::NotPart(definition)),
        }
    }

    /// Cached tight local bounding box previously computed from the part's
    /// loaded bodies, if any.
    pub fn part_tight_bounds(
        &self,
        definition: DefinitionId,
    ) -> Result<Option<Bounds>, AssemblyError> {
        let target = self.definition(definition)?;
        match &target.state {
            DefinitionState::Part(part) => Ok(part.tight_bounds),
            DefinitionState::Subassembly(_) => Err(AssemblyError::NotPart(definition)),
        }
    }

    /// Computes the tight local bounding box from the part's loaded bodies
    /// and caches it on the definition. The cache is cleared when the part's
    /// bodies are replaced or dropped.
    ///
    /// Fails with `BoundsUnavailable` when the part has no bodies, a body
    /// has no bounded geometry, or a carrier has no tight bound.
    pub fn set_part_tight_bounds_from_bodies(
        &mut self,
        definition: DefinitionId,
    ) -> Result<Bounds, AssemblyError> {
        if self.part_bodies(definition)?.is_none() {
            return Err(AssemblyError::BoundsUnavailable(definition));
        }
        let bounds = self.compute_part_tight_bounds(definition)?;
        let Some(Some(target)) = self.definitions.get_mut(definition.0 as usize) else {
            return Err(AssemblyError::UnknownDefinition(definition));
        };
        match &mut target.state {
            DefinitionState::Part(part) => {
                part.tight_bounds = Some(bounds);
                Ok(bounds)
            }
            DefinitionState::Subassembly(_) => Err(AssemblyError::NotPart(definition)),
        }
    }

    fn compute_part_tight_bounds(&self, definition: DefinitionId) -> Result<Bounds, AssemblyError> {
        let bounds = self
            .part_bodies(definition)?
            .into_iter()
            .flatten()
            .try_fold(None, |total: Option<Bounds>, body| {
                let body_bounds = ocad_topoalgo::body_bounds_tight(body)
                    .map(|bounds| Bounds::new(bounds.min, bounds.max))
                    .filter(Bounds::is_valid)
                    .ok_or(AssemblyError::BoundsUnavailable(definition))?;
                Ok::<_, AssemblyError>(Some(match total {
                    Some(current) => current.union(&body_bounds),
                    None => body_bounds,
                }))
            })?
            .ok_or(AssemblyError::BoundsUnavailable(definition))?;
        Ok(bounds)
    }

    /// Computes a conservative local bounding box from the part's loaded
    /// bodies and attaches it. Returns the attached box.
    ///
    /// Fails with `BoundsUnavailable` when the part has no bodies, a body
    /// has no bounded geometry, or a carrier has no conservative bound.
    pub fn set_part_bounds_from_bodies(
        &mut self,
        definition: DefinitionId,
    ) -> Result<Bounds, AssemblyError> {
        let bounds = self
            .part_bodies(definition)?
            .into_iter()
            .flatten()
            .try_fold(None, |total: Option<Bounds>, body| {
                let body_bounds = ocad_topoalgo::body_bounds(body)
                    .map(|bounds| Bounds::new(bounds.min, bounds.max))
                    .filter(Bounds::is_valid)
                    .ok_or(AssemblyError::BoundsUnavailable(definition))?;
                Ok::<_, AssemblyError>(Some(match total {
                    Some(current) => current.union(&body_bounds),
                    None => body_bounds,
                }))
            })?
            .ok_or(AssemblyError::BoundsUnavailable(definition))?;
        self.set_part_bounds(definition, bounds)?;
        Ok(bounds)
    }

    /// Replaces an occurrence's local transform.
    pub fn set_instance_transform(
        &mut self,
        instance: InstanceId,
        transform: Similarity3,
    ) -> Result<(), AssemblyError> {
        {
            let Some(Some(row)) = self.instances.get_mut(instance.0 as usize) else {
                return Err(AssemblyError::UnknownInstance(instance));
            };
            row.transform = transform;
        }
        self.touch_spatial(SpatialEdit::Instance(instance));
        Ok(())
    }

    /// Shows or hides an occurrence and its descendants.
    pub fn set_instance_visible(
        &mut self,
        instance: InstanceId,
        visible: bool,
    ) -> Result<(), AssemblyError> {
        {
            let Some(Some(row)) = self.instances.get_mut(instance.0 as usize) else {
                return Err(AssemblyError::UnknownInstance(instance));
            };
            row.visible = visible;
        }
        self.touch_spatial(SpatialEdit::Instance(instance));
        Ok(())
    }

    /// Replaces or clears an occurrence's metadata.
    pub fn set_instance_metadata(
        &mut self,
        instance: InstanceId,
        metadata: Option<Metadata>,
    ) -> Result<(), AssemblyError> {
        let Some(Some(row)) = self.instances.get_mut(instance.0 as usize) else {
            return Err(AssemblyError::UnknownInstance(instance));
        };
        row.metadata = metadata.map(Box::new);
        Ok(())
    }

    /// Replaces a definition's metadata.
    pub fn set_definition_metadata(
        &mut self,
        definition: DefinitionId,
        metadata: Metadata,
    ) -> Result<(), AssemblyError> {
        let Some(Some(target)) = self.definitions.get_mut(definition.0 as usize) else {
            return Err(AssemblyError::UnknownDefinition(definition));
        };
        target.metadata = metadata;
        Ok(())
    }

    /// Drops the attached bodies of a part definition while keeping its
    /// bounds and metadata.
    pub fn clear_part_bodies(&mut self, definition: DefinitionId) -> Result<(), AssemblyError> {
        let Some(Some(target)) = self.definitions.get_mut(definition.0 as usize) else {
            return Err(AssemblyError::UnknownDefinition(definition));
        };
        match &mut target.state {
            DefinitionState::Part(part) => {
                part.bodies = None;
                part.tight_bounds = None;
                Ok(())
            }
            DefinitionState::Subassembly(_) => Err(AssemblyError::NotPart(definition)),
        }
    }

    /// Removes one occurrence from the definition or root that owns it.
    /// The id is retired and never reused; sibling order of the remaining
    /// occurrences is preserved. The placed definition itself stays alive.
    pub fn remove_instance(&mut self, instance: InstanceId) -> Result<(), AssemblyError> {
        let Some(Some(row)) = self.instances.get(instance.0 as usize) else {
            return Err(AssemblyError::UnknownInstance(instance));
        };
        let parent = row.parent;
        self.detach_instance(instance, parent);
        if let Some(slot) = self.instances.get_mut(instance.0 as usize) {
            *slot = None;
        }
        self.live_instances = self.live_instances.saturating_sub(1);
        self.touch_spatial(SpatialEdit::Structural);
        Ok(())
    }

    fn detach_instance(&mut self, instance: InstanceId, parent: Parent) {
        match parent {
            Parent::Root => self.roots.retain(|&id| id != instance),
            Parent::Definition(container) => {
                if let Some(Some(definition)) = self.definitions.get_mut(container.0 as usize)
                    && let DefinitionState::Subassembly(children) = &mut definition.state
                {
                    children.retain(|&id| id != instance);
                }
            }
        }
    }

    fn attach_instance(&mut self, instance: InstanceId, parent: Parent, index: usize) {
        match parent {
            Parent::Root => {
                let at = index.min(self.roots.len());
                self.roots.insert(at, instance);
            }
            Parent::Definition(container) => {
                if let Some(Some(definition)) = self.definitions.get_mut(container.0 as usize)
                    && let DefinitionState::Subassembly(children) = &mut definition.state
                {
                    let at = index.min(children.len());
                    children.insert(at, instance);
                }
            }
        }
    }

    /// Moves an occurrence to `parent` at `index` among its new siblings
    /// (clamped to the destination length), preserving the occurrence id.
    /// Refuses a move that would make a definition contain itself.
    pub fn move_instance(
        &mut self,
        instance: InstanceId,
        parent: Parent,
        index: usize,
    ) -> Result<(), AssemblyError> {
        let Some(Some(row)) = self.instances.get(instance.0 as usize) else {
            return Err(AssemblyError::UnknownInstance(instance));
        };
        let old_parent = row.parent;
        let definition = row.definition;
        self.definition(definition)?;
        if let Parent::Definition(container) = parent {
            let container_definition = self.definition(container)?;
            if container_definition.is_part() {
                return Err(AssemblyError::NotSubassembly(container));
            }
            if container == definition || self.reaches(definition, container)? {
                return Err(AssemblyError::Cycle {
                    container,
                    definition,
                });
            }
        }
        self.detach_instance(instance, old_parent);
        self.attach_instance(instance, parent, index);
        if let Some(Some(row)) = self.instances.get_mut(instance.0 as usize) {
            row.parent = parent;
        }
        self.touch_spatial(SpatialEdit::Structural);
        Ok(())
    }

    /// Moves an occurrence to the end of another parent, preserving its id.
    pub fn reparent_instance(
        &mut self,
        instance: InstanceId,
        parent: Parent,
    ) -> Result<(), AssemblyError> {
        self.move_instance(instance, parent, usize::MAX)
    }

    /// Reorders an occurrence within its current parent, preserving its id.
    pub fn reorder_instance(
        &mut self,
        instance: InstanceId,
        index: usize,
    ) -> Result<(), AssemblyError> {
        let Some(Some(row)) = self.instances.get(instance.0 as usize) else {
            return Err(AssemblyError::UnknownInstance(instance));
        };
        let parent = row.parent;
        self.move_instance(instance, parent, index)
    }

    /// Removes tombstoned definition and occurrence slots, reassigning dense
    /// ids in surviving order. Old ids are no longer valid; the returned
    /// [`IdMap`] translates every previously live id.
    pub fn compact(&mut self) -> IdMap {
        use std::collections::BTreeMap;
        let old_definitions = std::mem::take(&mut self.definitions);
        let old_instances = std::mem::take(&mut self.instances);
        let mut definition_map: BTreeMap<DefinitionId, DefinitionId> = BTreeMap::new();
        let mut instance_map: BTreeMap<InstanceId, InstanceId> = BTreeMap::new();
        let mut new_definitions = Vec::with_capacity(self.live_definitions);
        for (old_index, slot) in old_definitions.into_iter().enumerate() {
            if let Some(definition) = slot {
                let old_id = DefinitionId(old_index as u32);
                let new_id = DefinitionId(new_definitions.len() as u32);
                definition_map.insert(old_id, new_id);
                new_definitions.push(Some(definition));
            }
        }
        let mut new_instances = Vec::with_capacity(self.live_instances);
        for (old_index, slot) in old_instances.into_iter().enumerate() {
            if let Some(mut instance) = slot {
                let new_id = InstanceId(new_instances.len() as u32);
                instance_map.insert(InstanceId(old_index as u32), new_id);
                if let Some(&mapped) = definition_map.get(&instance.definition) {
                    instance.definition = mapped;
                }
                if let Parent::Definition(container) = instance.parent
                    && let Some(&mapped) = definition_map.get(&container)
                {
                    instance.parent = Parent::Definition(mapped);
                }
                new_instances.push(Some(instance));
            }
        }
        for definition in new_definitions.iter_mut().flatten() {
            if let DefinitionState::Subassembly(children) = &mut definition.state {
                let mapped: Vec<InstanceId> = children
                    .iter()
                    .filter_map(|child| instance_map.get(child).copied())
                    .collect();
                *children = mapped;
            }
        }
        self.roots = self
            .roots
            .iter()
            .filter_map(|root| instance_map.get(root).copied())
            .collect();
        self.definitions = new_definitions;
        self.instances = new_instances;
        self.touch_spatial(SpatialEdit::Structural);
        IdMap::from_maps(definition_map, instance_map)
    }

    /// Removes a definition that no live occurrence references. Child
    /// occurrences owned by a removed sub-assembly are removed with it; the
    /// definitions they pointed to stay alive. The id is retired and never
    /// reused.
    pub fn remove_definition(&mut self, definition: DefinitionId) -> Result<(), AssemblyError> {
        let children = {
            let target = self.definition(definition)?;
            if self
                .instances
                .iter()
                .flatten()
                .any(|row| row.definition == definition)
            {
                return Err(AssemblyError::DefinitionInUse(definition));
            }
            target
                .children()
                .map(|children| children.to_vec())
                .unwrap_or_default()
        };
        for child in children {
            self.remove_instance(child)?;
        }
        if let Some(slot) = self.definitions.get_mut(definition.0 as usize) {
            *slot = None;
        }
        self.live_definitions = self.live_definitions.saturating_sub(1);
        self.touch_spatial(SpatialEdit::Structural);
        Ok(())
    }

    /// Composed world transform of an occurrence path, from the root down.
    pub fn world_transform(&self, path: &[InstanceId]) -> Result<Similarity3, AssemblyError> {
        Ok(self.resolve_path(path)?.world)
    }

    /// Effective metadata of the leaf occurrence named by `path`:
    /// occurrence metadata layered over the placed definition's metadata,
    /// filled from the nearest ancestor definition colour when the leaf has
    /// no colour, and overridden by the outermost ancestor occurrence colour.
    pub fn effective_metadata(&self, path: &[InstanceId]) -> Result<Metadata, AssemblyError> {
        let resolved = self.resolve_path(path)?;
        let leaf = self.instance(resolved.leaf)?;
        let definition = self.definition(leaf.definition())?;
        Ok(effective_metadata_for(
            leaf,
            definition,
            resolved.ancestor_colour,
            resolved.ancestor_definition_colour,
        ))
    }

    fn resolve_path(&self, path: &[InstanceId]) -> Result<ResolvedPath, AssemblyError> {
        let Some((first, rest)) = path.split_first() else {
            return Err(AssemblyError::InvalidPath);
        };
        let mut previous = self.instance(*first)?;
        if previous.parent() != Parent::Root {
            return Err(AssemblyError::InvalidPath);
        }
        let mut world = *previous.transform();
        let mut previous_definition = previous.definition();
        let mut leaf = *first;
        let mut ancestor_colour = None;
        let mut ancestor_definition_colour = None;
        for &id in rest {
            if ancestor_colour.is_none() {
                ancestor_colour = previous.metadata().and_then(|metadata| metadata.colour);
            }
            let row = self.instance(id)?;
            if row.parent() != Parent::Definition(previous_definition) {
                return Err(AssemblyError::InvalidPath);
            }
            let parent_definition = self.definition(previous_definition)?;
            if parent_definition.is_part() {
                return Err(AssemblyError::InvalidPath);
            }
            if let Some(colour) = parent_definition.metadata().colour {
                ancestor_definition_colour = Some(colour);
            }
            world = world.compose(row.transform());
            previous_definition = row.definition();
            previous = row;
            leaf = id;
        }
        Ok(ResolvedPath {
            leaf,
            world,
            ancestor_colour,
            ancestor_definition_colour,
        })
    }

    /// Visits every placed occurrence in pre-order, root first and siblings
    /// in insertion order, using an explicit stack. `world` is composed on
    /// the way down.
    pub fn visit_placed(
        &self,
        mut visit: impl FnMut(PlacedInstance<'_>),
    ) -> Result<(), AssemblyError> {
        enum Step {
            Enter(
                InstanceId,
                Similarity3,
                bool,
                Option<[f64; 3]>,
                Option<[f64; 3]>,
            ),
            Exit,
        }
        let mut stack: Vec<Step> = Vec::new();
        for &root in self.roots.iter().rev() {
            let row = self.instance(root)?;
            stack.push(Step::Enter(root, *row.transform(), true, None, None));
        }
        let mut path: Vec<InstanceId> = Vec::new();
        let max_depth = self.live_definitions.saturating_add(1);
        while let Some(step) = stack.pop() {
            match step {
                Step::Exit => {
                    path.pop();
                }
                Step::Enter(
                    id,
                    world,
                    ancestors_visible,
                    ancestor_colour,
                    ancestor_definition_colour,
                ) => {
                    let instance = self.instance(id)?;
                    let definition = self.definition(instance.definition())?;
                    let visible = ancestors_visible && instance.visible();
                    path.push(id);
                    if path.len() > max_depth {
                        return Err(AssemblyError::DepthExceeded);
                    }
                    visit(PlacedInstance {
                        path: &path,
                        id,
                        world,
                        visible,
                        instance,
                        definition,
                        ancestor_colour,
                        ancestor_definition_colour,
                    });
                    if let DefinitionState::Subassembly(children) = &definition.state {
                        let child_colour = ancestor_colour
                            .or_else(|| instance.metadata().and_then(|metadata| metadata.colour));
                        let child_definition_colour =
                            definition.metadata().colour.or(ancestor_definition_colour);
                        stack.push(Step::Exit);
                        for &child_id in children.iter().rev() {
                            let child = self.instance(child_id)?;
                            let child_world = world.compose(child.transform());
                            stack.push(Step::Enter(
                                child_id,
                                child_world,
                                visible,
                                child_colour,
                                child_definition_colour,
                            ));
                        }
                    } else {
                        path.pop();
                    }
                }
            }
        }
        Ok(())
    }

    /// Every leaf part occurrence with its world placement and effective
    /// visibility, pre-order. Convenience for small queries and tests; large
    /// queries should use [`Assembly::visit_placed`] or [`crate::SpatialIndex`]
    /// instead of materialising the expansion.
    pub fn placed_parts(&self) -> Result<Vec<PlacedPart>, AssemblyError> {
        self.collect_parts(false)
    }

    /// Every effectively visible leaf part occurrence, pre-order.
    pub fn visible_parts(&self) -> Result<Vec<PlacedPart>, AssemblyError> {
        self.collect_parts(true)
    }

    fn collect_parts(&self, visible_only: bool) -> Result<Vec<PlacedPart>, AssemblyError> {
        let mut out = Vec::new();
        self.visit_placed(|placed| {
            if placed.definition.is_part() && (!visible_only || placed.visible) {
                out.push(PlacedPart {
                    path: placed.path.to_vec(),
                    definition: placed.instance.definition(),
                    world: placed.world,
                    visible: placed.visible,
                });
            }
        })?;
        Ok(out)
    }

    /// Expanded occurrence counts for each reachable definition, in the
    /// order definitions first appear in the expanded pre-order tree.
    ///
    /// Counts are computed by dynamic programming over the definition graph
    /// (one pass over stored definition and occurrence rows), so a shared
    /// sub-assembly placed many times is not expanded. Effective visibility
    /// follows the same ancestor-AND rule as [`Assembly::visit_placed`].
    /// Definitions not reachable from any root occurrence are omitted.
    pub fn definition_usage(&self) -> Result<Vec<DefinitionUsage>, AssemblyError> {
        let len = self.definitions.len();
        let mut totals = vec![0u64; len];
        let mut visible = vec![0u64; len];
        let mut incoming = vec![0usize; len];
        for definition in self.definitions.iter().flatten() {
            let Some(children) = definition.children() else {
                continue;
            };
            for child in self.unique_child_indices(children)? {
                incoming[child] += 1;
            }
        }
        for &root in &self.roots {
            let row = self.instance(root)?;
            let index = row.definition().0 as usize;
            add_count(&mut totals[index], 1)?;
            if row.visible() {
                add_count(&mut visible[index], 1)?;
            }
        }
        let mut queue: VecDeque<usize> = (0..len)
            .filter(|&index| self.definitions[index].is_some() && incoming[index] == 0)
            .collect();
        let mut processed = 0usize;
        while let Some(index) = queue.pop_front() {
            processed += 1;
            let definition = self.definition(DefinitionId(index as u32))?;
            let Some(children) = definition.children() else {
                continue;
            };
            let parent_total = totals[index];
            let parent_visible = visible[index];
            for &child_id in children {
                let child = self.instance(child_id)?;
                let child_index = child.definition().0 as usize;
                add_count(&mut totals[child_index], parent_total)?;
                if child.visible() {
                    add_count(&mut visible[child_index], parent_visible)?;
                }
            }
            for child in self.unique_child_indices(children)? {
                incoming[child] -= 1;
                if incoming[child] == 0 {
                    queue.push_back(child);
                }
            }
        }
        if processed != self.live_definitions {
            return Err(AssemblyError::DepthExceeded);
        }
        Ok(self
            .first_appearance_order()?
            .into_iter()
            .filter_map(|definition| {
                let index = definition.0 as usize;
                (totals[index] > 0).then_some(DefinitionUsage {
                    definition,
                    occurrences: totals[index],
                    visible_occurrences: visible[index],
                })
            })
            .collect())
    }

    fn unique_child_indices(&self, children: &[InstanceId]) -> Result<Vec<usize>, AssemblyError> {
        let mut indices = Vec::with_capacity(children.len());
        for &child_id in children {
            indices.push(self.instance(child_id)?.definition().0 as usize);
        }
        indices.sort_unstable();
        indices.dedup();
        Ok(indices)
    }

    fn first_appearance_order(&self) -> Result<Vec<DefinitionId>, AssemblyError> {
        let mut seen = vec![false; self.definitions.len()];
        let mut order = Vec::new();
        let mut stack = Vec::new();
        for &root in self.roots.iter().rev() {
            stack.push(self.instance(root)?.definition());
        }
        while let Some(definition) = stack.pop() {
            let index = definition.0 as usize;
            if seen[index] {
                continue;
            }
            seen[index] = true;
            order.push(definition);
            if let Some(children) = self.definition(definition)?.children() {
                for &child_id in children.iter().rev() {
                    stack.push(self.instance(child_id)?.definition());
                }
            }
        }
        Ok(order)
    }

    /// Conservative world-space box around every placed part that has a
    /// local bounding box attached. Returns `None` when no placed part has
    /// bounds.
    pub fn world_bounds(&self) -> Result<Option<Bounds>, AssemblyError> {
        self.merged_world_bounds(false)
    }

    /// Conservative world-space box around every effectively visible placed
    /// part that has a local bounding box attached. Returns `None` when no
    /// visible placed part has bounds.
    pub fn visible_world_bounds(&self) -> Result<Option<Bounds>, AssemblyError> {
        self.merged_world_bounds(true)
    }

    fn merged_world_bounds(&self, visible_only: bool) -> Result<Option<Bounds>, AssemblyError> {
        let mut total: Option<Bounds> = None;
        self.visit_placed(|placed| {
            if visible_only && !placed.visible {
                return;
            }
            let Some(local) = placed.definition.bounds() else {
                return;
            };
            let world = local.transformed(&placed.world);
            total = Some(match total {
                Some(current) => current.union(&world),
                None => world,
            });
        })?;
        Ok(total)
    }
}

fn effective_metadata_for(
    instance: &Instance,
    definition: &Definition,
    ancestor_colour: Option<[f64; 3]>,
    ancestor_definition_colour: Option<[f64; 3]>,
) -> Metadata {
    let mut metadata = match instance.metadata() {
        Some(override_metadata) => override_metadata.overlay(definition.metadata()),
        None => definition.metadata().clone(),
    };
    if metadata.colour.is_none() {
        metadata.colour = ancestor_definition_colour;
    }
    if let Some(colour) = ancestor_colour {
        metadata.colour = Some(colour);
    }
    metadata
}

fn add_count(target: &mut u64, amount: u64) -> Result<(), AssemblyError> {
    *target = target
        .checked_add(amount)
        .ok_or(AssemblyError::CountOverflow)?;
    Ok(())
}
