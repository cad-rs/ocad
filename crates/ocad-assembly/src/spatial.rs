//! A flat-array bounding-volume hierarchy over placed part occurrences.

use nalgebra::{Point3, Vector3};

use crate::assembly::Assembly;
use crate::bounds::Bounds;
use crate::error::AssemblyError;
use crate::ids::{DefinitionId, InstanceId};

/// A half-space plane of a view frustum: `normal · p + offset >= 0` is
/// inside. The normal need not be unit length.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrustumPlane {
    /// Inward-facing normal.
    pub normal: Vector3<f64>,
    /// Plane offset.
    pub offset: f64,
}

impl FrustumPlane {
    /// Builds a plane from an inward normal and an offset.
    pub fn new(normal: Vector3<f64>, offset: f64) -> Self {
        Self { normal, offset }
    }

    fn signed_distance(&self, point: Point3<f64>) -> f64 {
        self.normal.dot(&point.coords) + self.offset
    }
}

/// Six inward-facing planes of a frustum.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frustum {
    /// The six frustum planes.
    pub planes: [FrustumPlane; 6],
}

impl Frustum {
    /// Builds a frustum from six inward-facing planes.
    pub fn new(planes: [FrustumPlane; 6]) -> Self {
        Self { planes }
    }

    fn intersects_bounds(&self, bounds: &Bounds) -> bool {
        for plane in &self.planes {
            // The support point of an AABB in the normal direction is the
            // corner picking each axis endpoint by the normal's sign.
            let support = Point3::new(
                if plane.normal.x >= 0.0 {
                    bounds.max.x
                } else {
                    bounds.min.x
                },
                if plane.normal.y >= 0.0 {
                    bounds.max.y
                } else {
                    bounds.min.y
                },
                if plane.normal.z >= 0.0 {
                    bounds.max.z
                } else {
                    bounds.min.z
                },
            );
            if plane.signed_distance(support) < 0.0 {
                return false;
            }
        }
        true
    }
}

/// Outcome of [`SpatialIndex::update`] against an edited assembly.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IndexUpdate {
    /// Geometry, transforms and structure still match the index.
    UpToDate,
    /// The same entries kept their paths and definitions, but transforms,
    /// local bounds or visibility changed; node boxes and visible counts were
    /// updated in place.
    Refitted,
    /// Entry count, order, paths or definitions changed; the tree was rebuilt.
    Rebuilt,
}

/// One primitive returned by a ray query.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RayHit {
    /// Entry index in the spatial index.
    pub index: usize,
    /// Ray parameter at which the box is first entered; `0.0` when the ray
    /// starts inside the box.
    pub t_enter: f64,
}

/// A placed part occurrence recorded in the spatial index.
#[derive(Debug, Clone, Copy)]
pub struct SpatialInstance<'a> {
    /// World-space conservative bounds of the placed part.
    pub bounds: Bounds,
    /// The placed part definition.
    pub definition: DefinitionId,
    /// Sibling path from the assembly root to this occurrence.
    pub path: &'a [InstanceId],
    /// Effective visibility of this occurrence in the indexed assembly.
    pub visible: bool,
}

#[derive(Debug, Clone, Copy)]
struct Entry {
    bounds: Bounds,
    definition: DefinitionId,
    path_start: u32,
    path_len: u32,
    visible: bool,
}

#[derive(Debug, Clone, Copy)]
enum NodeKind {
    Leaf { start: u32, count: u32 },
    Inner { left: u32, right: u32 },
}

#[derive(Debug, Clone, Copy)]
struct Node {
    bounds: Bounds,
    visible_count: u32,
    kind: NodeKind,
}

const LEAF_SIZE: usize = 4;

/// Flat-array bounding-volume hierarchy over placed parts of an [`Assembly`]
/// that have a local bounding box attached.
///
/// Hidden occurrences stay in the tree with a visibility flag, so showing or
/// hiding parts updates flags and node counts in place instead of rebuilding
/// the hierarchy. Queries only return effectively visible entries, so
/// culling and picking never observe invisible geometry.
///
/// The tree is built by recursively splitting the entries at the median
/// centre along the longest centre-extent axis, with at most [`LEAF_SIZE`]
/// entries per leaf. All tree walks use explicit stacks, and query results
/// are deterministic: box/frustum results are sorted by entry index and ray
/// hits by `t_enter` then entry index.
#[derive(Debug, Clone, Default)]
pub struct SpatialIndex {
    entries: Vec<Entry>,
    path_ids: Vec<InstanceId>,
    order: Vec<u32>,
    nodes: Vec<Node>,
    visible_bounds: Option<Bounds>,
    revision: u64,
}

impl SpatialIndex {
    /// Builds an index from every placed part occurrence with bounds,
    /// visible or hidden. Occurrences whose part has no local bounds are
    /// skipped.
    pub fn build(assembly: &Assembly) -> Result<Self, AssemblyError> {
        let (entries, path_ids) = collect_entries(assembly)?;
        let (order, nodes) = build_tree(&entries)?;
        let visible_bounds = compute_visible_bounds(&entries);
        Ok(Self {
            entries,
            path_ids,
            order,
            nodes,
            visible_bounds,
            revision: assembly.spatial_revision(),
        })
    }

    /// Updates the index after assembly edits.
    ///
    /// When the indexed entries still have the same definitions, paths and
    /// order, world bounds and visibility flags are updated and tree boxes
    /// and visible counts are refreshed bottom-up without re-sorting.
    /// Otherwise (an instance or a bounded part was added/removed, or
    /// traversal order changed) the index is rebuilt from scratch.
    pub fn update(&mut self, assembly: &Assembly) -> Result<IndexUpdate, AssemblyError> {
        let revision = assembly.spatial_revision();
        if revision == self.revision {
            return Ok(IndexUpdate::UpToDate);
        }
        let (entries, path_ids) = collect_entries(assembly)?;
        let same_structure = entries.len() == self.entries.len()
            && path_ids == self.path_ids
            && entries.iter().zip(&self.entries).all(|(new, old)| {
                new.definition == old.definition
                    && new.path_start == old.path_start
                    && new.path_len == old.path_len
            });
        if same_structure {
            let changed = entries
                .iter()
                .zip(&self.entries)
                .any(|(new, old)| new.bounds != old.bounds || new.visible != old.visible);
            if !changed {
                self.revision = revision;
                return Ok(IndexUpdate::UpToDate);
            }
            for (old, new) in self.entries.iter_mut().zip(entries) {
                old.bounds = new.bounds;
                old.visible = new.visible;
            }
            self.visible_bounds = compute_visible_bounds(&self.entries);
            refresh_nodes(&mut self.nodes, &self.entries, &self.order);
            self.revision = revision;
            return Ok(IndexUpdate::Refitted);
        }
        let (order, nodes) = build_tree(&entries)?;
        self.visible_bounds = compute_visible_bounds(&entries);
        self.entries = entries;
        self.path_ids = path_ids;
        self.order = order;
        self.nodes = nodes;
        self.revision = revision;
        Ok(IndexUpdate::Rebuilt)
    }

    /// Number of indexed placed part occurrences, visible or hidden.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Whether the index has no placed part occurrences.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Number of effectively visible indexed occurrences.
    pub fn visible_len(&self) -> usize {
        self.nodes
            .first()
            .map_or(0, |node| node.visible_count as usize)
    }

    /// Conservative world bounds of all indexed entries.
    pub fn bounds(&self) -> Option<Bounds> {
        self.nodes.first().map(|node| node.bounds)
    }

    /// Conservative world bounds of the effectively visible indexed entries.
    pub fn visible_bounds(&self) -> Option<Bounds> {
        self.visible_bounds
    }

    /// View of an entry by index.
    pub fn instance(&self, index: usize) -> Option<SpatialInstance<'_>> {
        let entry = self.entries.get(index)?;
        let start = entry.path_start as usize;
        let len = entry.path_len as usize;
        let path = self.path_ids.get(start..start.checked_add(len)?)?;
        Some(SpatialInstance {
            bounds: entry.bounds,
            definition: entry.definition,
            path,
            visible: entry.visible,
        })
    }

    /// Indices of entries whose boxes intersect `query`.
    pub fn query_bounds(&self, query: &Bounds) -> Vec<usize> {
        let mut out = Vec::new();
        self.query_bounds_into(query, &mut out);
        out
    }

    /// Appends indices of entries whose boxes intersect `query` to `out`
    /// (which is cleared first).
    pub fn query_bounds_into(&self, query: &Bounds, out: &mut Vec<usize>) {
        out.clear();
        self.visit_candidates(
            |bounds| bounds.intersects(query),
            |index, entry| {
                if entry.bounds.intersects(query) {
                    out.push(index as usize);
                }
            },
        );
        out.sort_unstable();
    }

    /// Indices of entries whose boxes are not rejected by any frustum
    /// plane. The test is conservative: an entry may still lie outside the
    /// frustum, but an entry that intersects the frustum is never rejected.
    pub fn query_frustum(&self, frustum: &Frustum) -> Vec<usize> {
        let mut out = Vec::new();
        self.query_frustum_into(frustum, &mut out);
        out
    }

    /// Appends indices of entries not rejected by `frustum` to `out`
    /// (cleared first).
    pub fn query_frustum_into(&self, frustum: &Frustum, out: &mut Vec<usize>) {
        out.clear();
        self.visit_candidates(
            |bounds| frustum.intersects_bounds(bounds),
            |index, entry| {
                if frustum.intersects_bounds(&entry.bounds) {
                    out.push(index as usize);
                }
            },
        );
        out.sort_unstable();
    }

    /// Indices of entries whose boxes the positive ray meets, ordered by
    /// `t_enter` then entry index. `direction` need not be unit length; a
    /// zero or non-finite direction returns no hits.
    pub fn query_ray(&self, origin: Point3<f64>, direction: Vector3<f64>) -> Vec<RayHit> {
        let mut out = Vec::new();
        self.query_ray_into(origin, direction, &mut out);
        out
    }

    /// Replaces `out` with entries whose boxes the positive ray meets,
    /// ordered by `t_enter` then entry index. Reuses the buffer allocation
    /// across repeated queries; degenerate input clears `out`.
    pub fn query_ray_into(
        &self,
        origin: Point3<f64>,
        direction: Vector3<f64>,
        out: &mut Vec<RayHit>,
    ) {
        out.clear();
        if !ray_is_valid(origin, direction) {
            return;
        }
        self.visit_candidates(
            |bounds| ray_bounds(*bounds, origin, direction).is_some(),
            |index, entry| {
                if let Some(t_enter) = ray_bounds(entry.bounds, origin, direction) {
                    out.push(RayHit {
                        index: index as usize,
                        t_enter,
                    });
                }
            },
        );
        out.sort_unstable_by(|a, b| {
            a.t_enter
                .total_cmp(&b.t_enter)
                .then_with(|| a.index.cmp(&b.index))
        });
    }

    fn visit_candidates(
        &self,
        mut descend: impl FnMut(&Bounds) -> bool,
        mut visit: impl FnMut(u32, &Entry),
    ) {
        let mut stack = vec![0u32];
        while let Some(node_index) = stack.pop() {
            let Some(node) = self.nodes.get(node_index as usize) else {
                continue;
            };
            if node.visible_count == 0 || !descend(&node.bounds) {
                continue;
            }
            match node.kind {
                NodeKind::Leaf { start, count } => {
                    let Some(slice) = leaf_slice(&self.order, start, count) else {
                        continue;
                    };
                    for &entry_index in slice {
                        if let Some(entry) = self.entries.get(entry_index as usize)
                            && entry.visible
                        {
                            visit(entry_index, entry);
                        }
                    }
                }
                NodeKind::Inner { left, right } => {
                    stack.push(left);
                    stack.push(right);
                }
            }
        }
    }
}

fn leaf_slice(order: &[u32], start: u32, count: u32) -> Option<&[u32]> {
    let begin = start as usize;
    order.get(begin..begin.checked_add(count as usize)?)
}

fn collect_entries(assembly: &Assembly) -> Result<(Vec<Entry>, Vec<InstanceId>), AssemblyError> {
    let mut entries = Vec::new();
    let mut path_ids = Vec::new();
    let mut overflow = false;
    assembly.visit_placed(|placed| {
        if !placed.definition.is_part() {
            return;
        }
        let Some(local) = placed.definition.bounds().filter(Bounds::is_valid) else {
            return;
        };
        let world = local.transformed(&placed.world);
        if !world.is_valid() {
            return;
        }
        let start = path_ids.len();
        let (Ok(path_start), Ok(path_len)) =
            (u32::try_from(start), u32::try_from(placed.path.len()))
        else {
            overflow = true;
            return;
        };
        path_ids.extend_from_slice(placed.path);
        entries.push(Entry {
            bounds: world,
            definition: placed.instance.definition(),
            path_start,
            path_len,
            visible: placed.visible,
        });
    })?;
    if overflow || entries.len() > u32::MAX as usize {
        return Err(AssemblyError::IdSpaceExhausted);
    }
    Ok((entries, path_ids))
}

fn build_tree(entries: &[Entry]) -> Result<(Vec<u32>, Vec<Node>), AssemblyError> {
    let mut order: Vec<u32> = (0..entries.len()).map(|index| index as u32).collect();
    let mut nodes = Vec::new();
    if !order.is_empty() {
        build_node(entries, &mut order, 0, &mut nodes)?;
    }
    Ok((order, nodes))
}

fn compute_visible_bounds(entries: &[Entry]) -> Option<Bounds> {
    entries
        .iter()
        .filter(|entry| entry.visible)
        .fold(None, |total: Option<Bounds>, entry| {
            Some(match total {
                Some(current) => current.union(&entry.bounds),
                None => entry.bounds,
            })
        })
}

fn refresh_nodes(nodes: &mut [Node], entries: &[Entry], order: &[u32]) {
    for node_index in (0..nodes.len()).rev() {
        let Some(node) = nodes.get(node_index) else {
            continue;
        };
        let (new_bounds, new_visible) = match node.kind {
            NodeKind::Leaf { start, count } => {
                let Some(slice) = leaf_slice(order, start, count) else {
                    continue;
                };
                let mut bounds: Option<Bounds> = None;
                let mut visible = 0u32;
                for &entry_index in slice {
                    let Some(entry) = entries.get(entry_index as usize) else {
                        continue;
                    };
                    bounds = Some(match bounds {
                        Some(current) => current.union(&entry.bounds),
                        None => entry.bounds,
                    });
                    if entry.visible {
                        visible = visible.saturating_add(1);
                    }
                }
                match bounds {
                    Some(bounds) => (bounds, visible),
                    None => continue,
                }
            }
            NodeKind::Inner { left, right } => {
                let (Some(left_node), Some(right_node)) =
                    (nodes.get(left as usize), nodes.get(right as usize))
                else {
                    continue;
                };
                (
                    left_node.bounds.union(&right_node.bounds),
                    left_node
                        .visible_count
                        .saturating_add(right_node.visible_count),
                )
            }
        };
        if let Some(node) = nodes.get_mut(node_index) {
            node.bounds = new_bounds;
            node.visible_count = new_visible;
        }
    }
}

fn build_node(
    entries: &[Entry],
    order: &mut [u32],
    base: usize,
    nodes: &mut Vec<Node>,
) -> Result<u32, AssemblyError> {
    let Some(&first) = order.first() else {
        return Err(AssemblyError::IdSpaceExhausted);
    };
    let first_entry = entries
        .get(first as usize)
        .ok_or(AssemblyError::IdSpaceExhausted)?;
    let mut bounds = first_entry.bounds;
    for &entry_index in &order[1..] {
        let entry = entries
            .get(entry_index as usize)
            .ok_or(AssemblyError::IdSpaceExhausted)?;
        bounds = bounds.union(&entry.bounds);
    }
    if order.len() <= LEAF_SIZE {
        let id = u32::try_from(nodes.len()).map_err(|_| AssemblyError::IdSpaceExhausted)?;
        let visible_count = order
            .iter()
            .filter(|&&entry_index| {
                entries
                    .get(entry_index as usize)
                    .is_some_and(|entry| entry.visible)
            })
            .count();
        nodes.push(Node {
            bounds,
            visible_count: u32::try_from(visible_count)
                .map_err(|_| AssemblyError::IdSpaceExhausted)?,
            kind: NodeKind::Leaf {
                start: u32::try_from(base).map_err(|_| AssemblyError::IdSpaceExhausted)?,
                count: u32::try_from(order.len()).map_err(|_| AssemblyError::IdSpaceExhausted)?,
            },
        });
        return Ok(id);
    }
    let mut centers = Bounds {
        min: Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
        max: Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
    };
    for &entry_index in order.iter() {
        let entry = entries
            .get(entry_index as usize)
            .ok_or(AssemblyError::IdSpaceExhausted)?;
        let center = entry.bounds.center();
        centers = centers.union(&Bounds::new(center, center));
    }
    let extent = centers.max - centers.min;
    let axis = if extent.x >= extent.y && extent.x >= extent.z {
        0
    } else if extent.y >= extent.z {
        1
    } else {
        2
    };
    let mid = order.len() / 2;
    order.select_nth_unstable_by(mid, |a, b| {
        let center_a = entries[*a as usize].bounds.center();
        let center_b = entries[*b as usize].bounds.center();
        let value_a = match axis {
            0 => center_a.x,
            1 => center_a.y,
            _ => center_a.z,
        };
        let value_b = match axis {
            0 => center_b.x,
            1 => center_b.y,
            _ => center_b.z,
        };
        value_a.total_cmp(&value_b).then_with(|| a.cmp(b))
    });
    let (left_order, right_order) = order.split_at_mut(mid);
    let node_id = u32::try_from(nodes.len()).map_err(|_| AssemblyError::IdSpaceExhausted)?;
    nodes.push(Node {
        bounds,
        visible_count: 0,
        kind: NodeKind::Inner { left: 0, right: 0 },
    });
    let left = build_node(entries, left_order, base, nodes)?;
    let right = build_node(entries, right_order, base + mid, nodes)?;
    let visible_count = {
        let (Some(left_node), Some(right_node)) =
            (nodes.get(left as usize), nodes.get(right as usize))
        else {
            return Err(AssemblyError::IdSpaceExhausted);
        };
        left_node
            .visible_count
            .saturating_add(right_node.visible_count)
    };
    let Some(node) = nodes.get_mut(node_id as usize) else {
        return Err(AssemblyError::IdSpaceExhausted);
    };
    node.kind = NodeKind::Inner { left, right };
    node.visible_count = visible_count;
    Ok(node_id)
}

fn ray_is_valid(origin: Point3<f64>, direction: Vector3<f64>) -> bool {
    origin.coords.iter().all(|value| value.is_finite())
        && direction.iter().all(|value| value.is_finite())
        && direction.norm_squared() > 0.0
}

fn ray_bounds(bounds: Bounds, origin: Point3<f64>, direction: Vector3<f64>) -> Option<f64> {
    if !bounds.is_valid() {
        return None;
    }
    let mut t_min = 0.0f64;
    let mut t_max = f64::INFINITY;
    let axes = [
        (origin.x, direction.x, bounds.min.x, bounds.max.x),
        (origin.y, direction.y, bounds.min.y, bounds.max.y),
        (origin.z, direction.z, bounds.min.z, bounds.max.z),
    ];
    for (o, d, lo, hi) in axes {
        if d == 0.0 {
            if o < lo || o > hi {
                return None;
            }
            continue;
        }
        let mut t1 = (lo - o) / d;
        let mut t2 = (hi - o) / d;
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
        }
        t_min = t_min.max(t1);
        t_max = t_max.min(t2);
        if t_min > t_max {
            return None;
        }
    }
    (t_max >= 0.0).then_some(t_min)
}
