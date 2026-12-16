//! Prototype-shared tessellation cache (T-02, T-09).
//!
//! A prototype is tessellated once per precision setting and every instance
//! shares the resulting [`Arc`]. The cache is the discardable half of the
//! two-level storage: [`TessellationPlan`](crate::TessellationPlan) is the
//! persistent definition, while this cache only holds derived meshes and may
//! be cleared or dropped and rebuilt from the bodies at any time. An optional
//! two-generation byte budget bounds resident meshes for large assemblies.

use std::collections::BTreeMap;
use std::sync::Arc;

use ocad_brep::Body;

use crate::cancel::CancelToken;
use crate::face_cache::FaceCache;
use crate::lod::TessellationPlan;
use crate::{BodyMesh, TessError, TessellationParams};

/// Identifies one immutable prototype body across the tessellation cache.
///
/// The caller owns the mapping from prototype to id and keeps it stable for
/// as long as both the prototype's geometry and the cache entry exist. Two
/// equal ids with equal parameters name the same mesh.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PrototypeId(u64);

impl PrototypeId {
    /// Builds an id from a caller-assigned integer.
    pub const fn new(raw: u64) -> Self {
        Self(raw)
    }

    /// The caller-assigned integer.
    pub const fn get(self) -> u64 {
        self.0
    }
}

impl From<u64> for PrototypeId {
    fn from(raw: u64) -> Self {
        Self::new(raw)
    }
}

/// Cache hit, miss and eviction counters.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CacheStats {
    /// Lookups served from an existing entry.
    pub hits: u64,
    /// Successful on-demand tessellations stored in the cache.
    pub misses: u64,
    /// Entries dropped by budget-driven generation rotation.
    pub evictions: u64,
}

/// Cache key ordered by exact parameter bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct CacheKey {
    prototype: PrototypeId,
    linear_bits: u64,
    angular_bits: u64,
}

impl CacheKey {
    fn new(prototype: PrototypeId, params: &TessellationParams) -> Self {
        Self {
            prototype,
            linear_bits: params.linear_deflection.to_bits(),
            angular_bits: params.angular_deflection.to_bits(),
        }
    }
}

#[derive(Debug, Clone)]
struct CacheEntry {
    mesh: Arc<BodyMesh>,
    bytes: usize,
}

fn mesh_bytes(mesh: &BodyMesh) -> usize {
    use std::mem::size_of;
    let mut bytes = size_of::<BodyMesh>()
        + mesh.vertices.len() * size_of::<[f64; 3]>()
        + mesh.normals.len() * size_of::<[[f64; 3]; 3]>()
        + mesh.triangles.len() * size_of::<[u32; 3]>()
        + mesh.faces.len() * size_of::<crate::FaceTriangles>()
        + mesh.errors.len() * size_of::<crate::FaceFailure>();
    for polyline in &mesh.edges {
        bytes = bytes.saturating_add(
            size_of::<crate::EdgePolyline>() + polyline.points.len() * size_of::<[f64; 3]>(),
        );
    }
    bytes
}

/// Discardable cache of tessellated prototypes, one entry per prototype and
/// precision setting (T-02, T-03, T-09).
///
/// Entries are shared handles, so many instances of one prototype refer to
/// one immutable [`BodyMesh`]. The cache is deterministic: iteration order
/// is by prototype id and exact parameter bits, and clearing it only drops
/// derived data that the caller can rebuild from the bodies. With a byte
/// budget, entries live in two generations; a new insertion exceeding the
/// budget promotes the newest generation and discards the older one.
#[derive(Debug, Clone, Default)]
pub struct TessellationCache {
    new: BTreeMap<CacheKey, CacheEntry>,
    new_bytes: usize,
    old: BTreeMap<CacheKey, CacheEntry>,
    old_bytes: usize,
    budget: Option<usize>,
    face_cache: FaceCache,
    hits: u64,
    misses: u64,
    evictions: u64,
}

impl TessellationCache {
    /// Creates an empty unbounded cache.
    pub fn new() -> Self {
        Self::default()
    }

    /// Creates an empty cache bounded to roughly `max_bytes` per resident
    /// generation. An entry larger than the budget is still retained until
    /// the next insertion rotates generations, so two generations together
    /// can hold up to about twice the budget.
    pub fn with_budget(max_bytes: usize) -> Self {
        Self {
            budget: Some(max_bytes),
            ..Self::default()
        }
    }

    /// The configured per-generation byte budget, if any.
    pub fn budget(&self) -> Option<usize> {
        self.budget
    }

    /// Approximate bytes held by both resident body-mesh generations plus
    /// the per-face template cache.
    pub fn bytes(&self) -> usize {
        self.new_bytes
            .saturating_add(self.old_bytes)
            .saturating_add(self.face_cache.bytes())
    }

    /// Number of cached prototype/precision entries.
    pub fn len(&self) -> usize {
        self.new.len() + self.old.len()
    }

    /// Whether the cache holds no entries.
    pub fn is_empty(&self) -> bool {
        self.new.is_empty() && self.old.is_empty()
    }

    /// Cumulative lookup counters.
    pub fn stats(&self) -> CacheStats {
        CacheStats {
            hits: self.hits,
            misses: self.misses,
            evictions: self.evictions,
        }
    }

    /// Whether an entry for this prototype and precision exists.
    pub fn contains(&self, prototype: PrototypeId, params: &TessellationParams) -> bool {
        let key = CacheKey::new(prototype, params);
        self.new.contains_key(&key) || self.old.contains_key(&key)
    }

    fn store(&mut self, key: CacheKey, entry: CacheEntry) {
        if let Some(previous) = self.new.remove(&key) {
            self.new_bytes = self.new_bytes.saturating_sub(previous.bytes);
        }
        if let Some(previous) = self.old.remove(&key) {
            self.old_bytes = self.old_bytes.saturating_sub(previous.bytes);
        }
        if let Some(limit) = self.budget
            && self.new_bytes.saturating_add(entry.bytes) > limit
        {
            let previous_new = std::mem::take(&mut self.new);
            let discarded = std::mem::replace(&mut self.old, previous_new);
            self.old_bytes = self.new_bytes;
            self.new_bytes = 0;
            self.evictions = self.evictions.saturating_add(discarded.len() as u64);
        }
        self.new_bytes = self.new_bytes.saturating_add(entry.bytes);
        self.new.insert(key, entry);
    }

    fn lookup(&mut self, key: CacheKey) -> Option<Arc<BodyMesh>> {
        if let Some(entry) = self.new.get(&key) {
            return Some(Arc::clone(&entry.mesh));
        }
        let entry = self.old.remove(&key)?;
        self.old_bytes = self.old_bytes.saturating_sub(entry.bytes);
        let mesh = Arc::clone(&entry.mesh);
        self.store(key, entry);
        Some(mesh)
    }

    /// Returns a cached mesh without tessellating; a hit counts toward
    /// [`CacheStats::hits`] and promotes an older-generation entry.
    pub fn get(
        &mut self,
        prototype: PrototypeId,
        params: &TessellationParams,
    ) -> Option<Arc<BodyMesh>> {
        let key = CacheKey::new(prototype, params);
        let mesh = self.lookup(key)?;
        self.hits += 1;
        Some(mesh)
    }

    /// Returns the mesh of `prototype` at `params`, tessellating `body` only
    /// on a cache miss.
    ///
    /// A hit shares the stored [`Arc`] with every earlier caller. A cancelled
    /// or failed run stores nothing and leaves the counters unchanged.
    pub fn mesh(
        &mut self,
        prototype: PrototypeId,
        body: &Body,
        params: &TessellationParams,
        cancel: &CancelToken,
    ) -> Result<Arc<BodyMesh>, TessError> {
        crate::validate(params)?;
        cancel.check()?;
        let key = CacheKey::new(prototype, params);
        if let Some(mesh) = self.lookup(key) {
            self.hits += 1;
            return Ok(mesh);
        }
        let mesh = Arc::new(crate::tessellate_body_with_face_cache(
            body,
            params,
            cancel,
            &mut self.face_cache,
        )?);
        let bytes = mesh_bytes(&mesh);
        self.store(
            key,
            CacheEntry {
                mesh: Arc::clone(&mesh),
                bytes,
            },
        );
        self.misses += 1;
        Ok(mesh)
    }

    /// Returns the mesh of `plan`'s level chosen from the cache, tessellating
    /// its prototype only when that precision has not been built yet.
    pub fn mesh_at_level(
        &mut self,
        plan: &TessellationPlan,
        level: usize,
        body: &Body,
        cancel: &CancelToken,
    ) -> Result<Arc<BodyMesh>, TessError> {
        let params = *plan.level(level).ok_or(TessError::InvalidLevel)?;
        self.mesh(plan.prototype(), body, &params, cancel)
    }

    /// Stores a prebuilt mesh, replacing any entry with the same key.
    pub fn insert(
        &mut self,
        prototype: PrototypeId,
        params: &TessellationParams,
        mesh: Arc<BodyMesh>,
    ) -> Result<Option<Arc<BodyMesh>>, TessError> {
        crate::validate(params)?;
        let key = CacheKey::new(prototype, params);
        let previous = self
            .new
            .get(&key)
            .or_else(|| self.old.get(&key))
            .map(|entry| Arc::clone(&entry.mesh));
        let bytes = mesh_bytes(&mesh);
        self.store(key, CacheEntry { mesh, bytes });
        Ok(previous)
    }

    /// Drops one prototype/precision entry.
    pub fn remove(
        &mut self,
        prototype: PrototypeId,
        params: &TessellationParams,
    ) -> Option<Arc<BodyMesh>> {
        let key = CacheKey::new(prototype, params);
        if let Some(entry) = self.new.remove(&key) {
            self.new_bytes = self.new_bytes.saturating_sub(entry.bytes);
            return Some(entry.mesh);
        }
        let entry = self.old.remove(&key)?;
        self.old_bytes = self.old_bytes.saturating_sub(entry.bytes);
        Some(entry.mesh)
    }

    /// Drops every entry of one prototype and returns how many were removed.
    pub fn remove_prototype(&mut self, prototype: PrototypeId) -> usize {
        let before = self.len();
        self.new.retain(|key, _| key.prototype != prototype);
        self.old.retain(|key, _| key.prototype != prototype);
        self.new_bytes = self.new.values().map(|entry| entry.bytes).sum();
        self.old_bytes = self.old.values().map(|entry| entry.bytes).sum();
        before - self.len()
    }

    /// Drops every entry of both the body-mesh generations and the per-face
    /// template cache, leaving the counters cumulative; returns how many
    /// body-mesh entries were removed.
    pub fn clear(&mut self) -> usize {
        let removed = self.len();
        self.new.clear();
        self.old.clear();
        self.new_bytes = 0;
        self.old_bytes = 0;
        self.face_cache.clear();
        removed
    }

    #[cfg(test)]
    pub(crate) fn face_cache_hits(&self) -> u64 {
        self.face_cache.hits()
    }

    #[cfg(test)]
    pub(crate) fn face_cache_reused(&self) -> u64 {
        self.face_cache.reused()
    }
}
