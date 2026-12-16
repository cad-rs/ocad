//! Content-keyed face mesh reuse (T-04).
//!
//! A body rebuilt after an edit keeps most of its faces as they were; a
//! face's mesh depends only on its own inputs (surface, boundary samples,
//! pcurves, parameters), not on the body's other faces or on the order of
//! its topology ids. Fingerprinting those inputs lets a fresh body reuse
//! the face triangles and interior nodes of an older one, the way the
//! reference's per-face mesh cache does. The cache is discardable: a miss
//! rebuilds the template from the face itself, and entries are bounded by a
//! two-generation byte budget.
//!
//! Keys are 128-bit hashes of the face's exact inputs: the surface and
//! window via their full debug encoding, the parameters, and every loop
//! use's edge geometry, selected pcurve, and sample parameters and points,
//! with edge and vertex ids canonicalized to first-appearance indices so
//! topology renumbering does not change the key. On a hit the template is
//! still checked against the target face's rebuilt boundary nodes before
//! its triangles are taken.

use std::collections::BTreeMap;
use std::collections::hash_map::DefaultHasher;
use std::hash::Hasher;
use std::sync::Arc;

use nalgebra::Point3;
use ocad_brep::Body;
use ocad_topo::{FaceId, Sense};

use crate::TessellationParams;
use crate::face::{EdgeSamples, FaceNode, FaceTemplate};

const DEFAULT_BUDGET: usize = 32 << 20;

/// A 128-bit face content key.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct FaceKey {
    first: u64,
    second: u64,
}

#[derive(Debug, Clone)]
struct Entry {
    template: Arc<FaceTemplate>,
    bytes: usize,
}

/// Two-generation byte-bounded cache of face mesh templates (T-04).
#[derive(Debug, Clone)]
pub(crate) struct FaceCache {
    new: BTreeMap<FaceKey, Entry>,
    new_bytes: usize,
    old: BTreeMap<FaceKey, Entry>,
    old_bytes: usize,
    budget: usize,
    hits: u64,
    reused: u64,
}

impl Default for FaceCache {
    fn default() -> Self {
        Self {
            new: BTreeMap::new(),
            new_bytes: 0,
            old: BTreeMap::new(),
            old_bytes: 0,
            budget: DEFAULT_BUDGET,
            hits: 0,
            reused: 0,
        }
    }
}

impl FaceCache {
    pub(crate) fn bytes(&self) -> usize {
        self.new_bytes.saturating_add(self.old_bytes)
    }

    pub(crate) fn clear(&mut self) {
        self.new.clear();
        self.old.clear();
        self.new_bytes = 0;
        self.old_bytes = 0;
    }

    #[cfg(test)]
    pub(crate) fn hits(&self) -> u64 {
        self.hits
    }

    #[cfg(test)]
    pub(crate) fn reused(&self) -> u64 {
        self.reused
    }

    pub(crate) fn record_reuse(&mut self) {
        self.reused += 1;
    }

    pub(crate) fn insert(&mut self, key: FaceKey, template: FaceTemplate) {
        self.insert_arc(key, Arc::new(template));
    }

    fn insert_arc(&mut self, key: FaceKey, template: Arc<FaceTemplate>) {
        let bytes = template_bytes(&template);
        if self.new_bytes.saturating_add(bytes) > self.budget {
            self.old = std::mem::take(&mut self.new);
            self.old_bytes = self.new_bytes;
            self.new = BTreeMap::new();
            self.new_bytes = 0;
        }
        if let Some(previous) = self.new.insert(key, Entry { template, bytes }) {
            self.new_bytes = self.new_bytes.saturating_sub(previous.bytes);
        }
        self.new_bytes = self.new_bytes.saturating_add(bytes);
    }

    pub(crate) fn get(&mut self, key: FaceKey) -> Option<Arc<FaceTemplate>> {
        if let Some(entry) = self.new.get(&key) {
            self.hits += 1;
            return Some(Arc::clone(&entry.template));
        }
        let entry = self.old.remove(&key)?;
        self.old_bytes = self.old_bytes.saturating_sub(entry.bytes);
        let template = Arc::clone(&entry.template);
        self.insert_arc(key, Arc::clone(&template));
        self.hits += 1;
        Some(template)
    }
}

fn template_bytes(template: &FaceTemplate) -> usize {
    use std::mem::size_of;
    size_of::<FaceTemplate>()
        + template.boundary_sig.len() * size_of::<[u64; 5]>()
        + template.boundary_edges.len() * size_of::<(u32, u32)>()
        + template.interior.len() * size_of::<FaceNode>()
        + template.triangles.len() * size_of::<[u32; 3]>()
}

struct KeyBuilder {
    first: DefaultHasher,
    second: DefaultHasher,
}

impl KeyBuilder {
    fn new() -> Self {
        Self {
            first: DefaultHasher::new(),
            second: DefaultHasher::new(),
        }
    }

    fn bytes(&mut self, bytes: &[u8]) {
        self.first.write(bytes);
        self.second.write_u8(0x5a);
        self.second.write(bytes);
    }

    fn u64(&mut self, value: u64) {
        self.bytes(&value.to_le_bytes());
    }

    fn f64(&mut self, value: f64) {
        self.u64(value.to_bits());
    }

    fn text(&mut self, text: &str) {
        self.u64(text.len() as u64);
        self.bytes(text.as_bytes());
    }

    fn finish(self) -> FaceKey {
        FaceKey {
            first: self.first.finish(),
            second: self.second.finish(),
        }
    }
}

/// The content key of a face's mesh inputs, or `None` when the face's
/// geometry is missing (the mesher reports that as a typed error instead).
pub(crate) fn face_key(
    body: &Body,
    face: FaceId,
    samples: &[EdgeSamples],
    points: &[Point3<f64>],
    params: &TessellationParams,
) -> Option<FaceKey> {
    let geometry = body.face(face).ok()?;
    let loops = body.topo().face_loops(face)?;
    let mut key = KeyBuilder::new();
    key.f64(params.linear_deflection);
    key.f64(params.angular_deflection);
    key.text(&format!("{:?}", geometry.surface));
    key.u64(u64::from(geometry.sense));
    key.f64(geometry.tolerance);
    match geometry.window {
        Some((u0, u1, v0, v1)) => {
            key.u64(1);
            key.f64(u0);
            key.f64(u1);
            key.f64(v0);
            key.f64(v1);
        }
        None => key.u64(0),
    }
    let mut edge_ids: BTreeMap<u32, u32> = BTreeMap::new();
    let mut gid_ids: BTreeMap<u32, u32> = BTreeMap::new();
    key.u64(loops.len() as u64);
    for loop_data in loops {
        key.u64(loop_data.uses.len() as u64);
        for use_ in &loop_data.uses {
            let canonical_edge = match edge_ids.get(&use_.edge.0) {
                Some(&id) => id,
                None => {
                    let id = edge_ids.len() as u32;
                    edge_ids.insert(use_.edge.0, id);
                    id
                }
            };
            key.u64(u64::from(canonical_edge));
            key.u64(match use_.sense {
                Sense::Forward => 0,
                Sense::Reversed => 1,
            });
            let edge = body.edge(use_.edge).ok()?;
            key.u64(u64::from(edge.degenerated));
            key.f64(edge.tolerance);
            key.f64(edge.range.0);
            key.f64(edge.range.1);
            key.text(&format!("{:?}", edge.curve));
            match body.face_pcurve_for_use(face, use_.edge, use_.sense) {
                Some(pcurve) => {
                    key.u64(1);
                    key.text(&format!("{:?}", pcurve.curve));
                    key.f64(pcurve.range.0);
                    key.f64(pcurve.range.1);
                }
                None => key.u64(0),
            }
            let edge_samples = samples.get(use_.edge.0 as usize)?;
            key.u64(edge_samples.parameters.len() as u64);
            key.u64(edge_samples.gids.len() as u64);
            for index in 0..edge_samples.parameters.len() {
                let t = *edge_samples.parameters.get(index)?;
                let gid = *edge_samples.gids.get(index)?;
                let canonical_gid = match gid_ids.get(&gid) {
                    Some(&id) => id,
                    None => {
                        let id = gid_ids.len() as u32;
                        gid_ids.insert(gid, id);
                        id
                    }
                };
                key.f64(t);
                key.u64(u64::from(canonical_gid));
                let point = points.get(gid as usize)?;
                key.f64(point.x);
                key.f64(point.y);
                key.f64(point.z);
            }
        }
    }
    Some(key.finish())
}
