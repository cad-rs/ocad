//! Two-generation byte-bounded map shared by the body and face caches.
//!
//! Entries live in a `new` generation and an `old` one. Lookups promote old
//! entries; insertion rotates `new` into `old` when the per-generation byte
//! budget would be exceeded, dropping the previous `old` generation.

use std::collections::BTreeMap;

/// A two-generation map with byte accounting and optional per-generation
/// budget. An entry larger than the budget stays until the next rotation.
#[derive(Debug, Clone)]
pub(crate) struct TwoGeneration<K, V> {
    new: BTreeMap<K, V>,
    old: BTreeMap<K, V>,
    new_bytes: usize,
    old_bytes: usize,
    budget: Option<usize>,
    evictions: u64,
}

impl<K, V> Default for TwoGeneration<K, V> {
    fn default() -> Self {
        Self {
            new: BTreeMap::new(),
            old: BTreeMap::new(),
            new_bytes: 0,
            old_bytes: 0,
            budget: None,
            evictions: 0,
        }
    }
}

impl<K: Ord + Clone, V> TwoGeneration<K, V> {
    /// An empty map with an optional per-generation byte budget.
    pub(crate) fn with_budget(budget: Option<usize>) -> Self {
        Self {
            budget,
            ..Self::default()
        }
    }

    pub(crate) fn budget(&self) -> Option<usize> {
        self.budget
    }

    pub(crate) fn bytes(&self) -> usize {
        self.new_bytes.saturating_add(self.old_bytes)
    }

    pub(crate) fn len(&self) -> usize {
        self.new.len() + self.old.len()
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.new.is_empty() && self.old.is_empty()
    }

    pub(crate) fn contains(&self, key: &K) -> bool {
        self.new.contains_key(key) || self.old.contains_key(key)
    }

    pub(crate) fn evictions(&self) -> u64 {
        self.evictions
    }

    fn rotate_if_needed(&mut self, incoming: usize) {
        let Some(limit) = self.budget else {
            return;
        };
        if self.new_bytes.saturating_add(incoming) <= limit {
            return;
        }
        let previous_new = std::mem::take(&mut self.new);
        let discarded = std::mem::replace(&mut self.old, previous_new);
        self.old_bytes = self.new_bytes;
        self.new_bytes = 0;
        self.evictions = self.evictions.saturating_add(discarded.len() as u64);
    }

    /// Inserts `value`, replacing any existing entry in either generation.
    /// Returns the replaced value and the number of evicted entries.
    pub(crate) fn insert(
        &mut self,
        key: K,
        value: V,
        bytes: usize,
        weight: impl Fn(&V) -> usize,
    ) -> Option<V> {
        let mut previous = self.new.remove(&key);
        if let Some(old) = previous.take() {
            self.new_bytes = self.new_bytes.saturating_sub(weight(&old));
            previous = Some(old);
        }
        if let Some(old) = self.old.remove(&key) {
            self.old_bytes = self.old_bytes.saturating_sub(weight(&old));
            if previous.is_none() {
                previous = Some(old);
            }
        }
        self.rotate_if_needed(bytes);
        self.new_bytes = self.new_bytes.saturating_add(bytes);
        self.new.insert(key, value);
        previous
    }

    /// Looks up `key`, promoting an old-generation hit into `new`.
    pub(crate) fn get(&mut self, key: K, weight: impl Fn(&V) -> usize) -> Option<&V> {
        if self.new.contains_key(&key) {
            return self.new.get(&key);
        }
        let value = self.old.remove(&key)?;
        let bytes = weight(&value);
        self.old_bytes = self.old_bytes.saturating_sub(bytes);
        self.rotate_if_needed(bytes);
        self.new_bytes = self.new_bytes.saturating_add(bytes);
        self.new.insert(key.clone(), value);
        self.new.get(&key)
    }

    /// Removes one entry from either generation.
    pub(crate) fn remove(&mut self, key: &K, weight: impl Fn(&V) -> usize) -> Option<V> {
        if let Some(value) = self.new.remove(key) {
            self.new_bytes = self.new_bytes.saturating_sub(weight(&value));
            return Some(value);
        }
        let value = self.old.remove(key)?;
        self.old_bytes = self.old_bytes.saturating_sub(weight(&value));
        Some(value)
    }

    /// Keeps entries matching `keep`, recomputing byte totals.
    pub(crate) fn retain(
        &mut self,
        mut keep: impl FnMut(&K, &V) -> bool,
        weight: impl Fn(&V) -> usize,
    ) {
        self.new.retain(|key, value| keep(key, value));
        self.new_bytes = self.new.values().map(&weight).sum();
        self.old.retain(|key, value| keep(key, value));
        self.old_bytes = self.old.values().map(&weight).sum();
    }

    pub(crate) fn clear(&mut self) {
        self.new.clear();
        self.old.clear();
        self.new_bytes = 0;
        self.old_bytes = 0;
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::*;

    #[test]
    fn replacement_removes_stale_entries_from_both_generations() {
        let mut map: TwoGeneration<u64, (u32, usize)> = TwoGeneration::with_budget(Some(4));
        let weight = |value: &(u32, usize)| value.1;
        assert!(map.insert(1, (10, 2), 2, weight).is_none());
        assert!(map.insert(2, (20, 2), 2, weight).is_none());
        assert_eq!(map.bytes(), 4);
        map.get(2, weight).unwrap();
        // Rotate generation with key 3, then replace key 3 and confirm one copy.
        assert!(map.insert(3, (30, 2), 2, weight).is_none());
        assert_eq!(map.len(), 3);
        assert_eq!(map.get(2, weight).map(|v| v.0), Some(20));
        assert_eq!(map.insert(3, (31, 2), 2, weight).map(|v| v.0), Some(30));
        assert_eq!(map.len(), 3);
        assert_eq!(map.get(3, weight).map(|v| v.1), Some(2));
        assert_eq!(map.bytes(), 6);
    }
}
