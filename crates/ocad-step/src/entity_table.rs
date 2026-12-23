//! Compact id-ordered storage for the raw parsed entity table.

use std::collections::BTreeMap;

use crate::parser::Entity;

const BLOCK_MAX: usize = 4096;

/// An id-ordered table of parsed raw entities stored in fixed-size blocks.
///
/// Iteration yields entries in ascending id order like an ordered map, while
/// the block layout avoids the per-node padding of a tree map at million-row
/// scale. Typical STEP files assign ids in increasing order, so appends stay
/// O(1); out-of-order inserts fall back to a block-local insert.
#[derive(Debug, Clone, Default)]
pub struct EntityTable {
    blocks: Vec<Vec<Entity>>,
    len: usize,
}

/// Location of an entry inside [`EntityTable`], used to take and restore an
/// entity without disturbing the sorted block layout.
#[derive(Debug, Clone, Copy)]
pub(crate) struct EntitySlot {
    block: usize,
    offset: usize,
}

impl EntityTable {
    /// An empty table.
    pub fn new() -> Self {
        Self::default()
    }

    /// Number of stored entities.
    pub fn len(&self) -> usize {
        self.len
    }

    /// Whether the table is empty.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Drops every entity.
    pub fn clear(&mut self) {
        self.blocks.clear();
        self.len = 0;
    }

    /// Inserts an entity keyed by `id`, returning the replaced entity.
    pub fn insert(&mut self, id: u64, mut entity: Entity) -> Option<Entity> {
        entity.id = id;
        if self.blocks.is_empty() {
            self.blocks.push(vec![entity]);
            self.len = 1;
            return None;
        }
        let last_block = self.blocks.len() - 1;
        if id > self.blocks[last_block][self.blocks[last_block].len() - 1].id {
            if self.blocks[last_block].len() < BLOCK_MAX {
                self.blocks[last_block].push(entity);
            } else {
                self.blocks.push(vec![entity]);
            }
            self.len += 1;
            return None;
        }
        let block_index = self
            .blocks
            .partition_point(|block| block[block.len() - 1].id < id);
        if block_index == self.blocks.len() {
            self.blocks.push(vec![entity]);
            self.len += 1;
            return None;
        }
        let block = &mut self.blocks[block_index];
        match block.binary_search_by_key(&id, |entity| entity.id) {
            Ok(offset) => Some(std::mem::replace(&mut block[offset], entity)),
            Err(offset) => {
                if block.len() == BLOCK_MAX {
                    let tail = block.split_off(BLOCK_MAX / 2);
                    let split_at = BLOCK_MAX / 2;
                    self.blocks.insert(block_index + 1, tail);
                    if offset < split_at {
                        self.blocks[block_index].insert(offset, entity);
                    } else {
                        self.blocks[block_index + 1].insert(offset - split_at, entity);
                    }
                } else {
                    block.insert(offset, entity);
                }
                self.len += 1;
                None
            }
        }
    }

    /// Borrows the entity stored under `id`.
    pub fn get(&self, id: &u64) -> Option<&Entity> {
        let (block, offset) = self.locate(*id)?;
        Some(&self.blocks[block][offset])
    }

    /// Whether an entity is stored under `id`.
    pub fn contains_key(&self, id: &u64) -> bool {
        self.locate(*id).is_some()
    }

    /// Highest stored id, when the table is non-empty.
    pub fn last_key(&self) -> Option<u64> {
        self.blocks
            .last()
            .and_then(|block| block.last())
            .map(|entity| entity.id)
    }

    fn locate(&self, id: u64) -> Option<(usize, usize)> {
        let block_index = self
            .blocks
            .partition_point(|block| block[block.len() - 1].id < id);
        let block = self.blocks.get(block_index)?;
        let offset = block.binary_search_by_key(&id, |entity| entity.id).ok()?;
        Some((block_index, offset))
    }

    /// Entities in ascending id order.
    pub fn iter(&self) -> EntityIter<'_> {
        EntityIter::new(&self.blocks)
    }

    /// Entity ids in ascending order.
    pub fn keys(&self) -> impl DoubleEndedIterator<Item = &u64> {
        self.iter().map(|(id, _)| id)
    }

    /// Entities in ascending id order.
    pub fn values(&self) -> impl DoubleEndedIterator<Item = &Entity> {
        self.iter().map(|(_, entity)| entity)
    }

    /// Temporarily removes the entity under `id` in O(1), leaving a
    /// placeholder slot restored by [`Self::put_taken`].
    pub(crate) fn take_entity(&mut self, id: u64) -> Option<(EntitySlot, Entity)> {
        let (block, offset) = self.locate(id)?;
        let placeholder = Entity {
            id,
            keyword: "",
            params: Vec::new().into(),
        };
        let entity = std::mem::replace(&mut self.blocks[block][offset], placeholder);
        Some((EntitySlot { block, offset }, entity))
    }

    /// Restores an entity removed with [`Self::take_entity`].
    pub(crate) fn put_taken(&mut self, slot: EntitySlot, mut entity: Entity) {
        debug_assert!(self.blocks.len() > slot.block);
        debug_assert!(self.blocks[slot.block].len() > slot.offset);
        let existing = &self.blocks[slot.block][slot.offset];
        entity.id = existing.id;
        self.blocks[slot.block][slot.offset] = entity;
    }
}

impl PartialEq for EntityTable {
    fn eq(&self, other: &Self) -> bool {
        self.len == other.len && self.iter().eq(other.iter())
    }
}

impl From<BTreeMap<u64, Entity>> for EntityTable {
    fn from(map: BTreeMap<u64, Entity>) -> Self {
        let mut table = Self::default();
        for (id, entity) in map {
            table.insert(id, entity);
        }
        table
    }
}

impl<'a> IntoIterator for &'a EntityTable {
    type Item = (&'a u64, &'a Entity);
    type IntoIter = EntityIter<'a>;

    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

/// Double-ended iterator over an [`EntityTable`].
#[derive(Debug, Clone)]
pub struct EntityIter<'a> {
    blocks: &'a [Vec<Entity>],
    front_block: usize,
    front_offset: usize,
    back_block: usize,
    back_offset: usize,
}

impl<'a> EntityIter<'a> {
    fn new(blocks: &'a [Vec<Entity>]) -> Self {
        let back_offset = blocks.last().map_or(0, Vec::len);
        Self {
            blocks,
            front_block: 0,
            front_offset: 0,
            back_block: blocks.len(),
            back_offset,
        }
    }

    fn exhausted(&self) -> bool {
        self.front_block >= self.back_block
            || (self.front_block + 1 == self.back_block && self.front_offset >= self.back_offset)
    }
}

impl<'a> Iterator for EntityIter<'a> {
    type Item = (&'a u64, &'a Entity);

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            if self.exhausted() {
                return None;
            }
            if self.front_block >= self.blocks.len() {
                return None;
            }
            let block = &self.blocks[self.front_block];
            if self.front_offset >= block.len() {
                self.front_block += 1;
                self.front_offset = 0;
                continue;
            }
            let entity = &block[self.front_offset];
            self.front_offset += 1;
            return Some((&entity.id, entity));
        }
    }
}

impl DoubleEndedIterator for EntityIter<'_> {
    fn next_back(&mut self) -> Option<Self::Item> {
        loop {
            if self.exhausted() {
                return None;
            }
            if self.back_block == 0 {
                return None;
            }
            if self.back_offset == 0 {
                self.back_block -= 1;
                if self.back_block == 0 {
                    return None;
                }
                self.back_offset = self.blocks[self.back_block - 1].len();
                continue;
            }
            let block_index = self.back_block - 1;
            self.back_offset -= 1;
            let entity = &self.blocks[block_index][self.back_offset];
            return Some((&entity.id, entity));
        }
    }
}

impl<'a> ExactSizeIterator for EntityIter<'a> {
    fn len(&self) -> usize {
        let mut remaining = 0usize;
        for (index, block) in self.blocks.iter().enumerate() {
            if index < self.front_block || index + 1 > self.back_block {
                continue;
            }
            let start = if index == self.front_block {
                self.front_offset
            } else {
                0
            };
            let end = if index + 1 == self.back_block {
                self.back_offset
            } else {
                block.len()
            };
            remaining += end.saturating_sub(start);
        }
        remaining
    }
}

/// Read-only access shared by the ordered raw table and test maps.
pub(crate) trait EntityLookup {
    fn get(&self, id: &u64) -> Option<&Entity>;

    fn iter(&self) -> impl DoubleEndedIterator<Item = (&u64, &Entity)>;

    fn values(&self) -> impl DoubleEndedIterator<Item = &Entity> {
        self.iter().map(|(_, entity)| entity)
    }
}

impl EntityLookup for EntityTable {
    fn get(&self, id: &u64) -> Option<&Entity> {
        EntityTable::get(self, id)
    }

    fn iter(&self) -> impl DoubleEndedIterator<Item = (&u64, &Entity)> {
        EntityTable::iter(self)
    }
}

impl EntityLookup for BTreeMap<u64, Entity> {
    fn get(&self, id: &u64) -> Option<&Entity> {
        BTreeMap::get(self, id)
    }

    fn iter(&self) -> impl DoubleEndedIterator<Item = (&u64, &Entity)> {
        BTreeMap::iter(self)
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::parser::Param;

    fn entity(id: u64) -> Entity {
        Entity {
            id,
            keyword: "cartesian_point",
            params: vec![Param::Str(String::new().into())].into(),
        }
    }

    #[test]
    fn ordered_inserts_split_into_blocks_and_round_trip() {
        let mut table = EntityTable::new();
        let count = (BLOCK_MAX * 2 + 137) as u64;
        for id in 1..=count {
            assert!(table.insert(id, entity(id)).is_none());
        }
        assert_eq!(table.len(), count as usize);
        assert_eq!(table.last_key(), Some(count));
        assert_eq!(table.iter().count(), count as usize);
        assert_eq!(table.iter().rev().count(), count as usize);
        for id in 1..=count {
            assert_eq!(table.get(&id).map(|entity| entity.id), Some(id));
        }
        let keys: Vec<u64> = table.keys().copied().collect();
        assert_eq!(keys, (1..=count).collect::<Vec<_>>());
    }

    #[test]
    fn out_of_order_inserts_and_replacements_stay_sorted() {
        let mut table = EntityTable::new();
        for id in [50u64, 10, 90, 20, 70, 30, 80, 40, 60] {
            table.insert(id, entity(id));
        }
        let ids: Vec<u64> = table.keys().copied().collect();
        assert_eq!(ids, vec![10, 20, 30, 40, 50, 60, 70, 80, 90]);
        table.insert(40, entity(40));
        assert_eq!(table.len(), 9);
        let reversed: Vec<u64> = table.keys().rev().copied().collect();
        assert_eq!(reversed, vec![90, 80, 70, 60, 50, 40, 30, 20, 10]);
    }

    #[test]
    fn take_and_restore_keeps_the_slot_order() {
        let mut table = EntityTable::new();
        for id in 1..=20u64 {
            table.insert(id, entity(id));
        }
        let (slot, taken) = table.take_entity(7).expect("entity 7");
        assert_eq!(taken.id, 7);
        assert_eq!(table.get(&7).map(|entity| entity.keyword), Some(""));
        table.put_taken(slot, taken);
        assert_eq!(
            table.get(&7).map(|entity| entity.keyword),
            Some("cartesian_point")
        );
        assert_eq!(table.len(), 20);
    }
}
