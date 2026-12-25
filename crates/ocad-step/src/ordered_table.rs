//! Compact id-ordered map used for mapped geometry tables.

const BLOCK_MAX: usize = 1024;

/// An id-ordered map stored in fixed-size blocks.
///
/// Keys are unique and iteration yields them in ascending order. Sequential
/// ascending inserts append in O(1); other inserts use a block-local binary
/// search and shift, splitting a full block in half. This keeps storage
/// proportional to the entry payload instead of per-node tree padding.
#[derive(Debug, Clone)]
pub(crate) struct OrderedTable<T> {
    blocks: Vec<Vec<(u64, T)>>,
    len: usize,
}

impl<T> Default for OrderedTable<T> {
    fn default() -> Self {
        Self {
            blocks: Vec::new(),
            len: 0,
        }
    }
}

impl<T> OrderedTable<T> {
    /// Number of stored entries.
    pub(crate) fn len(&self) -> usize {
        self.len
    }

    /// Inserts a value under `id`, returning the replaced value.
    pub(crate) fn insert(&mut self, id: u64, value: T) -> Option<T> {
        if self.blocks.is_empty() {
            self.blocks.push(vec![(id, value)]);
            self.len = 1;
            return None;
        }
        let last_block = self.blocks.len() - 1;
        if id > self.blocks[last_block][self.blocks[last_block].len() - 1].0 {
            if self.blocks[last_block].len() < BLOCK_MAX {
                self.blocks[last_block].push((id, value));
            } else {
                self.blocks.push(vec![(id, value)]);
            }
            self.len += 1;
            return None;
        }
        let block_index = self
            .blocks
            .partition_point(|block| block[block.len() - 1].0 < id);
        if block_index == self.blocks.len() {
            self.blocks.push(vec![(id, value)]);
            self.len += 1;
            return None;
        }
        let block = &mut self.blocks[block_index];
        match block.binary_search_by_key(&id, |(key, _)| *key) {
            Ok(offset) => Some(std::mem::replace(&mut block[offset].1, value)),
            Err(offset) => {
                if block.len() == BLOCK_MAX {
                    let tail = block.split_off(BLOCK_MAX / 2);
                    let split_at = BLOCK_MAX / 2;
                    self.blocks.insert(block_index + 1, tail);
                    if offset < split_at {
                        self.blocks[block_index].insert(offset, (id, value));
                    } else {
                        self.blocks[block_index + 1].insert(offset - split_at, (id, value));
                    }
                } else {
                    block.insert(offset, (id, value));
                }
                self.len += 1;
                None
            }
        }
    }

    /// Borrows the value stored under `id`.
    pub(crate) fn get(&self, id: &u64) -> Option<&T> {
        let block_index = self
            .blocks
            .partition_point(|block| block[block.len() - 1].0 < *id);
        let block = self.blocks.get(block_index)?;
        let offset = block.binary_search_by_key(id, |(key, _)| *key).ok()?;
        Some(&block[offset].1)
    }

    /// Entries in ascending id order.
    pub(crate) fn iter(&self) -> OrderedIter<'_, T> {
        OrderedIter::new(&self.blocks)
    }
}

/// Double-ended iterator over an [`OrderedTable`].
#[derive(Debug, Clone)]
pub(crate) struct OrderedIter<'a, T> {
    blocks: &'a [Vec<(u64, T)>],
    front_block: usize,
    front_offset: usize,
    back_block: usize,
    back_offset: usize,
}

impl<'a, T> OrderedIter<'a, T> {
    fn new(blocks: &'a [Vec<(u64, T)>]) -> Self {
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

impl<'a, T> Iterator for OrderedIter<'a, T> {
    type Item = (&'a u64, &'a T);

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
            let entry = &block[self.front_offset];
            self.front_offset += 1;
            return Some((&entry.0, &entry.1));
        }
    }
}

impl<'a, T> DoubleEndedIterator for OrderedIter<'a, T> {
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
            let entry = &self.blocks[block_index][self.back_offset];
            return Some((&entry.0, &entry.1));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn out_of_order_values_split_and_iterate_ordered() {
        let mut table = OrderedTable::default();
        let count = BLOCK_MAX * 2 + 17;
        for step in 0..count {
            let id = ((step * 7919) % count) as u64 + 1;
            table.insert(id, id * 3);
        }
        assert_eq!(table.len(), count);
        let ids: Vec<u64> = table.iter().map(|(id, _)| *id).collect();
        assert_eq!(ids, (1..=count as u64).collect::<Vec<_>>());
        for id in 1..=count as u64 {
            assert_eq!(table.get(&id), Some(&(id * 3)));
        }
        assert_eq!(table.iter().rev().count(), count);
    }
}
