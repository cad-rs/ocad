//! Compact 32-bit identifiers for definitions, occurrences and parent links.

use std::collections::BTreeMap;

/// Identifier of a part or sub-assembly definition (index into the
/// definition arena).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DefinitionId(pub u32);

/// Identifier of one occurrence row (index into the occurrence arena).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct InstanceId(pub u32);

/// Where an occurrence is placed in the definition tree.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Parent {
    /// The occurrence is top-level in the assembly.
    Root,
    /// The occurrence is a child of a sub-assembly definition.
    Definition(DefinitionId),
}

/// Mapping from pre-compaction ids to their dense post-compaction ids.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct IdMap {
    definitions: BTreeMap<DefinitionId, DefinitionId>,
    instances: BTreeMap<InstanceId, InstanceId>,
}

impl IdMap {
    pub(crate) fn from_maps(
        definitions: BTreeMap<DefinitionId, DefinitionId>,
        instances: BTreeMap<InstanceId, InstanceId>,
    ) -> Self {
        Self {
            definitions,
            instances,
        }
    }

    /// New id of a definition that was alive before compaction.
    pub fn definition(&self, old: DefinitionId) -> Option<DefinitionId> {
        self.definitions.get(&old).copied()
    }

    /// New id of an occurrence that was alive before compaction.
    pub fn instance(&self, old: InstanceId) -> Option<InstanceId> {
        self.instances.get(&old).copied()
    }

    /// Whether every live id kept its old value.
    pub fn is_identity(&self) -> bool {
        self.definitions.iter().all(|(old, new)| old == new)
            && self.instances.iter().all(|(old, new)| old == new)
    }
}
