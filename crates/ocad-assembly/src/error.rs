//! Typed failures of assembly construction and queries.

use crate::ids::{DefinitionId, InstanceId};

/// Failures raised while building or querying an assembly.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum AssemblyError {
    /// A definition id does not name a definition in this assembly.
    #[error("unknown definition {0:?}")]
    UnknownDefinition(DefinitionId),
    /// An instance id does not name an occurrence in this assembly.
    #[error("unknown instance {0:?}")]
    UnknownInstance(InstanceId),
    /// A parent definition is a part and cannot hold occurrences.
    #[error("definition {0:?} is not a sub-assembly")]
    NotSubassembly(DefinitionId),
    /// A part-only operation was applied to a sub-assembly.
    #[error("definition {0:?} is not a part")]
    NotPart(DefinitionId),
    /// A definition is still referenced by a live occurrence.
    #[error("definition {0:?} is still referenced by an occurrence")]
    DefinitionInUse(DefinitionId),
    /// No finite conservative bounds could be computed from the part bodies.
    #[error("definition {0:?} has no bounded geometry")]
    BoundsUnavailable(DefinitionId),
    /// Placing `definition` inside `container` would close a definition cycle.
    #[error(
        "placing definition {definition:?} inside {container:?} would create an assembly cycle"
    )]
    Cycle {
        /// Parent definition receiving the occurrence.
        container: DefinitionId,
        /// Definition being placed.
        definition: DefinitionId,
    },
    /// An instance path is empty or does not follow parent links.
    #[error("invalid instance path")]
    InvalidPath,
    /// A bounding box has non-finite coordinates or inverted corners.
    #[error("bounds are not finite or have min greater than max")]
    InvalidBounds,
    /// A traversal exceeded the definition table depth, indicating a cycle.
    #[error("assembly nesting exceeds the definition table")]
    DepthExceeded,
    /// The 32-bit identifier arena is full.
    #[error("entity id space exhausted")]
    IdSpaceExhausted,
    /// Expanded occurrence counts overflowed the 64-bit usage counters.
    #[error("expanded occurrence count overflowed")]
    CountOverflow,
}
