//! Assembly structure and spatial indexing for large assemblies.
//!
//! An [`Assembly`] stores each part and sub-assembly definition once and
//! records occurrences as flat rows that own only a similarity transform and
//! optional metadata; instances never copy geometry. Traversal uses an
//! explicit stack, and world transforms and bounds are queried without
//! recursion. Geometry is attached to part definitions on demand, so a
//! structure can be built before its bodies are loaded (L-01..L-04, L-06).
//! The spatial index (L-05) builds on the same definitions and bounds.
//!
//! The surveyed references and the data-model decisions are recorded in
//! `docs/adr/0001-assembly-structure.md` and `docs/adr/0002-assembly-spatial-index.md`.
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

mod assembly;
mod bounds;
mod error;
mod ids;
mod metadata;
mod spatial;

pub use assembly::{Assembly, Definition, DefinitionUsage, Instance, PlacedInstance, PlacedPart};
pub use bounds::Bounds;
pub use error::AssemblyError;
pub use ids::{DefinitionId, IdMap, InstanceId, Parent};
pub use metadata::Metadata;
pub use spatial::{Frustum, FrustumPlane, IndexUpdate, RayHit, SpatialIndex, SpatialInstance};
