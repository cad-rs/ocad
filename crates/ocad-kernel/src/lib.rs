//! The CAD kernel's core: the shared precision scale and the primitives
//! every engine compares against. A dependency-free leaf — everything in
//! the workspace may use it, it uses nothing of the workspace.
//!
//! One scale, one home: engines never inline their own tolerance
//! constants (docs/tech-selection.md §32 records the provenance of the
//! values).

pub mod fast_path;
pub mod precision;
