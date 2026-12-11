//! High-level modeling (O-301..O-304 slice): boolean operations on solid
//! bodies through the reference five-stage pipeline — intersect, split,
//! classify, rebuild, validate — per docs/tech-selection.md TS-20.
//!
//! Kernel crate: pure computation (chapter 6, rule 4). Operations are
//! non-destructive: inputs are immutable, the result is a new [`Body`]
//! (rule 13). Surfaces are shared by value into the result, which is what
//! keeps analytic types analytic (G-01).

pub mod boolean;

pub use boolean::{BoolError, BoolOp, boolean, boolean_debug_sections, boolean_debug_split_state};
