//! High-level modeling (O-301..O-304 slice): boolean operations on solid
//! bodies through the reference five-stage pipeline — intersect, split,
//! classify, rebuild, validate — per docs/tech-selection.md TS-20.
//!
//! Kernel crate: pure computation (chapter 6, rule 4). Operations are
//! non-destructive: inputs are immutable, the result is a new [`Body`]
//! (rule 13). Surfaces are shared by value into the result, which is what
//! keeps analytic types analytic (G-01).

pub mod boolean;
pub mod builder;
pub(crate) mod lower_dim;
pub mod pcurve;
pub mod port;
pub mod trace;

pub use boolean::{BoolError, BoolOp, boolean};
pub use builder::{
    Builder, STAGE_ORDER, StageSnapshot, boolean_with_builder, section_with_builder,
};
