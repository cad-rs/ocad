//! Math foundations for the ocad kernel: deterministic transcendentals,
//! directed-rounding intervals, and filtered geometric predicates.
//!
//! Everything here is pure computation: no I/O, no clock, no randomness, no
//! threads (docs/requirements.md, chapter 6, rule 4). Floating-point results
//! must be identical across native and wasm targets (5.3), so transcendentals
//! may only be called through [`deterministic`] (TS-11).
//!
//! See docs/requirements.md for the responsibilities of this crate.

pub mod brent_minimum;
pub mod deterministic;
pub mod direct_polynomial_roots;
pub mod function_set_root;
pub mod functions;
pub mod gauss_integration;
pub mod gauss_points;
pub mod interval;
pub mod newton_minimum;
pub mod predicates;
pub mod tolerance;
pub mod transform;
pub mod trigonometric_function_roots;

pub use deterministic::{cos, sin};
pub use interval::Interval;
pub use predicates::{Sign, orient2d};
pub use tolerance::Tolerances;
pub use transform::{Rigid3, Similarity3};
