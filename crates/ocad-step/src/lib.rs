//! STEP reader foundation (TS-24 layers 1-2): an incremental ISO 10303-21
//! lexer and a streaming parser that hands entities to an [`EntitySink`].
//!
//! Kernel crate: pure computation (chapter 6, rule 4) — the caller feeds byte
//! chunks and pulls entities; there is no file I/O here. Layer 3 (EXPRESS
//! schema-driven entity definitions) and layer 4 (AP203/AP214/AP242 mapping
//! onto kernel geometry) build on this and are not started yet.
//!
//! See docs/requirements.md for the responsibilities of this crate.

pub mod error;
pub mod lexer;
pub mod parser;
pub mod stats;

pub use error::StepError;
pub use lexer::{Lexer, Token};
pub use parser::{Driver, Entity, EntitySink, Param};
pub use stats::CountingSink;
