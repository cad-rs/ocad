//! STEP reader foundation (TS-24 layers 1-2 and the layer-4 geometry subset):
//! an incremental ISO 10303-21 lexer, a streaming parser that hands entities
//! to an [`EntitySink`], and a geometry mapper that resolves them into
//! [`ocad_geom`] values.
//!
//! Kernel crate: pure computation (chapter 6, rule 4) — the caller feeds byte
//! chunks and pulls entities; there is no file I/O here. Layer 3 (EXPRESS
//! schema-driven entity definitions) and the remaining layer-4 AP mapping
//! (assembly structure, units, names, colors) build on this and are not
//! started yet.
//!
//! See docs/requirements.md for the responsibilities of this crate.

pub mod assembly;
pub mod brep;
pub mod error;
pub mod geom;
pub mod lexer;
pub mod parser;
pub mod stats;
pub mod units;

pub use assembly::{AssemblyModel, InstancePlacement, OccurrenceRecord, ProductRecord, Rigid3};
pub use brep::{BrepError, shell_body, shell_model_body, solid_body};
pub use error::StepError;
pub use geom::{
    Axis1Frame, AxisFrame, AxisFrame2, BoundRecord, DefinitionalRepresentationRecord,
    EdgeCurveRecord, FaceRecord, GeometryMapper, LoopRecord, MappedCurve, MappedDirection,
    MappedFile, MappedModel, MappedPoint, MappedSurface, MappedVector, OrientedEdgeRecord,
    OrientedShellRecord, PcurveRecord, ShellModelRecord, ShellRecord, SolidRecord,
    SurfaceCurveRecord, VertexLoopRecord, VertexPointRecord,
};
pub use lexer::{Lexer, Token};
pub use parser::{Driver, Entity, EntitySink, Param};
pub use stats::CountingSink;
pub use units::FileUnits;
