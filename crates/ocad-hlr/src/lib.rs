//! Hidden-line removal (E-08): visible, hidden and uncertain outline curves
//! of B-rep bodies for a view.
//!
//! [`hidden_lines`] classifies caller-supplied strokes (edges, silhouettes)
//! by splitting projected crossings and ray-testing against trimmed faces.
//! [`hlr_lines`] builds a body's strokes from its edge curves and face
//! silhouettes and runs the same classifier. The view may be parallel or
//! perspective; the rules follow the exact hidden-line pipeline recorded in
//! docs/competitor-survey.md §7.
//!
//! Kernel crate: pure computation (chapter 6, rule 4), deterministic and
//! without threads.

mod body;
pub mod hidden;
mod mesh;

pub use body::{HlrLinesError, hlr_lines};
pub use hidden::{
    HlrCurve, HlrError, HlrLineKind, HlrParams, HlrSource, HlrStroke, HlrView, HlrVisibility,
    hidden_lines,
};
pub use mesh::hlr_mesh_lines;
