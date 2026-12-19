//! Hidden-line removal (E-08): visible, hidden and uncertain outline curves
//! of B-rep bodies for a view.
//!
//! [`hidden_lines_scene`] classifies caller-supplied strokes (edges,
//! silhouettes) by splitting projected crossings and ray-testing against
//! trimmed faces of placed bodies. [`hlr_scene_lines`] builds a placed
//! scene's strokes from its edge curves and face silhouettes and runs the
//! same classifier; [`hlr_lines`] is the single-body convenience form. The
//! view may be parallel or perspective; the rules follow the exact
//! hidden-line pipeline recorded in docs/competitor-survey.md §7.
//!
//! Kernel crate: pure computation (chapter 6, rule 4), deterministic and
//! without threads.

mod body;
pub mod hidden;
mod mesh;

pub use body::{HlrLinesError, hlr_lines, hlr_scene_lines, hlr_scene_lines_with_stats};
pub use hidden::{
    DEFAULT_MAX_PIECES, DEFAULT_MAX_RAYS, HlrCurve, HlrCurveShape, HlrError, HlrExactCurve,
    HlrLineKind, HlrParams, HlrPlacedBody, HlrSource, HlrStats, HlrStroke, HlrView, HlrVisibility,
    hidden_lines, hidden_lines_scene, hidden_lines_scene_with_stats,
};
pub use mesh::{hlr_mesh_lines, hlr_mesh_scene_lines, hlr_mesh_scene_lines_with_stats};
