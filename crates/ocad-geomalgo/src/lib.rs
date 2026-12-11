//! Geometry algorithms (K-05; TS-19 slice): surface-surface and
//! curve-curve intersection with exact closed forms for the analytic
//! surface pairs, per docs/tech-selection.md.
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

pub mod curve_curve;
pub mod surface_surface;

pub use curve_curve::{CurveCurveHit, CurveCurvePoint, LineOrCircle, curve_curve};
pub use surface_surface::{IntersectError, SectionCurve, SurfacePairResult, intersect_analytic};
