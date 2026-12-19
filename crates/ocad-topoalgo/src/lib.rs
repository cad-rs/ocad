//! Topology algorithms (E-09, E-04 slices): point classification against
//! solids, face-domain queries in surface parameters, and exact analytic
//! measurement. Algorithms here run on a [`ocad_brep::Body`] and never
//! create new geometry (chapter 6 rule 3).
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

pub mod classify;
pub mod domain;
pub mod ef;
pub mod engine;
mod ff;
pub mod ledger;
mod make_blocks;
pub mod measure;
mod pairscan;
mod pcurves;
mod phases;
mod process_de;
pub mod projection;
pub mod shrink;

pub use classify::{
    ClassifyError, PointClass, RayFaceHit, RayFaceHits, SplineRayGrid, classify_point,
    ray_face_hits, ray_face_hits_prepared,
};
pub use domain::{
    DomainError, DomainSide, SweptFaceDomain, angle_in_range, count_ray_crossing, edge_uv_distance,
    orient_face_loops, planar_arc_twice_area, point_in_domain, surface_param_spans, surface_to_uv,
    swept_loop_density_integral, swept_ray_carrier_hits, swept_surface_distance,
    uv_to_surface_point,
};
pub use engine::{
    Phase, PhaseSummary, RunReport, SplitEngine, SummaryCounts, SummaryEdge, SummaryFace,
    SummaryVertex,
};
pub use ledger::{
    Bounds, CommonGroup, CommonPart, ContactEe, ContactEf, ContactFf, ContactVe, ContactVf,
    ContactVv, EdgeCut, EdgeSegment, FacePcurve, FfPoint, GroupId, LedgerError, RowId, RowKind,
    SectionCurve, SegmentId, ShapeRow, SplitTable, SplitTolerance,
};
pub use measure::{
    MeasureError, face_area, face_volume, solid_area, solid_length, solid_length_shared,
    solid_volume,
};
pub use ocad_topo;
pub use projection::{
    CurveImage, adjust_to_window, fit_target, image_deviation, point_to_uv, project_curve,
    surface_periods,
};
