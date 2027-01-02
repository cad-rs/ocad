//! Topology algorithms (E-09, E-04 slices): point classification against
//! solids, face-domain queries in surface parameters, and exact analytic
//! measurement. Algorithms here run on a [`ocad_brep::Body`] and never
//! create new geometry (chapter 6 rule 3).
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

pub mod bounds;
pub mod classify;
mod contact;
pub mod domain;
pub mod ef;
pub mod engine;
mod ff;
pub mod ledger;
mod make_blocks;
pub mod measure;
mod moments;
mod nearest;
mod paired;
mod pairscan;
mod pcurves;
mod phases;
mod pierce;
mod process_de;
pub mod projection;
pub mod query;
pub mod resolution;
mod ruled;
mod seated;
pub mod shared_edges;
mod shrink;
mod turned;

pub use crate::domain::{
    DomainError, DomainSide, FaceDomainCache, SweptFaceDomain, angle_in_range, count_ray_crossing,
    edge_uv_distance, on_revolution_axis, orient_face_loops, planar_arc_twice_area,
    point_in_domain, surface_param_spans, surface_to_uv, surface_to_uv_seeded,
    swept_loop_density_integral, swept_ray_carrier_hits, swept_surface_distance,
    uv_to_surface_point,
};
pub use bounds::{BodyBounds, body_bounds, body_bounds_tight, curve_bounds};
pub use classify::{
    ClassifyCache, ClassifyError, PointClass, RayFaceHit, RayFaceHits, boundaries_apart,
    classify_point, classify_point_cached, classify_point_in_body, ray_face_hits,
    ray_face_hits_prepared,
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
pub use nearest::{face_normal_at, face_samples, frame_sign};
pub use ocad_topo;
pub use pierce::SplineRayPatches;
pub use projection::{
    CurveImage, adjust_to_window, boundary_turns, fit_target, image_deviation, point_to_uv,
    project_curve, surface_periods,
};
pub use query::{
    Interference, MassMoments, QueryError, betti, centroid, closest_point, curvature_at, distance,
    edge_at, face_at, inertia, interference, mass_moments, normal_at, outward_normals_at, raycast,
    raycast_cached,
};
pub use ruled::extrusion_plane_curves;
