//! Geometry algorithms (K-05; TS-19 slice): surface-surface and
//! curve-curve intersection with exact closed forms for the analytic
//! surface pairs, per docs/tech-selection.md.
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

pub mod curve_curve;
pub mod extrema;
pub mod gcc_ana;
pub mod implicit;
pub mod offset;
pub mod param_surface;
pub mod profile_blend;
pub mod surface_surface;

pub use curve_curve::{CurveCurveHit, CurveCurvePoint, LineOrCircle, curve_curve};
pub use extrema::{CurveCarrier, Extremum, PairExtrema, SideParams, SurfaceCarrier};
pub use gcc_ana::circ_2d_3_tan::{
    Circ2d3Tan, Circ2d3TanSolution, GccPosition, QualifiedCirc, QualifiedLin, Tangency,
};
pub use gcc_ana::circ_2d_3_tan::{
    circle_line_line, circle_line_point, circle_point_point, line_point_point, three_circles,
    three_lines, three_points, two_circles_line, two_circles_point, two_lines_point,
};
pub use offset::{
    Bernstein2, MAX_BERNSTEIN_DEGREE, MAX_ROUNDS, MAX_SPANS, OffsetAccuracy, OffsetDefinition,
    OffsetNet, OffsetNetError, OffsetNetOptions, elber_cohen_bound, offset_bspline,
    offset_bspline_with_options,
};
pub use param_surface::{
    KnownCurves, KnownMeeting, ParamSurface, march_imp_param, march_imp_param_beside,
    march_imp_param_in, march_param_pair, march_param_pair_beside, march_param_pair_from,
};
pub use profile_blend::{
    Chamfer2d, Fillet2d, ProfileBlendError, ProfileEdge2, ProfileKind2, chamfer_profile_2d,
    fillet_profile_2d,
};
pub use surface_surface::{
    IntersectError, QuadricForm, SectionCurve, SurfacePairResult, cylinder_cylinder_ellipse_nodes,
    implicit_value_gradient, intersect_analytic, intersect_analytic_in,
    intersect_analytic_in_with_heights,
};
pub use surface_surface::{contact_deviation, section_deviation, section_deviation_ranged};
