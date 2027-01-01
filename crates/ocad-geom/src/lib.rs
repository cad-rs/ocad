//! Geometry: analytic surfaces, B-splines, and evaluation (K-02..K-04, E-01).
//!
//! Pure computation only (chapter 6, rule 4). Trig functions go through
//! `ocad_math::deterministic` (TS-11) so native and wasm agree bit-for-bit.
//!
//! See docs/requirements.md for the responsibilities of this crate.

pub mod analytic;
pub mod bspl_ops;
pub mod conics;
pub mod convert_curve;
pub mod convert_surface;
pub mod curves2d;
pub mod error;
pub mod interpolate;
pub mod offset;
pub mod port;
pub mod project;
pub mod spline;

pub use analytic::default_plane_x_dir;
pub use analytic::{
    AnalyticSurface, Circle3, Cone, Cylinder, Line3, Plane, Sphere, SurfacePoint, Torus,
};
pub use conics::{Ellipse3, Hyperbola3, Parabola3};
pub use curves2d::{
    Circle2, Curve2, Ellipse2, Hyperbola2, Line2, OffsetCurve2, Parabola2, TrimmedCurve2,
};
pub use error::GeomError;
pub use offset::{
    AnalyticOffset, CurvatureClass, OffsetCurvature, OffsetGeomError, PrincipalCurvatures,
    SurfaceJet, SurfaceMap, analytic_jet, analytic_jet_with_tolerance,
    analytic_principal_curvatures, analytic_shape_operator, analytic_shape_operator_with_tolerance,
    offset_analytic, offset_analytic_with_tolerance, offset_curvature, offset_first_derivatives,
    offset_jet, offset_jet_with_tolerance, offset_point, offset_point_with_tolerance,
    offset_principal_curvatures, offset_principal_curvatures_with_tolerance, offset_surface_map,
    offset_surface_map_with_tolerance, principal_curvatures, shape_operator,
};
pub use port::{CurveArc, CurveKind, ParamCurve2, ParamCurve3, Reversed};
pub use spline::{BSplineCurve, BSplineSurface};
