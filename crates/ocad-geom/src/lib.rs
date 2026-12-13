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
pub use port::{CurveKind, ParamCurve2, ParamCurve3, Reversed};
pub use spline::{BSplineCurve, BSplineSurface};
