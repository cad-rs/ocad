//! Geometry: analytic surfaces, B-splines, and evaluation (K-02..K-04, E-01).
//!
//! Pure computation only (chapter 6, rule 4). Trig functions go through
//! `ocad_math::deterministic` (TS-11) so native and wasm agree bit-for-bit.
//!
//! See docs/requirements.md for the responsibilities of this crate.

pub mod analytic;
pub mod error;
pub mod spline;

pub use analytic::{
    AnalyticSurface, Circle3, Cone, Cylinder, Line3, Plane, Sphere, SurfacePoint, Torus,
};
pub use error::GeomError;
pub use spline::{BSplineCurve, BSplineSurface};
