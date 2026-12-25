//! Body-level query API surface: mass properties, distances, interference,
//! sections, topology counts, normals, curvatures and ray meetings.
//!
//! These signatures are the kernel-side API for the conformance adapter,
//! the shared benchmark runner and the SolidCraft backend adapter. Each call
//! currently returns [`QueryError::NotImplemented`] with the query name until
//! its implementation lands; no query panics or returns a guessed value.

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::Body;
use ocad_math::Tolerances;

/// Typed failures of the body-level queries.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum QueryError {
    /// The API exists but the implementation has not landed.
    #[error("{query} is not implemented")]
    NotImplemented {
        /// Query name as the operation catalogue and protocol use it.
        query: &'static str,
    },
    /// The request has invalid arguments.
    #[error("invalid input: {reason}")]
    InvalidInput {
        /// Short reason.
        reason: String,
    },
    /// The geometry lies outside this query's support.
    #[error("unsupported geometry: {reason}")]
    UnsupportedGeometry {
        /// Short reason.
        reason: String,
    },
}

/// Shared volume and gap of two bodies, as [`interference`] reports them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Interference {
    /// Volume shared by both bodies, or zero when they are apart or touching.
    pub volume: f64,
    /// Least distance between a point of one body and a point of the other.
    pub gap: f64,
}

/// The balance point of a body, or `None` for an empty body.
///
/// API placeholder: returns [`QueryError::NotImplemented`] until the volume
/// moments implementation lands.
pub fn centroid(body: &Body, tolerances: &Tolerances) -> Result<Option<Point3<f64>>, QueryError> {
    let _ = (body, tolerances);
    Err(QueryError::NotImplemented { query: "centroid" })
}

/// The second-moment matrix of a body about its centroid.
///
/// API placeholder: returns [`QueryError::NotImplemented`] until the volume
/// moments implementation lands.
pub fn inertia(body: &Body, tolerances: &Tolerances) -> Result<Matrix3<f64>, QueryError> {
    let _ = (body, tolerances);
    Err(QueryError::NotImplemented { query: "inertia" })
}

/// The least distance between two bodies, their interiors included.
///
/// API placeholder: returns [`QueryError::NotImplemented`] until body-to-body
/// distance lands.
pub fn distance(a: &Body, b: &Body, tolerances: &Tolerances) -> Result<f64, QueryError> {
    let _ = (a, b, tolerances);
    Err(QueryError::NotImplemented { query: "distance" })
}

/// The point of `body` nearest `point`, the interior included.
///
/// API placeholder: returns [`QueryError::NotImplemented`] until body point
/// projection lands.
pub fn closest_point(
    body: &Body,
    point: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<Point3<f64>, QueryError> {
    let _ = (body, point, tolerances);
    Err(QueryError::NotImplemented { query: "closest" })
}

/// Shared volume and gap between two bodies.
///
/// API placeholder: returns [`QueryError::NotImplemented`] until pairwise
/// interference lands.
pub fn interference(
    a: &Body,
    b: &Body,
    tolerances: &Tolerances,
) -> Result<Interference, QueryError> {
    let _ = (a, b, tolerances);
    Err(QueryError::NotImplemented {
        query: "interference",
    })
}

/// Betti numbers `[b0, b1, b2]`: pieces, tunnels and voids.
///
/// API placeholder: returns [`QueryError::NotImplemented`] until the topology
/// count lands.
pub fn betti(body: &Body, tolerances: &Tolerances) -> Result<[u64; 3], QueryError> {
    let _ = (body, tolerances);
    Err(QueryError::NotImplemented { query: "betti" })
}

/// Area of the solid cut by the plane through `origin` with normal `normal`.
///
/// API placeholder: returns [`QueryError::NotImplemented`] until the section
/// area lands.
pub fn section_area(
    body: &Body,
    origin: Point3<f64>,
    normal: Vector3<f64>,
    tolerances: &Tolerances,
) -> Result<f64, QueryError> {
    let _ = (body, origin, normal, tolerances);
    Err(QueryError::NotImplemented {
        query: "section_area",
    })
}

/// Boundary curves of the plane cut, each as a polyline within `tolerance`.
///
/// API placeholder: returns [`QueryError::NotImplemented`] until the plane
/// section curve extraction lands.
pub fn section(
    body: &Body,
    origin: Point3<f64>,
    normal: Vector3<f64>,
    tolerance: f64,
    tolerances: &Tolerances,
) -> Result<Vec<Vec<Point3<f64>>>, QueryError> {
    let _ = (body, origin, normal, tolerance, tolerances);
    Err(QueryError::NotImplemented { query: "section" })
}

/// Outward unit normal at `point`, or `None` at a crease or off the boundary.
///
/// API placeholder: returns [`QueryError::NotImplemented`] until boundary
/// normal evaluation lands.
pub fn normal_at(
    body: &Body,
    point: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<Option<Vector3<f64>>, QueryError> {
    let _ = (body, point, tolerances);
    Err(QueryError::NotImplemented { query: "normal" })
}

/// Principal curvatures `[k1, k2]` at the nearest boundary point, or `None`
/// where that point lies on a crease.
///
/// API placeholder: returns [`QueryError::NotImplemented`] until boundary
/// curvature evaluation lands.
pub fn curvature_at(
    body: &Body,
    point: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<Option<[f64; 2]>, QueryError> {
    let _ = (body, point, tolerances);
    Err(QueryError::NotImplemented { query: "curvature" })
}

/// Distances from `origin` along `direction` to the body's faces.
///
/// API placeholder: returns [`QueryError::NotImplemented`] until solid-level
/// ray casting lands.
pub fn raycast(
    body: &Body,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    tolerances: &Tolerances,
) -> Result<Vec<f64>, QueryError> {
    let _ = (body, origin, direction, tolerances);
    Err(QueryError::NotImplemented { query: "raycast" })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_box() -> Result<Body, String> {
        ocad_build::prim::box_solid([0.0; 3], 10.0, 10.0, 10.0).map_err(|error| error.to_string())
    }

    #[test]
    fn query_stubs_return_not_implemented() -> Result<(), String> {
        let body = sample_box()?;
        let tolerances = Tolerances::spike();
        let point = Point3::new(5.0, 5.0, 5.0);
        let direction = Vector3::z();
        assert!(matches!(
            centroid(&body, &tolerances),
            Err(QueryError::NotImplemented { query: "centroid" })
        ));
        assert!(matches!(
            inertia(&body, &tolerances),
            Err(QueryError::NotImplemented { query: "inertia" })
        ));
        assert!(matches!(
            distance(&body, &body, &tolerances),
            Err(QueryError::NotImplemented { query: "distance" })
        ));
        assert!(matches!(
            closest_point(&body, point, &tolerances),
            Err(QueryError::NotImplemented { query: "closest" })
        ));
        assert!(matches!(
            interference(&body, &body, &tolerances),
            Err(QueryError::NotImplemented {
                query: "interference"
            })
        ));
        assert!(matches!(
            betti(&body, &tolerances),
            Err(QueryError::NotImplemented { query: "betti" })
        ));
        assert!(matches!(
            section_area(&body, point, direction, &tolerances),
            Err(QueryError::NotImplemented {
                query: "section_area"
            })
        ));
        assert!(matches!(
            section(&body, point, direction, 0.01, &tolerances),
            Err(QueryError::NotImplemented { query: "section" })
        ));
        assert!(matches!(
            normal_at(&body, point, &tolerances),
            Err(QueryError::NotImplemented { query: "normal" })
        ));
        assert!(matches!(
            curvature_at(&body, point, &tolerances),
            Err(QueryError::NotImplemented { query: "curvature" })
        ));
        assert!(matches!(
            raycast(&body, point, direction, &tolerances),
            Err(QueryError::NotImplemented { query: "raycast" })
        ));
        Ok(())
    }
}
