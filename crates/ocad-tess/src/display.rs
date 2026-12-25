//! Display-query API surface: per-face meshes with outward normals, edge
//! polylines with their adjacent faces and turns, and seam polylines.
//!
//! These signatures are the kernel-side API for the conformance adapter and
//! the SolidCraft backend adapter. The call currently returns
//! [`DisplayError::NotImplemented`] until the display assembly lands.

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_topo::{EdgeId, FaceId};

/// Typed failures of the display query.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum DisplayError {
    /// The API exists but the implementation has not landed.
    #[error("{operation} is not implemented")]
    NotImplemented {
        /// Operation name.
        operation: &'static str,
    },
    /// The tolerance is invalid.
    #[error("invalid input: {reason}")]
    InvalidInput {
        /// Short reason.
        reason: String,
    },
    /// A face or edge could not be turned into display data.
    #[error("unsupported geometry: {reason}")]
    UnsupportedGeometry {
        /// Short reason.
        reason: String,
    },
}

/// One face's display mesh, with its own vertices and normals.
#[derive(Debug, Clone, PartialEq)]
pub struct DisplayFace {
    /// Source face.
    pub face: FaceId,
    /// Face-local vertex positions.
    pub positions: Vec<Point3<f64>>,
    /// Outward unit normal at each vertex.
    pub normals: Vec<Vector3<f64>>,
    /// Triangle corner indices into `positions`.
    pub triangles: Vec<[u32; 3]>,
}

/// One edge's display polyline and the faces that bound it.
#[derive(Debug, Clone, PartialEq)]
pub struct DisplayEdge {
    /// Source edge.
    pub edge: EdgeId,
    /// Polyline points in curve-forward order.
    pub points: Vec<Point3<f64>>,
    /// Faces that use the edge.
    pub faces: Vec<FaceId>,
    /// Least and greatest signed turn between the adjacent faces, where known.
    pub turn: Option<[f64; 2]>,
    /// Whether the edge is a split edge between two faces on one surface.
    pub split: bool,
}

/// A body's display data.
#[derive(Debug, Clone, PartialEq)]
pub struct BodyDisplay {
    /// One entry per face, in face-id order.
    pub faces: Vec<DisplayFace>,
    /// One entry per non-seam edge, in edge-id order.
    pub edges: Vec<DisplayEdge>,
    /// Seam polylines.
    pub seams: Vec<Vec<Point3<f64>>>,
}

/// Builds the display data of `body` within linear deflection `tolerance`.
///
/// API placeholder: returns [`DisplayError::NotImplemented`] until display
/// assembly lands.
pub fn display_body(body: &Body, tolerance: f64) -> Result<BodyDisplay, DisplayError> {
    let _ = (body, tolerance);
    Err(DisplayError::NotImplemented {
        operation: "display",
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn display_stub_returns_not_implemented() {
        let body = Body::new();
        assert!(matches!(
            display_body(&body, 0.01),
            Err(DisplayError::NotImplemented {
                operation: "display"
            })
        ));
    }
}
