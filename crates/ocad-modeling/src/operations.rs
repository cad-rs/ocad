//! Construction and local-edit operation surface: profiles, sweep-family
//! requests, draft, and face edits.
//!
//! These signatures are the kernel-side API for the conformance adapter,
//! the shared benchmark runner and the SolidCraft backend adapter. The
//! geometry implementations land in slices: [`extrude`] builds straight and
//! arc profiles; every other call returns [`OperationError::NotImplemented`]
//! with the operation name, never a panic or a silently unchanged body.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3};
use ocad_geom::{Curve2, Plane};
use ocad_math::{Rigid3, Tolerances};
use ocad_topo::FaceId;

/// Typed failures of the construction and local-edit operations.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum OperationError {
    /// The API exists but the implementation has not landed.
    #[error("{operation} is not implemented")]
    NotImplemented {
        /// Operation name as the operation catalogue and protocol use it.
        operation: &'static str,
    },
    /// The request has invalid arguments.
    #[error("invalid input: {reason}")]
    InvalidInput {
        /// Short reason.
        reason: String,
    },
    /// The geometry or options lie outside this operation's support.
    #[error("unsupported geometry: {reason}")]
    UnsupportedGeometry {
        /// Short reason.
        reason: String,
    },
}

/// A planar profile: a plane and closed loops of planar curve segments in its
/// `(u, v)` coordinates.
///
/// Each loop is ordered end to end; the first loop is the outer boundary and
/// later loops are holes. Segments are used as their own carriers carry
/// their parameter range (for example a [`Curve2::Trimmed`] arc).
#[derive(Debug, Clone, PartialEq)]
pub struct Profile {
    /// Plane holding the profile, with its `(u, v)` axes.
    pub plane: Plane,
    /// Closed boundary loops in plane coordinates.
    pub loops: Vec<Vec<Curve2>>,
}

impl Profile {
    /// Builds a profile on `plane` from closed loops in its coordinates.
    pub fn new(plane: Plane, loops: Vec<Vec<Curve2>>) -> Self {
        Self { plane, loops }
    }
}

/// Options for [`extrude`] (O-201).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ExtrudeOptions {
    /// Sweep the profile the same distance to both sides of its plane.
    pub symmetric: bool,
    /// Draft angle in radians away from the profile normal (zero for a prism).
    pub draft_angle: f64,
}

/// Options for [`sweep`] (O-203/O-204).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SweepOptions {
    /// Total twist in radians along the path.
    pub twist: f64,
}

/// Options for [`loft`] (O-205).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LoftOptions {
    /// Build ruled sides between consecutive sections.
    pub ruled: bool,
}

/// Extrudes a planar profile along `direction` by `distance`.
///
/// First slice: loops of straight segments (trimmed lines) and circle arcs
/// (trimmed circles, or whole circles), the first loop the outer boundary
/// and the rest holes, in either turning sense. Straight walls become
/// planes and arc walls right cylinders; an arc extruded off the profile
/// normal and a drafted extrusion return
/// [`OperationError::UnsupportedGeometry`], as does any other segment
/// carrier.
pub fn extrude(
    profile: &Profile,
    direction: Vector3<f64>,
    distance: f64,
    options: &ExtrudeOptions,
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    crate::extrude::extrude_profile(profile, direction, distance, options, tolerances)
}

/// Revolves a planar profile about an axis by `angle` radians, turning
/// right-handed about `axis_dir`.
///
/// The profile's plane must hold the axis, its `u` measured out from the
/// axis and its `v` along it, and the profile must not cross the axis.
/// Straight segments and circle arcs are turned, a whole turn or part of
/// one, into planar, cylindrical, conical, spherical and toroidal faces; a
/// part turn keeps the profile at both ends as end faces. An arc whose
/// circle crosses the axis (a spindle torus) returns
/// [`OperationError::UnsupportedGeometry`].
pub fn revolve(
    profile: &Profile,
    axis_origin: Point3<f64>,
    axis_dir: Vector3<f64>,
    angle: f64,
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    crate::revolve::revolve_profile(profile, axis_origin, axis_dir, angle, tolerances)
}

/// Sweeps a planar profile along a path of curve segments.
///
/// API placeholder: returns [`OperationError::NotImplemented`] until the
/// path-sweep implementation lands.
pub fn sweep(
    profile: &Profile,
    path: &[Curve3],
    options: &SweepOptions,
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    let _ = (profile, path, options, tolerances);
    Err(OperationError::NotImplemented { operation: "sweep" })
}

/// Screws a planar profile along an axis with `rise` per turn over `angle`
/// radians.
///
/// API placeholder: returns [`OperationError::NotImplemented`] until the
/// helical-sweep implementation lands.
pub fn screw(
    profile: &Profile,
    axis_origin: Point3<f64>,
    axis_dir: Vector3<f64>,
    rise: f64,
    angle: f64,
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    let _ = (profile, axis_origin, axis_dir, rise, angle, tolerances);
    Err(OperationError::NotImplemented { operation: "screw" })
}

/// Lofts a sequence of planar profiles into one solid.
///
/// The profile planes carry the sections' positions and orientations; the
/// order of `sections` is the loft order.
///
/// API placeholder: returns [`OperationError::NotImplemented`] until the loft
/// implementation lands.
pub fn loft(
    sections: &[Profile],
    options: &LoftOptions,
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    let _ = (sections, options, tolerances);
    Err(OperationError::NotImplemented { operation: "loft" })
}

/// Drafts `faces` about the neutral plane through `neutral_origin` with
/// normal `pull` by `angle` radians (O-505).
///
/// API placeholder: returns [`OperationError::NotImplemented`] until the
/// draft implementation lands.
pub fn draft(
    body: &Body,
    faces: &[FaceId],
    neutral_origin: Point3<f64>,
    pull: Vector3<f64>,
    angle: f64,
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    let _ = (body, faces, neutral_origin, pull, angle, tolerances);
    Err(OperationError::NotImplemented { operation: "draft" })
}

/// Moves `faces` rigidly by `transform` and rebuilds their neighbouring
/// geometry (O-603).
///
/// API placeholder: returns [`OperationError::NotImplemented`] until face
/// movement and neighbour rebuilding land.
pub fn move_faces(
    body: &Body,
    faces: &[FaceId],
    transform: &Rigid3,
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    let _ = (body, faces, transform, tolerances);
    Err(OperationError::NotImplemented {
        operation: "move_faces",
    })
}

/// Deletes `faces` and repairs the surrounding shell (O-604).
///
/// API placeholder: returns [`OperationError::NotImplemented`] until face
/// deletion and repair land.
pub fn delete_faces(
    body: &Body,
    faces: &[FaceId],
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    let _ = (body, faces, tolerances);
    Err(OperationError::NotImplemented {
        operation: "delete_faces",
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::blend::{
        fillet_conic, fillet_faces, fillet_g2, fillet_radii, fillet_setback, fillet_setback_g2,
        fillet_variable, full_round,
    };
    use ocad_geom::Line2;
    use ocad_topo::EdgeId;

    fn sample_profile() -> Result<Profile, String> {
        let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y())
            .map_err(|error| error.to_string())?;
        let line = Line2::try_new(
            nalgebra::Point2::new(0.0, 0.0),
            nalgebra::Vector2::new(1.0, 0.0),
        )
        .map_err(|error| error.to_string())?;
        Ok(Profile::new(plane, vec![vec![Curve2::Line(line)]]))
    }

    fn sample_box() -> Result<Body, String> {
        ocad_build::prim::box_solid([0.0; 3], 10.0, 10.0, 10.0).map_err(|error| error.to_string())
    }

    #[test]
    fn construction_stubs_return_not_implemented() -> Result<(), String> {
        let profile = sample_profile()?;
        let tolerances = Tolerances::spike();
        let options = ExtrudeOptions::default();
        // A loop of one untrimmed line encloses nothing.
        assert!(matches!(
            extrude(&profile, Vector3::z(), 5.0, &options, &tolerances),
            Err(OperationError::UnsupportedGeometry { .. })
        ));
        // The sample profile's plane does not hold the z axis.
        assert!(matches!(
            revolve(
                &profile,
                Point3::origin(),
                Vector3::z(),
                std::f64::consts::TAU,
                &tolerances
            ),
            Err(OperationError::UnsupportedGeometry { .. })
        ));
        assert!(matches!(
            sweep(&profile, &[], &SweepOptions::default(), &tolerances),
            Err(OperationError::NotImplemented { operation: "sweep" })
        ));
        assert!(matches!(
            screw(
                &profile,
                Point3::origin(),
                Vector3::z(),
                1.0,
                std::f64::consts::TAU,
                &tolerances
            ),
            Err(OperationError::NotImplemented { operation: "screw" })
        ));
        assert!(matches!(
            loft(&[profile], &LoftOptions::default(), &tolerances),
            Err(OperationError::NotImplemented { operation: "loft" })
        ));
        Ok(())
    }

    #[test]
    fn edit_stubs_return_not_implemented() -> Result<(), String> {
        let body = sample_box()?;
        let tolerances = Tolerances::spike();
        assert!(matches!(
            draft(&body, &[], Point3::origin(), Vector3::z(), 0.1, &tolerances),
            Err(OperationError::NotImplemented { operation: "draft" })
        ));
        assert!(matches!(
            move_faces(&body, &[], &Rigid3::identity(), &tolerances),
            Err(OperationError::NotImplemented {
                operation: "move_faces"
            })
        ));
        assert!(matches!(
            delete_faces(&body, &[], &tolerances),
            Err(OperationError::NotImplemented {
                operation: "delete_faces"
            })
        ));
        Ok(())
    }

    #[test]
    fn blend_variant_stubs_return_unsupported() -> Result<(), String> {
        let body = sample_box()?;
        let tolerances = Tolerances::spike();
        let edge = EdgeId(0);
        let face = FaceId(0);
        assert!(matches!(
            fillet_radii(&body, &[edge], &[1.0], &tolerances),
            Err(crate::blend::BlendError::Unsupported(_))
        ));
        assert!(matches!(
            fillet_variable(&body, edge, Point3::origin(), 1.0, 2.0, &tolerances),
            Err(crate::blend::BlendError::Unsupported(_))
        ));
        assert!(matches!(
            fillet_conic(&body, &[edge], 1.0, 0.5, &tolerances),
            Err(crate::blend::BlendError::Unsupported(_))
        ));
        assert!(matches!(
            fillet_g2(&body, &[edge], 1.0, 1.5, &tolerances),
            Err(crate::blend::BlendError::Unsupported(_))
        ));
        assert!(matches!(
            fillet_setback(&body, &[edge], 1.0, 2.0, &tolerances),
            Err(crate::blend::BlendError::Unsupported(_))
        ));
        assert!(matches!(
            fillet_setback_g2(&body, &[edge], 1.0, 2.0, &tolerances),
            Err(crate::blend::BlendError::Unsupported(_))
        ));
        assert!(matches!(
            fillet_faces(&body, face, face, 1.0, &tolerances),
            Err(crate::blend::BlendError::Unsupported(_))
        ));
        assert!(matches!(
            full_round(&body, face, face, face, &tolerances),
            Err(crate::blend::BlendError::Unsupported(_))
        ));
        Ok(())
    }
}
