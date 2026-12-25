//! Similarity and general affine body transforms (O-701, O-703).
//!
//! These signatures are the kernel-side API for the conformance adapter and
//! the SolidCraft backend adapter. [`similarity_body`] and [`mirrored_body`]
//! are implemented; [`affine_body`] returns [`TransformError::NotImplemented`]
//! until general affine maps land. No transform silently returns the input
//! body.

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::{Body, Pcurve};
use ocad_math::{Rigid3, Similarity3, Tolerances};
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, ShellId, SolidId, VertexId};

/// Typed failures of the body transform operations.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum TransformError {
    /// The API exists but the implementation has not landed.
    #[error("{operation} is not implemented")]
    NotImplemented {
        /// Operation name as the operation catalogue and protocol use it.
        operation: &'static str,
    },
    /// The linear part is singular or not finite.
    #[error("the transform is singular or not finite")]
    Singular,
    /// A carrier has no exact form under this transform.
    #[error("a body carrier has no exact form under this transform")]
    UnsupportedCarrier,
}

/// Moves a body by a similarity `p -> scale * rotation * p + translation`:
/// the scaling about the origin first ([`crate::scale`]: scaled carriers,
/// mapped parameter ranges, windows and pcurves, scaled tolerances), then
/// the rigid motion. The rotation must be orthonormal with determinant +1
/// and the scale finite and positive; a mirror goes through
/// [`mirrored_body`].
pub fn similarity_body(
    body: &Body,
    transform: &Similarity3,
    _tolerances: &Tolerances,
) -> Result<Body, TransformError> {
    let rotation = transform.rotation;
    let gram = rotation.transpose() * rotation;
    let proper = rotation.iter().all(|c| c.is_finite())
        && (gram - Matrix3::identity()).norm() <= 1.0e-9
        && rotation.determinant() > 0.0;
    if !proper
        || !(transform.scale.is_finite() && transform.scale > 0.0)
        || !transform.translation.iter().all(|c| c.is_finite())
    {
        return Err(TransformError::Singular);
    }
    let scaled = if transform.scale == 1.0 {
        body.clone()
    } else {
        crate::scale::scaled_body(body, Point3::origin(), transform.scale).map_err(|error| {
            match error {
                crate::scale::ScaleError::InvalidFactor => TransformError::Singular,
                _ => TransformError::UnsupportedCarrier,
            }
        })?
    };
    let rigid = Rigid3::new(rotation, transform.translation);
    Ok(crate::transformed_body(&scaled, &rigid))
}

/// The image of one carrier under the reflection, and whether it is turned.
///
/// The carriers of revolution keep a right-handed frame, which the kernel's
/// closed-form measures and inverses assume: the image is `F S(-u, v)`,
/// built on the frame `(F x, -F y, F z)`, so its parametrization normal is
/// the image of the original one and the face keeps its sense. Planes and
/// splines map with their parametrization unchanged, so their normal turns
/// against the material and the face's sense flips.
fn mirrored_surface(
    mirror: &crate::Mirror,
    surface: &ocad_brep::Surface,
) -> Result<(ocad_brep::Surface, bool), TransformError> {
    use ocad_brep::Surface;
    let fail = |_| TransformError::UnsupportedCarrier;
    let turned = match surface {
        Surface::Cylinder(c) => Surface::Cylinder(
            ocad_geom::Cylinder::try_new(
                mirror.apply_point(c.origin()),
                mirror.apply_vector(c.axis()),
                mirror.apply_vector(c.x_dir()),
                -mirror.apply_vector(c.y_dir()),
                c.radius(),
            )
            .map_err(fail)?,
        ),
        Surface::Cone(c) => Surface::Cone(
            ocad_geom::Cone::try_new(
                mirror.apply_point(c.apex()),
                mirror.apply_vector(c.axis()),
                mirror.apply_vector(c.x_dir()),
                -mirror.apply_vector(c.y_dir()),
                c.semi_angle(),
            )
            .map_err(fail)?,
        ),
        Surface::Sphere(s) => Surface::Sphere(
            ocad_geom::Sphere::try_new(
                mirror.apply_point(s.center()),
                mirror.apply_vector(s.x_dir()),
                -mirror.apply_vector(s.y_dir()),
                mirror.apply_vector(s.z_dir()),
                s.radius(),
            )
            .map_err(fail)?,
        ),
        Surface::Torus(t) => Surface::Torus(
            ocad_geom::Torus::try_new(
                mirror.apply_point(t.center()),
                mirror.apply_vector(t.x_dir()),
                -mirror.apply_vector(t.y_dir()),
                mirror.apply_vector(t.z_dir()),
                t.major_radius(),
                t.minor_radius(),
            )
            .map_err(fail)?,
        ),
        other => {
            let image = mirror
                .surface(other)
                .ok_or(TransformError::UnsupportedCarrier)?;
            return Ok((image, false));
        }
    };
    Ok((turned, true))
}

/// The mirror image of a body across the plane through `point` square to
/// `normal`, still a valid solid with its faces facing outward.
///
/// Every carrier maps to an exact image ([`mirrored_surface`] says which
/// keep their sense and which flip it). The reflection reverses handedness,
/// so each loop is traversed backwards to keep the face on the loop's left,
/// and seam pcurves follow their uses. Carriers without an exact image, and
/// pcurves on a turned carrier, refuse the whole transform.
pub fn mirrored_body(
    body: &Body,
    point: Point3<f64>,
    normal: Vector3<f64>,
) -> Result<Body, TransformError> {
    let mirror = crate::Mirror::across_plane(point, normal).ok_or(TransformError::Singular)?;
    let topo = body.topo();
    let mut out = Body::new();
    for index in 0..topo.len_vertices() {
        let vertex = VertexId(index as u32);
        let p = body
            .point(vertex)
            .map_err(|_| TransformError::UnsupportedCarrier)?;
        let tolerance = body
            .vertex_tolerance(vertex)
            .unwrap_or(ocad_brep::DEFAULT_VERTEX_TOLERANCE);
        out.add_vertex_with_tolerance(mirror.apply_point(p), tolerance);
    }
    for index in 0..topo.len_edges() {
        let edge = EdgeId(index as u32);
        let (Some(start), Some(end)) = (topo.edge_start(edge), topo.edge_end(edge)) else {
            return Err(TransformError::UnsupportedCarrier);
        };
        let geometry = body
            .edge(edge)
            .map_err(|_| TransformError::UnsupportedCarrier)?;
        let added = if geometry.degenerated {
            out.add_degenerated_edge(start, geometry.tolerance)
        } else {
            let curve = mirror
                .curve(&geometry.curve)
                .ok_or(TransformError::UnsupportedCarrier)?;
            out.add_edge(start, end, curve, geometry.range, geometry.tolerance)
        };
        if added.is_none() {
            return Err(TransformError::UnsupportedCarrier);
        }
    }
    let reversed = |loop_: &Loop| Loop {
        uses: loop_
            .uses
            .iter()
            .rev()
            .map(|use_| EdgeUse {
                edge: use_.edge,
                sense: use_.sense.flipped(),
            })
            .collect(),
    };
    for index in 0..topo.len_faces() {
        let face = FaceId(index as u32);
        let geometry = body
            .face(face)
            .map_err(|_| TransformError::UnsupportedCarrier)?;
        let (surface, turned) = mirrored_surface(&mirror, &geometry.surface)?;
        if turned && !geometry.pcurves.is_empty() {
            // A turned carrier reads its pcurves with `u` negated, which
            // the 2D curve kinds do not offer yet.
            return Err(TransformError::UnsupportedCarrier);
        }
        let loops = topo
            .face_loops(face)
            .unwrap_or(&[])
            .iter()
            .map(reversed)
            .collect();
        let sense = if turned {
            geometry.sense
        } else {
            !geometry.sense
        };
        let added = out.add_face(loops, surface, sense, geometry.tolerance);
        if let Some(internal) = topo.face_internal_loops(face) {
            for loop_ in internal {
                out.add_internal_loop(added, reversed(loop_))
                    .map_err(|_| TransformError::UnsupportedCarrier)?;
            }
        }
        let window = match geometry.window {
            Some((u0, u1, v0, v1)) if turned => Some((-u1, -u0, v0, v1)),
            window => window,
        };
        out.set_face_window(added, window)
            .map_err(|_| TransformError::UnsupportedCarrier)?;
        out.set_face_outer(added, geometry.outer.clone())
            .map_err(|_| TransformError::UnsupportedCarrier)?;
        for pcurve in &geometry.pcurves {
            let mirrored = Pcurve {
                sense: pcurve.sense.map(ocad_topo::Sense::flipped),
                ..pcurve.clone()
            };
            out.add_face_pcurve(added, mirrored)
                .map_err(|_| TransformError::UnsupportedCarrier)?;
        }
    }
    for index in 0..topo.len_shells() {
        let shell = ShellId(index as u32);
        let faces: Vec<FaceUse> = topo.shell_faces(shell).unwrap_or(&[]).to_vec();
        let tolerance = body
            .shell_tolerance(shell)
            .unwrap_or(ocad_brep::DEFAULT_VERTEX_TOLERANCE);
        out.add_shell(faces, tolerance);
    }
    for index in 0..topo.len_solids() {
        let solid = SolidId(index as u32);
        let shell = topo
            .solid_shell(solid)
            .ok_or(TransformError::UnsupportedCarrier)?;
        let voids = topo.solid_voids(solid).unwrap_or(&[]).to_vec();
        out.add_solid_with_voids(shell, voids)
            .ok_or(TransformError::UnsupportedCarrier)?;
    }
    Ok(out)
}

/// Maps a body by `p -> linear * p + translation`, including stretches,
/// shears and mirrors.
///
/// API placeholder: returns [`TransformError::NotImplemented`] until the
/// general affine transform lands.
pub fn affine_body(
    body: &Body,
    linear: &Matrix3<f64>,
    translation: &Vector3<f64>,
    tolerances: &Tolerances,
) -> Result<Body, TransformError> {
    let _ = (body, linear, translation, tolerances);
    Err(TransformError::NotImplemented {
        operation: "affine",
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_box() -> Result<Body, String> {
        crate::prim::box_solid([0.0; 3], 10.0, 10.0, 10.0).map_err(|error| error.to_string())
    }

    #[test]
    fn transform_stubs_return_not_implemented() -> Result<(), String> {
        let body = sample_box()?;
        let tolerances = Tolerances::spike();
        assert_eq!(
            similarity_body(&body, &Similarity3::identity(), &tolerances)
                .map(|moved| moved.topo().len_faces()),
            Ok(6)
        );
        assert!(matches!(
            affine_body(&body, &Matrix3::identity(), &Vector3::zeros(), &tolerances),
            Err(TransformError::NotImplemented {
                operation: "affine"
            })
        ));
        Ok(())
    }
}
