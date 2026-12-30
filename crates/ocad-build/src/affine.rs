//! Similarity and general affine body transforms (O-701, O-703).
//!
//! These signatures are the kernel-side API for the conformance adapter and
//! the SolidCraft backend adapter. [`similarity_body`] and [`mirrored_body`]
//! keep every carrier's kind; [`affine_body`] takes any invertible map and
//! turns the carriers it bends into splines. No transform silently returns
//! the input body.

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::{Body, Curve3, Pcurve};
use ocad_geom::{Circle3, Ellipse3, Line3};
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
/// Every image is exact. Lines, planes, circles and ellipses keep a closed
/// form and a cylinder becomes the extrusion of an ellipse; a cone, sphere or
/// torus becomes a rational spline. A similarity keeps every carrier's kind.
/// Offset and revolved carriers, parabolas and hyperbolas are refused, and so
/// is a cone, sphere or torus face without a seam where its parameters begin.
pub fn affine_body(
    body: &Body,
    linear: &Matrix3<f64>,
    translation: &Vector3<f64>,
    tolerances: &Tolerances,
) -> Result<Body, TransformError> {
    let finite = linear
        .iter()
        .chain(translation.iter())
        .all(|c| c.is_finite());
    let singular = linear.singular_values();
    if !finite || singular.min() <= 1.0e-12 * singular.max() {
        return Err(TransformError::Singular);
    }
    let mut linear = *linear;
    // A mirror first: the rest keeps handedness.
    let mirrored;
    let body = if linear.determinant() < 0.0 {
        linear *= Matrix3::from_diagonal(&Vector3::new(-1.0, 1.0, 1.0));
        mirrored = mirrored_body(body, Point3::origin(), Vector3::x())?;
        &mirrored
    } else {
        body
    };
    if singular.max() - singular.min() <= 1.0e-12 * singular.max() {
        let scale = linear.determinant().cbrt();
        let similarity = Similarity3 {
            rotation: linear / scale,
            scale,
            translation: *translation,
        };
        return similarity_body(body, &similarity, tolerances);
    }
    Affine {
        map: Rigid3::new(linear, *translation),
        stretch: singular.max(),
    }
    .body(body, tolerances)
}

/// Whether a map that is no similarity makes a spline of this carrier.
fn to_spline(surface: &ocad_brep::Surface) -> bool {
    use ocad_brep::Surface;
    matches!(
        surface,
        Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_)
    )
}

fn lost<E>(_: E) -> TransformError {
    TransformError::UnsupportedCarrier
}

/// An affine map that keeps handedness.
struct Affine {
    /// Carries the linear part as its rotation, which is not orthonormal:
    /// only points, vectors and spline controls may go through it.
    map: Rigid3,
    /// The most it lengthens anything.
    stretch: f64,
}

impl Affine {
    fn body(&self, body: &Body, t: &Tolerances) -> Result<Body, TransformError> {
        let topo = body.topo();
        // Circles of the faces that become splines take the splines' own
        // parameters along.
        let mut bent = std::collections::BTreeSet::new();
        for index in 0..topo.len_faces() as u32 {
            if to_spline(&body.face(FaceId(index)).map_err(lost)?.surface) {
                let loops = topo.face_loops(FaceId(index)).unwrap_or(&[]);
                bent.extend(
                    loops
                        .iter()
                        .flat_map(|l| l.uses.iter().map(|use_| use_.edge)),
                );
            }
        }
        let mut out = Body::new();
        for index in 0..topo.len_vertices() as u32 {
            let vertex = VertexId(index);
            let tolerance = body
                .vertex_tolerance(vertex)
                .unwrap_or(ocad_brep::DEFAULT_VERTEX_TOLERANCE);
            let p = body.point(vertex).map_err(lost)?;
            out.add_vertex_with_tolerance(
                self.map.apply_point(p),
                tolerance * self.stretch.max(1.0),
            );
        }
        for index in 0..topo.len_edges() as u32 {
            let edge = EdgeId(index);
            let (start, end) = topo
                .edge_start(edge)
                .zip(topo.edge_end(edge))
                .ok_or(TransformError::UnsupportedCarrier)?;
            let geometry = body.edge(edge).map_err(lost)?;
            let tolerance = geometry.tolerance * self.stretch.max(1.0);
            if geometry.degenerated {
                out.add_degenerated_edge(start, tolerance)
            } else {
                let own = match &geometry.curve {
                    Curve3::Circle(_) if bent.contains(&edge) => {
                        crate::nurbs::convert_edge_curve(&geometry.curve, geometry.range)
                            .map_err(lost)?
                    }
                    own => own.clone(),
                };
                let (curve, range) = self.curve(&own, geometry.range)?;
                out.add_edge(start, end, curve, range, tolerance)
            }
            .ok_or(TransformError::UnsupportedCarrier)?;
        }
        for index in 0..topo.len_faces() as u32 {
            let face = FaceId(index);
            let geometry = body.face(face).map_err(lost)?;
            let surface = self.surface(body, face, &geometry.surface, t)?;
            let loops = topo.face_loops(face).unwrap_or(&[]).to_vec();
            let tolerance = geometry.tolerance * self.stretch.max(1.0);
            let kept = matches!(surface, ocad_brep::Surface::Cylinder(_));
            let turned = !kept && crate::nurbs::turns_over(&geometry.surface);
            let sense = geometry.sense != turned;
            let mut told = Vec::new();
            if to_spline(&geometry.surface) {
                let range = |edge| out.edge(edge).ok().map(|geometry| geometry.range);
                told = crate::seam::seam_pcurves(body, face, (&surface, sense), range)
                    .ok_or(TransformError::UnsupportedCarrier)?;
                let near = t.linear.max(1.0e-7) * self.stretch.max(1.0);
                if !crate::seam::follow_their_edges(&out, &surface, &told, near) {
                    return Err(TransformError::UnsupportedCarrier);
                }
            }
            let made = out.add_face(loops, surface, sense, tolerance);
            for pcurve in told {
                out.add_face_pcurve(made, pcurve).map_err(lost)?;
            }
            for loop_ in topo.face_internal_loops(face).unwrap_or(&[]) {
                out.add_internal_loop(made, loop_.clone()).map_err(lost)?;
            }
            out.set_face_outer(made, geometry.outer.clone())
                .map_err(lost)?;
            if matches!(geometry.surface, ocad_brep::Surface::Spline(_)) {
                // The parameters are kept, and with them what reads them.
                out.set_face_window(made, geometry.window).map_err(lost)?;
                for pcurve in &geometry.pcurves {
                    out.add_face_pcurve(made, pcurve.clone()).map_err(lost)?;
                }
            } else if geometry.window.is_some() {
                return Err(TransformError::UnsupportedCarrier);
            }
        }
        for index in 0..topo.len_shells() as u32 {
            let shell = ShellId(index);
            let faces: Vec<FaceUse> = topo.shell_faces(shell).unwrap_or(&[]).to_vec();
            let tolerance = body
                .shell_tolerance(shell)
                .unwrap_or(ocad_brep::DEFAULT_VERTEX_TOLERANCE);
            out.add_shell(faces, tolerance);
        }
        for index in 0..topo.len_solids() as u32 {
            let solid = SolidId(index);
            let shell = topo
                .solid_shell(solid)
                .ok_or(TransformError::UnsupportedCarrier)?;
            let voids = topo.solid_voids(solid).unwrap_or(&[]).to_vec();
            out.add_solid_with_voids(shell, voids)
                .ok_or(TransformError::UnsupportedCarrier)?;
        }
        Ok(out)
    }

    /// The image of `curve` and of its parameters `range`.
    fn curve(
        &self,
        curve: &Curve3,
        range: (f64, f64),
    ) -> Result<(Curve3, (f64, f64)), TransformError> {
        Ok(match curve {
            Curve3::Line(line) => {
                let along = self.map.apply_vector(line.derivative());
                let rate = along.norm();
                let image = Line3::try_new(self.map.apply_point(line.origin()), along / rate)
                    .map_err(lost)?;
                (Curve3::Line(image), (range.0 * rate, range.1 * rate))
            }
            Curve3::Circle(c) => {
                let r = c.radius();
                self.conic(c.center(), c.x_dir() * r, c.y_dir() * r, range)?
            }
            Curve3::Ellipse(e) => {
                let (a, b) = (e.major_radius(), e.minor_radius());
                self.conic(e.center(), e.x_dir() * a, e.y_dir() * b, range)?
            }
            Curve3::Spline(spline) => (Curve3::Spline(spline.transformed(&self.map)), range),
            Curve3::Trimmed(trimmed) if trimmed.sense => self.curve(&trimmed.basis, range)?,
            _ => return Err(TransformError::UnsupportedCarrier),
        })
    }

    /// The image of `center + a cos u + b sin u`.
    fn conic(
        &self,
        center: Point3<f64>,
        a: Vector3<f64>,
        b: Vector3<f64>,
        range: (f64, f64),
    ) -> Result<(Curve3, (f64, f64)), TransformError> {
        let (a, b) = (self.map.apply_vector(a), self.map.apply_vector(b));
        let (curve, shift) = conic_of(self.map.apply_point(center), a, b)?;
        Ok((curve, (range.0 - shift, range.1 - shift)))
    }

    fn surface(
        &self,
        body: &Body,
        face: FaceId,
        surface: &ocad_brep::Surface,
        t: &Tolerances,
    ) -> Result<ocad_brep::Surface, TransformError> {
        use ocad_brep::Surface;
        Ok(match surface {
            Surface::Plane(plane) => {
                let u = self.map.apply_vector(plane.u_dir()).normalize();
                let v = self.map.apply_vector(plane.v_dir());
                let v = (v - u * v.dot(&u)).normalize();
                let origin = self.map.apply_point(plane.origin());
                Surface::Plane(ocad_geom::Plane::try_new(origin, u, v).map_err(lost)?)
            }
            Surface::Cylinder(c) => {
                let dir = self.map.apply_vector(c.axis()).normalize();
                let square = |v: Vector3<f64>| {
                    let v = self.map.apply_vector(v * c.radius());
                    v - dir * v.dot(&dir)
                };
                let origin = self.map.apply_point(c.origin());
                match conic_of(origin, square(c.x_dir()), square(c.y_dir()))?.0 {
                    Curve3::Circle(ring) => Surface::Cylinder(
                        ocad_geom::Cylinder::try_new(
                            origin,
                            dir,
                            ring.x_dir(),
                            ring.y_dir(),
                            ring.radius(),
                        )
                        .map_err(lost)?,
                    ),
                    ring => Surface::Extrusion(
                        ocad_brep::ExtrusionSurface::try_new(ring, dir).map_err(lost)?,
                    ),
                }
            }
            Surface::Extrusion(wall) => {
                let domain = wall.basis.domain();
                let (basis, _) = self.curve(&wall.basis, domain)?;
                let dir = self.map.apply_vector(wall.dir);
                Surface::Extrusion(ocad_brep::ExtrusionSurface::try_new(basis, dir).map_err(lost)?)
            }
            Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) | Surface::Spline(_) => {
                let Surface::Spline(spline) =
                    crate::nurbs::convert_face_surface(body, face, surface, t.linear)
                        .map_err(lost)?
                else {
                    return Err(TransformError::UnsupportedCarrier);
                };
                Surface::Spline(spline.transformed(&self.map))
            }
            Surface::Revolution(_) | Surface::Offset(_) => {
                return Err(TransformError::UnsupportedCarrier);
            }
        })
    }
}

/// The ellipse or circle `center + a cos u + b sin u` on its own axes, and
/// the angle of `u` its own parameter starts at.
fn conic_of(
    center: Point3<f64>,
    a: Vector3<f64>,
    b: Vector3<f64>,
) -> Result<(Curve3, f64), TransformError> {
    use ocad_math::deterministic::{atan2, cos, sin};
    let (across, spread) = (2.0 * a.dot(&b), a.norm_squared() - b.norm_squared());
    let size = a.norm_squared() + b.norm_squared();
    let round = across.hypot(spread) <= 1.0e-14 * size;
    let shift = if round {
        0.0
    } else {
        0.5 * atan2(across, spread)
    };
    let major = a * cos(shift) + b * sin(shift);
    let minor = b * cos(shift) - a * sin(shift);
    let x = major.normalize();
    let y = (minor - x * minor.dot(&x)).normalize();
    let curve = if round {
        Curve3::Circle(Circle3::try_new(center, x, y, major.norm()).map_err(lost)?)
    } else {
        Curve3::Ellipse(Ellipse3::try_new(center, x, y, major.norm(), minor.norm()).map_err(lost)?)
    };
    Ok((curve, shift))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_box() -> Result<Body, String> {
        crate::prim::box_solid([0.0; 3], 10.0, 10.0, 10.0).map_err(|error| error.to_string())
    }

    #[test]
    fn identities_keep_the_body() -> Result<(), String> {
        let body = sample_box()?;
        let tolerances = Tolerances::spike();
        assert_eq!(
            similarity_body(&body, &Similarity3::identity(), &tolerances)
                .map(|moved| moved.topo().len_faces()),
            Ok(6)
        );
        assert_eq!(
            affine_body(&body, &Matrix3::identity(), &Vector3::zeros(), &tolerances)
                .map(|moved| moved.topo().len_faces()),
            Ok(6)
        );
        assert!(matches!(
            affine_body(&body, &Matrix3::zeros(), &Vector3::zeros(), &tolerances),
            Err(TransformError::Singular)
        ));
        Ok(())
    }
}
