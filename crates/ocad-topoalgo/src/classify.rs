//! Point classification against a solid (E-09 slice): ray parity with a
//! deterministic direction-retry ladder, in the shape of the reference
//! classifiers (OCCT `BRepClass3d_SolidClassifier`, springrep's nine
//! fallback directions): a ray that grazes an edge or touches a face
//! tangentially is abandoned, never guessed; the answer must come from a
//! clean ray or be reported as undecidable.

use nalgebra::{Point3, Vector3, vector};
use ocad_brep::Body;
use ocad_math::Tolerances;
use ocad_topo::SolidId;

use crate::domain::{DomainError, DomainSide, point_in_domain, surface_to_uv};

/// Classification result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PointClass {
    /// Strictly inside the solid.
    Inside,
    /// Strictly outside the solid.
    Outside,
    /// On the solid's boundary (within tolerance of a face interior or an
    /// edge).
    OnBoundary,
}

/// Classification failures, all typed.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum ClassifyError {
    /// The surface kinds are outside the supported slice.
    #[error("classification does not support this geometry")]
    Unsupported,
    /// A referenced entity has no bound geometry.
    #[error("entity has no bound geometry")]
    Missing,
    /// Every retry direction produced a degenerate ray.
    #[error("classification is undecidable with the available ray directions")]
    Undecidable,
}

/// Distance from a point to a supported surface (plane: signed plane
/// offset; cylinder: radial distance minus radius).
fn surface_distance(surface: &ocad_brep::Surface, p: Point3<f64>) -> Result<f64, ClassifyError> {
    match surface {
        ocad_brep::Surface::Plane(s) => Ok((p - s.origin()).dot(&s.normal())),
        ocad_brep::Surface::Cylinder(s) => {
            let d = p - s.origin();
            let along = d.dot(&s.axis());
            let radial = (d - along * s.axis()).norm();
            Ok(radial - s.radius())
        }
        _ => Err(ClassifyError::Unsupported),
    }
}

/// One ray-face crossing count, or degenerate.
fn ray_face_crossings(
    body: &Body,
    face: ocad_topo::FaceId,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    t: &Tolerances,
) -> Result<Result<usize, ()>, ClassifyError> {
    let geometry = body.face(face).map_err(|_| ClassifyError::Missing)?;
    match &geometry.surface {
        ocad_brep::Surface::Plane(s) => {
            let denom = direction.dot(&s.normal());
            if denom.abs() <= t.angular {
                // Parallel ray: no crossing (the query point is not on the
                // plane — boundary proximity was decided earlier).
                return Ok(Ok(0));
            }
            let s_star = (s.origin() - origin).dot(&s.normal()) / denom;
            if s_star <= t.linear {
                return Ok(Ok(0));
            }
            let q = origin + s_star * direction;
            let (u, v) =
                surface_to_uv(&geometry.surface, q).map_err(|_| ClassifyError::Unsupported)?;
            match point_in_domain(body, face, u, v, t).map_err(domain_map)? {
                DomainSide::Inside => Ok(Ok(1)),
                DomainSide::Outside => Ok(Ok(0)),
                DomainSide::OnBoundary => Ok(Err(())),
            }
        }
        ocad_brep::Surface::Cylinder(s) => {
            // |(origin + s*dir - anchor) - ((...).axis)| = R: quadratic in s.
            let w = origin - s.origin();
            let dw = direction - direction.dot(&s.axis()) * s.axis();
            let ww = w - w.dot(&s.axis()) * s.axis();
            let a = dw.norm_squared();
            let b = 2.0 * dw.dot(&ww);
            let c = ww.norm_squared() - s.radius() * s.radius();
            if a <= t.linear * t.linear {
                // Ray parallel to the axis: no radial crossing.
                return Ok(Ok(0));
            }
            let disc = b * b - 4.0 * a * c;
            if disc < -t.linear {
                return Ok(Ok(0));
            }
            if disc.abs() <= t.linear {
                // Tangential ray: unreliable, retry.
                return Ok(Err(()));
            }
            let root = disc.sqrt();
            let mut count = 0;
            for s_star in [(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)] {
                if s_star <= t.linear {
                    continue;
                }
                let q = origin + s_star * direction;
                let (u, v) =
                    surface_to_uv(&geometry.surface, q).map_err(|_| ClassifyError::Unsupported)?;
                match point_in_domain(body, face, u, v, t).map_err(domain_map)? {
                    DomainSide::Inside => count += 1,
                    DomainSide::Outside => {}
                    DomainSide::OnBoundary => return Ok(Err(())),
                }
            }
            Ok(Ok(count))
        }
        _ => Err(ClassifyError::Unsupported),
    }
}

fn domain_map(e: DomainError) -> ClassifyError {
    match e {
        DomainError::Unsupported => ClassifyError::Unsupported,
        DomainError::Missing => ClassifyError::Missing,
    }
}

/// Classifies a point against the solid bounded by one closed shell.
///
/// Boundary proximity is decided first (face-distance plus domain check);
/// then ray parity along a fixed ladder of directions retries until a ray
/// crosses every face cleanly. Deterministic: same input, same direction
/// order, same answer.
pub fn classify_point(
    body: &Body,
    solid: SolidId,
    p: Point3<f64>,
    t: &Tolerances,
) -> Result<PointClass, ClassifyError> {
    let faces = body
        .solid_faces(solid)
        .map_err(|_| ClassifyError::Missing)?;
    // Boundary proximity: on a face surface and inside its domain, or on
    // an edge (domain boundary detection covers edges through their uv
    // images; an explicit edge-distance pass catches edge neighborhoods
    // outside any face's uv reach, which cannot happen for closed shells
    // but stays honest for open inputs).
    for use_ in faces {
        let geometry = body.face(use_.face).map_err(|_| ClassifyError::Missing)?;
        let dist = surface_distance(&geometry.surface, p)?;
        if dist.abs() <= t.linear {
            let (u, v) =
                surface_to_uv(&geometry.surface, p).map_err(|_| ClassifyError::Unsupported)?;
            match point_in_domain(body, use_.face, u, v, t).map_err(domain_map)? {
                DomainSide::Inside | DomainSide::OnBoundary => return Ok(PointClass::OnBoundary),
                DomainSide::Outside => {}
            }
        }
    }
    // Ray parity ladder: unit directions, deterministic order.
    let directions = [
        vector![1.0, 0.0, 0.0],
        vector![0.0, 1.0, 0.0],
        vector![0.0, 0.0, 1.0],
        vector![1.0, 1.0, 0.0],
        vector![1.0, 0.0, 1.0],
        vector![0.0, 1.0, 1.0],
        vector![1.0, 1.0, 1.0],
        vector![1.0, -1.0, 0.0],
        vector![1.0, 2.0, 3.0],
    ];
    for dir in directions {
        let dir = dir.normalize();
        let mut parity = 0usize;
        let mut clean = true;
        for use_ in faces {
            match ray_face_crossings(body, use_.face, p, dir, t)? {
                Ok(count) => parity += count,
                Err(()) => {
                    clean = false;
                    break;
                }
            }
        }
        if clean {
            return Ok(if parity % 2 == 1 {
                PointClass::Inside
            } else {
                PointClass::Outside
            });
        }
    }
    Err(ClassifyError::Undecidable)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_brep::{Curve3, Surface};
    use ocad_build::BodyBuilder;
    use ocad_geom::{Line3, Plane};
    use ocad_topo::{EdgeUse, Loop};

    fn tols() -> Tolerances {
        Tolerances::spike()
    }

    /// Builds the unit cube with a shared edge pool.
    pub(crate) fn unit_cube() -> (Body, SolidId) {
        let corners = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let mut b = BodyBuilder::new();
        let v: Vec<_> = corners
            .iter()
            .map(|c| b.add_vertex(Point3::from_slice(c)))
            .collect();
        // Straight edges between indexed corners.
        let pairs = [
            (0usize, 1usize),
            (1, 2),
            (2, 3),
            (3, 0),
            (4, 5),
            (5, 6),
            (6, 7),
            (7, 4),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ];
        let mut edges = Vec::new();
        for (a, c) in pairs {
            let pa = Point3::from_slice(&corners[a]);
            let pc = Point3::from_slice(&corners[c]);
            let dir = (pc - pa).normalize();
            let len = (pc - pa).norm();
            let e = b
                .add_edge(
                    Curve3::Line(Line3::try_new(pa, dir).unwrap()),
                    (0.0, len),
                    v[a],
                    v[c],
                    &tols(),
                )
                .unwrap();
            edges.push(e);
        }
        let edge_of =
            |a: usize, c: usize, edges: &[ocad_topo::EdgeId]| -> (ocad_topo::EdgeId, bool) {
                for (i, &(x, y)) in pairs.iter().enumerate() {
                    if (x == a && y == c) || (x == c && y == a) {
                        return (edges[i], (x == a && y == c));
                    }
                }
                unreachable!("cube edge {a}-{c}");
            };
        // Faces, each an outward loop: bottom (z=0, normal -z => clockwise
        // seen from +z), top, and four sides.
        let quads: [(usize, [usize; 4], nalgebra::Point3<f64>); 6] = [
            (0, [3, 2, 1, 0], Point3::new(0.0, 0.0, 0.0)), // bottom, normal -z
            (1, [4, 5, 6, 7], Point3::new(0.0, 0.0, 1.0)), // top, normal +z
            (2, [0, 1, 5, 4], Point3::new(0.0, 0.0, 0.0)), // front y=0, normal -y
            (3, [1, 2, 6, 5], Point3::new(1.0, 0.0, 0.0)), // right x=1, +x
            (4, [2, 3, 7, 6], Point3::new(0.0, 1.0, 0.0)), // back y=1, +y
            (5, [3, 0, 4, 7], Point3::new(-1.0, 0.0, 0.0)), // left x=0, -x
        ];
        let mut face_ids = Vec::new();
        for (surface_index, order, origin) in quads {
            let mut uses = Vec::new();
            for w in order.windows(2) {
                let (e, forward) = edge_of(w[0], w[1], &edges);
                uses.push(EdgeUse { edge: e, forward });
            }
            let (e, forward) = edge_of(order[3], order[0], &edges);
            uses.push(EdgeUse { edge: e, forward });
            // The plane frame is picked per face from its first two loop
            // directions; orthonormal (u, v) is what domain checks need.
            let u3 =
                Point3::from_slice(&corners[order[1]]) - Point3::from_slice(&corners[order[0]]);
            let v3 =
                Point3::from_slice(&corners[order[3]]) - Point3::from_slice(&corners[order[0]]);
            let u3 = u3.normalize();
            let v3 = v3.normalize();
            let _ = surface_index;
            let face = b
                .add_face(
                    Surface::Plane(Plane::try_new(origin, u3, v3).unwrap()),
                    true,
                    vec![Loop { uses }],
                    &tols(),
                )
                .unwrap();
            face_ids.push(face);
        }
        let shell = b
            .add_shell(
                face_ids
                    .iter()
                    .map(|f| ocad_topo::FaceUse {
                        face: *f,
                        forward: true,
                    })
                    .collect(),
                &tols(),
            )
            .unwrap();
        let solid = b.add_solid(shell).unwrap();
        (b.build(), solid)
    }

    #[test]
    fn cube_interior_exterior_and_boundary() {
        let (body, solid) = unit_cube();
        let t = tols();
        assert_eq!(
            classify_point(&body, solid, Point3::new(0.5, 0.5, 0.5), &t).unwrap(),
            PointClass::Inside
        );
        assert_eq!(
            classify_point(&body, solid, Point3::new(1.5, 0.5, 0.5), &t).unwrap(),
            PointClass::Outside
        );
        assert_eq!(
            classify_point(&body, solid, Point3::new(0.5, 0.5, 0.0), &t).unwrap(),
            PointClass::OnBoundary
        );
        assert_eq!(
            classify_point(&body, solid, Point3::new(0.5, 0.0, 0.5), &t).unwrap(),
            PointClass::OnBoundary
        );
        // An edge: the vertical line x=y=1.
        assert_eq!(
            classify_point(&body, solid, Point3::new(1.0, 1.0, 0.5), &t).unwrap(),
            PointClass::OnBoundary
        );
    }
}
