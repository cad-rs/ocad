//! Every edge of a convex polyhedron rounded by one ball.
//!
//! What the ball reaches inside the polyhedron is the polyhedron with its
//! faces moved in by the radius, grown by the ball: each face of that core
//! moved back out, a cylinder along each of its edges and a piece of a sphere
//! about each of its corners. That holds at corners of any number of edges,
//! which the core parts where the ball does not rest on all their faces at
//! once.

use super::*;
use nalgebra::Matrix3;
use ocad_math::deterministic;

/// A convex polyhedron from its faces' planes.
struct Core {
    corners: Vec<Point3<f64>>,
    /// Each face's corners in turn about its outward normal.
    rings: Vec<Vec<usize>>,
}

/// Half spaces `normal · x <= offset`.
struct HalfSpaces {
    normals: Vec<Vector3<f64>>,
    offsets: Vec<f64>,
}

/// Faces past which corners are not worth finding by trying every three.
const MOST_FACES: usize = 40;

/// `None` where the solid is no convex polyhedron with every edge named, or
/// the ball leaves no strip of some face.
pub(super) fn rounded(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let named: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if named.len() != body.topo().len_edges() {
        return Ok(None);
    }
    let near = 10.0 * match_tol(t, scale_of(body));
    let Some(spaces) = half_spaces(body, near) else {
        return Ok(None);
    };
    let Some(core) = Core::of(&spaces, radius, near) else {
        return Ok(None);
    };
    let Some(result) = core.grown(&spaces.normals, radius, t)? else {
        return Ok(None);
    };
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

/// The solid's faces as half spaces, where it is what they have in common.
fn half_spaces(body: &Body, near: f64) -> Option<HalfSpaces> {
    let topo = body.topo();
    if topo.len_solids() != 1 || topo.len_shells() != 1 || topo.len_faces() > MOST_FACES {
        return None;
    }
    let mut spaces = HalfSpaces {
        normals: Vec::new(),
        offsets: Vec::new(),
    };
    for face in (0..topo.len_faces() as u32).map(FaceId) {
        let Surface::Plane(plane) = &body.face(face).ok()?.surface else {
            return None;
        };
        if topo.face_loops(face)?.len() != 1 {
            return None;
        }
        let normal = body
            .face_outward_normal(face, plane.normal())
            .try_normalize(1.0e-12)?;
        let offset = normal.dot(&plane.origin().coords);
        let known = |k: usize| {
            normal.dot(&spaces.normals[k]) > 1.0 - 1.0e-12
                && (offset - spaces.offsets[k]).abs() <= near
        };
        if (0..spaces.normals.len()).any(known) {
            return None;
        }
        spaces.normals.push(normal);
        spaces.offsets.push(offset);
    }
    let inside = (0..topo.len_vertices() as u32).all(|vertex| {
        body.point(VertexId(vertex)).is_ok_and(|p| {
            let mut planes = spaces.normals.iter().zip(&spaces.offsets);
            planes.all(|(n, offset)| n.dot(&p.coords) <= offset + near)
        })
    });
    inside.then_some(spaces)
}

impl Core {
    /// The half spaces moved in by `radius`. `None` where one of them takes
    /// no part in what is left.
    fn of(spaces: &HalfSpaces, radius: f64, near: f64) -> Option<Core> {
        let normals = &spaces.normals;
        let offsets: Vec<f64> = spaces.offsets.iter().map(|c| c - radius).collect();
        let count = normals.len();
        let mut corners: Vec<Point3<f64>> = Vec::new();
        for i in 0..count {
            for j in i + 1..count {
                for k in j + 1..count {
                    let rows = Matrix3::from_rows(&[
                        normals[i].transpose(),
                        normals[j].transpose(),
                        normals[k].transpose(),
                    ]);
                    if rows.determinant().abs() < 1.0e-9 {
                        continue;
                    }
                    let Some(p) = rows
                        .lu()
                        .solve(&Vector3::new(offsets[i], offsets[j], offsets[k]))
                    else {
                        continue;
                    };
                    if (0..count).all(|m| normals[m].dot(&p) <= offsets[m] + near)
                        && !corners.iter().any(|c| (c.coords - p).norm() <= 10.0 * near)
                    {
                        corners.push(Point3::from(p));
                    }
                }
            }
        }
        // The planes through a corner of many faces miss one point by rounding.
        let on = |p: &Point3<f64>, m: usize| (normals[m].dot(&p.coords) - offsets[m]).abs();
        for corner in &mut corners {
            let (mut left, mut right) = (Matrix3::zeros(), Vector3::zeros());
            for m in (0..count).filter(|&m| on(corner, m) <= 100.0 * near) {
                left += normals[m] * normals[m].transpose();
                right += normals[m] * offsets[m];
            }
            *corner = Point3::from(left.lu().solve(&right)?);
        }
        let mut rings = Vec::with_capacity(count);
        for (m, normal) in normals.iter().enumerate() {
            let mut ring: Vec<usize> = (0..corners.len())
                .filter(|&c| on(&corners[c], m) <= 100.0 * near)
                .collect();
            if ring.len() < 3 {
                return None;
            }
            let middle = ring
                .iter()
                .fold(Vector3::zeros(), |sum, &c| sum + corners[c].coords)
                / ring.len() as f64;
            let x = (corners[ring[0]].coords - middle).try_normalize(1.0e-12)?;
            let y = normal.cross(&x);
            let turn = |c: usize| {
                let d = corners[c].coords - middle;
                deterministic::atan2(d.dot(&y), d.dot(&x))
            };
            ring.sort_by(|&a, &b| turn(a).total_cmp(&turn(b)));
            rings.push(ring);
        }
        Some(Core { corners, rings })
    }

    /// The core grown by a ball of `radius`. `None` where a corner's faces
    /// do not turn away from one side.
    fn grown(
        &self,
        normals: &[Vector3<f64>],
        radius: f64,
        t: &Tolerances,
    ) -> Result<Option<Body>, BlendError> {
        let mut builder = BodyBuilder::new();
        let failed =
            |_: ocad_geom::GeomError| BlendError::Degenerate("a core's rounded edge".to_string());
        let out = |face: usize, corner: usize| self.corners[corner] + normals[face] * radius;
        let mut vertices = BTreeMap::new();
        // Each face's edges, by where they start and end.
        let mut straight = BTreeMap::new();
        for (face, ring) in self.rings.iter().enumerate() {
            for &corner in ring {
                vertices.insert((face, corner), builder.add_vertex(out(face, corner)));
            }
            for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                let along = self.corners[b] - self.corners[a];
                let line = Line3::try_new(out(face, a), along.normalize()).map_err(failed)?;
                let edge = builder
                    .add_edge(
                        Curve3::Line(line),
                        (0.0, along.norm()),
                        vertices[&(face, a)],
                        vertices[&(face, b)],
                        t,
                    )
                    .map_err(map_build_error)?;
                straight.insert((face, a, b), edge);
            }
        }
        let owner: BTreeMap<(usize, usize), usize> = straight
            .keys()
            .map(|&(face, a, b)| ((a, b), face))
            .collect();
        let mut faces = Vec::new();
        for (face, ring) in self.rings.iter().enumerate() {
            let uses = ring
                .iter()
                .zip(ring.iter().cycle().skip(1))
                .map(|(&a, &b)| forward(straight[&(face, a, b)]))
                .collect();
            let x = (self.corners[ring[1]] - self.corners[ring[0]]).normalize();
            let plane =
                Plane::try_new(out(face, ring[0]), x, normals[face].cross(&x)).map_err(failed)?;
            faces.push((Surface::Plane(plane), uses));
        }
        // Each arc from one face's corner to the next face's, about the corner.
        let mut arcs = BTreeMap::new();
        for &(face, a, b) in straight.keys() {
            let Some(&other) = owner.get(&(b, a)) else {
                return Ok(None);
            };
            // At `a` the corner's boundary goes from this face to the other.
            let (n, m) = (normals[face], normals[other]);
            let axis = n.cross(&m).try_normalize(1.0e-9);
            let Some(axis) = axis else {
                return Ok(None);
            };
            let circle =
                Circle3::try_new(self.corners[a], n, axis.cross(&n), radius).map_err(failed)?;
            let turn = deterministic::atan2(n.cross(&m).norm(), n.dot(&m));
            let arc = builder
                .add_edge(
                    Curve3::Circle(circle),
                    (0.0, turn),
                    vertices[&(face, a)],
                    vertices[&(other, a)],
                    t,
                )
                .map_err(map_build_error)?;
            arcs.insert((a, face), (arc, other));
        }
        for (&(face, a, b), &edge) in &straight {
            let other = owner[&(b, a)];
            if other < face {
                continue;
            }
            let along = (self.corners[b] - self.corners[a]).normalize();
            let x = normals[face];
            let cylinder = Cylinder::try_new(self.corners[a], along, x, along.cross(&x), radius)
                .map_err(failed)?;
            let uses = vec![
                backward(edge),
                forward(arcs[&(a, face)].0),
                backward(straight[&(other, b, a)]),
                forward(arcs[&(b, other)].0),
            ];
            faces.push((Surface::Cylinder(cylinder), uses));
        }
        for corner in 0..self.corners.len() {
            let around: Vec<usize> = arcs
                .range((corner, 0)..(corner + 1, 0))
                .map(|(&(_, face), _)| face)
                .collect();
            let Some(&first) = around.first() else {
                return Ok(None);
            };
            let mut uses = Vec::new();
            let mut face = first;
            while uses.len() < around.len() {
                let (arc, next) = arcs[&(corner, face)];
                uses.push(arc);
                face = next;
            }
            let Some(middle) = middle_of(&around, normals) else {
                return Ok(None);
            };
            // The seam and the poles stay behind the corner.
            if face != first || around.iter().any(|&f| normals[f].dot(&middle) < 0.05) {
                return Ok(None);
            }
            let Some(up) = tool::any_perpendicular(middle) else {
                return Ok(None);
            };
            let sphere =
                Sphere::try_new(self.corners[corner], middle, up.cross(&middle), up, radius)
                    .map_err(failed)?;
            uses.reverse();
            faces.push((
                Surface::Sphere(sphere),
                uses.into_iter().map(backward).collect(),
            ));
        }
        let mut shell = Vec::with_capacity(faces.len());
        for (surface, uses) in faces {
            let face = builder
                .add_face(surface, true, vec![Loop { uses }], t)
                .map_err(map_build_error)?;
            shell.push(FaceUse {
                face,
                sense: Sense::Forward,
            });
        }
        let shell = builder.add_shell(shell, t).map_err(map_build_error)?;
        builder.add_solid(shell).map_err(map_build_error)?;
        Ok(Some(builder.build()))
    }
}

/// The direction whose widest angle to these faces' normals is about the
/// least: the centre of the smallest ball round them, by stepping toward the
/// farthest ever less.
fn middle_of(faces: &[usize], normals: &[Vector3<f64>]) -> Option<Vector3<f64>> {
    let mut middle = normals[*faces.first()?];
    for k in 1..200 {
        let farthest = faces.iter().map(|&f| normals[f]).max_by(|a, b| {
            let (a, b) = ((a - middle).norm_squared(), (b - middle).norm_squared());
            a.total_cmp(&b)
        })?;
        middle += (farthest - middle) / (f64::from(k) + 1.0);
    }
    middle.try_normalize(1.0e-3)
}

fn forward(edge: EdgeId) -> EdgeUse {
    EdgeUse {
        edge,
        sense: Sense::Forward,
    }
}

fn backward(edge: EdgeId) -> EdgeUse {
    EdgeUse {
        edge,
        sense: Sense::Reversed,
    }
}
