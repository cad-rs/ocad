//! Display-query API surface: per-face meshes with outward normals, edge
//! polylines with their adjacent faces and turns, and seam polylines.
//!
//! The kernel-side API for the conformance adapter and the SolidCraft
//! backend adapter, assembled from the body mesh ([`crate::tessellate_body`]):
//! every face on its own vertices with the mesh's analytic outward normals,
//! every edge's polyline with the faces it bounds and the signed turn
//! between their normals, and the seams apart.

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

/// Which faces of a closed mesh to turn over so that every face winds
/// outward. A closed mesh is coherent when each segment two faces share runs
/// opposite ways in them; a walk across shared segments from each
/// unvisited face settles every face relative to its neighbours, and a
/// negative enclosed volume turns the whole result. The repair reads only
/// the mesh, so it holds whichever way a carrier's parametrization faces.
pub fn outward_face_flips(mesh: &crate::BodyMesh) -> Vec<bool> {
    use std::collections::BTreeMap;
    let count = mesh.faces.len();
    // Directed segments of each face that no triangle of the face runs back.
    let mut owner: BTreeMap<(u32, u32), Vec<usize>> = BTreeMap::new();
    for (index, range) in mesh.faces.iter().enumerate() {
        // By the segment's ends, lower first, and whether it runs upwards.
        let mut segments: Vec<(u32, u32, i32)> = Vec::with_capacity(3 * range.count);
        for triangle in mesh.triangles.iter().skip(range.start).take(range.count) {
            for k in 0..3 {
                let (a, b) = (triangle[k], triangle[(k + 1) % 3]);
                segments.push((a.min(b), a.max(b), (b > a) as i32 - (b < a) as i32));
            }
        }
        segments.sort_unstable();
        for group in segments.chunk_by(|one, two| (one.0, one.1) == (two.0, two.1)) {
            let (a, b, _) = group[0];
            let net: i32 = group.iter().map(|segment| segment.2).sum();
            if net != 0 {
                let way = if net > 0 { (a, b) } else { (b, a) };
                owner.entry(way).or_default().push(index);
            }
        }
    }
    let mut flips: Vec<Option<bool>> = vec![None; count];
    for start in 0..count {
        if flips[start].is_some() {
            continue;
        }
        flips[start] = Some(false);
        let mut stack = vec![start];
        while let Some(face) = stack.pop() {
            let flipped = flips[face].unwrap_or(false);
            for ((a, b), faces) in &owner {
                if !faces.contains(&face) {
                    continue;
                }
                // A neighbour running the segment the same way is turned
                // relative to this face; one running it back agrees.
                for &other in faces.iter().filter(|&&other| other != face) {
                    if flips[other].is_none() {
                        flips[other] = Some(!flipped);
                        stack.push(other);
                    }
                }
                if let Some(back) = owner.get(&(*b, *a)) {
                    for &other in back.iter().filter(|&&other| other != face) {
                        if flips[other].is_none() {
                            flips[other] = Some(flipped);
                            stack.push(other);
                        }
                    }
                }
            }
        }
    }
    let flips: Vec<bool> = flips.into_iter().map(|f| f.unwrap_or(false)).collect();
    let mut volume = 0.0;
    for (index, range) in mesh.faces.iter().enumerate() {
        let sign = if flips[index] { -1.0 } else { 1.0 };
        for triangle in mesh.triangles.iter().skip(range.start).take(range.count) {
            let corner = |k: usize| {
                mesh.vertices
                    .get(triangle[k] as usize)
                    .map(|p| Vector3::new(p[0], p[1], p[2]))
                    .unwrap_or_else(Vector3::zeros)
            };
            volume += sign * corner(0).dot(&corner(1).cross(&corner(2))) / 6.0;
        }
    }
    if volume < 0.0 {
        flips.into_iter().map(|f| !f).collect()
    } else {
        flips
    }
}

/// Builds the display data of `body` within linear deflection `tolerance`.
///
/// Each face keeps its own vertices, one per mesh vertex and normal, so a
/// cone's apex gets one vertex per triangle, its normal that of the ruling
/// across the triangle (the mean of the triangle's other two normals). An
/// edge's turn is the angle between its two faces' outward normals at each
/// polyline point, positive where the edge is convex: there the direction
/// into the first face, `n1 x t` along that face's use, leans against the
/// second face's normal. Collapsed edges are not drawn; seams are listed
/// apart.
pub fn display_body(body: &Body, tolerance: f64) -> Result<BodyDisplay, DisplayError> {
    if !(tolerance.is_finite() && tolerance > 0.0) {
        return Err(DisplayError::InvalidInput {
            reason: "the display tolerance must be positive".to_string(),
        });
    }
    let unsupported = |reason: String| DisplayError::UnsupportedGeometry { reason };
    let params = crate::TessellationParams::new(tolerance, 0.5);
    let mesh = crate::tessellate_body(body, &params).map_err(|e| unsupported(e.to_string()))?;
    if let Some(failure) = mesh.errors.first() {
        return Err(unsupported(format!(
            "face {:?}: {}",
            failure.face, failure.reason
        )));
    }
    let flips = outward_face_flips(&mesh);
    let mut faces = Vec::with_capacity(mesh.faces.len());
    for (face_index, range) in mesh.faces.iter().enumerate() {
        let turn_over = flips.get(face_index).copied().unwrap_or(false);
        let apex = body
            .face(range.face)
            .ok()
            .and_then(|geometry| match &geometry.surface {
                ocad_brep::Surface::Cone(cone) => Some(cone.apex()),
                _ => None,
            });
        let mut local: std::collections::BTreeMap<(u32, [u64; 3]), u32> =
            std::collections::BTreeMap::new();
        let mut face = DisplayFace {
            face: range.face,
            positions: Vec::new(),
            normals: Vec::new(),
            triangles: Vec::new(),
        };
        for index in range.start..range.start + range.count {
            let (Some(&stored), Some(stored_normals)) =
                (mesh.triangles.get(index), mesh.normals.get(index))
            else {
                return Err(unsupported("the mesh lost a triangle".to_string()));
            };
            let (corners, corner_normals) = if turn_over {
                (
                    [stored[0], stored[2], stored[1]],
                    [stored_normals[0], stored_normals[2], stored_normals[1]],
                )
            } else {
                (stored, *stored_normals)
            };
            let corners = &corners;
            let mut normals = corner_normals.map(Vector3::from);
            let corner = |k: usize| {
                mesh.vertices
                    .get(corners[k] as usize)
                    .map(|p| Point3::from(*p))
                    .ok_or_else(|| unsupported("the mesh lost a vertex".to_string()))
            };
            // The triangles wind counter-clockwise seen from outside; a
            // corner normal against that winding is the carrier's normal
            // turned inward, so it is turned back.
            let facing = (corner(1)? - corner(0)?).cross(&(corner(2)? - corner(0)?));
            if facing.norm() > 0.0 {
                for normal in &mut normals {
                    if normal.dot(&facing) < 0.0 {
                        *normal = -*normal;
                    }
                }
            }
            for (k, &vertex) in corners.iter().enumerate() {
                let position = mesh
                    .vertices
                    .get(vertex as usize)
                    .map(|p| Point3::from(*p))
                    .ok_or_else(|| unsupported("the mesh lost a vertex".to_string()))?;
                if apex.is_some_and(|apex| (position - apex).norm() <= 1.0e-9) {
                    let across = normals[(k + 1) % 3] + normals[(k + 2) % 3];
                    if let Some(unit) = across.try_normalize(f64::MIN_POSITIVE) {
                        normals[k] = unit;
                    }
                }
            }
            let mut triangle = [0u32; 3];
            for (k, &vertex) in corners.iter().enumerate() {
                let normal = normals[k];
                let key = (
                    vertex,
                    [normal.x.to_bits(), normal.y.to_bits(), normal.z.to_bits()],
                );
                let next = face.positions.len() as u32;
                let slot = *local.entry(key).or_insert(next);
                if slot == next {
                    let position = mesh
                        .vertices
                        .get(vertex as usize)
                        .map(|p| Point3::from(*p))
                        .ok_or_else(|| unsupported("the mesh lost a vertex".to_string()))?;
                    face.positions.push(position);
                    face.normals.push(normal);
                }
                triangle[k] = slot;
            }
            face.triangles.push(triangle);
        }
        faces.push(face);
    }
    // Every use the faces make of every edge, in face order.
    let topo = body.topo();
    let mut uses: std::collections::BTreeMap<u32, Vec<(FaceId, bool)>> =
        std::collections::BTreeMap::new();
    for face in &faces {
        for loop_ in topo.face_loops(face.face).unwrap_or(&[]) {
            for use_ in &loop_.uses {
                uses.entry(use_.edge.0)
                    .or_default()
                    .push((face.face, use_.sense.is_forward()));
            }
        }
    }
    let face_of = |id: FaceId| faces.iter().find(|face| face.face == id);
    let normal_at = |id: FaceId, point: Point3<f64>| -> Option<Vector3<f64>> {
        let face = face_of(id)?;
        let (index, _) = face
            .positions
            .iter()
            .enumerate()
            .map(|(index, p)| (index, (p - point).norm()))
            .min_by(|a, b| a.1.total_cmp(&b.1))?;
        face.normals.get(index).copied()
    };
    let mut edges = Vec::new();
    let mut seams = Vec::new();
    for polyline in &mesh.edges {
        let degenerated = body
            .edge(polyline.edge)
            .map(|e| e.degenerated)
            .unwrap_or(true);
        if degenerated || polyline.points.len() < 2 {
            continue;
        }
        let points: Vec<Point3<f64>> = polyline.points.iter().map(|p| Point3::from(*p)).collect();
        let edge_uses = uses.get(&polyline.edge.0).cloned().unwrap_or_default();
        let one_face = edge_uses.windows(2).all(|pair| pair[0].0 == pair[1].0);
        if polyline.class == crate::EdgeClass::Seam || (edge_uses.len() >= 2 && one_face) {
            seams.push(points);
            continue;
        }
        let mut turn = None;
        let mut split = false;
        if let [(first, forward), (second, _)] = edge_uses.as_slice() {
            let surface = |id: FaceId| body.face(id).ok().map(|g| g.surface.clone());
            split = surface(*first).is_some() && surface(*first) == surface(*second);
            let mut range = [f64::INFINITY, f64::NEG_INFINITY];
            for (index, point) in points.iter().enumerate() {
                let before = points[index.saturating_sub(1)];
                let after = points[(index + 1).min(points.len() - 1)];
                let tangent = (after - before) * if *forward { 1.0 } else { -1.0 };
                let (Some(n1), Some(n2)) = (normal_at(*first, *point), normal_at(*second, *point))
                else {
                    continue;
                };
                let inward = n1.cross(&tangent);
                let angle = n1.dot(&n2).clamp(-1.0, 1.0).acos();
                let signed = if inward.dot(&n2) > 0.0 { -angle } else { angle };
                range = [range[0].min(signed), range[1].max(signed)];
            }
            if split {
                range = [0.0, 0.0];
            }
            if range[0].is_finite() {
                turn = Some(range);
            }
        }
        edges.push(DisplayEdge {
            edge: polyline.edge,
            points,
            faces: edge_uses.iter().map(|(face, _)| *face).collect(),
            turn,
            split,
        });
    }
    Ok(BodyDisplay {
        faces,
        edges,
        seams,
    })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn enclosed_volume(display: &BodyDisplay) -> f64 {
        let mut total = 0.0;
        for face in &display.faces {
            for t in &face.triangles {
                let [a, b, c] = t.map(|i| face.positions[i as usize].coords);
                total += a.dot(&b.cross(&c)) / 6.0;
            }
        }
        total
    }

    #[test]
    fn a_box_displays_six_faces_and_twelve_right_angled_edges() {
        let body = ocad_build::prim::box_solid([0.0; 3], 10.0, 20.0, 30.0).unwrap();
        let display = display_body(&body, 0.1).unwrap();
        assert_eq!(display.faces.len(), 6);
        assert_eq!(display.edges.len(), 12);
        assert!(display.seams.is_empty());
        for edge in &display.edges {
            assert_eq!(edge.faces.len(), 2);
            let turn = edge.turn.unwrap();
            assert!(
                (turn[0] - FRAC_PI_2).abs() < 1e-9 && (turn[1] - FRAC_PI_2).abs() < 1e-9,
                "{turn:?}"
            );
            assert!(!edge.split);
        }
        assert!((enclosed_volume(&display) - 6000.0).abs() < 1e-9);
    }

    // Carriers on right-handed frames mesh outward on their own; the
    // primitive cone narrowing upward (left-handed frame) leans on the
    // repair.
    #[test]
    fn primitive_meshes_wind_outward_without_repair() {
        for (name, body) in [
            (
                "widening frustum",
                ocad_build::prim::cone_solid(1.0, 3.0, 5.0).unwrap(),
            ),
            (
                "cylinder",
                ocad_build::prim::cylinder_solid(2.0, 4.0).unwrap(),
            ),
            ("sphere", ocad_build::prim::sphere_solid(2.0).unwrap()),
            ("torus", ocad_build::prim::torus_solid(5.0, 1.0).unwrap()),
        ] {
            let mesh =
                crate::tessellate_body(&body, &crate::TessellationParams::new(0.01, 0.5)).unwrap();
            assert!(mesh.errors.is_empty(), "{name}: {:?}", mesh.errors);
            assert!(
                outward_face_flips(&mesh).iter().all(|flip| !flip),
                "a face winds inward"
            );
            for (triangle, normals) in mesh.triangles.iter().zip(&mesh.normals) {
                let [a, b, c] = triangle.map(|i| Vector3::from(mesh.vertices[i as usize]));
                let facing = (b - a).cross(&(c - a));
                if facing.norm() > 1e-12 {
                    for n in normals {
                        assert!(
                            Vector3::from(*n).dot(&facing) > 0.0,
                            "a corner normal points inward"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn round_solids_display_with_exact_normals_and_their_seams() {
        let rod = ocad_build::prim::cylinder_solid(3.0, 8.0).unwrap();
        let display = display_body(&rod, 0.01).unwrap();
        assert_eq!(display.faces.len(), 3);
        assert_eq!(display.seams.len(), 1);
        assert_eq!(display.edges.len(), 2, "the two rims");
        let volume = enclosed_volume(&display);
        let exact = std::f64::consts::PI * 9.0 * 8.0;
        assert!(
            (volume - exact).abs() < 2.0 * 0.01 * 2.0 * std::f64::consts::PI * 3.0 * 11.0,
            "{volume}"
        );
        for face in &display.faces {
            for (p, n) in face.positions.iter().zip(&face.normals) {
                assert!((n.norm() - 1.0).abs() < 1e-9);
                let radial = Vector3::new(p.x, p.y, 0.0);
                if (radial.norm() - 3.0).abs() < 1e-9 && p.z > 1e-9 && p.z < 8.0 - 1e-9 {
                    assert!((n - radial / 3.0).norm() < 1e-6, "side normal {n}");
                }
            }
        }
        let ball = ocad_build::prim::sphere_solid(2.0).unwrap();
        let display = display_body(&ball, 0.01).unwrap();
        let volume = enclosed_volume(&display);
        let exact = 4.0 / 3.0 * std::f64::consts::PI * 8.0;
        let area = 4.0 * std::f64::consts::PI * 4.0;
        assert!(
            (volume - exact).abs() < 2.0 * 0.01 * area,
            "ball volume {volume}"
        );
        for face in &display.faces {
            for (p, n) in face.positions.iter().zip(&face.normals) {
                assert!((p.coords.norm() - 2.0).abs() < 1e-9, "off the ball {p}");
                assert!((n - p.coords / 2.0).norm() < 1e-6, "ball normal {n} at {p}");
            }
        }
        let cone = ocad_build::prim::cone_solid(3.0, 0.0, 5.0).unwrap();
        let display = display_body(&cone, 0.01).unwrap();
        let apex = Point3::new(0.0, 0.0, 5.0);
        let at_apex: Vec<&Vector3<f64>> = display
            .faces
            .iter()
            .flat_map(|f| f.positions.iter().zip(&f.normals))
            .filter(|(p, _)| (*p - apex).norm() < 1e-9)
            .map(|(_, n)| n)
            .collect();
        let volume = enclosed_volume(&display);
        let exact = std::f64::consts::PI * 9.0 * 5.0 / 3.0;
        // B42's bound: twice the tolerance times the area.
        let area = std::f64::consts::PI * 3.0 * (3.0 + 34.0f64.sqrt());
        assert!(
            (volume - exact).abs() < 2.0 * 0.01 * area,
            "cone volume {volume}"
        );
        assert!(at_apex.len() > 1, "one apex vertex per triangle");
        for n in at_apex {
            assert!(
                n.z > 0.0 && (n.x * n.x + n.y * n.y).sqrt() > 0.5,
                "apex normal {n}"
            );
        }
    }
}
