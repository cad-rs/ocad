//! Size checks a blend's named edges must pass before any construction.
//!
//! Two rules of the brep-conformance protocol (`doc/api.md`, `chamfer` and
//! `fillet`) are decided here, on straight edges between planar faces only;
//! the constructions judge every other edge as before:
//!
//! - A chamfer's cut runs through the line `d` back from the edge along
//!   each face. "A distance wider than a face it cuts puts that line off the
//!   face, and is refused." A line that leaves its face along only part of
//!   the edge may be cut as if the face ran on, so only a line off its face
//!   all along the edge is refused.
//! - Two fillets of one call that share a narrow face `N`, its two edges
//!   both named, leave no strip of `N` where their contacts on `N` cross.
//!   Where the faces `A` and `B` beyond those edges are parallel, no ball
//!   can bridge over `N` resting on both ("as where `A` and `B` are parallel
//!   and closer than twice `radius`"), so the ball does not fit. With `A`
//!   and `B` parallel, crossing contacts are exactly a gap between `A` and
//!   `B` narrower than the ball: the two setbacks `r cot(β/2)` and
//!   `r tan(β/2)` sum to `2r / sin β`, and the gap is the strip's width
//!   times `sin β`.

use std::collections::BTreeMap;

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, FaceId};
use ocad_topoalgo::{DomainSide, point_in_domain, surface_to_uv};

use crate::blend::{BlendError, ChamferRequest, ChamferSpec};

/// Points sampled along a contact line to tell whether any of it lies on
/// its face.
const CONTACT_SAMPLES: usize = 16;

/// A straight edge between two planar faces.
struct FlatEdge {
    start: Point3<f64>,
    end: Point3<f64>,
    /// Unit direction from `start` to `end`.
    along: Vector3<f64>,
    /// Each face with the unit direction, square to the edge in the face's
    /// plane, that runs from the edge into the face; lower face id first.
    sides: [(FaceId, Vector3<f64>); 2],
}

/// The faces each edge bounds, from the face loops.
fn faces_of_edges(body: &Body) -> BTreeMap<EdgeId, Vec<FaceId>> {
    let topo = body.topo();
    let mut map: BTreeMap<EdgeId, Vec<FaceId>> = BTreeMap::new();
    for index in 0..topo.len_faces() {
        let face = FaceId(index as u32);
        let Some(loops) = topo.face_loops(face) else {
            continue;
        };
        for loop_ in loops {
            for use_ in &loop_.uses {
                let faces = map.entry(use_.edge).or_default();
                if !faces.contains(&face) {
                    faces.push(face);
                }
            }
        }
    }
    map
}

/// The line an edge runs along, through trims.
fn straight(curve: &Curve3) -> bool {
    match curve {
        Curve3::Line(_) => true,
        Curve3::Trimmed(trimmed) => straight(&trimmed.basis),
        _ => false,
    }
}

/// Whether `p` lies on `face`, its boundary included; `None` where the
/// face cannot place it.
fn on_face(body: &Body, face: FaceId, p: Point3<f64>, t: &Tolerances) -> Option<bool> {
    let geometry = body.face(face).ok()?;
    let (u, v) = surface_to_uv(&geometry.surface, p).ok()?;
    let side = point_in_domain(body, face, u, v, t).ok()?;
    Some(side != DomainSide::Outside)
}

fn flat_edge(
    body: &Body,
    edge: EdgeId,
    faces: &BTreeMap<EdgeId, Vec<FaceId>>,
    t: &Tolerances,
) -> Option<FlatEdge> {
    let geometry = body.edge(edge).ok()?;
    if geometry.degenerated || !straight(&geometry.curve) {
        return None;
    }
    let start = geometry.curve.point(geometry.range.0).ok()?;
    let end = geometry.curve.point(geometry.range.1).ok()?;
    let length = (end - start).norm();
    if length.partial_cmp(&t.linear) != Some(std::cmp::Ordering::Greater) {
        return None;
    }
    let along = (end - start) / length;
    let mut pair = faces.get(&edge)?.clone();
    pair.sort();
    let [a, b] = pair[..] else {
        return None;
    };
    // A step into the face, short of anything the tolerance blurs and of
    // any face a blend could fit.
    let step = 100.0 * t.linear.max(1.0e-12) * (1.0 + start.coords.norm().max(end.coords.norm()));
    let mid = Point3::from((start.coords + end.coords) * 0.5);
    let into = |face: FaceId| -> Option<Vector3<f64>> {
        let Surface::Plane(plane) = &body.face(face).ok()?.surface else {
            return None;
        };
        let w = plane.normal().cross(&along);
        let w = w.try_normalize(1.0e-12)?;
        if on_face(body, face, mid + w * step, t)? {
            Some(w)
        } else if on_face(body, face, mid - w * step, t)? {
            Some(-w)
        } else {
            None
        }
    };
    Some(FlatEdge {
        start,
        end,
        along,
        sides: [(a, into(a)?), (b, into(b)?)],
    })
}

/// Whether the line `distance` back from the edge along the side's face
/// misses that face all along the edge.
fn contact_off_face(
    body: &Body,
    edge: &FlatEdge,
    side: usize,
    distance: f64,
    t: &Tolerances,
) -> bool {
    let (face, into) = edge.sides[side];
    (0..CONTACT_SAMPLES).all(|k| {
        let s = (k as f64 + 0.5) / CONTACT_SAMPLES as f64;
        let p = edge.start + (edge.end - edge.start) * s + into * distance;
        on_face(body, face, p, t) == Some(false)
    })
}

/// The distances a chamfer request cuts back along its edge's two faces,
/// lower face id first; `None` where the request names a face that is not
/// one of them (the construction reports that).
fn chamfer_distances(request: &ChamferRequest, sides: [FaceId; 2]) -> Option<[f64; 2]> {
    let (first, second) = match request.spec {
        ChamferSpec::Symmetric(d) => (d, d),
        ChamferSpec::TwoDistances(a, b) => (a, b),
        ChamferSpec::DistanceAngle { distance, angle } => (distance, distance * angle.tan()),
    };
    match request.face {
        None => Some([first, second]),
        Some(face) if face == sides[0] => Some([first, second]),
        Some(face) if face == sides[1] => Some([second, first]),
        Some(_) => None,
    }
}

/// Refuses a blend on an edge where the solid touches itself: another
/// edge runs between the same two vertices along the same curve, as where
/// two passes of a profile meet at a point and the prism carries one
/// lateral edge for each (protocol: "A blend on an edge where the solid
/// touches itself", refused by every fillet and chamfer).
pub(crate) fn check_self_touching(
    body: &Body,
    edges: &[EdgeId],
    t: &Tolerances,
) -> Result<(), BlendError> {
    let topo = body.topo();
    let ends = |edge: EdgeId| -> Option<[ocad_topo::VertexId; 2]> {
        let (a, b) = (topo.edge_start(edge)?, topo.edge_end(edge)?);
        Some(if a <= b { [a, b] } else { [b, a] })
    };
    let middle = |edge: EdgeId| -> Option<Point3<f64>> {
        let geometry = body.edge(edge).ok()?;
        let (a, b) = geometry.range;
        geometry.curve.point(0.5 * (a + b)).ok()
    };
    for &edge in edges {
        let (Some(pair), Some(at)) = (ends(edge), middle(edge)) else {
            continue;
        };
        if pair[0] == pair[1] {
            continue;
        }
        let twin = (0..topo.len_edges())
            .map(|i| EdgeId(i as u32))
            .any(|other| {
                other != edge
                    && ends(other) == Some(pair)
                    && middle(other).is_some_and(|m| (m - at).norm() <= 10.0 * t.linear)
            });
        if twin {
            return Err(BlendError::InvalidInput(
                "the solid touches itself along the edge".to_string(),
            ));
        }
    }
    Ok(())
}

/// Refuses a chamfer whose cut line lies off a planar face all along a
/// straight edge. Pieces of one line between the same faces are one edge: the
/// last of them may run out beside an earlier blend.
pub(crate) fn check_chamfer_contacts(
    body: &Body,
    requests: &[ChamferRequest],
    t: &Tolerances,
) -> Result<(), BlendError> {
    let faces = faces_of_edges(body);
    let mut judged: Vec<(FlatEdge, [bool; 2])> = Vec::new();
    for request in requests {
        let Some(edge) = flat_edge(body, request.edge, &faces, t) else {
            continue;
        };
        let sides = [edge.sides[0].0, edge.sides[1].0];
        let Some(distances) = chamfer_distances(request, sides) else {
            continue;
        };
        let off = [0, 1].map(|side| {
            let distance = distances[side];
            let sound = distance.is_finite() && distance > 0.0;
            sound && contact_off_face(body, &edge, side, distance, t)
        });
        judged.push((edge, off));
    }
    let one_line = |a: &FlatEdge, b: &FlatEdge| {
        let aside = (b.start - a.start).cross(&a.along).norm();
        a.sides[0].0 == b.sides[0].0
            && a.sides[1].0 == b.sides[1].0
            && a.along.cross(&b.along).norm() <= 1.0e-9
            && aside <= t.linear
    };
    for (edge, off) in &judged {
        for side in 0..2 {
            let mut line = judged.iter().filter(|(other, _)| one_line(edge, other));
            if off[side] && line.all(|(_, off)| off[side]) {
                return Err(BlendError::InvalidInput(
                    "the chamfer distance is wider than a face it cuts".to_string(),
                ));
            }
        }
    }
    Ok(())
}

/// The setback `r cot(β/2)` of a ball of `radius` from the edge, the same
/// along either face, `β` the angle between the two faces' directions away
/// from the edge.
fn setback(edge: &FlatEdge, radius: f64) -> f64 {
    let cos = edge.sides[0].1.dot(&edge.sides[1].1).clamp(-1.0, 1.0);
    radius / (0.5 * cos.acos()).tan()
}

/// Refuses fillets of one call on both edges of a planar face, the faces
/// beyond parallel, whose contacts on that face cross.
pub(crate) fn check_fillet_strips(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Result<(), BlendError> {
    let faces = faces_of_edges(body);
    let mut flats: Vec<FlatEdge> = Vec::new();
    for &edge in edges {
        if let Some(flat) = flat_edge(body, edge, &faces, t) {
            flats.push(flat);
        }
    }
    let normal = |face: FaceId| match body.face(face).map(|g| &g.surface) {
        Ok(Surface::Plane(plane)) => Some(plane.normal()),
        _ => None,
    };
    for (i, first) in flats.iter().enumerate() {
        for second in &flats[i + 1..] {
            if first.along.cross(&second.along).norm() > 1.0e-9 {
                continue;
            }
            for (side_1, &(shared, into_1)) in first.sides.iter().enumerate() {
                let Some(side_2) = second.sides.iter().position(|&(f, _)| f == shared) else {
                    continue;
                };
                let width = (second.start - first.start).dot(&into_1);
                if width.partial_cmp(&t.linear) != Some(std::cmp::Ordering::Greater)
                    || second.sides[side_2].1.dot(&into_1) > -1.0e-9
                {
                    continue;
                }
                // The two edges must face each other over a common stretch.
                let span = |e: &FlatEdge| {
                    let (a, b) = (
                        (e.start - first.start).dot(&first.along),
                        (e.end - first.start).dot(&first.along),
                    );
                    (a.min(b), a.max(b))
                };
                let (a0, a1) = span(first);
                let (b0, b1) = span(second);
                if a1.min(b1) - a0.max(b0) <= t.linear {
                    continue;
                }
                let reach = setback(first, radius) + setback(second, radius);
                if reach <= width + t.linear {
                    continue;
                }
                let beyond_1 = first.sides[1 - side_1].0;
                let beyond_2 = second.sides[1 - side_2].0;
                let (Some(n1), Some(n2)) = (normal(beyond_1), normal(beyond_2)) else {
                    continue;
                };
                if n1.cross(&n2).norm() <= 1.0e-9 {
                    return Err(BlendError::InvalidInput(
                        "the ball does not fit between the parallel faces beside a face too \
                         narrow for it"
                            .to_string(),
                    ));
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::blend::{chamfer, chamfer_edges, fillet};
    use ocad_build::prim::box_solid;

    fn edge(body: &Body, p: [f64; 3]) -> EdgeId {
        ocad_topoalgo::edge_at(body, Point3::from(p), 1.0e-6)
            .unwrap()
            .expect("the point names an edge")
    }

    fn face(body: &Body, p: [f64; 3], t: &Tolerances) -> FaceId {
        ocad_topoalgo::face_at(body, Point3::from(p), 1.0e-6, t)
            .unwrap()
            .expect("the point names a face")
    }

    /// The suite's `chamfers/distance-running-off-its-faces`: a box's
    /// upright edge cut 9.67 back along faces 7.11 and 6.61 wide.
    #[test]
    fn a_chamfer_wider_than_a_face_is_refused_and_one_as_wide_is_not() {
        let t = Tolerances::spike();
        let (w, d, h) = (7.109091271589451, 6.608716930049072, 6.530197784983561);
        let body = box_solid([0.0; 3], w, d, h).unwrap();
        let upright = edge(&body, [w, d, 0.5 * h]);
        let refused = chamfer(
            &body,
            &[upright],
            ChamferSpec::Symmetric(9.669227570333554),
            &t,
        );
        assert!(
            matches!(refused, Err(BlendError::InvalidInput(_))),
            "{refused:?}"
        );
        for distance in [6.0, d] {
            let request = ChamferRequest {
                edge: upright,
                spec: ChamferSpec::Symmetric(distance),
                face: None,
            };
            assert!(
                check_chamfer_contacts(&body, &[request], &t).is_ok(),
                "{distance}"
            );
        }
        assert!(chamfer(&body, &[upright], ChamferSpec::Symmetric(6.0), &t).is_ok());
    }

    /// The suite's `chamfers/two-distance-cut-running-off-a-face`: the
    /// named face takes the first distance, wider than that face.
    #[test]
    fn an_uneven_chamfer_is_judged_on_the_face_each_distance_cuts() {
        let t = Tolerances::spike();
        let (w, d, h) = (3.74412242232978, 3.213869128491953, 5.229575612573598);
        let body = box_solid([0.0; 3], w, d, h).unwrap();
        let upright = edge(&body, [w, d, 0.5 * h]);
        let side = face(&body, [w, 0.5 * d, 0.5 * h], &t);
        let request = |d1: f64, d2: f64| ChamferRequest {
            edge: upright,
            spec: ChamferSpec::TwoDistances(d1, d2),
            face: Some(side),
        };
        let refused = chamfer_edges(&body, &[request(3.813065497869421, 0.9641607385475859)], &t);
        assert!(
            matches!(refused, Err(BlendError::InvalidInput(_))),
            "{refused:?}"
        );
        // Swapped, the wide distance runs along the face 3.74 wide, and fits.
        let swapped = request(0.9641607385475859, 3.6);
        assert!(check_chamfer_contacts(&body, &[swapped], &t).is_ok());
    }

    /// The suite's `fillets/rejects-radius-past-half-width`: both upright
    /// edges of a face 3.11 wide, filleted past half that width.
    #[test]
    fn two_fillets_crossing_on_a_strip_between_parallel_faces_are_refused() {
        let t = Tolerances::spike();
        let (w, top, h) = (3.1126655241183503, 8.963205318329653, 3.4105316937344012);
        let body = box_solid([0.0; 3], w, top, h).unwrap();
        let pair = [
            edge(&body, [w, top, 0.5 * h]),
            edge(&body, [0.0, top, 0.5 * h]),
        ];
        let refused = fillet(&body, &pair, 0.5 * w * 1.001, &t);
        assert!(
            matches!(refused, Err(BlendError::InvalidInput(_))),
            "{refused:?}"
        );
        for radius in [0.5 * w, 0.45 * w] {
            assert!(
                check_fillet_strips(&body, &pair, radius, &t).is_ok(),
                "{radius}"
            );
        }
        // Edges that do not share a face are never judged together.
        let apart = [
            edge(&body, [w, top, 0.5 * h]),
            edge(&body, [0.0, 0.0, 0.5 * h]),
        ];
        assert!(check_fillet_strips(&body, &apart, 0.9 * w, &t).is_ok());
    }

    /// The suite's `edge-where-the-solid-touches-itself`: two cubes of side
    /// `s` meeting only along the upright line `x = y = s`, as one prism.
    fn touching_cubes(s: f64, t: &Tolerances) -> Body {
        use crate::operations::{ExtrudeOptions, Profile, extrude};
        use ocad_geom::{Curve2, Line2, Plane, TrimmedCurve2};
        let corners = [
            [0.0, 0.0],
            [s, 0.0],
            [s, s],
            [2.0 * s, s],
            [2.0 * s, 2.0 * s],
            [s, 2.0 * s],
            [s, s],
            [0.0, s],
        ];
        let sides = (0..corners.len())
            .map(|i| {
                let (a, b) = (corners[i], corners[(i + 1) % corners.len()]);
                let (a, b) = (nalgebra::Point2::from(a), nalgebra::Point2::from(b));
                let line = Line2::try_new(a, (b - a).normalize()).unwrap();
                Curve2::Trimmed(Box::new(TrimmedCurve2 {
                    basis: Curve2::Line(line),
                    u1: 0.0,
                    u2: (b - a).norm(),
                    sense: true,
                }))
            })
            .collect();
        let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let profile = Profile::new(plane, vec![sides]);
        extrude(&profile, Vector3::z(), s, &ExtrudeOptions::default(), t).unwrap()
    }

    #[test]
    fn blends_on_the_edge_where_a_solid_touches_itself_are_refused() {
        let t = Tolerances::spike();
        let s = 6.0;
        let body = touching_cubes(s, &t);
        let shared = edge(&body, [s, s, 0.5 * s]);
        for refused in [
            fillet(&body, &[shared], 1.0, &t),
            chamfer(&body, &[shared], ChamferSpec::Symmetric(1.0), &t),
        ] {
            assert!(
                matches!(refused, Err(BlendError::InvalidInput(_))),
                "{refused:?}"
            );
        }
        // The far upright edge of one cube rounds as on any prism.
        let far = edge(&body, [0.0, 0.0, 0.5 * s]);
        let r = 1.2;
        let rounded = fillet(&body, &[far], r, &t).unwrap();
        let volume = ocad_topoalgo::solid_volume(&rounded, ocad_topo::SolidId(0), &t).unwrap();
        let want = 2.0 * s * s * s - (1.0 - std::f64::consts::FRAC_PI_4) * r * r * s;
        assert!(
            (volume - want).abs() <= 1.0e-9 * want,
            "{volume} against {want}"
        );
    }
}
