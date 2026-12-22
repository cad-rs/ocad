//! Plane-plane chamfer stripes on open shells, rebuilt by face splitting.
//!
//! The reference stripe architecture: compute both contact lines on the
//! edge's adjacent faces, trim each face along its contact (keeping the
//! side away from the spine), insert the chamfer plane between the kept
//! parts, and reassemble. Unlike the boolean-cutter planar path this
//! works on bare shells, which carry no volume for a cutter to remove.
//!
//! Increment scope, each decline falling back to the dispatch chain:
//! straight spine edges between two planar faces whose wires are straight
//! lines, whose contact chord endpoints land strictly inside boundary
//! wire edges used by no other face, and whose spine reaches the shell
//! boundary, so the chamfer face's end connectors are new free edges.

use std::collections::BTreeMap;

use nalgebra::{Point2, Point3, Vector2, Vector3};

use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Curve2, Line2, Line3, Plane};
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, VertexId};

use crate::blend::{
    BlendError, ChamferRequest, ChamferSpec, find_target_edge, match_tol,
    planar_face_interior_direction, scale_of, surface_plane,
};

/// Applies the requests as one stripe per edge on a shell body, returning
/// `None` when the body or any request is outside the stripe scope.
pub(crate) fn try_stripe_chamfer(
    body: &Body,
    requests: &[ChamferRequest],
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let topo = body.topo();
    if topo.len_solids() != 0 || topo.len_shells() == 0 {
        return Ok(None);
    }
    let tol = match_tol(t, scale_of(body));
    let mut current = body.clone();
    for (index, request) in requests.iter().enumerate() {
        let Some(edge) = resolve_edge(&current, body, request.edge, index == 0) else {
            return Ok(None);
        };
        match apply_stripe(&current, edge, request, tol)? {
            Some(next) => current = next,
            None => return Ok(None),
        }
    }
    Ok(Some(current))
}

/// The request's edge on the current body: the stored id on the first
/// stripe, a re-matched carrier afterwards (earlier stripes rebuild the
/// body and renumber edges).
fn resolve_edge(current: &Body, original: &Body, edge: EdgeId, first: bool) -> Option<EdgeId> {
    if first {
        return current.edge(edge).is_ok().then_some(edge);
    }
    let source = original.edge(edge).ok()?;
    find_target_edge(current, &source.curve, source.range)
}

fn apply_stripe(
    body: &Body,
    edge: EdgeId,
    request: &ChamferRequest,
    tol: f64,
) -> Result<Option<Body>, BlendError> {
    let topo = body.topo();
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated || !matches!(geometry.curve, Curve3::Line(_)) {
        return Ok(None);
    }
    let start = topo.edge_start(edge).ok_or(BlendError::Missing)?;
    let end = topo.edge_end(edge).ok_or(BlendError::Missing)?;
    if start == end {
        return Ok(None);
    }
    let p0 = body.point(start).map_err(|_| BlendError::Missing)?;
    let p1 = body.point(end).map_err(|_| BlendError::Missing)?;
    let delta = p1 - p0;
    let length = delta.norm();
    if !length.is_finite() || length <= tol {
        return Ok(None);
    }
    let edge_dir = delta / length;

    let mut adjacent = Vec::new();
    for i in 0..topo.len_faces() as u32 {
        let face = FaceId(i);
        if let Some(loops) = topo.face_loops(face) {
            if loops
                .iter()
                .any(|loop_| loop_.uses.iter().any(|use_| use_.edge == edge))
            {
                adjacent.push(face);
            }
        }
    }
    adjacent.sort();
    adjacent.dedup();
    if adjacent.len() != 2 {
        return Ok(None);
    }
    let reference_side = match request.face {
        Some(face) if face == adjacent[1] => 1,
        Some(face) if face == adjacent[0] => 0,
        Some(_) => return Ok(None),
        None => 0,
    };
    let (d0, d1) = match request.spec {
        ChamferSpec::Symmetric(d) => (d, d),
        ChamferSpec::TwoDistances(a, b) => {
            if reference_side == 0 {
                (a, b)
            } else {
                (b, a)
            }
        }
        ChamferSpec::DistanceAngle { distance, angle } => {
            let other = distance + angle.tan() * distance;
            if reference_side == 0 {
                (distance, other)
            } else {
                (other, distance)
            }
        }
    };
    if !(d0.is_finite() && d1.is_finite() && d0 > tol && d1 > tol) {
        return Ok(None);
    }

    // Contacts: the spine endpoints pushed into each face along its
    // interior direction (the reference's into-face-from-edge semantics).
    let mut sides: [Option<ContactSide>; 2] = [None, None];
    for (side, &face) in adjacent.iter().enumerate() {
        let face_geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let Some(plane) = surface_plane(&face_geometry.surface) else {
            return Ok(None);
        };
        let raw = plane
            .normal()
            .try_normalize(1.0e-9)
            .ok_or(BlendError::Missing)?;
        let outward = body
            .face_outward_normal(face, raw)
            .try_normalize(1.0e-9)
            .ok_or(BlendError::Missing)?;
        if outward.dot(&edge_dir).abs() > 1.0e-5 {
            return Ok(None);
        }
        if (p0 - plane.origin()).dot(&outward).abs() > 10.0 * tol
            || (p1 - plane.origin()).dot(&outward).abs() > 10.0 * tol
        {
            return Ok(None);
        }
        let Some(dir) = planar_face_interior_direction(body, face, edge, &edge_dir, &outward, tol)
        else {
            return Ok(None);
        };
        sides[side] = Some(ContactSide {
            distance: if side == 0 { d0 } else { d1 },
            dir,
        });
    }
    let side0 = sides[0].take().ok_or(BlendError::Missing)?;
    let side1 = sides[1].take().ok_or(BlendError::Missing)?;
    let sides = [side0, side1];
    let c = [
        [
            p0 + sides[0].dir * sides[0].distance,
            p1 + sides[0].dir * sides[0].distance,
        ],
        [
            p0 + sides[1].dir * sides[1].distance,
            p1 + sides[1].dir * sides[1].distance,
        ],
    ];

    let spine_mid = p0 + edge_dir * (0.5 * length);
    let split0 = split_planar_face(body, adjacent[0], c[0], spine_mid, tol)?;
    let split1 = split_planar_face(body, adjacent[1], c[1], spine_mid, tol)?;

    // The chamfer plane through the two contact lines (the reference
    // construction: its normal spans the spine tangent and the contact
    // offset between corresponding ends).
    let span = c[1][0] - c[0][0];
    // The cross product doubles as the degeneracy guard; the plane carrier
    // derives the same normal from its frame.
    let _normal = edge_dir
        .cross(&span)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate chamfer wedge".to_string()))?;
    let span_dir = span
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate chamfer wedge".to_string()))?;
    // The plane frame spans the spine direction and the contact offset;
    // its carrier normal is x_dir x y_dir.
    let chamfer_plane = Plane::try_new(c[0][0], edge_dir, span_dir)
        .map_err(|e| BlendError::Degenerate(e.to_string()))?;

    let rebuilt = rebuild_with_stripe(
        body,
        [adjacent[0], adjacent[1]],
        edge,
        &c,
        chamfer_plane,
        &split0,
        &split1,
        tol,
    )?;
    Ok(Some(rebuilt))
}

/// One adjacent face's contact frame.
#[derive(Clone)]
struct ContactSide {
    distance: f64,
    dir: Vector3<f64>,
}

/// One kept-chain entry: the source edge, its traversal orientation, the
/// kept 3D endpoints (partial at the chord hits), and whether the source
/// edge must be re-emitted trimmed rather than copied.
#[derive(Clone, Debug)]
struct ChainUse {
    edge: EdgeId,
    forward: bool,
    start: Point3<f64>,
    end: Point3<f64>,
    partial: bool,
}

/// The kept part of one split face: its chain in traversal order plus the
/// clipped chord closing it (from the chain's end back to its start).
#[derive(Clone)]
struct SplitPart {
    plane: Plane,
    chain: Vec<ChainUse>,
    chord: (Point3<f64>, Point3<f64>),
}

/// Splits a planar face by the contact segment, keeping the side away
/// from `spine_point`. All wire edges must be straight lines; the chord
/// must cross the wire twice, strictly inside two distinct boundary
/// (once-used) wire edges.
fn split_planar_face(
    body: &Body,
    face: FaceId,
    contact: [Point3<f64>; 2],
    spine_point: Point3<f64>,
    tol: f64,
) -> Result<SplitPart, BlendError> {
    let topo = body.topo();
    let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
    let plane = surface_plane(&geometry.surface).ok_or(BlendError::Missing)?;
    if topo
        .face_internal_loops(face)
        .is_some_and(|loops| !loops.is_empty())
    {
        return Err(stripe_decline("internal loops"));
    }
    let Some(loops) = topo.face_loops(face) else {
        return Err(BlendError::Missing);
    };
    if loops.len() != 1 {
        return Err(stripe_decline("multi-loop face"));
    }
    let uses = &loops[0].uses;
    let project = |p: &Point3<f64>| -> Point2<f64> {
        let rel = *p - plane.origin();
        Point2::new(rel.dot(&plane.u_dir()), rel.dot(&plane.v_dir()))
    };
    let unproject = |p: Point2<f64>| -> Point3<f64> {
        plane.origin() + plane.u_dir() * p.x + plane.v_dir() * p.y
    };
    let a2 = project(&contact[0]);
    let b2 = project(&contact[1]);
    let chord = b2 - a2;
    if chord.norm() <= tol {
        return Err(stripe_decline("degenerate contact"));
    }

    // Oriented straight wire segments in use order.
    let mut segments: Vec<(Point2<f64>, Point2<f64>, EdgeId, bool)> =
        Vec::with_capacity(uses.len());
    for use_ in uses {
        let edge_geometry = body.edge(use_.edge).map_err(|_| BlendError::Missing)?;
        if edge_geometry.degenerated {
            return Err(stripe_decline("degenerated wire edge"));
        }
        let Curve3::Line(_) = &edge_geometry.curve else {
            return Err(stripe_decline("curved wire edge"));
        };
        let vs = topo.edge_start(use_.edge).ok_or(BlendError::Missing)?;
        let ve = topo.edge_end(use_.edge).ok_or(BlendError::Missing)?;
        let ps = body.point(vs).map_err(|_| BlendError::Missing)?;
        let pe = body.point(ve).map_err(|_| BlendError::Missing)?;
        let (start, end) = if use_.sense.is_forward() {
            (ps, pe)
        } else {
            (pe, ps)
        };
        segments.push((
            project(&start),
            project(&end),
            use_.edge,
            use_.sense.is_forward(),
        ));
    }

    // Chord hits: exactly two, strictly inside two distinct wire segments.
    let mut hits: Vec<(usize, Point2<f64>)> = Vec::new();
    for (index, (s, e, _, _)) in segments.iter().enumerate() {
        let Some(hit) = segment_hit(a2, b2, *s, *e, tol) else {
            continue;
        };
        if hit.edge_t <= tol || hit.edge_t >= 1.0 - tol {
            return Err(stripe_decline("chord hits a wire vertex"));
        }
        hits.push((index, hit.point));
    }
    if hits.len() != 2 || hits[0].0 == hits[1].0 {
        return Err(stripe_decline("chord does not cross the wire twice"));
    }
    // A chord hit on an edge shared with another face would need the split
    // propagated into that face's wire; that increment comes with corpus
    // expectation coordination for the sequence grids.
    for (index, _) in &hits {
        let edge = segments[*index].2;
        let mut used = 0usize;
        for i in 0..topo.len_faces() as u32 {
            if let Some(loops) = topo.face_loops(FaceId(i)) {
                used += loops
                    .iter()
                    .filter(|loop_| loop_.uses.iter().any(|use_| use_.edge == edge))
                    .count();
            }
        }
        if used != 1 {
            return Err(stripe_decline("chord hits a shared wire edge"));
        }
    }

    // The kept chain is the side of the chord away from the spine point,
    // judged on a representative point strictly inside each chain.
    let side_of = |p: &Point2<f64>| -> f64 { cross2(p - a2, chord) };
    let spine_side = side_of(&project(&spine_point));
    let chain_side = |from: usize, to: usize| -> Option<f64> {
        let mut cursor = (from + 1) % segments.len();
        while cursor != to {
            let (s, e, _, _) = segments[cursor];
            let mid = s + (e - s) * 0.5;
            if (mid - s).norm() > tol && (mid - e).norm() > tol {
                return Some(side_of(&mid));
            }
            cursor = (cursor + 1) % segments.len();
            if cursor == (from + 1) % segments.len() {
                break;
            }
        }
        None
    };
    let forward_side = chain_side(hits[0].0, hits[1].0);
    let Some(forward_side) = forward_side else {
        return Err(stripe_decline("empty chain between chord hits"));
    };
    let keep_forward = forward_side * spine_side < 0.0;
    let (first, last) = if keep_forward {
        (hits[0], hits[1])
    } else {
        (hits[1], hits[0])
    };

    // Walk the kept chain from `first` to `last` in wire order: the
    // remainder of the first hit's segment, the full segments between,
    // then the head of the last hit's segment.
    let mut chain: Vec<ChainUse> = Vec::new();
    {
        let (fs, fe, fedge, fforward) = segments[first.0];
        let _ = fs;
        chain.push(ChainUse {
            edge: fedge,
            forward: fforward,
            start: unproject(first.1),
            end: unproject(fe),
            partial: true,
        });
    }
    let mut cursor = (first.0 + 1) % segments.len();
    while cursor != last.0 {
        let (s, e, edge, forward) = segments[cursor];
        chain.push(ChainUse {
            edge,
            forward,
            start: unproject(s),
            end: unproject(e),
            partial: false,
        });
        cursor = (cursor + 1) % segments.len();
        if chain.len() > segments.len() + 1 {
            return Err(stripe_decline("chain walk overflow"));
        }
    }
    {
        let (ls, le, ledge, lforward) = segments[last.0];
        let _ = le;
        chain.push(ChainUse {
            edge: ledge,
            forward: lforward,
            start: unproject(ls),
            end: unproject(last.1),
            partial: true,
        });
    }
    let chord_start = unproject(first.1);
    let chord_end = unproject(last.1);

    Ok(SplitPart {
        plane,
        chain,
        chord: (chord_end, chord_start),
    })
}

fn stripe_decline(reason: &str) -> BlendError {
    crate::blend::chamfer_debug(|| format!("STRIPE decline: {reason}"));
    BlendError::Unsupported(format!("stripe chamfer declines: {reason}"))
}

/// The 2D cross product (nalgebra's 2D vectors carry none).
fn cross2(a: Vector2<f64>, b: Vector2<f64>) -> f64 {
    a.x * b.y - a.y * b.x
}

struct SegmentHit {
    edge_t: f64,
    point: Point2<f64>,
}

/// Intersection of segment `a-b` with segment `s-e`, both open.
fn segment_hit(
    a: Point2<f64>,
    b: Point2<f64>,
    s: Point2<f64>,
    e: Point2<f64>,
    tol: f64,
) -> Option<SegmentHit> {
    let ab = b - a;
    let se = e - s;
    let denom = cross2(ab, se);
    if denom.abs() <= 1.0e-12 {
        return None;
    }
    let t = cross2(s - a, se) / denom;
    let u = cross2(s - a, ab) / denom;
    if !(u > tol && u < 1.0 - tol) {
        return None;
    }
    Some(SegmentHit {
        edge_t: u,
        point: a + ab * t,
    })
}

/// Rebuilds the body: every face except the two adjacent ones is copied,
/// each adjacent face is re-emitted from its kept chain, and the chamfer
/// plane closes between the two chords.
#[allow(clippy::too_many_arguments)]
fn rebuild_with_stripe(
    body: &Body,
    adjacent: [FaceId; 2],
    spine: EdgeId,
    c: &[[Point3<f64>; 2]; 2],
    chamfer_plane: Plane,
    split0: &SplitPart,
    split1: &SplitPart,
    tol: f64,
) -> Result<Body, BlendError> {
    let topo = body.topo();

    // Vertex copy map: every original vertex survives (the strip only
    // removes the spine edge between them).
    let mut vertices: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    let mut builder = BodyBuilder::new();
    for i in 0..topo.len_vertices() as u32 {
        let old = VertexId(i);
        let point = body.point(old).map_err(|_| BlendError::Missing)?;
        let new = builder.add_vertex_with_tolerance(point, tol);
        vertices.insert(old, new);
    }

    // Edge copy map: the spine and the chord-hit edges die with the strip;
    // everything else is copied once and shared.
    let dead: std::collections::BTreeSet<EdgeId> = {
        let mut set = std::collections::BTreeSet::new();
        set.insert(spine);
        for split in [split0, split1] {
            for use_ in &split.chain {
                if use_.partial {
                    set.insert(use_.edge);
                }
            }
        }
        set
    };
    let mut edges: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    for i in 0..topo.len_edges() as u32 {
        let old = EdgeId(i);
        if dead.contains(&old) {
            continue;
        }
        let geometry = body.edge(old).map_err(|_| BlendError::Missing)?;
        let vs = topo.edge_start(old).ok_or(BlendError::Missing)?;
        let ve = topo.edge_end(old).ok_or(BlendError::Missing)?;
        let new = builder
            .add_edge_unchecked(
                geometry.curve.clone(),
                geometry.range,
                vertices[&vs],
                vertices[&ve],
                geometry.tolerance.max(tol),
            )
            .map_err(|e| BlendError::InvalidResult(e.to_string()))?;
        edges.insert(old, new);
    }

    let new_point =
        |builder: &mut BodyBuilder, p: Point3<f64>| builder.add_vertex_with_tolerance(p, tol);
    let split_builds = [(adjacent[0], split0), (adjacent[1], split1)];

    let mut kept_loops: Vec<(FaceId, Loop, &SplitPart)> = Vec::new();
    let mut chord_edges: [Option<EdgeId>; 2] = [None, None];
    for (slot, (face, split)) in split_builds.iter().enumerate() {
        let mut uses: Vec<EdgeUse> = Vec::with_capacity(split.chain.len() + 1);
        let mut previous_end: Option<Point3<f64>> = None;
        for use_ in &split.chain {
            // Chain endpoints are already in traversal order.
            let (start, end) = (use_.start, use_.end);
            if let Some(prev) = previous_end {
                let gap = (prev - start).norm();
                if gap > 10.0 * tol {
                    return Err(stripe_decline("chain does not close on itself"));
                }
            }
            let edge_id = if use_.partial {
                let vs = new_point(&mut builder, start);
                let ve = new_point(&mut builder, end);
                let len = (end - start).norm();
                let line = Line3::try_new(start, (end - start) / len)
                    .map_err(|e| BlendError::InvalidResult(e.to_string()))?;
                builder
                    .add_edge_unchecked(Curve3::Line(line), (0.0, len), vs, ve, tol)
                    .map_err(|e| BlendError::InvalidResult(e.to_string()))?
            } else {
                edges[&use_.edge]
            };
            // Fresh partial edges are emitted along the traversal; full
            // edges reuse the source edge with its original wire sense.
            let sense = if use_.partial || use_.forward {
                Sense::Forward
            } else {
                Sense::Reversed
            };
            uses.push(EdgeUse {
                edge: edge_id,
                sense,
            });
            previous_end = Some(end);
        }
        // Close the loop along the chord: from the chain's end point to
        // its start point.
        let (chord_a, chord_b) = split.chord;
        let vs = new_point(&mut builder, chord_a);
        let ve = new_point(&mut builder, chord_b);
        let len = (chord_b - chord_a).norm();
        let line = Line3::try_new(chord_a, (chord_b - chord_a) / len)
            .map_err(|e| BlendError::InvalidResult(e.to_string()))?;
        let chord_edge = builder
            .add_edge_unchecked(Curve3::Line(line), (0.0, len), vs, ve, tol)
            .map_err(|e| BlendError::InvalidResult(e.to_string()))?;
        uses.push(EdgeUse {
            edge: chord_edge,
            sense: Sense::Forward,
        });
        chord_edges[slot] = Some(chord_edge);
        kept_loops.push((*face, Loop { uses }, *split));
    }
    let chord_edges = [
        chord_edges[0].ok_or(BlendError::Missing)?,
        chord_edges[1].ok_or(BlendError::Missing)?,
    ];

    // Chamfer face boundary: chord0, connector at the far end, chord1
    // reversed, connector at the near end.
    let far = (c[0][1], c[1][1]);
    let near = (c[1][0], c[0][0]);
    let connector = |builder: &mut BodyBuilder,
                     (a, b): (Point3<f64>, Point3<f64>)|
     -> Result<EdgeId, BlendError> {
        let vs = new_point(builder, a);
        let ve = new_point(builder, b);
        let len = (b - a).norm();
        let line = Line3::try_new(a, (b - a) / len)
            .map_err(|e| BlendError::InvalidResult(e.to_string()))?;
        builder
            .add_edge_unchecked(Curve3::Line(line), (0.0, len), vs, ve, tol)
            .map_err(|e| BlendError::InvalidResult(e.to_string()))
    };
    let conn_far = connector(&mut builder, far)?;
    let conn_near = connector(&mut builder, near)?;
    let chamfer_uses = vec![
        EdgeUse {
            edge: chord_edges[0],
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: conn_far,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: chord_edges[1],
            sense: Sense::Reversed,
        },
        EdgeUse {
            edge: conn_near,
            sense: Sense::Forward,
        },
    ];

    // Emit the faces: copies first, then the kept parts, then the chamfer
    // plane.
    let mut face_map: BTreeMap<FaceId, FaceId> = BTreeMap::new();
    for i in 0..topo.len_faces() as u32 {
        let face = FaceId(i);
        if face == adjacent[0] || face == adjacent[1] {
            continue;
        }
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let mut loops = Vec::new();
        if let Some(face_loops) = topo.face_loops(face) {
            for loop_ in face_loops {
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for use_ in &loop_.uses {
                    let Some(&new_edge) = edges.get(&use_.edge) else {
                        return Err(stripe_decline("a neighbouring face uses a strip edge"));
                    };
                    uses.push(EdgeUse {
                        edge: new_edge,
                        sense: use_.sense,
                    });
                }
                loops.push(Loop { uses });
            }
        }
        let new_face = emit_face(
            &mut builder,
            &geometry.surface,
            geometry.sense,
            geometry.tolerance,
            tol,
            loops,
            geometry.window,
        );
        copy_pcurves(body, topo, face, &edges, &mut builder, new_face);
        face_map.insert(face, new_face);
    }
    for (face, loop_, split) in &kept_loops {
        let geometry = body.face(*face).map_err(|_| BlendError::Missing)?;
        let new_face = emit_face(
            &mut builder,
            &geometry.surface,
            geometry.sense,
            geometry.tolerance,
            tol,
            vec![loop_.clone()],
            geometry.window,
        );
        // Pcurves: full chain edges transfer from their sources; the
        // partials and the chord project onto the face plane directly.
        for (cursor, use_) in loop_.uses.iter().enumerate() {
            let is_chord = cursor == loop_.uses.len() - 1;
            let chain_index = if is_chord { usize::MAX } else { cursor };
            let source = if is_chord {
                None
            } else {
                Some(&split.chain[chain_index])
            };
            let target_edge = use_.edge;
            match source {
                Some(ChainUse { partial: false, .. }) => {
                    let Some(old_edge) = edges
                        .iter()
                        .find_map(|(old, new)| (*new == target_edge).then_some(*old))
                    else {
                        return Err(BlendError::Missing);
                    };
                    if let Some(pcurve) = geometry
                        .pcurves
                        .iter()
                        .find(|p| {
                            p.edge == old_edge
                                && p.sense
                                    .is_none_or(|s| s.is_forward() == use_.sense.is_forward())
                        })
                        .cloned()
                    {
                        builder
                            .add_face_pcurve_with_sense(
                                new_face,
                                target_edge,
                                pcurve.curve,
                                pcurve.range,
                                Some(use_.sense),
                            )
                            .map_err(|e| BlendError::InvalidResult(e.to_string()))?;
                    }
                }
                _ => {
                    let chain_use = if is_chord {
                        // The chord closes from the chain's end back to its
                        // start.
                        let (a, b) = split.chord;
                        ChainUse {
                            edge: target_edge,
                            forward: true,
                            start: a,
                            end: b,
                            partial: true,
                        }
                    } else {
                        split.chain[chain_index].clone()
                    };
                    add_chamfer_pcurve(
                        &mut builder,
                        new_face,
                        target_edge,
                        chain_use.start,
                        chain_use.end,
                        &split.plane,
                        tol,
                    )?;
                }
            }
        }
    }
    let chamfer_face = emit_face(
        &mut builder,
        &Surface::Plane(chamfer_plane.clone()),
        true,
        tol,
        tol,
        vec![Loop { uses: chamfer_uses }],
        None,
    );
    for (a, b, edge) in [
        (c[0][0], c[0][1], chord_edges[0]),
        (c[1][1], c[1][0], chord_edges[1]),
        (c[0][1], c[1][1], conn_far),
        (c[1][0], c[0][0], conn_near),
    ] {
        add_chamfer_pcurve(&mut builder, chamfer_face, edge, a, b, &chamfer_plane, tol)?;
    }

    // Shells: every shell copies with its faces remapped; the rebuilt
    // faces replace their originals and the chamfer face joins the shell
    // that carried the spine edge.
    let mut host_shell: Option<u32> = None;
    let mut shell_lists: Vec<Vec<FaceUse>> = Vec::new();
    for i in 0..topo.len_shells() as u32 {
        let mut uses = topo
            .shell_faces(ocad_topo::ShellId(i))
            .ok_or(BlendError::Missing)?
            .to_vec();
        for use_ in uses.iter_mut() {
            if let Some(&new_face) = face_map.get(&use_.face) {
                use_.face = new_face;
            }
        }
        let carries = topo
            .shell_faces(ocad_topo::ShellId(i))
            .is_some_and(|faces| {
                faces
                    .iter()
                    .any(|use_| use_.face == adjacent[0] || use_.face == adjacent[1])
            });
        if carries {
            host_shell = Some(i);
            uses.push(FaceUse {
                face: chamfer_face,
                sense: Sense::Forward,
            });
        }
        shell_lists.push(uses);
    }
    if host_shell.is_none() {
        return Err(stripe_decline("adjacent faces span shells"));
    }
    let shell_tolerances = ocad_math::Tolerances {
        linear: tol,
        angular: 1.0e-6,
    };
    for uses in shell_lists {
        builder
            .add_shell(uses, &shell_tolerances)
            .map_err(|e| BlendError::InvalidResult(e.to_string()))?;
    }
    let out = builder.build();
    audit_stripe_result(&out, &chord_edges, tol)?;
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn emit_face(
    builder: &mut BodyBuilder,
    surface: &Surface,
    sense: bool,
    face_tol: f64,
    tol: f64,
    loops: Vec<Loop>,
    window: Option<(f64, f64, f64, f64)>,
) -> FaceId {
    let _ = (face_tol, tol);
    let face = builder.add_face_unchecked(
        surface.clone(),
        sense,
        loops,
        &ocad_math::Tolerances {
            linear: face_tol.max(tol),
            angular: 1.0e-6,
        },
    );
    let _ = builder.set_face_window(face, window);
    face
}

fn copy_pcurves(
    body: &Body,
    topo: &ocad_topo::Topology,
    face: FaceId,
    edges: &BTreeMap<EdgeId, EdgeId>,
    builder: &mut BodyBuilder,
    new_face: FaceId,
) {
    let geometry = match body.face(face) {
        Ok(geometry) => geometry,
        Err(_) => return,
    };
    for pcurve in &geometry.pcurves {
        let Some(&new_edge) = edges.get(&pcurve.edge) else {
            continue;
        };
        let _ = topo;
        let _ = builder.add_face_pcurve_with_sense(
            new_face,
            new_edge,
            pcurve.curve.clone(),
            pcurve.range,
            pcurve.sense,
        );
    }
}

fn add_chamfer_pcurve(
    builder: &mut BodyBuilder,
    face: FaceId,
    edge: EdgeId,
    a: Point3<f64>,
    b: Point3<f64>,
    plane: &Plane,
    tol: f64,
) -> Result<(), BlendError> {
    let project = |p: &Point3<f64>| -> Point2<f64> {
        let rel = *p - plane.origin();
        Point2::new(rel.dot(&plane.u_dir()), rel.dot(&plane.v_dir()))
    };
    let pa = project(&a);
    let pb = project(&b);
    let delta = pb - pa;
    let len = delta.norm();
    if len <= tol {
        return Err(stripe_decline("degenerate pcurve"));
    }
    let line =
        Line2::try_new(pa, delta / len).map_err(|e| BlendError::InvalidResult(e.to_string()))?;
    let length3d = (b - a).norm();
    builder
        .add_face_pcurve_with_sense(face, edge, Curve2::Line(line), (0.0, length3d), None)
        .map_err(|e| BlendError::InvalidResult(e.to_string()))
}

/// Every rebuilt edge is used once (boundary) or twice (interior); the
/// chord edges exactly twice (kept face + chamfer face).
fn audit_stripe_result(body: &Body, chords: &[EdgeId; 2], tol: f64) -> Result<(), BlendError> {
    let _ = tol;
    let topo = body.topo();
    let mut usage: std::collections::BTreeMap<EdgeId, usize> = std::collections::BTreeMap::new();
    for i in 0..topo.len_faces() as u32 {
        if let Some(loops) = topo.face_loops(FaceId(i)) {
            for loop_ in loops {
                for use_ in &loop_.uses {
                    *usage.entry(use_.edge).or_default() += 1;
                }
            }
        }
    }
    for (edge, count) in &usage {
        if *count > 2 {
            return Err(BlendError::InvalidResult(format!(
                "edge {edge:?} used {count} times"
            )));
        }
    }
    for edge in chords {
        if usage.get(edge).copied() != Some(2) {
            return Err(BlendError::InvalidResult(format!(
                "chord edge {edge:?} not shared by two faces"
            )));
        }
    }
    // The reference checker rejects a shell whose face properties are not
    // measurable; a rebuilt shell failing the same check declines the
    // stripe, restoring the dispatch chain's own outcome for the case.
    let tolerances = ocad_math::Tolerances {
        linear: tol,
        angular: 1.0e-6,
    };
    for i in 0..topo.len_shells() as u32 {
        let Some(faces) = topo.shell_faces(ocad_topo::ShellId(i)) else {
            continue;
        };
        // The reference checker sums the face volumes and requires a
        // measurable, non-zero total; a sign-cancelling (inverted) face
        // fails exactly here.
        let mut total = 0.0f64;
        for face_use in faces {
            let value = ocad_topoalgo::face_volume(body, face_use, &tolerances);
            if !value.is_ok_and(|volume| {
                total += volume;
                volume.is_finite()
            }) {
                return Err(stripe_decline("rebuilt shell fails the reference checks"));
            }
        }
        if !total.is_finite() || total == 0.0 {
            return Err(stripe_decline("rebuilt shell fails the reference checks"));
        }
    }
    Ok(())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    /// A folded plate: floor quad y∈[-5,0] at z=0 and wall quad z∈[0,5]
    /// at y=0, sharing the fold edge along x. The fold is chamfered.
    fn folded_plate() -> Body {
        let mut builder = BodyBuilder::new();
        let t = Tolerances {
            linear: 1.0e-6,
            angular: 1.0e-6,
        };
        let v = |builder: &mut BodyBuilder, p: [f64; 3]| {
            builder.add_vertex_with_tolerance(Point3::new(p[0], p[1], p[2]), 1.0e-6)
        };
        let a0 = v(&mut builder, [0.0, -5.0, 0.0]);
        let a1 = v(&mut builder, [10.0, -5.0, 0.0]);
        let a2 = v(&mut builder, [10.0, 0.0, 0.0]);
        let a3 = v(&mut builder, [0.0, 0.0, 0.0]);
        let b2 = v(&mut builder, [10.0, 0.0, 5.0]);
        let b3 = v(&mut builder, [0.0, 0.0, 5.0]);
        let edge = |builder: &mut BodyBuilder,
                    vs: VertexId,
                    ve: VertexId,
                    p: Point3<f64>,
                    q: Point3<f64>| {
            let delta = q - p;
            let len = delta.norm();
            let line = Line3::try_new(p, delta / len).unwrap();
            builder
                .add_edge_unchecked(Curve3::Line(line), (0.0, len), vs, ve, 1.0e-6)
                .unwrap()
        };
        let e_bottom = edge(
            &mut builder,
            a0,
            a1,
            Point3::new(0.0, -5.0, 0.0),
            Point3::new(10.0, -5.0, 0.0),
        );
        let e_right_a = edge(
            &mut builder,
            a1,
            a2,
            Point3::new(10.0, -5.0, 0.0),
            Point3::new(10.0, 0.0, 0.0),
        );
        let e_fold = edge(
            &mut builder,
            a3,
            a2,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(10.0, 0.0, 0.0),
        );
        let e_left_a = edge(
            &mut builder,
            a0,
            a3,
            Point3::new(0.0, -5.0, 0.0),
            Point3::new(0.0, 0.0, 0.0),
        );
        let e_right_b = edge(
            &mut builder,
            a2,
            b2,
            Point3::new(10.0, 0.0, 0.0),
            Point3::new(10.0, 0.0, 5.0),
        );
        let e_top = edge(
            &mut builder,
            b2,
            b3,
            Point3::new(10.0, 0.0, 5.0),
            Point3::new(0.0, 0.0, 5.0),
        );
        let e_left_b = edge(
            &mut builder,
            a3,
            b3,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.0, 0.0, 5.0),
        );
        let loop_a = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_bottom,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_right_a,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_fold,
                    sense: Sense::Reversed,
                },
                EdgeUse {
                    edge: e_left_a,
                    sense: Sense::Reversed,
                },
            ],
        };
        let plane_a = Plane::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let loop_b = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_fold,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_right_b,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_top,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_left_b,
                    sense: Sense::Reversed,
                },
            ],
        };
        let plane_b = Plane::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
        )
        .unwrap();
        let tol = Tolerances {
            linear: 1.0e-6,
            angular: 1.0e-6,
        };
        let face_a = builder.add_face_unchecked(Surface::Plane(plane_a), true, vec![loop_a], &tol);
        let face_b = builder.add_face_unchecked(Surface::Plane(plane_b), true, vec![loop_b], &tol);
        builder
            .add_shell(
                vec![
                    FaceUse {
                        face: face_a,
                        sense: Sense::Forward,
                    },
                    FaceUse {
                        face: face_b,
                        sense: Sense::Forward,
                    },
                ],
                &t,
            )
            .unwrap();
        builder.build()
    }

    #[test]
    fn folded_plate_fold_chamfer_builds_three_face_shell() {
        let body = folded_plate();
        let fold = EdgeId(2);
        let requests = vec![ChamferRequest {
            edge: fold,
            spec: ChamferSpec::Symmetric(1.0),
            face: None,
        }];
        let t = Tolerances {
            linear: 1.0e-6,
            angular: 1.0e-6,
        };
        let result = try_stripe_chamfer(&body, &requests, &t)
            .expect("stripe build")
            .expect("stripe accepted");
        let topo = result.topo();
        assert_eq!(topo.len_faces(), 3, "kept floor, kept wall, chamfer plane");
        // The chord edges are each shared by the chamfer plane and one
        // kept face.
        let mut usage: BTreeMap<u32, usize> = BTreeMap::new();
        for i in 0..topo.len_faces() as u32 {
            for loop_ in topo.face_loops(FaceId(i)).unwrap() {
                for use_ in &loop_.uses {
                    *usage.entry(use_.edge.0).or_default() += 1;
                }
            }
        }
        let shared = usage.values().filter(|count| **count == 2).count();
        assert_eq!(shared, 2, "two chords shared, got {usage:?}");
        // The chamfer plane passes through the point halfway between the
        // two contact lines.
        // The finder itself asserts a four-edge chamfer face exists.
        let _chamfer_face = (0..topo.len_faces() as u32)
            .map(FaceId)
            .find(|face| {
                topo.face_loops(*face)
                    .is_some_and(|loops| loops.len() == 1 && loops[0].uses.len() == 4)
            })
            .expect("chamfer face with four edges");
        let mid = Point3::new(5.0, -0.5, 0.5);
        let matches = (0..topo.len_faces() as u32).any(|i| {
            let geometry = result.face(FaceId(i)).unwrap();
            matches!(&geometry.surface, Surface::Plane(plane)
                if ((plane.origin() - mid).dot(&plane.normal())).abs() < 1.0e-6)
        });
        assert!(matches, "a face plane passes through the chamfer midpoint");
        // The kept side is the one away from the spine: both kept parts
        // must span the full depth minus the strip (area 10x4 each), not
        // the thin strips between the fold and the chords (10x1). The
        // structural checks accept either side, so only the areas
        // discriminate an inverted keep-side selection.
        let tolerances = ocad_math::Tolerances {
            linear: 1.0e-6,
            angular: 1.0e-6,
        };
        let mut areas: Vec<f64> = Vec::new();
        for i in 0..topo.len_faces() as u32 {
            let face_use = FaceUse {
                face: FaceId(i),
                sense: Sense::Forward,
            };
            areas.push(
                ocad_topoalgo::face_area(&result, &face_use, &tolerances)
                    .expect("face area measurable")
                    .abs(),
            );
        }
        areas.sort_by(|a, b| a.total_cmp(b));
        assert_eq!(areas.len(), 3);
        assert!(
            areas[1] > 39.0 && areas[2] > 39.0,
            "both kept parts span the away-from-spine regions, got {areas:?}"
        );
    }
}
