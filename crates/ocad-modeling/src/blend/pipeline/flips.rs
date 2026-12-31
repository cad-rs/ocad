//! An edge that turns from convex to concave where its faces touch: parted
//! there, each half has a round of its own that dies out on the point.

use super::assemble::close;
use super::*;

/// `None` where the edge keeps one side, or a half cannot be rounded.
pub(in crate::blend) fn halves(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Option<Body> {
    let &[edge] = edges else {
        return None;
    };
    let at = turning(body, edge)?;
    let (mut made, [one, two]) = parted(body, edge, at, t)?;
    let geometry = made.edge(two).ok()?;
    let middle = 0.5 * (geometry.range.0 + geometry.range.1);
    let place = geometry.curve.point(middle).ok()?;
    made = try_open(&made, &[one], spec, None, t).ok()??;
    let two = ocad_topoalgo::edge_at(&made, place, 10.0 * t.linear).ok()??;
    try_open(&made, &[two], spec, None, t).ok()?
}

/// The one place inside the edge where its faces cross over from one side of
/// each other to the other.
fn turning(body: &Body, edge: EdgeId) -> Option<f64> {
    const PLACES: usize = 48;
    let faces = blend_edge_face_map(body);
    let &[a, b] = &faces.get(&edge)?[..] else {
        return None;
    };
    let geometry = body.edge(edge).ok()?;
    let (from, to) = geometry.range;
    let rise = |s: f64| {
        let point = geometry.curve.point(s).ok()?;
        let along = geometry.curve.derivative(s).ok()?.try_normalize(1.0e-12)?;
        let [a, b] = [a, b]
            .map(|face| ocad_topoalgo::face_normal_at(body, face, point)?.try_normalize(1.0e-12));
        Some(a?.cross(&b?).dot(&along))
    };
    let place = |k: usize| from + (to - from) * (k as f64 + 0.5) / PLACES as f64;
    let seen = (0..PLACES)
        .map(|k| rise(place(k)))
        .collect::<Option<Vec<_>>>()?;
    // Faces that touch all along rise by no more than noise.
    let most = |sign: f64| {
        seen.iter()
            .fold(0.0_f64, |most, &rise| most.max(sign * rise))
    };
    if most(1.0).min(most(-1.0)) < 1.0e-6 {
        return None;
    }
    let mut turns = (1..PLACES).filter(|&k| (seen[k - 1] < 0.0) != (seen[k] < 0.0));
    let k = turns.next().filter(|_| turns.next().is_none())?;
    let (mut low, mut high) = (place(k - 1), place(k));
    let below = seen[k - 1] < 0.0;
    for _ in 0..60 {
        let middle = 0.5 * (low + high);
        if (rise(middle)? < 0.0) == below {
            low = middle;
        } else {
            high = middle;
        }
    }
    let at = 0.5 * (low + high);
    // Faces that jump from one side to the other do not touch there.
    (rise(at)?.abs() < 1.0e-7).then_some(at)
}

/// The solid with a vertex on `edge` at `at`, and the edge's two halves.
fn parted(body: &Body, edge: EdgeId, at: f64, t: &Tolerances) -> Option<(Body, [EdgeId; 2])> {
    let topo = body.topo();
    let mut builder = BodyBuilder::new();
    for vertex in (0..topo.len_vertices() as u32).map(VertexId) {
        let tolerance = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        builder.add_vertex_with_tolerance(body.point(vertex).ok()?, tolerance);
    }
    let point = body.edge(edge).ok()?.curve.point(at).ok()?;
    let joint = builder.add_vertex_with_tolerance(point, t.linear);
    let mut map: BTreeMap<EdgeId, Vec<EdgeId>> = BTreeMap::new();
    for old in (0..topo.len_edges() as u32).map(EdgeId) {
        let geometry = body.edge(old).ok()?;
        let (start, end) = (topo.edge_start(old)?, topo.edge_end(old)?);
        let (from, to) = geometry.range;
        if geometry.degenerated {
            map.insert(old, vec![builder.add_degenerated_edge(start, t).ok()?]);
            continue;
        }
        let pieces = if old == edge {
            vec![((from, at), start, joint), ((at, to), joint, end)]
        } else {
            vec![((from, to), start, end)]
        };
        let made = pieces.into_iter().map(|(range, start, end)| {
            let curve = geometry.curve.clone();
            let added = builder.add_edge_unchecked(curve, range, start, end, geometry.tolerance);
            added.ok()
        });
        let made = made.collect::<Option<_>>()?;
        map.insert(old, made);
    }
    let mut faces = Vec::with_capacity(topo.len_faces());
    for face in (0..topo.len_faces() as u32).map(FaceId) {
        let geometry = body.face(face).ok()?;
        let mut loops = Vec::new();
        for loop_ in topo.face_loops(face)? {
            let mut uses = Vec::new();
            for use_ in &loop_.uses {
                let mut halves = map.get(&use_.edge)?.clone();
                if !use_.sense.is_forward() {
                    halves.reverse();
                }
                uses.extend(halves.into_iter().map(|edge| EdgeUse { edge, ..*use_ }));
            }
            loops.push(Loop { uses });
        }
        let added = builder
            .add_face(geometry.surface.clone(), geometry.sense, loops, t)
            .ok()?;
        builder.set_face_window(added, geometry.window).ok()?;
        builder.set_face_outer(added, geometry.outer.clone()).ok()?;
        for pcurve in geometry.pcurves.iter().filter(|p| p.edge != edge) {
            builder
                .add_face_pcurve_with_sense(
                    added,
                    map[&pcurve.edge][0],
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .ok()?;
        }
        faces.push(added);
    }
    close(&mut builder, body, &faces, &[], t).ok()?;
    let halves = <[EdgeId; 2]>::try_from(map.remove(&edge)?).ok()?;
    Some((builder.build(), halves))
}
