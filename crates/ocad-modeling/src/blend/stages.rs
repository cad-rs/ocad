//! A prism or a drafted one rounded all over in one call, where no single
//! construction takes all its corners: its uprights first, the concave ones
//! before the convex, then the loops round its two caps, by then smooth.

use super::faces::{found_at, middle_of, same_plane, sides, turns_out};
use super::*;

pub(super) fn in_stages(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Option<Body> {
    let named: BTreeSet<EdgeId> = edges.iter().copied().collect();
    let topo = body.topo();
    let whole = topo.len_solids() == 1 && topo.len_shells() == 1;
    if !whole || named.len() < 6 {
        return None;
    }
    // A block is a prism three ways, and may be too narrow for the ball in one.
    caps(body, &named)
        .into_iter()
        .find_map(|caps| between(body, &named, caps, radius, t))
}

/// The prism between two caps.
fn between(
    body: &Body,
    named: &BTreeSet<EdgeId>,
    caps: [Cap; 2],
    radius: f64,
    t: &Tolerances,
) -> Option<Body> {
    let beside = sides(body);
    let mut uprights = [Vec::new(), Vec::new()];
    for &edge in named {
        if !caps.iter().any(|(_, rim)| rim.contains(&edge)) {
            let convex = turns_out(body, edge, &beside)?;
            uprights[usize::from(convex)].push(middle_of(body, edge).ok()?);
        }
    }
    // With nothing to round first this is the call that failed.
    if uprights.iter().all(Vec::is_empty) {
        return None;
    }
    let mut made = body.clone();
    for places in uprights.iter().filter(|places| !places.is_empty()) {
        let edges = places.iter().map(|&place| found_at(&made, place, t));
        let edges = edges.collect::<Option<Vec<_>>>()?;
        // Its strips along straight walls are exact cylinders, which the loops
        // round the caps are read from.
        let open = pipeline::try_open(&made, &edges, BlendSpec::Fillet { radius }, None, t);
        made = match open {
            Ok(Some(open)) => open,
            _ => cleanly(&made, &edges, radius, t)?,
        };
    }
    for (cap, _) in caps {
        let cap = same_plane(body, cap, &made, t).ok()??;
        let rim: Vec<EdgeId> = outline(&made, cap)?.iter().map(|use_| use_.edge).collect();
        made = cleanly(&made, &rim, radius, t)?;
    }
    Some(made)
}

/// One stage, where its rounds end on the faces they meet.
fn cleanly(body: &Body, edges: &[EdgeId], radius: f64, t: &Tolerances) -> Option<Body> {
    let made = fillet_on_faces(body, edges, radius, t).ok()?;
    (!leaves_its_faces(&made)).then_some(made)
}

/// The one loop of a face.
fn outline(body: &Body, face: FaceId) -> Option<&[EdgeUse]> {
    match body.topo().face_loops(face)? {
        [only] => Some(&only.uses),
        _ => None,
    }
}

/// A plane face and its outline.
type Cap = (FaceId, BTreeSet<EdgeId>);

/// Every two plane faces with nothing in common whose outlines are named and
/// hold every corner of the solid.
fn caps(body: &Body, named: &BTreeSet<EdgeId>) -> Vec<[Cap; 2]> {
    let topo = body.topo();
    let ends = |rim: &BTreeSet<EdgeId>| -> BTreeSet<VertexId> {
        let both = |&edge: &EdgeId| [topo.edge_start(edge), topo.edge_end(edge)];
        rim.iter().flat_map(both).flatten().collect()
    };
    let rims: Vec<(FaceId, BTreeSet<EdgeId>, BTreeSet<VertexId>)> = (0..topo.len_faces() as u32)
        .map(FaceId)
        .filter(|&face| matches!(body.face(face).map(|f| &f.surface), Ok(Surface::Plane(_))))
        .filter_map(|face| {
            let uses = outline(body, face)?;
            let every = (0..uses.len()).all(|k| carried(body, uses, k, named));
            let rim: BTreeSet<EdgeId> = uses.iter().map(|use_| use_.edge).collect();
            let corners = ends(&rim);
            every.then_some((face, rim, corners))
        })
        .collect();
    let pairs = (0..rims.len()).flat_map(|a| (a + 1..rims.len()).map(move |b| (a, b)));
    pairs
        .filter_map(|(a, b)| {
            let ((one, rim_a, at_a), (two, rim_b, at_b)) = (&rims[a], &rims[b]);
            let whole = at_a.is_disjoint(at_b) && at_a.len() + at_b.len() == topo.len_vertices();
            whole.then(|| [(*one, rim_a.clone()), (*two, rim_b.clone())])
        })
        .collect()
}

/// Whether the loop's `k`th edge is named, or a named one runs on to it
/// smoothly, so that the round there takes it in.
fn carried(body: &Body, uses: &[EdgeUse], k: usize, named: &BTreeSet<EdgeId>) -> bool {
    let way = |use_: &EdgeUse, last: bool| {
        let edge = body.edge(use_.edge).ok()?;
        let forward = use_.sense.is_forward();
        let s = if last == forward {
            edge.range.1
        } else {
            edge.range.0
        };
        let along = edge.curve.derivative(s).ok()?.try_normalize(1.0e-12)?;
        Some(if forward { along } else { -along })
    };
    let n = uses.len();
    // Whether the edge runs smoothly into the one after it.
    let smooth = |k: usize| {
        way(&uses[k], true)
            .zip(way(&uses[(k + 1) % n], false))
            .is_some_and(|(a, b)| a.angle(&b) < 1.0e-6)
    };
    let is_named = |k: usize| named.contains(&uses[k % n].edge);
    let ahead = (0..n).take_while(|&j| j == 0 || smooth((k + j - 1) % n));
    let back = (0..n).take_while(|&j| j == 0 || smooth((k + n - j) % n));
    ahead.map(|j| k + j).any(is_named) || back.map(|j| k + n - j).any(is_named)
}
