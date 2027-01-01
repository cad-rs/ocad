//! Rounds named by faces, or by edges each at a radius of its own, made of
//! the rolling-ball fillet and of face deletion.

use super::*;
use crate::BoolOp;

/// The faces beside each edge, each face once.
pub(super) fn sides(body: &Body) -> BTreeMap<EdgeId, BTreeSet<FaceId>> {
    blend_edge_face_map(body)
        .into_iter()
        .map(|(edge, faces)| (edge, faces.into_iter().collect()))
        .collect()
}

/// The edges two faces share.
fn shared(body: &Body, a: FaceId, b: FaceId) -> Vec<EdgeId> {
    sides(body)
        .into_iter()
        .filter(|(_, faces)| faces.contains(&a) && faces.contains(&b))
        .map(|(edge, _)| edge)
        .collect()
}

/// A plane face's outward normal, and its place along it.
fn flat(body: &Body, face: FaceId) -> Option<(Vector3<f64>, f64)> {
    let plane = surface_plane(&body.face(face).ok()?.surface)?;
    let normal = body
        .face_outward_normal(face, plane.normal())
        .try_normalize(1.0e-12)?;
    Some((normal, normal.dot(&plane.origin().coords)))
}

/// The face of `after` that lies where a plane face stood in `before`.
pub(super) fn same_plane(
    before: &Body,
    face: FaceId,
    after: &Body,
    t: &Tolerances,
) -> Result<Option<FaceId>, BlendError> {
    let Some((normal, place)) = flat(before, face) else {
        return Ok(None);
    };
    let slack = match_tol(t, scale_of(before));
    let mut found = (0..after.topo().len_faces() as u32)
        .map(FaceId)
        .filter(|&candidate| {
            flat(after, candidate)
                .is_some_and(|(n, p)| (n - normal).norm() <= 1.0e-9 && (p - place).abs() <= slack)
        });
    Ok(found.next().filter(|_| found.next().is_none()))
}

/// Rounds between two plane faces that meet in an edge or stand either side
/// of faces narrower than the round. Those go: the two faces run on to the
/// edge they would share, and the ball rolls along it.
pub(super) fn between(
    body: &Body,
    [a, b]: [FaceId; 2],
    radius: f64,
    t: &Tolerances,
) -> Result<Body, BlendError> {
    let edges = shared(body, a, b);
    if !edges.is_empty() {
        return fillet(body, &edges, radius, t);
    }
    let unsupported = |why: &str| BlendError::Unsupported(why.to_string());
    let beside = sides(body);
    let next_to = |face: FaceId| -> BTreeSet<FaceId> {
        let pairs = beside.values().filter(|faces| faces.contains(&face));
        pairs.flatten().copied().filter(|&f| f != face).collect()
    };
    let common: Vec<FaceId> = next_to(a).intersection(&next_to(b)).copied().collect();
    // The faces at the ends of the edge to be also touch both.
    let (Some((na, _)), Some((nb, _))) = (flat(body, a), flat(body, b)) else {
        return Err(unsupported("a round between faces that are not planes"));
    };
    let along = na.cross(&nb);
    let across: Vec<FaceId> = common
        .into_iter()
        .filter(|&face| {
            flat(body, face).is_some_and(|(n, _)| n.dot(&along).abs() <= 1.0e-9 * along.norm())
        })
        .collect();
    let [narrow] = across[..] else {
        return Err(unsupported("a round across more than one face"));
    };
    // The ball must clear the face it takes the place of.
    let (n, place) = flat(body, narrow).ok_or(BlendError::Missing)?;
    let sharp = crate::delete::delete_faces(body, &[narrow], t)
        .map_err(|error| BlendError::Unsupported(format!("the faces do not meet: {error}")))?;
    // The faces run on as pieces of their planes.
    let options = ocad_healing::HealingOptions::new(*t);
    let sharp = ocad_healing::unify_planar_faces(&sharp, &options)
        .map_err(|error| BlendError::InvalidResult(error.to_string()))?
        .body;
    let (Some(a), Some(b)) = (
        same_plane(body, a, &sharp, t)?,
        same_plane(body, b, &sharp, t)?,
    ) else {
        return Err(unsupported("a face cannot be told once the gap is closed"));
    };
    let edges = shared(&sharp, a, b);
    let [edge] = edges[..] else {
        return Err(unsupported("the two faces do not meet in one edge"));
    };
    let start = sharp.topo().edge_start(edge).ok_or(BlendError::Missing)?;
    let corner = sharp.point(start).map_err(|_| BlendError::Missing)?;
    // On the bisector, the ball stands `radius·(1/cos − 1)` off the edge.
    let out = (na + nb)
        .try_normalize(1.0e-12)
        .ok_or(BlendError::Missing)?;
    let depth = n.dot(&corner.coords) - place;
    let way = if depth > 0.0 { 1.0 } else { -1.0 };
    let nearest = corner - out * (way * radius * (1.0 / out.dot(&na) - 1.0));
    if way * (n.dot(&nearest.coords) - place) > t.linear {
        return Err(unsupported("the round does not clear the face between"));
    }
    fillet(&sharp, &[edge], radius, t)
}

/// One round over the face two edges share, where the ball clears it.
pub(super) fn swallowing(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Option<Body> {
    let &[one, two] = edges else {
        return None;
    };
    let beside = sides(body);
    let (one, two) = (beside.get(&one)?, beside.get(&two)?);
    let mut common = one.intersection(two);
    let narrow = common.next().filter(|_| common.next().is_none())?;
    let beyond = |faces: &BTreeSet<FaceId>| faces.iter().copied().find(|face| face != narrow);
    let pair = [beyond(one)?, beyond(two)?];
    // Faces that meet elsewhere would be rounded there instead.
    if pair[0] == pair[1] || !shared(body, pair[0], pair[1]).is_empty() {
        return None;
    }
    between(body, pair, radius, t).ok()
}

/// Rounds `edges` where the ball reaches past a face beside them, over the
/// smooth edge to a round made earlier that turns the same way: the two are
/// trimmed against each other along a crease, as if both had been cut from
/// the sharp solid.
pub(super) fn over_rounds(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Option<Body> {
    let beside = sides(body);
    let convex = turns_out(body, *edges.first()?, &beside)?;
    let mut faces: BTreeSet<FaceId> = BTreeSet::new();
    for edge in edges {
        if turns_out(body, *edge, &beside)? != convex {
            return None;
        }
        faces.extend(beside.get(edge)?);
    }
    for &face in &faces {
        let alike: BTreeSet<FaceId> = beside
            .iter()
            .filter(|(_, pair)| pair.contains(&face) && pair.len() == 2)
            .filter(|(edge, _)| smooth_at(body, **edge, &beside).is_some())
            .filter_map(|(_, pair)| pair.iter().copied().find(|&other| other != face))
            .filter(|other| !faces.contains(other))
            .filter(|&other| bulges(body, other) == Some(convex))
            .collect();
        if !alike.is_empty()
            && let Some(made) = trimmed(body, edges, &alike, radius, convex, t)
        {
            return Some(made);
        }
    }
    None
}

/// The round cut from the solid without the earlier `rounds`, and both
/// brought together.
fn trimmed(
    body: &Body,
    edges: &[EdgeId],
    rounds: &BTreeSet<FaceId>,
    radius: f64,
    convex: bool,
    t: &Tolerances,
) -> Option<Body> {
    let rounds = Vec::from_iter(rounds.iter().copied());
    let sharp = joined(&crate::delete::delete_faces(body, &rounds, t).ok()?, t)?;
    let named = edges
        .iter()
        .map(|&edge| found_at(&sharp, middle_of(body, edge).ok()?, t))
        .collect::<Option<Vec<_>>>()?;
    let round = fillet_on_faces(&sharp, &named, radius, t).ok()?;
    let op = if convex { BoolOp::Common } else { BoolOp::Fuse };
    joined(&crate::delete::run(op, body, &round, t).ok()?, t)
}

/// The round made where the pieces of each surface are one face, if any is in
/// pieces: a strip may cross from one to the next.
pub(super) fn on_joined(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Option<Body> {
    let options = ocad_healing::HealingOptions::new(*t);
    let whole = ocad_healing::unify_same_domain(body, &options).ok()?.body;
    if whole.topo().len_faces() >= body.topo().len_faces() {
        return None;
    }
    let named = edges
        .iter()
        .map(|&edge| found_at(&whole, middle_of(body, edge).ok()?, t))
        .collect::<Option<BTreeSet<_>>>()?;
    fillet(&whole, &Vec::from_iter(named), radius, t).ok()
}

/// The solid with the pieces of each plane made one face again.
fn joined(body: &Body, t: &Tolerances) -> Option<Body> {
    let options = ocad_healing::HealingOptions::new(*t);
    ocad_healing::unify_planar_faces(body, &options)
        .ok()
        .map(|unified| unified.body)
}

/// A face and its outward normal somewhere.
type Facing = (FaceId, Vector3<f64>);

/// The outward normals of an edge's two faces halfway along it.
fn normals_beside(
    body: &Body,
    edge: EdgeId,
    beside: &BTreeMap<EdgeId, BTreeSet<FaceId>>,
) -> Option<(Point3<f64>, [Facing; 2])> {
    let middle = middle_of(body, edge).ok()?;
    let normals = beside.get(&edge)?.iter().map(|&face| {
        let normal = ocad_topoalgo::face_normal_at(body, face, middle)?;
        Some((face, normal.try_normalize(1.0e-12)?))
    });
    let normals: Vec<_> = normals.collect::<Option<_>>()?;
    Some((middle, normals.try_into().ok()?))
}

/// Something where an edge's faces run on into each other.
fn smooth_at(body: &Body, edge: EdgeId, beside: &BTreeMap<EdgeId, BTreeSet<FaceId>>) -> Option<()> {
    let (_, [(_, a), (_, b)]) = normals_beside(body, edge, beside)?;
    (a.angle(&b) < 1.0e-6).then_some(())
}

/// Whether the solid turns outward over an edge. `None` where it is smooth.
pub(super) fn turns_out(
    body: &Body,
    edge: EdgeId,
    beside: &BTreeMap<EdgeId, BTreeSet<FaceId>>,
) -> Option<bool> {
    let (_, [(face, a), (_, b)]) = normals_beside(body, edge, beside)?;
    let range = body.edge(edge).ok()?.range;
    let into = into_face(body, face, edge, 0.5 * (range.0 + range.1))?;
    let rise = into.dot(&b);
    (a.angle(&b) > 1.0e-6).then_some(rise < 0.0)
}

/// The way into `face` square to its edge, at the edge's parameter `t`.
pub(super) fn into_face(body: &Body, face: FaceId, edge: EdgeId, t: f64) -> Option<Vector3<f64>> {
    let curve = &body.edge(edge).ok()?.curve;
    let normal = ocad_topoalgo::face_normal_at(body, face, curve.point(t).ok()?)?;
    let along = curve.derivative(t).ok()?;
    let mut uses = body.topo().face_loops(face)?.iter().flat_map(|l| &l.uses);
    let sense = uses.find(|use_| use_.edge == edge)?.sense;
    let along = if sense.is_forward() { along } else { -along };
    normal.cross(&along).try_normalize(1.0e-12)
}

/// Whether a round's face bulges out of the solid, or `None` where it is none.
fn bulges(body: &Body, face: FaceId) -> Option<bool> {
    let geometry = body.face(face).ok()?;
    let edge = body.topo().face_loops(face)?.first()?.uses.first()?.edge;
    let point = middle_of(body, edge).ok()?;
    let hub = match &geometry.surface {
        Surface::Cylinder(wall) => {
            wall.origin() + wall.axis() * (point - wall.origin()).dot(&wall.axis())
        }
        Surface::Torus(ring) => {
            let arm = point - ring.center();
            let arm = arm - ring.z_dir() * arm.dot(&ring.z_dir());
            ring.center() + arm.try_normalize(1.0e-12)? * ring.major_radius()
        }
        _ => return None,
    };
    let normal = ocad_topoalgo::face_normal_at(body, face, point)?;
    Some(normal.dot(&(point - hub)) > 0.0)
}

/// Rounds a plane face away: the ball touching it and the plane faces either
/// side rolls along both its edges, and the two rounds meet where it touches.
pub(super) fn full(
    body: &Body,
    side_a: FaceId,
    middle: FaceId,
    side_b: FaceId,
    t: &Tolerances,
) -> Result<Body, BlendError> {
    if side_a == middle || side_b == middle || side_a == side_b {
        return Err(BlendError::InvalidInput(
            "a full round names three different faces".to_string(),
        ));
    }
    let mut planes = Vec::with_capacity(3);
    for face in [side_a, middle, side_b] {
        planes.push(flat(body, face).ok_or_else(|| {
            BlendError::Unsupported("a full round of faces that are not planes".to_string())
        })?);
    }
    let (first, second) = (shared(body, side_a, middle), shared(body, side_b, middle));
    let ([first], [second]) = (&first[..], &second[..]) else {
        return Err(BlendError::InvalidInput(
            "the middle face must share one edge with each side".to_string(),
        ));
    };
    // The centre stands the radius inside all three; the run of the edges is
    // left free.
    let run = planes[1].0.cross(&planes[0].0);
    let rows = nalgebra::Matrix4::from_fn(|r, c| match (r, c) {
        (3, 3) => 0.0,
        (3, _) => run[c],
        (_, 3) => 1.0,
        _ => planes[r].0[c],
    });
    let start = body.topo().edge_start(*first).ok_or(BlendError::Missing)?;
    let corner = body.point(start).map_err(|_| BlendError::Missing)?;
    let places = nalgebra::Vector4::new(
        planes[0].1,
        planes[1].1,
        planes[2].1,
        run.dot(&corner.coords),
    );
    if planes[2].0.dot(&run).abs() > 1.0e-9 * run.norm() {
        return Err(BlendError::Unsupported(
            "a full round between edges that are not parallel".to_string(),
        ));
    }
    let radius = rows
        .lu()
        .solve(&places)
        .map(|x| x[3].abs())
        .filter(|radius| radius.is_finite() && *radius > t.linear)
        .ok_or_else(|| BlendError::Degenerate("no ball touches the three faces".to_string()))?;
    // One round after the other: both at once would leave the middle face with
    // no width between them.
    let spec = BlendSpec::Fillet { radius };
    let place = middle_of(body, *second)?;
    let unsupported =
        || BlendError::Unsupported("a round along the middle face is not built here".to_string());
    let once = tool::try_blend_by_tool(body, &[*first], spec, None, t)?.ok_or_else(unsupported)?;
    let second = found_at(&once, place, t).ok_or_else(unsupported)?;
    tool::try_blend_by_tool(&once, &[second], spec, None, t)?.ok_or_else(unsupported)
}

/// The point halfway along an edge.
pub(super) fn middle_of(body: &Body, edge: EdgeId) -> Result<Point3<f64>, BlendError> {
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    let middle = 0.5 * (geometry.range.0 + geometry.range.1);
    geometry
        .curve
        .point(middle)
        .map_err(|_| BlendError::Missing)
}

pub(super) fn found_at(body: &Body, point: Point3<f64>, t: &Tolerances) -> Option<EdgeId> {
    let reach = match_tol(t, scale_of(body));
    ocad_topoalgo::edge_at(body, point, reach).ok().flatten()
}

/// Rounds each edge at its own radius: the widest first, so that where edges
/// meet, a narrower round finds the wider one already running past.
pub(super) fn each(
    body: &Body,
    edges: &[EdgeId],
    radii: &[f64],
    t: &Tolerances,
) -> Result<Body, BlendError> {
    if edges.is_empty() || edges.len() != radii.len() {
        return Err(BlendError::InvalidInput(
            "each named edge needs its own radius".to_string(),
        ));
    }
    if !radii.iter().all(|r| r.is_finite() && *r > 0.0) {
        return Err(BlendError::InvalidInput(
            "a fillet radius must be positive".to_string(),
        ));
    }
    let mut order: Vec<(EdgeId, f64)> = Vec::new();
    for (&edge, &radius) in edges.iter().zip(radii) {
        match order.iter().find(|(named, _)| *named == edge) {
            None => order.push((edge, radius)),
            Some((_, first)) if (first - radius).abs() <= t.linear => {}
            Some(_) => {
                return Err(BlendError::InvalidInput(
                    "an edge is named with two radii".to_string(),
                ));
            }
        }
    }
    order.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
    // Where an edge is found again once its neighbours are rounded.
    let mut left = Vec::with_capacity(order.len());
    for (edge, radius) in order {
        left.push((middle_of(body, edge)?, radius));
    }
    let mut result = body.clone();
    let mut left = &left[..];
    while let Some(&(_, radius)) = left.first() {
        let found = left
            .iter()
            .map(|&(point, radius)| Some((found_at(&result, point, t)?, radius)))
            .collect::<Option<Vec<_>>>()
            .ok_or_else(|| {
                BlendError::Unsupported(
                    "a wider round leaves nothing of a named edge's middle".to_string(),
                )
            })?;
        // The rest may run into each other round the rounds already made.
        if let Some(done) = pipeline::try_sized(&result, &found.iter().copied().collect(), t)? {
            return Ok(done);
        }
        let same = left.partition_point(|(_, r)| (r - radius).abs() <= t.linear);
        let now: Vec<EdgeId> = found[..same].iter().map(|(edge, _)| *edge).collect();
        result = fillet(&result, &now, radius, t)?;
        left = &left[same..];
    }
    Ok(result)
}
