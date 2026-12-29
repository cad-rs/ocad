//! Stage 3, beside the setbacks: what stands in a strip's way.
//!
//! Another feature may open into one of the rim's faces so near that the rail
//! runs through its rim: a hole beside a rounded corner, a rod beside a
//! filled one. Where the ball can touch that rim from its side of the solid it
//! rides it, and the strip has a stretch of its own there. Where it cannot,
//! the strip is cut by the feature's own wall, run on along its surface, and
//! the feature's rim takes the way round over the strip.

use super::classify::{Rim, beyond};
use super::sections::{Size, Strip, ridden};
use super::vertices::{spread, through, zero};
use super::*;

/// One feature cut out of a strip at one of its rails.
pub(super) struct Bite {
    pub side: usize,
    /// Where on the rail it begins and ends.
    pub places: [f64; 2],
    /// The loop of the side's face that is the feature's rim.
    pub rim: usize,
    /// The rim's edges, each parted where the rail crosses it.
    pub parts: BTreeMap<EdgeId, Vec<Part>>,
    /// The wall's edges that end on the rim in the strip's way.
    beside: BTreeSet<EdgeId>,
    pub way: Way,
}

/// How the strip gets past a feature.
pub(super) enum Way {
    Cut(Cutout),
    /// The ball rides the rim: the strip it leaves between the two places,
    /// and the rim's stretches there from the first place to the second.
    Ride(Box<Strip>, Vec<Ridden>),
}

/// An edge of a ridden rim, and its range in the ride's direction.
pub(super) type Ridden = (EdgeId, (f64, f64));

pub(super) struct Cutout {
    /// The rim's vertices the strip takes away.
    pub gone: BTreeSet<VertexId>,
    /// The wall's own edges that ended at those, by the places on them and on
    /// `curve` where they end now, in the order they come along `curve`.
    pub spokes: Vec<(EdgeId, VertexId, f64, f64)>,
    /// Where strip and wall meet, over `[0, 1]` between the two places.
    pub curve: Curve3,
}

/// A stretch of an edge of the feature's rim.
pub(super) struct Part {
    pub range: (f64, f64),
    /// Which of the bite's places it starts and ends at, if not at the
    /// edge's own ends.
    pub ends: [Option<usize>; 2],
    /// Whether it lies in the strip's way.
    pub inside: bool,
}

impl Bite {
    /// Whether the edge is of the feature's rim, or ends on it in the wall.
    pub fn touches(&self, edge: EdgeId) -> bool {
        self.parts.contains_key(&edge) || self.beside.contains(&edge)
    }

    pub fn cutout(&self) -> Option<&Cutout> {
        match &self.way {
            Way::Cut(cutout) => Some(cutout),
            Way::Ride(..) => None,
        }
    }

    pub fn ride(&self) -> Option<(&Strip, &[Ridden])> {
        match &self.way {
            Way::Cut(_) => None,
            Way::Ride(strip, run) => Some((strip, run)),
        }
    }
}

/// Places along an edge looked at for a crossing.
const SAMPLES: usize = 96;

/// The features the rim's rails run through. One that cannot be cut out is
/// left out, for [`setbacks::clear`] to find.
pub(super) fn bites(
    body: &Body,
    rim: &Rim,
    strip: &Strip,
    size: Size,
    t: &Tolerances,
) -> Result<Vec<Bite>, BlendError> {
    let mut found = Vec::new();
    for side in 0..2 {
        let face = rim.sides[side].face;
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        for (index, loop_) in loops.iter().enumerate() {
            if !loop_.uses.iter().any(|use_| rim.touches(use_.edge)) {
                found.extend(bite(body, rim, (strip, size), side, (index, loop_), t)?);
            }
        }
    }
    // Two in one place would cut each other.
    let apart = |a: &Bite, b: &Bite| a.places[1] < b.places[0] || b.places[1] < a.places[0];
    let clash = (0..found.len()).any(|k| found[..k].iter().any(|other| !apart(other, &found[k])));
    Ok(if clash { Vec::new() } else { found })
}

fn bite(
    body: &Body,
    rim: &Rim,
    (strip, size): (&Strip, Size),
    side: usize,
    (index, loop_): (usize, &Loop),
    t: &Tolerances,
) -> Result<Option<Bite>, BlendError> {
    let face = rim.sides[side].face;
    let rail = &strip.rails[side];
    let mut parts = BTreeMap::new();
    let mut places: Vec<f64> = Vec::new();
    for use_ in &loop_.uses {
        let geometry = body.edge(use_.edge).map_err(|_| BlendError::Missing)?;
        if geometry.degenerated || parts.contains_key(&use_.edge) {
            return Ok(None);
        }
        let (a, b) = geometry.range;
        let at = |k: usize| match k {
            SAMPLES => b,
            _ => a + (b - a) * k as f64 / SAMPLES as f64,
        };
        let mut within = Vec::with_capacity(SAMPLES + 1);
        for k in 0..=SAMPLES {
            let q = geometry.curve.point(at(k));
            within.push(strip.covers(side, q.map_err(|_| BlendError::Missing)?));
        }
        let mut pieces: Vec<Part> = Vec::new();
        let (mut from, mut start) = (a, None);
        for k in 1..=SAMPLES {
            if within[k] == within[k - 1] {
                continue;
            }
            let near = 0.5 * (at(k - 1) + at(k));
            let q = geometry
                .curve
                .point(near)
                .map_err(|_| BlendError::Missing)?;
            let Some(guess) = strip.nearest(side, q) else {
                return Ok(None);
            };
            let Some((s, x)) = meet(&geometry.curve, rail, (near, guess), t) else {
                return Ok(None);
            };
            if s <= from || s >= b || !(0.0..=1.0).contains(&x) {
                return Ok(None);
            }
            pieces.push(Part {
                range: (from, s),
                ends: [start, Some(places.len())],
                inside: within[k - 1],
            });
            (from, start) = (s, Some(places.len()));
            places.push(x);
        }
        pieces.push(Part {
            range: (from, b),
            ends: [start, None],
            inside: within[SAMPLES],
        });
        parts.insert(use_.edge, pieces);
    }
    let &[first, second] = places.as_slice() else {
        return Ok(None);
    };
    if first > second {
        places.swap(0, 1);
        for end in parts.values_mut().flatten().flat_map(|part| &mut part.ends) {
            *end = end.map(|k| 1 - k);
        }
    }
    let places = [places[0], places[1]];

    // One wall behind all of the rim that goes.
    let mut wall = None;
    let mut gone = BTreeSet::new();
    for (&edge, pieces) in &parts {
        let last = pieces.len() - 1;
        let ends = [body.topo().edge_start(edge), body.topo().edge_end(edge)];
        for (end, part) in ends.into_iter().zip([&pieces[0], &pieces[last]]) {
            if part.inside {
                gone.insert(end.ok_or(BlendError::Missing)?);
            }
        }
        if pieces.iter().any(|part| part.inside) {
            let Some(behind) = other_face(body, edge, face) else {
                return Ok(None);
            };
            if *wall.get_or_insert(behind) != behind {
                return Ok(None);
            }
        }
    }
    let Some(wall) = wall.filter(|&wall| rim.sides.iter().all(|side| side.face != wall)) else {
        return Ok(None);
    };
    let beside = gone
        .iter()
        .flat_map(|&vertex| body.topo().vertex_edges(vertex).unwrap_or(&[]))
        .copied()
        .filter(|edge| !parts.contains_key(edge))
        .collect();
    let bite = |parts, way| Bite {
        side,
        places,
        rim: index,
        parts,
        beside,
        way,
    };
    let Some(run) = inside_run(body, loop_, &parts)? else {
        return Ok(None);
    };
    let rides = touchable(body, rim, side, loop_, &run, wall)?;
    if rides {
        match size {
            Size::Ball(radius) => {
                if let Some(strip) =
                    ride(body, rim, (strip, radius), side, (places[0], wall), &run, t)
                {
                    let run = run.into_iter().map(|(edge, _, range)| (edge, range));
                    let run = run.collect();
                    return Ok(Some(bite(parts, Way::Ride(Box::new(strip), run))));
                }
            }
            Size::Setbacks(_) => {}
            _ => return Ok(None),
        }
    }
    let Some(curve) = section(body, strip, side, places, wall, t)? else {
        return Ok(None);
    };

    let mut spokes: Vec<(EdgeId, VertexId, f64, f64)> = Vec::new();
    for &vertex in &gone {
        for &edge in body.topo().vertex_edges(vertex).unwrap_or(&[]) {
            if parts.contains_key(&edge) || spokes.iter().any(|spoke| spoke.0 == edge) {
                continue;
            }
            let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
            let seam = body.topo().face_loops(wall).is_some_and(|loops| {
                let uses = loops.iter().flat_map(|loop_| &loop_.uses);
                uses.filter(|use_| use_.edge == edge).count() == 2
            });
            let start = if body.topo().edge_start(edge) == Some(vertex) {
                geometry.range.0
            } else {
                geometry.range.1
            };
            let nearest = |s: f64| {
                let p = curve.point(s).ok()?;
                let q = geometry.curve.point(start).ok()?;
                Some((p - q).norm())
            };
            let guess = (1..SAMPLES)
                .map(|k| k as f64 / SAMPLES as f64)
                .filter_map(|s| Some((s, nearest(s)?)))
                .min_by(|a, b| a.1.total_cmp(&b.1));
            let Some((at, s)) = guess
                .filter(|_| seam && !geometry.degenerated)
                .and_then(|(s, _)| meet(&geometry.curve, &curve, (start, s), t))
                .filter(|&(_, s)| s > 0.0 && s < 1.0)
            else {
                return Ok(None);
            };
            spokes.push((edge, vertex, at, s));
        }
    }
    spokes.sort_by(|a, b| a.3.total_cmp(&b.3));
    Ok(Some(bite(
        parts,
        Way::Cut(Cutout {
            gone,
            spokes,
            curve,
        }),
    )))
}

/// The stretches of a feature's rim in the strip's way, one after another
/// from the bite's first place to its second: edge, curve and the range in
/// that direction. `None` when they do not make one run.
#[allow(clippy::type_complexity)]
fn inside_run<'a>(
    body: &'a Body,
    loop_: &Loop,
    parts: &BTreeMap<EdgeId, Vec<Part>>,
) -> Result<Option<Vec<(EdgeId, &'a Curve3, (f64, f64))>>, BlendError> {
    let mut run = Vec::new();
    for use_ in &loop_.uses {
        let curve = &body.edge(use_.edge).map_err(|_| BlendError::Missing)?.curve;
        let mut pieces: Vec<_> = parts[&use_.edge]
            .iter()
            .map(|part| (part, part.range, part.ends))
            .collect();
        if !use_.sense.is_forward() {
            pieces.reverse();
            for (_, range, ends) in &mut pieces {
                (range.0, range.1) = (range.1, range.0);
                ends.reverse();
            }
        }
        run.extend(
            pieces
                .into_iter()
                .map(|(part, range, ends)| (part.inside, use_.edge, curve, range, ends)),
        );
    }
    let n = run.len();
    let Some(first) = (0..n).find(|&k| run[k].0 && run[k].4[0].is_some()) else {
        return Ok(None);
    };
    run.rotate_left(first);
    let count = run.iter().take_while(|piece| piece.0).count();
    if run[count..].iter().any(|piece| piece.0) || run[count - 1].4[1].is_none() {
        return Ok(None);
    }
    let back = run[0].4[0] == Some(1);
    let mut run: Vec<_> = run[..count]
        .iter()
        .map(|&(_, edge, curve, range, _)| (edge, curve, range))
        .collect();
    if back {
        run.reverse();
        for (.., range) in &mut run {
            (range.0, range.1) = (range.1, range.0);
        }
    }
    Ok(Some(run))
}

/// Whether the ball can touch the feature's rim: one outside the solid a
/// convex edge, one inside it a concave one.
fn touchable(
    body: &Body,
    rim: &Rim,
    side: usize,
    loop_: &Loop,
    run: &[(EdgeId, &Curve3, (f64, f64))],
    wall: FaceId,
) -> Result<bool, BlendError> {
    let (edge, curve, (a, b)) = run[run.len() / 2];
    let middle = 0.5 * (a + b);
    let point = curve.point(middle).map_err(|_| BlendError::Missing)?;
    let along = curve.derivative(middle).map_err(|_| BlendError::Missing)?;
    let forward = loop_
        .uses
        .iter()
        .any(|use_| use_.edge == edge && use_.sense.is_forward());
    let along = if forward { along } else { -along };
    let normal = |face| ocad_topoalgo::face_normal_at(body, face, point);
    let (Some(near), Some(far)) = (normal(rim.sides[side].face), normal(wall)) else {
        return Ok(false);
    };
    let rise = near.cross(&along).normalize().dot(&far.normalize());
    // A rim with no crease to speak of is touched from neither side.
    Ok(rise.abs() > 1.0e-6 && (rise < 0.0) != rim.convex)
}

/// The strip of the ball riding `run`, or `None` where it cannot.
#[allow(clippy::too_many_arguments)]
fn ride(
    body: &Body,
    rim: &Rim,
    (strip, radius): (&Strip, f64),
    side: usize,
    (from, wall): (f64, FaceId),
    run: &[(EdgeId, &Curve3, (f64, f64))],
    t: &Tolerances,
) -> Option<Strip> {
    const PANELS: usize = 32;
    // Each stretch has the share of the way its length is.
    let mut shares = vec![0.0];
    for (_, curve, (a, b)) in run {
        let at = |k: usize| {
            let s = a + (b - a) * k as f64 / PANELS as f64;
            curve.point(if k == PANELS { *b } else { s }).ok()
        };
        let mut length = shares[shares.len() - 1];
        for k in 0..PANELS {
            length += (at(k + 1)? - at(k)?).norm();
        }
        shares.push(length);
    }
    let whole = shares[run.len()];
    let place = |k: usize, f: f64| {
        let (_, curve, (a, b)) = run[k];
        let s = if f == 1.0 { b } else { a + (b - a) * f };
        let along = curve.derivative(s).ok()? * (b - a);
        let point = curve.point(s).ok()?;
        let along = along.try_normalize(1.0e-12)?;
        // A fitted edge's derivative ripples; its faces' normals do not.
        let exact = rim.sides[side]
            .normal(ocad_topoalgo::surface_to_uv(&rim.sides[side].surface, point).ok()?)
            .zip(ocad_topoalgo::face_normal_at(body, wall, point))
            .and_then(|(a, b)| Some(a.cross(&b.try_normalize(1.0e-12)?)))
            .filter(|exact| exact.norm() > 1.0e-3)
            .map(|exact| exact.normalize() * exact.dot(&along).signum())
            .filter(|exact| exact.dot(&along) > 1.0 - 1.0e-9);
        Some((point, exact.unwrap_or(along)))
    };
    for k in 1..run.len() {
        if place(k - 1, 1.0)?.1.angle(&place(k, 0.0)?.1) > t.angular.max(1.0e-6) {
            return None;
        }
    }
    let edge = |x: f64| {
        let at = x * whole;
        let k = shares.partition_point(|&s| s <= at).clamp(1, run.len()) - 1;
        place(k, (at - shares[k]) / (shares[k + 1] - shares[k]))
    };
    let near = |station: &&super::sections::Station| (station.x - from).abs();
    let seed = strip
        .stations
        .iter()
        .min_by(|a, b| near(a).total_cmp(&near(b)))?
        .uv[1 - side];
    ridden(rim, radius, side, edge, seed, t)
}

/// The one other face that uses an edge.
fn other_face(body: &Body, edge: EdgeId, face: FaceId) -> Option<FaceId> {
    let mut users = Vec::new();
    for other in (0..body.topo().len_faces() as u32).map(FaceId) {
        for loop_ in body.topo().face_loops(other)? {
            let uses = loop_.uses.iter().filter(|use_| use_.edge == edge);
            users.extend(uses.map(|_| other));
        }
    }
    match users[..] {
        [a, b] if a == face && b != face => Some(b),
        [a, b] if b == face && a != face => Some(a),
        _ => None,
    }
}

/// The curve in which the wall's surface cuts the strip, from one place on
/// the rail round to the other: found along rays that fan out over the strip
/// from halfway between them.
fn section(
    body: &Body,
    strip: &Strip,
    side: usize,
    places: [f64; 2],
    wall: FaceId,
    t: &Tolerances,
) -> Result<Option<Curve3>, BlendError> {
    let surface = &body.face(wall).map_err(|_| BlendError::Missing)?.surface;
    let (edge, inward) = if side == 0 { (0.0, 1.0) } else { (1.0, -1.0) };
    let point = |x: f64, v: f64| strip.surface.point(x, v).ok();
    let (middle, half) = (0.5 * (places[0] + places[1]), 0.5 * (places[1] - places[0]));
    let span = point(places[0], edge)
        .zip(point(places[1], edge))
        .map(|(a, b)| 0.5 * (b - a).norm());
    let width = point(middle, 0.0)
        .zip(point(middle, 1.0))
        .map(|(a, b)| (b - a).norm());
    let (Some(span), Some(width)) = (span, width.filter(|&width| width > t.linear)) else {
        return Ok(None);
    };
    let Some(hub) = point(middle, edge).and_then(|p| beyond(surface, 1.0, p)) else {
        return Ok(None);
    };
    let find = |s: f64| -> Option<(f64, Point3<f64>)> {
        let (sin, cos) = (std::f64::consts::PI * s).sin_cos();
        let at = |r: f64| {
            let x = middle - half * r * cos;
            let turn = edge + inward * r * sin.max(0.0) * span / width;
            let on = (0.0..=1.0).contains(&x) && (0.0..=1.0).contains(&turn);
            on.then(|| point(x, spread(strip, x)(turn)))?
        };
        let out = |r: f64| Some(-hub.signum() * beyond(surface, 1.0, at(r)?)?);
        const STEP: f64 = 0.0625;
        let mut inner = 0.0;
        for _ in 0..64 {
            let outer = inner + STEP;
            if out(outer)? > 0.0 {
                let r = zero(out, outer, inner)?;
                return Some((r, at(r)?));
            }
            inner = outer;
        }
        None
    };
    Ok(through(find, t)?.map(|(curve, _)| curve))
}

/// Where two curves meet, by least squares from places near it on each.
fn meet(a: &Curve3, b: &Curve3, (mut s, mut x): (f64, f64), t: &Tolerances) -> Option<(f64, f64)> {
    for _ in 0..50 {
        let gap = b.point(x).ok()? - a.point(s).ok()?;
        let (da, db) = (a.derivative(s).ok()?, -b.derivative(x).ok()?);
        let (aa, ab, bb) = (da.dot(&da), da.dot(&db), db.dot(&db));
        let det = aa * bb - ab * ab;
        if det <= 1.0e-12 * aa * bb {
            return None;
        }
        let (ga, gb) = (gap.dot(&da), gap.dot(&db));
        let (ds, dx) = ((ga * bb - gb * ab) / det, (gb * aa - ga * ab) / det);
        (s, x) = (s + ds, (x + dx).clamp(0.0, 1.0));
        if ds.abs() * aa.sqrt() + dx.abs() * bb.sqrt() <= 1.0e-13 {
            break;
        }
    }
    let gap = (b.point(x).ok()? - a.point(s).ok()?).norm();
    (gap <= t.linear).then_some((s, x))
}
