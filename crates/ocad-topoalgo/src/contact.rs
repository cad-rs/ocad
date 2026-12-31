//! Shells that touch themselves along edges, counted from outside.
//!
//! A void that touches the skin along a curve leaves two edges there, each
//! between the faces of one side of the solid. The solid holds the curve, so
//! its tunnels and voids are those the space outside sees: by Alexander
//! duality, the genera of the surfaces that space ends on, and all of those
//! surfaces but the outermost.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_topo::{EdgeId, FaceId, Sense, ShellId};

/// Points compared along two edges to tell that they are one curve.
const SAMPLES: usize = 8;
/// How far into a face to look from its edge, over the edge's extent.
const STEP: f64 = 0.01;

/// One use of an edge by a face, and the use after it round the loop.
struct Use {
    face: FaceId,
    edge: EdgeId,
    forward: bool,
    next: usize,
}

/// The surfaces outside the shell: how many, and their genera together.
pub(crate) struct Outside {
    pub(crate) surfaces: u64,
    pub(crate) genus: u64,
}

struct Sets(Vec<usize>);

impl Sets {
    fn new(len: usize) -> Self {
        Self((0..len).collect())
    }

    fn root(&mut self, mut at: usize) -> usize {
        while self.0[at] != at {
            self.0[at] = self.0[self.0[at]];
            at = self.0[at];
        }
        at
    }

    fn join(&mut self, a: usize, b: usize) {
        let (a, b) = (self.root(a), self.root(b));
        self.0[a] = b;
    }
}

/// `None` where the shell nowhere touches itself along an edge, or where the
/// faces round such an edge cannot be told apart.
pub(crate) fn seen_from_outside(body: &Body, shell: ShellId, linear: f64) -> Option<Outside> {
    let topo = body.topo();
    let mut uses: Vec<Use> = Vec::new();
    let mut loops: BTreeMap<FaceId, i64> = BTreeMap::new();
    for face in topo.shell_faces(shell)?.iter().map(|use_| use_.face) {
        for loop_ in topo.face_loops(face)? {
            *loops.entry(face).or_default() += 1;
            let (first, count) = (uses.len(), loop_.uses.len());
            uses.extend(loop_.uses.iter().enumerate().map(|(k, use_)| Use {
                face,
                edge: use_.edge,
                forward: use_.sense == Sense::Forward,
                next: first + (k + 1) % count,
            }));
        }
    }
    let mut users: BTreeMap<EdgeId, Vec<usize>> = BTreeMap::new();
    let mut collapsed: BTreeSet<EdgeId> = BTreeSet::new();
    for (index, use_) in uses.iter().enumerate() {
        if body.edge(use_.edge).ok()?.degenerated {
            collapsed.insert(use_.edge);
        } else {
            users.entry(use_.edge).or_default().push(index);
        }
    }
    let mut partner: BTreeMap<usize, usize> = BTreeMap::new();
    for pair in users.values() {
        let &[a, b] = pair.as_slice() else {
            return None;
        };
        partner.insert(a, b);
        partner.insert(b, a);
    }
    let doubled = doubled(body, &users, linear)?;
    if doubled.is_empty() {
        return None;
    }
    for (one, other, along) in doubled {
        let [a, b] = [users[&one][0], users[&one][1]];
        let [c, d] = [users[&other][0], users[&other][1]];
        if uses[a].forward == uses[b].forward || uses[c].forward == uses[d].forward {
            return None;
        }
        if !paired_by_solid(body, [&uses[a], &uses[b]], [&uses[c], &uses[d]])? {
            continue;
        }
        // Outside, too, the two faces of an edge run along it opposite ways.
        let opposed = (uses[a].forward == uses[c].forward) != along;
        let (c, d) = if opposed { (c, d) } else { (d, c) };
        for (x, y) in [(a, c), (b, d)] {
            partner.insert(x, y);
            partner.insert(y, x);
        }
    }

    // Every use has a start and an end; those that meet in one corner of the
    // surface are one vertex of it.
    let (start, end) = (|k: usize| 2 * k, |k: usize| 2 * k + 1);
    let mut corners = Sets::new(2 * uses.len());
    for (k, use_) in uses.iter().enumerate() {
        corners.join(end(k), start(use_.next));
        if collapsed.contains(&use_.edge) {
            corners.join(start(k), end(k));
        }
        if let Some(&other) = partner.get(&k) {
            corners.join(start(k), end(other));
        }
    }
    let faces: Vec<FaceId> = loops.keys().copied().collect();
    let place = |face: FaceId| faces.binary_search(&face).ok();
    let mut surfaces = Sets::new(faces.len());
    for (&a, &b) in &partner {
        surfaces.join(place(uses[a].face)?, place(uses[b].face)?);
    }
    let mut euler: BTreeMap<usize, i64> = BTreeMap::new();
    for (k, face) in faces.iter().enumerate() {
        *euler.entry(surfaces.root(k)).or_default() += 2 - loops[face];
    }
    for (k, use_) in uses.iter().enumerate() {
        let root = surfaces.root(place(use_.face)?);
        let count = euler.entry(root).or_default();
        *count += i64::from(corners.root(start(k)) == start(k));
        *count += i64::from(corners.root(end(k)) == end(k));
        *count -= i64::from(partner.get(&k).is_some_and(|&other| other > k));
    }
    let mut genus = 0;
    for &count in euler.values() {
        if count > 2 || count % 2 != 0 {
            return None;
        }
        genus += ((2 - count) / 2) as u64;
    }
    Some(Outside {
        surfaces: euler.len() as u64,
        genus,
    })
}

/// Pairs of edges on one curve between the same vertices, and whether they
/// run the same way. `None` where more than two do.
fn doubled(
    body: &Body,
    users: &BTreeMap<EdgeId, Vec<usize>>,
    linear: f64,
) -> Option<Vec<(EdgeId, EdgeId, bool)>> {
    let topo = body.topo();
    let mut between: BTreeMap<[u32; 2], Vec<EdgeId>> = BTreeMap::new();
    for &edge in users.keys() {
        let mut ends = [topo.edge_start(edge)?.0, topo.edge_end(edge)?.0];
        ends.sort_unstable();
        between.entry(ends).or_default().push(edge);
    }
    let mut found = Vec::new();
    let mut taken = BTreeSet::new();
    for edges in between.values() {
        for (k, &a) in edges.iter().enumerate() {
            for &b in &edges[k + 1..] {
                let Some(along) = same_curve(body, a, b, linear) else {
                    continue;
                };
                if !taken.insert(a) || !taken.insert(b) {
                    return None;
                }
                found.push((a, b, along));
            }
        }
    }
    Some(found)
}

fn at(body: &Body, edge: EdgeId, part: f64) -> Option<Point3<f64>> {
    let edge = body.edge(edge).ok()?;
    let t = edge.range.0 + (edge.range.1 - edge.range.0) * part;
    edge.curve.point(t).ok()
}

fn same_curve(body: &Body, a: EdgeId, b: EdgeId, linear: f64) -> Option<bool> {
    let reach = 10.0 * linear
        + body.edge(a).ok()?.tolerance.max(0.0)
        + body.edge(b).ok()?.tolerance.max(0.0);
    [true, false].into_iter().find(|&along| {
        (0..=SAMPLES).all(|k| {
            let part = k as f64 / SAMPLES as f64;
            let other = if along { part } else { 1.0 - part };
            matches!(
                (at(body, a, part), at(body, b, other)),
                (Some(p), Some(q)) if (p - q).norm() <= reach
            )
        })
    })
}

/// Whether each edge joins its two faces across the solid, not across the
/// space outside. The pair at the lesser angle has nothing between its faces,
/// so the side of one that the other lies on tells.
fn paired_by_solid(body: &Body, one: [&Use; 2], other: [&Use; 2]) -> Option<bool> {
    let mut least: Option<(f64, bool)> = None;
    for [a, b] in [one, other] {
        let (p, normal) = beside(body, a)?;
        let (q, _) = beside(body, b)?;
        let apart = q - p;
        if least.is_none_or(|(distance, _)| apart.norm() < distance) {
            least = Some((apart.norm(), apart.dot(&normal) < 0.0));
        }
    }
    least.map(|(_, solid)| solid)
}

/// A point of the face just in from the middle of the edge, and the face's
/// outward normal there.
fn beside(body: &Body, use_: &Use) -> Option<(Point3<f64>, Vector3<f64>)> {
    const MIDDLE: f64 = 0.5;
    const NEAR: f64 = 1.0e-4;
    let foot = at(body, use_.edge, MIDDLE)?;
    let ahead = at(body, use_.edge, MIDDLE + NEAR)? - at(body, use_.edge, MIDDLE - NEAR)?;
    let along = if use_.forward { ahead } else { -ahead }.try_normalize(0.0)?;
    let extent = (0..=SAMPLES)
        .filter_map(|k| at(body, use_.edge, k as f64 / SAMPLES as f64))
        .map(|p| (p - foot).norm())
        .fold(0.0, f64::max);
    let normal = crate::nearest::outward_normal(body, use_.face, foot, None).ok()??;
    let inward = normal.cross(&along).try_normalize(0.0)?;
    let surface = &body.face(use_.face).ok()?.surface;
    let (u, v) = crate::surface_to_uv(surface, foot + inward * (STEP * extent)).ok()?;
    let point = surface.point(u, v).ok()?;
    let normal = crate::nearest::outward_normal(body, use_.face, point, Some((u, v))).ok()??;
    Some((point, normal))
}
