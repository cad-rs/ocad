//! Solids that touch themselves or each other along an edge, parted there:
//! each wedge of material round the edge gets a copy of its own, and what no
//! edge joins any more is a solid of its own.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_build::BodyBuilder;
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, FaceId, FaceUse, Sense, SolidId};
use ocad_topoalgo::{PointClass, classify_point, face_normal_at, solid_volume};

use crate::solids::{copy_shells, shells_of};

/// One pass of a face along an edge.
type Pass = (EdgeId, FaceId, bool);

/// Which copy of its edge each pass is given, where that is not the first.
pub(crate) type Copies = BTreeMap<Pass, usize>;

/// `body` with every edge between more than two faces parted. `None` where
/// there is none, or the faces round one do not tell its wedges.
pub(crate) fn parted(body: &Body, t: &Tolerances) -> Option<Body> {
    let mut passes: BTreeMap<EdgeId, Vec<(FaceId, Sense)>> = BTreeMap::new();
    let mut solids = Vec::new();
    for solid in (0..body.topo().len_solids() as u32).map(SolidId) {
        let shells: Vec<Vec<FaceUse>> = shells_of(body, solid)
            .into_iter()
            .map(|shell| body.topo().shell_faces(shell).map(<[FaceUse]>::to_vec))
            .collect::<Option<_>>()?;
        for use_ in shells.iter().flatten() {
            if use_.sense != Sense::Forward {
                return None;
            }
            for edge_use in (body.topo().face_loops(use_.face)?.iter()).flat_map(|l| &l.uses) {
                if !body.edge(edge_use.edge).ok()?.degenerated {
                    let round = passes.entry(edge_use.edge).or_default();
                    round.push((use_.face, edge_use.sense));
                }
            }
        }
        solids.push(shells);
    }
    let mut copies = Copies::new();
    for (&edge, round) in passes.iter().filter(|(_, round)| round.len() > 2) {
        let distinct: BTreeSet<_> = round.iter().map(|(f, s)| (*f, s.is_forward())).collect();
        if distinct.len() != round.len() {
            return None;
        }
        for (copy, wedge) in wedges(body, edge, round)?.into_iter().enumerate() {
            for (face, sense) in wedge {
                copies.insert((edge, face, sense.is_forward()), copy);
            }
        }
    }
    if copies.is_empty() {
        return None;
    }
    let mut out = BodyBuilder::new();
    for shells in solids {
        for solid in rejoined(body, shells, &copies, t)? {
            copy_shells(&mut out, body, &solid, &copies, t).ok()?;
        }
    }
    Some(out.build())
}

/// The passes round an edge in pairs with material between them.
fn wedges(
    body: &Body,
    edge: EdgeId,
    round: &[(FaceId, Sense)],
) -> Option<Vec<[(FaceId, Sense); 2]>> {
    const APART: f64 = 1.0e-7;
    let geometry = body.edge(edge).ok()?;
    let (from, to) = geometry.range;
    let at = |part: f64| geometry.curve.point(from + (to - from) * part).ok();
    // Clear of the middle, where seams like to lie.
    let foot = at(0.37)?;
    let size = [0.0, 0.25, 0.5, 0.75, 1.0]
        .into_iter()
        .filter_map(at)
        .map(|p| (p - foot).norm())
        .fold(0.0, f64::max);
    let along = geometry.curve.derivative(from + (to - from) * 0.37).ok()?;
    let along = along.try_normalize(1.0e-12)? * (to - from).signum();
    let mut frame: Option<(Vector3<f64>, Vector3<f64>)> = None;
    let mut turned = Vec::with_capacity(round.len());
    for &(face, sense) in round {
        let normal = face_normal_at(body, face, foot)?;
        let way = if sense.is_forward() { along } else { -along };
        let into = normal.cross(&way).try_normalize(1.0e-9)?;
        let (x, y) = *frame.get_or_insert((into, along.cross(&into)));
        // Faces that touch along the edge part only farther out.
        let out = landed(body, face, foot + into * (0.02 * size))? - foot;
        let angle = out.dot(&y).atan2(out.dot(&x)).rem_euclid(TAU);
        // Rounding may put the first one a hair under a whole turn.
        let angle = if TAU - angle < APART { 0.0 } else { angle };
        let opens = along.cross(&into).dot(&normal) < 0.0;
        turned.push((angle, opens, (face, sense)));
    }
    turned.sort_by(|a, b| a.0.total_cmp(&b.0));
    let count = turned.len();
    let next = |k: usize| &turned[(k + 1) % count];
    let mut pairs = Vec::with_capacity(count / 2);
    for (k, &(angle, opens, pass)) in turned.iter().enumerate() {
        let &(other, closes, partner) = next(k);
        if opens == closes || (other - angle).abs() < APART {
            return None;
        }
        if opens {
            pairs.push([pass, partner]);
        }
    }
    Some(pairs)
}

/// `p` moved square onto the surface of `face`.
fn landed(body: &Body, face: FaceId, p: Point3<f64>) -> Option<Point3<f64>> {
    let surface = &body.face(face).ok()?.surface;
    let (u, v) = ocad_topoalgo::surface_to_uv(surface, p).ok()?;
    surface.point(u, v).ok()
}

/// The shells of one solid as the solids they make once the copies part them.
fn rejoined(
    body: &Body,
    shells: Vec<Vec<FaceUse>>,
    copies: &Copies,
    t: &Tolerances,
) -> Option<Vec<Vec<Vec<FaceUse>>>> {
    let faces: Vec<FaceUse> = shells.iter().flatten().copied().collect();
    let mut root: Vec<usize> = (0..faces.len()).collect();
    fn find(root: &mut [usize], mut k: usize) -> usize {
        while root[k] != k {
            root[k] = root[root[k]];
            k = root[k];
        }
        k
    }
    let mut first = BTreeMap::new();
    for (k, use_) in faces.iter().enumerate() {
        for edge_use in body
            .topo()
            .face_loops(use_.face)?
            .iter()
            .flat_map(|l| &l.uses)
        {
            let pass = (edge_use.edge, use_.face, edge_use.sense.is_forward());
            let copy = copies.get(&pass).copied().unwrap_or(0);
            let other = *first.entry((edge_use.edge, copy)).or_insert(k);
            let (a, b) = (find(&mut root, k), find(&mut root, other));
            root[a.max(b)] = a.min(b);
        }
    }
    let mut parts: BTreeMap<usize, Vec<FaceUse>> = BTreeMap::new();
    for (k, &use_) in faces.iter().enumerate() {
        parts.entry(find(&mut root, k)).or_default().push(use_);
    }
    if parts.len() == shells.len() {
        return Some(vec![shells]);
    }
    let (mut outer, mut voids) = (Vec::new(), Vec::new());
    for part in parts.into_values() {
        let mut lone = BodyBuilder::new();
        copy_shells(&mut lone, body, std::slice::from_ref(&part), copies, t).ok()?;
        let lone = lone.build();
        if solid_volume(&lone, SolidId(0), t).ok()? > 0.0 {
            outer.push((lone, vec![part]));
        } else {
            voids.push(part);
        }
    }
    for void in voids {
        let edge = body
            .topo()
            .face_loops(void[0].face)?
            .first()?
            .uses
            .first()?;
        let edge = body.edge(edge.edge).ok()?;
        let point = edge
            .curve
            .point(edge.range.0 + 0.37 * (edge.range.1 - edge.range.0));
        let point = point.ok()?;
        let alone = outer.len() == 1;
        let (_, held) = outer.iter_mut().find(|(lone, _)| {
            alone
                || classify_point(lone, SolidId(0), point, t)
                    .is_ok_and(|class| class != PointClass::Outside)
        })?;
        held.push(void);
    }
    Some(outer.into_iter().map(|(_, shells)| shells).collect())
}
