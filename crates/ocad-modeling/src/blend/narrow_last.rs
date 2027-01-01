//! A round whose chain runs on over an earlier, narrower round, where its own
//! ball does not fit: the narrower one is taken off, the faces beside it run
//! on to the edge it was made of, and it is made again after the wider one.

use super::faces::{found_at, middle_of};
use super::*;

pub(super) fn narrow_last(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Option<Body> {
    let pipeline::Narrower {
        faces,
        radius: narrow,
        wide,
        convex,
    } = pipeline::narrower(body, edges, radius, t)?;
    // Round a plane face the crease is laid without taking anything off.
    if matches!(pipeline::try_chains(body, edges, radius, t), Ok(Some(_))) {
        return None;
    }
    let bare = crate::delete::delete_faces(body, &Vec::from_iter(faces), t).ok()?;
    let options = ocad_healing::HealingOptions::new(*t);
    let bare = ocad_healing::unify_same_domain(&bare, &options).ok()?.body;
    let wide = wide.iter().map(|&place| found_at(&bare, place, t));
    let wide = Vec::from_iter(wide.collect::<Option<BTreeSet<_>>>()?);
    let crests = (0..bare.topo().len_edges() as u32)
        .map(EdgeId)
        .filter(|&edge| is_new(&bare, edge, body, t))
        .map(|edge| middle_of(&bare, edge).ok())
        .collect::<Option<Vec<_>>>()?;
    if crests.is_empty() {
        return None;
    }
    // The narrower round is read from exact strips.
    let spec = BlendSpec::Fillet { radius };
    let made = match pipeline::try_open(&bare, &wide, spec, None, t) {
        Ok(Some(made)) => made,
        _ => {
            let made = fillet_on_faces(&bare, &wide, radius, t).ok()?;
            ocad_healing::unify_same_domain(&made, &options).ok()?.body
        }
    };
    let crests = crests.iter().map(|&place| found_at(&made, place, t));
    let crests = crests.collect::<Option<Vec<_>>>()?;
    let made = fillet_on_faces(&made, &crests, narrow, t).ok()?;
    let volume = |body: &Body| crate::delete::volume_of(body, t).ok();
    let smaller = volume(&made)? < volume(body)?;
    (smaller == convex && !leaves_its_faces(&made)).then_some(made)
}

/// Whether no part of an edge lies along one of `old`.
fn is_new(body: &Body, edge: EdgeId, old: &Body, t: &Tolerances) -> bool {
    const PARTS: u32 = 8;
    let Ok(geometry) = body.edge(edge) else {
        return false;
    };
    let (from, to) = geometry.range;
    !geometry.degenerated
        && (1..PARTS).all(|k| {
            let part = f64::from(k) / f64::from(PARTS);
            let point = geometry.curve.point(from + (to - from) * part);
            point.is_ok_and(|point| found_at(old, point, t).is_none())
        })
}
