//! Stage 3: the faces shrunk to their rails.

use super::bites::Bite;
use super::classify::Rim;
use super::sections::Strip;
use super::vertices::Cut;
use super::*;

/// Whether every rail lies on its face, with nothing else of the face
/// between the rail and its edge but what the strip is cut out round. A rail wholly off its face is an error: no
/// blend of that size fits.
pub(super) fn clear(
    body: &Body,
    rims: &[Rim],
    strips: &[Strip],
    cuts: &[Vec<Cut>],
    bites: &[Vec<Bite>],
    t: &Tolerances,
) -> Result<bool, BlendError> {
    for (index, (rim, strip)) in rims.iter().zip(strips).enumerate() {
        // A hole through the end faces may lie in the wedge and touch neither
        // of the rim's own faces.
        if rim.ends.is_some() && crosses(body, rim, strip, &bites[index])? {
            return Ok(false);
        }
        for side in 0..2 {
            let face = rim.sides[side].face;
            let mut off = 0usize;
            // Past an end the strip is cut away.
            let kept: Vec<_> = strip
                .stations
                .iter()
                .filter(|station| match &cuts[index][..] {
                    [a, b] => station.x > a.rails[side] && station.x < b.rails[side],
                    _ => true,
                })
                .filter(|station| {
                    !bites[index].iter().any(|bite| {
                        (bite.side == side || bite.ride().is_some())
                            && station.x >= bite.places[0]
                            && station.x <= bite.places[1]
                    })
                })
                .collect();
            for station in &kept {
                let (u, v) = rim.sides[side].home(station.uv[side]);
                if !matches!(
                    ocad_topoalgo::point_in_domain(body, face, u, v, t),
                    Ok(where_) if where_ != ocad_topoalgo::DomainSide::Outside
                ) {
                    off += 1;
                }
            }
            if off > 0 && off == kept.len() {
                return Err(BlendError::InvalidInput(
                    "the blend size does not fit the adjacent face".to_string(),
                ));
            }
            if off > 0 {
                return Ok(false);
            }
            for (strip, _) in bites[index]
                .iter()
                .filter_map(|bite| (bite.side != side).then(|| bite.ride()).flatten())
            {
                for station in &strip.stations {
                    let (u, v) = rim.sides[side].home(station.uv[side]);
                    if !matches!(
                        ocad_topoalgo::point_in_domain(body, face, u, v, t),
                        Ok(where_) if where_ != ocad_topoalgo::DomainSide::Outside
                    ) {
                        return Ok(false);
                    }
                }
            }
            let others = other_edge_points(body, face, rim, &bites[index])?;
            let mut contacts = Vec::new();
            for ((other, strip), cuts) in rims.iter().zip(strips).zip(cuts).skip(index + 1) {
                for s in (0..2).filter(|&s| other.sides[s].face == face) {
                    let kept = strip.stations.iter().filter(|q| match &cuts[..] {
                        [a, b] => q.x > a.rails[s] && q.x < b.rails[s],
                        _ => true,
                    });
                    contacts.extend(kept.map(|q| q.contacts[s]));
                }
            }
            // Rails that touch leave nothing of the face between them.
            let met = |&q: &Point3<f64>| strip.reaches(side, q, 10.0 * t.linear);
            if others.iter().any(|&q| strip.covers(side, q)) || contacts.iter().any(met) {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Whether an edge clear of the rim runs between it and its strip, or over
/// one of its faces in the strip's way.
pub(super) fn crosses(
    body: &Body,
    rim: &Rim,
    strip: &Strip,
    bites: &[Bite],
) -> Result<bool, BlendError> {
    let swallows =
        |&q: &Point3<f64>| strip.swallows(q) && !(rim.ends.is_some() && strip.ends_before(q));
    for edge in (0..body.topo().len_edges() as u32).map(EdgeId) {
        let known = rim.touches(edge) || bites.iter().any(|bite| bite.touches(edge));
        if !known && edge_points(body, edge)?.iter().any(swallows) {
            return Ok(true);
        }
    }
    // On a straight wall those points are on the wedge's own side.
    for side in 0..2 {
        let others = other_edge_points(body, rim.sides[side].face, rim, bites)?;
        if others.iter().any(|&q| strip.covers(side, q)) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Whether the face lies between the strip and its rim, edges and all.
pub(super) fn swallows_face(
    body: &Body,
    strip: &Strip,
    face: FaceId,
    t: &Tolerances,
) -> Option<bool> {
    const PLACES: usize = 9;
    let surface = &body.face(face).ok()?.surface;
    let (mut low, mut high) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for use_ in body.topo().face_loops(face)?.iter().flat_map(|l| &l.uses) {
        for point in edge_points(body, use_.edge).ok()? {
            if !strip.swallows(point) {
                return Some(false);
            }
            let (u, v) = ocad_topoalgo::surface_to_uv(surface, point).ok()?;
            for (k, x) in [u, v].into_iter().enumerate() {
                low[k] = low[k].min(x);
                high[k] = high[k].max(x);
            }
        }
    }
    let place = |k: usize, n: usize| low[k] + (high[k] - low[k]) * n as f64 / PLACES as f64;
    for (n, m) in (1..PLACES).flat_map(|n| (1..PLACES).map(move |m| (n, m))) {
        let (u, v) = (place(0, n), place(1, m));
        let inside = ocad_topoalgo::point_in_domain(body, face, u, v, t).ok()?;
        if inside != ocad_topoalgo::DomainSide::Outside
            && !strip.swallows(surface.point(u, v).ok()?)
        {
            return Some(false);
        }
    }
    Some(low[0].is_finite())
}

/// Points along the face's edges, but for the rim itself, its seams and the
/// edges its ends or bites cut short.
fn other_edge_points(
    body: &Body,
    face: FaceId,
    rim: &Rim,
    bites: &[Bite],
) -> Result<Vec<Point3<f64>>, BlendError> {
    let mut points = Vec::new();
    for loop_ in body.topo().face_loops(face).ok_or(BlendError::Missing)? {
        for use_ in &loop_.uses {
            if !rim.touches(use_.edge) && !bites.iter().any(|bite| bite.touches(use_.edge)) {
                points.extend(edge_points(body, use_.edge)?);
            }
        }
    }
    Ok(points)
}

pub(super) fn edge_points(body: &Body, edge: EdgeId) -> Result<Vec<Point3<f64>>, BlendError> {
    const SAMPLES: usize = 24;
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated {
        return Ok(Vec::new());
    }
    let (a, b) = geometry.range;
    (0..=SAMPLES)
        .map(|k| {
            let s = if k == SAMPLES {
                b
            } else {
                a + (b - a) * k as f64 / SAMPLES as f64
            };
            geometry.curve.point(s).map_err(|_| BlendError::Missing)
        })
        .collect()
}
