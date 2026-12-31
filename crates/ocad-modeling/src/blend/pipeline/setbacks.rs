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
