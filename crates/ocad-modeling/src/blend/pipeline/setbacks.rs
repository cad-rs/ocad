//! Stage 3: the faces shrunk to their rails.

use super::classify::Rim;
use super::sections::Strip;
use super::*;

/// Whether every rail lies on its face, with nothing else of the face
/// between the rail and its edge. A rail wholly off its face is an error: no
/// blend of that size fits.
pub(super) fn clear(
    body: &Body,
    rims: &[Rim],
    strips: &[Strip],
    t: &Tolerances,
) -> Result<bool, BlendError> {
    for (index, (rim, strip)) in rims.iter().zip(strips).enumerate() {
        for side in 0..2 {
            let face = rim.sides[side].face;
            let mut off = 0usize;
            for station in &strip.stations {
                let (u, v) = rim.sides[side].home(station.uv[side]);
                if !matches!(
                    ocad_topoalgo::point_in_domain(body, face, u, v, t),
                    Ok(where_) if where_ != ocad_topoalgo::DomainSide::Outside
                ) {
                    off += 1;
                }
            }
            if off == strip.stations.len() {
                return Err(BlendError::InvalidInput(
                    "the blend size does not fit the adjacent face".to_string(),
                ));
            }
            if off > 0 {
                return Ok(false);
            }
            let mut others = other_edge_points(body, face, rim)?;
            for (other, other_strip) in rims.iter().zip(strips).skip(index + 1) {
                for s in (0..2).filter(|&s| other.sides[s].face == face) {
                    others.extend(other_strip.stations.iter().map(|q| q.contacts[s]));
                }
            }
            if others.iter().any(|&q| strip.covers(side, q)) {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Points along the face's edges, but for the rim itself and its seams.
fn other_edge_points(body: &Body, face: FaceId, rim: &Rim) -> Result<Vec<Point3<f64>>, BlendError> {
    const SAMPLES: usize = 24;
    let mut points = Vec::new();
    for loop_ in body.topo().face_loops(face).ok_or(BlendError::Missing)? {
        for use_ in &loop_.uses {
            if rim.has(use_.edge) || rim.spokes.iter().any(|spoke| spoke.edge == use_.edge) {
                continue;
            }
            let geometry = body.edge(use_.edge).map_err(|_| BlendError::Missing)?;
            if geometry.degenerated {
                continue;
            }
            for k in 0..=SAMPLES {
                let (a, b) = geometry.range;
                let s = if k == SAMPLES {
                    b
                } else {
                    a + (b - a) * k as f64 / SAMPLES as f64
                };
                points.push(geometry.curve.point(s).map_err(|_| BlendError::Missing)?);
            }
        }
    }
    Ok(points)
}
