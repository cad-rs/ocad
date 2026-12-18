//! Shared-boundary uncross refinement before face meshing.
//!
//! Two boundary chords of one face can cross in the surface's parameter
//! plane although their curves do not in space: branches that leave one
//! point at a small angle, or run beside each other closer than their
//! chords' sag. Left alone they tear the face's triangulation. The
//! tessellators this crate follows detect such crossings per face and
//! subdivide the crossing chords of the shared edge samples under bounded
//! guards, before any face meshes; every face then meshes exactly once on
//! the same frozen samples and neighboring faces stay watertight by
//! construction. A chord whose curve keeps within the edge tolerance of it
//! is not halved: a smooth curve's sag bound quarters under halving, so a
//! chord is halved only as often as that takes to come within tolerance, and
//! a straight edge's image is never halved at all. Crossings that survive
//! the rounds are left for the face's own crossing handling.

use std::collections::BTreeSet;

use ocad_brep::Body;
use ocad_topo::{EdgeId, FaceId};

use crate::cancel::CancelToken;
use crate::face::{uv_close, walk_face_loops};
use crate::predicates::Vec2;
use crate::predicates::segments_cross;
use crate::sag::sag_bound;
use crate::{Sampling, TessError};

/// Subdivision stops once a chord's curve keeps within this much of it,
/// taking the edge's own tolerance as the floor.
const RESOLVED_FLOOR: f64 = 1e-7;

/// Work limit for the detection rounds; leftovers fall back to the face's
/// own crossing handling.
const MAX_ROUNDS: usize = 32;

/// The edge and the chord's sample index in the shared table, marked by the
/// crossing detection for subdivision.
type MarkedChord = (usize, usize);

/// Subdivides the shared edge samples until no face's boundary chords cross
/// in its parameter plane, or the guards stop the rounds. Insertions are
/// deterministic: faces are visited in topology order and the marks are a
/// sorted set.
pub(crate) fn refine_shared_samples(
    body: &Body,
    sampling: &mut Sampling,
    cancel: &CancelToken,
) -> Result<(), TessError> {
    for _ in 0..MAX_ROUNDS {
        cancel.check()?;
        let mut marked: BTreeSet<MarkedChord> = BTreeSet::new();
        for fi in 0..body.topo().len_faces() {
            cancel.check()?;
            detect_face_crossings(body, FaceId(fi as u32), sampling, &mut marked, cancel)?;
        }
        if marked.is_empty() {
            return Ok(());
        }
        let mut insertions: Vec<(usize, f64)> = Vec::new();
        for &(edge, k) in &marked {
            cancel.check()?;
            let Some(ts) = sampling.parameters.get(edge) else {
                continue;
            };
            let (Some(&t0), Some(&t1)) = (ts.get(k), ts.get(k + 1)) else {
                continue;
            };
            let Ok(geometry) = body.edge(EdgeId(edge as u32)) else {
                continue;
            };
            let within = geometry.tolerance.max(RESOLVED_FLOOR);
            let Ok(pa) = geometry.curve.point(t0) else {
                continue;
            };
            let Ok(pb) = geometry.curve.point(t1) else {
                continue;
            };
            if (pa - pb).norm() <= within {
                continue;
            }
            if sag_bound(&geometry.curve, t0, t1) <= within {
                continue;
            }
            insertions.push((edge, 0.5 * (t0 + t1)));
        }
        if insertions.is_empty() {
            return Ok(());
        }
        sampling.insert_refinements(body, &insertions, cancel)?;
    }
    Ok(())
}

/// Marks every chord of the face's boundary that properly crosses another of
/// its chords in the parameter plane, as the edge and the chord's sample
/// index in the shared table. A face whose walk fails is skipped: it fails
/// the same way at meshing time.
fn detect_face_crossings(
    body: &Body,
    face: FaceId,
    sampling: &mut Sampling,
    marked: &mut BTreeSet<MarkedChord>,
    cancel: &CancelToken,
) -> Result<(), TessError> {
    cancel.check()?;
    let walked = match walk_face_loops(
        body,
        face,
        &sampling.samples,
        &sampling.pool.points,
        &mut sampling.uv_cache,
        cancel,
    ) {
        Ok((loops, _)) => loops,
        Err(TessError::Canceled) => return Err(TessError::Canceled),
        Err(_) => return Ok(()),
    };
    // One entry per single-edge chord, with its loop, position and length for
    // the adjacency skip. Chords that span two edge uses are not listed:
    // they cannot be subdivided on one edge, and a seam jump between uses is
    // an unwrap artifact rather than a boundary defect.
    let mut chords: Vec<(Vec2, Vec2, MarkedChord, usize, usize, usize)> = Vec::new();
    for (loop_index, nodes) in walked.iter().enumerate() {
        // A loop whose last sample repeats the first is the closed polygon
        // the face meshes; an open loop (a periodic face's winding strip)
        // has no chord from its last sample back to its first.
        let closes = nodes.len() >= 2 && uv_close(nodes[0].uv, nodes[nodes.len() - 1].uv);
        let end = if closes { nodes.len() - 1 } else { nodes.len() };
        if end < 2 {
            continue;
        }
        for i in 0..end {
            let node = &nodes[i];
            let next = if i + 1 < end {
                &nodes[i + 1]
            } else if closes {
                &nodes[0]
            } else {
                continue;
            };
            let (Some((edge_a, t_a)), Some((edge_b, t_b))) = (node.source, next.source) else {
                continue;
            };
            if edge_a != edge_b {
                continue;
            }
            let Some(table) = sampling.parameters.get(edge_a as usize) else {
                continue;
            };
            let (Ok(k_a), Ok(k_b)) = (
                table.binary_search_by(|&x| x.total_cmp(&t_a)),
                table.binary_search_by(|&x| x.total_cmp(&t_b)),
            ) else {
                continue;
            };
            chords.push((
                node.uv,
                next.uv,
                (edge_a as usize, k_a.min(k_b)),
                loop_index,
                i,
                end,
            ));
        }
    }
    // Pruned pairwise scan, ordered by the smaller chord x.
    let mut order: Vec<usize> = (0..chords.len()).collect();
    order.sort_by(|&i, &j| {
        let lo = |c: &(Vec2, Vec2, MarkedChord, usize, usize, usize)| c.0.x.min(c.1.x);
        lo(&chords[i]).total_cmp(&lo(&chords[j]))
    });
    for (oi, &i) in order.iter().enumerate() {
        if oi.is_multiple_of(64) && cancel.check().is_err() {
            return Err(TessError::Canceled);
        }
        let (a, b, mark_i, loop_i, pos_i, len_i) = chords[i];
        let hi = a.x.max(b.x);
        for &j in &order[oi + 1..] {
            let (c, d, mark_j, loop_j, pos_j, len_j) = chords[j];
            if c.x.min(d.x) > hi {
                break;
            }
            if loop_i == loop_j && pos_i != pos_j {
                let adjacent = (pos_i + 1) % len_i == pos_j || (pos_j + 1) % len_j == pos_i;
                if adjacent {
                    continue;
                }
            }
            if (a == c && b == d) || (a == d && b == c) {
                continue;
            }
            if segments_cross(a, b, c, d) {
                marked.insert(mark_i);
                marked.insert(mark_j);
            }
        }
    }
    Ok(())
}
