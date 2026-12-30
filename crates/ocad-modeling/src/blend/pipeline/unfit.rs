//! Whether a request nothing builds is one nothing could: the ball asked for
//! does not fit where it is to roll.

use super::classify::Rim;
use super::sections::Size;
use super::*;

/// Whether no ball of `size` can follow one of `edges` between its two faces.
/// Says no where it cannot tell.
pub(in crate::blend) fn no_ball_fits(
    body: &Body,
    edges: &[EdgeId],
    size: Size,
    t: &Tolerances,
) -> bool {
    // A chain that runs on may be let off by the edges it runs on to.
    let Ok(Some(rims)) = classify::rims(body, edges, t) else {
        return false;
    };
    rims.iter()
        .any(|rim| off_its_faces(body, rim, size, t) || sections::never_ends(rim, size))
}

/// Whether the ball touches nothing, or misses one of the faces, at every
/// place along the rim; for a growing ball, at its wider end.
fn off_its_faces(body: &Body, rim: &Rim, size: Size, t: &Tolerances) -> bool {
    let places = match size {
        Size::Tapered([from, to]) if from < to => [0.96, 0.98, 1.0],
        Size::Tapered(_) => [0.0, 0.02, 0.04],
        _ => [0.02, 0.5, 0.98],
    };
    let off = places.map(|x| {
        let Some(ball) = sections::widened(rim, size, x) else {
            return [false; 2];
        };
        let Some(uv) = ball else {
            return [true; 2];
        };
        [0, 1].map(|side| {
            let (u, v) = rim.sides[side].home(uv[side]);
            matches!(
                ocad_topoalgo::point_in_domain(body, rim.sides[side].face, u, v, t),
                Ok(ocad_topoalgo::DomainSide::Outside)
            )
        })
    });
    (0..2).any(|side| off.iter().all(|off| off[side]))
}
