//! The blend pipeline: one construction for fillets and chamfers between
//! faces of any kind, run in fixed stages on the solid as given and the
//! whole request at once.
//!
//! 1. [`classify`]: what the named edges are — their faces, convexity and
//!    ends.
//! 2. [`sections`]: each edge's strip — the stations of the rolling ball, or
//!    of the chamfer's two setbacks, and the surface and rails through them.
//! 3. [`setbacks`]: each face shrinks to its rails; the rails must stay on
//!    it, clear of its other edges and of each other. A feature a rail runs
//!    through is ridden, or cut out of the strip ([`bites`]).
//! 4. [`vertices`]: every end closed — by the one face across it, or on the
//!    point where the edge's own faces come to touch. Strips that
//!    meet at a corner are not built: stage 1 declines them.
//! 5. [`assemble`]: the result built once, from the shrunk faces and the
//!    strips.
//! 6. The checks every blend passes, which know nothing of the construction.
//!
//! [`seams`] comes before them, and before the older constructions: it moves
//! a turned wall's seam out of the way of the wall's holes.
//!
//! [`chains`] runs the same stages for a chain that passes from wall to wall
//! round a plane face.
//!
//! A shape the stages do not cover is added to the stage that lacks it, not
//! as a construction of its own. `Ok(None)` says a stage lacks the shape, and
//! the request goes to the older per-shape constructions until it has it.

use super::*;
use ocad_kernel::fast_path::{self, PathId};

mod assemble;
mod balls;
mod bites;
mod chains;
mod classify;
pub(super) mod flips;
mod seams;
mod sections;
mod setbacks;
mod tori;
mod unfit;
mod vertices;

pub(super) use chains::{
    Narrower, narrower, try_bevelled, try_chains, try_covering, try_sized, try_slid, try_sunk,
};
pub(super) use seams::reseamed;
pub(super) use tori::seams_aside;

/// Blends `edges` through the stages, or `None` where one does not cover
/// the request yet.
pub(super) fn try_blend(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    plan: Option<&ChamferPlan>,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    if let Some(result) = over_kinks(body, edges, spec, plan, t) {
        return Ok(Some(result));
    }
    if let BlendSpec::Fillet { radius } = spec
        && let Some(result) = fast_path::attempt_result(PathId::SmoothChainRound, || {
            chains::try_chains(body, edges, radius, t)
        })?
    {
        return Ok(Some(result));
    }
    let Some(mut rims) = classify::rims(body, edges, t)? else {
        return Ok(None);
    };
    // Rims with ends come to [`try_open`] once the older constructions, which
    // know more kinds of ends, have declined them.
    if rims.iter().any(|rim| rim.ends.is_some()) {
        // They fit free-form edges, and corners between them, more coarsely.
        let free = |rim: &classify::Rim| rim.pieces.iter().any(classify::Piece::is_free);
        let corners = classify::meet(&mut rims)
            && rims.iter().any(classify::Rim::meets)
            && rims.iter().any(free)
            && stand_apart(&rims);
        if !corners && matches!(spec, BlendSpec::Fillet { .. }) && rims.iter().all(free) {
            return Ok(try_open(body, edges, spec, plan, t).ok().flatten());
        }
        let Some(sizes) = asked(&rims, spec, plan).filter(|_| corners) else {
            return Ok(None);
        };
        return Ok(build(body, rims, &sizes, t).ok().flatten());
    }
    // Stage 2 has no exact surfaces yet; the older constructions do, but round
    // a free-form wall they fit more coarsely.
    let turned = rims.iter().all(|rim| rim.is_turned(match_tol(t, 1.0)));
    let mut sides = rims.iter().flat_map(|rim| &rim.sides);
    if turned && !sides.any(|side| matches!(side.surface, Surface::Revolution(_))) {
        return Ok(None);
    }
    let Some(sizes) = asked(&rims, spec, plan) else {
        return Ok(None);
    };
    match build(body, rims, &sizes, t) {
        Err(_) if turned => Ok(None),
        result => result,
    }
}

/// Blends a chain of edges that turns slightly at some of its corners, so
/// slightly that ending both strips on the plane halving the turn is exact to
/// the tolerance. `None` where there is no such turn.
fn over_kinks(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    plan: Option<&ChamferPlan>,
    t: &Tolerances,
) -> Option<Body> {
    let reach = match spec {
        BlendSpec::Fillet { radius } => radius,
        BlendSpec::Chamfer(ChamferSpec::Symmetric(distance)) => distance,
        BlendSpec::Chamfer(_) => return None,
    };
    // The section swings off the plane by an eighth of its reach times the
    // turn's square.
    let slight = (4.0 * t.linear / reach).sqrt();
    let mut edges = edges.to_vec();
    let mut rims = loop {
        let rims = classify::rims_over(body, &edges, slight, t).ok()??;
        let walls = rims.iter().flat_map(classify::Rim::walls);
        let nexts: Vec<EdgeId> = walls.filter_map(|wall| wall.halves).collect();
        let named = |&&edge: &&EdgeId| !rims.iter().any(|rim| rim.has(edge));
        match nexts.iter().find(named) {
            Some(&next) => edges.push(next),
            None if nexts.is_empty() => return None,
            None => break rims,
        }
    };
    if !classify::meet(&mut rims) || !stand_apart(&rims) {
        return None;
    }
    let sizes = asked(&rims, spec, plan)?;
    build(body, rims, &sizes, t).ok().flatten()
}

/// What is asked for along each rim.
fn asked(
    rims: &[classify::Rim],
    spec: BlendSpec,
    plan: Option<&ChamferPlan>,
) -> Option<Vec<sections::Size>> {
    rims.iter()
        .map(|rim| sections::Size::of(rim, spec, plan))
        .collect()
}

/// Rounds `edges` by conic arcs that leave both faces `setback` from the edge
/// and stand `rho` of the way out to the corner of their tangents.
pub(super) fn conic(
    body: &Body,
    edges: &[EdgeId],
    setback: f64,
    rho: f64,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    if let Some((body, map)) = reseamed(body, edges, t)? {
        let edges: BTreeSet<_> = edges.iter().filter_map(|edge| map.get(edge)).collect();
        return conic(
            &body,
            &Vec::from_iter(edges.into_iter().copied()),
            setback,
            rho,
            t,
        );
    }
    let Some(rims) = classify::rims(body, edges, t)?.filter(|rims| stand_apart(rims)) else {
        return Ok(None);
    };
    let sizes = vec![sections::Size::Conic { setback, rho }; rims.len()];
    build(body, rims, &sizes, t)
}

/// Rounds `edges` by sections that start with the curvature of the faces
/// where a ball of `offset` touches them, and curve by a radius of `center` at
/// their middle, or near it where a face is curved.
pub(super) fn smooth(
    body: &Body,
    edges: &[EdgeId],
    offset: f64,
    center: f64,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let Some(rims) = classify::rims(body, edges, t)?.filter(|rims| stand_apart(rims)) else {
        return Ok(None);
    };
    let sizes = vec![sections::Size::Smooth { offset, center }; rims.len()];
    build(body, rims, &sizes, t)
}

/// Rounds the chain of `edge` by a ball that grows evenly along it, from
/// `radii[0]` at the end nearest `from`.
pub(super) fn tapered(
    body: &Body,
    edge: EdgeId,
    from: Point3<f64>,
    radii: [f64; 2],
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let Some(rims) = classify::rims(body, &[edge], t)?.filter(|rims| stand_apart(rims)) else {
        return Ok(None);
    };
    let [rim] = &rims[..] else {
        return Ok(None);
    };
    let size = if (radii[0] - radii[1]).abs() <= t.linear {
        sections::Size::Ball(radii[0])
    } else if let Some([head, tail]) = &rim.ends {
        let far = |vertex: VertexId| {
            let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
            Ok::<f64, BlendError>((point - from).norm())
        };
        let (head, tail) = (far(head.vertex)?, far(tail.vertex)?);
        if (head - tail).abs() <= t.linear {
            return Err(BlendError::InvalidInput(
                "the starting point is as near one end of the edge as the other".to_string(),
            ));
        }
        let [a, b] = radii;
        sections::Size::Tapered(if head < tail { [a, b] } else { [b, a] })
    } else {
        return Err(BlendError::InvalidInput(
            "a closed edge has no end for the radius to change from".to_string(),
        ));
    };
    let built = build(body, rims, &[size], t)?;
    if built.is_none() && unfit::no_ball_fits(body, &[edge], size, t) {
        return Err(too_wide());
    }
    Ok(built)
}

fn too_wide() -> BlendError {
    BlendError::InvalidInput("a ball of that radius does not fit between the faces".to_string())
}

/// The error for a round no stage and no older construction covers: that no
/// ball fits, where that is why.
pub(super) fn declined(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    error: BlendError,
    t: &Tolerances,
) -> BlendError {
    match spec {
        BlendSpec::Fillet { radius }
            if unfit::no_ball_fits(body, edges, sections::Size::Ball(radius), t) =>
        {
            too_wide()
        }
        _ => error,
    }
}

/// Blends `edges` through the stages where the older constructions cannot:
/// some end on a face, or a feature stands in their way. `None` where a stage
/// does not cover the request yet.
pub(super) fn try_open(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    plan: Option<&ChamferPlan>,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let Some(mut rims) = classify::rims(body, edges, t)? else {
        return Ok(None);
    };
    if !classify::meet(&mut rims) || !stand_apart(&rims) {
        return Ok(None);
    }
    let Some(sizes) = asked(&rims, spec, plan) else {
        return Ok(None);
    };
    build(body, rims, &sizes, t)
}

/// Whether every rim that ends does so on a face across it, clear of the
/// other rims but where they are known to meet.
fn stand_apart(rims: &[classify::Rim]) -> bool {
    let ends = || {
        let ends = rims.iter().flat_map(|rim| rim.ends.iter().flatten());
        ends.filter(|end| end.meets.is_none())
    };
    let corners: BTreeSet<VertexId> = ends().map(|end| end.vertex).collect();
    corners.len() == ends().count()
        && !ends()
            .filter_map(|end| end.wall.as_ref())
            .flat_map(|wall| wall.edges)
            .any(|edge| rims.iter().any(|rim| rim.has(edge)))
        && !rims.iter().any(classify::Rim::runs_on)
}

/// Whether an edge that ends on none of the rims runs between one of them and
/// its strip. Says no where the strips cannot be laid.
pub(super) fn crossed(body: &Body, edges: &[EdgeId], spec: BlendSpec, t: &Tolerances) -> bool {
    let Ok(Some(mut rims)) = classify::rims(body, edges, t) else {
        return false;
    };
    let Some(sizes) = asked(&rims, spec, None) else {
        return false;
    };
    rims.iter_mut().zip(sizes).any(|(rim, size)| {
        sections::run_past_ends(rim, size).is_some()
            && matches!(sections::strip(rim, size, t), Ok(Some(strip))
                if setbacks::crosses(body, rim, &strip, &[]).unwrap_or(false))
    })
}

/// The faces that lie wholly between one of the rims and its strip. None where
/// the strips cannot be laid.
pub(super) fn swallowed(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Vec<FaceId> {
    let Ok(Some(mut rims)) = classify::rims(body, edges, t) else {
        return Vec::new();
    };
    let Some(sizes) = asked(&rims, spec, None) else {
        return Vec::new();
    };
    let strips: Vec<_> = rims
        .iter_mut()
        .zip(sizes)
        .filter_map(|(rim, size)| {
            sections::run_past_ends(rim, size)?;
            sections::strip(rim, size, t).ok()?
        })
        .collect();
    (0..body.topo().len_faces() as u32)
        .map(FaceId)
        .filter(|&face| {
            let within = |strip| setbacks::swallows_face(body, strip, face, t);
            strips.iter().any(|strip| within(strip).unwrap_or(false))
        })
        .collect()
}

/// Stages 2 to 6.
fn build(
    body: &Body,
    mut rims: Vec<classify::Rim>,
    sizes: &[sections::Size],
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let mut strips = Vec::with_capacity(rims.len());
    let mut bites = Vec::with_capacity(rims.len());
    for (rim, &size) in rims.iter_mut().zip(sizes) {
        if sections::run_past_ends(rim, size).is_none() {
            return Ok(None);
        }
        let Some(strip) = sections::strip(rim, size, t)? else {
            return Ok(None);
        };
        bites.push(bites::bites(body, rim, &strip, size, t)?);
        strips.push(strip);
    }
    let Some(cuts) = vertices::cuts(&rims, &strips, t)? else {
        return Ok(None);
    };
    if !setbacks::clear(body, &rims, &strips, &cuts, &bites, t)? {
        return Ok(None);
    }
    let Some(result) = assemble::assemble(body, (&rims, sizes), &strips, &cuts, &bites, t)? else {
        return Ok(None);
    };
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests;
