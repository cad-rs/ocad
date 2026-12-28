//! The blend pipeline: one construction for fillets and chamfers between
//! faces of any kind, run in fixed stages on the solid as given and the
//! whole request at once.
//!
//! 1. [`classify`]: what the named edges are — their faces, convexity and
//!    ends.
//! 2. [`sections`]: each edge's strip — the stations of the rolling ball, or
//!    of the chamfer's two setbacks, and the surface and rails through them.
//! 3. [`setbacks`]: each face shrinks to its rails; the rails must stay on
//!    it, clear of its other edges and of each other.
//! 4. Vertices: every end closed where strips meet. Not built: a request
//!    with a strip that ends is declined by stage 1.
//! 5. [`assemble`]: the result built once, from the shrunk faces and the
//!    strips.
//! 6. The checks every blend passes, which know nothing of the construction.
//!
//! A shape the stages do not cover is added to the stage that lacks it, not
//! as a construction of its own. `Ok(None)` says a stage lacks the shape, and
//! the request goes to the older per-shape constructions until it has it.

use super::*;

mod assemble;
mod classify;
mod sections;
mod setbacks;

/// Blends `edges` through the stages, or `None` where one does not cover
/// the request yet.
pub(super) fn try_blend(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    plan: Option<&ChamferPlan>,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let Some(rims) = classify::closed_rims(body, edges, t)? else {
        return Ok(None);
    };
    // Stage 2 has no exact surfaces yet; the older constructions do.
    if rims.iter().all(|rim| rim.is_turned(match_tol(t, 1.0))) {
        return Ok(None);
    }
    build(body, &rims, spec, plan, t)
}

/// Stages 2 to 6.
fn build(
    body: &Body,
    rims: &[classify::Rim],
    spec: BlendSpec,
    plan: Option<&ChamferPlan>,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let mut strips = Vec::with_capacity(rims.len());
    for rim in rims {
        let Some(size) = sections::Size::of(rim, spec, plan) else {
            return Ok(None);
        };
        let Some(strip) = sections::strip(rim, size, t)? else {
            return Ok(None);
        };
        strips.push(strip);
    }
    if !setbacks::clear(body, rims, &strips, t)? {
        return Ok(None);
    }
    let Some(result) = assemble::assemble(body, rims, &strips, t)? else {
        return Ok(None);
    };
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests;
