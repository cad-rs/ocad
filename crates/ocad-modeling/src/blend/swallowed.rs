//! Voids and holes a blend takes away whole, or that stand clear of it.

use super::*;
use crate::solids::{copy_shells, shells_of};

/// Blends the solid without the voids and holes that keep the constructions
/// from it. A void is cut out of the result again; a hole that lies wholly in
/// what the blend takes off is gone with it. `None` where there is neither.
pub(super) fn without_features(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    plan: Option<&ChamferPlan>,
    t: &Tolerances,
) -> Option<Body> {
    if body.topo().len_solids() != 1 {
        return None;
    }
    let blended = |plain: &Body| {
        let (edges, plan) = found_on(plain, body, edges, plan, t)?;
        blend_dispatch_with_plan(plain, &edges, spec, plan.as_ref(), t).ok()
    };
    let shells = shells_of(body, SolidId(0));
    let [outer, voids @ ..] = &shells[..] else {
        return None;
    };
    if voids.is_empty() {
        let gone = pipeline::swallowed(body, edges, spec, t);
        if gone.is_empty() {
            return None;
        }
        return blended(&crate::delete::delete_faces(body, &gone, t).ok()?);
    }
    let filled = |shell: ShellId, flip: bool| {
        let mut uses = body.topo().shell_faces(shell)?.to_vec();
        for use_ in uses.iter_mut().filter(|_| flip) {
            use_.sense = use_.sense.flipped();
        }
        let mut out = BodyBuilder::new();
        copy_shells(&mut out, body, &[uses], &BTreeMap::new(), t).ok()?;
        Some(out.build())
    };
    let whole = blended(&filled(*outer, false)?)?;
    voids.iter().try_fold(whole, |left, &void| {
        let hollow = filled(void, true)?;
        crate::boolean_with_builder(crate::BoolOp::Cut, &left, &hollow, t).ok()
    })
}

/// The same edges on another body, and the plan for them.
fn found_on(
    other: &Body,
    body: &Body,
    edges: &[EdgeId],
    plan: Option<&ChamferPlan>,
    t: &Tolerances,
) -> Option<(Vec<EdgeId>, Option<ChamferPlan>)> {
    let to = |edge: EdgeId| {
        let geometry = body.edge(edge).ok()?;
        let middle = 0.5 * (geometry.range.0 + geometry.range.1);
        let point = geometry.curve.point(middle).ok()?;
        ocad_topoalgo::edge_at(other, point, 10.0 * t.linear).ok()?
    };
    let found = edges.iter().map(|&edge| to(edge)).collect::<Option<_>>()?;
    let Some(plan) = plan else {
        return Some((found, None));
    };
    let entries = plan.entries.iter();
    let entries = entries.map(|(&edge, &entry)| Some((to(edge)?, entry)));
    let entries = entries.collect::<Option<_>>()?;
    Some((found, Some(ChamferPlan { entries })))
}
