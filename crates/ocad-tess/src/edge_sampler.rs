//! Face-aware edge sampling and independent edge work items.
//!
//! An edge's own curve sampling bounds its chord sag and tangent turn, but a
//! face boundary also has to follow the face surface between two samples: on
//! a twisted ruled or spline face a straight edge can meet the surface
//! everywhere while the surface normal still turns between its ends. The
//! edge is therefore refined against every incident face's parameter-plane
//! image until the midpoint surface point and normal turn stay within the
//! tessellation limits. Other tessellators do the same before meshing faces
//! so both neighbouring faces share one refined polyline.

use std::collections::BTreeSet;

use nalgebra::Vector3;
use ocad_brep::{Body, Curve3, Pcurve};
use ocad_topo::{EdgeId, FaceId};

use crate::TessError;
use crate::cancel::CancelToken;
use crate::mapping::{SurfaceEval, pcurve_uv, unwrap_periodic};
use crate::predicates::angle_between;
use crate::sampling::edge_face_uses;
use crate::{TessellationParams, validate};

const MAX_ROUNDS: usize = 24;
const MAX_SAMPLES: usize = 1 << 13;
/// Smallest sample gap: a floor on the edge's own tolerance, the same
/// exact-geometry confusion radius the uncross guard uses.
const SAMPLE_GAP_FLOOR: f64 = 1e-7;

struct EdgeSide<'a> {
    eval: SurfaceEval<'a>,
    pcurve: Option<&'a Pcurve>,
}

impl<'a> EdgeSide<'a> {
    /// The parameter-plane image of the curve at `t`. Projection is seeded by
    /// `hint` (the previous sample's image) so the walk follows one branch
    /// and Newton converges locally instead of searching the whole patch, and
    /// the result is unwrapped to the image nearest the hint across a
    /// periodic seam.
    fn uv_at(&self, curve: &Curve3, t: f64, hint: Option<(f64, f64)>) -> Option<(f64, f64)> {
        if let Some(pcurve) = self.pcurve {
            let (u, v) = pcurve_uv(pcurve, t);
            (u.is_finite() && v.is_finite()).then_some((u, v))
        } else {
            let point = curve.point(t).ok()?;
            let (mut u, mut v) = self.eval.project(point, hint).ok()?;
            if let Some((hu, hv)) = hint {
                let periods = self.eval.periods();
                u = unwrap_periodic(u, hu, periods.0);
                v = unwrap_periodic(v, hv, periods.1);
            }
            Some((u, v))
        }
    }

    fn normal_near(&self, uv: (f64, f64), toward: (f64, f64)) -> Option<Vector3<f64>> {
        if let Ok(normal) = self.eval.normal(uv.0, uv.1) {
            return Some(normal);
        }
        let near = (
            uv.0 + (toward.0 - uv.0) * 1e-6,
            uv.1 + (toward.1 - uv.1) * 1e-6,
        );
        self.eval.normal(near.0, near.1).ok()
    }
}

/// Samples edges for tessellation, refining each edge against the faces it
/// bounds (T-07 edge work item).
///
/// Build one sampler per body/parameters pair and call
/// [`EdgeSampler::sample`] for different edges on any executor; the sampler
/// is read-only and needs no mutable shared state. Each returned parameter
/// table is indexed by curve parameter and feeds
/// [`PreparedTessellation::prepare_with_edge_parameters`](crate::PreparedTessellation::prepare_with_edge_parameters).
pub struct EdgeSampler<'a> {
    body: &'a Body,
    params: TessellationParams,
    sides: Vec<Vec<EdgeSide<'a>>>,
    lunes: BTreeSet<EdgeId>,
}

impl<'a> EdgeSampler<'a> {
    /// Builds the face-side table and validates the parameters.
    pub fn new(body: &'a Body, params: &TessellationParams) -> Result<Self, TessError> {
        validate(params)?;
        let edge_count = body.topo().len_edges();
        let uses = edge_face_uses(body);
        let mut sides: Vec<Vec<EdgeSide<'a>>> = (0..edge_count).map(|_| Vec::new()).collect();
        for (edge_index, edge_uses) in uses.iter().enumerate() {
            let edge = EdgeId(edge_index as u32);
            let Some(list) = sides.get_mut(edge_index) else {
                continue;
            };
            for &(face, sense) in edge_uses {
                let geometry = body.face(face).map_err(|_| TessError::Missing)?;
                let pcurve = body.face_pcurve_for_use(face, edge, sense);
                list.push(EdgeSide {
                    eval: SurfaceEval::new(&geometry.surface),
                    pcurve,
                });
            }
        }
        Ok(Self {
            body,
            params: *params,
            sides,
            lunes: lune_edges(body),
        })
    }

    /// Number of edges in the body; valid indices are `0..edge_count()`.
    pub fn edge_count(&self) -> usize {
        self.sides.len()
    }

    /// Samples one edge: the curve's own deflection samples, then face-aware
    /// refinements until every incident face's boundary chord meets the
    /// surface within the limits.
    pub fn sample(&self, edge: EdgeId, cancel: &CancelToken) -> Result<Vec<f64>, TessError> {
        cancel.check()?;
        let geometry = self.body.edge(edge).map_err(|_| TessError::Missing)?;
        if geometry.degenerated {
            return Ok(Vec::new());
        }
        let base =
            crate::edge::sample_parameters(&geometry.curve, geometry.range, &self.params, cancel)?;
        let sides = self
            .sides
            .get(edge.0 as usize)
            .map(|list| list.as_slice())
            .unwrap_or(&[]);
        let ts = fit_edge_to_faces(&geometry.curve, base, sides, &self.params, cancel)?;
        let gap = geometry
            .tolerance
            .max(SAMPLE_GAP_FLOOR)
            .max(0.01 * self.params.linear_deflection);
        let mut ts = drop_bunched_samples(&geometry.curve, ts, gap);
        if let (&[from, to], true) = (ts.as_slice(), self.lunes.contains(&edge))
            && !matches!(geometry.curve, Curve3::Line(_))
        {
            ts.insert(1, 0.5 * (from + to));
        }
        Ok(ts)
    }

    /// Samples every edge in edge order on the calling thread.
    pub fn sample_all(&self, cancel: &CancelToken) -> Result<Vec<Vec<f64>>, TessError> {
        let mut out = Vec::with_capacity(self.edge_count());
        for i in 0..self.edge_count() {
            cancel.check()?;
            out.push(self.sample(EdgeId(i as u32), cancel)?);
        }
        Ok(out)
    }
}

/// Edges of loops of two edges. Such a loop encloses nothing once both are
/// drawn as one chord, however flat they are.
fn lune_edges(body: &Body) -> BTreeSet<EdgeId> {
    let topo = body.topo();
    (0..topo.len_faces() as u32)
        .filter_map(|face| topo.face_loops(FaceId(face)))
        .flatten()
        .filter_map(|loop_| match loop_.uses.as_slice() {
            [a, b] if a.edge != b.edge => Some([a.edge, b.edge]),
            _ => None,
        })
        .flatten()
        .collect()
}

/// Drops interior samples bunched within `gap` of the last kept sample or
/// of the end point. Samples there only make zero-area slivers: a curve with
/// knots piled up at an end, an edge ending a hair off its vertex, or a
/// curl whose turning asks for hundreds of samples the chord does not see
/// and a single-precision mesh cannot tell apart.
fn drop_bunched_samples(curve: &Curve3, ts: Vec<f64>, gap: f64) -> Vec<f64> {
    if ts.len() < 3 {
        return ts;
    }
    let (Some(&first), Some(&last)) = (ts.first(), ts.last()) else {
        return ts;
    };
    let (Ok(mut last_point), Ok(end)) = (curve.point(first), curve.point(last)) else {
        return ts;
    };
    let mut kept = Vec::with_capacity(ts.len());
    kept.push(first);
    for &t in &ts[1..ts.len() - 1] {
        let Ok(p) = curve.point(t) else {
            kept.push(t);
            continue;
        };
        if (p - last_point).norm() > gap && (p - end).norm() > gap {
            kept.push(t);
            last_point = p;
        }
    }
    kept.push(last);
    kept
}

fn fit_edge_to_faces(
    curve: &Curve3,
    mut ts: Vec<f64>,
    sides: &[EdgeSide<'_>],
    params: &TessellationParams,
    cancel: &CancelToken,
) -> Result<Vec<f64>, TessError> {
    let curved: Vec<&EdgeSide<'_>> = sides.iter().filter(|side| !side.eval.is_plane()).collect();
    if curved.is_empty() || ts.len() < 2 {
        return Ok(ts);
    }
    // Parameter-plane images of the samples, aligned with `ts` per side.
    // Each projection is seeded by the previous sample's image, so the walk
    // follows one branch and Newton converges locally; the images are kept
    // across rounds and only the new midpoints are evaluated.
    let mut side_uvs: Vec<Vec<Option<(f64, f64)>>> = Vec::with_capacity(curved.len());
    for side in &curved {
        let mut uvs = Vec::with_capacity(ts.len());
        let mut hint: Option<(f64, f64)> = None;
        for &t in &ts {
            let uv = side.uv_at(curve, t, hint);
            if uv.is_some() {
                hint = uv;
            }
            uvs.push(uv);
        }
        side_uvs.push(uvs);
    }
    for _ in 0..MAX_ROUNDS {
        cancel.check()?;
        if ts.len() >= MAX_SAMPLES {
            break;
        }
        let mut split = vec![false; ts.len() - 1];
        for (si, side) in curved.iter().enumerate() {
            let uvs = &side_uvs[si];
            for k in 0..ts.len() - 1 {
                cancel.check()?;
                let (Some(uva), Some(uvb)) = (uvs[k], uvs[k + 1]) else {
                    continue;
                };
                let ta = ts[k];
                let tb = ts[k + 1];
                let tm = 0.5 * (ta + tb);
                let (Ok(pa), Ok(pb)) = (curve.point(ta), curve.point(tb)) else {
                    continue;
                };
                if (pb - pa).norm() <= params.linear_deflection {
                    continue;
                }
                let uvm = (0.5 * (uva.0 + uvb.0), 0.5 * (uva.1 + uvb.1));
                let mut needs_split = false;
                if let (Ok(pm), Ok(surface_mid)) = (curve.point(tm), side.eval.point(uvm.0, uvm.1))
                {
                    if (surface_mid - pm).norm() > params.linear_deflection {
                        needs_split = true;
                    }
                }
                if !needs_split
                    && let (Some(na), Some(nm), Some(nb)) = (
                        side.normal_near(uva, uvm),
                        side.eval.normal(uvm.0, uvm.1).ok(),
                        side.normal_near(uvb, uvm),
                    )
                {
                    let turn = angle_between(na, nm)
                        .max(angle_between(nm, nb))
                        .max(angle_between(na, nb));
                    if turn > params.angular_deflection {
                        needs_split = true;
                    }
                }
                if needs_split {
                    split[k] = true;
                }
            }
        }
        if !split.contains(&true) {
            break;
        }
        let mut next = Vec::with_capacity(ts.len() + split.iter().filter(|&&s| s).count());
        for k in 0..ts.len() - 1 {
            next.push(ts[k]);
            if split[k] {
                next.push(0.5 * (ts[k] + ts[k + 1]));
            }
        }
        if let Some(&last) = ts.last() {
            next.push(last);
        }
        let mut next_uvs: Vec<Vec<Option<(f64, f64)>>> = Vec::with_capacity(curved.len());
        for (si, side) in curved.iter().enumerate() {
            let uvs = &side_uvs[si];
            let mut built = Vec::with_capacity(next.len());
            for k in 0..ts.len() - 1 {
                built.push(uvs[k]);
                if split[k] {
                    let hint = match (uvs[k], uvs[k + 1]) {
                        (Some(a), Some(b)) => Some((0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1))),
                        (Some(a), None) => Some(a),
                        (None, Some(b)) => Some(b),
                        (None, None) => None,
                    };
                    built.push(side.uv_at(curve, 0.5 * (ts[k] + ts[k + 1]), hint));
                }
            }
            built.push(uvs[ts.len() - 1]);
            next_uvs.push(built);
        }
        ts = next;
        side_uvs = next_uvs;
    }
    Ok(ts)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Point3, Vector3};
    use ocad_geom::{Circle3, Line3};

    #[test]
    fn bunched_samples_at_the_ends_and_between_are_dropped() {
        let curve = Curve3::Circle(
            Circle3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), 1.0).unwrap(),
        );
        let ts = vec![0.0, 1e-9, 0.5, 1.0 - 1e-9, 1.0];
        let kept = drop_bunched_samples(&curve, ts, 1e-4);
        assert_eq!(kept, vec![0.0, 0.5, 1.0]);
        // A line with two samples is untouched.
        let line = Curve3::Line(Line3::try_new(Point3::origin(), Vector3::x()).unwrap());
        assert_eq!(
            drop_bunched_samples(&line, vec![0.0, 2.0], 1.0),
            vec![0.0, 2.0]
        );
    }
}
