//! The solids of a body taken apart and put together.

use std::collections::BTreeMap;

use ocad_brep::Body;
use ocad_build::BodyBuilder;
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, ShellId, SolidId, VertexId};

use crate::delete::{Made, unsupported};
use crate::operations::OperationError;
use crate::pinch::Copies;

pub(crate) fn shells_of(body: &Body, solid: SolidId) -> Vec<ShellId> {
    let topo = body.topo();
    let voids = topo.solid_voids(solid).unwrap_or_default();
    topo.solid_shell(solid)
        .into_iter()
        .chain(voids.iter().copied())
        .collect()
}

/// The solids of `body`, each a body of its own.
pub fn solids_of(body: &Body, t: &Tolerances) -> Result<Vec<Body>, OperationError> {
    (0..body.topo().len_solids() as u32)
        .map(|solid| alone(body, SolidId(solid), t))
        .collect()
}

/// `solid` of `body` as a body of its own.
pub(crate) fn alone(body: &Body, solid: SolidId, t: &Tolerances) -> Made<Body> {
    if body.topo().len_solids() == 1 {
        return Ok(body.clone());
    }
    let mut out = BodyBuilder::new();
    copy(&mut out, body, solid, t)?;
    Ok(out.build())
}

/// The solids of all `parts` in one body, none of them joined.
pub(crate) fn gathered(parts: &[Body], t: &Tolerances) -> Made<Body> {
    let mut out = BodyBuilder::new();
    for part in parts {
        for index in 0..part.topo().len_solids() as u32 {
            copy(&mut out, part, SolidId(index), t)?;
        }
    }
    Ok(out.build())
}

fn copy(out: &mut BodyBuilder, body: &Body, solid: SolidId, t: &Tolerances) -> Made<()> {
    let shells: Vec<Vec<FaceUse>> = shells_of(body, solid)
        .into_iter()
        .map(|shell| body.topo().shell_faces(shell).map(<[FaceUse]>::to_vec))
        .collect::<Option<_>>()
        .ok_or_else(broken)?;
    copy_shells(out, body, &shells, &Copies::new(), t)
}

fn broken() -> OperationError {
    unsupported("a body cannot be taken apart into its solids")
}

/// One solid of the faces in `shells`, the outer one first, each pass along
/// an edge on the copy of it that `copies` names.
pub(crate) fn copy_shells(
    out: &mut BodyBuilder,
    body: &Body,
    shells: &[Vec<FaceUse>],
    copies: &Copies,
    t: &Tolerances,
) -> Made<()> {
    let topo = body.topo();
    let mut vertices: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    let mut edges: BTreeMap<(EdgeId, usize), EdgeId> = BTreeMap::new();
    let mut made = Vec::new();
    for shell in shells {
        let mut uses = Vec::new();
        let copy_of = |face: FaceId, edge: EdgeId, sense: Sense| {
            let pass = (edge, face, sense.is_forward());
            copies.get(&pass).copied().unwrap_or(0)
        };
        for use_ in shell {
            let geometry = body.face(use_.face).map_err(|_| broken())?;
            let mut loops = Vec::new();
            for loop_ in topo.face_loops(use_.face).ok_or_else(broken)? {
                let mut mapped = Vec::new();
                for edge_use in &loop_.uses {
                    let which = (
                        edge_use.edge,
                        copy_of(use_.face, edge_use.edge, edge_use.sense),
                    );
                    let edge = match edges.get(&which) {
                        Some(&edge) => edge,
                        None => {
                            let source = body.edge(edge_use.edge).map_err(|_| broken())?;
                            let mut end = |v: Option<VertexId>| -> Made<VertexId> {
                                let v = v.ok_or_else(broken)?;
                                if let Some(&mapped) = vertices.get(&v) {
                                    return Ok(mapped);
                                }
                                let point = body.point(v).map_err(|_| broken())?;
                                let tol = body.vertex_tolerance(v).unwrap_or(t.linear);
                                let mapped = out.add_vertex_with_tolerance(point, tol);
                                vertices.insert(v, mapped);
                                Ok(mapped)
                            };
                            let start = end(topo.edge_start(edge_use.edge))?;
                            let stop = end(topo.edge_end(edge_use.edge))?;
                            let edge = if source.degenerated {
                                let t = Tolerances {
                                    linear: source.tolerance,
                                    angular: t.angular,
                                };
                                out.add_degenerated_edge(start, &t)
                            } else {
                                out.add_edge_unchecked(
                                    source.curve.clone(),
                                    source.range,
                                    start,
                                    stop,
                                    source.tolerance,
                                )
                            }
                            .map_err(|_| broken())?;
                            edges.insert(which, edge);
                            edge
                        }
                    };
                    mapped.push(EdgeUse {
                        edge,
                        sense: edge_use.sense,
                    });
                }
                loops.push(Loop { uses: mapped });
            }
            let held = Tolerances {
                linear: geometry.tolerance,
                angular: t.angular,
            };
            let face =
                out.add_face_unchecked(geometry.surface.clone(), geometry.sense, loops, &held);
            out.set_face_window(face, geometry.window)
                .and_then(|()| out.set_face_outer(face, geometry.outer.clone()))
                .map_err(|_| broken())?;
            for image in &geometry.pcurves {
                // Without a sense it serves both passes.
                let senses = match image.sense {
                    Some(sense) => vec![sense],
                    None => vec![Sense::Forward, Sense::Reversed],
                };
                let mut on: Vec<EdgeId> = senses
                    .into_iter()
                    .filter_map(|sense| {
                        let copy = copy_of(use_.face, image.edge, sense);
                        edges.get(&(image.edge, copy)).copied()
                    })
                    .collect();
                on.dedup();
                for edge in on {
                    out.add_face_pcurve_with_sense(
                        face,
                        edge,
                        image.curve.clone(),
                        image.range,
                        image.sense,
                    )
                    .map_err(|_| broken())?;
                }
            }
            uses.push(FaceUse {
                face,
                sense: use_.sense,
            });
        }
        made.push(out.add_shell(uses, t).map_err(|_| broken())?);
    }
    let outer = made.remove(0);
    out.add_solid_with_voids(outer, made)
        .map_err(|_| broken())?;
    Ok(())
}
