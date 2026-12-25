//! The `revol` command: linear revolution of a face/wire/edge shape about
//! an axis (the reference revolution command-face handler).

use std::collections::HashMap;

use nalgebra::{Matrix3, Point3, Vector3};

use ocad_brep::{Body, Curve3, RevolutionSurface, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Circle3, Cone, Cylinder, Line3, Plane};
use ocad_math::Rigid3;
use ocad_topo::{EdgeId, EdgeUse, FaceId, Loop, Sense, VertexId};

use crate::bodies::t;
use crate::session::{Session, real, triple_at};

const TOL: f64 = 1.0e-7;

fn rotation(axis: Vector3<f64>, angle: f64) -> Matrix3<f64> {
    let c = angle.cos();
    let s = angle.sin();
    let v = 1.0 - c;
    let (x, y, z) = (axis.x, axis.y, axis.z);
    Matrix3::new(
        c + v * x * x,
        v * x * y - s * z,
        v * x * z + s * y,
        v * x * y + s * z,
        c + v * y * y,
        v * y * z - s * x,
        v * x * z - s * y,
        v * y * z + s * x,
        c + v * z * z,
    )
}

fn rigid_about(origin: Point3<f64>, axis: Vector3<f64>, angle: f64) -> Rigid3 {
    let r = rotation(axis, angle);
    let o = origin.coords;
    Rigid3::new(r, o - r * o)
}

fn vertex_at(
    builder: &mut BodyBuilder,
    pool: &mut Vec<(Point3<f64>, VertexId)>,
    point: Point3<f64>,
) -> VertexId {
    if let Some(&(_, id)) = pool.iter().find(|(q, _)| (*q - point).norm() <= TOL) {
        return id;
    }
    let id = builder.add_vertex(point);
    pool.push((point, id));
    id
}

fn on_axis(point: Point3<f64>, origin: Point3<f64>, axis: Vector3<f64>) -> bool {
    let d = point - origin;
    (d - axis * d.dot(&axis)).norm() <= TOL
}

fn reverse_uses(uses: &mut [EdgeUse]) {
    uses.reverse();
    for use_ in uses.iter_mut() {
        use_.sense = use_.sense.flipped();
    }
}

fn loop_vector_area(body: &Body, uses: &[EdgeUse]) -> Option<Vector3<f64>> {
    let mut sum = Vector3::zeros();
    const STEPS: usize = 16;
    for use_ in uses {
        let geometry = body.edge(use_.edge).ok()?;
        if geometry.degenerated {
            continue;
        }
        let start = body.topo().edge_start(use_.edge)?;
        let end = body.topo().edge_end(use_.edge)?;
        let topo_start = body.point(start).ok()?;
        let topo_end = body.point(end).ok()?;
        let curve_start = geometry.curve.point(geometry.range.0).ok()?;
        let curve_end = geometry.curve.point(geometry.range.1).ok()?;
        let start_at_range0 = (topo_start - curve_start).norm() <= 10.0 * TOL
            && (topo_end - curve_end).norm() <= 10.0 * TOL;
        let start_at_range1 = (topo_start - curve_end).norm() <= 10.0 * TOL
            && (topo_end - curve_start).norm() <= 10.0 * TOL;
        let topology_increases = if start_at_range0 {
            true
        } else if start_at_range1 {
            false
        } else {
            return None;
        };
        let curve_increases = if use_.sense.is_forward() {
            topology_increases
        } else {
            !topology_increases
        };
        let (t0, t1) = if curve_increases {
            (geometry.range.0, geometry.range.1)
        } else {
            (geometry.range.1, geometry.range.0)
        };
        let mut previous = geometry.curve.point(t0).ok()?;
        for index in 1..=STEPS {
            let t = t0 + (t1 - t0) * index as f64 / STEPS as f64;
            let point = geometry.curve.point(t).ok()?;
            sum += previous.coords.cross(&point.coords);
            previous = point;
        }
    }
    Some(sum * 0.5)
}

fn loop_directed_tangent(
    body: &Body,
    edge: EdgeId,
    forward: bool,
) -> Option<(Point3<f64>, Vector3<f64>)> {
    let geometry = body.edge(edge).ok()?;
    if geometry.degenerated {
        return None;
    }
    let start = body.topo().edge_start(edge)?;
    let end = body.topo().edge_end(edge)?;
    let topo_start = body.point(start).ok()?;
    let topo_end = body.point(end).ok()?;
    let curve_start = geometry.curve.point(geometry.range.0).ok()?;
    let curve_end = geometry.curve.point(geometry.range.1).ok()?;
    let start_at_range0 = (topo_start - curve_start).norm() <= 10.0 * TOL
        && (topo_end - curve_end).norm() <= 10.0 * TOL;
    let start_at_range1 = (topo_start - curve_end).norm() <= 10.0 * TOL
        && (topo_end - curve_start).norm() <= 10.0 * TOL;
    let topology_increases = if start_at_range0 {
        true
    } else if start_at_range1 {
        false
    } else {
        return None;
    };
    let curve_increases = if forward {
        topology_increases
    } else {
        !topology_increases
    };
    let mid = 0.5 * (geometry.range.0 + geometry.range.1);
    let point = geometry.curve.point(mid).ok()?;
    let derivative = geometry.curve.derivative(mid).ok()?;
    let tangent = if curve_increases {
        derivative
    } else {
        -derivative
    };
    Some((point, tangent))
}

fn orient_wall_loop(
    body: &Body,
    uses: &mut [EdgeUse],
    outward: Vector3<f64>,
    base_edge: EdgeId,
    axis: Vector3<f64>,
    origin: Point3<f64>,
    full: bool,
) {
    let Some(use_) = uses.iter().find(|use_| use_.edge == base_edge) else {
        return;
    };
    let Some((point, tangent)) = loop_directed_tangent(body, base_edge, use_.sense.is_forward())
    else {
        return;
    };
    let sweep = axis.cross(&(point - origin));
    if sweep.norm() <= TOL {
        return;
    }
    // The base edge of a full-turn wall sits on the u = 2pi branch and the
    // loop interior lies on the -sweep side; a partial wall keeps the
    // base edge on the u = 0 branch with the interior on the +sweep side.
    let left = outward.cross(&tangent).dot(&sweep);
    let reverse = if full { left > 0.0 } else { left < 0.0 };
    if reverse {
        reverse_uses(uses);
    }
}

fn orient_loop_outward(body: &Body, uses: &mut [EdgeUse], outward: Vector3<f64>) {
    if let Some(area) = loop_vector_area(body, uses) {
        if area.dot(&outward) < 0.0 {
            reverse_uses(uses);
        }
    }
}
pub fn revol(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 9 {
        return Err("Syntax error".to_string());
    }
    let Some(base) = session.shape(&args[1]) else {
        return Err("Syntax error".to_string());
    };
    let has_face = base.topo().len_faces() > 0;
    if !has_face && base.topo().len_edges() == 0 {
        return Err("revol: base shape has no profile".to_string());
    }
    let p = triple_at(session, args, 2)?;
    let d = triple_at(session, args, 5)?;
    let origin = Point3::new(p[0], p[1], p[2]);
    let mut axis = Vector3::new(d[0], d[1], d[2]);
    if !axis.iter().all(|v| v.is_finite()) || axis.norm() <= 1.0e-12 {
        return Err("revol: null axis".to_string());
    }
    axis.normalize_mut();
    let angle_deg = real(session, &args[8])?;
    let mut angle = angle_deg.to_radians();
    if angle < 0.0 {
        angle = -angle;
        axis = -axis;
    }
    let full = angle >= std::f64::consts::TAU - 1.0e-9;
    if full {
        angle = std::f64::consts::TAU;
    }
    let shift = rigid_about(origin, axis, angle);
    let face_geometry = if has_face {
        Some(base.face(FaceId(0)).map_err(|e| e.to_string())?.clone())
    } else {
        None
    };
    let loops = if has_face {
        base.topo()
            .face_loops(FaceId(0))
            .ok_or("revol: missing loops")?
            .to_vec()
    } else {
        let uses: Vec<EdgeUse> = (0..base.topo().len_edges() as u32)
            .map(|index| EdgeUse {
                edge: EdgeId(index),
                sense: Sense::Forward,
            })
            .collect();
        vec![Loop { uses }]
    };
    let profile_normal = if has_face {
        None
    } else {
        let mut acc = Vector3::zeros();
        let mut first: Option<Point3<f64>> = None;
        let mut last_end: Option<Point3<f64>> = None;
        for lp in &loops {
            for use_ in &lp.uses {
                let edge = use_.edge;
                let (Some(start), Some(end)) =
                    (base.topo().edge_start(edge), base.topo().edge_end(edge))
                else {
                    continue;
                };
                let p0 = base.point(start).map_err(|e| e.to_string())?;
                let p1 = base.point(end).map_err(|e| e.to_string())?;
                if first.is_none() {
                    first = Some(p0);
                }
                acc += p0.coords.cross(&p1.coords);
                last_end = Some(p1);
            }
        }
        if let (Some(a), Some(b)) = (first, last_end)
            && (a - b).norm() > TOL
        {
            acc += b.coords.cross(&a.coords);
        }
        let norm = acc.norm();
        if !norm.is_finite() || norm <= 1.0e-12 {
            return Err("revol: degenerate profile".to_string());
        }
        Some(acc / norm)
    };

    let mut builder = BodyBuilder::new();
    let mut vpool: Vec<(Point3<f64>, VertexId)> = Vec::new();
    let mut base_v: HashMap<VertexId, VertexId> = HashMap::new();
    let mut rot_v: HashMap<VertexId, VertexId> = HashMap::new();
    let mut base_edges: HashMap<EdgeId, EdgeId> = HashMap::new();
    let mut top_edges: HashMap<EdgeId, EdgeId> = HashMap::new();
    let mut arc_edges: HashMap<VertexId, EdgeId> = HashMap::new();

    let base_vertex = |base: &Body,
                       builder: &mut BodyBuilder,
                       vpool: &mut Vec<(Point3<f64>, VertexId)>,
                       map: &mut HashMap<VertexId, VertexId>,
                       v: VertexId|
     -> Result<VertexId, String> {
        if let Some(&id) = map.get(&v) {
            return Ok(id);
        }
        let point = base.point(v).map_err(|e| e.to_string())?;
        let id = vertex_at(builder, vpool, point);
        map.insert(v, id);
        Ok(id)
    };

    let ensure_base_edge = |base: &Body,
                            builder: &mut BodyBuilder,
                            vpool: &mut Vec<(Point3<f64>, VertexId)>,
                            base_v: &mut HashMap<VertexId, VertexId>,
                            map: &mut HashMap<EdgeId, EdgeId>,
                            edge: EdgeId|
     -> Result<EdgeId, String> {
        if let Some(&id) = map.get(&edge) {
            return Ok(id);
        }
        let geometry = base.edge(edge).map_err(|e| e.to_string())?.clone();
        let start = base.topo().edge_start(edge).ok_or("revol: edge start")?;
        let end = base.topo().edge_end(edge).ok_or("revol: edge end")?;
        let v0 = base_vertex(base, builder, vpool, base_v, start)?;
        let v1 = base_vertex(base, builder, vpool, base_v, end)?;
        let id = builder
            .add_edge_unchecked(
                geometry.curve,
                geometry.range,
                v0,
                v1,
                geometry.tolerance.max(t().linear),
            )
            .map_err(|e| e.to_string())?;
        map.insert(edge, id);
        Ok(id)
    };

    let top_edge_for = |base: &Body,
                        builder: &mut BodyBuilder,
                        vpool: &mut Vec<(Point3<f64>, VertexId)>,
                        base_v: &mut HashMap<VertexId, VertexId>,
                        rot_v: &mut HashMap<VertexId, VertexId>,
                        base_edges: &mut HashMap<EdgeId, EdgeId>,
                        top_edges: &mut HashMap<EdgeId, EdgeId>,
                        edge: EdgeId|
     -> Result<EdgeId, String> {
        if full {
            return Ok(base_edges[&edge]);
        }
        if let Some(&id) = top_edges.get(&edge) {
            return Ok(id);
        }
        let geometry = base.edge(edge).map_err(|e| e.to_string())?.clone();
        let start = base.topo().edge_start(edge).ok_or("revol: edge start")?;
        let end = base.topo().edge_end(edge).ok_or("revol: edge end")?;
        for v in [start, end] {
            if let std::collections::hash_map::Entry::Vacant(entry) = rot_v.entry(v) {
                let point = base.point(v).map_err(|e| e.to_string())?;
                let rotated = shift.apply_point(point);
                let id = vertex_at(builder, vpool, rotated);
                entry.insert(id);
            }
        }
        let _ = base_v;
        let v0 = rot_v[&start];
        let v1 = rot_v[&end];
        let id = builder
            .add_edge_unchecked(
                geometry.curve.transformed(&shift),
                geometry.range,
                v0,
                v1,
                geometry.tolerance.max(t().linear),
            )
            .map_err(|e| e.to_string())?;
        top_edges.insert(edge, id);
        Ok(id)
    };

    let make_arc = |point: Point3<f64>,
                    start_vertex: VertexId,
                    builder: &mut BodyBuilder,
                    vpool: &mut Vec<(Point3<f64>, VertexId)>,
                    arc_edges: &mut HashMap<VertexId, EdgeId>|
     -> Result<EdgeId, String> {
        if let Some(&id) = arc_edges.get(&start_vertex) {
            return Ok(id);
        }
        let id = if on_axis(point, origin, axis) {
            builder
                .add_degenerated_edge(start_vertex, &t())
                .map_err(|e| e.to_string())?
        } else {
            let d = point - origin;
            let axial = d.dot(&axis);
            let center = Point3::from(origin.coords + axis * axial);
            let radial = point - center;
            let radius = radial.norm();
            let xdir = radial / radius;
            let ydir = axis.cross(&xdir).normalize();
            let circle =
                Circle3::try_new(center, xdir, ydir, radius).map_err(|e| format!("revol: {e}"))?;
            let end = if full {
                start_vertex
            } else {
                vertex_at(builder, vpool, shift.apply_point(point))
            };
            let range = if full {
                (0.0, std::f64::consts::TAU)
            } else {
                (0.0, angle)
            };
            builder
                .add_edge(Curve3::Circle(circle), range, start_vertex, end, &t())
                .map_err(|e| format!("revol: {e}"))?
        };
        arc_edges.insert(start_vertex, id);
        Ok(id)
    };

    let mut out_faces: Vec<FaceId> = Vec::new();

    // Sweep every boundary edge of the profile face.
    for lp in &loops {
        for use_ in &lp.uses {
            let edge = use_.edge;
            let geometry = base.edge(edge).map_err(|e| e.to_string())?.clone();
            let start = base.topo().edge_start(edge).ok_or("revol: edge start")?;
            let end = base.topo().edge_end(edge).ok_or("revol: edge end")?;
            let p0 = base.point(start).map_err(|e| e.to_string())?;
            let p1 = base.point(end).map_err(|e| e.to_string())?;
            if on_axis(p0, origin, axis) && on_axis(p1, origin, axis) {
                let mid = 0.5 * (geometry.range.0 + geometry.range.1);
                if geometry
                    .curve
                    .point(mid)
                    .is_ok_and(|pm| on_axis(pm, origin, axis))
                {
                    continue;
                }
            }
            // A full turn of a straight radial segment is a planar disk or
            // annulus: reuse the orbit circles as its boundary (the
            // reference's compact cap topology).
            let mid_param = 0.5 * (geometry.range.0 + geometry.range.1);
            let edge_tangent = geometry
                .curve
                .derivative(mid_param)
                .map_err(|e| format!("revol: {e}"))?;
            let loop_tangent = if use_.sense.is_forward() {
                edge_tangent
            } else {
                -edge_tangent
            };
            let outward_normal = {
                let n = match &face_geometry {
                    Some(geometry) => {
                        let normal = plane_normal_of(&geometry.surface)?;
                        if geometry.sense { normal } else { -normal }
                    }
                    None => profile_normal.ok_or("revol: degenerate profile")?,
                };
                loop_tangent.cross(&n)
            };
            if full
                && let Curve3::Line(line) = &geometry.curve
                && let Some((r0, r1)) = radial_plane_geometry(origin, axis, p0, p1, line)
            {
                let (inner_point, inner_base_v, rmin, outer_point, outer_base_v) = if r0 <= r1 {
                    (p0, start, r0, p1, end)
                } else {
                    (p1, end, r1, p0, start)
                };
                let outer_v =
                    base_vertex(&base, &mut builder, &mut vpool, &mut base_v, outer_base_v)?;
                let outer_edge = make_arc(
                    outer_point,
                    outer_v,
                    &mut builder,
                    &mut vpool,
                    &mut arc_edges,
                )?;
                let inner_edge = if rmin > TOL {
                    let inner_v =
                        base_vertex(&base, &mut builder, &mut vpool, &mut base_v, inner_base_v)?;
                    Some(make_arc(
                        inner_point,
                        inner_v,
                        &mut builder,
                        &mut vpool,
                        &mut arc_edges,
                    )?)
                } else {
                    None
                };
                let face_id = add_radial_cap(
                    &mut builder,
                    origin,
                    axis,
                    outward_normal,
                    inner_edge,
                    outer_edge,
                    outer_point,
                )?;
                out_faces.push(face_id);
                continue;
            }

            let analytic = analytic_revolution_surface(&geometry.curve, origin, axis);
            let side_is_plane = matches!(analytic, Some(Surface::Plane(_)));
            let v0 = base_vertex(&base, &mut builder, &mut vpool, &mut base_v, start)?;
            let v1 = base_vertex(&base, &mut builder, &mut vpool, &mut base_v, end)?;
            let skip_start_arc = side_is_plane && on_axis(p0, origin, axis);
            let skip_end_arc = side_is_plane && on_axis(p1, origin, axis);
            let side_start = if skip_start_arc {
                None
            } else {
                Some(make_arc(p0, v0, &mut builder, &mut vpool, &mut arc_edges)?)
            };
            let side_end = if skip_end_arc {
                None
            } else {
                Some(make_arc(p1, v1, &mut builder, &mut vpool, &mut arc_edges)?)
            };
            let base_edge = ensure_base_edge(
                &base,
                &mut builder,
                &mut vpool,
                &mut base_v,
                &mut base_edges,
                edge,
            )?;
            let top_edge = top_edge_for(
                &base,
                &mut builder,
                &mut vpool,
                &mut base_v,
                &mut rot_v,
                &mut base_edges,
                &mut top_edges,
                edge,
            )?;
            let surface = match analytic {
                Some(surface) => surface,
                None => Surface::Revolution(
                    RevolutionSurface::try_new(
                        trimmed_revolution_basis(&geometry.curve, geometry.range),
                        origin,
                        axis,
                    )
                    .map_err(|e| e.to_string())?,
                ),
            };
            let sample = geometry
                .curve
                .point(mid_param)
                .map_err(|e| format!("revol: {e}"))?;
            let uv = ocad_topoalgo::surface_to_uv(&surface, sample)
                .map_err(|_| "revol: unsupported surface".to_string())?;
            let (du, dv) = surface
                .derivatives(uv.0, uv.1)
                .map_err(|e| format!("revol: {e}"))?;
            let sense = du.cross(&dv).dot(&outward_normal) >= 0.0;
            let mut uses = Vec::with_capacity(4);
            if let Some(side_start) = side_start {
                uses.push(EdgeUse {
                    edge: side_start,
                    sense: Sense::Forward,
                });
            }
            if full {
                uses.push(EdgeUse {
                    edge: base_edge,
                    sense: Sense::Forward,
                });
                if let Some(side_end) = side_end {
                    uses.push(EdgeUse {
                        edge: side_end,
                        sense: Sense::Reversed,
                    });
                }
                uses.push(EdgeUse {
                    edge: base_edge,
                    sense: Sense::Reversed,
                });
            } else {
                uses.push(EdgeUse {
                    edge: top_edge,
                    sense: Sense::Forward,
                });
                if let Some(side_end) = side_end {
                    uses.push(EdgeUse {
                        edge: side_end,
                        sense: Sense::Reversed,
                    });
                }
                uses.push(EdgeUse {
                    edge: base_edge,
                    sense: Sense::Reversed,
                });
            }
            orient_wall_loop(
                builder.peek(),
                &mut uses,
                outward_normal,
                base_edge,
                axis,
                origin,
                full,
            );
            let face_id = builder
                .add_face(surface, sense, vec![Loop { uses }], &t())
                .map_err(|e| format!("revol: {e}"))?;
            out_faces.push(face_id);
        }
    }

    if face_geometry.is_some() {
        for lp in &loops {
            for use_ in &lp.uses {
                let edge = use_.edge;
                if base_edges.contains_key(&edge) {
                    continue;
                }
                let base_edge = ensure_base_edge(
                    &base,
                    &mut builder,
                    &mut vpool,
                    &mut base_v,
                    &mut base_edges,
                    edge,
                )?;
                if !full {
                    top_edges.insert(edge, base_edge);
                }
            }
        }
    }

    if !full && let Some(face_geometry) = &face_geometry {
        // Start and end caps: the profile face at u=0 and its rotated copy.
        let mut sample_sum = Vector3::zeros();
        let mut sample_n = 0usize;
        for lp in &loops {
            for use_ in &lp.uses {
                if let Some(v) = base.topo().edge_start(use_.edge)
                    && let Ok(p) = base.point(v)
                {
                    sample_sum += p.coords;
                    sample_n += 1;
                }
            }
        }
        let sample = if sample_n > 0 {
            Point3::from(sample_sum / sample_n as f64)
        } else {
            origin
        };
        let sweep_base = axis.cross(&(sample - origin));
        let plane_normal = match &face_geometry.surface {
            Surface::Plane(pl) => pl.normal(),
            _ => return Err("revol: non-planar profile caps unsupported".to_string()),
        };
        let sign = if sweep_base.dot(&plane_normal) >= 0.0 {
            1.0
        } else {
            -1.0
        };
        let start_normal = -sweep_base.normalize();
        let end_normal = shift.apply_vector(sweep_base).normalize();
        let _ = sign;
        let mut start_loops = Vec::new();
        for lp in &loops {
            let mut uses = Vec::new();
            for use_ in &lp.uses {
                let mapped = base_edges[&use_.edge];
                uses.push(EdgeUse {
                    edge: mapped,
                    sense: if use_.sense.is_forward() {
                        Sense::Reversed
                    } else {
                        Sense::Forward
                    },
                });
            }
            // Reverse whole loop traversal directly to align with the start
            // normal; the base face loops are CCW around its own outward
            // normal, and the start normal is opposite the sweep direction.
            reverse_uses(&mut uses);
            let _ = &mut start_loops;
            start_loops.push(Loop { uses });
        }
        // The start cap is oriented against the sweep; flip if the original
        // face normal already matches the start normal.
        let orig_outward = if face_geometry.sense {
            plane_normal
        } else {
            -plane_normal
        };
        let mut start_loops2 = Vec::new();
        for lp in &loops {
            let mut uses: Vec<EdgeUse> = lp
                .uses
                .iter()
                .map(|use_| EdgeUse {
                    edge: base_edges[&use_.edge],
                    sense: use_.sense,
                })
                .collect();
            if orig_outward.dot(&start_normal) < 0.0 {
                reverse_uses(&mut uses);
            }
            start_loops2.push(Loop { uses });
        }
        for loop_ in &mut start_loops2 {
            orient_loop_outward(builder.peek(), &mut loop_.uses, start_normal);
        }
        let start_sense = plane_normal.dot(&start_normal) >= 0.0;
        let start_face = builder
            .add_face(
                face_geometry.surface.clone(),
                start_sense,
                start_loops2,
                &t(),
            )
            .map_err(|e| format!("revol: start cap {e}"))?;
        out_faces.push(start_face);

        let end_surface = face_geometry.surface.transformed(&shift);
        let end_plane_normal = match &end_surface {
            Surface::Plane(pl) => pl.normal(),
            _ => plane_normal,
        };
        let mut end_loops = Vec::new();
        for lp in &loops {
            let mut uses = Vec::new();
            for use_ in &lp.uses {
                let mapped = top_edge_for(
                    &base,
                    &mut builder,
                    &mut vpool,
                    &mut base_v,
                    &mut rot_v,
                    &mut base_edges,
                    &mut top_edges,
                    use_.edge,
                )?;
                uses.push(EdgeUse {
                    edge: mapped,
                    sense: use_.sense,
                });
            }
            if shift.apply_vector(orig_outward).dot(&end_normal) < 0.0 {
                reverse_uses(&mut uses);
            }
            end_loops.push(Loop { uses });
        }
        for loop_ in &mut end_loops {
            orient_loop_outward(builder.peek(), &mut loop_.uses, end_normal);
        }
        let end_sense = end_plane_normal.dot(&end_normal) >= 0.0;
        let end_face = builder
            .add_face(end_surface, end_sense, end_loops, &t())
            .map_err(|e| format!("revol: end cap {e}"))?;
        out_faces.push(end_face);
    }

    if out_faces.is_empty() {
        return Err("Revol not done \n".to_string());
    }
    let shell = builder
        .add_shell(
            out_faces
                .iter()
                .map(|f| ocad_topo::FaceUse {
                    face: *f,
                    sense: Sense::Forward,
                })
                .collect(),
            &t(),
        )
        .map_err(|e| format!("revol: shell {e}"))?;
    if has_face {
        builder
            .add_solid(shell)
            .map_err(|e| format!("revol: {e}"))?;
    }
    session.set_shape(&args[0], builder.build());
    Ok(String::new())
}

fn trimmed_revolution_basis(curve: &Curve3, range: (f64, f64)) -> Curve3 {
    let (lo, hi) = curve.domain();
    let full = lo.is_finite()
        && hi.is_finite()
        && hi > lo
        && (range.1 - range.0).abs() >= (hi - lo) - 1.0e-9;
    if full {
        return curve.clone();
    }
    let (u1, u2) = if range.0 <= range.1 {
        (range.0, range.1)
    } else {
        (range.1, range.0)
    };
    Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
        basis: curve.clone(),
        u1,
        u2,
        sense: true,
    }))
}

/// The analytic carrier of the revolution of a straight profile edge,
/// when one of the quadric or plane families applies. Skew lines keep the
/// generic revolution carrier.
fn analytic_revolution_surface(
    curve: &Curve3,
    origin: Point3<f64>,
    axis: Vector3<f64>,
) -> Option<Surface> {
    let Curve3::Line(line) = curve else {
        return None;
    };
    let p0 = line.point(0.0);
    let t = line.derivative();
    let rel = p0 - origin;
    let axial0 = rel.dot(&axis);
    let w0 = rel - axis * axial0;
    let r0 = w0.norm();
    let radial_t = t - axis * t.dot(&axis);
    let scale = t.norm().max(1.0e-12);
    if radial_t.norm() <= 1.0e-9 * scale {
        if r0 <= TOL {
            return None;
        }
        let xdir = w0 / r0;
        let ydir = axis.cross(&xdir).normalize();
        let base = Point3::from(origin.coords + axis * axial0);
        return Cylinder::try_new(base, axis, xdir, ydir, r0)
            .ok()
            .map(Surface::Cylinder);
    }
    if t.dot(&axis).abs() <= 1.0e-9 * scale {
        let center = Point3::from(origin.coords + axis * axial0);
        let mut xdir = if r0 > TOL {
            w0 / r0
        } else {
            let seed = if axis.x.abs() < 0.9 {
                Vector3::new(1.0, 0.0, 0.0)
            } else {
                Vector3::new(0.0, 1.0, 0.0)
            };
            (seed - axis * seed.dot(&axis)).normalize()
        };
        if xdir.norm() <= TOL {
            xdir = Vector3::new(1.0, 0.0, 0.0);
        }
        let ydir = axis.cross(&xdir).normalize();
        return Plane::try_new(center, xdir, ydir).ok().map(Surface::Plane);
    }
    // A line in a meridional plane sweeps a cone about its axis
    // intersection; a skew line has no quadric carrier.
    let meridional = if r0 > TOL {
        w0.cross(&radial_t).norm() <= 1.0e-7 * (r0 * radial_t.norm()).max(1.0)
    } else {
        true
    };
    if !meridional {
        return None;
    }
    let s = -w0.dot(&radial_t) / radial_t.norm_squared();
    let apex = p0 + t * s;
    let test = if r0 > TOL { p0 } else { p0 + t };
    let rel_t = test - apex;
    let axial_t = rel_t.dot(&axis);
    let w_t = rel_t - axis * axial_t;
    let r_t = w_t.norm();
    if r_t <= TOL || axial_t.abs() <= TOL {
        return None;
    }
    let cone_axis = if axial_t < 0.0 { -axis } else { axis };
    let z = axial_t.abs();
    let semi = (r_t / z).atan();
    let xdir = w_t / r_t;
    let ydir = cone_axis.cross(&xdir).normalize();
    Cone::try_new(apex, cone_axis, xdir, ydir, semi)
        .ok()
        .map(Surface::Cone)
}

/// If the straight edge sweeps a planar radial disk/annulus on a full
/// turn, returns the plane normal and the endpoint radii.
fn radial_plane_geometry(
    origin: Point3<f64>,
    axis: Vector3<f64>,
    p0: Point3<f64>,
    p1: Point3<f64>,
    line: &Line3,
) -> Option<(f64, f64)> {
    let ax0 = (p0 - origin).dot(&axis);
    let ax1 = (p1 - origin).dot(&axis);
    if (ax0 - ax1).abs() > TOL {
        return None;
    }
    let mid = Point3::from((p0.coords + p1.coords) * 0.5);
    let d = mid - origin;
    let center = Point3::from(origin.coords + axis * d.dot(&axis));
    let rmid = mid - center;
    let tangent = line.derivative();
    if rmid.cross(&tangent).norm() > TOL * tangent.norm().max(1.0) {
        return None;
    }
    let r0 = (p0 - center).norm();
    let r1 = (p1 - center).norm();
    Some((r0, r1))
}

fn plane_normal_of(surface: &Surface) -> Result<Vector3<f64>, String> {
    match surface {
        Surface::Plane(pl) => Ok(pl.normal()),
        _ => Err("revol: non-planar profile".to_string()),
    }
}

#[allow(clippy::too_many_arguments)]
fn add_radial_cap(
    builder: &mut BodyBuilder,
    origin: Point3<f64>,
    axis: Vector3<f64>,
    outward_normal: Vector3<f64>,
    inner_edge: Option<EdgeId>,
    outer_edge: EdgeId,
    outer_point: Point3<f64>,
) -> Result<FaceId, String> {
    let d = outer_point - origin;
    let center = Point3::from(origin.coords + axis * d.dot(&axis));
    let u = (outer_point - center).normalize();
    let n = outward_normal.normalize();
    let v = n.cross(&u).normalize();
    let plane = Plane::try_new(center, u, v).map_err(|e| format!("revol: {e}"))?;
    let outer_forward = axis.dot(&n) >= 0.0;
    let mut loops = Vec::new();
    loops.push(Loop {
        uses: vec![EdgeUse {
            edge: outer_edge,
            sense: if outer_forward {
                Sense::Forward
            } else {
                Sense::Reversed
            },
        }],
    });
    if let Some(inner_edge) = inner_edge {
        loops.push(Loop {
            uses: vec![EdgeUse {
                edge: inner_edge,
                sense: if outer_forward {
                    Sense::Reversed
                } else {
                    Sense::Forward
                },
            }],
        });
    }
    builder
        .add_face(Surface::Plane(plane), true, loops, &t())
        .map_err(|e| format!("revol: {e}"))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

    /// A full turn of a profile with a cylindrical wall keeps the wall
    /// loop counter-clockwise: the solid volume must be positive and match
    /// the profile's Pappus volume.
    #[test]
    fn full_revolution_keeps_positive_wall_orientation() {
        let mut s = Session::new();
        let points = [
            ["0", "0", "0"],
            ["9", "0", "0"],
            ["9", "0", "3"],
            ["6.25", "0", "3"],
            ["6", "0", "4"],
            ["0", "0", "4"],
        ];
        for (index, point) in points.iter().enumerate() {
            crate::topology::vertex(
                &mut s,
                &[
                    format!("v{}", index + 1),
                    point[0].into(),
                    point[1].into(),
                    point[2].into(),
                ],
            )
            .unwrap();
        }
        for (name, start, end) in [
            ("ea", "v1", "v2"),
            ("eb", "v2", "v3"),
            ("ec", "v3", "v4"),
            ("ed", "v4", "v5"),
            ("ee", "v5", "v6"),
            ("ef", "v6", "v1"),
        ] {
            crate::topology::edge(&mut s, &[name.into(), start.into(), end.into()]).unwrap();
        }
        crate::boptest::wire(
            &mut s,
            &[
                "wa".into(),
                "ea".into(),
                "eb".into(),
                "ec".into(),
                "ed".into(),
                "ee".into(),
                "ef".into(),
            ],
        )
        .unwrap();
        crate::topology::mkplane(&mut s, &["pa".into(), "wa".into()]).unwrap();
        revol(
            &mut s,
            &[
                "cyla".into(),
                "pa".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "360".into(),
            ],
        )
        .unwrap();
        let body = s.shape("cyla").unwrap();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t()).unwrap();
        let expected = std::f64::consts::PI * (243.0 + 37.520_833_333_333_33);
        assert!((volume - expected).abs() < 1.0e-6, "volume={volume}");
    }
}
