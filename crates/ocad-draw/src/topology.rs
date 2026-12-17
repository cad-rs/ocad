//! The topology-building commands (the reference topology command
//! library's builders over the ocad bodies): `mkplane` (a planar face
//! from a wire), `add` (a wire into a face as one more boundary loop),
//! and `prism` (the linear sweep of a face into a solid).

use nalgebra::{Matrix3, Point3, Vector3};

use ocad_brep::{Body, ExtrusionSurface, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Line3, Plane};
use ocad_math::Rigid3;
use ocad_topo::{EdgeUse, Loop, Sense, VertexId};

use crate::bodies::{finish, t};
use crate::session::{Session, triple_at};

/// A wire-only body: edges and vertices with no face or shell (the
/// `wire`/`mkedge` output form).
fn wire_only(body: &Body) -> bool {
    let topo = body.topo();
    topo.len_faces() == 0 && topo.len_shells() == 0 && topo.len_edges() > 0
}

/// One face only (the `mkplane`/`mkface`/explode output form).
fn single_face(body: &Body) -> bool {
    body.topo().len_faces() == 1 && body.topo().len_shells() == 0
}

/// The traversal endpoint of one use.
fn traversal_end(topo: &ocad_topo::Topology, use_: &EdgeUse) -> Option<VertexId> {
    let start = topo.edge_start(use_.edge)?;
    let end = topo.edge_end(use_.edge)?;
    Some(if use_.sense.is_forward() { end } else { start })
}

/// Chains a wire-only body's edges into one boundary loop by endpoint
/// sewing: walk from an unused edge to the next one sharing the current
/// traversal end, flipping the use sense when an edge is traversed against
/// its own direction. A single closed edge answers a one-use loop.
///
/// The reference stores the wire's use order at construction; the ocad
/// wire body keeps bare edges, so the order is re-derived here (the same
/// sewing rule the reference's wire builder applies).
pub(crate) fn sew_loop(body: &Body) -> Result<Loop, String> {
    let topo = body.topo();
    let n = topo.len_edges();
    if n == 0 {
        return Err("wire has no edges".to_string());
    }
    let mut used = vec![false; n];
    let mut loop_ = Loop::default();
    let mut current_end: Option<VertexId> = None;
    for _ in 0..n {
        let chosen = (0..n as u32)
            .find(|k| {
                if used[*k as usize] {
                    return false;
                }
                match current_end {
                    None => true,
                    Some(v) => {
                        let edge = ocad_topo::EdgeId(*k);
                        topo.edge_start(edge) == Some(v) || topo.edge_end(edge) == Some(v)
                    }
                }
            })
            .ok_or("wire edges are not connected")?;
        used[chosen as usize] = true;
        let edge = ocad_topo::EdgeId(chosen);
        let start = topo.edge_start(edge).ok_or("edge without endpoints")?;
        let end = topo.edge_end(edge).ok_or("edge without endpoints")?;
        let sense = match current_end {
            None => Sense::Forward,
            Some(v) if v == start => Sense::Forward,
            Some(v) if v == end => Sense::Reversed,
            Some(_) => return Err("wire edges are not connected".to_string()),
        };
        let use_ = EdgeUse { edge, sense };
        current_end = Some(traversal_end(topo, &use_).expect("endpoints checked above"));
        loop_.uses.push(use_);
    }
    if used.iter().any(|u| !u) {
        return Err("wire edges are not connected".to_string());
    }
    Ok(loop_)
}

/// Copies a body's vertices and edges into a fresh builder (the geometry
/// and ranges as stored; ids remap one-to-one because the copy is whole).
pub(crate) fn copy_vertices_and_edges(
    builder: &mut BodyBuilder,
    body: &Body,
) -> Result<(), String> {
    let topo = body.topo();
    for k in 0..topo.len_vertices() as u32 {
        let p = body
            .point(ocad_topo::VertexId(k))
            .map_err(|e| e.to_string())?;
        builder.add_vertex(p);
    }
    for k in 0..topo.len_edges() as u32 {
        let edge = ocad_topo::EdgeId(k);
        let geometry = body.edge(edge).map_err(|e| e.to_string())?.clone();
        let start = topo.edge_start(edge).ok_or("edge without endpoints")?;
        let end = topo.edge_end(edge).ok_or("edge without endpoints")?;
        builder
            .add_edge_unchecked(
                geometry.curve,
                geometry.range,
                start,
                end,
                geometry.tolerance,
            )
            .map_err(|e| e.to_string())?;
    }
    Ok(())
}

/// OCCT `mkplane facename wirename [OnlyPlane 0/1]` — a planar face from a
/// wire. `OnlyPlane` set refuses a non-planar wire instead of searching
/// for another supporting surface.
pub fn mkplane(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 || args.len() > 3 {
        return Err("Syntax error".to_string());
    }
    let Some(wire) = session.shape(&args[1]) else {
        return Err("Syntax error".to_string());
    };
    if !wire_only(&wire) {
        return Err("Syntax error".to_string());
    }
    let only_plane = args.len() == 3 && args[2] == "1";
    let loop_ = sew_loop(&wire)?;
    let not_planar =
        || "Error. mkplane has been finished with \"Not Planar\" status.\n".to_string();
    let Some((plane, is_planar)) = fit_plane(&wire, &loop_) else {
        return Err(not_planar());
    };
    if only_plane && !is_planar {
        return Err(not_planar());
    }
    // The face normal follows the wire traversal: the loop must wind
    // counter-clockwise around the plane's own normal.
    let area_vector = loop_area_vector(&wire, &loop_);
    let plane = if area_vector.dot(&plane.normal()) < 0.0 {
        // Swap the frame directions; the normal flips.
        Plane::try_new(plane.origin(), plane.v_dir(), plane.u_dir()).map_err(|e| e.to_string())?
    } else {
        plane
    };
    let mut builder = BodyBuilder::new();
    copy_vertices_and_edges(&mut builder, &wire)?;
    builder
        .add_face(Surface::Plane(plane), true, vec![loop_], &t())
        .map_err(|e| e.to_string())?;
    session.set_shape(&args[0], builder.build());
    Ok(String::new())
}

/// Least-squares plane over the loop's edges (sampled), with the planarity
/// verdict: `None` when the samples carry no plane (degenerate spread),
/// the flag false when samples leave the fitted plane beyond the wire
/// scale's tolerance.
fn fit_plane(body: &Body, loop_: &Loop) -> Option<(Plane, bool)> {
    let samples = loop_samples(body, loop_, 16)?;
    let n = samples.len() as f64;
    let centroid: Vector3<f64> = samples
        .iter()
        .fold(Vector3::zeros(), |acc, p| acc + (*p - Point3::origin()))
        / n;
    let mut covariance = [[0.0f64; 3]; 3];
    for p in &samples {
        let d = *p - Point3::origin() - centroid;
        for (i, di) in d.iter().enumerate() {
            for (j, dj) in d.iter().enumerate() {
                covariance[i][j] += di * dj;
            }
        }
    }
    let normal = smallest_eigenvector(&covariance)?;
    let center = Point3::origin() + centroid;
    let mut max_dev = 0.0f64;
    let mut max_span = 0.0f64;
    for p in &samples {
        max_dev = max_dev.max((p - center).dot(&normal).abs());
        max_span = max_span.max((p - center).norm());
    }
    if max_span <= 0.0 {
        return None;
    }
    let is_planar = max_dev <= ocad_kernel::precision::LINEAR * max_span * 10.0;
    // The in-plane u axis: the samples' dominant spread, orthonormalized
    // against the normal.
    let mut axis: Vector3<f64> = samples[0] - Point3::origin() - centroid;
    for p in &samples[1..] {
        let d = *p - Point3::origin() - centroid;
        if d.norm() > axis.norm() {
            axis = d;
        }
    }
    if axis.norm() < 1e-12 {
        axis = Vector3::new(0.0, 0.0, 1.0).cross(&normal);
        if axis.norm() < 1e-12 {
            axis = Vector3::new(1.0, 0.0, 0.0).cross(&normal);
        }
    }
    let u = axis - normal.dot(&axis) * normal;
    let u = u.normalize();
    let v = normal.cross(&u);
    Plane::try_new(center, u, v).ok().map(|p| (p, is_planar))
}

/// Sample points along the loop's edge traversals.
fn loop_samples(body: &Body, loop_: &Loop, per_edge: usize) -> Option<Vec<Point3<f64>>> {
    let mut out = Vec::new();
    for use_ in &loop_.uses {
        let geometry = body.edge(use_.edge).ok()?;
        let (a, b) = geometry.range;
        if !(b - a).is_finite() || b <= a {
            return None;
        }
        for k in 0..per_edge {
            let t = a + (b - a) * (k as f64 / per_edge as f64);
            let p = geometry.curve.point(t).ok()?;
            out.push(p);
        }
    }
    (!out.is_empty()).then_some(out)
}

/// The signed area vector of the loop (Green's theorem over the polygon
/// through the samples): `0.5 * sum(p_i x p_{i+1})`, ring closed.
pub(crate) fn loop_area_vector(body: &Body, loop_: &Loop) -> Vector3<f64> {
    let mut points = Vec::new();
    for use_ in &loop_.uses {
        let Ok(geometry) = body.edge(use_.edge) else {
            continue;
        };
        let (a, b) = geometry.range;
        // A traversal against the edge's own direction runs the samples
        // backwards.
        let n = 16;
        for k in 0..=n {
            let fraction = k as f64 / n as f64;
            let t = if use_.sense.is_forward() {
                a + (b - a) * fraction
            } else {
                b - (b - a) * fraction
            };
            if let Ok(p) = geometry.curve.point(t) {
                points.push(p);
            }
        }
    }
    let mut acc = Vector3::zeros();
    for w in points.windows(2) {
        let a = w[0] - Point3::origin();
        let b = w[1] - Point3::origin();
        acc += a.cross(&b);
    }
    if let (Some(first), Some(last)) = (points.first(), points.last()) {
        if points.len() > 1 {
            acc += (last - Point3::origin()).cross(&(first - Point3::origin()));
        }
    }
    acc * 0.5
}

/// The smallest-eigenvector of a symmetric 3x3: power iteration on the
/// largest eigenvalue first, then on the spectrum-shifted remainder.
fn smallest_eigenvector(matrix: &[[f64; 3]; 3]) -> Option<Vector3<f64>> {
    let largest = largest_eigenvalue(matrix)?;
    // Shift by the largest eigenvalue so the smallest becomes dominant
    // with the flipped sign convention of (shift*I - A).
    let shift = largest.abs() + 1.0;
    let shifted = [
        [shift - matrix[0][0], -matrix[0][1], -matrix[0][2]],
        [-matrix[1][0], shift - matrix[1][1], -matrix[1][2]],
        [-matrix[2][0], -matrix[2][1], shift - matrix[2][2]],
    ];
    power_iteration(&shifted)
}

fn largest_eigenvalue(matrix: &[[f64; 3]; 3]) -> Option<f64> {
    let v = power_iteration(matrix)?;
    let mut av = Vector3::zeros();
    for (i, row) in matrix.iter().enumerate() {
        av[i] = row[0] * v.x + row[1] * v.y + row[2] * v.z;
    }
    let lambda = v.dot(&av);
    lambda.is_finite().then_some(lambda)
}

fn power_iteration(matrix: &[[f64; 3]; 3]) -> Option<Vector3<f64>> {
    let mut v = Vector3::new(0.3, 0.7, 1.0);
    for _ in 0..64 {
        let mut next = Vector3::zeros();
        for (i, row) in matrix.iter().enumerate() {
            next[i] = row[0] * v.x + row[1] * v.y + row[2] * v.z;
        }
        let norm = next.norm();
        if norm <= 1e-300 {
            return None;
        }
        v = next / norm;
    }
    Some(v)
}

/// OCCT `add what where` — `what` (a wire or edge body) joins `where` (a
/// face) as one more boundary loop. A reversed whole-shape flag on `what`
/// flips the loop's traversal (the hole side of the corpus's annulus
/// construction).
pub fn add(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Err("Syntax error".to_string());
    }
    let Some(what) = session.shape(&args[0]) else {
        return Err(format!("Error: {} is not a valid shape", args[0]));
    };
    let Some(where_) = session.shape(&args[1]) else {
        return Err(format!("Error: {} is not a valid shape", args[1]));
    };
    if !wire_only(&what) {
        return Err(format!("Error: {} is not a valid shape", args[0]));
    }
    if !single_face(&where_) {
        return Err(format!("Error: {} is not a valid shape", args[1]));
    }
    let sewn = sew_loop(&what)?;
    // The whole-shape flag composes at the container: a reversed wire
    // traverses its edges the other way round.
    let loop_ = if what.orientation.is_reversed() {
        Loop {
            uses: sewn
                .uses
                .iter()
                .map(|u| EdgeUse {
                    edge: u.edge,
                    sense: u.sense.flipped(),
                })
                .collect(),
        }
    } else {
        sewn
    };
    let face_id = ocad_topo::FaceId(0);
    let geometry = where_.face(face_id).map_err(|e| e.to_string())?.clone();
    let existing = where_.topo().face_loops(face_id).unwrap_or(&[]);
    let mut loops = existing.to_vec();
    // The wire's own entities join the body: its edges and vertices are
    // appended after the face's, and the added loop's uses remap onto
    // them.
    let where_edges = where_.topo().len_edges() as u32;
    let where_vertices = where_.topo().len_vertices() as u32;
    let loop_ = Loop {
        uses: loop_
            .uses
            .iter()
            .map(|u| EdgeUse {
                edge: ocad_topo::EdgeId(where_edges + u.edge.0),
                sense: u.sense,
            })
            .collect(),
    };
    loops.push(loop_);
    let mut builder = BodyBuilder::new();
    copy_vertices_and_edges(&mut builder, &where_)?;
    // The wire's vertices offset by the face's own pool.
    let topo = what.topo();
    for k in 0..topo.len_vertices() as u32 {
        let p = what
            .point(ocad_topo::VertexId(k))
            .map_err(|e| e.to_string())?;
        builder.add_vertex(p);
    }
    let _ = where_vertices;
    for k in 0..topo.len_edges() as u32 {
        let edge = ocad_topo::EdgeId(k);
        let g = what.edge(edge).map_err(|e| e.to_string())?.clone();
        let start = topo.edge_start(edge).ok_or("edge without endpoints")?;
        let end = topo.edge_end(edge).ok_or("edge without endpoints")?;
        builder
            .add_edge_unchecked(
                g.curve,
                g.range,
                VertexId(where_vertices + start.0),
                VertexId(where_vertices + end.0),
                g.tolerance,
            )
            .map_err(|e| e.to_string())?;
    }
    builder
        .add_face(geometry.surface, geometry.sense, loops, &t())
        .map_err(|e| e.to_string())?;
    let mut built = builder.build();
    built.orientation = where_.orientation;
    session.set_shape(&args[1], built);
    Ok(String::new())
}

/// Reverses one loop's traversal in place.
fn reverse_loop(uses: &mut [EdgeUse]) {
    uses.reverse();
    for use_ in uses.iter_mut() {
        use_.sense = use_.sense.flipped();
    }
}

/// OCCT `prism result base dx dy dz [Copy | Inf | Seminf]` — the linear
/// sweep of a face into a solid: one wall face per boundary edge, then the
/// base face and its translated twin as the caps (walls first, caps last,
/// in the reference's explode order).
pub fn prism(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 5 {
        return Err("Syntax error".to_string());
    }
    let Some(base) = session.shape(&args[1]) else {
        return Err("Syntax error".to_string());
    };
    let v = triple_at(session, args, 2)?;
    // The trailing selector: Copy is the finite prism; SemiInf extends
    // along the direction without a far cap (approximated by a bounded
    // sweep long past any practical operand extent); Inf stays refused.
    let mut semi_infinite = false;
    if let Some(flag) = args.get(5) {
        let key = flag.as_bytes().first().copied().unwrap_or(0);
        match key {
            b's' | b'S' => semi_infinite = true,
            b'i' | b'I' => return Err("prism: the infinite forms are not supported".to_string()),
            _ => {}
        }
    }
    if !single_face(&base) {
        return Err("Syntax error".to_string());
    }
    let mut direction = Vector3::new(v[0], v[1], v[2]);
    if !direction.norm().is_finite() || direction.norm() <= 0.0 {
        return Err("prism: null direction".to_string());
    }
    if semi_infinite {
        let topo = base.topo();
        let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for k in 0..topo.len_vertices() as u32 {
            if let Ok(p) = base.point(VertexId(k)) {
                lo = lo.inf(&p);
                hi = hi.sup(&p);
            }
        }
        let extent = (hi - lo).norm();
        direction *= 1.0e3 * extent.max(1.0);
    }
    let shift = Rigid3::new(Matrix3::identity(), direction);
    let t = t();
    let face_id = ocad_topo::FaceId(0);
    let geometry = base.face(face_id).map_err(|e| e.to_string())?.clone();
    let topo = base.topo();
    // The whole-shape flag of the base composes like `add` (a reversed
    // base face sweeps the other way round each loop).
    let flip_uses = base.orientation.is_reversed();
    let composed: Vec<Loop> = topo
        .face_loops(face_id)
        .unwrap_or(&[])
        .iter()
        .map(|l| Loop {
            uses: l
                .uses
                .iter()
                .map(|u| EdgeUse {
                    edge: u.edge,
                    sense: if flip_uses {
                        u.sense.flipped()
                    } else {
                        u.sense
                    },
                })
                .collect(),
        })
        .collect();
    let unit = direction / direction.norm();
    let base_plane = match &geometry.surface {
        Surface::Plane(pl) => Some(pl.clone()),
        _ => match geometry.surface.analytic_primitive() {
            Some(ocad_geom::AnalyticSurface::Plane(pl)) => Some(pl),
            _ => None,
        },
    };
    let base_outward = base_plane.as_ref().and_then(|pl| {
        let n = pl.normal();
        let n = if geometry.sense { n } else { -n };
        (unit.dot(&n).abs() > 1.0e-9).then_some(n)
    });
    let mut base_loops = composed.clone();
    if let Some(n_out) = base_outward {
        let outward_base = if unit.dot(&n_out) < 0.0 {
            n_out
        } else {
            -n_out
        };
        let plane_normal = base_plane.as_ref().map(|pl| pl.normal()).unwrap_or(n_out);
        let target_sign = if plane_normal.dot(&outward_base) > 0.0 {
            1.0
        } else {
            -1.0
        };
        let mut current_sign = if geometry.sense { 1.0 } else { -1.0 };
        if flip_uses {
            current_sign = -current_sign;
        }
        if current_sign != target_sign {
            for lp in &mut base_loops {
                reverse_loop(&mut lp.uses);
            }
        }
    }

    let mut builder = BodyBuilder::new();
    // Vertices: the base ring first, then their translated twins (ids
    // remap one-to-one).
    let base_v: Vec<VertexId> = (0..topo.len_vertices() as u32)
        .map(|k| {
            let p = base
                .point(VertexId(k))
                .expect("vertex ids from the same body");
            builder.add_vertex(p)
        })
        .collect();
    let top_v: Vec<VertexId> = (0..topo.len_vertices() as u32)
        .map(|k| {
            let p = base
                .point(VertexId(k))
                .expect("vertex ids from the same body")
                + direction;
            builder.add_vertex(p)
        })
        .collect();
    // Edges: the base copies, then their translated twins.
    let base_e: Vec<(ocad_topo::EdgeId, ocad_brep::EdgeGeometry)> = (0..topo.len_edges() as u32)
        .map(|k| {
            let edge = ocad_topo::EdgeId(k);
            let g = base
                .edge(edge)
                .expect("edge ids from the same body")
                .clone();
            let start = topo.edge_start(edge).expect("edge endpoints");
            let end = topo.edge_end(edge).expect("edge endpoints");
            let id = builder
                .add_edge_unchecked(g.curve.clone(), g.range, start, end, g.tolerance)
                .expect("copied edge builds");
            (id, g)
        })
        .collect();
    let top_e: Vec<ocad_topo::EdgeId> = (0..base_e.len() as u32)
        .map(|k| {
            let edge = ocad_topo::EdgeId(k);
            let g = &base_e[k as usize].1;
            let start = topo.edge_start(edge).expect("edge endpoints");
            let end = topo.edge_end(edge).expect("edge endpoints");
            builder
                .add_edge_unchecked(
                    g.curve.transformed(&shift),
                    g.range,
                    top_v[start.0 as usize],
                    top_v[end.0 as usize],
                    g.tolerance,
                )
                .expect("translated edge builds")
        })
        .collect();

    // The walls: one face per distinct boundary edge (in loop order), the
    // extrusion surface of the edge's curve along the sweep direction.
    let travel = direction.norm();
    let mut seen = std::collections::BTreeSet::new();
    let mut wall_faces = Vec::new();
    for loop_ in &base_loops {
        for use_ in &loop_.uses {
            if !seen.insert(use_.edge) {
                continue;
            }
            let k = use_.edge.0;
            let g = &base_e[k as usize].1;
            if g.degenerated {
                continue;
            }
            let start = topo.edge_start(use_.edge).expect("edge endpoints");
            let end = topo.edge_end(use_.edge).expect("edge endpoints");
            let (p_start, p_end) = (
                base.point(start).expect("vertex ids from the same body"),
                base.point(end).expect("vertex ids from the same body"),
            );
            let closed = start == end;
            let side_at_start = builder
                .add_edge(
                    ocad_brep::Curve3::Line(
                        Line3::try_new(p_start, unit).map_err(|e| e.to_string())?,
                    ),
                    (0.0, travel),
                    base_v[start.0 as usize],
                    top_v[start.0 as usize],
                    &t,
                )
                .map_err(|e| e.to_string())?;
            let side_at_end = if closed {
                side_at_start
            } else {
                builder
                    .add_edge(
                        ocad_brep::Curve3::Line(
                            Line3::try_new(p_end, unit).map_err(|e| e.to_string())?,
                        ),
                        (0.0, travel),
                        base_v[end.0 as usize],
                        top_v[end.0 as usize],
                        &t,
                    )
                    .map_err(|e| e.to_string())?
            };
            // The ring traversal follows the loop's use: a forward use runs
            // profile -> far side -> translated twin (backwards) -> near
            // side; a reversed use runs the mirror order. A closed edge
            // carries the seam line twice (the reference's closed-prism
            // ring).
            let profile_edge = base_e[k as usize].0;
            let twin_edge = top_e[k as usize];
            let mut uses = if use_.sense.is_forward() {
                vec![
                    EdgeUse {
                        edge: profile_edge,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: side_at_end,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: twin_edge,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: side_at_start,
                        sense: Sense::Reversed,
                    },
                ]
            } else {
                vec![
                    EdgeUse {
                        edge: profile_edge,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: side_at_start,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: twin_edge,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: side_at_end,
                        sense: Sense::Reversed,
                    },
                ]
            };
            let surface = Surface::Extrusion(
                ExtrusionSurface::try_new(g.curve.clone(), direction).map_err(|e| e.to_string())?,
            );
            let (mut uses, wall_sense) = if base_outward.is_some() {
                let range = g.range;
                let mid = 0.5 * (range.0 + range.1);
                let raw_t = g.curve.derivative(mid).map_err(|e| e.to_string())?;
                let t_loop = if use_.sense.is_forward() {
                    raw_t
                } else {
                    -raw_t
                };
                let desired = unit.cross(&t_loop).normalize();
                let param_normal = g
                    .curve
                    .derivative(mid)
                    .map_err(|e| e.to_string())?
                    .cross(&unit)
                    .normalize();
                reverse_loop(&mut uses);
                (uses, param_normal.dot(&desired) > 0.0)
            } else {
                (uses, true)
            };
            let face = builder
                .add_face(
                    surface,
                    wall_sense,
                    vec![Loop {
                        uses: std::mem::take(&mut uses),
                    }],
                    &t,
                )
                .map_err(|e| e.to_string())?;
            wall_faces.push(face);
        }
    }

    // The caps: the base face and its translated twin (base edges on the
    // bottom, twin edges on the top). The sense follows the sweep: the
    // outward side of the twin cap is along the direction.
    let (bottom_sense, top_sense, bottom_loops, top_loops) = if let Some(n_out) = base_outward {
        let outward_base = if unit.dot(&n_out) < 0.0 {
            n_out
        } else {
            -n_out
        };
        let plane_normal = base_plane.as_ref().map(|pl| pl.normal()).unwrap_or(n_out);
        let bottom_sense = plane_normal.dot(&outward_base) > 0.0;
        let top_sense = !bottom_sense;
        let top_loops: Vec<Loop> = base_loops
            .iter()
            .map(|l| {
                let mut uses: Vec<EdgeUse> = l
                    .uses
                    .iter()
                    .map(|u| EdgeUse {
                        edge: top_e[u.edge.0 as usize],
                        sense: u.sense,
                    })
                    .collect();
                reverse_loop(&mut uses);
                Loop { uses }
            })
            .collect();
        (bottom_sense, top_sense, base_loops.clone(), top_loops)
    } else {
        (
            geometry.sense,
            geometry.sense,
            base_loops.clone(),
            base_loops
                .iter()
                .map(|l| Loop {
                    uses: l
                        .uses
                        .iter()
                        .map(|u| EdgeUse {
                            edge: top_e[u.edge.0 as usize],
                            sense: u.sense,
                        })
                        .collect(),
                })
                .collect(),
        )
    };
    let cap_bottom = builder
        .add_face(geometry.surface.clone(), bottom_sense, bottom_loops, &t)
        .map_err(|e| e.to_string())?;
    let cap_top = builder
        .add_face(
            geometry.surface.transformed(&shift),
            top_sense,
            top_loops,
            &t,
        )
        .map_err(|e| e.to_string())?;

    let mut faces = wall_faces;
    faces.push(cap_bottom);
    faces.push(cap_top);
    let mut built = finish(builder, faces);
    built.orientation = base.orientation;
    session.set_shape(&args[0], built);
    Ok(String::new())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::curves;
    use ocad_topo::Orientation;

    fn circle_wire(session: &mut Session, wire: &str, axis: [&str; 3], r: f64) {
        curves::circle(
            session,
            &[
                "c".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                axis[0].into(),
                axis[1].into(),
                axis[2].into(),
                format!("{r}"),
            ],
        )
        .unwrap();
        crate::shapes::mkedge(session, &["e".into(), "c".into()]).unwrap();
        crate::boptest::wire(session, &[wire.into(), "e".into()]).unwrap();
    }

    /// The corpus chain in miniature: circle wire -> reversed inner wire
    /// added as a hole -> the annulus face -> the prism tube (two walls
    /// then the caps), with the exploded face order matching the
    /// reference's (the outer wall first, the inner wall second).
    #[test]
    fn annulus_chain_builds_the_reference_order() {
        let mut s = Session::new();
        circle_wire(&mut s, "c1", ["0", "-1", "0"], 75.0);
        circle_wire(&mut s, "c2", ["0", "-1", "0"], 65.0);
        crate::orientation::orientation(&mut s, &["c2".into(), "R".into()]).unwrap();
        mkplane(&mut s, &["f1".into(), "c1".into(), "1".into()]).unwrap();
        add(&mut s, &["c2".into(), "f1".into()]).unwrap();

        // The face carries both loops; the added one is reversed.
        let f1 = s.shape("f1").unwrap();
        let loops = f1.topo().face_loops(ocad_topo::FaceId(0)).unwrap();
        assert_eq!(loops.len(), 2);
        assert!(
            loops[1].uses.iter().all(|u| u.sense == Sense::Reversed),
            "the hole loop composes the reversed flag"
        );

        prism(
            &mut s,
            &[
                "p1".into(),
                "f1".into(),
                "0".into(),
                "1000".into(),
                "0".into(),
            ],
        )
        .unwrap();
        let p1 = s.shape("p1").unwrap();
        // Two walls then the two caps (the reference merges the caps; the
        // corpus only consumes the walls).
        assert_eq!(p1.topo().len_faces(), 4);
        let faces = p1.solid_faces(ocad_topo::SolidId(0)).unwrap();
        // Face 1 (0-based) = the inner wall: the same identity the
        // corpus's `p1_2` names.
        for (slot, radius, label) in [(0usize, 75.0, "p1_1"), (1, 65.0, "p1_2")] {
            let wall = p1.face(faces[slot].face).unwrap();
            let Surface::Extrusion(extrusion) = &wall.surface else {
                panic!("prism walls carry extrusion surfaces");
            };
            let ocad_brep::Curve3::Circle(circle) = &extrusion.basis else {
                panic!("the wall's basis is the profile circle");
            };
            assert!(
                (circle.radius() - radius).abs() < 1e-9,
                "{label} is the r{radius} wall"
            );
        }
    }

    /// mkplane orients the plane so the wire runs counter-clockwise around
    /// the face normal, and refuses a non-wire or a bare arity.
    #[test]
    fn mkplane_orients_and_guards() {
        let mut s = Session::new();
        circle_wire(&mut s, "w", ["0", "0", "1"], 2.0);
        mkplane(&mut s, &["f".into(), "w".into(), "1".into()]).unwrap();
        let face = s.shape("f").unwrap();
        let geometry = face.face(ocad_topo::FaceId(0)).unwrap();
        let Surface::Plane(plane) = &geometry.surface else {
            panic!("a planar face carries a plane");
        };
        // The CCW area vector around the wire must agree with the plane
        // normal.
        let loop_ = face.topo().face_loops(ocad_topo::FaceId(0)).unwrap();
        let area = loop_area_vector(&face, &loop_[0]);
        assert!(area.dot(&plane.normal()) > 0.0);
        assert!(area.norm() > 12.0, "the r2 disc area is ~pi*4");

        // Guards: non-wire base, missing shape, wrong arity.
        assert!(mkplane(&mut s, &["x".into(), "c".into()]).is_err());
        assert!(mkplane(&mut s, &["f2".into(), "ghost".into()]).is_err());
        assert!(mkplane(&mut s, &["f3".into(), "w".into(), "1".into(), "x".into()]).is_err());
    }

    /// A reversed whole-shape base sweeps with flipped loop traversals.
    #[test]
    fn prism_flips_a_reversed_base() {
        let mut s = Session::new();
        circle_wire(&mut s, "w", ["1", "0", "0"], 1.0);
        mkplane(&mut s, &["f".into(), "w".into(), "1".into()]).unwrap();
        crate::orientation::orientation(&mut s, &["f".into(), "R".into()]).unwrap();
        prism(
            &mut s,
            &["p".into(), "f".into(), "0".into(), "0".into(), "5".into()],
        )
        .unwrap();
        let p = s.shape("p").unwrap();
        assert_eq!(p.orientation, Orientation::Reversed);
        assert_eq!(p.topo().len_faces(), 3, "one wall + two caps");
        // The wall's ring composes the reversed flag: its first use is
        // the reversed profile edge.
        let faces = p.solid_faces(ocad_topo::SolidId(0)).unwrap();
        let wall = p.topo().face_loops(faces[0].face).unwrap();
        assert_eq!(wall[0].uses[0].sense, Sense::Reversed);
    }
}
