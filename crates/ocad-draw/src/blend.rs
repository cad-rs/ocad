//! DRAW `blend` command: constant-radius fillet of straight edges.
//!
//! The corpus `blend result shape radius edge` form names straight edges
//! between planar faces. Equal-radius selections are routed to the exact
//! edge-blend engine, which rebuilds corners and mitres; single-edge
//! requests outside that engine's scope fall back to the right-angle
//! corner-block cut and fuse construction.

use nalgebra::{Matrix3, Vector3};

use ocad_brep::{Body, Curve3};
use ocad_modeling::{BoolError, BoolOp, boolean_with_builder};

use crate::bodies::{box_body, cylinder_body};
use crate::session::{Session, real};

fn find_target_edge(body: &Body, edge_shape: &Body) -> Option<ocad_topo::EdgeId> {
    let source = edge_shape.edge(ocad_topo::EdgeId(0)).ok()?;
    let source_range = source.range;
    let p0 = source.curve.point(source_range.0).ok()?;
    let p1 = source.curve.point(source_range.1).ok()?;
    let topo = body.topo();
    for i in 0..topo.len_edges() as u32 {
        let id = ocad_topo::EdgeId(i);
        let g = body.edge(id).ok()?;
        let (Ok(a), Ok(b)) = (g.curve.point(g.range.0), g.curve.point(g.range.1)) else {
            continue;
        };
        if ((a - p0).norm() <= 1.0e-6 && (b - p1).norm() <= 1.0e-6)
            || ((a - p1).norm() <= 1.0e-6 && (b - p0).norm() <= 1.0e-6)
        {
            return Some(id);
        }
    }
    None
}

fn face_center(body: &Body, face: ocad_topo::FaceId) -> Option<Vector3<f64>> {
    let topo = body.topo();
    let mut sum = Vector3::zeros();
    let mut count = 0usize;
    for lp in topo.face_loops(face)? {
        for use_ in &lp.uses {
            let g = body.edge(use_.edge).ok()?;
            for k in 0..=8 {
                let t = g.range.0 + (g.range.1 - g.range.0) * k as f64 / 8.0;
                if let Ok(p) = g.curve.point(t) {
                    sum += p.coords;
                    count += 1;
                }
            }
        }
    }
    (count > 0).then(|| sum / count as f64)
}

fn make_fillet(body: &Body, edge_shape: &Body, radius: f64) -> Result<Body, String> {
    if !(radius.is_finite() && radius > 0.0) {
        return Err("blend: invalid radius".to_string());
    }
    let edge = find_target_edge(body, edge_shape).ok_or("blend: edge not found in shape")?;
    let tol = crate::bodies::t();
    if let Ok(result) = ocad_modeling::fillet(body, &[edge], radius, &tol) {
        return Ok(result);
    }
    make_fillet_tool(body, edge, radius)
}

fn make_fillet_tool(body: &Body, edge: ocad_topo::EdgeId, radius: f64) -> Result<Body, String> {
    let geometry = body.edge(edge).map_err(|e| e.to_string())?;
    let Curve3::Line(line) = &geometry.curve else {
        return Err("blend: only straight edges are supported".to_string());
    };
    let p0 = line.point(geometry.range.0);
    let p1 = line.point(geometry.range.1);
    let length = (p1 - p0).norm();
    if length <= 1.0e-9 {
        return Err("blend: degenerate edge".to_string());
    }
    let t = (p1 - p0) / length;
    let topo = body.topo();
    let mut adjacent = Vec::new();
    for fi in 0..topo.len_faces() as u32 {
        let face = ocad_topo::FaceId(fi);
        if let Some(loops) = topo.face_loops(face) {
            if loops
                .iter()
                .any(|lp| lp.uses.iter().any(|u| u.edge == edge))
            {
                adjacent.push(face);
            }
        }
    }
    if adjacent.len() != 2 {
        return Err("blend: edge must join two faces".to_string());
    }
    let mut normals = Vec::new();
    let mut inward = Vec::new();
    for &face in &adjacent {
        let g = body.face(face).map_err(|e| e.to_string())?;
        let ocad_brep::Surface::Plane(pl) = &g.surface else {
            return Err("blend: only planar adjacent faces are supported".to_string());
        };
        let n = body.face_outward_normal(face, pl.normal());
        normals.push(n);
        let center = face_center(body, face).ok_or("blend: face center")?;
        let mid = 0.5 * (p0.coords + p1.coords);
        let raw = center - mid;
        let u = raw - t * raw.dot(&t);
        let un = u.norm();
        if un <= 1.0e-9 {
            return Err("blend: cannot determine face interior".to_string());
        }
        inward.push(u / un);
    }
    let n1 = normals[0];
    let n2 = normals[1];
    if n1.dot(&n2).abs() > 1.0e-6 {
        return Err("blend: only right-angle planar edges are supported".to_string());
    }
    let u1 = inward[0];
    let u2 = inward[1];
    if u1.dot(&u2).abs() > 1.0e-6 {
        return Err("blend: non-orthogonal face interior directions".to_string());
    }

    // Corner block [0, r] along both face interiors, full edge length.
    let mut axis_x = u2;
    let mut axis_y = u1;
    if axis_x.cross(&axis_y).dot(&t) < 0.0 {
        std::mem::swap(&mut axis_x, &mut axis_y);
    }
    let rotation = Matrix3::from_columns(&[axis_x, axis_y, t]);
    let local_block = box_body([0.0, 0.0, 0.0], [radius, radius, length]);
    let block_shift = ocad_math::Rigid3::new(rotation, p0.coords);
    let corner_block = ocad_build::transformed_body(&local_block, &block_shift);

    // Tangent cylinder: axis offset by r along both inward face directions.
    let center0 = p0 + radius * (u1 + u2);
    let x_dir = u2;
    let y_dir = t.cross(&x_dir).normalize();
    let cyl_rotation = Matrix3::from_columns(&[x_dir, y_dir, t]);
    let local_cyl = cylinder_body(0.0, 0.0, radius, 0.0, length);
    let cyl_shift = ocad_math::Rigid3::new(cyl_rotation, center0.coords);
    let cylinder = ocad_build::transformed_body(&local_cyl, &cyl_shift);

    let concavity = n2.dot(&u1);
    let other = n1.dot(&u2);
    let concave = concavity > 1.0e-6 && other > 1.0e-6;
    let tol = crate::bodies::t();
    let fused = if concave {
        // A reentrant corner adds the block region outside the tangent
        // cylinder: build the corner filler as block minus cylinder and
        // fuse it into the body.
        let filler = boolean_with_builder(BoolOp::Cut, &corner_block, &cylinder, &tol)
            .map_err(|e: BoolError| format!("blend: {e}"))?;
        boolean_with_builder(BoolOp::Fuse, body, &filler, &tol)
            .map_err(|e: BoolError| format!("blend: {e}"))?
    } else {
        let base = boolean_with_builder(BoolOp::Cut, body, &corner_block, &tol)
            .map_err(|e: BoolError| format!("blend: {e}"))?;
        boolean_with_builder(BoolOp::Fuse, &base, &cylinder, &tol)
            .map_err(|e: BoolError| format!("blend: {e}"))?
    };
    let options = ocad_healing::HealingOptions::new(tol);
    Ok(ocad_healing::unify_same_domain(&fused, &options)
        .map(|repair| repair.body)
        .unwrap_or(fused))
}

pub fn blend(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 4 {
        return Err("Syntax error".to_string());
    }
    let Some(target) = session.shape(&args[1]) else {
        return Err("Syntax error".to_string());
    };
    let mut selections = Vec::new();
    let mut i = 2usize;
    while i + 1 < args.len() {
        let radius = real(session, &args[i]).map_err(|_| "Syntax error".to_string())?;
        let edge_shape = session
            .shape(&args[i + 1])
            .filter(|shape| shape.topo().len_edges() > 0);
        selections.push((radius, edge_shape));
        i += 2;
    }
    if let Some((radius, _)) = selections.first() {
        let radius = *radius;
        let all_same = selections.iter().all(|(r, _)| *r == radius);
        let resolved: Option<Vec<ocad_topo::EdgeId>> = selections
            .iter()
            .map(|(_, shape)| {
                shape
                    .as_ref()
                    .and_then(|shape| find_target_edge(&target, shape))
            })
            .collect();
        if all_same && radius.is_finite() && radius > 0.0 {
            if let Some(edges) = resolved {
                if !edges.is_empty() {
                    let tol = crate::bodies::t();
                    if let Ok(result) = ocad_modeling::fillet(&target, &edges, radius, &tol) {
                        session.set_shape(&args[0], result);
                        return Ok(String::new());
                    }
                }
            }
        }
    }
    let mut result = target.clone();
    let mut applied = false;
    for (radius, edge_shape) in &selections {
        if let Some(edge_shape) = edge_shape {
            result = make_fillet(&result, edge_shape, *radius)?;
            applied = true;
        }
    }
    if !applied {
        return Err("blend: no edge to fillet".to_string());
    }
    session.set_shape(&args[0], result);
    Ok(String::new())
}
