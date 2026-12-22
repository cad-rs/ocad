//! Shape-inspection and extraction DRAW commands (the reference's shape
//! and geometry command families): `explode`, `mksurface`, `mkcurve`,
//! `mkedge`, the trimmed-surface cuts (`trimu`/`trimv`), the parameter
//! `bounds` query, the location strip, the analytic solid primitives
//! (`psphere`/`ptorus`), the extrusion-surface constructor, and the
//! viewer/profiling no-ops the corpus scripts expect.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface, TrimmedCurve3};
use ocad_topo::{EdgeId, FaceId, FaceUse, Loop, VertexId};

use crate::bodies::t;
use crate::session::{CarrierSurface, Session, real};

// ---------------------------------------------------------------------------
// Extraction: face/edge/vertex sub-bodies off the flat arena
// ---------------------------------------------------------------------------

/// One body holding only `face` of `body`, with its boundary vertices,
/// edges, loops and pcurves remapped into the extracted arena. No
/// shell/solid wrap — the drawable is the face itself.
pub(crate) fn face_body(body: &Body, face: FaceId) -> Result<Body, String> {
    let topo = body.topo();
    let geometry = body.face(face).map_err(|e| e.to_string())?.clone();
    let outer_loops = topo.face_loops(face).unwrap_or(&[]);
    let internal_loops = topo.face_internal_loops(face).unwrap_or(&[]);
    let mut used_edges = std::collections::BTreeSet::new();
    let mut used_vertices = std::collections::BTreeSet::new();
    for loop_ in outer_loops.iter().chain(internal_loops.iter()) {
        for use_ in &loop_.uses {
            used_edges.insert(use_.edge);
            if let Some(vertex) = topo.edge_start(use_.edge) {
                used_vertices.insert(vertex);
            }
            if let Some(vertex) = topo.edge_end(use_.edge) {
                used_vertices.insert(vertex);
            }
        }
    }
    let mut builder = ocad_build::BodyBuilder::new();
    let mut vertex_map = std::collections::BTreeMap::new();
    for vertex in used_vertices {
        let point = body.point(vertex).map_err(|e| e.to_string())?;
        vertex_map.insert(vertex, builder.add_vertex(point));
    }
    let mut edge_map = std::collections::BTreeMap::new();
    for edge in used_edges {
        let (Some(start), Some(end)) = (topo.edge_start(edge), topo.edge_end(edge)) else {
            return Err("edge without endpoints".to_string());
        };
        let geometry = body.edge(edge).map_err(|e| e.to_string())?.clone();
        let mapped_start = vertex_map[&start];
        let mapped_end = vertex_map[&end];
        let mapped = if geometry.degenerated {
            builder
                .add_degenerated_edge(mapped_start, &t())
                .map_err(|e| e.to_string())?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve,
                    geometry.range,
                    mapped_start,
                    mapped_end,
                    geometry.tolerance,
                )
                .map_err(|e| e.to_string())?
        };
        edge_map.insert(edge, mapped);
    }
    let remap_loop = |loop_: &Loop| -> Loop {
        Loop {
            uses: loop_
                .uses
                .iter()
                .filter_map(|use_| {
                    edge_map.get(&use_.edge).map(|&edge| ocad_topo::EdgeUse {
                        edge,
                        sense: use_.sense,
                    })
                })
                .collect(),
        }
    };
    let mapped_outer: Vec<Loop> = outer_loops.iter().map(remap_loop).collect();
    let mapped_internal: Vec<Loop> = internal_loops.iter().map(remap_loop).collect();
    let face_tolerance = ocad_math::Tolerances {
        linear: geometry.tolerance.max(t().linear),
        angular: t().angular,
    };
    let built = builder.add_face_unchecked(
        geometry.surface,
        geometry.sense,
        mapped_outer,
        &face_tolerance,
    );
    for loop_ in mapped_internal {
        builder
            .add_internal_loop(built, loop_)
            .map_err(|e| e.to_string())?;
    }
    let _ = builder.set_face_outer(built, geometry.outer);
    let _ = builder.set_face_window(built, geometry.window);
    for pcurve in &geometry.pcurves {
        if let Some(&edge) = edge_map.get(&pcurve.edge) {
            builder
                .add_face_pcurve_with_sense(
                    built,
                    edge,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(|e| e.to_string())?;
        }
    }
    Ok(builder.build())
}

/// One body holding only `edge` of `body` (with its endpoint vertices
/// first, so the ids remap).
pub(crate) fn edge_body(body: &Body, edge: EdgeId) -> Result<Body, String> {
    let topo = body.topo();
    let Some(start) = topo.edge_start(edge) else {
        return Err("edge without a start vertex".to_string());
    };
    let Some(end) = topo.edge_end(edge) else {
        return Err("edge without an end vertex".to_string());
    };
    let geometry = body.edge(edge).map_err(|e| e.to_string())?.clone();
    let mut b = ocad_build::BodyBuilder::new();
    b.add_vertex(body.point(start).map_err(|e| e.to_string())?);
    if end != start {
        b.add_vertex(body.point(end).map_err(|e| e.to_string())?);
    }
    // A closed edge passes its single vertex twice.
    let new_end = if end == start {
        VertexId(0)
    } else {
        VertexId(1)
    };
    if geometry.degenerated {
        b.add_degenerated_edge(VertexId(0), &t())
            .map_err(|e| e.to_string())?;
    } else {
        // External-data convention: store the window as read.
        b.add_edge_unchecked(
            geometry.curve,
            geometry.range,
            VertexId(0),
            new_end,
            geometry.tolerance,
        )
        .map_err(|e| e.to_string())?;
    }
    Ok(b.build())
}

/// One body holding only `vertex` of `body`.
pub(crate) fn vertex_body(body: &Body, vertex: VertexId) -> Result<Body, String> {
    let mut b = ocad_build::BodyBuilder::new();
    b.add_vertex(body.point(vertex).map_err(|e| e.to_string())?);
    Ok(b.build())
}

/// One body holding only `shell` of `body` (faces carried with their
/// shell-level sense, no solid wrapper).
pub(crate) fn shell_body(body: &Body, shell: ocad_topo::ShellId) -> Result<Body, String> {
    let topo = body.topo();
    let face_uses: Vec<FaceUse> = topo
        .shell_faces(shell)
        .ok_or("shell without faces")?
        .to_vec();
    let mut used_edges: std::collections::BTreeSet<EdgeId> = std::collections::BTreeSet::new();
    let mut used_vertices: std::collections::BTreeSet<VertexId> = std::collections::BTreeSet::new();
    for use_ in &face_uses {
        for lp in topo.face_loops(use_.face).unwrap_or(&[]) {
            for edge_use in &lp.uses {
                used_edges.insert(edge_use.edge);
                if let Some(v) = topo.edge_start(edge_use.edge) {
                    used_vertices.insert(v);
                }
                if let Some(v) = topo.edge_end(edge_use.edge) {
                    used_vertices.insert(v);
                }
            }
        }
    }
    let t = t();
    let mut b = ocad_build::BodyBuilder::new();
    let mut vmap: std::collections::BTreeMap<VertexId, VertexId> =
        std::collections::BTreeMap::new();
    for vid in used_vertices {
        let p = body.point(vid).map_err(|e| e.to_string())?;
        vmap.insert(vid, b.add_vertex(p));
    }
    let mut emap: std::collections::BTreeMap<EdgeId, EdgeId> = std::collections::BTreeMap::new();
    for eid in used_edges {
        let (Some(start), Some(end)) = (topo.edge_start(eid), topo.edge_end(eid)) else {
            return Err("edge without endpoints".to_string());
        };
        let geometry = body.edge(eid).map_err(|e| e.to_string())?.clone();
        let ns = vmap[&start];
        let ne = vmap[&end];
        let id = if geometry.degenerated {
            b.add_degenerated_edge(ns, &t).map_err(|e| e.to_string())?
        } else {
            b.add_edge_unchecked(geometry.curve, geometry.range, ns, ne, geometry.tolerance)
                .map_err(|e| e.to_string())?
        };
        emap.insert(eid, id);
    }
    let mut remapped_faces = Vec::with_capacity(face_uses.len());
    for use_ in &face_uses {
        let geometry = body.face(use_.face).map_err(|e| e.to_string())?.clone();
        let loops: Vec<Loop> = topo
            .face_loops(use_.face)
            .unwrap_or(&[])
            .iter()
            .map(|lp| Loop {
                uses: lp
                    .uses
                    .iter()
                    .filter_map(|edge_use| {
                        emap.get(&edge_use.edge).map(|&edge| ocad_topo::EdgeUse {
                            edge,
                            sense: edge_use.sense,
                        })
                    })
                    .collect(),
            })
            .collect();
        let face = b
            .add_face(geometry.surface, geometry.sense, loops, &t)
            .map_err(|e| e.to_string())?;
        let _ = b.set_face_window(face, geometry.window);
        let _ = b.set_face_outer(face, geometry.outer);
        for pcurve in &geometry.pcurves {
            if let Some(&edge) = emap.get(&pcurve.edge) {
                let _ = b.add_face_pcurve_with_sense(
                    face,
                    edge,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                );
            }
        }
        remapped_faces.push(FaceUse {
            face,
            sense: use_.sense,
        });
    }
    b.add_shell(remapped_faces, &t).map_err(|e| e.to_string())?;
    let mut out = b.build();
    out.orientation = body.orientation;
    Ok(out)
}

/// The children of one type letter: a `Vec` of (sub-body, count).
enum Exploded {
    Faces(Vec<FaceId>),
    Edges(Vec<EdgeId>),
    Vertices(Vec<VertexId>),
    Shells(Vec<ocad_topo::ShellId>),
    Solids(Vec<ocad_topo::SolidId>),
}

fn explode_kind(token: &str) -> Result<ExplodedKind, String> {
    let lower = token.to_ascii_lowercase();
    let bytes = lower.as_bytes();
    match bytes.first().copied().unwrap_or(0) {
        b'c' => match bytes.get(1).copied() {
            Some(b'd') => Ok(ExplodedKind::Compounds),
            Some(_) => Ok(ExplodedKind::CompSolids),
            None => Ok(ExplodedKind::CompSolids),
        },
        b's' => match bytes.get(1).copied() {
            Some(b'o') => Ok(ExplodedKind::Solids),
            Some(b'h') => Ok(ExplodedKind::Shells),
            _ => Err("Syntax error".to_string()),
        },
        b'f' => Ok(ExplodedKind::Faces),
        b'w' => Ok(ExplodedKind::Wires),
        b'e' => Ok(ExplodedKind::Edges),
        b'v' => Ok(ExplodedKind::Vertices),
        _ => Err("Syntax error".to_string()),
    }
}

#[derive(Clone, Copy)]
enum ExplodedKind {
    Compounds,
    CompSolids,
    Solids,
    Shells,
    Faces,
    Wires,
    Edges,
    Vertices,
}

fn kind_exploded(body: &Body, kind: ExplodedKind) -> Result<Exploded, String> {
    let topo = body.topo();
    let face_edges = || -> Vec<EdgeId> {
        if topo.len_faces() == 0 {
            return (0..topo.len_edges() as u32).map(EdgeId).collect();
        }
        let mut used = std::collections::BTreeSet::new();
        for face_index in 0..topo.len_faces() as u32 {
            let face = FaceId(face_index);
            for loop_ in topo
                .face_loops(face)
                .unwrap_or(&[])
                .iter()
                .chain(topo.face_internal_loops(face).unwrap_or(&[]).iter())
            {
                for use_ in &loop_.uses {
                    used.insert(use_.edge);
                }
            }
        }
        (0..topo.len_edges() as u32)
            .map(EdgeId)
            .filter(|edge| used.contains(edge))
            .collect()
    };
    let face_vertices = || -> Vec<VertexId> {
        let edges: Vec<EdgeId> = if topo.len_faces() > 0 {
            face_edges()
        } else if topo.len_edges() > 0 {
            (0..topo.len_edges() as u32).map(EdgeId).collect()
        } else {
            Vec::new()
        };
        if edges.is_empty() {
            return (0..topo.len_vertices() as u32).map(VertexId).collect();
        }
        let mut used = std::collections::BTreeSet::new();
        for edge in edges {
            if let Some(vertex) = topo.edge_start(edge) {
                used.insert(vertex);
            }
            if let Some(vertex) = topo.edge_end(edge) {
                used.insert(vertex);
            }
        }
        (0..topo.len_vertices() as u32)
            .map(VertexId)
            .filter(|vertex| used.contains(vertex))
            .collect()
    };
    match kind {
        ExplodedKind::Faces => Ok(Exploded::Faces(
            (0..topo.len_faces() as u32).map(FaceId).collect(),
        )),
        ExplodedKind::Edges => Ok(Exploded::Edges(face_edges())),
        ExplodedKind::Vertices => Ok(Exploded::Vertices(face_vertices())),
        ExplodedKind::Shells => Ok(Exploded::Shells(
            (0..topo.len_shells() as u32)
                .map(ocad_topo::ShellId)
                .collect(),
        )),
        ExplodedKind::Solids => Ok(Exploded::Solids(
            (0..topo.len_solids() as u32)
                .map(ocad_topo::SolidId)
                .collect(),
        )),
        ExplodedKind::Compounds | ExplodedKind::CompSolids | ExplodedKind::Wires => {
            Err("explode: no carrier for type".to_string())
        }
    }
}

/// `nexplode name [V|E|F]`: the reference sub-shape walk over the
/// requested type, sorted ascending by the linear-properties centre key
/// `X*999 + Y*99 + Z*0.9`, stored as `name_1..name_N`.
/// `encoderegularity shape [tolerance]`: records the face-to-face
/// continuity flags used by the reference topology metadata. ocad derives
/// smoothness from geometry at use sites, so validating the arguments is the
/// whole contract here.
pub fn encoderegularity(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() || args.len() > 2 {
        return Err("Syntax error".to_string());
    }
    if session.shape(&args[0]).is_none() {
        return Err("Syntax error".to_string());
    }
    Ok(String::new())
}

pub fn nexplode(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err("Syntax error".to_string());
    }
    let base = &args[0];
    let Some(body) = session.shape(base) else {
        return Ok(String::new());
    };
    let kind = match args[1]
        .as_bytes()
        .first()
        .copied()
        .unwrap_or(0)
        .to_ascii_uppercase()
    {
        b'F' => 2u8,
        b'E' => 1u8,
        b'V' => 0u8,
        _ => return Err("Syntax error".to_string()),
    };
    let linear_center = |curve: &Curve3, range: (f64, f64)| -> (Vector3<f64>, f64) {
        let n = 64usize;
        let h = (range.1 - range.0) / n as f64;
        let mut sum = Vector3::zeros();
        let mut len = 0.0f64;
        let mut weight = |t: f64, coef: f64| {
            if let (Ok(p), Ok(d)) = (curve.point(t), curve.derivative(t)) {
                let speed = d.norm();
                if speed.is_finite() {
                    sum += p.coords * (coef * speed);
                    len += coef * speed;
                }
            }
        };
        weight(range.0, 1.0);
        weight(range.1, 1.0);
        for i in 1..n {
            let coef = if i % 2 == 1 { 4.0 } else { 2.0 };
            weight(range.0 + h * i as f64, coef);
        }
        len *= h / 3.0;
        sum *= h / 3.0;
        if len > 1.0e-15 {
            (sum / len, len)
        } else {
            let mid = curve
                .point(0.5 * (range.0 + range.1))
                .unwrap_or_else(|_| Point3::origin());
            (mid.coords, 0.0)
        }
    };
    let mut found: Vec<(f64, Body)> = Vec::new();
    match kind {
        2 => {
            let topo = body.topo();
            for fi in 0..topo.len_faces() as u32 {
                let face = FaceId(fi);
                let mut centre = Vector3::zeros();
                let mut total = 0.0f64;
                if let Some(loops) = topo.face_loops(face) {
                    for lp in loops {
                        for use_ in &lp.uses {
                            if let Ok(g) = body.edge(use_.edge) {
                                let (c, l) = linear_center(&g.curve, g.range);
                                centre += c * l;
                                total += l;
                            }
                        }
                    }
                }
                let centre = if total > 1.0e-15 {
                    centre / total
                } else {
                    Vector3::zeros()
                };
                let sub = face_body(&body, face)?;
                let key = centre.x * 999.0 + centre.y * 99.0 + centre.z * 0.9;
                found.push((key, sub));
            }
        }
        1 => {
            let topo = body.topo();
            for ei in 0..topo.len_edges() as u32 {
                let edge = EdgeId(ei);
                let (centre, _) = match body.edge(edge) {
                    Ok(g) => linear_center(&g.curve, g.range),
                    Err(_) => (Vector3::zeros(), 0.0),
                };
                let sub = edge_body(&body, edge)?;
                let key = centre.x * 999.0 + centre.y * 99.0 + centre.z * 0.9;
                found.push((key, sub));
            }
        }
        _ => {
            let topo = body.topo();
            for vi in 0..topo.len_vertices() as u32 {
                let vertex = VertexId(vi);
                let p = body.point(vertex).map_err(|e| e.to_string())?;
                let sub = vertex_body(&body, vertex)?;
                let key = p.x * 999.0 + p.y * 99.0 + p.z * 0.9;
                found.push((key, sub));
            }
        }
    }
    // Linear properties of a face include its boundary edges; for edges and
    // vertices the same key reduces to the point centre.
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut names = Vec::with_capacity(found.len());
    for (i, (_, sub)) in found.into_iter().enumerate() {
        let name = format!("{base}_{}", i + 1);
        session.set_shape(&name, sub);
        names.push(name);
    }
    Ok(names.join(" "))
}

/// `explode name [Cd/C/So/Sh/F/W/E/V]`: stores the children as
/// `name_1`, `name_2`, ... and returns the names (the reference's
/// list-append convention, which the corpus captures with `set`).
pub fn explode(session: &mut Session, args: &[String]) -> Result<String, String> {
    let (name, letter) = match args.len() {
        1 => (args[0].clone(), None),
        2 => (args[0].clone(), Some(args[1].clone())),
        _ => return Err("explode: wrong number of arguments".to_string()),
    };
    let Some(body) = session.shape(&name) else {
        return Err(format!("{name} is not a shape"));
    };
    // The untyped form on a restored compound reproduces the reference's
    // direct-child iteration (a compound of a solid and a free wire keeps
    // both); other shapes walk the body's highest stored level down.
    if letter.is_none() {
        if let Some(children) = session.shape_children(&name) {
            let mut names = Vec::with_capacity(children.len());
            for (k, child) in children.into_iter().enumerate() {
                let child_name = format!("{name}_{}", k + 1);
                session.set_shape(&child_name, child);
                names.push(child_name);
            }
            return Ok(names.join(" "));
        }
    }
    let exploded = if let Some(token) = letter {
        kind_exploded(&body, explode_kind(&token)?)?
    } else {
        let topo = body.topo();
        if topo.len_solids() > 0 {
            kind_exploded(&body, ExplodedKind::Solids)?
        } else if topo.len_shells() > 0 {
            kind_exploded(&body, ExplodedKind::Shells)?
        } else if topo.len_faces() > 0 {
            kind_exploded(&body, ExplodedKind::Faces)?
        } else {
            kind_exploded(&body, ExplodedKind::Edges)?
        }
    };
    let mut names = Vec::new();
    let mut store = |sub: Body, k: usize, names: &mut Vec<String>| {
        let child = format!("{name}_{}", k + 1);
        session.set_shape(&child, sub);
        names.push(child);
    };
    match exploded {
        Exploded::Faces(list) => {
            for (k, f) in list.iter().enumerate() {
                store(face_body(&body, *f)?, k, &mut names);
            }
        }
        Exploded::Edges(list) => {
            for (k, e) in list.iter().enumerate() {
                store(edge_body(&body, *e)?, k, &mut names);
            }
        }
        Exploded::Vertices(list) => {
            for (k, v) in list.iter().enumerate() {
                store(vertex_body(&body, *v)?, k, &mut names);
            }
        }
        Exploded::Shells(list) => {
            for (k, sh) in list.iter().enumerate() {
                store(shell_body(&body, *sh)?, k, &mut names);
            }
        }
        Exploded::Solids(list) => {
            for (k, so) in list.iter().enumerate() {
                store(body.clone(), k, &mut names);
                let _ = so;
            }
        }
    }
    Ok(names.join(" "))
}

/// `mksurface surfacename facename`: the face's carried surface as a
/// carrier.
pub fn mksurface(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Err("mksurface: need result and face".to_string());
    }
    let Some(body) = session.shape(&args[1]) else {
        return Err(format!("{} is not a shape", args[1]));
    };
    if body.topo().len_faces() < 1 {
        return Err(format!("{} carries no face", args[1]));
    }
    let geometry = body.face(FaceId(0)).map_err(|e| e.to_string())?.clone();
    session.set_surface(
        &args[0],
        CarrierSurface {
            surface: geometry.surface,
            window: None,
            face_window: false,
        },
    );
    Ok(String::new())
}

/// `mkcurve curvename edgename`: the edge's 3D curve, trimmed to its
/// stored range.
pub fn mkcurve(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Err("mkcurve: need result and edge".to_string());
    }
    let Some(body) = session.shape(&args[1]) else {
        return Err(format!("{} is not a shape", args[1]));
    };
    if body.topo().len_edges() < 1 {
        return Err(format!("{} carries no edge", args[1]));
    }
    let geometry = body.edge(EdgeId(0)).map_err(|e| e.to_string())?.clone();
    if geometry.degenerated {
        return Err(format!("{} is degenerated", args[1]));
    }
    let curve = Curve3::Trimmed(Box::new(TrimmedCurve3 {
        basis: geometry.curve,
        u1: geometry.range.0,
        u2: geometry.range.1,
        sense: true,
    }));
    session.set_curve(&args[0], curve);
    Ok(String::new())
}

/// `mkedge edgename curve [first last]`: an edge over the carrier with
/// vertices synthesized at the window ends.
pub fn mkedge(session: &mut Session, args: &[String]) -> Result<String, String> {
    let (name, curve_name, range) = match args.len() {
        2 => (args[0].clone(), args[1].clone(), None),
        4 => {
            let f = crate::session::real(session, &args[2])?;
            let l = crate::session::real(session, &args[3])?;
            (args[0].clone(), args[1].clone(), Some((f, l)))
        }
        _ => return Err("mkedge: need result, curve, [first, last]".to_string()),
    };
    let Some(curve) = session.curve(&curve_name) else {
        return Err(format!("{curve_name} is not a curve"));
    };
    let domain = curve.domain();
    let (f, l) = range.unwrap_or(domain);
    let t = t();
    let mut b = ocad_build::BodyBuilder::new();
    let start = b.add_vertex(curve.point(f).unwrap_or_default());
    // A closed window (both ends at the same point) shares its extremity
    // vertex (the reference's closed-edge form: one vertex, both ends).
    let p_start = curve.point(f).unwrap_or_default();
    let p_end = curve.point(l).unwrap_or_default();
    let closed = (p_start - p_end).norm() <= t.linear;
    let end = if closed { start } else { b.add_vertex(p_end) };
    // External-data convention: the window is stored as given (the
    // reference's builder accepts the file as stored).
    b.add_edge_unchecked(curve.clone(), (f, l), start, end, t.linear)
        .map_err(|e| format!("mkedge: {e}"))?;
    session.set_shape(&name, b.build());
    Ok(String::new())
}

/// `trimu result name u1 u2 [sense]`: cut the u window.
pub fn trimu(session: &mut Session, args: &[String]) -> Result<String, String> {
    trim_surface(session, args, true)
}

/// `trimv result name v1 v2 [sense]`: cut the v window.
pub fn trimv(session: &mut Session, args: &[String]) -> Result<String, String> {
    trim_surface(session, args, false)
}

fn trim_surface(
    session: &mut Session,
    args: &[String],
    direction_u: bool,
) -> Result<String, String> {
    if args.len() < 4 || args.len() > 5 {
        return Err("trim: need result, name, u1, u2, [sense]".to_string());
    }
    let Some(carrier) = session.surface(&args[1]) else {
        return Err(format!("{} is not a surface", args[1]));
    };
    let u1 = crate::session::real(session, &args[2])?;
    let u2 = crate::session::real(session, &args[3])?;
    let base = carrier.bounds();
    let window = if direction_u {
        (u1, u2, base.2, base.3)
    } else {
        let (v1, v2) = match &carrier.surface {
            ocad_brep::Surface::Cone(c) => {
                // The command's V is the reference cone parameter; this
                // carrier's axial v maps as v_zero + cos(semi_angle) * V.
                let scale = ocad_math::deterministic::cos(c.semi_angle());
                (c.v_zero() + scale * u1, c.v_zero() + scale * u2)
            }
            _ => (u1, u2),
        };
        (base.0, base.1, v1, v2)
    };
    session.set_surface(
        &args[0],
        CarrierSurface {
            surface: carrier.surface,
            window: Some(window),
            face_window: false,
        },
    );
    Ok(String::new())
}

/// `pcurve [name edge] face`: exports a face's edge pcurves as 2D
/// drawables (`face_i` over the face's edges in wire order). A stored face
/// pcurve wins; a restored face without attached pcurves projects the
/// edge's 3D curve onto the carried surface.
pub fn pcurve(session: &mut Session, args: &[String]) -> Result<String, String> {
    let filtered: Vec<String> = args
        .iter()
        .filter(|a| !a.eq_ignore_ascii_case("-mute"))
        .cloned()
        .collect();
    let args = filtered.as_slice();
    let n = args.len() + 1;
    if n == 2 {
        let face_name = &args[0];
        let Some(body) = session.shape(face_name) else {
            return Err(String::new());
        };
        let face = FaceId(0);
        let Ok(geometry) = body.face(face) else {
            return Err(String::new());
        };
        let surface = geometry.surface.clone();
        let edges: Vec<EdgeId> = body
            .topo()
            .face_loops(face)
            .unwrap_or(&[])
            .iter()
            .flat_map(|l| l.uses.iter().map(|u| u.edge))
            .collect();
        let mut out = String::new();
        for (i, edge) in edges.into_iter().enumerate() {
            let index = i + 1;
            let curve = if let Some(pc) = body.face_pcurve(face, edge) {
                Some(pc.curve.clone())
            } else if let Ok(eg) = body.edge(edge) {
                if eg.degenerated {
                    None
                } else {
                    crate::project::pcurve_over_range(&surface, &eg.curve, eg.range)
                }
            } else {
                None
            };
            match curve {
                Some(curve) => session.set_curve2d(&format!("{face_name}_{index}"), curve),
                None => out.push_str(&format!("Error: Edge {index} does not have pcurve\n")),
            }
        }
        Ok(out)
    } else if n >= 4 {
        let result = &args[0];
        let edge_name = &args[1];
        let face_name = &args[2];
        let Some(edge_body) = session.shape(edge_name) else {
            return Err(String::new());
        };
        let Some(face_body) = session.shape(face_name) else {
            return Err(String::new());
        };
        let face = FaceId(0);
        let Ok(face_geometry) = face_body.face(face) else {
            return Err(String::new());
        };
        let surface = face_geometry.surface.clone();
        let edge = EdgeId(0);
        let curve = if let Some(pc) = face_body.face_pcurve(face, edge) {
            Some(pc.curve.clone())
        } else if let Ok(eg) = edge_body.edge(edge) {
            if eg.degenerated {
                None
            } else {
                crate::project::pcurve_over_range(&surface, &eg.curve, eg.range)
            }
        } else {
            None
        };
        let Some(curve) = curve else {
            return Ok("Error: Edge 1 does not have pcurve\n".to_string());
        };
        session.set_curve2d(result, curve);
        Ok(String::new())
    } else {
        Err(String::new())
    }
}

/// `bounds name outU1 outU2 [outV1 outV2]`: the carrier's parameter
/// domain stored into DRAW number variables.
pub fn bounds(session: &mut Session, args: &[String]) -> Result<String, String> {
    match args.len() {
        3 => {
            let (lo, hi) = if let Some(curve) = session.curve(&args[0]) {
                curve.domain()
            } else if let Some(curve2d) = session.curve2d(&args[0]) {
                curve2d.domain()
            } else {
                return Err(format!("{} is not a curve", args[0]));
            };
            session.set_num(&args[1], lo);
            session.set_num(&args[2], hi);
        }
        5 => {
            let Some(carrier) = session.surface(&args[0]) else {
                return Err(format!("{} is not a surface", args[0]));
            };
            let (u1, u2, v1, v2) = carrier.bounds();
            session.set_num(&args[1], u1);
            session.set_num(&args[2], u2);
            session.set_num(&args[3], v1);
            session.set_num(&args[4], v2);
        }
        _ => return Err("bounds: need name and output variables".to_string()),
    }
    Ok(String::new())
}

/// `removeloc result shape [level]`: our bodies carry no locations (the
/// reader bakes them at load), so the strip is the identity.
pub fn removeloc(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err("removeloc: need result and shape".to_string());
    }
    let Some(body) = session.shape(&args[1]) else {
        return Err(format!("{} is not a shape", args[1]));
    };
    session.set_shape(&args[0], body);
    Ok(String::new())
}

/// `extsurf name curvename dx dy dz`: the linear-extrusion carrier over
/// the curve.
pub fn extsurf(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 5 {
        return Err("extsurf: need result, curve, direction".to_string());
    }
    let Some(curve) = session.curve(&args[1]) else {
        return Err(format!("{} is not a curve", args[1]));
    };
    let d = crate::session::triple_at(session, args, 2)?;
    let dir = nalgebra::Vector3::new(d[0], d[1], d[2]);
    let norm = dir.norm();
    if !norm.is_finite() || norm <= 1e-12 {
        return Err("extsurf: zero direction".to_string());
    }
    let extrusion = ocad_brep::ExtrusionSurface {
        basis: curve,
        dir: dir / norm,
    };
    session.set_surface(
        &args[0],
        CarrierSurface {
            surface: Surface::Extrusion(extrusion),
            window: None,
            face_window: false,
        },
    );
    Ok(String::new())
}

/// The placement frame of an optional plane argument and the numeric
/// argument offset after the name.
fn placement_frame(session: &Session, args: &[String]) -> (Option<ocad_geom::Plane>, usize) {
    let plane = args.get(1).and_then(|name| {
        session
            .surface(name)
            .and_then(|carrier| match &carrier.surface {
                Surface::Plane(plane) => Some(plane.clone()),
                _ => None,
            })
    });
    let offset = if plane.is_some() { 2 } else { 1 };
    (plane, offset)
}

fn placed_on_plane(body: Body, plane: Option<&ocad_geom::Plane>) -> Body {
    let Some(plane) = plane else {
        return body;
    };
    let translation = nalgebra::Matrix3::identity();
    let shift = ocad_math::Rigid3::new(translation, plane.origin().coords);
    ocad_build::transformed_body(&body, &shift)
}

fn axes_of(
    plane: Option<&ocad_geom::Plane>,
) -> (
    nalgebra::Vector3<f64>,
    nalgebra::Vector3<f64>,
    nalgebra::Vector3<f64>,
) {
    match plane {
        Some(plane) => (plane.u_dir(), plane.v_dir(), plane.normal()),
        None => (
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
            nalgebra::Vector3::new(0.0, 0.0, 1.0),
        ),
    }
}

fn degrees_to_radians(degrees: f64) -> f64 {
    degrees * std::f64::consts::PI / 180.0
}

/// `psphere name [plane] R [angle1 angle2] [angle]`: the sphere primitive
/// in its full, meridian-segment, revolution-wedge and combined forms.
pub fn psphere(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 || args.len() > 6 {
        return Err("Syntax error".to_string());
    }
    let (plane, base) = placement_frame(session, args);
    let count = args.len();
    let pi = std::f64::consts::FRAC_PI_2;
    let tau = std::f64::consts::TAU;
    let (radius, vmin, vmax, angle, axes, no_flip) = match count {
        2 => (real(session, &args[1])?, -pi, pi, tau, axes_of(None), true),
        3 => {
            if plane.is_some() {
                (
                    real(session, &args[2])?,
                    -pi,
                    pi,
                    tau,
                    axes_of(plane.as_ref()),
                    true,
                )
            } else {
                let angle = degrees_to_radians(real(session, &args[2])?);
                let (x, y, z) = axes_of(None);
                let axes = if angle < 0.0 { (x, -y, -z) } else { (x, y, z) };
                (real(session, &args[1])?, -pi, pi, angle.abs(), axes, true)
            }
        }
        4 => {
            if plane.is_some() {
                (
                    real(session, &args[2])?,
                    -pi,
                    pi,
                    degrees_to_radians(real(session, &args[3])?),
                    axes_of(plane.as_ref()),
                    true,
                )
            } else {
                (
                    real(session, &args[1])?,
                    degrees_to_radians(real(session, &args[2])?),
                    degrees_to_radians(real(session, &args[3])?),
                    tau,
                    axes_of(None),
                    true,
                )
            }
        }
        5 => {
            if plane.is_some() {
                (
                    real(session, &args[2])?,
                    degrees_to_radians(real(session, &args[3])?),
                    degrees_to_radians(real(session, &args[4])?),
                    tau,
                    axes_of(plane.as_ref()),
                    true,
                )
            } else {
                (
                    real(session, &args[1])?,
                    degrees_to_radians(real(session, &args[2])?),
                    degrees_to_radians(real(session, &args[3])?),
                    degrees_to_radians(real(session, &args[4])?),
                    axes_of(None),
                    true,
                )
            }
        }
        _ => {
            if plane.is_none() {
                return Err("Syntax error".to_string());
            }
            (
                real(session, &args[2])?,
                degrees_to_radians(real(session, &args[3])?),
                degrees_to_radians(real(session, &args[4])?),
                degrees_to_radians(real(session, &args[5])?),
                axes_of(plane.as_ref()),
                true,
            )
        }
    };
    let _ = (base, no_flip);
    let body = crate::revolved_body::sphere_form_body(radius, vmin, vmax, angle, axes)?;
    session.set_shape(&args[0], placed_on_plane(body, plane.as_ref()));
    Ok(String::new())
}

/// `ptorus name [plane] R1 R2 [angle1 angle2] [angle]`: the torus primitive
/// in its full, meridian-segment, revolution-wedge and combined forms.
pub fn ptorus(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 3 || args.len() > 7 {
        return Err("Syntax error".to_string());
    }
    let (plane, base) = placement_frame(session, args);
    if plane.is_none() && base != 1 {
        return Err("Syntax error".to_string());
    }
    let major = real(session, &args[base])?;
    let minor = real(session, &args[base + 1])?;
    if !major.is_finite() || !minor.is_finite() || major <= 0.0 || minor <= 0.0 {
        return Err("ptorus: radii must be positive".to_string());
    }
    let tau = std::f64::consts::TAU;
    let count = args.len();
    let (vmin, vmax, angle) = match (count, base) {
        (3, 1) => (0.0, tau, tau),
        (4, 1) => (0.0, tau, degrees_to_radians(real(session, &args[3])?)),
        (4, 2) => (0.0, tau, tau),
        (5, 1) => (
            degrees_to_radians(real(session, &args[3])?),
            degrees_to_radians(real(session, &args[4])?),
            tau,
        ),
        (5, 2) => (0.0, tau, degrees_to_radians(real(session, &args[4])?)),
        (6, 1) => (
            degrees_to_radians(real(session, &args[3])?),
            degrees_to_radians(real(session, &args[4])?),
            degrees_to_radians(real(session, &args[5])?),
        ),
        (6, 2) => (
            degrees_to_radians(real(session, &args[4])?),
            degrees_to_radians(real(session, &args[5])?),
            tau,
        ),
        (7, 2) => (
            degrees_to_radians(real(session, &args[4])?),
            degrees_to_radians(real(session, &args[5])?),
            degrees_to_radians(real(session, &args[6])?),
        ),
        _ => return Err("Syntax error".to_string()),
    };
    let body = crate::revolved_body::torus_form_body(
        major,
        minor,
        vmin,
        vmax,
        angle,
        axes_of(plane.as_ref()),
    )?;
    session.set_shape(&args[0], placed_on_plane(body, plane.as_ref()));
    Ok(String::new())
}

/// Viewer/profile state the corpus scripts toggle: carried as a no-op
/// (the ocad runtime renders nothing and profiles nothing).
pub fn noop(_session: &mut Session, _args: &[String]) -> Result<String, String> {
    Ok(String::new())
}

/// `brestore`: the same file-restore dispatch under the binary-name
/// convention (ASCII containers fall through identically).
pub fn brestore(session: &mut Session, args: &[String]) -> Result<String, String> {
    crate::restore::restore(session, args)
}

/// `settolerance shape [v|e|w|f|a] mode value`: limits the shape's entity
/// tolerances as the reference tolerance pass does.
pub fn settolerance(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err(
            "myshape val   : forces tolerances at <val>\n             myshape < max : sets maximum tolerance to <max>\n             myshape > min : sets minimum tolerance to <min>\n             myshape min max : bounds tolerances between <min> and <max>\n             myshape mode=v-e-f other args : idem but only on vertex-edge-face\n"
                .to_string(),
        );
    }
    let name = &args[0];
    let Some(mut shape) = session.shape(name) else {
        return Ok(format!("Shape unknown : {name}\n"));
    };
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum LimitKind {
        Vertex,
        Edge,
        Wire,
        Face,
        All,
    }
    let mut kind = LimitKind::All;
    let mut premarg = 1usize;
    match args[1].as_str() {
        "v" => {
            kind = LimitKind::Vertex;
            premarg = 2;
        }
        "e" => {
            kind = LimitKind::Edge;
            premarg = 2;
        }
        "w" => {
            kind = LimitKind::Wire;
            premarg = 2;
        }
        "f" => {
            kind = LimitKind::Face;
            premarg = 2;
        }
        "a" => {
            kind = LimitKind::All;
            premarg = 2;
        }
        _ => {}
    }
    let mut read = |index: usize| -> Result<f64, String> {
        let text = args.get(index).ok_or("Syntax error")?;
        real(session, text)
    };
    let mode = args.get(premarg).map(String::as_str).unwrap_or("");
    let (tmin, tmax);
    match mode {
        "=" => {
            tmin = read(args.len() - 1)?;
            tmax = tmin;
        }
        "<" => {
            tmin = 0.0;
            tmax = read(args.len() - 1)?;
        }
        ">" => {
            tmin = read(args.len() - 1)?;
            tmax = 0.0;
        }
        _ => {
            tmin = read(premarg)?;
            tmax = read(args.len() - 1)?;
        }
    }
    let fmt = crate::props::occt_double_17;
    let message = if args.len() == premarg + 1 || tmin == tmax {
        format!("Setting Tolerance to {}\n", fmt(tmin))
    } else if tmax < tmin {
        format!("Minimum Tolerance to {}\n", fmt(tmin))
    } else if tmin <= 0.0 {
        format!("Maximum Tolerance to {}\n", fmt(tmax))
    } else {
        format!(
            "Tolerance Limited between {} and {}\n",
            fmt(tmin),
            fmt(tmax)
        )
    };
    if tmin >= 0.0 {
        let iamax = tmax >= tmin;
        let adjust = |prec: f64| -> f64 {
            if iamax && prec > tmax {
                tmax
            } else if prec < tmin {
                tmin
            } else {
                prec
            }
        };
        let limit_vertices = |body: &mut Body| {
            for index in 0..body.topo().len_vertices() as u32 {
                let vertex = VertexId(index);
                if let Ok(prec) = body.vertex_tolerance(vertex) {
                    let updated = adjust(prec);
                    if updated != prec {
                        let _ = body.set_vertex_tolerance(vertex, updated);
                    }
                }
            }
        };
        let limit_edges = |body: &mut Body| {
            for index in 0..body.topo().len_edges() as u32 {
                let edge = EdgeId(index);
                if let Ok(geometry) = body.edge(edge) {
                    let prec = geometry.tolerance;
                    let updated = adjust(prec);
                    if updated != prec {
                        let _ = body.set_edge_tolerance(edge, updated);
                    }
                }
            }
        };
        let limit_faces = |body: &mut Body| {
            for index in 0..body.topo().len_faces() as u32 {
                let face = FaceId(index);
                if let Ok(geometry) = body.face(face) {
                    let prec = geometry.tolerance;
                    let updated = adjust(prec);
                    if updated != prec {
                        let _ = body.set_face_tolerance(face, updated);
                    }
                }
            }
        };
        match kind {
            LimitKind::Vertex => limit_vertices(&mut shape),
            LimitKind::Edge => limit_edges(&mut shape),
            LimitKind::Wire => {
                limit_edges(&mut shape);
                limit_vertices(&mut shape);
            }
            LimitKind::Face => limit_faces(&mut shape),
            LimitKind::All => {
                limit_vertices(&mut shape);
                limit_edges(&mut shape);
                limit_faces(&mut shape);
            }
        }
    }
    session.set_shape(name, shape);
    Ok(message)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::bodies::cylinder_body;
    use nalgebra::Point3;
    use ocad_geom::Line3;

    /// `explode b f` on the box: six one-face bodies stored as b_1..b_6,
    /// the names returned space-joined (the list-append convention).
    #[test]
    fn explode_faces_names_and_stores_the_children() {
        let mut s = Session::new();
        s.set_shape(
            "b",
            crate::bodies::box_body([0.0, 0.0, 0.0], [2.0, 3.0, 4.0]),
        );
        let out = explode(&mut s, &["b".into(), "f".into()]).unwrap();
        let names: Vec<&str> = out.split(' ').collect();
        assert_eq!(names.len(), 6, "names {out}");
        for (k, n) in names.iter().enumerate() {
            assert_eq!(*n, format!("b_{}", k + 1));
            let body = s.shape(n).unwrap();
            assert_eq!(body.topo().len_faces(), 1, "{n} carries one face");
        }
    }

    /// The untyped explode on a compound-of-edges-like body (edges only)
    /// walks down to the edge level: two edge bodies.
    #[test]
    fn untyped_explode_walks_to_the_deepest_level() {
        let mut s = Session::new();
        let two_edges = {
            let mut b = ocad_build::BodyBuilder::new();
            let (pa, pc, pd, pe) = (
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
                Point3::new(1.0, 1.0, 0.0),
            );
            let a = b.add_vertex(pa);
            let c = b.add_vertex(pc);
            let d = b.add_vertex(pd);
            let e = b.add_vertex(pe);
            let curve = |from: Point3<f64>, to: Point3<f64>| {
                let dir = to - from;
                Curve3::Line(Line3::try_new(from, dir).unwrap())
            };
            b.add_edge(curve(pa, pc), (0.0, 1.0), a, c, &t()).unwrap();
            b.add_edge(curve(pd, pe), (0.0, 1.0), d, e, &t()).unwrap();
            b.build()
        };
        s.set_shape("a", two_edges);
        let out = explode(&mut s, &["a".into()]).unwrap();
        let names: Vec<&str> = out.split(' ').collect();
        assert_eq!(names.len(), 2);
        for n in names {
            assert_eq!(s.shape(n).unwrap().topo().len_edges(), 1);
        }
    }

    /// `mksurface` + `mkcurve` round trips: the surface carrier and the
    /// trimmed curve come back from the sub-bodies.
    #[test]
    fn mksurface_and_mkcurve_extract_the_geometry() {
        let mut s = Session::new();
        let body = cylinder_body(0.0, 0.0, 5.0, 0.0, 10.0);
        s.set_shape("w", body);
        mksurface(&mut s, &["surf".into(), "w".into()]).unwrap();
        let carrier = s.surface("surf").unwrap();
        assert!(matches!(carrier.surface, Surface::Cylinder(_)));
        // The analytic surface's NATURAL bounds: infinite along the axis
        // (the reference mksurface keeps the bare surface; the face's
        // loops carry the trim, not the surface payload).
        assert_eq!(
            carrier.bounds(),
            (0.0, std::f64::consts::TAU, f64::NEG_INFINITY, f64::INFINITY)
        );
        explode(&mut s, &["w".into(), "e".into()]).unwrap();
        // The full rim circles explode to trimmed curves over (0, 2 pi).
        let mut saw_full_rim = false;
        for k in 1..=12 {
            let name = format!("w_{k}");
            if s.shape(&name).is_none() {
                break;
            }
            if mkcurve(&mut s, &["c".into(), name.clone()]).is_err() {
                continue;
            }
            let Some(curve) = s.curve("c") else {
                continue;
            };
            if curve.domain() == (0.0, std::f64::consts::TAU) {
                saw_full_rim = true;
                break;
            }
        }
        assert!(
            saw_full_rim,
            "no exploded edge carries the (0, 2 pi) rim window"
        );
    }

    /// `mkedge` from a stored curve with an explicit window: vertices
    /// land on the window ends.
    #[test]
    fn mkedge_builds_an_edge_over_the_window() {
        let mut s = Session::new();
        let line = Curve3::Line(
            Line3::try_new(
                Point3::new(0.0, 0.0, 0.0),
                nalgebra::Vector3::new(1.0, 0.0, 0.0),
            )
            .unwrap(),
        );
        s.set_curve("ln", line);
        mkedge(&mut s, &["e".into(), "ln".into(), "2".into(), "5".into()]).unwrap();
        let body = s.shape("e").unwrap();
        assert_eq!(body.topo().len_edges(), 1);
        let geometry = body.edge(EdgeId(0)).unwrap();
        assert_eq!(geometry.range, (2.0, 5.0));
    }

    /// `trimv` cuts the v window; the u window stays the carrier's.
    #[test]
    fn trim_cut_keeps_the_other_direction() {
        let mut s = Session::new();
        s.set_shape("w", cylinder_body(0.0, 0.0, 5.0, 0.0, 10.0));
        mksurface(&mut s, &["surf".into(), "w".into()]).unwrap();
        trimv(
            &mut s,
            &["cut".into(), "surf".into(), "2".into(), "7".into()],
        )
        .unwrap();
        let carrier = s.surface("cut").unwrap();
        assert_eq!(carrier.bounds(), (0.0, std::f64::consts::TAU, 2.0, 7.0));
        trimu(
            &mut s,
            &["cutu".into(), "surf".into(), "0.5".into(), "2.5".into()],
        )
        .unwrap();
        let carrier = s.surface("cutu").unwrap();
        assert_eq!(
            carrier.bounds(),
            (0.5, 2.5, f64::NEG_INFINITY, f64::INFINITY)
        );
    }

    /// `bounds` stores the surface domain into the number variables.
    #[test]
    fn bounds_stores_numbers() {
        let mut s = Session::new();
        s.set_shape("w", cylinder_body(0.0, 0.0, 5.0, 0.0, 10.0));
        mksurface(&mut s, &["surf".into(), "w".into()]).unwrap();
        bounds(
            &mut s,
            &[
                "surf".into(),
                "u1".into(),
                "u2".into(),
                "v1".into(),
                "v2".into(),
            ],
        )
        .unwrap();
        assert_eq!(s.num("u1"), Some(0.0));
        assert_eq!(s.num("u2"), Some(std::f64::consts::TAU));
        assert_eq!(s.num("v2"), Some(f64::INFINITY));
    }

    /// `removeloc` copies the shape (our bodies carry no locations).
    #[test]
    fn removeloc_copies_the_body() {
        let mut s = Session::new();
        s.set_shape("a", cylinder_body(0.0, 0.0, 5.0, 0.0, 10.0));
        removeloc(&mut s, &["b".into(), "a".into()]).unwrap();
        assert!(s.shape("b").is_some());
    }

    /// `extsurf` builds the extrusion carrier over the stored curve.
    #[test]
    fn extsurf_carries_the_extrusion() {
        let mut s = Session::new();
        s.set_curve(
            "ln",
            Curve3::Line(
                Line3::try_new(
                    Point3::new(0.0, 0.0, 0.0),
                    nalgebra::Vector3::new(1.0, 0.0, 0.0),
                )
                .unwrap(),
            ),
        );
        extsurf(
            &mut s,
            &["es".into(), "ln".into(), "0".into(), "0".into(), "4".into()],
        )
        .unwrap();
        let carrier = s.surface("es").unwrap();
        assert!(matches!(carrier.surface, Surface::Extrusion(_)));
        let p = carrier.point(0.5, 2.0).unwrap();
        assert!((p.x - 0.5).abs() < 1e-12 && (p.z - 2.0).abs() < 1e-12);
    }

    /// The sphere primitive: volume identity 4/3 pi r^3 through the
    /// measurement crate.
    #[test]
    fn psphere_volume_identity() {
        let body = crate::bodies::sphere_body(10.0).unwrap();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t()).unwrap();
        let expected = 4.0 / 3.0 * std::f64::consts::PI * 1000.0;
        assert!(
            (volume - expected).abs() < 1e-6 * expected,
            "volume {volume} vs {expected}"
        );
    }

    /// The torus primitive: volume identity 2 pi^2 R r^2.
    #[test]
    fn ptorus_volume_identity() {
        let body = crate::bodies::torus_body(100.0, 20.0).unwrap();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t()).unwrap();
        let expected = 2.0 * std::f64::consts::PI * std::f64::consts::PI * 100.0 * 400.0;
        assert!(
            (volume - expected).abs() < 1e-6 * expected,
            "volume {volume} vs {expected}"
        );
    }

    /// The solid primitives register the reference subshape counts: a
    /// sphere restores 1 face / 2 edges / 2 vertices (the seam meridian
    /// and the two pole degenerated edges).
    #[test]
    fn sphere_registers_the_reference_counts() {
        let body = crate::bodies::sphere_body(10.0).unwrap();
        let topo = body.topo();
        assert_eq!(topo.len_faces(), 1);
        // The seam meridian plus the two pole degenerated edges (the
        // reference sphere counts V=2 E=3 F=1).
        assert_eq!(topo.len_edges(), 3);
        assert_eq!(topo.len_vertices(), 2);
    }

    /// The angular sphere and torus forms register the reference topology
    /// and edge order (`explode E` indices match the reference scripts).
    #[test]
    fn angular_sphere_and_torus_forms_register_reference_edges() {
        let mut s = Session::new();
        psphere(
            &mut s,
            &[
                "a".into(),
                "15".into(),
                "-60".into(),
                "60".into(),
                "90".into(),
            ],
        )
        .unwrap();
        let sphere = s.shape("a").unwrap();
        assert_eq!(
            (
                sphere.topo().len_vertices(),
                sphere.topo().len_edges(),
                sphere.topo().len_faces()
            ),
            (6, 9, 5)
        );
        // Edge 1 is the top circle at v = 60 degrees, edge 2 the end
        // meridian, edge 9 the axis edge between the two side planes.
        match &sphere.edge(EdgeId(0)).unwrap().curve {
            Curve3::Circle(circle) => {
                assert!((circle.radius() - 7.5).abs() < 1e-12);
                assert!((circle.center().z - 12.99038105676658).abs() < 1e-9);
            }
            other => panic!("top edge is not a circle: {other:?}"),
        }
        assert!(matches!(
            sphere.edge(EdgeId(8)).unwrap().curve,
            Curve3::Line(_)
        ));
        let axis = sphere.edge(EdgeId(8)).unwrap();
        assert!((axis.range.0 + 12.99038105676658).abs() < 1e-9);
        assert!((axis.range.1 - 12.99038105676658).abs() < 1e-9);

        psphere(
            &mut s,
            &[
                "b".into(),
                "15".into(),
                "-90".into(),
                "60".into(),
                "90".into(),
            ],
        )
        .unwrap();
        let clipped = s.shape("b").unwrap();
        assert_eq!(
            (
                clipped.topo().len_vertices(),
                clipped.topo().len_edges(),
                clipped.topo().len_faces()
            ),
            (4, 7, 4)
        );
        assert!(clipped.edge(EdgeId(2)).unwrap().degenerated);
        assert!(!clipped.edge(EdgeId(6)).unwrap().degenerated);

        ptorus(&mut s, &["t".into(), "20".into(), "5".into(), "270".into()]).unwrap();
        let wedge = s.shape("t").unwrap();
        assert_eq!(
            (
                wedge.topo().len_vertices(),
                wedge.topo().len_edges(),
                wedge.topo().len_faces()
            ),
            (2, 3, 3)
        );
        let arc = wedge.edge(EdgeId(0)).unwrap();
        assert!((arc.range.1 - 1.5 * std::f64::consts::PI).abs() < 1e-12);
        assert!(matches!(
            wedge.edge(EdgeId(1)).unwrap().curve,
            Curve3::Circle(_)
        ));

        ptorus(
            &mut s,
            &["q".into(), "20".into(), "5".into(), "0".into(), "90".into()],
        )
        .unwrap();
        let segment = s.shape("q").unwrap();
        assert_eq!(
            (
                segment.topo().len_vertices(),
                segment.topo().len_edges(),
                segment.topo().len_faces()
            ),
            (2, 3, 3)
        );
        match &segment.edge(EdgeId(0)).unwrap().curve {
            Curve3::Circle(circle) => {
                assert!((circle.radius() - 20.0).abs() < 1e-12);
                assert!((circle.center().z - 5.0).abs() < 1e-12);
            }
            other => panic!("top rim is not a circle: {other:?}"),
        }
        match &segment.edge(EdgeId(2)).unwrap().curve {
            Curve3::Circle(circle) => {
                assert!((circle.radius() - 25.0).abs() < 1e-12);
                assert!(circle.center().z.abs() < 1e-12);
            }
            other => panic!("bottom rim is not a circle: {other:?}"),
        }

        ptorus(
            &mut s,
            &[
                "p".into(),
                "10".into(),
                "10".into(),
                "0".into(),
                "45".into(),
                "90".into(),
            ],
        )
        .unwrap();
        let combined = s.shape("p").unwrap();
        assert_eq!(
            (
                combined.topo().len_vertices(),
                combined.topo().len_edges(),
                combined.topo().len_faces()
            ),
            (6, 9, 5)
        );
        assert!(matches!(
            combined.edge(EdgeId(8)).unwrap().curve,
            Curve3::Line(_)
        ));
    }

    #[test]
    fn pcurve_exports_the_face_edge_pcurves() {
        let mut s = Session::new();
        crate::primitives::pcylinder(&mut s, &["c".into(), "5".into(), "10".into()]).unwrap();
        explode(&mut s, &["c".into(), "f".into()]).unwrap();
        let mut checked = false;
        for name in ["c_1", "c_2", "c_3"] {
            let Some(body) = s.shape(name) else {
                continue;
            };
            let Ok(geometry) = body.face(FaceId(0)) else {
                continue;
            };
            if !matches!(geometry.surface, Surface::Cylinder(_)) {
                continue;
            }
            checked = true;
            let out = pcurve(&mut s, &[name.to_string()]).unwrap();
            assert!(out.is_empty(), "{name}: {out}");
            assert!(s.curve2d(&format!("{name}_1")).is_some());
        }
        assert!(checked, "no cylinder side face among the exploded faces");
    }
    #[test]
    fn settolerance_limits_vertices_edges_and_faces() {
        let mut s = Session::new();
        crate::commands::box_cmd(&mut s, &["b".into(), "2".into(), "3".into(), "4".into()])
            .unwrap();
        let message = settolerance(&mut s, &["b".into(), "0.01".into()]).unwrap();
        assert!(message.starts_with("Setting Tolerance to"), "{message}");
        let body = s.shape("b").unwrap();
        for index in 0..body.topo().len_vertices() as u32 {
            let tolerance = body.vertex_tolerance(VertexId(index)).unwrap();
            assert!((tolerance - 0.01).abs() < 1.0e-12);
        }
        for index in 0..body.topo().len_edges() as u32 {
            let tolerance = body.edge(EdgeId(index)).unwrap().tolerance;
            assert!((tolerance - 0.01).abs() < 1.0e-12);
        }
        for index in 0..body.topo().len_faces() as u32 {
            let tolerance = body.face(FaceId(index)).unwrap().tolerance;
            assert!((tolerance - 0.01).abs() < 1.0e-12);
        }
        let message = settolerance(&mut s, &["b".into(), "e".into(), "1e-5".into()]).unwrap();
        assert!(message.starts_with("Setting Tolerance to"), "{message}");
        let body = s.shape("b").unwrap();
        for index in 0..body.topo().len_edges() as u32 {
            let tolerance = body.edge(EdgeId(index)).unwrap().tolerance;
            assert!((tolerance - 1.0e-5).abs() < 1.0e-12);
        }
        let vertex_tolerance = body.vertex_tolerance(VertexId(0)).unwrap();
        assert!((vertex_tolerance - 0.01).abs() < 1.0e-12);
        let face_tolerance = body.face(FaceId(0)).unwrap().tolerance;
        assert!((face_tolerance - 0.01).abs() < 1.0e-12);
    }
}
