//! The DRAW BOPTest command face for the intersection line: the cumulative
//! object/tool lists (`baddobjects`, `baddtools`, ...), the option state,
//! the edge-only partition pair (`bfillds`, `bbuild`), the BOP consumers
//! (`bbop`, `buildbop`, `bapibop`), the wire rebuild, and the bare
//! face-face section probe (`bopcurves`), in the reference output
//! contract. The lists are session state snapshotted at add time; `bopcurves`
//! runs the surface-surface engine on the two faces' carriers and stores the
//! section curves `c_1..`, printing the `Tolerance Reached=` and count lines
//! the corpus regexps ride on.

use crate::bodies::t;
use crate::booleans::{MultiOp, boolean_many};
use crate::session::{CarrierSurface, Session};
use ocad_build::BodyBuilder;

/// `baddobjects s1 [s2 ...]`: append every name to the object list. A name
/// that resolves to nothing still enters the list (the reference appends a
/// null shape), so a downstream consumer sees the same arity.
pub fn baddobjects(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err(String::new());
    }
    let snapshot: Vec<Option<ocad_brep::Body>> =
        args.iter().map(|name| session.shape(name)).collect();
    session.bop_objects.extend(snapshot);
    Ok(String::new())
}

fn push_named_shapes(
    session: &mut Session,
    names: &[String],
    into_tools: bool,
) -> Result<String, String> {
    if names.is_empty() {
        return Err(String::new());
    }
    let snapshot: Vec<Option<ocad_brep::Body>> =
        names.iter().map(|name| session.shape(name)).collect();
    if into_tools {
        session.bop_tools.extend(snapshot);
    } else {
        session.bop_objects.extend(snapshot);
    }
    Ok(String::new())
}

/// `baddtools s1 [s2 ...]`: append every name to the tool list.
pub fn baddtools(session: &mut Session, args: &[String]) -> Result<String, String> {
    push_named_shapes(session, args, true)
}

/// `baddcompound c`: explode the compound's first-level solids into
/// objects.
pub fn baddcompound(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err(String::new());
    }
    if let Some(children) = session.shape_children(&args[0]) {
        session.bop_objects.extend(children.into_iter().map(Some));
        return Ok(String::new());
    }
    let Some(body) = session.shape(&args[0]) else {
        session.bop_objects.push(None);
        return Ok(String::new());
    };
    let topo = body.topo();
    if topo.len_faces() > 1 && topo.len_solids() == 0 && topo.len_shells() == 0 {
        for k in 0..topo.len_faces() as u32 {
            if let Ok(part) = crate::shapes::face_body(&body, ocad_topo::FaceId(k)) {
                session.bop_objects.push(Some(part));
            }
        }
    } else {
        session.bop_objects.push(Some(body));
    }
    Ok(String::new())
}

/// `baddctools c`: explode a compound edge/face set into individual tools.
pub fn baddctools(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err(String::new());
    }
    if let Some(children) = session.shape_children(&args[0]) {
        session.bop_tools.extend(children.into_iter().map(Some));
        return Ok(String::new());
    }
    let Some(body) = session.shape(&args[0]) else {
        session.bop_tools.push(None);
        return Ok(String::new());
    };
    let topo = body.topo();
    if topo.len_edges() > 1 && topo.len_faces() == 0 && topo.len_solids() == 0 {
        for k in 0..topo.len_edges() as u32 {
            if let Ok(part) = crate::shapes::edge_body(&body, ocad_topo::EdgeId(k)) {
                session.bop_tools.push(Some(part));
            }
        }
    } else if topo.len_faces() > 1 && topo.len_solids() == 0 {
        for k in 0..topo.len_faces() as u32 {
            if let Ok(part) = crate::shapes::face_body(&body, ocad_topo::FaceId(k)) {
                session.bop_tools.push(Some(part));
            }
        }
    } else {
        session.bop_tools.push(Some(body));
    }
    Ok(String::new())
}

/// `bclear`: clear both lists and reset the BOP options.
pub fn bclear(session: &mut Session, args: &[String]) -> Result<String, String> {
    if !args.is_empty() {
        return Err(String::new());
    }
    session.bop_objects.clear();
    session.bop_tools.clear();
    session.bop_options.set_default();
    session.bop_partition = None;
    Ok(String::new())
}

fn atof(session: &mut Session, text: &str) -> f64 {
    crate::session::real(session, text).unwrap_or(0.0)
}

fn atoi(session: &mut Session, text: &str) -> i32 {
    atof(session, text) as i32
}

fn yes_no(flag: bool) -> &'static str {
    if flag { "Yes" } else { "No" }
}

/// `boptions [-default]`: report the option block or reset defaults.
pub fn boptions(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() > 1 {
        return Err(String::new());
    }
    if args.len() == 1 {
        if args[0] != "-default" {
            return Err(String::new());
        }
        session.bop_options.set_default();
        return Ok(String::new());
    }
    let o = session.bop_options.clone();
    let glue = match o.glue {
        0 => "Off",
        2 => "Full",
        _ => "Shift",
    };
    let mut report = String::new();
    report.push_str(&format!(
        " RunParallel: {} \t\t(use \"brunparallel\" command to change)\n",
        yes_no(o.run_parallel)
    ));
    report.push_str(&format!(
        " NonDestructive: {} \t\t(use \"bnondestructive\" command to change)\n",
        yes_no(o.non_destructive)
    ));
    report.push_str(&format!(
        " FuzzyValue: {} \t\t(use \"bfuzzyvalue\" command to change)\n",
        crate::props::occt_double(o.fuzzy_value)
    ));
    report.push_str(&format!(
        " GlueOption: {} \t\t(use \"bglue\" command to change)\n",
        glue
    ));
    report.push_str(&format!(
        " Draw Warning Shapes: {} \t(use \"bdrawwarnshapes\" command to change)\n",
        yes_no(o.draw_warn_shapes)
    ));
    report.push_str(&format!(
        " Check for invert solids: {} \t(use \"bcheckinverted\" command to change)\n",
        yes_no(o.check_inverted)
    ));
    report.push_str(&format!(
        " Use OBB: {} \t\t\t(use \"buseobb\" command to change)\n",
        yes_no(o.use_obb)
    ));
    report.push_str(&format!(
        " Unify Edges: {} \t\t(use \"bsimplify -e\" command to change)\n",
        yes_no(o.unify_edges)
    ));
    report.push_str(&format!(
        " Unify Faces: {} \t\t(use \"bsimplify -f\" command to change)\n",
        yes_no(o.unify_faces)
    ));
    report.push_str(&format!(
        " Angular: {} \t\t(use \"bsimplify -a\" command to change)\n",
        crate::props::occt_double(o.ang_tol)
    ));
    Ok(report)
}

/// `bfuzzyvalue value`.
pub fn bfuzzyvalue(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err(String::new());
    }
    session.bop_options.fuzzy_value = atof(session, &args[0]);
    Ok(String::new())
}

/// `brunparallel 0/1`.
pub fn brunparallel(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err(String::new());
    }
    session.bop_options.run_parallel = atoi(session, &args[0]) != 0;
    Ok(String::new())
}

/// `bnondestructive 0/1`.
pub fn bnondestructive(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err(String::new());
    }
    session.bop_options.non_destructive = atoi(session, &args[0]) != 0;
    Ok(String::new())
}

/// `bglue [0|1|2]`.
pub fn bglue(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err(String::new());
    }
    let glue = atoi(session, &args[0]);
    if !(0..=2).contains(&glue) {
        return Err("Wrong value.\n".to_string());
    }
    session.bop_options.glue = glue;
    Ok(String::new())
}

/// `bdrawwarnshapes 0/1`.
pub fn bdrawwarnshapes(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err(String::new());
    }
    session.bop_options.draw_warn_shapes = atoi(session, &args[0]) != 0;
    Ok(String::new())
}

/// `bcheckinverted 0/1`.
pub fn bcheckinverted(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err(String::new());
    }
    session.bop_options.check_inverted = atoi(session, &args[0]) != 0;
    Ok(String::new())
}

/// `buseobb 0/1`.
pub fn buseobb(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err(String::new());
    }
    session.bop_options.use_obb = atoi(session, &args[0]) != 0;
    Ok(String::new())
}

/// `bsimplify [-e 0/1] [-f 0/1] [-a tol]`: set the simplification flags.
pub fn bsimplify(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() || args.len() % 2 == 1 {
        return Err(String::new());
    }
    let mut i = 0usize;
    while i + 1 < args.len() {
        match args[i].as_str() {
            "-e" => session.bop_options.unify_edges = atoi(session, &args[i + 1]) != 0,
            "-f" => session.bop_options.unify_faces = atoi(session, &args[i + 1]) != 0,
            "-a" => {
                session.bop_options.ang_tol =
                    atof(session, &args[i + 1]) * (std::f64::consts::PI / 180.0)
            }
            _ => return Err("Wrong key option.\n".to_string()),
        }
        i += 2;
    }
    Ok(String::new())
}

fn operation_type(text: &str) -> Option<MultiOp> {
    let lower = text.to_ascii_lowercase();
    if let Ok(value) = lower.parse::<i64>() {
        return match value {
            0 => Some(MultiOp::Common),
            1 => Some(MultiOp::Fuse),
            2 => Some(MultiOp::Cut),
            3 => Some(MultiOp::Cut21),
            4 => Some(MultiOp::Section),
            _ => None,
        };
    }
    match lower.as_str() {
        "common" => Some(MultiOp::Common),
        "fuse" => Some(MultiOp::Fuse),
        "cut" => Some(MultiOp::Cut),
        "tuc" | "cut21" => Some(MultiOp::Cut21),
        "section" => Some(MultiOp::Section),
        _ => None,
    }
}

fn snapshot_lists(session: &Session) -> (Vec<ocad_brep::Body>, Vec<ocad_brep::Body>) {
    let objects = session
        .bop_objects
        .iter()
        .flatten()
        .cloned()
        .collect::<Vec<_>>();
    let tools = session
        .bop_tools
        .iter()
        .flatten()
        .cloned()
        .collect::<Vec<_>>();
    (objects, tools)
}

fn simplify_result(session: &Session, body: ocad_brep::Body) -> ocad_brep::Body {
    if !(session.bop_options.unify_faces || session.bop_options.unify_edges) {
        return body;
    }
    let options = ocad_healing::HealingOptions::new(t());
    ocad_healing::unify_same_domain(&body, &options)
        .map(|repair| repair.body)
        .unwrap_or(body)
}

/// `bbop result op [-t]`: build a boolean over the snapshotted object/tool
/// lists after `bfillds`.
pub fn bbop(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 || args.len() > 3 {
        return Err(String::new());
    }
    let name = args[0].clone();
    let Some(op) = operation_type(&args[1]) else {
        return Ok("Invalid operation type\n".to_string());
    };
    let (show_time, invalid_key) = timer_flag(&args[2..]);
    let mut msg = String::new();
    if invalid_key {
        msg.push_str("Warning: invalid key\n");
    }
    if session.bop_partition.is_none() {
        msg.push_str("Prepare PaveFiller first\n");
        return Ok(msg);
    }
    let started = std::time::Instant::now();
    let (objects, tools) = snapshot_lists(session);
    let result = simplify_result(session, boolean_many(op, &objects, &tools)?);
    session.set_shape(&name, result);
    if show_time {
        push_elapsed(&mut msg, started);
    }
    Ok(msg)
}

/// `bapibop result op`: the BRepAlgoAPI Boolean consumer over the object
/// and tool lists.
pub fn bapibop(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Err(String::new());
    }
    let name = args[0].clone();
    let Some(op) = operation_type(&args[1]) else {
        return Ok("Invalid operation type\n".to_string());
    };
    let (objects, tools) = snapshot_lists(session);
    let result = simplify_result(session, boolean_many(op, &objects, &tools)?);
    session.set_shape(&name, result);
    Ok(String::new())
}

/// `buildbop result [-o shapes...] [-t shapes...] -op operation`: the
/// classification-style BOP over the named argument shapes.
pub fn buildbop(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err(String::new());
    }
    if session.bop_partition.is_none() {
        return Ok("Error: perform intersection of arguments first".to_string());
    }
    let name = args[0].clone();
    let mut object_names: Vec<String> = Vec::new();
    let mut tool_names: Vec<String> = Vec::new();
    let mut op = None;
    let mut i = 1usize;
    while i < args.len() {
        match args[i].as_str() {
            "-o" | "-t" => {
                let key = args[i].as_str();
                let target = if key == "-o" {
                    &mut object_names
                } else {
                    &mut tool_names
                };
                let mut j = i + 1;
                while j < args.len() && !args[j].starts_with('-') {
                    target.push(args[j].clone());
                    j += 1;
                }
                if j == i + 1 {
                    return Ok(format!("Error: shapes are expected after the key {key}"));
                }
                i = j;
            }
            "-op" => {
                if i + 1 >= args.len() {
                    return Ok("Error: operation type is expected after the key -op".to_string());
                }
                i += 1;
                op = match args[i].to_ascii_lowercase().as_str() {
                    "common" => Some(MultiOp::Common),
                    "fuse" => Some(MultiOp::Fuse),
                    "cut" => Some(MultiOp::Cut),
                    "tuc" => Some(MultiOp::Cut21),
                    _ => return Ok("Error: unknown operation type".to_string()),
                };
                i += 1;
            }
            other => return Ok(format!("Error: {other} invalid key")),
        }
    }
    let Some(op) = op else {
        return Ok("Error: operation has not been specified".to_string());
    };
    if object_names.is_empty() && tool_names.is_empty() {
        return Ok("Error: no shapes are given".to_string());
    }
    let resolve =
        |session: &mut Session, names: &[String]| -> Result<Vec<ocad_brep::Body>, String> {
            let mut out = Vec::new();
            for name in names {
                let Some(body) = session.shape(name) else {
                    return Err(format!("Error: {name} is a null shape"));
                };
                if body.topo().len_solids() == 0 {
                    return Err(format!("Error: {name} is not a solid"));
                }
                out.push(body);
            }
            Ok(out)
        };
    let objects = resolve(session, &object_names)?;
    let tools = resolve(session, &tool_names)?;
    let result = simplify_result(session, boolean_many(op, &objects, &tools)?);
    session.set_shape(&name, result);
    Ok(String::new())
}

/// The optional trailing `-t` key of `bfillds`/`bbuild`: returns
/// `(show_time, invalid_key)`.
fn timer_flag(tail: &[String]) -> (bool, bool) {
    match tail.last() {
        Some(tok) if tok == "-t" => (true, false),
        Some(_) => (false, true),
        None => (false, false),
    }
}

fn push_elapsed(msg: &mut String, started: std::time::Instant) {
    msg.push_str(&format!("  Tps: {:7.2}\n", started.elapsed().as_secs_f64()));
}

/// `bfillds [-t]`: prepares the partition snapshot from the object list.
/// The edge-only partition supports the corpus section-edge consumers;
/// the intersection/sewing work lands in `bbuild` (a recorded divergence
/// from the reference's eager filler — docs/tech-selection.md §53).
pub fn bfillds(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() > 1 {
        return Err(String::new());
    }
    if session.bop_objects.is_empty() {
        return Ok("No objects to process\n".to_string());
    }
    let (show_time, invalid_key) = timer_flag(args);
    let mut msg = String::new();
    if invalid_key {
        msg.push_str("Warning: invalid key\n");
    }
    let started = std::time::Instant::now();
    let prepared: Vec<ocad_brep::Body> = session.bop_objects.iter().flatten().cloned().collect();
    session.bop_partition = Some(prepared);
    if show_time {
        push_elapsed(&mut msg, started);
    }
    Ok(msg)
}

/// `bbuild result [-t]`: builds the edge partition (General Fuse over the
/// snapshotted objects): every edge keeps its curve, endpoints within the
/// linear confusion share a vertex, and the edge tolerance covers the weld
/// displacement.
pub fn bbuild(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() || args.len() > 2 {
        return Err(String::new());
    }
    let name = args[0].clone();
    let (show_time, invalid_key) = timer_flag(&args[1..]);
    let mut msg = String::new();
    if invalid_key {
        msg.push_str("Warning: invalid key\n");
    }
    let Some(partition) = session.bop_partition.as_ref() else {
        msg.push_str("Prepare PaveFiller first\n");
        return Ok(msg);
    };
    let started = std::time::Instant::now();
    struct Piece {
        curve: ocad_brep::Curve3,
        range: (f64, f64),
        tolerance: f64,
        start: nalgebra::Point3<f64>,
        end: nalgebra::Point3<f64>,
    }
    let mut pieces = Vec::new();
    for body in partition {
        let topo = body.topo();
        for k in 0..topo.len_edges() as u32 {
            let edge = ocad_topo::EdgeId(k);
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            if geometry.degenerated {
                continue;
            }
            let (t0, t1) = geometry.range;
            let (Ok(start), Ok(end)) = (geometry.curve.point(t0), geometry.curve.point(t1)) else {
                continue;
            };
            pieces.push(Piece {
                curve: geometry.curve.clone(),
                range: (t0, t1),
                tolerance: geometry.tolerance,
                start,
                end,
            });
        }
    }
    if pieces.is_empty() {
        if show_time {
            push_elapsed(&mut msg, started);
        }
        msg.push_str("Result is a null shape\n");
        return Ok(msg);
    }
    let weld = ocad_kernel::precision::LINEAR;
    let mut builder = BodyBuilder::new();
    let mut vertices: Vec<(nalgebra::Point3<f64>, ocad_topo::VertexId)> = Vec::new();
    let resolve = |builder: &mut BodyBuilder,
                   vertices: &mut Vec<(nalgebra::Point3<f64>, ocad_topo::VertexId)>,
                   point: nalgebra::Point3<f64>|
     -> (ocad_topo::VertexId, f64) {
        let mut best: Option<(ocad_topo::VertexId, f64)> = None;
        for (q, v) in vertices.iter() {
            let d = (*q - point).norm();
            if d <= weld && best.is_none_or(|(_, bd)| d < bd) {
                best = Some((*v, d));
            }
        }
        if let Some(found) = best {
            return found;
        }
        let v = builder.add_vertex(point);
        vertices.push((point, v));
        (v, 0.0)
    };
    for piece in pieces {
        let (vs, ds) = resolve(&mut builder, &mut vertices, piece.start);
        let (ve, de) = resolve(&mut builder, &mut vertices, piece.end);
        let tolerance = piece.tolerance.max(ds).max(de);
        builder
            .add_edge_unchecked(piece.curve, piece.range, vs, ve, tolerance)
            .map_err(|e| format!("bbuild: {e}"))?;
    }
    let body = builder.build();
    session.set_shape(&name, body);
    if show_time {
        push_elapsed(&mut msg, started);
    }
    Ok(msg)
}

/// `bclearobjects`: drop every object.
pub fn bclearobjects(session: &mut Session, args: &[String]) -> Result<String, String> {
    if !args.is_empty() {
        return Err(String::new());
    }
    session.bop_objects.clear();
    Ok(String::new())
}

/// `bcleartools`: drop every tool.
pub fn bcleartools(session: &mut Session, args: &[String]) -> Result<String, String> {
    if !args.is_empty() {
        return Err(String::new());
    }
    session.bop_tools.clear();
    Ok(String::new())
}

/// `bopcurves F1 F2 [-2d/-2d1/-2d2] [-v]`: the face-face section probe. The
/// two arguments must be face shapes; the engine runs on their carried
/// surfaces restricted to the faces' UV windows, and each stored curve is
/// one window-clipped piece (docs/tech-selection.md §36). The stored names
/// follow the reference (`c_<i>`), and the report lines are the reference's
/// verbatim (`Tolerance Reached=`, `<n> curve(s) found.`, ` has no 3d
/// curves`). With `-2d` the parameter-space mirrors are projected from
/// each stored 3D piece and reported in the per-curve `(...)` name groups;
/// the reached tolerance stays the honest 3D carrier residual (the
/// reference adds its own projection-approximation noise, see
/// docs/tech-selection.md §44).
pub fn bopcurves(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err(
            "Usage: bopcurves F1 F2 [-2d/-2d1/-2d2] [-p u1 v1 u2 v2 (to add start points] [-v (for extended output)]\n"
                .to_string(),
        );
    }
    let (f1, f2) = match (session.shape(&args[0]), session.shape(&args[1])) {
        (Some(a), Some(b)) => (a, b),
        _ => return Err(" Null shapes are not allowed \n".to_string()),
    };
    if f1.topo().len_faces() != 1 {
        return Err(" Type mismatch F1\n".to_string());
    }
    if f2.topo().len_faces() != 1 {
        return Err(" Type mismatch F2\n".to_string());
    }
    // The flag scan: 2d pcurve requests per side, extended output, and the
    // start-point pairs (the bare engine runs without them; the flag is
    // consumed for contract parity).
    let mut want_2d = [false, false];
    let mut extended = false;
    let mut k = 2usize;
    while k < args.len() {
        let key = args[k].as_str();
        if key.eq_ignore_ascii_case("-2d") {
            want_2d = [true, true];
        } else if key.eq_ignore_ascii_case("-2d1") {
            want_2d[0] = true;
        } else if key.eq_ignore_ascii_case("-2d2") {
            want_2d[1] = true;
        } else if key.eq_ignore_ascii_case("-p") {
            k += 4;
        } else if key.eq_ignore_ascii_case("-v") {
            extended = true;
        } else {
            return Err("Wrong key.\n\
                 To build 2d curves use one of the following keys: -2d/-2d1/-2d2\n\
                 To add start points use the following key: -p u1 v1 u2 v2\n\
                 For extended output use the following key: -v\n"
                .to_string());
        }
        k += 1;
    }
    let face_surface = |body: &ocad_brep::Body| -> CarrierSurface {
        let geometry = body
            .face(ocad_topo::FaceId(0))
            .expect("one face checked above");
        CarrierSurface {
            surface: geometry.surface.clone(),
            window: Some(face_uv_window(body)),
            face_window: true,
        }
    };
    let carrier1 = face_surface(&f1);
    let carrier2 = face_surface(&f2);
    // The reference's approximation tolerance for the section curves.
    let app_tol = 1.0e-7;
    let result = crate::intersect::pair_result(&carrier1, &carrier2, app_tol)?;
    // Isolated contact points ride beside the curves (the reference
    // reports lines and points of one solve concurrently).
    let (curves, points) = match result {
        ocad_geomalgo::SurfacePairResult::Curves(curves) if !curves.is_empty() => {
            (curves, Vec::new())
        }
        ocad_geomalgo::SurfacePairResult::Mixed { curves, points }
            if !curves.is_empty() || !points.is_empty() =>
        {
            (curves, points)
        }
        ocad_geomalgo::SurfacePairResult::Points(points) if !points.is_empty() => {
            (Vec::new(), points)
        }
        _ => {
            // The reference prints the reached tolerance before the empty
            // report (`Tolerance Reached=0\n has no 3d curves`).
            return Ok("Tolerance Reached=0\n has no 3d curves\n has no 3d points\n".to_string());
        }
    };
    // The faces' windows clip the engine's carrier curves: one stored curve
    // per admitted piece.
    let pieces = crate::intersect::clip_to_windows(&curves, &carrier1, &carrier2);
    if pieces.is_empty() && points.is_empty() {
        return Ok("Tolerance Reached=0\n has no 3d curves\n has no 3d points\n".to_string());
    }
    // The reached tolerance: the sampled deviation of the stored pieces
    // from their carriers, first-order through the analytic forms; the
    // non-analytic carriers keep the probe's approximation tolerance. The
    // reference adds its 3D-vs-pcurve mismatch in -2d mode (the projection
    // approximation noise, docs/tech-selection.md §44); ocad keeps the
    // surface deviation as the honest component.
    let reached = match (carrier1.surface.analytic(), carrier2.surface.analytic()) {
        (Some(a), Some(b)) if pieces.is_empty() => {
            ocad_geomalgo::contact_deviation(&points, &a, &b)
        }
        (Some(a), Some(b)) => {
            let ranged: Vec<_> = pieces
                .iter()
                .map(|p| (p.curve.clone(), p.first, p.last))
                .collect();
            ocad_geomalgo::section_deviation_ranged(&ranged, &a, &b)
        }
        _ if !pieces.is_empty() => {
            crate::intersect::parametric_deviation_ranged(&pieces, &carrier1, &carrier2)
        }
        _ => app_tol,
    };
    let mut out = format!(
        "Tolerance Reached={}\n",
        crate::props::occt_double_17(reached)
    );
    out.push_str(&format!("{} curve(s) found.\n", pieces.len()));
    for (k, piece) in pieces.iter().enumerate() {
        let index = k + 1;
        let name = format!("c_{index}");
        let curve3 = crate::intersect::as_piece_curve(piece);
        let range = (piece.first, piece.last);
        let pc1 = want_2d[0]
            .then(|| crate::project::pcurve_over_range(&carrier1.surface, &curve3, range))
            .flatten();
        let pc2 = want_2d[1]
            .then(|| crate::project::pcurve_over_range(&carrier2.surface, &curve3, range))
            .flatten();
        if let Some(curve) = &pc1 {
            session.set_curve2d(&format!("c2d1_{index}"), curve.clone());
        }
        if let Some(curve) = &pc2 {
            session.set_curve2d(&format!("c2d2_{index}"), curve.clone());
        }
        session.set_curve(&name, curve3);
        out.push_str(&name);
        out.push(' ');
        if pc1.is_some() || pc2.is_some() {
            out.push('(');
            if pc1.is_some() {
                out.push_str(&format!("c2d1_{index}"));
            }
            if pc2.is_some() {
                if pc1.is_some() {
                    out.push_str(", ");
                }
                out.push_str(&format!("c2d2_{index}"));
            }
            out.push_str(") ");
        }
        if extended {
            out.push_str(&format!(
                "\nTolerance: {}\n",
                crate::props::occt_double_17(reached)
            ));
            out.push_str("Tangential tolerance: 0\n\n");
        }
    }
    // The contact points section: stored as p_<i>, printed after the
    // curves (the reference's line-and-point report of one solve).
    if !points.is_empty() {
        out.push_str(&format!("{} point(s) found.\n", points.len()));
        for (k, point) in points.iter().enumerate() {
            let name = format!("p_{}", k + 1);
            session.set_point3(&name, *point);
            out.push_str(&name);
            out.push(' ');
        }
    }
    if !extended {
        out.push('\n');
    }
    Ok(out)
}

/// The face's accessible UV window: the bounding box of its boundary edges'
/// projected onto the carried surface. Periodic axes unwrap the samples
/// along each wire (the periodic copy is chosen by continuity, then the
/// loops align to the outer wire) so a domain spanning the parameter seam
/// keeps its real interval instead of collapsing to a principal-value box.
/// A face with no bounding samples answers its natural domain.
pub(crate) fn face_uv_window(body: &ocad_brep::Body) -> (f64, f64, f64, f64) {
    let face = ocad_topo::FaceId(0);
    let Ok(geometry) = body.face(face) else {
        return body_topo_window(body);
    };
    let surface = geometry.surface.clone();
    let face_window = geometry.window;
    let natural = surface.uv_bounds();
    let topo = body.topo();
    let Some(loops) = topo.face_loops(face) else {
        return face_window.unwrap_or(natural);
    };
    let period_u = crate::intersect::u_period_of(&surface);
    let period_v = crate::intersect::v_period_of(&surface);
    const EDGE_SAMPLES: usize = 64;
    // One loop's bbox in a continuous periodic copy of each axis.
    let mut loop_boxes: Vec<((f64, f64), (f64, f64))> = Vec::new();
    for bound in loops {
        let mut u_lo = f64::INFINITY;
        let mut u_hi = f64::NEG_INFINITY;
        let mut v_lo = f64::INFINITY;
        let mut v_hi = f64::NEG_INFINITY;
        let mut prev: Option<(f64, f64)> = None;
        let mut any = false;
        let mut seen_edges = std::collections::BTreeSet::new();
        let mut full_u = false;
        let mut full_v = false;
        for item in &bound.uses {
            let repeated = !seen_edges.insert(item.edge);
            let Ok(geom) = body.edge(item.edge) else {
                continue;
            };
            let mut samples: Vec<(f64, f64)> = Vec::new();
            if geom.degenerated {
                // The collapsed row's vertex still bounds the window (the
                // cone-apex circle).
                if let Some(vertex) = topo.edge_start(item.edge) {
                    if let Ok(p) = body.point(vertex) {
                        if let Some(uv) = crate::intersect::uv_on(&surface, p) {
                            samples.push(uv);
                        }
                    }
                }
            } else {
                let (t0, t1) = geom.range;
                let reversed = matches!(item.sense, ocad_topo::Sense::Reversed);
                for k in 0..=EDGE_SAMPLES {
                    let frac = k as f64 / EDGE_SAMPLES as f64;
                    let t = if reversed {
                        t1 + (t0 - t1) * frac
                    } else {
                        t0 + (t1 - t0) * frac
                    };
                    if let Ok(p) = geom.curve.point(t) {
                        if let Some(uv) = crate::intersect::uv_on(&surface, p) {
                            samples.push(uv);
                        }
                    }
                }
            }
            if samples.is_empty() {
                continue;
            }
            // Unwrap: each step takes the periodic copy nearest the
            // previous sample; the first sample lands near the previous
            // edge's last sample so the wire chain stays on one copy.
            let unwrap_axis = |vals: &mut [f64], period: Option<f64>, anchor: Option<f64>| {
                let Some(p) = period else {
                    return;
                };
                if vals.is_empty() {
                    return;
                }
                if let Some(anchor) = anchor {
                    vals[0] += ((anchor - vals[0]) / p).round() * p;
                }
                for k in 1..vals.len() {
                    let prev = vals[k - 1];
                    vals[k] += ((prev - vals[k]) / p).round() * p;
                }
            };
            let (mut raw_us, mut raw_vs): (Vec<f64>, Vec<f64>) = samples.iter().copied().unzip();
            if repeated {
                let span = |values: &[f64]| -> f64 {
                    let lo = values.iter().copied().fold(f64::INFINITY, f64::min);
                    let hi = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                    hi - lo
                };
                let eps = 1.0e-7;
                if period_u.is_some() && span(&raw_us) <= eps {
                    full_u = true;
                }
                if period_v.is_some() && span(&raw_vs) <= eps {
                    full_v = true;
                }
            }
            unwrap_axis(&mut raw_us, period_u, prev.map(|q| q.0));
            unwrap_axis(&mut raw_vs, period_v, prev.map(|q| q.1));
            let (us, vs) = (raw_us, raw_vs);
            for &u in &us {
                u_lo = u_lo.min(u);
                u_hi = u_hi.max(u);
            }
            for &v in &vs {
                v_lo = v_lo.min(v);
                v_hi = v_hi.max(v);
            }
            prev = Some((*us.last().unwrap_or(&us[0]), *vs.last().unwrap_or(&vs[0])));
            any = true;
        }
        if any {
            // A seam edge used twice collapses one periodic axis onto
            // the seam copy; expand only the axis constant along that
            // edge (the meridian's u, the parallel's v), matching the
            // pcurve bounds of the reference UV window.
            if full_u && let Some(p) = period_u {
                let base = if natural.0.is_finite() {
                    natural.0
                } else {
                    0.0
                };
                u_lo = base;
                u_hi = base + p;
            }
            if full_v && let Some(p) = period_v {
                let base = if natural.2.is_finite() {
                    natural.2
                } else {
                    0.0
                };
                v_lo = base;
                v_hi = base + p;
            }
            loop_boxes.push(((u_lo, u_hi), (v_lo, v_hi)));
        }
    }
    if loop_boxes.is_empty() {
        return face_window.unwrap_or(natural);
    }
    // Align every inner loop to the outer loop's periodic copy.
    let outer = loop_boxes[0];
    let align_loop = |range: (f64, f64), outer_range: (f64, f64), period: Option<f64>| match period
    {
        Some(p) if range.1 > range.0 => {
            let local_center = 0.5 * (range.0 + range.1);
            let outer_center = 0.5 * (outer_range.0 + outer_range.1);
            let shift = ((outer_center - local_center) / p).round() * p;
            (range.0 + shift, range.1 + shift)
        }
        _ => range,
    };
    let mut u_lo = f64::INFINITY;
    let mut u_hi = f64::NEG_INFINITY;
    let mut v_lo = f64::INFINITY;
    let mut v_hi = f64::NEG_INFINITY;
    for (k, &((lu0, lu1), (lv0, lv1))) in loop_boxes.iter().enumerate() {
        let ((lu0, lu1), (lv0, lv1)) = if k == 0 {
            ((lu0, lu1), (lv0, lv1))
        } else {
            (
                align_loop((lu0, lu1), outer.0, period_u),
                align_loop((lv0, lv1), outer.1, period_v),
            )
        };
        u_lo = u_lo.min(lu0);
        u_hi = u_hi.max(lu1);
        v_lo = v_lo.min(lv0);
        v_hi = v_hi.max(lv1);
    }
    // Normalize a periodic axis into its canonical period copy: a full
    // turn covers the whole natural domain, a partial interval keeps its
    // span with its midpoint in the base period.
    let normalize = |lo: &mut f64, hi: &mut f64, natural: (f64, f64), period: Option<f64>| {
        let Some(p) = period else {
            if natural.0.is_finite() {
                *lo = natural.0.max(*lo);
            }
            if natural.1.is_finite() {
                *hi = natural.1.min(*hi);
            }
            return;
        };
        let eps = 1.0e-9 * p;
        if *hi - *lo >= p - eps {
            // Keep the wire's periodic phase (the reference's face UV
            // bounds are its pcurves' range), shifted to one canonical
            // period copy starting in the natural domain.
            let base = if natural.0.is_finite() && natural.1.is_finite() {
                natural.0
            } else {
                0.0
            };
            let start = *lo - ((*lo - base) / p).floor() * p;
            *lo = start;
            *hi = start + p;
            return;
        }
        let mid = 0.5 * (*lo + *hi);
        let shift = (mid / p).floor() * p;
        *lo -= shift;
        *hi -= shift;
    };
    normalize(&mut u_lo, &mut u_hi, (natural.0, natural.1), period_u);
    normalize(&mut v_lo, &mut v_hi, (natural.2, natural.3), period_v);
    if !(u_lo < u_hi && v_lo < v_hi) {
        return face_window.unwrap_or(natural);
    }
    if let Some((w0, w1, w2, w3)) = face_window {
        let clip = |lo: &mut f64, hi: &mut f64, w0: f64, w1: f64| {
            if w0.is_finite() {
                *lo = lo.max(w0);
            }
            if w1.is_finite() {
                *hi = hi.min(w1);
            }
        };
        clip(&mut u_lo, &mut u_hi, w0, w1);
        clip(&mut v_lo, &mut v_hi, w2, w3);
    }
    (u_lo, u_hi, v_lo, v_hi)
}

/// The natural window of the body's single face (the fallback for a face
/// without bound geometry).
fn body_topo_window(body: &ocad_brep::Body) -> (f64, f64, f64, f64) {
    body.face(ocad_topo::FaceId(0))
        .map(|g| g.surface.uv_bounds())
        .unwrap_or((
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
        ))
}

/// `wire result edge...`: rebuild the arguments' edges as one wire body
/// (the reference's wire builder; the corpus calls it with a single edge
/// to re-wrap a curve as a wire shape). Recorded divergence: the edges
/// keep their own vertex pairs — endpoint chaining into shared vertices
/// lands with the boolean line's topology phase.
pub fn wire(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    let mut sources = Vec::new();
    for name in &args[1..] {
        let Some(body) = session.shape(name) else {
            return Err(format!("{name} is not a shape"));
        };
        sources.push(body);
    }
    let tolerances = t();
    let mut b = BodyBuilder::new();
    // The vertices sewn so far (the wire builder's sewing rule: an edge
    // end meeting an existing vertex's position extends that vertex's
    // edges instead of minting a twin).
    let mut sewn: Vec<(nalgebra::Point3<f64>, ocad_topo::VertexId)> = Vec::new();
    let sew = |b: &mut BodyBuilder,
               sewn: &mut Vec<(nalgebra::Point3<f64>, ocad_topo::VertexId)>,
               p: nalgebra::Point3<f64>|
     -> ocad_topo::VertexId {
        for (q, v) in sewn.iter() {
            if (*q - p).norm() <= tolerances.linear {
                return *v;
            }
        }
        let v = b.add_vertex(p);
        sewn.push((p, v));
        v
    };
    for body in sources {
        let topo = body.topo().clone();
        for k in 0..topo.len_edges() as u32 {
            let edge = ocad_topo::EdgeId(k);
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            let start = body
                .point(topo.edge_start(edge).expect("edge endpoints exist"))
                .expect("vertex position");
            let end = body
                .point(topo.edge_end(edge).expect("edge endpoints exist"))
                .expect("vertex position");
            let vs = sew(&mut b, &mut sewn, start);
            let ve = sew(&mut b, &mut sewn, end);
            if geometry.degenerated {
                let _ = b.add_degenerated_edge(vs, &tolerances);
            } else {
                let _ = b.add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    vs,
                    ve,
                    geometry.tolerance,
                );
            }
        }
    }
    session.set_shape(&args[0], b.build());
    session.mark_wire_shape(&args[0]);
    Ok(String::new())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::primitives::pcylinder;

    #[test]
    fn bop_list_round_trips() {
        let mut s = Session::new();
        s.set_shape("a", crate::bodies::box_body([0.0; 3], [1.0, 1.0, 1.0]));
        s.set_shape("b", crate::bodies::box_body([2.0; 3], [3.0, 3.0, 3.0]));
        baddobjects(&mut s, &["a".into(), "ghost".into()]).unwrap();
        baddobjects(&mut s, &["b".into()]).unwrap();
        assert_eq!(s.bop_objects.len(), 3);
        assert!(s.bop_objects[0].is_some());
        assert!(s.bop_objects[1].is_none());
        assert!(s.bop_objects[2].is_some());
        bclearobjects(&mut s, &[]).unwrap();
        assert!(s.bop_objects.is_empty());
        bcleartools(&mut s, &[]).unwrap();
        // The wrong-arity guards error like the reference's PrintHelp+1.
        assert!(bclearobjects(&mut s, &["x".into()]).is_err());
        assert!(baddobjects(&mut s, &[]).is_err());

        // The object list snapshots the shape when added: reusing the DRAW
        // variable name (`mkedge ee ...; baddobjects ee`) keeps both edges.
        let mut s = Session::new();
        s.set_shape("e", crate::bodies::box_body([0.0; 3], [1.0, 1.0, 1.0]));
        baddobjects(&mut s, &["e".into()]).unwrap();
        s.set_shape("e", crate::bodies::box_body([5.0; 3], [6.0, 6.0, 6.0]));
        baddobjects(&mut s, &["e".into()]).unwrap();
        assert_eq!(s.bop_objects.len(), 2);
        let first = s.bop_objects[0]
            .as_ref()
            .and_then(|b| b.point(ocad_topo::VertexId(0)).ok())
            .expect("first snapshot point");
        let second = s.bop_objects[1]
            .as_ref()
            .and_then(|b| b.point(ocad_topo::VertexId(0)).ok())
            .expect("second snapshot point");
        assert_ne!(first, second);
    }

    #[test]
    fn bfillds_bbuild_weld_reused_edge_variables() {
        use nalgebra::{Point3, Vector3};
        use ocad_brep::Curve3;
        let mut s = Session::new();
        let line = |origin: Point3<f64>, dir: Vector3<f64>| {
            Curve3::Line(ocad_geom::Line3::try_new(origin, dir).unwrap())
        };
        s.set_curve(
            "c1",
            line(Point3::new(0.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0)),
        );
        s.set_curve(
            "c2",
            line(Point3::new(1.0, 0.0, 0.0), Vector3::new(-1.0, 0.0, 0.0)),
        );
        crate::shapes::mkedge(&mut s, &["e".into(), "c1".into(), "0".into(), "1".into()]).unwrap();
        baddobjects(&mut s, &["e".into()]).unwrap();
        crate::shapes::mkedge(&mut s, &["e".into(), "c2".into(), "0".into(), "1".into()]).unwrap();
        baddobjects(&mut s, &["e".into()]).unwrap();
        assert_eq!(bfillds(&mut s, &[]).unwrap(), "");
        assert_eq!(bbuild(&mut s, &["r".into()]).unwrap(), "");
        let body = s.shape("r").expect("result stored");
        assert_eq!(body.topo().len_edges(), 2);
        assert_eq!(body.topo().len_vertices(), 2);
        // Contract guards.
        let mut t = Session::new();
        assert_eq!(bfillds(&mut t, &[]).unwrap(), "No objects to process\n");
        assert_eq!(
            bbuild(&mut t, &["r".into()]).unwrap(),
            "Prepare PaveFiller first\n"
        );
        assert_eq!(
            bfillds(&mut s, &["-x".into()]).unwrap(),
            "Warning: invalid key\n"
        );
    }

    /// The face-face probe on two stacked cylinders' side faces: the
    /// parallel rulers yield no section (the reference's empty report).
    #[test]
    fn bopcurves_parallel_cylinders_report_empty() {
        let mut s = Session::new();
        pcylinder(&mut s, &["c1".into(), "5".into(), "10".into()]).unwrap();
        pcylinder(&mut s, &["c2".into(), "5".into(), "10".into()]).unwrap();
        // Explode each into faces so bopcurves sees face shapes.
        crate::shapes::explode(&mut s, &["c1".into(), "f".into()]).unwrap();
        crate::shapes::explode(&mut s, &["c2".into(), "f".into()]).unwrap();
        let out = bopcurves(&mut s, &["c1_2".into(), "c2_2".into()]).unwrap();
        assert!(out.contains("Tolerance Reached=0"), "{out}");
        assert!(out.contains(" has no 3d curves"), "{out}");
    }

    /// The count line and the stored names on a real section: two
    /// perpendicular cylinders' side faces intersect in curves stored as
    /// `c_1..`.
    #[test]
    fn bopcurves_perpendicular_cylinders_store_names() {
        let mut s = Session::new();
        pcylinder(&mut s, &["c1".into(), "5".into(), "10".into()]).unwrap();
        pcylinder(&mut s, &["c2".into(), "5".into(), "10".into()]).unwrap();
        crate::shapes::explode(&mut s, &["c1".into(), "f".into()]).unwrap();
        crate::shapes::explode(&mut s, &["c2".into(), "f".into()]).unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "c2_2".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
                "0".into(),
                "90".into(),
            ],
        )
        .unwrap();
        let out = bopcurves(&mut s, &["c1_2".into(), "c2_2".into()]).unwrap();
        assert!(out.contains("curve(s) found."), "{out}");
        let k = 1;
        assert!(s.curve(&format!("c_{k}")).is_some());
    }

    #[test]
    fn bopcurves_2d_stores_pcurves_and_prints_the_group() {
        let mut s = Session::new();
        pcylinder(&mut s, &["c1".into(), "5".into(), "10".into()]).unwrap();
        pcylinder(&mut s, &["c2".into(), "5".into(), "10".into()]).unwrap();
        crate::shapes::explode(&mut s, &["c1".into(), "f".into()]).unwrap();
        crate::shapes::explode(&mut s, &["c2".into(), "f".into()]).unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "c2_2".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
                "0".into(),
                "90".into(),
            ],
        )
        .unwrap();
        let out = bopcurves(&mut s, &["c1_2".into(), "c2_2".into(), "-2d".into()]).unwrap();
        assert!(out.contains("(c2d1_1, c2d2_1)"), "{out}");
        let pc1 = s.curve2d("c2d1_1").expect("c2d1_1 stored");
        let pc2 = s.curve2d("c2d2_1").expect("c2d2_1 stored");
        assert_eq!(pc1.domain(), (0.0, 1.0));
        assert_eq!(pc2.domain(), (0.0, 1.0));
        let one_side = bopcurves(&mut s, &["c1_2".into(), "c2_2".into(), "-2d1".into()]).unwrap();
        assert!(one_side.contains("(c2d1_1)"), "{one_side}");
    }

    #[test]
    fn bopcurves_rejects_non_faces_and_bad_keys() {
        let mut s = Session::new();
        pcylinder(&mut s, &["c".into(), "5".into(), "10".into()]).unwrap();
        assert!(bopcurves(&mut s, &["c".into(), "c".into()]).is_err());
        crate::shapes::explode(&mut s, &["c".into(), "f".into()]).unwrap();
        assert!(bopcurves(&mut s, &["c_1".into(), "-zz".into()]).is_err());
    }

    /// The face window derives from the boundary edges' surface parameters:
    /// the exploded cylinder's side face spans the full turn over its own
    /// height band.
    #[test]
    fn face_uv_window_covers_the_boundary_samples() {
        let mut s = Session::new();
        pcylinder(&mut s, &["c".into(), "5".into(), "10".into()]).unwrap();
        crate::shapes::explode(&mut s, &["c".into(), "f".into()]).unwrap();
        let mut checked = false;
        for name in ["c_1", "c_2", "c_3"] {
            let Some(body) = s.shape(name) else {
                continue;
            };
            if body.topo().len_faces() != 1 {
                continue;
            }
            let Ok(geometry) = body.face(ocad_topo::FaceId(0)) else {
                continue;
            };
            if !matches!(
                geometry.surface.analytic(),
                Some(ocad_geom::AnalyticSurface::Cylinder(_))
            ) {
                continue;
            }
            checked = true;
            let window = face_uv_window(&body);
            // Full turn over the prism height (the pcylinder is r=5 h=10).
            let turn = std::f64::consts::TAU;
            assert!(
                (window.0 < 1.0e-9 && (window.1 - window.0 - turn).abs() < 1.0e-6),
                "side face u window: {window:?}",
            );
            assert!(
                (window.2 - 0.0).abs() < 1.0e-6 && (window.3 - 10.0).abs() < 1.0e-6,
                "side face v window: {window:?}",
            );
        }
        assert!(checked, "no cylinder side face among the exploded faces");
    }

    #[test]
    fn wire_rewraps_an_edge_body() {
        let mut s = Session::new();
        let a = nalgebra::Point3::new(0.0, 0.0, 0.0);
        let b = nalgebra::Point3::new(4.0, 0.0, 0.0);
        let mut builder = BodyBuilder::new();
        let va = builder.add_vertex(a);
        let vb = builder.add_vertex(b);
        builder
            .add_edge(
                ocad_brep::Curve3::Line(
                    ocad_geom::Line3::try_new(a, nalgebra::Vector3::new(1.0, 0.0, 0.0)).unwrap(),
                ),
                (0.0, 4.0),
                va,
                vb,
                &crate::bodies::t(),
            )
            .unwrap();
        s.set_shape("e", builder.build());
        wire(&mut s, &["w".into(), "e".into()]).unwrap();
        let body = s.shape("w").unwrap();
        assert_eq!(body.topo().len_edges(), 1);
        assert_eq!(body.topo().len_vertices(), 2);
        // The reference's missing-shape error.
        assert!(wire(&mut s, &["w".into(), "nope".into()]).is_err());
    }

    #[test]
    fn bop_options_and_simplified_fuse() {
        let mut s = Session::new();
        crate::commands::box_cmd(
            &mut s,
            &["b1".into(), "10".into(), "10".into(), "15".into()],
        )
        .unwrap();
        crate::commands::box_cmd(
            &mut s,
            &[
                "b2".into(),
                "3".into(),
                "7".into(),
                "0".into(),
                "10".into(),
                "10".into(),
                "15".into(),
            ],
        )
        .unwrap();
        boptions(&mut s, &[]).unwrap();
        bsimplify(&mut s, &["-f".into(), "1".into()]).unwrap();
        assert!(s.bop_options.unify_faces);
        baddobjects(&mut s, &["b1".into()]).unwrap();
        baddtools(&mut s, &["b2".into()]).unwrap();
        bfillds(&mut s, &[]).unwrap();
        bapibop(&mut s, &["r".into(), "1".into()]).unwrap();
        let body = s.shape("r").unwrap();
        assert_eq!(body.topo().len_faces(), 10);
        assert_eq!(body.topo().len_edges(), 24);
        bclear(&mut s, &[]).unwrap();
        assert!(s.bop_objects.is_empty());
        assert!(s.bop_tools.is_empty());
        assert!(!s.bop_options.unify_faces);
    }
}
