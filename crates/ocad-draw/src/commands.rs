//! Batch 0 command surface: `box` and `nbshapes` (each a port of its OCCT
//! DRAW implementation over the ocad kernel) plus the variable plumbing
//! (`dset`/`dval`/`isdraw`/`protect`/`copy`/`renamevar`) and the no-op
//! whitelist.
//!
//! Handlers receive the argument vector WITHOUT the command word (so
//! `args[0]` is OCCT's `a[1]`) and return the Tcl result text. An
//! `Err(String)` is the DRAW failure path (`return 1`), which the prelude
//! raises as a Tcl error so `catch` behaves as it does under the reference
//! interpreter.

use nalgebra::Point3;
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_topo::Loop;

use crate::bodies::{box_body, t};
use crate::session::{Session, try_real};

// ---------------------------------------------------------------------------
// box — the reference primitive commands: the numeric forms plus the
// 0031336 zero-extent previews.
// ---------------------------------------------------------------------------

pub fn box_cmd(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];

    // Reference: the flag scan (-min/-max/-size triples, the preview
    // toggle) around the consecutive numeric forms (exactly 6 = origin +
    // sizes, exactly 3 = sizes at the origin). The preview form builds the
    // same complete box (OCCT 0031336 made the preview builder produce
    // a full planar box, which is what the preview grid's checknbshapes
    // asserts on).
    let mut origin = [0.0f64; 3];
    let mut sizes = [0.0f64; 3];
    let mut max_corner: Option<[f64; 3]> = None;
    let mut numeric_origin = false;
    let mut preview_flag = false;
    let mut i = 1usize;
    while i < args.len() {
        let flag = args[i].to_lowercase();
        let triple_at =
            |args: &[String], at: usize, session: &mut Session| -> Result<[f64; 3], String> {
                let mut out = [0.0f64; 3];
                for (k, slot) in out.iter_mut().enumerate() {
                    *slot = try_real(session, args.get(at + k).ok_or("Syntax error")?)
                        .ok_or("Syntax error")?;
                }
                Ok(out)
            };
        if flag == "-min" {
            origin = triple_at(args, i + 1, session)?;
            i += 4;
        } else if flag == "-max" {
            max_corner = Some(triple_at(args, i + 1, session)?);
            numeric_origin = true;
            i += 4;
        } else if flag == "-size" {
            let given = triple_at(args, i + 1, session)?;
            sizes = given;
            i += 4;
        } else if flag == "-preview" {
            preview_flag = true;
            i += 1;
        } else if flag == "-dir" || flag == "-xdir" {
            // The axis-form box is not wired yet and errors below through
            // the numeric-form check.
            i += 4;
        } else {
            // The numeric scan: consume consecutive numbers, require 6 or 3.
            let mut count = 0usize;
            while i + count < args.len() && try_real(session, &args[i + count]).is_some() {
                count += 1;
            }
            match count {
                6 => {
                    for (k, slot) in sizes.iter_mut().enumerate() {
                        origin[k] = try_real(session, &args[i + k]).unwrap_or(0.0);
                        *slot = try_real(session, &args[i + 3 + k]).unwrap_or(0.0);
                    }
                    numeric_origin = true;
                }
                3 => {
                    for (k, slot) in sizes.iter_mut().enumerate() {
                        *slot = try_real(session, &args[i + k]).unwrap_or(0.0);
                    }
                }
                _ => return Err("Syntax error".to_string()),
            }
            i += count;
        }
    }
    let _ = numeric_origin;
    // A `-max` corner forms a min/max box with the current `-min` corner.
    if let Some(corner) = max_corner {
        for k in 0..3 {
            let a = origin[k];
            let b = corner[k];
            origin[k] = a.min(b);
            sizes[k] = (a - b).abs();
        }
    }
    // OCCT 0031336: a `-preview` box with zero extents creates the
    // lower-dimension shape the extents span — all zero: a vertex; one
    // extent: an edge; two: a planar rectangle. The reference interpreter's
    // ground truth stores the drawable (isdraw = 1) with the reduced shape.
    let mut lo = [0.0f64; 3];
    let mut hi = [0.0f64; 3];
    for k in 0..3 {
        let p = origin[k];
        let q = origin[k] + sizes[k];
        lo[k] = p.min(q);
        hi[k] = p.max(q);
    }
    let span = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
    let zero_count = span.iter().filter(|&&s| s <= 0.0).count();
    if zero_count > 0 {
        if !preview_flag {
            return Err("degenerate box: a size is not positive".to_string());
        }
        let body = match zero_count {
            3 => vertex_body(lo, &t()),
            2 => edge_body(lo, span, &t()),
            _ => rectangle_body(lo, span, &t()),
        };
        session.set_shape(name, body);
        return Ok(String::new());
    }
    let body: Body = box_body(lo, hi);
    session.set_shape(name, body);
    Ok(String::new())
}

// ---------------------------------------------------------------------------
// dset — the reference variable commands (`set`, registered as "dset")
// ---------------------------------------------------------------------------

/// The numeric store keeps the value server-side; the Tcl variable itself
/// holds the NAME (the store mints a same-named Tcl variable), so `$var` never
/// carries the value — scripts pass the bare name and `Draw::Atof` resolves
/// it.
pub fn dset(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    let mut val = 0.0f64;
    let mut i = 0usize;
    while i < args.len() {
        if i + 1 < args.len() {
            val = try_real(session, &args[i + 1])
                .ok_or_else(|| format!("syntax error: {:?} is not a number", args[i + 1]))?;
        }
        session.set_num(&args[i], val);
        i += 2;
    }
    Ok(crate::props::occt_double_17(val))
}

// ---------------------------------------------------------------------------
// dval — the reference variable commands
// ---------------------------------------------------------------------------

/// DRAW scripts read a numeric variable back by NAME (`[dval x1]`), because
/// The store keeps the name in the Tcl variable and the number server-side:
/// the drawable.
pub fn dval(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err("dval: expected exactly one variable name".to_string());
    }
    // The reference prints Atof's value even when parsing failed (an unset
    // name answers zero without turning into a Tcl error).
    let value = crate::expr::atof(&args[0], session);
    Ok(crate::props::occt_double_17(value))
}

#[cfg(test)]
mod dval_tests {
    use super::*;

    #[test]
    fn dval_prints_zero_for_an_unset_variable() {
        let mut session = Session::new();
        assert_eq!(dval(&mut session, &["SCALE".into()]).unwrap(), "0");
    }
}

// ---------------------------------------------------------------------------
// isdraw — the reference variable commands
// ---------------------------------------------------------------------------

/// A variable answers as a drawable when the session table holds a shape,
/// curve or surface under it; anything else is null.
pub fn isdraw(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err("isdraw: expected exactly one variable name".to_string());
    }
    let present = session.vars.contains_key(&args[0]);
    Ok(if present { "1" } else { "0" }.to_string())
}

/// `directory [pattern]`: the drawable-variable listing (the reference's
/// helper over its drawable map — our session table). Names match the
/// Tcl glob `pattern` (`*`, `?`, `[set]`), sorted for a deterministic
/// listing.
pub fn directory(session: &mut Session, args: &[String]) -> Result<String, String> {
    let pattern = args.first().map(|s| s.as_str()).unwrap_or("*");
    let mut names: Vec<&str> = session
        .vars
        .keys()
        .map(|k| k.as_str())
        .filter(|k| glob_match(pattern, k))
        .collect();
    names.sort_unstable();
    Ok(names.join(" "))
}

/// The reference's `unset name ...`: plain Tcl unset over the one variable
/// namespace. The runtime half erases the server-side entries; the prelude
/// mirrors the Tcl half through the renamed builtin (the corpus's
/// `foreach a [directory ext_*] { unset $a }` cleanup rides on both
/// halves seeing the removal).
pub fn unset(session: &mut Session, args: &[String]) -> Result<String, String> {
    for name in args {
        session.erase_var(name);
    }
    Ok(String::new())
}

/// The glob matcher `directory` needs: `*` any run, `?` one char.
fn glob_match(pattern: &str, name: &str) -> bool {
    fn inner(p: &[u8], n: &[u8]) -> bool {
        match (p.first(), n.first()) {
            (None, None) => true,
            (Some(b'*'), _) => {
                for k in 0..=n.len() {
                    if inner(&p[1..], &n[k..]) {
                        return true;
                    }
                }
                false
            }
            (Some(b'?'), Some(_)) => inner(&p[1..], &n[1..]),
            (Some(&c), Some(&d)) if c == d => inner(&p[1..], &n[1..]),
            _ => false,
        }
    }
    inner(pattern.as_bytes(), name.as_bytes())
}

// ---------------------------------------------------------------------------
// protect / isprot — the reference variable commands (the
// corpus begin scripts mark `SCALE`; the unset path consults the mark)
// ---------------------------------------------------------------------------

/// OCCT `protect name ...`: only names that resolve to a drawable are
/// marked, and each is echoed with a trailing space.
pub fn protect(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err(String::new()); // OCCT n <= 1: return 1.
    }
    let mut out = String::new();
    for name in args {
        if session.vars.contains_key(name) {
            session.protected.insert(name.clone());
            out.push_str(name);
            out.push(' ');
        }
    }
    Ok(out)
}

/// OCCT `isprot var` — `1` when the drawable is protected, else `0`.
pub fn isprot(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err(String::new()); // OCCT n != 2: return 1.
    }
    let protected = session.protected.contains(&args[0]);
    Ok(if protected { "1" } else { "0" }.to_string())
}

// ---------------------------------------------------------------------------
// copy / renamevar — the reference variable commands (one handler; the
// prelude's `Rename` bind mirrors the Tcl side BEFORE the RPC, so both
// words see the source names while they still resolve)
// ---------------------------------------------------------------------------

/// OCCT `copy name1 toname1 [name2 toname2 ...]`: the drawable keeps its
/// value and is recorded under the new name too.
pub fn copy(session: &mut Session, args: &[String]) -> Result<String, String> {
    move_family(session, args, MoveMode::Copy)
}

/// OCCT `renamevar name1 toname1 [...]`: the drawable moves, the source
/// name is cleared. An odd trailing token is ignored.
pub fn renamevar(session: &mut Session, args: &[String]) -> Result<String, String> {
    move_family(session, args, MoveMode::Rename)
}

enum MoveMode {
    Copy,
    Rename,
}

fn move_family(session: &mut Session, args: &[String], mode: MoveMode) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    let mut i = 0usize;
    while i + 1 < args.len() {
        let (from, to) = (&args[i], &args[i + 1]);
        if let Some(var) = session.vars.get(from).cloned() {
            session.vars.insert(to.clone(), var);
            if matches!(mode, MoveMode::Rename) {
                session.vars.remove(from);
            }
        }
        i += 2;
    }
    Ok(String::new())
}

// ---------------------------------------------------------------------------
// noop — the visualization / environment command whitelist
// ---------------------------------------------------------------------------

/// OCCT DRAW registers these as pure display or session-environment commands
/// (the corpus `checkview` legs reach `smallview`/`fit`/... through the
/// reference viewer procs). They have no kernel effect, so the runtime
/// accepts them as no-ops: a corpus case's display calls exercise the
/// geometry instead of aborting the run on an unimplemented viewer. No
/// value is ever invented.
pub fn noop(_session: &mut Session, _args: &[String]) -> Result<String, String> {
    Ok(String::new())
}

/// `checkview` with no viewer: the screenshot arm errors with OCCT's own
/// headless text (the 8.0.2 reference interpreter without a display: "View
/// 1 doesn't exists!"), so viewer-dependent cases classify as
/// environment-skipped instead of silently passing or failing.
pub fn checkview_headless(_session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.iter().any(|a| a == "-screenshot") {
        return Err("View 1 doesn't exists!".to_string());
    }
    Ok(String::new())
}

// ---------------------------------------------------------------------------
// nbshapes — the reference shape-census implementation
// ---------------------------------------------------------------------------

pub fn nbshapes(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("nbshapes: no shape name given".to_string());
    }
    // The trailing "-t" selects the located-occurrence census; ocad
    // bodies carry no locations, so both keys count the same and the flag
    // only needs to be accepted.
    let mut out = String::new();
    for name in args {
        let Some(body) = session.shape(name) else {
            continue;
        };
        out.push_str(&format!("Number of shapes in {name}\n"));
        let counts = session
            .census_override(name)
            .unwrap_or_else(|| extent_counts(&body));
        push_extent(&mut out, &counts);
    }
    Ok(out)
}

/// `countshapes shape`: the per-type census with a running distinct total
/// (`SHAPE` counts every distinct sub-shape across the type loops, not the
/// per-type sum). The chamfer sequence scripts regexp the EDGE and FACE rows
/// to explode the rebuilt result.
pub fn countshapes(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("countshapes: no shape name given".to_string());
    }
    const NAMES: [&str; 8] = [
        " VERTEX     : ",
        " EDGE       : ",
        " WIRE       : ",
        " FACE       : ",
        " SHELL      : ",
        " SOLID      : ",
        " COMPSOLID  : ",
        " COMPOUND   : ",
    ];
    let mut out = String::new();
    for name in args {
        let Some(body) = session.shape(name) else {
            continue;
        };
        out.push_str(&format!("Number of shapes in {name}\n"));
        let counts = session
            .census_override(name)
            .unwrap_or_else(|| extent_counts(&body));
        let total: usize = counts.iter().sum();
        for (label, count) in NAMES.iter().zip(counts.iter()) {
            out.push_str(label);
            out.push_str(&count.to_string());
            out.push('\n');
        }
        out.push_str(" SHAPE      : ");
        out.push_str(&total.to_string());
        out.push('\n');
    }
    Ok(out)
}

#[cfg(test)]
mod countshapes_tests {
    use super::*;

    #[test]
    fn countshapes_rows_match_the_sequence_regexp() {
        let mut s = Session::new();
        box_cmd(&mut s, &["b".into(), "2".into(), "2".into(), "1".into()]).unwrap();
        let out = countshapes(&mut s, &["b".into()]).unwrap();
        let edge_row = out
            .lines()
            .find(|line| line.starts_with(" EDGE"))
            .expect("EDGE row");
        let mut captures = 0;
        let re = regex::Regex::new(r"EDGE[^0-9]+([0-9]+)").unwrap();
        if let Some(captures_match) = re.captures(&out) {
            captures = captures_match[1].parse().unwrap();
        }
        assert_eq!(captures, 12, "EDGE count from {out}");
        assert!(out.contains(" VERTEX     : 8"), "{out}");
        assert!(edge_row.starts_with(" EDGE       : "), "{edge_row}");
        assert!(out.contains(" SHAPE      : 34"), "{out}");
        assert!(countshapes(&mut s, &[]).is_err());
    }
}

/// The sub-shape census of one ocad body in the `TopAbs_ShapeEnum` order
/// VERTEX, EDGE, WIRE, FACE, SHELL, SOLID, COMPSOLID, COMPOUND. WIRE counts
/// per-face loops (the per-face boundary chains a B-rep wire is).
pub fn extent_counts(body: &Body) -> [usize; 8] {
    let topo = body.topo();
    let mut wires = 0usize;
    let mut vertices: std::collections::BTreeSet<ocad_topo::VertexId> = Default::default();
    let mut edges: std::collections::BTreeSet<ocad_topo::EdgeId> = Default::default();
    let faces = topo.len_faces();
    if faces > 0 {
        for i in 0..faces {
            let face = ocad_topo::FaceId(i as u32);
            let loops = topo.face_loops(face).unwrap_or(&[]);
            let internal = topo.face_internal_loops(face).unwrap_or(&[]);
            for loop_ in loops.iter().chain(internal) {
                wires += 1;
                for use_ in &loop_.uses {
                    edges.insert(use_.edge);
                    if let Some(v) = topo.edge_start(use_.edge) {
                        vertices.insert(v);
                    }
                    if let Some(v) = topo.edge_end(use_.edge) {
                        vertices.insert(v);
                    }
                }
            }
        }
    } else {
        for i in 0..topo.len_edges() {
            let edge = ocad_topo::EdgeId(i as u32);
            edges.insert(edge);
            if let Some(v) = topo.edge_start(edge) {
                vertices.insert(v);
            }
            if let Some(v) = topo.edge_end(edge) {
                vertices.insert(v);
            }
        }
        if topo.len_edges() == 0 {
            for i in 0..topo.len_vertices() {
                vertices.insert(ocad_topo::VertexId(i as u32));
            }
        }
    }
    [
        vertices.len(),
        edges.len(),
        wires,
        faces,
        topo.len_shells(),
        topo.len_solids(),
        0,
        0,
    ]
}

/// The reference `DumpExtent` line format.
pub fn push_extent(out: &mut String, counts: &[usize; 8]) {
    const NAMES: [&str; 8] = [
        " VERTEX    : ",
        " EDGE      : ",
        " WIRE      : ",
        " FACE      : ",
        " SHELL     : ",
        " SOLID     : ",
        " COMPSOLID : ",
        " COMPOUND  : ",
    ];
    let mut total = 0usize;
    for (name, count) in NAMES.iter().zip(counts.iter()) {
        out.push_str(name);
        out.push_str(&count.to_string());
        out.push('\n');
        total += count;
    }
    out.push_str(" SHAPE     : ");
    out.push_str(&total.to_string());
    out.push('\n');
}

// ---------------------------------------------------------------------------
// zero-extent box previews — OCCT 0031336
// ---------------------------------------------------------------------------

/// A single-vertex body (box preview with all extents zero). No
/// tolerance-relevant geometry is created, hence the unused parameter.
fn vertex_body(lo: [f64; 3], _t: &ocad_math::Tolerances) -> Body {
    let mut b = BodyBuilder::new();
    b.add_vertex(Point3::new(lo[0], lo[1], lo[2]));
    b.build()
}

/// A straight-edge body (box preview with exactly one extent).
fn edge_body(origin: [f64; 3], sizes: [f64; 3], t: &ocad_math::Tolerances) -> Body {
    let axis = sizes
        .iter()
        .position(|&s| s > 0.0)
        .expect("one extent is positive");
    let mut dir = [0.0f64; 3];
    dir[axis] = 1.0;
    let mut b = BodyBuilder::new();
    let v0 = b.add_vertex(Point3::new(origin[0], origin[1], origin[2]));
    let v1 = b.add_vertex(Point3::new(
        origin[0] + sizes[0],
        origin[1] + sizes[1],
        origin[2] + sizes[2],
    ));
    b.add_edge(
        Curve3::Line(
            ocad_geom::Line3::try_new(
                Point3::new(origin[0], origin[1], origin[2]),
                nalgebra::Vector3::new(dir[0], dir[1], dir[2]),
            )
            .expect("axis direction"),
        ),
        (0.0, sizes[axis]),
        v0,
        v1,
        t,
    )
    .expect("preview edge");
    b.build()
}

/// A planar-rectangle body (box preview with exactly two extents): four
/// vertices, four edges, one planar face, no shell or solid.
fn rectangle_body(origin: [f64; 3], sizes: [f64; 3], t: &ocad_math::Tolerances) -> Body {
    let free: Vec<usize> = (0..3).filter(|&k| sizes[k] > 0.0).collect();
    let (k0, k1) = (free[0], free[1]);
    let normal_axis = 3 - k0 - k1;
    let corner = |a: f64, b: f64| {
        let mut p = origin;
        p[k0] += a;
        p[k1] += b;
        Point3::new(p[0], p[1], p[2])
    };
    let mut b = BodyBuilder::new();
    let corners = [
        corner(0.0, 0.0),
        corner(sizes[k0], 0.0),
        corner(sizes[k0], sizes[k1]),
        corner(0.0, sizes[k1]),
    ];
    let vs: Vec<_> = corners.iter().map(|c| b.add_vertex(*c)).collect();
    let mut edges = Vec::new();
    for pair in [(0usize, 1usize), (1, 2), (2, 3), (3, 0)] {
        let (a, c) = (corners[pair.0], corners[pair.1]);
        let dv = c - a;
        let len = dv.norm();
        let e = b
            .add_edge(
                Curve3::Line(ocad_geom::Line3::try_new(a, dv / len).expect("unit")),
                (0.0, len),
                vs[pair.0],
                vs[pair.1],
                t,
            )
            .expect("preview edge");
        edges.push((pair.0, pair.1, e));
    }
    let mut uses = Vec::new();
    for pair in [(0usize, 1usize), (1, 2), (2, 3), (3, 0)] {
        let hit = edges
            .iter()
            .find(|(x, y, _)| (*x == pair.0 && *y == pair.1) || (*x == pair.1 && *y == pair.0));
        let (e, fwd) = match hit {
            Some((x, _y, e)) => (*e, *x == pair.0),
            _ => unreachable!("rectangle edge"),
        };
        uses.push(ocad_topo::EdgeUse {
            edge: e,
            sense: ocad_topo::Sense::from_bool(fwd),
        });
    }
    let u = (corners[1] - corners[0]).normalize();
    let w = (corners[3] - corners[0]).normalize();
    let n_out = match (k0, k1) {
        (0, 1) | (1, 2) => {
            let mut n = [0.0f64; 3];
            n[normal_axis] = 1.0;
            nalgebra::Vector3::new(n[0], n[1], n[2])
        }
        _ => {
            let mut n = [0.0f64; 3];
            n[normal_axis] = -1.0;
            nalgebra::Vector3::new(n[0], n[1], n[2])
        }
    };
    let sense = u.cross(&w).dot(&n_out) > 0.0;
    let frame = ocad_geom::Plane::try_new(corners[0], u, w).expect("planar preview");
    b.add_face(Surface::Plane(frame), sense, vec![Loop { uses }], t)
        .expect("preview face");
    b.build()
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

    #[test]
    fn box_builds_an_eight_vertex_solid() {
        let mut s = Session::new();
        box_cmd(&mut s, &["b".into(), "1".into(), "2".into(), "3".into()]).unwrap();
        let body = s.shape("b").expect("box stored under b");
        assert_eq!(
            extent_counts(&body),
            [8, 12, 6, 6, 1, 1, 0, 0],
            "cylinder-form counts come from bodies::cylinder_body tests"
        );
        let text = nbshapes(&mut s, &["b".into()]).unwrap();
        assert!(text.starts_with("Number of shapes in b\n"), "{text}");
        assert!(text.contains(" VERTEX    : 8\n"), "{text}");
    }

    #[test]
    fn box_origin_and_sizes_form() {
        let mut s = Session::new();
        box_cmd(
            &mut s,
            &[
                "c".into(),
                "10".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "2".into(),
                "3".into(),
            ],
        )
        .unwrap();
        let body = s.shape("c").unwrap();
        assert_eq!(extent_counts(&body), [8, 12, 6, 6, 1, 1, 0, 0]);
        // Negative sizes are abs()ed like OCCT.
        box_cmd(&mut s, &["d".into(), "-1".into(), "-2".into(), "-3".into()]).unwrap();
        assert_eq!(
            extent_counts(&s.shape("d").unwrap()),
            [8, 12, 6, 6, 1, 1, 0, 0]
        );
        assert!(box_cmd(&mut s, &["e".into()]).is_err());
    }

    #[test]
    fn extent_text_matches_the_occt_format() {
        let mut out = String::new();
        push_extent(&mut out, &[8, 12, 6, 6, 1, 1, 0, 0]);
        let expected = concat!(
            " VERTEX    : 8\n",
            " EDGE      : 12\n",
            " WIRE      : 6\n",
            " FACE      : 6\n",
            " SHELL     : 1\n",
            " SOLID     : 1\n",
            " COMPSOLID : 0\n",
            " COMPOUND  : 0\n",
            " SHAPE     : 34\n",
        );
        assert_eq!(out, expected);
    }

    #[test]
    fn unknown_name_is_skipped_like_db_rep_get_null() {
        let mut s = Session::new();
        let text = nbshapes(&mut s, &["nope".into()]).unwrap();
        assert_eq!(text, "");
        assert!(nbshapes(&mut s, &[]).is_err());
    }

    #[test]
    fn dset_and_protect_follow_the_begin_script_contract() {
        let mut s = Session::new();
        dset(&mut s, &["SCALE".into(), "100".into()]).unwrap();
        assert_eq!(s.num("SCALE"), Some(100.0));
        // The predefined constants resolve in expressions (expr.rs tests
        // cover the parser; this covers the session namespace).
        assert_eq!(s.num("pi"), Some(std::f64::consts::PI));
        assert_eq!(
            protect(&mut s, &["SCALE".into(), "nope".into()]).unwrap(),
            "SCALE "
        );
        assert_eq!(isprot(&mut s, &["SCALE".into()]).unwrap(), "1");
        assert_eq!(isprot(&mut s, &["nope".into()]).unwrap(), "0");
        // The protected mark survives the unset path.
        assert!(!s.erase_var("SCALE"));
        assert_eq!(s.num("SCALE"), Some(100.0));
        // The predefined constants are protected at startup too.
        assert!(!s.erase_var("pinf"));
        dset(&mut s, &["tmp".into(), "1".into()]).unwrap();
        assert!(s.erase_var("tmp"));
    }

    /// OCCT 0031336 previews: zero extents create the matching
    /// lower-dimension shape (the reference interpreter's ground truth:
    /// isdraw = 1 with the reduced census).
    #[test]
    fn box_preview_zero_extents_stores_a_vertex() {
        let mut s = Session::new();
        box_cmd(
            &mut s,
            &[
                "vertex1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "-preview".into(),
            ],
        )
        .unwrap();
        assert_eq!(isdraw(&mut s, &["vertex1".to_string()]).unwrap(), "1");
        let text = nbshapes(&mut s, &["vertex1".to_string()]).unwrap();
        assert!(text.contains(" VERTEX    : 1"), "{text}");
        assert!(text.contains(" FACE      : 0"), "{text}");
    }

    #[test]
    fn box_preview_one_extent_stores_an_edge() {
        let mut s = Session::new();
        box_cmd(
            &mut s,
            &[
                "edge1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "0".into(),
                "0".into(),
                "-preview".into(),
            ],
        )
        .unwrap();
        let text = nbshapes(&mut s, &["edge1".to_string()]).unwrap();
        assert!(text.contains(" VERTEX    : 2"), "{text}");
        assert!(text.contains(" EDGE      : 1"), "{text}");
    }

    #[test]
    fn box_preview_two_extents_store_a_rectangle() {
        let mut s = Session::new();
        box_cmd(
            &mut s,
            &[
                "rect1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "20".into(),
                "10".into(),
                "0".into(),
                "-preview".into(),
            ],
        )
        .unwrap();
        let text = nbshapes(&mut s, &["rect1".to_string()]).unwrap();
        assert!(text.contains(" VERTEX    : 4"), "{text}");
        assert!(text.contains(" EDGE      : 4"), "{text}");
        assert!(text.contains(" FACE      : 1"), "{text}");
        assert!(text.contains(" SOLID     : 0"), "{text}");
    }

    /// Without `-preview` a zero extent stays a hard error (the full-solid
    /// contract refuses it), reference parity.
    #[test]
    fn box_without_preview_refuses_zero_extents() {
        let mut s = Session::new();
        let err = box_cmd(
            &mut s,
            &[
                "b".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap_err();
        assert!(err.contains("not positive"), "{err}");
    }
}

/// OCCT `tcopy [-n(ogeom)] [-m(esh)] name1 result1 [name2 result2 ...]`
/// (the reference basic commands' BRepBuilderAPI_Copy pairs): every named
/// shape re-stores under its result name (the ocad bodies are owned
/// values, so the copy is deep). The `-n`/`-m` flags are accepted; the
/// ocad carriers carry no shared-geometry or mesh distinction.
pub fn tcopy(session: &mut Session, args: &[String]) -> Result<String, String> {
    let mut first = 0usize;
    for i in 0..2 {
        match args.get(i) {
            Some(a) if a.starts_with('-') => first = i + 1,
            _ => break,
        }
    }
    let mut i = first;
    while i + 1 < args.len() {
        if let Some(body) = session.shape(&args[i]) {
            session.set_shape(&args[i + 1], body);
        }
        i += 2;
    }
    Ok(String::new())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tcopy_tests {
    use super::*;

    /// The corpus form `tcopy a0 a1`: the copy answers under the new name
    /// while the source keeps its identity; the flags ride along.
    #[test]
    fn tcopy_pairs_deep_copy_under_the_result_names() {
        let mut s = Session::new();
        box_cmd(&mut s, &["a0".into(), "1".into(), "2".into(), "3".into()]).unwrap();
        tcopy(&mut s, &["a0".into(), "a1".into()]).unwrap();
        let src = s.shape("a0").expect("source kept");
        let dst = s.shape("a1").expect("result minted");
        assert_eq!(src.topo().len_faces(), dst.topo().len_faces());
        // The copy is a distinct value: mutating (translating) one leaves
        // the other in place.
        crate::transform::ttranslate(&mut s, &["a1".into(), "10".into(), "0".into(), "0".into()])
            .unwrap();
        let p_src = s
            .shape("a0")
            .unwrap()
            .point(ocad_topo::VertexId(0))
            .unwrap();
        let p_dst = s
            .shape("a1")
            .unwrap()
            .point(ocad_topo::VertexId(0))
            .unwrap();
        assert_eq!(p_src.x, 0.0);
        assert_eq!(p_dst.x, 10.0);

        // The flag tail is consumed; several pairs walk two at a time.
        box_cmd(&mut s, &["b".into(), "1".into(), "1".into(), "1".into()]).unwrap();
        tcopy(
            &mut s,
            &[
                "-m".into(),
                "a0".into(),
                "a2".into(),
                "b".into(),
                "b2".into(),
            ],
        )
        .unwrap();
        assert!(s.shape("a2").is_some());
        assert!(s.shape("b2").is_some());
        // An odd trailing name copies nothing and stays silent.
        tcopy(&mut s, &["b".into()]).unwrap();
    }
}
