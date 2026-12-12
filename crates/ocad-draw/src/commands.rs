//! Batch 0 command surface: `box` and `nbshapes` (each a port of its OCCT
//! DRAW implementation over the ocad kernel) plus the variable plumbing
//! (`dset`/`dval`/`isdraw`/`protect`) and the no-op whitelist.
//!
//! Handlers receive the argument vector WITHOUT the command word (so
//! `args[0]` is OCCT's `a[1]`) and return the Tcl result text. An
//! `Err(String)` is the DRAW failure path (`return 1`), which the prelude
//! raises as a Tcl error so `catch` behaves as it does under DRAWEXE.

use ocad_brep::Body;

use crate::bodies::box_body;
use crate::session::{Session, draw_real};

// ---------------------------------------------------------------------------
// box — OCCT src/Draw/TKTopTest/BRepTest/BRepTest_PrimitiveCommands.cxx
// L38-L186, the two plain numeric forms (the corpus's box-on-box slice).
// ---------------------------------------------------------------------------

pub fn box_cmd(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];

    // OCCT L50-L126: the flag scan (-min/-max/-size pairs, the preview
    // toggle) around the consecutive numeric forms (exactly 6 = origin +
    // sizes, exactly 3 = sizes at the origin). The preview form builds the
    // same complete box (OCCT 0031336 made BRepPreviewAPI_MakeBox produce a
    // full planar box, which is what the preview grid's checknbshapes
    // asserts on).
    let mut origin = [0.0f64; 3];
    let mut sizes = [0.0f64; 3];
    let mut numeric_origin = false;
    let mut i = 1usize;
    while i < args.len() {
        let flag = args[i].to_lowercase();
        let triple_at =
            |args: &[String], at: usize, session: &mut Session| -> Result<[f64; 3], String> {
                let mut out = [0.0f64; 3];
                for (k, slot) in out.iter_mut().enumerate() {
                    *slot = draw_real(session, args.get(at + k).ok_or("Syntax error")?)
                        .ok_or("Syntax error")?;
                }
                Ok(out)
            };
        if flag == "-min" {
            origin = triple_at(args, i + 1, session)?;
            i += 4;
        } else if flag == "-max" {
            let hi = triple_at(args, i + 1, session)?;
            for (k, slot) in sizes.iter_mut().enumerate() {
                *slot = (hi[k] - origin[k]).abs();
            }
            numeric_origin = true;
            i += 4;
        } else if flag == "-size" {
            let given = triple_at(args, i + 1, session)?;
            for (k, slot) in sizes.iter_mut().enumerate() {
                *slot = given[k].abs();
            }
            i += 4;
        } else if flag == "-preview" || flag == "-dir" || flag == "-xdir" {
            // The preview toggle carries no payload; the axis-form box
            // (-dir/-xdir) is not wired yet and errors below through the
            // numeric-form check.
            i += if flag == "-preview" { 1 } else { 4 };
        } else {
            // The numeric scan: consume consecutive numbers, require 6 or 3.
            let mut count = 0usize;
            while i + count < args.len() && draw_real(session, &args[i + count]).is_some() {
                count += 1;
            }
            match count {
                6 => {
                    for (k, slot) in sizes.iter_mut().enumerate() {
                        origin[k] = draw_real(session, &args[i + k]).unwrap_or(0.0);
                        *slot = draw_real(session, &args[i + 3 + k]).unwrap_or(0.0).abs();
                    }
                    numeric_origin = true;
                }
                3 => {
                    for (k, slot) in sizes.iter_mut().enumerate() {
                        *slot = draw_real(session, &args[i + k]).unwrap_or(0.0).abs();
                    }
                }
                _ => return Err("Syntax error".to_string()),
            }
            i += count;
        }
    }
    let _ = numeric_origin;
    // The degenerate previews (edge / vertex / rectangle) need low-dimension
    // shapes the kernel does not host; refuse structurally instead of
    // panicking on a zero-length edge direction.
    if sizes.iter().any(|&s| s <= 0.0) {
        return Err("degenerate box: a size is not positive".to_string());
    }
    let lo = origin;
    let hi = [
        origin[0] + sizes[0],
        origin[1] + sizes[1],
        origin[2] + sizes[2],
    ];
    let body: Body = box_body(lo, hi);
    session.set_shape(name, body);
    Ok(String::new())
}

// ---------------------------------------------------------------------------
// dset — OCCT src/Draw/TKDraw/Draw/Draw_VariableCommands.cxx L575-L594 (`set`,
// registered as "dset" at L1440)
// ---------------------------------------------------------------------------

/// `Draw::Set(name, value)` stores a `Draw_Number`; the Tcl variable itself
/// holds the NAME (Draw::Set -> Tcl_SetVar(name, name)), so `$var` never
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
            val = draw_real(session, &args[i + 1])
                .ok_or_else(|| format!("syntax error: {:?} is not a number", args[i + 1]))?;
        }
        session.set_num(&args[i], val);
        i += 2;
    }
    Ok(crate::props::occt_double_17(val))
}

// ---------------------------------------------------------------------------
// dval — OCCT src/Draw/TKDraw/Draw/Draw_VariableCommands.cxx L444-L455
// (`value`, registered as "dval" at L1437)
// ---------------------------------------------------------------------------

/// DRAW scripts read a numeric variable back by NAME (`[dval x1]`), because
/// `Draw::Set` stores the name in the Tcl variable and keeps the number in
/// the drawable.
pub fn dval(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err("dval: expected exactly one variable name".to_string());
    }
    let value = draw_real(session, &args[0])
        .ok_or_else(|| format!("syntax error: {:?} is not a number", args[0]))?;
    Ok(crate::props::occt_double_17(value))
}

// ---------------------------------------------------------------------------
// isdraw — OCCT src/Draw/TKDraw/Draw/Draw_VariableCommands.cxx L636-L652
// ---------------------------------------------------------------------------

/// `Draw::Get(name)` returns a drawable for every DBRep entry and for the
/// real/text variables `Draw::Set` registers; anything else is null.
pub fn isdraw(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err("isdraw: expected exactly one variable name".to_string());
    }
    let present = session.vars.contains_key(&args[0]);
    Ok(if present { "1" } else { "0" }.to_string())
}

// ---------------------------------------------------------------------------
// protect — Draw_VariableCommands.cxx L380-L397 (the corpus begin scripts
// mark `SCALE`; the unset path and `dall` consult the mark)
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
// copy / renamevar — Draw_VariableCommands.cxx L521-L553 (one handler; the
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
/// (the corpus `checkview` legs reach `smallview`/`fit`/`xwd`/... through
/// OCCT's own StandardViews.tcl procs). They have no kernel effect, so the
/// runtime accepts them as no-ops: a corpus case's display calls exercise
/// the geometry instead of aborting the run on an unimplemented viewer. No
/// value is ever invented.
pub fn noop(_session: &mut Session, _args: &[String]) -> Result<String, String> {
    Ok(String::new())
}

// ---------------------------------------------------------------------------
// nbshapes — OCCT src/Draw/TKDraw/DBRep/DBRep.cxx L1020-L1057
// ---------------------------------------------------------------------------

pub fn nbshapes(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("nbshapes: no shape name given".to_string());
    }
    // L1031: the trailing "-t" selects the located-occurrence census; ocad
    // bodies carry no locations, so both keys count the same and the flag
    // only needs to be accepted.
    let mut out = String::new();
    for name in args {
        let Some(body) = session.shape(name) else {
            continue;
        };
        out.push_str(&format!("Number of shapes in {name}\n"));
        push_extent(&mut out, &extent_counts(&body));
    }
    Ok(out)
}

/// The sub-shape census of one ocad body in the `TopAbs_ShapeEnum` order
/// VERTEX, EDGE, WIRE, FACE, SHELL, SOLID, COMPSOLID, COMPOUND. WIRE counts
/// per-face loops (the per-face boundary chains a B-rep wire is).
fn extent_counts(body: &Body) -> [usize; 8] {
    let topo = body.topo();
    let mut wires = 0usize;
    for i in 0..topo.len_faces() {
        wires += topo
            .face_loops(ocad_topo::FaceId(i as u32))
            .unwrap_or(&[])
            .len();
    }
    [
        topo.len_vertices(),
        topo.len_edges(),
        wires,
        topo.len_faces(),
        topo.len_shells(),
        topo.len_solids(),
        0,
        0,
    ]
}

/// OCCT `DBRep::DumpExtent` (DBRep.cxx L986-L1014) line format.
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

#[cfg(test)]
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
}
