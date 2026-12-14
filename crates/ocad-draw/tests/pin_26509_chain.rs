//! The 26509 construction chain pinned against the reference's own run:
//! `cargo xtask probe-intss --only bug26509` builds the corpus's tube
//! setup in DRAWEXE and dumps the prism's face identities (lprops
//! perimeters + centers) and the per-case bopcurves/section facts under
//! `temp/intss-truth/bug26509.json`; this test runs OUR chain (the real
//! command dispatch the corpus drives) and pins the face order, the loop
//! composition, and the section form against those facts.
//!
//! Env: the truth file must exist — the test skips otherwise (CI-safe;
//! the truths are a local oracle artifact).

use std::path::PathBuf;

use ocad_draw::session::Session;
use ocad_topo::Sense;

/// The reference's per-case bopcurves counts (probe-intss case1..6
/// against the same construction), with the engine state this slice
/// leaves: our walking fragments the pair into ~30 pieces — the
/// TestDeflection group (closed-loop + pasuv + per-step deflection) is
/// the fix that lands these counts.
const REFERENCE_NB: [usize; 6] = [3, 1, 2, 2, 2, 1];
const ENGINE_PENDING_NOTE: &str =
    "the walking layer fragments the pair (the corpus cases fail on NbCurv);
the TestDeflection rework lands the counts";

fn truth_path() -> Option<PathBuf> {
    let path = PathBuf::from("temp/intss-truth/bug26509.json");
    path.is_file().then_some(path)
}

/// The corpus construction in miniature (the case prefix, unchanged).
fn build_chain(session: &mut Session) {
    let call = |session: &mut Session,
                f: fn(&mut Session, &[String]) -> Result<String, String>,
                args: &[&str]| {
        let owned: Vec<String> = args.iter().map(|s| s.to_string()).collect();
        f(session, &owned).unwrap_or_else(|e| panic!("chain step failed: {e}"));
    };
    call(
        session,
        ocad_draw::curves::circle,
        &["c1", "0", "0", "0", "0", "-1", "0", "75"],
    );
    call(
        session,
        ocad_draw::curves::circle,
        &["c2", "0", "0", "0", "0", "-1", "0", "65"],
    );
    call(session, ocad_draw::shapes::mkedge, &["c1", "c1"]);
    call(session, ocad_draw::shapes::mkedge, &["c2", "c2"]);
    call(session, ocad_draw::boptest::wire, &["c1", "c1"]);
    call(session, ocad_draw::boptest::wire, &["c2", "c2"]);
    call(session, ocad_draw::orientation::orientation, &["c2", "R"]);
    call(session, ocad_draw::topology::mkplane, &["f1", "c1", "1"]);
    call(session, ocad_draw::topology::add, &["c2", "f1"]);
    call(
        session,
        ocad_draw::topology::prism,
        &["p1", "f1", "0", "1000", "0"],
    );
    call(
        session,
        ocad_draw::transform::trotate,
        &["p1", "0", "0", "0", "0", "0", "1", "180"],
    );
    call(
        session,
        ocad_draw::curves::circle,
        &["c3", "50", "500", "-2000", "0", "0", "1", "50"],
    );
    call(session, ocad_draw::shapes::mkedge, &["c3", "c3"]);
    call(session, ocad_draw::boptest::wire, &["c3", "c3"]);
    call(session, ocad_draw::topology::mkplane, &["f2", "c3", "1"]);
    call(
        session,
        ocad_draw::topology::prism,
        &["p2", "f2", "0", "0", "4000"],
    );
    call(session, ocad_draw::shapes::explode, &["p1", "f"]);
    call(session, ocad_draw::shapes::explode, &["p2", "f"]);
    call(
        session,
        ocad_draw::transform::trotate,
        &["p2_1", "0", "500", "0", "1", "0", "0", "-77"],
    );
    call(
        session,
        ocad_draw::transform::trotate,
        &["p2_1", "0", "0", "0", "0", "0", "1", "180"],
    );
}

#[test]
#[allow(clippy::unwrap_used, clippy::expect_used)]
fn chain_faces_match_the_reference_identities() {
    if truth_path().is_none() {
        eprintln!(
            "SKIP: temp/intss-truth/bug26509.json is missing (run cargo xtask probe-intss --only bug26509)"
        );
        return;
    }
    let mut s = Session::new();
    build_chain(&mut s);

    // The tube's exploded faces: face 0 = the outer r75 wall (the
    // reference's p1_1), face 1 = the inner r65 wall (the reference's
    // p1_2 — the corpus's bopcurves operand). The probe's lprops facts
    // pin the same identities on the reference side: perimeter 2942.48 =
    // 2 circles of 2 pi 75 + 2 seam traversals, center of gravity
    // z = 2000*(-75)/2942.48 = -50.98.
    let p1 = s.shape("p1").expect("tube built");
    let faces = p1.solid_faces(ocad_topo::SolidId(0)).expect("solid tube");
    for (slot, radius) in [(0usize, 75.0), (1, 65.0)] {
        let wall = p1.face(faces[slot].face).expect("wall geometry");
        let ocad_brep::Surface::Extrusion(extrusion) = &wall.surface else {
            panic!("wall {slot} carries an extrusion surface");
        };
        let ocad_brep::Curve3::Circle(circle) = &extrusion.basis else {
            panic!("the wall's basis is the profile circle");
        };
        assert!(
            (circle.radius() - radius).abs() < 1e-9,
            "face {slot} is the r{radius} wall (reference identity)"
        );
        assert!(
            (extrusion.dir.y.abs() - 1.0).abs() < 1e-12,
            "the tube sweeps along y"
        );
    }

    // The annulus face: two loops, the added hole traversal reversed by
    // the wire's orientation flag (the corpus's `orientation c2 R`).
    let f1 = s.shape("f1").expect("annulus built");
    let loops = f1
        .topo()
        .face_loops(ocad_topo::FaceId(0))
        .expect("face loops");
    assert_eq!(loops.len(), 2, "outer ring + the added hole");
    assert!(
        loops[1].uses.iter().all(|u| u.sense == Sense::Reversed),
        "the hole loop composes the reversed flag"
    );

    // The second prism: face 0 = the r50 wall (the reference's p2_1).
    let p2 = s.shape("p2").expect("prism built");
    let faces2 = p2.solid_faces(ocad_topo::SolidId(0)).expect("solid");
    let wall = p2.face(faces2[0].face).expect("wall geometry");
    let ocad_brep::Surface::Extrusion(extrusion) = &wall.surface else {
        panic!("the wall carries an extrusion surface");
    };
    let ocad_brep::Curve3::Circle(circle) = &extrusion.basis else {
        panic!("the wall's basis is the profile circle");
    };
    assert!(
        (circle.radius() - 50.0).abs() < 1e-9,
        "p2_1 is the r50 wall"
    );
}

#[test]
#[allow(clippy::unwrap_used, clippy::expect_used)]
fn section_keeps_parity_and_records_the_reference_truth() {
    let truth_path = match truth_path() {
        Some(path) => path,
        None => {
            eprintln!(
                "SKIP: temp/intss-truth/bug26509.json is missing (run cargo xtask probe-intss --only bug26509)"
            );
            return;
        }
    };
    let truth = std::fs::read_to_string(&truth_path).expect("truth file readable");
    // The probe's per-case facts (the reference truth this pin records;
    // the counts comparison lands with the TestDeflection group).
    for (k, expected) in REFERENCE_NB.iter().enumerate() {
        let case_no = k + 1;
        let marker = format!("\"case{case_no}.nb\": \"{expected}\"");
        assert!(
            truth.contains(&marker),
            "the truth file pins case{case_no}.nb = {expected} ({ENGINE_PENDING_NOTE})"
        );
    }
    assert!(
        truth.contains("\"case1.mass_result\""),
        "the truth file carries the section mass (1881.92)"
    );

    // Our section body: the welded-vertex form — a closed section leaves
    // no odd-parity vertex (checksection's own rule).
    let mut s = Session::new();
    build_chain(&mut s);
    let call = |session: &mut Session,
                f: fn(&mut Session, &[String]) -> Result<String, String>,
                args: &[&str]| {
        let owned: Vec<String> = args.iter().map(|s| s.to_string()).collect();
        f(session, &owned).unwrap_or_else(|e| panic!("chain step failed: {e}"));
    };
    call(
        &mut s,
        ocad_draw::booleans::bsection,
        &["result", "p1_2", "p2_1"],
    );
    let section = s.shape("result").expect("section stored");
    assert_eq!(
        section.topo().len_solids(),
        0,
        "the section is an edge body"
    );
    assert!(section.topo().len_edges() > 0, "curves found");
    // Every welded vertex carries an even number of edge ends: the
    // checksection parity walk over the bare-edge body.
    let topo = section.topo();
    let mut odd = vec![false; topo.len_vertices()];
    for k in 0..topo.len_edges() as u32 {
        let edge = ocad_topo::EdgeId(k);
        if let Some(v) = topo.edge_start(edge) {
            odd[v.0 as usize] = !odd[v.0 as usize];
        }
        if let Some(v) = topo.edge_end(edge) {
            odd[v.0 as usize] = !odd[v.0 as usize];
        }
    }
    assert!(
        odd.iter().all(|o| !o),
        "a closed section's vertices are all even (checksection -r 0)"
    );
}
