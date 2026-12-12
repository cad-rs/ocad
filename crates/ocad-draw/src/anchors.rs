//! Corpus-anchor unit tests: the geometry grid's DRAWEXE-verified chains,
//! replayed in-process (no tclsh) as fast regressions. Each test cites its
//! OCCT corpus case and the ground-truth number the DRAW harness accepts.

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod corpus_anchors {
    use crate::session::Session;

    /// Runs one DRAW command against a fresh session (the single-command
    /// dispatch the runtime server performs).
    fn call(
        session: &mut Session,
        handler: fn(&mut Session, &[String]) -> Result<String, String>,
        argv: &[&str],
    ) {
        let owned: Vec<String> = argv.iter().map(|s| s.to_string()).collect();
        handler(session, &owned).unwrap();
    }

    /// numeric helper for the length assertions
    fn length_of(session: &mut Session, name: &str) -> f64 {
        let text = crate::curves::length(session, &[name.to_string()]).unwrap();
        // "The length <name> is <value>\n"
        text.lines()
            .next()
            .and_then(|l| l.rsplit(' ').next())
            .and_then(|v| v.parse::<f64>().ok())
            .expect("length text")
    }

    /// circle B1 (tests/geometry/circle/B1): circle r=20 -> offset +10 ->
    /// 2dlmirror across the y axis -> 62.83185307179586. The mirror flips
    /// the offset side (offsetValue *= |scale|, Geom2d_OffsetCurve.cxx
    /// L414-L419).
    #[test]
    fn circle_b1_offset_mirror_chain() {
        let mut s = Session::new();
        call(
            &mut s,
            crate::curves::circle,
            &["c", "-40", "0", "1", "0", "20"],
        );
        call(&mut s, crate::curves::offset, &["result", "c", "10"]);
        call(
            &mut s,
            crate::curves::lmirror2d,
            &["result", "0", "0", "0", "1"],
        );
        let l = length_of(&mut s, "result");
        assert!((l - 62.83185307179586).abs() < 1e-6, "{l}");
    }

    /// circle B9: trim [pi, pi/2] crosses the seam FORWARD on a periodic
    /// basis (OCCT SetTrim L114-L124) — 3/4 turn = 30*pi.
    #[test]
    fn circle_b9_seam_crossing_trim() {
        let mut s = Session::new();
        call(
            &mut s,
            crate::curves::circle,
            &["c4", "30", "30", "1", "0", "20"],
        );
        call(&mut s, crate::curves::trim, &["result", "c4", "pi", "pi/2"]);
        let l = length_of(&mut s, "result");
        assert!((l - 94.24777960769379).abs() < 1e-6, "{l}");
    }

    /// ellipse A6 (2d-dir form): the direction pair is the X AXIS, y closes
    /// at +90 — a=0.2, b=0.1 perimeter.
    #[test]
    fn ellipse_a6_axis_form() {
        let mut s = Session::new();
        call(
            &mut s,
            crate::curves::ellipse,
            &["result", "0", "0", "1", "0", "0.2", "0.1"],
        );
        let l = length_of(&mut s, "result");
        assert!((l - 0.9688448217452711).abs() < 1e-6, "{l}");
    }

    /// parabola A1: trim [-1, 1] on focal 2 -> 2.0206422525934426 (the
    /// converted spline in the corpus; the carrier length matches).
    #[test]
    fn parabola_a1_trimmed_length() {
        let mut s = Session::new();
        call(
            &mut s,
            crate::curves::parabola,
            &["para", "0", "0", "0", "0", "0", "1", "2"],
        );
        call(&mut s, crate::curves::trim, &["para2", "para", "-1", "1"]);
        let l = length_of(&mut s, "para2");
        assert!((l - 2.0206422525934426).abs() < 1e-6, "{l}");
    }

    /// hyperbola A3 dump fields (2d-dir): the checkdump regexp chain reads
    /// Center/XAxis/YAxis/Radii in OCCT's field format.
    #[test]
    fn hyperbola_a3_dump_fields() {
        let mut s = Session::new();
        call(
            &mut s,
            crate::curves::hyperbola,
            &["result", "0", "0", "1", "0", "20", "10"],
        );
        let text = crate::curves::dump(&mut s, &["result".to_string()]).unwrap();
        for field in [
            "Center :0, 0",
            "XAxis  :1, 0",
            "YAxis  :0, 1",
            "Radii  :20, 10",
        ] {
            assert!(text.contains(field), "{field} missing in:\n{text}");
        }
    }

    /// box -preview with zero extents creates the low-dimension shape
    /// (OCCT 0031336): all-zero -> vertex body.
    #[test]
    fn box_preview_zero_extents_stores_a_vertex() {
        let mut s = Session::new();
        call(
            &mut s,
            crate::commands::box_cmd,
            &["vertex1", "0", "0", "0", "0", "0", "0", "-preview"],
        );
        assert_eq!(
            crate::commands::isdraw(&mut s, &["vertex1".to_string()]).unwrap(),
            "1"
        );
        let text = crate::commands::nbshapes(&mut s, &["vertex1".to_string()]).unwrap();
        assert!(text.contains(" VERTEX    : 1"), "{text}");
        assert!(text.contains(" FACE      : 0"), "{text}");
    }

    /// box preview with one extent: an edge body (2 vertices, 1 edge).
    #[test]
    fn box_preview_one_extent_stores_an_edge() {
        let mut s = Session::new();
        call(
            &mut s,
            crate::commands::box_cmd,
            &["edge1", "0", "0", "0", "10", "0", "0", "-preview"],
        );
        let text = crate::commands::nbshapes(&mut s, &["edge1".to_string()]).unwrap();
        assert!(text.contains(" VERTEX    : 2"), "{text}");
        assert!(text.contains(" EDGE      : 1"), "{text}");
    }

    /// box preview with two extents: a planar rectangle (4 vertices, 4
    /// edges, 1 face).
    #[test]
    fn box_preview_two_extents_store_a_rectangle() {
        let mut s = Session::new();
        call(
            &mut s,
            crate::commands::box_cmd,
            &["rect1", "0", "0", "0", "20", "10", "0", "-preview"],
        );
        let text = crate::commands::nbshapes(&mut s, &["rect1".to_string()]).unwrap();
        assert!(text.contains(" VERTEX    : 4"), "{text}");
        assert!(text.contains(" EDGE      : 4"), "{text}");
        assert!(text.contains(" FACE      : 1"), "{text}");
        assert!(text.contains(" SOLID     : 0"), "{text}");
    }
}
