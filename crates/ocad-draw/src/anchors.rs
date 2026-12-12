//! Corpus-anchor unit tests: the geometry grid's DRAWEXE-verified chains,
//! replayed in-process (no tclsh) as fast regressions. Each test cites its
//! OCCT corpus case and the ground-truth number the DRAW harness accepts.

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::excessive_precision,
    clippy::float_cmp
)]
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

    // ------------------------------------------------------------------
    // The circ2d3Tan grid (tests/geometry/circ2d3Tan): one anchor per
    // constructor combination plus the three no-solution cases. Each cites
    // its corpus case; the ground-truth lengths are the DRAWEXE-8.0.2
    // values the corpus checklength legs carry.
    // ------------------------------------------------------------------

    fn len_of_solution(session: &mut Session, name: &str) -> f64 {
        crate::curves::length(session, &[name.to_string()])
            .unwrap()
            .lines()
            .next()
            .and_then(|l| l.rsplit(' ').next())
            .and_then(|v| v.parse::<f64>().ok())
            .expect("solution length")
    }

    /// Builds the three common argument shapes of the grid.
    fn qcirc(session: &mut Session, name: &str, x: f64, y: f64, r: f64) {
        call(
            session,
            crate::cirtan::qcircle,
            &[name, &x.to_string(), &y.to_string(), &r.to_string()],
        );
    }

    fn qline(session: &mut Session, name: &str, x: f64, y: f64, dx: f64, dy: f64) {
        call(
            session,
            crate::cirtan::qline,
            &[
                name,
                &x.to_string(),
                &y.to_string(),
                &dx.to_string(),
                &dy.to_string(),
            ],
        );
    }

    fn pt(session: &mut Session, name: &str, x: f64, y: f64) {
        call(
            session,
            crate::curves::point,
            &[name, &x.to_string(), &y.to_string()],
        );
    }

    /// CircleCircleCircle_11: eight solutions in OCCT order.
    #[test]
    fn circ2d3tan_ccc_11() {
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 0.0, 50.0);
        qcirc(&mut s, "c2", 20.0, 0.0, 10.0);
        qcirc(&mut s, "c3", 0.0, 20.0, 10.0);
        let log = crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "c2".into(), "c3".into()],
        )
        .unwrap();
        assert!(log.contains("circle: tan1_1"), "{log}");
        for (i, want) in [
            168.36566348025758,
            244.52937099154383,
            131.42863607625242,
            182.73062928272694,
            182.7306292827268,
            131.42863607625236,
            94.936311385359318,
            178.56704904481091,
        ]
        .iter()
        .enumerate()
        {
            let got = len_of_solution(&mut s, &format!("tan1_{}", i + 1));
            assert!((got - want).abs() < 1e-6, "tan1_{} {got} vs {want}", i + 1);
        }
    }

    /// CircleCircleLin_11: four solutions.
    #[test]
    fn circ2d3tan_ccl_11() {
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 0.0, 50.0);
        qcirc(&mut s, "c2", 20.0, 0.0, 10.0);
        qline(&mut s, "l1", -20.0, 0.0, 10.0, 20.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "c2".into(), "l1".into()],
        )
        .unwrap();
        let mut got: Vec<f64> = (1..=4)
            .map(|i| len_of_solution(&mut s, &format!("tan1_{i}")))
            .collect();
        got.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (g, w) in got.iter().zip([
            115.99869565347736,
            156.18117752496227,
            165.15717356376749,
            198.5849242626559,
        ]) {
            assert!((g - w).abs() < 1e-6, "{got:?}");
        }
    }

    /// CircleCirclePoint_12: three distinct solutions (951.90, 66.18, 190.20).
    #[test]
    fn circ2d3tan_ccp_12() {
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 0.0, 10.0);
        qcirc(&mut s, "c2", 30.0, 0.0, 20.0);
        pt(&mut s, "p1", 7.0, 30.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "c2".into(), "p1".into()],
        )
        .unwrap();
        for (i, want) in [951.90257403770727, 66.177052461460107, 190.20396243259333]
            .iter()
            .enumerate()
        {
            let got = len_of_solution(&mut s, &format!("tan1_{}", i + 1));
            assert!((got - want).abs() < 1e-6, "tan1_{} {got} vs {want}", i + 1);
        }
    }

    /// CircleCirclePoint_13: the near-duplicate pair the DRAWEXE-8.0.2
    /// binary keeps (centers 3.6e-15 apart; radii equal to the last ulp).
    #[test]
    fn circ2d3tan_ccp_13() {
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 0.0, 10.0);
        qcirc(&mut s, "c2", 30.0, 0.0, 20.0);
        pt(&mut s, "p1", 20.0, -10.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "c2".into(), "p1".into()],
        )
        .unwrap();
        for i in 1..=2 {
            let got = len_of_solution(&mut s, &format!("tan1_{i}"));
            assert!((got - 62.831853071795862).abs() < 1e-9, "tan1_{i} {got}");
        }
    }

    /// CircleCirclePoint_14: one r=20 plus the exact-duplicate r=60 pair.
    #[test]
    fn circ2d3tan_ccp_14() {
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 0.0, 10.0);
        qcirc(&mut s, "c2", 30.0, 0.0, 20.0);
        pt(&mut s, "p1", 30.0, -20.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "c2".into(), "p1".into()],
        )
        .unwrap();
        let want = [125.6637061435916, 376.99111854338514, 376.99111854338514];
        for (i, w) in want.iter().enumerate() {
            let got = len_of_solution(&mut s, &format!("tan1_{}", i + 1));
            assert!((got - w) / w.abs() < 1e-9, "tan1_{} {got} vs {w}", i + 1);
        }
    }

    /// CircleLinLin_11: four solutions.
    #[test]
    fn circ2d3tan_cll_11() {
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 120.0, 20.0);
        qline(&mut s, "l1", 0.0, 0.0, 10.0, 20.0);
        qline(&mut s, "l2", 0.0, 0.0, 10.0, -40.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "l1".into(), "l2".into()],
        )
        .unwrap();
        let mut got: Vec<f64> = (1..=4)
            .map(|i| len_of_solution(&mut s, &format!("tan1_{i}")))
            .collect();
        got.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (g, w) in got.iter().zip([
            163.75801021417183,
            235.02950419226329,
            321.80336707682847,
            461.86006847878718,
        ]) {
            assert!((g - w).abs() < 1e-6, "{got:?}");
        }
    }

    /// CircleLinPoint_11: two solutions.
    #[test]
    fn circ2d3tan_clp_11() {
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 0.0, 10.0);
        qline(&mut s, "l1", 0.0, 0.0, 10.0, 20.0);
        pt(&mut s, "p1", 50.0, 10.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "l1".into(), "p1".into()],
        )
        .unwrap();
        let mut got: Vec<f64> = (1..=2)
            .map(|i| len_of_solution(&mut s, &format!("tan1_{i}")))
            .collect();
        got.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (g, w) in got.iter().zip([132.07599572229086, 563.33998470950314]) {
            assert!((g - w).abs() < 1e-6, "{got:?}");
        }
    }

    /// CirclePointPoint_11 / _13 / _15: two-solution families.
    #[test]
    fn circ2d3tan_cpp_11_13_15() {
        // _11: 50*pi and 5*pi.
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 0.0, 10.0);
        pt(&mut s, "p1", 20.0, 0.0);
        pt(&mut s, "p2", 15.0, 5.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "p1".into(), "p2".into()],
        )
        .unwrap();
        let mut got: Vec<f64> = (1..=2)
            .map(|i| len_of_solution(&mut s, &format!("tan1_{i}")))
            .collect();
        got.sort_by(|a, b| b.partial_cmp(a).unwrap());
        assert!((got[0] - 157.07963267948966).abs() < 1e-9, "{got:?}");
        assert!((got[1] - 31.415926535897931).abs() < 1e-9, "{got:?}");

        // _13: two coincident r=25.
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 0.0, 10.0);
        pt(&mut s, "p1", 20.0, 0.0);
        pt(&mut s, "p2", 0.0, 10.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "p1".into(), "p2".into()],
        )
        .unwrap();
        for i in 1..=2 {
            let got = len_of_solution(&mut s, &format!("tan1_{i}"));
            assert!((got - 157.07963267948978).abs() < 1e-9, "tan1_{i} {got}");
        }

        // _15: diametric points, two coincident r=25.
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 0.0, 10.0);
        pt(&mut s, "p1", 20.0, 0.0);
        pt(&mut s, "p2", -20.0, 0.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "p1".into(), "p2".into()],
        )
        .unwrap();
        for i in 1..=2 {
            let got = len_of_solution(&mut s, &format!("tan1_{i}"));
            assert!((got - 157.07963267948966).abs() < 1e-9, "tan1_{i} {got}");
        }
    }

    /// CirclePointPoint_12 / _14 / _23: the no-solution cases — the Tcl
    /// result is EMPTY (the corpus judges `llength $log == 0`) and the
    /// not-done note never reaches the result.
    #[test]
    fn circ2d3tan_no_solution_cases() {
        for (p1, p2) in [("20 0", "10 0"), ("20 0", "5 5"), ("5 0", "-10 0")] {
            let mut s = Session::new();
            qcirc(&mut s, "c1", 0.0, 0.0, 10.0);
            let p1_parts: Vec<&str> = p1.split(' ').collect();
            let p2_parts: Vec<&str> = p2.split(' ').collect();
            pt(
                &mut s,
                "p1",
                p1_parts[0].parse().unwrap(),
                p1_parts[1].parse().unwrap(),
            );
            pt(
                &mut s,
                "p2",
                p2_parts[0].parse().unwrap(),
                p2_parts[1].parse().unwrap(),
            );
            let log = crate::cirtan::circ2d3_tan(
                &mut s,
                &["tan1".into(), "c1".into(), "p1".into(), "p2".into()],
            )
            .unwrap();
            assert!(
                log.is_empty(),
                "log must be empty for p1={p1} p2={p2}: {log}"
            );
        }
    }

    /// CirclePointPoint_21 / _22 / _24 / _31: mixed two-solution and
    /// one-solution families.
    #[test]
    fn circ2d3tan_cpp_21_22_24_31() {
        // _21: two solutions.
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 0.0, 10.0);
        pt(&mut s, "p1", 5.0, 0.0);
        pt(&mut s, "p2", 0.0, 5.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "p1".into(), "p2".into()],
        )
        .unwrap();
        let mut got: Vec<f64> = (1..=2)
            .map(|i| len_of_solution(&mut s, &format!("tan1_{i}")))
            .collect();
        got.sort_by(|a, b| b.partial_cmp(a).unwrap());
        assert!((got[0] - 45.424379479936995).abs() < 1e-9, "{got:?}");
        assert!((got[1] - 26.383452602115419).abs() < 1e-9, "{got:?}");

        // _22: the point ON the circle, two coincident r=5.
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 0.0, 10.0);
        pt(&mut s, "p1", 5.0, 0.0);
        pt(&mut s, "p2", 0.0, 0.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "p1".into(), "p2".into()],
        )
        .unwrap();
        for i in 1..=2 {
            let got = len_of_solution(&mut s, &format!("tan1_{i}"));
            assert!((got - 31.415926535897931).abs() < 1e-9, "tan1_{i} {got}");
        }

        // _24: one solution.
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 0.0, 10.0);
        pt(&mut s, "p1", 5.0, 0.0);
        pt(&mut s, "p2", 0.0, 10.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "p1".into(), "p2".into()],
        )
        .unwrap();
        assert!(crate::commands::isdraw(&mut s, &["tan1_1".into()]).unwrap() == "1");
        // The corpus checks tan1_1 only; whether a second solution exists is
        // not part of the verdict.
        let got = len_of_solution(&mut s, "tan1_1");
        assert!((got - 39.269908169872416).abs() < 1e-9, "{got}");

        // _31: points ON the circle, one r=10.
        let mut s = Session::new();
        qcirc(&mut s, "c1", 0.0, 0.0, 10.0);
        pt(&mut s, "p1", 10.0, 0.0);
        pt(&mut s, "p2", 0.0, 10.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "c1".into(), "p1".into(), "p2".into()],
        )
        .unwrap();
        let got = len_of_solution(&mut s, "tan1_1");
        assert!((got - 62.831853071795862).abs() < 1e-9, "{got}");
    }

    /// LinLinLin_11 / LinLinPoint_11 / LinPointPoint_11: the line families.
    #[test]
    fn circ2d3tan_line_families() {
        // LLL_11: four solutions.
        let mut s = Session::new();
        qline(&mut s, "l1", 0.0, 0.0, 10.0, 20.0);
        qline(&mut s, "l2", 0.0, 0.0, 10.0, -40.0);
        qline(&mut s, "l3", 160.0, 0.0, -40.0, 10.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "l1".into(), "l2".into(), "l3".into()],
        )
        .unwrap();
        let mut got: Vec<f64> = (1..=4)
            .map(|i| len_of_solution(&mut s, &format!("tan1_{i}")))
            .collect();
        got.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (g, w) in got.iter().zip([
            63.235238531994284,
            131.38343888467227,
            213.09795279419643,
            284.90187851033369,
        ]) {
            assert!((g - w).abs() < 1e-6, "{got:?}");
        }

        // LLP_11: two solutions.
        let mut s = Session::new();
        qline(&mut s, "l1", 0.0, 0.0, 10.0, 20.0);
        qline(&mut s, "l2", 0.0, 0.0, 10.0, -40.0);
        pt(&mut s, "p1", 10.0, 80.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "l1".into(), "l2".into(), "p1".into()],
        )
        .unwrap();
        let mut got: Vec<f64> = (1..=2)
            .map(|i| len_of_solution(&mut s, &format!("tan1_{i}")))
            .collect();
        got.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (g, w) in got.iter().zip([130.52381207643296, 269.03484941268533]) {
            assert!((g - w).abs() < 1e-6, "{got:?}");
        }

        // LPP_11: two solutions.
        let mut s = Session::new();
        qline(&mut s, "l1", 0.0, 0.0, 10.0, 20.0);
        pt(&mut s, "p1", 10.0, 10.0);
        pt(&mut s, "p2", 100.0, 10.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "l1".into(), "p1".into(), "p2".into()],
        )
        .unwrap();
        let mut got: Vec<f64> = (1..=2)
            .map(|i| len_of_solution(&mut s, &format!("tan1_{i}")))
            .collect();
        got.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (g, w) in got.iter().zip([282.77131205819785, 419.71016104587477]) {
            assert!((g - w).abs() < 1e-6, "{got:?}");
        }
    }

    /// PointPointPoint_11: the circumcircle.
    #[test]
    fn circ2d3tan_ppp_11() {
        let mut s = Session::new();
        pt(&mut s, "p1", 0.0, 50.0);
        pt(&mut s, "p2", 30.0, 20.0);
        pt(&mut s, "p3", 150.0, 150.0);
        crate::cirtan::circ2d3_tan(
            &mut s,
            &["tan1".into(), "p1".into(), "p2".into(), "p3".into()],
        )
        .unwrap();
        let got = len_of_solution(&mut s, "tan1_1");
        assert!((got - 566.81157580298293).abs() < 1e-6, "{got}");
    }
}
