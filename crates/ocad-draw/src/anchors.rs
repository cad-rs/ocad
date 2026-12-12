//! Corpus-anchor unit tests: the geometry grid's reference-verified chains,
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
    /// the offset side (offsetValue *= |scale| per the reference offset
    /// curve).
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
    /// basis (the reference trim) — 3/4 turn = 30*pi.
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
    // its corpus case; the ground-truth lengths are the 8.0.2
    // reference-interpreter values the corpus checklength legs carry.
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

    /// CircleCirclePoint_13: the near-duplicate pair the 8.0.2 reference
    /// interpreter keeps (centers 3.6e-15 apart; radii equal to the last ulp).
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

    // ------------------------------------------------------------------
    // restore / project / revsurf (the WP0.5 restore slice). The .rle
    // bodies are the corpus dataset files verbatim (7.9.0 tree); each
    // anchor writes them to a temp file the `restore` handler reads.
    // ------------------------------------------------------------------

    /// Writes one .rle payload to a private temp file and restores it.
    fn restore_text(session: &mut Session, name: &str, header: &str, body: &str) {
        let path = std::env::temp_dir().join(format!(
            "ocad_anchor_{}_{}_{}.rle",
            name,
            std::process::id(),
            body.len()
        ));
        std::fs::write(&path, format!("{header}\n{body}\n0\n\n")).expect("write the rle fixture");
        let file = path.to_string_lossy().into_owned();
        crate::restore::restore(session, &[file, name.to_string()]).expect("restore");
        let _ = std::fs::remove_file(path);
    }

    /// project/A1 (pro5075 curve1 onto the trimmed cylinder): checklength
    /// -l 0.062450996195736283 (1% bar; the 8.0.2 reference answers
    /// 0.0624698...). The pcurve is the interpolated analytic projection.
    #[test]
    fn project_a1_cylinder_pcurve_length() {
        const CURVE: &str = "8 0 4\n7 0 0  5 21 5  0.416540965 0.00376147524 -0.00876296072  0.416540706 0.00376260341 -0.00875942192  0.416540447 0.00376373157 -0.00875588311  0.416540188 0.0037648597 -0.00875234427  0.41653993 0.00376598781 -0.00874880539  0.416539672 0.00376711591 -0.00874526652  0.416494365 0.00396306044 -0.00812627927  0.416449596 0.0041102037 -0.00749147879  0.416400763 0.00419998738 -0.00684330673  0.416350145 0.00425401155 -0.00619561348  0.416284192 0.00419945278 -0.00554889586  0.416269139 0.0041869751 -0.00540134301  0.416252289 0.00416089827 -0.0052558707  0.416235499 0.00413571539 -0.00510986092  0.416220089 0.00412016932 -0.00496278561  0.416205304 0.00410875015 -0.00481523022  0.416195705 0.00410133677 -0.00471943655  0.416186369 0.00409566274 -0.00462344056  0.416177081 0.00409032107 -0.00452715588  0.416167555 0.00408276953 -0.00443176681  0.416156494 0.00406487061 -0.00433726567 \n 0 6 1 5 2 5 3 5 4 6";
        const SURFACE: &str = "10 0 6.28318530717959 0 0.051\n2 0.4388258375 0.00166219985 -0.0064765661185 -0.122577458099083 -0.246717072055912 0.961304037816405 0.0312066449680352 -0.969087553503891 -0.244735487728449 -0.991968201141451 -1.9822082645421e-08 -0.126487501059168 0.0224999995856673";
        let mut s = Session::new();
        restore_text(&mut s, "curv1", "DrawTrSurf_Curve", CURVE);
        restore_text(&mut s, "surf1", "DrawTrSurf_Surface", SURFACE);
        call(
            &mut s,
            crate::project::project,
            &["result", "curv1", "surf1", "-v", "50"],
        );
        let l = length_of(&mut s, "result");
        assert!(
            (l - 0.062450996195736283).abs() < 0.062450996195736283 * 0.01,
            "A1 length {l}"
        );
    }

    /// project/A4 (pro5103: a straight segment onto the trimmed cylinder,
    /// 0.0074999999675910405) — the degree-1 basis exercises the seam-free
    /// small-window case.
    #[test]
    fn project_a4_line_on_cylinder_pcurve_length() {
        const CURVE: &str = "8 0 1\n7 0 0  1 2 2  0.346664943 -0.383313784 -0.0810931337  0.342631864 -0.38314807 -0.0874142738 \n 0 2 1 2";
        const SURFACE: &str = "10 0 6.28318530717959 -0.01 0.01\n2 0.3398434595 -0.383812038 -0.0767538823 -0.537743868990365 0.0220952000954756 -0.842818683641988 0.842158492954775 0.0615128402896616 -0.535710036515689 -0.0400075506300438 0.997861700142981 0.051685813143889 0.0080999998087463";
        let mut s = Session::new();
        restore_text(&mut s, "curv1", "DrawTrSurf_Curve", CURVE);
        restore_text(&mut s, "surf1", "DrawTrSurf_Surface", SURFACE);
        call(
            &mut s,
            crate::project::project,
            &["result", "curv1", "surf1"],
        );
        let l = length_of(&mut s, "result");
        assert!(
            (l - 0.0074999999675910405).abs() < 0.0074999999675910405 * 0.01,
            "A4 length {l}"
        );
    }

    /// project/A3 (pro5102: a BSpline onto the trimmed CONE, crossing the
    /// u seam — 3.1415926535897993). The seam walk keeps u continuous; the
    /// 2D length is invariant under the 2-pi frame shift.
    #[test]
    fn project_a3_cone_seam_crossing_pcurve_length() {
        const CURVE: &str = "8 0 1\n7 0 0  8 9 2  0.357240778 -0.315870965 -0.059336516  0.357740686 -0.328339855 -0.0599819894  0.358383452 -0.340513238 -0.0662287344  0.359051138 -0.349459605 -0.0779103299  0.359580806 -0.352352962 -0.0930783217  0.35981503 -0.347877448 -0.107864631  0.359717954 -0.337749245 -0.118558229  0.359360855 -0.324984196 -0.123513249  0.358860927 -0.312515346 -0.122867033 \n 0 9 1 9";
        const SURFACE: &str = "10 0 6.28318530717959 -0.01 0.05\n3 0.3530564775 -0.314386271 -0.0912393411 0.998875003867628 0.0386231001495384 0.0275133201065311 -0.0254582222287542 -0.0527284026611121 0.998284325467328 -0.0400075689013603 0.997861699679693 0.0516858079452819 0.030000000076373\n0.349065783320438";
        let mut s = Session::new();
        restore_text(&mut s, "curv1", "DrawTrSurf_Curve", CURVE);
        restore_text(&mut s, "surf1", "DrawTrSurf_Surface", SURFACE);
        call(
            &mut s,
            crate::project::project,
            &["result", "curv1", "surf1"],
        );
        let l = length_of(&mut s, "result");
        assert!(
            (l - 3.1415926535897993).abs() < 3.1415926535897993 * 0.01,
            "A3 length {l}"
        );
    }

    /// revsurf/A1 end to end: restore the BSpline basis, revolve it around
    /// (1,0,0)+(0,0,1), svalue the axis-degenerate first row, mkface and
    /// checkprops -s 13.8136 (the reference mass).
    #[test]
    fn revsurf_a1_chain_matches_the_drawexe_mass() {
        const BASE: &str = "7 0 0  5 6 2  -1 0 0  -0.6 6.21724893790088e-17 0.56  -0.0894736842105263 -5.55111512312578e-17 -0.5  0.473684210526316 -3.38910186464521e-17 -0.305263157894737  0.752631578947368 -1.92828209540159e-17 -0.173684210526316  1 0 0 \n -1 6 1 6";
        let mut s = Session::new();
        restore_text(&mut s, "base_revol", "DrawTrSurf_BSplineCurve", BASE);
        call(
            &mut s,
            crate::surfaces::revsurf,
            &["revolution1", "base_revol", "1", "0", "0", "0", "0", "1"],
        );
        // svalue revolution1 0.0 1.0 x y z dux duy duz dvx dvy dvz (the
        // D1 row; the dump reads it back through the numeric table).
        call(
            &mut s,
            crate::surfaces::svalue,
            &[
                "revolution1",
                "0.0",
                "1.0",
                "x",
                "y",
                "z",
                "dux",
                "duy",
                "duz",
                "dvx",
                "dvy",
                "dvz",
            ],
        );
        assert!(
            (s.num("dvx").unwrap() - 0.61842105263158).abs() < 1e-9,
            "dvx {:?}",
            s.num("dvx")
        );
        // `dump revolution1` must carry the OCCT header and the axis.
        let dump = crate::curves::dump(&mut s, &["revolution1".to_string()]).unwrap();
        assert!(dump.contains("*********** Dump of revolution1 *************"));
        assert!(dump.contains("SurfaceOfRevolution"));
        call(&mut s, crate::surfaces::mkface, &["result", "revolution1"]);
        let mass = crate::props::sprops(&mut s, &["result".to_string()]).unwrap();
        let value = mass
            .split("Mass : ")
            .nth(1)
            .and_then(|rest| rest.split_whitespace().next())
            .and_then(|text| text.parse::<f64>().ok())
            .expect("the Mass line parses");
        assert!((value - 13.8136).abs() < 13.8136 * 0.01, "mass {value}");
    }

    /// iso/A1-A4's own chain (the reference pole dumps anchor every step):
    /// plane -> trim [0,1]^2 -> convert (bilinear corners) -> incudeg/
    /// incvdeg 3 (the (i-1)/3 tensor elevation) -> movep 2 2 (0,0,1) ->
    /// nbiso (viewer) -> offset 0.3 -> viso 0.2 -> length
    /// 1.3447354805936929 (1% bar; the true integral answers
    /// 1.3447354548, the reference's approximation 1.3447354806).
    #[test]
    fn iso_a1_chain_offset_viso_length() {
        let mut s = Session::new();
        call(&mut s, crate::surfaces::plane, &["p"]);
        call(&mut s, crate::curves::trim, &["p", "p", "0", "1", "0", "1"]);
        call(&mut s, crate::convert::convert, &["p", "p"]);
        call(&mut s, crate::surfaces::incudeg, &["p", "3"]);
        call(&mut s, crate::surfaces::incvdeg, &["p", "3"]);
        // The reference pole layout after the elevations: pole (i,j) at
        // ((i-1)/3, (j-1)/3, 0).
        let key = s.resolve_name("p");
        let Some(crate::session::Var::Surface(carrier)) = s.vars.get(&key) else {
            panic!("p must hold a surface");
        };
        let ocad_brep::Surface::Spline(patch) = &carrier.surface else {
            panic!("p must hold a bspline surface");
        };
        assert_eq!((patch.degree_u(), patch.degree_v()), (3, 3));
        assert_eq!(patch.n_u(), 4);
        for i in 1..=4usize {
            for j in 1..=4usize {
                let pole = patch.controls()[(j - 1) * 4 + (i - 1)];
                let want = [(i as f64 - 1.0) / 3.0, (j as f64 - 1.0) / 3.0, 0.0];
                assert!(
                    (pole.xyz() - nalgebra::Vector3::from(want)).norm() < 1e-12,
                    "pole ({i},{j}): {pole:?}"
                );
            }
        }
        call(
            &mut s,
            crate::surfaces::movep,
            &["p", "2", "2", "0", "0", "1"],
        );
        call(&mut s, crate::surfaces::nbiso, &["p", "20", "20"]);
        call(&mut s, crate::curves::offset, &["offs1", "p", "0.3"]);
        call(&mut s, crate::surfaces::viso, &["curv_v2", "offs1", "0.2"]);
        call(&mut s, crate::commands::copy, &["curv_v2", "result"]);
        let l = length_of(&mut s, "result");
        assert!(
            (l - 1.3447354805936929).abs() < 1.3447354805936929 * 0.01,
            "iso length {l}"
        );
    }

    /// iso/A2's u-arm: uiso 0.2 of the same offset surface has the same
    /// length (the patch is symmetric under the u/v swap up to the bulged
    /// pole, which sits at (2,2) — symmetric too).
    #[test]
    fn iso_a2_uiso_length_matches() {
        let mut s = Session::new();
        call(&mut s, crate::surfaces::plane, &["p"]);
        call(&mut s, crate::curves::trim, &["p", "p", "0", "1", "0", "1"]);
        call(&mut s, crate::convert::convert, &["p", "p"]);
        call(&mut s, crate::surfaces::incudeg, &["p", "3"]);
        call(&mut s, crate::surfaces::incvdeg, &["p", "3"]);
        call(
            &mut s,
            crate::surfaces::movep,
            &["p", "2", "2", "0", "0", "1"],
        );
        call(&mut s, crate::curves::offset, &["offs1", "p", "0.3"]);
        call(&mut s, crate::surfaces::uiso, &["curv_u2", "offs1", "0.2"]);
        call(&mut s, crate::commands::copy, &["curv_u2", "result"]);
        let l = length_of(&mut s, "result");
        assert!(
            (l - 1.3447354805936929).abs() < 1.3447354805936929 * 0.01,
            "uiso length {l}"
        );
    }

    /// project/A9 (the 2dproj leg): a 2D line and a point ON it — ext_1
    /// must be a point drawable (whatis contains "point"), the case's own
    /// regexp contract.
    #[test]
    fn proj_a9_point_on_line_stores_a_point_extremum() {
        let mut s = Session::new();
        call(&mut s, crate::curves::line, &["ll", "0", "0", "0", "1"]);
        call(&mut s, crate::law::proj2d, &["ll", "0", "0.0001"]);
        let text = crate::props::whatis(&mut s, &["ext_1".to_string()]).unwrap();
        assert!(text.contains("point"), "{text}");
        // The extremum IS the queried point (distance zero).
        assert_eq!(s.point2d("ext_1"), Some(nalgebra::Point2::new(0.0, 0.0001)));
    }

    /// law/A1's chain: the reference-anchored pole move in law::tests rides
    /// the shared MovePointAndTangent; here the case-level length anchor:
    /// 50 tangent-fixed value steps land the checklength
    /// 3.3374712943009293 (1% bar).
    #[test]
    fn law_a1_movelaw_chain_length() {
        let mut s = Session::new();
        call(
            &mut s,
            crate::law::law,
            &[
                "law1", "5", "4", "0.0e0", "6", "1.0e0", "1", "2.0e0", "1", "3.0e0", "6", "0", "0",
                "0.1", "0.2", "0.7", "0.3", "1", "1",
            ],
        );
        call(
            &mut s,
            crate::curves::value2d,
            &["law1", "1.5", "x", "y", "dx", "dy"],
        );
        // repeat 50 { movelaw law1 1.5 $value dy 0; value += 0.01 }.
        let mut value = s.num("y").expect("y set by 2dcvalue");
        for _ in 0..50 {
            let dy = format!("{}", s.num("dy").expect("dy set"));
            call(
                &mut s,
                crate::law::movelaw,
                &["law1", "1.5", &format!("{value}"), &dy, "0"],
            );
            value += 0.01;
        }
        call(&mut s, crate::commands::copy, &["law1", "result"]);
        let l = length_of(&mut s, "result");
        assert!(
            (l - 3.3374712943009293).abs() < 3.3374712943009293 * 0.01,
            "law A1 length {l}"
        );
    }

    /// law/A2's chain: the tangent-following arm (100 steps moving the
    /// tangent with the value fixed at y) — checklength
    /// 3.3254491241005475.
    #[test]
    fn law_a2_movelaw_chain_length() {
        let mut s = Session::new();
        call(
            &mut s,
            crate::law::law,
            &[
                "law1", "5", "4", "0.0e0", "6", "1.0e0", "1", "2.0e0", "1", "3.0e0", "6", "0", "0",
                "0.1", "0.2", "0.7", "0.3", "1", "1",
            ],
        );
        call(
            &mut s,
            crate::curves::value2d,
            &["law1", "1.5", "x", "y", "dx", "dy"],
        );
        let y = format!("{}", s.num("y").expect("y"));
        let mut tvalue = s.num("dy").expect("dy");
        for _ in 0..100 {
            call(
                &mut s,
                crate::law::movelaw,
                &["law1", "1.5", &y, &format!("{tvalue}"), "1"],
            );
            tvalue += 0.007;
        }
        call(&mut s, crate::commands::copy, &["law1", "result"]);
        let l = length_of(&mut s, "result");
        assert!(
            (l - 3.3254491241005475).abs() < 3.3254491241005475 * 0.01,
            "law A2 length {l}"
        );
    }
}
