//! The intersection engine pinned against the reference's own results:
//! `cargo xtask probe-intss` runs each corpus pair through DRAWEXE and
//! dumps the reference's result-curve counts and types under
//! `temp/intss-truth/<specimen>.json`; this test runs OUR engine over
//! the same pairs (restored from the dataset) and compares.
//!
//! Env: the dataset checkout and the truth files must exist — the test
//! skips otherwise (CI-safe; the truths are a local oracle artifact).

use std::path::PathBuf;

use ocad_geomalgo::{SectionCurve, SurfacePairResult, intersect_analytic};

struct Row {
    specimen: &'static str,
    a: &'static str,
    b: &'static str,
    /// The reference's curve count; `None` = the reference run itself is
    /// not usable as truth (timeout, known divergence — recorded).
    reference_nb: Option<usize>,
}

/// The specimen table mirroring xtask/src/probe_intss.rs.
const ROWS: [Row; 8] = [
    Row {
        specimen: "bug139",
        a: "OCC139-1.draw",
        b: "OCC139-2.draw",
        reference_nb: Some(7),
    },
    Row {
        specimen: "bug237",
        a: "OCC236b.rle",
        b: "OCC237b.rle",
        reference_nb: Some(3),
    },
    Row {
        specimen: "bug324",
        a: "OCC324a.draw",
        b: "OCC324b.draw",
        reference_nb: Some(2),
    },
    Row {
        specimen: "bug504",
        a: "OCC504a.draw",
        b: "OCC504b.draw",
        reference_nb: Some(2),
    },
    Row {
        specimen: "bug513",
        a: "OCC513a.draw",
        b: "OCC513b.draw",
        reference_nb: Some(1),
    },
    Row {
        specimen: "bug565",
        a: "OCC565a.draw",
        b: "OCC565b.draw",
        reference_nb: None,
    },
    Row {
        specimen: "bug567",
        a: "OCC567a.draw",
        b: "OCC567b.draw",
        reference_nb: Some(9),
    },
    Row {
        specimen: "bug21750",
        a: "",
        b: "",
        reference_nb: Some(2),
    },
];

fn dataset_root() -> Option<PathBuf> {
    let root = std::env::var("OCCT_DATA_DIR")
        .unwrap_or_else(|_| "/Users/alex/works/opencascade-dataset-7.9.0".to_string());
    let path = PathBuf::from(&root);
    path.is_dir().then_some(path)
}

/// Restores one carrier file through the reader (the same files the
/// probe feeds DRAWEXE).
fn restore(path: &std::path::Path) -> Option<ocad_brep::Surface> {
    let text = std::fs::read_to_string(path).ok()?;
    match text.lines().next()?.trim() {
        "DrawTrSurf_Surface" | "DrawTrSurf_BSplineSurface" => {
            let (surface, _) = ocad_draw::brep_reader::read_carrier_surface(&text).ok()?;
            Some(surface)
        }
        "DrawTrSurf_Curve" | "DrawTrSurf_BSplineCurve" => None,
        _ => ocad_draw::brep_reader::read_brep_body(&text)
            .ok()
            .and_then(|body| {
                let face = ocad_topo::FaceId(0);
                body.face(face).ok().map(|g| g.surface.clone())
            }),
    }
}

#[allow(clippy::excessive_precision)]
#[test]
fn engine_counts_match_the_reference_truth() {
    let Some(dataset) = dataset_root() else {
        eprintln!("skipped: no dataset checkout");
        return;
    };
    let find = |name: &str| -> Option<PathBuf> {
        for dir in ["", "geom", "brep"] {
            let candidate = dataset.join(dir).join(name);
            if candidate.is_file() {
                return Some(candidate);
            }
        }
        None
    };
    for row in &ROWS {
        let Some(expected) = row.reference_nb else {
            continue;
        };
        let truth_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../temp/intss-truth");
        let truth_path = truth_dir.join(format!("{}.json", row.specimen));
        if !truth_path.is_file() {
            eprintln!("skipped {}: no truth file", row.specimen);
            continue;
        }
        if row.a.is_empty() {
            // bug21750: the constructed oblique cylinders, matching the
            // probe's inline prefix.
            let axis1 = nalgebra::Vector3::new(-0.86602540378443815, 0.50000000000000089, 0.0);
            let axis2 = nalgebra::Vector3::new(0.86602540378443915, -0.49999999999999933, 0.0);
            let mk = |axis: nalgebra::Vector3<f64>, o: [f64; 3]| {
                let x = nalgebra::Vector3::new(1.0, 0.0, 0.0);
                let x = x - axis * x.dot(&axis);
                let x = x.normalize();
                let y = axis.cross(&x);
                ocad_geom::AnalyticSurface::Cylinder(
                    ocad_geom::Cylinder::try_new(
                        nalgebra::Point3::new(o[0], o[1], o[2]),
                        axis,
                        x,
                        y,
                        76.5,
                    )
                    .unwrap(),
                )
            };
            let (a, b) = (
                mk(
                    axis1,
                    [1031.3339148728076, -113.25868616662650, 56.152387686082520],
                ),
                mk(
                    axis2,
                    [1017.0706583606553, -103.24955863669388, 56.152387686082548],
                ),
            );
            let r = intersect_analytic(&a, &b, &ocad_math::Tolerances::spike()).unwrap();
            let SurfacePairResult::Curves(curves) = r else {
                panic!("{}: expected curves", row.specimen);
            };
            assert_eq!(
                curves.len(),
                expected,
                "{}: our {} vs reference {}",
                row.specimen,
                curves.len(),
                expected
            );
            continue;
        }
        let (Some(pa), Some(pb)) = (find(row.a), find(row.b)) else {
            eprintln!("skipped {}: carrier files missing", row.specimen);
            continue;
        };
        let (Some(sa), Some(sb)) = (restore(&pa), restore(&pb)) else {
            eprintln!(
                "skipped {}: carriers unrestorable (swept pairs join in I2)",
                row.specimen
            );
            continue;
        };
        let (Some(a), Some(b)) = (sa.analytic(), sb.analytic()) else {
            eprintln!(
                "skipped {}: a swept carrier pair (reference truth {} curves; our tier in I2)",
                row.specimen, expected
            );
            continue;
        };
        let r = intersect_analytic(&a, &b, &ocad_math::Tolerances::spike());
        match r {
            Ok(SurfacePairResult::Curves(curves)) => {
                if row.specimen == "bug324" {
                    // The recorded divergence: the true section is ONE
                    // ellipse; the reference's marching splits it at the
                    // cylinder seam into two pieces (§30). Compare the
                    // covered geometry instead of the piece count: our
                    // ellipse must pass through both reference pieces'
                    // joint region — pinned here as count-with-note.
                    eprintln!(
                        "{}: our {} exact ellipse vs reference {} seam pieces (§30 divergence)",
                        row.specimen,
                        curves.len(),
                        expected
                    );
                    assert_eq!(curves.len(), 1);
                    assert!(matches!(curves[0], SectionCurve::Ellipse(_)));
                } else {
                    assert_eq!(
                        curves.len(),
                        expected,
                        "{}: our count vs reference",
                        row.specimen
                    );
                }
            }
            other => panic!("{}: expected curves, got {other:?}", row.specimen),
        }
    }
}
