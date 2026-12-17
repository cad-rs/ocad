//! The shape-analysis command (`tolerance`, the reference shape-analysis
//! command library): the sub-shape tolerance report whose summary block
//! the check procs regexp on (`Tolerance MAX=...`).
//!
//! The ocad bodies carry tolerances on edges and faces; the vertices have
//! no tolerance slot in the body model, so the VERTEX block answers zeros
//! (the recorded model limit — same as the `maxtolerance` note).

use crate::session::{Session, real};

const USAGE: &str = concat!(
    "myshape  : analyses a shape\n",
    "myshape [mode] valmin : sub-shapes over valmin\n",
    "myshape [mode] valmin valmax : between valmin and valmax\n",
    "myshape [mode] 0 valmax : below valmax\n",
    "  more : all shapes(D)  v vertices  e edges  f faces  c combined(faces)\n",
);

/// One sub-shape's tolerance with its kind.
#[derive(Clone, Copy)]
struct SubTolerance {
    kind: ShapeToleranceKind,
    value: f64,
}

#[derive(Clone, Copy, PartialEq)]
enum ShapeToleranceKind {
    Face,
    Edge,
    Vertex,
}

/// The filtered query's wanted kind (the mode letter).
#[derive(Clone, Copy, PartialEq)]
enum Wanted {
    All,
    Faces,
    Edges,
    Vertices,
    /// The combined shell arm walks faces and their content like `All`.
    Shells,
}

/// Every sub-shape tolerance of the body: faces and edges as stored, the
/// vertices at zero (no slot in the body model).
fn sub_tolerances(body: &ocad_brep::Body) -> Vec<SubTolerance> {
    let topo = body.topo();
    let mut out = Vec::new();
    for k in 0..topo.len_faces() as u32 {
        if let Ok(geometry) = body.face(ocad_topo::FaceId(k)) {
            out.push(SubTolerance {
                kind: ShapeToleranceKind::Face,
                value: geometry.tolerance,
            });
        }
    }
    for k in 0..topo.len_edges() as u32 {
        if let Ok(geometry) = body.edge(ocad_topo::EdgeId(k)) {
            out.push(SubTolerance {
                kind: ShapeToleranceKind::Edge,
                value: geometry.tolerance,
            });
        }
    }
    for _ in 0..topo.len_vertices() {
        out.push(SubTolerance {
            kind: ShapeToleranceKind::Vertex,
            value: 0.0,
        });
    }
    out
}

fn global_tolerance(items: &[SubTolerance], mode: i32) -> f64 {
    if items.is_empty() {
        return 0.0;
    }
    match mode {
        // The maximum caliber.
        1 => items.iter().fold(f64::MIN, |m, i| m.max(i.value)),
        // The minimum caliber.
        -1 => items.iter().fold(f64::MAX, |m, i| i.value.min(m)),
        // The average caliber.
        _ => items.iter().map(|i| i.value).sum::<f64>() / items.len() as f64,
    }
}

fn kind_matches(actual: ShapeToleranceKind, wanted: Wanted) -> bool {
    match wanted {
        Wanted::Faces => actual == ShapeToleranceKind::Face,
        Wanted::Edges => actual == ShapeToleranceKind::Edge,
        Wanted::Vertices => actual == ShapeToleranceKind::Vertex,
        // The combined / all-shapes arms walk everything.
        Wanted::All | Wanted::Shells => true,
    }
}

/// OCCT `tolerance shape [mode] valmin [valmax]`.
pub fn tolerance(session: &mut Session, args: &[String]) -> Result<String, String> {
    let mut out = String::new();
    if args.is_empty() {
        out.push_str(USAGE);
        return Ok(out);
    }
    let name = &args[0];
    let Some(shape) = session.shape(name) else {
        out.push_str(&format!("Shape unknown : {name}\n"));
        return Err(out);
    };
    let all = sub_tolerances(&shape);

    if args.len() == 1 {
        // The four cumulative summary blocks (the first line is the one
        // the check procs regexp on).
        let blocks: [(&str, Option<ShapeToleranceKind>); 4] = [
            ("Tolerance ", None),
            ("FACE    : ", Some(ShapeToleranceKind::Face)),
            ("EDGE    : ", Some(ShapeToleranceKind::Edge)),
            ("VERTEX  : ", Some(ShapeToleranceKind::Vertex)),
        ];
        for (label, kind) in blocks {
            let items: Vec<_> = all
                .iter()
                .filter(|i| kind.is_none_or(|k| i.kind == k))
                .cloned()
                .collect();
            out.push_str(&format!(
                "{label}MAX={} AVG={} MIN={}\n",
                crate::props::occt_double(global_tolerance(&items, 1)),
                crate::props::occt_double(global_tolerance(&items, 0)),
                crate::props::occt_double(global_tolerance(&items, -1)),
            ));
        }
        return Ok(out);
    }

    // The filtered analysis: `[mode] valmin [valmax]`. The reference's
    // nextarg indexes argv (command word included), so its 2/3 map to 1/2
    // here.
    let opt = args[1]
        .as_bytes()
        .first()
        .copied()
        .unwrap_or(0)
        .to_ascii_lowercase();
    let (wanted, nextarg) = match opt {
        b'a' => (Wanted::All, 2usize),
        b'c' => (Wanted::Shells, 2),
        b'e' => (Wanted::Edges, 2),
        b'f' => (Wanted::Faces, 2),
        b'v' => (Wanted::Vertices, 2),
        _ => (Wanted::All, 1),
    };
    let mut tol1 = 0.0f64;
    let mut tol2 = 0.0f64;
    if nextarg < args.len() {
        tol1 = real(session, &args[nextarg]).unwrap_or(0.0);
    }
    if nextarg < args.len() - 1 {
        tol2 = real(session, &args[nextarg + 1]).unwrap_or(0.0);
    }
    let list: Vec<_> = all
        .into_iter()
        .filter(|i| {
            if !kind_matches(i.kind, wanted) {
                return false;
            }
            if tol1 == 0.0 {
                i.value <= tol2
            } else if tol2 == 0.0 {
                i.value >= tol1
            } else {
                i.value >= tol1 && i.value <= tol2
            }
        })
        .collect();
    let label = match wanted {
        Wanted::Vertices => "Analysing Vertices gives ",
        Wanted::Edges => "Analysing Edges gives ",
        Wanted::Faces => "Analysing Faces gives ",
        Wanted::Shells => "Analysing Shells,Faces+content gives ",
        Wanted::All => "Analysing all sub-shapes gives ",
    };
    out.push_str(label);
    let nb = list.len();
    if tol1 == 0.0 {
        out.push_str(&format!(
            "{nb} Shapes below tol={}",
            crate::props::occt_double(tol2)
        ));
    } else if tol2 == 0.0 {
        out.push_str(&format!(
            "{nb} Shapes over tol={}",
            crate::props::occt_double(tol1)
        ));
    } else {
        out.push_str(&format!(
            "{nb} Shapes between tol1={} and tol2={}",
            crate::props::occt_double(tol1),
            crate::props::occt_double(tol2)
        ));
    }
    if nb == 1 {
        out.push_str(" , named tol_1");
    }
    if nb > 1 {
        out.push_str(&format!(" , named tol_1 to tol_{nb}"));
    }
    out.push('\n');

    // The matched sub-shapes stored under tol_<i> (edge bodies; the
    // face/vertex arms store their own bodies the same way).
    for (i, item) in list.iter().enumerate() {
        let sub = match item.kind {
            ShapeToleranceKind::Edge => edge_sub_body(&shape, i as u32),
            ShapeToleranceKind::Face => face_sub_body(&shape, i as u32),
            ShapeToleranceKind::Vertex => vertex_sub_body(&shape, i as u32),
        };
        if let Some(body) = sub {
            session.set_shape(&format!("tol_{}", i + 1), body);
        }
    }
    Ok(out)
}

/// One edge of the analysed body as its own body (ids remap 1:1 because
/// the copy is whole).
fn edge_sub_body(shape: &ocad_brep::Body, index: u32) -> Option<ocad_brep::Body> {
    let mut b = ocad_build::BodyBuilder::new();
    let topo = shape.topo();
    for k in 0..topo.len_vertices() as u32 {
        b.add_vertex(shape.point(ocad_topo::VertexId(k)).ok()?);
    }
    let edge = ocad_topo::EdgeId(index);
    let geometry = shape.edge(edge).ok()?.clone();
    let start = topo.edge_start(edge)?;
    let end = topo.edge_end(edge)?;
    b.add_edge_unchecked(
        geometry.curve,
        geometry.range,
        start,
        end,
        geometry.tolerance,
    )
    .ok()?;
    Some(b.build())
}

fn face_sub_body(shape: &ocad_brep::Body, index: u32) -> Option<ocad_brep::Body> {
    let mut b = ocad_build::BodyBuilder::new();
    let topo = shape.topo();
    for k in 0..topo.len_vertices() as u32 {
        b.add_vertex(shape.point(ocad_topo::VertexId(k)).ok()?);
    }
    for k in 0..topo.len_edges() as u32 {
        let edge = ocad_topo::EdgeId(k);
        let geometry = shape.edge(edge).ok()?.clone();
        let start = topo.edge_start(edge)?;
        let end = topo.edge_end(edge)?;
        b.add_edge_unchecked(
            geometry.curve,
            geometry.range,
            start,
            end,
            geometry.tolerance,
        )
        .ok()?;
    }
    let face = ocad_topo::FaceId(index);
    let geometry = shape.face(face).ok()?.clone();
    let loops = topo.face_loops(face).unwrap_or(&[]).to_vec();
    b.add_face(geometry.surface, geometry.sense, loops, &crate::bodies::t())
        .ok()?;
    Some(b.build())
}

fn vertex_sub_body(shape: &ocad_brep::Body, index: u32) -> Option<ocad_brep::Body> {
    let mut b = ocad_build::BodyBuilder::new();
    b.add_vertex(shape.point(ocad_topo::VertexId(index)).ok()?);
    Some(b.build())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

    fn boxed(session: &mut Session) {
        crate::commands::box_cmd(session, &["b".into(), "1".into(), "1".into(), "1".into()])
            .unwrap();
    }

    /// The summary block contract line for line: the first line's prefix
    /// is the literal `Tolerance ` (the check procs regexp on
    /// `Tolerance MAX=`), every row carries the three aggregates.
    #[test]
    fn summary_prints_the_four_blocks() {
        let mut s = Session::new();
        boxed(&mut s);
        let text = tolerance(&mut s, &["b".into()]).unwrap();
        assert!(text.starts_with("Tolerance MAX="), "{text}");
        assert!(text.contains("FACE    : MAX="), "{text}");
        assert!(text.contains("EDGE    : MAX="), "{text}");
        assert!(text.contains("VERTEX  : MAX="), "{text}");
        assert_eq!(text.lines().count(), 4, "{text}");
        for line in text.lines() {
            assert!(line.contains("AVG=") && line.contains("MIN="), "{line}");
        }
    }

    /// The filtered query names the matched sub-shapes and stores them
    /// under tol_<i>.
    #[test]
    fn filtered_query_names_subshapes() {
        let mut s = Session::new();
        boxed(&mut s);
        // The box's 12 edges sit over tol=0 (`over` form: valmin=0, no
        // valmax).
        let text = tolerance(&mut s, &["b".into(), "e".into(), "1e-9".into()]).unwrap();
        assert!(
            text.starts_with("Analysing Edges gives 12 Shapes over tol="),
            "{text}"
        );
        assert!(text.contains("named tol_1 to tol_12"), "{text}");
        assert!(s.shape("tol_1").is_some());
        assert!(s.shape("tol_12").is_some());
        assert!(s.shape("tol_13").is_none());

        // A query matching nothing names nothing.
        let text = tolerance(&mut s, &["b".into(), "e".into(), "1".into()]).unwrap();
        assert!(
            text.starts_with("Analysing Edges gives 0 Shapes over tol="),
            "{text}"
        );
    }

    /// Unknown shapes error with the reference text; the bare command
    /// answers the usage.
    #[test]
    fn unknown_shape_and_usage() {
        let mut s = Session::new();
        let err = tolerance(&mut s, &["nope".into()]).unwrap_err();
        assert_eq!(err, "Shape unknown : nope\n");
        let text = tolerance(&mut s, &[]).unwrap();
        assert!(text.starts_with("myshape  : analyses a shape"), "{text}");
    }
}

/// OCCT `maxtolerance shape` (the shape-analysis QA command): the per-kind
/// tolerance range report. The ocad bodies carry tolerances on edges and
/// faces; the vertices have no slot (the recorded model limit, the same
/// as the `tolerance` note), so the vertex row answers zeros.
pub fn maxtolerance(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    let Some(shape) = session.shape(&args[0]) else {
        return Err(format!("Error: shape with name {} is not found", args[0]));
    };
    let topo = shape.topo();
    let ranges = [
        (
            "Face",
            (0..topo.len_faces() as u32)
                .filter_map(|k| shape.face(ocad_topo::FaceId(k)).ok())
                .map(|f| f.tolerance)
                .collect::<Vec<_>>(),
        ),
        (
            "Edge",
            (0..topo.len_edges() as u32)
                .filter_map(|k| shape.edge(ocad_topo::EdgeId(k)).ok())
                .map(|e| e.tolerance)
                .collect::<Vec<_>>(),
        ),
        (
            "Vertex",
            std::iter::repeat_n(0.0, topo.len_vertices()).collect::<Vec<_>>(),
        ),
    ];
    let mut out = format!(
        "\n## Tolerances on the shape {}  (nbFaces:{}  nbEdges:{} nbVtx:{})\n",
        args[0],
        topo.len_faces(),
        topo.len_edges(),
        topo.len_vertices(),
    );
    for (label, values) in ranges {
        if values.is_empty() {
            continue;
        }
        let min = values.iter().cloned().fold(f64::MAX, f64::min);
        let max = values.iter().cloned().fold(f64::MIN, f64::max);
        if min <= max {
            out.push_str(&format!(
                "\n    {label:<7}: Min {:>8}    Max  {:>8}\n ",
                scientific(min),
                scientific(max)
            ));
        }
    }
    session.out.push_str(&out);
    Ok(String::new())
}

/// The C++ `precision(5)` + `scientific` field: `1.00000e-07`.
fn scientific(x: f64) -> String {
    let text = format!("{x:.5e}");
    // Rust prints e-7 where C++ prints e-07.
    match text.split_once('e') {
        Some((mantissa, exp)) => {
            let value: i32 = exp.parse().unwrap_or(0);
            let sign = if value < 0 { '-' } else { '+' };
            format!("{mantissa}e{sign}{:02}", value.unsigned_abs())
        }
        None => text,
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod maxtolerance_tests {
    use super::*;

    /// The report contract: the header with the entity counts, the Face
    /// and Edge rows in the C++ scientific field, the vertices at zero
    /// (the body model's no-slot limit).
    #[test]
    fn maxtolerance_prints_the_contract() {
        let mut s = Session::new();
        crate::commands::box_cmd(&mut s, &["b".into(), "1".into(), "1".into(), "1".into()])
            .unwrap();
        let result = maxtolerance(&mut s, &["b".into()]).unwrap();
        assert!(result.is_empty());
        let text = s.out.clone();
        assert!(
            text.contains("## Tolerances on the shape b  (nbFaces:6  nbEdges:12 nbVtx:8)"),
            "{text}"
        );
        assert!(text.contains("Face   : Min"), "{text}");
        assert!(text.contains("Edge   : Min"), "{text}");
        assert!(text.contains("Vertex : Min"), "{text}");
        // The C++ scientific field pads the exponent to two digits.
        assert!(text.contains("e-0"), "{text}");
        // Guards.
        assert!(maxtolerance(&mut s, &[]).is_err());
        let err = maxtolerance(&mut s, &["ghost".into()]).unwrap_err();
        assert_eq!(err, "Error: shape with name ghost is not found");
    }
}
