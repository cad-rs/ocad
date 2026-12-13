//! Schema-compatibility smoke test against the collected OCCT phase
//! reference (tests/pavefiller_ref/pf_ref.json; provenance in
//! MANIFEST.md, protocol in tech-selection §27.9). The engine summary's
//! JSON must carry the same field set per phase so the alignment tooling
//! can diff the two directly.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Line3, Plane};
use ocad_math::Tolerances;
use ocad_topo::{EdgeUse, FaceUse, Loop, Sense};
use ocad_topoalgo::{Phase, SplitEngine, SplitTolerance};

#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
fn quad_body() -> Body {
    let t = Tolerances::spike();
    let mut b = BodyBuilder::new();
    let corners = [
        [0.0f64, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
    ];
    let v: Vec<_> = corners
        .map(|p| b.add_vertex(nalgebra::Point3::from(p)))
        .to_vec();
    let e: Vec<_> = [(0usize, 1usize), (1, 2), (2, 3), (3, 0)]
        .into_iter()
        .map(|(a, c)| {
            let pa = nalgebra::Point3::from(corners[a]);
            let pc = nalgebra::Point3::from(corners[c]);
            let line = Line3::try_new(pa, pc - pa).unwrap();
            b.add_edge(Curve3::Line(line), (0.0, 1.0), v[a], v[c], &t)
                .unwrap()
        })
        .collect();
    let f = b
        .add_face(
            Surface::Plane(
                Plane::try_new(
                    nalgebra::Point3::origin(),
                    nalgebra::Vector3::new(1.0, 0.0, 0.0),
                    nalgebra::Vector3::new(0.0, 1.0, 0.0),
                )
                .unwrap(),
            ),
            true,
            vec![Loop {
                uses: e
                    .iter()
                    .map(|edge| EdgeUse {
                        edge: *edge,
                        sense: Sense::Forward,
                    })
                    .collect(),
            }],
            &t,
        )
        .unwrap();
    let shell = b
        .add_shell(
            vec![FaceUse {
                face: f,
                sense: Sense::Forward,
            }],
            &t,
        )
        .unwrap();
    b.add_solid(shell).unwrap();
    b.build()
}

#[test]
#[allow(clippy::unwrap_used)]
fn reference_stages_match_the_phase_labels() {
    let raw = include_str!("pavefiller_ref/pf_ref.json");
    let doc: serde_json::Value = serde_json::from_str(raw).expect("reference JSON parses");
    let patterns = doc["patterns"].as_array().expect("patterns array");
    assert!(patterns.len() >= 77, "77 patterns collected");
    let p0 = &patterns[0];
    let entries = p0["stages"]["_files"].as_array().expect("stage entries");
    let mut ref_stages: Vec<String> = Vec::new();
    for e in entries {
        if let Some(stage) = e["data"]["stage"].as_str() {
            if !ref_stages.contains(&stage.to_string()) {
                ref_stages.push(stage.to_string());
            }
        }
    }
    let ours: Vec<String> = Phase::ALL
        .iter()
        .map(|p| p.stage_label().to_string())
        .collect();
    for stage in &ref_stages {
        assert!(
            ours.contains(stage),
            "reference stage {stage} must map to a Phase label"
        );
    }
    assert_eq!(ref_stages.len(), ours.len(), "all 15 phases covered");
}

#[test]
#[allow(clippy::unwrap_used)]
fn summary_json_fields_match_the_reference_schema() {
    let raw = include_str!("pavefiller_ref/pf_ref.json");
    let doc: serde_json::Value = serde_json::from_str(raw).expect("reference JSON parses");
    let p0 = &doc["patterns"][0];
    // The driver-injected `_init_direct` entry carries a reduced schema
    // (no vertex table); the full schema lives in the instrumented per-
    // stage dump entries — pick the first one that has it.
    let entries = p0["stages"]["_files"].as_array().unwrap();
    let entry = entries
        .iter()
        .find(|e| e["data"]["ds"].get("vertices").is_some())
        .expect("a full-schema stage dump entry");
    let ref_ds = &entry["data"]["ds"];

    let a = quad_body();
    let b = quad_body();
    let engine = SplitEngine::load(
        &a,
        &b,
        SplitTolerance {
            vertex: 1.0e-9,
            fuzzy: 0.0,
        },
    )
    .unwrap();
    let ours: serde_json::Value =
        serde_json::from_str(&engine.summary_json(Phase::Init, "unit_quad", 1)).unwrap();

    for key in [
        "counts",
        "vertices",
        "interf",
        "curves",
        "split",
        "face_info",
        "edge_pb",
    ] {
        assert!(ref_ds.get(key).is_some(), "reference ds.{key}");
        assert!(ours["ds"].get(key).is_some(), "our ds.{key}");
    }
    for key in ["nV", "nE", "nF", "nSource", "nNewV", "nNewE"] {
        assert!(ref_ds["counts"].get(key).is_some(), "ref counts.{key}");
        assert!(ours["ds"]["counts"].get(key).is_some(), "our counts.{key}");
    }
    for key in ["VV", "VE", "VF", "EE", "EF", "FF"] {
        assert!(ref_ds["interf"].get(key).is_some(), "ref interf.{key}");
        assert!(ours["ds"]["interf"].get(key).is_some(), "our interf.{key}");
    }
    let ref_face = &ref_ds["face_info"][0];
    let our_face = &ours["ds"]["face_info"][0];
    for key in ["f", "pbIn", "pbOn", "pbSc", "nAV", "nVIn", "nVOn"] {
        assert!(ref_face.get(key).is_some(), "ref face_info.{key}");
        assert!(our_face.get(key).is_some(), "our face_info.{key}");
    }
    let ref_edge = &ref_ds["edge_pb"][0];
    let our_edge = &ours["ds"]["edge_pb"][0];
    for key in ["e", "nPB", "flag"] {
        assert!(ref_edge.get(key).is_some(), "ref edge_pb.{key}");
        assert!(our_edge.get(key).is_some(), "our edge_pb.{key}");
    }
    let ref_v = &ref_ds["vertices"][0];
    let our_v = &ours["ds"]["vertices"][0];
    for key in ["x", "y", "z", "tol"] {
        assert!(ref_v.get(key).is_some(), "ref vertex.{key}");
        assert!(our_v.get(key).is_some(), "our vertex.{key}");
    }
}
