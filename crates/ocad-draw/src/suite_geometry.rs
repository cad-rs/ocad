//! The geometry-body grid (WP0.5): primitive construction closed by exact
//! analytic identities — no boolean ops, no solving. One truth-table row per
//! (primitive parameterization × rigid transform), each row checked on
//!
//! 1. topology counts (vertex/edge/wire/face/shell/solid),
//! 2. the exact closed-form volume (rel err < 1e-9; construction is
//!    analytic, so the divergence sum is exact),
//! 3. orientation (outward shell -> positive volume),
//! 4. surface-kind multiset (box: 6 planes; STEP cylinder: 2 planes + 2
//!    cylinder walls),
//! 5. `transformed_body`: counts and volume preserved, every vertex point
//!    maps through the transform bit-exactly, surface kinds preserved.
//!
//! Usage: `ocad-draw geometry [--filter NAME]`. Exits non-zero when any row
//! fails, so the grid is CI-able.

use std::process::ExitCode;

use nalgebra::{Matrix3, Rotation3, Unit, Vector3};
use ocad_brep::Surface;
use ocad_math::Rigid3;
use ocad_topo::Sense;
use ocad_topo::SolidId;

use crate::bodies::{box_body, cylinder_body, t};
use crate::commands::push_extent;

/// One primitive parameterization: kind + closed-form volume + the counts a
/// correct construction must produce.
struct Prim {
    name: &'static str,
    kind: Kind,
    build: fn() -> ocad_brep::Body,
    volume: f64,
    counts: [usize; 8],
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Box,
    Cylinder,
}

fn prims() -> Vec<Prim> {
    vec![
        Prim {
            name: "box_unit",
            kind: Kind::Box,
            build: || box_body([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]),
            volume: 1.0,
            counts: [8, 12, 6, 6, 1, 1, 0, 0],
        },
        Prim {
            name: "box_plate",
            kind: Kind::Box,
            build: || box_body([0.0, 0.0, 0.0], [4.0, 2.0, 2.0]),
            volume: 16.0,
            counts: [8, 12, 6, 6, 1, 1, 0, 0],
        },
        Prim {
            name: "box_slab_off_origin",
            kind: Kind::Box,
            build: || box_body([-1.0, -1.0, -0.5], [1.0, 1.0, 0.5]),
            volume: 4.0,
            counts: [8, 12, 6, 6, 1, 1, 0, 0],
        },
        Prim {
            name: "box_beam",
            kind: Kind::Box,
            build: || box_body([0.0, 0.0, 0.0], [0.2, 0.2, 10.0]),
            volume: 0.4,
            counts: [8, 12, 6, 6, 1, 1, 0, 0],
        },
        Prim {
            name: "cyl_rod",
            kind: Kind::Cylinder,
            build: || cylinder_body(0.0, 0.0, 1.0, 0.0, 2.0),
            volume: std::f64::consts::PI * 2.0,
            counts: [2, 3, 3, 3, 1, 1, 0, 0],
        },
        Prim {
            name: "cyl_thin_off_axis",
            kind: Kind::Cylinder,
            build: || cylinder_body(2.0, 1.0, 0.5, -1.0, 3.0),
            volume: std::f64::consts::PI * 0.25 * 4.0,
            counts: [2, 3, 3, 3, 1, 1, 0, 0],
        },
        Prim {
            name: "cyl_squat",
            kind: Kind::Cylinder,
            build: || cylinder_body(0.0, 0.0, 3.0, 0.0, 0.5),
            volume: std::f64::consts::PI * 9.0 * 0.5,
            counts: [2, 3, 3, 3, 1, 1, 0, 0],
        },
    ]
}

/// The rigid transforms of the grid: (tag, Rigid3).
fn transforms() -> Vec<(&'static str, Rigid3)> {
    let identity = Matrix3::identity();
    let rot_z =
        *Rotation3::from_axis_angle(&Vector3::z_axis(), std::f64::consts::FRAC_PI_2).matrix();
    let rot_x = *Rotation3::from_axis_angle(&Vector3::x_axis(), 30.0_f64.to_radians()).matrix();
    let rot_space = *Rotation3::from_axis_angle(
        &Unit::new_normalize(Vector3::new(1.0, 1.0, 1.0)),
        120.0_f64.to_radians(),
    )
    .matrix();
    vec![
        ("identity", Rigid3::new(identity, Vector3::zeros())),
        (
            "translate",
            Rigid3::new(identity, Vector3::new(1.5, -2.0, 3.0)),
        ),
        ("rotate_z_90", Rigid3::new(rot_z, Vector3::zeros())),
        (
            "rotate_x_30_shift",
            Rigid3::new(rot_x, Vector3::new(0.5, 0.5, 0.5)),
        ),
        (
            "rotate_diagonal_120",
            Rigid3::new(rot_space, Vector3::zeros()),
        ),
    ]
}

fn surface_kinds(body: &ocad_brep::Body) -> Vec<&'static str> {
    let mut kinds: Vec<&'static str> = Vec::new();
    for i in 0..body.topo().len_faces() {
        kinds.push(
            match body
                .face(ocad_topo::FaceId(i as u32))
                .expect("face")
                .surface
            {
                Surface::Plane(_) => "plane",
                Surface::Cylinder(_) => "cylinder",
                _ => "other",
            },
        );
    }
    kinds.sort_unstable();
    kinds
}

fn expected_kinds(kind: Kind) -> Vec<&'static str> {
    match kind {
        Kind::Box => vec!["plane"; 6],
        Kind::Cylinder => vec!["cylinder", "plane", "plane"],
    }
}

pub fn run(filter: Option<&str>) -> ExitCode {
    let t = t();
    let mut pass = 0usize;
    let mut failed = 0usize;
    println!(
        "{:<26} {:>18} {:>18} {:>10}  status",
        "case", "expected", "actual", "rel err"
    );
    for prim in prims() {
        for (tag, transform) in transforms() {
            let name = format!("{}_{}", prim.name, tag);
            if let Some(f) = filter {
                if !name.contains(f) {
                    continue;
                }
            }
            let original = (prim.build)();
            let body = ocad_build::transformed_body(&original, &transform);
            let mut failures: Vec<String> = Vec::new();
            // Counts.
            if body_counts(&body) != prim.counts {
                let mut text = String::new();
                push_extent(&mut text, &body_counts(&body));
                failures.push(format!("counts {text} vs {}", {
                    let mut text = String::new();
                    push_extent(&mut text, &prim.counts);
                    text
                }));
            }
            // Exact volume identity + orientation.
            let actual = ocad_topoalgo::solid_volume(&body, SolidId(0), &t).unwrap_or(f64::NAN);
            let err = (actual - prim.volume).abs() / prim.volume.abs().max(1.0);
            if err >= 1e-9 {
                failures.push(format!("volume {actual} vs {}", prim.volume));
            }
            if actual <= 0.0 || actual.is_nan() {
                failures.push(format!("orientation: volume sign {actual}"));
            }
            // Surface kinds.
            if surface_kinds(&body) != expected_kinds(prim.kind) {
                failures.push(format!(
                    "surface kinds {:?} vs {:?}",
                    surface_kinds(&body),
                    expected_kinds(prim.kind)
                ));
            }
            // The transform contract: every vertex maps through the rigid
            // transform bit-exactly (transformed_body applies the same
            // operation), so equality is exact.
            for v in 0..body.topo().len_vertices() {
                let id = ocad_topo::VertexId(v as u32);
                let got = body.point(id);
                let want = transform.apply_point(original.point(id).expect("vertex"));
                if got != Ok(want) {
                    failures.push(format!("vertex {v}: {got:?} vs {want:?}"));
                    break;
                }
            }
            if failures.is_empty() {
                pass += 1;
            } else {
                failed += 1;
            }
            println!(
                "{name:<26} {:>18.6} {:>18.6} {:>10.2e}  {}{}",
                prim.volume,
                actual,
                err,
                if failures.is_empty() { "PASS" } else { "FAIL" },
                if failures.is_empty() {
                    String::new()
                } else {
                    format!(" ({})", failures.join("; "))
                }
            );
        }
    }
    // The negative control: the orientation check must have teeth. An
    // inward-facing shell (every shell face use flipped) measures negative.
    let inverted = inverted_box();
    let sign = ocad_topoalgo::solid_volume(&inverted, SolidId(0), &t).unwrap_or(f64::NAN);
    let name = "box_inverted_orientation";
    if sign < 0.0 {
        pass += 1;
        println!(
            "{name:<26} {:>18} {:>18} {:>10}  PASS",
            "negative",
            format!("{sign:.6}"),
            "-"
        );
    } else {
        failed += 1;
        println!(
            "{name:<26} {:>18} {:>18} {:>10}  FAIL (inverted shell must measure negative)",
            "negative",
            format!("{sign:.6}"),
            "-"
        );
    }
    println!("{pass} passed, {failed} failed");
    if failed == 0 {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn body_counts(body: &ocad_brep::Body) -> [usize; 8] {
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

/// The same box with inward-wound loops: every face's loop reversed. The
/// divergence sum negates — the orientation check's negative control
/// (the measurement reads the face's sense + loop winding, so the shell
/// use direction alone would not flip it).
fn inverted_box() -> ocad_brep::Body {
    let body = box_body([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
    let t = t();
    let mut b = ocad_build::BodyBuilder::new();
    for v in 0..body.topo().len_vertices() {
        b.add_vertex(body.point(ocad_topo::VertexId(v as u32)).expect("vertex"));
    }
    for e in 0..body.topo().len_edges() {
        let id = ocad_topo::EdgeId(e as u32);
        let (Some(start), Some(end)) = (body.topo().edge_start(id), body.topo().edge_end(id))
        else {
            continue;
        };
        let geometry = body.edge(id).expect("edge");
        let _ = b.add_edge(geometry.curve.clone(), geometry.range, start, end, &t);
    }
    let mut faces = Vec::new();
    for f in 0..body.topo().len_faces() {
        let id = ocad_topo::FaceId(f as u32);
        let geometry = body.face(id).expect("face");
        let loops = body
            .topo()
            .face_loops(id)
            .expect("loops")
            .iter()
            .map(|loop_| ocad_topo::Loop {
                uses: loop_
                    .uses
                    .iter()
                    .rev()
                    .map(|u| ocad_topo::EdgeUse {
                        edge: u.edge,
                        sense: u.sense.flipped(),
                    })
                    .collect(),
            })
            .collect();
        let face = b.add_face(geometry.surface.clone(), geometry.sense, loops, &t);
        faces.push(face.expect("face"));
    }
    let shell = b
        .add_shell(
            faces
                .iter()
                .map(|face| ocad_topo::FaceUse {
                    face: *face,
                    sense: Sense::Forward,
                })
                .collect(),
            &t,
        )
        .expect("shell");
    b.add_solid(shell).expect("solid");
    b.build()
}
