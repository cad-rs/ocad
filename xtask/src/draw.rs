//! ocad-draw: the boolean test driver (WP0.5), after OCCT's
//! `tests/boolean/{bcut,bfuse,bcommon}_simple` pacing and rcad-draw's
//! batch0-minimal/batch1-primitives order — two-primitive combinations
//! first, each case closed by an exact analytic volume identity, one
//! truth-table row per case.
//!
//! Usage: `cargo xtask draw [--filter NAME]`. Exits non-zero when any case
//! fails, so the grid is CI-able. Set `OCAD_TRACE=solid` to attribute a
//! volume mismatch to its faces.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Circle3, Line3, Plane};
use ocad_math::Tolerances;
use ocad_topo::{EdgeUse, FaceUse, Loop, SolidId};

type Case = (
    &'static str,
    ocad_modeling::BoolOp,
    fn() -> Body,
    fn() -> Body,
    f64,
);

fn t() -> Tolerances {
    Tolerances::spike()
}

/// Axis-aligned box `lo..hi`, loops CCW around each outward normal
/// (sense true everywhere).
fn box_body(lo: [f64; 3], hi: [f64; 3]) -> Body {
    let t = t();
    let corners = [
        [lo[0], lo[1], lo[2]],
        [hi[0], lo[1], lo[2]],
        [hi[0], hi[1], lo[2]],
        [lo[0], hi[1], lo[2]],
        [lo[0], lo[1], hi[2]],
        [hi[0], lo[1], hi[2]],
        [hi[0], hi[1], hi[2]],
        [lo[0], hi[1], hi[2]],
    ];
    let mut b = BodyBuilder::new();
    let v: Vec<_> = corners
        .iter()
        .map(|c| b.add_vertex(Point3::new(c[0], c[1], c[2])))
        .collect();
    // The 12 edges as (corner pair, edge id) in edge-storage direction.
    let pairs = [
        (0usize, 1usize),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    let mut edges = Vec::new();
    for (a, c) in pairs {
        let (pa, pc) = (corners[a], corners[c]);
        let dir = Vector3::new(pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]);
        let len = dir.norm();
        let e = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(pa[0], pa[1], pa[2]), dir / len).unwrap()),
                (0.0, len),
                v[a],
                v[c],
                &t,
            )
            .unwrap();
        edges.push((a, c, e));
    }
    // (corners in CCW loop order seen from outside, outward normal)
    let faces: [([usize; 4], [f64; 3]); 6] = [
        ([3, 2, 1, 0], [0.0, 0.0, -1.0]),
        ([4, 5, 6, 7], [0.0, 0.0, 1.0]),
        ([0, 1, 5, 4], [0.0, -1.0, 0.0]),
        ([2, 3, 7, 6], [0.0, 1.0, 0.0]),
        ([0, 4, 7, 3], [-1.0, 0.0, 0.0]),
        ([1, 2, 6, 5], [1.0, 0.0, 0.0]),
    ];
    let mut out_faces = Vec::new();
    for (order, outward) in faces {
        let mut uses = Vec::new();
        for w in order.windows(2) {
            let (e, fwd) = edge_of(&edges, w[0], w[1]);
            uses.push(EdgeUse {
                edge: e,
                forward: fwd,
            });
        }
        let (e, fwd) = edge_of(&edges, order[3], order[0]);
        uses.push(EdgeUse {
            edge: e,
            forward: fwd,
        });
        // The parametrization follows the stored loop (STEP-style); the
        // sense flag records whether that parametrization normal agrees
        // with the outward direction.
        let p0 = Point3::new(
            corners[order[0]][0],
            corners[order[0]][1],
            corners[order[0]][2],
        );
        let p1 = Point3::new(
            corners[order[1]][0],
            corners[order[1]][1],
            corners[order[1]][2],
        );
        let p3 = Point3::new(
            corners[order[3]][0],
            corners[order[3]][1],
            corners[order[3]][2],
        );
        let u = (p1 - p0).normalize();
        let w = (p3 - p0).normalize();
        let n_out = Vector3::new(outward[0], outward[1], outward[2]);
        let sense = u.cross(&w).dot(&n_out) > 0.0;
        let face = b
            .add_face(
                Surface::Plane(plane_from(order, &corners)),
                sense,
                vec![Loop { uses }],
                &t,
            )
            .unwrap();
        out_faces.push(face);
    }
    finish(b, out_faces)
}

fn edge_of(
    edges: &[(usize, usize, ocad_topo::EdgeId)],
    a: usize,
    c: usize,
) -> (ocad_topo::EdgeId, bool) {
    for &(x, y, e) in edges {
        if (x == a && y == c) || (x == c && y == a) {
            return (e, x == a && y == c);
        }
    }
    unreachable!("box edge {a}-{c}");
}

/// The face plane from its first three loop corners; the parametrization
/// follows the loop so the sense flag records outward agreement.
fn plane_from(order: [usize; 4], corners: &[[f64; 3]]) -> Plane {
    let p0 = Point3::new(
        corners[order[0]][0],
        corners[order[0]][1],
        corners[order[0]][2],
    );
    let p1 = Point3::new(
        corners[order[1]][0],
        corners[order[1]][1],
        corners[order[1]][2],
    );
    let p3 = Point3::new(
        corners[order[3]][0],
        corners[order[3]][1],
        corners[order[3]][2],
    );
    let u = (p1 - p0).normalize();
    let w = (p3 - p0).normalize();
    // The loops wind CCW around the outward normal, so u x w = outward and
    // sense true agrees.
    Plane::try_new(p0, u, w).unwrap()
}

/// A vertical cylinder `r` at `(cx, cy)` spanning `z0..z1`, built the way
/// STEP loads one: two seam-split half walls plus two full-circle caps.
fn cylinder_body(cx: f64, cy: f64, r: f64, z0: f64, z1: f64) -> Body {
    let t = t();
    let mut b = BodyBuilder::new();
    let a0 = b.add_vertex(Point3::new(cx + r, cy, z0));
    let a1 = b.add_vertex(Point3::new(cx + r, cy, z1));
    let b0 = b.add_vertex(Point3::new(cx - r, cy, z0));
    let b1 = b.add_vertex(Point3::new(cx - r, cy, z1));
    let circle = |z: f64| {
        Circle3::try_new(
            Point3::new(cx, cy, z),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            r,
        )
        .unwrap()
    };
    let (cb0, ct0) = (circle(z0), circle(z1));
    let axis = Vector3::new(0.0, 0.0, 1.0);
    let ab1 = b
        .add_edge(
            Curve3::Circle(cb0.clone()),
            (0.0, std::f64::consts::PI),
            a0,
            b0,
            &t,
        )
        .unwrap();
    let ab2 = b
        .add_edge(
            Curve3::Circle(cb0),
            (std::f64::consts::PI, std::f64::consts::TAU),
            b0,
            a0,
            &t,
        )
        .unwrap();
    let at1 = b
        .add_edge(
            Curve3::Circle(ct0.clone()),
            (0.0, std::f64::consts::PI),
            a1,
            b1,
            &t,
        )
        .unwrap();
    let at2 = b
        .add_edge(
            Curve3::Circle(ct0),
            (std::f64::consts::PI, std::f64::consts::TAU),
            b1,
            a1,
            &t,
        )
        .unwrap();
    let ra = b
        .add_edge(
            Curve3::Line(Line3::try_new(Point3::new(cx + r, cy, z0), axis).unwrap()),
            (0.0, z1 - z0),
            a0,
            a1,
            &t,
        )
        .unwrap();
    let rb = b
        .add_edge(
            Curve3::Line(Line3::try_new(Point3::new(cx - r, cy, z0), axis).unwrap()),
            (0.0, z1 - z0),
            b0,
            b1,
            &t,
        )
        .unwrap();

    let surf = Surface::Cylinder(
        ocad_geom::Cylinder::try_new(
            Point3::new(cx, cy, z0),
            axis,
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            r,
        )
        .unwrap(),
    );
    let half1 = vec![
        EdgeUse {
            edge: ab1,
            forward: true,
        },
        EdgeUse {
            edge: rb,
            forward: true,
        },
        EdgeUse {
            edge: at1,
            forward: false,
        },
        EdgeUse {
            edge: ra,
            forward: false,
        },
    ];
    let half2 = vec![
        EdgeUse {
            edge: ab2,
            forward: true,
        },
        EdgeUse {
            edge: ra,
            forward: true,
        },
        EdgeUse {
            edge: at2,
            forward: false,
        },
        EdgeUse {
            edge: rb,
            forward: false,
        },
    ];
    let mut out_faces = Vec::new();
    for loop_ in [half1, half2] {
        out_faces.push(
            b.add_face(surf.clone(), true, vec![Loop { uses: loop_ }], &t)
                .unwrap(),
        );
    }
    // The cap loops share the walls' half arcs (the loaded form), so
    // wall and cap use each arc once per direction.
    let cap0 = vec![
        EdgeUse {
            edge: ab1,
            forward: true,
        },
        EdgeUse {
            edge: ab2,
            forward: true,
        },
    ];
    let cap1 = vec![
        EdgeUse {
            edge: at1,
            forward: true,
        },
        EdgeUse {
            edge: at2,
            forward: true,
        },
    ];
    out_faces.push(
        b.add_face(
            Surface::Plane(
                Plane::try_new(
                    Point3::new(cx, cy, z0),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                )
                .unwrap(),
            ),
            false,
            vec![Loop { uses: cap0 }],
            &t,
        )
        .unwrap(),
    );
    out_faces.push(
        b.add_face(
            Surface::Plane(
                Plane::try_new(
                    Point3::new(cx, cy, z1),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                )
                .unwrap(),
            ),
            true,
            vec![Loop { uses: cap1 }],
            &t,
        )
        .unwrap(),
    );
    finish(b, out_faces)
}

fn finish(mut b: BodyBuilder, faces: Vec<ocad_topo::FaceId>) -> Body {
    let shell = b
        .add_shell(
            faces
                .iter()
                .map(|f| FaceUse {
                    face: *f,
                    forward: true,
                })
                .collect(),
            &t(),
        )
        .unwrap();
    b.add_solid(shell).unwrap();
    b.build()
}

fn box4() -> Body {
    box_body([0.0, 0.0, 0.0], [4.0, 2.0, 2.0])
}

fn tool_through() -> Body {
    box_body([1.0, 0.5, 1.0], [3.0, 2.5, 3.0])
}

fn drill() -> Body {
    cylinder_body(2.0, 1.0, 0.5, -1.0, 3.0)
}

fn slab_drill() -> Body {
    cylinder_body(2.0, 1.0, 0.5, 1.0, 3.0)
}

fn rod() -> Body {
    cylinder_body(0.0, 0.0, 1.0, 0.0, 2.0)
}

fn slicer() -> Body {
    box_body([0.5, -3.0, -1.0], [3.0, 3.0, 3.0])
}

fn far_rod() -> Body {
    cylinder_body(0.0, 0.0, 1.0, 3.0, 5.0)
}

fn box4x4() -> Body {
    box_body([0.0, 0.0, 0.0], [4.0, 4.0, 4.0])
}

/// (name, op, a, b, exact result volume)
fn cases() -> Vec<Case> {
    use ocad_modeling::BoolOp::*;
    let seg = |d: f64| d.acos() - d * (1.0 - d * d).sqrt();
    vec![
        (
            "box_cut_box",
            Cut,
            box4 as fn() -> Body,
            tool_through as fn() -> Body,
            16.0 - 3.0,
        ),
        ("box_fuse_box", Fuse, box4, tool_through, 16.0 + 8.0 - 3.0),
        ("box_common_box", Common, box4, tool_through, 3.0),
        (
            "box_cut_cyl_through",
            Cut,
            box4,
            drill,
            8.0 - std::f64::consts::PI * 0.25 * 2.0,
        ),
        (
            "box_common_cyl_through",
            Common,
            box4,
            drill,
            std::f64::consts::PI * 0.25 * 2.0,
        ),
        (
            "box_fuse_cyl_through",
            Fuse,
            box4,
            drill,
            8.0 + std::f64::consts::PI - std::f64::consts::PI * 0.25 * 2.0,
        ),
        (
            "cyl_cut_box_segment",
            Cut,
            rod,
            slicer,
            std::f64::consts::PI * 2.0 - seg(0.5) * 2.0,
        ),
        (
            "box_common_cyl_inside",
            Common,
            box4x4 as fn() -> Body,
            slab_drill,
            std::f64::consts::PI * 0.25 * 2.0,
        ),
        (
            "box_fuse_cyl_inside",
            Fuse,
            box4x4 as fn() -> Body,
            slab_drill,
            64.0,
        ),
        (
            "box_cut_cyl_inside",
            Cut,
            box4x4 as fn() -> Body,
            slab_drill,
            64.0 - std::f64::consts::PI * 0.25 * 2.0,
        ),
        (
            "cyl_fuse_cyl_disjoint",
            Fuse,
            rod,
            far_rod,
            std::f64::consts::PI * 2.0 + std::f64::consts::PI * 2.0,
        ),
        (
            "cyl_cut_cyl_disjoint",
            Cut,
            rod,
            far_rod,
            std::f64::consts::PI * 2.0,
        ),
    ]
}

pub fn run(args: &[String]) -> Result<(), String> {
    let filter = args
        .iter()
        .position(|a| a == "--filter")
        .and_then(|i| args.get(i + 1));
    let t = t();
    let mut pass = 0usize;
    let mut failed = 0usize;
    println!(
        "{:<24} {:>7} {:>14} {:>14} {:>10}  status",
        "case", "op", "expected", "actual", "rel err"
    );
    for (name, op, a, b, expected) in cases() {
        if let Some(f) = filter {
            if !name.contains(f.as_str()) {
                continue;
            }
        }
        let (a, b) = (a(), b());
        let op_name = match op {
            ocad_modeling::BoolOp::Fuse => "fuse",
            ocad_modeling::BoolOp::Cut => "cut",
            ocad_modeling::BoolOp::Common => "common",
        };
        match ocad_modeling::boolean(op, &a, &b, &t) {
            Ok(result) => {
                let actual =
                    ocad_topoalgo::solid_volume(&result, SolidId(0), &t).unwrap_or(f64::NAN);
                let err = (actual - expected).abs() / expected.abs().max(1.0);
                let analytic = (0..result.topo().len_faces()).all(|i| {
                    matches!(
                        result
                            .face(ocad_topo::FaceId(i as u32))
                            .expect("face")
                            .surface,
                        Surface::Plane(_) | Surface::Cylinder(_)
                    )
                });
                let ok = err < 1e-6 && analytic;
                if ok {
                    pass += 1;
                } else {
                    failed += 1;
                }
                println!(
                    "{name:<24} {op_name:>7} {expected:>14.6} {actual:>14.6} {err:>10.2e}  {}{}",
                    if ok { "PASS" } else { "FAIL" },
                    if analytic { "" } else { " (non-analytic face)" }
                );
            }
            Err(e) => {
                failed += 1;
                println!(
                    "{name:<24} {op_name:>7} {expected:>14.6} {:>14} {:>10}  FAIL ({e})",
                    "-", "-"
                );
            }
        }
    }
    println!("{pass} passed, {failed} failed");
    if failed == 0 {
        Ok(())
    } else {
        Err(format!("{failed} boolean cases failed"))
    }
}
