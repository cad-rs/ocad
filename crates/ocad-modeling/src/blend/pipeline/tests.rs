use super::*;
use crate::boolean::BoolOp;
use crate::builder::boolean_with_builder;
use nalgebra::Matrix3;
use ocad_build::prim::cylinder_solid;
use std::f64::consts::{FRAC_PI_4, PI, TAU};

fn t() -> Tolerances {
    Tolerances::spike()
}

fn volume(body: &Body) -> f64 {
    ocad_topoalgo::solid_volume(body, SolidId(0), &t()).unwrap()
}

/// The edges of `body` whose points all pass `on`.
fn rims(body: &Body, on: impl Fn(Point3<f64>) -> bool) -> Vec<EdgeId> {
    (0..body.topo().len_edges() as u32)
        .map(EdgeId)
        .filter(|&edge| {
            let geometry = body.edge(edge).unwrap();
            (0..8).all(|k| {
                let s =
                    geometry.range.0 + (geometry.range.1 - geometry.range.0) * f64::from(k) / 8.0;
                on(geometry.curve.point(s).unwrap())
            })
        })
        .collect()
}

fn run(body: &Body, edges: &[EdgeId], spec: BlendSpec) -> Body {
    let rims = classify::closed_rims(body, edges, &t()).unwrap().unwrap();
    let result = build(body, &rims, spec, None, &t()).unwrap().unwrap();
    for face in (0..result.topo().len_faces() as u32).map(FaceId) {
        let surface = &result.face(face).unwrap().surface;
        for use_ in result
            .topo()
            .face_loops(face)
            .unwrap()
            .iter()
            .flat_map(|l| &l.uses)
        {
            let geometry = result.edge(use_.edge).unwrap();
            for k in 0..=40 {
                let s =
                    geometry.range.0 + (geometry.range.1 - geometry.range.0) * f64::from(k) / 40.0;
                let p = geometry.curve.point(s).unwrap();
                let (u, v) = ocad_topoalgo::surface_to_uv(surface, p).unwrap();
                let gap = (surface.point(u, v).unwrap() - p).norm();
                assert!(gap < 2.0e-9, "{face:?} {:?} off by {gap}", use_.edge);
            }
        }
    }
    result
}

/// Both ends of a cylinder in one call, its wall's seam cut at both: the
/// round and the bevel against Pappus.
#[test]
fn a_cylinders_two_rims_lose_the_turned_corner() {
    let (big, small, height) = (5.0, 1.25, 8.0);
    let body = cylinder_solid(big, height).unwrap();
    let edges = rims(&body, |p| {
        (p.x.hypot(p.y) - big).abs() < 1.0e-9 && p.z * (height - p.z) == 0.0
    });
    assert_eq!(edges.len(), 2);
    let plain = PI * big * big * height;

    let corner = small * small * (1.0 - FRAC_PI_4);
    let out = big - small + small / (6.0 * (1.0 - FRAC_PI_4));
    let round = run(&body, &edges, BlendSpec::Fillet { radius: small });
    let expected = plain - 2.0 * TAU * out * corner;
    assert!(
        (volume(&round) - expected).abs() < 1.0e-7,
        "{} {expected}",
        volume(&round)
    );

    let spec = BlendSpec::Chamfer(ChamferSpec::Symmetric(small));
    let bevel = run(&body, &edges, spec);
    let expected = plain - 2.0 * TAU * (big - small / 3.0) * 0.5 * small * small;
    assert!(
        (volume(&bevel) - expected).abs() < 1.0e-7,
        "{} {expected}",
        volume(&bevel)
    );
}

/// A pipe's branch: neither face is a plane, and the edge is a spline.
#[test]
fn a_branch_foot_is_filled_between_two_cylinders() {
    let turned = Matrix3::new(0.0, 0.0, 1.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0);
    let run_ = ocad_build::transformed_body(
        &cylinder_solid(6.0, 30.0).unwrap(),
        &ocad_math::Rigid3::new(turned, Vector3::new(-15.0, 0.0, 0.0)),
    );
    let branch = cylinder_solid(3.0, 14.0).unwrap();
    let tee = boolean_with_builder(BoolOp::Fuse, &run_, &branch, &t()).unwrap();
    let foot = rims(&tee, |p| {
        (p.x.hypot(p.y) - 3.0).abs() < 1.0e-6 && (p.y.hypot(p.z) - 6.0).abs() < 1.0e-6
    });
    assert_eq!(foot.len(), 2);
    // The volume the conformance suite integrates for this tee on its own.
    let filled = run(&tee, &foot[..1], BlendSpec::Fillet { radius: 1.0 });
    assert!((volume(&filled) - 3_626.958_523_203).abs() < 1.0e-7);
}
