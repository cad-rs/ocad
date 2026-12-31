//! Two bean-shaped prisms over closed splines: where they overlap, as a boss
//! on a block and as a pocket in it. Each wall runs over the place where its
//! spline begins, and the rims meet at sharp tips. The volumes come from
//! integrating the chamfer's section along the splines.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Point3, Vector3, Vector4};
use ocad_brep::{Body, Surface};
use ocad_build::prim;
use ocad_geom::{BSplineCurve, Curve2, Plane};
use ocad_math::Tolerances;
use ocad_modeling::{
    BoolOp, ChamferRequest, ChamferSpec, ExtrudeOptions, LoftOptions, Profile,
    boolean_with_builder, chamfer_edges, extrude, loft,
};
use ocad_topo::{EdgeId, FaceId, SolidId};
use ocad_topoalgo::{PointClass, classify_point};

const TOL: Tolerances = Tolerances {
    linear: 1.0e-9,
    angular: 1.0e-9,
};

/// The bean at height `z`, its points moved by `place`.
fn outline(z: f64, place: impl Fn([f64; 2]) -> [f64; 2]) -> Profile {
    let controls = [
        [10.60519826770772, 5.59213918655743],
        [8.99290458791593, 5.352700379638512],
        [4.326237921249264, 3.563367158486492],
        [-4.3262379212492625, 3.563367158486492],
        [-11.326237921249263, 6.247366990214522],
        [-14.0, 5.0],
        [-11.326237921249264, -3.1571970464650456],
        [-4.326237921249266, -11.653537102235966],
        [4.326237921249261, -11.653537102235967],
        [11.326237921249263, -3.157197046465052],
        [14.0, 5.0],
        [12.217491947499509, 5.8315779934763485],
        [10.60519826770772, 5.59213918655743],
    ]
    .map(|p| {
        let [x, y] = place(p);
        Vector4::new(x, y, 0.0, 1.0)
    });
    let mut knots = vec![3.0; 4];
    knots.extend((4..13).map(f64::from));
    knots.extend([13.0; 4]);
    let spline = BSplineCurve::try_new(3, knots, controls.to_vec()).unwrap();
    let base = Plane::try_new(Point3::new(0.0, 0.0, z), Vector3::x(), Vector3::y()).unwrap();
    Profile {
        plane: base,
        loops: vec![vec![Curve2::Spline(spline)]],
    }
}

/// The bean, or its image under a half turn about `(5, 0)`.
fn bean(turned: bool, from: f64, height: f64) -> Body {
    let place = |[x, y]: [f64; 2]| if turned { [10.0 - x, -y] } else { [x, y] };
    extrude(
        &outline(from, place),
        Vector3::z(),
        height,
        &ExtrudeOptions::default(),
        &TOL,
    )
    .unwrap()
}

fn joined(op: BoolOp, a: &Body, b: &Body) -> Body {
    let made = boolean_with_builder(op, a, b, &TOL).unwrap();
    let options = ocad_healing::HealingOptions::new(TOL);
    ocad_healing::unify_planar_faces(&made, &options)
        .unwrap()
        .body
}

fn walls(body: &Body) -> Vec<FaceId> {
    (0..body.topo().len_faces() as u32)
        .map(FaceId)
        .filter(|&face| matches!(body.face(face).unwrap().surface, Surface::Extrusion(_)))
        .collect()
}

/// The lens on a block's top, or cut out of it, and its rim's height.
fn based(op: BoolOp) -> (Body, f64) {
    let (from, height, rim) = match op {
        BoolOp::Fuse => (-1.0, 5.0, 4.0),
        _ => (-4.0, 9.0, 0.0),
    };
    let block = prim::box_solid([-8.0, -10.0, -8.0], 26.0, 20.0, 8.0).unwrap();
    let lens = joined(
        BoolOp::Common,
        &bean(false, from, height),
        &bean(true, from, height),
    );
    assert_eq!(walls(&lens).len(), 2);
    (joined(op, &block, &lens), rim)
}

fn rim_edges(body: &Body, wall: FaceId, rim: f64) -> Vec<EdgeId> {
    let on_rim = |edge: &EdgeId| {
        let geometry = body.edge(*edge).unwrap();
        let ends = [geometry.range.0, geometry.range.1];
        let height = |t: f64| geometry.curve.point(t).unwrap().z;
        ends.into_iter().all(|t| (height(t) - rim).abs() < 1.0e-6)
    };
    let uses = body.topo().iter_face_edge_uses(wall);
    uses.map(|use_| use_.edge).filter(on_rim).collect()
}

fn close(body: &Body, truth: f64) {
    let volume = ocad_topoalgo::solid_volume(body, SolidId(0), &TOL).unwrap();
    assert!((volume - truth).abs() < 1.0e-8 * truth, "{volume} {truth}");
}

#[test]
#[ignore = "slow: blends along spline rims; run with cargo xtask ci --full"]
fn a_wall_over_its_splines_start_is_one_and_chamfered_to_the_tips() {
    for (op, sizes, truth) in [
        (BoolOp::Fuse, [0.5, 1.0], 4665.243804870),
        (BoolOp::Cut, [1.0, 0.5], 3643.341825645),
    ] {
        let (base, rim) = based(op);
        let walls = walls(&base);
        assert_eq!(walls.len(), 2);
        let request = ChamferRequest {
            edge: rim_edges(&base, walls[0], rim)[0],
            spec: ChamferSpec::TwoDistances(sizes[0], sizes[1]),
            face: Some(walls[0]),
        };
        close(&chamfer_edges(&base, &[request], &TOL).unwrap(), truth);
    }
}

/// The two strips cut each other off along one edge at each tip. Rounds touch
/// the top and so each other where that edge begins.
#[test]
#[ignore = "slow: blends along spline rims; run with cargo xtask ci --full"]
fn two_blends_meet_at_sharp_tips() {
    let (base, rim) = based(BoolOp::Fuse);
    let edges: Vec<EdgeId> = walls(&base)
        .into_iter()
        .flat_map(|wall| rim_edges(&base, wall, rim))
        .collect();
    close(
        &ocad_modeling::fillet(&base, &edges, 1.0, &TOL).unwrap(),
        4661.373515117,
    );
    let cut = ocad_modeling::chamfer(&base, &edges, ChamferSpec::Symmetric(1.0), &TOL);
    close(&cut.unwrap(), 4649.069953026);
}

/// The loft of a bean to a smaller one has one wall, closed on itself, and the
/// chamfer goes once round each rim. Points level with the top rim's chamfer
/// look along the wall's trimmed edge.
#[test]
#[ignore = "slow: blends along spline rims; run with cargo xtask ci --full"]
fn a_lofts_rims_are_chamfered_all_round() {
    let sections = [(0.0, 1.0), (10.0, 0.6)].map(|(z, s)| outline(z, |[x, y]| [s * x, s * y]));
    let body = loft(&sections, &LoftOptions { ruled: true }, &TOL).unwrap();
    assert_eq!(body.topo().len_faces(), 3);
    for (rim, truth) in [(0.0, 2006.200960033), (10.0, 2009.476513734)] {
        let edges: Vec<EdgeId> = (0..body.topo().len_edges() as u32)
            .map(EdgeId)
            .filter(|&edge| {
                let geometry = body.edge(edge).unwrap();
                let height = |t: f64| (geometry.curve.point(t).unwrap().z - rim).abs();
                height(geometry.range.0) < 1.0e-9 && height(geometry.range.1) < 1.0e-9
            })
            .collect();
        let cut = ocad_modeling::chamfer(&body, &edges, ChamferSpec::Symmetric(0.5), &TOL).unwrap();
        close(&cut, truth);
        if rim > 0.0 {
            for (x, y, z, class) in [
                (
                    5.318040476788503,
                    3.0265438575906085,
                    9.55972375249769,
                    PointClass::Inside,
                ),
                (
                    -4.779920948992747,
                    3.033916820257184,
                    9.55735575249769,
                    PointClass::Outside,
                ),
            ] {
                let p = Point3::new(x, y, z);
                assert_eq!(classify_point(&cut, SolidId(0), p, &TOL).unwrap(), class);
            }
        }
    }
}
