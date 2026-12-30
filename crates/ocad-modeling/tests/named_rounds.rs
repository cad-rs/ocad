//! Rounds named by faces, and edges rounded each at its own radius.
#![allow(clippy::unwrap_used, clippy::expect_used, missing_docs)]

use std::f64::consts::FRAC_PI_4;

use nalgebra::{Point2, Point3, Vector3};
use ocad_brep::Body;
use ocad_geom::{Curve2, Line2, Plane, TrimmedCurve2};
use ocad_math::Tolerances;
use ocad_modeling::{ExtrudeOptions, Profile, extrude, fillet, fillet_faces, fillet_radii};
use ocad_modeling::{chamfer, full_round};
use ocad_topo::{EdgeId, FaceId, SolidId};
use ocad_topoalgo::{PointClass, classify_point, edge_at, face_at, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn edge(body: &Body, p: [f64; 3]) -> EdgeId {
    edge_at(body, p.into(), 1.0e-6).unwrap().expect("an edge")
}

fn face(body: &Body, p: [f64; 3]) -> FaceId {
    face_at(body, p.into(), 1.0e-6, &T)
        .unwrap()
        .expect("a face")
}

fn volume(body: &Body) -> f64 {
    assert_eq!(body.topo().len_solids(), 1);
    solid_volume(body, SolidId(0), &T).unwrap()
}

fn prism(points: &[[f64; 2]], height: f64) -> Body {
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let side = |k: usize| {
        let a = Point2::from(points[k]);
        let b = Point2::from(points[(k + 1) % points.len()]);
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Line(Line2::try_new(a, b - a).unwrap()),
            u1: 0.0,
            u2: (b - a).norm(),
            sense: true,
        }))
    };
    let profile = Profile::new(plane, vec![(0..points.len()).map(side).collect()]);
    extrude(
        &profile,
        Vector3::z(),
        height,
        &ExtrudeOptions::default(),
        &T,
    )
    .unwrap()
}

#[test]
fn a_round_between_faces_swallows_the_chamfer_between_them() {
    let block = ocad_build::prim::box_solid([0.0; 3], 10.0, 8.0, 5.0).unwrap();
    let want = 400.0 - (1.0 - FRAC_PI_4) * 9.0 * 5.0;
    let sharp = fillet_faces(
        &block,
        face(&block, [10.0, 4.0, 2.0]),
        face(&block, [5.0, 8.0, 2.0]),
        3.0,
        &T,
    );
    assert!((volume(&sharp.unwrap()) - want).abs() < 1.0e-6);
    for d in [1.0e-3, 0.5] {
        let bevel = edge(&block, [10.0, 8.0, 2.0]);
        let cut = chamfer(
            &block,
            &[bevel],
            ocad_modeling::ChamferSpec::Symmetric(d),
            &T,
        )
        .unwrap();
        let pair = [face(&cut, [10.0, 4.0, 2.0]), face(&cut, [5.0, 8.0, 2.0])];
        let round = fillet_faces(&cut, pair[0], pair[1], 3.0, &T).unwrap();
        assert!((volume(&round) - want).abs() < 1.0e-6, "a bevel of {d}");
    }
    // This ball would leave part of the bevel standing.
    let bevel = edge(&block, [10.0, 8.0, 2.0]);
    let wide = chamfer(
        &block,
        &[bevel],
        ocad_modeling::ChamferSpec::Symmetric(3.0),
        &T,
    )
    .unwrap();
    let pair = [face(&wide, [10.0, 2.0, 2.0]), face(&wide, [5.0, 8.0, 2.0])];
    assert!(fillet_faces(&wide, pair[0], pair[1], 1.0, &T).is_err());
}

#[test]
fn a_rib_takes_the_round_touching_its_top_and_sides() {
    let (half, high, long) = (1.5, 6.0, 7.0);
    for top in [1.5, 0.8] {
        let rib = prism(
            &[[-half, 0.0], [half, 0.0], [top, high], [-top, high]],
            long,
        );
        let round = full_round(
            &rib,
            face(&rib, [0.5 * (half + top), 0.5 * high, 3.0]),
            face(&rib, [0.0, high, 3.0]),
            face(&rib, [-0.5 * (half + top), 0.5 * high, 3.0]),
            &T,
        )
        .unwrap();
        let lean = half - top;
        let side = lean.hypot(high);
        let rho = high * top / (side - lean);
        // Off each corner: the kite to the two contacts, less the sector.
        let sweep = 2.0 * (top / rho).atan();
        let section = (half + top) * high - 2.0 * (rho * top - 0.5 * rho * rho * sweep);
        let got = volume(&round);
        assert!((got - section * long).abs() < 1.0e-6, "{got} for {top}");
    }
}

#[test]
fn three_radii_meet_between_the_corners_of_the_least_and_the_greatest() {
    let size = [12.0, 13.0, 14.0];
    let block = ocad_build::prim::box_solid([0.0; 3], size[0], size[1], size[2]).unwrap();
    let edges = [
        edge(&block, [5.0, 13.0, 14.0]),
        edge(&block, [12.0, 5.0, 14.0]),
        edge(&block, [12.0, 13.0, 5.0]),
    ];
    for radii in [[1.0, 1.4, 2.2], [2.0, 1.1, 1.5], [1.2, 2.4, 1.9]] {
        let mixed = fillet_radii(&block, &edges, &radii, &T).unwrap();
        let got = volume(&mixed);
        let least = fillet(
            &block,
            &edges,
            radii.iter().copied().fold(9.0, f64::min),
            &T,
        )
        .unwrap();
        let most = fillet(
            &block,
            &edges,
            radii.iter().copied().fold(0.0, f64::max),
            &T,
        )
        .unwrap();
        for i in 0..5 {
            for j in 0..5 {
                for k in 0..5 {
                    let at = |n: usize, w: f64| w - 3.0 * (n as f64 + 0.37) / 5.0;
                    let p = Point3::new(at(i, size[0]), at(j, size[1]), at(k, size[2]));
                    let class = |body: &Body| classify_point(body, SolidId(0), p, &T).unwrap();
                    let here = class(&mixed);
                    if class(&most) == PointClass::Inside {
                        assert_ne!(here, PointClass::Outside, "{p} {radii:?}");
                    }
                    if class(&least) == PointClass::Outside {
                        assert_ne!(here, PointClass::Inside, "{p} {radii:?}");
                    }
                }
            }
        }
        assert!(got < volume(&least) && got > volume(&most), "{radii:?}");
    }
}
