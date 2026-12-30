//! Solids stretched and sheared, against their mapped volume and points.
#![allow(clippy::unwrap_used)]

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::{Body, Surface};
use ocad_build::{affine_body, nurbs_convert_body, prim};
use ocad_math::Tolerances;
use ocad_topo::{FaceId, SolidId};
use ocad_topoalgo::{PointClass, classify_point, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-9,
    angular: 1.0e-9,
};

fn solids() -> Vec<(Body, Point3<f64>, Point3<f64>)> {
    let p = Point3::new;
    vec![
        (
            prim::box_solid([0.0; 3], 2.0, 3.0, 4.0).unwrap(),
            p(1.9, 2.9, 3.9),
            p(2.1, 1.0, 1.0),
        ),
        (
            prim::cylinder_solid(1.5, 4.0).unwrap(),
            p(1.0, 1.0, 3.9),
            p(1.1, 1.1, 2.0),
        ),
        (
            prim::cone_solid(2.0, 0.5, 3.0).unwrap(),
            p(0.6, 0.0, 2.7),
            p(0.8, 0.0, 2.7),
        ),
        (
            prim::cone_solid(2.0, 0.0, 3.0).unwrap(),
            p(0.1, 0.0, 2.8),
            p(0.2, 0.0, 2.8),
        ),
        (
            prim::sphere_solid(2.0).unwrap(),
            p(1.1, 1.1, 1.1),
            p(1.2, 1.2, 1.2),
        ),
        (
            prim::torus_solid(3.0, 1.0).unwrap(),
            p(0.0, 3.0, 0.9),
            p(0.0, 1.9, 0.0),
        ),
    ]
}

#[test]
fn stretches_shears_and_mirrors_map_volume_and_points() {
    let shift = Vector3::new(5.0, -3.0, 2.0);
    let maps = [
        Matrix3::new(2.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.5),
        Matrix3::new(1.0, 0.4, 0.0, 0.0, 1.0, 0.7, 0.2, 0.0, 1.3),
        Matrix3::new(-0.8, -0.5, -0.5, -0.6, 0.4, -1.1, 0.9, -0.1, -1.2),
    ];
    for map in maps {
        for (body, inside, outside) in solids() {
            let made = affine_body(&body, &map, &shift, &T).unwrap();
            let volume = |b: &Body| solid_volume(b, SolidId(0), &T).unwrap();
            let want = map.determinant().abs() * volume(&body);
            let got = volume(&made);
            assert!((got - want).abs() < 1.0e-7 * want, "{got} against {want}");
            let class = |p: Point3<f64>| {
                let q = Point3::from(map * p.coords + shift);
                classify_point(&made, SolidId(0), q, &T).unwrap()
            };
            assert_eq!(class(inside), PointClass::Inside);
            assert_eq!(class(outside), PointClass::Outside);
        }
    }
}

#[test]
fn carriers_keep_a_closed_form_where_they_have_one() {
    let rod = prim::cylinder_solid(1.5, 4.0).unwrap();
    let count = |body: &Body, kind: fn(&Surface) -> bool| {
        (0..body.topo().len_faces() as u32)
            .filter(|&f| kind(&body.face(FaceId(f)).unwrap().surface))
            .count()
    };
    let longer = Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, 3.0));
    let longer = affine_body(&rod, &longer, &Vector3::zeros(), &T).unwrap();
    assert_eq!(count(&longer, |s| matches!(s, Surface::Cylinder(_))), 1);
    let wider = Matrix3::from_diagonal(&Vector3::new(2.0, 1.0, 1.0));
    let wider = affine_body(&rod, &wider, &Vector3::zeros(), &T).unwrap();
    assert_eq!(count(&wider, |s| matches!(s, Surface::Extrusion(_))), 1);
    assert_eq!(count(&wider, |s| matches!(s, Surface::Plane(_))), 2);
    let turned = Matrix3::new(0.0, -2.0, 0.0, 2.0, 0.0, 0.0, 0.0, 0.0, 2.0);
    let ball = prim::sphere_solid(2.0).unwrap();
    let ball = affine_body(&ball, &turned, &Vector3::zeros(), &T).unwrap();
    assert_eq!(count(&ball, |s| matches!(s, Surface::Sphere(_))), 1);
}

/// A spline closed on itself holds the points its cone, ball or ring held.
#[test]
fn closed_splines_hold_the_points_of_what_they_were() {
    let map = Matrix3::new(1.0, 0.4, 0.0, 0.0, 1.0, 0.7, 0.2, 0.0, 1.3);
    let still = Matrix3::identity();
    std::thread::scope(|scope| {
        for (body, ..) in solids() {
            scope.spawn(move || {
                let bent = affine_body(&body, &map, &Vector3::zeros(), &T).unwrap();
                let converted = nurbs_convert_body(&body, &T).unwrap();
                // As a file may hold it: no curves to tell a seam's sides.
                let mut bare = converted.clone();
                for face in 0..bare.topo().len_faces() as u32 {
                    bare.set_face_pcurves(FaceId(face), Vec::new()).unwrap();
                }
                for k in 0..125 {
                    let at = |step: u32| f64::from(k / step % 5) - 2.0;
                    let p = Point3::new(1.83 * at(1) + 0.07, 1.79 * at(5) + 0.11, 0.97 * at(25));
                    let want = classify_point(&body, SolidId(0), p, &T).unwrap();
                    for (made, map) in [(&bent, map), (&converted, still), (&bare, still)] {
                        let q = Point3::from(map * p.coords);
                        assert_eq!(classify_point(made, SolidId(0), q, &T), Ok(want), "{p}");
                    }
                }
            });
        }
    });
}
