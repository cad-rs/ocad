//! A box's corner rounded by three radii, the two wider ones near each
//! other: the ball grows on a short way round the widest round.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use nalgebra::{Point3, Vector3};
use ocad_math::Tolerances;
use ocad_modeling::fillet_radii;
use ocad_topo::SolidId;
use ocad_topoalgo::{DomainSide, edge_at, ray_face_hits};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
const SIZE: [f64; 3] = [7.0, 8.0, 9.0];

/// A strip that folds is crossed more than once on the way in.
#[test]
fn a_ray_into_an_uneven_corner_crosses_it_once() {
    let [x, y, z] = SIZE;
    let block = ocad_build::prim::box_solid([0.0; 3], x, y, z).unwrap();
    let edges = [[3.5, y, z], [x, 4.0, z], [x, y, 4.5]].map(|p| {
        let edge = edge_at(&block, Point3::from(p), 1.0e-6).unwrap();
        edge.expect("an edge there")
    });
    for radii in [[1.0, 1.32, 1.6]] {
        let body = fillet_radii(&block, &edges, &radii, &T).unwrap();
        let faces = body.solid_all_faces(SolidId(0)).unwrap();
        let way = Vector3::new(-1.0, -1.01, -0.99).normalize();
        let (a, b) = (way.cross(&Vector3::z()).normalize(), Vector3::z());
        let b = (b - way * way.dot(&b)).normalize();
        for i in -28..=-12 {
            for j in 17..=33 {
                let aside = a * (0.0301 * f64::from(i)) + b * (0.0303 * f64::from(j));
                let from = Point3::new(x, y, z) + aside - way * 4.0;
                // Past the corner, and short of the box's far faces.
                let crossed: usize = faces
                    .iter()
                    .map(|use_| ray_face_hits(&body, use_.face, from, way, &T).unwrap())
                    .map(|found| {
                        let on = |hit: &&_| -> bool {
                            let hit: &ocad_topoalgo::RayFaceHit = hit;
                            hit.side != DomainSide::Outside && hit.distance < 7.5
                        };
                        found.hits.iter().filter(on).count()
                    })
                    .sum();
                assert_eq!(crossed, 1, "{radii:?} at {i}, {j}");
            }
        }
    }
}
