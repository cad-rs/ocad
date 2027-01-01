//! Points beside corners rounded by a hair less than the edge that turns
//! there: a ring of radius 1e-5 swept by a tube of radius 1, whose two sheets
//! a ray crosses all but together.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use nalgebra::Point3;
use ocad_math::Tolerances;
use ocad_modeling::fillet;
use ocad_topo::SolidId;
use ocad_topoalgo::{PointClass, classify_point, edge_at};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
const WIDE: f64 = 5.0;
const TALL: f64 = 3.0;

#[test]
fn points_beside_a_corner_of_a_hair_are_told_apart() {
    let block = ocad_build::prim::box_solid([0.0; 3], WIDE, WIDE, TALL).unwrap();
    let at = |body: &_, p: [f64; 3]| {
        let edge = edge_at(body, Point3::from(p), 1.0e-6).unwrap();
        edge.expect("an edge there")
    };
    let corners = [[0.0, 0.0], [WIDE, 0.0], [WIDE, WIDE], [0.0, WIDE]];
    let uprights = corners.map(|[x, y]| at(&block, [x, y, 1.0]));
    let body = fillet(&block, &uprights, 1.0, &T).unwrap();
    let body = fillet(&body, &[at(&body, [2.5, 0.0, TALL])], 1.0 - 1.0e-5, &T).unwrap();

    // The ball's centres fill a box one less all round.
    let past = |x: f64, low: f64, high: f64| (low - x).max(x - high).max(0.0);
    let (mut inside, mut outside) = (0, 0);
    for i in 0..20 {
        for j in 0..20 {
            for k in 0..10 {
                let [x, y] = [i, j].map(|i| 0.013 + 0.2618 * f64::from(i));
                let z = 1.917 + 0.1207 * f64::from(k);
                let arm = [
                    past(x, 1.0, WIDE - 1.0),
                    past(y, 1.0, WIDE - 1.0),
                    past(z, 0.0, TALL - 1.0),
                ];
                let off = arm.iter().map(|a| a * a).sum::<f64>().sqrt() - 1.0;
                if off.abs() < 1.0e-4 {
                    continue;
                }
                let found = classify_point(&body, SolidId(0), Point3::new(x, y, z), &T).unwrap();
                let (count, class) = if off < 0.0 {
                    (&mut inside, PointClass::Inside)
                } else {
                    (&mut outside, PointClass::Outside)
                };
                assert_eq!(found, class, "at {x}, {y}, {z}");
                *count += 1;
            }
        }
    }
    assert!(inside > 500 && outside > 500, "{inside} {outside}");
}
