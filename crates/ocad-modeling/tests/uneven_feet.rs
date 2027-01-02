//! A square post on a ball, its two feet rounded by different amounts where
//! they meet at a sharp upright. A box set against the post's walls shares
//! their planes and the upright, so the sections run along edges that are
//! there already and leave them where the surfaces touch.
#![allow(clippy::unwrap_used)]

use nalgebra::Point3;
use ocad_brep::Body;
use ocad_build::prim;
use ocad_math::Tolerances;
use ocad_modeling::{BoolOp, boolean_with_builder, fillet_radii};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
const BALL: f64 = 8.0;
const WIDE: f64 = 2.8;

fn volume(body: &Body) -> f64 {
    (0..body.topo().len_solids() as u32)
        .map(|k| solid_volume(body, SolidId(k), &T).unwrap())
        .sum()
}

fn block(low: [f64; 3], size: [f64; 3]) -> Body {
    prim::box_solid(low, size[0], size[1], size[2]).unwrap()
}

/// The post's upright at `(x, y)`, its walls facing `-x` and `+y`.
fn post(x: f64, y: f64, radii: [f64; 2]) -> Body {
    let ball = prim::sphere_solid(BALL).unwrap();
    let post = block([x, y - WIDE, 2.0], [WIDE, WIDE, 8.0]);
    let body = boolean_with_builder(BoolOp::Fuse, &ball, &post, &T).unwrap();
    let foot = |x: f64, y: f64| {
        let at = Point3::new(x, y, (BALL * BALL - x * x - y * y).sqrt());
        (0..body.topo().len_edges() as u32)
            .map(EdgeId)
            .find(|&edge| {
                let edge = body.edge(edge).unwrap();
                ocad_geom::project::curve_closest_point(&edge.curve, edge.range, at)
                    .is_ok_and(|(_, off)| off < 1.0e-6)
            })
            .unwrap()
    };
    let feet = [foot(x, y - WIDE / 2.0), foot(x + WIDE / 2.0, y)];
    fillet_radii(&body, &feet, &radii, &T).unwrap()
}

/// The parts of the body inside and outside a box make up the body.
fn part_inside(body: &Body, low: [f64; 3], size: [f64; 3]) -> f64 {
    let block = block(low, size);
    let inside = volume(&boolean_with_builder(BoolOp::Common, body, &block, &T).unwrap());
    let outside = volume(&boolean_with_builder(BoolOp::Cut, body, &block, &T).unwrap());
    let whole = volume(body);
    assert!(
        (inside + outside - whole).abs() < 1.0e-5,
        "{low:?}: {inside} and {outside} of {whole}"
    );
    inside
}

#[test]
fn boxes_against_the_walls_of_uneven_feet_part_them_exactly() {
    for (x, y) in [(0.1, 1.67), (0.1, 1.0)] {
        for radii in [[0.15, 0.25], [0.25, 0.15]] {
            let body = post(x, y, radii);
            for (dx, dy) in [(0.0, 0.0), (0.01, 0.0)] {
                let inside = part_inside(&body, [x - 0.8 - dx, y + dy, 2.4], [0.8, 0.8, 6.3]);
                assert!(inside > 1.0);
            }
        }
    }
}

#[test]
fn swapping_the_radii_mirrors_the_corner() {
    // The mirror in `y = -x` takes the post to itself and swaps its walls.
    let (x, y) = (-0.9, 0.9);
    let (one, other) = (post(x, y, [0.15, 0.25]), post(x, y, [0.25, 0.15]));
    assert!((volume(&one) - volume(&other)).abs() < 2.0e-6);
    let low = [x - 0.8, y, 2.4];
    let size = [0.8, 0.8, 6.3];
    let (one, other) = (part_inside(&one, low, size), part_inside(&other, low, size));
    assert!((one - other).abs() < 2.0e-6, "{one} against {other}");
}
