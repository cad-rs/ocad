//! Every edge of a convex polyhedron rounded by one ball: the volume and the
//! area of the polyhedron the ball's centre reaches, grown by the ball.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::f64::consts::PI;

use nalgebra::{Point3, Rotation3, Vector3};
use ocad_brep::Body;
use ocad_build::prim;
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder};
use ocad_topo::{EdgeId, SolidId};

const TOL: Tolerances = Tolerances {
    linear: 1.0e-9,
    angular: 1.0e-9,
};

fn close(got: f64, want: f64) {
    assert!((got - want).abs() <= 1.0e-8 * (1.0 + want), "{got} {want}");
}

/// What the half spaces `normal · x <= offset` have in common.
fn common(planes: &[(Vector3<f64>, f64)]) -> Body {
    let block = prim::box_solid([-100.0, -100.0, -200.0], 200.0, 200.0, 200.0).unwrap();
    let mut body: Option<Body> = None;
    for (normal, offset) in planes {
        let normal = normal.normalize();
        let turn = Rotation3::rotation_between(&Vector3::z(), &normal)
            .unwrap_or_else(|| Rotation3::from_axis_angle(&Vector3::x_axis(), PI));
        let half =
            ocad_build::transformed_body(&block, &Rigid3::new(turn.into_inner(), normal * *offset));
        body = Some(match body {
            None => half,
            Some(body) => boolean_with_builder(BoolOp::Common, &body, &half, &TOL).unwrap(),
        });
    }
    body.unwrap()
}

fn rounded(body: &Body, radius: f64) -> Body {
    let every: Vec<EdgeId> = (0..body.topo().len_edges() as u32).map(EdgeId).collect();
    ocad_modeling::fillet(body, &every, radius, &TOL).unwrap()
}

/// Steiner's formula over a core of this volume, area and sum of each edge's
/// length times half the angle its faces turn by.
fn grown(body: &Body, core: [f64; 3], r: f64) {
    let [volume, area, bend] = core;
    assert_eq!(body.topo().len_solids(), 1);
    close(
        ocad_topoalgo::solid_volume(body, SolidId(0), &TOL).unwrap(),
        volume + area * r + bend * r * r + 4.0 / 3.0 * PI * r * r * r,
    );
    close(
        ocad_topoalgo::solid_area(body, SolidId(0), &TOL).unwrap(),
        area + 2.0 * bend * r + 4.0 * PI * r * r,
    );
}

/// Four faces meet at each corner, and still do in the core.
#[test]
fn an_octahedron_keeps_its_corners_of_four_faces() {
    let half = 10.0;
    let planes: Vec<_> = (0..8)
        .map(|k| {
            let sign = |bit: u32| if k & bit == 0 { 1.0 } else { -1.0 };
            let normal = Vector3::new(sign(1), sign(2), sign(4));
            (normal, half / 3.0_f64.sqrt())
        })
        .collect();
    let body = common(&planes);
    assert_eq!(body.topo().len_edges(), 12);
    let r = 1.5;
    let round = rounded(&body, r);
    assert_eq!(round.topo().len_faces(), 8 + 12 + 6);
    let a = half - r * 3.0_f64.sqrt();
    let edge = a * 2.0_f64.sqrt();
    let turn = PI - (-1.0_f64 / 3.0).acos();
    let core = [
        4.0 / 3.0 * a * a * a,
        2.0 * 3.0_f64.sqrt() * edge * edge,
        12.0 * edge * turn / 2.0,
    ];
    grown(&round, core, r);
}

/// The ball rests on three of the apex's four faces at a time, so the core
/// has a ridge there and not a corner.
#[test]
fn a_pyramid_on_an_oblong_parts_its_apex_into_a_ridge() {
    let (w, d, h) = (10.0_f64, 6.0_f64, 12.0_f64);
    let apex = Vector3::new(0.0, 0.0, h);
    let side = |x: f64, y: f64, z: f64| {
        let normal = Vector3::new(x, y, z).normalize();
        (normal, normal.dot(&apex))
    };
    let body = common(&[
        (-Vector3::z(), 0.0),
        side(h, 0.0, w),
        side(-h, 0.0, w),
        side(0.0, h, d),
        side(0.0, -h, d),
    ]);
    assert_eq!(body.topo().len_edges(), 8);
    let r = 1.2;
    let round = rounded(&body, r);
    assert_eq!(round.topo().len_faces(), 5 + 9 + 6);
    // The core's walls: half as wide by `x` and `y` over its floor at `r`.
    let (sx, sy) = (w / h, d / h);
    let x = w - sx * r - r * (1.0 + sx * sx).sqrt();
    let y = d - sy * r - r * (1.0 + sy * sy).sqrt();
    let (px, py) = (x / sx, y / sy);
    let top = px.min(py);
    let ridge = (x - sx * top).max(y - sy * top);
    assert!(ridge > 0.1, "{px} {py}");
    let volume =
        4.0 * (x * y * top - (x * sy + y * sx) * top * top / 2.0 + sx * sy * top.powi(3) / 3.0);
    let long = px > py;
    let (a, b, sa, sb) = if long { (x, y, sx, sy) } else { (y, x, sy, sx) };
    // Two trapezoids down to the long sides, two triangles down to the short.
    let trapezoids = 2.0 * (a + ridge) * top * (1.0 + sb * sb).sqrt();
    let triangles = 2.0 * b * top * (1.0 + sa * sa).sqrt();
    let area = 4.0 * x * y + trapezoids + triangles;
    let (na, nb) = (
        Vector3::new(1.0, 0.0, sa).normalize(),
        Vector3::new(0.0, 1.0, sb).normalize(),
    );
    let angle = |n: Vector3<f64>, m: Vector3<f64>| n.dot(&m).acos();
    let slant = (Point3::new(a - ridge, b, 0.0) - Point3::new(0.0, 0.0, top)).norm();
    let bend = a * 2.0 * angle(nb, -Vector3::z())
        + b * 2.0 * angle(na, -Vector3::z())
        + 2.0 * slant * angle(na, nb)
        + ridge * angle(nb, Vector3::new(0.0, -nb.y, nb.z));
    grown(&round, [volume, area, bend], r);
}
