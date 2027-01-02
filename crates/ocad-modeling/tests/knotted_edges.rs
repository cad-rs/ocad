//! The round of an edge whose curve is only once smooth at a knot within it.
#![allow(clippy::unwrap_used)]

use std::f64::consts::FRAC_PI_4;

use nalgebra::{Point2, Point3, Vector3, Vector4};
use ocad_brep::Curve3;
use ocad_geom::{BSplineCurve, Curve2, Plane};
use ocad_math::Tolerances;
use ocad_modeling::{ExtrudeOptions, Profile, extrude, fillet};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn straight(from: Point2<f64>, to: Point2<f64>) -> Curve2 {
    let ends = vec![
        Vector4::new(from.x, from.y, 0.0, 1.0),
        Vector4::new(to.x, to.y, 0.0, 1.0),
    ];
    Curve2::Spline(BSplineCurve::try_new(1, vec![0.0, 0.0, 1.0, 1.0], ends).unwrap())
}

#[test]
fn a_round_follows_an_edge_past_a_doubled_knot() {
    // Level at both ends, so that it turns as far one way as the other.
    let heights = [5.0, 5.0, 6.0, 4.5, 5.0, 5.0];
    let places = [0.0, 10.0 / 3.0, 20.0 / 3.0, 40.0 / 3.0, 50.0 / 3.0, 20.0];
    let poles = places.iter().zip(heights);
    let poles = poles.map(|(&x, y)| Vector4::new(x, y, 0.0, 1.0)).collect();
    let knots = vec![0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0, 1.0];
    let wall = BSplineCurve::try_new(3, knots, poles).unwrap();
    const STEPS: u32 = 20_000;
    let speed = |k: u32| {
        let at = (f64::from(k) + 0.5) / f64::from(STEPS);
        wall.derivative(at).unwrap().norm()
    };
    let length: f64 = (0..STEPS).map(speed).sum::<f64>() / f64::from(STEPS);
    let corners = [[20.0, 5.0], [20.0, 0.0], [0.0, 0.0], [0.0, 5.0]].map(Point2::from);
    let mut outline = vec![Curve2::Spline(wall)];
    outline.extend(corners.windows(2).map(|pair| straight(pair[0], pair[1])));
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let body = extrude(
        &Profile::new(plane, vec![outline]),
        Vector3::z(),
        3.0,
        &ExtrudeOptions::default(),
        &T,
    )
    .unwrap();
    let edge = (0..body.topo().len_edges() as u32)
        .map(EdgeId)
        .find(|&edge| {
            let geometry = body.edge(edge).unwrap();
            let (from, to) = geometry.range;
            let [end, near] =
                [from, 0.7 * from + 0.3 * to].map(|s| geometry.curve.point(s).unwrap());
            matches!(geometry.curve, Curve3::Spline(_))
                && (end.z - 3.0).abs() < 1.0e-9
                && (near.y - 5.0).abs() > 0.1
                && near.y > 4.0
                && (near.x - end.x).abs() > 1.0
        });
    let whole = solid_volume(&body, SolidId(0), &T).unwrap();
    for radius in [0.4, 1.0] {
        let round = fillet(&body, &[edge.unwrap()], radius, &T).unwrap();
        let taken = whole - solid_volume(&round, SolidId(0), &T).unwrap();
        let want = length * radius * radius * (1.0 - FRAC_PI_4);
        assert!((taken - want).abs() < 1.0e-5, "{radius}: {taken} {want}");
    }
}
