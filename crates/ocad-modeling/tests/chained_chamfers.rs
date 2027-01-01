//! Chamfers along smooth chains that pass from face to face: the foot of an
//! obround post on a ball, and the rim of an obround hole in one. Each
//! section's ends are found from the surfaces alone and looked for on the
//! solid's skin.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_PI_2, PI};

use nalgebra::{Point2, Point3, Vector2, Vector3};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, sphere_solid};
use ocad_geom::curves2d::TrimmedCurve2;
use ocad_geom::{Circle2, Curve2, Line2, Plane};
use ocad_healing::{HealingOptions, analyze};
use ocad_math::Tolerances;
use ocad_modeling::{
    BoolOp, ChamferSpec, ExtrudeOptions, Profile, boolean_with_builder, chamfer, extrude,
};
use ocad_topo::SolidId;
use ocad_topoalgo::{PointClass, classify_point, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
const BALL: f64 = 20.0;
/// Where the obround's two arcs are centred, and their radius.
const ENDS: [f64; 2] = [3.0, 9.0];
const HALF: f64 = 1.5;
const BACK: f64 = 0.6;

fn obround(height: f64) -> Body {
    let line = |a: [f64; 2], b: [f64; 2]| {
        let way = Vector2::from(b) - Vector2::from(a);
        let basis = Curve2::Line(Line2::try_new(a.into(), way.normalize()).unwrap());
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis,
            u1: 0.0,
            u2: way.norm(),
            sense: true,
        }))
    };
    let arc = |x: f64, from: f64| {
        let ring = Circle2::try_new(Point2::new(x, 0.0), Vector2::x(), None, HALF).unwrap();
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Circle(ring),
            u1: from,
            u2: from + PI,
            sense: true,
        }))
    };
    let [near, far] = ENDS;
    let outline = vec![
        line([near, -HALF], [far, -HALF]),
        arc(far, -FRAC_PI_2),
        line([far, HALF], [near, HALF]),
        arc(near, FRAC_PI_2),
    ];
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let options = ExtrudeOptions::default();
    extrude(
        &Profile::new(plane, vec![outline]),
        Vector3::z(),
        height,
        &options,
        &T,
    )
    .unwrap()
}

/// The outline's point, way and outward normal at a place along it.
fn along(s: f64) -> [Vector2<f64>; 3] {
    let run = ENDS[1] - ENDS[0];
    let turn = PI * HALF;
    let level = |x: f64, way: f64| {
        let out = Vector2::new(0.0, -way);
        [Vector2::new(x, -way * HALF), Vector2::new(way, 0.0), out]
    };
    let round = |x: f64, angle: f64| {
        let out = Vector2::new(angle.cos(), angle.sin());
        let way = Vector2::new(-out.y, out.x);
        [Vector2::new(x, 0.0) + out * HALF, way, out]
    };
    match s {
        s if s < run => level(ENDS[0] + s, 1.0),
        s if s < run + turn => round(ENDS[1], (s - run) / HALF - FRAC_PI_2),
        s if s < 2.0 * run + turn => level(ENDS[1] - (s - run - turn), -1.0),
        s => round(ENDS[0], (s - 2.0 * run - turn) / HALF + FRAC_PI_2),
    }
}

fn height(p: Vector2<f64>) -> f64 {
    (BALL * BALL - p.norm_squared()).sqrt()
}

/// How far outside the outline a place is.
fn outside(p: Vector2<f64>) -> f64 {
    let x = p.x.clamp(ENDS[0], ENDS[1]);
    (p - Vector2::new(x, 0.0)).norm() - HALF
}

/// The two ends of the section at a place along the edge: on the ball, and on
/// the wall above or below the edge.
fn contacts(s: f64, up: f64) -> [Point3<f64>; 2] {
    let [p, way, out] = along(s);
    let edge = Point3::new(p.x, p.y, height(p));
    let rise = -p.dot(&way) / edge.z;
    let way = Vector3::new(way.x, way.y, rise).normalize();
    let out = Vector3::new(out.x, out.y, 0.0);
    let steep = way.cross(&out) * way.cross(&out).z.signum();
    // Round the edge in the plane square to it, to where `off` changes sign.
    let find = |from: f64, to: f64, off: &dyn Fn(Point3<f64>) -> f64| {
        let at = |angle: f64| edge + (out * angle.cos() + steep * angle.sin()) * BACK;
        let (mut low, mut high) = (from, to);
        let below = off(at(low)) < 0.0;
        assert_ne!(below, off(at(high)) < 0.0);
        for _ in 0..80 {
            let middle = 0.5 * (low + high);
            if (off(at(middle)) < 0.0) == below {
                low = middle;
            } else {
                high = middle;
            }
        }
        at(0.5 * (low + high))
    };
    let on_ball = find(-1.2, 1.2, &|q| q.coords.norm() - BALL);
    let on_wall = find(up * (FRAC_PI_2 - 0.6), up * (FRAC_PI_2 + 0.6), &|q| {
        outside(q.coords.xy())
    });
    [on_ball, on_wall]
}

fn check(made: &Body, up: f64) {
    let found = analyze(made, &HealingOptions::new(T));
    assert!(found.is_valid(), "{:?}", found.defects);
    let whole = 2.0 * (ENDS[1] - ENDS[0]) + 2.0 * PI * HALF;
    for k in 0..97 {
        let [a, b] = contacts(whole * (f64::from(k) + 0.37) / 97.0, up);
        for q in [a, nalgebra::center(&a, &b), b] {
            let class = classify_point(made, SolidId(0), q, &T).unwrap();
            assert_eq!(class, PointClass::OnBoundary, "{k}: {q}");
        }
    }
}

/// A place on the rim's first straight.
fn named(body: &Body) -> ocad_topo::EdgeId {
    let [p, ..] = along(0.3 * (ENDS[1] - ENDS[0]));
    let point = Point3::new(p.x, p.y, height(p));
    ocad_topoalgo::edge_at(body, point, 1.0e-6)
        .unwrap()
        .unwrap()
}

#[test]
fn an_obround_post_is_chamfered_to_its_ball() {
    let ball = sphere_solid(BALL).unwrap();
    let solid = boolean_with_builder(BoolOp::Fuse, &ball, &obround(30.0), &T).unwrap();
    let made = chamfer(&solid, &[named(&solid)], ChamferSpec::Symmetric(BACK), &T).unwrap();
    check(&made, 1.0);
    let volume = |body: &Body| solid_volume(body, SolidId(0), &T).unwrap();
    assert!(volume(&made) > volume(&solid));
}

#[test]
fn an_obround_hole_in_a_ball_is_chamfered() {
    let ball = sphere_solid(BALL).unwrap();
    let below = box_solid([-25.0, -25.0, -25.0], 50.0, 50.0, 30.0).unwrap();
    let cap = boolean_with_builder(BoolOp::Cut, &ball, &below, &T).unwrap();
    let solid = boolean_with_builder(BoolOp::Cut, &cap, &obround(30.0), &T).unwrap();
    let made = chamfer(&solid, &[named(&solid)], ChamferSpec::Symmetric(BACK), &T).unwrap();
    check(&made, -1.0);
    let volume = |body: &Body| solid_volume(body, SolidId(0), &T).unwrap();
    assert!(volume(&made) < volume(&solid));
}
