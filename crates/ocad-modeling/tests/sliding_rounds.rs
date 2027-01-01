//! Rounds under a roof whose rim is rounded, the wall nearer the rim than the
//! round is wide: the ball slides off the roof's flat underside onto the
//! rim's round. Each ball is found from the wall's plane, the underside and
//! the rim's cylinder alone, and its arc is looked for on the solid's skin.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_PI_2, PI};

use nalgebra::{Point2, Point3, Vector2, Vector3};
use ocad_brep::Body;
use ocad_geom::{Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_healing::{HealingOptions, analyze};
use ocad_math::Tolerances;
use ocad_modeling::{BoolOp, ExtrudeOptions, Profile, boolean_with_builder, extrude, fillet};
use ocad_topo::SolidId;
use ocad_topoalgo::{PointClass, classify_point, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
/// The underside's height, the rim's radius and where its round begins.
const UNDER: f64 = 3.0;
const RIM: f64 = 0.6;
const FLAT: f64 = -6.0;
const BALL: f64 = 0.9;

fn line(a: [f64; 2], b: [f64; 2]) -> Curve2 {
    let way = Vector2::from(b) - Vector2::from(a);
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Line(Line2::try_new(a.into(), way.normalize()).unwrap()),
        u1: 0.0,
        u2: way.norm(),
        sense: true,
    }))
}

fn arc(center: [f64; 2], from: f64) -> Curve2 {
    let ring = Circle2::try_new(Point2::from(center), Vector2::x(), None, RIM).unwrap();
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Circle(ring),
        u1: from,
        u2: from + FRAC_PI_2,
        sense: true,
    }))
}

fn drawn(y: Vector3<f64>, from: Point3<f64>, outline: Vec<Curve2>, way: Vector3<f64>) -> Body {
    let plane = Plane::try_new(from, Vector3::x(), y).unwrap();
    let options = ExtrudeOptions::default();
    let profile = Profile::new(plane, vec![outline]);
    extrude(&profile, way.normalize(), way.norm(), &options, &T).unwrap()
}

/// The roof, both its lower long edges rounded, on a house whose near wall
/// runs from one corner to the other.
fn house(near: [[f64; 2]; 2]) -> Body {
    let (left, right) = (FLAT - RIM, 6.0);
    let side = UNDER + RIM;
    let roof = vec![
        arc([FLAT, side], PI),
        line([FLAT, UNDER], [right - RIM, UNDER]),
        arc([right - RIM, side], -FRAC_PI_2),
        line([right, side], [right, 5.0]),
        line([right, 5.0], [left, 5.0]),
        line([left, 5.0], [left, side]),
    ];
    let start = Point3::new(0.0, 9.0, 0.0);
    let roof = drawn(Vector3::z(), start, roof, Vector3::new(0.0, -18.0, 0.0));
    // Its other walls stand square to the near one.
    let [a, b] = near.map(Vector2::from);
    let along = (b - a).normalize();
    let wide = Vector2::new(along.y, -along.x) * 5.0;
    let corners = [a, a + wide, b + wide, b].map(<[f64; 2]>::from);
    let walls = (0..4)
        .map(|k| line(corners[k], corners[(k + 1) % 4]))
        .collect();
    let walls = drawn(Vector3::y(), Point3::origin(), walls, Vector3::z() * 4.0);
    boolean_with_builder(BoolOp::Fuse, &roof, &walls, &T).unwrap()
}

/// The ball beside a place along the near wall: its centre, its contact
/// overhead and whether that is on the rim's round.
fn ball([a, b]: [Vector2<f64>; 2], s: f64) -> (Point3<f64>, Point3<f64>, bool) {
    let along = (b - a).normalize();
    let out = Vector2::new(-along.y, along.x);
    let p = a + (b - a) * s + out * BALL;
    if p.x >= FLAT {
        let contact = Point3::new(p.x, p.y, UNDER);
        return (contact - Vector3::z() * BALL, contact, false);
    }
    let axis = Vector2::new(FLAT, UNDER + RIM);
    let down = ((RIM + BALL).powi(2) - (p.x - FLAT).powi(2)).sqrt();
    let center = Vector2::new(p.x, axis.y - down);
    let touch = axis + (center - axis) * (RIM / (RIM + BALL));
    let at = |q: Vector2<f64>| Point3::new(q.x, p.y, q.y);
    (at(center), at(touch), true)
}

fn check(near: [[f64; 2]; 2]) -> [usize; 2] {
    let solid = house(near);
    let near = near.map(Vector2::from);
    let eave = near[0] + (near[1] - near[0]) * 0.4;
    let at = Point3::new(eave.x, eave.y, UNDER);
    let edge = ocad_topoalgo::edge_at(&solid, at, 1.0e-6).unwrap().unwrap();
    let made = fillet(&solid, &[edge], BALL, &T).unwrap();
    let found = analyze(&made, &HealingOptions::new(T));
    assert!(found.is_valid(), "{:?}", found.defects);
    let along = (near[1] - near[0]).normalize();
    let out = Vector3::new(-along.y, along.x, 0.0);
    let mut seen = [0; 2];
    for k in 0..41 {
        let (center, above, on_rim) = ball(near, (f64::from(k) + 0.37) / 41.0);
        seen[usize::from(on_rim)] += 1;
        let ends = [-out, (above - center) / BALL];
        let turn = ends[0].angle(&ends[1]);
        for part in [0.0, 0.3, 0.7, 1.0] {
            let [a, b] = [(1.0 - part) * turn, part * turn].map(f64::sin);
            let way = (ends[0] * a + ends[1] * b) / turn.sin();
            let class = classify_point(&made, SolidId(0), center + way * BALL, &T);
            assert_eq!(class.unwrap(), PointClass::OnBoundary, "{k} {part}");
        }
        let filled = center + (ends[0] + ends[1]).normalize() * (1.05 * BALL);
        let class = classify_point(&made, SolidId(0), filled, &T);
        assert_eq!(class.unwrap(), PointClass::Inside, "{k}");
    }
    let volume = |body: &Body| solid_volume(body, SolidId(0), &T).unwrap();
    assert!(volume(&made) > volume(&solid));
    seen
}

#[test]
fn a_round_slides_onto_the_rim_partway() {
    for near in [[[-4.7, -2.5], [-5.8, 3.5]], [[-5.8, -2.5], [-4.7, 3.5]]] {
        let seen = check(near);
        assert!(seen.iter().all(|&count| count > 5), "{seen:?}");
    }
}

#[test]
fn a_round_lies_on_the_rim_all_along() {
    assert_eq!(check([[-5.7, -2.5], [-5.7, 3.5]])[0], 0);
    assert_eq!(check([[-5.6, -2.5], [-5.8, 3.5]])[0], 0);
}

/// Half the post's width, and where its two ends are centred.
const HALF: f64 = 2.0;
const ENDS: [f64; 2] = [0.0, 8.0];

fn obround(half: f64, z: f64, height: f64) -> Body {
    let bend = |x: f64, from: f64| {
        let ring = Circle2::try_new(Point2::new(x, 0.0), Vector2::x(), None, half).unwrap();
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Circle(ring),
            u1: from,
            u2: from + PI,
            sense: true,
        }))
    };
    let [near, far] = ENDS;
    let outline = vec![
        line([near, -half], [far, -half]),
        bend(far, -FRAC_PI_2),
        line([far, half], [near, half]),
        bend(near, FRAC_PI_2),
    ];
    let from = Point3::new(0.0, 0.0, z);
    drawn(Vector3::y(), from, outline, Vector3::z() * height)
}

/// What a ball of `r` leaves under a slab that stands `over` past the post,
/// its rim rounded by `rim`: the section between wall, underside, rim and
/// ball, swept along the post's sides and turned about its ends.
fn fill(r: f64, over: f64, rim: f64) -> f64 {
    let flat = over - rim;
    let down = (r + rim).powi(2) - (r - flat).max(0.0).powi(2);
    let center = if r > flat { rim - down.sqrt() } else { -r };
    let touch = if r > flat {
        flat + (r - flat) * rim / (r + rim)
    } else {
        r
    };
    let long = 2.0 * (ENDS[1] - ENDS[0]);
    let slice = |turn: f64| {
        let x = r * (1.0 - turn.cos());
        let past = (x - flat).max(0.0);
        let above = rim - (rim * rim - past * past).sqrt();
        let high = above - (center + r * turn.sin());
        high * (long + 2.0 * PI * (HALF + x)) * r * turn.sin()
    };
    // The underside ends where the rim's round begins.
    let turn = |x: f64| (1.0 - x / r).acos();
    let places = [0.0, turn(flat.min(touch)), turn(touch)];
    let simpson = |a: f64, b: f64| {
        let n = 2000;
        let at = |k: i32| slice(a + (b - a) * f64::from(k) / f64::from(n));
        let inner: f64 = (1..n).map(|k| at(k) * f64::from(2 + 2 * (k % 2))).sum();
        (at(0) + inner + at(n)) * (b - a) / (3.0 * f64::from(n))
    };
    simpson(places[0], places[1]) + simpson(places[1], places[2])
}

#[test]
fn a_round_takes_up_the_whole_underside() {
    let (over, rim) = (0.9, 0.4);
    let volume = |body: &Body| solid_volume(body, SolidId(0), &T).unwrap();
    let round = |body: &Body, half: f64, radius: f64| {
        let at = Point3::new(3.0, -half, UNDER);
        let edge = ocad_topoalgo::edge_at(body, at, 1.0e-6).unwrap().unwrap();
        fillet(body, &[edge], radius, &T).unwrap()
    };
    let slab = obround(HALF + over, UNDER, 2.0);
    let solid = boolean_with_builder(BoolOp::Fuse, &obround(HALF, 0.0, 4.0), &slab, &T).unwrap();
    let rimmed = round(&solid, HALF + over, rim);
    // Short of the rim's round, just to it, and onto it.
    for r in [0.3, over - rim, 0.7, 1.1] {
        let made = round(&rimmed, HALF, r);
        let found = analyze(&made, &HealingOptions::new(T));
        assert!(found.is_valid(), "{r}: {:?}", found.defects);
        let (gained, truth) = (volume(&made) - volume(&rimmed), fill(r, over, rim));
        assert!(
            (gained - truth).abs() < 1.0e-6 * truth,
            "{r}: {gained} {truth}"
        );
    }
}
