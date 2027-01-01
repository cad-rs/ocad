//! An upright cylinder half sunk in a leaning wall, rounded where both stand
//! on the floor. The two rounds end at different heights. Every level section
//! is a half plane and a disc together, so the volume the rounds take is an
//! integral over the height. Where the cylinder leans with the wall, each ball
//! is found from the two faces it rolls on, and its arc is looked for on the
//! skin wherever the ball clears the third.
#![allow(clippy::unwrap_used)]

use std::f64::consts::PI;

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
const POST: f64 = 2.0;
/// How far before the wall's foot the cylinder's axis stands.
const OUT: f64 = 1.0;
const HALF: f64 = 10.0;
const BALL: f64 = 0.8;

fn prism(outline: &[[f64; 2]]) -> Body {
    let lines = (0..outline.len())
        .map(|k| {
            let (a, b) = (outline[k], outline[(k + 1) % outline.len()]);
            let way = Vector2::from(b) - Vector2::from(a);
            Curve2::Trimmed(Box::new(TrimmedCurve2 {
                basis: Curve2::Line(Line2::try_new(a.into(), way.normalize()).unwrap()),
                u1: 0.0,
                u2: way.norm(),
                sense: true,
            }))
        })
        .collect();
    let plane = Plane::try_new(Point3::new(-HALF, 0.0, 0.0), Vector3::y(), Vector3::z()).unwrap();
    drawn(plane, lines, 2.0 * HALF)
}

fn drawn(plane: Plane, outline: Vec<Curve2>, height: f64) -> Body {
    let way = plane.normal();
    let profile = Profile::new(plane, vec![outline]);
    extrude(&profile, way, height, &ExtrudeOptions::default(), &T).unwrap()
}

fn post(from: f64, height: f64) -> Body {
    let ring = Circle2::try_new(Point2::origin(), Vector2::x(), None, POST).unwrap();
    let ring = Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Circle(ring),
        u1: 0.0,
        u2: 2.0 * PI,
        sense: true,
    }));
    let plane = Plane::try_new(Point3::new(0.0, -OUT, from), Vector3::x(), Vector3::y()).unwrap();
    drawn(plane, vec![ring], height)
}

/// What lies between the sections with and without the rounds, for a wall at
/// `y = lean * z`.
fn taken(lean: f64) -> f64 {
    let long = lean.hypot(1.0);
    let middle = BALL * (lean - long);
    let ends = [BALL, BALL * (1.0 - lean / long)];
    let before = |radius: f64, line: f64| {
        let d = line + OUT;
        radius * radius * (PI - (d / radius).acos()) + d * (radius * radius - d * d).sqrt()
    };
    let slice = |z: f64| {
        let arc = (BALL * BALL - (BALL - z).powi(2)).max(0.0).sqrt();
        let radius = POST + if z < ends[0] { BALL - arc } else { 0.0 };
        let wall = lean * z;
        let line = if z < ends[1] { middle + arc } else { wall };
        2.0 * HALF * (wall - line) + before(radius, line) - before(POST, wall)
    };
    let simpson = |a: f64, b: f64| {
        let n = 4000;
        let at = |k: i32| {
            let s = f64::from(k) / f64::from(n);
            slice(a + (b - a) * s * s) * 2.0 * s
        };
        let inner: f64 = (1..n).map(|k| at(k) * f64::from(2 + 2 * (k % 2))).sum();
        (at(0) + inner + at(n)) * (b - a) / (3.0 * f64::from(n))
    };
    let (low, high) = (ends[0].min(ends[1]), ends[0].max(ends[1]));
    simpson(0.0, low) + simpson(low, high)
}

fn rounded(body: &Body) -> f64 {
    let foot = (POST * POST - OUT * OUT).sqrt();
    let side = 0.5 * (HALF + foot);
    let places = [[0.0, -OUT - POST], [-side, 0.0], [side, 0.0]];
    let edges = places.map(|[x, y]| {
        let edge = ocad_topoalgo::edge_at(body, Point3::new(x, y, 0.0), 1.0e-6);
        edge.unwrap().unwrap()
    });
    let made = fillet(body, &edges, BALL, &T).unwrap();
    let found = analyze(&made, &HealingOptions::new(T));
    assert!(found.is_valid(), "{:?}", found.defects);
    let volume = |body: &Body| solid_volume(body, SolidId(0), &T).unwrap();
    volume(&made) - volume(body)
}

/// A cylinder whose axis runs along a wall at `y = lean * z`, before it.
struct Leaning {
    up: Vector3<f64>,
    out: Vector3<f64>,
}

impl Leaning {
    fn new(lean: f64) -> Self {
        Self {
            up: Vector3::new(0.0, lean, 1.0).normalize(),
            out: Vector3::new(0.0, -1.0, lean).normalize(),
        }
    }

    fn post(&self, from: f64, to: f64) -> Body {
        let ring = Circle2::try_new(Point2::origin(), Vector2::x(), None, POST).unwrap();
        let ring = Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Circle(ring),
            u1: 0.0,
            u2: 2.0 * PI,
            sense: true,
        }));
        let start = Point3::from(self.out * OUT + self.up * from);
        let plane = Plane::try_new(start, Vector3::x(), -self.out).unwrap();
        assert!((plane.normal() - self.up).norm() < 1.0e-12);
        drawn(plane, vec![ring], to - from)
    }

    /// The point at `high` of the line along the cylinder, `radius` off its
    /// axis and turned by `turn`, and the way there from the axis.
    fn beside(&self, turn: f64, radius: f64, high: f64) -> (Point3<f64>, Vector3<f64>) {
        let way = Vector3::x() * turn.cos() + self.out * turn.sin();
        let foot = self.out * OUT + way * radius;
        let point = foot + self.up * ((high - foot.z) / self.up.z);
        (Point3::from(point), way)
    }

    /// The balls that touch the floor and one of the walls and clear the
    /// other: the centre, and the way to the wall each touches.
    fn balls(&self) -> Vec<(Point3<f64>, Vector3<f64>)> {
        let mut found = Vec::new();
        for k in 0..60 {
            let part = (f64::from(k) + 0.37) / 60.0;
            let (center, way) = self.beside(2.0 * PI * part, POST + BALL, BALL);
            if center.coords.dot(&self.out) > BALL {
                found.push((center, -way));
            }
            let along = Vector3::x() * (HALF * (2.0 * part - 1.0));
            let foot = self.out * BALL;
            let center = along + foot + self.up * ((BALL - foot.z) / self.up.z);
            let off = center - self.out * OUT;
            if (off - self.up * off.dot(&self.up)).norm() > POST + BALL {
                found.push((Point3::from(center), -self.out));
            }
        }
        found
    }

    fn check(&self, body: &Body, filled: PointClass) {
        let foot = (POST * POST - OUT * OUT).sqrt();
        let side = 0.5 * (HALF + foot);
        let places = [
            self.beside(0.5 * PI, POST, 0.0).0,
            Point3::new(-side, 0.0, 0.0),
            Point3::new(side, 0.0, 0.0),
        ];
        let edges = places.map(|at| {
            let edge = ocad_topoalgo::edge_at(body, at, 1.0e-6);
            edge.unwrap().unwrap()
        });
        let made = fillet(body, &edges, BALL, &T).unwrap();
        let found = analyze(&made, &HealingOptions::new(T));
        assert!(found.is_valid(), "{:?}", found.defects);
        let class = |p| classify_point(&made, SolidId(0), p, &T).unwrap();
        let balls = self.balls();
        assert!(balls.len() > 40);
        for (center, way) in balls {
            let ends = [-Vector3::z(), way];
            let turn = ends[0].angle(&ends[1]);
            for part in [0.0, 0.3, 0.7, 1.0] {
                let [a, b] = [(1.0 - part) * turn, part * turn].map(f64::sin);
                let to = (ends[0] * a + ends[1] * b) / turn.sin();
                assert_eq!(
                    class(center + to * BALL),
                    PointClass::OnBoundary,
                    "{center} {part}"
                );
            }
            let past = (ends[0] + ends[1]).normalize() * (1.05 * BALL);
            assert_eq!(class(center + past), filled, "{center}");
        }
    }
}

#[test]
fn rounds_about_a_post_leaning_with_its_wall() {
    for lean in LEANS {
        let (low, high) = (-1.0, 6.0);
        let wall = [
            [lean * low, low],
            [5.0, low],
            [5.0, high],
            [lean * high, high],
        ];
        let floor = prism(&[[-HALF, -3.0], [6.0, -3.0], [6.0, 0.0], [-HALF, 0.0]]);
        let fuse = |a: &Body, b: &Body| boolean_with_builder(BoolOp::Fuse, a, b, &T).unwrap();
        let leaning = Leaning::new(lean);
        let solid = fuse(&fuse(&floor, &prism(&wall)), &leaning.post(-1.0, 5.5));
        leaning.check(&solid, PointClass::Inside);
    }
}

#[test]
fn rounds_about_a_hole_leaning_with_its_wall() {
    for lean in LEANS {
        let high = 6.0;
        let block = prism(&[[-HALF, 0.0], [0.0, 0.0], [lean * high, high], [-HALF, high]]);
        let leaning = Leaning::new(lean);
        let solid = boolean_with_builder(BoolOp::Cut, &block, &leaning.post(-1.0, 8.0), &T);
        leaning.check(&solid.unwrap(), PointClass::Outside);
    }
}

const LEANS: [f64; 2] = [0.14, -0.14];

#[test]
fn rounds_about_a_post_sunk_in_a_leaning_wall() {
    for lean in LEANS {
        let (low, high) = (-1.0, 6.0);
        let wall = [
            [lean * low, low],
            [5.0, low],
            [5.0, high],
            [lean * high, high],
        ];
        let floor = prism(&[[-HALF, -3.0], [6.0, -3.0], [6.0, 0.0], [-HALF, 0.0]]);
        let fuse = |a: &Body, b: &Body| boolean_with_builder(BoolOp::Fuse, a, b, &T).unwrap();
        let solid = fuse(&fuse(&floor, &prism(&wall)), &post(low, 6.5));
        let (gained, truth) = (rounded(&solid), taken(lean));
        assert!(
            (gained - truth).abs() < 1.0e-6 * truth,
            "{lean}: {gained} {truth}"
        );
    }
}

#[test]
fn rounds_about_a_hole_in_a_leaning_wall() {
    for lean in LEANS {
        let high = 6.0;
        let block = prism(&[[-HALF, 0.0], [0.0, 0.0], [lean * high, high], [-HALF, high]]);
        let solid = boolean_with_builder(BoolOp::Cut, &block, &post(-1.0, 8.0), &T).unwrap();
        let (lost, truth) = (-rounded(&solid), taken(lean));
        assert!(
            (lost - truth).abs() < 1.0e-6 * truth,
            "{lean}: {lost} {truth}"
        );
    }
}
