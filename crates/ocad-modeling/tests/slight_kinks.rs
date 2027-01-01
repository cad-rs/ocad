//! Rims that run from one arc into a tighter one at a slight kink, either way:
//! too slight for a corner, and too wide to pass for smooth.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::f64::consts::{FRAC_PI_4, PI};

use nalgebra::{Point2, Point3, Vector2, Vector3};
use ocad_brep::Body;
use ocad_geom::{Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_healing::{HealingOptions, analyze};
use ocad_math::Tolerances;
use ocad_modeling::{ChamferSpec, ExtrudeOptions, Profile, chamfer, extrude, fillet};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::{edge_at, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
const WIDE: f64 = 10.0;
const TIGHT: f64 = 5.0;
const TALL: f64 = 8.0;
const SIZE: f64 = 1.0;
/// The kink's place on the wide arc, and where the arcs start and stop.
const TURN: f64 = 1.4;
const START: f64 = 0.3;
const SWEEP: f64 = 0.9;
const KINKS: [f64; 5] = [1.0e-7, 1.0e-6, 1.0e-5, 1.0e-4, 5.0e-4];

fn on(center: Point2<f64>, radius: f64, angle: f64) -> Point2<f64> {
    center + Vector2::new(angle.cos(), angle.sin()) * radius
}

fn trimmed(basis: Curve2, u1: f64, u2: f64) -> Curve2 {
    let sense = true;
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis,
        u1,
        u2,
        sense,
    }))
}

/// A plate of two sectors whose arcs turn by `kink` into one another, and a
/// point on the rim of each arc.
fn plate(kink: f64) -> (Body, [Point3<f64>; 2]) {
    let hub = Point2::origin();
    let corner = on(hub, WIDE, TURN);
    let way = TURN + kink;
    let center = on(corner, -TIGHT, way);
    let arc = |center, radius, from: f64, to: f64| {
        let circle = Circle2::try_new(center, Vector2::x(), None, radius).unwrap();
        trimmed(Curve2::Circle(circle), from, to)
    };
    let line = |a: Point2<f64>, b: Point2<f64>| {
        let line = Line2::try_new(a, b - a).unwrap();
        trimmed(Curve2::Line(line), 0.0, (b - a).norm())
    };
    let outline = vec![
        arc(hub, WIDE, START, TURN),
        arc(center, TIGHT, way, way + SWEEP),
        line(on(center, TIGHT, way + SWEEP), center),
        line(center, hub),
        line(hub, on(hub, WIDE, START)),
    ];
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let profile = Profile::new(plane, vec![outline]);
    let options = ExtrudeOptions::default();
    let body = extrude(&profile, Vector3::z(), TALL, &options, &T).unwrap();
    let up = |p: Point2<f64>| Point3::new(p.x, p.y, TALL);
    let wide = on(hub, WIDE, 0.5 * (START + TURN));
    let tight = on(center, TIGHT, way + 0.5 * SWEEP);
    (body, [up(wide), up(tight)])
}

fn volume(body: &Body) -> f64 {
    solid_volume(body, SolidId(0), &T).unwrap()
}

/// What a blend of section area `section`, its middle `deep` under the wall,
/// takes off both rims: Pappus along each arc, and at the kink the wedge both
/// take, or that neither does.
fn taken(section: f64, deep: f64, kink: f64) -> f64 {
    let arcs = (WIDE - deep) * (TURN - START) + (TIGHT - deep) * SWEEP;
    section * (arcs - deep * kink)
}

fn holds(what: &str, kink: f64, base: &Body, blended: &Body, taken: f64) {
    let defects = analyze(blended, &HealingOptions::new(T)).defects;
    assert!(defects.is_empty(), "{what} at {kink}: {defects:?}");
    let off = volume(blended) - (volume(base) - taken);
    assert!(off.abs() < 1.0e-7, "{what} at {kink}: off by {off:e}");
}

#[test]
fn both_rims_are_blended_through_a_slight_kink() {
    for kink in KINKS.into_iter().flat_map(|kink| [kink, -kink]) {
        let (base, points) = plate(kink);
        let edges = points.map(|p| edge_at(&base, p, 1.0e-6).unwrap().expect("a rim"));
        let round = SIZE * SIZE * (1.0 - FRAC_PI_4);
        let deep = SIZE * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
        let named: [&[EdgeId]; 2] = [&edges, &edges[..1]];
        for edges in named {
            let blended = fillet(&base, edges, SIZE, &T).unwrap();
            holds("round", kink, &base, &blended, taken(round, deep, kink));
        }
        let spec = ChamferSpec::Symmetric(SIZE);
        let cut = chamfer(&base, &edges, spec, &T).unwrap();
        let bevel = 0.5 * SIZE * SIZE;
        holds("bevel", kink, &base, &cut, taken(bevel, SIZE / 3.0, kink));
    }
}
