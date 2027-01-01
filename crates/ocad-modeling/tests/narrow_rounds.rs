//! Rounds along the sides of a bar with a crowned top and its end's top edge
//! rounded before: the chain runs on over the end's round, whose radius the
//! ball only just fits in or does not.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

use nalgebra::{Point2, Point3, Vector2, Vector3};
use ocad_brep::Body;
use ocad_geom::{Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_healing::{HealingOptions, analyze};
use ocad_math::Tolerances;
use ocad_modeling::{ExtrudeOptions, Profile, extrude, fillet};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::{PointClass, classify_point, edge_at, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

/// The bar runs along x from 0, its sides at y = ±WIDE, its crown about the
/// line z = AXIS with the radius CROWN.
const LONG: f64 = 14.0;
const WIDE: f64 = 1.5;
const CROWN: f64 = 3.0;
const AXIS: f64 = 2.5;
const END: f64 = 0.8;

fn trimmed(basis: Curve2, u1: f64, u2: f64) -> Curve2 {
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis,
        u1,
        u2,
        sense: true,
    }))
}

fn line(a: Point2<f64>, b: Point2<f64>) -> Curve2 {
    let line = Line2::try_new(a, b - a).unwrap();
    trimmed(Curve2::Line(line), 0.0, (b - a).norm())
}

fn arc(center: Point2<f64>, radius: f64, from: f64, sweep: f64) -> Curve2 {
    let circle = Circle2::try_new(center, Vector2::x(), None, radius).unwrap();
    trimmed(Curve2::Circle(circle), from, from + sweep)
}

fn top(y: f64) -> f64 {
    AXIS + (CROWN * CROWN - y * y).sqrt()
}

fn bar() -> Body {
    let plane = Plane::try_new(Point3::origin(), Vector3::y(), Vector3::z()).unwrap();
    let (right, left) = (Point2::new(WIDE, 0.0), Point2::new(-WIDE, 0.0));
    let up = Vector2::new(0.0, top(WIDE));
    let half = (WIDE / CROWN).asin();
    let outline = vec![
        line(left, right),
        line(right, right + up),
        arc(Point2::new(0.0, AXIS), CROWN, FRAC_PI_2 - half, 2.0 * half),
        line(left + up, left),
    ];
    let profile = Profile::new(plane, vec![outline]);
    extrude(&profile, Vector3::x(), LONG, &ExtrudeOptions::default(), &T).unwrap()
}

fn rounded(body: &Body, places: &[Point3<f64>], radius: f64) -> Body {
    let edges: Vec<EdgeId> = places
        .iter()
        .map(|&place| edge_at(body, place, 1.0e-6).unwrap().unwrap())
        .collect();
    fillet(body, &edges, radius, &T).unwrap()
}

fn sides() -> [Point3<f64>; 2] {
    [WIDE, -WIDE].map(|y| Point3::new(7.0, y, top(y)))
}

fn end() -> Point3<f64> {
    Point3::new(LONG, 0.3, top(0.3))
}

fn volume(body: &Body) -> f64 {
    let defects = analyze(body, &HealingOptions::new(T)).defects;
    assert!(defects.is_empty(), "{defects:?}");
    solid_volume(body, SolidId(0), &T).unwrap()
}

/// The midpoint rule.
fn integral(f: impl Fn(f64) -> f64, from: f64, to: f64) -> f64 {
    const PARTS: u32 = 1000;
    let step = (to - from) / f64::from(PARTS);
    (0..PARTS)
        .map(|k| f(from + (f64::from(k) + 0.5) * step) * step)
        .sum()
}

/// What a ball takes off one side, resting in the bar's corner where it turns
/// from the crown to the end: along the crown, down the end, and of the
/// quadrant between the two all but the ball.
fn taken(r: f64) -> [f64; 2] {
    let y = WIDE - r;
    let rise = ((CROWN - r).powi(2) - y * y).sqrt();
    let reach = |angle: f64| {
        let (sin, cos) = angle.sin_cos();
        let along = y * cos + rise * sin;
        let crown = -along + (along * along + CROWN * CROWN - (CROWN - r).powi(2)).sqrt();
        crown.min(r / cos)
    };
    let spandrel = |angle: f64| 0.5 * (reach(angle).powi(2) - r * r);
    // Parted where the side ends and the crown starts.
    let edge = (top(WIDE) - AXIS - rise).atan2(r);
    let last = rise.atan2(y);
    let along = integral(spandrel, 0.0, edge) + integral(spandrel, edge, last);
    // The end's round takes some of the height there.
    let high = |x: f64, y: f64| {
        let within = (x - (r - END)).clamp(0.0, END);
        let crown = CROWN - END + (END * END - within * within).sqrt();
        AXIS + (crown * crown - y * y).sqrt().min(rise)
    };
    let ray = |angle: f64| {
        let (sin, cos) = angle.sin_cos();
        integral(|t| high(t * cos, y + t * sin) * t, r, r / cos.max(sin))
    };
    let down = integral(ray, 0.0, FRAC_PI_4) + integral(ray, FRAC_PI_4, FRAC_PI_2);
    let above = |crown: f64| {
        let wide = (crown * crown - rise * rise).sqrt().min(WIDE);
        let high = |y: f64| {
            0.5 * (y * (crown * crown - y * y).sqrt() + crown * crown * (y / crown).asin())
        };
        high(wide) - high(y) - rise * (wide - y)
    };
    let end = |turn: f64| above(CROWN - END + END * turn.cos()) * END * turn.cos();
    let quadrant = (r - END) * above(CROWN) + integral(end, 0.0, FRAC_PI_2) - PI * r.powi(3) / 6.0;
    [along * (LONG - r) + down, quadrant]
}

/// Of that quadrant, what lies past the arc in which a ball as wide as the
/// end's round touches it, on the bar's middle side.
fn spare() -> f64 {
    let (y, r) = (WIDE - END, END);
    let rise = ((CROWN - r).powi(2) - y * y).sqrt();
    let lean = y.atan2(rise);
    let past = |crown: f64| {
        let sector = crown * crown * (lean - (y / crown).asin());
        0.5 * (sector - y * ((crown * crown - y * y).sqrt() - rise))
    };
    let end = |turn: f64| past(CROWN - r + r * turn.cos()) * r * turn.cos();
    integral(end, 0.0, FRAC_PI_2) - lean * r.powi(3) / 3.0
}

#[test]
fn a_ball_as_wide_as_the_round_it_crosses_turns_on_one_spot() {
    let before = rounded(&bar(), &[end()], END);
    let made = rounded(&before, &sides(), END);
    let want = volume(&before) - 2.0 * (taken(END).iter().sum::<f64>() - spare());
    let got = volume(&made);
    assert!((got - want).abs() < 1.0e-5, "{got} for {want}");
}

/// Where the ball does not fit in the end's round, the result lies between
/// what a ball at rest there leaves and the bar as it was.
#[test]
#[ignore = "slow: rounds past a narrower one; run with cargo xtask ci --full"]
fn a_wider_round_runs_on_past_a_narrower_one() {
    let before = rounded(&bar(), &[end()], END);
    for r in [1.0, 1.11] {
        let made = rounded(&before, &sides(), r);
        let [runs, quadrant] = taken(r);
        let least = volume(&before) - 2.0 * (runs + quadrant);
        let got = volume(&made);
        assert!(
            least < got && got < least + 2.0 * quadrant,
            "r {r}: {got} over {least}"
        );
        let class = |x: f64, y: f64, z: f64| {
            classify_point(&made, SolidId(0), Point3::new(x, y, z), &T).unwrap()
        };
        for side in [1.0, -1.0] {
            let y = side * (WIDE - 0.02);
            assert_eq!(class(7.0, y, top(WIDE) - 0.02), PointClass::Outside);
            assert_eq!(class(LONG - 0.02, y, 1.0), PointClass::Outside);
            // The middle of the end's round stays.
            let (deep, slant) = (LONG - END, END * 0.5_f64.sqrt());
            let on = Point3::new(deep + slant, 0.0, AXIS + CROWN - END + slant);
            assert_eq!(class(on.x, on.y, on.z), PointClass::OnBoundary);
        }
    }
}

/// The three rounds meet at the end's corners with the upright edge sharp; the
/// end's reaches farther down it than the side's.
#[test]
#[ignore = "slow: three rounds at a corner with a sharp edge; run with cargo xtask ci --full"]
fn rounds_of_unequal_reach_meet_on_a_sharp_edge() {
    let [one, two] = sides();
    for r in [0.4, 0.7] {
        let made = rounded(&bar(), &[end(), one, two], r);
        volume(&made);
        // The end's round leaves the upright where the ball's circle does.
        let foot = AXIS + ((CROWN - r).powi(2) - WIDE * WIDE).sqrt();
        let corner = (0..made.topo().len_vertices() as u32)
            .map(|k| made.point(ocad_topo::VertexId(k)).unwrap())
            .map(|p| (p - Point3::new(LONG, WIDE, foot)).norm())
            .fold(f64::INFINITY, f64::min);
        assert!(corner < 1.0e-7, "r {r}: {corner:e}");
    }
}
