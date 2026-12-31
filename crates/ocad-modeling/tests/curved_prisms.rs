//! Rounds on prisms with curved walls: all over, where the solid is what its
//! inset swept by a ball fills, and along one arc that meets another at a kink.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_PI_2, PI};

use nalgebra::{Point2, Point3, Vector2, Vector3};
use ocad_brep::Body;
use ocad_geom::{Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_healing::{HealingOptions, analyze};
use ocad_math::Tolerances;
use ocad_modeling::{ExtrudeOptions, Profile, extrude, fillet};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::{edge_at, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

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

fn prism(outline: Vec<Curve2>, height: f64) -> Body {
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let profile = Profile::new(plane, vec![outline]);
    extrude(
        &profile,
        Vector3::z(),
        height,
        &ExtrudeOptions::default(),
        &T,
    )
    .unwrap()
}

fn volume(body: &Body) -> f64 {
    let defects = analyze(body, &HealingOptions::new(T)).defects;
    assert!(defects.is_empty(), "{defects:?}");
    solid_volume(body, SolidId(0), &T).unwrap()
}

/// Steiner's formula for a prism of base area `a`, outline `l` and height `h`
/// swept by a ball.
fn swept(a: f64, l: f64, h: f64, r: f64) -> f64 {
    a * h + (2.0 * a + l * h) * r + (PI * h + FRAC_PI_2 * l) * r * r + 4.0 / 3.0 * PI * r.powi(3)
}

fn rounded_all_over(body: &Body, r: f64) -> Body {
    let edges: Vec<EdgeId> = (0..body.topo().len_edges() as u32).map(EdgeId).collect();
    fillet(body, &edges, r, &T).unwrap()
}

#[test]
fn a_half_cylinder_rounded_all_over() {
    let (wide, height) = (6.0, 14.0);
    let (left, right) = (Point2::new(-wide, 0.0), Point2::new(wide, 0.0));
    let body = prism(
        vec![line(left, right), arc(Point2::origin(), wide, 0.0, PI)],
        height,
    );
    for r in [0.5, 2.0] {
        let inner = wide - r;
        let half = (r / inner).acos();
        let chord = (inner * inner - r * r).sqrt();
        let area = inner * inner * half - r * chord;
        let outline = 2.0 * (inner * half + chord);
        let want = swept(area, outline, height - 2.0 * r, r);
        let got = volume(&rounded_all_over(&body, r));
        assert!((got - want).abs() < 1.0e-6, "r {r}: {got} for {want}");
    }
}

#[test]
fn a_lens_rounded_all_over() {
    let (wide, off, height) = (6.0_f64, 2.0_f64, 12.0);
    let half = (off / wide).acos();
    let at = |x: f64| Point2::new(x, 0.0);
    let body = prism(
        vec![
            arc(at(-off), wide, -half, 2.0 * half),
            arc(at(off), wide, PI - half, 2.0 * half),
        ],
        height,
    );
    let r = 1.0;
    let inner = wide - r;
    let half = (off / inner).acos();
    let area = 2.0 * (inner * inner * half - off * (inner * inner - off * off).sqrt());
    let want = swept(area, 4.0 * inner * half, height - 2.0 * r, r);
    let got = volume(&rounded_all_over(&body, r));
    assert!((got - want).abs() < 1.0e-6, "{got} for {want}");
}

/// The round along the wide arc has to run on to the narrow arc's wall, not
/// stop square to its own edge.
#[test]
fn a_round_along_an_arc_ends_on_the_wall_past_the_kink() {
    let (wide, narrow) = (33.421154435977726, 7.594390233556409);
    let (from, sweep) = (-0.43095827373473433, 0.753695787505362);
    let (start, turn) = (0.06093812597147824, 0.9603487427639086);
    let center = Point2::new(24.115350817212537, 10.137482938016756);
    let on = |c: Point2<f64>, r: f64, a: f64| c + Vector2::new(a.cos(), a.sin()) * r;
    let body = prism(
        vec![
            line(Point2::origin(), on(Point2::origin(), wide, from)),
            arc(Point2::origin(), wide, from, sweep),
            arc(center, narrow, start, turn),
            line(on(center, narrow, start + turn), center),
            line(center, Point2::origin()),
        ],
        10.0,
    );
    let middle = on(Point2::origin(), wide, from + 0.5 * sweep);
    let edge = edge_at(&body, Point3::new(middle.x, middle.y, 10.0), 1.0e-6);
    let made = fillet(&body, &[edge.unwrap().unwrap()], 0.9734626607415198, &T).unwrap();
    assert!(volume(&made) < volume(&body));
}
