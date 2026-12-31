//! Ruled lofts, sweeps along lines and arcs, and blocks under a height field,
//! against closed forms.
#![allow(clippy::unwrap_used, clippy::excessive_precision)]

use nalgebra::{Point2, Point3, Vector2, Vector3, Vector4};
use ocad_brep::{Body, Curve3, TrimmedCurve3};
use ocad_geom::{BSplineCurve, Circle2, Circle3, Curve2, Line2, Line3, Plane, TrimmedCurve2};
use ocad_math::Tolerances;
use ocad_modeling::{LoftOptions, Profile, SweepOptions, height_field_block, loft, screw, sweep};
use ocad_topo::{FaceId, FaceUse, Sense, SolidId};
use std::f64::consts::{FRAC_PI_2, PI};

const T: Tolerances = Tolerances {
    linear: 1.0e-9,
    angular: 1.0e-9,
};

fn line(a: [f64; 2], b: [f64; 2]) -> Curve2 {
    let (a, b) = (Point2::from(a), Point2::from(b));
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Line(Line2::try_new(a, b - a).unwrap()),
        u1: 0.0,
        u2: (b - a).norm(),
        sense: true,
    }))
}

fn arc(center: [f64; 2], radius: f64, start: f64, sweep: f64) -> Curve2 {
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Circle(
            Circle2::try_new(Point2::from(center), Vector2::x(), None, radius).unwrap(),
        ),
        u1: start,
        u2: start + sweep,
        sense: true,
    }))
}

fn rectangle(a: f64, b: f64) -> Vec<Curve2> {
    let at = [[-a, -b], [a, -b], [a, b], [-a, b]];
    (0..4).map(|k| line(at[k], at[(k + 1) % 4])).collect()
}

/// A stadium: two half circles of radius `r` about `(±c, 0)`, scaled by `s`.
fn stadium(c: f64, r: f64, s: f64) -> Vec<Curve2> {
    let (c, r) = (c * s, r * s);
    vec![
        line([-c, -r], [c, -r]),
        arc([c, 0.0], r, -FRAC_PI_2, PI),
        line([c, r], [-c, r]),
        arc([-c, 0.0], r, FRAC_PI_2, PI),
    ]
}

fn drawn(loops: Vec<Vec<Curve2>>, z: f64) -> Profile {
    let plane = Plane::try_new(Point3::new(0.0, 0.0, z), Vector3::x(), Vector3::y()).unwrap();
    Profile::new(plane, loops)
}

fn volume(body: &Body) -> f64 {
    ocad_healing::validate(body, &ocad_healing::HealingOptions::new(T)).unwrap();
    ocad_topoalgo::solid_volume(body, SolidId(0), &T).unwrap()
}

fn area(body: &Body) -> f64 {
    let area = |face| {
        let sense = Sense::Forward;
        ocad_topoalgo::face_area(body, &FaceUse { face, sense }, &T).unwrap()
    };
    (0..body.topo().len_faces() as u32)
        .map(|k| area(FaceId(k)))
        .sum()
}

fn near(got: f64, want: f64) {
    assert!((got - want).abs() <= 1.0e-9 * want, "{got} for {want}");
}

fn ruled(sections: &[Profile]) -> Body {
    loft(sections, &LoftOptions { ruled: true }, &T).unwrap()
}

#[test]
fn a_ruled_loft_to_a_scaled_copy_weighs_a_frustum() {
    let (h, s) = (5.0, 0.4);
    let share = h * (1.0 + s + s * s) / 3.0;
    // Flat walls.
    let boxed = ruled(&[
        drawn(vec![rectangle(3.0, 2.0)], 0.0),
        drawn(vec![rectangle(3.0 * s, 2.0 * s)], h),
    ]);
    near(volume(&boxed), 24.0 * share);
    // Round ends off the axis: leaning cones.
    let round = ruled(&[
        drawn(vec![stadium(2.0, 1.5, 1.0)], 0.0),
        drawn(vec![stadium(2.0, 1.5, s)], h),
    ]);
    near(volume(&round), (12.0 + PI * 1.5 * 1.5) * share);
    // A circle off the axis closes on itself.
    let whole = |s: f64| vec![vec![arc([2.0 * s, 0.0], 1.5 * s, 0.0, 2.0 * PI)]];
    let leaning = ruled(&[drawn(whole(1.0), 0.0), drawn(whole(s), h)]);
    near(volume(&leaning), PI * 1.5 * 1.5 * share);
}

fn trimmed(basis: Curve3, reach: f64) -> Curve3 {
    Curve3::Trimmed(Box::new(TrimmedCurve3 {
        basis,
        u1: 0.0,
        u2: reach,
        sense: true,
    }))
}

/// Up by `up`, round a bend of `radius` toward x through a right angle, and on
/// along x by `on`.
fn hook(up: f64, radius: f64, on: f64) -> Vec<Curve3> {
    let (x, z) = (Vector3::x(), Vector3::z());
    let hub = Point3::new(radius, 0.0, up);
    let bend = Circle3::try_new(hub, -x, z, radius).unwrap();
    let last = Line3::try_new(hub + z * radius, x).unwrap();
    vec![
        trimmed(
            Curve3::Line(Line3::try_new(Point3::origin(), z).unwrap()),
            up,
        ),
        trimmed(Curve3::Circle(bend), FRAC_PI_2),
        trimmed(Curve3::Line(last), on),
    ]
}

#[test]
fn a_sweep_round_a_bend_weighs_its_section_by_its_path() {
    let length = 4.0 + 5.0 * FRAC_PI_2 + 3.0;
    let straight = SweepOptions::default();
    let bar = drawn(vec![rectangle(1.5, 1.0)], 0.0);
    let bar = sweep(&bar, &hook(4.0, 5.0, 3.0), &straight, &T).unwrap();
    near(volume(&bar), 6.0 * length);
    near(area(&bar), 2.0 * 6.0 + 10.0 * length);
    // A pipe: the hole runs through.
    let circle = |r| vec![arc([0.0, 0.0], r, 0.0, 2.0 * PI)];
    let pipe = drawn(vec![circle(2.0), circle(1.5)], 0.0);
    let pipe = sweep(&pipe, &hook(4.0, 5.0, 3.0), &straight, &T).unwrap();
    near(volume(&pipe), PI * (4.0 - 2.25) * length);
    near(
        area(&pipe),
        2.0 * PI * (4.0 - 2.25) + 2.0 * PI * 3.5 * length,
    );
}

#[test]
fn a_sweep_refuses_a_bend_the_section_reaches_across() {
    let bar = drawn(vec![rectangle(5.5, 1.0)], 0.0);
    assert!(sweep(&bar, &hook(4.0, 5.0, 3.0), &SweepOptions::default(), &T).is_err());
}

#[test]
fn a_block_under_a_height_field_weighs_the_fields_mean() {
    let knots = [0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0];
    let plain = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let heights: Vec<Vec<f64>> = (0..5)
        .map(|i| {
            (0..4)
                .map(|j| 3.0 + 0.4 * f64::from((i * 3 + j * 2) % 5))
                .collect()
        })
        .collect();
    let base = Plane::try_new(Point3::new(1.0, 2.0, 3.0), Vector3::x(), Vector3::y()).unwrap();
    let block = height_field_block(&base, [6.0, 4.0], [&knots, &plain], &heights, &T).unwrap();
    // A basis function weighs its knots' spread over four.
    let share = |knots: &[f64], i: usize| (knots[i + 4] - knots[i]) / 4.0;
    let mean: f64 = (0..20)
        .map(|k| heights[k / 4][k % 4] * share(&knots, k / 4) * share(&plain, k % 4))
        .sum();
    near(volume(&block), 24.0 * mean);
}

/// The four cubic basis functions of the clamped `knots` alive at `t`, from
/// the first's index.
fn basis(knots: &[f64], t: f64) -> (usize, [f64; 4]) {
    let last = knots.len() - 5;
    let span = (3..=last).rev().find(|&k| knots[k] <= t).unwrap();
    let mut values = [1.0, 0.0, 0.0, 0.0];
    for degree in 1..=3 {
        let mut carried = 0.0;
        for k in 0..degree {
            let (lo, hi) = (knots[span + 1 + k - degree], knots[span + 1 + k]);
            let share = values[k] / (hi - lo);
            values[k] = carried + (hi - t) * share;
            carried = (t - lo) * share;
        }
        values[degree] = carried;
    }
    (span - 3, values)
}

#[test]
fn points_beside_a_wavy_block_fall_on_their_side_of_it() {
    let knots_u = [0.0, 0.0, 0.0, 0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0, 1.0, 1.0, 1.0];
    let knots_v = [0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0];
    let heights: Vec<Vec<f64>> = [
        [3.1, 2.6, 4.1, 3.8, 5.0],
        [3.0, 4.2, 3.6, 5.0, 3.2],
        [3.8, 2.6, 3.9, 2.4, 4.4],
        [5.5, 4.0, 2.9, 4.1, 2.9],
        [2.6, 2.0, 2.8, 4.6, 5.2],
        [2.4, 2.8, 5.2, 5.1, 0.003],
    ]
    .map(|row| row.to_vec())
    .to_vec();
    let size = [4.38, 4.6];
    let base = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let block = height_field_block(&base, size, [&knots_u, &knots_v], &heights, &T).unwrap();
    let mut cache = ocad_topoalgo::ClassifyCache::new();
    let mut seed = 1_u64;
    let mut draw = || {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        (seed >> 11) as f64 / (1_u64 << 53) as f64
    };
    let mut wrong = Vec::new();
    // A ray that skims the waves by the first point crosses them twice.
    let skimmed = (
        2.0040229042025914 / size[0],
        1.633778314488959 / size[1],
        3.022347716815404,
    );
    let drawn = (0..400).map(|_| (draw(), draw(), 5.5 * draw()));
    for (u, v, z) in std::iter::once(skimmed).chain(drawn) {
        let ((i, a), (j, b)) = (basis(&knots_u, u), basis(&knots_v, v));
        let field: f64 = (0..16)
            .map(|k| a[k / 4] * b[k % 4] * heights[i + k / 4][j + k % 4])
            .sum();
        let p = Point3::new(size[0] * u, size[1] * v, z);
        let side = ocad_topoalgo::classify_point_cached(&block, SolidId(0), p, &T, &mut cache);
        if (side.unwrap() == ocad_topoalgo::PointClass::Inside) != (z < field) {
            wrong.push((p, z - field));
        }
    }
    assert!(wrong.is_empty(), "{} wrong, {:?}", wrong.len(), wrong[0]);
}

fn smooth(sections: &[Profile]) -> Body {
    loft(sections, &LoftOptions { ruled: false }, &T).unwrap()
}

/// Circles of radius 1, 2, 1 at even heights blend to the radius
/// `1 + 4 t (1 - t)`, wherever their centres are.
#[test]
fn a_smooth_loft_through_circles_weighs_their_blended_radius() {
    let disc = |x: f64, r: f64, start: f64| vec![arc([x, 0.0], r, start, 2.0 * PI)];
    let hole = |x: f64| vec![arc([x, 0.0], 0.2, 1.0, -2.0 * PI)];
    let at = |x, r, start, z, holes: [f64; 2]| {
        drawn(vec![disc(x, r, start), hole(holes[0]), hole(holes[1])], z)
    };
    let body = smooth(&[
        at(0.0, 1.0, 0.0, 0.0, [-0.5, 0.5]),
        at(0.3, 2.0, 2.0, 3.0, [0.5, -0.5]),
        at(0.0, 1.0, 5.0, 6.0, [-0.5, 0.5]),
    ]);
    near(volume(&body), PI * (17.2 - 2.0 * 0.04 * 6.0));
}

#[test]
fn equal_sections_loft_to_their_prism_wherever_their_loops_start() {
    let whole = stadium(2.0, 1.5, 1.0);
    let mut turned = whole.clone();
    turned.rotate_left(3);
    let mut cut = whole.clone();
    cut.splice(
        1..2,
        [
            arc([2.0, 0.0], 1.5, -FRAC_PI_2, 1.0),
            arc([2.0, 0.0], 1.5, 1.0 - FRAC_PI_2, PI - 1.0),
        ],
    );
    cut.splice(
        0..1,
        [
            line([-2.0, -1.5], [0.5, -1.5]),
            line([0.5, -1.5], [2.0, -1.5]),
        ],
    );
    cut.rotate_left(1);
    let sections = [(whole, 0.0), (turned, 2.0), (cut, 5.0)];
    let body = smooth(&sections.map(|(outline, z)| drawn(vec![outline], z)));
    assert_eq!(body.topo().len_faces(), 6);
    near(volume(&body), (12.0 + PI * 2.25) * 5.0);
}

/// Radii that fall fast from off-centre circles lean the wall far inward.
#[test]
fn a_smooth_loft_that_draws_in_fast_faces_outward() {
    let sections = [
        ([0.48, 0.36], 3.65, 0.0),
        ([-0.08, -0.28], 1.67, 2.19),
        ([-0.13, -0.37], 3.09, 4.85),
        ([-0.25, -0.04], 3.53, 9.66),
        ([0.1, 0.2], 2.45, 11.87),
    ];
    let body = smooth(&sections.map(|(c, r, z)| drawn(vec![vec![arc(c, r, 0.0, 2.0 * PI)]], z)));
    let slab = |k: usize| {
        let ((_, r, z), (_, s, y)) = (sections[k], sections[k + 1]);
        PI * (y - z) * (r * r + r * s + s * s) / 3.0
    };
    let frusta: f64 = (0..4).map(slab).sum();
    let got = volume(&body);
    assert!((got / frusta - 1.0).abs() < 0.2, "{got} against {frusta}");
}

/// A turn and a half of a square thread: the volume is the profile's moment
/// about the axis by the angle, the rise moving each section in its plane.
#[test]
fn a_screwed_profile_weighs_its_moment_by_the_angle() {
    let square = [[5.0, 0.0], [6.0, 0.0], [6.0, 1.0], [5.0, 1.0]];
    let outline = (0..4)
        .map(|k| line(square[k], square[(k + 1) % 4]))
        .collect();
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
    let profile = Profile::new(plane, vec![outline]);
    let cut = |rise| screw(&profile, Point3::origin(), Vector3::z(), rise, 3.0 * PI, &T);
    for rise in [0.5, -0.5] {
        near(volume(&cut(rise).unwrap()), 5.5 * 3.0 * PI);
    }
    // The turns would overlap.
    assert!(cut(0.1).is_err());
}

/// Four quarters of an ellipse run on into one closed spline, wherever each
/// section starts on it.
#[test]
fn equal_ellipses_loft_to_their_prism() {
    let (a, b) = (6.0, 3.0);
    let at = |k: usize| [[a, 0.0], [0.0, b], [-a, 0.0], [0.0, -b]][k % 4];
    let quarter = |k: usize| {
        let ([p, q], [r, s]) = (at(k), at(k + 1));
        let w = 0.5_f64.sqrt();
        let poles = [[p, q, 1.0], [p + r, q + s, w], [r, s, 1.0]];
        let poles = poles.map(|[x, y, w]| Vector4::new(x, y, 0.0, w)).to_vec();
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        Curve2::Spline(BSplineCurve::try_new(2, knots, poles).unwrap())
    };
    let section = |first: usize| (first..first + 4).map(quarter).collect();
    let body = smooth(&[
        drawn(vec![section(0)], 0.0),
        drawn(vec![section(1)], 4.76),
        drawn(vec![section(2)], 9.0),
    ]);
    near(volume(&body), PI * a * b * 9.0);
}

/// A profile centred on its path weighs its area by the path's length
/// (Pappus), however the path bends and the profile twists.
#[test]
fn a_profile_along_a_spline_weighs_its_area_by_the_length() {
    let poles = [
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 5.0],
        [3.0, 0.0, 10.0],
        [8.0, 4.0, 12.0],
        [12.0, 6.0, 18.0],
    ];
    let poles: Vec<_> = poles.map(|[x, y, z]| Vector4::new(x, y, z, 1.0)).to_vec();
    let knots = vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0];
    let path = BSplineCurve::try_new(3, knots, poles).unwrap();
    let steps = 20_000;
    let length: f64 = (0..steps)
        .map(|k| {
            path.derivative((f64::from(k) + 0.5) / f64::from(steps))
                .unwrap()
                .norm()
        })
        .sum::<f64>()
        / f64::from(steps);
    let along = [Curve3::Spline(path)];
    let square = drawn(vec![rectangle(1.0, 0.6)], 0.0);
    for twist in [0.0, 2.0] {
        let body = sweep(&square, &along, &SweepOptions { twist }, &T).unwrap();
        near(volume(&body), 2.4 * length);
        if twist == 0.0 {
            near(area(&body), 6.4 * length + 2.0 * 2.4);
        }
    }
    let wide = drawn(vec![rectangle(30.0, 30.0)], 0.0);
    assert!(sweep(&wide, &along, &SweepOptions::default(), &T).is_err());
}

#[test]
fn a_disc_carried_through_many_turns_keeps_its_volume() {
    let disc = drawn(vec![vec![arc([1.5, 0.0], 0.5, 0.0, 2.0 * PI)]], 0.0);
    let up = |z: f64| Vector4::new(0.0, 0.0, z, 1.0);
    let knots = [[0.0; 4], [1.0; 4]].concat();
    let path = BSplineCurve::try_new(3, knots, [0.0, 2.0, 4.0, 6.0].map(up).to_vec()).unwrap();
    let twist = 2.0 * PI * 9.0;
    let made = sweep(&disc, &[Curve3::Spline(path)], &SweepOptions { twist }, &T).unwrap();
    let got = ocad_topoalgo::solid_volume(&made, SolidId(0), &T).unwrap();
    near(got, 1.5 * PI);
}
