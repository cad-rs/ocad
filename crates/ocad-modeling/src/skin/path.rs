//! The motion of a frame along a spline path: it turns only as the path does
//! (the rotation-minimizing frame), and by an even twist on top.
//!
//! The frame is carried by double reflection (Wang, Jüttler, Zheng and Liu,
//! 2008). Its derivatives at a station follow from its own equation
//! `N' = -(T' · N) T` as Taylor series.

use nalgebra::{Point2, Point3, Vector3, Vector4};
use ocad_brep::{Body, Curve3, TrimmedCurve3};
use ocad_geom::{BSplineCurve, Line3};
use ocad_math::Tolerances;
use ocad_math::deterministic::{cos, sin};

use super::track::{STRAY, hermite, swept};
use super::{
    BSplineCurve2, Frame, OperationError, Profile, Rail, frame_along, invalid, region, unsupported,
};

/// Steps the frame is carried by over each span of the path.
const STEPS: usize = 1024;

/// The twist one span takes with the stations it may have.
const TURN: f64 = 4.0 * std::f64::consts::TAU;

const MOST_PARTS: f64 = 1024.0;

/// Taylor coefficients about a station.
type Series = [f64; 4];
type Vectors = [Vector3<f64>; 4];

fn product<T, U, V: std::iter::Sum>(a: &[T; 4], b: &[U; 4], of: impl Fn(&T, &U) -> V) -> [V; 4] {
    std::array::from_fn(|k| (0..=k).map(|i| of(&a[i], &b[k - i])).sum())
}

/// One polynomial span of the path over `[from, from + length]`.
struct Span {
    from: f64,
    length: f64,
    poles: Vec<Vector3<f64>>,
}

impl Span {
    /// The coefficients of the path up to the fourth order at a share of the
    /// span.
    fn series(&self, share: f64) -> [Vector3<f64>; 5] {
        let mut row = self.poles.clone();
        let mut out = [Vector3::zeros(); 5];
        let degree = row.len() - 1;
        // The last rows of de Casteljau's triangle hold the derivatives'
        // differences.
        for level in (0..=degree).rev() {
            if level < out.len() {
                let mut difference = row.clone();
                for _ in 0..level {
                    for i in 1..difference.len() {
                        difference[i - 1] = difference[i] - difference[i - 1];
                    }
                    difference.pop();
                }
                let choose = (0..level).fold(1.0, |c, i| c * (degree - i) as f64 / (i + 1) as f64);
                out[level] = difference[0] * (choose / self.length.powi(level as i32));
            }
            for i in 1..row.len() {
                row[i - 1] = row[i - 1].lerp(&row[i], share);
            }
            row.pop();
        }
        out
    }
}

/// The path, its speed and its direction about a station.
struct Course {
    at: Vectors,
    speed: Series,
    way: Vectors,
}

impl Course {
    fn new(span: &Span, share: f64) -> Result<Course, OperationError> {
        let c = span.series(share);
        let rate: Vectors = std::array::from_fn(|k| c[k + 1] * (k + 1) as f64);
        let square = product(&rate, &rate, |a, b| a.dot(b));
        let first = square[0].sqrt();
        if first.is_nan() || first <= 0.0 {
            return Err(invalid("the path stops along its way"));
        }
        let mut speed = [first; 4];
        for k in 1..4 {
            let cross: f64 = (1..k).map(|i| speed[i] * speed[k - i]).sum();
            speed[k] = (square[k] - cross) / (2.0 * first);
        }
        let mut way = [rate[0] / first; 4];
        for k in 1..4 {
            let cross: Vector3<f64> = (1..=k).map(|i| way[k - i] * speed[i]).sum();
            way[k] = (rate[k] - cross) / first;
        }
        Ok(Course {
            at: [c[0], c[1], c[2], c[3]],
            speed,
            way,
        })
    }

    /// The path's curvature, toward its centre.
    fn bend(&self) -> Vector3<f64> {
        self.way[1] / self.speed[0]
    }
}

/// Where the frame is at one station: its axes' coefficients.
struct Station {
    at: Vectors,
    x: Vectors,
    y: Vectors,
}

impl Station {
    /// `still` is the untwisted first axis there, `turned` the twist so far
    /// and `twist` its rate by length.
    fn new(course: &Course, still: Vector3<f64>, turned: f64, twist: f64) -> Station {
        let way = &course.way;
        let turning: Vectors = std::array::from_fn(|k| match k {
            3 => Vector3::zeros(),
            _ => way[k + 1] * (k + 1) as f64,
        });
        let mut n = [still; 4];
        for k in 0..3 {
            let lean: Series =
                std::array::from_fn(|j| (0..=j.min(k)).map(|i| turning[i].dot(&n[j - i])).sum());
            let rate: Vector3<f64> = (0..=k).map(|i| way[k - i] * lean[i]).sum();
            n[k + 1] = -rate / (k + 1) as f64;
        }
        let b = product(way, &n, |t, n| t.cross(n));
        let (mut c, mut s) = ([cos(turned); 4], [sin(turned); 4]);
        for k in 0..3 {
            let rate = |of: &Series| -> f64 {
                (0..=k).map(|i| course.speed[i] * of[k - i]).sum::<f64>() * twist / (k + 1) as f64
            };
            (c[k + 1], s[k + 1]) = (-rate(&s), rate(&c));
        }
        let mix = |a: &Series, b_: &Series| -> Vectors {
            let (p, q) = (
                product(&n, a, |v, k| v * *k),
                product(&b, b_, |v, k| v * *k),
            );
            std::array::from_fn(|k| p[k] + q[k])
        };
        Station {
            at: course.at,
            x: mix(&c, &s),
            y: mix(&s.map(|s| -s), &c),
        }
    }

    /// A profile point's place and first three derivatives.
    fn carries(&self, p: Point2<f64>) -> Vectors {
        let factorial = [1.0, 1.0, 2.0, 6.0];
        std::array::from_fn(|k| (self.at[k] + self.x[k] * p.x + self.y[k] * p.y) * factorial[k])
    }
}

fn mirrored(v: Vector3<f64>, n: Vector3<f64>) -> Vector3<f64> {
    match n.norm_squared() {
        0.0 => v,
        square => v - n * (2.0 * n.dot(&v) / square),
    }
}

/// The path's spans between its distinct knots, each cut so that none turns
/// more than about `TURN` of `twist`.
fn spans(path: &BSplineCurve, twist: f64) -> Result<Vec<Span>, OperationError> {
    let weight = path.controls()[0].w;
    if path
        .controls()
        .iter()
        .any(|c| (c.w - weight).abs() > 1.0e-15 * weight)
    {
        return Err(unsupported(
            "a sweep along a rational spline is not built yet",
        ));
    }
    let (lo, hi) = path.domain();
    let mut stops: Vec<f64> = path
        .knots()
        .iter()
        .copied()
        .filter(|k| (lo..=hi).contains(k))
        .collect();
    stops.dedup();
    let parts = (twist.abs() / (TURN * (stops.len() - 1) as f64))
        .ceil()
        .max(1.0);
    if parts > MOST_PARTS {
        return Err(unsupported("a sweep with this many turns"));
    }
    let mut cuts = Vec::new();
    for pair in stops.windows(2) {
        let part = |k: usize| pair[0] + (pair[1] - pair[0]) * k as f64 / parts;
        cuts.extend((0..parts as usize).map(part));
    }
    cuts.extend(stops.last());
    cuts.windows(2)
        .map(|w| {
            let piece = path
                .segment(w[0], w[1])
                .map_err(|_| invalid("the path cannot be cut at its knots"))?;
            Ok(Span {
                from: w[0],
                length: w[1] - w[0],
                poles: piece.controls().iter().map(|c| c.xyz()).collect(),
            })
        })
        .collect()
}

/// The profile carried square to a spline path, turning `twist` in all.
pub(crate) fn sweep_along(
    profile: &Profile,
    path: &BSplineCurve,
    twist: f64,
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    if !twist.is_finite() {
        return Err(invalid("a sweep's twist must be finite"));
    }
    let controls = path.controls();
    let ends = [controls[0], controls[controls.len() - 1]].map(|c| Point3::from(c.xyz()));
    let chord = ends[1] - ends[0];
    let straight = controls
        .iter()
        .all(|c| (c.xyz() - ends[0].coords).cross(&chord).norm() <= 1.0e-12 * chord.norm_squared());
    if straight && twist == 0.0 && chord.norm() > 0.0 {
        let line = Line3::try_new(ends[0], chord.normalize())
            .map_err(|_| invalid("the path has no length"))?;
        let line = Curve3::Trimmed(Box::new(TrimmedCurve3 {
            basis: Curve3::Line(line),
            u1: 0.0,
            u2: chord.norm(),
            sense: true,
        }));
        return super::sweep_profile(profile, &[line], tolerances);
    }
    let spans = spans(path, twist)?;
    let start = Course::new(&spans[0], 0.0)?;
    let (frame, flip) = frame_along(profile, &start.way[0])?;
    let size = 1.0 + ends[0].coords.norm();
    if (ends[0] - frame.origin).norm() > 1.0e-9 * size || (start.way[0] - frame.z).norm() > 1.0e-9 {
        return Err(invalid(
            "the path does not run on from the profile along its normal",
        ));
    }
    let loops = region(profile, flip, tolerances)?;

    // The untwisted axis and the length so far at every step of every span.
    let mut carried: Vec<Vec<(Vector3<f64>, f64)>> = Vec::with_capacity(spans.len());
    let (mut axis, mut length) = (frame.x, 0.0);
    let (mut at, mut way) = (start.at[0], start.way[0]);
    for span in &spans {
        let mut row = vec![(axis, length)];
        for k in 1..=STEPS {
            // Four-point Gauss–Legendre on the speed.
            const GAUSS: [(f64, f64); 4] = [
                (0.069_431_844_202_973_71, 0.173_927_422_568_726_9),
                (0.330_009_478_207_571_9, 0.326_072_577_431_273_1),
                (0.669_990_521_792_428_1, 0.326_072_577_431_273_1),
                (0.930_568_155_797_026_3, 0.173_927_422_568_726_9),
            ];
            for (x, w) in GAUSS {
                let rate = span.series(((k - 1) as f64 + x) / STEPS as f64)[1].norm();
                length += w * rate * span.length / STEPS as f64;
            }
            let next = Course::new(span, k as f64 / STEPS as f64)?;
            let step = next.at[0] - at;
            let turned = mirrored(axis, step);
            axis = mirrored(turned, next.way[0] - mirrored(way, step));
            axis = (axis - next.way[0] * axis.dot(&next.way[0])).normalize();
            (at, way) = (next.at[0], next.way[0]);
            row.push((axis, length));
        }
        carried.push(row);
    }
    let rate = twist / length;
    let station = |s: usize, step: usize| -> Result<Station, OperationError> {
        let (axis, along) = carried[s][step];
        let course = Course::new(&spans[s], step as f64 / STEPS as f64)?;
        Ok(Station::new(&course, axis, rate * along, rate))
    };

    let local = |p: Point3<f64>| {
        let d = p - frame.origin;
        Point2::new(d.dot(&frame.x), d.dot(&frame.y))
    };
    let mut outline = Vec::new();
    for piece in loops.iter().flatten() {
        let rail = Rail::drawn(&frame, piece)?;
        for k in 0..32 {
            let t = rail.range.0 + (rail.range.1 - rail.range.0) * f64::from(k) / 32.0;
            let p = rail.curve.point(t);
            outline.push(local(
                p.map_err(|_| invalid("a profile segment cannot be evaluated"))?,
            ));
        }
    }
    let reach = outline.iter().map(|p| p.coords.norm()).fold(0.0, f64::max);
    for (s, span) in spans.iter().enumerate() {
        for step in (0..=STEPS).step_by(4) {
            let bend = Course::new(span, step as f64 / STEPS as f64)?.bend();
            if bend.norm() * reach < 1.0 - 1.0e-9 {
                continue;
            }
            let here = station(s, step)?;
            let (x, y) = (here.x[0].dot(&bend), here.y[0].dot(&bend));
            if outline.iter().any(|p| x * p.x + y * p.y >= 1.0 - 1.0e-9) {
                return Err(invalid(
                    "the profile reaches the path's centre of curvature",
                ));
            }
        }
    }

    // Stations double until every pole follows its track halfway between them.
    let poles: Vec<Point2<f64>> = (loops.iter().flatten())
        .flat_map(|piece| BSplineCurve2::of(piece).lifted(&frame))
        .map(|pole: Vector4<f64>| local(Point3::from(pole.xyz())))
        .collect();
    let mut runs: Vec<[Station; 2]> = Vec::new();
    let mut nodes = vec![spans[0].from];
    for (s, span) in spans.iter().enumerate() {
        let mut count = 1;
        let found = loop {
            let wide = STEPS / count;
            let h = span.length / count as f64;
            let mut worst: f64 = 0.0;
            let mut row = Vec::with_capacity(count);
            for k in 0..count {
                let pair = [station(s, k * wide)?, station(s, (k + 1) * wide)?];
                let middle = station(s, k * wide + wide / 2)?;
                for &p in &poles {
                    let (a, b) = (pair[0].carries(p), pair[1].carries(p));
                    let c = hermite(&a, &b, h);
                    let half = a[0]
                        + c[6]
                        + (c[0] + c[5]) * 7.0
                        + (c[1] + c[4]) * 21.0
                        + (c[2] + c[3]) * 35.0;
                    worst = worst.max((half / 128.0 - middle.carries(p)[0]).norm());
                }
                row.push(pair);
            }
            if worst <= STRAY * tolerances.linear {
                break row;
            }
            if count == STEPS / 8 {
                if worst <= tolerances.linear {
                    break row;
                }
                return Err(unsupported("the path bends too sharply to follow"));
            }
            count *= 2;
        };
        let count = found.len();
        nodes.extend((1..=count).map(|k| span.from + span.length * k as f64 / count as f64));
        runs.extend(found);
    }
    let last = &runs[runs.len() - 1][1];
    let end = Frame {
        origin: Point3::from(last.at[0]),
        x: last.x[0],
        y: last.y[0],
        z: last.x[0].cross(&last.y[0]),
    };
    let track = |p: Point3<f64>, piece: usize, end: usize| runs[piece][end].carries(local(p));
    swept([frame, end], &loops, &nodes, track, tolerances)
}
