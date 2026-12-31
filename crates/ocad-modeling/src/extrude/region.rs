//! The profile rules of the brep-conformance protocol (`doc/api.md`,
//! Types and the table of inputs every kernel must refuse): no loop may
//! cross or run along another loop or itself, and every hole lies inside
//! the outline. Loops may touch at isolated points without crossing, as a
//! hole that touches the outline does; such a profile is built.
//!
//! Every meeting of two pieces is judged where it happens. Each loop that
//! passes through the meeting point leaves it along two directions, the
//! way it came and the way it goes on (a piece's interior point gives its
//! tangent both ways; a vertex gives its two pieces). Two passes cross
//! when their direction pairs interleave round the point; otherwise they
//! touch. Pieces that run along each other (overlapping collinear lines,
//! overlapping arcs of one circle) are refused outright. With no crossing,
//! a hole is inside the outline or outside it as a whole, so one point of
//! it decides, by the outline's winding number about that point; an arc's
//! share of the winding is its chord's plus a whole turn where the point
//! lies in the segment between them.

use nalgebra::{Point2, Vector2};
use ocad_math::deterministic::{atan2, cos, sin};

use super::{Piece, TAU, invalid, spline};
use crate::operations::OperationError;

const CROSSED: &str = "a profile's loops cross each other or themselves";

/// A loop's way through a point: the loop and the vertex it passes at, or
/// the piece and the fraction along it where it passes in between.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Pass {
    Vertex { lp: usize, vertex: usize },
    Inside { lp: usize, piece: usize, at: f64 },
}

impl Piece {
    /// The point `s` of the way along, `s` in `[0, 1]`.
    fn point_at(&self, s: f64) -> Point2<f64> {
        match *self {
            Piece::Line { a, b } => a + (b - a) * s,
            Piece::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                let angle = start + sweep * s;
                center + radius * Vector2::new(cos(angle), sin(angle))
            }
            Piece::Spline(ref curve) => spline::at(curve, s).0,
        }
    }

    /// The derivative by `s`.
    fn velocity(&self, s: f64) -> Vector2<f64> {
        match *self {
            Piece::Line { .. } => self.tangent_at(s),
            Piece::Arc { radius, sweep, .. } => self.tangent_at(s) * (radius * sweep.abs()),
            Piece::Spline(ref curve) => spline::at(curve, s).1,
        }
    }

    /// The direction of travel at `s`.
    pub(crate) fn tangent_at(&self, s: f64) -> Vector2<f64> {
        match *self {
            Piece::Line { a, b } => b - a,
            Piece::Arc { start, sweep, .. } => {
                let angle = start + sweep * s;
                Vector2::new(-sin(angle), cos(angle)) * sweep.signum()
            }
            Piece::Spline(ref curve) => spline::at(curve, s).1,
        }
    }

    /// The fraction along the piece of a point on its carrier, or `None`
    /// when the point lies off the piece by more than `tol`.
    fn fraction(&self, p: Point2<f64>, tol: f64) -> Option<f64> {
        match *self {
            Piece::Line { a, b } => {
                let d = b - a;
                let s = (p - a).dot(&d) / d.norm_squared();
                let slack = tol / d.norm();
                (s >= -slack && s <= 1.0 + slack).then(|| s.clamp(0.0, 1.0))
            }
            Piece::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                let at = p - center;
                let angle = atan2(at.y, at.x);
                // The turn from the start to the point, taken the arc's way.
                let mut turn = (angle - start) * sweep.signum();
                turn = turn.rem_euclid(TAU);
                let span = sweep.abs();
                let slack = tol / radius;
                if turn <= span + slack {
                    Some((turn / span).min(1.0))
                } else if turn >= TAU - slack {
                    Some(0.0)
                } else {
                    None
                }
            }
            Piece::Spline(ref curve) => Some(spline::nearest(curve, p)),
        }
    }
}

/// A stretch of a piece, in the box of its chord grown by its bow.
struct Cell {
    from: f64,
    to: f64,
    low: Point2<f64>,
    high: Point2<f64>,
}

fn cells(piece: &Piece, tol: f64) -> Vec<Cell> {
    let stops = spline::stops(piece);
    let cell = |pair: &[f64]| {
        let (from, to) = (pair[0], pair[1]);
        let (a, b) = (piece.point_at(from), piece.point_at(to));
        let bow = [0.25, 0.5, 0.75].map(|f| {
            let chord = a + (b - a) * f;
            (piece.point_at(from + (to - from) * f) - chord).norm()
        });
        let grow = tol + 2.0 * bow.into_iter().fold(0.0, f64::max);
        let by = Vector2::repeat(grow);
        Cell {
            from,
            to,
            low: a.inf(&b) - by,
            high: a.sup(&b) + by,
        }
    };
    stops.windows(2).map(cell).collect()
}

/// Where two pieces come nearest each other near the middles of two cells.
fn closest(p: &Piece, q: &Piece, a: &Cell, b: &Cell) -> (f64, f64) {
    let (mut s, mut u) = (0.5 * (a.from + a.to), 0.5 * (b.from + b.to));
    let limits = (a.to - a.from, b.to - b.from);
    let gap = |s: f64, u: f64| p.point_at(s) - q.point_at(u);
    for _ in 0..60 {
        let d = gap(s, u);
        let (v, w) = (p.velocity(s), q.velocity(u));
        // Least squares, held back a little where the pieces run parallel.
        let (vv, ww, vw) = (v.norm_squared(), w.norm_squared(), v.dot(&w));
        let (vv, ww) = (vv * (1.0 + 1.0e-9), ww * (1.0 + 1.0e-9));
        let det = vv * ww - vw * vw;
        if det <= 0.0 {
            break;
        }
        let (dv, dw) = (d.dot(&v), d.dot(&w));
        let ds = ((vw * dw - ww * dv) / det).clamp(-limits.0, limits.0);
        let du = ((vv * dw - vw * dv) / det).clamp(-limits.1, limits.1);
        let next = ((s + ds).clamp(0.0, 1.0), (u + du).clamp(0.0, 1.0));
        if next == (s, u) {
            break;
        }
        (s, u) = next;
    }
    (s, u)
}

/// [`meetings`] where a spline is one of the pieces: every two stretches
/// whose boxes overlap are led to where they come nearest.
fn spline_meetings(p: &Piece, q: &Piece, tol: f64) -> Result<Vec<(f64, f64)>, OperationError> {
    let (left, right) = (cells(p, tol), cells(q, tol));
    let mut met: Vec<(Point2<f64>, f64, f64)> = Vec::new();
    let mut parallel = 0;
    for a in &left {
        for b in &right {
            let apart = (0..2).any(|k| a.low[k] > b.high[k] || b.low[k] > a.high[k]);
            if apart {
                continue;
            }
            let (s, u) = closest(p, q, a, b);
            let x = p.point_at(s);
            if (x - q.point_at(u)).norm() > tol {
                continue;
            }
            let (v, w) = (p.velocity(s), q.velocity(u));
            let touching = v.perp(&w).abs() <= 1.0e-3 * v.norm() * w.norm();
            // Pieces that touch lie within the tolerance for some way.
            let same = if touching {
                1.0e-3 * v.norm()
            } else {
                10.0 * tol
            };
            if met.iter().any(|(y, ..)| (x - y).norm() <= same) {
                continue;
            }
            if touching {
                parallel += 1;
                // Where they touch is known less well than how far apart they
                // are, so their directions there tell nothing: the sides do.
                let (back, on) = (u - 0.1 * (b.to - b.from), u + 0.1 * (b.to - b.from));
                let inner = back > 0.0 && on < 1.0 && s > 1.0e-3 && s < 1.0 - 1.0e-3;
                if inner {
                    if p.side(q.point_at(back)) * p.side(q.point_at(on)) < 0.0 {
                        return Err(invalid(CROSSED));
                    }
                    met.push((x, f64::NAN, f64::NAN));
                    continue;
                }
            }
            met.push((x, s, u));
        }
    }
    // Two smooth pieces touch at a point or two; more is one line drawn twice.
    if parallel > 8 {
        return Err(invalid(
            "a profile's loops run along each other or themselves",
        ));
    }
    let judged = met.into_iter().filter(|(_, s, _)| !s.is_nan());
    Ok(judged.map(|(_, s, u)| (s, u)).collect())
}

/// Whether a spline runs through one of its own points twice, crossing.
fn crosses_itself(piece: &Piece, tol: f64) -> bool {
    let cells = cells(piece, tol);
    let n = cells.len();
    let closed = (piece.point_at(0.0) - piece.point_at(1.0)).norm() <= tol;
    (0..n).any(|i| {
        (i + 2..n).any(|j| {
            if closed && i == 0 && j == n - 1 {
                return false;
            }
            let (a, b) = (&cells[i], &cells[j]);
            if (0..2).any(|k| a.low[k] > b.high[k] || b.low[k] > a.high[k]) {
                return false;
            }
            let (s, u) = closest(piece, piece, a, b);
            let step = (a.to - a.from).min(b.to - b.from);
            let between = (u - s).abs();
            if between < step || (closed && 1.0 - between < step) {
                return false;
            }
            let (v, w) = (piece.velocity(s), piece.velocity(u));
            (piece.point_at(s) - piece.point_at(u)).norm() <= tol
                && v.perp(&w).abs() > 1.0e-6 * v.norm() * w.norm()
        })
    })
}

/// The points where two pieces meet, as fractions along each; an error
/// where they run along each other.
fn meetings(p: &Piece, q: &Piece, tol: f64) -> Result<Vec<(f64, f64)>, OperationError> {
    let along = || invalid("a profile's loops run along each other or themselves");
    let mut points: Vec<Point2<f64>> = Vec::new();
    match (p, q) {
        (Piece::Spline(_), _) | (_, Piece::Spline(_)) => return spline_meetings(p, q, tol),
        (&Piece::Line { a, b }, &Piece::Line { a: c, b: d }) => {
            let (u, v) = (b - a, d - c);
            let denom = u.perp(&v);
            if denom.abs() <= 1.0e-12 * u.norm() * v.norm() {
                // Parallel: collinear lines overlapping by more than a point
                // run along each other.
                if (c - a).perp(&u).abs() / u.norm() <= tol {
                    let unit = u / u.norm();
                    let (s0, s1) = ((c - a).dot(&unit), (d - a).dot(&unit));
                    let low = s0.min(s1).max(0.0);
                    let high = s0.max(s1).min(u.norm());
                    if high - low > tol {
                        return Err(along());
                    }
                    if high - low >= -tol {
                        points.push(a + unit * (0.5 * (low + high)));
                    }
                }
            } else {
                let s = (c - a).perp(&v) / denom;
                points.push(a + u * s);
            }
        }
        (&Piece::Line { a, b }, &Piece::Arc { center, radius, .. })
        | (&Piece::Arc { center, radius, .. }, &Piece::Line { a, b }) => {
            let d = b - a;
            let w = a - center;
            let (qa, qb, qc) = (
                d.norm_squared(),
                2.0 * d.dot(&w),
                w.norm_squared() - radius * radius,
            );
            let disc = qb * qb - 4.0 * qa * qc;
            // The line's distance from the centre, against the radius.
            let gap = (w.perp(&d) / d.norm()).abs() - radius;
            if gap.abs() <= tol {
                points.push(a + d * (-qb / (2.0 * qa)));
            } else if disc > 0.0 {
                let root = disc.sqrt();
                for s in [(-qb - root) / (2.0 * qa), (-qb + root) / (2.0 * qa)] {
                    points.push(a + d * s);
                }
            }
        }
        (
            &Piece::Arc {
                center: c1,
                radius: r1,
                ..
            },
            &Piece::Arc {
                center: c2,
                radius: r2,
                ..
            },
        ) => {
            let between = c2 - c1;
            let d = between.norm();
            if d <= tol && (r1 - r2).abs() <= tol {
                // One circle: arcs sharing more than a point run along
                // each other. Sample the shorter arc against the longer.
                let (short, long) = if p.arc_length() <= q.arc_length() {
                    (p, q)
                } else {
                    (q, p)
                };
                let inside = (1..8)
                    .filter(|k| {
                        long.fraction(short.point_at(*k as f64 / 8.0), tol)
                            .is_some()
                    })
                    .count();
                if inside > 0 {
                    return Err(along());
                }
                for end in [short.point_at(0.0), short.point_at(1.0)] {
                    points.push(end);
                }
            } else if d > tol {
                let unit = between / d;
                let x = (d * d + r1 * r1 - r2 * r2) / (2.0 * d);
                let h2 = r1 * r1 - x * x;
                let tangent = (d - (r1 + r2)).abs() <= tol || (d - (r1 - r2).abs()).abs() <= tol;
                if tangent {
                    points.push(c1 + unit * x.clamp(-r1, r1));
                } else if h2 > 0.0 {
                    let h = h2.sqrt();
                    let side = Vector2::new(-unit.y, unit.x);
                    points.push(c1 + unit * x + side * h);
                    points.push(c1 + unit * x - side * h);
                }
            }
        }
    }
    Ok(points
        .into_iter()
        .filter_map(|x| Some((p.fraction(x, tol)?, q.fraction(x, tol)?)))
        .collect())
}

impl Piece {
    /// Which side of the piece `x` lies on, near it.
    fn side(&self, x: Point2<f64>) -> f64 {
        let s = self.fraction(x, f64::INFINITY).unwrap_or(0.0);
        self.tangent_at(s).perp(&(x - self.point_at(s)))
    }

    /// The least first coordinate of its points.
    pub(crate) fn least_x(&self) -> f64 {
        self.leftmost().1
    }

    /// How far along the piece its first coordinate is least, and that
    /// coordinate.
    pub(crate) fn leftmost(&self) -> (f64, f64) {
        let x = |s: f64| self.point_at(s).x;
        let stops = spline::stops(self);
        let mut least = (0.0, f64::INFINITY);
        let mut keep = |s: f64| {
            if x(s) < least.1 {
                least = (s, x(s));
            }
        };
        for k in 0..stops.len() {
            keep(stops[k]);
            let (mut a, mut b) = (
                stops[k.saturating_sub(1)],
                stops[(k + 1).min(stops.len() - 1)],
            );
            if x(stops[k]) > x(a) || x(stops[k]) > x(b) {
                continue;
            }
            for _ in 0..60 {
                let third = (b - a) / 3.0;
                if x(a + third) <= x(b - third) {
                    b -= third;
                } else {
                    a += third;
                }
            }
            keep(0.5 * (a + b));
        }
        least
    }

    fn arc_length(&self) -> f64 {
        match *self {
            Piece::Line { a, b } => (b - a).norm(),
            Piece::Arc { radius, sweep, .. } => radius * sweep.abs(),
            Piece::Spline(_) => spline::stops(self)
                .windows(2)
                .map(|s| (self.point_at(s[1]) - self.point_at(s[0])).norm())
                .sum(),
        }
    }
}

/// How a loop passes the point `s` of the way along its piece `index`, and
/// the two directions it leaves that point along.
fn pass(
    loops: &[Vec<Piece>],
    lp: usize,
    index: usize,
    s: f64,
    tol: f64,
) -> (Pass, [Vector2<f64>; 2]) {
    let pieces = &loops[lp];
    let n = pieces.len();
    let piece = &pieces[index];
    let near = |a: Point2<f64>, b: Point2<f64>| (a - b).norm() <= tol;
    let x = piece.point_at(s);
    if near(x, piece.point_at(1.0)) {
        let next = (index + 1) % n;
        let pass = Pass::Vertex { lp, vertex: next };
        (pass, [-piece.tangent_at(1.0), pieces[next].tangent_at(0.0)])
    } else if near(x, piece.point_at(0.0)) {
        let prev = (index + n - 1) % n;
        let pass = Pass::Vertex { lp, vertex: index };
        (pass, [-pieces[prev].tangent_at(1.0), piece.tangent_at(0.0)])
    } else {
        let t = piece.tangent_at(s);
        (
            Pass::Inside {
                lp,
                piece: index,
                at: s,
            },
            [-t, t],
        )
    }
}

/// Whether two passes through one point cross: their direction pairs
/// interleave round it. Directions within rounding of each other, as at a
/// tangency, touch.
fn interleave(a: [Vector2<f64>; 2], b: [Vector2<f64>; 2]) -> bool {
    let angle = |v: Vector2<f64>| atan2(v.y, v.x);
    let (a0, a1) = (angle(a[0]), angle(a[1]));
    let within = |x: f64| {
        let span = (a1 - a0).rem_euclid(TAU);
        let to = (x - a0).rem_euclid(TAU);
        let eps = 1.0e-9;
        if to <= eps || to >= TAU - eps || (to - span).abs() <= eps {
            None
        } else {
            Some(to < span)
        }
    };
    match (within(angle(b[0])), within(angle(b[1]))) {
        (Some(x), Some(y)) => x != y,
        _ => false,
    }
}

/// Refuses a profile whose loops cross or run along each other or
/// themselves, or whose hole lies outside its outline.
pub(crate) fn check_region(loops: &[Vec<Piece>], tol: f64) -> Result<(), OperationError> {
    let pieces: Vec<(usize, usize)> = loops
        .iter()
        .enumerate()
        .flat_map(|(lp, ps)| (0..ps.len()).map(move |i| (lp, i)))
        .collect();
    for (k, &(lp, i)) in pieces.iter().enumerate() {
        let piece = &loops[lp][i];
        if matches!(piece, Piece::Spline(_)) && crosses_itself(piece, tol) {
            return Err(invalid(CROSSED));
        }
        for &(lq, j) in &pieces[k + 1..] {
            for (s, u) in meetings(&loops[lp][i], &loops[lq][j], tol)? {
                let (first, ways_1) = pass(loops, lp, i, s, tol);
                let (second, ways_2) = pass(loops, lq, j, u, tol);
                if first != second && interleave(ways_1, ways_2) {
                    return Err(invalid(CROSSED));
                }
            }
        }
    }
    for hole in &loops[1..] {
        let Some(probe) = hole
            .iter()
            .map(|piece| piece.point_at(0.5))
            .find(|p| !on_loop(&loops[0], *p, tol))
        else {
            continue;
        };
        if winding(&loops[0], probe) == 0 {
            return Err(invalid("a profile's hole lies outside its outline"));
        }
    }
    Ok(())
}

fn on_loop(pieces: &[Piece], p: Point2<f64>, tol: f64) -> bool {
    pieces.iter().any(|piece| {
        piece
            .fraction(p, tol)
            .is_some_and(|s| (piece.point_at(s) - p).norm() <= tol)
    })
}

/// The angle a stretch of a spline turns about `p`, cut finer the nearer it
/// passes.
fn turned(piece: &Piece, p: Point2<f64>, from: f64, to: f64, depth: usize) -> f64 {
    let stops = if (from, to) == (0.0, 1.0) {
        spline::stops(piece)
    } else {
        vec![from, 0.5 * (from + to), to]
    };
    stops
        .windows(2)
        .map(|s| {
            let (a, b) = (piece.point_at(s[0]) - p, piece.point_at(s[1]) - p);
            if depth > 0 && (b - a).norm() > a.norm().min(b.norm()) {
                turned(piece, p, s[0], s[1], depth - 1)
            } else {
                atan2(a.perp(&b), a.dot(&b))
            }
        })
        .sum()
}

/// The loop's winding number about `p`, a point off the loop.
fn winding(pieces: &[Piece], p: Point2<f64>) -> i64 {
    let mut total = 0.0;
    for piece in pieces {
        if let Piece::Spline(_) = piece {
            total += turned(piece, p, 0.0, 1.0, 16);
            continue;
        }
        let (a, b) = (piece.point_at(0.0) - p, piece.point_at(1.0) - p);
        total += atan2(a.perp(&b), a.dot(&b));
        if let Piece::Arc {
            center,
            radius,
            sweep,
            ..
        } = *piece
        {
            // The segment between the arc and its chord: inside the circle
            // and on the arc's side of the chord (all the disc for a whole
            // circle).
            let in_circle = (p - center).norm() < radius;
            let chord = b - a;
            let middle = piece.point_at(0.5) - p;
            let same_side = chord.norm() <= 1.0e-12 * radius
                || chord.perp(&(-a)).signum() == chord.perp(&(middle - a)).signum();
            if in_circle && same_side {
                total += TAU * sweep.signum();
            }
        }
    }
    (total / TAU).round() as i64
}
