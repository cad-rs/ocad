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

use super::{Piece, TAU, invalid};
use crate::operations::OperationError;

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
        }
    }

    /// The direction of travel at `s`.
    fn tangent_at(&self, s: f64) -> Vector2<f64> {
        match *self {
            Piece::Line { a, b } => b - a,
            Piece::Arc { start, sweep, .. } => {
                let angle = start + sweep * s;
                Vector2::new(-sin(angle), cos(angle)) * sweep.signum()
            }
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
        }
    }
}

/// The points where two pieces meet, as fractions along each; an error
/// where they run along each other.
fn meetings(p: &Piece, q: &Piece, tol: f64) -> Result<Vec<(f64, f64)>, OperationError> {
    let along = || invalid("a profile's loops run along each other or themselves");
    let mut points: Vec<Point2<f64>> = Vec::new();
    match (*p, *q) {
        (Piece::Line { a, b }, Piece::Line { a: c, b: d }) => {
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
        (Piece::Line { a, b }, Piece::Arc { center, radius, .. })
        | (Piece::Arc { center, radius, .. }, Piece::Line { a, b }) => {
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
            Piece::Arc {
                center: c1,
                radius: r1,
                ..
            },
            Piece::Arc {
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
    fn arc_length(&self) -> f64 {
        match *self {
            Piece::Line { a, b } => (b - a).norm(),
            Piece::Arc { radius, sweep, .. } => radius * sweep.abs(),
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
pub(super) fn check_region(loops: &[Vec<Piece>], tol: f64) -> Result<(), OperationError> {
    let pieces: Vec<(usize, usize)> = loops
        .iter()
        .enumerate()
        .flat_map(|(lp, ps)| (0..ps.len()).map(move |i| (lp, i)))
        .collect();
    for (k, &(lp, i)) in pieces.iter().enumerate() {
        for &(lq, j) in &pieces[k + 1..] {
            for (s, u) in meetings(&loops[lp][i], &loops[lq][j], tol)? {
                let (first, ways_1) = pass(loops, lp, i, s, tol);
                let (second, ways_2) = pass(loops, lq, j, u, tol);
                if first != second && interleave(ways_1, ways_2) {
                    return Err(invalid("a profile's loops cross each other or themselves"));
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

/// The loop's winding number about `p`, a point off the loop.
fn winding(pieces: &[Piece], p: Point2<f64>) -> i64 {
    let mut total = 0.0;
    for piece in pieces {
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
