//! Lofts whose sides pass smoothly through every section.
//!
//! A section counts as the region it bounds: its loops are first freed of
//! where they start and of cuts that are no corners, and holes are paired by
//! where they lie. Each piece then grows one wall through all the sections,
//! its poles interpolated across them, so no section leaves a crease.

use nalgebra::{DMatrix, Point2, Point3, Vector2, Vector3, Vector4};
use ocad_brep::{Body, Surface};
use ocad_geom::{BSplineCurve, BSplineSurface, Plane};
use ocad_math::Tolerances;
use ocad_math::deterministic::{atan2, cos, sin};
use std::f64::consts::{FRAC_PI_2, TAU};

use crate::extrude::spline::run_on;

use super::{
    BSplineCurve2, Frame, OperationError, Piece, Profile, Rail, Side, Skin, end_caps, invalid,
    rational_arc, ruled, stations, unsupported,
};

/// Directions and shares of a turn closer than this are the same.
const ALIKE: f64 = 1.0e-10;

fn joined(a: &Piece, b: &Piece) -> Option<Piece> {
    match (a, b) {
        (&Piece::Line { a: p, b: q }, &Piece::Line { a: r, b: s }) => {
            let (v, w) = (q - p, s - r);
            let straight = v.perp(&w).abs() <= ALIKE * v.norm() * w.norm() && v.dot(&w) > 0.0;
            straight.then_some(Piece::Line { a: p, b: s })
        }
        (
            &Piece::Arc {
                center,
                radius,
                start,
                sweep,
            },
            &Piece::Arc {
                center: c,
                radius: r,
                sweep: more,
                ..
            },
        ) => {
            let same = (center - c).norm() <= ALIKE * radius
                && (radius - r).abs() <= ALIKE * radius
                && sweep * more > 0.0;
            same.then_some(Piece::Arc {
                center,
                radius,
                start,
                sweep: sweep + more,
            })
        }
        _ => None,
    }
}

/// A closed spline cut where it passes its centre on either side along the
/// direction `x`, wherever its own ends are.
fn halved(curve: &BSplineCurve, x: f64) -> Result<Vec<Piece>, OperationError> {
    const STEPS: usize = 256;
    let lost = || invalid("a profile spline cannot be cut");
    let (lo, hi) = curve.domain();
    let at = |t: f64| {
        curve
            .point(t)
            .map(|p| Point2::new(p.x, p.y))
            .map_err(|_| lost())
    };
    let place = |k: usize| lo + (hi - lo) * k as f64 / STEPS as f64;
    let points = (0..STEPS)
        .map(|k| at(place(k)))
        .collect::<Result<Vec<_>, _>>()?;
    let hub = centroid(&points);
    let way = Vector2::new(cos(x), sin(x));
    let off = |p: Point2<f64>| way.perp(&(p - hub));
    let mut cuts = Vec::new();
    for k in 0..STEPS {
        let (mut a, mut b) = (place(k), place(k + 1));
        // The spline's two ends are one point, and on one side.
        let side = off(points[k]) >= 0.0;
        if side == (off(points[(k + 1) % STEPS]) >= 0.0) {
            continue;
        }
        while a < 0.5 * (a + b) && 0.5 * (a + b) < b {
            let mid = 0.5 * (a + b);
            match (off(at(mid)?) >= 0.0) == side {
                true => a = mid,
                false => b = mid,
            }
        }
        cuts.push((b, way.dot(&(at(b)? - hub)) > 0.0));
    }
    let [(s, first), (t, _)] = cuts[..] else {
        return Err(unsupported(
            "a smooth loft of a closed spline that winds about its centre is not built yet",
        ));
    };
    let stretch = |from, to| {
        curve
            .segment(from, to)
            .map(Piece::Spline)
            .map_err(|_| lost())
    };
    // A cut within rounding of the spline's own ends leaves a sliver there.
    let sliver = 1.0e-9 * (hi - lo);
    let inner = stretch(s.max(lo), t)?;
    let around = match (hi - t > sliver, s - lo > sliver) {
        (true, true) => run_on(&stretch(t, hi)?, &stretch(lo, s)?)
            .map(Piece::Spline)
            .ok_or_else(|| unsupported("a closed spline with a corner at its ends"))?,
        (true, false) => stretch(t, hi)?,
        (false, _) => stretch(lo, s)?,
    };
    Ok(match first {
        true => vec![inner, around],
        false => vec![around, inner],
    })
}

/// The loop with only its corners cut, a loop without any halved along `x`.
fn corners_only(pieces: Vec<Piece>, x: f64) -> Result<Vec<Piece>, OperationError> {
    let mut out: Vec<Piece> = Vec::with_capacity(pieces.len());
    for piece in pieces {
        match out.last().and_then(|last| joined(last, &piece)) {
            Some(whole) => *out.last_mut().ok_or_else(|| invalid("an empty loop"))? = whole,
            None => out.push(piece),
        }
    }
    while out.len() > 1 {
        let Some(whole) = joined(&out[out.len() - 1], &out[0]) else {
            break;
        };
        out.pop();
        out[0] = whole;
    }
    match out[..] {
        [
            Piece::Arc {
                center,
                radius,
                sweep,
                ..
            },
        ] => {
            let half = 0.5 * TAU.copysign(sweep);
            let from = |start| Piece::Arc {
                center,
                radius,
                start,
                sweep: half,
            };
            Ok(vec![from(x), from(x + half)])
        }
        [Piece::Spline(ref curve)] => halved(curve, x),
        _ => Ok(out),
    }
}

/// Points round a loop, close enough together to tell where it lies.
fn outline(
    frame: &Frame,
    base: &Frame,
    pieces: &[Piece],
) -> Result<Vec<Point2<f64>>, OperationError> {
    const STEPS: usize = 16;
    let mut points = Vec::with_capacity(pieces.len() * STEPS);
    for piece in pieces {
        let rail = Rail::drawn(frame, piece)?;
        for k in 0..STEPS {
            let share = k as f64 / STEPS as f64;
            let share = if rail.along { share } else { 1.0 - share };
            let t = rail.range.0 + share * (rail.range.1 - rail.range.0);
            let p = rail
                .curve
                .point(t)
                .map_err(|_| invalid("an edge of the solid cannot be evaluated"))?;
            let d = p - base.origin;
            points.push(Point2::new(d.dot(&base.x), d.dot(&base.y)));
        }
    }
    Ok(points)
}

fn centroid(outline: &[Point2<f64>]) -> Point2<f64> {
    let (mut twice, mut sum) = (0.0, Vector2::zeros());
    let from = outline[0];
    for (k, p) in outline.iter().enumerate() {
        let (a, b) = (p - from, outline[(k + 1) % outline.len()] - from);
        twice += a.perp(&b);
        sum += (a + b) * a.perp(&b);
    }
    from + sum / (3.0 * twice)
}

/// Whether two outlines' regions share area.
fn overlap(a: &[Point2<f64>], b: &[Point2<f64>]) -> bool {
    let side = |p: Point2<f64>, q: Point2<f64>, r: Point2<f64>| (q - p).perp(&(r - p)) > 0.0;
    let holds = |outline: &[Point2<f64>], p: Point2<f64>| {
        (0..outline.len()).fold(false, |inside, k| {
            let (q, r) = (outline[k], outline[(k + 1) % outline.len()]);
            inside ^ ((q.y > p.y) != (r.y > p.y) && side(q, r, p) == (r.y > q.y))
        })
    };
    let cross = |i: usize, j: usize| {
        let (p, q) = (a[i], a[(i + 1) % a.len()]);
        let (r, s) = (b[j], b[(j + 1) % b.len()]);
        side(p, q, r) != side(p, q, s) && side(r, s, p) != side(r, s, q)
    };
    holds(a, b[0]) || holds(b, a[0]) || (0..a.len()).any(|i| (0..b.len()).any(|j| cross(i, j)))
}

/// Orders the holes of `above` as those of `below` they lie over.
fn pair_holes(
    below: &[Vec<Point2<f64>>],
    above: &[Vec<Point2<f64>>],
) -> Result<Vec<usize>, OperationError> {
    let mut order = vec![0];
    for hole in &below[1..] {
        let mut over = (1..above.len()).filter(|&k| overlap(hole, &above[k]));
        match (over.next(), over.next()) {
            (Some(k), None) if !order.contains(&k) => order.push(k),
            _ => {
                return Err(unsupported(
                    "the sections' holes do not lie one over one from section to section",
                ));
            }
        }
    }
    Ok(order)
}

/// Turns `row` round so that its corners sit nearest those of `below`, both
/// seen from their own centroids.
fn align(below: &[Vector2<f64>], row: &mut [Piece], corners: &[Vector2<f64>]) {
    let n = row.len();
    let costs: Vec<f64> = (0..n)
        .map(|shift| {
            (0..n)
                .map(|k| (below[k] - corners[(k + shift) % n]).norm())
                .sum()
        })
        .collect();
    let least = costs.iter().copied().fold(f64::INFINITY, f64::min);
    let reach: f64 = below.iter().map(Vector2::norm).sum();
    let best = costs.iter().position(|&c| c <= least + ALIKE * reach);
    row.rotate_left(best.unwrap_or(0));
}

/// A column's pieces as splines with one degree and one knot vector.
fn matched(column: &[&Piece]) -> Result<Vec<BSplineCurve2>, OperationError> {
    if column.iter().any(|p| matches!(p, Piece::Spline(_))) {
        let curves: Vec<_> = column.iter().map(|p| BSplineCurve2::of(p)).collect();
        let alike = |c: &BSplineCurve2| {
            c.degree == curves[0].degree
                && c.knots.len() == curves[0].knots.len()
                && (c.knots.iter().zip(&curves[0].knots)).all(|(a, b)| (a - b).abs() <= 1.0e-12)
        };
        return match curves.iter().all(alike) {
            true => Ok(curves),
            false => Err(unsupported(
                "a smooth loft between splines of different knots is not built yet",
            )),
        };
    }
    let quarters = |piece: &&Piece| match **piece {
        Piece::Arc { sweep, .. } => (sweep.abs() / FRAC_PI_2 - ALIKE).ceil().max(1.0) as usize,
        _ => 0,
    };
    let spans = column.iter().map(quarters).max().unwrap_or(0);
    let spline = |piece: &&Piece| match **piece {
        Piece::Arc {
            center,
            radius,
            start,
            sweep,
        } => rational_arc(center, radius, start, sweep, spans),
        Piece::Line { a, b } if spans > 0 => {
            let like = rational_arc(a, 1.0, 0.0, 1.0, spans);
            let last = 2 * spans;
            let pole = |k| (a + (b - a) * (k as f64 / last as f64), 1.0);
            BSplineCurve2 {
                poles: (0..=last).map(pole).collect(),
                ..like
            }
        }
        _ => BSplineCurve2::of(piece),
    };
    Ok(column.iter().map(spline).collect())
}

/// Interpolation at `at`, rising from 0 to 1: a cubic without a knot at the
/// second point and the last but one, or the one polynomial through fewer.
struct Across {
    degree: usize,
    knots: Vec<f64>,
    /// Poles from data.
    solve: DMatrix<f64>,
}

impl Across {
    fn through(at: &[f64]) -> Result<Across, OperationError> {
        let n = at.len();
        let degree = (n - 1).min(3);
        let mut knots = vec![0.0; degree + 1];
        if degree == 3 {
            knots.extend_from_slice(&at[2..n - 2]);
        }
        knots.extend(vec![1.0; degree + 1]);
        let mut rows = DMatrix::zeros(n, n);
        for (row, &t) in at.iter().enumerate() {
            let inner = (degree..n - 1).take_while(|&k| knots[k + 1] <= t).count();
            let span = degree + inner;
            let mut values = vec![1.0];
            for d in 1..=degree {
                let mut next = vec![0.0; d + 1];
                for (k, value) in values.iter().enumerate() {
                    let (lo, hi) = (knots[span + 1 + k - d], knots[span + 1 + k]);
                    next[k] += value * (hi - t) / (hi - lo);
                    next[k + 1] += value * (t - lo) / (hi - lo);
                }
                values = next;
            }
            for (k, value) in values.into_iter().enumerate() {
                rows[(row, span - degree + k)] = value;
            }
        }
        let solve = rows
            .try_inverse()
            .ok_or_else(|| invalid("the sections cannot be interpolated"))?;
        Ok(Across {
            degree,
            knots,
            solve,
        })
    }

    /// The poles through one pole of every section, blended with weights
    /// multiplied in so that every section keeps its shape.
    fn poles(&self, data: &[Vector4<f64>]) -> Result<Vec<Vector4<f64>>, OperationError> {
        (0..data.len())
            .map(|row| {
                let sum: Vector4<f64> = (data.iter().enumerate())
                    .map(|(k, p)| (p.xyz() * p.w).push(p.w) * self.solve[(row, k)])
                    .sum();
                match sum.w > 0.0 {
                    true => Ok((sum.xyz() / sum.w).push(sum.w)),
                    false => Err(unsupported("the sections' arcs differ too much to blend")),
                }
            })
            .collect()
    }
}

/// The plane through all of `net`, its first direction along the first two
/// poles.
fn flat(net: &[Vector4<f64>], across: usize) -> Option<Surface> {
    let origin = Point3::from(net[0].xyz());
    let x = (net[1] - net[0]).xyz();
    let y = (net[across] - net[0]).xyz();
    let y = y - x * (x.dot(&y) / x.norm_squared());
    let normal = x.cross(&y).try_normalize(0.0)?;
    let reach = net.iter().map(|p| (p.xyz() - origin.coords).norm());
    let reach = reach.fold(0.0, f64::max);
    net.iter()
        .all(|p| (p.xyz() - origin.coords).dot(&normal).abs() <= 1.0e-12 * reach)
        .then(|| Plane::try_new(origin, x.normalize(), y.normalize()).ok())?
        .map(Surface::Plane)
}

fn smooth_side(frames: &[Frame], rows: &[Vec<Piece>]) -> Result<Side, OperationError> {
    let still = Vector3::zeros();
    let count = rows[0].len();
    let columns = (0..count)
        .map(|i| {
            let column: Vec<&Piece> = rows.iter().map(|row| &row[i]).collect();
            matched(&column)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let lifted: Vec<Vec<Vec<Vector4<f64>>>> = columns
        .iter()
        .map(|column| {
            column
                .iter()
                .zip(frames)
                .map(|(c, f)| c.lifted(f))
                .collect()
        })
        .collect();
    let mut at = vec![0.0];
    for k in 1..frames.len() {
        let gap: f64 = lifted
            .iter()
            .flat_map(|column| column[k].iter().zip(&column[k - 1]))
            .map(|(p, q)| (p.xyz() - q.xyz()).norm())
            .sum();
        at.push(at[k - 1] + gap);
    }
    let whole = at[at.len() - 1];
    at.iter_mut().for_each(|t| *t /= whole);
    let across = Across::through(&at)?;
    let mut side = Side::default();
    let (mut laterals, mut walls) = (Vec::new(), Vec::new());
    for (column, lifted) in columns.iter().zip(&lifted) {
        let width = lifted[0].len();
        let strings = (0..width)
            .map(|i| {
                let data: Vec<_> = lifted.iter().map(|poles| poles[i]).collect();
                across.poles(&data)
            })
            .collect::<Result<Vec<_>, _>>()?;
        let curve = BSplineCurve::try_new(across.degree, across.knots.clone(), strings[0].clone())
            .map_err(|_| invalid("the sections make no edge"))?;
        laterals.push(match across.degree {
            1 => Rail::line(
                Point3::from(strings[0][0].xyz()),
                Point3::from(strings[0][1].xyz()),
            )?,
            _ => Rail::spline(curve),
        });
        let net: Vec<_> = (0..frames.len())
            .flat_map(|k| strings.iter().map(move |string| string[k]))
            .collect();
        let wall = match flat(&net, width) {
            Some(plane) => plane,
            None => BSplineSurface::try_new(
                column[0].degree,
                across.degree,
                column[0].knots.clone(),
                across.knots.clone(),
                net,
            )
            .map(Surface::Spline)
            .map_err(|_| invalid("the sections make no wall"))?,
        };
        walls.push(wall);
    }
    for k in [0, frames.len() - 1] {
        let rails = rows[k].iter().map(|p| Rail::drawn(&frames[k], p));
        side.rails.push(rails.collect::<Result<_, _>>()?);
        let corners = rows[k].iter().map(|p| frames[k].at(p.start(), still));
        side.corners.push(corners.collect());
    }
    side.laterals.push(laterals);
    side.walls.push(walls);
    Ok(side)
}

/// Whether every section is the first one moved square to its plane.
fn upright(
    frames: &[Frame],
    sides: &[Vec<Vec<Piece>>],
    close: f64,
) -> Result<bool, OperationError> {
    let base = &frames[0];
    for rows in sides {
        let first = outline(base, base, &rows[0])?;
        for (frame, row) in frames.iter().zip(rows) {
            let same = (frame.z - base.z).norm() <= 1.0e-12
                && outline(frame, base, row)?
                    .iter()
                    .zip(&first)
                    .all(|(p, q)| (p - q).norm() <= close);
            if !same {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// The solid whose side passes smoothly through every section.
pub(crate) fn smooth_loft(
    sections: &[Profile],
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    let (frames, loops) = stations(sections, tolerances)?;
    let base = &frames[0];
    let mut sides: Vec<Vec<Vec<Piece>>> = vec![Vec::new(); loops[0].len()];
    let mut below: Vec<Vec<Point2<f64>>> = Vec::new();
    for (frame, section) in frames.iter().zip(loops) {
        let x = atan2(base.x.dot(&frame.y), base.x.dot(&frame.x));
        let mut section = section
            .into_iter()
            .map(|pieces| corners_only(pieces, x).map(Some))
            .collect::<Result<Vec<_>, _>>()?;
        let outlines = section
            .iter()
            .flatten()
            .map(|pieces| outline(frame, base, pieces))
            .collect::<Result<Vec<_>, _>>()?;
        let order = match below.is_empty() {
            true => (0..section.len()).collect(),
            false => pair_holes(&below, &outlines)?,
        };
        for (side, &k) in sides.iter_mut().zip(&order) {
            let mut row = section[k].take().unwrap_or_default();
            if let Some(last) = side.last() {
                if last.len() != row.len() {
                    return Err(unsupported(
                        "a smooth loft between loops of different segment counts is not built yet",
                    ));
                }
                let seen = |outline: &[Point2<f64>]| -> Vec<Vector2<f64>> {
                    let hub = centroid(outline);
                    outline.iter().step_by(16).map(|p| p - hub).collect()
                };
                let earlier = outline(&frames[side.len() - 1], base, last)?;
                align(&seen(&earlier), &mut row, &seen(&outlines[k]));
            }
            side.push(row);
        }
        below = order.iter().map(|&k| outlines[k].clone()).collect();
    }
    if upright(&frames, &sides, tolerances.linear)? {
        let rise = frames[frames.len() - 1].origin - base.origin;
        let lifted = |by: Vector3<f64>| Frame {
            origin: base.origin + by,
            x: base.x,
            y: base.y,
            z: base.z,
        };
        let ends = [Vector3::zeros(), base.z * rise.dot(&base.z)].map(lifted);
        let sides = sides
            .into_iter()
            .map(|mut rows| vec![rows[0].clone(), rows.swap_remove(0)])
            .collect();
        return ruled(&ends, sides, tolerances);
    }
    let sides = sides
        .iter()
        .map(|rows| smooth_side(&frames, rows))
        .collect::<Result<Vec<_>, _>>()?;
    let caps = end_caps(&frames)?;
    Skin { sides, caps }.assemble(tolerances)
}
