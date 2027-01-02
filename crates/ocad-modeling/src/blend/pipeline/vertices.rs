//! Stage 4: the strips' ends.
//!
//! An open strip runs on past the face across its end; where the two meet is
//! the new edge there, from one rail to the other. Where the edge's own faces
//! come to touch, the strip closes on that point by itself.

use super::classify::{End, Graze, Rim, Wall};
use super::sections::Strip;
use super::*;
use nalgebra::Matrix3;
use nalgebra::Vector4;
use ocad_geom::BSplineCurve;

/// The edge an end face cuts across a strip.
pub(super) struct Cut {
    /// From the first side's rail to the second's, over `[0, 1]`; nothing
    /// where the strip closes on a point.
    pub curve: Option<Curve3>,
    /// Where along the strip it leaves each rail.
    pub rails: [f64; 2],
    /// The end of an earlier rim whose edge this is, and whether that runs
    /// between the rails the other way.
    pub shared: Option<((usize, usize), bool)>,
}

/// Points an end edge may take.
const LIMIT: usize = 1025;
const DEGREE: usize = 5;

/// Both cuts of every open rim's strip, none for a closed one. `None` where
/// an end face or another strip does not cut a strip across.
pub(super) fn cuts(
    rims: &[Rim],
    strips: &[Strip],
    t: &Tolerances,
) -> Result<Option<Vec<Vec<Cut>>>, BlendError> {
    let mut all: Vec<Vec<Cut>> = Vec::with_capacity(rims.len());
    let mut turned: BTreeMap<(usize, usize), Cut> = BTreeMap::new();
    for (r, (rim, strip)) in rims.iter().zip(strips).enumerate() {
        let mut cuts = Vec::with_capacity(2);
        for (k, end) in rim.ends.iter().flatten().enumerate() {
            let made = match end.meets {
                Some(_) if turned.contains_key(&(r, k)) => turned.remove(&(r, k)),
                Some(other) => {
                    let made = if end.wall.as_ref().is_some_and(|wall| wall.halves.is_some()) {
                        halved((rims, strips), (r, k), other, t)?
                    } else {
                        mitre((rims, strips), (r, k), other, t)?
                    };
                    let Some((mine, theirs)) = made else {
                        return Ok(None);
                    };
                    turned.insert(other, theirs);
                    Some(mine)
                }
                None => cut(strip, end, k == 1, t)?,
            };
            let Some(made) = made else {
                return Ok(None);
            };
            cuts.push(made);
        }
        if let [a, b] = &cuts[..]
            && !(0..2).all(|side| a.rails[side] < b.rails[side])
        {
            return Ok(None);
        }
        all.push(cuts);
    }
    Ok(Some(all))
}

/// Where two strips' surfaces cross: a place along and across each.
#[derive(Clone, Copy)]
struct Crossing {
    a: [f64; 2],
    b: [f64; 2],
    point: Point3<f64>,
}

/// The edge two strips meet in on the plane that halves a slight turn between
/// their rims. Their crossing itself is too shallow to follow, and lies off
/// that plane by no more than the square of the turn.
fn halved(
    (rims, strips): (&[Rim], &[Strip]),
    (r, k): (usize, usize),
    (s, l): (usize, usize),
    t: &Tolerances,
) -> Result<Option<(Cut, Cut)>, BlendError> {
    let of = |r: usize, k: usize| {
        let end = rims[r].ends.as_ref().map(|ends| &ends[k]);
        end.map_or(Ok(None), |end| cut(&strips[r], end, k == 1, t))
    };
    let (Some(mine), Some(theirs)) = (of(r, k)?, of(s, l)?) else {
        return Ok(None);
    };
    let common = |side: usize| {
        let face = rims[r].sides[side].face;
        (0..2).any(|other| other != side && rims[s].sides[other].face == face)
    };
    let theirs = Cut {
        curve: None,
        rails: theirs.rails,
        shared: Some(((r, k), (0..2).any(common))),
    };
    Ok(Some((mine, theirs)))
}

/// The edge two strips meet in at a corner their rims share, as each one's
/// cut. `None` where they do not meet from the face both rims bound to the
/// edge between their other faces.
fn mitre(
    (rims, strips): (&[Rim], &[Strip]),
    (r, k): (usize, usize),
    (s, l): (usize, usize),
    t: &Tolerances,
) -> Result<Option<(Cut, Cut)>, BlendError> {
    const PLACES: usize = 64;
    let (a, b) = (&strips[r], &strips[s]);
    let common = |side: usize| {
        let face = rims[r].sides[side].face;
        let other = (0..2).find(|&o| rims[s].sides[o].face == face)?;
        Some((side, other))
    };
    let Some((side, other)) = (0..2).find_map(common) else {
        return Ok(None);
    };
    let (v, w) = (side as f64, other as f64);
    // The rails' stations nearest each other in the halves by the corner.
    let near = |strip: &Strip, end: usize, side: usize| -> Vec<(f64, Point3<f64>)> {
        let half = |x: f64| (x > 0.5) == (end == 1);
        let stations = strip.stations.iter().filter(|station| half(station.x));
        stations.map(|q| (q.x, q.contacts[side])).collect()
    };
    // Rounds touch the common face, and so each other, where they meet on it:
    // the way there starts from the other end.
    let theirs = near(b, l, 1 - other);
    let seed = near(a, k, 1 - side)
        .iter()
        .flat_map(|&(x, p)| theirs.iter().map(move |&(y, q)| ((p - q).norm(), x, y)))
        .min_by(|a, b| a.0.total_cmp(&b.0));
    let Some((_, x, y)) = seed else {
        return Ok(None);
    };
    let spread = spread(a, k as f64);
    let place = |n: usize| {
        let part = n as f64 / PLACES as f64;
        if side == 1 { part } else { 1.0 - part }
    };
    let find = |x: f64, v_: f64, there: [f64; 2]| {
        if v_ == v {
            rails_cross(a, b, [x, v], [there[0], w])
        } else {
            meeting(a, b, x, v_, there)
        }
    };
    let mut track: Vec<Crossing> = Vec::with_capacity(PLACES + 1);
    for n in 0..=PLACES {
        let (x, [y, z]) = match track[..] {
            [] => (x, [y, 1.0 - w]),
            [one] => (one.a[0], one.b),
            [.., p, q] => (
                2.0 * q.a[0] - p.a[0],
                [2.0 * q.b[0] - p.b[0], 2.0 * q.b[1] - p.b[1]],
            ),
        };
        let Some(found) = find(x, spread(place(n)), [y, z]) else {
            return Ok(None);
        };
        track.push(found);
    }
    let (first, last) = (track[0], track[PLACES]);
    let on_rail = |at: &Crossing, side: f64| {
        let rail = b.surface.point(at.b[0], side);
        rail.is_ok_and(|p| (p - at.point).norm() <= t.linear)
    };
    if !on_rail(&first, 1.0 - w) || !on_rail(&last, w) {
        return Ok(None);
    }
    let at = |s: f64| {
        let along = if side == 1 { s } else { 1.0 - s } * PLACES as f64;
        let n = (along as usize).min(PLACES - 1);
        let f = along - n as f64;
        let mix = |p: f64, q: f64| p + (q - p) * f;
        let (p, q) = (&track[n], &track[n + 1]);
        let there = [mix(p.b[0], q.b[0]), mix(p.b[1], q.b[1])];
        let found = find(mix(p.a[0], q.a[0]), spread(s), there)?;
        Some((found.a[0], found.point))
    };
    let Some((curve, rails)) = through(at, t)? else {
        return Ok(None);
    };
    let mut rails_b = [0.0; 2];
    rails_b[other] = last.b[0];
    rails_b[1 - other] = first.b[0];
    let mine = Cut {
        curve: Some(curve),
        rails,
        shared: None,
    };
    let theirs = Cut {
        curve: None,
        rails: rails_b,
        shared: Some(((r, k), side != other)),
    };
    Ok(Some((mine, theirs)))
}

/// Where two rails on one face cross, by Newton in their plane.
fn rails_cross(a: &Strip, b: &Strip, mut at: [f64; 2], mut there: [f64; 2]) -> Option<Crossing> {
    let mut best = f64::INFINITY;
    for _ in 0..40 {
        let (p, da, _) = surface_partials_extended(&a.surface, at[0], at[1]).ok()?;
        let (q, db, _) = surface_partials_extended(&b.surface, there[0], there[1]).ok()?;
        let gap = q - p;
        let miss = gap.norm();
        if miss >= best || miss == 0.0 {
            return (miss <= 1.0e-9 * (1.0 + p.coords.norm())).then_some(Crossing {
                a: at,
                b: there,
                point: p,
            });
        }
        best = miss;
        let (aa, ab, bb) = (da.dot(&da), da.dot(&db), db.dot(&db));
        let det = aa * bb - ab * ab;
        if det <= 1.0e-12 * aa * bb {
            return None;
        }
        let (ga, gb) = (gap.dot(&da), gap.dot(&db));
        at[0] += (ga * bb - gb * ab) / det;
        there[0] += (ga * ab - gb * aa) / det;
    }
    None
}

/// Where the first strip's line at `v` goes through the second strip, by
/// Newton.
fn meeting(a: &Strip, b: &Strip, mut x: f64, v: f64, mut there: [f64; 2]) -> Option<Crossing> {
    let mut best = f64::INFINITY;
    for _ in 0..40 {
        let (p, along, _) = surface_partials_extended(&a.surface, x, v).ok()?;
        let (q, du, dv) = surface_partials_extended(&b.surface, there[0], there[1]).ok()?;
        let gap = p - q;
        let miss = gap.norm();
        let found = Crossing {
            a: [x, v],
            b: there,
            point: p,
        };
        let size = 1.0 + p.coords.norm();
        if miss <= 1.0e-15 * size || (miss >= best && miss <= 1.0e-12 * size) {
            return Some(found);
        }
        best = best.min(miss);
        let step = Matrix3::from_columns(&[along, -du, -dv])
            .lu()
            .solve(&-gap)?;
        // Never more than a part of the strip at once.
        let f = (0.1 / step.amax()).min(1.0);
        x += step[0] * f;
        there = [there[0] + step[1] * f, there[1] + step[2] * f];
        if !(-0.5..=1.5).contains(&x) || !(-0.5..=1.5).contains(&there[0]) {
            return None;
        }
    }
    None
}

pub(super) fn cut(
    strip: &Strip,
    end: &End,
    last: bool,
    t: &Tolerances,
) -> Result<Option<Cut>, BlendError> {
    let Some(wall) = &end.wall else {
        let rails = [if last { 1.0 } else { 0.0 }; 2];
        return Ok(Some(Cut {
            curve: None,
            rails,
            shared: None,
        }));
    };
    let spread = spread(strip, if last { 1.0 } else { 0.0 });
    let cut = if let Some(graze) = wall.graze {
        let Some(touch) = touching(strip, wall, last, graze.side as f64) else {
            return Ok(None);
        };
        // A straight section leaves the touching point at a slant, so the cut
        // runs off from there as a square root of the place across it.
        let place = |s: f64| match (strip.flat, graze.side) {
            (false, _) => spread(s),
            (true, 0) => s * s,
            (true, _) => s * (2.0 - s),
        };
        through(|s| beside(strip, wall, last, place(s), touch), t)?
    } else {
        through(|s| crossing(strip, wall, last, spread(s)), t)?
    };
    Ok(cut.map(|(curve, rails)| Cut {
        curve: Some(curve),
        rails,
        shared: None,
    }))
}

/// A curve over `[0, 1]` through the points `find` gives there, each with a
/// value, and the values at its two ends. `None` where `find` has no point.
pub(super) fn through(
    find: impl Fn(f64) -> Option<(f64, Point3<f64>)>,
    t: &Tolerances,
) -> Result<Option<(Curve3, [f64; 2])>, BlendError> {
    let mut count = 16;
    let mut found: Vec<(f64, Point3<f64>)> = Vec::new();
    for k in 0..=count {
        let Some(point) = find(k as f64 / count as f64) else {
            return Ok(None);
        };
        found.push(point);
    }
    let failed = || BlendError::Degenerate("an edge across the blend cannot be fitted".to_string());
    loop {
        let row: Vec<Vector4<f64>> = found
            .iter()
            .map(|(_, p)| Vector4::new(p.x, p.y, p.z, 1.0))
            .collect();
        let params: Vec<f64> = (0..=count).map(|k| k as f64 / count as f64).collect();
        let fitted = ocad_geom::interpolate::interpolate_curve_of_degree(&row, &params, DEGREE)
            .map_err(|_| failed())?;
        let curve = BSplineCurve::try_new(
            fitted.degree(),
            fitted.knots().to_vec(),
            fitted.controls().to_vec(),
        )
        .map(Curve3::Spline)
        .map_err(|_| failed())?;
        let mut finer = Vec::with_capacity(2 * count + 1);
        let mut miss = 0.0_f64;
        for (k, &point) in found.iter().enumerate().take(count) {
            let s = (k as f64 + 0.5) / count as f64;
            let Some(middle) = find(s) else {
                return Ok(None);
            };
            miss = miss.max((curve.point(s).map_err(|_| failed())? - middle.1).norm());
            finer.push(point);
            finer.push(middle);
        }
        finer.push(found[count]);
        if miss <= 1.0e-10 || 2 * count + 1 > LIMIT {
            return if miss <= t.linear {
                Ok(Some((curve, [found[0].0, found[count].0])))
            } else {
                Err(failed())
            };
        }
        (found, count) = (finer, 2 * count);
    }
}

/// Even steps of the section's angle as places across the strip: a section of
/// two arcs has a kink in its own parameter, not in its angle.
pub(super) fn spread(strip: &Strip, x: f64) -> impl Fn(f64) -> f64 + use<> {
    let at = |v: f64| strip.surface.point(x, v).ok();
    // The half arc's turn, from its chord and its rise.
    let half = (!strip.flat && strip.arcs == 2)
        .then(|| {
            let (a, m, b) = (at(0.0)?, at(0.25)?, at(0.5)?);
            let chord = 0.5 * (b - a).norm();
            Some(4.0 * ((m - nalgebra::center(&a, &b)).norm() / chord).atan())
        })
        .flatten();
    move |s: f64| {
        let Some(turn) = half else {
            return s;
        };
        let (k, f) = if s < 0.5 {
            (0.0, 2.0 * s)
        } else {
            (1.0, 2.0 * s - 1.0)
        };
        let (a, b) = ((0.5 * turn * f).sin(), (0.5 * turn * (1.0 - f)).sin());
        0.5 * (k + a / (a + b))
    }
}

/// Where the rail at `v` touches an end face that touches the rail's own.
fn touching(strip: &Strip, end: &Wall, last: bool, v: f64) -> Option<f64> {
    const STEP: f64 = 1.0e-3;
    let off = |x: f64| end.beyond(strip.surface.point(x, v).ok()?);
    let near = strip.stations.iter().map(|station| station.x);
    let near = near.filter(|x| (*x > 0.5) == last);
    let (x, _) = near
        .filter_map(|x| Some((x, off(x)?.abs())))
        .min_by(|a, b| a.1.total_cmp(&b.1))?;
    let slope = |x: f64| Some(off(x + STEP)? - off(x - STEP)?);
    let count = strip.stations.len() as f64;
    let within = |x: f64| x.clamp(STEP, 1.0 - STEP);
    let (low, high) = (within(x - 2.0 / count), within(x + 2.0 / count));
    let sign = slope(high)?.signum();
    zero(|x| Some(sign * slope(x)?), high, low)
}

/// Where the strip's line at `v` goes through an end face that one of its
/// rails touches at `touch`.
fn beside(strip: &Strip, end: &Wall, last: bool, v: f64, touch: f64) -> Option<(f64, Point3<f64>)> {
    let Graze { side, short } = end.graze?;
    let at = |x: f64| {
        let p = strip.surface.point(x, v).ok()?;
        Some((end.beyond(p)?, p))
    };
    let (off, p) = at(touch)?;
    if v == side as f64 || off == 0.0 {
        return Some((touch, p));
    }
    let edge = if last { 1.0 } else { 0.0 };
    let f = |x: f64| Some(at(x)?.0);
    let x = if short {
        let stride = (0.5 - edge) / 64.0;
        let inside = (1..=64)
            .map(|k| touch + stride * k as f64)
            .find(|&x| f(x).is_some_and(|off| off <= 0.0))?;
        zero(f, touch, inside)?
    } else {
        zero(f, edge, touch)?
    };
    Some((x, at(x)?.1))
}

/// Where the strip's line at `v` goes through the end face, the first time
/// coming in from outside it.
fn crossing(strip: &Strip, end: &Wall, last: bool, v: f64) -> Option<(f64, Point3<f64>)> {
    let at = |x: f64| {
        let p = strip.surface.point(x, v).ok()?;
        Some((end.beyond(p)?, p))
    };
    let count = strip.stations.len();
    let place = |k: usize| {
        if last {
            strip.stations[count - 1 - k].x
        } else {
            strip.stations[k].x
        }
    };
    let mut out = place(0);
    if at(out)?.0 <= 0.0 {
        return None;
    }
    let mut inside = None;
    for k in 1..count {
        let x = place(k);
        if at(x)?.0 <= 0.0 {
            inside = Some(x);
            break;
        }
        out = x;
    }
    let x = zero(|x| Some(at(x)?.0), out, inside?)?;
    Some((x, at(x)?.1))
}

/// Where `f` crosses zero between `out`, where it is positive, and `inside`,
/// where it is not.
pub(super) fn zero(f: impl Fn(f64) -> Option<f64>, mut out: f64, mut inside: f64) -> Option<f64> {
    let (mut f_out, mut f_in) = (f(out)?, f(inside)?);
    let mut side = 0;
    // False position with the stale end's weight halved.
    for _ in 0..100 {
        let x = (out * f_in - inside * f_out) / (f_in - f_out);
        if (out - inside).abs() <= 1.0e-15 || x == out || x == inside {
            break;
        }
        let here = f(x)?;
        if here > 0.0 {
            (out, f_out) = (x, here);
            if side == 1 {
                f_in *= 0.5;
            }
            side = 1;
        } else {
            (inside, f_in) = (x, here);
            if side == -1 {
                f_out *= 0.5;
            }
            side = -1;
        }
        if here.abs() <= 1.0e-15 {
            break;
        }
    }
    Some(if f(out)?.abs() < f(inside)?.abs() {
        out
    } else {
        inside
    })
}
