// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Springcraft, Inc.
//
// Adapted from `line_spline_uv` of `src/boolean/csi.rs` and the Bézier patch
// of `src/geom/nurbs.rs` of https://github.com/springcraft-ai/springrep at
// commit 701a81715b666a9ba2c40cef1ce7b8176f749517 (MIT OR Apache-2.0, used
// under MIT). Changed: patches come from the surface's blossom instead of
// sampled values, their boxes lie in a plain tree over the patch order, a
// stretch that cannot be told apart is reported to the caller, and the
// tolerance is the caller's.

//! Where a ray pierces a spline surface, with none stepped over.
//!
//! The surface is cut into Bézier patches, each read in the ray's own
//! coordinates: its distances from two planes through the ray, and its place
//! along it. A patch lies among its control points, and so does each half of
//! one cut in two, so a patch whose controls all stand to one side holds no
//! crossing. One whose two distances cannot both vanish twice is solved
//! outright; any other is halved, down to the tolerance's size.

use nalgebra::{Point3, Vector3};
use ocad_geom::BSplineSurface;

/// A control point in homogeneous coordinates.
type Pole = [f64; 4];

/// The most controls a patch may have each way.
const MOST_POLES: usize = 26;

/// How many boxes one box of the next level holds.
const BRANCH: usize = 8;

/// The most tolerances a run of undecided patches may cover along a ray that
/// still crosses the surface: past that the ray lies in it.
const LONGEST_RUN: f64 = 64.0;

/// The most patches opened for one ray, a bound on the work whatever the
/// surface.
const MOST_OPENED: usize = 20_000;

/// A box by its least and greatest corner.
type Extent = (Point3<f64>, Point3<f64>);

fn nothing() -> Extent {
    (
        Point3::from([f64::INFINITY; 3]),
        Point3::from([f64::NEG_INFINITY; 3]),
    )
}

fn joined(a: Extent, b: Extent) -> Extent {
    (a.0.inf(&b.0), a.1.sup(&b.1))
}

/// Whether a ray comes within `slack` of a box at or ahead of its start.
fn ray_meets(origin: Point3<f64>, direction: Vector3<f64>, extent: &Extent, slack: f64) -> bool {
    let (mut from, mut to) = (-slack, f64::INFINITY);
    for axis in 0..3 {
        let (o, d) = (origin[axis], direction[axis]);
        let (lo, hi) = (extent.0[axis] - slack, extent.1[axis] + slack);
        if d.abs() <= 1.0e-15 {
            if o < lo || o > hi {
                return false;
            }
            continue;
        }
        let (a, b) = ((lo - o) / d, (hi - o) / d);
        from = from.max(a.min(b));
        to = to.min(a.max(b));
    }
    from <= to
}

/// A spline surface cut into Bézier patches, with their boxes in a tree, for
/// any number of rays. Built once per face.
#[derive(Debug, Clone)]
pub struct SplineRayPatches {
    rows: usize,
    cols: usize,
    /// Every patch's controls in turn, `rows` along u of `cols` along v.
    poles: Vec<Pole>,
    /// Every patch's least and greatest parameters.
    spans: Vec<([f64; 2], [f64; 2])>,
    /// The patches' boxes, then the boxes of each [`BRANCH`] of those, up to
    /// one.
    levels: Vec<Vec<Extent>>,
}

/// What a ray meets on a spline surface.
#[derive(Debug, Clone, Default)]
pub(crate) struct Pierced {
    /// The surface parameters of each crossing.
    pub at: Vec<(f64, f64)>,
    /// Some patch of the tolerance's size could not be decided but by which
    /// side of the surface the ray lies on before and after it.
    pub skims: bool,
    /// The ray runs along in the surface, which has no crossings to count.
    pub runs_along: bool,
}

/// The values of the blossom of each basis function over one knot span that
/// give the controls of the span's Bézier form.
fn to_bezier(knots: &[f64], degree: usize, k: usize) -> Vec<Vec<f64>> {
    let (from, to) = (knots[k], knots[k + 1]);
    (0..=degree)
        .map(|control| {
            (0..=degree)
                .map(|basis| {
                    let mut d = vec![0.0; degree + 1];
                    d[basis] = 1.0;
                    for level in 1..=degree {
                        let at = if level > degree - control { to } else { from };
                        for j in (level..=degree).rev() {
                            let lo = knots[j + k - degree];
                            let hi = knots[j + 1 + k - level];
                            let share = (at - lo) / (hi - lo);
                            d[j] = (1.0 - share) * d[j - 1] + share * d[j];
                        }
                    }
                    d[degree]
                })
                .collect()
        })
        .collect()
}

impl SplineRayPatches {
    /// Cuts `spline` into patches; `None` where its degree is beyond what the
    /// patches hold or a control is not finite.
    pub fn new(spline: &BSplineSurface) -> Option<Self> {
        let (pu, pv) = (spline.degree_u(), spline.degree_v());
        if pu + 1 > MOST_POLES || pv + 1 > MOST_POLES {
            return None;
        }
        let controls = spline.controls();
        if !controls.iter().all(|c| c.iter().all(|x| x.is_finite())) {
            return None;
        }
        let n_u = spline.n_u();
        let forms = |knots: &[f64], degree: usize, count: usize| -> Vec<(usize, Vec<Vec<f64>>)> {
            (degree..count)
                .filter(|&k| knots[k] < knots[k + 1])
                .map(|k| (k, to_bezier(knots, degree, k)))
                .collect()
        };
        let along_u = forms(spline.knots_u(), pu, n_u);
        let along_v = forms(spline.knots_v(), pv, spline.n_v());
        let (rows, cols) = (pu + 1, pv + 1);
        // Patches in a row lie beside each other where the row runs across
        // the longer way.
        let (ku, kv) = (along_u.len(), along_v.len());
        let order: Vec<(usize, usize)> = if ku > kv {
            (0..ku).flat_map(|i| (0..kv).map(move |j| (i, j))).collect()
        } else {
            (0..kv).flat_map(|j| (0..ku).map(move |i| (i, j))).collect()
        };
        let mut poles = Vec::with_capacity(order.len() * rows * cols);
        let mut spans = Vec::with_capacity(order.len());
        let mut boxes = Vec::with_capacity(order.len());
        for (i, j) in order {
            let ((ku, by_u), (kv, by_v)) = (&along_u[i], &along_v[j]);
            let control = |a: usize, b: usize| -> Pole {
                let c = &controls[(kv - pv + b) * n_u + ku - pu + a];
                [c.x * c.w, c.y * c.w, c.z * c.w, c.w]
            };
            let across: Vec<Vec<Pole>> = (0..rows)
                .map(|a| {
                    by_v.iter()
                        .map(|weights| {
                            std::array::from_fn(|c| {
                                (0..cols).map(|b| weights[b] * control(a, b)[c]).sum()
                            })
                        })
                        .collect()
                })
                .collect();
            let first = poles.len();
            for weights in by_u {
                poles.extend((0..cols).map(|col| -> Pole {
                    std::array::from_fn(|c| {
                        (weights.iter().zip(&across))
                            .map(|(weight, row)| weight * row[col][c])
                            .sum()
                    })
                }));
            }
            boxes.push(poles[first..].iter().fold(nothing(), |held, q: &Pole| {
                let p = Point3::new(q[0] / q[3], q[1] / q[3], q[2] / q[3]);
                (held.0.inf(&p), held.1.sup(&p))
            }));
            spans.push((
                [spline.knots_u()[*ku], spline.knots_v()[*kv]],
                [spline.knots_u()[ku + 1], spline.knots_v()[kv + 1]],
            ));
        }
        let mut levels = vec![boxes];
        while let Some(last) = levels.last()
            && last.len() > 1
        {
            let next = last
                .chunks(BRANCH)
                .map(|held| held.iter().copied().fold(nothing(), joined))
                .collect();
            levels.push(next);
        }
        Some(Self {
            rows,
            cols,
            poles,
            spans,
            levels,
        })
    }

    /// The patches whose boxes, and the boxes that hold those, all pass.
    fn passing(&self, pass: impl Fn(&Extent) -> bool) -> Vec<usize> {
        let top = self.levels.len() - 1;
        let mut open: Vec<(usize, usize)> = (0..self.levels[top].len()).map(|i| (top, i)).collect();
        let mut passed = Vec::new();
        while let Some((level, i)) = open.pop() {
            if !pass(&self.levels[level][i]) {
                continue;
            }
            if level == 0 {
                passed.push(i);
            } else {
                let below = self.levels[level - 1].len();
                open.extend((i * BRANCH..((i + 1) * BRANCH).min(below)).map(|k| (level - 1, k)));
            }
        }
        passed
    }

    /// Whether `p` lies farther than `reach` from every patch's box.
    pub(crate) fn beyond(&self, p: Point3<f64>, reach: f64) -> bool {
        self.passing(|(lo, hi)| {
            let gap = (lo - p).sup(&(p - hi)).sup(&Vector3::zeros());
            gap.norm_squared() <= reach * reach
        })
        .is_empty()
    }

    /// Where the ray from `origin` along unit `direction` pierces the
    /// surface, `spline` being what the patches were cut from.
    pub(crate) fn pierced(
        &self,
        spline: &BSplineSurface,
        origin: Point3<f64>,
        direction: Vector3<f64>,
        linear: f64,
    ) -> Pierced {
        let mut found = Pierced::default();
        let near = self.passing(|extent| ray_meets(origin, direction, extent, linear));
        if near.is_empty() {
            return found;
        }
        let side = if direction.x.abs() < 0.9 {
            Vector3::x()
        } else {
            Vector3::y()
        };
        let e1 = direction.cross(&side).normalize();
        let e2 = direction.cross(&e1);
        // A control as its distance from each plane and its place along the
        // ray, all times its weight, and the weight.
        let own = |q: &Pole| -> Pole {
            let w = q[3];
            let from = Vector3::new(
                q[0] - origin.x * w,
                q[1] - origin.y * w,
                q[2] - origin.z * w,
            );
            [from.dot(&e1), from.dot(&e2), from.dot(&direction), w]
        };
        // What rounding leaves of a distance at these coordinates.
        let rounding = 1.0e-3 * linear + 64.0 * f64::EPSILON * origin.coords.amax();
        let (rows, cols) = (self.rows, self.cols);
        let stride = rows * cols;
        let mut open: Vec<([f64; 2], [f64; 2])> = Vec::new();
        let mut pool: Vec<Pole> = Vec::new();
        for i in near {
            let net: Vec<Pole> = self.poles[i * stride..(i + 1) * stride]
                .iter()
                .map(own)
                .collect();
            if !clear(&net, rows, cols, linear) {
                open.push(self.spans[i]);
                pool.extend_from_slice(&net);
            }
        }
        let mut hits: Vec<(f64, (f64, f64))> = Vec::new();
        // Each undecided patch's stretch of the ray, and where it lies.
        let mut small: Vec<(f64, f64, (f64, f64))> = Vec::new();
        let (mut first, mut second) = (vec![[0.0; 4]; stride], vec![[0.0; 4]; stride]);
        let mut ask_at = LONGEST_RUN as usize;
        let mut opened = 0;
        while let Some((lo, hi)) = open.pop() {
            let net = pool.split_off(pool.len() - stride);
            opened += 1;
            if opened > MOST_OPENED {
                found.runs_along = true;
                return found;
            }
            if let Some((along, [s, t])) = only_crossing(rows, cols, &net, rounding) {
                if along >= -linear {
                    hits.push((
                        along,
                        (lo[0] + s * (hi[0] - lo[0]), lo[1] + t * (hi[1] - lo[1])),
                    ));
                }
                continue;
            }
            let (least, most) = net.iter().fold(nothing(), |held, q| {
                let p = Point3::new(q[0] / q[3], q[1] / q[3], q[2] / q[3]);
                (held.0.inf(&p), held.1.sup(&p))
            });
            let middle = [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])];
            let spent = (0..2).all(|way| middle[way] <= lo[way] || middle[way] >= hi[way]);
            if (most - least).norm() <= linear || spent {
                small.push((least.z, most.z, (middle[0], middle[1])));
                if small.len() > ask_at {
                    if runs_on(&mut small, linear) {
                        found.runs_along = true;
                        return found;
                    }
                    ask_at *= 2;
                }
                continue;
            }
            let across_u = longer_in_u(&net, rows, cols);
            halve(&net, rows, cols, across_u, &mut first, &mut second);
            let (first_hi, second_lo) = if across_u {
                ([middle[0], hi[1]], [middle[0], lo[1]])
            } else {
                ([hi[0], middle[1]], [lo[0], middle[1]])
            };
            for (half, span) in [(&first, (lo, first_hi)), (&second, (second_lo, hi))] {
                if !clear(half, rows, cols, linear) {
                    open.push(span);
                    pool.extend_from_slice(half);
                }
            }
        }
        if runs_on(&mut small, linear) {
            found.runs_along = true;
            return found;
        }
        found.skims = !small.is_empty();
        for (from, to, hint) in stretches(&small, linear) {
            hits.extend(through(
                spline,
                (origin, direction),
                (from - linear, to + linear),
                hint,
                linear,
            ));
        }
        // A crossing on the side two patches share is found from both.
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        hits.dedup_by(|a, b| (a.0 - b.0).abs() <= rounding);
        found.at = hits.into_iter().map(|(_, uv)| uv).collect();
        found
    }
}

/// The stretches of the ray that undecided patches cover, sorted along it,
/// those within the tolerance of each other as one.
fn stretches(small: &[(f64, f64, (f64, f64))], linear: f64) -> Vec<(f64, f64, (f64, f64))> {
    let mut runs: Vec<(f64, f64, (f64, f64))> = Vec::new();
    for &(from, to, at) in small {
        match runs.last_mut() {
            Some(last) if from <= last.1 + linear => last.1 = last.1.max(to),
            _ => runs.push((from, to, at)),
        }
    }
    runs
}

fn runs_on(small: &mut [(f64, f64, (f64, f64))], linear: f64) -> bool {
    small.sort_by(|a, b| a.0.total_cmp(&b.0));
    stretches(small, linear)
        .iter()
        .any(|run| run.1 - run.0 > LONGEST_RUN * linear)
}

/// Where a ray passes from one side of the surface to the other within a
/// stretch of it near `hint`, by its height over the surface's nearest point.
fn through(
    spline: &BSplineSurface,
    (origin, direction): (Point3<f64>, Vector3<f64>),
    (from, to): (f64, f64),
    hint: (f64, f64),
    linear: f64,
) -> Vec<(f64, (f64, f64))> {
    let ((u0, u1), (v0, v1)) = spline.domain();
    let mut last = hint;
    let mut height = |along: f64| -> Option<(f64, (f64, f64))> {
        let q = origin + along * direction;
        for _ in 0..8 {
            let off = q - spline.point(last.0, last.1).ok()?;
            let (su, sv) = spline.derivatives(last.0, last.1).ok()?;
            let (a, b, c) = (su.dot(&su), su.dot(&sv), sv.dot(&sv));
            let det = a * c - b * b;
            if det <= 1.0e-14 * a * c {
                return None;
            }
            let (f, g) = (off.dot(&su), off.dot(&sv));
            let next = (
                (last.0 + (f * c - g * b) / det).clamp(u0, u1),
                (last.1 + (g * a - f * b) / det).clamp(v0, v1),
            );
            let moved = (next.0 - last.0).abs() * a.sqrt() + (next.1 - last.1).abs() * c.sqrt();
            last = next;
            if moved <= 1.0e-4 * linear {
                break;
            }
        }
        let (su, sv) = spline.derivatives(last.0, last.1).ok()?;
        let off = q - spline.point(last.0, last.1).ok()?;
        Some((off.dot(&su.cross(&sv)), last))
    };
    let steps = (((to - from) / linear).ceil() as usize).clamp(2, 32);
    let place = |k: usize| from + (to - from) * k as f64 / steps as f64;
    let mut before = height(from);
    let mut passed = Vec::new();
    for k in 1..=steps {
        let here = height(place(k));
        if let (Some((a, _)), Some((b, at))) = (before, here)
            && (a > 0.0) != (b > 0.0)
        {
            passed.push((place(k), at));
        }
        before = here.or(before);
    }
    passed
}

/// Whether every control stands on one side of a plane through the ray, or
/// behind its start.
fn clear(net: &[Pole], rows: usize, cols: usize, linear: f64) -> bool {
    if net.iter().all(|q| q[2] < -linear * q[3]) {
        return true;
    }
    let parts = |x: f64, y: f64| {
        let (mut above, mut below) = (true, true);
        for q in net {
            let d = x * q[0] + y * q[1];
            above &= d > linear * q[3];
            below &= d < -linear * q[3];
            if !above && !below {
                return false;
            }
        }
        true
    };
    if parts(1.0, 0.0) || parts(0.0, 1.0) {
        return true;
    }
    let (x, y) = net
        .iter()
        .fold((0.0, 0.0), |sum, q| (sum.0 + q[0], sum.1 + q[1]));
    let far = f64::hypot(x, y);
    if far > 1.0e-30 && parts(x / far, y / far) {
        return true;
    }
    let corner = |row: usize, col: usize| {
        let q = net[row * cols + col];
        (q[0] / q[3], q[1] / q[3])
    };
    let (a, b) = (corner(0, 0), corner(rows - 1, 0));
    let (c, d) = (corner(0, cols - 1), corner(rows - 1, cols - 1));
    [(a, b), (c, d), (a, c), (b, d), (a, d), (b, c)]
        .into_iter()
        .any(|(p, q)| {
            let (x, y) = (q.0 - p.0, q.1 - p.1);
            let long = x.hypot(y);
            long > 1.0e-30 && parts(-y / long, x / long)
        })
}

/// Cuts a patch at the middle of u or v (de Casteljau).
fn halve(
    net: &[Pole],
    rows: usize,
    cols: usize,
    across_u: bool,
    first: &mut [Pole],
    second: &mut [Pole],
) {
    second.copy_from_slice(net);
    let (lines, count, next, line) = if across_u {
        (cols, rows, cols, 1)
    } else {
        (rows, cols, 1, cols)
    };
    for at in 0..lines {
        let base = at * line;
        for step in 0..count {
            first[base + step * next] = second[base];
            for k in 0..count - 1 - step {
                let (a, b) = (second[base + k * next], second[base + (k + 1) * next]);
                second[base + k * next] = std::array::from_fn(|c| 0.5 * (a[c] + b[c]));
            }
        }
    }
}

/// Whether a patch's controls spread farther along u than along v.
fn longer_in_u(net: &[Pole], rows: usize, cols: usize) -> bool {
    let far = |a: &Pole, b: &Pole| {
        (0..3)
            .map(|c| (a[c] / a[3] - b[c] / b[3]).powi(2))
            .sum::<f64>()
            .sqrt()
    };
    let along_u = (0..cols)
        .map(|col| {
            (1..rows)
                .map(|row| far(&net[(row - 1) * cols + col], &net[row * cols + col]))
                .sum::<f64>()
        })
        .fold(0.0, f64::max);
    let along_v = (0..rows)
        .map(|row| {
            (1..cols)
                .map(|col| far(&net[row * cols + col - 1], &net[row * cols + col]))
                .sum::<f64>()
        })
        .fold(0.0, f64::max);
    along_u > along_v
}

/// The Bernstein polynomials of `count` controls at `t`, and their slopes.
fn bernstein(count: usize, t: f64) -> ([f64; MOST_POLES], [f64; MOST_POLES]) {
    let (mut value, mut slope) = ([0.0; MOST_POLES], [0.0; MOST_POLES]);
    value[0] = 1.0;
    for level in 1..count {
        if level == count - 1 {
            let n = level as f64;
            for k in 0..=level {
                let before = if k > 0 { value[k - 1] } else { 0.0 };
                let here = if k < level { value[k] } else { 0.0 };
                slope[k] = n * (before - here);
            }
        }
        for k in (0..=level).rev() {
            let before = if k > 0 { value[k - 1] } else { 0.0 };
            value[k] = (1.0 - t) * value[k] + t * before;
        }
    }
    (value, slope)
}

/// A patch's homogeneous value at `(s, t)` of its unit square, and its slopes
/// across u and across v.
fn patch_at(rows: usize, cols: usize, net: &[Pole], s: f64, t: f64) -> [Pole; 3] {
    let ((bs, ds), (bt, dt)) = (bernstein(rows, s), bernstein(cols, t));
    let mut at = [[0.0; 4]; 3];
    for row in 0..rows {
        for col in 0..cols {
            let weights = [bs[row] * bt[col], ds[row] * bt[col], bs[row] * dt[col]];
            for (sum, weight) in at.iter_mut().zip(weights) {
                for (part, pole) in sum.iter_mut().zip(&net[row * cols + col]) {
                    *part += weight * pole;
                }
            }
        }
    }
    at
}

/// Where the ray crosses a patch that can hold one crossing at most and holds
/// one: how far along the ray, and where on the patch's unit square. `None`
/// where it may hold more, or holds none.
///
/// The two distances cannot both vanish twice where the map from the patch's
/// parameters to them is one to one, and it is where its matrix of slopes,
/// turned by a fixed matrix, keeps a positive definite symmetric part. The
/// steps between controls bound the slopes all over the patch.
fn only_crossing(rows: usize, cols: usize, net: &[Pole], rounding: f64) -> Option<(f64, [f64; 2])> {
    let mut slopes = [[(f64::INFINITY, f64::NEG_INFINITY); 2]; 2];
    let degrees = [(rows - 1) as f64, (cols - 1) as f64];
    for row in 0..rows {
        for col in 0..cols {
            let here = net[row * cols + col];
            let next = [
                (row + 1 < rows).then(|| net[(row + 1) * cols + col]),
                (col + 1 < cols).then(|| net[row * cols + col + 1]),
            ];
            for way in 0..2 {
                let Some(next) = next[way] else { continue };
                for plane in 0..2 {
                    let step = degrees[way] * (next[plane] - here[plane]);
                    let held = &mut slopes[plane][way];
                    *held = (held.0.min(step), held.1.max(step));
                }
            }
        }
    }
    let middle = |plane: usize, way: usize| 0.5 * (slopes[plane][way].0 + slopes[plane][way].1);
    let m = [[middle(0, 0), middle(0, 1)], [middle(1, 0), middle(1, 1)]];
    let det = m[0][0] * m[1][1] - m[0][1] * m[1][0];
    let size = m[0][0].abs().max(m[0][1].abs()) * m[1][0].abs().max(m[1][1].abs());
    if !(det.abs() > 1.0e-9 * size && size > 0.0) {
        return None;
    }
    let turn = [
        [m[1][1] / det, -m[0][1] / det],
        [-m[1][0] / det, m[0][0] / det],
    ];
    let turned = |row: usize, way: usize| {
        let part = |k: f64, r: (f64, f64)| ((k * r.0).min(k * r.1), (k * r.0).max(k * r.1));
        let (p, q) = (
            part(turn[row][0], slopes[0][way]),
            part(turn[row][1], slopes[1][way]),
        );
        (p.0 + q.0, p.1 + q.1)
    };
    let (a, b, c, d) = (turned(0, 0), turned(0, 1), turned(1, 0), turned(1, 1));
    let off = b.0.abs().max(b.1.abs()) + c.0.abs().max(c.1.abs());
    if !(a.0 > 0.0 && d.0 > 0.0 && off * off < 4.0 * a.0 * d.0) {
        return None;
    }
    let (mut s, mut t) = (0.5, 0.5);
    for _ in 0..40 {
        let [q, qs, qt] = patch_at(rows, cols, net, s, t);
        let det = qs[0] * qt[1] - qt[0] * qs[1];
        let size = (qs[0].abs() + qt[0].abs()) * (qs[1].abs() + qt[1].abs());
        if det.is_nan() || det.abs() <= 1.0e-14 * size {
            return None;
        }
        let ds = (q[1] * qt[0] - q[0] * qt[1]) / det;
        let dt = (q[0] * qs[1] - q[1] * qs[0]) / det;
        (s, t) = (s + ds, t + dt);
        if !(-0.5..=1.5).contains(&s) || !(-0.5..=1.5).contains(&t) {
            return None;
        }
        if ds.abs().max(dt.abs()) <= 1.0e-14 {
            break;
        }
    }
    let inside = |x: f64| (-1.0e-9..=1.0 + 1.0e-9).contains(&x);
    if !inside(s) || !inside(t) {
        return None;
    }
    let at = [s.clamp(0.0, 1.0), t.clamp(0.0, 1.0)];
    let [q, _, _] = patch_at(rows, cols, net, at[0], at[1]);
    let along = q[2] / q[3];
    let off = q[0].hypot(q[1]) / q[3];
    (off <= rounding * (1.0 + along.abs())).then_some((along, at))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::Vector4;

    /// A surface over `[0, 1]²` of bicubic spans that waves `waves` times
    /// along u, as its controls do.
    fn waved(waves: usize) -> BSplineSurface {
        let n_u = 4 * waves + 3;
        let clamped = |n: usize| -> Vec<f64> {
            let spans = (n - 3) as f64;
            let mut knots = vec![0.0; 4];
            knots.extend((1..n - 3).map(|k| k as f64 / spans));
            knots.extend([1.0; 4]);
            knots
        };
        let n_v = 5;
        let controls = (0..n_v)
            .flat_map(|j| {
                (0..n_u).map(move |i| {
                    let z = [0.0, 1.0, 0.0, -1.0][i % 4];
                    let w = 1.0 + 0.1 * ((i + j) % 3) as f64;
                    Vector4::new(i as f64, j as f64, z, w)
                })
            })
            .collect();
        BSplineSurface::try_new(3, 3, clamped(n_u), clamped(n_v), controls).unwrap()
    }

    #[test]
    fn patches_hold_the_surface_they_were_cut_from() {
        let spline = waved(3);
        let patches = SplineRayPatches::new(&spline).unwrap();
        let stride = patches.rows * patches.cols;
        for (i, (lo, hi)) in patches.spans.iter().enumerate() {
            let net = &patches.poles[i * stride..(i + 1) * stride];
            for (s, t) in [(0.0, 0.0), (0.3, 0.8), (1.0, 0.5)] {
                let [q, _, _] = patch_at(patches.rows, patches.cols, net, s, t);
                let p = spline
                    .point(lo[0] + s * (hi[0] - lo[0]), lo[1] + t * (hi[1] - lo[1]))
                    .unwrap();
                let own = Point3::new(q[0] / q[3], q[1] / q[3], q[2] / q[3]);
                assert!((own - p).norm() < 1e-12, "patch {i} at {s} {t}");
            }
        }
    }

    #[test]
    fn a_ray_along_the_waves_meets_every_one() {
        let waves = 200;
        let spline = waved(waves);
        let patches = SplineRayPatches::new(&spline).unwrap();
        let along = Vector3::new(1.0, 1.0e-4, 0.0).normalize();
        let found = patches.pierced(&spline, Point3::new(-1.0, 2.0, 0.05), along, 1e-7);
        assert!(!found.runs_along && !found.skims);
        // Up through the height and down again once a wave, the last wave cut
        // off before its trough.
        let heights: Vec<f64> = (0..=40_000)
            .map(|k| spline.point(k as f64 / 40_000.0, 0.5).unwrap().z - 0.05)
            .collect();
        let crossings = heights.windows(2).filter(|w| (w[0] > 0.0) != (w[1] > 0.0));
        assert_eq!(found.at.len(), crossings.count());
        assert!(found.at.len() >= 2 * waves);
    }

    #[test]
    fn a_ray_in_a_flat_surface_runs_along_it() {
        let controls = (0..4)
            .map(|k| Vector4::new(f64::from(k % 2), f64::from(k / 2), 0.0, 1.0))
            .collect();
        let ends = vec![0.0, 0.0, 1.0, 1.0];
        let flat = BSplineSurface::try_new(1, 1, ends.clone(), ends, controls).unwrap();
        let patches = SplineRayPatches::new(&flat).unwrap();
        let from = Point3::new(-1.0, 0.3, 0.0);
        assert!(patches.pierced(&flat, from, Vector3::x(), 1e-7).runs_along);
        let above = Point3::new(-1.0, 0.3, 1e-3);
        let missed = patches.pierced(&flat, above, Vector3::x(), 1e-7);
        assert!(!missed.runs_along && missed.at.is_empty());
    }
}
