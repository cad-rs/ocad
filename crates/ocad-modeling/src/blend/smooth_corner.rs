// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Springcraft, Inc.
//
// Adapted from `src/blend/shaped/corner.rs` and the section weights of
// `src/blend/shaped.rs` of https://github.com/springcraft-ai/springrep at
// commit 701a81715b666a9ba2c40cef1ce7b8176f749517 (MIT OR Apache-2.0, used
// under MIT). Changed: built on this workspace's bodies, splines and
// fillets; the faces carry their edges' parameter lines.

//! The set-back corner between three curvature-continuous rounds, as one
//! surface of continuous curvature.
//!
//! With the distances `u` in from the planes as coordinates, a round's
//! section is `(u_i, u_k) = d (β(t), α(t))`, `α` and `β` the shares of its
//! legs. Let `φ(d β) = α / (α + β)`: one on a plane, falling to nothing `d`
//! in from it. A plane is where `φ(u_i) = 1` and the round between two where
//! `φ(u_i) + φ(u_k) = 1`. The corner set back by `s` is the solid
//!
//! `φ(u₀) + φ(u₁) + φ(u₂) + B(u₀) B(u₁) B(u₂) ≤ 1`,
//! `B(u) = (1 - u/s)⁴` within `s` and nothing beyond.
//!
//! Past `s` along any edge that is the rounds and the planes exactly. Within
//! it `φ` and `B` both end with three vanishing derivatives, so the boundary
//! keeps its curvature throughout, also where it leaves the rounds. The last
//! term lowers the planes too: they stop at the setback.
//!
//! The surface is nine faces, each smooth in parameters of its own: over
//! each plane a dip, a graph over the two distances past `d`; along each
//! round a strip, on rays from `(d, d)` toward the round's section; and the
//! core, all three within `d`, in thirds by which distance is least, on rays
//! from `(d, d, d)`. Each is a quintic spline through the surface at the
//! Greville sites of even knots; strips and thirds are rational over the
//! section's denominator, so that sides two faces share are one curve.

use std::f64::consts::SQRT_2;

use nalgebra::{DMatrix, Point2, Vector2, Vector4};
use ocad_geom::{BSplineCurve, BSplineSurface};

use super::setback::{Corner, Patch, Side, broken, set_back};
use super::*;

const DEGREE: usize = 5;

/// Spans along a strip's section, half as many along each side of a third:
/// the splines then hold the surface to a hundred-millionth of the radius.
const SECTION_SPANS: usize = 48;

/// The shares `(α, β)` of a section's legs at `t`, and their rates.
fn shares(w: f64, t: f64) -> ([f64; 2], [f64; 2]) {
    let s = 1.0 - t;
    let (a, b) = (s.powi(3), t.powi(3));
    let sum = a + b;
    let f = a / sum;
    let df = -3.0 * (s * s * b + a * t * t) / (sum * sum);
    let (d1, d2) = (1.0 - w + w * t, 1.0 - w * t);
    let (p1, p2) = (t / d1, t * (1.0 - w) / d2);
    let rate = |d: f64| (1.0 - w) / (d * d);
    (
        [f * (1.0 - p1), (1.0 - f) * p2],
        [
            df * (1.0 - p1) - f * rate(d1),
            -df * p2 + (1.0 - f) * rate(d2),
        ],
    )
}

/// The part of the triangle on its legs a section of thumbweight `w` takes
/// off.
fn taken(w: f64) -> f64 {
    /// Simpson's panels; the integrand is a smooth rational function.
    const PANELS: usize = 512;
    let at = |k: usize| {
        let (v, d) = shares(w, k as f64 / PANELS as f64);
        v[0] * d[1] - d[0] * v[1]
    };
    let inner: f64 = (1..PANELS)
        .map(|k| at(k) * if k % 2 == 1 { 4.0 } else { 2.0 })
        .sum();
    (at(0) + inner + at(PANELS)) / (3.0 * PANELS as f64)
}

/// The thumbweight at which a section square across takes off what the
/// quarter circle with the same ends does.
fn equal_area() -> f64 {
    let target = 2.0 - std::f64::consts::FRAC_PI_2;
    let (mut low, mut high) = (-1.0, 1.0);
    for _ in 0..60 {
        let w = 0.5 * (low + high);
        if taken(w) > target {
            low = w;
        } else {
            high = w;
        }
    }
    0.5 * (low + high)
}

/// The radius of curvature at the middle of a section square across, for
/// each unit of its legs.
fn middle_radius(w: f64) -> f64 {
    let q = 1.0 - 0.5 * w;
    let speed = (1.0 - w) * (1.5 / q + 0.5 / (q * q));
    let turn = (1.0 - w) * (6.0 / (q * q) + w / (q * q * q));
    SQRT_2 * speed * speed / turn
}

/// The corner's solid: rounds of contact distance `d` and thumbweight `w`,
/// set back `s`.
struct Blend {
    d: f64,
    s: f64,
    w: f64,
}

/// Where `f` turns from negative at `low` to positive at `high`, by false
/// position with the end that stays taken at half its value.
fn root(f: impl Fn(f64) -> f64, mut low: f64, mut high: f64) -> f64 {
    let (mut f_low, mut f_high) = (f(low), f(high));
    if f_low >= 0.0 {
        return low;
    }
    if f_high <= 0.0 {
        return high;
    }
    let mut last = 0;
    for _ in 0..200 {
        let x = (low * f_high - high * f_low) / (f_high - f_low);
        let here = f(x);
        if here == 0.0 {
            return x;
        }
        if here < 0.0 {
            (low, f_low) = (x, here);
            if last == -1 {
                f_high *= 0.5;
            }
            last = -1;
        } else {
            (high, f_high) = (x, here);
            if last == 1 {
                f_low *= 0.5;
            }
            last = 1;
        }
        if high - low <= 4.0 * f64::EPSILON * high.abs().max(low.abs()) {
            break;
        }
    }
    0.5 * (low + high)
}

impl Blend {
    fn legs(&self, t: f64) -> [f64; 2] {
        shares(self.w, t).0
    }

    /// The denominator of the section's rational form.
    fn weight(&self, t: f64) -> f64 {
        let s = 1.0 - t;
        (s.powi(3) + t.powi(3)) * (1.0 - self.w + self.w * t) * (1.0 - self.w * t)
    }

    fn phi(&self, u: f64) -> f64 {
        if u >= self.d {
            return 0.0;
        }
        if u <= 0.0 {
            return 1.0;
        }
        let (mut low, mut high) = (0.0, 1.0);
        for _ in 0..60 {
            let t = 0.5 * (low + high);
            if self.d * self.legs(t)[1] < u {
                low = t;
            } else {
                high = t;
            }
        }
        let [a, b] = self.legs(0.5 * (low + high));
        a / (a + b)
    }

    fn bump(&self, u: f64) -> f64 {
        (1.0 - u / self.s).max(0.0).powi(4)
    }

    /// Negative within the solid, falling as any distance grows.
    fn beyond(&self, u: [f64; 3]) -> f64 {
        u.iter().map(|&x| self.phi(x)).sum::<f64>()
            + u.iter().map(|&x| self.bump(x)).product::<f64>()
            - 1.0
    }

    /// Where the ray from `from`, within the solid, against `way` leaves it.
    fn on_ray(&self, from: [f64; 3], way: [f64; 3], reach: f64) -> [f64; 3] {
        let at = |r: f64| [0, 1, 2].map(|i| from[i] - r * way[i]);
        at(root(|r| self.beyond(at(r)), 0.0, reach))
    }

    // The three pieces are given by the distances from the two planes after
    // the piece's own, then from its own.

    /// The dip over a plane at `x` and `y` from the other two.
    fn dip(&self, x: f64, y: f64) -> [f64; 3] {
        if self.bump(x) * self.bump(y) == 0.0 {
            return [x, y, 0.0];
        }
        self.on_ray([x, y, self.d], [0.0, 0.0, 1.0], self.d)
    }

    /// The strip along a round, at `t` of its section and `y` along it.
    fn strip(&self, t: f64, y: f64) -> [f64; 3] {
        let [a, b] = self.legs(t);
        if self.bump(y) == 0.0 {
            return [self.d * b, self.d * a, y];
        }
        let way = [1.0 - b, 1.0 - a, 0.0];
        self.on_ray([self.d, self.d, y], way, self.d / way[0].max(way[1]))
    }

    /// The third of the core nearest a plane, at two sections' parameters
    /// from a half on.
    fn third(&self, p: f64, q: f64) -> [f64; 3] {
        let slope = |t: f64| {
            let [a, b] = self.legs(t);
            (1.0 - b) / (1.0 - a)
        };
        self.on_ray([self.d; 3], [slope(p), slope(q), 1.0], self.d)
    }
}

/// A piece's parameters one way.
struct Axis {
    knots: Vec<f64>,
    sites: Vec<f64>,
    /// The splines' values at the sites, factored.
    through: nalgebra::LU<f64, nalgebra::Dyn, nalgebra::Dyn>,
    weights: Vec<f64>,
}

/// The splines of [`DEGREE`] on `knots` at `t`, all of them.
fn splines(knots: &[f64], t: f64) -> Vec<f64> {
    let count = knots.len() - DEGREE - 1;
    let span = knots[..=count - 1].partition_point(|&k| k <= t) - 1;
    let mut row = vec![0.0; knots.len()];
    row[span] = 1.0;
    for degree in 1..=DEGREE {
        for i in span.saturating_sub(degree)..=span {
            let part = |from: f64, to: f64, value: f64| {
                if to > from { value / (to - from) } else { 0.0 }
            };
            let rise = (t - knots[i]) * part(knots[i], knots[i + degree], row[i]);
            let end = knots.get(i + degree + 1).copied().unwrap_or(knots[i]);
            let fall = (end - t) * part(knots[i + 1], end, row[i + 1]);
            row[i] = rise + fall;
        }
    }
    row.truncate(count);
    row
}

impl Axis {
    /// `spans` even spans from `low` to `high`; with `weight`, a polynomial
    /// of [`DEGREE`] at most, the piece is rational over it.
    fn new(
        [low, high]: [f64; 2],
        spans: usize,
        weight: Option<&dyn Fn(f64) -> f64>,
    ) -> Result<Axis, BlendError> {
        let mut knots = vec![low; DEGREE + 1];
        knots.extend((1..spans).map(|i| low + (high - low) * i as f64 / spans as f64));
        knots.extend([high; DEGREE + 1]);
        let count = knots.len() - DEGREE - 1;
        let mut sites: Vec<f64> = (0..count)
            .map(|i| knots[i + 1..=i + DEGREE].iter().sum::<f64>() / DEGREE as f64)
            .collect();
        (sites[0], sites[count - 1]) = (low, high);
        let rows: Vec<Vec<f64>> = sites.iter().map(|&t| splines(&knots, t)).collect();
        let through = DMatrix::from_fn(count, count, |i, j| rows[i][j]).lu();
        let weights = sites
            .iter()
            .map(|&t| weight.map_or(1.0, |w| w(t)))
            .collect();
        Ok(Axis {
            knots,
            sites,
            through,
            weights,
        })
    }
}

/// A piece as a spline, its controls placed in space.
struct Fit {
    axes: [Axis; 2],
    /// Homogeneous, in the piece's own distances, `j * n_u + i`.
    controls: Vec<Vector4<f64>>,
}

fn fit(axes: [Axis; 2], at: impl Fn(f64, f64) -> [f64; 3]) -> Result<Fit, BlendError> {
    let [u, v] = &axes;
    let (nu, nv) = (u.sites.len(), v.sites.len());
    let mut held = Vec::with_capacity(nu * nv);
    for j in 0..nv {
        for i in 0..nu {
            let [x, y, z] = at(u.sites[i], v.sites[j]);
            let w = u.weights[i] * v.weights[j];
            held.push(Vector4::new(x * w, y * w, z * w, w));
        }
    }
    let mut controls = vec![Vector4::zeros(); nu * nv];
    for c in 0..4 {
        let grid = DMatrix::from_fn(nu, nv, |i, j| held[j * nu + i][c]);
        let along_u = u.through.solve(&grid).ok_or(BlendError::Missing)?;
        let both = v
            .through
            .solve(&along_u.transpose())
            .ok_or(BlendError::Missing)?;
        for j in 0..nv {
            for i in 0..nu {
                controls[j * nu + i][c] = both[(j, i)];
            }
        }
    }
    Ok(Fit { axes, controls })
}

/// A control, homogeneous in a piece's own distances, as the point and weight
/// it has where the piece over plane `k` stands.
fn placed(corner: &Corner, k: usize, h: &Vector4<f64>) -> Vector4<f64> {
    let p = corner.point(k, [h.z / h.w, h.x / h.w, h.y / h.w]);
    p.coords.push(h.w)
}

impl Fit {
    fn surface(&self, corner: &Corner, k: usize) -> Result<BSplineSurface, BlendError> {
        let controls = self.controls.iter().map(|h| placed(corner, k, h)).collect();
        let [u, v] = &self.axes;
        BSplineSurface::try_new(DEGREE, DEGREE, u.knots.clone(), v.knots.clone(), controls)
            .map_err(broken)
    }

    /// The side where the parameter `across` is at its start or `last`, along
    /// the other parameter.
    fn side(
        &self,
        across: usize,
        last: bool,
        corner: &Corner,
        k: usize,
    ) -> Result<Curve3, BlendError> {
        let [nu, nv] = [0, 1].map(|axis| self.axes[axis].sites.len());
        let (count, fixed) = if across == 0 { (nv, nu) } else { (nu, nv) };
        let fixed = if last { fixed - 1 } else { 0 };
        let index = |i: usize| {
            if across == 0 {
                i * nu + fixed
            } else {
                fixed * nu + i
            }
        };
        let controls = (0..count)
            .map(|i| placed(corner, k, &self.controls[index(i)]))
            .collect();
        let knots = self.axes[1 - across].knots.clone();
        BSplineCurve::try_new(DEGREE, knots, controls)
            .map(Curve3::Spline)
            .map_err(broken)
    }
}

/// The nine faces of a corner, the edges among them and the lines the cube
/// left on the planes.
fn smooth_patch(corner: &Corner, d: f64, s: f64, w: f64) -> Result<Patch, BlendError> {
    let blend = Blend { d, s, w };
    let along = ((6.0 * (s - d) / d).ceil() as usize).clamp(8, 64);
    let weight = |t: f64| blend.weight(t);
    let run = || Axis::new([d, s], along, None);
    let half = || Axis::new([0.5, 1.0], SECTION_SPANS / 2, Some(&weight));
    let dip = fit([run()?, run()?], |x, y| blend.dip(x, y))?;
    let section = Axis::new([0.0, 1.0], SECTION_SPANS, Some(&weight))?;
    let strip = fit([section, run()?], |t, y| blend.strip(t, y))?;
    let third = fit([half()?, half()?], |p, q| blend.third(p, q))?;

    let put = |k: usize, [x, y, z]: [f64; 3]| corner.point(k, [z, x, y]);
    let mut points = vec![put(0, blend.third(0.5, 0.5))];
    // For each `j`: the ends of round `j` on the plane after it and on the
    // one before, where the strip's inner side is halfway, the dip's inner
    // corner, and where the cube's edge came out through plane `j`.
    for j in 0..3 {
        points.push(put(j, [0.0, d, s]));
        points.push(put(j, [d, 0.0, s]));
        points.push(put(j, blend.strip(0.5, d)));
        points.push(put(j, blend.dip(d, d)));
        points.push(put(j, [s, s, 0.0]));
    }
    let [after, before, middle, low, out] = [1, 2, 3, 4, 5].map(|n| move |j: usize| 5 * j + n);
    let mut edges = Vec::new();
    let mut instead = Vec::new();
    // Eight edges for each `j`, in this order.
    let [rise, fall, first, second, seam, end, near, far] =
        [0, 1, 2, 3, 4, 5, 6, 7].map(|n| move |j: usize| 8 * j + n);
    for j in 0..3 {
        let (next, prev) = ((j + 1) % 3, (j + 2) % 3);
        edges.push((
            strip.side(0, false, corner, j)?,
            (d, s),
            [low(next), after(j)],
        ));
        edges.push((
            strip.side(0, true, corner, j)?,
            (d, s),
            [low(prev), before(j)],
        ));
        let inner = strip.side(1, false, corner, j)?;
        edges.push((inner.clone(), (0.0, 0.5), [low(next), middle(j)]));
        edges.push((inner, (0.5, 1.0), [middle(j), low(prev)]));
        edges.push((
            third.side(1, false, corner, prev)?,
            (0.5, 1.0),
            [0, middle(j)],
        ));
        edges.push((
            strip.side(1, true, corner, j)?,
            (0.0, 1.0),
            [after(j), before(j)],
        ));
        let ends = [points[after(j)], points[before(j)]];
        instead.push((ends, vec![(end(j), true)]));
        // The lines on plane `j`: from the round after it out to the cube's
        // edge, and on to the round before it.
        for (line, from, to) in [
            (near(j), before(next), out(j)),
            (far(j), out(j), after(prev)),
        ] {
            let (a, b) = (points[from], points[to]);
            let curve = Line3::try_new(a, (b - a).normalize()).map_err(broken)?;
            edges.push((Curve3::Line(curve), (0.0, s - d), [from, to]));
            instead.push(([a, b], vec![(line, true)]));
        }
    }
    let inward = corner.into[0] + corner.into[1] + corner.into[2];
    // A face whose sides run counter-clockwise in its parameters, each with
    // where its line there starts and goes.
    type Bound = ((usize, bool), [f64; 2], [f64; 2]);
    let face = |piece: &Fit, k: usize, bounds: Vec<Bound>| -> Result<Side, BlendError> {
        let surface = piece.surface(corner, k)?;
        let ((u0, u1), (v0, v1)) = surface.domain();
        let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let at = |u: f64, v: f64| surface.point(u, v).map_err(broken);
        let step = 1.0e-3 * (u1 - u0).min(v1 - v0);
        let middle = at(u, v)?;
        let normal = (at(u + step, v)? - middle).cross(&(at(u, v + step)? - middle));
        let sense = normal.dot(&inward) < 0.0;
        let mut uses = Vec::new();
        let mut lines = Vec::new();
        for ((edge, forward), origin, way) in bounds {
            uses.push((edge, forward == sense));
            lines.push((Point2::from(origin), Vector2::from(way)));
        }
        if !sense {
            uses.reverse();
            lines.reverse();
        }
        Ok(Side {
            surface: Surface::Spline(surface),
            sense,
            uses,
            lines,
        })
    };
    let mut faces = Vec::new();
    for k in 0..3 {
        let (a, b) = ((k + 1) % 3, (k + 2) % 3);
        faces.push(face(
            &dip,
            k,
            vec![
                ((fall(a), true), [0.0, d], [1.0, 0.0]),
                ((near(k), true), [s, d], [0.0, 1.0]),
                ((far(k), true), [s, s], [-1.0, 0.0]),
                ((rise(b), false), [d, 0.0], [0.0, 1.0]),
            ],
        )?);
        faces.push(face(
            &strip,
            k,
            vec![
                ((first(k), true), [0.0, d], [1.0, 0.0]),
                ((second(k), true), [0.0, d], [1.0, 0.0]),
                ((fall(k), true), [1.0, 0.0], [0.0, 1.0]),
                ((end(k), false), [0.0, s], [1.0, 0.0]),
                ((rise(k), false), [0.0, 0.0], [0.0, 1.0]),
            ],
        )?);
        faces.push(face(
            &third,
            k,
            vec![
                ((seam(a), true), [0.0, 0.5], [1.0, 0.0]),
                ((second(a), true), [1.0, 0.0], [0.0, 1.0]),
                ((first(b), true), [1.0, 1.0], [-1.0, 0.0]),
                ((seam(b), false), [0.5, 0.0], [0.0, 1.0]),
            ],
        )?);
    }
    Ok(Patch {
        points,
        edges,
        faces,
        instead,
    })
}

/// Rounds that start as straight as the planes, taking off what balls of
/// `radius` would, the corners closed with continuous curvature.
pub(super) fn round(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    setback: f64,
    t: &Tolerances,
) -> Result<Body, BlendError> {
    let w = equal_area();
    set_back(
        body,
        edges,
        [radius, setback],
        t,
        |body, edges| fillet_g2(body, edges, radius, radius * middle_radius(w), t),
        |corner| smooth_patch(corner, radius, setback, w),
    )
}
#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

    /// The splines keep to the surface they are drawn through, also between
    /// the sites.
    #[test]
    fn pieces_follow_the_surface() {
        let blend = Blend {
            d: 1.0,
            s: 3.0,
            w: equal_area(),
        };
        let corner = Corner {
            vertex: VertexId(0),
            at: Point3::origin(),
            into: [Vector3::x(), Vector3::y(), Vector3::z()],
        };
        let weight = |t: f64| blend.weight(t);
        let run = || Axis::new([1.0, 3.0], 12, None).unwrap();
        let half = || Axis::new([0.5, 1.0], SECTION_SPANS / 2, Some(&weight)).unwrap();
        let section = Axis::new([0.0, 1.0], SECTION_SPANS, Some(&weight)).unwrap();
        type Exact<'a> = &'a dyn Fn(f64, f64) -> [f64; 3];
        let (dip, strip, third): (Exact, Exact, Exact) = (
            &|x, y| blend.dip(x, y),
            &|t, y| blend.strip(t, y),
            &|p, q| blend.third(p, q),
        );
        for (axes, exact) in [
            ([run(), run()], dip),
            ([section, run()], strip),
            ([half(), half()], third),
        ] {
            let surface = fit(axes, exact).unwrap().surface(&corner, 0).unwrap();
            let ((u0, u1), (v0, v1)) = surface.domain();
            for i in 0..=30 {
                for j in 0..=30 {
                    let u = u0 + (u1 - u0) * f64::from(i) / 30.0;
                    let v = v0 + (v1 - v0) * f64::from(j) / 30.0;
                    let [x, y, z] = exact(u, v);
                    let missed = (surface.point(u, v).unwrap() - Point3::new(z, x, y)).norm();
                    assert!(missed < 1.0e-8, "{missed:e} off at {u}, {v}");
                }
            }
        }
    }
}
