//! Constrained Delaunay triangulation in the plane.
//!
//! Points enter by walking location plus Lawson edge flips; constraint
//! segments are recovered by flipping the crossed edges in the proven
//! incremental Delaunay form. The first four vertices form a box around
//! every inserted point so point insertion always lands inside a triangle.
//!
//! The plane may be measured differently from place to place: an edge is then
//! Delaunay by the mean of its four corners' measures.

use std::collections::VecDeque;

use ocad_math::deterministic;

use crate::predicates::{Vec2, in_circle, orient};

/// Sentinel for "no neighbour".
pub(crate) const NONE: u32 = u32::MAX;

/// The box corners are vertices `0..BOX`.
pub(crate) const BOX: u32 = 4;

/// Where a point falls in the triangulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Located {
    /// Strictly inside a triangle.
    Inside(u32),
    /// On edge `k` of a triangle.
    OnEdge(u32, usize),
    /// At an existing vertex.
    Vertex(u32),
    /// The walk crossed a constraint or left the triangulation.
    Blocked,
}

/// How long a step along either axis counts about a place of the plane, on a
/// surface whose first axis runs round it and whose second square to that: one
/// is as long as a triangle's side may be.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Measure {
    /// Lengths on a ball: `round` on its equator and `up` along its
    /// meridians, and by `turn` what a step of the second axis turns through.
    Ball { round: f64, up: f64, turn: f64 },
    /// Steps round a cone by what its radius there allows, `at + rate · y`,
    /// and along its rulings by `along`.
    Cone { at: f64, rate: f64, along: f64 },
}

impl Measure {
    /// The squares of the two lengths about `q`.
    pub(crate) fn weight(self, q: Vec2) -> Vec2 {
        match self {
            Self::Ball { round, up, turn } => {
                let round = round * deterministic::cos(turn * q.y);
                Vec2::new(round * round, up * up)
            }
            Self::Cone { at, rate, along } => Vec2::new((at + rate * q.y).abs(), along * along),
        }
    }
}

/// A constrained Delaunay triangulation.
#[derive(Clone, Debug)]
pub(crate) struct Cdt {
    /// Vertex positions.
    pub(crate) p: Vec<Vec2>,
    /// Counter-clockwise triangles; edge `k` runs from corner `k` to `k + 1`.
    pub(crate) tri: Vec<[u32; 3]>,
    /// Triangle across each edge, or [`NONE`] on the box.
    pub(crate) nbr: Vec<[u32; 3]>,
    /// Whether each edge is a fixed constraint.
    pub(crate) fixed: Vec<[bool; 3]>,
    /// One triangle incident to each vertex.
    vt: Vec<u32>,
    hint: u32,
    measure: Option<Measure>,
    /// By the vertex, where the plane has a measure.
    weights: Vec<Vec2>,
}

fn nx(k: usize) -> usize {
    (k + 1) % 3
}

fn pv(k: usize) -> usize {
    (k + 2) % 3
}

impl Cdt {
    /// Builds an empty triangulation whose box encloses `lo..hi`.
    pub(crate) fn new(lo: Vec2, hi: Vec2) -> Self {
        let span = (hi.x - lo.x).max(hi.y - lo.y).max(1e-9);
        let lo = lo - Vec2::new(span, span);
        let hi = hi + Vec2::new(span, span);
        Self {
            p: vec![lo, Vec2::new(hi.x, lo.y), hi, Vec2::new(lo.x, hi.y)],
            tri: vec![[0, 1, 2], [0, 2, 3]],
            nbr: vec![[NONE, NONE, 1], [0, NONE, NONE]],
            fixed: vec![[false; 3]; 2],
            vt: vec![0, 0, 0, 1],
            hint: 0,
            measure: None,
            weights: Vec::new(),
        }
    }

    /// The same, the plane measured by `measure`.
    pub(crate) fn measured(mut self, measure: Option<Measure>) -> Self {
        self.measure = measure;
        self.weights = measure.map_or(Vec::new(), |_| vec![Vec2::new(1.0, 1.0); BOX as usize]);
        self
    }

    pub(crate) fn measure(&self) -> Option<Measure> {
        self.measure
    }

    /// What to draw the axes out by among the vertices for plain lengths to be
    /// those of the measure. `None` where the plane has none.
    pub(crate) fn drawn<const N: usize>(&self, vertices: [u32; N]) -> Option<Vec2> {
        self.measure?;
        let mut sum = Vec2::zeros();
        for v in vertices.into_iter().filter(|&v| v >= BOX) {
            sum += self.weights.get(v as usize)?;
        }
        let drawn = Vec2::new(sum.x.sqrt(), sum.y.sqrt());
        (drawn.x > 0.0 && drawn.y > 0.0).then_some(drawn)
    }

    /// Position of vertex `v`.
    pub(crate) fn at(&self, v: u32) -> Vec2 {
        self.p.get(v as usize).copied().unwrap_or(Vec2::zeros())
    }

    /// Current walk-start triangle.
    pub(crate) fn hint(&self) -> u32 {
        self.hint
    }

    fn corner(&self, t: u32, v: u32) -> Option<usize> {
        self.tri
            .get(t as usize)
            .and_then(|tri| tri.iter().position(|&x| x == v))
    }

    fn set(&mut self, t: u32, tri: [u32; 3]) {
        if t as usize == self.tri.len() {
            self.tri.push(tri);
            self.nbr.push([NONE; 3]);
            self.fixed.push([false; 3]);
        } else if let Some(slot) = self.tri.get_mut(t as usize) {
            *slot = tri;
        } else {
            return;
        }
        for v in tri {
            if let Some(entry) = self.vt.get_mut(v as usize) {
                *entry = t;
            }
        }
    }

    fn link(&mut self, t: u32, k: usize, n: u32, fixed: bool) {
        if let Some(row) = self.nbr.get_mut(t as usize) {
            row[k] = n;
        }
        if let Some(row) = self.fixed.get_mut(t as usize) {
            row[k] = fixed;
        }
        if n == NONE {
            return;
        }
        let Some(tri_t) = self.tri.get(t as usize).copied() else {
            return;
        };
        let a = tri_t[k];
        let b = tri_t[nx(k)];
        let back = self
            .tri
            .get(n as usize)
            .and_then(|tri_n| (0..3).find(|&j| tri_n[j] == b && tri_n[nx(j)] == a));
        if let Some(back) = back {
            if let Some(row) = self.nbr.get_mut(n as usize) {
                row[back] = t;
            }
            if let Some(row) = self.fixed.get_mut(n as usize) {
                row[back] = fixed;
            }
        }
    }

    /// The triangle and edge index of the directed edge `a -> b`.
    pub(crate) fn find_edge(&self, a: u32, b: u32) -> Option<(u32, usize)> {
        self.around(a).into_iter().find_map(|(t, i)| {
            self.tri
                .get(t as usize)
                .and_then(|tri| (tri[nx(i)] == b).then_some((t, i)))
        })
    }

    /// Every triangle incident to `v`, with `v`'s corner index.
    pub(crate) fn around(&self, v: u32) -> Vec<(u32, usize)> {
        let Some(&start) = self.vt.get(v as usize) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        let mut t = start;
        let mut guard = 0usize;
        let mut hit_box = false;
        loop {
            guard += 1;
            if guard > self.tri.len() + 4 {
                return out;
            }
            let Some(i) = self.corner(t, v) else {
                break;
            };
            out.push((t, i));
            let n = self.nbr.get(t as usize).map_or(NONE, |row| row[i]);
            if n == NONE {
                hit_box = true;
                break;
            }
            if n == start {
                return out;
            }
            t = n;
        }
        if !hit_box {
            return out;
        }
        // Open fan on the box: continue the other way from the start.
        let mut t = start;
        let mut guard = 0usize;
        loop {
            guard += 1;
            if guard > self.tri.len() + 4 {
                return out;
            }
            let Some(i) = self.corner(t, v) else {
                return out;
            };
            let n = self.nbr.get(t as usize).map_or(NONE, |row| row[pv(i)]);
            if n == NONE {
                return out;
            }
            t = n;
            let Some(j) = self.corner(t, v) else {
                return out;
            };
            out.push((t, j));
        }
    }

    /// Walks from `start` to the triangle holding `q`, never across a
    /// constraint.
    pub(crate) fn locate(&self, start: u32, q: Vec2) -> Located {
        self.walk(start, q).0
    }

    /// [`Self::locate`], and the triangle the walk ends in.
    pub(crate) fn walk(&self, start: u32, q: Vec2) -> (Located, u32) {
        if self.p.len() < 4 {
            return (Located::Blocked, start);
        }
        let (lo, hi) = (self.p[0], self.p[2]);
        if !(q.x > lo.x && q.x < hi.x && q.y > lo.y && q.y < hi.y) {
            return (Located::Blocked, start);
        }
        let mut t = if (start as usize) < self.tri.len() {
            start
        } else {
            0
        };
        let cap = 4 * self.tri.len() + 64;
        for step in 0..cap {
            let off = step % 3;
            let mut moved = false;
            for i in 0..3 {
                let k = (i + off) % 3;
                let Some(tri) = self.tri.get(t as usize) else {
                    return (Located::Blocked, t);
                };
                let (a, b) = (tri[k], tri[nx(k)]);
                if orient(self.at(a), self.at(b), q) < 0.0 {
                    let n = self.nbr.get(t as usize).map_or(NONE, |row| row[k]);
                    let is_fixed = self.fixed.get(t as usize).is_none_or(|row| row[k]);
                    if n == NONE || is_fixed {
                        return (Located::Blocked, t);
                    }
                    t = n;
                    moved = true;
                    break;
                }
            }
            if !moved {
                return (self.classify_in(t, q), t);
            }
        }
        (Located::Blocked, t)
    }

    fn classify_in(&self, t: u32, q: Vec2) -> Located {
        let Some(tri) = self.tri.get(t as usize).copied() else {
            return Located::Blocked;
        };
        let o: Vec<f64> = (0..3)
            .map(|k| orient(self.at(tri[k]), self.at(tri[nx(k)]), q))
            .collect();
        let zeros: Vec<usize> = (0..3).filter(|&k| o[k] == 0.0).collect();
        match zeros.len() {
            0 => Located::Inside(t),
            1 => Located::OnEdge(t, zeros[0]),
            _ => {
                let (k1, k2) = (zeros[0], zeros[1]);
                Located::Vertex(if k2 == nx(k1) { tri[k2] } else { tri[k1] })
            }
        }
    }

    /// Inserts a vertex at `q` inside the box; `Err` holds the vertex
    /// already there or [`NONE`] when the point cannot go in.
    pub(crate) fn insert(&mut self, q: Vec2, start: u32) -> Result<u32, u32> {
        let loc = self.locate(start, q);
        self.insert_at(q, loc)
    }

    /// Inserts a vertex at a known location.
    pub(crate) fn insert_at(&mut self, q: Vec2, loc: Located) -> Result<u32, u32> {
        let v = self.p.len() as u32;
        match loc {
            Located::Blocked => return Err(NONE),
            Located::Vertex(x) => return Err(x),
            Located::OnEdge(t, k) => {
                let fixed = self.fixed.get(t as usize).is_none_or(|row| row[k]);
                let n = self.nbr.get(t as usize).map_or(NONE, |row| row[k]);
                if fixed || n == NONE {
                    return Err(NONE);
                }
                self.p.push(q);
                self.vt.push(t);
                self.split_edge(t, k, v);
            }
            Located::Inside(t) => {
                self.p.push(q);
                self.vt.push(t);
                self.split_triangle(t, v);
            }
        }
        if let Some(measure) = self.measure {
            self.weights.push(measure.weight(q));
        }
        self.legalize_around(v);
        if let Some(&first) = self.vt.get(v as usize) {
            self.hint = first;
        }
        Ok(v)
    }

    /// Splits triangle `t` at `v`.
    pub(crate) fn split_triangle(&mut self, t: u32, v: u32) {
        let Some([a, b, c]) = self.tri.get(t as usize).copied() else {
            return;
        };
        let n = self.nbr.get(t as usize).copied().unwrap_or([NONE; 3]);
        let f = self.fixed.get(t as usize).copied().unwrap_or([false; 3]);
        let t1 = self.tri.len() as u32;
        let t2 = t1 + 1;
        self.set(t, [a, b, v]);
        self.set(t1, [b, c, v]);
        self.set(t2, [c, a, v]);
        self.link(t, 0, n[0], f[0]);
        self.link(t1, 0, n[1], f[1]);
        self.link(t2, 0, n[2], f[2]);
        self.link(t, 1, t1, false);
        self.link(t, 2, t2, false);
        self.link(t1, 1, t2, false);
    }

    /// Splits edge `k` of triangle `t` at the new vertex `v` lying on it.
    pub(crate) fn split_edge(&mut self, t: u32, k: usize, v: u32) {
        let Some(tri_t) = self.tri.get(t as usize).copied() else {
            return;
        };
        let (a, b, c) = (tri_t[k], tri_t[nx(k)], tri_t[pv(k)]);
        let nb = self.nbr.get(t as usize).copied().unwrap_or([NONE; 3]);
        let fx = self.fixed.get(t as usize).copied().unwrap_or([false; 3]);
        let (n_bc, f_bc) = (nb[nx(k)], fx[nx(k)]);
        let (n_ca, f_ca) = (nb[pv(k)], fx[pv(k)]);
        let fab = fx[k];
        let u = nb[k];
        if u == NONE {
            return;
        }
        let Some(j) = self
            .tri
            .get(u as usize)
            .and_then(|tri_u| (0..3).find(|&j| tri_u[j] == b && tri_u[nx(j)] == a))
        else {
            return;
        };
        let Some(tri_u) = self.tri.get(u as usize).copied() else {
            return;
        };
        let d = tri_u[pv(j)];
        let nb_u = self.nbr.get(u as usize).copied().unwrap_or([NONE; 3]);
        let fx_u = self.fixed.get(u as usize).copied().unwrap_or([false; 3]);
        let (n_ad, f_ad) = (nb_u[nx(j)], fx_u[nx(j)]);
        let (n_db, f_db) = (nb_u[pv(j)], fx_u[pv(j)]);
        let t1 = self.tri.len() as u32;
        let t2 = t1 + 1;
        self.set(t, [c, a, v]);
        self.set(t1, [b, c, v]);
        self.set(u, [a, d, v]);
        self.set(t2, [d, b, v]);
        self.link(t, 0, n_ca, f_ca);
        self.link(t1, 0, n_bc, f_bc);
        self.link(u, 0, n_ad, f_ad);
        self.link(t2, 0, n_db, f_db);
        self.link(t, 1, u, fab);
        self.link(t, 2, t1, false);
        self.link(t1, 2, t2, fab);
        self.link(u, 1, t2, false);
    }

    /// Flips edge `k` of `t` when the quad is convex and the edge is not
    /// fixed; returns the two replacement triangles.
    pub(crate) fn flip(&mut self, t: u32, k: usize) -> Option<(u32, u32)> {
        let tri_t = self.tri.get(t as usize).copied()?;
        let (a, b, c) = (tri_t[k], tri_t[nx(k)], tri_t[pv(k)]);
        let u = self.nbr.get(t as usize).map_or(NONE, |row| row[k]);
        if u == NONE || self.fixed.get(t as usize).is_none_or(|row| row[k]) {
            return None;
        }
        let j = self
            .tri
            .get(u as usize)
            .and_then(|tri_u| (0..3).find(|&j| tri_u[j] == b && tri_u[nx(j)] == a))?;
        let tri_u = self.tri.get(u as usize).copied()?;
        let d = tri_u[pv(j)];
        if orient(self.at(c), self.at(a), self.at(d)) <= 0.0
            || orient(self.at(d), self.at(b), self.at(c)) <= 0.0
        {
            return None;
        }
        let nb_t = self.nbr.get(t as usize).copied()?;
        let fx_t = self.fixed.get(t as usize).copied()?;
        let nb_u = self.nbr.get(u as usize).copied()?;
        let fx_u = self.fixed.get(u as usize).copied()?;
        let (n_ca, f_ca) = (nb_t[pv(k)], fx_t[pv(k)]);
        let (n_bc, f_bc) = (nb_t[nx(k)], fx_t[nx(k)]);
        let (n_ad, f_ad) = (nb_u[nx(j)], fx_u[nx(j)]);
        let (n_db, f_db) = (nb_u[pv(j)], fx_u[pv(j)]);
        self.set(t, [c, a, d]);
        self.set(u, [d, b, c]);
        self.link(t, 0, n_ca, f_ca);
        self.link(t, 1, n_ad, f_ad);
        self.link(u, 0, n_db, f_db);
        self.link(u, 1, n_bc, f_bc);
        self.link(t, 2, u, false);
        Some((t, u))
    }

    fn illegal(&self, t: u32, k: usize) -> bool {
        let Some(tri_t) = self.tri.get(t as usize).copied() else {
            return false;
        };
        let u = self.nbr.get(t as usize).map_or(NONE, |row| row[k]);
        if u == NONE || self.fixed.get(t as usize).is_none_or(|row| row[k]) {
            return false;
        }
        let (a, b, c) = (tri_t[k], tri_t[nx(k)], tri_t[pv(k)]);
        let Some(d) = self
            .tri
            .get(u as usize)
            .and_then(|tri_u| tri_u.iter().copied().find(|&x| x != a && x != b))
        else {
            return false;
        };
        let corners = [a, b, c, d];
        let drawn = self.drawn(corners);
        let [a, b, c, d] = corners.map(|v| {
            let p = self.at(v);
            drawn.map_or(p, |drawn| p.component_mul(&drawn))
        });
        in_circle(a, b, c, d)
    }

    /// Lawson flips of the edges opposite a new vertex, spreading as they
    /// flip.
    pub(crate) fn legalize_around(&mut self, v: u32) {
        let mut stack: Vec<u32> = self.around(v).into_iter().map(|(t, _)| t).collect();
        let mut budget = 64 + 16 * stack.len();
        while let Some(t) = stack.pop() {
            if budget == 0 {
                break;
            }
            budget -= 1;
            let Some(i) = self.corner(t, v) else {
                continue;
            };
            let k = nx(i);
            if self.illegal(t, k) {
                if let Some((t1, t2)) = self.flip(t, k) {
                    budget += 2;
                    stack.push(t1);
                    stack.push(t2);
                }
            }
        }
    }

    /// Flips every illegal edge until none remains or the work cap hits.
    pub(crate) fn legalize_all(&mut self) {
        let mut stack: Vec<(u32, usize)> = (0..self.tri.len() as u32)
            .flat_map(|t| (0..3).map(move |k| (t, k)))
            .collect();
        let mut budget = 20 * stack.len() + 64;
        while let Some((t, k)) = stack.pop() {
            if budget == 0 {
                break;
            }
            budget -= 1;
            if self.illegal(t, k) {
                if let Some((t1, t2)) = self.flip(t, k) {
                    for x in [t1, t2] {
                        for j in 0..3 {
                            stack.push((x, j));
                        }
                    }
                }
            }
        }
    }

    /// Makes `a - b` an edge and marks it a constraint. Fails when the
    /// segment runs through another vertex or crosses another constraint.
    pub(crate) fn insert_segment(&mut self, a: u32, b: u32) -> Result<(), &'static str> {
        if a == b {
            return Ok(());
        }
        let (pa, pb) = (self.at(a), self.at(b));
        let mut first = None;
        for (t, i) in self.around(a) {
            let Some(tri) = self.tri.get(t as usize).copied() else {
                continue;
            };
            let (c1, c2) = (tri[nx(i)], tri[pv(i)]);
            if c1 == b {
                self.mark(t, i);
                return Ok(());
            }
            if c2 == b {
                self.mark(t, pv(i));
                return Ok(());
            }
            let (o1, o2) = (orient(pa, self.at(c1), pb), orient(pa, self.at(c2), pb));
            for (o, c) in [(o1, c1), (o2, c2)] {
                if o == 0.0 && (self.at(c) - pa).dot(&(pb - pa)) > 0.0 {
                    return Err("a boundary segment runs through another boundary point");
                }
            }
            if o1 > 0.0 && o2 < 0.0 {
                first = Some((t, c1, c2));
                break;
            }
        }
        let Some((mut t, mut r, mut l)) = first else {
            return Err("a boundary segment has no way out of its start");
        };
        let mut crossed = VecDeque::new();
        loop {
            let Some(ti) = self.tri.get(t as usize).copied() else {
                return Err("a boundary segment walk left the triangulation");
            };
            let Some(k) = (0..3).find(|&k| ti[k] == r && ti[nx(k)] == l) else {
                return Err("a boundary segment walk lost the crossed edge");
            };
            if self.fixed.get(t as usize).is_none_or(|row| row[k]) {
                return Err("face boundaries cross");
            }
            crossed.push_back((r, l));
            let n = self.nbr.get(t as usize).map_or(NONE, |row| row[k]);
            if n == NONE {
                return Err("a boundary segment leaves the triangulation");
            }
            let Some(v) = self
                .tri
                .get(n as usize)
                .and_then(|tri_n| tri_n.iter().copied().find(|&x| x != r && x != l))
            else {
                return Err("neighbour has no third corner");
            };
            if v == b {
                break;
            }
            let o = orient(pa, pb, self.at(v));
            if o == 0.0 {
                return Err("a boundary segment runs through another boundary point");
            }
            if o > 0.0 {
                l = v;
            } else {
                r = v;
            }
            t = n;
            if crossed.len() > self.tri.len() {
                return Err("a boundary segment walk does not end");
            }
        }
        let cap = 64 + 64 * crossed.len() * crossed.len().min(4096);
        let mut iters = 0usize;
        while let Some((u, w)) = crossed.pop_front() {
            iters += 1;
            if iters > cap {
                return Err("a boundary segment cannot be recovered");
            }
            let Some((t, k)) = self.find_edge(u, w).or_else(|| self.find_edge(w, u)) else {
                return Err("a crossed edge went missing");
            };
            let Some(tri_t) = self.tri.get(t as usize).copied() else {
                return Err("a crossed triangle went missing");
            };
            let c = tri_t[pv(k)];
            match self.flip(t, k) {
                None => crossed.push_back((u, w)),
                Some((t_after, _)) => {
                    let Some(tri_after) = self.tri.get(t_after as usize).copied() else {
                        return Err("a flipped triangle went missing");
                    };
                    let d = tri_after[2];
                    let (oc, od) = (orient(pa, pb, self.at(c)), orient(pa, pb, self.at(d)));
                    let ends = c == a || c == b || d == a || d == b;
                    if !ends && ((oc > 0.0 && od < 0.0) || (oc < 0.0 && od > 0.0)) {
                        crossed.push_back((c, d));
                    }
                }
            }
        }
        match self.find_edge(a, b) {
            Some((t, k)) => {
                self.mark(t, k);
                Ok(())
            }
            None => Err("a boundary segment was not recovered"),
        }
    }

    fn mark(&mut self, t: u32, k: usize) {
        let n = self.nbr.get(t as usize).map_or(NONE, |row| row[k]);
        self.link(t, k, n, true);
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    fn check_mesh(c: &Cdt) {
        for t in 0..c.tri.len() {
            let [a, b, d] = c.tri[t];
            assert!(orient(c.p[a as usize], c.p[b as usize], c.p[d as usize]) > 0.0);
            for k in 0..3 {
                let n = c.nbr[t][k];
                if n != NONE {
                    assert!(c.nbr[n as usize].contains(&(t as u32)));
                }
            }
        }
    }

    #[test]
    fn grid_points_and_constraint_recovery() {
        let mut c = Cdt::new(Vec2::new(0.0, 0.0), Vec2::new(4.0, 4.0));
        let mut ids = Vec::new();
        for i in 0..5 {
            for j in 0..5 {
                let h = c.hint();
                ids.push(c.insert(Vec2::new(i as f64, j as f64), h).unwrap());
            }
        }
        check_mesh(&c);
        assert!(c.insert_segment(ids[0], ids[24]).is_err());
        c.insert_segment(ids[1], ids[22]).unwrap();
        check_mesh(&c);
        assert!(c.find_edge(ids[1], ids[22]).is_some());
        let (t, k) = c.find_edge(ids[1], ids[22]).unwrap();
        assert!(c.fixed[t as usize][k]);
    }

    #[test]
    fn far_outside_point_is_blocked() {
        let mut c = Cdt::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
        for q in [
            Vec2::new(0.2, 0.2),
            Vec2::new(0.8, 0.3),
            Vec2::new(0.5, 0.9),
        ] {
            let h = c.hint();
            c.insert(q, h).unwrap();
        }
        let far = Vec2::new(1e308, 1e308);
        assert_eq!(c.locate(c.hint(), far), Located::Blocked);
        assert!(c.insert(far, c.hint()).is_err());
        check_mesh(&c);
    }
}
