//! Exact shape evaluation for a freeform truth document: B-spline walls
//! trimmed between levels, B-spline floors within a wall rim, and flat caps.
//!
//! Walls and floors are meshed to a fine sag and measured as that mesh; caps are
//! flat, so they are measured exactly against their rim segments. The semantics
//! and construction follow the step-conformance truth evaluator (see
//! `docs/tech-selection.md`, TS-24).

use nalgebra::Point3;
use serde::Deserialize;

const SAG: f64 = 0.0005;
const LONGEST: f64 = 1.0;
const SAMPLE_AROUND: usize = 256;

type P3 = [f64; 3];

#[derive(Debug, Deserialize)]
struct FreeformFile {
    surfaces: Vec<Surface>,
    #[serde(default)]
    graphs: Vec<Graph>,
    bands: Vec<Band>,
    #[serde(default)]
    floors: Vec<Floor>,
    #[serde(default)]
    caps: Vec<CapFile>,
}

#[derive(Debug, Deserialize)]
struct Surface {
    degree: [usize; 2],
    u_knots: Vec<f64>,
    v_knots: Vec<f64>,
    points: Vec<Vec<[f64; 3]>>,
}

#[derive(Debug, Deserialize)]
struct Graph {
    surface: usize,
    x: [f64; 2],
    y: [f64; 2],
}

#[derive(Debug, Deserialize)]
struct Band {
    surface: usize,
    from: Level,
    to: Level,
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Level {
    Plane(f64),
    Graph(usize),
}

#[derive(Debug, Deserialize)]
struct Floor {
    graph: usize,
    within: usize,
    center: [f64; 2],
}

#[derive(Debug, Deserialize)]
struct CapFile {
    z: f64,
    rims: Vec<Rim>,
}

#[derive(Debug, Deserialize)]
struct Rim {
    band: usize,
    end: End,
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
enum End {
    From,
    To,
}

#[derive(Debug)]
struct Cap {
    z: f64,
    tree: SegTree,
    y_bins: Vec<Vec<usize>>,
    bin_h: f64,
    lo: [f64; 2],
    hi: [f64; 2],
}

impl Cap {
    fn new(z: f64, segments: Vec<([f64; 2], [f64; 2])>) -> Self {
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        for &(a, b) in &segments {
            for p in [a, b] {
                lo[0] = lo[0].min(p[0]);
                lo[1] = lo[1].min(p[1]);
                hi[0] = hi[0].max(p[0]);
                hi[1] = hi[1].max(p[1]);
            }
        }
        let n_bins = if segments.is_empty() {
            0
        } else {
            ((segments.len() as f64).sqrt().ceil() as usize).clamp(8, 256)
        };
        let span_y = hi[1] - lo[1];
        let bin_h = if n_bins == 0 || span_y.is_nan() || span_y <= 0.0 {
            1.0
        } else {
            span_y / n_bins as f64
        };
        let mut y_bins = vec![Vec::new(); n_bins];
        if n_bins > 0 {
            for (k, &(a, b)) in segments.iter().enumerate() {
                let y0 = a[1].min(b[1]);
                let y1 = a[1].max(b[1]);
                let j0 = (((y0 - lo[1]) / bin_h).floor() as isize).clamp(0, n_bins as isize - 1)
                    as usize;
                let j1 = (((y1 - lo[1]) / bin_h).floor() as isize).clamp(0, n_bins as isize - 1)
                    as usize;
                for bin in &mut y_bins[j0..=j1] {
                    bin.push(k);
                }
            }
        }
        Cap {
            z,
            tree: SegTree::build(segments),
            y_bins,
            bin_h,
            lo,
            hi,
        }
    }

    fn distance(&self, p: P3) -> f64 {
        let dz = (p[2] - self.z).abs();
        let q = [p[0], p[1]];
        if self.inside(q) {
            return dz;
        }
        let best = self.tree.nearest(q);
        if !best.is_finite() {
            return f64::INFINITY;
        }
        (best * best + dz * dz).sqrt()
    }

    fn inside(&self, q: [f64; 2]) -> bool {
        if self.y_bins.is_empty()
            || q[0] < self.lo[0]
            || q[0] > self.hi[0]
            || q[1] < self.lo[1]
            || q[1] > self.hi[1]
        {
            return false;
        }
        let bin = (((q[1] - self.lo[1]) / self.bin_h).floor() as usize).min(self.y_bins.len() - 1);
        let mut inside = false;
        for &k in &self.y_bins[bin] {
            let (a, b) = self.tree.segments[k];
            if (a[1] > q[1]) != (b[1] > q[1]) {
                let x = a[0] + (q[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
                if q[0] < x {
                    inside = !inside;
                }
            }
        }
        inside
    }

    fn samples(&self, out: &mut Vec<Point3<f64>>) {
        let width = self.hi[0] - self.lo[0];
        let height = self.hi[1] - self.lo[1];
        if !width.is_finite() || !height.is_finite() || self.tree.segments.is_empty() {
            return;
        }
        let spacing = width.max(height).max(1e-9) / SAMPLE_AROUND as f64;
        for &(a, b) in &self.tree.segments {
            let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
            let along = ((len / spacing).ceil() as usize).max(8);
            for i in 0..=along {
                let t = i as f64 / along as f64;
                let q = lerp2(a, b, t);
                out.push(Point3::new(q[0], q[1], self.z));
            }
        }
        let nx = ((width / spacing).ceil() as usize).max(1);
        let ny = ((height / spacing).ceil() as usize).max(1);
        for i in 0..nx {
            for j in 0..ny {
                let q = [
                    self.lo[0] + spacing * (i as f64 + 0.5),
                    self.lo[1] + spacing * (j as f64 + 0.5),
                ];
                if self.inside(q) {
                    out.push(Point3::new(q[0], q[1], self.z));
                }
            }
        }
    }
}

#[derive(Debug)]
struct SegTree {
    segments: Vec<([f64; 2], [f64; 2])>,
    order: Vec<usize>,
    nodes: Vec<SegNode>,
}

#[derive(Debug)]
struct SegNode {
    lo: [f64; 2],
    hi: [f64; 2],
    start: usize,
    count: usize,
    left: Option<usize>,
    right: Option<usize>,
}

impl SegTree {
    fn build(segments: Vec<([f64; 2], [f64; 2])>) -> Self {
        let mut tree = SegTree {
            order: (0..segments.len()).collect(),
            segments,
            nodes: Vec::new(),
        };
        if !tree.order.is_empty() {
            let n = tree.order.len();
            tree.build_node(0, n);
        }
        tree
    }

    fn seg_bounds(&self, idx: usize) -> ([f64; 2], [f64; 2]) {
        let (a, b) = self.segments[idx];
        (
            [a[0].min(b[0]), a[1].min(b[1])],
            [a[0].max(b[0]), a[1].max(b[1])],
        )
    }

    fn build_node(&mut self, start: usize, end: usize) -> usize {
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        for &idx in &self.order[start..end] {
            let (slo, shi) = self.seg_bounds(idx);
            lo[0] = lo[0].min(slo[0]);
            lo[1] = lo[1].min(slo[1]);
            hi[0] = hi[0].max(shi[0]);
            hi[1] = hi[1].max(shi[1]);
        }
        let node_idx = self.nodes.len();
        self.nodes.push(SegNode {
            lo,
            hi,
            start,
            count: end - start,
            left: None,
            right: None,
        });
        if end - start <= 8 {
            return node_idx;
        }
        let axis = if hi[0] - lo[0] >= hi[1] - lo[1] { 0 } else { 1 };
        let mut slice: Vec<usize> = self.order[start..end].to_vec();
        slice.sort_by(|&a, &b| {
            let ca = (self.segments[a].0[axis] + self.segments[a].1[axis]) * 0.5;
            let cb = (self.segments[b].0[axis] + self.segments[b].1[axis]) * 0.5;
            ca.total_cmp(&cb).then(a.cmp(&b))
        });
        self.order[start..end].copy_from_slice(&slice);
        let mid = start + (end - start) / 2;
        let left = self.build_node(start, mid);
        let right = self.build_node(mid, end);
        self.nodes[node_idx].left = Some(left);
        self.nodes[node_idx].right = Some(right);
        node_idx
    }

    fn nearest(&self, q: [f64; 2]) -> f64 {
        if self.nodes.is_empty() {
            return f64::INFINITY;
        }
        let bound = |node: &SegNode| box_distance2(q, node.lo, node.hi);
        let mut best = f64::INFINITY;
        let mut stack = vec![(0usize, bound(&self.nodes[0]))];
        while let Some((idx, lb)) = stack.pop() {
            if lb >= best {
                continue;
            }
            let node = &self.nodes[idx];
            if let (Some(left), Some(right)) = (node.left, node.right) {
                let dl = bound(&self.nodes[left]);
                let dr = bound(&self.nodes[right]);
                if dl <= dr {
                    if dr < best {
                        stack.push((right, dr));
                    }
                    if dl < best {
                        stack.push((left, dl));
                    }
                } else {
                    if dl < best {
                        stack.push((left, dl));
                    }
                    if dr < best {
                        stack.push((right, dr));
                    }
                }
            } else {
                for k in node.start..node.start + node.count {
                    let &(a, b) = &self.segments[self.order[k]];
                    let d = point_segment_distance2(q, a, b);
                    if d < best {
                        best = d;
                    }
                }
            }
        }
        best
    }
}

fn box_distance2(q: [f64; 2], lo: [f64; 2], hi: [f64; 2]) -> f64 {
    let dx = if q[0] < lo[0] {
        lo[0] - q[0]
    } else if q[0] > hi[0] {
        q[0] - hi[0]
    } else {
        0.0
    };
    let dy = if q[1] < lo[1] {
        lo[1] - q[1]
    } else if q[1] > hi[1] {
        q[1] - hi[1]
    } else {
        0.0
    };
    dx * dx + dy * dy
}

fn point_segment_distance2(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len2 = dx * dx + dy * dy;
    if len2 <= 1e-30 {
        return ((p[0] - a[0]).powi(2) + (p[1] - a[1]).powi(2)).sqrt();
    }
    let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0);
    let x = a[0] + t * dx;
    let y = a[1] + t * dy;
    ((p[0] - x).powi(2) + (p[1] - y).powi(2)).sqrt()
}

/// A freeform part ready to measure: walls and floors as one fine triangle mesh,
/// and flat caps.
#[derive(Debug)]
pub(crate) struct Freeform {
    vertices: Vec<P3>,
    triangles: Vec<[u32; 3]>,
    caps: Vec<Cap>,
}

impl<'de> Deserialize<'de> for Freeform {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        let file = FreeformFile::deserialize(deserializer)?;
        Freeform::build(file).map_err(serde::de::Error::custom)
    }
}

impl Freeform {
    fn build(f: FreeformFile) -> Result<Self, String> {
        for (i, s) in f.surfaces.iter().enumerate() {
            s.validate().map_err(|e| format!("surface {i}: {e}"))?;
        }
        for band in &f.bands {
            if band.surface >= f.surfaces.len() {
                return Err(format!("band surface {} out of range", band.surface));
            }
            if let Level::Graph(g) = band.from {
                check_graph(&f, g)?;
            }
            if let Level::Graph(g) = band.to {
                check_graph(&f, g)?;
            }
        }
        let mut grids = Vec::new();
        let mut walls: Vec<Vec<Vec<P3>>> = Vec::new();
        for band in &f.bands {
            let column = |u: f64, rows: usize| f.column(band, u, rows);
            let (u0, u1) = f.surfaces[band.surface].u_range();
            let rows = rows(&column, u0, u1);
            let columns = columns(&|u| column(u, rows), u0, u1);
            grids.push(columns.clone());
            walls.push(columns);
        }
        for floor in &f.floors {
            if floor.within >= walls.len() {
                return Err(format!("floor within band {} out of range", floor.within));
            }
            check_graph(&f, floor.graph)?;
            let rim = &walls[floor.within];
            let graph = &f.graphs[floor.graph];
            let center = [floor.center[0], floor.center[1]];
            check_seen_whole(rim, center)?;
            let band = &f.bands[floor.within];
            let (u0, u1) = f.surfaces[band.surface].u_range();
            let column = |u: f64, rows: usize| {
                let edge = f.column(band, u, 1)[0];
                (0..=rows)
                    .map(|j| {
                        let t = j as f64 / rows as f64;
                        let q = lerp2(center, [edge[0], edge[1]], t);
                        let z = f.height(graph, q);
                        [q[0], q[1], z]
                    })
                    .collect()
            };
            let rows = rows(&column, u0, u1);
            grids.push(columns(&|u| column(u, rows), u0, u1));
        }
        let mut caps = Vec::new();
        for cap in &f.caps {
            let mut segments = Vec::new();
            for rim in &cap.rims {
                let Some(wall) = walls.get(rim.band) else {
                    return Err(format!("cap rim band {} out of range", rim.band));
                };
                let ring: Vec<[f64; 2]> = wall
                    .iter()
                    .map(|c| match rim.end {
                        End::From => c[0],
                        End::To => c[c.len() - 1],
                    })
                    .map(|p| [p[0], p[1]])
                    .collect();
                for w in ring.windows(2) {
                    if w[0] != w[1] {
                        segments.push((w[0], w[1]));
                    }
                }
            }
            caps.push(Cap::new(cap.z, segments));
        }
        let mut vertices = Vec::new();
        let mut triangles = Vec::new();
        for grid in &grids {
            mesh_grid(grid, &mut vertices, &mut triangles);
        }
        Ok(Freeform {
            vertices,
            triangles,
            caps,
        })
    }

    pub(crate) fn mesh(&self) -> (&[P3], &[[u32; 3]]) {
        (&self.vertices, &self.triangles)
    }

    pub(crate) fn cap_distance(&self, p: P3) -> f64 {
        self.caps
            .iter()
            .map(|cap| cap.distance(p))
            .fold(f64::INFINITY, f64::min)
    }

    pub(crate) fn samples(&self, out: &mut Vec<Point3<f64>>) {
        for v in &self.vertices {
            out.push(Point3::new(v[0], v[1], v[2]));
        }
        for cap in &self.caps {
            cap.samples(out);
        }
    }
}

fn check_graph(f: &FreeformFile, graph: usize) -> Result<(), String> {
    let Some(g) = f.graphs.get(graph) else {
        return Err(format!("graph {graph} out of range"));
    };
    if g.surface >= f.surfaces.len() {
        return Err(format!("graph {graph} surface {} out of range", g.surface));
    }
    Ok(())
}

impl FreeformFile {
    fn column(&self, band: &Band, u: f64, rows: usize) -> Vec<P3> {
        let s = &self.surfaces[band.surface];
        let from = self.crossing(s, u, band.from);
        let to = self.crossing(s, u, band.to);
        (0..=rows)
            .map(|j| {
                let v = from + (to - from) * j as f64 / rows as f64;
                s.at(u, v)
            })
            .collect()
    }

    fn crossing(&self, s: &Surface, u: f64, level: Level) -> f64 {
        let above = |v: f64| {
            let p = s.at(u, v);
            p[2] - self.level(level, [p[0], p[1]])
        };
        let (mut lo, mut hi) = s.v_range();
        let below = above(lo) < 0.0;
        for _ in 0..64 {
            let mid = 0.5 * (lo + hi);
            if (above(mid) < 0.0) == below {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }

    fn level(&self, level: Level, q: [f64; 2]) -> f64 {
        match level {
            Level::Plane(z) => z,
            Level::Graph(g) => self.height(&self.graphs[g], q),
        }
    }

    fn height(&self, graph: &Graph, q: [f64; 2]) -> f64 {
        let s = &self.surfaces[graph.surface];
        let along = |x: f64, [a, b]: [f64; 2], (lo, hi): (f64, f64)| {
            lo + (hi - lo) * ((x - a) / (b - a)).clamp(0.0, 1.0)
        };
        let u = along(q[0], graph.x, s.u_range());
        let v = along(q[1], graph.y, s.v_range());
        s.at(u, v)[2]
    }
}

impl Surface {
    fn validate(&self) -> Result<(), String> {
        let [pu, pv] = self.degree;
        if pu == 0 || pu > 3 || pv == 0 || pv > 3 {
            return Err(format!("unsupported degree {:?}", self.degree));
        }
        let nu = self
            .u_knots
            .len()
            .checked_sub(pu + 1)
            .ok_or("too few u knots")?;
        let nv = self
            .v_knots
            .len()
            .checked_sub(pv + 1)
            .ok_or("too few v knots")?;
        if self.u_knots.len() < 2 * pu + 2 || self.v_knots.len() < 2 * pv + 2 {
            return Err("knot vector too short".into());
        }
        if self.points.len() != nu || self.points.iter().any(|row| row.len() != nv) {
            return Err("control grid does not match the knots".into());
        }
        Ok(())
    }

    fn at(&self, u: f64, v: f64) -> P3 {
        let (i, nu) = basis(&self.u_knots, self.degree[0], u);
        let (j, nv) = basis(&self.v_knots, self.degree[1], v);
        let mut p = [0.0; 3];
        for (a, wu) in nu.iter().enumerate().take(self.degree[0] + 1) {
            for (b, wv) in nv.iter().enumerate().take(self.degree[1] + 1) {
                let w = wu * wv;
                let c = self.points[i - self.degree[0] + a][j - self.degree[1] + b];
                p[0] += w * c[0];
                p[1] += w * c[1];
                p[2] += w * c[2];
            }
        }
        p
    }

    fn u_range(&self) -> (f64, f64) {
        (self.u_knots[0], self.u_knots[self.u_knots.len() - 1])
    }

    fn v_range(&self) -> (f64, f64) {
        (self.v_knots[0], self.v_knots[self.v_knots.len() - 1])
    }
}

fn basis(knots: &[f64], p: usize, u: f64) -> (usize, [f64; 4]) {
    let n = knots.len() - p - 1;
    let u = u.clamp(knots[p], knots[n]);
    let k = (knots.partition_point(|&k| k <= u) - 1).clamp(p, n - 1);
    let k = (p..=k)
        .rev()
        .find(|&k| knots[k] < knots[k + 1])
        .unwrap_or(p);
    let mut out = [0.0; 4];
    let mut left = [0.0; 4];
    let mut right = [0.0; 4];
    out[0] = 1.0;
    for j in 1..=p {
        left[j] = u - knots[k + 1 - j];
        right[j] = knots[k + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            let t = out[r] / (right[r + 1] + left[j - r]);
            out[r] = saved + right[r + 1] * t;
            saved = left[j - r] * t;
        }
        out[j] = saved;
    }
    (k, out)
}

fn dist3(a: P3, b: P3) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

fn mid3(a: P3, b: P3) -> P3 {
    [
        0.5 * (a[0] + b[0]),
        0.5 * (a[1] + b[1]),
        0.5 * (a[2] + b[2]),
    ]
}

fn cross_len2(a: P3, b: P3, c: P3) -> f64 {
    let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let x = u[1] * v[2] - u[2] * v[1];
    let y = u[2] * v[0] - u[0] * v[2];
    let z = u[0] * v[1] - u[1] * v[0];
    x * x + y * y + z * z
}

fn lerp2(a: [f64; 2], b: [f64; 2], t: f64) -> [f64; 2] {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
}

fn too_coarse(a: P3, mid: P3, b: P3) -> bool {
    dist3(mid, mid3(a, b)) > SAG || dist3(a, b) > LONGEST
}

fn rows(column: &dyn Fn(f64, usize) -> Vec<P3>, u0: f64, u1: f64) -> usize {
    let mut rows = 4;
    while rows < 1 << 14 {
        let fine = (0..256).any(|i| {
            let u = u0 + (u1 - u0) * (i as f64 + 0.5) / 256.0;
            let c = column(u, rows * 2);
            c.windows(3)
                .step_by(2)
                .any(|w| too_coarse(w[0], w[1], w[2]))
        });
        if !fine {
            return rows;
        }
        rows *= 2;
    }
    rows
}

fn columns(column: &dyn Fn(f64) -> Vec<P3>, u0: f64, u1: f64) -> Vec<Vec<P3>> {
    fn between(
        column: &dyn Fn(f64) -> Vec<P3>,
        (ua, a): (f64, &[P3]),
        (ub, b): (f64, &[P3]),
        depth: usize,
        out: &mut Vec<Vec<P3>>,
    ) {
        let um = 0.5 * (ua + ub);
        let mid = column(um);
        if depth < 30
            && a.iter()
                .zip(&mid)
                .zip(b)
                .any(|((&a, &m), &b)| too_coarse(a, m, b))
        {
            between(column, (ua, a), (um, &mid), depth + 1, out);
            out.push(mid.clone());
            between(column, (um, &mid), (ub, b), depth + 1, out);
        }
    }
    const START: usize = 256;
    let mut out = vec![column(u0)];
    for i in 1..=START {
        let u = u0 + (u1 - u0) * i as f64 / START as f64;
        let next = column(u);
        let ua = u0 + (u1 - u0) * (i - 1) as f64 / START as f64;
        let last = out[out.len() - 1].clone();
        between(column, (ua, &last), (u, &next), 0, &mut out);
        out.push(next);
    }
    out
}

fn mesh_grid(grid: &[Vec<P3>], vertices: &mut Vec<P3>, triangles: &mut Vec<[u32; 3]>) {
    if grid.is_empty() || grid[0].is_empty() {
        return;
    }
    let rows = grid[0].len();
    let first = vertices.len() as u32;
    vertices.extend(grid.iter().flatten().copied());
    let at = |i: usize, j: usize| first + (i * rows + j) as u32;
    for i in 0..grid.len() - 1 {
        for j in 0..rows - 1 {
            for t in [
                [at(i, j), at(i + 1, j), at(i + 1, j + 1)],
                [at(i, j), at(i + 1, j + 1), at(i, j + 1)],
            ] {
                let [a, b, c] = t.map(|k| vertices[k as usize]);
                if cross_len2(a, b, c) > 0.0 {
                    triangles.push(t);
                }
            }
        }
    }
}

fn check_seen_whole(rim: &[Vec<P3>], center: [f64; 2]) -> Result<(), String> {
    let mut turned = 0.0;
    for w in rim.windows(2) {
        let a = [w[0][0][0] - center[0], w[0][0][1] - center[1]];
        let b = [w[1][0][0] - center[0], w[1][0][1] - center[1]];
        let step = (a[0] * b[1] - a[1] * b[0]).atan2(a[0] * b[0] + a[1] * b[1]);
        if step * turned < 0.0 {
            return Err(format!("a floor rim turns back as seen from {center:?}"));
        }
        turned += step;
    }
    if (turned.abs() - std::f64::consts::TAU).abs() > 1e-6 {
        return Err(format!(
            "a floor rim goes {turned} radians round {center:?}, not once"
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat_band() -> FreeformFile {
        let ring = [
            [-2.0, -2.0],
            [2.0, -2.0],
            [2.0, 2.0],
            [-2.0, 2.0],
            [-2.0, -2.0],
        ];
        let points = ring
            .iter()
            .map(|p| vec![[p[0], p[1], -1.0], [p[0], p[1], 11.0]])
            .collect();
        FreeformFile {
            surfaces: vec![Surface {
                degree: [1, 1],
                u_knots: vec![0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0],
                v_knots: vec![0.0, 0.0, 1.0, 1.0],
                points,
            }],
            graphs: vec![],
            bands: vec![Band {
                surface: 0,
                from: Level::Plane(0.0),
                to: Level::Plane(10.0),
            }],
            floors: vec![],
            caps: vec![
                CapFile {
                    z: 0.0,
                    rims: vec![Rim {
                        band: 0,
                        end: End::From,
                    }],
                },
                CapFile {
                    z: 10.0,
                    rims: vec![Rim {
                        band: 0,
                        end: End::To,
                    }],
                },
            ],
        }
    }

    #[test]
    fn flat_band_builds_a_mesh_and_caps() {
        let f = Freeform::build(flat_band()).unwrap();
        assert!(!f.vertices.is_empty());
        assert!(!f.triangles.is_empty());
        for v in &f.vertices {
            assert!((-2.0 - 1e-9..=2.0 + 1e-9).contains(&v[0]));
            assert!((-2.0 - 1e-9..=2.0 + 1e-9).contains(&v[1]));
            assert!((-1e-9..=10.0 + 1e-9).contains(&v[2]));
        }
        let d = f.cap_distance([0.0, 0.0, 0.0]);
        assert!(d < 1e-9, "d={d}");
        let d = f.cap_distance([0.0, 0.0, 11.0]);
        assert!((d - 1.0).abs() < 1e-9, "d={d}");
        let d = f.cap_distance([3.0, 0.0, 0.0]);
        assert!((d - 1.0).abs() < 1e-9, "d={d}");
        let mut samples = Vec::new();
        f.samples(&mut samples);
        assert!(
            samples
                .iter()
                .any(|p| p.z == 0.0 && p.x.abs() < 1.0 && p.y > 0.0)
        );
    }

    #[test]
    fn invalid_degree_is_rejected() {
        let mut file = flat_band();
        file.surfaces[0].degree = [4, 1];
        let err = Freeform::build(file).unwrap_err();
        assert!(err.contains("degree"));
    }
}
