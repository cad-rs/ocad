//! Shared edge sampling and boundary sample state for a tessellation run.
//!
//! Edges are sampled once into a parameter table; the [`Sampling`] value
//! builds the shared samples and global vertex pool, refines edges against
//! their incident faces, and keeps the parameter-plane projection cache for
//! boundary uncrossing and face meshing.

use std::collections::BTreeMap;

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_topo::{EdgeId, FaceId, Sense, VertexId};

use crate::cancel::CancelToken;
use crate::edge_sampler::EdgeSampler;
use crate::face::{EdgeSamples, UvCache};
use crate::mapping::{SurfaceEval, pcurve_uv};
use crate::predicates::Vec2;
use crate::{EdgeClass, EdgePolyline, TessError, TessellationParams, to_array};

/// Global vertex positions of the B-rep mesh.
#[derive(Debug, Clone)]
pub(crate) struct VertexPool {
    pub(crate) points: Vec<Point3<f64>>,
}

impl VertexPool {
    fn new() -> Self {
        Self { points: Vec::new() }
    }

    pub(crate) fn add(&mut self, p: Point3<f64>) -> u32 {
        let id = self.points.len() as u32;
        self.points.push(p);
        id
    }
}

const SMOOTH_NORMAL_TOLERANCE: f64 = 1e-6;

fn outward_normal_at(body: &Body, face: FaceId, p: Point3<f64>) -> Option<Vector3<f64>> {
    let geometry = body.face(face).ok()?;
    let eval = SurfaceEval::new(&geometry.surface);
    let (u, v) = eval.project(p, None).ok()?;
    let n = body.face_outward_normal(face, eval.normal(u, v).ok()?);
    let norm = n.norm();
    if !(n.x.is_finite() && n.y.is_finite() && n.z.is_finite()) || norm <= 1e-14 {
        return None;
    }
    Some(n / norm)
}

pub(crate) fn classify_edge(body: &Body, edge_id: EdgeId, uses: &[FaceId]) -> EdgeClass {
    let Ok(geometry) = body.edge(edge_id) else {
        return EdgeClass::Boundary;
    };
    if geometry.degenerated {
        return EdgeClass::Smooth;
    }
    let mut distinct: Vec<FaceId> = Vec::new();
    for &face in uses {
        if !distinct.contains(&face) {
            distinct.push(face);
        }
    }
    if distinct.len() == 1 && uses.len() >= 2 {
        return EdgeClass::Seam;
    }
    if distinct.len() <= 1 {
        return EdgeClass::Boundary;
    }
    if distinct.len() != 2 || uses.len() != 2 {
        return EdgeClass::Sharp;
    }
    let (t0, t1) = geometry.range;
    for &fraction in &[0.25, 0.5, 0.75] {
        let t = t0 + (t1 - t0) * fraction;
        let Ok(p) = geometry.curve.point(t) else {
            return EdgeClass::Sharp;
        };
        let Some(n0) = outward_normal_at(body, distinct[0], p) else {
            return EdgeClass::Sharp;
        };
        let Some(n1) = outward_normal_at(body, distinct[1], p) else {
            return EdgeClass::Sharp;
        };
        if n0.cross(&n1).norm() > SMOOTH_NORMAL_TOLERANCE || n0.dot(&n1) <= 0.0 {
            return EdgeClass::Sharp;
        }
    }
    EdgeClass::Smooth
}

fn same_edge_parameter(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-12 * (1.0 + a.abs() + b.abs())
}

/// Every face use of every edge, in topology face/loop/use order.
pub(crate) fn edge_face_uses(body: &Body) -> Vec<Vec<(FaceId, Sense)>> {
    let edge_count = body.topo().len_edges();
    let face_count = body.topo().len_faces();
    let mut uses: Vec<Vec<(FaceId, Sense)>> = vec![Vec::new(); edge_count];
    for fi in 0..face_count {
        let face = FaceId(fi as u32);
        for lp in body.topo().face_loops(face).unwrap_or(&[]) {
            for use_ in &lp.uses {
                if let Some(list) = uses.get_mut(use_.edge.0 as usize) {
                    list.push((face, use_.sense));
                }
            }
        }
    }
    uses
}

/// One tessellation run's shared edge sampling: the authoritative parameter
/// table, the samples derived from it, and the vertex pool the faces add
/// their interior nodes to. Every incident face consumes the same samples,
/// so adjacent faces stay conformal by construction.
pub(crate) struct Sampling {
    /// Curve parameters per non-degenerated edge, ascending.
    pub(crate) parameters: Vec<Vec<f64>>,
    /// Samples built from `parameters`, one entry per edge.
    pub(crate) samples: Vec<EdgeSamples>,
    /// Global vertices: body vertices, then edge samples, then face nodes.
    pub(crate) pool: VertexPool,
    /// Global vertex of every topology vertex.
    vertex_gids: Vec<u32>,
    /// Faces using each edge, once per loop use.
    edge_uses: Vec<Vec<FaceId>>,
    /// Cached parameter-plane projections of boundary samples.
    pub(crate) uv_cache: UvCache,
}

impl Sampling {
    /// Runs the shared sampling pipeline: sample, uncross shared chords, and
    /// drop unresolved high-tolerance edge samples.
    pub(crate) fn prepare(
        body: &Body,
        params: &TessellationParams,
        edge_parameters: Option<Vec<Vec<f64>>>,
        cancel: &CancelToken,
    ) -> Result<Self, TessError> {
        crate::validate(params)?;
        cancel.check()?;
        let mut sampling = match edge_parameters {
            Some(parameters) => Self::from_parameters(body, parameters, cancel)?,
            None => Self::new(body, params, cancel)?,
        };
        crate::uncross::refine_shared_samples(body, &mut sampling, cancel)?;
        drop_unresolved_samples(body, &mut sampling, params, cancel)?;
        Ok(sampling)
    }

    pub(crate) fn new(
        body: &Body,
        params: &TessellationParams,
        cancel: &CancelToken,
    ) -> Result<Self, TessError> {
        cancel.check()?;
        let sampler = EdgeSampler::new(body, params)?;
        let parameters = sampler.sample_all(cancel)?;
        Self::from_parameters(body, parameters, cancel)
    }

    pub(crate) fn from_parameters(
        body: &Body,
        parameters: Vec<Vec<f64>>,
        cancel: &CancelToken,
    ) -> Result<Self, TessError> {
        cancel.check()?;
        let vertex_count = body.topo().len_vertices();
        let edge_count = body.topo().len_edges();
        if parameters.len() != edge_count {
            return Err(TessError::InvalidParameter("edge parameter table"));
        }
        for (i, ts) in parameters.iter().enumerate() {
            let geometry = body
                .edge(EdgeId(i as u32))
                .map_err(|_| TessError::Missing)?;
            if geometry.degenerated {
                continue;
            }
            if ts.len() < 2
                || !ts.iter().all(|t| t.is_finite())
                || ts.windows(2).any(|w| w[0] > w[1])
            {
                return Err(TessError::InvalidParameter("edge parameter table"));
            }
        }
        let mut pool = VertexPool::new();
        let mut vertex_gids = Vec::with_capacity(vertex_count);
        for i in 0..vertex_count {
            let p = body
                .point(VertexId(i as u32))
                .map_err(|_| TessError::Missing)?;
            vertex_gids.push(pool.add(p));
        }
        let edge_uses: Vec<Vec<FaceId>> = edge_face_uses(body)
            .into_iter()
            .map(|uses| uses.into_iter().map(|(face, _)| face).collect())
            .collect();
        let mut sampling = Self {
            parameters,
            samples: Vec::with_capacity(edge_count),
            pool,
            vertex_gids,
            edge_uses,
            uv_cache: UvCache::default(),
        };
        for i in 0..edge_count {
            cancel.check()?;
            sampling.build_edge(body, i, cancel)?;
        }
        Ok(sampling)
    }

    /// Rebuilds edge `i`'s samples from the parameter table, keeping the
    /// global vertex of every sample the table already had.
    fn build_edge(&mut self, body: &Body, i: usize, cancel: &CancelToken) -> Result<(), TessError> {
        cancel.check()?;
        let edge_id = EdgeId(i as u32);
        let geometry = body.edge(edge_id).map_err(|_| TessError::Missing)?;
        let start_v = body.topo().edge_start(edge_id).ok_or(TessError::Missing)?;
        let end_v = body.topo().edge_end(edge_id).ok_or(TessError::Missing)?;
        let start_gid = self
            .vertex_gids
            .get(start_v.0 as usize)
            .copied()
            .ok_or(TessError::Missing)?;
        let end_gid = self
            .vertex_gids
            .get(end_v.0 as usize)
            .copied()
            .ok_or(TessError::Missing)?;
        if geometry.degenerated {
            if self.samples.len() <= i {
                self.samples.push(EdgeSamples {
                    parameters: vec![0.0],
                    gids: vec![start_gid],
                });
            } else {
                self.samples[i] = EdgeSamples {
                    parameters: vec![0.0],
                    gids: vec![start_gid],
                };
            }
            return Ok(());
        }
        let old = self.samples.get(i);
        let old = old.map(|s| (s.parameters.as_slice(), s.gids.as_slice()));
        let mut old_at = 0usize;
        let ts = self.parameters[i].clone();
        let n = ts.len();
        let mut gids = Vec::with_capacity(n);
        for (k, &t) in ts.iter().enumerate() {
            let gid = if n >= 2 && k == 0 {
                start_gid
            } else if n >= 2 && k == n - 1 {
                end_gid
            } else {
                let mut kept = None;
                if let Some((old_ts, old_gids)) = old {
                    while old_at < old_ts.len() && old_ts[old_at] < t {
                        old_at += 1;
                    }
                    if old_at < old_ts.len() && old_ts[old_at] == t {
                        kept = Some(old_gids[old_at]);
                        old_at += 1;
                    }
                }
                match kept {
                    Some(g) => g,
                    None => {
                        let p = geometry.curve.point(t).map_err(|_| TessError::Evaluation)?;
                        self.pool.add(p)
                    }
                }
            };
            gids.push(gid);
        }
        if self.samples.len() <= i {
            self.samples.push(EdgeSamples {
                parameters: ts,
                gids,
            });
        } else {
            self.samples[i] = EdgeSamples {
                parameters: ts,
                gids,
            };
        }
        Ok(())
    }

    /// Inserts refined chord midpoints into the parameter table and rebuilds
    /// the touched edges' samples. Returns false when nothing changed.
    pub(crate) fn insert_refinements(
        &mut self,
        body: &Body,
        insertions: &[(usize, f64)],
        cancel: &CancelToken,
    ) -> Result<bool, TessError> {
        let mut by_edge: BTreeMap<usize, Vec<f64>> = BTreeMap::new();
        for (edge, t) in insertions {
            by_edge.entry(*edge).or_default().push(*t);
        }
        let mut touched: Vec<usize> = Vec::new();
        for (edge, mut mids) in by_edge {
            mids.sort_by(f64::total_cmp);
            let Some(ts) = self.parameters.get_mut(edge) else {
                continue;
            };
            let mut changed = false;
            for t in mids {
                let pos = ts.partition_point(|&x| x < t);
                if pos < ts.len() && same_edge_parameter(ts[pos], t) {
                    continue;
                }
                if pos > 0 && same_edge_parameter(ts[pos - 1], t) {
                    continue;
                }
                ts.insert(pos, t);
                changed = true;
            }
            if changed {
                touched.push(edge);
            }
        }
        let added = !touched.is_empty();
        for edge in touched {
            self.build_edge(body, edge, cancel)?;
        }
        Ok(added)
    }

    /// The edge polylines of the final mesh.
    pub(crate) fn polylines(
        &self,
        body: &Body,
        cancel: &CancelToken,
    ) -> Result<Vec<EdgePolyline>, TessError> {
        let mut edges = Vec::with_capacity(self.samples.len());
        for (i, samples) in self.samples.iter().enumerate() {
            cancel.check()?;
            let edge_id = EdgeId(i as u32);
            let points = samples
                .gids
                .iter()
                .map(|&g| {
                    self.pool
                        .points
                        .get(g as usize)
                        .map(|&p| to_array(p))
                        .ok_or(TessError::Missing)
                })
                .collect::<Result<Vec<_>, _>>()?;
            let uses = self.edge_uses.get(i).map(|v| &v[..]).unwrap_or(&[]);
            edges.push(EdgePolyline {
                edge: edge_id,
                points,
                class: classify_edge(body, edge_id, uses),
            });
        }
        Ok(edges)
    }
}

/// Drops the interior samples of an imported edge with a local tolerance
/// that one of its faces sees at the same parameter-plane point as a
/// neighbour sample: the edge misses that face by up to its tolerance, and
/// where it runs past a pole a stretch of it projects to one point. Both
/// faces then share every chord, and the repeated image cannot tear a
/// boundary. The endpoints always stay.
pub(crate) fn drop_unresolved_samples(
    body: &Body,
    sampling: &mut Sampling,
    params: &TessellationParams,
    cancel: &CancelToken,
) -> Result<(), TessError> {
    let uses = edge_face_uses(body);
    for (i, uses_for_edge) in uses.iter().enumerate() {
        cancel.check()?;
        let edge_id = EdgeId(i as u32);
        let geometry = body.edge(edge_id).map_err(|_| TessError::Missing)?;
        if geometry.degenerated || geometry.tolerance <= params.linear_deflection {
            continue;
        }
        let ts = sampling.parameters[i].clone();
        if ts.len() < 3 {
            continue;
        }
        let mut images: Vec<Vec<Vec2>> = Vec::new();
        for &(face, sense) in uses_for_edge {
            let face_geometry = body.face(face).map_err(|_| TessError::Missing)?;
            let eval = SurfaceEval::new(&face_geometry.surface);
            let pcurve = body.face_pcurve_for_use(face, edge_id, sense);
            let mut uvs = Vec::with_capacity(ts.len());
            for &t in ts.iter() {
                let uv = match pcurve {
                    Some(pc) => pcurve_uv(pc, t),
                    None => geometry
                        .curve
                        .point(t)
                        .ok()
                        .and_then(|p| eval.project(p, None).ok())
                        .unwrap_or((f64::NAN, f64::NAN)),
                };
                uvs.push(Vec2::new(uv.0, uv.1));
            }
            images.push(uvs);
        }
        let keep = keep_unresolved_samples(&images, &ts);
        if keep.len() < ts.len() {
            sampling.parameters[i] = keep.iter().map(|&k| ts[k]).collect();
            sampling.build_edge(body, i, cancel)?;
        }
    }
    Ok(())
}

/// The sample indices of a high-tolerance edge to keep: the endpoints, and
/// every interior sample whose parameter-plane image is not the image of
/// the sample kept before it or of the end. A NaN image never coincides.
fn keep_unresolved_samples(images: &[Vec<Vec2>], ts: &[f64]) -> Vec<usize> {
    let last = ts.len() - 1;
    let same = |a: usize, z: usize| {
        images.iter().any(|uvs| {
            let near = 1e-12 * (1.0 + uvs[a].x.abs() + uvs[a].y.abs());
            (uvs[a] - uvs[z]).norm() <= near
        })
    };
    let mut kept = vec![0];
    for k in 1..last {
        if !same(*kept.last().unwrap_or(&0), k) && !same(k, last) {
            kept.push(k);
        }
    }
    kept.push(last);
    kept
}
