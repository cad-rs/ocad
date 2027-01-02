//! Edges known to lie in both faces of a pair before their surfaces are
//! intersected.
//!
//! Such an edge is part of the intersection, and stands for it: a curve
//! walked along it again would be a poorer copy. Other branches leave it only
//! where the surfaces touch.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Curve3, Surface};
use ocad_geomalgo::{KnownCurves, KnownMeeting};

use crate::engine::SplitEngine;
use crate::ledger::RowId;

/// Places along an edge where the reach of the meeting is measured.
const PLACES: usize = 32;

struct SharedEdge {
    curve: Curve3,
    range: (f64, f64),
    ends: [Point3<f64>; 2],
    /// How far to the side the surfaces stay within tolerance of each other.
    reach: Vec<f64>,
}

pub(crate) struct SharedEdges<'a> {
    edges: Vec<SharedEdge>,
    surfaces: (&'a Surface, &'a Surface),
    tol: f64,
}

impl<'a> SharedEdges<'a> {
    pub(crate) fn of(
        engine: &SplitEngine,
        faces: (RowId, RowId),
        surfaces: (&'a Surface, &'a Surface),
        tol: f64,
    ) -> Self {
        let table = &engine.table;
        let common = table.sub_shapes_on_in(faces.0, faces.1).common_blocks;
        let edges = common.into_iter().filter_map(|id| {
            let segment = table.segment(id);
            let curve = table.edge_curve(segment.original_edge)?.clone();
            let range = segment.range();
            let ends = [curve.point(range.0).ok()?, curve.point(range.1).ok()?];
            let reach = (0..=PLACES)
                .map(|k| {
                    let t = crate::projection::parameter_at(range, k, PLACES);
                    let (at, along) = (curve.point(t).ok()?, curve.derivative(t).ok()?);
                    reach_beside(surfaces, at, along * (range.1 - range.0), tol)
                })
                .collect::<Option<Vec<f64>>>()?;
            Some(SharedEdge {
                curve,
                range,
                ends,
                reach,
            })
        });
        Self {
            edges: edges.collect(),
            surfaces,
            tol,
        }
    }
}

impl KnownCurves for SharedEdges<'_> {
    fn end_reached(&self, p: Point3<f64>) -> Option<Point3<f64>> {
        const BETWEEN: u32 = 8;
        let end = self
            .edges
            .iter()
            .flat_map(|edge| edge.ends)
            .min_by(|a, b| (a - p).norm().total_cmp(&(b - p).norm()))?;
        let on = |surface: &Surface, q: Point3<f64>| {
            foot(surface, q).is_some_and(|foot| (foot - q).norm() <= self.tol)
        };
        (1..BETWEEN)
            .map(|k| p + (end - p) * (f64::from(k) / f64::from(BETWEEN)))
            .all(|q| on(self.surfaces.0, q) && on(self.surfaces.1, q))
            .then_some(end)
    }

    fn meeting(&self, p: Point3<f64>) -> Option<KnownMeeting> {
        self.edges.iter().find_map(|edge| {
            let (t, off) =
                ocad_geom::project::curve_closest_point(&edge.curve, edge.range, p).ok()?;
            let place = (t - edge.range.0) / (edge.range.1 - edge.range.0) * PLACES as f64;
            let before = (place.max(0.0) as usize).min(PLACES - 1);
            if off > edge.reach[before].max(edge.reach[before + 1]) {
                return None;
            }
            let [a, b] = edge.ends;
            Some(KnownMeeting {
                foot: edge.curve.point(t).ok()?,
                end: if (a - p).norm() <= (b - p).norm() {
                    a
                } else {
                    b
                },
            })
        })
    }
}

fn foot(surface: &Surface, p: Point3<f64>) -> Option<Point3<f64>> {
    let (u, v) = crate::domain::surface_to_uv(surface, p).ok()?;
    surface.point(u, v).ok()
}

/// How far across `along` the two surfaces stay within `tol` of each other
/// beside `at`, a point of both: wide where they touch, and hardly more than
/// the tolerance where they cross. `along` is as long as the edge, which the
/// answer hardly passes.
fn reach_beside(
    surfaces: (&Surface, &Surface),
    at: Point3<f64>,
    along: Vector3<f64>,
    tol: f64,
) -> Option<f64> {
    let (u, v) = crate::domain::surface_to_uv(surfaces.0, at).ok()?;
    let (du, dv) = surfaces.0.derivatives(u, v).ok()?;
    let across = du.cross(&dv).cross(&along).try_normalize(0.0)?;
    let apart = |far: f64| {
        [far, -far]
            .into_iter()
            .filter_map(|side| {
                let on = foot(surfaces.0, at + across * side)?;
                Some((foot(surfaces.1, on)? - on).norm())
            })
            .fold(0.0, f64::max)
    };
    let mut far = tol;
    while far < along.norm() && apart(2.0 * far) <= tol {
        far *= 2.0;
    }
    Some(far)
}
