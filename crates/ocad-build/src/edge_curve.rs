//! The edge adapter (docs/tech-selection.md §26, layer 2): one edge's
//! carried curve under its own traversal semantics, seen through the
//! [`ParamCurve3`] port.
//!
//! The traversal frame always runs from `bounds().0` to `bounds().1`:
//! FORWARD evaluates the carrier in its own parametrization over the stored
//! range; the reversed traversal wraps the carrier's port view in
//! [`Reversed`] — the parameter mirroring is implemented once, there, and
//! never re-derived here. A closed edge (periodic curve, one-vertex ring)
//! traverses from its seam point back to the same seam point, so the
//! reversed traversal is closed too.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Curve3, EdgeGeometry};
use ocad_geom::{GeomError, ParamCurve3, Reversed};

/// A carried curve restricted to a parameter window: the carrier evaluated
/// in its own parametrization, with the window as the reported traversal
/// frame. This is the view section pieces (curve + range, no orientation)
/// present through the port.
#[derive(Debug, Clone, Copy)]
pub struct Ranged<'a> {
    curve: &'a Curve3,
    range: (f64, f64),
}

impl<'a> Ranged<'a> {
    /// Windows `curve` to `range` (reported as bounds; evaluation is the
    /// carrier's own).
    pub fn new(curve: &'a Curve3, range: (f64, f64)) -> Self {
        Self { curve, range }
    }

    /// The window.
    pub fn range(&self) -> (f64, f64) {
        self.range
    }
}

impl ParamCurve3 for Ranged<'_> {
    fn value(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        self.curve.value(t)
    }

    fn d1(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        self.curve.d1(t)
    }

    fn bounds(&self) -> (f64, f64) {
        self.range
    }

    fn kind(&self) -> ocad_geom::CurveKind {
        self.curve.kind()
    }
}

/// Which way the edge traversal runs against the stored curve.
#[derive(Debug, Clone)]
enum EdgeView<'a> {
    /// Along the curve's own start-to-end parametrization.
    Forward(Ranged<'a>),
    /// Against it: the ranged view wrapped in the reversal adapter.
    Backward(Reversed<Ranged<'a>>),
}

/// One edge's carried curve under the edge's traversal semantics (the
/// orientation comes from the consuming loop use, not from the edge
/// itself). `bounds()` is the edge's stored range either way.
#[derive(Debug, Clone)]
pub struct EdgeCurve<'a> {
    view: EdgeView<'a>,
}

impl<'a> EdgeCurve<'a> {
    /// The traversal view of `geometry`: forward uses read the curve in its
    /// own parametrization, reversed uses read it mirrored over the stored
    /// range.
    pub fn new(geometry: &'a EdgeGeometry, forward: bool) -> Self {
        let ranged = Ranged::new(&geometry.curve, geometry.range);
        Self {
            view: if forward {
                EdgeView::Forward(ranged)
            } else {
                EdgeView::Backward(Reversed::new(ranged))
            },
        }
    }

    /// The edge's stored range (the traversal frame in both directions).
    pub fn range(&self) -> (f64, f64) {
        match &self.view {
            EdgeView::Forward(ranged) => ranged.range,
            EdgeView::Backward(reversed) => reversed.inner().range(),
        }
    }
}

impl ParamCurve3 for EdgeCurve<'_> {
    fn value(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        match &self.view {
            EdgeView::Forward(ranged) => ranged.value(t),
            EdgeView::Backward(reversed) => reversed.value(t),
        }
    }

    fn d1(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        match &self.view {
            EdgeView::Forward(ranged) => ranged.d1(t),
            EdgeView::Backward(reversed) => reversed.d1(t),
        }
    }

    fn bounds(&self) -> (f64, f64) {
        match &self.view {
            EdgeView::Forward(ranged) => ranged.bounds(),
            EdgeView::Backward(reversed) => reversed.bounds(),
        }
    }

    fn kind(&self) -> ocad_geom::CurveKind {
        match &self.view {
            EdgeView::Forward(ranged) => ranged.kind(),
            EdgeView::Backward(reversed) => reversed.kind(),
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::BodyBuilder;
    use ocad_geom::{Circle3, Line3};
    use ocad_math::Tolerances;
    use ocad_topo::VertexId;

    fn tols() -> Tolerances {
        Tolerances::spike()
    }

    /// A body with one straight edge (0..2) from (0,0,0) to (2,0,0).
    fn line_edge_body() -> (ocad_brep::Body, ocad_topo::EdgeId, VertexId, VertexId) {
        let mut b = BodyBuilder::new();
        let va = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let vb = b.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let edge = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(0.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0))
                        .unwrap(),
                ),
                (0.0, 2.0),
                va,
                vb,
                &tols(),
            )
            .unwrap();
        (b.build(), edge, va, vb)
    }

    /// Forward traversal endpoints hit the start and end vertices; the
    /// reversed traversal hits them swapped, with the tangent flipped and
    /// the interior mirrored — the traversal frame (the stored range) is
    /// the same either way.
    #[test]
    fn traversal_endpoints_follow_the_orientation() {
        let (body, edge, va, vb) = line_edge_body();
        let geometry = body.edge(edge).unwrap();

        let forward = EdgeCurve::new(geometry, true);
        assert_eq!(forward.bounds(), (0.0, 2.0));
        assert_eq!(
            forward.value(forward.bounds().0),
            Ok(body.point(va).unwrap())
        );
        assert_eq!(
            forward.value(forward.bounds().1),
            Ok(body.point(vb).unwrap())
        );
        assert_eq!(forward.d1(1.0), Ok(Vector3::new(1.0, 0.0, 0.0)));

        let backward = EdgeCurve::new(geometry, false);
        assert_eq!(backward.bounds(), (0.0, 2.0));
        assert_eq!(
            backward.value(backward.bounds().0),
            Ok(body.point(vb).unwrap())
        );
        assert_eq!(
            backward.value(backward.bounds().1),
            Ok(body.point(va).unwrap())
        );
        assert_eq!(backward.d1(1.0), Ok(-Vector3::new(1.0, 0.0, 0.0)));
        // Interior mirror: both views cover the same point set.
        assert_eq!(backward.value(0.5), forward.value(1.5));
        assert_eq!(backward.kind(), forward.kind());
    }

    /// A closed edge (periodic curve over one full turn, one vertex)
    /// traverses closed in BOTH orientations: start point == end point ==
    /// the seam vertex, so the closed-edge contract survives reversal.
    #[test]
    fn closed_edge_traversal_stays_closed_under_reversal() {
        let mut b = BodyBuilder::new();
        let v = b.add_vertex(Point3::new(10.0, 0.0, 2.0));
        let circle = Curve3::Circle(
            Circle3::try_new(
                Point3::new(0.0, 0.0, 2.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                10.0,
            )
            .unwrap(),
        );
        let edge = b
            .add_edge(circle.clone(), (0.0, std::f64::consts::TAU), v, v, &tols())
            .expect("closed edge");
        let body = b.build();
        let geometry = body.edge(edge).unwrap();

        for forward in [true, false] {
            let view = EdgeCurve::new(geometry, forward);
            let (a, z) = view.bounds();
            let start = view.value(a).unwrap();
            let end = view.value(z).unwrap();
            // Within the edge tolerance, as the builder accepted the
            // range: the deterministic trig at one full turn differs from
            // the seam angle by ~1 ulp, well inside it.
            let seam = body.point(v).unwrap();
            assert!((start - seam).norm() < tols().linear, "{start:?}");
            assert!((end - seam).norm() < tols().linear, "{end:?}");
            assert_eq!(view.kind(), ocad_geom::CurveKind::Circle);
        }
        // The mirrored interior agrees with the raw circle point set.
        let backward = EdgeCurve::new(geometry, false);
        assert_eq!(
            backward.value(0.3).unwrap(),
            circle.value(std::f64::consts::TAU - 0.3).unwrap()
        );
    }

    /// The ranged view is the section-piece form: carrier + window, no
    /// orientation, window as bounds.
    #[test]
    fn ranged_view_carries_the_window() {
        let circle = Circle3::try_new(
            Point3::new(0.0, 0.0, 2.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            10.0,
        )
        .unwrap();
        let carried = Curve3::Circle(circle.clone());
        let ranged = Ranged::new(&carried, (1.0, 2.0));
        assert_eq!(ranged.bounds(), (1.0, 2.0));
        assert_eq!(ranged.range(), (1.0, 2.0));
        assert_eq!(ranged.value(1.0), Ok(circle.point(1.0)));
        assert_eq!(ranged.d1(1.0), Ok(circle.derivative(1.0)));
        assert_eq!(ranged.kind(), ocad_geom::CurveKind::Circle);
    }
}
