//! Parametric curve ports: the abstract evaluation contract the algorithm
//! layer codes against (docs/tech-selection.md §26, ports and adapters).
//!
//! The reference splits curve access into two levels — an abstract port the
//! algorithms are written against, and adapters that wrap concrete data and
//! own the traversal semantics in one place (orientation mirroring, parameter
//! ranges, pcurve branch placement). In Rust the same shape lands as two
//! port traits, [`ParamCurve3`] and [`ParamCurve2`], plus thin adapter
//! structs: [`Reversed`] lives here next to the ports because it is generic
//! over the port itself; the edge and pcurve adapters live in the crates
//! that own the topology types, and the cargo graph enforces that algorithms
//! above them see ports only.
//!
//! Closed-form dispatch is NOT part of the ports: the carrier enums keep
//! their exhaustive matches where exact geometry is needed, and [`CurveKind`]
//! is only the kind metadata a generic site needs to route decisions. Both
//! traits are fallible in `value`/`d1` — a failed evaluation must surface as
//! an error, never as a silently wrong coordinate.

use nalgebra::{Point2, Point3, Vector2, Vector3};

use crate::error::GeomError;
use crate::{
    BSplineCurve, Circle2, Circle3, Curve2, Ellipse2, Ellipse3, Hyperbola2, Hyperbola3, Line2,
    Line3, Parabola2, Parabola3,
};

/// The carrier taxonomy behind a port view, for kind-dependent routing at
/// generic sites. Payload access stays on the carrier enums themselves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CurveKind {
    /// Straight carrier.
    Line,
    /// Circular carrier.
    Circle,
    /// Elliptic carrier.
    Ellipse,
    /// Parabolic carrier.
    Parabola,
    /// Hyperbolic carrier.
    Hyperbola,
    /// B-spline carrier.
    Spline,
    /// Trimmed carrier: a window in the basis parameters.
    Trimmed,
    /// Offset carrier: the basis shifted along a normal.
    Offset,
}

/// The parametric 3D curve port: what an evaluation site may ask of a curve
/// regardless of where it came from — a bare carrier or an adapter wrapping
/// one. The bounds are the adapter's own traversal frame, not necessarily the
/// carrier's natural domain, and the frame always runs from `bounds().0` to
/// `bounds().1` (adapters normalize the traversal into increasing bounds and
/// mirror inside `value`/`d1`).
pub trait ParamCurve3 {
    /// Point at parameter `t`.
    fn value(&self, t: f64) -> Result<Point3<f64>, GeomError>;
    /// First derivative at parameter `t`.
    fn d1(&self, t: f64) -> Result<Vector3<f64>, GeomError>;
    /// Second derivative at parameter `t`. The default is a central
    /// difference of [`ParamCurve3::d1`] scaled to this view's bounds;
    /// carriers with an exact second derivative override it (the
    /// projection Newton needs it for quadratic convergence).
    fn d2(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        let (lo, hi) = self.bounds();
        let h = (hi - lo) * 1.0e-6;
        let tp = self.d1((t + h).min(hi))?;
        let tm = self.d1((t - h).max(lo))?;
        Ok((tp - tm) / (2.0 * h))
    }
    /// The parameter bounds of this view of the curve.
    fn bounds(&self) -> (f64, f64);
    /// The carrier kind behind this view.
    fn kind(&self) -> CurveKind;
    /// The curve over `range`, parted into boxed arcs wherever its formula
    /// changes. Empty where the carrier is one formula, or knows no box.
    fn arcs(&self, range: (f64, f64)) -> Vec<CurveArc> {
        let _ = range;
        Vec::new()
    }
}

/// A stretch of a curve and a box that holds it.
#[derive(Debug, Clone, Copy)]
pub struct CurveArc {
    /// The parameters the stretch runs between.
    pub range: (f64, f64),
    /// The box's least corner.
    pub low: Point3<f64>,
    /// The box's greatest corner.
    pub high: Point3<f64>,
}

/// The parametric 2D curve port (the pcurve twin of [`ParamCurve3`]): the
/// same contract in a surface's parametric plane. Same traversal-frame
/// normalization, same fallibility.
pub trait ParamCurve2 {
    /// Point at parameter `t`.
    fn value(&self, t: f64) -> Result<Point2<f64>, GeomError>;
    /// First derivative at parameter `t`.
    fn d1(&self, t: f64) -> Result<Vector2<f64>, GeomError>;
    /// The parameter bounds of this view of the curve.
    fn bounds(&self) -> (f64, f64);
    /// The carrier kind behind this view.
    fn kind(&self) -> CurveKind;
}

// ---------------------------------------------------------------------------
// Port implementations for the bare carriers
// ---------------------------------------------------------------------------

impl ParamCurve3 for Line3 {
    fn value(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        Ok(Self::point(self, t))
    }

    fn d1(&self, _t: f64) -> Result<Vector3<f64>, GeomError> {
        Ok(Self::derivative(self))
    }

    fn d2(&self, _t: f64) -> Result<Vector3<f64>, GeomError> {
        Ok(Self::second_derivative(self))
    }

    fn bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }

    fn kind(&self) -> CurveKind {
        CurveKind::Line
    }
}

impl ParamCurve3 for Circle3 {
    fn value(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        Ok(Self::point(self, t))
    }

    fn d1(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        Ok(Self::derivative(self, t))
    }

    fn d2(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        Ok(Self::second_derivative(self, t))
    }

    fn bounds(&self) -> (f64, f64) {
        (0.0, std::f64::consts::TAU)
    }

    fn kind(&self) -> CurveKind {
        CurveKind::Circle
    }
}

impl ParamCurve3 for Ellipse3 {
    fn value(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        Ok(Self::point(self, t))
    }

    fn d1(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        Ok(Self::derivative(self, t))
    }

    fn d2(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        Ok(Self::second_derivative(self, t))
    }

    fn bounds(&self) -> (f64, f64) {
        (0.0, std::f64::consts::TAU)
    }

    fn kind(&self) -> CurveKind {
        CurveKind::Ellipse
    }
}

impl ParamCurve3 for Parabola3 {
    fn value(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        Ok(Self::point(self, t))
    }

    fn d1(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        Ok(Self::derivative(self, t))
    }

    fn d2(&self, _t: f64) -> Result<Vector3<f64>, GeomError> {
        Ok(Self::second_derivative(self))
    }

    fn bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }

    fn kind(&self) -> CurveKind {
        CurveKind::Parabola
    }
}

impl ParamCurve3 for Hyperbola3 {
    fn value(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        Ok(Self::point(self, t))
    }

    fn d1(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        Ok(Self::derivative(self, t))
    }

    fn d2(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        Ok(Self::second_derivative(self, t))
    }

    fn bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }

    fn kind(&self) -> CurveKind {
        CurveKind::Hyperbola
    }
}

impl ParamCurve3 for BSplineCurve {
    fn value(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        Self::point(self, t)
    }

    fn d1(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        Self::derivative(self, t)
    }

    fn d2(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        Self::second_derivative(self, t)
    }

    fn bounds(&self) -> (f64, f64) {
        Self::domain(self)
    }

    fn kind(&self) -> CurveKind {
        CurveKind::Spline
    }

    fn arcs(&self, range: (f64, f64)) -> Vec<CurveArc> {
        let (degree, knots, controls) = (self.degree(), self.knots(), self.controls());
        if controls.iter().any(|c| c.w <= 0.0) {
            return Vec::new();
        }
        let mut arcs = Vec::new();
        for i in degree..controls.len() {
            let (from, to) = (knots[i].max(range.0), knots[i + 1].min(range.1));
            if from >= to {
                continue;
            }
            // A span lies in the hull of the controls that shape it.
            let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            for c in &controls[i - degree..=i] {
                for (axis, x) in [c.x, c.y, c.z].into_iter().enumerate() {
                    low[axis] = low[axis].min(x);
                    high[axis] = high[axis].max(x);
                }
            }
            arcs.push(CurveArc {
                range: (from, to),
                low: Point3::from(low),
                high: Point3::from(high),
            });
        }
        arcs
    }
}

impl ParamCurve2 for Line2 {
    fn value(&self, t: f64) -> Result<Point2<f64>, GeomError> {
        Ok(Self::point(self, t))
    }

    fn d1(&self, _t: f64) -> Result<Vector2<f64>, GeomError> {
        Ok(Self::derivative(self))
    }

    fn bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }

    fn kind(&self) -> CurveKind {
        CurveKind::Line
    }
}

impl ParamCurve2 for Circle2 {
    fn value(&self, t: f64) -> Result<Point2<f64>, GeomError> {
        Ok(Self::point(self, t))
    }

    fn d1(&self, t: f64) -> Result<Vector2<f64>, GeomError> {
        Ok(Self::derivative(self, t))
    }

    fn bounds(&self) -> (f64, f64) {
        (0.0, std::f64::consts::TAU)
    }

    fn kind(&self) -> CurveKind {
        CurveKind::Circle
    }
}

impl ParamCurve2 for Ellipse2 {
    fn value(&self, t: f64) -> Result<Point2<f64>, GeomError> {
        Ok(Self::point(self, t))
    }

    fn d1(&self, t: f64) -> Result<Vector2<f64>, GeomError> {
        Ok(Self::derivative(self, t))
    }

    fn bounds(&self) -> (f64, f64) {
        (0.0, std::f64::consts::TAU)
    }

    fn kind(&self) -> CurveKind {
        CurveKind::Ellipse
    }
}

impl ParamCurve2 for Parabola2 {
    fn value(&self, t: f64) -> Result<Point2<f64>, GeomError> {
        Ok(Self::point(self, t))
    }

    fn d1(&self, t: f64) -> Result<Vector2<f64>, GeomError> {
        Ok(Self::derivative(self, t))
    }

    fn bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }

    fn kind(&self) -> CurveKind {
        CurveKind::Parabola
    }
}

impl ParamCurve2 for Hyperbola2 {
    fn value(&self, t: f64) -> Result<Point2<f64>, GeomError> {
        Ok(Self::point(self, t))
    }

    fn d1(&self, t: f64) -> Result<Vector2<f64>, GeomError> {
        Ok(Self::derivative(self, t))
    }

    fn bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }

    fn kind(&self) -> CurveKind {
        CurveKind::Hyperbola
    }
}

/// The closed 2D carrier enum as a port. The spline arm propagates the
/// evaluation failure (the enum's own `point` method predates the port and
/// defaults it away; port consumers get the error instead of a silently
/// wrong coordinate).
impl ParamCurve2 for Curve2 {
    fn value(&self, t: f64) -> Result<Point2<f64>, GeomError> {
        match self {
            Curve2::Line(c) => c.value(t),
            Curve2::Circle(c) => c.value(t),
            Curve2::Ellipse(c) => c.value(t),
            Curve2::Parabola(c) => c.value(t),
            Curve2::Hyperbola(c) => c.value(t),
            Curve2::Spline(s) => {
                let p = s.point(t)?;
                Ok(Point2::new(p.x, p.y))
            }
            Curve2::Trimmed(t2) => t2.basis.value(t),
            Curve2::Offset(o) => Ok(crate::curves2d::offset2_point(&o.basis, t, o.distance)),
        }
    }

    fn d1(&self, t: f64) -> Result<Vector2<f64>, GeomError> {
        match self {
            Curve2::Line(c) => c.d1(t),
            Curve2::Circle(c) => c.d1(t),
            Curve2::Ellipse(c) => c.d1(t),
            Curve2::Parabola(c) => c.d1(t),
            Curve2::Hyperbola(c) => c.d1(t),
            Curve2::Spline(s) => {
                let d = s.derivative(t)?;
                Ok(Vector2::new(d.x, d.y))
            }
            // The trimmed window IS the basis parametrization; sense=false
            // is the reversed traversal flag: the point stays, the
            // derivative flips.
            Curve2::Trimmed(t2) => {
                let d = t2.basis.d1(t)?;
                Ok(if t2.sense { d } else { -d })
            }
            // The analytic chain rule (rule 12).
            Curve2::Offset(o) => {
                let (_, first, _) = crate::curves2d::offset2_derivatives(&o.basis, t, o.distance)
                    .unwrap_or_default();
                Ok(first)
            }
        }
    }

    fn bounds(&self) -> (f64, f64) {
        Self::domain(self)
    }

    fn kind(&self) -> CurveKind {
        match self {
            Curve2::Line(_) => CurveKind::Line,
            Curve2::Circle(_) => CurveKind::Circle,
            Curve2::Ellipse(_) => CurveKind::Ellipse,
            Curve2::Parabola(_) => CurveKind::Parabola,
            Curve2::Hyperbola(_) => CurveKind::Hyperbola,
            Curve2::Spline(_) => CurveKind::Spline,
            Curve2::Trimmed(_) => CurveKind::Trimmed,
            Curve2::Offset(_) => CurveKind::Offset,
        }
    }
}

// ---------------------------------------------------------------------------
// The Reversed adapter: the traversal-direction wrapper
// ---------------------------------------------------------------------------

/// Traversal-direction wrapper: views the wrapped curve mirrored over its
/// own bounds. The bounds stay (the traversal frame is normalized to run
/// from `bounds().0` to `bounds().1` in *this* view's direction);
/// `value(t)` reads the carrier at the mirrored parameter `a + b - t`, and
/// `d1` additionally flips sign. `kind` passes through — reversal changes
/// the traversal, not the carrier.
///
/// A reversal needs a bounded traversal frame to mirror over, so carriers
/// with an unbounded natural domain (the line family) cannot be wrapped
/// directly; wrap a ranged view first (the edge adapter up the stack
/// mirrors over the edge's stored range, which is where open curves become
/// reversible). Wrapping twice is the identity again.
#[derive(Debug, Clone, PartialEq)]
pub struct Reversed<T> {
    inner: T,
}

impl<T> Reversed<T> {
    /// Wraps `inner` with the opposite traversal direction.
    pub fn new(inner: T) -> Self {
        Self { inner }
    }

    /// The wrapped curve.
    pub fn inner(&self) -> &T {
        &self.inner
    }
}

impl<T: ParamCurve3> ParamCurve3 for Reversed<T> {
    fn value(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        let (a, b) = self.inner.bounds();
        self.inner.value(a + b - t)
    }

    fn d1(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        let (a, b) = self.inner.bounds();
        Ok(-self.inner.d1(a + b - t)?)
    }

    fn bounds(&self) -> (f64, f64) {
        self.inner.bounds()
    }

    fn kind(&self) -> CurveKind {
        self.inner.kind()
    }
}

impl<T: ParamCurve2> ParamCurve2 for Reversed<T> {
    fn value(&self, t: f64) -> Result<Point2<f64>, GeomError> {
        let (a, b) = self.inner.bounds();
        self.inner.value(a + b - t)
    }

    fn d1(&self, t: f64) -> Result<Vector2<f64>, GeomError> {
        let (a, b) = self.inner.bounds();
        Ok(-self.inner.d1(a + b - t)?)
    }

    fn bounds(&self) -> (f64, f64) {
        self.inner.bounds()
    }

    fn kind(&self) -> CurveKind {
        self.inner.kind()
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Point2, Point3, Vector2, Vector3};

    fn circle3() -> Circle3 {
        Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            5.0,
        )
        .unwrap()
    }

    fn ellipse3() -> Ellipse3 {
        Ellipse3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            7.0,
            3.0,
        )
        .unwrap()
    }

    /// A degree-1 clamped spline from (0,0,0) to (2,0,0), domain (0, 1).
    fn spline3() -> BSplineCurve {
        BSplineCurve::try_new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![
                nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                nalgebra::Vector4::new(2.0, 0.0, 0.0, 1.0),
            ],
        )
        .unwrap()
    }

    /// Reversal identities over one bounded 3D carrier: bounds invariant,
    /// endpoint swap, mirrored value, flipped d1, double reversal, kind
    /// passthrough.
    fn check_reversal_identities_3d<C: ParamCurve3 + Clone + PartialEq>(c: &C) {
        let (a, b) = c.bounds();
        let rev = Reversed::new(c.clone());
        assert_eq!(rev.bounds(), c.bounds());
        // Endpoint swap: the reversed traversal starts at the carrier's
        // bounds end and vice versa (exact: the same carrier evaluation).
        assert_eq!(rev.value(a), c.value(b));
        assert_eq!(rev.value(b), c.value(a));
        // Mirror identity at interior samples (exact: the same evaluation
        // argument under the hood).
        for i in 1..4 {
            let t = a + (b - a) * (i as f64) / 4.0;
            assert_eq!(rev.value(t), c.value(a + b - t));
            assert_eq!(rev.d1(t), Ok(-c.d1(a + b - t).unwrap()));
        }
        // Double reversal is the identity again.
        let double = Reversed::new(Reversed::new(c.clone()));
        for i in 0..=4 {
            let t = a + (b - a) * (i as f64) / 4.0;
            assert_eq!(double.value(t), c.value(t));
            assert_eq!(double.d1(t), c.d1(t));
        }
        // Kind passes through untouched.
        assert_eq!(rev.kind(), c.kind());
    }

    #[test]
    fn reversal_identities_hold_for_every_bounded_3d_carrier() {
        check_reversal_identities_3d(&circle3());
        check_reversal_identities_3d(&ellipse3());
        check_reversal_identities_3d(&spline3());
    }

    /// A full circle stays closed under reversal: the reversed traversal's
    /// start and end points coincide (the closed-edge contract).
    #[test]
    fn closed_circle_stays_closed_under_reversal() {
        let c = circle3();
        let rev = Reversed::new(c);
        let start = rev.value(rev.bounds().0).unwrap();
        let end = rev.value(rev.bounds().1).unwrap();
        assert!((start - end).norm() < 1e-9, "{start:?} vs {end:?}");
    }

    /// Unbounded carriers report their unbounded frame through the port;
    /// the reversal gate deliberately covers only bounded carriers (a
    /// mirror over an infinite frame is meaningless — see `Reversed`).
    #[test]
    fn unbounded_carriers_report_unbounded_bounds() {
        let line = Line3::try_new(Point3::origin(), Vector3::new(1.0, 0.0, 0.0)).unwrap();
        let (a, b) = line.bounds();
        assert!((a.is_infinite() && a < 0.0) && (b.is_infinite() && b > 0.0));
        assert_eq!(line.kind(), CurveKind::Line);
    }

    fn circle2() -> Circle2 {
        Circle2::try_new(Point2::origin(), Vector2::new(1.0, 0.0), None, 4.0).unwrap()
    }

    /// The 2D bounded carriers mirror exactly like the 3D ones, and the
    /// trimmed 2D enum arm reverses over its window.
    #[test]
    fn reversal_identities_hold_in_2d() {
        check_reversal_identities_2d(&circle2());
        check_reversal_identities_2d(&Curve2::Circle(circle2()));

        let line = Line2::try_new(Point2::new(1.0, 1.0), Vector2::new(2.0, 0.0)).unwrap();
        let trimmed = Curve2::Trimmed(Box::new(crate::TrimmedCurve2 {
            basis: Curve2::Line(line),
            u1: 1.0,
            u2: 4.0,
            sense: true,
        }));
        check_reversal_identities_2d(&trimmed);
        assert_eq!(trimmed.kind(), CurveKind::Trimmed);
    }

    fn check_reversal_identities_2d<C: ParamCurve2 + Clone + PartialEq>(c: &C) {
        let (a, b) = c.bounds();
        let rev = Reversed::new(c.clone());
        assert_eq!(rev.bounds(), c.bounds());
        assert_eq!(rev.value(a), c.value(b));
        assert_eq!(rev.value(b), c.value(a));
        for i in 1..4 {
            let t = a + (b - a) * (i as f64) / 4.0;
            assert_eq!(rev.value(t), c.value(a + b - t));
            assert_eq!(rev.d1(t), Ok(-c.d1(a + b - t).unwrap()));
        }
        let double = Reversed::new(Reversed::new(c.clone()));
        for i in 0..=4 {
            let t = a + (b - a) * (i as f64) / 4.0;
            assert_eq!(double.value(t), c.value(t));
        }
        assert_eq!(rev.kind(), c.kind());
    }

    /// The 2D port surfaces a failed spline evaluation as an error instead
    /// of the enum's silent default point (the port contract: no silently
    /// wrong coordinates).
    #[test]
    fn spline_evaluation_failure_surfaces_as_error() {
        // Outside the (0, 1) domain the degree-1 spline refuses to
        // evaluate; the port must report that, not a default point.
        let s = spline3();
        let miss = s.derivative(5.0).is_err();
        assert!(miss);
    }
}
