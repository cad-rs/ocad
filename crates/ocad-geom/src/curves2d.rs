//! 2D analytic curves (the reference's curve-carrier runtime, WP0.5): a
//! line by arc length and a full circle by angle, mirroring the 3D forms of
//! [`crate::analytic`].

use nalgebra::{Point2, Vector2};

use crate::error::GeomError;

/// A straight 2D line, parametrized by arc length from the origin point.
#[derive(Debug, Clone, PartialEq)]
pub struct Line2 {
    origin: Point2<f64>,
    direction: Vector2<f64>,
}

impl Line2 {
    /// Builds a 2D line from its anchor point and direction. The direction
    /// is normalized on the way in (the reference carrier takes raw
    /// numbers).
    pub fn try_new(origin: Point2<f64>, direction: Vector2<f64>) -> Result<Self, GeomError> {
        let norm = direction.norm();
        if !norm.is_finite() || norm <= 1e-12 {
            return Err(GeomError::NotOrthonormal);
        }
        Ok(Self {
            origin,
            direction: direction / norm,
        })
    }

    /// Point at parameter `t` (arc length).
    pub fn point(&self, t: f64) -> Point2<f64> {
        self.origin + t * self.direction
    }

    /// The anchor point of the parametrization.
    pub fn origin(&self) -> Point2<f64> {
        self.origin
    }

    /// Constant derivative: the unit direction.
    pub fn derivative(&self) -> Vector2<f64> {
        self.direction
    }

    /// Constant zero second derivative.
    pub fn second_derivative(&self) -> Vector2<f64> {
        Vector2::zeros()
    }

    /// Constant zero third derivative.
    pub fn third_derivative(&self) -> Vector2<f64> {
        Vector2::zeros()
    }
}

/// A full circle in the 2D plane spanned by an orthonormal `(x, y)` frame;
/// `theta` is the angle in radians from `x_dir` towards `y_dir`.
#[derive(Debug, Clone, PartialEq)]
pub struct Circle2 {
    center: Point2<f64>,
    x_dir: Vector2<f64>,
    y_dir: Vector2<f64>,
    radius: f64,
}

impl Circle2 {
    /// Builds a 2D circle from its center, an in-plane frame (normalized
    /// here, `y_dir` derived as the +90° turn when `None`), and the radius.
    pub fn try_new(
        center: Point2<f64>,
        x_dir: Vector2<f64>,
        y_dir: Option<Vector2<f64>>,
        radius: f64,
    ) -> Result<Self, GeomError> {
        if !radius.is_finite() || radius <= 0.0 {
            return Err(GeomError::InvalidRadius);
        }
        let norm = x_dir.norm();
        if !norm.is_finite() || norm <= 1e-12 {
            return Err(GeomError::NotOrthonormal);
        }
        let x = x_dir / norm;
        let y = y_dir
            .map(|v| v / v.norm())
            .unwrap_or(Vector2::new(-x.y, x.x));
        Ok(Self {
            center,
            x_dir: x,
            y_dir: y,
            radius,
        })
    }

    /// Point at angle `theta` (radians from `x_dir` towards `y_dir`).
    pub fn point(&self, theta: f64) -> Point2<f64> {
        use ocad_math::deterministic::{cos, sin};
        self.center + self.radius * (cos(theta) * self.x_dir + sin(theta) * self.y_dir)
    }

    /// The circle center.
    pub fn center(&self) -> Point2<f64> {
        self.center
    }

    /// The circle radius.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// The frame's first direction (angle zero).
    pub fn x_dir(&self) -> Vector2<f64> {
        self.x_dir
    }

    /// The frame's second direction (angle quarter turn).
    pub fn y_dir(&self) -> Vector2<f64> {
        self.y_dir
    }

    /// Whether the frame is direct (the reference's `IsDirect`).
    pub fn is_direct(&self) -> bool {
        self.x_dir.x * self.y_dir.y - self.x_dir.y * self.y_dir.x >= 0.0
    }

    /// Tangent vector at `theta`, magnitude `radius`.
    pub fn derivative(&self, theta: f64) -> Vector2<f64> {
        use ocad_math::deterministic::{cos, sin};
        self.radius * (-sin(theta) * self.x_dir + cos(theta) * self.y_dir)
    }

    /// Second derivative at `theta`: the inward radial vector, magnitude
    /// `radius^2`.
    pub fn second_derivative(&self, theta: f64) -> Vector2<f64> {
        use ocad_math::deterministic::{cos, sin};
        -self.radius * (cos(theta) * self.x_dir + sin(theta) * self.y_dir)
    }

    /// Third derivative at `theta`.
    pub fn third_derivative(&self, theta: f64) -> Vector2<f64> {
        use ocad_math::deterministic::{cos, sin};
        self.radius * (sin(theta) * self.x_dir - cos(theta) * self.y_dir)
    }
}

/// The curve carried by a 2D carrier slot: [`Line2`] by arc length,
/// [`Circle2`] by angle, and the B-spline carrier (the 3D rational type
/// reused with z pinned to zero — the 2D conversions of the reference
/// runtime produce exactly that).
#[derive(Debug, Clone, PartialEq)]
pub enum Curve2 {
    /// Straight carrier.
    Line(Line2),
    /// Circular carrier.
    Circle(Circle2),
    /// Elliptic carrier.
    Ellipse(Ellipse2),
    /// Parabolic carrier.
    Parabola(Parabola2),
    /// Hyperbolic carrier.
    Hyperbola(Hyperbola2),
    /// B-spline carrier (z = 0).
    Spline(crate::BSplineCurve),
    /// Trimmed carrier: window (u1, u2) in basis parameters, sense=false =
    /// reversed traversal (derivatives flip sign).
    Trimmed(Box<TrimmedCurve2>),
    /// Offset carrier: basis shifted by `distance` along the clockwise
    /// normal (T.y, -T.x), as in the reference.
    Offset(Box<OffsetCurve2>),
}

/// The 2D trimmed-curve carrier payload.
#[derive(Debug, Clone, PartialEq)]
pub struct TrimmedCurve2 {
    pub basis: Curve2,
    pub u1: f64,
    pub u2: f64,
    pub sense: bool,
}

/// The 2D offset-curve carrier payload.
#[derive(Debug, Clone, PartialEq)]
pub struct OffsetCurve2 {
    pub basis: Curve2,
    pub distance: f64,
}

impl Curve2 {
    /// Point at parameter `t`.
    pub fn point(&self, t: f64) -> Point2<f64> {
        match self {
            Curve2::Line(c) => c.point(t),
            Curve2::Circle(c) => c.point(t),
            Curve2::Ellipse(c) => c.point(t),
            Curve2::Parabola(c) => c.point(t),
            Curve2::Hyperbola(c) => c.point(t),
            Curve2::Spline(s) => {
                let p = s.point(t).unwrap_or_default();
                Point2::new(p.x, p.y)
            }
            // The trimmed window IS the basis parameterization (the
            // reference's trimmed carrier keeps basis parameters, no
            // re-basing).
            Curve2::Trimmed(t2) => t2.basis.point(t),
            Curve2::Offset(o) => offset2_point(&o.basis, t, o.distance),
        }
    }

    /// First derivative at `t`.
    pub fn derivative(&self, t: f64) -> Vector2<f64> {
        match self {
            Curve2::Line(c) => c.derivative(),
            Curve2::Circle(c) => c.derivative(t),
            Curve2::Ellipse(c) => c.derivative(t),
            Curve2::Parabola(c) => c.derivative(t),
            Curve2::Hyperbola(c) => c.derivative(t),
            Curve2::Spline(s) => {
                let d = s.derivative(t).unwrap_or_default();
                Vector2::new(d.x, d.y)
            }
            Curve2::Trimmed(t2) => {
                let d = t2.basis.derivative(t);
                if t2.sense { d } else { -d }
            }
            // The analytic chain rule (rule 12); the offset's own second
            // derivative feeds it.
            Curve2::Offset(o) => {
                let (_, first, _) =
                    offset2_derivatives(&o.basis, t, o.distance).unwrap_or_default();
                first
            }
        }
    }

    /// The natural parameter domain: unbounded for lines, parabolas and
    /// hyperbolas, one turn for circles and ellipses, the trimmed window
    /// for a trimmed carrier (the trimmed window IS the basis
    /// parametrization), the knot span for splines.
    pub fn domain(&self) -> (f64, f64) {
        match self {
            Curve2::Line(_) | Curve2::Parabola(_) | Curve2::Hyperbola(_) => {
                (f64::NEG_INFINITY, f64::INFINITY)
            }
            Curve2::Circle(_) | Curve2::Ellipse(_) => (0.0, std::f64::consts::TAU),
            Curve2::Trimmed(t2) => (t2.u1, t2.u2),
            Curve2::Spline(s) => s.domain(),
            // The offset rides its basis's domain (the 3D twin's rule).
            Curve2::Offset(o) => o.basis.domain(),
        }
    }

    /// Second derivative at `t`.
    pub fn second_derivative(&self, t: f64) -> Vector2<f64> {
        match self {
            Curve2::Line(c) => c.second_derivative(),
            Curve2::Circle(c) => c.second_derivative(t),
            Curve2::Ellipse(c) => c.second_derivative(t),
            Curve2::Parabola(c) => c.second_derivative(),
            Curve2::Hyperbola(c) => c.second_derivative(t),
            Curve2::Spline(s) => {
                let d = s.second_derivative(t).unwrap_or_default();
                Vector2::new(d.x, d.y)
            }
            Curve2::Trimmed(t2) => {
                let d = t2.basis.second_derivative(t);
                if t2.sense { d } else { -d }
            }
            // The analytic chain rule (rule 12).
            Curve2::Offset(o) => {
                let (_, _, second) =
                    offset2_derivatives(&o.basis, t, o.distance).unwrap_or_default();
                second
            }
        }
    }

    /// Third derivative at `t` (fallible: nested offsets refuse).
    pub fn third_derivative(&self, t: f64) -> Result<Vector2<f64>, GeomError> {
        match self {
            Curve2::Line(c) => Ok(c.third_derivative()),
            Curve2::Circle(c) => Ok(c.third_derivative(t)),
            Curve2::Ellipse(c) => Ok(c.third_derivative(t)),
            Curve2::Parabola(c) => Ok(c.third_derivative()),
            Curve2::Hyperbola(c) => Ok(c.third_derivative(t)),
            Curve2::Spline(s) => {
                let d = s.third_derivative(t)?;
                Ok(Vector2::new(d.x, d.y))
            }
            Curve2::Trimmed(t2) => {
                let d = t2.basis.third_derivative(t)?;
                Ok(if t2.sense { d } else { -d })
            }
            // A nested offset's third derivative rides the basis fourth
            // derivative - not carried (typed refusal, no corpus case).
            Curve2::Offset(_) => Err(GeomError::OutOfDomain),
        }
    }
}

/// The analytic derivatives of the 2D offset evaluation `P = B + d*n`
/// (`n = J*T/|T|`, `J` the clockwise quarter turn): `(P', P'')` by the
/// chain rule on the unit normal - W = J*T, W' = J*T', W'' = J*T'' with
/// T the basis tangent - no numerical differentiation (chapter 6 rule 12).
/// Returns `(point, first, second)`; the point rides along for callers
/// that want the full evaluation from one basis pass.
pub type Offset2Derivatives = (Point2<f64>, Vector2<f64>, Vector2<f64>);

pub fn offset2_derivatives(
    basis: &Curve2,
    t: f64,
    distance: f64,
) -> Result<Offset2Derivatives, GeomError> {
    let t1 = basis.derivative(t);
    let t2 = basis.second_derivative(t);
    let t3 = basis.third_derivative(t)?;
    let rot = |v: Vector2<f64>| Vector2::new(v.y, -v.x);
    let w = rot(t1);
    let w1 = rot(t2);
    let w2 = rot(t3);
    let m = w.norm();
    if m <= 1e-12 {
        return Err(GeomError::DegenerateDomain);
    }
    let s1 = w.dot(&w1);
    let s2 = w1.dot(&w1);
    let s3 = w.dot(&w2);
    let m3 = m * m * m;
    let n1 = w1 / m - w * (s1 / m3);
    let n2 = w2 / m - w1 * (s1 / m3) - w * ((s2 + 2.0 * s3) / m3) + w * (3.0 * s1 * s1 / (m3 * m));
    let point = offset2_point(basis, t, distance);
    Ok((point, t1 + n1 * distance, t2 + n2 * distance))
}

/// The 2D offset evaluation: `P(u) = B(u) + d * (T.y, -T.x) / |T|`.
pub fn offset2_point(basis: &Curve2, u: f64, distance: f64) -> Point2<f64> {
    let p = basis.point(u);
    let t = basis.derivative(u);
    let norm = t.norm();
    if norm <= 1e-12 {
        return p;
    }
    let n = Vector2::new(t.y, -t.x);
    p + n * (distance / norm)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

    /// The 2D offset normal (T.y, -T.x) is the CLOCKWISE rotation of the
    /// tangent — OUTER for a CCW circle (reference anchor: r=20 offset +10
    /// measures 188.4956).
    #[test]
    fn offset_normal_is_the_clockwise_rotation() {
        let c = Circle2::try_new(Point2::origin(), Vector2::new(1.0, 0.0), None, 20.0).unwrap();
        let ccw = Curve2::Circle(c);
        let p = offset2_point(&ccw, 0.0, 10.0);
        // At u=0 the circle point is (20, 0); the offset lands at (30, 0).
        assert!(
            (p.x - 30.0).abs() < 1e-9 && (p.y - 0.0).abs() < 1e-9,
            "{p:?}"
        );
        // The offset carrier evaluates through the same formula.
        let off = Curve2::Offset(Box::new(OffsetCurve2 {
            basis: ccw.clone(),
            distance: 10.0,
        }));
        let op = off.point(0.0);
        assert!((op.x - 30.0).abs() < 1e-9);
        // A negative distance steps inward.
        let inn = offset2_point(&ccw, 0.0, -10.0);
        assert!((inn.x - 10.0).abs() < 1e-9);
    }

    /// The trimmed 2D carrier with sense=false flips the derivative sign
    /// (the reference's trim reverses for U1 > U2) while the points stay.
    #[test]
    fn trimmed_reversal_flips_derivatives_only() {
        let line = Line2::try_new(Point2::origin(), Vector2::new(1.0, 0.0)).unwrap();
        let forward = Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Line(line.clone()),
            u1: 0.0,
            u2: 5.0,
            sense: true,
        }));
        let reversed = Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Line(line),
            u1: 5.0,
            u2: 0.0,
            sense: false,
        }));
        // This runtime's trimmed carrier: the window (u1, u2) stays in
        // BASIS parameters (the reference's trimmed carrier does not
        // re-base) and sense=false is the reversed
        // TRAVERSAL flag — evaluation stays at the basis parameter, only
        // the derivative direction flips (the converted/length consumers
        // read exactly these two).
        assert_eq!(forward.point(2.0), Point2::new(2.0, 0.0));
        assert_eq!(reversed.point(2.0), Point2::new(2.0, 0.0));
        let df = forward.derivative(2.0);
        assert_eq!(df, Vector2::new(1.0, 0.0));
        assert_eq!(reversed.derivative(2.0), -df);
    }

    #[test]
    fn line_and_circle_evaluate_and_differentiate() {
        let line = Line2::try_new(Point2::new(1.0, 2.0), Vector2::new(3.0, 0.0)).unwrap();
        assert_eq!(line.point(2.0), Point2::new(3.0, 2.0));
        assert_eq!(line.derivative(), Vector2::new(1.0, 0.0));
        assert_eq!(line.second_derivative(), Vector2::zeros());

        let circle = Circle2::try_new(Point2::origin(), Vector2::new(2.0, 0.0), None, 5.0).unwrap();
        assert_eq!(circle.point(0.0), Point2::new(5.0, 0.0));
        // The deterministic trig carries ~1 ulp at the quadrant points.
        let quarter = circle.point(std::f64::consts::FRAC_PI_2);
        assert!((quarter.x - 0.0).abs() < 1e-12 && (quarter.y - 5.0).abs() < 1e-12);
        // The derivative turns with the tangent; the second derivative
        // points inward with magnitude r^2.
        let tangent = circle.derivative(0.0);
        assert!((tangent.x - 0.0).abs() < 1e-12 && (tangent.y - 5.0).abs() < 1e-12);
        let inward = circle.second_derivative(0.0);
        assert!((inward.x + 5.0).abs() < 1e-12 && (inward.y - 0.0).abs() < 1e-12);
    }
}

// ---------------------------------------------------------------------------
// 2D conics — the carrier forms of the reference geometry grids
// ---------------------------------------------------------------------------

/// A 2D ellipse centered at `center`: `P(u) = C + R·cos(u)·X + r·sin(u)·Y`
/// over one full turn (`R` major along `x_dir`, `r` minor along `y_dir`).
#[derive(Debug, Clone, PartialEq)]
pub struct Ellipse2 {
    center: Point2<f64>,
    x_dir: Vector2<f64>,
    y_dir: Vector2<f64>,
    major_radius: f64,
    minor_radius: f64,
}

impl Ellipse2 {
    /// Builds a 2D ellipse; `y_dir` defaults to the +90° turn of `x_dir`.
    pub fn try_new(
        center: Point2<f64>,
        x_dir: Vector2<f64>,
        y_dir: Option<Vector2<f64>>,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        if !(major_radius.is_finite() && major_radius > 0.0)
            || !(minor_radius.is_finite() && minor_radius > 0.0)
        {
            return Err(GeomError::InvalidRadius);
        }
        let norm = x_dir.norm();
        if !norm.is_finite() || norm <= 1e-12 {
            return Err(GeomError::NotOrthonormal);
        }
        let x = x_dir / norm;
        let y = y_dir
            .map(|v| v / v.norm())
            .unwrap_or(Vector2::new(-x.y, x.x));
        Ok(Self {
            center,
            x_dir: x,
            y_dir: y,
            major_radius,
            minor_radius,
        })
    }

    /// Point at eccentric angle `u`.
    pub fn point(&self, u: f64) -> Point2<f64> {
        use ocad_math::deterministic::{cos, sin};
        self.center
            + self.major_radius * cos(u) * self.x_dir
            + self.minor_radius * sin(u) * self.y_dir
    }

    /// The ellipse center.
    pub fn center(&self) -> Point2<f64> {
        self.center
    }

    /// Major radius.
    pub fn major_radius(&self) -> f64 {
        self.major_radius
    }

    /// Minor radius.
    pub fn minor_radius(&self) -> f64 {
        self.minor_radius
    }

    /// Major-axis direction.
    pub fn x_dir(&self) -> Vector2<f64> {
        self.x_dir
    }

    /// Minor-axis direction.
    pub fn y_dir(&self) -> Vector2<f64> {
        self.y_dir
    }

    /// Third derivative at `u`.
    pub fn third_derivative(&self, u: f64) -> Vector2<f64> {
        use ocad_math::deterministic::{cos, sin};
        self.major_radius * sin(u) * self.x_dir - self.minor_radius * cos(u) * self.y_dir
    }

    /// Tangent vector at `u`.
    pub fn derivative(&self, u: f64) -> Vector2<f64> {
        use ocad_math::deterministic::{cos, sin};
        -self.major_radius * sin(u) * self.x_dir + self.minor_radius * cos(u) * self.y_dir
    }

    /// Second derivative at `u`.
    pub fn second_derivative(&self, u: f64) -> Vector2<f64> {
        use ocad_math::deterministic::{cos, sin};
        -self.major_radius * cos(u) * self.x_dir - self.minor_radius * sin(u) * self.y_dir
    }

    /// Whether the frame is direct (the reference's `IsDirect`: the
    /// parameter flip the 2D intersection code applies for indirect
    /// frames).
    pub fn is_direct(&self) -> bool {
        self.x_dir.x * self.y_dir.y - self.x_dir.y * self.y_dir.x >= 0.0
    }
}

/// A 2D parabola with vertex at `vertex` opening along `x_dir` (the focal
/// axis): `P(u) = V + u²/(4f)·X + u·Y`.
#[derive(Debug, Clone, PartialEq)]
pub struct Parabola2 {
    vertex: Point2<f64>,
    x_dir: Vector2<f64>,
    y_dir: Vector2<f64>,
    focal: f64,
}

impl Parabola2 {
    /// Builds a 2D parabola from its vertex, the focal-axis direction, and
    /// the focal length (reference semantics: X = symmetry axis).
    pub fn try_new(
        vertex: Point2<f64>,
        x_dir: Vector2<f64>,
        focal: f64,
    ) -> Result<Self, GeomError> {
        let norm = x_dir.norm();
        if !norm.is_finite() || norm <= 1e-12 {
            return Err(GeomError::NotOrthonormal);
        }
        if !focal.is_finite() || focal <= 0.0 {
            return Err(GeomError::InvalidRadius);
        }
        let x = x_dir / norm;
        Ok(Self {
            vertex,
            x_dir: x,
            y_dir: Vector2::new(-x.y, x.x),
            focal,
        })
    }

    /// Builds a 2D parabola with an explicit Y direction (the reference's
    /// frame semantics) — the transform paths need it because a mirrored
    /// frame's Y is the mirror of the original Y, not a fresh +90 turn.
    pub fn try_new_with_y(
        vertex: Point2<f64>,
        x_dir: Vector2<f64>,
        y_dir: Vector2<f64>,
        focal: f64,
    ) -> Result<Self, GeomError> {
        let norm = x_dir.norm();
        if !norm.is_finite() || norm <= 1e-12 {
            return Err(GeomError::NotOrthonormal);
        }
        if !focal.is_finite() || focal <= 0.0 {
            return Err(GeomError::InvalidRadius);
        }
        Ok(Self {
            vertex,
            x_dir: x_dir / norm,
            y_dir: y_dir / y_dir.norm(),
            focal,
        })
    }

    /// Point at parameter `u`.
    pub fn point(&self, u: f64) -> Point2<f64> {
        self.vertex + (u * u / (4.0 * self.focal)) * self.x_dir + u * self.y_dir
    }

    /// The vertex (the dump "Center" field).
    pub fn vertex(&self) -> Point2<f64> {
        self.vertex
    }

    /// The focal length.
    pub fn focal(&self) -> f64 {
        self.focal
    }

    /// Focal-axis direction.
    pub fn x_dir(&self) -> Vector2<f64> {
        self.x_dir
    }

    /// The directrix-parallel direction.
    pub fn y_dir(&self) -> Vector2<f64> {
        self.y_dir
    }

    /// Whether the frame is direct (the reference's `IsDirect`); the ocad
    /// constructor always builds the direct (+90°) frame.
    pub fn is_direct(&self) -> bool {
        self.x_dir.x * self.y_dir.y - self.x_dir.y * self.y_dir.x >= 0.0
    }

    /// First derivative at `u`.
    pub fn derivative(&self, u: f64) -> Vector2<f64> {
        (u / (2.0 * self.focal)) * self.x_dir + self.y_dir
    }

    /// Second derivative at `u`.
    pub fn second_derivative(&self) -> Vector2<f64> {
        self.x_dir / (2.0 * self.focal)
    }

    /// Constant zero third derivative.
    pub fn third_derivative(&self) -> Vector2<f64> {
        Vector2::zeros()
    }
}

/// A 2D hyperbola centered at `center`: `P(u) = C + R·cosh(u)·X +
/// r·sinh(u)·Y` (main branch `u >= 0`).
#[derive(Debug, Clone, PartialEq)]
pub struct Hyperbola2 {
    center: Point2<f64>,
    x_dir: Vector2<f64>,
    y_dir: Vector2<f64>,
    major_radius: f64,
    minor_radius: f64,
}

impl Hyperbola2 {
    /// Builds a 2D hyperbola; `y_dir` defaults to the +90° turn.
    pub fn try_new(
        center: Point2<f64>,
        x_dir: Vector2<f64>,
        y_dir: Option<Vector2<f64>>,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        if !(major_radius.is_finite() && major_radius > 0.0)
            || !(minor_radius.is_finite() && minor_radius > 0.0)
        {
            return Err(GeomError::InvalidRadius);
        }
        let norm = x_dir.norm();
        if !norm.is_finite() || norm <= 1e-12 {
            return Err(GeomError::NotOrthonormal);
        }
        let x = x_dir / norm;
        let y = y_dir
            .map(|v| v / v.norm())
            .unwrap_or(Vector2::new(-x.y, x.x));
        Ok(Self {
            center,
            x_dir: x,
            y_dir: y,
            major_radius,
            minor_radius,
        })
    }

    /// Point at hyperbolic angle `u`.
    pub fn point(&self, u: f64) -> Point2<f64> {
        self.center
            + ocad_math::deterministic::cosh(u) * self.major_radius * self.x_dir
            + ocad_math::deterministic::sinh(u) * self.minor_radius * self.y_dir
    }

    /// The hyperbola center.
    pub fn center(&self) -> Point2<f64> {
        self.center
    }

    /// Transverse radius.
    pub fn major_radius(&self) -> f64 {
        self.major_radius
    }

    /// Conjugate radius.
    pub fn minor_radius(&self) -> f64 {
        self.minor_radius
    }

    /// Transverse-axis direction.
    pub fn x_dir(&self) -> Vector2<f64> {
        self.x_dir
    }

    /// Conjugate-axis direction.
    pub fn y_dir(&self) -> Vector2<f64> {
        self.y_dir
    }

    /// First derivative at `u`.
    pub fn derivative(&self, u: f64) -> Vector2<f64> {
        ocad_math::deterministic::sinh(u) * self.major_radius * self.x_dir
            + ocad_math::deterministic::cosh(u) * self.minor_radius * self.y_dir
    }

    /// Second derivative at `u`.
    pub fn second_derivative(&self, u: f64) -> Vector2<f64> {
        ocad_math::deterministic::cosh(u) * self.major_radius * self.x_dir
            + ocad_math::deterministic::sinh(u) * self.minor_radius * self.y_dir
    }

    /// Third derivative at `u`.
    pub fn third_derivative(&self, u: f64) -> Vector2<f64> {
        ocad_math::deterministic::sinh(u) * self.major_radius * self.x_dir
            + ocad_math::deterministic::cosh(u) * self.minor_radius * self.y_dir
    }

    /// Whether the frame is direct (`x × y` is the +90° turn, the
    /// reference's `IsDirect` sense the 2D intersection code re-derives).
    pub fn is_direct(&self) -> bool {
        self.x_dir.x * self.y_dir.y - self.x_dir.y * self.y_dir.x >= 0.0
    }

    /// The branch mirrored about the Y axis (the reference's `OtherBranch`:
    /// the X direction reverses and the sense is kept, which negates both
    /// directions).
    pub fn other_branch(&self) -> Self {
        Self {
            center: self.center,
            x_dir: -self.x_dir,
            y_dir: -self.y_dir,
            major_radius: self.major_radius,
            minor_radius: self.minor_radius,
        }
    }
}
