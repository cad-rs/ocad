//! 2D analytic curves (the DRAW curve-carrier runtime, WP0.5): a line by
//! arc length and a full circle by angle, mirroring the 3D forms of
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
    /// is normalized on the way in (the DRAW carrier takes raw numbers).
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
}

/// The curve carried by a DRAW 2D carrier slot: [`Line2`] by arc length,
/// [`Circle2`] by angle, and the B-spline carrier (the 3D rational type
/// reused with z pinned to zero — the 2D conversions of the DRAW runtime
/// produce exactly that).
#[derive(Debug, Clone, PartialEq)]
pub enum Curve2 {
    /// Straight carrier.
    Line(Line2),
    /// Circular carrier.
    Circle(Circle2),
    /// B-spline carrier (z = 0).
    Spline(crate::BSplineCurve),
}

impl Curve2 {
    /// Point at parameter `t`.
    pub fn point(&self, t: f64) -> Point2<f64> {
        match self {
            Curve2::Line(c) => c.point(t),
            Curve2::Circle(c) => c.point(t),
            Curve2::Spline(s) => {
                let p = s.point(t).unwrap_or_default();
                Point2::new(p.x, p.y)
            }
        }
    }

    /// First derivative at `t`.
    pub fn derivative(&self, t: f64) -> Vector2<f64> {
        match self {
            Curve2::Line(c) => c.derivative(),
            Curve2::Circle(c) => c.derivative(t),
            Curve2::Spline(s) => {
                let d = s.derivative(t).unwrap_or_default();
                Vector2::new(d.x, d.y)
            }
        }
    }

    /// Second derivative at `t`.
    pub fn second_derivative(&self, t: f64) -> Vector2<f64> {
        match self {
            Curve2::Line(c) => c.second_derivative(),
            Curve2::Circle(c) => c.second_derivative(t),
            Curve2::Spline(s) => {
                let d = s.second_derivative(t).unwrap_or_default();
                Vector2::new(d.x, d.y)
            }
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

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
