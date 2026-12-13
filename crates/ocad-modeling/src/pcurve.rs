//! The pcurve adapter (docs/tech-selection.md §26, layer 3): the 2D image
//! of one curve traversal on one face, through the static branch contract.
//!
//! On a u-periodic surface (a cylinder wall) every edge traversal has
//! exactly ONE pcurve copy, and its u-branch is a *placement decision* the
//! caller supplies: the face arrangement builder walks each ring in
//! traversal order carrying the running u cursor, so copies join up
//! exactly where the previous copy exited. The static forms:
//!
//! - **meridian** (a ruling along the axis): a vertical segment at the
//!   entry branch — a seam edge traversed twice lands its two copies on
//!   the two branch lines `u` and `u + tau` by ring continuity alone;
//! - **full turn** (a closed periodic edge): ONE copy spanning the whole
//!   width, `entry -> entry ± tau` — its two endpoints are DISTINCT
//!   arrangement nodes even though the 3D endpoints are one vertex, which
//!   is what kills the degenerate seam round-trips;
//! - **arc**: one unwrapped horizontal segment;
//! - **direct** (non-periodic face): the exact uv image with the true 2D
//!   carrier payload.
//!
//! All coordinates are exact: the entry branch is passed in, the exit is
//! entry ± an exact advance, and the non-u coordinates come straight from
//! the surface parametrization. Nothing here wraps, normalizes, or
//! re-derives a branch from vertex identity — that policy is the caller's.

use nalgebra::{Point2, Point3, Vector2};

use ocad_brep::{Curve3, EdgeGeometry, Surface};
use ocad_geom::{Circle2, Curve2, GeomError, Line2, ParamCurve3};
use ocad_math::Tolerances;

/// Which static form a pcurve copy took (the branch contract's outcomes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PcurveForm {
    /// A ruling along the axis: vertical segment at the entry branch.
    Meridian,
    /// A closed periodic edge: one full-width traversal.
    FullTurn,
    /// A partial arc: one unwrapped horizontal segment.
    Arc,
    /// A non-periodic face: the direct uv image.
    Direct,
}

/// One pcurve copy: the exact traversal endpoints in face uv, the static
/// form, the 2D payload (for exact area work), and whether the traversal
/// runs along the carrier's own parametrization (the raw-orientation fact
/// rebuild translates back).
#[derive(Debug, Clone)]
pub struct PcurveCopy {
    /// Traversal start in face uv (exact).
    pub from: (f64, f64),
    /// Traversal end in face uv (exact).
    pub to: (f64, f64),
    /// The static form.
    pub form: PcurveForm,
    /// The 2D carrier payload in the copy's frame.
    pub curve: Curve2,
    /// Whether the traversal runs along the carrier's own parametrization.
    pub along_raw: bool,
}

/// The surface's uv reader (the parametrization the pcurve lives in).
type ToUv<'a> = dyn Fn(&Point3<f64>) -> Result<(f64, f64), PcurveError> + 'a;

/// A pcurve failure: geometry the static contract does not cover yet, or a
/// surface evaluation error.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum PcurveError {
    /// A carrier/face pair the branch contract does not cover (typed until
    /// the pipeline grows it).
    #[error("pcurve contract does not cover this geometry: {0}")]
    Unsupported(&'static str),
    /// A surface or curve evaluation failed.
    #[error("pcurve evaluation failed")]
    Evaluation,
}

impl From<GeomError> for PcurveError {
    fn from(_: GeomError) -> Self {
        PcurveError::Evaluation
    }
}

/// The pcurve view of one curve traversal on one face: `edge + face -> 2D
/// endpoints and traversal direction` (the pcurve role of the reference's
/// adaptor pair). `curve`/`range` carry the piece — an edge geometry, or a
/// section piece's trimmed curve; both are one curve over one range.
#[derive(Debug, Clone, Copy)]
pub struct EdgePcurve<'a> {
    surface: &'a Surface,
    curve: &'a Curve3,
    range: (f64, f64),
    sense: ocad_topo::Sense,
}

impl<'a> EdgePcurve<'a> {
    /// The pcurve view of one edge use on `surface` (orientation from the
    /// consuming loop use).
    pub fn new(surface: &'a Surface, geometry: &'a EdgeGeometry, sense: ocad_topo::Sense) -> Self {
        Self::on_curve(surface, &geometry.curve, geometry.range, sense)
    }

    /// The pcurve view of a bare trimmed piece on `surface` (a section
    /// piece; same static forms, no edge identity).
    pub fn on_curve(
        surface: &'a Surface,
        curve: &'a Curve3,
        range: (f64, f64),
        sense: ocad_topo::Sense,
    ) -> Self {
        Self {
            surface,
            curve,
            range,
            sense,
        }
    }

    /// The static-branch copy for this traversal entering at `entry_u` (the
    /// u the traversal arrives at; the caller's placement decision). The
    /// exit branch is `entry_u` advanced by the traversal's exact sweep.
    pub fn copy(&self, entry_u: f64, t: &Tolerances) -> Result<PcurveCopy, PcurveError> {
        let to_uv = |p: &Point3<f64>| -> Result<(f64, f64), PcurveError> {
            ocad_topoalgo::surface_to_uv(self.surface, *p).map_err(|_| PcurveError::Evaluation)
        };
        match (self.surface, self.curve) {
            // Cylinder wall: the three periodic static forms.
            (Surface::Cylinder(cyl), Curve3::Line(line)) => {
                let axis = cyl.axis();
                if line.derivative().cross(&axis).norm() > t.linear {
                    return Err(PcurveError::Unsupported(
                        "non-axial line on a cylinder wall",
                    ));
                }
                let (p0, p1) = (line.point(self.range.0), line.point(self.range.1));
                let v0 = to_uv(&p0)?.1;
                let v1 = to_uv(&p1)?.1;
                let (from, to) = if self.sense.is_forward() {
                    ((entry_u, v0), (entry_u, v1))
                } else {
                    ((entry_u, v1), (entry_u, v0))
                };
                self.segment_copy(from, to, PcurveForm::Meridian)
            }
            (Surface::Cylinder(cyl), Curve3::Circle(circle)) => {
                let span = self.range.1 - self.range.0;
                let winding = circle.normal().dot(&cyl.axis()).signum();
                let sweep = if self.sense.is_forward() { span } else { -span };
                if span >= std::f64::consts::TAU - t.angular {
                    let v = to_uv(&circle.point(self.range.0))?.1;
                    let exit = entry_u + winding * std::f64::consts::TAU * self.dir_sign();
                    let from = (entry_u, v);
                    let to = (exit, v);
                    self.segment_copy(from, to, PcurveForm::FullTurn)
                } else {
                    let p0 = circle.point(self.range.0);
                    let p1 = circle.point(self.range.1);
                    let v0 = to_uv(&p0)?.1;
                    let v1 = to_uv(&p1)?.1;
                    let (from, to) = if self.sense.is_forward() {
                        ((entry_u, v0), (entry_u + winding * sweep, v1))
                    } else {
                        ((entry_u, v1), (entry_u + winding * sweep, v0))
                    };
                    self.segment_copy(from, to, PcurveForm::Arc)
                }
            }
            // Non-periodic face: the direct uv image.
            (surface, curve) => self.direct_copy(surface, curve, &to_uv, t),
        }
    }

    /// The traversal direction along the raw parametrization: +1 forward,
    /// -1 backward.
    fn dir_sign(&self) -> f64 {
        if self.sense.is_forward() { 1.0 } else { -1.0 }
    }

    /// The direct (non-periodic) copy: exact uv endpoints and the true 2D
    /// carrier payload (a circular arc on a plane keeps a circular
    /// pcurve, so exact area work sees the segment correction).
    fn direct_copy(
        &self,
        surface: &Surface,
        curve: &Curve3,
        to_uv: &ToUv,
        t: &Tolerances,
    ) -> Result<PcurveCopy, PcurveError> {
        let p0 = curve
            .value(self.range.0)
            .map_err(|_| PcurveError::Evaluation)?;
        let p1 = curve
            .value(self.range.1)
            .map_err(|_| PcurveError::Evaluation)?;
        let (uv0, uv1) = (to_uv(&p0)?, to_uv(&p1)?);
        let (from, to) = if self.sense.is_forward() {
            (uv0, uv1)
        } else {
            (uv1, uv0)
        };
        let payload = match (surface, curve) {
            (Surface::Plane(plane), Curve3::Circle(circle)) => {
                // The plane's orthonormal uv maps the 3D circle to a uv
                // circle: same radius, frame = the circle's axes read in
                // the plane's uv basis.
                let center = to_uv(&circle.center())?;
                let x3 = circle.x_dir();
                let y3 = circle.y_dir();
                let px = plane.u_dir();
                let py = plane.v_dir();
                let uv_x = Vector2::new(x3.dot(&px), x3.dot(&py));
                let uv_y = Vector2::new(y3.dot(&px), y3.dot(&py));
                Curve2::Circle(
                    Circle2::try_new(
                        Point2::new(center.0, center.1),
                        uv_x,
                        Some(uv_y),
                        circle.radius(),
                    )
                    .map_err(|_| PcurveError::Evaluation)?,
                )
            }
            _ => {
                let d = (to.0 - from.0, to.1 - from.1);
                let n = (d.0 * d.0 + d.1 * d.1).sqrt();
                if n <= t.linear {
                    return Err(PcurveError::Unsupported("degenerate direct pcurve"));
                }
                Curve2::Line(
                    Line2::try_new(Point2::new(from.0, from.1), Vector2::new(d.0 / n, d.1 / n))
                        .map_err(|_| PcurveError::Evaluation)?,
                )
            }
        };
        Ok(PcurveCopy {
            from,
            to,
            form: PcurveForm::Direct,
            curve: payload,
            along_raw: self.sense.is_forward(),
        })
    }

    /// Assembles a wall-form copy with its 2D segment payload (the wall
    /// forms are straight in uv; the exact geometry lives in the
    /// endpoints — the payload serves generic consumers only).
    fn segment_copy(
        &self,
        from: (f64, f64),
        to: (f64, f64),
        form: PcurveForm,
    ) -> Result<PcurveCopy, PcurveError> {
        let d = Vector2::new(to.0 - from.0, to.1 - from.1);
        let n = d.norm();
        let dir = if n > 0.0 {
            d / n
        } else {
            Vector2::new(1.0, 0.0)
        };
        // `dir` is unit by construction, so the carrier constructor only
        // refuses on non-finite arithmetic; surface that as an evaluation
        // failure instead of panicking.
        let payload = Line2::try_new(Point2::new(from.0, from.1), dir)
            .map_err(|_| PcurveError::Evaluation)?;
        Ok(PcurveCopy {
            from,
            to,
            form,
            curve: Curve2::Line(payload),
            along_raw: self.sense.is_forward(),
        })
    }
}

/// Unwraps `raw` to the representative nearest `base` modulo one full
/// turn (the branch-window helper of the arrangement builder).
pub fn unwrap_to_branch(raw: f64, base: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    let offset = (raw - base).rem_euclid(tau);
    base + if offset > std::f64::consts::PI {
        offset - tau
    } else {
        offset
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::Vector3;
    use ocad_geom::Cylinder;

    fn wall() -> Surface {
        Surface::Cylinder(
            Cylinder::try_new(
                Point3::new(0.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                20.0,
            )
            .unwrap(),
        )
    }

    fn plane_face() -> Surface {
        Surface::Plane(
            ocad_geom::Plane::try_new(
                Point3::new(0.0, 0.0, 50.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
            )
            .unwrap(),
        )
    }

    fn t() -> Tolerances {
        Tolerances::spike()
    }

    fn seam_line(z0: f64) -> Curve3 {
        Curve3::Line(
            ocad_geom::Line3::try_new(Point3::new(20.0, 0.0, z0), Vector3::new(0.0, 0.0, 1.0))
                .unwrap(),
        )
    }

    /// Meridian copy: vertical segment at the entry branch, endpoints
    /// exact in v; the backward use reverses it; the branch is the
    /// caller's placement decision (u=0 and u=tau both valid).
    #[test]
    fn meridian_copies_follow_the_entry_branch() {
        let line = seam_line(0.0);
        let face = wall();
        let forward = EdgePcurve::on_curve(&face, &line, (0.0, 50.0), ocad_topo::Sense::Forward);
        let c = forward.copy(0.0, &t()).unwrap();
        assert_eq!(c.form, PcurveForm::Meridian);
        assert_eq!(c.from, (0.0, 0.0));
        assert_eq!(c.to, (0.0, 50.0));
        assert!(c.along_raw);

        let backward = EdgePcurve::on_curve(&face, &line, (0.0, 50.0), ocad_topo::Sense::Reversed);
        let c = backward.copy(0.0, &t()).unwrap();
        assert_eq!(c.from, (0.0, 50.0));
        assert_eq!(c.to, (0.0, 0.0));
        assert!(!c.along_raw);

        // The tau branch is the caller's decision; endpoints carry it.
        let c = forward.copy(std::f64::consts::TAU, &t()).unwrap();
        assert_eq!(c.from, (std::f64::consts::TAU, 0.0));
        assert_eq!(c.to, (std::f64::consts::TAU, 50.0));
    }

    /// Full-turn copy: one full-width traversal, entry -> entry ± tau at
    /// constant v; the two endpoints are distinct nodes even though the
    /// 3D endpoints coincide.
    #[test]
    fn full_turn_copies_span_the_whole_width() {
        let circle = Curve3::Circle(
            ocad_geom::Circle3::try_new(
                Point3::new(0.0, 0.0, 50.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                20.0,
            )
            .unwrap(),
        );
        let tau = std::f64::consts::TAU;
        let face = wall();
        let forward = EdgePcurve::on_curve(&face, &circle, (0.0, tau), ocad_topo::Sense::Forward);
        let c = forward.copy(0.0, &t()).unwrap();
        assert_eq!(c.form, PcurveForm::FullTurn);
        assert_eq!(c.from, (0.0, 50.0));
        assert_eq!(c.to, (tau, 50.0));
        assert!(c.along_raw);

        // Backward use entering at tau sweeps back to 0.
        let backward = EdgePcurve::on_curve(&face, &circle, (0.0, tau), ocad_topo::Sense::Reversed);
        let c = backward.copy(tau, &t()).unwrap();
        assert_eq!(c.from, (tau, 50.0));
        assert_eq!(c.to, (0.0, 50.0));
        assert!(!c.along_raw);
    }

    /// Arc copy: one unwrapped horizontal segment advanced by the
    /// winding-signed sweep.
    #[test]
    fn arc_copies_unwrap_by_the_sweep() {
        let circle = Curve3::Circle(
            ocad_geom::Circle3::try_new(
                Point3::new(0.0, 0.0, 50.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                20.0,
            )
            .unwrap(),
        );
        let face = wall();
        let forward = EdgePcurve::on_curve(&face, &circle, (0.0, 1.5), ocad_topo::Sense::Forward);
        let c = forward.copy(0.0, &t()).unwrap();
        assert_eq!(c.form, PcurveForm::Arc);
        assert_eq!(c.from, (0.0, 50.0));
        assert_eq!(c.to, (1.5, 50.0));

        let backward = EdgePcurve::on_curve(&face, &circle, (0.0, 1.5), ocad_topo::Sense::Reversed);
        let c = backward.copy(1.5, &t()).unwrap();
        assert_eq!(c.from, (1.5, 50.0));
        assert_eq!(c.to, (0.0, 50.0));
    }

    /// Direct copy on a plane: exact uv endpoints; a circular arc keeps a
    /// circular payload with the true radius; a line keeps a linear one.
    #[test]
    fn direct_copies_keep_true_payloads_on_planes() {
        let circle3 = ocad_geom::Circle3::try_new(
            Point3::new(0.0, 0.0, 50.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            20.0,
        )
        .unwrap();
        let arc = Curve3::Circle(circle3);
        let face = plane_face();
        let view = EdgePcurve::on_curve(
            &face,
            &arc,
            (0.0, std::f64::consts::FRAC_PI_2),
            ocad_topo::Sense::Forward,
        );
        let c = view.copy(0.0, &t()).unwrap();
        assert_eq!(c.form, PcurveForm::Direct);
        assert_eq!(c.from, (20.0, 0.0));
        // Quarter point at angle pi/2: (0, 20) in 3D -> uv (0, 20). The
        // endpoint is as exact as the carrier evaluation (the quarter
        // angle's cosine residue ~1e-15 rides through).
        assert!((c.to.0 - 0.0).abs() < 1e-12 && c.to.1 == 20.0);
        match &c.curve {
            Curve2::Circle(c2) => {
                assert_eq!(c2.radius(), 20.0);
                assert_eq!(*c2.center(), *Point2::new(0.0, 0.0));
            }
            other => panic!("expected a circular payload, got {other:?}"),
        }

        let line = Curve3::Line(
            ocad_geom::Line3::try_new(Point3::new(0.0, 0.0, 50.0), Vector3::new(1.0, 0.0, 0.0))
                .unwrap(),
        );
        let view = EdgePcurve::on_curve(&face, &line, (0.0, 5.0), ocad_topo::Sense::Forward);
        let c = view.copy(0.0, &t()).unwrap();
        assert_eq!(c.from, (0.0, 0.0));
        assert_eq!(c.to, (5.0, 0.0));
        assert!(matches!(c.curve, Curve2::Line(_)));
    }

    /// The branch-window helper: unwrap to the nearest representative.
    #[test]
    fn unwrap_to_branch_picks_the_nearest_turn() {
        let tau = std::f64::consts::TAU;
        assert_eq!(unwrap_to_branch(0.3, 0.0), 0.3);
        // Non-axis representatives carry the tau arithmetic's rounding;
        // the helper promises the nearest turn, within an ulp.
        assert!((unwrap_to_branch(tau - 0.1, 0.3) + 0.1).abs() < 1e-12);
        assert!((unwrap_to_branch(0.1, tau - 0.1) - (tau + 0.1)).abs() < 1e-12);
    }
}
