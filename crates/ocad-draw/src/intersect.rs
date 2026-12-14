//! The `intersect` DRAW command over the surface-surface engine — the
//! reference's surface-surface intersection dispatch, parameter for
//! parameter: `intersect result surf1 surf2 [tolerance]` stores the
//! section curves as `result` (a single curve) or `result_1`,
//! `result_2`, ... (several), RETURNS the stored names (the corpus
//! captures them with `set`), and reports the reference's no-result
//! text when the pair yields none.

use ocad_brep::Curve3;
use ocad_geom::GeomError;
use ocad_math::Tolerances;

use crate::session::{CarrierSurface, Session};

// ---------------------------------------------------------------------------
// The swept-carrier port: the parametric view of the session's surfaces
// (docs/tech-selection.md §31). Analytic kinds never route here — the
// dispatcher sends them to the exact ladder and the implicit-implicit
// marching tier instead.
// ---------------------------------------------------------------------------

/// The parametric view of one session surface carrier.
struct SurfacePort<'a> {
    surface: &'a ocad_brep::Surface,
    /// The accessible window in basis parameters (the trim view), already
    /// intersected with the natural domain by [`swept_port`].
    win: ((f64, f64), (f64, f64)),
}

impl<'a> ocad_geomalgo::ParamSurface for SurfacePort<'a> {
    fn point(&self, u: f64, v: f64) -> Result<nalgebra::Point3<f64>, GeomError> {
        surface_point(self.surface, u, v)
    }

    fn derivatives(
        &self,
        u: f64,
        v: f64,
    ) -> Result<(nalgebra::Vector3<f64>, nalgebra::Vector3<f64>), GeomError> {
        surface_derivatives(self.surface, u, v)
    }

    fn window(&self) -> ((f64, f64), (f64, f64)) {
        self.win
    }

    fn u_period(&self) -> Option<f64> {
        match self.surface {
            ocad_brep::Surface::Revolution(_) => Some(std::f64::consts::TAU),
            _ => None,
        }
    }

    fn window_near(&self, target: nalgebra::Point3<f64>, scale: f64) -> ((f64, f64), (f64, f64)) {
        // The ruled axis of an extrusion clips against the work box: the
        // projection parameters of `target` onto the ruling lines (the
        // reference's infinite-domain trimming intent).
        if let ocad_brep::Surface::Extrusion(e) = self.surface {
            let (u, _) = self.win;
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for k in 0..=8 {
                let t = u.0 + (u.1 - u.0) * k as f64 / 8.0;
                if let Ok(b) = e.basis.point(t) {
                    let s = (target - b).dot(&e.dir);
                    lo = lo.min(s);
                    hi = hi.max(s);
                }
            }
            if lo.is_finite() && hi.is_finite() {
                return (u, (lo - scale, hi + scale));
            }
        }
        self.win
    }

    fn anchor(&self) -> nalgebra::Point3<f64> {
        let ((u0, u1), (v0, v1)) = self.win;
        // Unbounded axes take 0 as their representative value (a ruled
        // carrier's anchor is its basis position, not a window midpoint).
        let um = finite_mid(u0, u1);
        let vm = finite_mid(v0, v1);
        surface_point(self.surface, um, vm).unwrap_or(nalgebra::Point3::origin())
    }

    fn extent_hint(&self) -> f64 {
        // The window's sampled reach around the anchor.
        let ((u0, u1), (v0, v1)) = self.win;
        let anchor = self.anchor();
        let mut reach = 1.0f64;
        for i in 0..=4 {
            for j in 0..=4 {
                let u = finite_axis(u0, u1, i as f64 / 4.0);
                let v = finite_axis(v0, v1, j as f64 / 4.0);
                if let Ok(p) = surface_point(self.surface, u, v) {
                    if p.iter().all(|c| c.is_finite()) {
                        reach = reach.max((p - anchor).norm());
                    }
                }
            }
        }
        reach
    }
}

/// The midpoint of a window axis, with unbounded axes standing at 0.
fn finite_mid(lo: f64, hi: f64) -> f64 {
    if lo.is_finite() && hi.is_finite() {
        0.5 * (lo + hi)
    } else {
        0.0
    }
}

/// A sampled window-axis value, with unbounded axes standing at 0.
fn finite_axis(lo: f64, hi: f64, frac: f64) -> f64 {
    if lo.is_finite() && hi.is_finite() {
        lo + (hi - lo) * frac
    } else {
        0.0
    }
}

fn surface_point(
    surface: &ocad_brep::Surface,
    u: f64,
    v: f64,
) -> Result<nalgebra::Point3<f64>, GeomError> {
    match surface {
        ocad_brep::Surface::Revolution(s) => s.point(u, v).map_err(|_| GeomError::OutOfDomain),
        ocad_brep::Surface::Extrusion(s) => s.point(u, v).map_err(|_| GeomError::OutOfDomain),
        ocad_brep::Surface::Spline(s) => s.point(u, v),
        _ => Err(GeomError::OutOfDomain),
    }
}

fn surface_derivatives(
    surface: &ocad_brep::Surface,
    u: f64,
    v: f64,
) -> Result<(nalgebra::Vector3<f64>, nalgebra::Vector3<f64>), GeomError> {
    match surface {
        ocad_brep::Surface::Revolution(s) => {
            let du = s.u_derivative(u, v).map_err(|_| GeomError::OutOfDomain)?;
            let dv = s.v_derivative(u, v).map_err(|_| GeomError::OutOfDomain)?;
            Ok((du, dv))
        }
        ocad_brep::Surface::Extrusion(s) => {
            let du = s.u_derivative(u).map_err(|_| GeomError::OutOfDomain)?;
            Ok((du, s.v_derivative()))
        }
        ocad_brep::Surface::Spline(s) => {
            let du = s.u_derivative(u, v)?;
            let dv = s.v_derivative(u, v)?;
            Ok((du, dv))
        }
        _ => Err(GeomError::OutOfDomain),
    }
}

/// The port view of one carrier: `None` for kinds the parametric tier
/// does not carry (offset surfaces and other future variants).
fn swept_port(
    surface: &ocad_brep::Surface,
    trim: Option<(f64, f64, f64, f64)>,
) -> Option<SurfacePort<'_>> {
    // The natural window per carried kind.
    let natural: ((f64, f64), (f64, f64)) = match surface {
        ocad_brep::Surface::Revolution(s) => ((0.0, std::f64::consts::TAU), s.v_domain()),
        ocad_brep::Surface::Extrusion(s) => (s.u_domain(), (f64::NEG_INFINITY, f64::INFINITY)),
        ocad_brep::Surface::Spline(s) => s.domain(),
        _ => return None,
    };
    // Intersect the trim window axis by axis (finite bounds only).
    let clip_axis = |nat: (f64, f64), trim: Option<(f64, f64)>| -> (f64, f64) {
        match trim {
            Some((lo, hi)) if lo.is_finite() && hi.is_finite() => (nat.0.max(lo), nat.1.min(hi)),
            _ => nat,
        }
    };
    let win = match trim {
        Some((u1, u2, v1, v2)) => (
            clip_axis(natural.0, Some((u1, u2))),
            clip_axis(natural.1, Some((v1, v2))),
        ),
        None => natural,
    };
    Some(SurfacePort { surface, win })
}

/// The full pair dispatch behind the `intersect` command (the command and
/// the truth-pin tests share this one path): the exact ladder and the
/// implicit-implicit tier for analytic pairs, the implicit-parametric walk
/// for mixed pairs, the joint walk for swept pairs.
pub fn pair_result(
    a: &CarrierSurface,
    b: &CarrierSurface,
    tol: f64,
) -> Result<ocad_geomalgo::SurfacePairResult, String> {
    let mut tolerances = Tolerances::spike();
    tolerances.linear = tol.max(1.0e-12);
    let (oa, ob) = (a.surface.analytic(), b.surface.analytic());
    match (oa, ob) {
        (Some(x), Some(y)) => {
            ocad_geomalgo::intersect_analytic(&x, &y, &tolerances).map_err(|e| e.to_string())
        }
        (Some(x), None) => match swept_port(&b.surface, b.window) {
            Some(port) => {
                ocad_geomalgo::march_imp_param(&x, &port, &tolerances).map_err(|e| e.to_string())
            }
            None => Err("no intersection engine for this pair".to_string()),
        },
        (None, Some(y)) => match swept_port(&a.surface, a.window) {
            Some(port) => {
                ocad_geomalgo::march_imp_param(&y, &port, &tolerances).map_err(|e| e.to_string())
            }
            None => Err("no intersection engine for this pair".to_string()),
        },
        (None, None) => match (
            swept_port(&a.surface, a.window),
            swept_port(&b.surface, b.window),
        ) {
            (Some(pa), Some(pb)) => {
                ocad_geomalgo::march_param_pair(&pa, &pb, &tolerances).map_err(|e| e.to_string())
            }
            _ => Err("no intersection engine for this pair".to_string()),
        },
    }
}

/// The section curve as a stored carrier curve.
pub(crate) fn as_curve(section: ocad_geomalgo::SectionCurve) -> Curve3 {
    match section {
        ocad_geomalgo::SectionCurve::Line(l) => Curve3::Line(l),
        ocad_geomalgo::SectionCurve::Circle(c) => Curve3::Circle(c),
        ocad_geomalgo::SectionCurve::Ellipse(e) => Curve3::Ellipse(e),
        ocad_geomalgo::SectionCurve::Parabola(par) => Curve3::Parabola(par),
        ocad_geomalgo::SectionCurve::Hyperbola(hyp) => Curve3::Hyperbola(hyp),
        ocad_geomalgo::SectionCurve::Spline(s) => Curve3::Spline(s),
    }
}

pub fn intersect(session: &mut Session, args: &[String]) -> Result<String, String> {
    // The reference's arity ladder: 4/5 words (bare + optional
    // tolerance), 8/9 (starting point), 12/13 (windows). The window and
    // starting-point forms only refine the search; the engine runs the
    // bare pair and the extras are accepted and ignored.
    if !matches!(args.len(), 3 | 4 | 7 | 8 | 11 | 12) {
        return Err("Syntax error: wrong number of arguments".to_string());
    }
    let (result, first, second) = (args[0].clone(), args[1].clone(), args[2].clone());
    let Some(carrier1) = session.surface(&first) else {
        return Err(format!("{first} is not a surface"));
    };
    let Some(carrier2) = session.surface(&second) else {
        return Err(format!("{second} is not a surface"));
    };
    let tol = if args.len() == 4 {
        crate::session::real(session, &args[3])?
    } else {
        1.0e-7
    };
    match pair_result(&carrier1, &carrier2, tol) {
        Ok(ocad_geomalgo::SurfacePairResult::Curves(curves)) if !curves.is_empty() => {
            let mut names = Vec::with_capacity(curves.len());
            if curves.len() == 1 {
                session.set_curve(&result, as_curve(curves.into_iter().next().unwrap()));
                names.push(result);
            } else {
                for (k, curve) in curves.into_iter().enumerate() {
                    let name = format!("{result}_{}", k + 1);
                    session.set_curve(&name, as_curve(curve));
                    names.push(name);
                }
            }
            Ok(names.join(" "))
        }
        _ => Err("No intersections found!\n".to_string()),
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::session::{CarrierSurface, Session};
    use ocad_brep::Surface;

    /// The reference dispatch contract: two curves store as `r_1`/`r_2`
    /// and the command returns the name list (the capture convention the
    /// corpus's `set info [intersect ...]` rides on).
    #[test]
    fn parallel_offset_cylinders_store_and_return_two_names() {
        let mut s = Session::new();
        let axis = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let (x, y) = (
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
        );
        s.set_surface(
            "c1",
            CarrierSurface {
                surface: Surface::Cylinder(
                    ocad_geom::Cylinder::try_new(
                        nalgebra::Point3::new(0.0, 0.0, 0.0),
                        axis,
                        x,
                        y,
                        5.0,
                    )
                    .unwrap(),
                ),
                window: None,
            },
        );
        s.set_surface(
            "c2",
            CarrierSurface {
                surface: Surface::Cylinder(
                    ocad_geom::Cylinder::try_new(
                        nalgebra::Point3::new(6.0, 0.0, 0.0),
                        axis,
                        x,
                        y,
                        5.0,
                    )
                    .unwrap(),
                ),
                window: None,
            },
        );
        let out = intersect(&mut s, &["r".into(), "c1".into(), "c2".into()]).unwrap();
        assert_eq!(out, "r_1 r_2");
        assert!(s.curve("r_1").is_some() && s.curve("r_2").is_some());
        assert!(
            s.curve("r").is_none(),
            "two curves never store the bare name"
        );
    }

    /// Disjoint surfaces answer the reference's no-result text through
    /// the error channel (the corpus's catch{} frames).
    #[test]
    fn disjoint_pair_reports_no_intersections() {
        let mut s = Session::new();
        let axis = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let (x, y) = (
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
        );
        s.set_surface(
            "c1",
            CarrierSurface {
                surface: Surface::Cylinder(
                    ocad_geom::Cylinder::try_new(
                        nalgebra::Point3::new(0.0, 0.0, 0.0),
                        axis,
                        x,
                        y,
                        1.0,
                    )
                    .unwrap(),
                ),
                window: None,
            },
        );
        s.set_surface(
            "c2",
            CarrierSurface {
                surface: Surface::Cylinder(
                    ocad_geom::Cylinder::try_new(
                        nalgebra::Point3::new(50.0, 0.0, 0.0),
                        axis,
                        x,
                        y,
                        1.0,
                    )
                    .unwrap(),
                ),
                window: None,
            },
        );
        let err = intersect(&mut s, &["r".into(), "c1".into(), "c2".into()]).unwrap_err();
        assert!(err.contains("No intersections found"));
    }

    /// The perpendicular plane cut stores the exact circle under the
    /// bare name (a single curve never gains the _1 suffix).
    #[test]
    fn single_curve_stores_under_the_bare_name() {
        let mut s = Session::new();
        s.set_surface(
            "pl",
            CarrierSurface {
                surface: Surface::Plane(
                    ocad_geom::Plane::try_new(
                        nalgebra::Point3::new(0.0, 0.0, 4.0),
                        nalgebra::Vector3::new(1.0, 0.0, 0.0),
                        nalgebra::Vector3::new(0.0, 1.0, 0.0),
                    )
                    .unwrap(),
                ),
                window: None,
            },
        );
        let axis = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let (x, y) = (
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
        );
        s.set_surface(
            "c",
            CarrierSurface {
                surface: Surface::Cylinder(
                    ocad_geom::Cylinder::try_new(
                        nalgebra::Point3::new(0.0, 0.0, 0.0),
                        axis,
                        x,
                        y,
                        3.0,
                    )
                    .unwrap(),
                ),
                window: None,
            },
        );
        let out = intersect(&mut s, &["r".into(), "pl".into(), "c".into()]).unwrap();
        assert_eq!(out, "r");
        assert!(s.curve("r").is_some());
    }
}
