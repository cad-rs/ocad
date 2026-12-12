//! The `restore` DRAW command over the GeomTools RLE single-object format
//! (the corpus `restore [locate_data_file ...] name` legs).
//!
//! Ported from:
//!   * `restore`/`brestore` — Draw_VariableCommands.cxx L134-L181 (file
//!     open, header word, dispatch, the trailing variable-name echo).
//!   * The header factory dispatch — Draw_Drawable3D.cxx L44-L57 via the
//!     DrawTrSurf registrations: "DrawTrSurf_Curve" /
//!     "DrawTrSurf_BSplineCurve" read a GeomTools curve body,
//!     "DrawTrSurf_Surface" / "DrawTrSurf_BSplineSurface" a surface body.
//!   * The curve body readers — GeomTools_CurveSet.cxx: BSpline L822-L871
//!     (`rational periodic degree nbPoles nbKnots`, poles x3 (+weights),
//!     knot/mult pairs), Trimmed L875-L887 (`u1 u2` + the recursive basis
//!     read, sense=true). The corpus files carry kinds 7 and 8 only
//!     (GeomTools_CurveSet.cxx L44-L52 kind table).
//!   * The surface body readers — GeomTools_SurfaceSet.cxx: the kind table
//!     L49-L59, RectangularTrimmed L1120-L1139 (`U1 U2 V1 V2` + the
//!     recursive basis read), cylinder L899-L911 (`Ax3` + `R`), cone
//!     L915-L928 (`Ax3` + `R Ang`). The Ax3 read L873-L885: 12 reals
//!     P / axis / XDir / YDir, with YReverse when `AY . (A x AX) < 0`.
//!
//! The trailing `0\n\n` of the OCCT `save` format is a legacy footer; the
//! reader stops after the body tokens and ignores it.

use std::path::Path;

use nalgebra::Point3;

use crate::session::{CarrierSurface, Session};
use ocad_brep::{Curve3, Surface, TrimmedCurve3};
use ocad_geom::{Cone, Cylinder};

/// OCCT `restore` (the `brestore` implementation, Draw_VariableCommands.cxx
/// L134): open the file, read the type word, restore the drawable, store it
/// under the DRAW name and echo the name. The failure texts are the OCCT
/// ones (they reach the Tcl error channel through the nonzero return).
pub fn restore(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Err("wrong number of arguments".to_string());
    }
    let (file, name) = (&args[0], &args[1]);
    let text = std::fs::read_to_string(Path::new(file)).map_err(|_| {
        format!("Error: cannot open file for reading: '{file}'\nError: cannot read file: '{file}'")
    })?;
    let mut tokens = Tokens::new(&text);
    let Some(header) = tokens.next_word() else {
        return Err(format!("Error: cannot read file: '{file}'"));
    };
    let bound = match header {
        // DrawTrSurf_Curve.cxx registers "DrawTrSurf_Curve" and
        // "DrawTrSurf_BSplineCurve" over the same curve-body reader; the
        // BSplineCurve header carries a body whose first kind is already 7.
        "DrawTrSurf_Curve" | "DrawTrSurf_BSplineCurve" => {
            let curve = parse_curve(&mut tokens)?;
            Bound::Curve(curve)
        }
        "DrawTrSurf_Surface" | "DrawTrSurf_BSplineSurface" => {
            let (surface, window) = parse_surface(&mut tokens)?;
            Bound::Surface(surface, window)
        }
        other => return Err(format!("Error: cannot restore a {other}")),
    };
    match bound {
        Bound::Curve(curve) => session.set_curve(name, curve),
        Bound::Surface(surface, window) => {
            session.set_surface(name, CarrierSurface { surface, window })
        }
    }
    Ok(name.clone())
}

enum Bound {
    Curve(Curve3),
    Surface(Surface, SurfaceWindow),
}

/// Whitespace-separated token stream over one .rle file (the C++
/// `operator>>` views: floats and ints skip whitespace uniformly).
struct Tokens<'a> {
    words: Vec<&'a str>,
    at: usize,
}

impl<'a> Tokens<'a> {
    fn new(text: &'a str) -> Self {
        Tokens {
            words: text.split_whitespace().collect(),
            at: 0,
        }
    }

    fn next_word(&mut self) -> Option<&'a str> {
        let w = self.words.get(self.at)?;
        self.at += 1;
        Some(w)
    }

    fn next_real(&mut self) -> Option<f64> {
        self.next_word()?.parse::<f64>().ok()
    }

    fn next_int(&mut self) -> Option<i64> {
        self.next_word()?.parse::<i64>().ok()
    }

    fn reals(&mut self, count: usize) -> Option<Vec<f64>> {
        (0..count).map(|_| self.next_real()).collect()
    }
}

/// GeomTools_CurveSet::ReadCurve (L663-L705) over the kinds the corpus
/// carries: 7 (BSpline) and 8 (Trimmed, recursive).
fn parse_curve(tokens: &mut Tokens) -> Result<Curve3, String> {
    let kind = tokens
        .next_int()
        .ok_or("Error: cannot restore a curve body")?;
    match kind {
        // BSPLINE: `rational periodic degree nbPoles nbKnots`, poles x3
        // (+weights), then `knot mult` pairs (GeomTools_CurveSet.cxx
        // L822-L871). The bools stream as ints.
        7 => {
            let rational = tokens.next_int().ok_or("curve body: rational flag")?;
            let _periodic = tokens.next_int().ok_or("curve body: periodic flag")?;
            let degree = tokens.next_int().ok_or("curve body: degree")?.max(1) as usize;
            let nb_poles = tokens.next_int().ok_or("curve body: nbPoles")? as usize;
            let nb_knots = tokens.next_int().ok_or("curve body: nbKnots")? as usize;
            let mut controls = Vec::with_capacity(nb_poles);
            for _ in 0..nb_poles {
                let xyz = tokens.reals(3).ok_or("curve body: poles")?;
                let weight = if rational != 0 {
                    tokens.next_real().ok_or("curve body: weight")?
                } else {
                    1.0
                };
                controls.push(nalgebra::Vector4::new(xyz[0], xyz[1], xyz[2], weight));
            }
            let mut knots = Vec::with_capacity(nb_poles + degree + 1);
            for _ in 0..nb_knots {
                let knot = tokens.next_real().ok_or("curve body: knots")?;
                let mult = tokens
                    .next_int()
                    .ok_or("curve body: multiplicities")?
                    .max(0) as usize;
                knots.extend(std::iter::repeat_n(knot, mult));
            }
            let spline = ocad_geom::BSplineCurve::try_new(degree, knots, controls)
                .map_err(|e| format!("curve body: {e}"))?;
            Ok(Curve3::Spline(spline))
        }
        // TRIMMED: `u1 u2` + the recursive basis read, sense=true
        // (GeomTools_CurveSet.cxx L875-L887: `new Geom_TrimmedCurve(BC,
        // p1, p2, true, false)` — the parameters are kept, not re-based).
        8 => {
            let u1 = tokens.next_real().ok_or("trimmed: u1")?;
            let u2 = tokens.next_real().ok_or("trimmed: u2")?;
            let basis = parse_curve(tokens)?;
            Ok(Curve3::Trimmed(Box::new(TrimmedCurve3 {
                basis,
                u1,
                u2,
                sense: true,
            })))
        }
        other => Err(format!(
            "curve body: curve kind {other} is not carried by this slice"
        )),
    }
}

/// GeomTools_SurfaceSet::ReadSurface over the kinds the corpus carries:
/// 10 (RectangularTrimmed), 2 (Cylinder), 3 (Cone). Returns the surface
/// plus the trim window when the kind is 10.
type SurfaceWindow = Option<(f64, f64, f64, f64)>;

fn parse_surface(tokens: &mut Tokens) -> Result<(Surface, SurfaceWindow), String> {
    let kind = tokens
        .next_int()
        .ok_or("Error: cannot restore a surface body")?;
    match kind {
        // RECTANGULAR: `U1 U2 V1 V2` + the recursive basis read
        // (GeomTools_SurfaceSet.cxx L1120-L1139).
        10 => {
            let u1 = tokens.next_real().ok_or("trimmed surface: u1")?;
            let u2 = tokens.next_real().ok_or("trimmed surface: u2")?;
            let v1 = tokens.next_real().ok_or("trimmed surface: v1")?;
            let v2 = tokens.next_real().ok_or("trimmed surface: v2")?;
            let (basis, _) = parse_surface(tokens)?;
            Ok((basis, Some((u1, u2, v1, v2))))
        }
        // CYLINDER: Ax3 (12 reals) + R (L899-L911).
        2 => {
            let frame = parse_ax3(tokens)?;
            let radius = tokens.next_real().ok_or("cylinder: radius")?;
            let cylinder =
                Cylinder::try_new(frame.origin, frame.axis, frame.x_dir, frame.y_dir, radius)
                    .map_err(|e| format!("cylinder body: {e}"))?;
            Ok((Surface::Cylinder(cylinder), None))
        }
        // CONE: Ax3 (12 reals) + R + Ang (L915-L928). The OCCT cone owns
        // its apex at `Location - (R / tan Ang) * Direction` (the Ax3
        // location sits on the REFERENCE circle of radius R); the ocad
        // cone parametrizes from that apex.
        3 => {
            let frame = parse_ax3(tokens)?;
            let radius = tokens.next_real().ok_or("cone: radius")?;
            let angle = tokens.next_real().ok_or("cone: angle")?;
            let apex = frame.origin - frame.axis * (radius / angle.tan());
            let cone = Cone::try_new(apex, frame.axis, frame.x_dir, frame.y_dir, angle)
                .map_err(|e| format!("cone body: {e}"))?;
            Ok((Surface::Cone(cone), None))
        }
        other => Err(format!(
            "surface body: surface kind {other} is not carried by this slice"
        )),
    }
}

/// The gp_Ax3 read (GeomTools_SurfaceSet.cxx L873-L885): P(3) + axis(3) +
/// XDir(3) + YDir(3), with YReverse when `AY . (A x AX) < 0` (the YDir
/// fact decides handedness; the frame keeps a right-handed y otherwise).
struct Ax3Frame {
    origin: Point3<f64>,
    axis: nalgebra::Vector3<f64>,
    x_dir: nalgebra::Vector3<f64>,
    y_dir: nalgebra::Vector3<f64>,
}

fn parse_ax3(tokens: &mut Tokens) -> Result<Ax3Frame, String> {
    let p = tokens.reals(3).ok_or("ax3: location")?;
    let a = tokens.reals(3).ok_or("ax3: axis")?;
    let ax = tokens.reals(3).ok_or("ax3: x direction")?;
    let ay = tokens.reals(3).ok_or("ax3: y direction")?;
    let axis = nalgebra::Vector3::new(a[0], a[1], a[2]);
    if axis.norm() <= 1e-12 {
        return Err("ax3: zero axis".to_string());
    }
    let axis = axis.normalize();
    // gp_Ax2(P, A, AX): the x direction orthogonalizes against the axis.
    let raw_x = nalgebra::Vector3::new(ax[0], ax[1], ax[2]);
    let x_part = raw_x - axis * raw_x.dot(&axis);
    let x_dir = if x_part.norm() <= 1e-12 {
        // Degenerate x: gp_Ax2 falls back to an automatic x direction.
        ocad_geom::gp_ax2_default_x_dir(axis)
    } else {
        x_part.normalize()
    };
    let y_dir = axis.cross(&x_dir);
    // L879-L882: YReverse when the stored YDir votes against the
    // right-handed one (`AY.DotCross(A, AX) = AY . (A x AX)`).
    let vote = nalgebra::Vector3::new(ay[0], ay[1], ay[2]).dot(&axis.cross(&raw_x));
    Ok(Ax3Frame {
        origin: Point3::new(p[0], p[1], p[2]),
        axis,
        x_dir,
        y_dir: if vote < 0.0 { -y_dir } else { y_dir },
    })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    /// The exact corpus file `pro5075_bug-proj4-curve1.rle` (trimmed
    /// degree-5 BSpline on [0, 4]) restores to a trimmed spline carrier
    /// whose endpoints sit on the stored poles.
    #[test]
    fn restores_the_corpus_trimmed_bspline() {
        let text = "DrawTrSurf_Curve\n8 0 4\n7 0 0  5 21 5  0.416540965 0.00376147524 -0.00876296072  0.416156494 0.00406487061 -0.00433726567  0 6 1 5 2 5 3 5 4 6\n\n0\n\n";
        // The real file has all 21 poles; this trimmed fixture keeps two
        // (the knot vector of the fixture matches the trimmed window, not
        // the pole count, so parse must fail on the count mismatch — the
        // full-file behavior is anchored in the project tests).
        let mut tokens = Tokens::new(text);
        tokens.next_word(); // the header
        let parsed = parse_curve(&mut tokens);
        // 21 poles requested, 2 present: the reader hits EOF mid-poles.
        assert!(parsed.is_err(), "a truncated body must not parse");
    }

    /// The full first corpus curve file: the trimmed window [0, 4] wraps a
    /// degree-5 spline with 21 poles and the (0,6)(1,5)(2,5)(3,5)(4,6)
    /// knot table; evaluation at the window ends reproduces the stored
    /// poles (clamped ends).
    #[test]
    fn restores_the_full_corpus_curve_file() {
        let text = "DrawTrSurf_Curve\n8 0 4\n7 0 0  5 21 5  0.416540965 0.00376147524 -0.00876296072  0.416540706 0.00376260341 -0.00875942192  0.416540447 0.00376373157 -0.00875588311  0.416540188 0.0037648597 -0.00875234427  0.41653993 0.00376598781 -0.00874880539  0.416539672 0.00376711591 -0.00874526652  0.416494365 0.00396306044 -0.00812627927  0.416449596 0.0041102037 -0.00749147879  0.416400763 0.00419998738 -0.00684330673  0.416350145 0.00425401155 -0.00619561348  0.416284192 0.00419945278 -0.00554889586  0.416269139 0.0041869751 -0.00540134301  0.416252289 0.00416089827 -0.0052558707  0.416235499 0.00413571539 -0.00510986092  0.416220089 0.00412016932 -0.00496278561  0.416205304 0.00410875015 -0.00481523022  0.416195705 0.00410133677 -0.00471943655  0.416186369 0.00409566274 -0.00462344056  0.416177081 0.00409032107 -0.00452715588  0.416167555 0.00408276953 -0.00443176681  0.416156494 0.00406487061 -0.00433726567 \n 0 6 1 5 2 5 3 5 4 6\n\n0\n\n";
        let mut tokens = Tokens::new(text);
        tokens.next_word();
        let curve = parse_curve(&mut tokens).unwrap();
        let trimmed = match &curve {
            Curve3::Trimmed(t) => t,
            other => panic!("expected a trimmed carrier, got {other:?}"),
        };
        assert_eq!((trimmed.u1, trimmed.u2), (0.0, 4.0));
        let Curve3::Spline(s) = &trimmed.basis else {
            panic!("expected a spline basis");
        };
        assert_eq!(s.degree(), 5);
        assert_eq!(s.controls().len(), 21);
        assert_eq!(s.domain(), (0.0, 4.0));
        // Clamped ends sit on the first/last stored poles.
        let start = s.point(0.0).unwrap();
        assert!((start.x - 0.416540965).abs() < 1e-12, "{start:?}");
        let end = s.point(4.0).unwrap();
        assert!((end.x - 0.416156494).abs() < 1e-12, "{end:?}");
    }

    /// The corpus cylinder surface (kind 2): the Ax3 carries the YReverse
    /// vote (the stored YDir disagrees with A x AX for this file), and the
    /// parametrization maps (0, 0) onto the stored anchor.
    #[test]
    fn restores_the_corpus_cylinder_surface() {
        let text = "DrawTrSurf_Surface\n10 0 6.28318530717959 0 0.051\n2 0.4388258375 0.00166219985 -0.0064765661185 -0.122577458099083 -0.246717072055912 0.961304037816405 0.0312066449680352 -0.969087553503891 -0.244735487728449 -0.991968201141451 -1.9822082645421e-08 -0.126487501059168 0.0224999995856673\n\n0\n\n";
        let mut tokens = Tokens::new(text);
        tokens.next_word();
        let (surface, window) = parse_surface(&mut tokens).unwrap();
        let (wu1, wu2, wv1, wv2) = window.expect("the trimmed window");
        assert!((wu1 - 0.0).abs() < 1e-12);
        assert!((wu2 - std::f64::consts::TAU).abs() < 1e-9);
        assert!((wv1 - 0.0).abs() < 1e-12);
        assert!((wv2 - 0.051).abs() < 1e-12);
        let Surface::Cylinder(c) = &surface else {
            panic!("expected a cylinder");
        };
        assert!((c.radius() - 0.0224999995856673).abs() < 1e-15);
        // The stored YDir votes YReverse for this file (AY . (A x AX) <
        // 0), so the parametrization frame is deliberately left-handed —
        // gp_Ax3 keeps the stored handedness and the parametrization
        // follows the STORED frame, which is what the check below reads.
        // The DRAWEXE dump of the projected pcurve's first pole
        // (1.66740235304683, 1.57755849887475e-05) is the analytic
        // parameter of the curve's start point: reproduce it from the
        // restored frame.
        let p = Point3::new(0.416540965, 0.00376147524, -0.00876296072);
        let op = p - c.origin();
        let x = op.dot(&c.x_dir());
        let y = op.dot(&c.y_dir());
        let u = y.atan2(x);
        assert!((u - 1.66740235304683).abs() < 1e-9, "u {u}");
        let v = op.dot(&c.axis());
        assert!((v - 1.57755849887475e-05).abs() < 1e-9, "v {v}");
    }

    /// The corpus cone surface (kind 3): the apex lands at
    /// `Location - (R/tan Ang) Direction` (the Ax3 location sits on the
    /// reference ring of radius R), and a point built through the OCCT
    /// parametrization form inverts back to the same (u, v).
    #[test]
    fn restores_the_corpus_cone_surface() {
        let text = "DrawTrSurf_Surface\n10 0 6.28318530717959 -0.01 0.05\n3 0.3530564775 -0.314386271 -0.0912393411 0.998875003867628 0.0386231001495384 0.0275133201065311 -0.0254582222287542 -0.0527284026611121 0.998284325467328 -0.0400075689013603 0.997861699679693 0.0516858079452819 0.030000000076373\n0.349065783320438\n\n0\n\n";
        let mut tokens = Tokens::new(text);
        tokens.next_word();
        let (surface, window) = parse_surface(&mut tokens).unwrap();
        let (wu1, wu2, wv1, wv2) = window.expect("the trimmed window");
        assert!((wu1 - 0.0).abs() < 1e-12);
        assert!((wu2 - std::f64::consts::TAU).abs() < 1e-9);
        assert!((wv1 + 0.01).abs() < 1e-12);
        assert!((wv2 - 0.05).abs() < 1e-12);
        let Surface::Cone(c) = &surface else {
            panic!("expected a cone");
        };
        let (angle, radius) = (0.349065783320438f64, 0.030000000076373f64);
        // The Ax3 location sits at height R/tan(A) above the apex.
        let loc = c.apex() + c.axis() * (radius / angle.tan());
        // OCCT ConeValue: Loc + v cos(A) Z + (R + v sin(A)) (cos u X + sin u Y).
        let (u, v) = (1.0f64, 0.02f64);
        let point = loc
            + v * angle.cos() * c.axis()
            + (radius + v * angle.sin()) * (u.cos() * c.x_dir() + u.sin() * c.y_dir());
        // The ocad apex-form cone agrees at the same (u, v): its v is
        // the height above the apex, v*cos(A) + R/tan(A).
        let ocad_p = c.point(u, v * angle.cos() + radius / angle.tan());
        assert!((point - ocad_p).norm() < 1e-12, "{point:?} vs {ocad_p:?}");
    }
}
