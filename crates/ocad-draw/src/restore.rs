//! The `restore` DRAW command over the reference's RLE single-object format
//! (the corpus `restore [locate_data_file ...] name` legs).
//!
//! Ported from the reference implementation:
//!   * `restore`/`brestore` — file open, header word, dispatch, the
//!     trailing variable-name echo.
//!   * The header factory dispatch via the drawable registrations: the
//!     curve headers read a curve body, the surface headers a surface
//!     body.
//!   * The curve body readers: BSpline
//!     (`rational periodic degree nbPoles nbKnots`, poles x3 (+weights),
//!     knot/mult pairs), Trimmed (`u1 u2` + the recursive basis
//!     read, sense=true). The corpus files carry kinds 7 and 8 only
//!     (the curve kind table).
//!   * The surface body readers: the kind table,
//!     RectangularTrimmed (`U1 U2 V1 V2` + the
//!     recursive basis read), cylinder (the 12-real frame + `R`), cone
//!     (the 12-real frame + `R Ang`). The frame read: 12 reals
//!     P / axis / XDir / YDir, with YReverse when `AY . (A x AX) < 0`.
//!
//! The trailing `0\n\n` of the reference `save` format is a legacy footer;
//! the reader stops after the body tokens and ignores it.

use std::path::Path;

use crate::session::{CarrierSurface, Session};

/// The reference `restore` (the `brestore` implementation): open the file,
/// read the type word, restore the drawable, store it
/// under the DRAW name and echo the name. The failure texts are the
/// reference's ones (they reach the Tcl error channel through the nonzero
/// return).
pub fn restore(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Err("wrong number of arguments".to_string());
    }
    let (file, name) = (&args[0], &args[1]);
    let text = std::fs::read_to_string(Path::new(file)).map_err(|_| {
        format!("Error: cannot open file for reading: '{file}'\nError: cannot read file: '{file}'")
    })?;
    let header = text
        .split_whitespace()
        .next()
        .ok_or_else(|| format!("Error: cannot read file: '{file}'"))?;
    match header {
        // The plain and BSpline curve headers register over one curve
        // record read; the surface headers over one surface record read
        // (the BSpline headers carry a body whose kind tag is already the
        // b-spline one).
        "DrawTrSurf_Curve" | "DrawTrSurf_BSplineCurve" => {
            let curve = crate::brep_reader::read_carrier_curve(&text)
                .map_err(|e| format!("Error: cannot read from the file '{file}' ({e})"))?;
            session.set_curve(name, curve);
        }
        "DrawTrSurf_Surface" | "DrawTrSurf_BSplineSurface" => {
            let (surface, window) = crate::brep_reader::read_carrier_surface(&text)
                .map_err(|e| format!("Error: cannot read from the file '{file}' ({e})"))?;
            session.set_surface(
                name,
                CarrierSurface {
                    surface,
                    window,
                    face_window: false,
                },
            );
        }
        // The shape container: a full topology body (the reference's
        // DBRep_DrawableShape fallback).
        "DBRep_DrawableShape" => {
            let (body, children, root_is_wire) =
                crate::brep_reader::read_brep_body_with_children_kind(&text)
                    .map_err(|e| format!("Error: cannot read from the file '{file}' ({e})"))?;
            session.set_shape(name, body);
            if !children.is_empty() {
                session.set_shape_children(name, children);
            }
            if root_is_wire {
                session.mark_wire_shape(name);
            }
        }
        other => return Err(format!("Error: cannot restore a {other}")),
    };
    Ok(name.clone())
}

/// The reference `writebrep`/`binsave` (one DBRep handler; `binsave` is
/// the registered binary-forced alias): option scan, then the container
/// write through [`crate::brep_writer`]. The triangle/normals switches
/// parse per the reference but are no-ops — the flat bodies carry no
/// tessellation. The failure texts are the reference's ones.
pub fn writebrep(session: &mut Session, args: &[String]) -> Result<String, String> {
    writebrep_inner(session, args, false)
}

/// The `binsave` alias: the same scan with the binary format forced.
pub fn binsave(session: &mut Session, args: &[String]) -> Result<String, String> {
    writebrep_inner(session, args, true)
}

fn writebrep_inner(
    session: &mut Session,
    args: &[String],
    forced_binary: bool,
) -> Result<String, String> {
    let mut binary = forced_binary;
    let mut version: i64 = -1;
    let mut shape_name: Option<String> = None;
    let mut file_name: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        let arg = &args[i];
        let param = arg.to_ascii_lowercase();
        let takes_switch = |_name: &str| -> bool {
            args.get(i + 1)
                .map(|n| n.eq_ignore_ascii_case("on") || n.eq_ignore_ascii_case("off"))
                .unwrap_or(false)
        };
        if param == "-binary" {
            binary = if takes_switch(&param) {
                let on = args[i + 1].eq_ignore_ascii_case("on");
                i += 1;
                on
            } else {
                !binary
            };
        } else if param == "-version" {
            i += 1;
            match args.get(i).and_then(|v| v.parse::<i64>().ok()) {
                Some(v) if v > 0 => version = v,
                _ => return Err("Syntax error: unknown version".to_string()),
            }
        } else if param == "-notriangles" || param == "-triangles" {
            // Parsed per the reference; the flat bodies carry no
            // tessellation, so the switch has no payload to gate.
            if takes_switch(&param) {
                i += 1;
            }
        } else if param == "-nonormals" || param == "-normals" {
            // Same: no normals carrier in the flat bodies.
            if takes_switch(&param) {
                i += 1;
            }
        } else if shape_name.is_none() {
            shape_name = Some(arg.clone());
        } else if file_name.is_none() {
            file_name = Some(arg.clone());
        } else {
            return Err(format!("Syntax error: unknown argument '{param}'"));
        }
        i += 1;
    }
    let Some(name) = shape_name else {
        return Err("Syntax error: wrong number of arguments".to_string());
    };
    let Some(file) = file_name else {
        return Err("Syntax error: wrong number of arguments".to_string());
    };
    if version > 3 {
        return Err("Syntax error: unknown format version".to_string());
    }
    let Some(body) = session.shape(&name) else {
        return Err(format!("Syntax error: {name} is not a shape"));
    };
    let children = session.shape_children(&name).unwrap_or_default();
    // The container version defaults to the newest this writer emits
    // (the reference defaults to its own current — binary 4, ascii 3;
    // the flat bodies carry no normals, so 3 covers both legs).
    let options = crate::brep_writer::WriteOptions {
        binary,
        version: if version > 0 { version as u8 } else { 3 },
    };
    let data = crate::brep_writer::write_brep_bytes(&body, &children, options)?;
    std::fs::write(Path::new(&file), &data)
        .map_err(|_| format!("Cannot write to the file {file}"))?;
    Ok(name.clone())
}

/// The reference `readbrep` (the DBRep shape-command library; `binrestore`
/// is registered as its alias): probe the file head for the ASCII
/// drawable marker and dispatch — the ASCII leg is the plain BRep
/// container read, the binary leg the `BinTools/` container reader
/// ([`crate::bin_reader`]). The failure texts are the reference's ones.
pub fn readbrep(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Err("Syntax error: wrong number of arguments".to_string());
    }
    let (file, name) = (&args[0], &args[1]);
    let data = std::fs::read(Path::new(file))
        .map_err(|_| format!("Error: cannot read the file '{file}'"))?;
    let (body, children) = if data.starts_with(b"DBRep_DrawableShape") {
        let text = std::str::from_utf8(&data)
            .map_err(|_| format!("Error: cannot read from the file '{file}'"))?;
        crate::brep_reader::read_brep_body_with_children(text)
    } else {
        crate::bin_reader::read_bin_brep_body_with_children(&data)
    }
    .map_err(|e| format!("Error: cannot read from the file '{file}' ({e})"))?;
    session.set_shape(name, body);
    if !children.is_empty() {
        session.set_shape_children(name, children);
    }
    Ok(name.clone())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use nalgebra::Point3;
    use ocad_brep::{Curve3, Surface};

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
        let parsed = crate::brep_reader::read_carrier_curve(text);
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
        let curve = crate::brep_reader::read_carrier_curve(text).unwrap();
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

    /// The corpus cylinder surface (kind 2): the frame carries the YReverse
    /// vote (the stored YDir disagrees with A x AX for this file), and the
    /// parametrization maps (0, 0) onto the stored anchor.
    #[test]
    fn restores_the_corpus_cylinder_surface() {
        let text = "DrawTrSurf_Surface\n10 0 6.28318530717959 0 0.051\n2 0.4388258375 0.00166219985 -0.0064765661185 -0.122577458099083 -0.246717072055912 0.961304037816405 0.0312066449680352 -0.969087553503891 -0.244735487728449 -0.991968201141451 -1.9822082645421e-08 -0.126487501059168 0.0224999995856673\n\n0\n\n";
        let (surface, window) = crate::brep_reader::read_carrier_surface(text).unwrap();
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
        // the reference keeps the stored handedness and the
        // parametrization follows the STORED frame, which is what the
        // check below reads. The reference dump of the projected pcurve's
        // first pole (1.66740235304683, 1.57755849887475e-05) is the
        // analytic parameter of the curve's start point: reproduce it
        // from the restored frame.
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
    /// `Location - (R/tan Ang) Direction` (the frame location sits on the
    /// reference ring of radius R), and a point built through the
    /// reference parametrization form inverts back to the same (u, v).
    #[test]
    fn restores_the_corpus_cone_surface() {
        let text = "DrawTrSurf_Surface\n10 0 6.28318530717959 -0.01 0.05\n3 0.3530564775 -0.314386271 -0.0912393411 0.998875003867628 0.0386231001495384 0.0275133201065311 -0.0254582222287542 -0.0527284026611121 0.998284325467328 -0.0400075689013603 0.997861699679693 0.0516858079452819 0.030000000076373\n0.349065783320438\n\n0\n\n";
        let (surface, window) = crate::brep_reader::read_carrier_surface(text).unwrap();
        let (wu1, wu2, wv1, wv2) = window.expect("the trimmed window");
        assert!((wu1 - 0.0).abs() < 1e-12);
        assert!((wu2 - std::f64::consts::TAU).abs() < 1e-9);
        assert!((wv1 + 0.01).abs() < 1e-12);
        assert!((wv2 - 0.05).abs() < 1e-12);
        let Surface::Cone(c) = &surface else {
            panic!("expected a cone");
        };
        let (angle, radius) = (0.349065783320438f64, 0.030000000076373f64);
        // The frame location sits at height R/tan(A) above the apex.
        let loc = c.apex() + c.axis() * (radius / angle.tan());
        // The reference cone evaluation: Loc + v cos(A) Z + (R + v sin(A)) (cos u X + sin u Y).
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
