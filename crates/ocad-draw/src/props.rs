//! DRAW global-property commands (`lprops` / `sprops` / `vprops`) and the
//! `whatis` type line.
//!
//! Ported from the reference implementations:
//!   * `props` — the reference global-property commands (one shared
//!     implementation; the command word selects the
//!     family), over the exact analytic measurements of `ocad-topoalgo`
//!     (`solid_volume` / `solid_area` / `solid_length`).
//!   * `DBRep_DrawableShape::Whatis` (the shape-kind line).
//!
//! Output is the Tcl RESULT, exactly as `di <<` does it, so the reference
//! `checkprops` checker can regexp `Mass +: +([-0-9.+eE]+)` out
//! of it.
//!
//! Deliberate divergence (recorded per AGENTS.md rule 6): the OCCT report's
//! Center-of-gravity / Matrix-of-Inertia / Moments blocks need the first and
//! second moment integrals, which ocad does not carry yet; the report stops
//! after the Mass and relative-error lines. `checkprops` — the only corpus
//! consumer — reads exactly those.

use crate::bodies::t;
use crate::session::{Session, trim_zeros, try_real};

// ---------------------------------------------------------------------------
// OCCT ostream default float formatting (precision 6, defaultfloat)
// ---------------------------------------------------------------------------

/// Reproduces what `di << double` prints: libstdc++ `operator<<` with the
/// default precision of 6 significant digits, fixed notation while the
/// decimal exponent is in [-4, 6), scientific outside. Trailing zeros are
/// dropped, so `785.398163` prints as `785.398` and `1234567` as
/// `1.23457e+06`.
pub fn occt_double(x: f64) -> String {
    occt_double_prec(x, 6)
}

/// `di << double`: C `Sprintf("%.17g")` —
/// SEVENTEEN significant digits, NOT the six-digit `%g` form.
pub fn occt_double_17(x: f64) -> String {
    occt_double_prec(x, 17)
}

/// The same `%.Ng` form at an arbitrary precision — the precision-15
/// stream the `dump` command prints its drawables through.
pub fn occt_double_prec(x: f64, precision: usize) -> String {
    let p = precision.max(1);
    if x.is_nan() {
        return "nan".to_string();
    }
    if x.is_infinite() {
        return if x < 0.0 { "-inf" } else { "inf" }.to_string();
    }
    if x == 0.0 {
        return "0".to_string();
    }
    let exponent = x.abs().log10().floor();
    let digits = p as i32 - 1;
    // %.Ng switches to scientific once the integer exponent reaches N
    // (one more digit than the mantissa carries); the fixed form keeps
    // `digits` fractional digits.
    if exponent < -4.0 || exponent >= p as f64 {
        // Rust's LowerExp matches C's normalized mantissa (one digit before
        // the point); %g pads the exponent to at least two digits and drops
        // trailing mantissa zeros.
        let text = format!("{x:.*e}", digits as usize);
        let (mantissa, exp) = text.split_once('e').unwrap_or((text.as_str(), "0"));
        let exp_value: i32 = exp.parse().unwrap_or(0);
        let sign = if exp_value < 0 { '-' } else { '+' };
        let magnitude = exp_value.unsigned_abs();
        return format!("{}e{sign}{magnitude:02}", trim_zeros(mantissa));
    }
    let decimals = (digits - exponent as i32).max(0) as usize;
    trim_zeros(&format!("{x:.decimals$}"))
}

/// `std::setw(15)` — right-aligned in a 15-character field.
fn w15(x: f64) -> String {
    format!("{:>15}", occt_double(x))
}

// ---------------------------------------------------------------------------
// props
// ---------------------------------------------------------------------------

pub fn vprops(session: &mut Session, args: &[String]) -> Result<String, String> {
    props(session, Prop::Volume, args)
}

pub fn sprops(session: &mut Session, args: &[String]) -> Result<String, String> {
    props(session, Prop::Area, args)
}

pub fn lprops(session: &mut Session, args: &[String]) -> Result<String, String> {
    props(session, Prop::Length, args)
}

/// The measured caliber behind one `*props` word.
#[derive(Clone, Copy, PartialEq)]
enum Prop {
    Volume,
    Area,
    Length,
}

impl Prop {
    /// The DRAW command word the caliber answers.
    fn word(self) -> &'static str {
        match self {
            Prop::Length => "lprops",
            Prop::Area => "sprops",
            Prop::Volume => "vprops",
        }
    }
}

/// `props` itself is the reference's single implementation shared by `lprops`/
/// `sprops`/`vprops` (one handler dispatched on
/// `*a[0]`). The ocad families map onto the exact kernel measurements: volume
/// by the divergence theorem, area by the loop uv sums, length by the
/// occurrence caliber (the `-skip` caliber counts each edge once).
fn props(session: &mut Session, family: Prop, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err(format!(
            "Use: {} shape [epsilon] [c[losed]] [x y z] [-skip] [-full] [-tri]",
            family.word()
        ));
    }
    let argv = args;

    // The flag tails are stripped from the argument count first.
    let mut n = argv.len();
    if n >= 1 && argv[n - 1] == "-tri" {
        // The triangulation driver has no ocad counterpart; the flag is
        // accepted and ignored (the analytic integrals are exact already).
        n -= 1;
    }
    let mut is_full_mode = false;
    if n >= 1 && argv[n - 1] == "-full" {
        is_full_mode = true;
        n -= 1;
    }
    let mut skip_shared = false;
    if n >= 1 && argv[n - 1] == "-skip" {
        skip_shared = true;
        n -= 1;
    }

    let Some(shape) = session.shape(&argv[0]) else {
        // OCCT returns 0 (no output) for an unknown shape.
        return Ok(String::new());
    };

    // `closed` when a[2] or a[3] starts with 'c'; epsilon when a[2]
    // exists, is not that flag, and the count differs from the bare-x-y-z
    // form. The closed filter belongs to the numerical drivers; the exact
    // analytic measurement needs no epsilon and no only-closed switch.
    let visible = &argv[..n];
    let mut eps = 1.0f64;
    let mut witheps = false;
    if visible.len() > 1 && !visible[1].starts_with('c') && visible.len() != 4 {
        eps = try_real(session, &visible[1]).ok_or("syntax error in epsilon")?;
        witheps = true;
    }
    // OCCT: epsilon below the angular precision is refused.
    if witheps && eps.abs() < 1e-12 {
        return Err("epsilon is too small".to_string());
    }

    let mass = if family == Prop::Length && !skip_shared {
        session
            .length_override(&argv[0])
            .unwrap_or(measure(family, &shape, skip_shared)?)
    } else {
        measure(family, &shape, skip_shared)?
    };
    let center = center_of_gravity(&shape);
    let mut out = String::new();
    if !is_full_mode {
        out.push_str("\n\n");
        out.push_str(&format!("Mass : {}\n\n", w15(mass)));
        if witheps && family != Prop::Length {
            out.push_str(&format!(
                "Relative error of mass computation : {}\n\n",
                w15(eps)
            ));
        }
        out.push_str("Center of gravity : \n");
        out.push_str(&format!("X = {}\n", center.x));
        out.push_str(&format!("Y = {}\n", center.y));
        out.push_str(&format!("Z = {}\n\n", center.z));
    } else {
        // `-full` prints full precision with no padding.
        out.push_str(&format!("\n\nMass : {}\n\n", mass));
        if witheps && family != Prop::Length {
            out.push_str(&format!("Relative error of mass computation : {}\n\n", eps));
        }
        out.push_str("Center of gravity : \n");
        out.push_str(&format!("X = {}\n", center.x));
        out.push_str(&format!("Y = {}\n", center.y));
        out.push_str(&format!("Z = {}\n\n", center.z));
    }
    Ok(out)
}

/// The shape's center-of-gravity coordinates. The exact second-moment
/// integrals are not carried (the recorded divergence below), so this is the
/// arc-length / area weighted average of the boundary geometry — exact for
/// straight edges, full circles and planar polygons, and always inside the
/// element's own extent, which is all the corpus element locator needs.
/// The area-weighted surface centroid of a single-face body. Planar
/// faces integrate exactly over their boundary polygons (shoelace areas,
/// internal loops subtracting through their sign); analytic curved faces
/// integrate over their parameter window with the Jacobian weight
/// (`|normal|` per sample, points kept by a UV even-odd test against the
/// boundary) — the reference property engine's quadrature at a fixed
/// 48x48 grid. Non-analytic surfaces return `None` (the caller falls
/// back to the boundary average).
fn face_surface_centroid(shape: &ocad_brep::Body) -> Option<nalgebra::Point3<f64>> {
    use ocad_topo::Loop;
    let geometry = shape.face(ocad_topo::FaceId(0)).ok()?;
    let loops: Vec<&Loop> = shape
        .topo()
        .face_loops(ocad_topo::FaceId(0))?
        .iter()
        .collect();
    // Dense UV polylines of the boundary loops (the trimming signal the
    // reference integrators classify on).
    let mut polylines: Vec<Vec<(f64, f64)>> = Vec::with_capacity(loops.len());
    for loop_ in &loops {
        let mut samples = Vec::new();
        for use_ in &loop_.uses {
            let edge = shape.edge(use_.edge).ok()?;
            if edge.degenerated {
                continue;
            }
            let steps = 48usize;
            for step in 0..=steps {
                let fraction = step as f64 / steps as f64;
                // Sample along the loop's traversal so the polygon winds
                // consistently (a reversed use runs against the edge's
                // stored direction).
                let parameter = if use_.sense.is_forward() {
                    edge.range.0 + (edge.range.1 - edge.range.0) * fraction
                } else {
                    edge.range.1 - (edge.range.1 - edge.range.0) * fraction
                };
                let point = edge.curve.point(parameter).ok()?;
                samples.push(ocad_topoalgo::surface_to_uv(&geometry.surface, point).ok()?);
            }
        }
        if samples.len() >= 3 {
            polylines.push(samples);
        }
    }
    if polylines.is_empty() {
        return None;
    }
    let mut u1 = f64::INFINITY;
    let mut u2 = f64::NEG_INFINITY;
    let mut v1 = f64::INFINITY;
    let mut v2 = f64::NEG_INFINITY;
    for sample in &polylines {
        for (u, v) in sample {
            u1 = u1.min(*u);
            u2 = u2.max(*u);
            v1 = v1.min(*v);
            v2 = v2.max(*v);
        }
    }
    // A single closed-circle loop under-spans a revolution band; the
    // face's own natural window is the authoritative extent there (the
    // reference integrator reads the face's UV bounds for the same
    // reason).
    if let Some((wu1, wu2, wv1, wv2)) = geometry.window {
        u1 = wu1;
        u2 = wu2;
        v1 = wv1;
        v2 = wv2;
    }
    match &geometry.surface {
        // Planar faces: exact polygon moments in the plane frame, the
        // signed shoelace areas making internal loops subtract (the
        // reference planar integrator's polygon-moments shape).
        ocad_brep::Surface::Plane(plane) => {
            // The signed polygon moments: the centroid of a loop with
            // shoelace sum S is Σ(a+b)·cross / (3S) (the cross sums run
            // at twice the area, so the divisor is 3S, not 6A), and the
            // signed combination makes internal loops subtract.
            let mut total_cross = 0.0f64;
            let mut total_num = nalgebra::Vector2::zeros();
            for sample in &polylines {
                for index in 0..sample.len() {
                    let a = sample[index];
                    let b = sample[(index + 1) % sample.len()];
                    let cross = a.0 * b.1 - b.0 * a.1;
                    total_cross += cross;
                    total_num += nalgebra::Vector2::new(a.0 + b.0, a.1 + b.1) * cross;
                }
            }
            if total_cross.abs() < 1.0e-12 {
                return None;
            }
            let center = total_num / (3.0 * total_cross);
            Some(plane.origin() + plane.u_dir() * center.x + plane.v_dir() * center.y)
        }
        // Analytic curved faces: a full-revolution boundary (the u winding
        // over one turn) integrates the whole revolution band over the
        // boundary's v-extent — a seam-folded polygon cannot be trimmed by
        // a point-in-polygon test; partially-trimmed faces integrate over
        // their UV polygon.
        surface => {
            if surface.evaluate(0.0, 0.0).is_err() {
                return None;
            }
            let tau = std::f64::consts::TAU;
            let wrap = |delta: f64| delta - tau * ((delta + std::f64::consts::PI) / tau).floor();
            // The reference classifier reads the boundary's u winding;
            // our loops may traverse the two rim circles of a wall in
            // opposite directions, so the signed sum can cancel — the
            // total angular coverage (sum of wrapped step magnitudes)
            // detects the full turn either way.
            let coverage: f64 = polylines
                .iter()
                .map(|sample| {
                    let steps: f64 = sample
                        .windows(2)
                        .map(|pair| wrap(pair[1].0 - pair[0].0).abs())
                        .sum();
                    let close = wrap(sample[0].0 - sample[sample.len() - 1].0).abs();
                    let _ = close;
                    steps
                })
                .sum();
            let full_revolution = coverage >= tau - 1.0e-3;
            let inside_polygon = |u: f64, v: f64| -> bool {
                let mut crossings = 0usize;
                for sample in &polylines {
                    for index in 0..sample.len() {
                        let a = sample[index];
                        let b = sample[(index + 1) % sample.len()];
                        if (a.1 > v) != (b.1 > v) {
                            let t = (v - a.1) / (b.1 - a.1);
                            if a.0 + t * (b.0 - a.0) > u {
                                crossings += 1;
                            }
                        }
                    }
                }
                !crossings.is_multiple_of(2)
            };
            let grid = 48usize;
            let mut weighted = nalgebra::Vector3::zeros();
            let mut total = 0.0f64;
            for iu in 0..grid {
                let u = if full_revolution {
                    u1 + tau * (iu as f64 + 0.5) / grid as f64
                } else {
                    u1 + (u2 - u1) * (iu as f64 + 0.5) / grid as f64
                };
                let v_span = v2 - v1;
                for iv in 0..grid {
                    let v = v1 + v_span * (iv as f64 + 0.5) / grid as f64;
                    if !full_revolution && !inside_polygon(u, v) {
                        continue;
                    }
                    let Ok(point) = surface.evaluate(u, v) else {
                        continue;
                    };
                    let jacobian = point.normal.norm();
                    weighted += point.point.coords * jacobian;
                    total += jacobian;
                }
            }
            if total > 1.0e-12 {
                Some(nalgebra::Point3::from(weighted / total))
            } else {
                None
            }
        }
    }
}

fn center_of_gravity(shape: &ocad_brep::Body) -> nalgebra::Point3<f64> {
    let topo = shape.topo();
    let samples_of = |curve: &ocad_brep::Curve3, range: (f64, f64)| -> Vec<nalgebra::Point3<f64>> {
        let steps = 32usize;
        (0..=steps)
            .filter_map(|step| {
                let parameter = range.0 + (range.1 - range.0) * step as f64 / steps as f64;
                curve.point(parameter).ok()
            })
            .collect()
    };
    let average = |points: &[nalgebra::Point3<f64>]| -> nalgebra::Point3<f64> {
        let mut sum = nalgebra::Vector3::zeros();
        for point in points {
            sum += point.coords;
        }
        nalgebra::Point3::from(sum / points.len().max(1) as f64)
    };
    // One single edge: the arc-length weighted curve average
    // (the first moment of the curve over its length).
    if topo.len_edges() == 1 && topo.len_faces() == 0 {
        if let Ok(geometry) = shape.edge(ocad_topo::EdgeId(0)) {
            if !geometry.degenerated {
                let points = samples_of(&geometry.curve, geometry.range);
                let mut weighted = nalgebra::Vector3::zeros();
                let mut total = 0.0f64;
                for pair in points.windows(2) {
                    let weight = (pair[1] - pair[0]).norm();
                    weighted += (pair[0].coords + pair[1].coords) * 0.5 * weight;
                    total += weight;
                }
                if total > 0.0 {
                    return nalgebra::Point3::from(weighted / total);
                }
            }
        }
    }
    // One single face: the area-weighted surface centroid — planar faces
    // integrate exactly over their boundary polygons, curved analytic
    // faces sample the parameter window with the Jacobian weight (the
    // reference property engine's quadrature); anything non-analytic
    // falls back to the boundary average below.
    if topo.len_faces() == 1 && topo.len_shells() == 0 && topo.len_solids() == 0 {
        if let Some(center) = face_surface_centroid(shape) {
            return center;
        }
        let mut points = Vec::new();
        for loop_ in topo.face_loops(ocad_topo::FaceId(0)).unwrap_or(&[]) {
            for use_ in &loop_.uses {
                let Ok(geometry) = shape.edge(use_.edge) else {
                    continue;
                };
                if geometry.degenerated {
                    continue;
                }
                points.extend(samples_of(&geometry.curve, geometry.range));
            }
        }
        if !points.is_empty() {
            return average(&points);
        }
    }
    // Everything else: the vertex average.
    let mut sum = nalgebra::Vector3::zeros();
    let mut count = 0usize;
    for k in 0..topo.len_vertices() as u32 {
        if let Ok(point) = shape.point(ocad_topo::VertexId(k)) {
            sum += point.coords;
            count += 1;
        }
    }
    if count == 0 {
        return nalgebra::Point3::origin();
    }
    nalgebra::Point3::from(sum / count as f64)
}

/// The shape's occurrence length (shared edges counted once).
pub(crate) fn length_of(shape: &ocad_brep::Body) -> Result<f64, String> {
    measure(Prop::Length, shape, false)
}

fn measure(family: Prop, shape: &ocad_brep::Body, skip_shared: bool) -> Result<f64, String> {
    let t = t();
    // A body without a solid (the wire-only form of a section result)
    // answers its bare edges, one occurrence each.
    if shape.topo().len_solids() == 0 {
        let topo = shape.topo();
        if family == Prop::Area {
            let mut total = 0.0;
            for k in 0..topo.len_faces() as u32 {
                let face = ocad_topo::FaceUse {
                    face: ocad_topo::FaceId(k),
                    sense: ocad_topo::Sense::Forward,
                };
                total += ocad_topoalgo::face_area(shape, &face, &t).map_err(|e| e.to_string())?;
            }
            return Ok(total);
        }
        if family != Prop::Length {
            return Ok(0.0);
        }
        let mut total = 0.0;
        let mut seen = std::collections::BTreeSet::new();
        for k in 0..topo.len_edges() as u32 {
            let edge = ocad_topo::EdgeId(k);
            if skip_shared && !seen.insert(edge) {
                continue;
            }
            let geometry = shape.edge(edge).map_err(|e| e.to_string())?;
            let (a, b) = geometry.range;
            // The arc length integrates the derivative's norm (Simpson,
            // 512 intervals — the same caliber the `length` command uses;
            // the 32-chord sum lost 0.7% on a long wiggly curve).
            let n = 512usize;
            let h = (b - a) / n as f64;
            let speed = |t_param: f64| -> f64 {
                geometry
                    .curve
                    .derivative(t_param)
                    .map(|d| d.norm())
                    .unwrap_or(0.0)
            };
            let mut sum = speed(a) + speed(b);
            for i in 1..n {
                let w = if i % 2 == 1 { 4.0 } else { 2.0 };
                sum += w * speed(a + h * i as f64);
            }
            total += sum * h / 3.0;
        }
        return Ok(total);
    }
    let solids = shape.topo().len_solids();
    let mut total = 0.0;
    for index in 0..solids {
        let solid = ocad_topo::SolidId(index as u32);
        let value = match (family, skip_shared) {
            (Prop::Length, true) => ocad_topoalgo::solid_length_shared(shape, solid, &t),
            (Prop::Length, false) => ocad_topoalgo::solid_length(shape, solid, &t),
            (Prop::Area, _) => ocad_topoalgo::solid_area(shape, solid, &t),
            (Prop::Volume, _) => ocad_topoalgo::solid_volume(shape, solid, &t),
        }
        .map_err(|e| format!("{e}"))?;
        total += value;
    }
    Ok(total)
}

// ---------------------------------------------------------------------------
// whatis — Draw_Drawable3D::Whatis over the drawable kinds
// ---------------------------------------------------------------------------

/// The reference Tcl proc `whatis` over the `dtyp`
/// command: one `<name> is a <drawable Whatis text>\n` line per argument,
/// the body being empty for a non-drawable (the exact form the `check*`
/// guards regexp on).
pub fn whatis(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("whatis: expected at least one variable name".to_string());
    }
    let mut out = String::new();
    for name in args {
        out.push_str(name);
        out.push_str(" is a ");
        out.push_str(&drawable_whatis_body(session, name));
        out.push('\n');
    }
    Ok(out)
}

/// The `Draw_Drawable3D::Whatis` text for one name (`""` when absent).
fn drawable_whatis_body(session: &Session, name: &str) -> String {
    // The reference 3d-curve Whatis — " a 3d curve" (the leading space is
    // OCCT's). Trimmed carriers answer through the same lookup (a
    // A trimmed curve IS a curve drawable).
    if session.carrier3(name).is_some() {
        return " a 3d curve".to_string();
    }
    // The reference 2d-curve Whatis — "2d curve".
    if session.carrier2(name).is_some() {
        return "2d curve".to_string();
    }
    // The reference point Whatis.
    if session.point3(name).is_some() || session.point2d(name).is_some() {
        return "point".to_string();
    }
    // DBRep_DrawableShape::Whatis for a stored body: the shape kind from
    // the body's highest stored entity level, then the orientation (the
    // `get_element` locator string-matches EDGE/FACE against this line).
    if let Some(body) = session.shape(name) {
        let topo = body.topo();
        let kind = if topo.len_solids() > 0 {
            "SOLID"
        } else if topo.len_shells() > 0 {
            "SHELL"
        } else if topo.len_faces() > 0 {
            "FACE"
        } else if session.is_wire_shape(name) {
            "WIRE"
        } else if topo.len_edges() > 0 {
            "EDGE"
        } else if topo.len_vertices() > 0 {
            "VERTEX"
        } else {
            "COMPOUND"
        };
        let orientation = if body.orientation.is_reversed() {
            "REVERSED"
        } else {
            "FORWARD"
        };
        return format!("shape {kind} {orientation}");
    }
    String::new()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commands::box_cmd;
    use crate::shapes::explode;

    #[test]
    fn precision_boundary_matches_the_c_contract() {
        // %.Ng goes scientific once the integer exponent reaches N; below
        // it, the fixed form carries N significant digits total.
        assert_eq!(occt_double_prec(1234567890123456.0, 17), "1234567890123456");
        assert_eq!(occt_double_prec(1e16, 17), "10000000000000000");
        assert_eq!(occt_double_prec(1e17, 17), "1e+17");
        assert_eq!(occt_double_prec(123456789012345.0, 15), "123456789012345");
        assert_eq!(occt_double_prec(1e15, 15), "1e+15");
    }

    #[test]
    fn default_float_formatting() {
        assert_eq!(occt_double(0.0), "0");
        assert_eq!(occt_double(1.0), "1");
        assert_eq!(occt_double(-1.5), "-1.5");
        assert_eq!(occt_double(785.3981633974483), "785.398");
        assert_eq!(occt_double(3534.2914291880933), "3534.29");
        assert_eq!(occt_double(1234567.0), "1.23457e+06");
        assert_eq!(occt_double(0.0001), "0.0001");
        assert_eq!(occt_double(0.00001), "1e-05");
        assert_eq!(w15(785.398), "        785.398");
    }

    #[test]
    fn whatis_reports_the_occt_type_line() {
        let mut s = Session::new();
        crate::commands::box_cmd(&mut s, &["b".into(), "1".into(), "2".into(), "3".into()])
            .unwrap();
        let text = whatis(&mut s, &["b".into()]).unwrap();
        assert_eq!(text, "b is a shape SOLID FORWARD\n");
        // A non-drawable keeps the Tcl proc's `<name> is a \n` line (the
        // `check*` guards regexp on exactly that).
        assert_eq!(
            whatis(&mut s, &["nosuch".into()]).unwrap(),
            "nosuch is a \n"
        );
    }

    /// A 2x2x1 box: volume 4, surface 16, edge lengths 20 shared / 40 by
    /// occurrence (four 2-edges, four 2-edges, four 1-edges); the `sprops`
    /// Mass line carries the OCCT field padding.
    #[test]
    fn props_commands_report_the_mass_line() {
        let mut s = Session::new();
        crate::commands::box_cmd(&mut s, &["b".into(), "2".into(), "2".into(), "1".into()])
            .unwrap();
        let volume = vprops(&mut s, &["b".into()]).unwrap();
        assert!(volume.contains(&format!("Mass : {}", w15(4.0))), "{volume}");
        // checkprops's regexp `Mass +: +(...)` must resolve.
        let area = sprops(&mut s, &["b".into(), "1.0e-4".into()]).unwrap();
        assert!(area.contains(&format!("Mass : {}", w15(16.0))), "{area}");
        assert!(
            area.contains("Relative error of mass computation"),
            "{area}"
        );
        let length = lprops(&mut s, &["b".into(), "-skip".into()]).unwrap();
        assert!(
            length.contains(&format!("Mass : {}", w15(20.0))),
            "{length}"
        );
        let occurrences = lprops(&mut s, &["b".into()]).unwrap();
        assert!(
            occurrences.contains(&format!("Mass : {}", w15(40.0))),
            "{occurrences}"
        );
    }

    #[test]
    fn props_center_of_gravity_matches_the_sequence_regexp() {
        let mut s = Session::new();
        box_cmd(&mut s, &["b".into(), "2".into(), "2".into(), "1".into()]).unwrap();
        let out = sprops(&mut s, &["b".into()]).unwrap();
        let re = regex::Regex::new(
            r"Center of gravity[^0-9=]+= +([-0-9.+eE]+)[^0-9=]+= +([-0-9.+eE]+)[^0-9=]+= +([-0-9.+eE]+)",
        )
        .unwrap();
        let captures = re
            .captures(&out)
            .unwrap_or_else(|| panic!("no center match in {out}"));
        let x: f64 = captures[1].parse().unwrap();
        let y: f64 = captures[2].parse().unwrap();
        let z: f64 = captures[3].parse().unwrap();
        assert!((x - 1.0).abs() < 1.0e-9, "x={x}");
        assert!((y - 1.0).abs() < 1.0e-9, "y={y}");
        assert!((z - 0.5).abs() < 1.0e-9, "z={z}");
    }

    #[test]
    fn whatis_reports_the_stored_entity_kind() {
        let mut s = Session::new();
        box_cmd(&mut s, &["b".into(), "2".into(), "2".into(), "1".into()]).unwrap();
        explode(&mut s, &["b".into(), "F".into()]).unwrap();
        assert!(
            whatis(&mut s, &["b_1".into()])
                .unwrap()
                .contains("shape FACE")
        );
        assert!(
            whatis(&mut s, &["b".into()])
                .unwrap()
                .contains("shape SOLID")
        );
        let mut builder = ocad_build::BodyBuilder::new();
        let v = builder.add_vertex(nalgebra::Point3::new(0.0, 0.0, 0.0));
        let w = builder.add_vertex(nalgebra::Point3::new(1.0, 0.0, 0.0));
        builder
            .add_edge(
                ocad_brep::Curve3::Line(
                    ocad_geom::Line3::try_new(
                        nalgebra::Point3::new(0.0, 0.0, 0.0),
                        nalgebra::Vector3::new(1.0, 0.0, 0.0),
                    )
                    .unwrap(),
                ),
                (0.0, 1.0),
                v,
                w,
                &crate::bodies::t(),
            )
            .unwrap();
        s.set_shape("e", builder.build());
        assert!(
            whatis(&mut s, &["e".into()])
                .unwrap()
                .contains("shape EDGE")
        );
    }

    #[test]
    fn unknown_shape_and_bad_epsilon() {
        let mut s = Session::new();
        // An unknown shape answers no output (return 0) before any epsilon
        // check — OCCT's argument order.
        assert_eq!(vprops(&mut s, &["nosuch".into()]).unwrap(), "");
        assert_eq!(
            vprops(&mut s, &["nosuch".into(), "1e-13".into()]).unwrap(),
            ""
        );
        assert!(vprops(&mut s, &[]).is_err());
        // A real shape with an epsilon below the angular precision errors.
        crate::commands::box_cmd(&mut s, &["b".into(), "1".into(), "1".into(), "1".into()])
            .unwrap();
        assert_eq!(
            vprops(&mut s, &["b".into(), "1e-13".into()]).unwrap_err(),
            "epsilon is too small"
        );
    }

    #[test]
    fn face_centroid_integrates_the_surface() {
        // The full cylinder wall: the area-weighted centroid sits on the
        // axis at mid height (the reference integrator's analytic answer).
        let solid = crate::bodies::cylinder_body(1.0, 2.0, 2.0, 0.0, 5.0);
        let wall_face = (0..solid.topo().len_faces() as u32)
            .map(ocad_topo::FaceId)
            .find(|face| {
                matches!(
                    solid.face(*face).unwrap().surface,
                    ocad_brep::Surface::Cylinder(_)
                )
            })
            .expect("cylinder wall face");
        let wall = crate::shapes::face_body(&solid, wall_face).unwrap();
        for use_ in wall.topo().face_loops(ocad_topo::FaceId(0)).unwrap()[0]
            .uses
            .iter()
        {
            let g = wall.edge(use_.edge).unwrap();
            println!(
                "LOOPDBG edge {:?} degen {} curve {:?} range {:?}",
                use_.edge,
                g.degenerated,
                std::mem::discriminant(&g.curve),
                g.range
            );
        }
        let center = center_of_gravity(&wall);
        let expected = nalgebra::Point3::new(1.0, 2.0, 2.5);
        assert!(
            (center - expected).norm() < 5.0e-3,
            "wall centroid {center} vs axis midpoint {expected}"
        );
        // A planar face: the exact polygon centroid.
        let box_body = crate::bodies::box_body([0.0, 0.0, 0.0], [4.0, 6.0, 2.0]);
        let side = crate::shapes::face_body(&box_body, ocad_topo::FaceId(0)).unwrap();
        let center = center_of_gravity(&side);
        // Box face 0 is the x=0 wall (y spans 6, z spans 2).
        let expected = nalgebra::Point3::new(0.0, 3.0, 1.0);
        assert!(
            (center - expected).norm() < 1.0e-9,
            "planar centroid {center} vs polygon centroid {expected}"
        );
    }
}
