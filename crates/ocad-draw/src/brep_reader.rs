//! The ASCII CASCADE topology container reader behind `restore` on shape
//! files: the four geometry tables (locations, 2D curves, 3D curves,
//! surfaces), the polygon/triangulation sections, the `TShapes` record
//! run, and the root reference. Format ground truth is the reference's
//! own persistence readers; the port at rcad-pro served as the read-only
//! cross-check; this module is our own implementation over our own
//! carrier model. Provenance and divergences: tech-selection §29.
//!
//! The public surface mirrors the reference read API parameter for
//! parameter (stream first):
//! - [`read_location_set`] — the location table
//! - [`read_curve2d_set`] / [`read_curve2d`] — the 2D curve table
//! - [`read_curve_set`] / [`read_curve`] — the 3D curve table
//! - [`read_surface_set`] / [`read_surface`] — the surface table
//! - [`read_shape_set`] — the whole container
//! - [`read_shape_record`] — one `TShapes` entry
//!
//! Instance semantics (the load-bearing part): a record's payload sits in
//! its own frame; every reference adds a location composed onto the
//! parent chain (first chain element applied first), so a flat body row
//! exists per (record, accumulated location) pair, with near-identity
//! chains snapped onto the exact identity so the memo can share the rows.
//! Location-table records all land at their file positions (see the
//! table reader).

use nalgebra::{Matrix3, Point2, Point3, Vector2, Vector3, Vector4};

use ocad_brep::{Curve3, RevolutionSurface, Surface, TrimmedCurve3};
use ocad_geom::{
    BSplineCurve, Circle2, Circle3, Curve2, Ellipse2, Ellipse3, Hyperbola2, Hyperbola3, Line2,
    Line3, Parabola2, Parabola3,
};
use ocad_math::Rigid3;

/// One whitespace-separated token view over the container text (the
/// reference's stream extraction skips whitespace uniformly). Numeric
/// reads mirror the stream semantics: a number with trailing characters
/// inside one whitespace run ("2CN" — old writers glue the second pcurve
/// index and the continuity word) reads as the number and leaves the
/// rest for the next read.
pub(crate) struct Tokens<'a> {
    words: Vec<&'a str>,
    pos: usize,
    /// The character remainder of a partially consumed token, served by
    /// the next [`Tokens::word`] before any fresh token.
    pending: Option<&'a str>,
}

impl<'a> Tokens<'a> {
    fn new(text: &'a str) -> Self {
        Self {
            words: text.split_whitespace().collect(),
            pos: 0,
            pending: None,
        }
    }

    fn word(&mut self) -> Option<&'a str> {
        if let Some(rest) = self.pending.take() {
            return Some(rest);
        }
        let w = self.words.get(self.pos)?;
        self.pos += 1;
        Some(w)
    }

    fn real(&mut self) -> Result<f64, String> {
        let w = self
            .word()
            .ok_or_else(|| "unexpected end of container".to_string())?;
        let split = w
            .char_indices()
            .position(|(k, c)| {
                if k == 0 {
                    !(matches!(c, '+' | '-' | '.') || c.is_ascii_digit())
                } else {
                    !(c.is_ascii_digit() || matches!(c, '.' | 'e' | 'E' | '+' | '-'))
                }
            })
            .unwrap_or(w.len());
        match w[..split].parse::<f64>() {
            Ok(v) => {
                if split < w.len() {
                    self.pending = Some(&w[split..]);
                }
                Ok(v)
            }
            Err(e) => Err(format!("bad real {w:?}: {e}")),
        }
    }

    fn int(&mut self) -> Result<i64, String> {
        let w = self
            .word()
            .ok_or_else(|| "unexpected end of container".to_string())?;
        let split: usize = w
            .chars()
            .take_while(|c| c.is_ascii_digit() || *c == '-')
            .map(char::len_utf8)
            .sum();
        match w[..split].parse::<i64>() {
            Ok(v) => {
                if split < w.len() {
                    self.pending = Some(&w[split..]);
                }
                Ok(v)
            }
            Err(e) => Err(format!("bad integer {w:?}: {e}")),
        }
    }

    fn boolean(&mut self) -> Result<bool, String> {
        Ok(self.int()? != 0)
    }

    fn point(&mut self) -> Result<Point3<f64>, String> {
        let x = self.real()?;
        let y = self.real()?;
        let z = self.real()?;
        Ok(Point3::new(x, y, z))
    }

    fn dir(&mut self) -> Result<Vector3<f64>, String> {
        let x = self.real()?;
        let y = self.real()?;
        let z = self.real()?;
        Ok(Vector3::new(x, y, z))
    }

    fn point2(&mut self) -> Result<Point2<f64>, String> {
        let x = self.real()?;
        let y = self.real()?;
        Ok(Point2::new(x, y))
    }

    fn dir2(&mut self) -> Result<Vector2<f64>, String> {
        let x = self.real()?;
        let y = self.real()?;
        Ok(Vector2::new(x, y))
    }

    /// A bare word (section tags, shape tags, the flags run, the
    /// regularity tokens).
    fn buffer(&mut self) -> Result<&'a str, String> {
        self.word()
            .ok_or_else(|| "unexpected end of container".to_string())
    }
}

/// Walks the container preamble (the drawable header line and the
/// version line) up to the first section tag and returns the format
/// version digit: 1, 2 or 3. The version decides two payload extras:
/// pcurve records carry four UV reals in format 2, and triangulation
/// records a normal flag from format 3 on.
fn format_version(tokens: &mut Tokens) -> u8 {
    let mut version = 1u8;
    while tokens.pos < tokens.words.len() {
        let word = tokens.words[tokens.pos];
        if word == "Locations" {
            break;
        }
        let bytes = word.as_bytes();
        if bytes.first() == Some(&b'V') && bytes.get(1).is_some_and(|b| b.is_ascii_digit()) {
            version = bytes[1] - b'0';
        }
        tokens.pos += 1;
    }
    version
}

// ---------------------------------------------------------------------------
// Frames
// ---------------------------------------------------------------------------

/// The 3D frame record read (`P, A, AX, AY` with the y direction flipped
/// when `AY . (A x AX) < 0`): returns the origin, the axis, and an
/// in-plane `(x, y)` pair with `y = A x AX` (sign per the vote).
struct Frame3 {
    origin: Point3<f64>,
    axis: Vector3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
}

fn read_frame3(tokens: &mut Tokens) -> Result<Frame3, String> {
    let origin = tokens.point()?;
    let axis_raw = tokens.dir()?;
    let x_raw = tokens.dir()?;
    let y_stored = tokens.dir()?;
    let norm = axis_raw.norm();
    if !norm.is_finite() || norm <= 1e-12 {
        return Err("zero axis in a frame record".to_string());
    }
    let axis = axis_raw / norm;
    // The in-plane x direction orthogonalizes against the axis.
    let perp = x_raw - axis * x_raw.dot(&axis);
    let x_norm = perp.norm();
    if !x_norm.is_finite() || x_norm <= 1e-12 {
        return Err("axis-parallel x direction in a frame record".to_string());
    }
    let x_dir = perp / x_norm;
    let mut y_dir = axis.cross(&x_dir);
    let vote = y_stored.dot(&(axis_raw.cross(&x_raw)));
    if vote < 0.0 {
        y_dir = -y_dir;
    }
    Ok(Frame3 {
        origin,
        axis,
        x_dir,
        y_dir,
    })
}

/// The 2D frame read (`P, AX, AY`): the stored y only votes — the frame's
/// y direction is the quarter turn of x, sign chosen so it agrees with the
/// stored y (the reference's 2D frame construction).
fn frame2_y_dir(x: Vector2<f64>, y_stored: Vector2<f64>) -> Vector2<f64> {
    if x.x * y_stored.y - x.y * y_stored.x >= 0.0 {
        Vector2::new(-x.y, x.x)
    } else {
        Vector2::new(x.y, -x.x)
    }
}

// ---------------------------------------------------------------------------
// Locations
// ---------------------------------------------------------------------------

/// Reads the location table: `Locations <n>` then per record a simple
/// transform (`1` + 12 reals, matrix rows each followed by its translation
/// entry) or a powered chain (`2` + `(index, power)` pairs terminated by
/// `0`, first chain element applied first). Records that evaluate to the
/// exact identity are not stored (the table indices shift — mirrored from
/// the reference).
pub(crate) fn read_location_set(tokens: &mut Tokens) -> Result<Vec<Rigid3>, String> {
    let tag = tokens.buffer()?;
    if tag != "Locations" {
        return Err(format!("Not a location table ({tag})"));
    }
    let count = tokens.int()?;
    let mut map: Vec<Rigid3> = Vec::new();
    for _ in 0..count {
        let typ = tokens.int()?;
        // Every record lands, at its file position: the reference's
        // identity test ("no datum chain") never fires for records the
        // writers of this dataset produce — a transform record always
        // carries a datum, even when the matrix is the exact identity —
        // and the writers that did skip never wrote the skipped record
        // at all. Skipping here misaligns every later chain reference.
        let location = match typ {
            1 => {
                // Each matrix row streams with its own translation entry
                // (three rotation entries, then the translation
                // component of that row).
                let mut m = Matrix3::identity();
                let mut t = Vector3::zeros();
                for r in 0..3 {
                    for c in 0..3 {
                        *m.get_mut((r, c)).unwrap() = tokens.real()?;
                    }
                    t[r] = tokens.real()?;
                }
                Rigid3::new(m, t)
            }
            2 => {
                let mut acc = Rigid3::identity();
                loop {
                    let index = tokens.int()?;
                    if index == 0 {
                        break;
                    }
                    let power = tokens.int()?;
                    let &base = map
                        .get(index as usize - 1)
                        .ok_or("location reference out of range")?;
                    acc = compose(&powered(&base, power), &acc);
                }
                acc
            }
            other => return Err(format!("bad location type {other}")),
        };
        map.push(location);
    }
    Ok(map)
}

/// The table lookup: index 0 and any out-of-range index answer the
/// identity transform.
fn location_of(map: &[Rigid3], index: usize) -> Rigid3 {
    map.get(index.wrapping_sub(1))
        .copied()
        .unwrap_or_else(Rigid3::identity)
}

/// Whether `t` is within `eps` of the identity; used to snap composed
/// instance locations (an exact chain like `L . L^-1` reproduces the
/// identity only to print precision) onto the exact identity, so the
/// memo shares the arena rows those instances belong to (§29).
fn near_identity(t: &Rigid3, eps: f64) -> bool {
    let mut off = 0.0f64;
    for r in 0..3 {
        for c in 0..3 {
            let want = if r == c { 1.0 } else { 0.0 };
            off = off.max((t.rotation.get((r, c)).unwrap() - want).abs());
        }
        off = off.max(t.translation[r].abs());
    }
    off < eps
}

/// The instance location to memoize under: the input with the
/// near-identity chains snapped.
fn instance_location(t: &Rigid3) -> Rigid3 {
    if near_identity(t, 1.0e-9) {
        Rigid3::identity()
    } else {
        *t
    }
}

/// The child instance location: the accumulated location composed with
/// the reference's location index, near-identity chains snapped.
fn child_location(container: &Container, loc: &Rigid3, index: usize) -> Rigid3 {
    instance_location(&compose(loc, &location_of(&container.locations, index)))
}

/// The rigid composition `outer . inner` (apply `inner` first).
fn compose(outer: &Rigid3, inner: &Rigid3) -> Rigid3 {
    Rigid3::new(
        outer.rotation * inner.rotation,
        outer.translation + outer.rotation * inner.translation,
    )
}

/// A powered rigid transform: `power >= 1` composes `power` copies;
/// `power < 0` inverts first (the rotation transposes, the translation
/// negates through it).
fn powered(base: &Rigid3, power: i64) -> Rigid3 {
    if power < 0 {
        let inv_rot = base.rotation.transpose();
        let inv = Rigid3::new(inv_rot, -(inv_rot * base.translation));
        return powered(&inv, -power);
    }
    let mut acc = Rigid3::identity();
    for _ in 0..power {
        acc = compose(base, &acc);
    }
    acc
}

// ---------------------------------------------------------------------------
// Curves
// ---------------------------------------------------------------------------

/// Reads the curve table: `Curves <n>` then per record [`read_curve`].
pub(crate) fn read_curve_set(tokens: &mut Tokens) -> Result<Vec<Curve3>, String> {
    let tag = tokens.buffer()?;
    if tag != "Curves" {
        return Err(format!("Not a curve table ({tag})"));
    }
    let count = tokens.int()?;
    let mut out = Vec::with_capacity(count as usize);
    for _ in 0..count {
        out.push(read_curve(tokens)?);
    }
    Ok(out)
}

/// One curve record: a kind tag `1..9` (line, circle, ellipse, parabola,
/// hyperbola, bezier, b-spline, trimmed, offset) with the per-kind
/// parameters following. The stored frame's y directions are rebuilt from
/// the axis (the stored y only carries the reference's construction).
pub(crate) fn read_curve(tokens: &mut Tokens) -> Result<Curve3, String> {
    let kind = tokens.int()?;
    match kind {
        1 => {
            let p = tokens.point()?;
            let d = tokens.dir()?;
            let line = Line3::try_new(p, d).map_err(|e| e.to_string())?;
            Ok(Curve3::Line(line))
        }
        2 => {
            let frame = read_frame3(tokens)?;
            let r = tokens.real()?;
            let circle = Circle3::try_new(frame.origin, frame.x_dir, frame.y_dir, r)
                .map_err(|e| e.to_string())?;
            Ok(Curve3::Circle(circle))
        }
        3 => {
            let frame = read_frame3(tokens)?;
            let major = tokens.real()?;
            let minor = tokens.real()?;
            let ellipse = Ellipse3::try_new(frame.origin, frame.x_dir, frame.y_dir, major, minor)
                .map_err(|e| e.to_string())?;
            Ok(Curve3::Ellipse(ellipse))
        }
        4 => {
            let frame = read_frame3(tokens)?;
            let focal = tokens.real()?;
            let parabola = Parabola3::try_new_with_x(frame.origin, frame.axis, frame.x_dir, focal)
                .map_err(|e| e.to_string())?;
            Ok(Curve3::Parabola(parabola))
        }
        5 => {
            let frame = read_frame3(tokens)?;
            let major = tokens.real()?;
            let minor = tokens.real()?;
            let hyperbola =
                Hyperbola3::try_new(frame.origin, frame.x_dir, frame.y_dir, major, minor)
                    .map_err(|e| e.to_string())?;
            Ok(Curve3::Hyperbola(hyperbola))
        }
        6 => {
            // A Bezier curve is its clamped B-spline form over [0, 1]
            // (knots at multiplicity degree + 1).
            let rational = tokens.boolean()?;
            let degree = tokens.int()? as usize;
            let count = degree + 1;
            let poles = read_poles(tokens, count, rational)?;
            let mut knots = vec![0.0; degree + 1];
            knots.extend(std::iter::repeat_n(1.0, degree + 1));
            BSplineCurve::try_new(degree, knots, poles)
                .map(Curve3::Spline)
                .map_err(|e| e.to_string())
        }
        7 => {
            let rational = tokens.boolean()?;
            let periodic = tokens.boolean()?;
            let degree = tokens.int()? as usize;
            let nbpoles = tokens.int()? as usize;
            let nbknots = tokens.int()? as usize;
            let poles = read_poles(tokens, nbpoles, rational)?;
            let mut knots_mults = Vec::with_capacity(nbknots);
            for _ in 0..nbknots {
                let v = tokens.real()?;
                let m = tokens.int()? as usize;
                knots_mults.push((v, m));
            }
            let (knots, poles) = spline_knots_and_poles(degree, periodic, &knots_mults, poles)?;
            BSplineCurve::try_new(degree, knots, poles)
                .map(Curve3::Spline)
                .map_err(|e| e.to_string())
        }
        8 => {
            let u1 = tokens.real()?;
            let u2 = tokens.real()?;
            let basis = read_curve(tokens)?;
            Ok(Curve3::Trimmed(Box::new(TrimmedCurve3 {
                basis,
                u1,
                u2,
                sense: true,
            })))
        }
        9 => {
            let offset = tokens.real()?;
            let reference = tokens.dir()?;
            let basis = read_curve(tokens)?;
            Ok(Curve3::Offset(Box::new(ocad_brep::OffsetCurve3 {
                basis,
                distance: offset,
                ref_dir: reference,
            })))
        }
        other => Err(format!("unknown curve kind {other}")),
    }
}

/// `count` pole triples, each followed by a weight when rational.
fn read_poles(
    tokens: &mut Tokens,
    count: usize,
    rational: bool,
) -> Result<Vec<Vector4<f64>>, String> {
    let mut poles = Vec::with_capacity(count);
    for _ in 0..count {
        let p = tokens.point()?;
        let w = if rational { tokens.real()? } else { 1.0 };
        poles.push(Vector4::new(p.x, p.y, p.z, w));
    }
    Ok(poles)
}

/// The knot/pole form our clamped-only spline model carries: the expanded
/// knot run as stored, and — for a periodic record — the boundary runs
/// lifted to degree + 1 with the wrap-around poles appended (§29: the
/// evaluation over one period is identical, only the storage differs).
fn spline_knots_and_poles(
    degree: usize,
    periodic: bool,
    knots_mults: &[(f64, usize)],
    poles: Vec<Vector4<f64>>,
) -> Result<(Vec<f64>, Vec<Vector4<f64>>), String> {
    let mut knots: Vec<f64> = Vec::new();
    for &(v, m) in knots_mults {
        if !v.is_finite() {
            return Err("non-finite knot".to_string());
        }
        if m == 0 {
            return Err("zero knot multiplicity".to_string());
        }
        knots.extend(std::iter::repeat_n(v, m));
    }
    if !periodic {
        return Ok((knots, poles));
    }
    let p = degree;
    let Some(&first) = knots.first() else {
        return Err("empty knot run".to_string());
    };
    let Some(&last) = knots.last() else {
        return Err("empty knot run".to_string());
    };
    let lead = knots.iter().take_while(|&&k| k == first).count();
    let trail = knots.iter().rev().take_while(|&&k| k == last).count();
    if lead + trail > knots.len() {
        return Err("degenerate periodic knot run".to_string());
    }
    let interior = &knots[lead..knots.len() - trail];
    let mut clamped = vec![first; p + 1];
    clamped.extend_from_slice(interior);
    clamped.extend(std::iter::repeat_n(last, p + 1));
    let needed = clamped
        .len()
        .checked_sub(p + 1)
        .ok_or("knot run shorter than the degree")?;
    let appended = needed
        .checked_sub(poles.len())
        .ok_or("pole count too large for the knot run")?;
    if appended > poles.len() {
        return Err(format!(
            "periodic wrap needs {appended} trailing poles but only {} are stored",
            poles.len()
        ));
    }
    let mut wrapped = poles.clone();
    wrapped.extend_from_slice(&poles[..appended]);
    Ok((clamped, wrapped))
}

// ---------------------------------------------------------------------------
// Curve2ds
// ---------------------------------------------------------------------------

/// Reads the 2D curve table: `Curve2ds <n>` then per record
/// [`read_curve2d`].
pub(crate) fn read_curve2d_set(tokens: &mut Tokens) -> Result<Vec<Curve2>, String> {
    let tag = tokens.buffer()?;
    if tag != "Curve2ds" {
        return Err(format!("Not a curve2d table ({tag})"));
    }
    let count = tokens.int()?;
    let mut out = Vec::with_capacity(count as usize);
    for _ in 0..count {
        out.push(read_curve2d(tokens)?);
    }
    Ok(out)
}

/// One 2D curve record (the pcurve carriers; kinds `1..9` with the same
/// tag order as the 3D set).
pub(crate) fn read_curve2d(tokens: &mut Tokens) -> Result<Curve2, String> {
    let kind = tokens.int()?;
    match kind {
        1 => {
            let p = tokens.point2()?;
            let d = tokens.dir2()?;
            let line = Line2::try_new(p, d).map_err(|e| e.to_string())?;
            Ok(Curve2::Line(line))
        }
        2 => {
            let p = tokens.point2()?;
            let ax = tokens.dir2()?;
            let ay = tokens.dir2()?;
            let r = tokens.real()?;
            let circle = Circle2::try_new(p, ax, Some(frame2_y_dir(ax, ay)), r)
                .map_err(|e| e.to_string())?;
            Ok(Curve2::Circle(circle))
        }
        3 => {
            let p = tokens.point2()?;
            let ax = tokens.dir2()?;
            let ay = tokens.dir2()?;
            let major = tokens.real()?;
            let minor = tokens.real()?;
            let ellipse = Ellipse2::try_new(p, ax, Some(frame2_y_dir(ax, ay)), major, minor)
                .map_err(|e| e.to_string())?;
            Ok(Curve2::Ellipse(ellipse))
        }
        4 => {
            let p = tokens.point2()?;
            let ax = tokens.dir2()?;
            let focal = tokens.real()?;
            let parabola = Parabola2::try_new(p, ax, focal).map_err(|e| e.to_string())?;
            Ok(Curve2::Parabola(parabola))
        }
        5 => {
            let p = tokens.point2()?;
            let ax = tokens.dir2()?;
            let ay = tokens.dir2()?;
            let major = tokens.real()?;
            let minor = tokens.real()?;
            let hyperbola = Hyperbola2::try_new(p, ax, Some(frame2_y_dir(ax, ay)), major, minor)
                .map_err(|e| e.to_string())?;
            Ok(Curve2::Hyperbola(hyperbola))
        }
        6 => {
            let rational = tokens.boolean()?;
            let degree = tokens.int()? as usize;
            let count = degree + 1;
            let poles = read_poles2d(tokens, count, rational)?;
            let mut knots = vec![0.0; degree + 1];
            knots.extend(std::iter::repeat_n(1.0, degree + 1));
            BSplineCurve::try_new(degree, knots, poles)
                .map(Curve2::Spline)
                .map_err(|e| e.to_string())
        }
        7 => {
            let rational = tokens.boolean()?;
            let periodic = tokens.boolean()?;
            let degree = tokens.int()? as usize;
            let nbpoles = tokens.int()? as usize;
            let nbknots = tokens.int()? as usize;
            let poles = read_poles2d(tokens, nbpoles, rational)?;
            let mut knots_mults = Vec::with_capacity(nbknots);
            for _ in 0..nbknots {
                let v = tokens.real()?;
                let m = tokens.int()? as usize;
                knots_mults.push((v, m));
            }
            let (knots, poles) = spline_knots_and_poles(degree, periodic, &knots_mults, poles)?;
            BSplineCurve::try_new(degree, knots, poles)
                .map(Curve2::Spline)
                .map_err(|e| e.to_string())
        }
        8 => {
            let u1 = tokens.real()?;
            let u2 = tokens.real()?;
            let basis = read_curve2d(tokens)?;
            Ok(Curve2::Trimmed(Box::new(ocad_geom::TrimmedCurve2 {
                basis,
                u1,
                u2,
                sense: true,
            })))
        }
        9 => {
            let offset = tokens.real()?;
            let basis = read_curve2d(tokens)?;
            Ok(Curve2::Offset(Box::new(ocad_geom::OffsetCurve2 {
                basis,
                distance: offset,
            })))
        }
        other => Err(format!("unknown curve2d kind {other}")),
    }
}

fn read_poles2d(
    tokens: &mut Tokens,
    count: usize,
    rational: bool,
) -> Result<Vec<Vector4<f64>>, String> {
    let mut poles = Vec::with_capacity(count);
    for _ in 0..count {
        let p = tokens.point2()?;
        let w = if rational { tokens.real()? } else { 1.0 };
        poles.push(Vector4::new(p.x, p.y, 0.0, w));
    }
    Ok(poles)
}

// ---------------------------------------------------------------------------
// Surfaces
// ---------------------------------------------------------------------------

/// One curve-carrier file body (the `DrawTrSurf_Curve` /
/// `DrawTrSurf_BSplineCurve` header forms): the header word, then one
/// curve record.
pub fn read_carrier_curve(text: &str) -> Result<Curve3, String> {
    let mut tokens = Tokens::new(text);
    tokens.word();
    read_curve(&mut tokens)
}

/// One surface-carrier file body (the `DrawTrSurf_Surface` /
/// `DrawTrSurf_BSplineSurface` header forms): the header word, then one
/// surface record. The rectangular-trim kind returns its window — the
/// carrier's accessible domain — beside the basis surface.
/// The trim window of a rectangular-trim carrier record.
pub type CarrierWindow = Option<(f64, f64, f64, f64)>;

pub fn read_carrier_surface(text: &str) -> Result<(Surface, CarrierWindow), String> {
    let mut tokens = Tokens::new(text);
    tokens.word();
    let kind = tokens.int()?;
    if kind == 10 {
        let u1 = tokens.real()?;
        let u2 = tokens.real()?;
        let v1 = tokens.real()?;
        let v2 = tokens.real()?;
        let kind2 = tokens.int()?;
        let basis = read_surface_of_kind(&mut tokens, kind2)?;
        return Ok((basis, Some((u1, u2, v1, v2))));
    }
    Ok((read_surface_of_kind(&mut tokens, kind)?, None))
}

/// Reads the surface table: `Surfaces <n>` then per record
/// [`read_surface`].
pub(crate) fn read_surface_set(tokens: &mut Tokens) -> Result<Vec<Surface>, String> {
    let tag = tokens.buffer()?;
    if tag != "Surfaces" {
        return Err(format!("Not a surface table ({tag})"));
    }
    let count = tokens.int()?;
    let mut out = Vec::with_capacity(count as usize);
    for _ in 0..count {
        out.push(read_surface(tokens)?);
    }
    Ok(out)
}

/// One surface record: a kind tag `1..11` (plane, cylinder, cone, sphere,
/// torus, extrusion, revolution, bezier, b-spline, rectangular trim,
/// offset).
pub(crate) fn read_surface(tokens: &mut Tokens) -> Result<Surface, String> {
    let kind = tokens.int()?;
    read_surface_of_kind(tokens, kind)
}

/// The per-kind surface payload reader, dispatching on the record's kind
/// tag (the reference's stream-operator table).
pub(crate) fn read_surface_of_kind(tokens: &mut Tokens, kind: i64) -> Result<Surface, String> {
    match kind {
        1 => {
            let frame = read_frame3(tokens)?;
            let plane = ocad_geom::Plane::try_new(frame.origin, frame.x_dir, frame.y_dir)
                .map_err(|e| e.to_string())?;
            Ok(Surface::Plane(plane))
        }
        2 => {
            let frame = read_frame3(tokens)?;
            let r = tokens.real()?;
            let cylinder =
                ocad_geom::Cylinder::try_new(frame.origin, frame.axis, frame.x_dir, frame.y_dir, r)
                    .map_err(|e| e.to_string())?;
            Ok(Surface::Cylinder(cylinder))
        }
        3 => {
            let frame = read_frame3(tokens)?;
            let r = tokens.real()?;
            let ang = tokens.real()?;
            // The frame location sits on the reference ring of radius `r`:
            // the apex is `r / tan(ang)` DOWN the axis from it, and that
            // offset is this carrier's axial parameter at the ring.
            let v_zero = r / ang.tan();
            let apex = frame.origin - frame.axis * v_zero;
            let cone = ocad_geom::Cone::try_new(apex, frame.axis, frame.x_dir, frame.y_dir, ang)
                .map_err(|e| e.to_string())?
                .with_v_zero(v_zero);
            Ok(Surface::Cone(cone))
        }
        4 => {
            let frame = read_frame3(tokens)?;
            let r = tokens.real()?;
            let sphere =
                ocad_geom::Sphere::try_new(frame.origin, frame.x_dir, frame.y_dir, frame.axis, r)
                    .map_err(|e| e.to_string())?;
            Ok(Surface::Sphere(sphere))
        }
        5 => {
            let frame = read_frame3(tokens)?;
            let major = tokens.real()?;
            let minor = tokens.real()?;
            let torus = ocad_geom::Torus::try_new(
                frame.origin,
                frame.x_dir,
                frame.y_dir,
                frame.axis,
                major,
                minor,
            )
            .map_err(|e| e.to_string())?;
            Ok(Surface::Torus(torus))
        }
        6 => {
            let d = tokens.dir()?;
            let basis = read_curve(tokens)?;
            let norm = d.norm();
            if !norm.is_finite() || norm <= 1e-12 {
                return Err("zero extrusion direction".to_string());
            }
            let extrusion = ocad_brep::ExtrusionSurface {
                basis,
                dir: d / norm,
            };
            Ok(Surface::Extrusion(extrusion))
        }
        7 => {
            let p = tokens.point()?;
            let d = tokens.dir()?;
            let basis = read_curve(tokens)?;
            let norm = d.norm();
            if !norm.is_finite() || norm <= 1e-12 {
                return Err("zero revolution axis".to_string());
            }
            let revolution = RevolutionSurface {
                basis,
                origin: p,
                dir: d / norm,
            };
            Ok(Surface::Revolution(revolution))
        }
        8 => {
            // Bezier surface: poles u-major over [0, 1] in both directions;
            // our grid is row-major over v (index = j * n_u + i), so the
            // record order transposes into it.
            let urational = tokens.boolean()?;
            let vrational = tokens.boolean()?;
            let udegree = tokens.int()? as usize;
            let vdegree = tokens.int()? as usize;
            let nb_u = udegree + 1;
            let nb_v = vdegree + 1;
            let rational = urational || vrational;
            let mut grid = vec![Vector4::zeros(); nb_u * nb_v];
            for i in 0..nb_u {
                for j in 0..nb_v {
                    let p = tokens.point()?;
                    let w = if rational { tokens.real()? } else { 1.0 };
                    grid[j * nb_u + i] = Vector4::new(p.x, p.y, p.z, w);
                }
            }
            let mut ku = vec![0.0; nb_u];
            ku.extend(std::iter::repeat_n(1.0, nb_u));
            let mut kv = vec![0.0; nb_v];
            kv.extend(std::iter::repeat_n(1.0, nb_v));
            let bspline = ocad_geom::BSplineSurface::try_new(udegree, vdegree, ku, kv, grid)
                .map_err(|e| e.to_string())?;
            Ok(Surface::Spline(bspline))
        }
        9 => {
            let urational = tokens.boolean()?;
            let vrational = tokens.boolean()?;
            let uperiodic = tokens.boolean()?;
            let vperiodic = tokens.boolean()?;
            let udegree = tokens.int()? as usize;
            let vdegree = tokens.int()? as usize;
            let nbupoles = tokens.int()? as usize;
            let nbvpoles = tokens.int()? as usize;
            let nbuknots = tokens.int()? as usize;
            let nbvknots = tokens.int()? as usize;
            let rational = urational || vrational;
            // Poles u-major; the grid is row-major over v.
            let mut grid = vec![Vector4::zeros(); nbupoles * nbvpoles];
            for i in 0..nbupoles {
                for j in 0..nbvpoles {
                    let p = tokens.point()?;
                    let w = if rational { tokens.real()? } else { 1.0 };
                    grid[j * nbupoles + i] = Vector4::new(p.x, p.y, p.z, w);
                }
            }
            let mut u_knots_mults = Vec::with_capacity(nbuknots);
            for _ in 0..nbuknots {
                let v = tokens.real()?;
                let m = tokens.int()? as usize;
                u_knots_mults.push((v, m));
            }
            let mut v_knots_mults = Vec::with_capacity(nbvknots);
            for _ in 0..nbvknots {
                let v = tokens.real()?;
                let m = tokens.int()? as usize;
                v_knots_mults.push((v, m));
            }
            let (knots_u, grid) = if uperiodic {
                clamp_surface_u(udegree, nbupoles, &u_knots_mults, grid)?
            } else {
                (expand_knots(&u_knots_mults)?, grid)
            };
            let (knots_v, grid) = if vperiodic {
                clamp_surface_v(vdegree, knots_u.len() - udegree - 1, &v_knots_mults, grid)?
            } else {
                (expand_knots(&v_knots_mults)?, grid)
            };
            let bspline =
                ocad_geom::BSplineSurface::try_new(udegree, vdegree, knots_u, knots_v, grid)
                    .map_err(|e| e.to_string())?;
            Ok(Surface::Spline(bspline))
        }
        10 => {
            // The rectangular trim: the face's wires carry the true
            // domain, so the basis surface alone lands (§29).
            let _u1 = tokens.real()?;
            let _u2 = tokens.real()?;
            let _v1 = tokens.real()?;
            let _v2 = tokens.real()?;
            read_surface(tokens)
        }
        11 => {
            let offset = tokens.real()?;
            let basis = read_surface(tokens)?;
            Ok(Surface::Offset(Box::new(ocad_brep::OffsetSurface {
                basis,
                distance: offset,
            })))
        }
        other => Err(format!("unknown surface kind {other}")),
    }
}

fn expand_knots(knots_mults: &[(f64, usize)]) -> Result<Vec<f64>, String> {
    let mut knots = Vec::new();
    for &(v, m) in knots_mults {
        if !v.is_finite() {
            return Err("non-finite knot".to_string());
        }
        if m == 0 {
            return Err("zero knot multiplicity".to_string());
        }
        knots.extend(std::iter::repeat_n(v, m));
    }
    Ok(knots)
}

/// Clamps one periodic u direction of the pole grid: each row gains its
/// wrap-around poles, the boundary knot runs lift to degree + 1.
/// `n_upoles` is the u pole count of the incoming grid (the reference's
/// periodic pole count excludes the wrap poles).
fn clamp_surface_u(
    degree: usize,
    n_upoles: usize,
    knots_mults: &[(f64, usize)],
    grid: Vec<Vector4<f64>>,
) -> Result<(Vec<f64>, Vec<Vector4<f64>>), String> {
    let knots = expand_knots(knots_mults)?;
    let p = degree;
    let Some(&first) = knots.first() else {
        return Err("empty u knot run".to_string());
    };
    let Some(&last) = knots.last() else {
        return Err("empty u knot run".to_string());
    };
    let lead = knots.iter().take_while(|&&k| k == first).count();
    let trail = knots.iter().rev().take_while(|&&k| k == last).count();
    if lead + trail > knots.len() {
        return Err("degenerate periodic u knot run".to_string());
    }
    let interior = knots[lead..knots.len() - trail].to_vec();
    let mut clamped = vec![first; p + 1];
    clamped.extend_from_slice(&interior);
    clamped.extend(std::iter::repeat_n(last, p + 1));
    let needed = clamped
        .len()
        .checked_sub(p + 1)
        .ok_or("u knot run shorter than the degree")?;
    let appended = needed
        .checked_sub(n_upoles)
        .ok_or("u pole count too large for the knot run")?;
    if appended > n_upoles {
        return Err(format!("u periodic wrap needs {appended} poles"));
    }
    if grid.is_empty() || !grid.len().is_multiple_of(n_upoles) {
        return Err("pole grid does not split into whole u rows".to_string());
    }
    let n_rows = grid.len() / n_upoles;
    let mut out = Vec::with_capacity(grid.len() + n_rows * appended);
    for row in grid.chunks(n_upoles) {
        out.extend_from_slice(row);
        out.extend_from_slice(&row[..appended]);
    }
    Ok((clamped, out))
}

/// Clamps one periodic v direction of the pole grid: the first rows wrap
/// around as trailing rows, the boundary knot runs lifts to degree + 1.
/// `n_upoles` is the (already u-clamped) row width; the incoming grid
/// holds `n_vpoles` rows.
fn clamp_surface_v(
    degree: usize,
    n_upoles: usize,
    knots_mults: &[(f64, usize)],
    grid: Vec<Vector4<f64>>,
) -> Result<(Vec<f64>, Vec<Vector4<f64>>), String> {
    let knots = expand_knots(knots_mults)?;
    let p = degree;
    let Some(&first) = knots.first() else {
        return Err("empty v knot run".to_string());
    };
    let Some(&last) = knots.last() else {
        return Err("empty v knot run".to_string());
    };
    let lead = knots.iter().take_while(|&&k| k == first).count();
    let trail = knots.iter().rev().take_while(|&&k| k == last).count();
    if lead + trail > knots.len() {
        return Err("degenerate periodic v knot run".to_string());
    }
    let interior = knots[lead..knots.len() - trail].to_vec();
    let mut clamped = vec![first; p + 1];
    clamped.extend_from_slice(&interior);
    clamped.extend(std::iter::repeat_n(last, p + 1));
    let needed = clamped
        .len()
        .checked_sub(p + 1)
        .ok_or("v knot run shorter than the degree")?;
    let n_vpoles = grid.len().checked_div(n_upoles).ok_or("empty pole grid")?;
    let appended = needed
        .checked_sub(n_vpoles)
        .ok_or("v pole count too large for the knot run")?;
    if appended > n_vpoles {
        return Err(format!("v periodic wrap needs {appended} poles"));
    }
    if appended * n_upoles > grid.len() {
        return Err("pole grid too small for the v periodic wrap".to_string());
    }
    let mut out = grid.clone();
    out.extend_from_slice(&grid[..appended * n_upoles]);
    Ok((clamped, out))
}

// ---------------------------------------------------------------------------
// Polygon and triangulation sections (read and discarded: our carriers
// keep no tessellation)
// ---------------------------------------------------------------------------

/// `Polygon3D <n>`: per record `nodes hasparameters deflection`, node
/// triples, parameters when flagged.
fn consume_polygon3d(tokens: &mut Tokens) -> Result<(), String> {
    let tag = tokens.buffer()?;
    if !tag.starts_with("Polygon3D") {
        return Err(format!("Not the Polygon3D section ({tag})"));
    }
    let count = tokens.int()?;
    for _ in 0..count {
        let nodes = tokens.int()? as usize;
        let has_parameters = tokens.int()? != 0;
        let _deflection = tokens.real()?;
        for _ in 0..nodes {
            let _p = tokens.point()?;
        }
        if has_parameters {
            for _ in 0..nodes {
                let _t = tokens.real()?;
            }
        }
    }
    Ok(())
}

/// `PolygonOnTriangulations <n>`: per record `nodes`, node indices, the
/// parameters marker word, `deflection hasparameters`, parameters when
/// flagged.
fn consume_polygons_on_triangulation(tokens: &mut Tokens) -> Result<(), String> {
    let tag = tokens.buffer()?;
    if !tag.starts_with("PolygonOnTriangulation") {
        return Err(format!("Not the PolygonOnTriangulations section ({tag})"));
    }
    let count = tokens.int()?;
    for _ in 0..count {
        let nodes = tokens.int()? as usize;
        for _ in 0..nodes {
            let _n = tokens.int()?;
        }
        // The parameters marker word (always `p` in the compact form),
        // read and checked only lightly.
        let marker = tokens.buffer()?;
        if marker != "p" {
            return Err(format!("bad polygon parameters marker {marker}"));
        }
        let _deflection = tokens.real()?;
        let has_parameters = tokens.int()? != 0;
        if has_parameters {
            for _ in 0..nodes {
                let _t = tokens.real()?;
            }
        }
    }
    Ok(())
}

/// `Triangulations <n>`: per record `nodes triangles hasUV [hasNormals]
/// deflection`, node triples, UV pairs, triangle indices, normal triples.
fn consume_triangulations(tokens: &mut Tokens, version: u8) -> Result<(), String> {
    let tag = tokens.buffer()?;
    if !tag.starts_with("Triangulations") {
        return Err(format!("Not the Triangulations section ({tag})"));
    }
    let count = tokens.int()?;
    for _ in 0..count {
        let nodes = tokens.int()? as usize;
        let triangles = tokens.int()? as usize;
        let has_uv = tokens.int()? != 0;
        let has_normals = if version >= 3 {
            tokens.int()? != 0
        } else {
            false
        };
        let _deflection = tokens.real()?;
        for _ in 0..nodes {
            let _p = tokens.point()?;
        }
        if has_uv {
            for _ in 0..nodes {
                let _uv = tokens.point2()?;
            }
        }
        for _ in 0..triangles {
            let _a = tokens.int()?;
            let _b = tokens.int()?;
            let _c = tokens.int()?;
        }
        if has_normals {
            for _ in 0..nodes {
                let _n = tokens.dir()?;
            }
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// The shape container
// ---------------------------------------------------------------------------

/// One topology tag of the `TShapes` table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum TopoTag {
    Vertex,
    Edge,
    Wire,
    Face,
    Shell,
    Solid,
    CompSolid,
    Compound,
}

impl TopoTag {
    fn from_buffer(buffer: &str) -> Result<Self, String> {
        match buffer {
            "Ve" => Ok(Self::Vertex),
            "Ed" => Ok(Self::Edge),
            "Wi" => Ok(Self::Wire),
            "Fa" => Ok(Self::Face),
            "Sh" => Ok(Self::Shell),
            "So" => Ok(Self::Solid),
            "CS" => Ok(Self::CompSolid),
            "Co" => Ok(Self::Compound),
            other => Err(format!("unknown shape tag {other}")),
        }
    }
}

/// One sub-shape reference: orientation char, 1-based record index
/// counted from the file END (`count - n + 1`), location index.
#[derive(Debug, Clone, Copy)]
pub(crate) struct ShapeRef {
    /// The reference char is `-` (internal/external chars ride forward,
    /// §29).
    pub reversed: bool,
    pub record: usize,
    pub location: usize,
}

/// The edge record's 3D curve reference: curve table index, location
/// index, and the parameter range.
pub type EdgeCurveRef = (f64, bool, Option<(usize, usize, (f64, f64))>);

/// The edge record's first pcurve reference: pcurve table index, surface
/// table index, surface location index, and the parameter range.
pub type EdgePcurveRef = (usize, usize, usize, (f64, f64));

/// One `TShapes` record: tag, the per-kind geometry payload, the flag
/// run, and the sub-shape references.
#[derive(Debug)]
pub(crate) struct ShapeRecord {
    pub tag: TopoTag,
    /// Vertex: (tolerance, point); Edge: (tolerance, degenerated, 3D
    /// curve ref with range, first pcurve ref); Face: (tolerance,
    /// surface index, location index, natural restriction); empty for
    /// the aggregate tags.
    pub vertex: Option<(f64, Point3<f64>)>,
    /// Edge payload: (tolerance, degenerated, curve index, curve
    /// location, range).
    pub edge: Option<EdgeCurveRef>,
    /// The first pcurve reference of an edge record (the 3D-curve
    /// synthesis source for pcurve-only edges).
    #[allow(dead_code)]
    pub pcurve: Option<EdgePcurveRef>,
    pub face: Option<(f64, usize, usize, bool)>,
    pub flags: [bool; 7],
    pub refs: Vec<ShapeRef>,
}

/// Reads the whole container after its version line: locations,
/// curve2ds, curves, the polygon sections, surfaces, triangulations,
/// `TShapes` records, and the root reference.
pub(crate) fn read_shape_set(tokens: &mut Tokens) -> Result<Container, String> {
    let version = format_version(tokens);
    let locations = read_location_set(tokens)?;
    let curves2d = read_curve2d_set(tokens)?;
    let curves = read_curve_set(tokens)?;
    consume_polygon3d(tokens)?;
    consume_polygons_on_triangulation(tokens)?;
    let surfaces = read_surface_set(tokens)?;
    consume_triangulations(tokens, version)?;
    let tag = tokens.buffer()?;
    if tag != "TShapes" {
        return Err(format!("Not a TShape table ({tag})"));
    }
    let count = tokens.int()? as usize;
    let mut records = Vec::with_capacity(count);
    for _ in 0..count {
        records.push(read_shape_record(tokens, count, version)?);
    }
    // The root reference sits after a blank line; the token view skips
    // whitespace uniformly.
    let root = read_shape_ref(tokens, count)?;
    Ok(Container {
        locations,
        curves2d,
        curves,
        surfaces,
        records,
        root,
    })
}

/// The whole parsed container: the geometry tables, the `TShapes`
/// records in file order, and the root reference.
pub(crate) struct Container {
    pub locations: Vec<Rigid3>,
    /// The parsed pcurve table; the engine derives UV on demand, so the
    /// rows stay unread until the pcurve-carrying slices land.
    #[allow(dead_code)]
    pub curves2d: Vec<Curve2>,
    pub curves: Vec<Curve3>,
    pub surfaces: Vec<Surface>,
    pub records: Vec<ShapeRecord>,
    pub root: ShapeRef,
}

/// One `TShapes` entry (tag + geometry payload + flag run + sub-shape
/// reference list).
pub(crate) fn read_shape_record(
    tokens: &mut Tokens,
    count: usize,
    version: u8,
) -> Result<ShapeRecord, String> {
    let tag = tokens.buffer()?;
    let tag = TopoTag::from_buffer(tag)?;
    let mut record = ShapeRecord {
        tag,
        vertex: None,
        edge: None,
        pcurve: None,
        face: None,
        flags: [false; 7],
        refs: Vec::new(),
    };
    match tag {
        TopoTag::Vertex => {
            let tol = tokens.real()?;
            let p = tokens.point()?;
            // The point-representation loop: (parameter, kind) pairs,
            // kind 0 terminates.
            loop {
                let _p1 = tokens.real()?;
                let val = tokens.int()?;
                if val <= 0 {
                    break;
                }
                match val {
                    1 => {
                        let _c = tokens.int()?;
                    }
                    2 => {
                        let _pc = tokens.int()?;
                        let _s = tokens.int()?;
                    }
                    3 => {
                        let _p2 = tokens.real()?;
                        let _s = tokens.int()?;
                    }
                    _ => return Err(format!("unknown vertex point kind {val}")),
                }
                let _l = tokens.int()?;
            }
            record.vertex = Some((tol, p));
        }
        TopoTag::Edge => {
            let tol = tokens.real()?;
            let same_parameter = tokens.int()?;
            let same_range = tokens.int()?;
            let degenerated = tokens.int()? != 0;
            let _ = (same_parameter, same_range);
            let mut curve = None;
            loop {
                let val = tokens.int()?;
                match val {
                    1 => {
                        let c = tokens.int()? as usize;
                        let l = tokens.int()? as usize;
                        let first = tokens.real()?;
                        let last = tokens.real()?;
                        curve = Some((c, l, (first, last)));
                    }
                    2 | 3 => {
                        let pc = tokens.int()? as usize;
                        let _pc2 = if val == 3 { Some(tokens.int()?) } else { None };
                        if val == 3 {
                            consume_regularity(tokens)?;
                        }
                        let s = tokens.int()? as usize;
                        let l = tokens.int()? as usize;
                        let first = tokens.real()?;
                        let last = tokens.real()?;
                        if version == 2 {
                            // The four UV tail reals of format 2.
                            for _ in 0..4 {
                                let _uv = tokens.real()?;
                            }
                        }
                        if record.pcurve.is_none() {
                            record.pcurve = Some((pc, s, l, (first, last)));
                        }
                    }
                    4 => {
                        consume_regularity(tokens)?;
                        let _s = tokens.int()?;
                        let _l = tokens.int()?;
                        let _s2 = tokens.int()?;
                        let _l2 = tokens.int()?;
                    }
                    5 => {
                        let _c = tokens.int()?;
                        let _l = tokens.int()?;
                    }
                    6 | 7 => {
                        let _pt = tokens.int()?;
                        let _pt2 = if val == 7 { Some(tokens.int()?) } else { None };
                        let _t = tokens.int()?;
                        let _l = tokens.int()?;
                    }
                    _ => break,
                }
            }
            record.edge = Some((tol, degenerated, curve));
        }
        TopoTag::Face => {
            let val = tokens.int()?;
            if val == 0 || val == 1 {
                let tol = tokens.real()?;
                let s = tokens.int()? as usize;
                let l = tokens.int()? as usize;
                record.face = Some((tol, s, l, val == 1));
            } else if val == 2 {
                // Triangulation-only face: no carrier (§29).
                let _s = tokens.int()?;
            }
            // The reference's two line reads after the surface pair: the
            // record line's remainder is invisible to the token view, but
            // the NEXT line may carry the face triangulation (`2 <index>`,
            // old writers emit it alongside a surface). The flag run can
            // never be the bare word `2`, so a peek is unambiguous; the
            // index is read and discarded (no tessellation carrier).
            if val != 2 && tokens.words.get(tokens.pos) == Some(&"2") {
                tokens.pos += 1;
                let _triangulation = tokens.int()?;
            }
        }
        TopoTag::Wire
        | TopoTag::Shell
        | TopoTag::Solid
        | TopoTag::CompSolid
        | TopoTag::Compound => {}
    }
    // The flag run: seven 0/1 digits as one token.
    let flags = tokens.buffer()?;
    if flags.len() >= 7 {
        for (k, slot) in record.flags.iter_mut().enumerate() {
            *slot = flags.as_bytes()[k] == b'1';
        }
    }
    // Sub-shape references until the null marker, which the record
    // consumes (the next record's tag follows immediately).
    while matches!(tokens.words.get(tokens.pos), Some(next) if *next != "*") {
        let r = read_shape_ref(tokens, count)?;
        record.refs.push(r);
    }
    if tokens.words.get(tokens.pos) == Some(&"*") {
        tokens.pos += 1;
    }
    Ok(record)
}

/// The continuity token of pcurve records: a two-character word (`C0`,
/// `G1`, ...), consumed and unchecked — our carriers derive continuity
/// from the shared geometry.
fn consume_regularity(tokens: &mut Tokens) -> Result<(), String> {
    let word = tokens.buffer()?;
    let ok = match word.as_bytes() {
        [b'C', d] => d.is_ascii_digit() || *d == b'N',
        [b'G', d] => d.is_ascii_digit(),
        _ => false,
    };
    if ok {
        Ok(())
    } else {
        Err(format!("bad continuity token {word}"))
    }
}

/// One reference: `(orientation char, index from the end, location)`.
pub(crate) fn read_shape_ref(tokens: &mut Tokens, count: usize) -> Result<ShapeRef, String> {
    let buffer = tokens.buffer()?;
    if buffer == "*" {
        return Err("null marker reached".to_string());
    }
    let Some(&lead) = buffer.as_bytes().first() else {
        return Err(format!("bad shape reference {buffer}"));
    };
    if !matches!(lead, b'+' | b'-' | b'i' | b'e') {
        return Err(format!("bad shape reference {buffer}"));
    }
    let reversed = lead == b'-';
    let n: usize = buffer[1..]
        .parse()
        .map_err(|e| format!("bad reference {buffer}: {e}"))?;
    if n == 0 || n > count {
        return Err(format!("shape reference {n} out of range"));
    }
    let record = count - n + 1;
    let location = tokens.int()? as usize;
    Ok(ShapeRef {
        reversed,
        record,
        location,
    })
}

// ---------------------------------------------------------------------------
// The container -> body assembly
// ---------------------------------------------------------------------------

use ocad_build::BodyBuilder;
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceUse, Loop, Sense, VertexId};

use std::collections::HashMap;

/// Reads a whole container text and assembles the root shape's body:
/// every (record, accumulated location) pair lands as one arena row, the
/// wire members reorder into a connected chain, and reference
/// orientations compose down the tree.
pub fn read_brep_body(text: &str) -> Result<ocad_brep::Body, String> {
    read_brep_body_with_children(text).map(|(body, _)| body)
}

/// Reads the flat body plus, for a compound root, one body per direct
/// child record in file order (the reference `explode name` form keeps the
/// mixed-type compound level a flat arena cannot carry).
pub fn read_brep_body_with_children(
    text: &str,
) -> Result<(ocad_brep::Body, Vec<ocad_brep::Body>), String> {
    let mut tokens = Tokens::new(text);
    let container = read_shape_set(&mut tokens)?;
    let root_loc = location_of(&container.locations, container.root.location);
    let build_from = |record: usize, loc: &Rigid3, flip: bool| -> Result<ocad_brep::Body, String> {
        let mut state = AssembleState {
            container: &container,
            builder: BodyBuilder::new(),
            memo: HashMap::new(),
            welds: Vec::new(),
        };
        assemble(&mut state, record, loc, flip)?;
        Ok(state.builder.build())
    };
    let body = build_from(container.root.record, &root_loc, false)?;
    let mut children = Vec::new();
    if let Some(root) = container.records.get(container.root.record.wrapping_sub(1)) {
        if matches!(root.tag, TopoTag::Compound | TopoTag::CompSolid) {
            for r in &root.refs {
                let child_loc = child_location(&container, &root_loc, r.location);
                let mut child = build_from(r.record, &child_loc, r.reversed)?;
                if r.reversed {
                    child.orientation = ocad_topo::Orientation::Reversed;
                }
                children.push(child);
            }
        }
    }
    Ok((body, children))
}

struct AssembleState<'a> {
    container: &'a Container,
    builder: BodyBuilder,
    /// One built row per (record, accumulated location): the instance
    /// identity of the flat body. Reference orientations ride the uses,
    /// not the rows.
    memo: HashMap<(usize, [u64; 12]), Assembled>,
    /// The welded vertex rows: a flat body merges coincident vertex
    /// instances (the same TShape referenced under locations that
    /// evaluate to the same world point) — the file's instance identity
    /// is finer than the flat body's. Linear scan; the corpus files stay
    /// small.
    welds: Vec<(Point3<f64>, f64, VertexId)>,
}

#[derive(Clone)]
struct Assembled {
    points: Vec<Point3<f64>>,
    vertices: Vec<VertexId>,
    edges: Vec<EdgeId>,
    loops: Vec<Loop>,
    faces: Vec<FaceId>,
    shells: Vec<ocad_topo::ShellId>,
    solids: Vec<ocad_topo::SolidId>,
}

type FaceId = ocad_topo::FaceId;

/// The memo signature of a rigid transform: 9 rotation entries + the
/// translation, as raw bits.
fn loc_signature(loc: &Rigid3) -> [u64; 12] {
    let mut out = [0u64; 12];
    let m = loc.rotation;
    let mut k = 0usize;
    for r in 0..3 {
        for c in 0..3 {
            out[k] = m.get((r, c)).unwrap().to_bits();
            k += 1;
        }
    }
    for c in 0..3 {
        out[9 + c] = loc.translation[c].to_bits();
    }
    out
}

/// Builds the record's instance under the accumulated location `loc` and
/// the parent orientation flip `flip` (true = an odd number of reversed
/// reference chars above this record). Memoized per (record, location);
/// orientation lives on the uses, so it is not part of the key.
fn assemble(
    state: &mut AssembleState,
    record_index: usize, // 1-based
    loc: &Rigid3,
    flip: bool,
) -> Result<Assembled, String> {
    let key = (record_index, loc_signature(loc));
    if let Some(hit) = state.memo.get(&key) {
        return Ok(hit.clone());
    }
    let record = state
        .container
        .records
        .get(record_index - 1)
        .ok_or("shape record out of range")?;
    let own_tol = record
        .vertex
        .as_ref()
        .map(|(t, _)| *t)
        .or_else(|| record.edge.as_ref().map(|(t, ..)| *t))
        .or_else(|| record.face.as_ref().map(|(t, ..)| *t))
        .unwrap_or(1.0e-7);
    let tolerances = Tolerances {
        linear: own_tol,
        ..Tolerances::spike()
    };
    let mut assembled = Assembled {
        points: Vec::new(),
        vertices: Vec::new(),
        edges: Vec::new(),
        loops: Vec::new(),
        faces: Vec::new(),
        shells: Vec::new(),
        solids: Vec::new(),
    };
    match record.tag {
        TopoTag::Vertex => {
            let Some((tolerance, p)) = &record.vertex else {
                return Err("vertex record without a point".to_string());
            };
            let world = loc.apply_point(*p);
            // Weld into an existing row when the world points meet the
            // wider of the two tolerances.
            let existing = state.welds.iter().find_map(|(q, tol, id)| {
                ((world - *q).norm() <= tolerance.max(*tol)).then_some(*id)
            });
            match existing {
                Some(id) => assembled.vertices.push(id),
                None => {
                    let id = state.builder.add_vertex(world);
                    state.welds.push((world, *tolerance, id));
                    assembled.vertices.push(id);
                }
            }
            assembled.points.push(world);
        }
        TopoTag::Edge => {
            let Some((_, degenerated, curve)) = &record.edge else {
                return Err("edge record without geometry".to_string());
            };
            // The children are exactly the edge's vertex references; each
            // lands under the accumulated location composed with its own
            // reference location.
            let mut child_vertices: Vec<VertexId> = Vec::new();
            let mut child_points: Vec<Point3<f64>> = Vec::new();
            for r in &record.refs {
                let child_loc = child_location(state.container, loc, r.location);
                let child = assemble(state, r.record, &child_loc, flip ^ r.reversed)?;
                for (k, v) in child.vertices.iter().enumerate() {
                    child_vertices.push(*v);
                    child_points.push(child.points.get(k).copied().unwrap_or_default());
                }
            }
            if *degenerated {
                let v = *child_vertices
                    .first()
                    .ok_or("degenerated edge without a vertex")?;
                state
                    .builder
                    .add_degenerated_edge(v, &tolerances)
                    .map_err(|e| format!("degenerated edge rejected: {e}"))?;
                let after = state.builder.peek().topo().len_edges();
                assembled.edges.push(EdgeId(after as u32 - 1));
            } else {
                // The 3D curve, or the synthesis from the edge's own
                // pcurve: sample the stored 2D path over the surface and
                // interpolate (pcurve-only edges have no other 3D geometry
                // — the reference keeps them without one).
                let (placed, range) = if let Some((c, l, range)) = curve {
                    let base = state
                        .container
                        .curves
                        .get(c.wrapping_sub(1))
                        .ok_or("curve reference out of range")?;
                    // The curve record lives at its own payload location
                    // inside the edge; the accumulated location composes
                    // on top.
                    let curve_loc = child_location(state.container, loc, *l);
                    (base.transformed(&curve_loc), *range)
                } else if let Some((pc, s, l, range)) = record.pcurve {
                    let pcurve = state
                        .container
                        .curves2d
                        .get(pc.wrapping_sub(1))
                        .ok_or("pcurve reference out of range")?;
                    let base = state
                        .container
                        .surfaces
                        .get(s.wrapping_sub(1))
                        .ok_or("surface reference out of range")?;
                    let surf_loc = child_location(state.container, loc, l);
                    let surface = base.transformed(&surf_loc);
                    const SAMPLES: usize = 33;
                    let mut points = Vec::with_capacity(SAMPLES);
                    for k in 0..SAMPLES {
                        let t = range.0 + (range.1 - range.0) * (k as f64) / ((SAMPLES - 1) as f64);
                        let uv = pcurve.point(t);
                        let p = surface.point(uv.x, uv.y).map_err(|e| e.to_string())?;
                        points.push(Vector4::new(p.x, p.y, p.z, 1.0));
                    }
                    let spline =
                        ocad_geom::interpolate::interpolate_curve(&points, (range.0, range.1))
                            .map_err(|e| format!("pcurve synthesis: {e}"))?;
                    (Curve3::Spline(spline), range)
                } else {
                    return Err(String::from("edge without a 3d curve and without a pcurve"));
                };
                // Nearest-child binding of the two range ends (greedy; the
                // ends are distinct for every non-degenerated edge). The
                // evaluation saturates into the curve domain: container
                // ranges may disagree with the stored knots, and the file
                // is accepted as stored (the reference's reader form).
                let (dom_lo, dom_hi) = placed.domain();
                let p_start = placed
                    .point(range.0.clamp(dom_lo, dom_hi))
                    .map_err(|e| e.to_string())?;
                let _p_end = placed
                    .point(range.1.clamp(dom_lo, dom_hi))
                    .map_err(|e| e.to_string())?;
                let mut order: Vec<usize> = (0..child_vertices.len()).collect();
                order.sort_by(|&x, &y| {
                    let dx = (child_points[x] - p_start).norm();
                    let dy = (child_points[y] - p_start).norm();
                    dx.partial_cmp(&dy).unwrap_or(std::cmp::Ordering::Equal)
                });
                let start = *child_vertices
                    .get(*order.first().ok_or("edge without vertices")?)
                    .ok_or("edge vertex binding out of range")?;
                let end = if child_vertices.len() > 1 {
                    *child_vertices
                        .get(*order.last().ok_or("edge without vertices")?)
                        .ok_or("edge vertex binding out of range")?
                } else {
                    start
                };
                state
                    .builder
                    .add_edge_unchecked(placed, range, start, end, own_tol)
                    .map_err(|e| format!("edge rejected: {e}"))?;
                let after = state.builder.peek().topo().len_edges();
                assembled.edges.push(EdgeId(after as u32 - 1));
            }
        }
        TopoTag::Wire => {
            // One loop over the referenced edges; the file order is
            // arbitrary, so the uses reorder into a connected chain.
            let mut items: Vec<(EdgeId, Sense)> = Vec::with_capacity(record.refs.len());
            let mut edges_out = Vec::new();
            for r in &record.refs {
                let child_loc = child_location(state.container, loc, r.location);
                let child = assemble(state, r.record, &child_loc, flip ^ r.reversed)?;
                for eid in &child.edges {
                    items.push((*eid, Sense::from_bool(!(r.reversed ^ flip))));
                    edges_out.push(*eid);
                }
            }
            let uses = reorder_chain(state.builder.peek(), items)?;
            assembled.loops.push(Loop { uses });
            assembled.edges = edges_out;
        }
        TopoTag::Face => {
            let Some((_, s, l, _natural)) = &record.face else {
                return Err("face record without a surface".to_string());
            };
            if *s == 0 {
                return Err(String::from("face without a surface (§29)"));
            }
            let base = state
                .container
                .surfaces
                .get(s.wrapping_sub(1))
                .ok_or("surface reference out of range")?;
            let surf_loc = child_location(state.container, loc, *l);
            let placed = base.transformed(&surf_loc);
            let mut loops = Vec::new();
            for r in &record.refs {
                let child_loc = child_location(state.container, loc, r.location);
                let child = assemble(state, r.record, &child_loc, flip ^ r.reversed)?;
                loops.extend(child.loops);
            }
            // The row stores the face's own (forward-instance) orientation:
            // the file's wires run counter-clockwise around the surface
            // normal for a forward face. Instance reversals ride the uses.
            let face = state
                .builder
                .add_face(placed, true, loops, &tolerances)
                .map_err(|e| format!("face {record_index} rejected: {e}"))?;
            assembled.faces.push(face);
        }
        TopoTag::Shell => {
            let mut uses = Vec::with_capacity(record.refs.len());
            for r in &record.refs {
                let child_loc = child_location(state.container, loc, r.location);
                let child = assemble(state, r.record, &child_loc, flip ^ r.reversed)?;
                for fid in &child.faces {
                    uses.push(FaceUse {
                        face: *fid,
                        sense: Sense::from_bool(!(r.reversed ^ flip)),
                    });
                }
            }
            let shell = state
                .builder
                .add_shell(uses, &Tolerances::spike())
                .map_err(|e| format!("shell rejected: {e}"))?;
            assembled.shells.push(shell);
        }
        TopoTag::Solid => {
            for r in &record.refs {
                let child_loc = child_location(state.container, loc, r.location);
                let child = assemble(state, r.record, &child_loc, flip ^ r.reversed)?;
                for shell in child.shells {
                    let solid = state
                        .builder
                        .add_solid(shell)
                        .map_err(|e| format!("solid rejected: {e}"))?;
                    assembled.solids.push(solid);
                }
            }
        }
        TopoTag::CompSolid | TopoTag::Compound => {
            // Compounds flatten into one arena (§29): children land side
            // by side.
            for r in &record.refs {
                let child_loc = child_location(state.container, loc, r.location);
                let child = assemble(state, r.record, &child_loc, flip ^ r.reversed)?;
                assembled.points.extend(child.points);
                assembled.vertices.extend(child.vertices);
                assembled.edges.extend(child.edges);
                assembled.loops.extend(child.loops);
                assembled.faces.extend(child.faces);
                assembled.shells.extend(child.shells);
                assembled.solids.extend(child.solids);
            }
        }
    }
    state.memo.insert(key, assembled.clone());
    Ok(assembled)
}

/// Reorders wire members (edge, traversal sense) into one connected chain
/// of oriented uses: a depth-first walk from the first member, at every
/// cursor trying each remaining member whose traversal start meets it
/// (the file stores wire members in arbitrary order, and equal-start
/// candidates need backtracking — a seam pair may hang its closed member
/// off either side of a fork).
fn reorder_chain(
    body: &ocad_brep::Body,
    items: Vec<(EdgeId, Sense)>,
) -> Result<Vec<EdgeUse>, String> {
    let topo = body.topo();
    let traversal_vertex = |edge: EdgeId, sense: Sense, at_start: bool| -> Option<VertexId> {
        match (sense.is_forward(), at_start) {
            (true, true) | (false, false) => topo.edge_start(edge),
            (true, false) | (false, true) => topo.edge_end(edge),
        }
    };
    let mut remaining = items;
    let Some(&(head_edge, head_sense)) = remaining.first() else {
        return Ok(Vec::new());
    };
    let Some(origin) = traversal_vertex(head_edge, head_sense, true) else {
        return Err("wire member without a start vertex".to_string());
    };
    let (e0, s0) = remaining.remove(0);
    let Some(cursor) = traversal_vertex(e0, s0, false) else {
        return Err("wire member without an end vertex".to_string());
    };
    let mut path = vec![EdgeUse {
        edge: e0,
        sense: s0,
    }];
    if !walk_chain(topo, &mut remaining, cursor, origin, &mut path) {
        return Err("wire members do not form a connected chain".to_string());
    }
    Ok(path)
}

/// The depth-first chain walk: consumes one fitting member per step,
/// backtracks on dead ends, and closes exactly when every member is
/// placed and the cursor returns to the origin.
fn walk_chain(
    topo: &ocad_topo::Topology,
    remaining: &mut Vec<(EdgeId, Sense)>,
    cursor: VertexId,
    origin: VertexId,
    path: &mut Vec<EdgeUse>,
) -> bool {
    if remaining.is_empty() {
        return cursor == origin;
    }
    let traversal_vertex = |edge: EdgeId, sense: Sense, at_start: bool| -> Option<VertexId> {
        match (sense.is_forward(), at_start) {
            (true, true) | (false, false) => topo.edge_start(edge),
            (true, false) | (false, true) => topo.edge_end(edge),
        }
    };
    for at in 0..remaining.len() {
        let (edge, sense) = remaining[at];
        let Some(start) = traversal_vertex(edge, sense, true) else {
            return false;
        };
        if start != cursor {
            continue;
        }
        let Some(end) = traversal_vertex(edge, sense, false) else {
            return false;
        };
        remaining.remove(at);
        path.push(EdgeUse { edge, sense });
        if walk_chain(topo, remaining, end, origin, path) {
            return true;
        }
        path.pop();
        remaining.insert(at, (edge, sense));
    }
    false
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    /// The classifier corpus sample: a wire of four edges (one closed
    /// micro-arc, one far-away circle placed back by a two-step location
    /// chain) over a revolution face, with the wire members stored out of
    /// chain order.
    #[test]
    fn restores_the_classifier_corpus_sample() {
        let text = std::fs::read_to_string(
            "/Users/alex/works/opencascade-dataset-7.9.0/brep/buc60609a.brep",
        )
        .expect("corpus dataset present");
        let body = read_brep_body(&text).unwrap();
        let topo = body.topo();
        assert_eq!(topo.len_vertices(), 3, "vertices");
        assert_eq!(topo.len_edges(), 4, "edges");
        assert_eq!(topo.len_faces(), 1, "faces");
        // The face's single loop chains all four edges.
        let face = ocad_topo::FaceId(0);
        let loops = topo.face_loops(face).unwrap();
        assert_eq!(loops.len(), 1, "loop count");
        assert_eq!(loops[0].uses.len(), 4, "loop uses");
        // Edge arena order follows the wire's reference order: the plain
        // frame arc first, the micro-arc second, and the two
        // location-placed arcs last. The far-away circle (stored with its
        // center tens of thousands of units away) must land back onto its
        // endpoint vertex once the two-step location chain applies: the
        // range start evaluates onto the vertex position within print
        // precision, which pins the location composition exactly.
        let arc = EdgeId(2);
        let geometry = body.edge(arc).unwrap();
        let point = body.edge_point(arc, geometry.range.0).unwrap();
        let want = Point3::new(7.75266507050551, 19.0026122911075, 1.72162408531292);
        assert!(
            (point - want).norm() < 1e-7,
            "placed arc start {point:?} vs {want:?}"
        );
        // The plain-frame arc pins the no-location path the same way.
        let plain = EdgeId(3);
        let geometry = body.edge(plain).unwrap();
        let point = body.edge_point(plain, geometry.range.0).unwrap();
        let want = Point3::new(7.7759322984599, 19.269659448, 1.45567637279137);
        assert!(
            (point - want).norm() < 1e-7,
            "plain arc start {point:?} vs {want:?}"
        );
    }

    /// A minimal hand-written container: one planar square face under a
    /// shell and a solid, wire members stored out of chain order, the
    /// root reference carrying a translation location. Pins the chain
    /// reorder, the location composition, and the shell/solid wraps.
    #[test]
    fn restores_a_synthetic_solid_with_reordering_and_locations() {
        // Records in file order: 4 vertices, 4 edges, wire, face, shell,
        // solid; references count from the end (12 records).
        let text = "\
Locations 1
1
1 0 0 5
0 1 0 0
0 0 1 0
Curve2ds 0
Curves 4
1 0 0 0 1 0 0
1 1 0 0 0 1 0
1 1 1 0 -1 0 0
1 0 1 0 0 -1 0
Polygon3D 0
PolygonOnTriangulations 0
Surfaces 1
1 0 0 0 0 0 1 1 0 0 0 1 0
Triangulations 0

TShapes 12
Ve
1e-7
0 0 0
0 0

0000000
*
Ve
1e-7
1 0 0
0 0

0000000
*
Ve
1e-7
1 1 0
0 0

0000000
*
Ve
1e-7
0 1 0
0 0

0000000
*
Ed
 1e-7 1 1 0
1  1 0 0 1
0

0000000
+12 0 +11 0 *
Ed
 1e-7 1 1 0
1  2 0 0 1
0

0000000
+11 0 +10 0 *
Ed
 1e-7 1 1 0
1  3 0 0 1
0

0000000
+10 0 +9 0 *
Ed
 1e-7 1 1 0
1  4 0 0 1
0

0000000
+9 0 +12 0 *
Wi

0000000
+6 0 +5 0 +8 0 +7 0 *
Fa
0  1e-7 1 0

0000000
+4 0 *
Sh

0000000
+3 0 *
So

0000000
+2 0 *
+1 1
";
        let body = read_brep_body(text).unwrap();
        let topo = body.topo();
        assert_eq!(topo.len_vertices(), 4, "vertices");
        assert_eq!(topo.len_edges(), 4, "edges");
        assert_eq!(topo.len_faces(), 1, "faces");
        assert_eq!(topo.len_shells(), 1, "shells");
        assert_eq!(topo.len_solids(), 1, "solids");
        // The root location lifts every payload five units along x; the
        // vertex rows land in assembly order (first edge's children
        // first), so assert the whole point set.
        let mut got: Vec<[f64; 3]> = (0..4usize)
            .map(|k| {
                let p = body.point(VertexId(k as u32)).unwrap();
                [p.x, p.y, p.z]
            })
            .collect();
        got.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let mut want: Vec<[f64; 3]> = vec![
            [5.0, 0.0, 0.0],
            [5.0, 1.0, 0.0],
            [6.0, 0.0, 0.0],
            [6.0, 1.0, 0.0],
        ];
        want.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        assert_eq!(got, want, "vertex points under the root location");
        let geometry = body.edge(EdgeId(0)).unwrap();
        let Curve3::Line(line) = &geometry.curve else {
            panic!("expected a line edge");
        };
        assert!(
            (line.origin() - Point3::new(6.0, 1.0, 0.0)).norm() < 1e-12,
            "the edge curve follows the root location"
        );
    }
}
