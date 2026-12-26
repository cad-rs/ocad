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
/// The primitive reads one container format shares: the ASCII word
/// stream ([`Tokens`]) and the binary byte stream ([`BinSource`]) both
/// answer the same field sequences per record — the reference's
/// `BRepTools_ShapeSet` and `BinTools_ShapeSet` write the same layout,
/// one as text and one as raw host bytes. The shared record readers are
/// generic over this trait; the format-specific payload orderings (the
/// vertex point-representation entry, the flag run, the sub-shape
/// references) are trait methods too.
pub(crate) trait TopoRead {
    /// One real: text (ASCII) or 8 little-endian bytes (binary).
    fn real(&mut self) -> Result<f64, String>;
    /// One integer: text (ASCII) or 4 little-endian bytes (binary).
    fn int(&mut self) -> Result<i64, String>;
    /// One bool: an int (ASCII) or a byte (binary).
    fn boolean(&mut self) -> Result<bool, String>;
    /// Three reals.
    fn point(&mut self) -> Result<Point3<f64>, String>;
    /// Three reals.
    fn dir(&mut self) -> Result<Vector3<f64>, String>;
    /// Two reals.
    fn point2(&mut self) -> Result<Point2<f64>, String>;
    /// Two reals.
    fn dir2(&mut self) -> Result<Vector2<f64>, String>;
    /// A whitespace-delimited word (section tags).
    fn buffer(&mut self) -> Result<String, String>;
    /// A record's type/kind code: a text int (ASCII) or a raw byte
    /// (binary).
    fn type_code(&mut self) -> Result<i64, String>;
    /// A section's record count: the text word after the section tag
    /// (both formats), consuming the section's trailing newline in the
    /// binary stream.
    fn count(&mut self) -> Result<usize, String>;
    /// The minimum format version from which triangulation records carry
    /// a normals flag: 3 in the ASCII stream, 4 in the binary one.
    fn tri_normals_from(&self) -> u8;
    /// A 2-byte little-endian degree value (binary) or a text int (ASCII).
    fn ext_char(&mut self) -> Result<u16, String>;
    /// The format version digit (1..4).
    fn version(&self) -> u8;
    /// Whether pcurve records carry the four UV tail reals: format 2 in
    /// the ASCII stream, formats 2 and 3 in the binary one.
    fn uv_tail(&self) -> bool {
        self.version() == 2
    }
    /// The `TShapes` record tag: the ASCII word form (`Ve`, `Ed`, ...)
    /// or the binary type byte.
    fn shape_tag(&mut self) -> Result<TopoTag, String>;
    /// The vertex record's (tolerance, point) payload.
    fn vertex_payload(&mut self) -> Result<(f64, Point3<f64>), String>;
    /// The vertex record's point-representation loop (consume-only: our
    /// records keep the tolerance and the point alone).
    fn vertex_point_reps(&mut self) -> Result<(), String>;
    /// The edge record's payload: (tolerance, degenerated), the 3D-curve
    /// reference (with range), and the first pcurve reference when
    /// present.
    fn edge_payload(&mut self) -> Result<EdgePayload, String>;
    /// The face record's (tolerance, surface index, location index,
    /// natural restriction) payload.
    fn face_payload(&mut self) -> Result<(f64, usize, usize, bool), String>;
    /// The record's seven flag bools.
    fn flags(&mut self) -> Result<[bool; 7], String>;
    /// The record's sub-shape references through the terminating null.
    fn record_refs(&mut self, count: usize) -> Result<Vec<ShapeRef>, String>;
    /// The root shape reference after the table.
    fn root_ref(&mut self, count: usize) -> Result<ShapeRef, String>;
    /// The `TShapes` table header: the tag word and the record count.
    fn tshapes_header(&mut self) -> Result<usize, String>;
    /// The container preamble: skips the header/version lines and reads
    /// the format version digit.
    fn read_preamble(&mut self) -> Result<u8, String>;
    /// The pcurve regularity token (the ASCII `C0`/`G1` words, the
    /// binary continuity byte).
    fn consume_regularity(&mut self) -> Result<(), String>;
    /// The polygon-on-triangulation parameters marker: the ASCII compact
    /// form carries the word `p` before the deflection; the binary
    /// container has no marker.
    fn pot_marker(&mut self) -> Result<(), String> {
        let marker = self.buffer()?;
        if marker != "p" {
            return Err(format!("bad polygon parameters marker {marker}"));
        }
        Ok(())
    }
}

pub(crate) struct Tokens<'a> {
    words: Vec<&'a str>,
    pos: usize,
    /// The character remainder of a partially consumed token, served by
    /// the next [`Tokens::word`] before any fresh token.
    pending: Option<&'a str>,
    /// The container format version digit read by the preamble.
    format_version: u8,
}

impl<'a> Tokens<'a> {
    fn new(text: &'a str) -> Self {
        Self {
            words: text.split_whitespace().collect(),
            pos: 0,
            pending: None,
            format_version: 1,
        }
    }

    /// The next word without consuming it (the record-level peeks the
    /// token view can afford).
    fn peek_word(&self) -> Option<String> {
        self.pending
            .map(String::from)
            .or_else(|| self.words.get(self.pos).map(|w| (*w).to_string()))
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

impl TopoRead for Tokens<'_> {
    fn real(&mut self) -> Result<f64, String> {
        Tokens::real(self)
    }
    fn int(&mut self) -> Result<i64, String> {
        Tokens::int(self)
    }
    fn boolean(&mut self) -> Result<bool, String> {
        Tokens::boolean(self)
    }
    fn point(&mut self) -> Result<Point3<f64>, String> {
        Tokens::point(self)
    }
    fn dir(&mut self) -> Result<Vector3<f64>, String> {
        Tokens::dir(self)
    }
    fn point2(&mut self) -> Result<Point2<f64>, String> {
        Tokens::point2(self)
    }
    fn dir2(&mut self) -> Result<Vector2<f64>, String> {
        Tokens::dir2(self)
    }
    fn buffer(&mut self) -> Result<String, String> {
        Tokens::buffer(self).map(String::from)
    }
    /// Consumes one whitespace-delimited word (the section-tag word reads
    /// that only advance the stream).
    fn ext_char(&mut self) -> Result<u16, String> {
        Tokens::int(self).map(|v| v as u16)
    }
    fn version(&self) -> u8 {
        self.format_version
    }
    fn read_preamble(&mut self) -> Result<u8, String> {
        let version = format_version(self);
        self.format_version = version;
        Ok(version)
    }
    fn uv_tail(&self) -> bool {
        self.format_version == 2
    }
    fn shape_tag(&mut self) -> Result<TopoTag, String> {
        TopoTag::from_buffer(self.buffer()?)
    }
    fn vertex_payload(&mut self) -> Result<(f64, Point3<f64>), String> {
        let tol = Tokens::real(self)?;
        let p = Tokens::point(self)?;
        Ok((tol, p))
    }
    fn vertex_point_reps(&mut self) -> Result<(), String> {
        // The ASCII order: the parameter precedes the kind, the loop
        // ends at a kind <= 0.
        loop {
            let _p1 = self.real()?;
            let val = self.int()?;
            if val <= 0 {
                break;
            }
            match val {
                1 => {
                    let _c = self.int()?;
                }
                2 => {
                    let _pc = self.int()?;
                    let _s = self.int()?;
                }
                3 => {
                    let _p2 = self.real()?;
                    let _s = self.int()?;
                }
                other => return Err(format!("unknown vertex point kind {other}")),
            }
            let _l = self.int()?;
        }
        Ok(())
    }
    fn edge_payload(
        &mut self,
    ) -> Result<
        (
            f64,
            bool,
            Option<(usize, usize, (f64, f64))>,
            Option<EdgePcurveRef>,
        ),
        String,
    > {
        let tol = Tokens::real(self)?;
        let _same_parameter = Tokens::boolean(self)?;
        let _same_range = Tokens::boolean(self)?;
        let degenerated = Tokens::boolean(self)?;
        let mut curve = None;
        let mut pcurve = None;
        loop {
            let val = self.int()?;
            match val {
                1 => {
                    let c = self.int()? as usize;
                    let l = self.int()? as usize;
                    let first = self.real()?;
                    let last = self.real()?;
                    curve = Some((c, l, (first, last)));
                }
                2 | 3 => {
                    let pc = self.int()? as usize;
                    let _pc2 = if val == 3 { Some(self.int()?) } else { None };
                    if val == 3 {
                        self.consume_regularity()?;
                    }
                    let s = self.int()? as usize;
                    let l = self.int()? as usize;
                    let first = self.real()?;
                    let last = self.real()?;
                    if self.uv_tail() {
                        // The four UV tail reals of format 2.
                        for _ in 0..4 {
                            let _uv = self.real()?;
                        }
                    }
                    if pcurve.is_none() {
                        pcurve = Some((pc, s, l, (first, last)));
                    }
                }
                4 => {
                    self.consume_regularity()?;
                    let _s = self.int()?;
                    let _l = self.int()?;
                    let _s2 = self.int()?;
                    let _l2 = self.int()?;
                }
                5 => {
                    let _c = self.int()?;
                    let _l = self.int()?;
                }
                6 | 7 => {
                    let _pt = self.int()?;
                    let _pt2 = if val == 7 { Some(self.int()?) } else { None };
                    let _t = self.int()?;
                    let _l = self.int()?;
                }
                _ => break,
            }
        }
        Ok((tol, degenerated, curve, pcurve))
    }
    fn face_payload(&mut self) -> Result<(f64, usize, usize, bool), String> {
        let val = self.int()?;
        if val == 0 || val == 1 {
            let tol = self.real()?;
            let s = self.int()? as usize;
            let l = self.int()? as usize;
            // The reference's two line reads after the surface pair: the
            // record line's remainder is invisible to the token view, but
            // the NEXT line may carry the face triangulation (`2 <index>`,
            // old writers emit it alongside a surface). The flag run can
            // never be the bare word `2`, so a peek is unambiguous; the
            // index is read and discarded (no tessellation carrier).
            if self.peek_word().as_deref() == Some("2") {
                let _ = self.word();
                let _triangulation = self.int()?;
            }
            Ok((tol, s, l, val == 1))
        } else if val == 2 {
            // Triangulation-only face: no carrier (§29).
            let _s = self.int()?;
            Ok((0.0, 0, 0, false))
        } else {
            Err(format!("bad face natural restriction {val}"))
        }
    }
    fn flags(&mut self) -> Result<[bool; 7], String> {
        // The flag run: seven 0/1 digits as one token.
        let flags = self.buffer()?;
        let mut out = [false; 7];
        if flags.len() >= 7 {
            for (k, slot) in out.iter_mut().enumerate() {
                *slot = flags.as_bytes()[k] == b'1';
            }
        }
        Ok(out)
    }
    fn record_refs(&mut self, count: usize) -> Result<Vec<ShapeRef>, String> {
        let mut refs = Vec::new();
        // Sub-shape references until the null marker, which the record
        // consumes (the next record's tag follows immediately).
        while self.peek_word().as_deref().is_some_and(|w| w != "*") {
            refs.push(self.shape_ref(count)?);
        }
        if self.peek_word().as_deref() == Some("*") {
            let _ = self.word();
        }
        Ok(refs)
    }
    fn root_ref(&mut self, count: usize) -> Result<ShapeRef, String> {
        // The root reference sits after a blank line; the token view skips
        // whitespace uniformly.
        self.shape_ref(count)
    }
    fn tshapes_header(&mut self) -> Result<usize, String> {
        let tag = self.buffer()?;
        if tag != "TShapes" {
            return Err(format!("Not a TShape table ({tag})"));
        }
        Ok(self.int()? as usize)
    }
    fn consume_regularity(&mut self) -> Result<(), String> {
        let word = self.buffer()?;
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
    fn type_code(&mut self) -> Result<i64, String> {
        self.int()
    }
    fn count(&mut self) -> Result<usize, String> {
        let word = self.buffer()?;
        word.parse()
            .map_err(|e| format!("bad record count {word:?}: {e}"))
    }
    fn tri_normals_from(&self) -> u8 {
        3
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

fn read_frame3<S: TopoRead>(src: &mut S) -> Result<Frame3, String> {
    let origin = src.point()?;
    let axis_raw = src.dir()?;
    let x_raw = src.dir()?;
    let y_stored = src.dir()?;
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
pub(crate) fn read_location_set<S: TopoRead>(src: &mut S) -> Result<Vec<Rigid3>, String> {
    let tag = src.buffer()?;
    if tag != "Locations" {
        return Err(format!("Not a location table ({tag})"));
    }
    let count = src.count()?;
    let mut map: Vec<Rigid3> = Vec::new();
    for _ in 0..count {
        let typ = src.type_code()?;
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
                        *m.get_mut((r, c)).unwrap() = src.real()?;
                    }
                    t[r] = src.real()?;
                }
                Rigid3::new(m, t)
            }
            2 => {
                let mut acc = Rigid3::identity();
                loop {
                    let index = src.int()?;
                    if index == 0 {
                        break;
                    }
                    let power = src.int()?;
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
pub(crate) fn read_curve_set<S: TopoRead>(src: &mut S) -> Result<Vec<Curve3>, String> {
    let tag = src.buffer()?;
    if tag != "Curves" {
        return Err(format!("Not a curve table ({tag})"));
    }
    let count = src.count()?;
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        out.push(read_curve(src)?);
    }
    Ok(out)
}

/// One curve record: a kind tag `1..9` (line, circle, ellipse, parabola,
/// hyperbola, bezier, b-spline, trimmed, offset) with the per-kind
/// parameters following. The stored frame's y directions are rebuilt from
/// the axis (the stored y only carries the reference's construction).
pub(crate) fn read_curve<S: TopoRead>(src: &mut S) -> Result<Curve3, String> {
    let kind = src.type_code()?;
    match kind {
        1 => {
            let p = src.point()?;
            let d = src.dir()?;
            let line = Line3::try_new(p, d).map_err(|e| e.to_string())?;
            Ok(Curve3::Line(line))
        }
        2 => {
            let frame = read_frame3(src)?;
            let r = src.real()?;
            let circle = Circle3::try_new(frame.origin, frame.x_dir, frame.y_dir, r)
                .map_err(|e| e.to_string())?;
            Ok(Curve3::Circle(circle))
        }
        3 => {
            let frame = read_frame3(src)?;
            let major = src.real()?;
            let minor = src.real()?;
            let ellipse = Ellipse3::try_new(frame.origin, frame.x_dir, frame.y_dir, major, minor)
                .map_err(|e| e.to_string())?;
            Ok(Curve3::Ellipse(ellipse))
        }
        4 => {
            let frame = read_frame3(src)?;
            let focal = src.real()?;
            let parabola = Parabola3::try_new_with_x(frame.origin, frame.axis, frame.x_dir, focal)
                .map_err(|e| e.to_string())?;
            Ok(Curve3::Parabola(parabola))
        }
        5 => {
            let frame = read_frame3(src)?;
            let major = src.real()?;
            let minor = src.real()?;
            let hyperbola =
                Hyperbola3::try_new(frame.origin, frame.x_dir, frame.y_dir, major, minor)
                    .map_err(|e| e.to_string())?;
            Ok(Curve3::Hyperbola(hyperbola))
        }
        6 => {
            // A Bezier curve is its clamped B-spline form over [0, 1]
            // (knots at multiplicity degree + 1).
            let rational = src.boolean()?;
            let degree = src.ext_char()? as usize;
            let count = degree + 1;
            let poles = read_poles(src, count, rational)?;
            let mut knots = vec![0.0; degree + 1];
            knots.extend(std::iter::repeat_n(1.0, degree + 1));
            BSplineCurve::try_new(degree, knots, poles)
                .map(Curve3::Spline)
                .map_err(|e| e.to_string())
        }
        7 => {
            let rational = src.boolean()?;
            let periodic = src.boolean()?;
            let degree = src.ext_char()? as usize;
            let nbpoles = src.int()? as usize;
            let nbknots = src.int()? as usize;
            let poles = read_poles(src, nbpoles, rational)?;
            let mut knots_mults = Vec::with_capacity(nbknots);
            for _ in 0..nbknots {
                let v = src.real()?;
                let m = src.int()? as usize;
                knots_mults.push((v, m));
            }
            let (knots, poles) = spline_knots_and_poles(degree, periodic, &knots_mults, poles)?;
            BSplineCurve::try_new(degree, knots, poles)
                .map(Curve3::Spline)
                .map_err(|e| e.to_string())
        }
        8 => {
            let u1 = src.real()?;
            let u2 = src.real()?;
            let basis = read_curve(src)?;
            Ok(Curve3::Trimmed(Box::new(TrimmedCurve3 {
                basis,
                u1,
                u2,
                sense: true,
            })))
        }
        9 => {
            let offset = src.real()?;
            let reference = src.dir()?;
            let basis = read_curve(src)?;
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
fn read_poles<S: TopoRead>(
    src: &mut S,
    count: usize,
    rational: bool,
) -> Result<Vec<Vector4<f64>>, String> {
    let mut poles = Vec::with_capacity(count);
    for _ in 0..count {
        let p = src.point()?;
        let w = if rational { src.real()? } else { 1.0 };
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
pub(crate) fn read_curve2d_set<S: TopoRead>(src: &mut S) -> Result<Vec<Curve2>, String> {
    let tag = src.buffer()?;
    if tag != "Curve2ds" {
        return Err(format!("Not a curve2d table ({tag})"));
    }
    let count = src.count()?;
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        out.push(read_curve2d(src)?);
    }
    Ok(out)
}

/// One 2D curve record (the pcurve carriers; kinds `1..9` with the same
/// tag order as the 3D set).
pub(crate) fn read_curve2d<S: TopoRead>(src: &mut S) -> Result<Curve2, String> {
    let kind = src.type_code()?;
    match kind {
        1 => {
            let p = src.point2()?;
            let d = src.dir2()?;
            let line = Line2::try_new(p, d).map_err(|e| e.to_string())?;
            Ok(Curve2::Line(line))
        }
        2 => {
            let p = src.point2()?;
            let ax = src.dir2()?;
            let ay = src.dir2()?;
            let r = src.real()?;
            let circle = Circle2::try_new(p, ax, Some(frame2_y_dir(ax, ay)), r)
                .map_err(|e| e.to_string())?;
            Ok(Curve2::Circle(circle))
        }
        3 => {
            let p = src.point2()?;
            let ax = src.dir2()?;
            let ay = src.dir2()?;
            let major = src.real()?;
            let minor = src.real()?;
            let ellipse = Ellipse2::try_new(p, ax, Some(frame2_y_dir(ax, ay)), major, minor)
                .map_err(|e| e.to_string())?;
            Ok(Curve2::Ellipse(ellipse))
        }
        4 => {
            let p = src.point2()?;
            let ax = src.dir2()?;
            let focal = src.real()?;
            let parabola = Parabola2::try_new(p, ax, focal).map_err(|e| e.to_string())?;
            Ok(Curve2::Parabola(parabola))
        }
        5 => {
            let p = src.point2()?;
            let ax = src.dir2()?;
            let ay = src.dir2()?;
            let major = src.real()?;
            let minor = src.real()?;
            let hyperbola = Hyperbola2::try_new(p, ax, Some(frame2_y_dir(ax, ay)), major, minor)
                .map_err(|e| e.to_string())?;
            Ok(Curve2::Hyperbola(hyperbola))
        }
        6 => {
            let rational = src.boolean()?;
            let degree = src.ext_char()? as usize;
            let count = degree + 1;
            let poles = read_poles2d(src, count, rational)?;
            let mut knots = vec![0.0; degree + 1];
            knots.extend(std::iter::repeat_n(1.0, degree + 1));
            BSplineCurve::try_new(degree, knots, poles)
                .map(Curve2::Spline)
                .map_err(|e| e.to_string())
        }
        7 => {
            let rational = src.boolean()?;
            let periodic = src.boolean()?;
            let degree = src.ext_char()? as usize;
            let nbpoles = src.int()? as usize;
            let nbknots = src.int()? as usize;
            let poles = read_poles2d(src, nbpoles, rational)?;
            let mut knots_mults = Vec::with_capacity(nbknots);
            for _ in 0..nbknots {
                let v = src.real()?;
                let m = src.int()? as usize;
                knots_mults.push((v, m));
            }
            let (knots, poles) = spline_knots_and_poles(degree, periodic, &knots_mults, poles)?;
            BSplineCurve::try_new(degree, knots, poles)
                .map(Curve2::Spline)
                .map_err(|e| e.to_string())
        }
        8 => {
            let u1 = src.real()?;
            let u2 = src.real()?;
            let basis = read_curve2d(src)?;
            Ok(Curve2::Trimmed(Box::new(ocad_geom::TrimmedCurve2 {
                basis,
                u1,
                u2,
                sense: true,
            })))
        }
        9 => {
            let offset = src.real()?;
            let basis = read_curve2d(src)?;
            Ok(Curve2::Offset(Box::new(ocad_geom::OffsetCurve2 {
                basis,
                distance: offset,
            })))
        }
        other => Err(format!("unknown curve2d kind {other}")),
    }
}

fn read_poles2d<S: TopoRead>(
    src: &mut S,
    count: usize,
    rational: bool,
) -> Result<Vec<Vector4<f64>>, String> {
    let mut poles = Vec::with_capacity(count);
    for _ in 0..count {
        let p = src.point2()?;
        let w = if rational { src.real()? } else { 1.0 };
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
pub(crate) fn read_surface_set<S: TopoRead>(src: &mut S) -> Result<Vec<Surface>, String> {
    let tag = src.buffer()?;
    if tag != "Surfaces" {
        return Err(format!("Not a surface table ({tag})"));
    }
    let count = src.count()?;
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        out.push(read_surface(src)?);
    }
    Ok(out)
}

/// One surface record: a kind tag `1..11` (plane, cylinder, cone, sphere,
/// torus, extrusion, revolution, bezier, b-spline, rectangular trim,
/// offset).
pub(crate) fn read_surface<S: TopoRead>(src: &mut S) -> Result<Surface, String> {
    let kind = src.type_code()?;
    read_surface_of_kind(src, kind)
}

/// The per-kind surface payload reader, dispatching on the record's kind
/// tag (the reference's stream-operator table).
pub(crate) fn read_surface_of_kind<S: TopoRead>(src: &mut S, kind: i64) -> Result<Surface, String> {
    match kind {
        1 => {
            let frame = read_frame3(src)?;
            let plane = ocad_geom::Plane::try_new(frame.origin, frame.x_dir, frame.y_dir)
                .map_err(|e| e.to_string())?;
            Ok(Surface::Plane(plane))
        }
        2 => {
            let frame = read_frame3(src)?;
            let r = src.real()?;
            let cylinder =
                ocad_geom::Cylinder::try_new(frame.origin, frame.axis, frame.x_dir, frame.y_dir, r)
                    .map_err(|e| e.to_string())?;
            Ok(Surface::Cylinder(cylinder))
        }
        3 => {
            let frame = read_frame3(src)?;
            let r = src.real()?;
            let ang = src.real()?;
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
            let frame = read_frame3(src)?;
            let r = src.real()?;
            let sphere =
                ocad_geom::Sphere::try_new(frame.origin, frame.x_dir, frame.y_dir, frame.axis, r)
                    .map_err(|e| e.to_string())?;
            Ok(Surface::Sphere(sphere))
        }
        5 => {
            let frame = read_frame3(src)?;
            let major = src.real()?;
            let minor = src.real()?;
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
            let d = src.dir()?;
            let basis = read_curve(src)?;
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
            let p = src.point()?;
            let d = src.dir()?;
            let basis = read_curve(src)?;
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
            let urational = src.boolean()?;
            let vrational = src.boolean()?;
            let udegree = src.ext_char()? as usize;
            let vdegree = src.ext_char()? as usize;
            let nb_u = udegree + 1;
            let nb_v = vdegree + 1;
            let rational = urational || vrational;
            let mut grid = vec![Vector4::zeros(); nb_u * nb_v];
            for i in 0..nb_u {
                for j in 0..nb_v {
                    let p = src.point()?;
                    let w = if rational { src.real()? } else { 1.0 };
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
            let urational = src.boolean()?;
            let vrational = src.boolean()?;
            let uperiodic = src.boolean()?;
            let vperiodic = src.boolean()?;
            let udegree = src.ext_char()? as usize;
            let vdegree = src.ext_char()? as usize;
            let nbupoles = src.int()? as usize;
            let nbvpoles = src.int()? as usize;
            let nbuknots = src.int()? as usize;
            let nbvknots = src.int()? as usize;
            let rational = urational || vrational;
            // Poles u-major; the grid is row-major over v.
            let mut grid = vec![Vector4::zeros(); nbupoles * nbvpoles];
            for i in 0..nbupoles {
                for j in 0..nbvpoles {
                    let p = src.point()?;
                    let w = if rational { src.real()? } else { 1.0 };
                    grid[j * nbupoles + i] = Vector4::new(p.x, p.y, p.z, w);
                }
            }
            let mut u_knots_mults = Vec::with_capacity(nbuknots);
            for _ in 0..nbuknots {
                let v = src.real()?;
                let m = src.int()? as usize;
                u_knots_mults.push((v, m));
            }
            let mut v_knots_mults = Vec::with_capacity(nbvknots);
            for _ in 0..nbvknots {
                let v = src.real()?;
                let m = src.int()? as usize;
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
            let _u1 = src.real()?;
            let _u2 = src.real()?;
            let _v1 = src.real()?;
            let _v2 = src.real()?;
            read_surface(src)
        }
        11 => {
            let offset = src.real()?;
            let basis = read_surface(src)?;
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
fn consume_polygon3d<S: TopoRead>(src: &mut S) -> Result<(), String> {
    let tag = src.buffer()?;
    if !tag.starts_with("Polygon3D") {
        return Err(format!("Not the Polygon3D section ({tag})"));
    }
    let count = src.count()?;
    for _ in 0..count {
        let nodes = src.int()? as usize;
        let has_parameters = src.boolean()?;
        let _deflection = src.real()?;
        for _ in 0..nodes {
            let _p = src.point()?;
        }
        if has_parameters {
            for _ in 0..nodes {
                let _t = src.real()?;
            }
        }
    }
    Ok(())
}

/// `PolygonOnTriangulations <n>`: per record `nodes`, node indices, the
/// parameters marker word, `deflection hasparameters`, parameters when
/// flagged.
fn consume_polygons_on_triangulation<S: TopoRead>(src: &mut S) -> Result<(), String> {
    let tag = src.buffer()?;
    if !tag.starts_with("PolygonOnTriangulation") {
        return Err(format!("Not the PolygonOnTriangulations section ({tag})"));
    }
    let count = src.count()?;
    for _ in 0..count {
        let nodes = src.int()? as usize;
        for _ in 0..nodes {
            let _n = src.int()?;
        }
        src.pot_marker()?;
        let _deflection = src.real()?;
        let has_parameters = src.boolean()?;
        if has_parameters {
            for _ in 0..nodes {
                let _t = src.real()?;
            }
        }
    }
    Ok(())
}

/// `Triangulations <n>`: per record `nodes triangles hasUV [hasNormals]
/// deflection`, node triples, UV pairs, triangle indices, normal triples.
fn consume_triangulations<S: TopoRead>(src: &mut S, version: u8) -> Result<(), String> {
    let tag = src.buffer()?;
    if !tag.starts_with("Triangulations") {
        return Err(format!("Not the Triangulations section ({tag})"));
    }
    let count = src.count()?;
    for _ in 0..count {
        let nodes = src.int()? as usize;
        let triangles = src.int()? as usize;
        let has_uv = src.boolean()?;
        let has_normals = if version >= src.tri_normals_from() {
            src.boolean()?
        } else {
            false
        };
        let _deflection = src.real()?;
        for _ in 0..nodes {
            let _p = src.point()?;
        }
        if has_uv {
            for _ in 0..nodes {
                let _uv = src.point2()?;
            }
        }
        for _ in 0..triangles {
            let _a = src.int()?;
            let _b = src.int()?;
            let _c = src.int()?;
        }
        if has_normals {
            // The binary V4 normals stream as short reals; our flat
            // bodies carry no tessellation, so that leg stays unimplemented.
            if src.tri_normals_from() >= 4 {
                return Err("binary V4 normals are not carried".to_string());
            }
            for _ in 0..nodes {
                let _n = src.dir()?;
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
    /// The reference char is `i` or `e`: an internal/external member
    /// (not part of a wire's boundary chain).
    pub internal: bool,
    pub record: usize,
    pub location: usize,
}

/// The edge record's 3D curve reference: curve table index, location
/// index, and the parameter range.
pub type EdgeCurveRef = (f64, bool, Option<(usize, usize, (f64, f64))>);

/// The edge record's first pcurve reference: pcurve table index, surface
/// table index, surface location index, and the parameter range.
pub type EdgePcurveRef = (usize, usize, usize, (f64, f64));

/// The edge record's payload: (tolerance, degenerated), the 3D-curve
/// reference (with range), and the first pcurve reference when present.
pub type EdgePayload = (
    f64,
    bool,
    Option<(usize, usize, (f64, f64))>,
    Option<EdgePcurveRef>,
);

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
pub(crate) fn read_shape_set<S: TopoRead>(src: &mut S) -> Result<Container, String> {
    let version = src.read_preamble()?;
    let locations = read_location_set(src)?;
    let curves2d = read_curve2d_set(src)?;
    let curves = read_curve_set(src)?;
    consume_polygon3d(src)?;
    consume_polygons_on_triangulation(src)?;
    let surfaces = read_surface_set(src)?;
    consume_triangulations(src, version)?;
    let count = src.tshapes_header()?;
    let mut records = Vec::with_capacity(count);
    for _ in 0..count {
        records.push(read_shape_record(src, count)?);
    }
    let root = src.root_ref(count)?;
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
pub(crate) fn read_shape_record<S: TopoRead>(
    src: &mut S,
    count: usize,
) -> Result<ShapeRecord, String> {
    let tag = src.shape_tag()?;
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
            let (tol, p) = src.vertex_payload()?;
            record.vertex = Some((tol, p));
            src.vertex_point_reps()?;
        }
        TopoTag::Edge => {
            let (tol, degenerated, curve, pcurve) = src.edge_payload()?;
            record.edge = Some((tol, degenerated, curve));
            record.pcurve = pcurve;
        }
        TopoTag::Face => {
            record.face = Some(src.face_payload()?);
        }
        TopoTag::Wire
        | TopoTag::Shell
        | TopoTag::Solid
        | TopoTag::CompSolid
        | TopoTag::Compound => {}
    }
    record.flags = src.flags()?;
    record.refs = src.record_refs(count)?;
    Ok(record)
}

impl Tokens<'_> {
    /// The ASCII word form of a sub-shape reference: `(orientation char,
    /// index from the end, location)`; the null marker is an error here
    /// (the caller peeks it).
    fn shape_ref(&mut self, count: usize) -> Result<ShapeRef, String> {
        let buffer = Tokens::buffer(self)?;
        let Some(&lead) = buffer.as_bytes().first() else {
            return Err(format!("bad shape reference {buffer}"));
        };
        if !matches!(lead, b'+' | b'-' | b'i' | b'e') {
            return Err(format!("bad shape reference {buffer}"));
        }
        let reversed = lead == b'-';
        let internal = matches!(lead, b'i' | b'e');
        let n: usize = buffer[1..]
            .parse()
            .map_err(|e| format!("bad reference {buffer}: {e}"))?;
        if n == 0 || n > count {
            return Err(format!("shape reference {n} out of range"));
        }
        let record = count - n + 1;
        let location = Tokens::int(self)? as usize;
        Ok(ShapeRef {
            reversed,
            internal,
            record,
            location,
        })
    }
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
    let (body, children, _) = read_brep_body_with_children_kind(text)?;
    Ok((body, children))
}

/// Same read, also reporting whether the root record is a wire container.
pub fn read_brep_body_with_children_kind(
    text: &str,
) -> Result<(ocad_brep::Body, Vec<ocad_brep::Body>, bool), String> {
    let mut tokens = Tokens::new(text);
    let container = read_shape_set(&mut tokens)?;
    assemble_container_with_kind(&container)
}

/// Assembles the root shape's flat body (plus, for a compound root, one
/// body per direct child record) from a parsed container — shared by the
/// ASCII and the binary front ends.
pub(crate) fn assemble_container(
    container: &Container,
) -> Result<(ocad_brep::Body, Vec<ocad_brep::Body>), String> {
    let (body, children, _) = assemble_container_with_kind(container)?;
    Ok((body, children))
}

pub(crate) fn assemble_container_with_kind(
    container: &Container,
) -> Result<(ocad_brep::Body, Vec<ocad_brep::Body>, bool), String> {
    let root_loc = location_of(&container.locations, container.root.location);
    let build_from = |record: usize, loc: &Rigid3, flip: bool| -> Result<ocad_brep::Body, String> {
        let mut state = AssembleState {
            container,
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
                let child_loc = child_location(container, &root_loc, r.location);
                let mut child = build_from(r.record, &child_loc, r.reversed)?;
                if r.reversed {
                    child.orientation = ocad_topo::Orientation::Reversed;
                }
                children.push(child);
            }
        }
    }
    let root_is_wire = container
        .records
        .get(container.root.record.wrapping_sub(1))
        .is_some_and(|root| matches!(root.tag, TopoTag::Wire));
    Ok((body, children, root_is_wire))
}

struct AssembleState<'a> {
    container: &'a Container,
    builder: BodyBuilder,
    /// One built row per (record, accumulated location): the instance
    /// identity of the flat body. Reference orientations ride the uses,
    /// not the rows.
    memo: HashMap<(usize, [u64; 12]), Assembled>,
    /// The welded vertex rows: a flat body merges coincident instances of
    /// the same vertex record (the record referenced under different
    /// locations that evaluate to the same world point). Distinct vertex
    /// records stay distinct even when their tolerance spheres overlap:
    /// the file's topology is authoritative. Linear scan; the corpus files
    /// stay small.
    welds: Vec<(usize, Point3<f64>, f64, VertexId)>,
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
            // wider of the two tolerances; the surviving row then carries
            // the wider tolerance, so it still covers both records.
            let mut hit = None;
            for (i, (record, q, tol, _)) in state.welds.iter().enumerate() {
                if *record == record_index && (world - *q).norm() <= tolerance.max(*tol) {
                    hit = Some(i);
                    break;
                }
            }
            match hit {
                Some(i) => {
                    let (id, tol) = (state.welds[i].3, state.welds[i].2);
                    if *tolerance > tol {
                        state.builder.set_vertex_tolerance(id, *tolerance);
                        state.welds[i].2 = *tolerance;
                    }
                    assembled.vertices.push(id);
                }
                None => {
                    let id = state.builder.add_vertex_with_tolerance(world, *tolerance);
                    state.welds.push((record_index, world, *tolerance, id));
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
                // trimmed carrier delegates evaluation to its basis, so a
                // range outside the stored trim bounds still evaluates as
                // the basis curve at the edge's own parameters.
                let (dom_lo, dom_hi) = placed.domain();
                let snap_range = |range: (f64, f64)| -> (f64, f64) {
                    if !(dom_lo.is_finite() && dom_hi.is_finite()) {
                        return range;
                    }
                    let eps = 1.0e-9 * (dom_hi - dom_lo).abs().max(1.0);
                    let snap = |t: f64| -> f64 {
                        if (t - dom_lo).abs() <= eps {
                            dom_lo.min(dom_hi)
                        } else if (t - dom_hi).abs() <= eps {
                            dom_hi.max(dom_lo)
                        } else {
                            t
                        }
                    };
                    (snap(range.0), snap(range.1))
                };
                let range = snap_range(range);
                let eval_end = |t: f64| -> Result<_, String> {
                    placed.point(t).or_else(|_| {
                        placed
                            .point(t.clamp(dom_lo, dom_hi))
                            .map_err(|e| e.to_string())
                    })
                };
                let p_start = eval_end(range.0)?;
                let _p_end = eval_end(range.1)?;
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
                if r.internal {
                    continue;
                }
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
            let mut shells = Vec::new();
            for r in &record.refs {
                let child_loc = child_location(state.container, loc, r.location);
                let child = assemble(state, r.record, &child_loc, flip ^ r.reversed)?;
                shells.extend(child.shells);
            }
            if let Some((&outer, voids)) = shells.split_first() {
                let solid = state
                    .builder
                    .add_solid_with_voids(outer, voids.to_vec())
                    .map_err(|e| format!("solid rejected: {e}"))?;
                assembled.solids.push(solid);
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
    if items.is_empty() {
        return Ok(Vec::new());
    }
    if items
        .iter()
        .any(|(edge, sense)| traversal_vertex(*edge, *sense, true).is_none())
    {
        return Err("wire member without a start vertex".to_string());
    }
    // The file order of the members is arbitrary and an open wire may start
    // anywhere in the list; try every member as the chain head.
    for start in 0..items.len() {
        let mut remaining = items.clone();
        let (head_edge, head_sense) = remaining.remove(start);
        let Some(cursor) = traversal_vertex(head_edge, head_sense, false) else {
            continue;
        };
        let mut path = vec![EdgeUse {
            edge: head_edge,
            sense: head_sense,
        }];
        if walk_chain(topo, &mut remaining, cursor, &mut path) {
            return Ok(path);
        }
    }
    Err("wire members do not form a connected chain".to_string())
}

/// The depth-first chain walk: consumes one fitting member per step and
/// backtracks on dead ends. Both closed and open wires are accepted; a face
/// loop's closure requirement is enforced by the face builder.
fn walk_chain(
    topo: &ocad_topo::Topology,
    remaining: &mut Vec<(EdgeId, Sense)>,
    cursor: VertexId,
    path: &mut Vec<EdgeUse>,
) -> bool {
    if remaining.is_empty() {
        return true;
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
            continue;
        };
        if start != cursor {
            continue;
        }
        let Some(end) = traversal_vertex(edge, sense, false) else {
            continue;
        };
        remaining.remove(at);
        path.push(EdgeUse { edge, sense });
        if walk_chain(topo, remaining, end, path) {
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
        // The reference dataset is external data: without it configured
        // the test has nothing to read.
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let text =
            std::fs::read_to_string(root.join("brep/buc60609a.brep")).expect("dataset sample");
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

    #[test]
    fn restores_distinct_vertex_records_within_overlapping_tolerances() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let text = std::fs::read_to_string(root.join("brep/b201")).expect("dataset sample");
        let body = read_brep_body(&text).unwrap();
        let topo = body.topo();
        let mut low = None;
        let mut stepped = None;
        for index in 0..topo.len_vertices() as u32 {
            let id = VertexId(index);
            let p = body.point(id).unwrap();
            if (p - Point3::new(-25.0, 25.0, -25.0)).norm() < 1e-6 {
                low = Some(id);
            }
            if (p - Point3::new(-25.0, 25.0, -24.44561386108)).norm() < 1e-6 {
                stepped = Some(id);
            }
        }
        let low = low.expect("corner vertex");
        let stepped = stepped.expect("stepped vertex");
        assert_ne!(
            low, stepped,
            "distinct vertex records 0.55 apart must not weld through a tolerance sphere"
        );
    }
}
