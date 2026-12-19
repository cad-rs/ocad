//! The shape container writers — the ASCII `writebrep` form and the
//! binary `binsave` twin of [`crate::brep_reader`]: the same flat
//! topology records, one as the reference's compact text grammar, one as
//! raw little-endian bytes behind text section tags.
//!
//! Format (the inverse of the reader, per the reference container
//! writers): a `DBRep_DrawableShape` marker (ASCII only), the version
//! line, the `Locations`/`Curve2ds`/`Curves`/`Polygon3D`/
//! `PolygonOnTriangulations`/`Surfaces`/`Triangulations` sections (text
//! tag + count in both formats), the `TShapes` table (sub-shapes first,
//! references counted from the table end, `*` terminator) and the root
//! reference after it. The geometry sections stream 17 significant
//! digits, the record payloads 15 (the reference's stream precision).
//!
//! Flat-body divergences (recorded): the seven flag booleans write a
//! fixed non-semantic default; a wire shared by several faces writes
//! once per face (the flat body keeps loops per face); degenerated edges
//! write no 3D-curve representation (the flat body's placeholder curve
//! is dropped); periodic b-spline surfaces write clamped (the carrier
//! clamps on read).

use std::collections::HashMap;
use std::fmt::Write as _;

use nalgebra::{Point2, Point3, Vector2, Vector3};

use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::Curve2;

/// Write options: the format flag and the format version digit; the
/// triangle/normals switches are accepted but the flat bodies carry no
/// tessellation, so they have no effect.
#[derive(Debug, Clone, Copy)]
pub struct WriteOptions {
    /// The binary (`binsave`) container when set.
    pub binary: bool,
    /// Format version 1..=3 (the reference gates 4 to normals carriers
    /// this writer does not emit).
    pub version: u8,
}

impl Default for WriteOptions {
    fn default() -> Self {
        WriteOptions {
            binary: false,
            version: 2,
        }
    }
}

/// The reference's `%g` with a digit budget: fixed notation inside the
/// window, exponential outside, trailing zeros trimmed.
fn fmt_g(v: f64, prec: usize) -> String {
    if v == 0.0 {
        return if v.is_sign_negative() {
            "-0".to_string()
        } else {
            "0".to_string()
        };
    }
    if !v.is_finite() {
        return v.to_string();
    }
    let exp = v.abs().log10().floor() as i32;
    if exp < -4 || exp >= prec as i32 {
        // Exponential: mantissa with prec-1 fraction digits, trimmed,
        // then the C++ two-digit signed exponent.
        let s = format!("{:.*e}", prec - 1, v);
        let (mantissa, exp_part) = s.split_once('e').unwrap_or((s.as_str(), "0"));
        let mantissa = trim_zeros(mantissa);
        let e: i32 = exp_part.parse().unwrap_or(0);
        format!("{mantissa}e{}{:02}", if e < 0 { "-" } else { "+" }, e.abs())
    } else {
        let decimals = (prec as i32 - 1 - exp).clamp(0, 20) as usize;
        trim_zeros(&format!("{v:.decimals$}"))
    }
}

fn trim_zeros(s: &str) -> String {
    if !s.contains('.') {
        return s.to_string();
    }
    let t = s.trim_end_matches('0').trim_end_matches('.');
    t.to_string()
}

/// The `%g` at the geometry-section precision (17).
fn g17(v: f64) -> String {
    fmt_g(v, 17)
}

/// The `%g` at the record-payload precision (15).
fn g15(v: f64) -> String {
    fmt_g(v, 15)
}

// ---------------------------------------------------------------------------
// The flat record set shared by both serializers
// ---------------------------------------------------------------------------

/// One edge pcurve representation: the plain form (`val 2`) or the
/// closed-surface seam form with the second pcurve and the continuity
/// word (`val 3`).
enum PcurveRep {
    Plain {
        pc: usize,
        surface: usize,
        range: (f64, f64),
        /// The V2 UV tail: the first/last UV points.
        uv: Option<(Point2<f64>, Point2<f64>)>,
    },
    Closed {
        pc: usize,
        pc2: usize,
        surface: usize,
        range: (f64, f64),
        uv: Option<(Point2<f64>, Point2<f64>)>,
    },
}

/// One `TShapes` record payload (the geometry the serializers emit
/// between the tag and the flag run).
enum Rec {
    Vertex {
        tolerance: f64,
        p: Point3<f64>,
    },
    Edge {
        tolerance: f64,
        degenerated: bool,
        /// The 3D-curve representation (dropped for degenerated edges).
        curve: Option<(usize, (f64, f64))>,
        reps: Vec<PcurveRep>,
    },
    Wire,
    Face {
        natural: bool,
        tolerance: f64,
        surface: usize,
    },
    Shell,
    Solid,
    Compound,
}

struct RecRef {
    reversed: bool,
    record: usize,
}

struct FlatSet {
    curves2d: Vec<Curve2>,
    curves: Vec<Curve3>,
    surfaces: Vec<Surface>,
    records: Vec<Rec>,
    refs: Vec<Vec<RecRef>>,
    root: usize,
    root_reversed: bool,
    curve2d_keys: HashMap<String, usize>,
    curve_keys: HashMap<String, usize>,
    surface_keys: HashMap<String, usize>,
}

impl FlatSet {
    fn new() -> Self {
        FlatSet {
            curves2d: Vec::new(),
            curves: Vec::new(),
            surfaces: Vec::new(),
            records: Vec::new(),
            refs: Vec::new(),
            root: 0,
            root_reversed: false,
            curve2d_keys: HashMap::new(),
            curve_keys: HashMap::new(),
            surface_keys: HashMap::new(),
        }
    }

    fn push(&mut self, rec: Rec, refs: Vec<RecRef>) -> usize {
        self.records.push(rec);
        self.refs.push(refs);
        self.records.len()
    }

    /// The geometry-table index with sampled-value dedup (the reference
    /// dedups by shape identity; the flat body has no identity left, so
    /// bit-equal probes merge).
    fn curve2d_id(&mut self, c: &Curve2) -> usize {
        let key = curve2d_key(c);
        if let Some(i) = self.curve2d_keys.get(&key) {
            return *i;
        }
        self.curves2d.push(c.clone());
        let i = self.curves2d.len();
        self.curve2d_keys.insert(key, i);
        i
    }

    fn curve_id(&mut self, c: &Curve3) -> usize {
        let key = curve3_key(c);
        if let Some(i) = self.curve_keys.get(&key) {
            return *i;
        }
        self.curves.push(c.clone());
        let i = self.curves.len();
        self.curve_keys.insert(key, i);
        i
    }

    fn surface_id(&mut self, s: &Surface) -> usize {
        let key = surface_key(s);
        if let Some(i) = self.surface_keys.get(&key) {
            return *i;
        }
        self.surfaces.push(s.clone());
        let i = self.surfaces.len();
        self.surface_keys.insert(key, i);
        i
    }
}

// ---------------------------------------------------------------------------
// Geometry probe keys
// ---------------------------------------------------------------------------

fn curve3_key(c: &Curve3) -> String {
    let (lo, hi) = finite_window(c.domain());
    let mut key = format!("{lo:.17e} {hi:.17e}");
    for k in 0..5 {
        let t = lo + (hi - lo) * (k as f64 / 4.0);
        if let Ok(p) = c.point(t) {
            let _ = write!(key, " | {:.17e} {:.17e} {:.17e}", p.x, p.y, p.z);
        }
    }
    key
}

fn curve2d_key(c: &Curve2) -> String {
    let (lo, hi) = finite_window(c.domain());
    let mut key = format!("{lo:.17e} {hi:.17e}");
    for k in 0..5 {
        let t = lo + (hi - lo) * (k as f64 / 4.0);
        let p = c.point(t);
        let _ = write!(key, " | {:.17e} {:.17e}", p.x, p.y);
    }
    key
}

/// Clamps an unbounded parameter window to a finite probe window (the
/// reference's carrier probes evaluate the stored geometry, not the
/// infinite domain).
fn finite_window((lo, hi): (f64, f64)) -> (f64, f64) {
    let lo = if lo.is_finite() { lo } else { 0.0 };
    let hi = if hi.is_finite() { hi } else { 1.0 };
    (lo, hi.max(lo + 1.0))
}

fn surface_key(s: &Surface) -> String {
    let (u1, u2, v1, v2) = s.uv_bounds();
    let u1 = if u1.is_finite() { u1 } else { 0.0 };
    let u2 = if u2.is_finite() { u2 } else { 1.0 };
    let v1 = if v1.is_finite() { v1 } else { 0.0 };
    let v2 = if v2.is_finite() { v2 } else { 1.0 };
    let mut key = String::new();
    for i in 0..3 {
        for j in 0..3 {
            let u = u1 + (u2 - u1) * (i as f64 / 2.0);
            let v = v1 + (v2 - v1) * (j as f64 / 2.0);
            if let Ok(p) = s.point(u, v) {
                let _ = write!(key, "| {:.17e} {:.17e} {:.17e} ", p.x, p.y, p.z);
            }
        }
    }
    key
}

// ---------------------------------------------------------------------------
// The flatten: bodies -> records + geometry tables
// ---------------------------------------------------------------------------

const DEFAULT_VERTEX_TOLERANCE: f64 = ocad_brep::DEFAULT_VERTEX_TOLERANCE;

/// Flattens one body into records appended after the current table
/// contents; returns the record index of the body's root shape. The
/// passes run post-order: vertices, edges (3D curves), surfaces, wires,
/// then the face records whose pcurve representations ride the edges,
/// then shells, solids, and the body's root aggregate.
fn flatten_body(set: &mut FlatSet, body: &Body) -> usize {
    let topo = body.topo();
    let nv = topo.len_vertices();

    // Vertices.
    for v in 0..nv {
        let id = ocad_topo::VertexId(v as u32);
        let p = body.point(id).unwrap_or_default();
        set.push(
            Rec::Vertex {
                tolerance: body
                    .vertex_tolerance(id)
                    .unwrap_or(DEFAULT_VERTEX_TOLERANCE),
                p,
            },
            Vec::new(),
        );
    }

    // Edges: the 3D-curve representation (none for degenerated edges —
    // the flat body's placeholder line is a reader artifact) plus the
    // vertex sub-references (start forward, end reversed).
    for e in 0..topo.len_edges() {
        let id = ocad_topo::EdgeId(e as u32);
        let geo = body.edge(id).expect("edge within range");
        let curve = if geo.degenerated {
            None
        } else {
            Some((set.curve_id(&geo.curve), geo.range))
        };
        let mut refs = Vec::new();
        let start = topo.edge_start(id);
        let end = topo.edge_end(id);
        if let Some(v) = start {
            refs.push(RecRef {
                reversed: false,
                record: v.0 as usize + 1,
            });
        }
        if let Some(v) = end {
            refs.push(RecRef {
                reversed: true,
                record: v.0 as usize + 1,
            });
        }
        set.push(
            Rec::Edge {
                tolerance: geo.tolerance,
                degenerated: geo.degenerated,
                curve,
                reps: Vec::new(),
            },
            refs,
        );
    }
    let edge_record = |e: u32| nv + e as usize + 1;

    // Surfaces register in face order.
    let mut face_surface = Vec::with_capacity(topo.len_faces());
    for f in 0..topo.len_faces() {
        let id = ocad_topo::FaceId(f as u32);
        let geo = body.face(id).expect("face within range");
        face_surface.push(set.surface_id(&geo.surface));
    }

    // Wire records: one per face loop.
    let mut wire_record_of = HashMap::new();
    for f in 0..topo.len_faces() {
        let id = ocad_topo::FaceId(f as u32);
        for (li, wire) in topo.face_loops(id).unwrap_or(&[]).iter().enumerate() {
            let refs = wire
                .uses
                .iter()
                .map(|u| RecRef {
                    reversed: u.sense == ocad_topo::Sense::Reversed,
                    record: edge_record(u.edge.0),
                })
                .collect();
            let record = set.push(Rec::Wire, refs);
            wire_record_of.insert((f, li), record);
        }
    }
    let face_record = |f: u32| {
        nv + topo.len_edges()
            + wire_record_of
                .keys()
                .filter(|(g, _)| *g == f as usize)
                .count()
            + f as usize
            + 1
    };

    // Face pcurve representations ride the edge records (one per
    // (face, edge); the seam pair folds into the closed-surface form).
    for (f, &surface) in face_surface.iter().enumerate() {
        let id = ocad_topo::FaceId(f as u32);
        for wire in topo.face_loops(id).unwrap_or(&[]) {
            for use_edge in &wire.uses {
                let rec_i = edge_record(use_edge.edge.0);
                if let Rec::Edge { reps, .. } = &mut set.records[rec_i - 1] {
                    if !reps.is_empty() {
                        continue;
                    }
                }
                let rows: Vec<&ocad_brep::Pcurve> = body.face_pcurves(id, use_edge.edge).collect();
                let rep = match rows.as_slice() {
                    [] => continue,
                    [row] => PcurveRep::Plain {
                        pc: set.curve2d_id(&row.curve),
                        surface,
                        range: row.range,
                        uv: uv_tail(row),
                    },
                    _ => {
                        let fwd = rows
                            .iter()
                            .find(|r| r.sense != Some(ocad_topo::Sense::Reversed))
                            .copied()
                            .unwrap_or(rows[0]);
                        let rev = rows
                            .iter()
                            .find(|r| r.sense == Some(ocad_topo::Sense::Reversed))
                            .copied()
                            .unwrap_or(rows[1]);
                        PcurveRep::Closed {
                            pc: set.curve2d_id(&fwd.curve),
                            pc2: set.curve2d_id(&rev.curve),
                            surface,
                            range: fwd.range,
                            uv: uv_tail(fwd),
                        }
                    }
                };
                if let Rec::Edge { reps, .. } = &mut set.records[rec_i - 1] {
                    reps.push(rep);
                }
            }
        }
    }

    // Face records.
    for f in 0..topo.len_faces() {
        let id = ocad_topo::FaceId(f as u32);
        let geo = body.face(id).expect("face within range");
        let loops = topo.face_loops(id).map(|l| l.len()).unwrap_or(0);
        let refs = (0..loops)
            .map(|li| RecRef {
                reversed: false,
                record: wire_record_of[&(f, li)],
            })
            .collect();
        set.push(
            Rec::Face {
                natural: geo.window.is_some(),
                tolerance: geo.tolerance,
                surface: face_surface[f],
            },
            refs,
        );
    }

    // Shells.
    let mut shell_record = Vec::with_capacity(topo.len_shells());
    for sh in 0..topo.len_shells() {
        let id = ocad_topo::ShellId(sh as u32);
        let refs = topo
            .shell_faces(id)
            .unwrap_or(&[])
            .iter()
            .map(|fu| RecRef {
                reversed: fu.sense == ocad_topo::Sense::Reversed,
                record: face_record(fu.face.0),
            })
            .collect();
        shell_record.push(set.push(Rec::Shell, refs));
    }

    // Solids (outer shell first, then the voids).
    let mut solid_roots = Vec::with_capacity(topo.len_solids());
    for so in 0..topo.len_solids() {
        let id = ocad_topo::SolidId(so as u32);
        let mut refs = Vec::new();
        if let Some(sh) = topo.solid_shell(id) {
            refs.push(RecRef {
                reversed: false,
                record: shell_record[sh.0 as usize],
            });
        }
        for v in topo.solid_voids(id).unwrap_or(&[]) {
            refs.push(RecRef {
                reversed: false,
                record: shell_record[v.0 as usize],
            });
        }
        solid_roots.push(set.push(Rec::Solid, refs));
    }

    // The body root: the outermost aggregate the flat arena carries.
    if topo.len_solids() > 0 {
        if solid_roots.len() == 1 {
            solid_roots[0]
        } else {
            let refs = solid_roots
                .into_iter()
                .map(|r| RecRef {
                    reversed: false,
                    record: r,
                })
                .collect();
            set.push(Rec::Compound, refs)
        }
    } else if topo.len_shells() > 0 {
        shell_record[0]
    } else if topo.len_faces() > 1 {
        let refs = (0..topo.len_faces())
            .map(|f| RecRef {
                reversed: false,
                record: face_record(f as u32),
            })
            .collect();
        set.push(Rec::Compound, refs)
    } else if topo.len_faces() == 1 {
        face_record(0)
    } else {
        set.push(Rec::Compound, Vec::new())
    }
}

/// The V2 UV tail pair: the pcurve's first and last UV points over the
/// edge's stored range.
fn uv_tail(row: &ocad_brep::Pcurve) -> Option<(Point2<f64>, Point2<f64>)> {
    let (lo, hi) = row.range;
    Some((row.curve.point(lo.min(hi)), row.curve.point(hi.max(lo))))
}

// ---------------------------------------------------------------------------
// ASCII geometry emitters (the reference compact grammar; 17-digit reals)
// ---------------------------------------------------------------------------

fn ascii_point3(out: &mut String, p: &Point3<f64>, g: fn(f64) -> String) {
    let _ = write!(out, "{} {} {} ", g(p.x), g(p.y), g(p.z));
}

fn ascii_dir3(out: &mut String, d: &Vector3<f64>, g: fn(f64) -> String) {
    let _ = write!(out, "{} {} {} ", g(d.x), g(d.y), g(d.z));
}

fn ascii_point2(out: &mut String, p: &Point2<f64>, g: fn(f64) -> String) {
    let _ = write!(out, "{} {} ", g(p.x), g(p.y));
}

fn ascii_dir2(out: &mut String, d: &Vector2<f64>, g: fn(f64) -> String) {
    let _ = write!(out, "{} {} ", g(d.x), g(d.y));
}

/// One curve2d record body (after the kind tag; the tag carries the
/// trailing space).
fn ascii_curve2d(out: &mut String, c: &Curve2) {
    let g = g17 as fn(f64) -> String;
    match c {
        Curve2::Line(l) => {
            out.push_str("1 ");
            ascii_point2(out, &l.origin(), g);
            ascii_dir2(out, &l.derivative(), g);
        }
        Curve2::Circle(c) => {
            out.push_str("2 ");
            ascii_point2(out, &c.center(), g);
            ascii_dir2(out, &c.x_dir(), g);
            ascii_dir2(out, &c.y_dir(), g);
            let _ = write!(out, "{} ", g(c.radius()));
        }
        Curve2::Ellipse(e) => {
            out.push_str("3 ");
            ascii_point2(out, &e.center(), g);
            ascii_dir2(out, &e.x_dir(), g);
            ascii_dir2(out, &e.y_dir(), g);
            let _ = write!(out, "{} {} ", g(e.major_radius()), g(e.minor_radius()));
        }
        Curve2::Parabola(p) => {
            out.push_str("4 ");
            ascii_point2(out, &p.vertex(), g);
            ascii_dir2(out, &p.x_dir(), g);
            ascii_dir2(out, &p.y_dir(), g);
            let _ = write!(out, "{} ", g(p.focal()));
        }
        Curve2::Hyperbola(h) => {
            out.push_str("5 ");
            ascii_point2(out, &h.center(), g);
            ascii_dir2(out, &h.x_dir(), g);
            ascii_dir2(out, &h.y_dir(), g);
            let _ = write!(out, "{} {} ", g(h.major_radius()), g(h.minor_radius()));
        }
        Curve2::Spline(b) => ascii_spline(out, b, false, g),
        Curve2::Trimmed(t) => {
            let _ = write!(out, "8 {} {} ", g(t.u1), g(t.u2));
            out.push('\n');
            ascii_curve2d(out, &t.basis);
            return;
        }
        Curve2::Offset(o) => {
            let _ = write!(out, "9 {} ", g(o.distance));
            out.push('\n');
            ascii_curve2d(out, &o.basis);
            return;
        }
    }
    out.push('\n');
}

/// The shared (rational) b-spline payload: flags, degree, poles with
/// optional weights, knot/multiplicity runs. `p3` selects the 3D pole
/// triple; the 2D form prints `(x, y)` pairs.
fn ascii_spline(out: &mut String, b: &ocad_geom::BSplineCurve, is3d: bool, g: fn(f64) -> String) {
    let rational = b.controls().iter().any(|c| (c.w - 1.0).abs() > 1e-15);
    let (knots, mults) = b.knots_mults();
    let degree = b.degree();
    let periodic = !knots.is_empty() && mults[0] != degree as i32 + 1;
    let _ = write!(
        out,
        "7 {} {} {degree} {} {} ",
        rational as u8,
        periodic as u8,
        b.controls().len(),
        knots.len()
    );
    for c in b.controls() {
        if is3d {
            let _ = write!(out, "{} {} {} ", g(c.x), g(c.y), g(c.z));
        } else {
            let _ = write!(out, "{} {} ", g(c.x), g(c.y));
        }
        if rational {
            let _ = write!(out, "{} ", g(c.w));
        }
    }
    out.push('\n');
    for (v, m) in knots.iter().zip(mults.iter()) {
        let _ = write!(out, " {} {}", g(*v), m);
    }
    out.push('\n');
}

/// One 3D curve record body.
fn ascii_curve3(out: &mut String, c: &Curve3) {
    let g = g17 as fn(f64) -> String;
    match c {
        Curve3::Line(l) => {
            out.push_str("1 ");
            ascii_point3(out, &l.origin(), g);
            ascii_dir3(out, &l.derivative(), g);
        }
        Curve3::Circle(c) => {
            out.push_str("2 ");
            ascii_point3(out, &c.center(), g);
            ascii_dir3(out, &c.normal(), g);
            ascii_dir3(out, &c.x_dir(), g);
            ascii_dir3(out, &c.y_dir(), g);
            let _ = write!(out, "{} ", g(c.radius()));
        }
        Curve3::Ellipse(e) => {
            out.push_str("3 ");
            ascii_point3(out, &e.center(), g);
            ascii_dir3(out, &e.normal(), g);
            ascii_dir3(out, &e.x_dir(), g);
            ascii_dir3(out, &e.y_dir(), g);
            let _ = write!(out, "{} {} ", g(e.major_radius()), g(e.minor_radius()));
        }
        Curve3::Parabola(p) => {
            out.push_str("4 ");
            ascii_point3(out, &p.vertex(), g);
            ascii_dir3(out, &p.normal(), g);
            ascii_dir3(out, &p.x_dir(), g);
            ascii_dir3(out, &p.y_dir(), g);
            let _ = write!(out, "{} ", g(p.focal()));
        }
        Curve3::Hyperbola(h) => {
            out.push_str("5 ");
            ascii_point3(out, &h.center(), g);
            let axis = h.x_dir().cross(&h.y_dir());
            ascii_dir3(out, &axis, g);
            ascii_dir3(out, &h.x_dir(), g);
            ascii_dir3(out, &h.y_dir(), g);
            let _ = write!(out, "{} {} ", g(h.major_radius()), g(h.minor_radius()));
        }
        Curve3::Spline(b) => ascii_spline(out, b, true, g),
        Curve3::Trimmed(t) => {
            let _ = write!(out, "8 {} {} ", g(t.u1), g(t.u2));
            out.push('\n');
            ascii_curve3(out, &t.basis);
            return;
        }
        Curve3::Offset(o) => {
            let _ = write!(out, "9 {} ", g(o.distance));
            out.push('\n');
            ascii_dir3(out, &o.ref_dir, g);
            ascii_curve3(out, &o.basis);
            return;
        }
    }
    out.push('\n');
}

/// One surface record body.
fn ascii_surface(out: &mut String, s: &Surface) {
    let g = g17 as fn(f64) -> String;
    match s {
        Surface::Plane(p) => {
            out.push_str("1 ");
            ascii_point3(out, &p.origin(), g);
            ascii_dir3(out, &p.normal(), g);
            ascii_dir3(out, &p.u_dir(), g);
            ascii_dir3(out, &p.v_dir(), g);
        }
        Surface::Cylinder(c) => {
            out.push_str("2 ");
            ascii_point3(out, &c.origin(), g);
            ascii_dir3(out, &c.axis(), g);
            ascii_dir3(out, &c.x_dir(), g);
            ascii_dir3(out, &c.y_dir(), g);
            let _ = write!(out, "{} ", g(c.radius()));
        }
        Surface::Cone(c) => {
            out.push_str("3 ");
            let ang = c.semi_angle();
            let v_zero = c.v_zero();
            let r = v_zero * ang.tan();
            let origin = c.apex() + c.axis() * v_zero;
            ascii_point3(out, &origin, g);
            ascii_dir3(out, &c.axis(), g);
            ascii_dir3(out, &c.x_dir(), g);
            ascii_dir3(out, &c.y_dir(), g);
            let _ = write!(out, "{}\n{}", g(r), g(ang));
            out.push('\n');
            return;
        }
        Surface::Sphere(s) => {
            out.push_str("4 ");
            ascii_point3(out, &s.center(), g);
            ascii_dir3(out, &s.z_dir(), g);
            ascii_dir3(out, &s.x_dir(), g);
            ascii_dir3(out, &s.y_dir(), g);
            let _ = write!(out, "{}", g(s.radius()));
            out.push('\n');
            return;
        }
        Surface::Torus(t) => {
            out.push_str("5 ");
            ascii_point3(out, &t.center(), g);
            ascii_dir3(out, &t.z_dir(), g);
            ascii_dir3(out, &t.x_dir(), g);
            ascii_dir3(out, &t.y_dir(), g);
            let _ = write!(out, "{}\n{}", g(t.major_radius()), g(t.minor_radius()));
            out.push('\n');
            return;
        }
        Surface::Extrusion(e) => {
            out.push_str("6 ");
            ascii_dir3(out, &e.dir, g);
            out.push('\n');
            ascii_curve3(out, &e.basis);
            return;
        }
        Surface::Revolution(r) => {
            out.push_str("7 ");
            ascii_point3(out, &r.origin, g);
            out.push('\n');
            ascii_dir3(out, &r.dir, g);
            out.push('\n');
            ascii_curve3(out, &r.basis);
            return;
        }
        Surface::Spline(b) => {
            ascii_bspline_surface(out, b, false, g);
            return;
        }
        Surface::Offset(o) => {
            let _ = write!(out, "11 {}", g(o.distance));
            out.push('\n');
            ascii_surface(out, &o.basis);
            return;
        }
    }
    out.push('\n');
}

/// The b-spline surface record (kind 8 bezier / 9 b-spline share the
/// pole-grid layout; u-major outer, v inner — the reader transposes).
fn ascii_bspline_surface(
    out: &mut String,
    b: &ocad_geom::BSplineSurface,
    bezier: bool,
    g: fn(f64) -> String,
) {
    let du = b.degree_u();
    let dv = b.degree_v();
    let controls = b.controls();
    // The grid is row-major over v with nb_u poles per row; nb_u/nb_v
    // recover from the degrees when the knots are the expanded clamped
    // form: nb_poles_u = (distinct u knots) - du - 1.
    let (uku, umults) = knot_runs(b.knots_u());
    let (vkv, vmults) = knot_runs(b.knots_v());
    let nup = b.n_u();
    let nvp = b.n_v();
    let rational = controls.iter().any(|c| (c.w - 1.0).abs() > 1e-15);
    let _ = write!(
        out,
        "9 {} {} 0 0 {du} {dv} {nup} {nvp} {} {} ",
        rational as u8,
        rational as u8,
        uku.len(),
        vkv.len()
    );
    let _ = bezier;
    for i in 0..nup {
        for j in 0..nvp {
            let c = controls[j * nup + i];
            let _ = write!(out, "{} {} {} ", g(c.x), g(c.y), g(c.z));
            if rational {
                let _ = write!(out, "{} ", g(c.w));
            }
        }
    }
    out.push('\n');
    for (v, m) in uku.iter().zip(umults.iter()) {
        let _ = write!(out, " {} {}", g(*v), m);
    }
    for (v, m) in vkv.iter().zip(vmults.iter()) {
        let _ = write!(out, " {} {}", g(*v), m);
    }
    out.push('\n');
}

/// Collapses an expanded knot vector into (distinct knot, multiplicity)
/// runs.
fn knot_runs(knots: &[f64]) -> (Vec<f64>, Vec<i32>) {
    let mut kv = Vec::new();
    let mut mv = Vec::new();
    for &k in knots {
        if let Some(last) = kv.last_mut() {
            if *last == k {
                let m = mv.last_mut().expect("run pair");
                *m += 1;
                continue;
            }
        }
        kv.push(k);
        mv.push(1);
    }
    (kv, mv)
}

// ---------------------------------------------------------------------------
// The container serializers
// ---------------------------------------------------------------------------

const ASCII_VERSIONS: [&str; 4] = [
    "",
    "CASCADE Topology V1, (c) Matra-Datavision",
    "CASCADE Topology V2, (c) Matra-Datavision",
    "CASCADE Topology V3, (c) Open Cascade",
];

const BINARY_VERSIONS: [&str; 4] = [
    "",
    "Open CASCADE Topology V1 (c)",
    "Open CASCADE Topology V2 (c)",
    "Open CASCADE Topology V3 (c)",
];

/// The `TShapes` tag word of a record.
fn rec_tag(rec: &Rec) -> &'static str {
    match rec {
        Rec::Vertex { .. } => "Ve",
        Rec::Edge { .. } => "Ed",
        Rec::Wire => "Wi",
        Rec::Face { .. } => "Fa",
        Rec::Shell => "Sh",
        Rec::Solid => "So",
        Rec::Compound => "Co",
    }
}

/// The TopAbs byte of a record (the binary tag).
fn rec_byte(rec: &Rec) -> u8 {
    match rec {
        Rec::Compound => 0,
        Rec::Solid => 2,
        Rec::Shell => 3,
        Rec::Face { .. } => 4,
        Rec::Wire => 5,
        Rec::Edge { .. } => 6,
        Rec::Vertex { .. } => 7,
    }
}

const FIXED_FLAGS: [u8; 7] = [0, 1, 0, 1, 0, 0, 1];

fn ascii_flags(out: &mut String) {
    out.push('\n');
    for f in FIXED_FLAGS {
        let _ = write!(out, "{}", f);
    }
    out.push('\n');
}

/// One sub-reference: the orientation char, the from-end table index and
/// the location index (all locations are the identity 0).
fn ascii_ref(out: &mut String, r: &RecRef, count: usize) {
    out.push(if r.reversed { '-' } else { '+' });
    let _ = write!(out, "{} 0 ", count - r.record + 1);
}

/// The record's geometry payload (between the tag line and the flags).
fn ascii_payload(out: &mut String, rec: &Rec, version: u8) {
    match rec {
        Rec::Vertex { tolerance, p } => {
            let _ = write!(out, "{}", g15(*tolerance));
            out.push('\n');
            let _ = write!(out, "{} {} {}", g15(p.x), g15(p.y), g15(p.z));
            out.push('\n');
            out.push_str("0 0\n");
        }
        Rec::Edge {
            tolerance,
            degenerated,
            curve,
            reps,
        } => {
            let _ = write!(out, " {} 1 1 {}", g15(*tolerance), *degenerated as u8);
            out.push('\n');
            if let Some((c, range)) = curve {
                let _ = write!(out, "1  {} 0 {} {}", c, g15(range.0), g15(range.1));
                out.push('\n');
            }
            for rep in reps {
                match rep {
                    PcurveRep::Plain {
                        pc,
                        surface,
                        range,
                        uv,
                    } => {
                        let _ = write!(
                            out,
                            "2  {} {} {} {} {}",
                            pc,
                            surface,
                            0,
                            g15(range.0),
                            g15(range.1)
                        );
                        out.push('\n');
                        if version >= 2 {
                            if let Some((pf, pl)) = uv {
                                let _ = write!(
                                    out,
                                    "{} {} {} {}",
                                    g15(pf.x),
                                    g15(pf.y),
                                    g15(pl.x),
                                    g15(pl.y)
                                );
                                out.push('\n');
                            }
                        }
                    }
                    PcurveRep::Closed {
                        pc,
                        pc2,
                        surface,
                        range,
                        uv,
                    } => {
                        let _ = write!(
                            out,
                            "3  {} {} C0 {} {} {} {}",
                            pc,
                            pc2,
                            surface,
                            0,
                            g15(range.0),
                            g15(range.1)
                        );
                        out.push('\n');
                        if version >= 2 {
                            if let Some((pf, pl)) = uv {
                                let _ = write!(
                                    out,
                                    "{} {} {} {}",
                                    g15(pf.x),
                                    g15(pf.y),
                                    g15(pl.x),
                                    g15(pl.y)
                                );
                                out.push('\n');
                            }
                        }
                    }
                }
            }
            out.push_str("0\n");
        }
        Rec::Face {
            natural,
            tolerance,
            surface,
        } => {
            let _ = write!(out, "{}  {} {} 0", *natural as u8, g15(*tolerance), surface);
            out.push('\n');
        }
        Rec::Wire | Rec::Shell | Rec::Solid | Rec::Compound => {}
    }
}

/// Serializes the flat set in the reference ASCII form.
fn ascii_container(set: &FlatSet, version: u8) -> Vec<u8> {
    let mut out = String::new();
    out.push_str("DBRep_DrawableShape\n");
    let _ = write!(out, "\n{}", ASCII_VERSIONS[version as usize]);
    out.push('\n');
    out.push_str("Locations 0\n");

    out.push_str(&format!("Curve2ds {}\n", set.curves2d.len()));
    for c in &set.curves2d {
        ascii_curve2d(&mut out, c);
    }
    out.push_str(&format!("Curves {}\n", set.curves.len()));
    for c in &set.curves {
        ascii_curve3(&mut out, c);
    }
    out.push_str("Polygon3D 0\n");
    out.push_str("PolygonOnTriangulations 0\n");
    out.push_str(&format!("Surfaces {}\n", set.surfaces.len()));
    for s in &set.surfaces {
        ascii_surface(&mut out, s);
    }
    out.push_str("Triangulations 0\n");

    let count = set.records.len();
    let _ = write!(out, "\nTShapes {count}");
    out.push('\n');
    for (rec, refs) in set.records.iter().zip(set.refs.iter()) {
        out.push_str(rec_tag(rec));
        out.push('\n');
        ascii_payload(&mut out, rec, version);
        ascii_flags(&mut out);
        let mut on_line = 0;
        for r in refs {
            ascii_ref(&mut out, r, count);
            on_line += 1;
            if on_line == 10 {
                out.push('\n');
                on_line = 0;
            }
        }
        out.push('*');
        out.push('\n');
    }
    out.push('\n');
    // The root reference, orientation char + from-end index + location.
    out.push(if set.root_reversed { '-' } else { '+' });
    let _ = write!(out, "{} 0 ", count - set.root + 1);
    out.into_bytes()
}

/// Serializes the flat set in the reference binary form (little-endian
/// records behind text section tags).
fn binary_container(set: &FlatSet, version: u8) -> Vec<u8> {
    let mut out: Vec<u8> = Vec::new();
    out.extend_from_slice(format!("\n{}\n", BINARY_VERSIONS[version as usize]).as_bytes());
    out.extend_from_slice(b"Locations 0\n");

    out.extend_from_slice(format!("Curve2ds {}\n", set.curves2d.len()).as_bytes());
    for c in &set.curves2d {
        bin_curve2d(&mut out, c);
    }
    out.extend_from_slice(format!("Curves {}\n", set.curves.len()).as_bytes());
    for c in &set.curves {
        bin_curve3(&mut out, c);
    }
    out.extend_from_slice(b"Polygon3D 0\n");
    out.extend_from_slice(b"PolygonOnTriangulations 0\n");
    out.extend_from_slice(format!("Surfaces {}\n", set.surfaces.len()).as_bytes());
    for s in &set.surfaces {
        bin_surface(&mut out, s);
    }
    out.extend_from_slice(b"Triangulations 0\n");

    let count = set.records.len();
    out.extend_from_slice(format!("TShapes {count}\n").as_bytes());
    for (rec, refs) in set.records.iter().zip(set.refs.iter()) {
        out.push(rec_byte(rec));
        match rec {
            Rec::Vertex { tolerance, p } => {
                put_real(&mut out, *tolerance);
                put_real(&mut out, p.x);
                put_real(&mut out, p.y);
                put_real(&mut out, p.z);
                out.push(0);
            }
            Rec::Edge {
                tolerance,
                degenerated,
                curve,
                reps,
            } => {
                put_real(&mut out, *tolerance);
                out.push(1);
                out.push(1);
                out.push(*degenerated as u8);
                if let Some((c, range)) = curve {
                    out.push(1);
                    put_int(&mut out, *c as i32);
                    put_int(&mut out, 0);
                    put_real(&mut out, range.0);
                    put_real(&mut out, range.1);
                }
                for rep in reps {
                    match rep {
                        PcurveRep::Plain {
                            pc,
                            surface,
                            range,
                            uv,
                        } => {
                            out.push(2);
                            put_int(&mut out, *pc as i32);
                            put_int(&mut out, *surface as i32);
                            put_int(&mut out, 0);
                            put_real(&mut out, range.0);
                            put_real(&mut out, range.1);
                            if version >= 2 {
                                if let Some((pf, pl)) = uv {
                                    put_real(&mut out, pf.x);
                                    put_real(&mut out, pf.y);
                                    put_real(&mut out, pl.x);
                                    put_real(&mut out, pl.y);
                                }
                            }
                        }
                        PcurveRep::Closed {
                            pc,
                            pc2,
                            surface,
                            range,
                            uv,
                        } => {
                            out.push(3);
                            put_int(&mut out, *pc as i32);
                            put_int(&mut out, *pc2 as i32);
                            out.push(0);
                            put_int(&mut out, *surface as i32);
                            put_int(&mut out, 0);
                            put_real(&mut out, range.0);
                            put_real(&mut out, range.1);
                            if version >= 2 {
                                if let Some((pf, pl)) = uv {
                                    put_real(&mut out, pf.x);
                                    put_real(&mut out, pf.y);
                                    put_real(&mut out, pl.x);
                                    put_real(&mut out, pl.y);
                                }
                            }
                        }
                    }
                }
                out.push(0);
            }
            Rec::Face {
                natural,
                tolerance,
                surface,
            } => {
                out.push(*natural as u8);
                put_real(&mut out, *tolerance);
                put_int(&mut out, *surface as i32);
                put_int(&mut out, 0);
                out.push(1);
            }
            Rec::Wire | Rec::Shell | Rec::Solid | Rec::Compound => {}
        }
        for f in FIXED_FLAGS {
            out.push(f);
        }
        for r in refs {
            out.push(if r.reversed { 1 } else { 0 });
            put_int(&mut out, (count - r.record + 1) as i32);
            put_int(&mut out, 0);
        }
        out.push(0x2A);
    }
    out.push(if set.root_reversed { 1 } else { 0 });
    put_int(&mut out, (count - set.root + 1) as i32);
    put_int(&mut out, 0);
    out
}

fn put_real(out: &mut Vec<u8>, v: f64) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn put_int(out: &mut Vec<u8>, v: i32) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn put_ext_char(out: &mut Vec<u8>, v: u16) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn bin_curve2d(out: &mut Vec<u8>, c: &Curve2) {
    match c {
        Curve2::Line(l) => {
            out.push(1);
            put_real(out, l.origin().x);
            put_real(out, l.origin().y);
            put_real(out, l.derivative().x);
            put_real(out, l.derivative().y);
        }
        Curve2::Circle(c) => {
            out.push(2);
            for v in [c.center().x, c.center().y] {
                put_real(out, v);
            }
            for v in [c.x_dir().x, c.x_dir().y, c.y_dir().x, c.y_dir().y] {
                put_real(out, v);
            }
            put_real(out, c.radius());
        }
        Curve2::Ellipse(e) => {
            out.push(3);
            for v in [e.center().x, e.center().y] {
                put_real(out, v);
            }
            for v in [e.x_dir().x, e.x_dir().y, e.y_dir().x, e.y_dir().y] {
                put_real(out, v);
            }
            put_real(out, e.major_radius());
            put_real(out, e.minor_radius());
        }
        Curve2::Parabola(p) => {
            out.push(4);
            for v in [p.vertex().x, p.vertex().y] {
                put_real(out, v);
            }
            for v in [p.x_dir().x, p.x_dir().y, p.y_dir().x, p.y_dir().y] {
                put_real(out, v);
            }
            put_real(out, p.focal());
        }
        Curve2::Hyperbola(h) => {
            out.push(5);
            for v in [h.center().x, h.center().y] {
                put_real(out, v);
            }
            for v in [h.x_dir().x, h.x_dir().y, h.y_dir().x, h.y_dir().y] {
                put_real(out, v);
            }
            put_real(out, h.major_radius());
            put_real(out, h.minor_radius());
        }
        Curve2::Spline(b) => bin_spline(out, b, false),
        Curve2::Trimmed(t) => {
            out.push(8);
            put_real(out, t.u1);
            put_real(out, t.u2);
            bin_curve2d(out, &t.basis);
        }
        Curve2::Offset(o) => {
            out.push(9);
            put_real(out, o.distance);
            bin_curve2d(out, &o.basis);
        }
    }
}

fn bin_spline(out: &mut Vec<u8>, b: &ocad_geom::BSplineCurve, is3d: bool) {
    let rational = b.controls().iter().any(|c| (c.w - 1.0).abs() > 1e-15);
    let (knots, mults) = b.knots_mults();
    let degree = b.degree();
    let periodic = !knots.is_empty() && mults[0] != degree as i32 + 1;
    out.push(7);
    out.push(rational as u8);
    out.push(periodic as u8);
    put_ext_char(out, degree as u16);
    put_int(out, b.controls().len() as i32);
    put_int(out, knots.len() as i32);
    for c in b.controls() {
        if is3d {
            put_real(out, c.x);
            put_real(out, c.y);
            put_real(out, c.z);
        } else {
            put_real(out, c.x);
            put_real(out, c.y);
        }
        if rational {
            put_real(out, c.w);
        }
    }
    for (v, m) in knots.iter().zip(mults.iter()) {
        put_real(out, *v);
        put_int(out, *m);
    }
}

fn bin_curve3(out: &mut Vec<u8>, c: &Curve3) {
    match c {
        Curve3::Line(l) => {
            out.push(1);
            for v in [l.origin().x, l.origin().y, l.origin().z] {
                put_real(out, v);
            }
            for v in [l.derivative().x, l.derivative().y, l.derivative().z] {
                put_real(out, v);
            }
        }
        Curve3::Circle(c) => {
            out.push(2);
            put_frame3(out, &c.center(), &c.normal(), &c.x_dir(), &c.y_dir());
            put_real(out, c.radius());
        }
        Curve3::Ellipse(e) => {
            out.push(3);
            put_frame3(out, &e.center(), &e.normal(), &e.x_dir(), &e.y_dir());
            put_real(out, e.major_radius());
            put_real(out, e.minor_radius());
        }
        Curve3::Parabola(p) => {
            out.push(4);
            put_frame3(out, &p.vertex(), &p.normal(), &p.x_dir(), &p.y_dir());
            put_real(out, p.focal());
        }
        Curve3::Hyperbola(h) => {
            out.push(5);
            put_frame3(
                out,
                &h.center(),
                &h.x_dir().cross(&h.y_dir()),
                &h.x_dir(),
                &h.y_dir(),
            );
            put_real(out, h.major_radius());
            put_real(out, h.minor_radius());
        }
        Curve3::Spline(b) => bin_spline(out, b, true),
        Curve3::Trimmed(t) => {
            out.push(8);
            put_real(out, t.u1);
            put_real(out, t.u2);
            bin_curve3(out, &t.basis);
        }
        Curve3::Offset(o) => {
            out.push(9);
            put_real(out, o.distance);
            put_frame3_dirs(out, &o.ref_dir);
            bin_curve3(out, &o.basis);
        }
    }
}

fn put_frame3(
    out: &mut Vec<u8>,
    origin: &Point3<f64>,
    a: &Vector3<f64>,
    x: &Vector3<f64>,
    y: &Vector3<f64>,
) {
    for v in [origin.x, origin.y, origin.z] {
        put_real(out, v);
    }
    for v in [a.x, a.y, a.z, x.x, x.y, x.z, y.x, y.y, y.z] {
        put_real(out, v);
    }
}

fn put_frame3_dirs(out: &mut Vec<u8>, a: &Vector3<f64>) {
    for v in [a.x, a.y, a.z] {
        put_real(out, v);
    }
}

fn bin_surface(out: &mut Vec<u8>, s: &Surface) {
    match s {
        Surface::Plane(p) => {
            out.push(1);
            put_frame3(out, &p.origin(), &p.normal(), &p.u_dir(), &p.v_dir());
        }
        Surface::Cylinder(c) => {
            out.push(2);
            put_frame3(out, &c.origin(), &c.axis(), &c.x_dir(), &c.y_dir());
            put_real(out, c.radius());
        }
        Surface::Cone(c) => {
            out.push(3);
            let ang = c.semi_angle();
            let v_zero = c.v_zero();
            let r = v_zero * ang.tan();
            let origin = c.apex() + c.axis() * v_zero;
            put_frame3(out, &origin, &c.axis(), &c.x_dir(), &c.y_dir());
            put_real(out, r);
            put_real(out, ang);
        }
        Surface::Sphere(s) => {
            out.push(4);
            put_frame3(out, &s.center(), &s.z_dir(), &s.x_dir(), &s.y_dir());
            put_real(out, s.radius());
        }
        Surface::Torus(t) => {
            out.push(5);
            put_frame3(out, &t.center(), &t.z_dir(), &t.x_dir(), &t.y_dir());
            put_real(out, t.major_radius());
            put_real(out, t.minor_radius());
        }
        Surface::Extrusion(e) => {
            out.push(6);
            put_frame3_dirs(out, &e.dir);
            bin_curve3(out, &e.basis);
        }
        Surface::Revolution(r) => {
            out.push(7);
            for v in [r.origin.x, r.origin.y, r.origin.z] {
                put_real(out, v);
            }
            put_frame3_dirs(out, &r.dir);
            bin_curve3(out, &r.basis);
        }
        Surface::Spline(b) => bin_bspline_surface(out, b),
        Surface::Offset(o) => {
            out.push(11);
            put_real(out, o.distance);
            bin_surface(out, &o.basis);
        }
    }
}

fn bin_bspline_surface(out: &mut Vec<u8>, b: &ocad_geom::BSplineSurface) {
    let du = b.degree_u();
    let dv = b.degree_v();
    let controls = b.controls();
    let rational = controls.iter().any(|c| (c.w - 1.0).abs() > 1e-15);
    let (uku, umults) = knot_runs(b.knots_u());
    let (vkv, vmults) = knot_runs(b.knots_v());
    let nup = umults.iter().sum::<i32>() as usize - du - 1;
    let nvp = vmults.iter().sum::<i32>() as usize - dv - 1;
    out.push(9);
    out.push(rational as u8);
    out.push(rational as u8);
    out.push(0);
    out.push(0);
    put_ext_char(out, du as u16);
    put_ext_char(out, dv as u16);
    put_int(out, nup as i32);
    put_int(out, nvp as i32);
    put_int(out, uku.len() as i32);
    put_int(out, vkv.len() as i32);
    for i in 0..nup {
        for j in 0..nvp {
            let c = controls[j * nup + i];
            put_real(out, c.x);
            put_real(out, c.y);
            put_real(out, c.z);
            if rational {
                put_real(out, c.w);
            }
        }
    }
    for (v, m) in uku.iter().zip(umults.iter()) {
        put_real(out, *v);
        put_int(out, *m);
    }
    for (v, m) in vkv.iter().zip(vmults.iter()) {
        put_real(out, *v);
        put_int(out, *m);
    }
}

/// Serializes a body (plus, for a compound-rooted shape, the direct
/// child bodies) into the container bytes for `options`.
pub fn write_brep_bytes(
    body: &Body,
    children: &[Body],
    options: WriteOptions,
) -> Result<Vec<u8>, String> {
    if !(1..=3).contains(&options.version) {
        return Err(format!("unknown format version {}", options.version));
    }
    let mut set = FlatSet::new();
    let main_root = flatten_body(&mut set, body);
    let root = if children.is_empty() {
        main_root
    } else {
        let mut refs = Vec::new();
        refs.push(RecRef {
            reversed: body.orientation == ocad_topo::Orientation::Reversed,
            record: main_root,
        });
        for child in children {
            let r = flatten_body(&mut set, child);
            refs.push(RecRef {
                reversed: child.orientation == ocad_topo::Orientation::Reversed,
                record: r,
            });
        }
        set.push(Rec::Compound, refs)
    };
    set.root = root;
    set.root_reversed = body.orientation == ocad_topo::Orientation::Reversed && children.is_empty();
    if options.binary {
        Ok(binary_container(&set, options.version))
    } else {
        Ok(ascii_container(&set, options.version))
    }
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::excessive_precision
)]
mod tests {
    use super::*;

    /// The `%g` emulation against values the reference-written corpus
    /// file carries (15-digit records, 17-digit geometry rows).
    #[test]
    fn fmt_g_matches_the_reference_digits() {
        assert_eq!(g15(1e-7), "1e-07");
        assert_eq!(g15(4685.1785539075363), "4685.17855390754");
        assert_eq!(g17(0.12186934340514741), "0.12186934340514741");
        assert_eq!(g17(4365.0), "4365");
        assert_eq!(g17(320.17855390753601), "320.17855390753601");
        assert_eq!(g17(-0.0), "-0");
        assert_eq!(g17(0.122173047639603), "0.122173047639603");
        assert_eq!(g15(2.0), "2");
    }

    /// The dataset cone face round-trips through every container form
    /// (ASCII V1/V2/V3, binary V1/V2/V3): counts, surface identity, and
    /// geometry probes survive the byte round trip.
    #[test]
    fn cone_face_roundtrips_through_every_container_form() {
        let Some(data) =
            crate::corpus::data_root().map(|r| r.join("others").join("bug29807_f1.bin"))
        else {
            return;
        };
        let Ok(bytes) = std::fs::read(&data) else {
            return;
        };
        let (original, _) = crate::bin_reader::read_bin_brep_body_with_children(&bytes).unwrap();
        for &(binary, version) in &[
            (false, 1u8),
            (false, 2),
            (false, 3),
            (true, 1),
            (true, 2),
            (true, 3),
        ] {
            let bytes = write_brep_bytes(&original, &[], WriteOptions { binary, version }).unwrap();
            let (back, back_children) = if binary {
                crate::bin_reader::read_bin_brep_body_with_children(&bytes)
            } else {
                let text = String::from_utf8(bytes.clone()).unwrap();
                crate::brep_reader::read_brep_body_with_children(&text)
            }
            .unwrap_or_else(|e| panic!("binary={binary} version={version}: {e}\n"));
            assert!(back_children.is_empty());
            assert_eq!(back.topo().len_faces(), 1, "binary={binary} v={version}");
            assert_eq!(back.topo().len_edges(), 4);
            assert_eq!(back.topo().len_vertices(), 4);
            probe_bodies_equal(&original, &back, binary, version);
        }
    }

    /// The dataset cylinder face (a rectangular-trimmed carrier the
    /// shape reader folds into its wires) round-trips through the
    /// container forms.
    #[test]
    fn cylinder_face_roundtrips() {
        let Some(data) =
            crate::corpus::data_root().map(|r| r.join("others").join("bug29807_f2.bin"))
        else {
            return;
        };
        let Ok(bytes) = std::fs::read(&data) else {
            return;
        };
        let (original, _) = crate::bin_reader::read_bin_brep_body_with_children(&bytes).unwrap();
        for &(binary, version) in &[(false, 2u8), (true, 3)] {
            let bytes = write_brep_bytes(&original, &[], WriteOptions { binary, version }).unwrap();
            let (back, _) = if binary {
                crate::bin_reader::read_bin_brep_body_with_children(&bytes)
            } else {
                crate::brep_reader::read_brep_body_with_children(&String::from_utf8(bytes).unwrap())
            }
            .unwrap();
            probe_bodies_equal(&original, &back, binary, version);
        }
    }

    /// A hand-built planar quad face round-trips with its loops, senses,
    /// and pcurve rows.
    #[test]
    fn planar_quad_roundtrips_with_loops_and_pcurves() {
        let mut body = Body::new();
        let pts = [
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 5.0, 0.0],
            [0.0, 5.0, 0.0],
        ];
        let ids: Vec<_> = pts
            .iter()
            .map(|p| body.add_vertex(Point3::new(p[0], p[1], p[2])))
            .collect();
        let mut edge_ids = Vec::new();
        for k in 0..4 {
            let a = ids[k];
            let b = ids[(k + 1) % 4];
            let t0 = k as f64;
            let t1 = t0 + 1.0;
            let a_pt = body.point(a).unwrap();
            let b_pt = body.point(b).unwrap();
            let dir = (b_pt - a_pt).normalize();
            let line = ocad_geom::Line3::try_new(a_pt, dir).unwrap();
            let e = body
                .add_edge(a, b, Curve3::Line(line), (0.0, 1.0), 1e-7)
                .expect("edge");
            let _ = (t0, t1);
            edge_ids.push(e);
        }
        let uses = edge_ids
            .iter()
            .map(|e| ocad_topo::EdgeUse {
                edge: *e,
                sense: ocad_topo::Sense::Forward,
            })
            .collect();
        let plane = ocad_geom::Plane::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let _face = body.add_face(
            vec![ocad_topo::Loop { uses }],
            Surface::Plane(plane),
            true,
            1e-7,
        );

        for &(binary, version) in &[(false, 2u8), (true, 3)] {
            let bytes = write_brep_bytes(&body, &[], WriteOptions { binary, version }).unwrap();
            let (back, _) = if binary {
                crate::bin_reader::read_bin_brep_body_with_children(&bytes)
            } else {
                crate::brep_reader::read_brep_body_with_children(
                    &String::from_utf8(bytes.clone()).unwrap(),
                )
            }
            .unwrap_or_else(|e| {
                panic!(
                    "binary={binary} v={version}: {e}\n{}",
                    String::from_utf8_lossy(&bytes)
                )
            });
            assert_eq!(back.topo().len_faces(), 1);
            assert_eq!(back.topo().len_edges(), 4);
            assert_eq!(back.topo().len_vertices(), 4);
            probe_bodies_equal(&body, &back, binary, version);
        }
    }

    /// Geometry probe: surfaces sample equal within the record precision,
    /// edge curves sample equal, vertex points equal.
    fn probe_bodies_equal(a: &Body, b: &Body, binary: bool, version: u8) {
        let tag = format!("binary={binary} v={version}");
        for f in 0..a.topo().len_faces() {
            let sa = a.face(ocad_topo::FaceId(f as u32)).unwrap();
            let sb = b.face(ocad_topo::FaceId(f as u32)).unwrap();
            let (u1, u2, v1, v2) = sa.surface.uv_bounds();
            let u1 = if u1.is_finite() { u1 } else { 0.0 };
            let u2 = if u2.is_finite() {
                u2.max(u1 + 1.0)
            } else {
                1.0
            };
            let v1 = if v1.is_finite() { v1 } else { 0.0 };
            let v2 = if v2.is_finite() {
                v2.max(v1 + 1.0)
            } else {
                1.0
            };
            for i in 0..3 {
                for j in 0..3 {
                    let u = u1 + (u2 - u1) * (i as f64 / 2.0);
                    let v = v1 + (v2 - v1) * (j as f64 / 2.0);
                    let pa = sa.surface.point(u, v).unwrap();
                    let pb = sb.surface.point(u, v).unwrap();
                    let d = (pa - pb).norm();
                    assert!(d < 1e-6, "{tag}: surface probe ({u},{v}) distance {d}");
                }
            }
        }
        for e in 0..a.topo().len_edges() {
            let ea = a.edge(ocad_topo::EdgeId(e as u32)).unwrap();
            let eb = b.edge(ocad_topo::EdgeId(e as u32)).unwrap();
            let (lo, hi) = finite_window(ea.curve.domain());
            for k in 0..5 {
                let t = lo + (hi - lo) * (k as f64 / 4.0);
                let pa = ea.curve.point(t).unwrap();
                let pb = eb.curve.point(t).unwrap();
                let d = (pa - pb).norm();
                assert!(d < 1e-6, "{tag}: curve probe t={t} distance {d}");
            }
            assert!((ea.range.0 - eb.range.0).abs() < 1e-9);
            assert!((ea.range.1 - eb.range.1).abs() < 1e-9);
        }
        for v in 0..a.topo().len_vertices() {
            let pa = a.point(ocad_topo::VertexId(v as u32)).unwrap();
            let pb = b.point(ocad_topo::VertexId(v as u32)).unwrap();
            assert!((pa - pb).norm() < 1e-6, "{tag}: vertex {v}");
        }
    }
}
