//! Boolean operations on solid bodies (O-301..O-304 slice).
//!
//! The main flow mirrors the reference pipeline (docs/tech-selection.md
//! TS-20): **intersect → split → classify → rebuild → validate**, one flat
//! stage per step in [`boolean`]. Every special case (degenerate contact,
//! tangency, unsupported geometry) is answered by the stage helpers as
//! typed errors — the main flow stays linear and reads like the pipeline
//! it implements.
//!
//! Slice scope (M0 spike): single-shell solid operands, plane and cylinder
//! faces, transversal intersections. Coincident/tangent contacts are
//! rejected with [`BoolError::DegenerateContact`] rather than silently
//! merged; spline pairs and oblique plane-cylinder cases are rejected with
//! [`BoolError::UnsupportedGeometry`]. Contact overlays (glue, fuzzy) are
//! the tolerance policy's operation-level modes (TL-02) and come later.
//!
//! Piece numbering is fixed once in stage 2: section pieces first, then
//! edge pieces; stages 3 and 4 address pieces by that single index, and
//! every piece carries its own curve payload.

use std::collections::BTreeMap;

use nalgebra::Point3;
use ocad_brep::{Body, Curve3, EdgeGeometry, Surface};
use ocad_build::BodyBuilder;
use ocad_geomalgo::{SectionCurve, intersect_analytic};
use ocad_math::Tolerances;
use ocad_topo::{EdgeUse, FaceId, Loop, SolidId, VertexId};
use ocad_topoalgo::{PointClass, classify_point};

/// Boolean operation kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoolOp {
    /// Union.
    Fuse,
    /// Difference `a - b`.
    Cut,
    /// Intersection.
    Common,
}

/// Boolean failures, all typed.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum BoolError {
    /// A surface or curve kind the spike does not cover (splines, oblique
    /// plane-cylinder, general cylinder-cylinder).
    #[error("boolean slice does not support this geometry: {0}")]
    UnsupportedGeometry(String),
    /// The operands touch without crossing (coincident faces, tangency).
    #[error("degenerate contact between operands: {0}")]
    DegenerateContact(String),
    /// The arrangement or classification could not decide a region.
    #[error("boolean could not decide the result: {0}")]
    Undecidable(String),
    /// The rebuilt solid failed validation.
    #[error("boolean result failed validation: {0}")]
    InvalidResult(String),
    /// A referenced entity has no bound geometry.
    #[error("entity has no bound geometry")]
    Missing,
}

/// Which operand an entity belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Side {
    /// The first operand.
    A,
    /// The second operand.
    B,
}

impl Side {
    fn other(self) -> Side {
        match self {
            Side::A => Side::B,
            Side::B => Side::A,
        }
    }

    fn body<'a>(self, a: &'a Body, b: &'a Body) -> &'a Body {
        match self {
            Side::A => a,
            Side::B => b,
        }
    }
}

/// Boolean entry point: returns a new solid, inputs untouched.
pub fn boolean(op: BoolOp, a: &Body, b: &Body, t: &Tolerances) -> Result<Body, BoolError> {
    // Stages 1+2 — intersect and split: exact section curves between the
    // operands, trimmed into pieces; then one global vertex pool and one
    // global piece table. Fused so the piece numbering is fixed at
    // construction; the stage-2 tables are what stages 3 and 4 address.
    let split = intersect_and_split(a, b, t)?;
    // Stage 3 — classify: per-face region walk in (u, v), witness points
    // classified against the other operand, op keep table applied.
    let regions = classify_regions(op, a, b, &split, t)?;
    // Stage 4 — rebuild: kept regions become faces on the *same* surface
    // values (G-01 by construction), wired over shared pieces.
    let body = rebuild(a, b, &split, &regions, t)?;
    // Stage 5 — validate: closed shell, consistent edge use, positive
    // exact volume.
    validate(&body, t)?;
    Ok(body)
}

// ---------------------------------------------------------------------------
// Stage 1 + 2: intersect and split (piece numbering is fixed here)
// ---------------------------------------------------------------------------

/// One untrimmed section curve with every bordering face (a curve can be
/// shared by several faces of one operand, e.g. the two halves of a split
/// cylinder wall).
#[derive(Debug, Clone)]
struct SectionData {
    /// Exact curve; line params are arc lengths, circle params angles.
    curve: SectionCurve,
    /// Bordering faces as `(side, face)` pairs.
    faces: Vec<(Side, FaceId)>,
}

/// One trimmed piece of a section curve, inside every bordering face.
#[derive(Debug, Clone)]
struct SectionPiece {
    /// Index into [`Split::section_curves`].
    section: usize,
    /// Param range on the section curve.
    range: (f64, f64),
    /// World endpoints (until stage 2 registers them).
    ends: (Point3<f64>, Point3<f64>),
    /// Global vertex ids of the ends, filled at registration.
    ends_v: (usize, usize),
    /// Bordering faces as `(side, face)` pairs.
    faces: Vec<(Side, FaceId)>,
}

/// One piece of an operand edge after splitting.
#[derive(Debug, Clone)]
struct EdgePiece {
    /// The original edge's curve (payload cloned from the operand).
    curve: Curve3,
    /// Original edge.
    edge: ocad_topo::EdgeId,
    /// Operand of the original edge.
    side: Side,
    /// Param range on the original edge.
    range: (f64, f64),
    /// Global vertex ids of the ends.
    ends: (usize, usize),
}

/// Stage 2 output: the global vertex pool and the global piece table.
/// Piece index `i < sections.len()` addresses `sections[i]`, otherwise
/// `edges[i - sections.len()]`.
#[derive(Debug, Default)]
struct Split {
    points: Vec<Point3<f64>>,
    section_curves: Vec<SectionCurve>,
    sections: Vec<SectionPiece>,
    edges: Vec<EdgePiece>,
    /// Bring-up diagnostics only.
    trace: String,
}

impl Split {
    fn point(&self, id: usize) -> Point3<f64> {
        self.points[id]
    }

    fn piece_curve(&self, piece: usize) -> Curve3 {
        if piece < self.sections.len() {
            match &self.section_curves[self.sections[piece].section] {
                SectionCurve::Line(l) => Curve3::Line(l.clone()),
                SectionCurve::Circle(c) => Curve3::Circle(c.clone()),
            }
        } else {
            self.edges[piece - self.sections.len()].curve.clone()
        }
    }

    fn piece_range(&self, piece: usize) -> (f64, f64) {
        if piece < self.sections.len() {
            self.sections[piece].range
        } else {
            self.edges[piece - self.sections.len()].range
        }
    }

    /// Alias used by the area pass; same table lookup as [`piece_range`].
    fn piece_range_of(&self, piece: usize) -> (f64, f64) {
        self.piece_range(piece)
    }

    /// Finds or inserts a vertex at `p` (linear scan; pools are small).
    fn vertex(&mut self, p: Point3<f64>, t: &Tolerances) -> usize {
        for (id, existing) in self.points.iter().enumerate() {
            if (existing - p).norm() <= t.linear {
                return id;
            }
        }
        self.points.push(p);
        self.points.len() - 1
    }
}

/// Stage 1 (face pairs through the closed-form dispatch, section curves
/// trimmed, edge-face hits collected) fused with stage 2 (vertex pool and
/// piece tables) so the piece numbering is fixed at construction.
fn intersect_and_split(a: &Body, b: &Body, t: &Tolerances) -> Result<Split, BoolError> {
    let mut section_data: Vec<SectionData> = Vec::new();
    let mut split_trace = String::new();
    let mut edge_cuts: BTreeMap<(Side, ocad_topo::EdgeId), Vec<f64>> = BTreeMap::new();

    // Face pairs: bounding-box overlap, then the closed-form dispatch.
    for face_a in faces_of(a) {
        for face_b in faces_of(b) {
            if !face_boxes_overlap(a, face_a, b, face_b, t) {
                continue;
            }
            let sa = analytic_surface(a, face_a)?;
            let sb = analytic_surface(b, face_b)?;
            let result = intersect_analytic(&sa, &sb, t)
                .map_err(|e| BoolError::UnsupportedGeometry(e.to_string()))?;
            match result {
                ocad_geomalgo::SurfacePairResult::Empty => {}
                ocad_geomalgo::SurfacePairResult::Same => {
                    return Err(BoolError::DegenerateContact(format!(
                        "coincident surfaces: faces {face_a:?} (A) and {face_b:?} (B)"
                    )));
                }
                ocad_geomalgo::SurfacePairResult::Tangent => {
                    return Err(BoolError::DegenerateContact(format!(
                        "tangential contact: faces {face_a:?} (A) and {face_b:?} (B)"
                    )));
                }
                ocad_geomalgo::SurfacePairResult::Curves(curves) => {
                    split_trace.push_str(&format!(
                        " pair ({:?},{:?}) -> {} curves\n",
                        face_a,
                        face_b,
                        curves.len()
                    ));
                    for curve in curves {
                        // A curve shared by several faces of one operand
                        // (split walls) is one section with merged faces.
                        if let Some(existing) = section_data.iter_mut().find(|s| s.curve == curve) {
                            for pair in [(Side::A, face_a), (Side::B, face_b)] {
                                if !existing.faces.contains(&pair) {
                                    existing.faces.push(pair);
                                }
                            }
                        } else {
                            section_data.push(SectionData {
                                curve,
                                faces: vec![(Side::A, face_a), (Side::B, face_b)],
                            });
                        }
                    }
                }
            }
        }
    }

    // Edge-face hits: operand edges crossing the other operand's faces.
    let mut edge_hits: Vec<(Side, ocad_topo::EdgeId, f64)> = Vec::new();
    for side in [Side::A, Side::B] {
        let (own, other) = (side.body(a, b), side.other().body(a, b));
        for edge in edges_of(own) {
            let geometry = edge_geometry(own, edge)?;
            for face in faces_of(other) {
                if !edge_face_boxes_overlap(own, edge, other, face, t) {
                    continue;
                }
                for param in edge_face_hits(&geometry, other, face, t)? {
                    edge_cuts.entry((side, edge)).or_default().push(param);
                    edge_hits.push((side, edge, param));
                }
            }
        }
    }

    // Trim each section curve at its breaks: boundary-edge crossings plus
    // edge-face hit points lying on the curve.
    let mut pieces: Vec<SectionPiece> = Vec::new();
    let mut section_curves: Vec<SectionCurve> = Vec::new();
    for (index, section) in section_data.iter().enumerate() {
        let mut breaks = section_boundary_breaks(section, a, b, t)?;
        for (side, edge, param) in &edge_hits {
            let own = side.body(a, b);
            let geometry = edge_geometry(own, *edge)?;
            let point = geometry
                .curve
                .point(*param)
                .map_err(|_| BoolError::Missing)?;
            if let Some(raw) = raw_section_param(&section.curve, point, t) {
                breaks.push(raw);
            }
        }
        breaks.sort_by(|x, y| x.total_cmp(y));
        dedup_params(&mut breaks, t);
        let mut trimmed = trim_section(section, &breaks, a, b, t)?;
        for piece in &mut trimmed {
            piece.section = index;
        }
        if !trimmed.is_empty() {
            section_curves.push(section.curve.clone());
            // Re-index into the compacted curve table.
            let curve_index = section_curves.len() - 1;
            for piece in &mut trimmed {
                piece.section = curve_index;
            }
            pieces.extend(trimmed);
        }
    }

    // Section piece endpoints landing on operand edges split those edges.
    for piece in &pieces {
        for end in [piece.ends.0, piece.ends.1] {
            for side in [Side::A, Side::B] {
                let own = side.body(a, b);
                for edge in edges_of(own) {
                    let geometry = edge_geometry(own, edge)?;
                    if let Some(param) = param_on_edge(&geometry, end, t) {
                        edge_cuts.entry((side, edge)).or_default().push(param);
                    }
                }
            }
        }
    }
    for params in edge_cuts.values_mut() {
        params.sort_by(|x, y| x.total_cmp(y));
        dedup_params(params, t);
    }

    // Stage 2: global vertex pool + piece tables.
    let mut split = Split::default();
    for side in [Side::A, Side::B] {
        let own = side.body(a, b);
        for vertex in vertices_of(own) {
            let p = vertex_point(own, vertex)?;
            split.vertex(p, t);
        }
    }
    split.section_curves = section_curves;
    split.trace = split_trace;
    for mut piece in pieces {
        let end0 = split.vertex(piece.ends.0, t);
        let end1 = split.vertex(piece.ends.1, t);
        piece.ends_v = (end0, end1);
        split.sections.push(piece);
    }
    for side in [Side::A, Side::B] {
        let own = side.body(a, b);
        for edge in edges_of(own) {
            let geometry = edge_geometry(own, edge)?;
            let mut params = vec![geometry.range.0, geometry.range.1];
            params.extend(edge_cuts.get(&(side, edge)).cloned().unwrap_or_default());
            params.sort_by(|x, y| x.total_cmp(y));
            dedup_params(&mut params, t);
            for pair in params.windows(2) {
                let p0 = geometry
                    .curve
                    .point(pair[0])
                    .map_err(|_| BoolError::Missing)?;
                let p1 = geometry
                    .curve
                    .point(pair[1])
                    .map_err(|_| BoolError::Missing)?;
                let end0 = split.vertex(p0, t);
                let end1 = split.vertex(p1, t);
                split.edges.push(EdgePiece {
                    curve: geometry.curve.clone(),
                    edge,
                    side,
                    range: (pair[0], pair[1]),
                    ends: (end0, end1),
                });
            }
        }
    }
    Ok(split)
}

/// Breaks of one section curve against the boundary edges of both faces.
fn section_boundary_breaks(
    section: &SectionData,
    a: &Body,
    b: &Body,
    t: &Tolerances,
) -> Result<Vec<f64>, BoolError> {
    let mut breaks = Vec::new();
    for (side, face) in &section.faces {
        let body = side.body(a, b);
        let loops = body.topo().face_loops(*face).ok_or(BoolError::Missing)?;
        for uses in loops {
            for use_ in &uses.uses {
                let geometry = edge_geometry(body, use_.edge)?;
                let hits = ocad_geomalgo::curve_curve(
                    &section_lc(&section.curve),
                    &edge_lc(&geometry.curve),
                    t,
                );
                for point in hit_points(hits) {
                    if let Some(raw) = raw_section_param(&section.curve, point, t) {
                        breaks.push(raw);
                    }
                }
            }
        }
    }
    Ok(breaks)
}

/// World points carried by one curve-curve hit.
fn hit_points(hit: ocad_geomalgo::CurveCurveHit) -> Vec<Point3<f64>> {
    match hit {
        ocad_geomalgo::CurveCurveHit::None | ocad_geomalgo::CurveCurveHit::Overlap => Vec::new(),
        ocad_geomalgo::CurveCurveHit::Point(p) => vec![p.point],
        ocad_geomalgo::CurveCurveHit::Two(both) => both.iter().map(|p| p.point).collect(),
    }
}

fn section_lc(curve: &SectionCurve) -> ocad_geomalgo::LineOrCircle<'_> {
    match curve {
        SectionCurve::Line(l) => ocad_geomalgo::curve_curve::LineOrCircle::Line(l),
        SectionCurve::Circle(c) => ocad_geomalgo::curve_curve::LineOrCircle::Circle(c),
    }
}

fn edge_lc(curve: &Curve3) -> ocad_geomalgo::LineOrCircle<'_> {
    match curve {
        Curve3::Line(l) => ocad_geomalgo::curve_curve::LineOrCircle::Line(l),
        Curve3::Circle(c) => ocad_geomalgo::curve_curve::LineOrCircle::Circle(c),
        Curve3::Spline(_) => unreachable!("spline edges rejected at load"),
    }
}

/// The raw (wrapped) parameter of `p` on the section curve if it lies on it.
fn raw_section_param(curve: &SectionCurve, p: Point3<f64>, t: &Tolerances) -> Option<f64> {
    match curve {
        SectionCurve::Line(l) => {
            let d = l.derivative();
            let s = (p - l.point(0.0)).dot(&d);
            let on_line = (l.point(s) - p).norm() <= t.linear;
            on_line.then_some(s)
        }
        SectionCurve::Circle(c) => {
            let v = p - c.center();
            if (v.norm() - c.radius()).abs() > t.linear || v.dot(&c.normal()).abs() > t.linear {
                return None;
            }
            Some(
                ocad_math::deterministic::atan2(v.dot(&c.y_dir()), v.dot(&c.x_dir()))
                    .rem_euclid(std::f64::consts::TAU),
            )
        }
    }
}

/// Trims one section curve at its breaks into pieces inside both faces.
fn trim_section(
    section: &SectionData,
    breaks: &[f64],
    a: &Body,
    b: &Body,
    t: &Tolerances,
) -> Result<Vec<SectionPiece>, BoolError> {
    let curve = &section.curve;
    let point_at = |param: f64| match curve {
        SectionCurve::Line(l) => l.point(param),
        SectionCurve::Circle(c) => c.point(param),
    };
    let mut pieces = Vec::new();
    // Candidate intervals: for lines, the window is the bordering faces'
    // combined bbox projection; for circles, the whole turn cut at the
    // breaks (order-independent: each break normalized to [0, 2pi), the
    // wrap interval closes the circle back to the first cut).
    let mut cuts: Vec<f64> = breaks
        .iter()
        .map(|p| match curve {
            SectionCurve::Line(_) => *p,
            SectionCurve::Circle(_) => p.rem_euclid(std::f64::consts::TAU),
        })
        .collect();
    cuts.sort_by(|x, y| x.total_cmp(y));
    dedup_params(&mut cuts, t);
    let inside_every =
        |param: f64| -> bool { inside_faces(a, b, &section.faces, point_at(param), t) };
    match curve {
        SectionCurve::Line(l) => {
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for (side, face) in &section.faces {
                let body = side.body(a, b);
                let Some((bmin, bmax)) = face_bounds(body, *face, t) else {
                    continue;
                };
                for corner in corners_of(bmin, bmax) {
                    let s = (corner - l.point(0.0)).dot(&l.derivative());
                    lo = lo.min(s);
                    hi = hi.max(s);
                }
            }
            if lo >= hi {
                return Ok(pieces);
            }
            let mut params = vec![lo];
            params.extend(cuts.iter().copied().filter(|p| *p > lo && *p < hi));
            params.push(hi);
            for pair in params.windows(2) {
                let mid = (pair[0] + pair[1]) / 2.0;
                if inside_every(mid) {
                    pieces.push(SectionPiece {
                        section: usize::MAX,
                        range: (pair[0], pair[1]),
                        ends: (point_at(pair[0]), point_at(pair[1])),
                        ends_v: (usize::MAX, usize::MAX),
                        faces: section.faces.clone(),
                    });
                }
            }
        }
        SectionCurve::Circle(_) => {
            let tau = std::f64::consts::TAU;
            if cuts.is_empty() {
                // One closed piece around the whole circle.
                if inside_every(0.0) {
                    pieces.push(SectionPiece {
                        section: usize::MAX,
                        range: (0.0, tau),
                        ends: (point_at(0.0), point_at(0.0)),
                        ends_v: (usize::MAX, usize::MAX),
                        faces: section.faces.clone(),
                    });
                }
                return Ok(pieces);
            }
            for pair in cuts.windows(2) {
                let mid = (pair[0] + pair[1]) / 2.0;
                if inside_every(mid) {
                    pieces.push(SectionPiece {
                        section: usize::MAX,
                        range: (pair[0], pair[1]),
                        ends: (point_at(pair[0]), point_at(pair[1])),
                        ends_v: (usize::MAX, usize::MAX),
                        faces: section.faces.clone(),
                    });
                }
            }
            // The wrap interval last -> first + tau.
            let Some(last) = cuts.last().copied() else {
                return Ok(pieces);
            };
            let first = cuts[0];
            let mid = (last + first + tau) / 2.0;
            if inside_every(mid) {
                pieces.push(SectionPiece {
                    section: usize::MAX,
                    range: (last, first + tau),
                    ends: (point_at(last), point_at(first)),
                    ends_v: (usize::MAX, usize::MAX),
                    faces: section.faces.clone(),
                });
            }
        }
    }
    Ok(pieces)
}

fn corners_of(min: Point3<f64>, max: Point3<f64>) -> Vec<Point3<f64>> {
    let mut out = Vec::with_capacity(8);
    for x in [min.x, max.x] {
        for y in [min.y, max.y] {
            for z in [min.z, max.z] {
                out.push(Point3::new(x, y, z));
            }
        }
    }
    out
}

/// The point lies inside at least one bordering face of *each* operand
/// side (a section piece sits on one half of a split wall, not on all).
fn inside_faces(
    a: &Body,
    b: &Body,
    faces: &[(Side, FaceId)],
    point: Point3<f64>,
    t: &Tolerances,
) -> bool {
    for side in [Side::A, Side::B] {
        let own = side.body(a, b);
        let hit = faces
            .iter()
            .filter(|(s, _)| *s == side)
            .any(|(_, face)| inside_face(own, *face, point, t));
        if !hit {
            return false;
        }
    }
    true
}

/// The deterministic u base of a cylinder face: the raw u of the first
/// ruling (straight edge) in its loop order. All face uv pieces and all
/// point-in-domain queries for this face unwrap against this base, so the
/// face's parametric frame is single-valued even when its domain crosses
/// the raw seam. Planes have no periodicity and return 0.
fn cylinder_face_u_base(body: &Body, face: FaceId) -> f64 {
    let Ok(geometry) = body.face(face) else {
        return 0.0;
    };
    if !matches!(geometry.surface, Surface::Cylinder(_)) {
        return 0.0;
    }
    // Arc pieces anchor the frame (see `face_uv_pieces`): the first one's
    // own parametric midpoint is the deterministic base.
    for uses in body.topo().face_loops(face).into_iter().flatten() {
        for use_ in &uses.uses {
            if let Ok(g) = body.edge(use_.edge) {
                if let Curve3::Circle(c) = &g.curve {
                    let mid_param = (g.range.0 + g.range.1) / 2.0;
                    let mid = c.point(mid_param);
                    if let Ok((u, _)) = ocad_topoalgo::surface_to_uv(&geometry.surface, mid) {
                        return u;
                    }
                }
            }
        }
    }
    0.0
}

fn unwrap_near(raw: f64, base: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    let mut u = raw;
    while u < base - std::f64::consts::PI {
        u += tau;
    }
    while u > base + std::f64::consts::PI {
        u -= tau;
    }
    u
}

fn inside_face(body: &Body, face: FaceId, point: Point3<f64>, t: &Tolerances) -> bool {
    let Ok(geometry) = body.face(face) else {
        return false;
    };
    let Ok((u, v)) = ocad_topoalgo::surface_to_uv(&geometry.surface, point) else {
        return false;
    };
    let base = cylinder_face_u_base(body, face);
    let u = unwrap_near(u, base);
    matches!(
        ocad_topoalgo::point_in_domain(body, face, u, v, t),
        Ok(ocad_topoalgo::DomainSide::Inside)
    )
}

/// Edge-face hit parameters (slice: line-plane, line-cylinder,
/// circle-plane).
fn edge_face_hits(
    geometry: &EdgeGeometry,
    other: &Body,
    face: FaceId,
    t: &Tolerances,
) -> Result<Vec<f64>, BoolError> {
    let surface = &other.face(face).map_err(|_| BoolError::Missing)?.surface;
    let (t0, t1) = geometry.range;
    let mut params = Vec::new();
    let mut push = |param: f64, q: Point3<f64>| {
        if param > t0 + t.linear
            && param < t1 - t.linear
            && inside_face(other, face, q, t)
            && !params
                .iter()
                .any(|existing: &f64| (existing - param).abs() <= t.linear)
        {
            {
                params.push(param);
            }
        }
    };
    match (&geometry.curve, surface) {
        (Curve3::Line(line), Surface::Plane(plane)) => {
            let n = plane.normal();
            let denom = line.derivative().dot(&n);
            if denom.abs() > t.angular {
                let s = (plane.origin() - line.point(0.0)).dot(&n) / denom;
                push(s, line.point(s));
            }
        }
        (Curve3::Line(line), Surface::Cylinder(cyl)) => {
            // |(line(t) - anchor) perpendicular to axis| = r: quadratic in
            // the parameter (same reduced form as the classifier's ray).
            let w = line.point(0.0) - cyl.origin();
            let d = line.derivative();
            let dw = d - d.dot(&cyl.axis()) * cyl.axis();
            let ww = w - w.dot(&cyl.axis()) * cyl.axis();
            let qa = dw.norm_squared();
            let qb = 2.0 * dw.dot(&ww);
            let qc = ww.norm_squared() - cyl.radius() * cyl.radius();
            let disc = qb * qb - 4.0 * qa * qc;
            if disc > t.linear && qa > t.linear * t.linear {
                let root = disc.sqrt();
                for s in [(-qb - root) / (2.0 * qa), (-qb + root) / (2.0 * qa)] {
                    push(s, line.point(s));
                }
            }
        }
        (Curve3::Circle(circle), Surface::Plane(plane)) => {
            // n . radial(theta) = |n_perp| cos(theta - phi): two angles.
            let n = plane.normal();
            let denom = n.dot(&circle.normal());
            if denom.abs() > t.angular {
                let offset = (circle.center() - plane.origin()).dot(&n);
                let n_u = n.dot(&circle.x_dir());
                let n_v = n.dot(&circle.y_dir());
                let n_perp = (n_u * n_u + n_v * n_v).sqrt();
                let ratio = offset / (circle.radius() * n_perp);
                if ratio.abs() <= 1.0 {
                    let base = ocad_math::deterministic::acos(ratio.clamp(-1.0, 1.0));
                    let phi = ocad_math::deterministic::atan2(-n_v, -n_u);
                    for angle in [phi + base, phi - base] {
                        let wrapped = angle.rem_euclid(std::f64::consts::TAU);
                        push(wrapped, circle.point(wrapped));
                    }
                }
            }
        }
        _ => {
            return Err(BoolError::UnsupportedGeometry(format!(
                "edge-face pair with {surface:?}"
            )));
        }
    }
    Ok(params)
}

/// Parameter of a world point on an edge's curve, if within range.
fn param_on_edge(geometry: &EdgeGeometry, p: Point3<f64>, t: &Tolerances) -> Option<f64> {
    let param = match &geometry.curve {
        Curve3::Line(line) => {
            let d = line.derivative();
            let s = (p - line.point(0.0)).dot(&d);
            if (line.point(s) - p).norm() <= t.linear {
                Some(s)
            } else {
                None
            }
        }
        Curve3::Circle(c) => raw_section_param(&SectionCurve::Circle(c.clone()), p, t),
        Curve3::Spline(_) => None,
    }?;
    if param >= geometry.range.0 - t.linear && param <= geometry.range.1 + t.linear {
        Some(param.clamp(geometry.range.0, geometry.range.1))
    } else {
        None
    }
}

fn dedup_params(params: &mut Vec<f64>, t: &Tolerances) {
    params.dedup_by(|a, b| (*a - *b).abs() <= t.linear);
}

// ---------------------------------------------------------------------------
// Stage 3: classify
// ---------------------------------------------------------------------------

/// One directed uv piece fed to the wire walk.
#[derive(Debug, Clone)]
struct UvPiece {
    /// Global piece index.
    piece: usize,
    /// Global vertex ids of the ends (start, end).
    ends: (usize, usize),
    /// Uv positions of the ends (start, end).
    uv: ((f64, f64), (f64, f64)),
    /// Unit uv tangent leaving the start end.
    dir: (f64, f64),
    /// The piece's own curve payload (for area corrections).
    curve: Curve3,
    /// The piece's param range (for arc extents).
    range: (f64, f64),
}

/// One traced cycle of the face arrangement, with its signed uv area.
#[derive(Debug, Clone)]
struct Cycle {
    uses: Vec<(usize, bool)>,
    area: f64,
}

/// A grouped region: one positive outer cycle plus its contained holes.
struct Region {
    face: FaceId,
    side: Side,
    cycles: Vec<Cycle>,
}

fn classify_regions(
    op: BoolOp,
    a: &Body,
    b: &Body,
    split: &Split,
    t: &Tolerances,
) -> Result<Vec<Region>, BoolError> {
    let mut regions = Vec::new();
    for side in [Side::A, Side::B] {
        let own = side.body(a, b);
        let other = side.other().body(a, b);
        for face in faces_of(own) {
            let pieces = face_uv_pieces(own, side, face, split, t)?;
            if pieces.is_empty() {
                continue;
            }
            let cycles = wire_walk(&format!("{side:?} face {face:?}"), &pieces)?;
            let cycles = with_areas(own, face, split, &cycles, &pieces, t)?;
            for group in group_cycles(&cycles, &pieces, t)? {
                if region_kept(op, own, other, side, face, &group, &pieces, t)? {
                    regions.push(Region {
                        face,
                        side,
                        cycles: group,
                    });
                }
            }
        }
    }
    Ok(regions)
}

/// The uv pieces of one face: boundary sub-pieces plus section pieces
/// bordering the face.
fn face_uv_pieces(
    own: &Body,
    side: Side,
    face: FaceId,
    split: &Split,
    t: &Tolerances,
) -> Result<Vec<UvPiece>, BoolError> {
    let geometry = own.face(face).map_err(|_| BoolError::Missing)?;
    let surface = geometry.surface.clone();
    // Cylinder walls are periodic in u: unwrap every uv relative to a
    // running cursor so a face spanning the u = 2pi seam stays connected.
    // Cylinder walls are periodic in u. Unwrapping is done in two passes:
    // each piece first keeps its own ends close together, then pieces are
    // shifted by whole turns to match the uv already assigned to their
    // shared vertices — the standard seam fix, independent of piece order.
    let periodic = matches!(surface, Surface::Cylinder(_));
    let to_uv_raw = |p: Point3<f64>| -> Result<(f64, f64), BoolError> {
        ocad_topoalgo::surface_to_uv(&surface, p)
            .map_err(|_| BoolError::UnsupportedGeometry("uv of unsupported surface".into()))
    };
    let pieces_of_edge: BTreeMap<ocad_topo::EdgeId, Vec<usize>> = {
        let mut map: BTreeMap<ocad_topo::EdgeId, Vec<usize>> = BTreeMap::new();
        for (index, piece) in split.edges.iter().enumerate() {
            if piece.side == side {
                map.entry(piece.edge)
                    .or_default()
                    .push(split.sections.len() + index);
            }
        }
        map
    };
    let mut pieces = Vec::new();
    let loops = own.topo().face_loops(face).ok_or(BoolError::Missing)?;
    for uses in loops {
        for use_ in &uses.uses {
            let Some(indices) = pieces_of_edge.get(&use_.edge) else {
                continue;
            };
            for &index in indices {
                let piece = &split.edges[index - split.sections.len()];
                let (uv0, uv1) = (
                    to_uv_raw(split.point(piece.ends.0))?,
                    to_uv_raw(split.point(piece.ends.1))?,
                );
                let (from, to, uv_from, uv_to) = if use_.forward {
                    (piece.ends.0, piece.ends.1, uv0, uv1)
                } else {
                    (piece.ends.1, piece.ends.0, uv1, uv0)
                };
                let dir = uv_dir_straight(uv_from, uv_to, t);
                pieces.push(UvPiece {
                    piece: index,
                    ends: (from, to),
                    uv: (uv_from, uv_to),
                    dir,
                    curve: piece.curve.clone(),
                    range: piece.range,
                });
            }
        }
    }
    for (index, piece) in split.sections.iter().enumerate() {
        if !piece
            .faces
            .iter()
            .any(|(piece_side, f)| *piece_side == side && *f == face)
        {
            continue;
        }
        let (uv0, uv1) = (
            to_uv_raw(split.point(piece.ends_v.0))?,
            to_uv_raw(split.point(piece.ends_v.1))?,
        );
        let curve = split.piece_curve(index);
        let dir = uv_dir_of_curve(&surface, &curve, piece.range, uv0, uv1, t)?;
        pieces.push(UvPiece {
            piece: index,
            ends: piece.ends_v,
            uv: (uv0, uv1),
            dir,
            curve,
            range: piece.range,
        });
    }
    // Pass 0: deterministic order — arc pieces first: an iso-v arc's own
    // 3D midpoint fixes the face's unwrapped frame (the two halves of a
    // split wall share their seam vertices, so rulings alone cannot).
    if periodic {
        pieces.sort_by_key(|p| !matches!(p.curve, Curve3::Circle(_)));
    }
    // Pass 2: seam fix — arcs are unwrapped around their own midpoint,
    // then rulings propagate through shared vertex assignments.
    if periodic {
        let tau = std::f64::consts::TAU;
        let mut assigned: BTreeMap<usize, f64> = BTreeMap::new();
        for piece in &mut pieces {
            // Keep the piece's own ends close together; arcs wrap around
            // their own 3D midpoint (its lateral angle picks the branch).
            if let (Curve3::Circle(c), Surface::Cylinder(cyl)) = (&piece.curve, &surface) {
                let mid = c.point((piece.range.0 + piece.range.1) / 2.0);
                let rel = mid - cyl.origin();
                let mid_u =
                    ocad_math::deterministic::atan2(rel.dot(&cyl.y_dir()), rel.dot(&cyl.x_dir()));
                piece.uv.0.0 = unwrap_near(piece.uv.0.0, mid_u);
                piece.uv.1.0 = unwrap_near(piece.uv.1.0, mid_u);
            } else {
                let (u0, u1) = (piece.uv.0.0, piece.uv.1.0);
                piece.uv.1.0 = unwrap_near(u1, u0);
            }
            // Match already-assigned vertex u values: shift the whole
            // piece by whole turns so the assigned end lands on its uv.
            if let Some(u) = assigned.get(&piece.ends.0) {
                let turns = ((*u - piece.uv.0.0) / tau).round();
                piece.uv.0.0 += turns * tau;
                piece.uv.1.0 += turns * tau;
            }
            if let Some(u) = assigned.get(&piece.ends.1) {
                let turns = ((*u - piece.uv.1.0) / tau).round();
                piece.uv.0.0 += turns * tau;
                piece.uv.1.0 += turns * tau;
            }
            // Re-check piece self-consistency after shifts.
            let drift = piece.uv.1.0 - piece.uv.0.0;
            if drift > std::f64::consts::PI {
                piece.uv.1.0 -= tau * (drift / tau).round();
            } else if drift < -std::f64::consts::PI {
                piece.uv.1.0 += tau * ((-drift) / tau).round();
            }
            let u0 = piece.uv.0.0;
            let u1 = piece.uv.1.0;
            assigned.entry(piece.ends.0).or_insert(u0);
            assigned.entry(piece.ends.1).or_insert(u1);
        }
    }
    Ok(pieces)
}

/// Uv direction of a straight-in-uv piece (lines everywhere; cylinder-wall
/// latitude arcs are horizontal segments in uv).
fn uv_dir_straight(from: (f64, f64), to: (f64, f64), t: &Tolerances) -> (f64, f64) {
    let du = to.0 - from.0;
    let dv = to.1 - from.1;
    let n = (du * du + dv * dv).sqrt();
    if n <= t.linear {
        (1.0, 0.0)
    } else {
        (du / n, dv / n)
    }
}

/// Uv direction of a section piece at its start (parameter order). A
/// circle arc on a plane curves in uv; its tangent is the in-plane
/// derivative projected to uv.
fn uv_dir_of_curve(
    surface: &Surface,
    curve: &Curve3,
    _range: (f64, f64),
    uv_from: (f64, f64),
    uv_to: (f64, f64),
    t: &Tolerances,
) -> Result<(f64, f64), BoolError> {
    match (surface, curve) {
        (Surface::Plane(plane), Curve3::Circle(c)) => {
            let center = ocad_topoalgo::surface_to_uv(surface, c.center())
                .map_err(|_| BoolError::UnsupportedGeometry("uv direction".into()))?;
            let du = uv_from.0 - center.0;
            let dv = uv_from.1 - center.1;
            let n = (du * du + dv * dv).sqrt();
            if n <= t.linear {
                return Err(BoolError::Undecidable("zero uv radius".into()));
            }
            let radial = (du / n, dv / n);
            // Tangent = radial rotated a quarter turn, signed by the arc's
            // winding against the plane's parametrization normal.
            let winding = if c.normal().dot(&plane.normal()) >= 0.0 {
                1.0
            } else {
                -1.0
            };
            Ok((-radial.1 * winding, radial.0 * winding))
        }
        _ => Ok(uv_dir_straight(uv_from, uv_to, t)),
    }
}

/// Traces closed cycles over directed uv pieces with the reference rule:
/// at each node take the smallest clockwise turn from the reversed
/// incoming direction (OCCT BOPAlgo_WireSplitter_1, ClockWiseAngle); every
/// traced face keeps its interior on the left.
#[allow(clippy::needless_range_loop)]
fn wire_walk(label: &str, pieces: &[UvPiece]) -> Result<Vec<Vec<(usize, bool)>>, BoolError> {
    let n = pieces.len();
    let mut used = vec![false; 2 * n];
    let ends_of = |he: usize| {
        let piece = &pieces[he / 2];
        if he.is_multiple_of(2) {
            piece.ends
        } else {
            (piece.ends.1, piece.ends.0)
        }
    };
    let dir_of = |he: usize| {
        let piece = &pieces[he / 2];
        if he.is_multiple_of(2) {
            piece.dir
        } else {
            (-piece.dir.0, -piece.dir.1)
        }
    };
    let angle_of = |d: (f64, f64)| ocad_math::deterministic::atan2(d.1, d.0);
    let mut loops = Vec::new();
    for start in 0..(2 * n) {
        if used[start] {
            continue;
        }
        // One walk: pieces join at shared vertices; the cycle closes when
        // the traversal returns to the start piece's from-vertex (for a
        // closed piece that is immediate). Never step back along the piece
        // just used, and never reuse a piece inside the walk.
        let start_from = ends_of(start).0;
        let mut chain: Vec<usize> = Vec::new();
        let mut current = start;
        loop {
            chain.push(current);
            used[current] = true;
            if ends_of(current).1 == start_from {
                break;
            }
            let node = ends_of(current).1;
            let back = angle_of(dir_of(current)) + std::f64::consts::PI;
            let mut best: Option<usize> = None;
            let mut best_turn = f64::INFINITY;
            for candidate in 0..(2 * n) {
                if candidate == current ^ 1 || used[candidate] || chain.contains(&candidate) {
                    continue;
                }
                #[allow(clippy::needless_range_loop)]
                let _ = candidate;
                let turn = (back - angle_of(dir_of(candidate))).rem_euclid(std::f64::consts::TAU);
                if turn < best_turn {
                    best_turn = turn;
                    best = Some(candidate);
                }
            }
            let Some(next) = best else {
                let mut dump = String::new();
                for piece in pieces {
                    dump.push_str(&format!(
                        " p{}v{}:({:.2},{:.2})->({:.2},{:.2})",
                        piece.piece,
                        piece.ends.0,
                        piece.uv.0.0,
                        piece.uv.0.1,
                        piece.uv.1.0,
                        piece.uv.1.1
                    ));
                }
                return Err(BoolError::Undecidable(format!(
                    "wire walk stuck: face {label}, node {node}, chain {} of {} pieces;{dump}",
                    chain.len(),
                    n
                )));
            };
            current = next;
            if chain.len() > 2 * n {
                return Err(BoolError::Undecidable("wire walk overrun".into()));
            }
        }
        loops.push(
            chain
                .iter()
                .map(|&he| (he / 2, he % 2 == 0))
                .collect::<Vec<(usize, bool)>>(),
        );
    }
    let _ = label;
    Ok(loops)
}

/// Signed uv area per traced cycle (chord shoelace + exact circular
/// segment corrections for arcs that curve in uv).
fn with_areas(
    own: &Body,
    face: FaceId,
    split: &Split,
    cycles: &[Vec<(usize, bool)>],
    pieces: &[UvPiece],
    t: &Tolerances,
) -> Result<Vec<Cycle>, BoolError> {
    let geometry = own.face(face).map_err(|_| BoolError::Missing)?;
    let surface = geometry.surface.clone();
    let mut out = Vec::with_capacity(cycles.len());
    for cycle in cycles {
        let mut twice = 0.0;
        for &(piece, forward) in cycle {
            let uv_piece = &pieces[piece];
            let (a, b) = if forward {
                (uv_piece.uv.0, uv_piece.uv.1)
            } else {
                (uv_piece.uv.1, uv_piece.uv.0)
            };
            twice += a.0 * b.1 - b.0 * a.1;
            // Arc correction on planes: the uv image of a 3D circle is a
            // circular arc whose chord misses the exact segment area.
            // Cylinder-wall latitude arcs are straight in uv: no
            // correction (the same rule the measurement crate uses).
            if let (Surface::Plane(plane), Curve3::Circle(c)) = (&surface, &uv_piece.curve) {
                let span = split.piece_range_of(uv_piece.piece);
                let delta = if forward {
                    span.1 - span.0
                } else {
                    span.0 - span.1
                };
                let turn = delta.rem_euclid(std::f64::consts::TAU);
                let turn = if turn == 0.0 && delta.abs() > 0.0 {
                    std::f64::consts::TAU
                } else {
                    turn
                };
                let segment =
                    c.radius() * c.radius() * (turn - ocad_math::deterministic::sin(turn));
                let winding = delta.signum() * c.normal().dot(&plane.normal()).signum();
                twice += winding * segment;
            }
        }
        out.push(Cycle {
            uses: cycle.clone(),
            area: twice / 2.0,
        });
    }
    let _ = t;
    Ok(out)
}

/// Groups cycles into regions: positive cycles are outers, negative cycles
/// are holes of the smallest containing positive cycle, negatives with no
/// container bound the infinite face and are dropped.
fn group_cycles(
    cycles: &[Cycle],
    pieces: &[UvPiece],
    t: &Tolerances,
) -> Result<Vec<Vec<Cycle>>, BoolError> {
    let mut outers: Vec<usize> = Vec::new();
    let mut holes: Vec<usize> = Vec::new();
    for (index, cycle) in cycles.iter().enumerate() {
        if cycle.area > 0.0 {
            outers.push(index);
        } else {
            holes.push(index);
        }
    }
    let mut groups: Vec<Vec<Cycle>> = outers.iter().map(|&i| vec![cycles[i].clone()]).collect();
    for &hole in &holes {
        let sample = left_of_cycle(&cycles[hole], pieces, t)?;
        let mut best: Option<(usize, f64)> = None;
        for (group_index, &outer) in outers.iter().enumerate() {
            if uv_even_odd(sample, &cycles[outer], pieces, t) {
                let area = cycles[outer].area;
                if best.is_none_or(|(_, a)| area < a) {
                    best = Some((group_index, area));
                }
            }
        }
        if let Some((group_index, _)) = best {
            groups[group_index].push(cycles[hole].clone());
        }
        // No container: the cycle bounds the infinite face; drop it.
    }
    Ok(groups)
}

/// A point just left of one cycle's first piece midpoint (inside the face
/// the cycle bounds).
fn left_of_cycle(
    cycle: &Cycle,
    pieces: &[UvPiece],
    t: &Tolerances,
) -> Result<(f64, f64), BoolError> {
    let Some(&(piece, forward)) = cycle.uses.first() else {
        return Err(BoolError::Undecidable("empty cycle".into()));
    };
    let uv_piece = &pieces[piece];
    let (a, b) = if forward {
        (uv_piece.uv.0, uv_piece.uv.1)
    } else {
        (uv_piece.uv.1, uv_piece.uv.0)
    };
    let mid = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
    let d = (b.0 - a.0, b.1 - a.1);
    let n = (d.0 * d.0 + d.1 * d.1).sqrt();
    if n <= t.linear {
        return Ok(mid);
    }
    // Left normal of the traversal direction.
    let left = (-d.1 / n, d.0 / n);
    Ok((mid.0 + left.0 * 1e-6, mid.1 + left.1 * 1e-6))
}

/// Even-odd containment of a uv point against one cycle's piece chords.
fn uv_even_odd(point: (f64, f64), cycle: &Cycle, pieces: &[UvPiece], t: &Tolerances) -> bool {
    let mut crossings = 0usize;
    for &(piece, forward) in &cycle.uses {
        let uv_piece = &pieces[piece];
        let (a, b) = if forward {
            (uv_piece.uv.0, uv_piece.uv.1)
        } else {
            (uv_piece.uv.1, uv_piece.uv.0)
        };
        if (a.1 > point.1) != (b.1 > point.1) {
            let s = (point.1 - a.1) / (b.1 - a.1);
            let u_hit = a.0 + s * (b.0 - a.0);
            if u_hit > point.0 {
                crossings += 1;
            }
        }
        let _ = t;
    }
    crossings % 2 == 1
}

/// Keeps or drops one region group by probing the material side at the
/// outer cycle's first piece midpoint: both sides are classified against
/// the region's own operand (a real boundary has material on exactly one
/// side — hole openings and far-side cycles fail this and drop), then the
/// material side is classified against the other operand and the op table
/// decides.
#[allow(clippy::too_many_arguments)]
fn region_kept(
    op: BoolOp,
    own: &Body,
    other: &Body,
    side: Side,
    face: FaceId,
    group: &[Cycle],
    pieces: &[UvPiece],
    t: &Tolerances,
) -> Result<bool, BoolError> {
    let Some(outer) = group.first() else {
        return Ok(false);
    };
    let Some(&(piece, forward)) = outer.uses.first() else {
        return Ok(false);
    };
    let uv_piece = &pieces[piece];
    let geometry = own.face(face).map_err(|_| BoolError::Missing)?;
    let n_out = match &geometry.surface {
        Surface::Plane(s) => own.face_outward_normal(face, s.normal()),
        Surface::Cylinder(s) => own.face_outward_normal(face, s.x_dir().cross(&s.y_dir())),
        _ => return Err(BoolError::UnsupportedGeometry("non-analytic face".into())),
    };
    let split_piece_curve = uv_piece.curve.clone();
    let range = uv_piece.range;
    let mid = match &split_piece_curve {
        Curve3::Line(l) => l.point((range.0 + range.1) / 2.0),
        Curve3::Circle(c) => c.point((range.0 + range.1) / 2.0),
        Curve3::Spline(s) => s
            .point((range.0 + range.1) / 2.0)
            .map_err(|_| BoolError::Missing)?,
    };
    let _ = forward;
    let eps = 10.0 * t.linear;
    let outward = mid + eps * n_out;
    let inward = mid - eps * n_out;
    let solid = SolidId(0);
    let state = |body: &Body, p: Point3<f64>| -> Result<PointClass, BoolError> {
        classify_point(body, solid, p, t).map_err(|e| match e {
            ocad_topoalgo::ClassifyError::Unsupported => {
                BoolError::UnsupportedGeometry("classification".into())
            }
            ocad_topoalgo::ClassifyError::Missing => BoolError::Missing,
            ocad_topoalgo::ClassifyError::Undecidable => {
                BoolError::Undecidable("ray classification exhausted".into())
            }
        })
    };
    // Material side of the own operand: exactly one of the two offsets.
    let in_inward = state(own, inward)?;
    let in_outward = state(own, outward)?;
    let probe = match (in_inward, in_outward) {
        (PointClass::Inside, PointClass::Outside) => inward,
        (PointClass::Outside, PointClass::Inside) => outward,
        _ => return Ok(false),
    };
    match state(other, probe)? {
        PointClass::OnBoundary => Err(BoolError::DegenerateContact(
            "region material side on the other operand's boundary".into(),
        )),
        PointClass::Inside => {
            Ok(matches!(op, BoolOp::Common) || matches!(op, BoolOp::Cut) && side == Side::B)
        }
        PointClass::Outside => Ok(matches!(op, BoolOp::Fuse | BoolOp::Cut)),
    }
}

// ---------------------------------------------------------------------------
// Stage 4: rebuild
// ---------------------------------------------------------------------------

fn rebuild(
    a: &Body,
    b: &Body,
    split: &Split,
    regions: &[Region],
    t: &Tolerances,
) -> Result<Body, BoolError> {
    let mut builder = BodyBuilder::new();
    for point in &split.points {
        builder.add_vertex(*point);
    }
    let mut edge_ids: BTreeMap<usize, ocad_topo::EdgeId> = BTreeMap::new();
    let mut out_faces = Vec::new();
    for region in regions {
        let own = region.side.body(a, b);
        let geometry = own.face(region.face).map_err(|_| BoolError::Missing)?;
        let mut loops = Vec::new();
        for cycle in &region.cycles {
            let mut uses = Vec::new();
            for &(piece, forward) in &cycle.uses {
                let id = match edge_ids.get(&piece) {
                    Some(id) => *id,
                    None => {
                        let curve = split.piece_curve(piece).clone();
                        let range = split.piece_range(piece);
                        let (v0, v1) = if piece < split.sections.len() {
                            split.sections[piece].ends_v
                        } else {
                            split.edges[piece - split.sections.len()].ends
                        };
                        let id = builder
                            .add_edge(curve, range, VertexId(v0 as u32), VertexId(v1 as u32), t)
                            .map_err(|e| {
                                BoolError::InvalidResult(format!("piece edge rejected: {e}"))
                            })?;
                        edge_ids.insert(piece, id);
                        id
                    }
                };
                uses.push(EdgeUse { edge: id, forward });
            }
            loops.push(Loop { uses });
        }
        // Convention: loops counter-clockwise around the outward normal.
        // The walk produces material-CCW cycles in the uv frame; a face
        // with sense=false must flip them.
        if !geometry.sense {
            loops = loops
                .into_iter()
                .map(|mut loop_| {
                    loop_.uses = loop_
                        .uses
                        .iter()
                        .rev()
                        .map(|u| EdgeUse {
                            edge: u.edge,
                            forward: !u.forward,
                        })
                        .collect();
                    loop_
                })
                .collect();
        }
        let face = builder
            .add_face(geometry.surface.clone(), geometry.sense, loops.clone(), t)
            .map_err(|e| {
                let mut dump = String::new();
                for (loop_index, loop_) in loops.iter().enumerate() {
                    dump.push_str(&format!(" loop{loop_index}:"));
                    for use_ in &loop_.uses {
                        let piece = edge_ids
                            .iter()
                            .find(|(_, id)| **id == use_.edge)
                            .map(|(p, _)| *p);
                        dump.push_str(&format!(
                            " e{}{}:piece{:?}",
                            use_.edge.0,
                            if use_.forward { "+" } else { "-" },
                            piece
                        ));
                    }
                }
                BoolError::InvalidResult(format!(
                    "face {:?} side {:?} rejected: {e};{dump}",
                    region.face, region.side
                ))
            })?;
        out_faces.push(face);
    }
    let shell = builder
        .add_shell(
            out_faces
                .iter()
                .map(|f| ocad_topo::FaceUse {
                    face: *f,
                    forward: true,
                })
                .collect(),
            t,
        )
        .map_err(|e| BoolError::InvalidResult(format!("shell rejected: {e}")))?;
    builder
        .add_solid(shell)
        .map_err(|e| BoolError::InvalidResult(format!("solid rejected: {e}")))?;
    Ok(builder.build())
}

// ---------------------------------------------------------------------------
// Stage 5: validate
// ---------------------------------------------------------------------------

fn validate(body: &Body, t: &Tolerances) -> Result<(), BoolError> {
    let solid = SolidId(0);
    let faces = body.solid_faces(solid).map_err(|_| BoolError::Missing)?;
    if faces.is_empty() {
        return Err(BoolError::InvalidResult("empty result".into()));
    }
    // Every edge exactly once per direction: a closed, consistently
    // oriented shell.
    let mut uses: BTreeMap<ocad_topo::EdgeId, (usize, usize)> = BTreeMap::new();
    for face_use in faces {
        for use_ in body.topo().iter_face_edge_uses(face_use.face) {
            let entry = uses.entry(use_.edge).or_default();
            if use_.forward {
                entry.0 += 1;
            } else {
                entry.1 += 1;
            }
        }
    }
    for (edge, (forward, backward)) in &uses {
        if *forward != 1 || *backward != 1 {
            return Err(BoolError::InvalidResult(format!(
                "edge {edge:?} used {forward}+{backward} times, expected 1+1"
            )));
        }
    }
    let volume = ocad_topoalgo::solid_volume(body, solid, t).map_err(|e| match e {
        ocad_topoalgo::MeasureError::Unsupported => {
            BoolError::UnsupportedGeometry("volume of non-analytic face".into())
        }
        ocad_topoalgo::MeasureError::Missing => BoolError::Missing,
    })?;
    if volume <= t.linear {
        return Err(BoolError::InvalidResult(format!(
            "volume {volume} is not positive"
        )));
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// operand access helpers
// ---------------------------------------------------------------------------

fn faces_of(body: &Body) -> Vec<FaceId> {
    (0..body.topo().len_faces())
        .map(|i| FaceId(i as u32))
        .collect()
}

fn edges_of(body: &Body) -> Vec<ocad_topo::EdgeId> {
    (0..body.topo().len_edges())
        .map(|i| ocad_topo::EdgeId(i as u32))
        .collect()
}

fn vertices_of(body: &Body) -> Vec<VertexId> {
    (0..body.topo().len_vertices())
        .map(|i| VertexId(i as u32))
        .collect()
}

fn analytic_surface(body: &Body, face: FaceId) -> Result<ocad_geom::AnalyticSurface, BoolError> {
    body.face(face)
        .map_err(|_| BoolError::Missing)?
        .surface
        .analytic()
        .ok_or_else(|| BoolError::UnsupportedGeometry("spline face".into()))
}

fn edge_geometry(body: &Body, edge: ocad_topo::EdgeId) -> Result<EdgeGeometry, BoolError> {
    body.edge(edge).map_err(|_| BoolError::Missing).cloned()
}

fn vertex_point(body: &Body, vertex: VertexId) -> Result<Point3<f64>, BoolError> {
    body.point(vertex).map_err(|_| BoolError::Missing)
}

fn face_boxes_overlap(a: &Body, face_a: FaceId, b: &Body, face_b: FaceId, t: &Tolerances) -> bool {
    let (Some(ba), Some(bb)) = (face_bounds(a, face_a, t), face_bounds(b, face_b, t)) else {
        return false;
    };
    overlaps(&ba, &bb, t)
}

fn edge_face_boxes_overlap(
    own: &Body,
    edge: ocad_topo::EdgeId,
    other: &Body,
    face: FaceId,
    t: &Tolerances,
) -> bool {
    let Some(be) = edge_bounds(own, edge, t) else {
        return false;
    };
    let Some(bf) = face_bounds(other, face, t) else {
        return false;
    };
    overlaps(&be, &bf, t)
}

fn overlaps(
    x: &(Point3<f64>, Point3<f64>),
    y: &(Point3<f64>, Point3<f64>),
    t: &Tolerances,
) -> bool {
    x.0.x <= y.1.x + t.linear
        && y.0.x <= x.1.x + t.linear
        && x.0.y <= y.1.y + t.linear
        && y.0.y <= x.1.y + t.linear
        && x.0.z <= y.1.z + t.linear
        && y.0.z <= x.1.z + t.linear
}

/// Conservative world bounds of a face: its edges' sample points.
fn face_bounds(body: &Body, face: FaceId, _t: &Tolerances) -> Option<(Point3<f64>, Point3<f64>)> {
    let mut min = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut max = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for uses in body.topo().face_loops(face)? {
        for use_ in &uses.uses {
            let geometry = body.edge(use_.edge).ok()?;
            for s in [0.0, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.0] {
                let param = geometry.range.0 + s * (geometry.range.1 - geometry.range.0);
                let p = geometry.curve.point(param).ok()?;
                min = min.inf(&p);
                max = max.sup(&p);
            }
        }
    }
    Some((min, max))
}

/// Conservative world bounds of an edge (9 samples).
fn edge_bounds(
    body: &Body,
    edge: ocad_topo::EdgeId,
    _t: &Tolerances,
) -> Option<(Point3<f64>, Point3<f64>)> {
    let geometry = body.edge(edge).ok()?;
    let mut min = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut max = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for s in [0.0, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.0] {
        let param = geometry.range.0 + s * (geometry.range.1 - geometry.range.0);
        let p = geometry.curve.point(param).ok()?;
        min = min.inf(&p);
        max = max.sup(&p);
    }
    Some((min, max))
}

/// Temporary diagnostics for the WP0.5 bring-up (removed with the scaffolding).
pub fn boolean_debug_sections(a: &Body, b: &Body, t: &Tolerances) -> String {
    // Recompute the section curves exactly as stage 1 does, then report
    // breaks and per-interval containment results.
    let mut out = String::new();
    let mut section_data: Vec<SectionData> = Vec::new();
    for face_a in faces_of(a) {
        for face_b in faces_of(b) {
            if !face_boxes_overlap(a, face_a, b, face_b, t) {
                continue;
            }
            let (Ok(sa), Ok(sb)) = (analytic_surface(a, face_a), analytic_surface(b, face_b))
            else {
                continue;
            };
            if let Ok(ocad_geomalgo::SurfacePairResult::Curves(curves)) =
                ocad_geomalgo::intersect_analytic(&sa, &sb, t)
            {
                for curve in curves {
                    if let Some(existing) = section_data.iter_mut().find(|s| s.curve == curve) {
                        for pair in [(Side::A, face_a), (Side::B, face_b)] {
                            if !existing.faces.contains(&pair) {
                                existing.faces.push(pair);
                            }
                        }
                    } else {
                        section_data.push(SectionData {
                            curve,
                            faces: vec![(Side::A, face_a), (Side::B, face_b)],
                        });
                    }
                }
            }
        }
    }
    for (index, section) in section_data.iter().enumerate() {
        match section_boundary_breaks(section, a, b, t) {
            Ok(breaks) => {
                out.push_str(&format!(
                    "section {index}: faces {:?} breaks {breaks:?}\n",
                    section.faces
                ));
                match trim_section(section, &breaks, a, b, t) {
                    Ok(pieces) => {
                        for p in &pieces {
                            out.push_str(&format!(
                                "  piece range ({:.4},{:.4}) ends ({:.2},{:.2},{:.2})|({:.2},{:.2},{:.2})\n",
                                p.range.0,
                                p.range.1,
                                p.ends.0.coords.x,
                                p.ends.0.coords.y,
                                p.ends.0.coords.z,
                                p.ends.1.coords.x,
                                p.ends.1.coords.y,
                                p.ends.1.coords.z
                            ));
                        }
                    }
                    Err(e) => out.push_str(&format!("  trim error {e}\n")),
                }
            }
            Err(e) => out.push_str(&format!("section {index}: error {e}\n")),
        }
    }
    out
}

pub fn boolean_debug_split_state(a: &Body, b: &Body, t: &Tolerances) -> String {
    match intersect_and_split(a, b, t) {
        Ok(split) => {
            let mut out = format!(
                "pool {} sections {} pieces {} edge_pieces {} trace:\n{}",
                split.points.len(),
                split.section_curves.len(),
                split.sections.len(),
                split.edges.len(),
                split.trace
            );
            for (index, piece) in split.sections.iter().enumerate() {
                out.push_str(&format!(
                    " | section piece {} curve {} range ({:.4},{:.4}) faces {:?}",
                    index, piece.section, piece.range.0, piece.range.1, piece.faces
                ));
            }
            for (index, piece) in split.edges.iter().enumerate() {
                if piece.side == Side::B {
                    out.push_str(&format!(
                        " | B piece {} edge {:?} range ({:.3},{:.3})",
                        split.sections.len() + index,
                        piece.edge.0,
                        piece.range.0,
                        piece.range.1
                    ));
                }
            }
            out
        }
        Err(e) => format!("split error: {e}"),
    }
}
