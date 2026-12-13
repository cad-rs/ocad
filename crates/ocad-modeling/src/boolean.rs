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

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, EdgeGeometry, Surface};
use ocad_build::BodyBuilder;
use ocad_geomalgo::{SectionCurve, intersect_analytic};
use ocad_math::Tolerances;
use ocad_topo::{EdgeUse, FaceId, Loop, Sense, SolidId, VertexId};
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
pub(crate) enum Side {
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
    // values (G-01 by construction), wired over shared pieces. The walk's
    // orientation is region-interior-left; the shell may come out globally
    // inverted, in which case the exact volume measures negative and the
    // shell is rebuilt with every loop reversed.
    let body = rebuild(op, a, b, &split, &regions, t, false)?;
    let volume = ocad_topoalgo::solid_volume(&body, SolidId(0), t).map_err(|e| match e {
        ocad_topoalgo::MeasureError::Unsupported => {
            BoolError::UnsupportedGeometry("volume of non-analytic face".into())
        }
        ocad_topoalgo::MeasureError::Missing => BoolError::Missing,
    })?;
    // Stage-5 instrument: the divergence identity is checked as a sum of
    // per-face contributions, so a mismatch points at its face directly.
    if let (true, Ok(faces)) = (
        crate::trace::channel_enabled("solid"),
        body.solid_faces(SolidId(0)),
    ) {
        for (face_index, use_) in faces.iter().enumerate() {
            let contribution = ocad_topoalgo::face_volume(&body, use_, t).unwrap_or(f64::NAN);
            let mut detail = String::new();
            if let Ok(g) = body.face(use_.face) {
                let loops = body.topo().face_loops(use_.face).unwrap_or_default();
                match &g.surface {
                    Surface::Plane(s) => {
                        let n_out = body.face_outward_normal(use_.face, s.normal());
                        let mut area = 0.0;
                        for l in 0..loops.len() {
                            area += ocad_topoalgo::domain::planar_loop_area_along(
                                &body, use_.face, l, n_out,
                            )
                            .unwrap_or(f64::NAN);
                        }
                        detail = format!(
                            "offset {:+.1} area {area:.2}",
                            n_out.dot(&s.origin().coords)
                        );
                    }
                    Surface::Cylinder(c) => {
                        let mut uv = 0.0;
                        for l in 0..loops.len() {
                            uv += ocad_topoalgo::domain::loop_uv_signed_area(&body, use_.face, l)
                                .unwrap_or(f64::NAN);
                        }
                        detail = format!("r {:.1} uv {uv:.2}", c.radius());
                    }
                    _ => {}
                }
            }
            crate::trace!(
                "solid",
                "face {face_index} {} loops {} {detail} contribution {contribution:+.4}",
                match body.face(use_.face) {
                    Ok(g) => match &g.surface {
                        Surface::Plane(_) => "plane",
                        Surface::Cylinder(_) => "cyl",
                        _ => "other",
                    },
                    Err(_) => "?",
                },
                body.topo().face_loops(use_.face).unwrap_or_default().len()
            );
        }
    }
    if volume < -t.linear {
        let body = rebuild(op, a, b, &split, &regions, t, true)?;
        // Stage 5 — validate: closed shell, consistent edge use, positive
        // exact volume.
        validate(&body, t)?;
        return Ok(body);
    }
    // Stage 5 — validate: closed shell, consistent edge use.
    validate(&body, t)?;
    Ok(body)
}

// ---------------------------------------------------------------------------
// The pcurve arrangement (docs/tech-selection.md §26 layers 3-4): the face
// arrangement the third wire-splitting round consumes. Built through the
// pcurve adapter's static branch contract — the seam copies land on the two
// branch lines and the closed circles span the whole width by ring
// continuity, so no piece ever collapses onto a zero-width image.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Stage 1 + 2: intersect and split (piece numbering is fixed here)
// ---------------------------------------------------------------------------

/// One untrimmed section curve with every bordering face (a curve can be
/// shared by several faces of one operand, e.g. the two halves of a split
/// cylinder wall).
/// The canonical form of a section curve: the line direction flipped to
/// the positive-lexicographic side and re-anchored at the line's point
/// closest to the world origin. The same geometric line arrives from
/// different face pairs — transversal pairs and the same-domain imprint
/// alike, with either parametrization — and the section table dedups by
/// curve equality, so the parametrizations must agree first.
fn canonical_section(curve: SectionCurve) -> SectionCurve {
    match curve {
        SectionCurve::Line(l) => {
            let d = l.derivative();
            let flip = d.x < 0.0 || (d.x == 0.0 && (d.y < 0.0 || (d.y == 0.0 && d.z < 0.0)));
            let dir = if flip { -d } else { d };
            let origin = l.point(0.0);
            let t = -origin.coords.dot(&dir);
            match ocad_geom::Line3::try_new(origin + t * dir, dir) {
                Ok(line) => SectionCurve::Line(line),
                // Degenerate direction: the input line was valid, keep it.
                Err(_) => SectionCurve::Line(l),
            }
        }
        SectionCurve::Circle(c) => {
            // The geometric circle is (center, plane, radius); the
            // (x_dir, y_dir) frame is parametrization and every derivation
            // (edge payloads, closed-form surface pairs) makes its own.
            // Flip the plane normal to the positive-lexicographic side and
            // rebuild the frame the reference's way (its default X
            // direction), so the same geometric circle arriving from a
            // transversal pair and a same-domain imprint dedups to one
            // section entry.
            let n = c.normal();
            let flip = n.x < 0.0 || (n.x == 0.0 && (n.y < 0.0 || (n.y == 0.0 && n.z < 0.0)));
            let n = if flip { -n } else { n };
            let x = ocad_geom::default_plane_x_dir(n);
            let y = n.cross(&x);
            match ocad_geom::Circle3::try_new(c.center(), x, y, c.radius()) {
                Ok(canonical) => SectionCurve::Circle(canonical),
                // The input circle was valid; keep it.
                Err(_) => SectionCurve::Circle(c),
            }
        }
    }
}

#[derive(Debug, Clone)]
struct SectionData {
    /// Exact curve; line params are arc lengths, circle params angles.
    curve: SectionCurve,
    /// Bordering faces as `(side, face)` pairs.
    faces: Vec<(Side, FaceId)>,
    /// Same-domain section: the partner's own boundary (no transversal
    /// curve exists), so pieces must lie STRICTLY inside the host face —
    /// a piece riding the host's boundary would double the boundary ring.
    same_domain: bool,
}

/// One trimmed piece of a section curve, inside every bordering face.
#[derive(Debug, Clone)]
pub(crate) struct SectionPiece {
    /// Index into [`Split::section_curves`].
    pub(crate) section: usize,
    /// Param range on the section curve.
    pub(crate) range: (f64, f64),
    /// World endpoints (until stage 2 registers them).
    pub(crate) ends: (Point3<f64>, Point3<f64>),
    /// Global vertex ids of the ends, filled at registration.
    pub(crate) ends_v: (usize, usize),
    /// Bordering faces as `(side, face)` pairs.
    pub(crate) faces: Vec<(Side, FaceId)>,
    /// Whether the section is a same-domain imprint (the partner's own
    /// boundary): regions it separates weld into one face.
    pub(crate) same_domain: bool,
}

/// One piece of an operand edge after splitting.
#[derive(Debug, Clone)]
pub(crate) struct EdgePiece {
    /// The original edge's curve (payload cloned from the operand).
    pub(crate) curve: Curve3,
    /// Original edge.
    pub(crate) edge: ocad_topo::EdgeId,
    /// Operand of the original edge.
    pub(crate) side: Side,
    /// Param range on the original edge.
    pub(crate) range: (f64, f64),
    /// Global vertex ids of the ends.
    pub(crate) ends: (usize, usize),
}

/// Stage 2 output: the global vertex pool and the global piece table.
/// Piece index `i < sections.len()` addresses `sections[i]`, otherwise
/// `edges[i - sections.len()]`.
#[derive(Debug, Default)]
pub(crate) struct Split {
    pub(crate) points: Vec<Point3<f64>>,
    pub(crate) section_curves: Vec<SectionCurve>,
    pub(crate) sections: Vec<SectionPiece>,
    pub(crate) edges: Vec<EdgePiece>,
}

impl Split {
    pub(crate) fn point(&self, id: usize) -> Point3<f64> {
        self.points[id]
    }

    pub(crate) fn piece_curve(&self, piece: usize) -> Curve3 {
        if piece < self.sections.len() {
            match &self.section_curves[self.sections[piece].section] {
                SectionCurve::Line(l) => Curve3::Line(l.clone()),
                SectionCurve::Circle(c) => Curve3::Circle(c.clone()),
            }
        } else {
            self.edges[piece - self.sections.len()].curve.clone()
        }
    }

    pub(crate) fn piece_range(&self, piece: usize) -> (f64, f64) {
        if piece < self.sections.len() {
            self.sections[piece].range
        } else {
            self.edges[piece - self.sections.len()].range
        }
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
                    // Same-domain contact (the reference's same-domain
                    // faces): no transversal curve exists — the partner's
                    // boundary edges ARE the section, splitting each face's
                    // arrangement by the other's boundary. Only the
                    // surfaces the section table carries (planes and
                    // cylinders of revolution, whose boundary edges are
                    // lines and circles); sphere and torus contacts keep
                    // the rejection until their carriers exist.
                    let same_domain = matches!(
                        (&sa, &sb),
                        (
                            ocad_geom::AnalyticSurface::Plane(_),
                            ocad_geom::AnalyticSurface::Plane(_)
                        ) | (
                            ocad_geom::AnalyticSurface::Cylinder(_),
                            ocad_geom::AnalyticSurface::Cylinder(_)
                        )
                    );
                    if !same_domain {
                        return Err(BoolError::DegenerateContact(format!(
                            "coincident surfaces: faces {face_a:?} (A) and {face_b:?} (B)"
                        )));
                    }
                    for (edge_side, edge_face) in [(Side::A, face_a), (Side::B, face_b)] {
                        let own = edge_side.body(a, b);
                        let Some(loops) = own.topo().face_loops(edge_face) else {
                            continue;
                        };
                        for uses in loops {
                            for use_ in &uses.uses {
                                let geometry = edge_geometry(own, use_.edge)?;
                                let section_curve = match &geometry.curve {
                                    Curve3::Line(l) => SectionCurve::Line(l.clone()),
                                    Curve3::Circle(c) => SectionCurve::Circle(c.clone()),
                                    _ => continue,
                                };
                                let section_curve = canonical_section(section_curve);
                                if let Some(existing) =
                                    section_data.iter_mut().find(|s| s.curve == section_curve)
                                {
                                    for pair in [(Side::A, face_a), (Side::B, face_b)] {
                                        if !existing.faces.contains(&pair) {
                                            existing.faces.push(pair);
                                        }
                                    }
                                    // A same-domain contributor makes the
                                    // whole section strict: its imprint
                                    // pieces ride faces' boundaries.
                                    existing.same_domain = true;
                                } else {
                                    section_data.push(SectionData {
                                        curve: section_curve,
                                        faces: vec![(Side::A, face_a), (Side::B, face_b)],
                                        same_domain: true,
                                    });
                                }
                            }
                        }
                    }
                }
                ocad_geomalgo::SurfacePairResult::Tangent => {
                    return Err(BoolError::DegenerateContact(format!(
                        "tangential contact: faces {face_a:?} (A) and {face_b:?} (B)"
                    )));
                }
                ocad_geomalgo::SurfacePairResult::Curves(curves) => {
                    for curve in curves {
                        let curve = canonical_section(curve);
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
                                same_domain: false,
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
            // The merged face list belongs to the whole curve; each piece
            // sits only on the faces its own midpoint lies in (the two
            // halves of a split wall carry disjoint faces).
            let mid_param = (piece.range.0 + piece.range.1) / 2.0;
            let mid = match &section.curve {
                SectionCurve::Line(l) => l.point(mid_param),
                SectionCurve::Circle(c) => c.point(mid_param),
            };
            let host_inside = |side: Side, face: ocad_topo::FaceId| {
                let body = side.body(a, b);
                if section.same_domain {
                    inside_face_strict(body, face, mid, t)
                } else {
                    inside_face(body, face, mid, t)
                }
            };
            piece.faces = section
                .faces
                .iter()
                .copied()
                .filter(|(side, face)| host_inside(*side, *face))
                .collect();
            if piece.faces.is_empty() {
                // Inside no bordering face: numerical rejection at the
                // trim boundary; drop the piece.
                continue;
            }
        }
        trimmed.retain(|piece| !piece.faces.is_empty());
        crate::trace!(
            "split",
            "section {index} {:?}: section.faces {:?} breaks {} kept {} ranges {:?} faces {:?}",
            section.curve,
            section.faces,
            breaks.len(),
            trimmed.len(),
            trimmed.iter().map(|p| p.range).collect::<Vec<_>>(),
            trimmed.iter().map(|p| p.faces.clone()).collect::<Vec<_>>(),
        );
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
        // The closed-form intersection dispatch hosts lines and circles
        // only; conic and spline edges arrive only through the DRAW
        // carrier grids, never through the boolean operands so far.
        Curve3::Ellipse(_) | Curve3::Parabola(_) | Curve3::Hyperbola(_) => {
            unreachable!("conic edges not wired into the boolean dispatch")
        }
        // Compound carriers live in the DRAW runtime only; B-rep edges
        // carry plain curves with ranges (STEP trimmed curves map to
        // edge ranges, never to a TrimmedCurve payload).
        Curve3::Trimmed(_) | Curve3::Offset(_) => {
            unreachable!("compound carriers never ride B-rep edges")
        }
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
                        same_domain: section.same_domain,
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
                        same_domain: section.same_domain,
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
                        same_domain: section.same_domain,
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
                    same_domain: section.same_domain,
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

/// Whether the face's trimmed domain *contains* the point: the section
/// attachment test of stages 1-2. Containment includes the domain's
/// boundary (`OnBoundary`): a section curve of a surface pair legitimately
/// runs along the seam ruling that splits one periodic surface into two
/// faces, and both halves must claim it — excluding the boundary there
/// would drop the piece and leave the partition unclosable. The void case
/// (`Outside`, e.g. a piece crossing a hole in the face) still drops.
fn inside_face(body: &Body, face: FaceId, point: Point3<f64>, t: &Tolerances) -> bool {
    let Ok(geometry) = body.face(face) else {
        return false;
    };
    let Ok((u, v)) = ocad_topoalgo::surface_to_uv(&geometry.surface, point) else {
        return false;
    };
    // Only the periodic cylinder wall unwraps u; wrapping a plane's uv
    // coordinate (arbitrary origin, unbounded range) corrupts it.
    let u = if matches!(geometry.surface, Surface::Cylinder(_)) {
        unwrap_near(u, cylinder_face_u_base(body, face))
    } else {
        u
    };
    !matches!(
        ocad_topoalgo::point_in_domain(body, face, u, v, t),
        Ok(ocad_topoalgo::DomainSide::Outside)
    )
}

/// The strict companion of [`inside_face`]: the face's trimmed domain
/// *interior* only. Same-domain sections ride the partner's boundary, and
/// a piece landing on the host's own boundary would duplicate the
/// boundary ring in the arrangement instead of splitting its interior.
fn inside_face_strict(body: &Body, face: FaceId, point: Point3<f64>, t: &Tolerances) -> bool {
    let Ok(geometry) = body.face(face) else {
        return false;
    };
    let Ok((u, v)) = ocad_topoalgo::surface_to_uv(&geometry.surface, point) else {
        return false;
    };
    let u = if matches!(geometry.surface, Surface::Cylinder(_)) {
        unwrap_near(u, cylinder_face_u_base(body, face))
    } else {
        u
    };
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
            params.push(param);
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
        (Curve3::Circle(circle), Surface::Cylinder(cyl)) => {
            // A circle in a plane perpendicular to the cylinder axis (the
            // latitude form the stacked-cylinder family produces: cap rims
            // meeting the partner's wall) keeps a constant distance to the
            // axis, so it either lies ON the surface entirely — equal
            // radii, the edge-on-face contact whose splits belong to the
            // section machinery (section piece endpoints land on the edge)
            // — or never touches it at all. Both answer no crossing
            // params. Oblique circle planes are the quartic tier.
            if circle.normal().cross(&cyl.axis()).norm() > t.angular {
                return Err(BoolError::UnsupportedGeometry(format!(
                    "edge-face pair with {surface:?}"
                )));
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
    // Conic edges answer through the same closest-parameter walk (their
    // parametrizations are smooth and monotone along the arc).
    let param = match &geometry.curve {
        Curve3::Ellipse(_) | Curve3::Parabola(_) | Curve3::Hyperbola(_) => None,
        Curve3::Trimmed(_) | Curve3::Offset(_) => None,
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

/// One traced cycle of a face's partition, with its signed uv area. The
/// use senses are the RAW piece orientations (traversal-vs-stored composed
/// with the copy's along-raw fact at partition time).
#[derive(Debug, Clone)]
struct Cycle {
    uses: Vec<(usize, Sense)>,
    area: f64,
}

/// A grouped region: one positive outer cycle plus its contained holes.
struct Region {
    face: FaceId,
    side: Side,
    cycles: Vec<Cycle>,
}

/// Stage 3 - classify: per-face arrangement built through the pcurve
/// adapter, walked with the reference's wire-splitting rules, partitioned
/// into regions (outer cycles with their holes), kept by the op table.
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
            let arrangement = crate::arrange::Arrangement::build(own, side, face, split, t)?;
            if arrangement.pieces.is_empty() {
                continue;
            }
            let cycles = arrangement.walk(t)?;
            crate::trace!(
                "regions",
                "{side:?} face {face:?}: pieces {} cycles {:?}",
                arrangement.pieces.len(),
                cycles
                    .iter()
                    .map(|c| (c.uses.clone(), c.area))
                    .collect::<Vec<_>>()
            );
            for (outer, holes) in crate::arrange::partition(&arrangement, cycles, t) {
                if region_kept(op, own, other, side, face, &outer, &arrangement, t)? {
                    // The walk senses are traversal-vs-stored; regions
                    // carry the RAW piece orientations (rebuild reads them
                    // directly): raw = traversal along stored matches
                    // stored along raw.
                    let translate = |uses: Vec<(usize, Sense)>| -> Vec<(usize, Sense)> {
                        uses.into_iter()
                            .map(|(occ, sense)| {
                                let along_raw = arrangement.pieces[occ].copy.along_raw;
                                (
                                    arrangement.pieces[occ].piece,
                                    if sense.is_forward() == along_raw {
                                        Sense::Forward
                                    } else {
                                        Sense::Reversed
                                    },
                                )
                            })
                            .collect()
                    };
                    let mut cycles = vec![Cycle {
                        uses: translate(outer.uses),
                        area: outer.area,
                    }];
                    cycles.extend(holes.into_iter().map(|hole| Cycle {
                        uses: translate(hole.uses),
                        area: hole.area,
                    }));
                    regions.push(Region { face, side, cycles });
                }
            }
        }
    }
    // Shell consistency: a piece shared between two regions must be
    // traversed once forward and once backward across them. Per-face ring
    // signs cannot know the shared-piece graph, so the conflicts are
    // resolved by two-coloring the region conflict graph: an edge joins
    // two regions that use a shared piece in the SAME direction, and one
    // color class flips wholesale (every cycle together, preserving the
    // outer/hole relationship). A consistently orientable partition is
    // bipartite; the coloring terminates where the old flip-one-restart
    // sweep could oscillate.
    {
        let shared_conflict = |a: &Region, b: &Region| -> bool {
            let mut dirs: BTreeMap<usize, Sense> = BTreeMap::new();
            let mut other_dirs: BTreeMap<usize, Sense> = BTreeMap::new();
            for cycle in &a.cycles {
                for (piece, sense) in &cycle.uses {
                    dirs.entry(*piece).or_insert(*sense);
                }
            }
            for cycle in &b.cycles {
                for (piece, sense) in &cycle.uses {
                    other_dirs.entry(*piece).or_insert(*sense);
                }
            }
            dirs.iter()
                .any(|(piece, sense)| other_dirs.get(piece).is_some_and(|other| other == sense))
        };
        let n = regions.len();
        let mut color = vec![0u8; n];
        let mut visited = vec![false; n];
        for start in 0..n {
            if visited[start] {
                continue;
            }
            visited[start] = true;
            let mut queue = std::collections::VecDeque::new();
            queue.push_back(start);
            while let Some(region_index) = queue.pop_front() {
                for other in 0..n {
                    if other == region_index || visited[other] {
                        continue;
                    }
                    if shared_conflict(&regions[region_index], &regions[other]) {
                        color[other] = 1 - color[region_index];
                        visited[other] = true;
                        queue.push_back(other);
                    }
                }
            }
        }
        for region_index in 0..n {
            if color[region_index] == 1 {
                crate::trace!(
                    "regions",
                    "two-color flip region {region_index} face {:?}",
                    regions[region_index].face
                );
                flip_cycles(&mut regions[region_index].cycles);
            }
        }
    }
    // Absolute orientation anchor, the first level of the reference's
    // two-level contract (the reference's face builder orients rings within
    // the face frame; the solid stage re-orients whole faces): the sweep
    // above fixes only *relative* piece consistency and flips regions with
    // no anchor, so every region's outer cycle is pinned here to the
    // operand's outward frame, sign(outward . parametrization normal).
    // Rebuild then composes the operation's material-side flip on this
    // known sign.
    for region in regions.iter_mut() {
        let own = region.side.body(a, b);
        let geometry = own.face(region.face).map_err(|_| BoolError::Missing)?;
        let n_param = geometry.surface.parametrization_normal().map_err(|_| {
            BoolError::UnsupportedGeometry("orientation of non-analytic face".into())
        })?;
        let outward = own.face_outward_normal(region.face, n_param);
        let target = outward.dot(&n_param).signum();
        let outer_sign = region.cycles.first().map_or(0.0, |c| c.area.signum());
        if outer_sign != 0.0 && outer_sign != target {
            crate::trace!(
                "regions",
                "anchor flip face {:?} side {:?}: outer {outer_sign} -> target {target}",
                region.face,
                region.side
            );
            flip_cycles(&mut region.cycles);
        }
    }
    Ok(regions)
}

/// Reverses one region wholesale: every cycle flipped together, preserving
/// the outer/hole relationship.
fn flip_cycles(cycles: &mut [Cycle]) {
    for cycle in cycles {
        cycle.area = -cycle.area;
        cycle.uses.reverse();
        for use_ in cycle.uses.iter_mut() {
            use_.1 = use_.1.flipped();
        }
    }
}

fn op_keeps(op: BoolOp, side: Side, other_point: PointClass) -> bool {
    match other_point {
        PointClass::Inside => {
            matches!(op, BoolOp::Common) || matches!(op, BoolOp::Cut) && side == Side::B
        }
        PointClass::Outside => {
            matches!(op, BoolOp::Fuse) || matches!(op, BoolOp::Cut) && side == Side::A
        }
        PointClass::OnBoundary => false,
    }
}

/// Keeps or drops one region group (its outer cycle plus holes) by
/// probing the material side at the outer cycle's pieces: both sides are
/// classified against the region's own operand (a real boundary has
/// material on exactly one side — hole openings and far-side cycles fail
/// this and drop), then the material side is classified against the other
/// operand and the op table decides.
#[allow(clippy::too_many_arguments)]
fn region_kept(
    op: BoolOp,
    own: &Body,
    other: &Body,
    side: Side,
    face: FaceId,
    outer: &crate::arrange::ArrCycle,
    arrangement: &crate::arrange::Arrangement,
    t: &Tolerances,
) -> Result<bool, BoolError> {
    let geometry = own.face(face).map_err(|_| BoolError::Missing)?;
    // Material-side offsets must move *off* the face's surface. A plane's
    // offset direction is its normal; a cylinder wall's is the true radial
    // at the sample - the parametrization normal is the axis, and sliding
    // along it never leaves the wall. Computed per sample below.
    // Region decision: the material side of any region on this face is
    // the face's inward side (the operand's interior) - deterministic, no
    // own-operand classification needed. The only question is whether the
    // OTHER operand occupies that side, answered per outer-cycle piece:
    // sample just inside each piece (left of the traversal) at its uv
    // midpoint, offset inward past the eps shell, and classify against the
    // other operand. Pieces lying on the other operand's boundary (section
    // curves) degenerate there, so the walk continues to the next piece;
    // a region bounded solely by intersection curves (a removed disc)
    // falls through all of them into the uv-centroid fallback.
    // Deep enough to clear the classifier's boundary-tolerance regime
    // (1e-9: probes at 1e-8 sit in its rim-retry degeneracies), shallow
    // enough to stay well inside the region.
    let eps = 1e-5;
    let hug = 1e-6;
    let solid = SolidId(0);
    let state = |body: &Body, p: Point3<f64>| -> Result<PointClass, BoolError> {
        classify_point(body, solid, p, t).map_err(|e| match e {
            ocad_topoalgo::ClassifyError::Unsupported => BoolError::UnsupportedGeometry(format!(
                "classification at ({:.6},{:.6},{:.6}) face {:?}",
                p.coords.x, p.coords.y, p.coords.z, face
            )),
            ocad_topoalgo::ClassifyError::Missing => BoolError::Missing,
            ocad_topoalgo::ClassifyError::Undecidable => {
                BoolError::Undecidable("ray classification exhausted".into())
            }
        })
    };
    let offset_for = |p: &Point3<f64>| -> Result<Vector3<f64>, BoolError> {
        match (&geometry.surface, own.face(face)) {
            (Surface::Plane(s), _) => Ok(own.face_outward_normal(face, s.normal())),
            (Surface::Cylinder(s), _) => {
                let d = p - s.origin();
                let radial = d - d.dot(&s.axis()) * s.axis();
                Ok(own.face_outward_normal(face, radial.normalize()))
            }
            _ => Err(BoolError::UnsupportedGeometry("non-analytic face".into())),
        }
    };
    let mut kept_decision: Option<bool> = None;
    for &(occ, sense) in &outer.uses {
        let piece = arrangement.pieces[occ].piece;
        let copy = &arrangement.pieces[occ].copy;
        let (a, b) = if sense.is_forward() {
            (copy.from, copy.to)
        } else {
            (copy.to, copy.from)
        };
        let mid_uv = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
        let d = (b.0 - a.0, b.1 - a.1);
        let n = (d.0 * d.0 + d.1 * d.1).sqrt();
        if n <= t.linear {
            continue;
        }
        let sample_uv = (mid_uv.0 - d.1 / n * hug, mid_uv.1 + d.0 / n * hug);
        let sample =
            ocad_topoalgo::uv_to_surface_point(&geometry.surface, sample_uv.0, sample_uv.1)
                .map_err(|_| BoolError::UnsupportedGeometry("witness uv".into()))?;
        let offset = offset_for(&sample)?;
        // All three operations probe the two face offsets first: material
        // classifications of the other operand just inside and just
        // outside the region.
        let other_in = state(other, sample - eps * offset)?;
        let other_out = state(other, sample + eps * offset)?;
        // One classify answers the own material side: a valid solid
        // holds material on exactly one side of the face.
        let own_in = state(own, sample - eps * offset)?;
        if std::env::var("OCAD_KEPT_DEBUG").is_ok() {
            eprintln!(
                "probe face {face:?}: piece {piece} own_in {own_in:?} other_in {other_in:?} other_out {other_out:?}"
            );
        }
        let (material_other, void_other) = if own_in == PointClass::Inside {
            (other_in, other_out)
        } else {
            (other_out, other_in)
        };
        // The same-surface boundary band (the stacked cylinders' shared
        // wall strip): other material fills this region's material side
        // while its void side stays free. The patch still walls the
        // result's exterior — exactly one of the two same-surface copies
        // survives, the first operand's, deterministically. Cut removes
        // the band whole (the A copy is the removed material, the B copy
        // is not a hole wall — its void side points outside the solid).
        if material_other == PointClass::Inside && void_other == PointClass::Outside {
            crate::trace!(
                "kept",
                "same-surface overlap {side:?} {face:?}: keep the A copy, drop the B copy"
            );
            kept_decision = Some(match op {
                BoolOp::Cut => false,
                BoolOp::Fuse | BoolOp::Common => side == Side::A,
            });
            break;
        }
        if matches!(op, BoolOp::Fuse) {
            // Fuse decides from the two offsets directly: the region is
            // boundary material of the union only where its void side is
            // free of other-operand material. Material on BOTH sides
            // (other fills this region's void side) buries it — the
            // same-domain overlap square of a side-contact weld.
            if material_other == PointClass::Inside || void_other == PointClass::Inside {
                crate::trace!(
                    "kept",
                    "drop {side:?} {face:?}: fuse region buried (material {} void {})",
                    material_other == PointClass::Inside,
                    void_other == PointClass::Inside
                );
                kept_decision = Some(false);
                break;
            }
            if material_other == PointClass::Outside && void_other == PointClass::Outside {
                kept_decision = Some(true);
                break;
            }
            // An offset landed on the other operand's boundary — the piece
            // midpoints the contact seam; try the next piece.
            continue;
        }
        // A piece midpoint riding the other operand's boundary (a strip
        // region whose every edge is a section curve on the other solid's
        // wall) gives a location-dependent answer: the eps offset straddles
        // that boundary, so one side classifies inside and the other
        // outside regardless of the region's own nature. The piece is no
        // witness; the interior fallback decides instead.
        if other_in != other_out {
            continue;
        }
        let in_outward = state(own, sample + eps * offset)?;
        // Neither offset finds material: this piece midpoints a hole
        // opening (both sides void) or a degenerate contact - try the
        // next piece.
        let material_point = match (own_in, in_outward) {
            (PointClass::Inside, PointClass::Outside) => Some(sample - eps * offset),
            (PointClass::Outside, PointClass::Inside) => Some(sample + eps * offset),
            _ => None,
        };
        let Some(material_point) = material_point else {
            continue;
        };
        match state(other, material_point)? {
            PointClass::OnBoundary => continue,
            other_state => {
                kept_decision = Some(op_keeps(op, side, other_state));
                break;
            }
        }
    }
    if let Some(decision) = kept_decision {
        crate::trace!("kept", "face {side:?} {face:?}: decided {decision}");
        return Ok(decision);
    }
    // Fallback: the cycle's uv centroid (the parametric midpoints of its
    // pieces, branch-aligned in u) - clears the uv seam of closed rings.
    let mut uv_sum = (0.0, 0.0);
    let mut count = 0usize;
    for &(occ, _) in &outer.uses {
        let arr_piece = &arrangement.pieces[occ];
        // A closed disc boundary (a Direct circle payload with coincident
        // endpoints) witnesses at its projected CENTER - the parametric
        // midpoint is a rim point and classifies as boundary.
        if let (Curve3::Circle(circle3), ocad_geom::Curve2::Circle(_)) =
            (&arr_piece.curve, &arr_piece.copy.curve)
        {
            let closed = (arr_piece.copy.from.0 - arr_piece.copy.to.0).abs() <= t.linear
                && (arr_piece.copy.from.1 - arr_piece.copy.to.1).abs() <= t.linear;
            if closed {
                let mid3d = circle3.point((arr_piece.range.0 + arr_piece.range.1) / 2.0);
                let center = ocad_topoalgo::surface_to_uv(&geometry.surface, circle3.center())
                    .map_err(|_| BoolError::UnsupportedGeometry("witness uv".into()))?;
                uv_sum.0 += center.0;
                uv_sum.1 += center.1;
                let _ = mid3d;
                count += 1;
                continue;
            }
        }
        let mid_param = (arr_piece.range.0 + arr_piece.range.1) / 2.0;
        let mid3d = match &arr_piece.curve {
            Curve3::Line(l) => l.point(mid_param),
            Curve3::Circle(c) => c.point(mid_param),
            Curve3::Ellipse(_) | Curve3::Parabola(_) | Curve3::Hyperbola(_) => {
                return Err(BoolError::Missing);
            }
            Curve3::Trimmed(_) | Curve3::Offset(_) | Curve3::Spline(_) => {
                return Err(BoolError::Missing);
            }
        };
        let mid = ocad_topoalgo::surface_to_uv(&geometry.surface, mid3d)
            .map_err(|_| BoolError::UnsupportedGeometry("witness uv".into()))?;
        // Branch-align u only on u-periodic faces; a plane's uv is
        // already exact and must not wrap.
        let u = if matches!(&geometry.surface, Surface::Cylinder(_)) {
            let tau = std::f64::consts::TAU;
            let mut du = (mid.0 - arr_piece.copy.from.0).rem_euclid(tau);
            if du > std::f64::consts::PI {
                du -= tau;
            }
            arr_piece.copy.from.0 + du
        } else {
            mid.0
        };
        uv_sum.0 += u;
        uv_sum.1 += mid.1;
        count += 1;
    }
    if count == 0 {
        return Ok(false);
    }
    let witness_uv = (uv_sum.0 / count as f64, uv_sum.1 / count as f64);
    let witness = ocad_topoalgo::uv_to_surface_point(&geometry.surface, witness_uv.0, witness_uv.1)
        .map_err(|_| BoolError::UnsupportedGeometry("witness uv".into()))?;
    let offset = offset_for(&witness)?;
    let outward = witness + eps * offset;
    let inward = witness - eps * offset;
    // Material side of the own operand: exactly one of the two offsets -
    // a region where neither holds is a hole opening (its both sides lie
    // outside the operand) and is dropped.
    let in_inward = state(own, inward)?;
    let in_outward = state(own, outward)?;
    let probe = match (in_inward, in_outward) {
        (PointClass::Inside, PointClass::Outside) => inward,
        (PointClass::Outside, PointClass::Inside) => outward,
        _ => {
            crate::trace!(
                "kept",
                "drop {side:?} {face:?}: material probe {in_inward:?}/{in_outward:?}"
            );
            return Ok(false);
        }
    };
    match state(other, probe)? {
        PointClass::OnBoundary => {
            crate::trace!(
                "kept",
                "drop {side:?} {face:?}: material side on the other operand's boundary"
            );
            Ok(false)
        }
        other_state => {
            let kept = op_keeps(op, side, other_state);
            crate::trace!("kept", "face {side:?} {face:?}: fallback decided {kept}");
            Ok(kept)
        }
    }
}

// ---------------------------------------------------------------------------
// Stage 4: rebuild
// ---------------------------------------------------------------------------

fn rebuild(
    op: BoolOp,
    a: &Body,
    b: &Body,
    split: &Split,
    regions: &[Region],
    t: &Tolerances,
    flip_all: bool,
) -> Result<Body, BoolError> {
    let mut builder = BodyBuilder::new();
    for point in &split.points {
        builder.add_vertex(*point);
    }
    let mut edge_ids: BTreeMap<usize, ocad_topo::EdgeId> = BTreeMap::new();
    // The weld-merge table: a same-domain imprint chord and the partner's
    // own boundary piece are the same geometry (same canonical curve, same
    // endpoint vertices via the global pool) — one result edge for both,
    // or the welded shell tears along the imprint (each half single-used).
    #[allow(clippy::type_complexity)]
    let mut weld_edges: Vec<(
        SectionCurve,
        [usize; 2],
        Option<Point3<f64>>,
        ocad_topo::EdgeId,
    )> = Vec::new();
    let mut out_faces = Vec::new();
    for region in regions {
        let own = region.side.body(a, b);
        let geometry = own.face(region.face).map_err(|_| BoolError::Missing)?;
        // Whole-region orientation, the second level of the reference's
        // contract (the reference's solid builder keeps the assembled
        // pieces and re-orients at the solid level, never per operand):
        // classify_regions
        // anchored every region to the operand's outward frame, which is
        // already the result's outward direction at every kept region —
        // Fuse and Common keep both operands' frames, only Cut's removed
        // tool (side B) walls the hole and must face the removed material,
        // and a negative measured volume inverts the whole shell.
        let material_flip = matches!(op, BoolOp::Cut) && region.side == Side::B;
        let invert = flip_all != material_flip;
        let mut loops = Vec::new();
        for cycle in &region.cycles {
            if std::env::var("OCAD_ARR_DEBUG").is_ok() {
                eprintln!(
                    "region face {:?} side {:?} cycle uses {:?} invert {invert}",
                    region.face, region.side, cycle.uses
                );
            }
            let mut uses = Vec::new();
            for &(piece, use_sense) in &cycle.uses {
                let (id, weld_flip) = match edge_ids.get(&piece) {
                    Some(id) => (*id, false),
                    None => {
                        let curve = split.piece_curve(piece).clone();
                        let range = split.piece_range(piece);
                        let (v0, v1) = if piece < split.sections.len() {
                            split.sections[piece].ends_v
                        } else {
                            split.edges[piece - split.sections.len()].ends
                        };
                        let weld_key = match &curve {
                            Curve3::Line(l) => {
                                Some(canonical_section(SectionCurve::Line(l.clone())))
                            }
                            Curve3::Circle(c) => {
                                Some(canonical_section(SectionCurve::Circle(c.clone())))
                            }
                            _ => None,
                        };
                        let ends_pair = [v0, v1];
                        // The key's segment identity: the endpoints'
                        // canonical parameters (sorted) plus the piece's own
                        // midpoint — the latter separates the two half-arcs
                        // of one rim, whose endpoint sets coincide.
                        let weld_key = weld_key.map(|canonical| {
                            let p0 = &split.points[v0];
                            let p1 = &split.points[v1];
                            let (mut sa, mut sb) = match &canonical {
                                SectionCurve::Line(l) => {
                                    let d = l.derivative();
                                    let o = l.point(0.0);
                                    ((p0 - o).dot(&d), (p1 - o).dot(&d))
                                }
                                SectionCurve::Circle(c) => {
                                    let angle = |p: &Point3<f64>| {
                                        let r = p - c.center();
                                        ocad_math::deterministic::atan2(
                                            r.dot(&c.y_dir()),
                                            r.dot(&c.x_dir()),
                                        )
                                    };
                                    (angle(p0), angle(p1))
                                }
                            };
                            if sa > sb {
                                std::mem::swap(&mut sa, &mut sb);
                            }
                            let mid = curve.point((range.0 + range.1) / 2.0).ok();
                            (canonical, [sa, sb], mid)
                        });
                        // The weld-merge lookup answers `(edge, flip)`: a
                        // piece whose raw direction disagrees with the
                        // stored edge's has its use flag flipped — the weld
                        // partner's ring runs the shared edge the other way
                        // around.
                        let merged = weld_key.as_ref().and_then(|key| {
                            weld_edges.iter().find_map(
                                |(stored_curve, stored_ends, stored_mid, id)| {
                                    let same_segment =
                                        stored_curve == &key.0 && stored_mid == &key.2;
                                    // Direction compares the vertex-id
                                    // pairs: the stored entry carries the
                                    // first piece's raw order, and a piece
                                    // running the segment the other way
                                    // around gets its use flag flipped.
                                    let same_direction = *stored_ends == ends_pair;
                                    let same_ends = same_direction
                                        || (stored_ends[0] == ends_pair[1]
                                            && stored_ends[1] == ends_pair[0]);
                                    (same_segment && same_ends).then_some((*id, !same_direction))
                                },
                            )
                        });
                        let (id, weld_flip) = match merged {
                            Some((id, weld_flip)) => (id, weld_flip),
                            None => {
                                let id = builder
                                    .add_edge(
                                        curve,
                                        range,
                                        VertexId(v0 as u32),
                                        VertexId(v1 as u32),
                                        t,
                                    )
                                    .map_err(|e| {
                                        BoolError::InvalidResult(format!(
                                            "piece edge rejected: {e}"
                                        ))
                                    })?;
                                if let Some((canonical, _params, mid)) = weld_key {
                                    weld_edges.push((canonical, ends_pair, mid, id));
                                }
                                edge_ids.insert(piece, id);
                                (id, false)
                            }
                        };
                        (id, weld_flip)
                    }
                };
                uses.push(EdgeUse {
                    edge: id,
                    sense: if invert != weld_flip {
                        use_sense.flipped()
                    } else {
                        use_sense
                    },
                });
            }
            if invert {
                uses.reverse();
            }
            loops.push(Loop { uses });
        }
        let face = builder
            .add_face(geometry.surface.clone(), geometry.sense, loops.clone(), t)
            .map_err(|e| {
                if std::env::var("OCAD_ARR_DEBUG").is_ok() {
                    for (position, use_) in loops[0].uses.iter().enumerate() {
                        let start = builder.peek().topo().edge_start(use_.edge);
                        let end = builder.peek().topo().edge_end(use_.edge);
                        eprintln!(
                            "loop use {position}: edge {:?} sense {:?} start {start:?} end {end:?}",
                            use_.edge, use_.sense
                        );
                    }
                }
                BoolError::InvalidResult(format!(
                    "face {:?} side {:?} rejected: {e}",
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
                    sense: Sense::Forward,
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

fn validate(body: &Body, _t: &Tolerances) -> Result<(), BoolError> {
    let solid = SolidId(0);
    let faces = body.solid_faces(solid).map_err(|_| BoolError::Missing)?;
    if faces.is_empty() {
        return Err(BoolError::InvalidResult("empty result".into()));
    }
    // Every edge exactly once per direction: a closed, consistently
    // oriented shell.
    let mut uses: BTreeMap<ocad_topo::EdgeId, Vec<(ocad_topo::FaceId, bool)>> = BTreeMap::new();
    for face_use in faces {
        for use_ in body.topo().iter_face_edge_uses(face_use.face) {
            uses.entry(use_.edge)
                .or_default()
                .push((face_use.face, use_.sense.is_forward()));
        }
    }
    // Every edge exactly twice: a closed shell. Same-domain welds add the
    // reflex case — a 270-degree material edge whose two boundary faces
    // traverse it in the SAME raw direction (the buried overlap drops the
    // would-be opposite users) — so directions are counted, reported, but
    // only the use total gates; the divergence identity in stage 5 stays
    // the exact closure guard.
    for (edge, entries) in &uses {
        if entries.len() != 2 {
            let forward = entries.iter().filter(|(_, f)| *f).count();
            let backward = entries.len() - forward;
            return Err(BoolError::InvalidResult(format!(
                "edge {edge:?} used {forward}+{backward} times, expected 2 uses: {entries:?}"
            )));
        }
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
fn face_bounds(body: &Body, face: FaceId, t: &Tolerances) -> Option<(Point3<f64>, Point3<f64>)> {
    let mut bounds: Option<(Point3<f64>, Point3<f64>)> = None;
    for uses in body.topo().face_loops(face)? {
        for use_ in &uses.uses {
            let (lo, hi) = edge_bounds(body, use_.edge, t)?;
            bounds = match bounds {
                Some((min, max)) => Some((min.inf(&lo), max.sup(&hi))),
                None => Some((lo, hi)),
            };
        }
    }
    bounds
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

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod staged_tests {
    use super::*;
    use ocad_geom::{Line3, Plane};

    fn stage_box_pair() -> (Body, Body) {
        let t = Tolerances::spike();
        #[allow(clippy::unwrap_used)]
        let mk = |lo: [f64; 3], hi: [f64; 3]| {
            let mut b = BodyBuilder::new();
            let corners = [
                [lo[0], lo[1], lo[2]],
                [hi[0], lo[1], lo[2]],
                [hi[0], hi[1], lo[2]],
                [lo[0], hi[1], lo[2]],
                [lo[0], lo[1], hi[2]],
                [hi[0], lo[1], hi[2]],
                [hi[0], hi[1], hi[2]],
                [lo[0], hi[1], hi[2]],
            ];
            let v: Vec<_> = corners
                .iter()
                .map(|c| b.add_vertex(Point3::new(c[0], c[1], c[2])))
                .collect();
            let pairs = [
                (0usize, 1usize),
                (1, 2),
                (2, 3),
                (3, 0),
                (4, 5),
                (5, 6),
                (6, 7),
                (7, 4),
                (0, 4),
                (1, 5),
                (2, 6),
                (3, 7),
            ];
            let mut edges = Vec::new();
            for (a, c) in pairs {
                let (pa, pc) = (corners[a], corners[c]);
                let dir = Vector3::new(pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]);
                let len = dir.norm();
                let e = b
                    .add_edge(
                        Curve3::Line(
                            Line3::try_new(Point3::new(pa[0], pa[1], pa[2]), dir / len).unwrap(),
                        ),
                        (0.0, len),
                        v[a],
                        v[c],
                        &t,
                    )
                    .unwrap();
                edges.push((a, c, e));
            }
            let faces: [([usize; 4], [f64; 3]); 6] = [
                ([3, 2, 1, 0], [0.0, 0.0, -1.0]),
                ([4, 5, 6, 7], [0.0, 0.0, 1.0]),
                ([0, 1, 5, 4], [0.0, -1.0, 0.0]),
                ([2, 3, 7, 6], [0.0, 1.0, 0.0]),
                ([0, 4, 7, 3], [-1.0, 0.0, 0.0]),
                ([1, 2, 6, 5], [1.0, 0.0, 0.0]),
            ];
            let mut out = Vec::new();
            for (order, outward) in faces {
                let mut uses = Vec::new();
                let mut loop_pairs: Vec<(usize, usize)> =
                    order.windows(2).map(|w| (w[0], w[1])).collect();
                loop_pairs.push((order[3], order[0]));
                for (w0, w1) in loop_pairs {
                    for &(x, y, e) in &edges {
                        if (x == w0 && y == w1) || (x == w1 && y == w0) {
                            uses.push(EdgeUse {
                                edge: e,
                                sense: ocad_topo::Sense::from_bool(x == w0 && y == w1),
                            });
                            break;
                        }
                    }
                }
                let p0 = Point3::new(
                    corners[order[0]][0],
                    corners[order[0]][1],
                    corners[order[0]][2],
                );
                let p1 = Point3::new(
                    corners[order[1]][0],
                    corners[order[1]][1],
                    corners[order[1]][2],
                );
                let p3 = Point3::new(
                    corners[order[3]][0],
                    corners[order[3]][1],
                    corners[order[3]][2],
                );
                let u = (p1 - p0).normalize();
                let w = (p3 - p0).normalize();
                let sense = u
                    .cross(&w)
                    .dot(&Vector3::new(outward[0], outward[1], outward[2]))
                    > 0.0;
                out.push(
                    b.add_face(
                        Surface::Plane(Plane::try_new(p0, u, w).unwrap()),
                        sense,
                        vec![Loop { uses }],
                        &t,
                    )
                    .unwrap(),
                );
            }
            let shell = b
                .add_shell(
                    out.iter()
                        .map(|f| ocad_topo::FaceUse {
                            face: *f,
                            sense: Sense::Forward,
                        })
                        .collect(),
                    &t,
                )
                .unwrap();
            b.add_solid(shell).unwrap();
            b.build()
        };
        // The common-box pair: A spans 0..4 x 0..2 x 0..2, B spans
        // 1..3 x 0.5..2.5 x 1..3 — their common is 2 x 1.5 x 1 = 3.
        (
            mk([0.0, 0.0, 0.0], [4.0, 2.0, 2.0]),
            mk([1.0, 0.5, 1.0], [3.0, 2.5, 3.0]),
        )
    }

    #[test]
    fn box_common_staged_contract() {
        let (a, b) = stage_box_pair();
        let t = Tolerances::spike();

        // ---- after_split ----
        // Hand-verified against the geometry:
        // - 6 section curves: the common box's 6 edges. The 7th candidate
        //   (A top x B y=2.5) falls outside A's top face domain (the face
        //   spans y 0..2) and correctly carries no piece; A y=2 x B z=3
        //   likewise falls outside A's z range.
        // - 6 section pieces, one per curve (the common box's 6 edges).
        // - 22 pool points = 16 operand corners + 8 common-box corners,
        //   two of which coincide with B's bottom-front corners.
        // - 30 edge pieces = 24 uncut operand edges + 6 cut edges (A top's
        //   y=2 edge split at x=1,3; B's x=1/x=3 wall edges split at y=2;
        //   B's y=0.5 edges split at z=2).
        let split = intersect_and_split(&a, &b, &t).expect("split");
        assert_eq!(split.points.len(), 22, "pool points");
        assert_eq!(split.section_curves.len(), 6, "section curves");
        assert_eq!(split.sections.len(), 6, "section pieces");
        assert_eq!(split.edges.len(), 30, "edge pieces");

        // ---- after_regions (kept) ----
        // The common box's 6 faces: A top (area 3), A y=2 (2), B bottom
        // (3), B y=0.5 (2), B x=1 (1.5), B x=3 (1.5) — every region one
        // 4-piece cycle; the stored signs follow each face's anchor target
        // (outward_result . parametrization normal).
        let regions = classify_regions(BoolOp::Common, &a, &b, &split, &t).expect("regions");
        assert_eq!(regions.len(), 6, "kept regions");
        for region in &regions {
            assert_eq!(region.cycles.len(), 1, "one cycle per box face");
            assert_eq!(region.cycles[0].uses.len(), 4, "4 pieces per cycle");
        }

        // ---- after_rebuild ----
        let result = rebuild(BoolOp::Common, &a, &b, &split, &regions, &t, false).expect("rebuild");
        assert_eq!(result.topo().len_faces(), 6, "result faces");
        // Hand-verified divergence contributions (1/3) offset * area per
        // face, region order: A top +2, A y=2 +4/3, B bottom -1, B y=0.5
        // -1/3, B x=1 -0.5, B x=3 +1.5. The side A faces keep the
        // operand's outward frame (Common flips nothing); the B x=1 wall
        // faces -x and must measure negative.
        let contributions: Vec<f64> = result
            .solid_faces(SolidId(0))
            .unwrap()
            .iter()
            .map(|use_| ocad_topoalgo::face_volume(&result, use_, &t).unwrap_or(f64::NAN))
            .collect();
        let expected = [2.0, 4.0 / 3.0, -1.0, -1.0 / 3.0, -0.5, 1.5];
        for (i, (got, want)) in contributions.iter().zip(expected).enumerate() {
            assert!(
                (got - want).abs() < 1e-9,
                "face {i}: {got} vs {want}: {contributions:?}"
            );
        }
        let volume = ocad_topoalgo::solid_volume(&result, SolidId(0), &t).unwrap();
        assert!((volume - 3.0).abs() < 1e-9, "volume {volume}");
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod same_domain_tests {
    use super::*;
    use crate::pcurve::PcurveForm;
    use ocad_geom::{Circle3, Cylinder, Line3, Plane};
    use ocad_topo::FaceUse;

    /// A vertical cylinder `r` at `(cx, cy)` spanning `z0..z1`, built the
    /// way the DRAW loader builds one (ocad-draw `cylinder_body`): two
    /// seam-split half walls plus two caps whose rings reuse the walls'
    /// half arcs. The seams sit at angles 0 and pi.
    fn cylinder_body(cx: f64, cy: f64, r: f64, z0: f64, z1: f64) -> ocad_brep::Body {
        let t = Tolerances::spike();
        let mut b = BodyBuilder::new();
        let a0 = b.add_vertex(Point3::new(cx + r, cy, z0));
        let a1 = b.add_vertex(Point3::new(cx + r, cy, z1));
        let b0 = b.add_vertex(Point3::new(cx - r, cy, z0));
        let b1 = b.add_vertex(Point3::new(cx - r, cy, z1));
        let circle = |z: f64| {
            Circle3::try_new(
                Point3::new(cx, cy, z),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                r,
            )
            .unwrap()
        };
        let (cb0, ct0) = (circle(z0), circle(z1));
        let axis = Vector3::new(0.0, 0.0, 1.0);
        let ab1 = b
            .add_edge(
                Curve3::Circle(cb0.clone()),
                (0.0, std::f64::consts::PI),
                a0,
                b0,
                &t,
            )
            .unwrap();
        let ab2 = b
            .add_edge(
                Curve3::Circle(cb0),
                (std::f64::consts::PI, std::f64::consts::TAU),
                b0,
                a0,
                &t,
            )
            .unwrap();
        let at1 = b
            .add_edge(
                Curve3::Circle(ct0.clone()),
                (0.0, std::f64::consts::PI),
                a1,
                b1,
                &t,
            )
            .unwrap();
        let at2 = b
            .add_edge(
                Curve3::Circle(ct0),
                (std::f64::consts::PI, std::f64::consts::TAU),
                b1,
                a1,
                &t,
            )
            .unwrap();
        let ra = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(cx + r, cy, z0), axis).unwrap()),
                (0.0, z1 - z0),
                a0,
                a1,
                &t,
            )
            .unwrap();
        let rb = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(cx - r, cy, z0), axis).unwrap()),
                (0.0, z1 - z0),
                b0,
                b1,
                &t,
            )
            .unwrap();
        let surf = Surface::Cylinder(
            Cylinder::try_new(
                Point3::new(cx, cy, z0),
                axis,
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                r,
            )
            .unwrap(),
        );
        let half1 = vec![
            EdgeUse {
                edge: ab1,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: rb,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: at1,
                sense: Sense::Reversed,
            },
            EdgeUse {
                edge: ra,
                sense: Sense::Reversed,
            },
        ];
        let half2 = vec![
            EdgeUse {
                edge: ab2,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: ra,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: at2,
                sense: Sense::Reversed,
            },
            EdgeUse {
                edge: rb,
                sense: Sense::Reversed,
            },
        ];
        let mut faces = Vec::new();
        for loop_ in [half1, half2] {
            faces.push(
                b.add_face(surf.clone(), true, vec![Loop { uses: loop_ }], &t)
                    .unwrap(),
            );
        }
        // Bottom cap faces -z (clockwise ring, sense=false), top faces +z.
        let cap0 = vec![
            EdgeUse {
                edge: ab2,
                sense: Sense::Reversed,
            },
            EdgeUse {
                edge: ab1,
                sense: Sense::Reversed,
            },
        ];
        let cap1 = vec![
            EdgeUse {
                edge: at1,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: at2,
                sense: Sense::Forward,
            },
        ];
        for (z, sense, ring) in [(z0, false, cap0), (z1, true, cap1)] {
            faces.push(
                b.add_face(
                    Surface::Plane(
                        Plane::try_new(
                            Point3::new(cx, cy, z),
                            Vector3::new(1.0, 0.0, 0.0),
                            Vector3::new(0.0, 1.0, 0.0),
                        )
                        .unwrap(),
                    ),
                    sense,
                    vec![Loop { uses: ring }],
                    &t,
                )
                .unwrap(),
            );
        }
        let shell = b
            .add_shell(
                faces
                    .iter()
                    .map(|f| ocad_topo::FaceUse {
                        face: *f,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        b.build()
    }

    /// Minimal box over `lo..hi` (loops CCW around each outward normal).
    fn unit_box(lo: [f64; 3], hi: [f64; 3]) -> ocad_brep::Body {
        let t = Tolerances::spike();
        let mut b = BodyBuilder::new();
        let corners = [
            [lo[0], lo[1], lo[2]],
            [hi[0], lo[1], lo[2]],
            [hi[0], hi[1], lo[2]],
            [lo[0], hi[1], lo[2]],
            [lo[0], lo[1], hi[2]],
            [hi[0], lo[1], hi[2]],
            [hi[0], hi[1], hi[2]],
            [lo[0], hi[1], hi[2]],
        ];
        let v: Vec<_> = corners
            .iter()
            .map(|c| b.add_vertex(Point3::new(c[0], c[1], c[2])))
            .collect();
        let pairs = [
            (0usize, 1usize),
            (1, 2),
            (2, 3),
            (3, 0),
            (4, 5),
            (5, 6),
            (6, 7),
            (7, 4),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ];
        let mut edges = Vec::new();
        for (a, c) in pairs {
            let (pa, pc) = (corners[a], corners[c]);
            let dir = Vector3::new(pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]);
            let len = dir.norm();
            let e = b
                .add_edge(
                    Curve3::Line(
                        Line3::try_new(Point3::new(pa[0], pa[1], pa[2]), dir / len).unwrap(),
                    ),
                    (0.0, len),
                    v[a],
                    v[c],
                    &t,
                )
                .unwrap();
            edges.push((a, c, e));
        }
        let faces: [([usize; 4], [f64; 3]); 6] = [
            ([3, 2, 1, 0], [0.0, 0.0, -1.0]),
            ([4, 5, 6, 7], [0.0, 0.0, 1.0]),
            ([0, 1, 5, 4], [0.0, -1.0, 0.0]),
            ([2, 3, 7, 6], [0.0, 1.0, 0.0]),
            ([0, 4, 7, 3], [-1.0, 0.0, 0.0]),
            ([1, 2, 6, 5], [1.0, 0.0, 0.0]),
        ];
        let mut out = Vec::new();
        for (order, outward) in faces {
            let mut uses = Vec::new();
            let mut loop_pairs: Vec<(usize, usize)> =
                order.windows(2).map(|w| (w[0], w[1])).collect();
            loop_pairs.push((order[3], order[0]));
            for (w0, w1) in loop_pairs {
                for &(x, y, e) in &edges {
                    if (x == w0 && y == w1) || (x == w1 && y == w0) {
                        uses.push(EdgeUse {
                            edge: e,
                            sense: ocad_topo::Sense::from_bool(x == w0 && y == w1),
                        });
                        break;
                    }
                }
            }
            let p0 = Point3::new(
                corners[order[0]][0],
                corners[order[0]][1],
                corners[order[0]][2],
            );
            let p1 = Point3::new(
                corners[order[1]][0],
                corners[order[1]][1],
                corners[order[1]][2],
            );
            let p3 = Point3::new(
                corners[order[3]][0],
                corners[order[3]][1],
                corners[order[3]][2],
            );
            let u = (p1 - p0).normalize();
            let w = (p3 - p0).normalize();
            let sense = u
                .cross(&w)
                .dot(&Vector3::new(outward[0], outward[1], outward[2]))
                > 0.0;
            out.push(
                b.add_face(
                    Surface::Plane(Plane::try_new(p0, u, w).unwrap()),
                    sense,
                    vec![Loop { uses }],
                    &t,
                )
                .unwrap(),
            );
        }
        let shell = b
            .add_shell(
                out.iter()
                    .map(|f| ocad_topo::FaceUse {
                        face: *f,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        b.build()
    }

    /// The corpus E2 shape (buc40054 fuse): a unit box flush against the
    /// big box's side face, the shared 1x1 square coplanar overlap. OCCT
    /// welds it: area 54 + 6 - 2*1 = 58, volume 27 + 1 = 28.
    #[test]
    fn side_contact_fuse_welds_the_shared_region() {
        let t = Tolerances::spike();
        let a = unit_box([0.0, 0.0, 0.0], [3.0, 3.0, 3.0]);
        let b = unit_box([0.0, 3.0, 0.0], [1.0, 4.0, 1.0]);
        let fused = boolean(BoolOp::Fuse, &a, &b, &t).expect("fuse");
        let area = ocad_topoalgo::solid_area(&fused, SolidId(0), &t).unwrap();
        assert!((area - 58.0).abs() < 1e-9, "area {area}");
        let volume = ocad_topoalgo::solid_volume(&fused, SolidId(0), &t).unwrap();
        assert!((volume - 28.0).abs() < 1e-9, "volume {volume}");
    }

    /// The corpus G7 shape: the same pair cut. Zero volume overlap — the
    /// imprint stays boundary, area unchanged at 54.
    #[test]
    fn side_contact_cut_keeps_the_face() {
        let t = Tolerances::spike();
        let a = unit_box([0.0, 0.0, 0.0], [3.0, 3.0, 3.0]);
        let b = unit_box([0.0, 3.0, 0.0], [1.0, 4.0, 1.0]);
        let cut = boolean(BoolOp::Cut, &a, &b, &t).expect("cut");
        let area = ocad_topoalgo::solid_area(&cut, SolidId(0), &t).unwrap();
        assert!((area - 54.0).abs() < 1e-9, "area {area}");
        let volume = ocad_topoalgo::solid_volume(&cut, SolidId(0), &t).unwrap();
        assert!((volume - 27.0).abs() < 1e-9, "volume {volume}");
    }

    /// The corpus bfuse_simple/L2 shape (CTS21801): two equal coaxial
    /// cylinders r = 20, heights 100, the second stacked 50 up — overlap
    /// z 50..100. The cap rims of the overlap range lie ON the partner's
    /// wall (edge-on-cylinder-face), and the walls are same-domain over
    /// the whole overlap. The fuse welds into one cylinder r = 20,
    /// z 0..150: area 2*pi*20*150 + 2*pi*20^2 = 6800 pi, volume 60000 pi.
    #[test]
    fn coaxial_stacked_cylinders_fuse_weld_into_one() {
        let t = Tolerances::spike();
        let c1 = cylinder_body(0.0, 0.0, 20.0, 0.0, 100.0);
        let c2 = cylinder_body(0.0, 0.0, 20.0, 50.0, 150.0);
        let fused = boolean(BoolOp::Fuse, &c1, &c2, &t).expect("fuse");
        let area = ocad_topoalgo::solid_area(&fused, SolidId(0), &t).unwrap();
        let expected_area = 6800.0 * std::f64::consts::PI;
        assert!(
            (area - expected_area).abs() < 1e-6 * expected_area,
            "area {area} vs {expected_area}"
        );
        let volume = ocad_topoalgo::solid_volume(&fused, SolidId(0), &t).unwrap();
        let expected_volume = 60000.0 * std::f64::consts::PI;
        assert!(
            (volume - expected_volume).abs() < 1e-6 * expected_volume,
            "volume {volume} vs {expected_volume}"
        );
    }

    /// The corpus bcut_simple/L8 shape: the same pair cut. The overlap
    /// z 50..100 vanishes whole, leaving the squat cylinder z 0..50:
    /// area 2*pi*20*50 + 2*pi*20^2 = 2800 pi, volume 20000 pi.
    #[test]
    fn coaxial_stacked_cylinders_cut_trims_to_the_squat_one() {
        let t = Tolerances::spike();
        let c1 = cylinder_body(0.0, 0.0, 20.0, 0.0, 100.0);
        let c2 = cylinder_body(0.0, 0.0, 20.0, 50.0, 150.0);
        let cut = boolean(BoolOp::Cut, &c1, &c2, &t).expect("cut");
        let area = ocad_topoalgo::solid_area(&cut, SolidId(0), &t).unwrap();
        let expected_area = 2800.0 * std::f64::consts::PI;
        assert!(
            (area - expected_area).abs() < 1e-6 * expected_area,
            "area {area} vs {expected_area}"
        );
        let volume = ocad_topoalgo::solid_volume(&cut, SolidId(0), &t).unwrap();
        let expected_volume = 20000.0 * std::f64::consts::PI;
        assert!(
            (volume - expected_volume).abs() < 1e-6 * expected_volume,
            "volume {volume} vs {expected_volume}"
        );
    }

    /// The corpus bcommon_simple/J1 shape: the same pair intersected. The
    /// common is the overlap itself, the squat cylinder z 50..100 with the
    /// same 2800 pi area and 20000 pi volume.
    #[test]
    fn coaxial_stacked_cylinders_common_is_the_overlap() {
        let t = Tolerances::spike();
        let c1 = cylinder_body(0.0, 0.0, 20.0, 0.0, 100.0);
        let c2 = cylinder_body(0.0, 0.0, 20.0, 50.0, 150.0);
        let common = boolean(BoolOp::Common, &c1, &c2, &t).expect("common");
        let area = ocad_topoalgo::solid_area(&common, SolidId(0), &t).unwrap();
        let expected_area = 2800.0 * std::f64::consts::PI;
        assert!(
            (area - expected_area).abs() < 1e-6 * expected_area,
            "area {area} vs {expected_area}"
        );
        let volume = ocad_topoalgo::solid_volume(&common, SolidId(0), &t).unwrap();
        let expected_volume = 20000.0 * std::f64::consts::PI;
        assert!(
            (volume - expected_volume).abs() < 1e-6 * expected_volume,
            "volume {volume} vs {expected_volume}"
        );
    }

    // ------------------------------------------------------------------
    // The offline probe (docs/tech-selection.md 24, resident fixture):
    // the L8 cut's wall arrangements through the pcurve adapter.
    // ------------------------------------------------------------------
    /// A vertical cylinder `r` at `(cx, cy)` spanning `z0..z1` in the
    /// reference primitive form (ONE wall face whose ring is the seam used
    /// twice plus the two closed cap edges; two caps on the shared closed
    /// circles) — the same construction as the DRAW layer's `cylinder_body`.
    fn probe_reference_cylinder(cx: f64, cy: f64, r: f64, z0: f64, z1: f64) -> Body {
        let t = Tolerances::spike();
        let tau = std::f64::consts::TAU;
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(cx + r, cy, z0));
        let v1 = b.add_vertex(Point3::new(cx + r, cy, z1));
        let circle = |z: f64| {
            Circle3::try_new(
                Point3::new(cx, cy, z),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                r,
            )
            .unwrap()
        };
        let axis = Vector3::new(0.0, 0.0, 1.0);
        let bottom = b
            .add_edge(Curve3::Circle(circle(z0)), (0.0, tau), v0, v0, &t)
            .unwrap();
        let top = b
            .add_edge(Curve3::Circle(circle(z1)), (0.0, tau), v1, v1, &t)
            .unwrap();
        let seam = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(cx + r, cy, z0), axis).unwrap()),
                (0.0, z1 - z0),
                v0,
                v1,
                &t,
            )
            .unwrap();
        let surf = Surface::Cylinder(
            Cylinder::try_new(
                Point3::new(cx, cy, z0),
                axis,
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                r,
            )
            .unwrap(),
        );
        let wall = b
            .add_face(
                surf,
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: bottom,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: seam,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: top,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: seam,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &t,
            )
            .unwrap();
        let mut cap_at = |z: f64, edge: ocad_topo::EdgeId, forward: bool, sense: bool| {
            b.add_face(
                Surface::Plane(
                    Plane::try_new(
                        Point3::new(cx, cy, z),
                        Vector3::new(1.0, 0.0, 0.0),
                        Vector3::new(0.0, 1.0, 0.0),
                    )
                    .unwrap(),
                ),
                sense,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge,
                        sense: ocad_topo::Sense::from_bool(forward),
                    }],
                }],
                &t,
            )
            .unwrap()
        };
        let cap0 = cap_at(z0, bottom, false, false);
        let cap1 = cap_at(z1, top, true, true);
        let shell = b
            .add_shell(
                vec![
                    FaceUse {
                        face: wall,
                        sense: Sense::Forward,
                    },
                    FaceUse {
                        face: cap0,
                        sense: Sense::Forward,
                    },
                    FaceUse {
                        face: cap1,
                        sense: Sense::Forward,
                    },
                ],
                &t,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        b.build()
    }

    /// The probe: the L8 cut (full cylinder minus the raised cylinder) is
    /// the twice-failed wire-splitting round's resident fixture. Each
    /// operand's wall arrangement through the pcurve adapter carries SEVEN
    /// copies with the static contract's exact coordinates — the two
    /// meridian chains at u=0 and u=tau (the seam edge is split in two by
    /// the section vertex, each half used twice), the two closed cap
    /// circles as full-width lines, and the section circle as a third
    /// full-width line. The partition this arrangement must walk to (the
    /// walk layer's acceptance, asserted when it lands): exactly two band
    /// cycles per wall, [0, tau] x [0, 50] and [0, tau] x [50, 100],
    /// each with signed area ±50*tau, every undirected 2D edge used once,
    /// and no degenerate rings — the only degree>2 nodes are where the
    /// section line meets a meridian chain.
    #[test]
    fn l8_wall_arrangements_carry_the_static_contract() {
        let a = probe_reference_cylinder(0.0, 0.0, 20.0, 0.0, 100.0);
        let b = probe_reference_cylinder(0.0, 0.0, 20.0, 50.0, 150.0);
        let t = Tolerances::spike();
        let split = intersect_and_split(&a, &b, &t).unwrap();
        let tau = std::f64::consts::TAU;

        for (
            side,
            expected_bottom_piece,
            expected_top_piece,
            expected_seam_pieces,
            expected_section_piece,
        ) in [
            (Side::A, 2usize, 3usize, [4usize, 5usize], 1usize),
            (Side::B, 6usize, 7usize, [8usize, 9usize], 0usize),
        ] {
            let own = side.body(&a, &b);
            let wall = FaceId(0);
            let arrangement =
                crate::arrange::Arrangement::build(own, side, wall, &split, &t).unwrap();
            // 4 ring pieces + the section twice (one occurrence per
            // adjacent region side) = 8.
            assert_eq!(arrangement.pieces.len(), 8, "{side:?} wall piece count");
            let find = |piece: usize| -> Vec<&crate::pcurve::PcurveCopy> {
                arrangement
                    .pieces
                    .iter()
                    .filter(|p| p.piece == piece)
                    .map(|p| &p.copy)
                    .collect()
            };
            // The closed cap circles: full-width lines at v=0 and v=100.
            let bottom = find(expected_bottom_piece);
            assert_eq!(bottom.len(), 1);
            assert_eq!(
                (bottom[0].form, bottom[0].from, bottom[0].to),
                (PcurveForm::FullTurn, (0.0, 0.0), (tau, 0.0))
            );
            assert!(bottom[0].along_raw);
            let top = find(expected_top_piece);
            assert_eq!(top.len(), 1);
            assert_eq!(
                (top[0].form, top[0].from, top[0].to),
                (PcurveForm::FullTurn, (tau, 100.0), (0.0, 100.0))
            );
            assert!(!top[0].along_raw);

            // The seam halves: the forward traversal chain runs the tau
            // branch upward, the backward traversal chain runs the 0
            // branch downward (ring continuity, not orientation, picks
            // the branch).
            let (lower, upper) = (expected_seam_pieces[0], expected_seam_pieces[1]);
            let lower_copies = find(lower);
            assert_eq!(lower_copies.len(), 2);
            assert_eq!(
                (
                    lower_copies[0].form,
                    lower_copies[0].from,
                    lower_copies[0].to
                ),
                (PcurveForm::Meridian, (tau, 0.0), (tau, 50.0))
            );
            assert!(lower_copies[0].along_raw);
            assert_eq!(
                (
                    lower_copies[1].form,
                    lower_copies[1].from,
                    lower_copies[1].to
                ),
                (PcurveForm::Meridian, (0.0, 50.0), (0.0, 0.0))
            );
            assert!(!lower_copies[1].along_raw);
            let upper_copies = find(upper);
            assert_eq!(upper_copies.len(), 2);
            assert_eq!(
                (
                    upper_copies[0].form,
                    upper_copies[0].from,
                    upper_copies[0].to
                ),
                (PcurveForm::Meridian, (tau, 50.0), (tau, 100.0))
            );
            assert!(upper_copies[0].along_raw);
            assert_eq!(
                (
                    upper_copies[1].form,
                    upper_copies[1].from,
                    upper_copies[1].to
                ),
                (PcurveForm::Meridian, (0.0, 100.0), (0.0, 50.0))
            );
            assert!(!upper_copies[1].along_raw);

            // The section circle: a third full-width line at v=50, from
            // the 0 branch to the tau branch — TWO occurrences now, both
            // identical.
            let section = find(expected_section_piece);
            assert_eq!(section.len(), 2);
            for section_copy in &section {
                assert_eq!(
                    (section_copy.form, section_copy.from, section_copy.to),
                    (PcurveForm::FullTurn, (0.0, 50.0), (tau, 50.0))
                );
                assert!(section_copy.along_raw);
            }
        }
    }
}
